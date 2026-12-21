//! Read-only witnesses in the ASCII BREP saves emitted by FreeCAD. Verify
//! local primitive coordinates, root placement and the recorded shape graph.
//! Boolean and loft surfaces still require a kernel recompute to prove equality.
use super::geometry::{Feature, Field, matrix};
use anyhow::{Context, Result, bail, ensure};
use std::{collections::BTreeMap, str::Lines};

fn close(a: f64, b: f64) -> bool {
    a.is_finite() && (a - b).abs() <= 1e-8_f64.max(b.abs() * 1e-12)
}

fn row<const N: usize>(text: &str) -> Result<[f64; N]> {
    let mut fields = text.split_ascii_whitespace();
    let mut values = [0.; N];
    for value in &mut values {
        *value = fields
            .next()
            .context("missing BREP coordinate")?
            .parse::<f64>()?;
        ensure!(value.is_finite(), "non-finite BREP coordinate");
    }
    ensure!(fields.next().is_none(), "extra BREP coordinate");
    Ok(values)
}

fn placement(lines: &mut Lines<'_>, rotation: [[f64; 3]; 3], translation: [f64; 3]) -> Result<()> {
    ensure!(
        lines.next().map(str::trim) == Some("1"),
        "expected a direct BREP transform"
    );
    for (rot, t) in rotation.into_iter().zip(translation) {
        let actual = row::<4>(lines.next().context("truncated BREP transformation")?)?;
        ensure!(
            actual
                .into_iter()
                .zip(rot.into_iter().chain([t]))
                .all(|(v, w)| close(v, w)),
            "cached placement or extrusion differs from the driven values"
        );
    }
    Ok(())
}

fn cylinder(head: &str, r: f64) -> Result<()> {
    // A valid seam vertex alone cannot rule out a changed surface radius.
    for label in ["Curves 2", "Surfaces 2"] {
        let mut lines = head
            .lines()
            .skip_while(|s| s.trim() != label)
            .skip(1)
            .take(2);
        let line = lines
            .find(|s| s.trim_start().starts_with("2 "))
            .context("missing circular BREP record")?;
        let v = row::<14>(line)?;
        ensure!(
            v[1..4].iter().all(|x| close(*x, 0.)) && close(v[6].abs(), 1.) && close(v[13], r),
            "cached cylinder circle or surface changed"
        );
    }
    Ok(())
}

// The Open CASCADE cone cache uses a bottom reference circle and a signed
// semi-angle. The circles in Curves and the two cap planes must agree with
// those data and the driven lengths, in the local feature frame.
fn cone(lines: &mut Lines<'_>, bottom: f64, top: f64, h: f64) -> Result<()> {
    fn marker(lines: &mut Lines<'_>, title: &str) -> Result<()> {
        ensure!(
            lines.next().map(str::trim) == Some(title),
            "missing cone {title}"
        );
        Ok(())
    }
    fn record<const K: usize>(lines: &mut Lines<'_>, expected: [f64; K]) -> Result<()> {
        let actual = row::<K>(lines.next().context("truncated cached cone")?)?;
        ensure!(
            actual.into_iter().zip(expected).all(|(a, b)| close(a, b)),
            "cached cone geometry changed"
        );
        Ok(())
    }
    let dr = top - bottom;
    ensure!(
        bottom > 1e-7 && top > 1e-7 && h > 1e-7 && dr.abs() > 1e-7,
        "degenerate cone"
    );
    let slant = libm::hypot(dr, h);
    let circle = |kind, z, r| [kind, 0., 0., z, 0., 0., 1., 1., 0., 0., 0., 1., 0., r];
    let cap = |z| [1., 0., 0., z, 0., 0., 1., 1., 0., 0., 0., 1., 0.];
    let rim = |r| [2., 0., 0., 1., 0., 0., 1., r];
    marker(lines, "Curve2ds 6")?;
    record(lines, [1., 0., slant, 1., 0.])?;
    record(lines, rim(top))?;
    record(lines, [1., std::f64::consts::TAU, 0., 0., 1.])?;
    record(lines, [1., 0., 0., 0., 1.])?;
    record(lines, [1., 0., 0., 1., 0.])?;
    record(lines, rim(bottom))?;
    marker(lines, "Curves 3")?;
    record(lines, circle(2., h, top))?;
    record(lines, [1., bottom, 0., 0., dr / slant, 0., h / slant])?;
    record(lines, circle(2., 0., bottom))?;
    marker(lines, "Polygon3D 0")?;
    marker(lines, "PolygonOnTriangulations 0")?;
    marker(lines, "Surfaces 3")?;
    record(lines, circle(3., 0., bottom))?;
    record(lines, [dr.atan2(h)])?;
    record(lines, cap(h))?;
    record(lines, cap(0.))?;
    marker(lines, "Triangulations 0")?;
    ensure!(
        lines.all(|s| s.trim().is_empty()),
        "unexpected cached cone records"
    );
    Ok(())
}

enum Primitive {
    Box([f64; 3]),
    Ring { n: usize, r: f64, prism: bool },
    Cylinder(f64),
    Cone { bottom: f64, top: f64, height: f64 },
    Vertex,
    Loft,
    Outline(Vec<[f64; 3]>),
    Extrusion(usize),
    Boolean,
}

impl Primitive {
    fn vertex(&self, p: [f64; 3], i: usize, used: &mut u8) -> Result<()> {
        let expected = match *self {
            Self::Box(extents) => {
                let mut mask = 0;
                for (axis, width) in extents.iter().enumerate() {
                    if close(p[axis], *width) {
                        mask |= 1 << axis;
                    } else {
                        ensure!(close(p[axis], 0.), "cached box dimension changed");
                    }
                }
                ensure!(*used & (1 << mask) == 0, "repeated cached box corner");
                *used |= 1 << mask;
                return Ok(());
            }
            Self::Ring { r, n, .. } => {
                let (sin, cos) = libm::sincos(std::f64::consts::TAU * i as f64 / n as f64);
                [r * cos, r * sin, 0.]
            }
            Self::Cylinder(r) => [r, 0., 0.],
            Self::Cone {
                bottom,
                top,
                height,
            } => {
                if i == 0 {
                    [top, 0., height]
                } else {
                    [bottom, 0., 0.]
                }
            }
            Self::Vertex => [0.; 3],
            Self::Outline(ref v) => *v.get(i).context("unexpected polygon vertex")?,
            _ => return Ok(()),
        };
        ensure!(
            p.into_iter().zip(expected).all(|(a, b)| close(a, b)),
            "cached primitive vertex changed"
        );
        Ok(())
    }
    fn topology(&self, c: [usize; 7]) -> Result<()> {
        let ok = match *self {
            Self::Box(_) => c == [8, 12, 6, 6, 1, 1, 0],
            Self::Ring { n, prism: true, .. } => c == [n, 2 * n, n + 1, n + 1, 1, 1, 0],
            Self::Ring {
                n, prism: false, ..
            } => c == [n, n, 1, 0, 0, 0, 0],
            Self::Cylinder(_) => c == [1, 2, 2, 2, 1, 1, 0],
            Self::Cone { .. } => c == [2, 3, 3, 3, 1, 1, 0],
            Self::Vertex => c == [1, 0, 0, 0, 0, 0, 0],
            Self::Loft => c[5] == 1 && c[6] == 0,
            Self::Outline(ref v) => c == [v.len(), v.len(), 1, 0, 0, 0, 0],
            Self::Extrusion(n) => c == [n, 2 * n, n + 1, n + 1, 1, 1, 0],
            Self::Boolean => c[5] > 0 && c[6] > 0,
        };
        ensure!(ok, "unexpected or empty cached shape {c:?}");
        Ok(())
    }
}

// Reverse numbering in Open CASCADE's TShapes table places each child
// earlier in the stream. A referenced shape cannot form a cycle.
fn topology(data: &str, locations: usize, shape: &Primitive) -> Result<()> {
    let (count, table) = data.split_once('\n').context("truncated BREP table")?;
    let total = count.trim().parse::<usize>()?;
    ensure!(
        (1..=1_000_000).contains(&total) && total <= table.len() / 12,
        "invalid BREP shape count"
    );
    let mut records = table.split('*');
    let mut seen = Vec::<(u8, bool)>::with_capacity(total);
    let mut counts = [0; 7];
    let mut corners = 0;
    for _ in 0..total {
        let mut lines = records.next().context("missing BREP shape")?.trim().lines();
        let tag = lines.next().context("empty BREP shape")?.trim();
        let class = ["Ve", "Ed", "Wi", "Fa", "Sh", "So", "Co"]
            .iter()
            .position(|s| *s == tag)
            .context("unsupported BREP shape")?;
        if class == 0 {
            lines.next().context("missing vertex tolerance")?;
            let p = row::<3>(lines.next().context("missing BREP vertex")?)?;
            shape.vertex(p, counts[0], &mut corners)?;
        }
        counts[class] += 1;
        ensure!(
            lines.any(|l| l.trim().len() == 7 && l.trim().bytes().all(|v| v == b'0' || v == b'1')),
            "invalid BREP flags"
        );
        let mut fields = lines.flat_map(str::split_ascii_whitespace);
        let mut children = 0;
        while let Some(key) = fields.next() {
            let index = key
                .strip_prefix(['+', '-', 'i', 'e'])
                .context("missing BREP orientation")?
                .parse::<usize>()?;
            let loc = fields
                .next()
                .context("missing BREP location")?
                .parse::<usize>()?;
            ensure!(loc <= locations && index <= total, "invalid BREP reference");
            if matches!(shape, Primitive::Cone { .. }) {
                ensure!(loc == 0, "unexpected relative cone placement");
            }
            let (child, linked) = seen.get_mut(total - index).context("invalid BREP child")?;
            ensure!(
                class == usize::from(*child) + 1 || (class == 6 && *child == 6),
                "unexpected BREP child type {tag} -> {child}"
            );
            *linked = true;
            children += 1;
        }
        // Fusing or cutting a compound can leave an empty subcompound.
        // A nonempty solid must still be reachable from the root.
        ensure!(
            class == 6 || (class == 0) == (children == 0),
            "unexpected BREP children"
        );
        seen.push((class as u8, false));
    }
    ensure!(
        seen[..total - 1].iter().all(|v| v.1),
        "orphan in cached shape"
    );
    ensure!(
        records.next().map(str::trim) == Some("+1 1") && records.next().is_none(),
        "unexpected cached root"
    );
    shape.topology(counts)
}

pub(super) fn check(
    data: &[u8],
    f: &Feature,
    drivers: &BTreeMap<String, f64>,
    count_hint: Option<usize>,
) -> Result<()> {
    let text = std::str::from_utf8(data)?.trim();
    let (head, body) = text
        .split_once("\nTShapes ")
        .context("missing BREP shape table")?;
    let mut lines = head.lines();
    ensure!(
        lines
            .next()
            .is_some_and(|s| s.starts_with("CASCADE Topology V1,")),
        "unsupported BREP cache format"
    );
    let count = lines
        .next()
        .and_then(|s| s.strip_prefix("Locations "))
        .context("missing BREP locations")?
        .trim()
        .parse::<usize>()?;
    ensure!(
        count > 0 && count <= head.len(),
        "invalid BREP location count"
    );
    let [x, y, z] = f.pose.translation.each_ref().map(|d| d.evaluate(drivers));
    placement(&mut lines, matrix(f.pose.rotation), [x?, y?, z?])?;
    let length = |key: &str| -> Result<f64> {
        f.fields
            .iter()
            .find_map(|(name, field)| match field {
                Field::Length(d) if *name == key => Some(d.evaluate(drivers)),
                _ => None,
            })
            .context("missing dimension")?
    };
    if matches!(f.kind, "Part::Prism" | "Part::Cylinder") {
        placement(
            &mut lines,
            matrix([0., 0., 0., 1.]),
            [0., 0., length("Height")?],
        )?;
    }
    let shape = match f.kind {
        "Part::Box" => Primitive::Box([length("Length")?, length("Width")?, length("Height")?]),
        "Part::Prism" | "Part::RegularPolygon" => {
            let n = f
                .fields
                .iter()
                .find_map(|(_, field)| {
                    if let Field::Polygon(n) = field {
                        Some(*n)
                    } else {
                        None
                    }
                })
                .context("missing polygon count")?;
            Primitive::Ring {
                n,
                r: length("Circumradius")?,
                prism: f.kind == "Part::Prism",
            }
        }
        "Part::Cylinder" => {
            let radius = length("Radius")?;
            cylinder(head, radius)?;
            Primitive::Cylinder(radius)
        }
        "Part::Cone" => {
            ensure!(count == 1, "unexpected cone placement count");
            let bottom = length("Radius1")?;
            let top = length("Radius2")?;
            let height = length("Height")?;
            cone(&mut lines, bottom, top, height)?;
            Primitive::Cone {
                bottom,
                top,
                height,
            }
        }
        "Part::Vertex" => Primitive::Vertex,
        "Part::Loft" => Primitive::Loft,
        "Part::Polygon" => {
            let w = f
                .fields
                .iter()
                .find_map(|(_, v)| {
                    if let Field::Wire(w) = v {
                        Some(w)
                    } else {
                        None
                    }
                })
                .context("missing outline")?;
            Primitive::Outline(w.evaluated(drivers)?)
        }
        "Part::Extrusion" => {
            let d = f
                .fields
                .iter()
                .find_map(|(_, v)| {
                    if let Field::Direction(d) = v {
                        Some(*d)
                    } else {
                        None
                    }
                })
                .context("missing extrusion direction")?;
            let h = length("LengthFwd")?;
            placement(&mut lines, matrix([0., 0., 0., 1.]), d.map(|v| v * h))?;
            Primitive::Extrusion(count_hint.context("missing extrusion polygon")?)
        }
        "Part::Common" | "Part::Fuse" | "Part::MultiFuse" | "Part::Cut" => Primitive::Boolean,
        _ => bail!("unsupported cached feature {}", f.kind),
    };
    topology(body, count, &shape)
}
