//! Resolve a planar tab from a set of picked faces of one sketch arrangement.
//! Internal radii and the left half-circle must cancel exactly, with opposite
//! orientations. A circular edge is never replaced by its endpoint chord.
use super::{EPS, Point, Ring, close, constraints, row};
use crate::scad_source::{Affine, BoundCsg, Csg, Dim, Node};
use anyhow::{Context, Result, bail, ensure};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Proof {
    pub dimensions: constraints::TabProof,
    regions: [Vec<Pick>; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Pick {
    entity: String,
    reversed: bool,
    fragment: Option<Fragment>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Fragment {
    index: usize,
    count: usize,
    ends_mm: [Point; 2],
}

fn pt(p: &Value) -> Result<Point> {
    Ok([
        p["u"].as_f64().context("missing u")?,
        p["v"].as_f64().context("missing v")?,
    ])
}

fn same(a: Point, b: Point) -> bool {
    libm::hypot(a[0] - b[0], a[1] - b[1]) <= EPS
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Span {
    South,
    North,
    West,
    InsideArc,
    UpperArc,
    LowerArc,
    Vertical,
    Horizontal,
}
use Span::*;

/// Check both the identity and solved extent of each cut line. Fragment
/// indices increase along the native carrier, even when a use is reversed.
fn line(
    entity: &Value,
    fragment: Option<&Fragment>,
    from: Point,
    to: Point,
    reversed: bool,
) -> Result<()> {
    ensure!(entity["kind"] == "line", "expected a linear support");
    let mut ends = [pt(&entity["value"]["start"])?, pt(&entity["value"]["end"])?];
    if let Some(f) = fragment {
        ensure!(f.count == 2 && f.index < 2, "invalid line partition");
        let [[x, y], [u, v]] = ends;
        let len = libm::hypot(u - x, v - y);
        let split = f.ends_mm[1 - f.index];
        ensure!(
            len > EPS
                && same(f.ends_mm[f.index], ends[f.index])
                && ((u - x) * (split[1] - y) - (v - y) * (split[0] - x)).abs() <= EPS * len,
            "fragment is not on the selected line"
        );
        let a = (u - x) * (split[0] - x) + (v - y) * (split[1] - y);
        ensure!(
            a > EPS * len && a < len * (len - EPS),
            "fragment does not split the support"
        );
        ends = f.ends_mm;
    }
    if reversed {
        ends.reverse();
    }
    ensure!(
        same(ends[0], from) && same(ends[1], to),
        "incorrect directed line"
    );
    Ok(())
}

fn pick(d: &Value, s: &str, t: &constraints::TabProof, v: &Value) -> Result<(Pick, Span)> {
    let entity = v["entity"].as_str().context("no sketch edge")?;
    let reversed = v["reversed"]
        .as_bool()
        .context("missing directed boundary")?;
    let fragment = v
        .get("fragment")
        .map(|f| -> Result<Fragment> {
            let raw = f["ends"].as_array().context("missing fragment endpoints")?;
            ensure!(raw.len() == 2, "invalid endpoint count");
            Ok(Fragment {
                index: f["index"]
                    .as_u64()
                    .context("missing fragment index")?
                    .try_into()?,
                count: f["count"]
                    .as_u64()
                    .context("missing fragment count")?
                    .try_into()?,
                ends_mm: [pt(&raw[0])?, pt(&raw[1])?],
            })
        })
        .transpose()?;
    let p = Pick {
        entity: entity.to_owned(),
        reversed,
        fragment,
    };
    let edge = row(d, "sketch_entities", entity)?;
    ensure!(
        edge["sketch"] == s
            && edge["construction"] == false
            && edge["centerline"] != true
            && edge["definition"]["kind"] == "free",
        "foreign or construction curve"
    );
    let g = &edge["definition"]["value"];
    let [sw, se, ne, nw] = t.corners;
    let center = t.center_mm;
    let [bottom, top, east] = [[center[0], sw[1]], [center[0], ne[1]], [se[0], center[1]]];
    let span = if entity == t.circle {
        let f = p.fragment.as_ref().context("untrimmed circle")?;
        ensure!(
            g["kind"] == "circle"
                && f.count == 3
                && same(pt(&g["value"]["center"])?, center)
                && close(
                    g["value"]["radius"].as_f64().context("no radius")?,
                    t.diameter.nominal_mm * 0.5
                ),
            "incorrect circle support"
        );
        let (span, a, b) = match f.index {
            0 if !reversed => (UpperArc, east, top),
            1 => (InsideArc, top, bottom),
            2 if !reversed => (LowerArc, bottom, east),
            _ => bail!("unrecognized circular span"),
        };
        ensure!(
            same(f.ends_mm[0], a) && same(f.ends_mm[1], b),
            "invalid circular fragment"
        );
        span
    } else {
        let (span, a, b, split) = if entity == t.sides[0] {
            (South, sw, bottom, true)
        } else if entity == t.sides[2] {
            (North, top, nw, true)
        } else if entity == t.sides[3] {
            (West, nw, sw, false)
        } else if entity == t.offset_sides[3] {
            (Vertical, bottom, center, false)
        } else if entity == t.offset_sides[2] {
            (Horizontal, center, east, false)
        } else {
            bail!("edge outside the tab boundary")
        };
        ensure!(split == p.fragment.is_some(), "missing or unexpected split");
        let interior = matches!(span, Vertical | Horizontal);
        line(g, p.fragment.as_ref(), a, b, reversed && !interior)?;
        span
    };
    Ok((p, span))
}

pub(super) fn resolve(
    d: &Value,
    native: &Value,
    s: &str,
    profile: &Value,
) -> Result<(Ring, Proof)> {
    let t = constraints::tab(d, native, s)?;
    let [sw, _, ne, _] = t.corners;
    let r = t.diameter.nominal_mm * 0.5;
    ensure!(
        r > 1e-6
            && close(ne[1] - sw[1], 2. * r)
            && ne[0] - sw[0] > 2. * r + 1e-6
            && same(t.center_mm, [ne[0] - r, sw[1] + r])
            && t.offsets.iter().all(|x| close(x.nominal_mm, r)),
        "tab needs four independently witnessed tangent distances"
    );
    ensure!(
        profile["at"]["kind"] == "input" && profile["picks"]["kind"] == "named",
        "unresolved profile"
    );
    let selected = profile["picks"]["value"]
        .as_array()
        .context("no selected regions")?;
    ensure!(selected.len() == 3, "incomplete selection");
    let mut seen = BTreeSet::new();
    let mut regions: [Vec<Pick>; 3] = std::array::from_fn(|_| vec![]);
    // Three oriented cycles. The first region uses the inside arc backwards.
    // The other two split the full disk at its lower and right radii.
    let cycles: [&[(Span, bool)]; 3] = [
        &[
            (South, false),
            (InsideArc, true),
            (North, false),
            (West, false),
        ],
        &[
            (Vertical, false),
            (Horizontal, false),
            (UpperArc, false),
            (InsideArc, false),
        ],
        &[(Vertical, true), (LowerArc, false), (Horizontal, true)],
    ];
    for region in selected {
        let v = &region["target"];
        let g = &v["value"]["region"];
        ensure!(
            v["kind"] == "sketch_region"
                && v["value"]["sketch"] == s
                && g["holes"].as_array().is_some_and(Vec::is_empty),
            "unexpected region or hole"
        );
        let boundary = g["outer"].as_array().context("missing region loop")?;
        ensure!(matches!(boundary.len(), 3 | 4), "unexpected region size");
        let picks = boundary
            .iter()
            .map(|p| pick(d, s, &t, p))
            .collect::<Result<Vec<_>>>()?;
        let mut matched = None;
        for (i, cycle) in cycles
            .iter()
            .enumerate()
            .filter(|(_, v)| v.len() == picks.len())
        {
            for k in 0..cycle.len() {
                if picks
                    .iter()
                    .enumerate()
                    .all(|(j, (p, span))| (*span, p.reversed) == cycle[(j + k) % cycle.len()])
                {
                    ensure!(matched.replace(i).is_none(), "ambiguous region cycle");
                }
            }
        }
        let index = matched.context("invalid directed tab cycle")?;
        ensure!(seen.insert(index), "duplicate tab region");
        regions[index] = picks.into_iter().map(|x| x.0).collect();
    }
    let ring = Ring {
        edge_ids: vec![
            t.sides[0].clone(),
            t.circle.clone(),
            t.sides[2].clone(),
            t.sides[3].clone(),
        ],
        corners: t.corners,
        radii_mm: [0., r, r, 0.],
    };
    Ok((
        ring,
        Proof {
            dimensions: t,
            regions,
        },
    ))
}

fn constant(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}
fn translation(x: Dim, y: Dim, z: Dim, node: Node) -> Node {
    Node::Translate {
        offset: [x, y, z],
        child: Box::new(node),
    }
}

/// Width moves the chord and both cylinder axes. The source subtracts the
/// projected outer boundary minus a disk from the front of the stock.
/// The remaining material is exactly the union of the residual tab and a
/// full-depth boss, provided the disk is strictly inside the tab. Construct
/// that union to avoid subtracting two coincident caps in recipient kernels.
pub(super) fn model(
    source: &str,
    origin: [f64; 3],
    width: Dim,
    height: f64,
    depth: Dim,
    shoulder: Option<(Dim, Dim)>,
) -> Result<BoundCsg> {
    ensure!(
        height > 1e-6 && width.value > height + 1e-6 && depth.value > 1e-6,
        "the tab circle needs clearance from the opposite edge"
    );
    let mut inputs = BTreeMap::new();
    let mut register = |d: &Dim| -> Result<String> {
        let k = d.binding.as_ref().context("unbound tab dimension")?;
        ensure!(
            inputs.insert(k.clone(), d.value).is_none(),
            "repeated tab parameter"
        );
        Ok(k.clone())
    };
    let controls = match (&width.binding, &depth.binding) {
        (Some(_), Some(_)) => Some((register(&width)?, register(&depth)?)),
        (None, None) if shoulder.is_some() => None,
        _ => bail!("unproven partial stock controls"),
    };
    let mut formulas = BTreeMap::new();
    let mut derived = |id: &str, constant: f64, terms: BTreeMap<String, f64>, value: f64| -> Dim {
        formulas.insert(id.to_owned(), Affine { constant, terms });
        Dim {
            value,
            binding: Some(format!("expr:{id}")),
        }
    };
    let r = height * 0.5;
    let half = constant(r);
    let neck = if let Some((w, _)) = &controls {
        derived(
            "tab_neck",
            -r,
            BTreeMap::from([(w.clone(), 1.)]),
            width.value - r,
        )
    } else {
        constant(width.value - r)
    };
    let zero = || constant(0.);
    let disk = |radius: Dim, d: &Dim| {
        translation(
            neck.clone(),
            half.clone(),
            zero(),
            Node::AnalyticCylinder {
                radius,
                height: d.clone(),
                center: false,
            },
        )
    };
    let sweep = |d: &Dim| {
        Node::Union(vec![
            Node::Cube {
                size: [neck.clone(), constant(height), d.clone()],
                center: false,
            },
            disk(half.clone(), d),
        ])
    };
    let body = if let Some((diameter, cut)) = shoulder {
        let key = register(&diameter)?;
        let c = register(&cut)?;
        ensure!(
            diameter.value > 1e-6
                && diameter.value + 2e-6 < height
                && cut.value > 1e-6
                && cut.value + 1e-6 < depth.value,
            "the shoulder requires positive radial clearance and residual stock"
        );
        let radius = Dim {
            value: diameter.value * 0.5,
            binding: Some(format!("diameter:{key}")),
        };
        let (base, terms) = match controls {
            Some((_, t)) => (0., BTreeMap::from([(t, 1.), (c, -1.)])),
            None => (depth.value, BTreeMap::from([(c, -1.)])),
        };
        let z = derived("shoulder_base", base, terms, depth.value - cut.value);
        Node::Union(vec![sweep(&z), disk(radius, &depth)])
    } else {
        sweep(&depth)
    };
    Ok(BoundCsg {
        inputs,
        formulas,
        csg: Csg {
            source_sha256: source.to_owned(),
            root: Node::Translate {
                offset: origin.map(constant),
                child: Box::new(body),
            },
        },
    })
}
