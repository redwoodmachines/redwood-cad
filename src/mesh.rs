//! Mesh observations. Exact shared endpoints establish an edge-use check.
//! The signed integral is an estimate and cannot rule out self-intersection.
mod package;
pub mod portable;
use crate::model::*;
use anyhow::{Context, Result, ensure};
pub(crate) use package::three_mf;
use std::collections::HashMap;

type Triangle = [Point; 3];
const MAX_TRIANGLES: usize = 2_000_000;
const COMPONENTS: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (2, 0)];
fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}
fn cross(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}
fn dot(a: Point, b: Point) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}
fn key(v: Point) -> [u64; 3] {
    v.map(|x| if x == 0. { 0 } else { x.to_bits() })
}

fn integrate(triangles: impl Iterator<Item = Triangle>) -> Result<Shape> {
    let mut edges = HashMap::<_, (u32, i32)>::new();
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let mut origin = [0.; 3];
    let mut moment = [0.; 3];
    let mut second = [0.; 6];
    let (mut volume, mut area, mut count) = (0., 0., 0);
    let mut degenerate = false;
    for tri in triangles {
        ensure!(count < MAX_TRIANGLES, "mesh over triangle budget");
        if count == 0 {
            origin = tri[0];
        }
        count += 1;
        for (i, p) in tri.iter().enumerate() {
            for j in 0..3 {
                ensure!(
                    p[j].is_finite() && p[j].abs() < 1e12,
                    "nonfinite or out-of-range vertex"
                );
                lo[j] = lo[j].min(p[j]);
                hi[j] = hi[j].max(p[j]);
            }
            let (x, y) = (key(*p), key(tri[(i + 1) % 3]));
            let e = edges.entry((x.min(y), x.max(y))).or_default();
            e.0 += 1;
            e.1 += if x < y { 1 } else { -1 };
        }
        let [a, b, c] = tri.map(|p| sub(p, origin));
        let n = cross(sub(b, a), sub(c, a));
        let face = dot(n, n).sqrt() / 2.;
        degenerate |= face == 0.;
        area += face;
        let v = dot(a, cross(b, c)) / 6.;
        volume += v;
        let s: Point = std::array::from_fn(|k| a[k] + b[k] + c[k]);
        for j in 0..3 {
            moment[j] += v * s[j] / 4.;
        }
        for (k, (i, j)) in COMPONENTS.iter().copied().enumerate() {
            second[k] += v * (s[i] * s[j] + a[i] * a[j] + b[i] * b[j] + c[i] * c[j]) / 20.;
        }
    }
    ensure!(count > 0, "empty mesh");
    let mut shape = Shape {
        method: "signed_tetrahedra".into(),
        triangles: Some(count),
        area_mm2: Some(area),
        bounds_mm: Some([lo, hi]),
        ..Default::default()
    };
    let bad = edges.values().filter(|&&e| e != (2, 0)).count();
    if bad != 0 || degenerate || volume.abs() < 1e-12 {
        shape.volume_issue = Some(format!(
            "unpaired or inconsistent edges {bad}, degenerate faces {degenerate}, signed volume {volume}"
        ));
    } else {
        let mu = moment.map(|x| x / volume);
        shape.volume_mm3 = Some(volume.abs());
        shape.centroid_mm = Some(std::array::from_fn(|j| mu[j] + origin[j]));
        shape.covariance_mm2 = Some(std::array::from_fn(|k| {
            let (i, j) = COMPONENTS[k];
            second[k] / volume - mu[i] * mu[j]
        }));
    }
    Ok(shape)
}

pub(crate) fn stl_triangles(bytes: &[u8]) -> Result<Box<dyn Iterator<Item = Triangle> + '_>> {
    let binary = bytes
        .get(80..84)
        .map(|v| u32::from_le_bytes(v.try_into().unwrap()) as u64)
        .is_some_and(|n| 84 + 50 * n == bytes.len() as u64);
    if binary {
        ensure!(
            (bytes.len() - 84) / 50 <= MAX_TRIANGLES,
            "mesh over triangle budget"
        );
        Ok(Box::new(bytes[84..].chunks_exact(50).map(|face| {
            std::array::from_fn(|p| {
                std::array::from_fn(|j| {
                    let i = 12 + 12 * p + 4 * j;
                    f32::from_le_bytes(face[i..i + 4].try_into().unwrap()) as f64
                })
            })
        })))
    } else {
        let text =
            std::str::from_utf8(bytes).context("invalid binary STL length or ASCII encoding")?;
        let mut tris = Vec::new();
        let mut lines = text.lines().map(str::trim).filter(|l| !l.is_empty());
        let mut in_solid = false;
        while let Some(line) = lines.next() {
            let mut words = line.split_whitespace();
            match words.next() {
                Some("solid") if !in_solid => in_solid = true,
                Some("endsolid") if in_solid => in_solid = false,
                Some("facet") if in_solid => {
                    ensure!(
                        words.next() == Some("normal")
                            && words.count() == 3
                            && tris.len() < MAX_TRIANGLES,
                        "invalid facet"
                    );
                    ensure!(
                        lines
                            .next()
                            .is_some_and(|l| l.split_whitespace().eq(["outer", "loop"])),
                        "expected outer loop"
                    );
                    let mut tri = [[0.; 3]; 3];
                    for point in &mut tri {
                        let mut w = lines.next().context("missing vertex")?.split_whitespace();
                        ensure!(w.next() == Some("vertex"), "expected vertex");
                        for x in point {
                            *x = w.next().context("missing coordinate")?.parse()?;
                        }
                        ensure!(w.next().is_none(), "extra coordinate");
                    }
                    ensure!(
                        lines.next() == Some("endloop") && lines.next() == Some("endfacet"),
                        "truncated facet"
                    );
                    tris.push(tri);
                }
                _ => anyhow::bail!("malformed STL record"),
            }
        }
        ensure!(!in_solid, "unterminated STL");
        Ok(Box::new(tris.into_iter()))
    }
}

pub(crate) fn stl(doc: &mut Document, bytes: &[u8]) -> Result<()> {
    let shape = integrate(stl_triangles(bytes)?)?;
    doc.units = Some("mm (caller)".into());
    doc.definitions.push(Definition {
        id: "stl".into(),
        name: None,
        bodies: vec!["mesh".into()],
        children: vec![],
    });
    if let Some(reason) = &shape.volume_issue {
        doc.note("mesh.volume_unavailable", reason);
    }
    doc.bodies.push(Body {
        id: "mesh".into(),
        chain: vec![],
        kind: "mesh".into(),
        visible: None,
        shape,
        edge_estimate: None,
    });
    Ok(())
}
