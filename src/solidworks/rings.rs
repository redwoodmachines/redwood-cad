//! Closed sketch boundaries from explicit endpoint identities. Coordinates
//! check those identities and never substitute for a missing point reference.
use crate::scad_source::validate_polygon;
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

type XY = [f64; 2];

#[derive(Debug, Clone)]
pub struct Segment {
    pub id: String,
    pub start: String,
    pub end: String,
    pub start_mm: XY,
    pub end_mm: XY,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ClosedRing {
    pub vertices_mm: Vec<XY>,
    pub point_ids: Vec<String>,
    /// The edge from vertex i to i+1 modulo the vertex count.
    pub edge_ids: Vec<String>,
}

fn side(a: XY, b: XY, p: XY) -> f64 {
    let l = (b[0] - a[0]) * (p[1] - a[1]);
    let r = (b[1] - a[1]) * (p[0] - a[0]);
    if (l - r).abs() <= 32. * f64::EPSILON * (l.abs() + r.abs()) {
        0.
    } else {
        l - r
    }
}

fn disjoint([a, b]: [XY; 2], [c, d]: [XY; 2]) -> bool {
    (0..2).any(|i| a[i].max(b[i]) < c[i].min(d[i]) || a[i].min(b[i]) > c[i].max(d[i]))
        || side(a, b, c) * side(a, b, d) > 0.
        || side(c, d, a) * side(c, d, b) > 0.
}

impl ClosedRing {
    pub fn edges(&self) -> impl Iterator<Item = [XY; 2]> + '_ {
        let points = &self.vertices_mm;
        points
            .iter()
            .zip(points.iter().cycle().skip(1))
            .map(|(&a, &b)| [a, b])
    }

    /// A circle must be entirely inside the ring and off the boundary.
    pub fn contains_disk(&self, [x, y]: XY, radius: f64) -> bool {
        if !x.is_finite() || !y.is_finite() || !radius.is_finite() || radius < 0. {
            return false;
        }
        let mut inside = false;
        for [[u, v], [a, b]] in self.edges() {
            let (dx, dy) = (a - u, b - v);
            let t = (((x - u) * dx + (y - v) * dy) / (dx * dx + dy * dy)).clamp(0., 1.);
            if (x - u - t * dx).hypot(y - v - t * dy) <= radius {
                return false;
            }
            if (v > y) != (b > y) && x < u + (y - v) * dx / dy {
                inside = !inside;
            }
        }
        inside
    }
}

#[derive(Default)]
struct Junction<'a> {
    xy: XY,
    links: Vec<(&'a str, &'a str)>,
}

/// Ordered by the least source point ID in each component. Nested boundaries
/// are permitted. The caller owns the interpretation of nested regions.
pub fn closed_rings(lines: &[Segment]) -> Result<Vec<ClosedRing>> {
    ensure!((3..=4096).contains(&lines.len()), "invalid boundary size");
    let mut points = BTreeMap::<&str, Junction<'_>>::new();
    let mut edge_ids = BTreeSet::new();
    for l in lines {
        ensure!(
            !l.id.is_empty() && edge_ids.insert(l.id.as_str()) && l.start != l.end,
            "duplicate or collapsed segment"
        );
        for (p, xy, q) in [(&l.start, l.start_mm, &l.end), (&l.end, l.end_mm, &l.start)] {
            ensure!(
                !p.is_empty() && xy.iter().all(|x| x.is_finite()),
                "invalid endpoint"
            );
            let junction = points.entry(p).or_insert_with(|| Junction {
                xy,
                links: Vec::new(),
            });
            ensure!(
                junction.xy == xy && junction.links.len() < 2,
                "branched or contradictory endpoint"
            );
            junction.links.push((&l.id, q));
        }
    }
    ensure!(
        points
            .iter()
            .all(|(p, j)| !edge_ids.contains(p) && j.links.len() == 2),
        "open boundary or ambiguous identities"
    );
    let mut rings = Vec::<ClosedRing>::new();
    while let Some(&first) = points.keys().next() {
        let mut here = first;
        let mut last = None;
        let mut ring = ClosedRing {
            vertices_mm: Vec::new(),
            point_ids: Vec::new(),
            edge_ids: Vec::new(),
        };
        loop {
            let p = points.remove(here).context("revisited sketch point")?;
            let (edge, next) = p
                .links
                .into_iter()
                .find(|(id, _)| Some(*id) != last)
                .context("missing continuation")?;
            ring.vertices_mm.push(p.xy);
            ring.point_ids.push(here.to_owned());
            ring.edge_ids.push(edge.to_owned());
            last = Some(edge);
            here = next;
            if here == first {
                break;
            }
        }
        let v = &mut ring.vertices_mm;
        let n = v.len();
        ensure!(n >= 3, "collapsed boundary");
        let mut i = 0;
        for j in 1..n {
            if v[j] < v[i] {
                i = j;
            }
        }
        if side(v[(i + n - 1) % n], v[i], v[(i + 1) % n]) < 0. {
            v[1..].reverse();
            ring.point_ids[1..].reverse();
            ring.edge_ids.reverse();
        }
        validate_polygon(v)?;
        for prior in &rings {
            ensure!(
                prior.edges().all(|e| ring.edges().all(|f| disjoint(e, f))),
                "crossing or touching boundaries"
            );
        }
        rings.push(ring);
    }
    Ok(rings)
}

pub fn closed_ring(lines: &[Segment]) -> Result<ClosedRing> {
    let mut rings = closed_rings(lines)?;
    ensure!(rings.len() == 1, "expected one closed line boundary");
    rings.pop().context("missing boundary")
}

use serde_json::Value;

#[derive(Debug, Clone, Serialize)]
pub struct SketchCircle {
    pub id: String,
    pub center: String,
    pub center_mm: XY,
    pub radius_mm: f64,
}

#[derive(Debug)]
pub struct Primitives {
    pub lines: Vec<Segment>,
    pub circles: Vec<SketchCircle>,
    pub construction_ids: Vec<String>,
}

fn key(v: &Value) -> Result<&str> {
    v.as_str()
        .filter(|k| !k.is_empty())
        .context("missing sketch identity")
}
fn scalar(v: &Value) -> Result<f64> {
    v.as_f64()
        .filter(|x| x.is_finite())
        .context("invalid coordinate")
}
fn xy(v: &Value) -> Result<XY> {
    Ok([scalar(&v["u"])?, scalar(&v["v"])?])
}

/// Extract free line and circle geometry for one sketch. Point roles supply
/// endpoint identities. Construction curves only contribute evidence.
pub fn segments(sketch: &str, entities: &[Value]) -> Result<Primitives> {
    let mut slots = BTreeMap::new();
    let mut curves = BTreeMap::new();
    let mut ids = BTreeSet::new();
    let mut refs = BTreeSet::new();
    for e in entities.iter().filter(|e| e["sketch"] == sketch) {
        let id = key(&e["id"])?;
        let geometry = &e["definition"]["value"];
        let roles = e["roles"].as_array().context("unknown point roles")?;
        ensure!(
            ids.insert(id)
                && e["definition"]["kind"] == "free"
                && e["source_settings"]
                    .as_object()
                    .is_some_and(|m| m.is_empty())
                && e["native_options"]
                    .as_object()
                    .is_some_and(|m| m.is_empty()),
            "non-free or duplicate entity"
        );
        if let Some(n) = e.get("native_ref") {
            ensure!(refs.insert(key(n)?), "ambiguous native marker");
        }
        let kind = key(&geometry["kind"])?;
        if kind == "point" {
            let p = xy(&geometry["value"])?;
            for r in roles {
                let role = key(&r["role"]["kind"])?;
                ensure!(
                    matches!(role, "start" | "end" | "center")
                        && slots.insert((key(&r["of"])?, role), (id, p)).is_none(),
                    "ambiguous point attachment"
                );
            }
        } else {
            ensure!(
                matches!(kind, "line" | "circle") && roles.is_empty(),
                "unsupported profile primitive"
            );
            curves.insert(
                id,
                (
                    kind,
                    &geometry["value"],
                    e["construction"]
                        .as_bool()
                        .context("unknown construction state")?,
                ),
            );
        }
    }
    let mut result = Primitives {
        lines: vec![],
        circles: vec![],
        construction_ids: vec![],
    };
    for (id, (kind, g, construction)) in curves {
        let mut endpoint = |name| -> Result<(String, XY)> {
            let point = xy(&g[name])?;
            if let Some((token, p)) = slots.remove(&(id, name)) {
                ensure!(point == p, "point disagrees with endpoint");
                Ok((token.to_owned(), point))
            } else {
                ensure!(construction, "no explicit point for {id} {name}");
                Ok((String::new(), point))
            }
        };
        if construction {
            result.construction_ids.push(id.into());
        }
        match kind {
            "line" => {
                let (start, start_mm) = endpoint("start")?;
                let (end, end_mm) = endpoint("end")?;
                ensure!(start_mm != end_mm, "zero-length line");
                if !construction {
                    result.lines.push(Segment {
                        id: id.into(),
                        start,
                        end,
                        start_mm,
                        end_mm,
                    });
                }
            }
            "circle" => {
                let (center, center_mm) = endpoint("center")?;
                let radius_mm = scalar(&g["radius"])?;
                ensure!(radius_mm > 0., "invalid radius");
                if !construction {
                    result.circles.push(SketchCircle {
                        id: id.into(),
                        center,
                        center_mm,
                        radius_mm,
                    });
                }
            }
            _ => anyhow::bail!("unsupported curve"),
        }
    }
    ensure!(slots.is_empty(), "unresolved source point roles");
    Ok(result)
}
