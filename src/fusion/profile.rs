//! Freeze solved sketch-region boundaries. Geometry is in sketch millimetres.
//! A native face or an unclosed selection cannot supply a sketch profile.
use super::{Contour, Region};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

#[path = "profile_area.rs"]
mod validation;

pub(super) fn area_mm2(r: &[Region]) -> Result<f64> {
    validation::area_mm2(r)
}

type Point = [f64; 2];
const EPS: f64 = 1e-8;
// cadmpeg_ir design::regions uses a kernel linear tolerance of 1e-5 mm.
// A profile may end slightly short or long at a shared support crossing.
const CUT_MM: f64 = 1e-5;
const CAP: usize = 2048;

fn point(p: &Value) -> Result<Point> {
    let val = |key: &str| {
        p[key]
            .as_f64()
            .filter(|n| n.abs() <= 1e7)
            .context("invalid sketch coordinate")
    };
    Ok([val("u")?, val("v")?])
}

fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[derive(Clone, Copy)]
struct Edge<'a> {
    entity: &'a str,
    ends: [Point; 2],
    reversed: Option<bool>,
    part: usize,
    count: usize,
    circle: Option<(Point, f64)>,
}
impl Edge<'_> {
    fn oriented(self, backwards: bool) -> [Point; 2] {
        if backwards {
            [self.ends[1], self.ends[0]]
        } else {
            self.ends
        }
    }
}

fn read_edge<'a>(item: &'a Value, entities: &BTreeMap<&str, &Value>) -> Result<Edge<'a>> {
    let entity = item["entity"].as_str().context("missing boundary entity")?;
    let record = entities
        .get(entity)
        .context("entity outside selected sketch")?;
    ensure!(
        record["construction"] == false && record["centerline"] != true,
        "construction only"
    );
    let d = &record["definition"];
    let geometry = match d["kind"].as_str() {
        Some("free") => &d["value"],
        Some("defined") => &d["value"]["solved"],
        _ => bail!("unsolved sketch entity"),
    };
    let value = &geometry["value"];
    let reversed = item
        .get("reversed")
        .map(|r| r.as_bool().context("invalid orientation"))
        .transpose()?;
    let cut = item
        .get("fragment")
        .map(|f| -> Result<_> {
            let count = f["count"].as_u64().context("unknown fragment count")?;
            let part = f["index"].as_u64().context("missing fragment index")?;
            ensure!(part < count && count <= CAP as u64, "invalid fragment");
            let ends = f["ends"].as_array().context("fragment has no endpoints")?;
            ensure!(ends.len() == 2, "expected two fragment ends");
            Ok((
                part as usize,
                count as usize,
                [point(&ends[0])?, point(&ends[1])?],
            ))
        })
        .transpose()?;
    let (part, count, ends, circle) = match geometry["kind"].as_str() {
        Some("line") => {
            let start = point(&value["start"])?;
            let end = point(&value["end"])?;
            let len = distance(start, end);
            ensure!(len > EPS, "degenerate line");
            let (part, count, ends) = cut.unwrap_or((0, 1, [start, end]));
            let x = (end[0] - start[0]) / len;
            let y = (end[1] - start[1]) / len;
            let projection = |p: Point| -> Result<_> {
                let (u, v) = (p[0] - start[0], p[1] - start[1]);
                ensure!((u * y - v * x).abs() <= EPS, "fragment off source line");
                Ok(u * x + v * y)
            };
            let (a, b) = (projection(ends[0])?, projection(ends[1])?);
            ensure!(
                a >= -EPS && b <= len + EPS && b - a > EPS,
                "invalid oriented fragment"
            );
            (part, count, ends, None)
        }
        Some("circle") => {
            let center = point(&value["center"])?;
            let radius = value["radius"]
                .as_f64()
                .filter(|r| *r > EPS && *r <= 1e7)
                .context("invalid circle radius")?;
            let witness = [center[0] + radius, center[1]];
            let (part, count, ends) = cut.unwrap_or((0, 1, [witness; 2]));
            ensure!(
                ends.iter()
                    .all(|p| (distance(*p, center) - radius).abs() <= EPS),
                "fragment off source circle"
            );
            ensure!(count == 1 || distance(ends[0], ends[1]) > EPS, "empty arc");
            (part, count, ends, Some((center, radius)))
        }
        _ => bail!("unsupported sketch geometry"),
    };
    Ok(Edge {
        entity,
        ends,
        reversed,
        part,
        count,
        circle,
    })
}

fn difference(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

fn det(a: Point, b: Point) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

// Recover a unique intersection of two straight supports. Reject parallel
// gaps, large extrapolations and intersections that would reverse a piece.
fn corner([a, b]: [Point; 2], [c, d]: [Point; 2]) -> Option<Point> {
    if distance(b, c) <= EPS {
        return Some(c);
    }
    let dir = difference(b, a);
    let next = difference(d, c);
    let cross = det(dir, next);
    if cross.abs() < 1e-12 * distance(a, b) * distance(c, d) {
        return None;
    }
    let rel = difference(c, b);
    let offset = det(rel, next) / cross;
    let exit = det(rel, dir) / cross;
    let p = [b[0] + offset * dir[0], b[1] + offset * dir[1]];
    (offset > -1. && exit < 1. && distance(b, p) <= CUT_MM && distance(c, p) <= CUT_MM).then_some(p)
}

// Walk only the supplied ring in its source order. Unknown directions can
// only follow from a unique adjacent endpoint.
fn chain(edges: &[Edge<'_>], reverse: bool) -> Option<Vec<Point>> {
    let start = edges[0].oriented(reverse);
    let mut prev = start;
    let mut vertices = vec![start[0]];
    let mut segments = vec![start];
    for &edge in &edges[1..] {
        let [a, b] = edge.ends;
        let reverse = match edge.reversed {
            Some(reverse) => reverse,
            None => match (corner(prev, [a, b]), corner(prev, [b, a])) {
                (Some(_), None) => false,
                (None, Some(_)) => true,
                _ => return None,
            },
        };
        let current = edge.oriented(reverse);
        vertices.push(corner(prev, current)?);
        segments.push(current);
        prev = current;
    }
    vertices[0] = corner(prev, start)?;
    for (i, [a, b]) in segments.into_iter().enumerate() {
        let [x, y] = difference(b, a);
        let [u, v] = difference(vertices[(i + 1) % vertices.len()], vertices[i]);
        if x * u + y * v <= 0. {
            return None;
        }
    }
    Some(vertices)
}

fn contour(edges: &[Edge<'_>]) -> Result<Contour> {
    if let [edge] = edges
        && let Some((center_mm, radius_mm)) = edge.circle
        && edge.count == 1
    {
        ensure!(
            distance(edge.ends[0], edge.ends[1]) <= EPS,
            "incomplete circle"
        );
        return Ok(Contour::Circle {
            center_mm,
            radius_mm,
        });
    }
    ensure!(
        edges.len() >= 3 && edges.iter().all(|e| e.circle.is_none()),
        "open curve or partial arc"
    );
    let vertices_mm = match edges[0].reversed {
        Some(reverse) => chain(edges, reverse),
        None => match (chain(edges, false), chain(edges, true)) {
            (Some(v), None) | (None, Some(v)) => Some(v),
            _ => None,
        },
    }
    .context("ambiguous or discontinuous boundary")?;
    Ok(Contour::Polygon { vertices_mm })
}

// A circle split by construction of other profiles can appear as a series
// of arcs in different selected cells. Keep it analytic only if all interior
// seams cancel and the residual fragments traverse a complete circle once.
fn circular_union(raw: &[Vec<Vec<Edge<'_>>>]) -> Result<Vec<Region>> {
    let mut lines = BTreeMap::<_, Vec<_>>::new();
    let mut circles = BTreeMap::<_, Vec<_>>::new();
    for region in raw {
        let [ring] = region.as_slice() else {
            bail!("nested arc partitions")
        };
        ensure!(
            ring.iter().any(|e| e.circle.is_some()),
            "unrelated straight profile"
        );
        for (i, &edge) in ring.iter().enumerate() {
            let next = ring[(i + 1) % ring.len()];
            let end = edge.oriented(edge.reversed.context("unoriented arc cell")?)[1];
            let start = next.oriented(next.reversed.context("unoriented arc cell")?)[0];
            ensure!(distance(end, start) <= EPS, "discontinuous arc cell");
            if edge.circle.is_some() {
                circles.entry(edge.entity).or_default().push(edge);
            } else {
                lines
                    .entry((edge.entity, edge.part, edge.count))
                    .or_default()
                    .push(edge);
            }
        }
    }
    for uses in lines.values() {
        let [a, b] = uses.as_slice() else {
            bail!("uncancelled straight boundary alongside arcs")
        };
        ensure!(
            a.reversed != b.reversed
                && distance(a.ends[0], b.ends[0]) <= EPS
                && distance(a.ends[1], b.ends[1]) <= EPS,
            "inconsistent shared boundary"
        );
    }
    let mut outer = None;
    let mut holes = vec![];
    for arcs in circles.values_mut() {
        arcs.sort_by_key(|e| e.part);
        let (center_mm, radius_mm) = arcs[0].circle.context("missing circle")?;
        let hole = arcs[0].reversed.context("unoriented circle")?;
        let mut angle = 0.;
        for (i, arc) in arcs.iter().enumerate() {
            ensure!(
                arc.part == i && arc.count == arcs.len() && arc.reversed == Some(hole),
                "incomplete, duplicated or inconsistently oriented circle"
            );
            let [start, end] = arc.ends;
            ensure!(
                distance(end, arcs[(i + 1) % arcs.len()].ends[0]) <= EPS,
                "nonconsecutive arcs"
            );
            let theta = |p: Point| (p[1] - center_mm[1]).atan2(p[0] - center_mm[0]);
            angle += if arcs.len() == 1 {
                TAU
            } else {
                (theta(end) - theta(start)).rem_euclid(TAU)
            };
        }
        ensure!(
            (angle - TAU).abs() <= 1e-8,
            "circle does not wind exactly once"
        );
        let circle = Contour::Circle {
            center_mm,
            radius_mm,
        };
        if hole {
            holes.push(circle)
        } else {
            ensure!(
                outer.replace(circle).is_none(),
                "multiple circular exteriors"
            );
        }
    }
    Ok(vec![Region {
        outer: outer.context("missing circular exterior")?,
        holes,
    }])
}

pub(super) fn regions(design: &Value, feature: &Value) -> Result<(String, Vec<Region>)> {
    let profile = &feature["definition"]["operation"]["value"]["profile"];
    ensure!(
        profile["at"]["kind"] == "input" && profile["picks"]["kind"] == "named",
        "expected explicit input profiles"
    );
    let picks = profile["picks"]["value"]
        .as_array()
        .filter(|p| !p.is_empty() && p.len() <= CAP)
        .context("invalid region count")?;
    let sketch = picks[0]["target"]["value"]["sketch"]
        .as_str()
        .context("missing authored sketch profile")?;
    let mut entities = BTreeMap::new();
    for entity in design["sketch_entities"]
        .as_array()
        .context("missing sketch entities")?
    {
        if entity["sketch"] == sketch {
            let id = entity["id"].as_str().context("missing sketch entity id")?;
            ensure!(
                entities.insert(id, entity).is_none(),
                "duplicate sketch entity"
            );
        }
    }
    let mut size = 0;
    let mut raw = Vec::new();
    for pick in picks {
        let t = &pick["target"];
        ensure!(
            t["kind"] == "sketch_region" && t["value"]["sketch"] == sketch,
            "mixed sketch profiles"
        );
        let region = &t["value"]["region"];
        let mut rings = vec![];
        let holes = region["holes"].as_array().context("missing holes list")?;
        for ring in std::iter::once(&region["outer"]).chain(holes) {
            let uses = ring.as_array().context("invalid boundary")?;
            size += uses.len();
            ensure!(!uses.is_empty() && size <= CAP, "unsupported boundary size");
            rings.push(
                uses.iter()
                    .map(|e| read_edge(e, &entities))
                    .collect::<Result<Vec<_>>>()?,
            );
        }
        raw.push(rings);
    }
    let fragmented = raw
        .iter()
        .flatten()
        .flatten()
        .any(|e| e.circle.is_some() && e.count > 1);
    let output = if fragmented {
        circular_union(&raw)?
    } else {
        raw.iter()
            .map(|rings| {
                Ok(Region {
                    outer: contour(&rings[0])?,
                    holes: rings[1..]
                        .iter()
                        .map(|ring| contour(ring))
                        .collect::<Result<Vec<_>>>()?,
                })
            })
            .collect::<Result<Vec<_>>>()?
    };
    area_mm2(&output)?;
    Ok((sketch.to_owned(), output))
}
