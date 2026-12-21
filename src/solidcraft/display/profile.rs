//! One ordered closed wire of lines and circular arcs. The extrusion uses a
//! polygon, while area and bounds are measured on the underlying curves.
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, de::IgnoredAny};
use serde_json::Value;
use std::{
    collections::BTreeSet,
    f64::consts::{FRAC_PI_2, TAU},
};

type Point = [f64; 2];
const JOIN_MM: f64 = 1e-7;
const SAGITTA_MM: f64 = 0.00025;
const MAX_VERTICES: usize = 4096;

pub(super) struct Profile {
    pub polygon: String,
    pub area: f64,
    pub bounds: [Point; 2],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Sketch {
    curves: Vec<Curve>,
    points: Vec<Location>,
    constraints: Vec<Join>,
    #[serde(rename = "counters")]
    _counters: IgnoredAny,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Location {
    id: String,
    pos: Point,
    #[serde(rename = "fixed")]
    _fixed: bool,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Join {
    id: String,
    #[serde(rename = "type")]
    kind: String,
    p: usize,
    q: usize,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Curve {
    id: String,
    #[serde(rename = "type")]
    kind: String,
    construction: bool,
    a: usize,
    b: usize,
    c: Option<usize>,
    #[serde(default)]
    reversed: bool,
}
impl Curve {
    fn ends(&self) -> (usize, usize) {
        if self.reversed {
            (self.b, self.a)
        } else {
            (self.a, self.b)
        }
    }
}

fn sub([x, y]: Point, [a, b]: Point) -> Point {
    [x - a, y - b]
}
fn length([x, y]: Point) -> f64 {
    libm::hypot(x, y)
}
fn cross([x, y]: Point, [a, b]: Point) -> f64 {
    x * b - y * a
}
fn include(bounds: &mut [Point; 2], p: Point) {
    for (i, x) in p.into_iter().enumerate() {
        bounds[0][i] = bounds[0][i].min(x);
        bounds[1][i] = bounds[1][i].max(x);
    }
}

// Reject a second winding, crossing edges or a non-adjacent touch rather
// than letting a mesh viewer decide how the inside should be filled.
fn simple(vertices: &[Point]) -> Result<()> {
    let edges = vertices
        .iter()
        .copied()
        .zip(vertices.iter().copied().cycle().skip(1));
    let separates = |a: Point, b: Point, c: Point, d: Point| {
        let ab = sub(b, a);
        cross(ab, sub(c, a)) * cross(ab, sub(d, a)) > 0.
    };
    for (i, (a, b)) in edges.clone().enumerate() {
        for (j, (c, d)) in edges.clone().enumerate().skip(i + 2) {
            if (i == 0 && j + 1 == vertices.len())
                || (0..2)
                    .any(|k| a[k].min(b[k]) > c[k].max(d[k]) || c[k].min(d[k]) > a[k].max(b[k]))
            {
                continue;
            }
            ensure!(
                separates(a, b, c, d) || separates(c, d, a, b),
                "self-intersecting outline"
            );
        }
    }
    Ok(())
}

pub(super) fn closed(sketch: &Value) -> Result<Profile> {
    let Sketch {
        curves,
        points,
        constraints,
        ..
    } = Sketch::deserialize(sketch)?;
    ensure!(
        (2..=512).contains(&curves.len())
            && constraints.len() <= curves.len()
            && points.len() <= 3 * curves.len() + 1,
        "expected one bounded profile"
    );
    let mut ids = BTreeSet::new();
    for p in &points {
        ensure!(
            !p.id.is_empty()
                && ids.insert(&p.id)
                && p.pos.iter().all(|x| x.is_finite() && x.abs() <= 1e6),
            "invalid profile point"
        );
    }
    let at = |i: usize| {
        points
            .get(i)
            .map(|p| p.pos)
            .context("invalid profile point index")
    };
    let pair = |a: usize, b: usize| (a.min(b), a.max(b));
    ids.clear();
    let mut joins = BTreeSet::new();
    for join in &constraints {
        ensure!(
            !join.id.is_empty()
                && ids.insert(&join.id)
                && join.kind == "coincident"
                && join.p != join.q
                && joins.insert(pair(join.p, join.q))
                && length(sub(at(join.p)?, at(join.q)?)) <= JOIN_MM,
            "unsupported or unsatisfied profile constraint"
        );
    }
    let origin = at(curves[0].ends().0)?;
    let mut bounds = [origin; 2];
    let mut twice_area = 0.;
    let mut vertices = Vec::new();
    ids.clear();
    for (i, curve) in curves.iter().enumerate() {
        let (start, end) = curve.ends();
        let next = curves[(i + 1) % curves.len()].ends().0;
        ensure!(
            end == next || joins.remove(&pair(end, next)),
            "missing profile join"
        );
        let (a, b) = (at(start)?, at(end)?);
        ensure!(
            !curve.id.is_empty()
                && ids.insert(&curve.id)
                && !curve.construction
                && length(sub(a, b)) > JOIN_MM,
            "unsupported profile edge"
        );
        ensure!(vertices.len() < MAX_VERTICES, "profile too detailed");
        vertices.push(a);
        include(&mut bounds, a);
        include(&mut bounds, b);
        twice_area += cross(sub(a, origin), sub(b, origin));
        if curve.kind == "line" && curve.c.is_none() {
            continue;
        }
        ensure!(curve.kind == "arc", "unsupported profile curve");
        let center = at(curve.c.context("missing arc center")?)?;
        let (u, v) = (sub(a, center), sub(b, center));
        let radius = length(u);
        ensure!(
            radius > JOIN_MM && (radius - length(v)).abs() <= JOIN_MM,
            "inconsistent arc radii"
        );
        // The stored arc goes counterclockwise from a to b. Reversal
        // traverses that very arc backwards, not the complementary arc.
        let sign = if curve.reversed { -1. } else { 1. };
        // Profile vertices are committed to the generated view. Use the
        // same Rust implementation of transcendental functions on each OS.
        let angle = libm::atan2(u[1], u[0]);
        let extent = (sign * (libm::atan2(v[1], v[0]) - angle)).rem_euclid(TAU);
        ensure!(extent > 0., "empty arc");
        let sweep = sign * extent;
        twice_area += radius * radius * (sweep - libm::sin(sweep));
        let point = |t: f64| {
            [
                center[0] + radius * libm::cos(t),
                center[1] + radius * libm::sin(t),
            ]
        };
        for q in 0..4 {
            let cardinal = f64::from(q) * FRAC_PI_2;
            if (sign * (cardinal - angle)).rem_euclid(TAU) <= extent {
                include(&mut bounds, point(cardinal));
            }
        }
        // r * (1 - cos(step/2)) <= SAGITTA_MM, using a stable half-angle form.
        let step = (4. * libm::asin(libm::sqrt(SAGITTA_MM / (2. * radius)).min(1.))).min(FRAC_PI_2);
        let n = (extent / step).ceil() as usize;
        ensure!(n <= MAX_VERTICES - vertices.len() + 1, "arc too detailed");
        vertices.extend((1..n).map(|k| point(angle + sweep * k as f64 / n as f64)));
    }
    ensure!(
        joins.is_empty() && vertices.len() >= 3 && twice_area.abs() > 1e-10,
        "invalid profile loop"
    );
    simple(&vertices)?;
    Ok(Profile {
        area: twice_area.abs() * 0.5,
        bounds,
        polygon: format!("polygon(points={});", serde_json::to_string(&vertices)?),
    })
}
