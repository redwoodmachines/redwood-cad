//! Bounded planar offset for one simple ring in millimeters.
//!
//! OpenSCAD computes an arc sagitta from the requested circle resolution.
//! Its polygon backend walks the angular increment from the entering edge
//! normal, leaving a shorter final chord. Subsequent offsets see those actual
//! chords. A planar arrangement here removes folds by positive winding.
//!
//! Behavioral references, no native code or runtime dependencies
//! https://github.com/openscad/openscad/blob/cbcbbdaf319be4c0d27c85cf5dd2285dd9afeb85/src/geometry/GeometryEvaluator.cc#L614-L626
//! https://github.com/openscad/openscad/blob/cbcbbdaf319be4c0d27c85cf5dd2285dd9afeb85/src/geometry/ClipperUtils.h#L12-L15
//! https://github.com/openscad/openscad/blob/cbcbbdaf319be4c0d27c85cf5dd2285dd9afeb85/src/geometry/ClipperUtils.cc#L185-L210
//! https://github.com/PolyClipping/Clipper2/blob/Clipper2_2.0.1/CPP/Clipper2Lib/src/clipper.offset.cpp
use std::{collections::BTreeMap, f64::consts::TAU};

type Point = [f64; 2];
type Vertex = [i64; 2];
type Checked<T> = Result<T, &'static str>;
// Eight decimal digits correspond to 27 bits on the planar integer grid.
const SCALE: f64 = (1u64 << 27) as f64;
const EDGE_LIMIT: usize = 2048;
const CROSSING_LIMIT: usize = 65_536;

fn sub([x, y]: Vertex, [u, v]: Vertex) -> Vertex {
    [x - u, y - v]
}
fn det([x, y]: Vertex, [u, v]: Vertex) -> i128 {
    x as i128 * v as i128 - y as i128 * u as i128
}
fn dot([x, y]: Vertex, [u, v]: Vertex) -> i128 {
    x as i128 * u as i128 + y as i128 * v as i128
}
fn edges(path: &[Vertex]) -> impl Iterator<Item = (Vertex, Vertex)> + '_ {
    path.iter()
        .copied()
        .zip(path.iter().copied().cycle().skip(1))
}

/// Short edges of a tessellated arc intersect only a small part of the
/// outline. Sort them on Y once and skip blocks outside a crossing or ray.
/// Keep original edge IDs: integer rounding uses the earlier segment first.
struct Bands {
    by_y: Vec<(i64, i64, usize)>,
    tops: Vec<i64>,
}

impl Bands {
    const BLOCK: usize = 16;
    fn new(path: &[Vertex]) -> Self {
        let mut by_y: Vec<_> = edges(path)
            .enumerate()
            .map(|(i, (a, b))| (a[1].min(b[1]), a[1].max(b[1]), i))
            .collect();
        by_y.sort_unstable();
        let tops = by_y
            .chunks(Self::BLOCK)
            .map(|rows| rows.iter().map(|r| r.1).max().unwrap())
            .collect();
        Self { by_y, tops }
    }

    fn overlap(&self, y: i64, z: i64) -> impl Iterator<Item = usize> {
        let (lo, hi) = (y.min(z), y.max(z));
        self.by_y
            .chunks(Self::BLOCK)
            .zip(&self.tops)
            .take_while(move |(rows, _)| rows[0].0 <= hi)
            .filter(move |(_, top)| **top >= lo)
            .flat_map(|(rows, _)| rows)
            .filter_map(move |&(u, v, i)| (u <= hi && v >= lo).then_some(i))
    }
}

/// Remove only grid-level noise. Backtracking, touching and intersecting
/// contours are not an admissible source ring.
fn simple(mut p: Vec<Vertex>) -> Checked<Vec<Vertex>> {
    p.dedup();
    if p.len() >= 2 && p.first() == p.last() {
        p.pop();
    }
    let mut i = 0;
    while i < p.len() && p.len() >= 3 {
        let n = p.len();
        let (a, b, c) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
        let ac = sub(c, a);
        if (det(sub(b, a), ac) as f64).abs() <= 1.1415 * (dot(ac, ac) as f64).sqrt() {
            if dot(sub(b, a), sub(c, b)) <= 0 {
                return Err("reversing profile edge");
            }
            p.remove(i);
            i = 0;
        } else {
            i += 1;
        }
    }
    if p.len() < 3 {
        return Err("collapsed profile");
    }
    if edges(&p).map(|(a, b)| det(a, b)).sum::<i128>() < 0 {
        p.reverse();
    }
    let bands = Bands::new(&p);
    for (i, (a, b)) in edges(&p).enumerate() {
        for j in bands.overlap(a[1], b[1]) {
            if j < i + 2 || i == 0 && j + 1 == p.len() {
                continue;
            }
            if crossing(a, b, p[j], p[(j + 1) % p.len()])?.is_some() {
                return Err("self-intersecting profile");
            }
        }
    }
    Ok(p)
}

/// Parameters of the same crossing on both directed edges. Endpoint
/// contacts and overlapping segments are outside this single-loop subset.
fn crossing(a: Vertex, b: Vertex, c: Vertex, d: Vertex) -> Checked<Option<(f64, f64)>> {
    if (0..2).any(|k| a[k].max(b[k]) < c[k].min(d[k]) || c[k].max(d[k]) < a[k].min(b[k])) {
        return Ok(None);
    }
    let (u, v, r) = (sub(b, a), sub(d, c), sub(c, a));
    let den = det(u, v);
    let (x, y) = (det(r, v), det(r, u));
    if den == 0 {
        return if y == 0 {
            Err("overlapping profile edges")
        } else {
            Ok(None)
        };
    }
    let interval = den.min(0)..=den.max(0);
    if !interval.contains(&x) || !interval.contains(&y) {
        return Ok(None);
    }
    if x == 0 || y == 0 || x == den || y == den {
        return Err("ambiguous profile contact");
    }
    Ok(Some((x as f64 / den as f64, y as f64 / den as f64)))
}

fn displaced(profile: &[Vertex], distance: f64, facets: usize) -> Checked<Vec<Vertex>> {
    let step = TAU / facets as f64;
    let (sin, cos) = libm::sincos(step.copysign(distance));
    let normals: Vec<_> = edges(profile)
        .map(|(a, b)| {
            let [x, y] = sub(b, a).map(|x| x as f64);
            let k = distance / (x * x + y * y).sqrt();
            [y * k, -x * k]
        })
        .collect();
    let mut path = Vec::new();
    let mut push = |v| -> Checked<()> {
        if path.last() != Some(&v) {
            if path.len() >= EDGE_LIMIT {
                return Err("offset segment budget exceeded");
            }
            path.push(v);
        }
        Ok(())
    };
    for (i, &v) in profile.iter().enumerate() {
        let add = |[x, y]: Point| {
            [
                (v[0] as f64 + x).round() as i64,
                (v[1] as f64 + y).round() as i64,
            ]
        };
        let [mut x, mut y] = normals[(i + profile.len() - 1) % profile.len()];
        let [u, w] = normals[i];
        let turn = libm::atan2(x * w - y * u, x * u + y * w);
        if libm::cos(turn) <= -0.999 {
            return Err("near-reversing profile edge");
        }
        push(add([x, y]))?;
        if turn * distance < 0. {
            // A reflex corner contributes a fold. The boundary operation
            // chooses its visible branches after all offsets are present.
            push(v)?;
        } else {
            for _ in 1..(turn.abs() / step).ceil() as usize {
                (x, y) = (x * cos - y * sin, x * sin + y * cos);
                push(add([x, y]))?;
            }
        }
        push(add([u, w]))?;
    }
    if path.first() == path.last() {
        path.pop();
    }
    Ok(path)
}

/// Winding immediately to the right of edge i. Excluding the current edge
/// from a +X ray gives the winding just east of the point, or just above it
/// for a horizontal edge (a half-open Y test counts the lower endpoint).
/// Subtract one if that side is left of i. No epsilon is needed.
fn right_winding(path: &[Vertex], bands: &Bands, i: usize, t: f64) -> i32 {
    // Choose a rational point in the widest interval. Its width is at
    // least 1 / EDGE_LIMIT. With this denominator and our coordinate
    // bounds, exact scaled determinants fit comfortably within i128.
    const DEN: i128 = 1 << 24;
    let a = path[i];
    let dir = sub(path[(i + 1) % path.len()], a);
    let numerator = (t * DEN as f64).round() as i128;
    let origin = a[1] as i128 * DEN + dir[1] as i128 * numerator;
    let y = origin.div_euclid(DEN) as i64;
    let mut winding = -i32::from(dir[1] < 0 || dir[1] == 0 && dir[0] > 0);
    for j in bands.overlap(y, y) {
        if j == i {
            continue;
        }
        let (p, q) = (path[j], path[(j + 1) % path.len()]);
        let start = p[1] as i128 * DEN > origin;
        let end = q[1] as i128 * DEN > origin;
        if start == end {
            continue;
        }
        let side = det(sub(p, a), sub(q, p)) * DEN - det(dir, sub(q, p)) * numerator;
        if end && side > 0 {
            winding += 1;
        }
        if start && side < 0 {
            winding -= 1;
        }
    }
    winding
}

fn boundary(path: &[Vertex]) -> Checked<Vec<Vertex>> {
    let n = path.len();
    if n < 3 {
        return Err("collapsed offset");
    }
    let mut cuts: Vec<_> = edges(path)
        .map(|(a, b)| vec![(0f64, a, 0), (1., b, 0)])
        .collect();
    let mut crossings = 0;
    let bands = Bands::new(path);
    for (i, (a, b)) in edges(path).enumerate() {
        for j in bands.overlap(a[1], b[1]) {
            if j < i + 2 || i == 0 && j + 1 == n {
                continue;
            }
            let (c, d) = (path[j], path[(j + 1) % n]);
            if let Some((s, t)) = crossing(a, b, c, d)? {
                crossings += 1;
                if crossings > CROSSING_LIMIT {
                    return Err("offset arrangement budget exceeded");
                }
                // Clip intersections are truncated to the signed grid.
                let q = std::array::from_fn(|k| (a[k] as f64 + s * (b[k] - a[k]) as f64) as i64);
                let delta = det(sub(d, c), sub(b, a)).signum() as i32;
                cuts[i].push((s, q, delta));
                cuts[j].push((t, q, -delta));
            }
        }
    }
    let mut next = BTreeMap::new();
    for (i, mut intervals) in cuts.into_iter().enumerate() {
        intervals.sort_unstable_by(|p, q| p.0.total_cmp(&q.0));
        // Measure the winding once in the widest interval. Sweep along
        // the edge, changing it by one at each directed crossing.
        let k = intervals
            .windows(2)
            .enumerate()
            .max_by(|(_, a), (_, b)| (a[1].0 - a[0].0).total_cmp(&(b[1].0 - b[0].0)))
            .unwrap()
            .0;
        let t = 0.5 * (intervals[k].0 + intervals[k + 1].0);
        let mut winding =
            right_winding(path, &bands, i, t) - intervals[..=k].iter().map(|c| c.2).sum::<i32>();
        for pair in intervals.windows(2) {
            let ((_, a, change), (_, b, _)) = (pair[0], pair[1]);
            winding += change;
            // Left winding is right + 1. Keep only a transition into positive fill.
            if a == b || winding != 0 {
                continue;
            }
            if next.len() >= EDGE_LIMIT {
                return Err("offset boundary budget exceeded");
            }
            if next.insert(a, b).is_some() {
                return Err("branching offset boundary");
            }
        }
    }
    let &start = next.keys().next().ok_or("empty offset")?;
    let mut ring = Vec::new();
    let mut at = start;
    loop {
        ring.push(at);
        at = next.remove(&at).ok_or("open offset boundary")?;
        if at == start {
            break;
        }
    }
    if !next.is_empty() {
        return Err("offset splits the ring or creates holes");
    }
    simple(ring)
}

/// Positive radius grows the solid. A negative radius shrinks it. Each
/// intermediate ring is quantized independently, just as in nested calls.
/// The caller supplies an explicit whole-circle segment count, and must
/// budget repeated invocations. Only a single simple ring is returned.
pub fn round_offset(
    input: &[[f64; 2]],
    radius: f64,
    facets: usize,
) -> Result<Vec<[f64; 2]>, &'static str> {
    if !(3..=EDGE_LIMIT).contains(&input.len()) || !(3..=4096).contains(&facets) {
        return Err("unsupported profile size or resolution");
    }
    if !(1e-5..=1e4).contains(&radius.abs())
        || input
            .iter()
            .flatten()
            .any(|x| !x.is_finite() || x.abs() > 1e4)
    {
        return Err("offset or profile outside grid bounds");
    }
    let path = simple(
        input
            .iter()
            .map(|p| p.map(|x| (x * SCALE).round() as i64))
            .collect(),
    )?;
    let raw = displaced(&path, radius * SCALE, facets)?;
    let ring = boundary(&raw)?;
    Ok(ring.iter().map(|v| v.map(|x| x as f64 / SCALE)).collect())
}
