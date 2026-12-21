//! Triangulate a planar trim in chart coordinates. One exterior and any number
//! of disjoint interior rings can appear in any order or winding. Keep the
//! caller's flattened point IDs, including subdivisions of straight edges.
//! A seam crossing the chart must already have been unwrapped by the caller.
use anyhow::{Context, Result, ensure};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

type Point = [f64; 2];
type Tri = [usize; 3];
type Edge = (usize, usize);
type Directed = BTreeMap<Edge, usize>;

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}
fn norm2(p: Point) -> f64 {
    p[0] * p[0] + p[1] * p[1]
}
fn cross(a: Point, b: Point) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn signed(a: Point, b: Point, c: Point) -> f64 {
    cross(sub(b, a), sub(c, a))
}

// Treat poorly resolved orientations conservatively. Points are scaled into
// a unit box. Ambiguous turns cannot create a new triangle or a diagonal.
const EPS: f64 = 32.0 * f64::EPSILON;
fn side(a: Point, b: Point, c: Point) -> i8 {
    let x = sub(b, a);
    let y = sub(c, a);
    let d = cross(x, y);
    let err = EPS * (x[0].abs() + x[1].abs() + y[0].abs() + y[1].abs());
    if d > err {
        1
    } else if d < -err {
        -1
    } else {
        0
    }
}
fn cmp(a: Point, b: Point) -> std::cmp::Ordering {
    a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1]))
}
fn edges(ids: &[usize]) -> impl Iterator<Item = Edge> + '_ {
    ids.iter().copied().zip(ids.iter().copied().cycle().skip(1))
}
fn area(ring: &[usize], ps: &[Point]) -> f64 {
    let base = ps[ring[0]];
    edges(ring).map(|(a, b)| signed(base, ps[a], ps[b])).sum()
}
fn inside(p: Point, ring: &[usize], ps: &[Point]) -> bool {
    let mut found = false;
    for (i, j) in edges(ring) {
        let (a, b) = (ps[i], ps[j]);
        if (a[1] > p[1]) != (b[1] > p[1]) && (signed(a, b, p) > 0.0) == (b[1] > a[1]) {
            found = !found;
        }
    }
    found
}
fn touch(a: Point, b: Point, c: Point, d: Point) -> bool {
    for k in 0..2 {
        if a[k].max(b[k]) + EPS < c[k].min(d[k]) || c[k].max(d[k]) + EPS < a[k].min(b[k]) {
            return false;
        }
    }
    side(a, b, c) * side(a, b, d) <= 0 && side(c, d, a) * side(c, d, b) <= 0
}
fn obstruct(a: usize, b: usize, c: usize, d: usize, ps: &[Point]) -> bool {
    if c == a || c == b || d == a || d == b {
        let share = if c == a || c == b { c } else { d };
        let lhs = ps[if share == a { b } else { a }];
        let rhs = ps[if share == c { d } else { c }];
        let (u, v) = (sub(lhs, ps[share]), sub(rhs, ps[share]));
        // Adjacent collinear edges are valid only on opposite sides.
        side(lhs, ps[share], rhs) == 0 && u[0] * v[0] + u[1] * v[1] >= 0.
    } else {
        touch(ps[a], ps[b], ps[c], ps[d])
    }
}

fn check_boundaries(rings: &[Vec<usize>], ps: &[Point]) -> Result<Vec<Edge>> {
    let mut boundary: Vec<Edge> = rings.iter().flat_map(|r| edges(r)).collect();
    let left = |(a, b): Edge| ps[a][0].min(ps[b][0]);
    boundary.sort_by(|&a, &b| left(a).total_cmp(&left(b)));
    for (i, &(a, b)) in boundary.iter().enumerate() {
        ensure!(
            norm2(sub(ps[a], ps[b])) > EPS * EPS,
            "trim edge collapsed at {a}, {b}"
        );
        let right = ps[a][0].max(ps[b][0]);
        for &(c, d) in &boundary[i + 1..] {
            if left((c, d)) > right + EPS {
                break;
            }
            ensure!(
                !obstruct(a, b, c, d, ps),
                "crossing or touching trim edges {a}–{b} and {c}–{d}"
            );
        }
    }
    for (i, hole) in rings.iter().enumerate().skip(1) {
        let p = ps[hole[0]];
        ensure!(inside(p, &rings[0], ps), "multiple exterior loops");
        for (j, other) in rings.iter().enumerate().skip(1) {
            ensure!(i == j || !inside(p, other, ps), "nested holes");
        }
    }
    Ok(boundary)
}

// A vertex can occur twice once a hole is joined. The local interior at the
// selected occurrence must face the other endpoint of a prospective bridge.
fn facing(ring: &[usize], i: usize, p: Point, ps: &[Point]) -> bool {
    let n = ring.len();
    let a = ps[ring[(i + n - 1) % n]];
    let b = ps[ring[i]];
    let c = ps[ring[(i + 1) % n]];
    let first = side(a, b, p) > 0;
    let second = side(b, c, p) > 0;
    if side(a, b, c) < 0 {
        first || second
    } else {
        first && second
    }
}

fn join(rings: &[Vec<usize>], ps: &[Point], mut barriers: Vec<Edge>) -> Result<Vec<usize>> {
    let mut ring = rings[0].clone();
    for hole in &rings[1..] {
        let h = hole[0];
        let mut choices: Vec<_> = ring
            .iter()
            .enumerate()
            .map(|(i, &v)| (i, v, norm2(sub(ps[h], ps[v]))))
            .collect();
        choices.sort_by(|a, b| a.2.total_cmp(&b.2));
        let (i, p, _) = choices
            .into_iter()
            .find(|&(i, p, _)| {
                facing(&ring, i, ps[h], ps)
                    && facing(hole, 0, ps[p], ps)
                    && !barriers.iter().any(|&(a, b)| obstruct(h, p, a, b, ps))
            })
            .context("could not bridge a trim hole without crossing a boundary")?;
        barriers.push((h, p));
        ring.splice(i + 1..i + 1, hole.iter().copied().chain([h, p]));
    }
    Ok(ring)
}

fn ear(t: Tri, ps: &[Point], axis: &[Vec<usize>; 2], active: &[usize]) -> bool {
    let [a, b, c] = t.map(|i| ps[i]);
    if side(a, b, c) <= 0 {
        return false;
    }
    let lo = [
        a[0].min(b[0]).min(c[0]) - EPS,
        a[1].min(b[1]).min(c[1]) - EPS,
    ];
    let hi = [
        a[0].max(b[0]).max(c[0]) + EPS,
        a[1].max(b[1]).max(c[1]) + EPS,
    ];
    let range = |k: usize| {
        let l = axis[k].partition_point(|&i| ps[i][k] < lo[k]);
        let r = axis[k].partition_point(|&i| ps[i][k] <= hi[k]);
        &axis[k][l..r]
    };
    let xs = range(0);
    let ys = range(1);
    let (candidates, k) = if xs.len() < ys.len() {
        (xs, 1)
    } else {
        (ys, 0)
    };
    for &i in candidates {
        let p = ps[i];
        if p[k] < lo[k] || p[k] > hi[k] || active[i] == 0 || t.contains(&i) {
            continue;
        }
        if side(a, b, p) >= 0 && side(b, c, p) >= 0 && side(c, a, p) >= 0 {
            return false;
        }
    }
    true
}
fn clip(ring: &[usize], ps: &[Point]) -> Result<Vec<Tri>> {
    let n = ring.len();
    let mut prev: Vec<_> = (0..n).map(|i| (i + n - 1) % n).collect();
    let mut next: Vec<_> = (0..n).map(|i| (i + 1) % n).collect();
    let mut active = vec![0; ps.len()];
    for &i in ring {
        active[i] += 1
    }
    let order = [0, 1].map(|k| {
        let mut ids: Vec<_> = (0..ps.len()).collect();
        ids.sort_by(|&a, &b| ps[a][k].total_cmp(&ps[b][k]));
        ids
    });
    let mut out = Vec::with_capacity(n - 2);
    // Favor short diagonals so long narrow ruled strips do not first become
    // a fan needing a quadratic number of subsequent edge flips. Positive
    // finite squared lengths in [0, 2] sort by their IEEE bit patterns.
    let priority = |at: usize, l: usize, r: usize| {
        let w = norm2(sub(ps[ring[l]], ps[ring[r]]));
        std::cmp::Reverse((w.to_bits(), at, l, r))
    };
    let mut queue = std::collections::BinaryHeap::new();
    let mut last_refill = None;
    while out.len() < n - 2 {
        if queue.is_empty() {
            // An ear previously blocked by a distant vertex can become valid.
            ensure!(last_refill != Some(out.len()), "unresolved trim polygon");
            for at in 0..n {
                if prev[at] != usize::MAX {
                    queue.push(priority(at, prev[at], next[at]));
                }
            }
            last_refill = Some(out.len());
        }
        let std::cmp::Reverse((_, at, l, r)) = queue.pop().context("missing trim ear")?;
        if prev[at] != l || next[at] != r {
            continue;
        }
        let tri = [ring[l], ring[at], ring[r]];
        if !ear(tri, ps, &order, &active) {
            continue;
        }
        out.push(tri);
        active[ring[at]] -= 1;
        prev[at] = usize::MAX;
        next[l] = r;
        prev[r] = l;
        queue.push(priority(l, prev[l], r));
        queue.push(priority(r, l, next[r]));
    }
    Ok(out)
}
fn directed(tris: &[Tri], ps: &[Point]) -> Result<Directed> {
    let mut map = Directed::new();
    for (i, t) in tris.iter().enumerate() {
        let [a, b, c] = t.map(|v| ps[v]);
        ensure!(side(a, b, c) > 0, "inverted or collapsed chart triangle");
        for e in edges(t) {
            ensure!(
                map.insert(e, i).is_none(),
                "duplicate oriented edge in trim"
            );
        }
    }
    Ok(map)
}
fn incircle(a: Point, b: Point, c: Point, d: Point) -> bool {
    let (x, y, z) = (sub(a, d), sub(b, d), sub(c, d));
    let terms = [
        norm2(x) * cross(y, z),
        norm2(y) * cross(z, x),
        norm2(z) * cross(x, y),
    ];
    let scale = norm2(x).max(norm2(y)).max(norm2(z));
    terms.iter().sum::<f64>() > 8. * EPS * scale * scale
}
fn improve(tris: &mut [Tri], ps: &[Point]) -> Result<()> {
    let mut map = directed(tris, ps)?;
    // Only edges with a reverse half-edge are interior. Original boundaries
    // stay fixed, but the temporary bridges are eligible for replacement.
    let mut work: VecDeque<_> = map
        .keys()
        .filter(|&&(a, b)| a < b && map.contains_key(&(b, a)))
        .copied()
        .collect();
    let mut budget = tris.len().saturating_mul(128);
    while let Some((a, b)) = work.pop_front() {
        let (Some(&l), Some(&r)) = (map.get(&(a, b)), map.get(&(b, a))) else {
            continue;
        };
        let third = |i: usize| tris[i].iter().copied().find(|&x| x != a && x != b).unwrap();
        let (c, d) = (third(l), third(r));
        if !incircle(ps[a], ps[b], ps[c], ps[d])
            || side(ps[c], ps[a], ps[d]) <= 0
            || side(ps[c], ps[d], ps[b]) <= 0
        {
            continue;
        }
        budget = budget.checked_sub(1).context("trim edge flip budget")?;
        ensure!(
            !map.contains_key(&(c, d)) && !map.contains_key(&(d, c)),
            "invalid alternative diagonal"
        );
        map.remove(&(a, b));
        map.remove(&(b, a));
        tris[l] = [c, a, d];
        tris[r] = [c, d, b];
        map.insert((a, d), l);
        map.insert((d, c), l);
        map.insert((b, c), r);
        map.insert((c, d), r);
        work.extend([(c, a), (a, d), (d, b), (b, c)]);
    }
    Ok(())
}

pub(super) fn triangulate(loops: &[Vec<[f64; 2]>]) -> Result<Vec<[usize; 3]>> {
    ensure!(
        !loops.is_empty() && loops.iter().all(|r| r.len() >= 3),
        "expected nonempty trim loops"
    );
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for p in loops.iter().flatten() {
        ensure!(p.iter().all(|x| x.is_finite()), "nonfinite chart point");
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let scale = (hi[0] - lo[0]).max(hi[1] - lo[1]);
    ensure!(scale.is_finite() && scale > 0.0, "invalid trim bounds");
    let mut ps = Vec::new();
    let mut rings = Vec::new();
    let mut areas = Vec::new();
    for r in loops {
        let start = ps.len();
        ps.extend(r.iter().map(|&p| sub(p, lo).map(|x| x / scale)));
        let ring: Vec<_> = (start..ps.len()).collect();
        let a = area(&ring, &ps);
        ensure!(a.abs() > EPS, "collapsed trim loop");
        areas.push(a);
        rings.push(ring);
    }
    let outer = areas
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
        .unwrap()
        .0;
    let expected = 2. * areas[outer].abs() - areas.iter().map(|a| a.abs()).sum::<f64>();
    ensure!(expected > EPS, "no material between trims");
    for (i, ring) in rings.iter_mut().enumerate() {
        if (areas[i] > 0.) != (i == outer) {
            ring.reverse()
        }
        let start = (0..ring.len())
            .min_by(|&a, &b| cmp(ps[ring[a]], ps[ring[b]]))
            .unwrap();
        ring.rotate_left(start);
    }
    rings.swap(0, outer);
    rings[1..].sort_by(|a, b| cmp(ps[a[0]], ps[b[0]]));
    let boundaries = check_boundaries(&rings, &ps)?;
    let ring = join(&rings, &ps, boundaries)?;
    let mut tris = clip(&ring, &ps)?;
    improve(&mut tris, &ps)?;

    let map = directed(&tris, &ps)?;
    let border: BTreeSet<_> = map
        .keys()
        .copied()
        .filter(|&(a, b)| !map.contains_key(&(b, a)))
        .collect();
    ensure!(
        border.len() == ps.len()
            && rings
                .iter()
                .flat_map(|ids| edges(ids))
                .all(|e| border.contains(&e)),
        "triangulation changed a trim"
    );
    let actual: f64 = tris
        .iter()
        .map(|[a, b, c]| signed(ps[*a], ps[*b], ps[*c]))
        .sum();
    ensure!(
        (actual - expected).abs() <= EPS * (ps.len() as f64 + 1.),
        "triangle and trim areas disagree"
    );
    Ok(tris)
}
