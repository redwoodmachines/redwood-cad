//! Compare the frozen, noneditable stock on the first native recompute.
//! FreeCAD can change spline parameterization, so mesh indices can change
//! while the underlying surfaces agree. This is a sampled comparison and
//! must never substitute for exact stock equality between subsequent edits.
use super::{CHORD, MAX_POINTS, Mesh, P, add, closed, cross, cyclic, dot, scale, sub};
use anyhow::{Result, ensure};
use std::collections::BTreeSet;
type T = [P; 3];
fn norm(p: P) -> f64 {
    dot(p, p)
}

fn validate(m: &Mesh) -> Result<isize> {
    ensure!(
        (4..=MAX_POINTS).contains(&m.points.len()) && (4..=2 * MAX_POINTS).contains(&m.faces.len()),
        "invalid mesh size"
    );
    let mut bounds = [m.points[0]; 2];
    let mut seen = BTreeSet::new();
    for p in &m.points {
        ensure!(
            p.iter().all(|x| x.abs() <= 1e9)
                && seen.insert(p.map(|x| if x == 0. { 0 } else { x.to_bits() })),
            "invalid mesh vertex"
        );
        for k in 0..3 {
            bounds[0][k] = bounds[0][k].min(p[k]);
            bounds[1][k] = bounds[1][k].max(p[k]);
        }
    }
    ensure!(bounds == m.bounds_mm, "stale stock bounds");
    let mut volume = 0.;
    for t in &m.faces {
        ensure!(
            t.iter().all(|&i| i < m.points.len()),
            "invalid triangle index"
        );
        let [a, b, c] = t.map(|i| sub(m.points[i], m.points[0]));
        let normal = cross(sub(b, a), sub(c, a));
        ensure!(norm(normal) > 4e-24, "degenerate stock triangle");
        volume += dot(a, normal) / 6.;
    }
    ensure!(
        volume > 0. && volume.is_finite() && (m.volume_mm3 / volume - 1.).abs() < 1e-11,
        "stale stock volume"
    );
    closed(m.points.len(), &m.faces)?;
    // A closed orientable triangle mesh has E = 3F/2. For one connected
    // shell its Euler characteristic also determines the genus.
    Ok(m.points.len() as isize - (m.faces.len() / 2) as isize)
}
fn center([a, b, c]: T) -> P {
    scale(add(a, add(b, c)), 1. / 3.)
}
fn segment(a: P, b: P) -> f64 {
    let d = sub(b, a);
    let t = (-dot(d, a) / norm(d)).clamp(0., 1.);
    norm(add(a, scale(d, t)))
}
fn distance2(p: P, t: T) -> f64 {
    let [a, b, c] = [sub(t[0], p), sub(t[1], p), sub(t[2], p)];
    let n = cross(sub(b, a), sub(c, a));
    if dot(n, cross(a, b)) >= 0. && dot(n, cross(b, c)) >= 0. && dot(n, cross(c, a)) >= 0. {
        dot(n, a).powi(2) / norm(n)
    } else {
        segment(a, b).min(segment(b, c)).min(segment(c, a))
    }
}
struct Tree {
    bounds: [P; 2],
    nodes: Option<Box<[Tree; 2]>>,
    tris: Vec<T>,
}
impl Tree {
    fn new(mut t: Vec<T>) -> Self {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in t.iter().flatten() {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        let nodes = if t.len() <= 4 {
            None
        } else {
            let e = |i: usize| {
                let mut lo = f64::INFINITY;
                let mut hi = f64::NEG_INFINITY;
                for tri in &t {
                    let c = tri[0][i] + tri[1][i] + tri[2][i];
                    lo = lo.min(c);
                    hi = hi.max(c);
                }
                hi - lo
            };
            let e = [e(0), e(1), e(2)];
            let k = if e[0] >= e[1] && e[0] >= e[2] {
                0
            } else if e[1] >= e[2] {
                1
            } else {
                2
            };
            let ctr = |tri: &T| tri[0][k] + tri[1][k] + tri[2][k];
            let mid = t.len() / 2;
            t.select_nth_unstable_by(mid, |a, b| ctr(a).total_cmp(&ctr(b)));
            let b = t.split_off(t.len() / 2);
            let a = std::mem::take(&mut t);
            Some(Box::new([Self::new(a), Self::new(b)]))
        };
        Tree {
            bounds: [lo, hi],
            nodes,
            tris: t,
        }
    }
    fn lower(&self, p: P) -> f64 {
        let d = |i: usize| {
            (self.bounds[0][i] - p[i])
                .max(p[i] - self.bounds[1][i])
                .max(0.)
        };
        norm([d(0), d(1), d(2)])
    }
    fn nearest(&self, p: P, mut best: f64, stop: f64) -> f64 {
        if let Some(children) = &self.nodes {
            let [a, b] = &**children;
            let (da, db) = (a.lower(p), b.lower(p));
            let (a, b, da, db) = if da <= db {
                (a, b, da, db)
            } else {
                (b, a, db, da)
            };
            if da < best {
                best = a.nearest(p, best, stop);
            }
            if best > stop && db < best {
                best = b.nearest(p, best, stop)
            }
        } else {
            for &t in &self.tris {
                best = best.min(distance2(p, t));
                if best <= stop {
                    break;
                }
            }
        }
        best
    }
}

fn directed(a: &Mesh, b: &Mesh) -> Result<f64> {
    let tree = Tree::new(b.faces.iter().map(|f| f.map(|i| b.points[i])).collect());
    let mut worst = 0f64;
    let mut visit = |p: P| -> Result<()> {
        // Prune nodes outside the admissible radius. A miss must still fail.
        let d = tree.nearest(p, 2. * CHORD * CHORD, worst);
        ensure!(
            d <= CHORD * CHORD,
            "sample deviates from frozen surface by more than {CHORD} mm"
        );
        worst = worst.max(d);
        Ok(())
    };
    for (i, &p) in a.points.iter().enumerate() {
        if b.points.get(i) != Some(&p) {
            visit(p)?;
        }
    }
    for t in &a.faces {
        if t.iter().all(|&i| b.points.get(i) == Some(&a.points[i]))
            && b.faces.binary_search(t).is_ok()
        {
            // The whole triangle is already part of the target surface.
            continue;
        }
        visit(center(t.map(|i| a.points[i])))?;
        for (i, j) in cyclic(t) {
            // Every closed edge occurs in both directions, so visit once.
            if i < j {
                visit(scale(add(a.points[i], a.points[j]), 0.5))?;
            }
        }
    }
    Ok(worst.sqrt())
}

/// Maximum symmetric distance in mm over vertices, unique edge midpoints,
/// and facet centroids. Reject changed envelopes, genus, or volume (>1 ppm).
pub(in super::super) fn authored_residual(a: &Mesh, b: &Mesh) -> Result<f64> {
    bounded(a, b, 1.)
}

pub(super) fn bounded(a: &Mesh, b: &Mesh, limit_ppm: f64) -> Result<f64> {
    ensure!(
        !a.body.is_empty() && a.body == b.body && a.bounds_mm == b.bounds_mm,
        "changed stock identity or bounds"
    );
    ensure!(validate(a)? == validate(b)?, "changed stock topology");
    ensure!(
        (b.volume_mm3 / a.volume_mm3 - 1.).abs() <= limit_ppm * 1e-6,
        "frozen body volume changed by over {limit_ppm} ppm"
    );
    if a == b {
        return Ok(0.);
    }
    Ok(directed(a, b)?.max(directed(b, a)?))
}
