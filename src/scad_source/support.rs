//! Convex, coaxial faceted profiles swept over a planar hull of translations.
//!
//! The common section is R(z)P for a regular N-gon P with a vertex on +X.
//! The caller must prove common stations and orientation (rotations by multiples
//! of 360/N are harmless). Zero crossings and changing support order are
//! topology changes. Re-run support and validate the signature after edits.
use super::Dim;
use anyhow::{Result, ensure};
use std::f64::consts::TAU;

type XY = [Dim; 2];
type Vec2 = [f64; 2];
const ROUNDOFF: f64 = 128. * f64::EPSILON;

fn at(p: &XY) -> Vec2 {
    [p[0].value, p[1].value]
}

fn direction(k: usize, facets: usize) -> Vec2 {
    if (4 * k).is_multiple_of(facets) {
        return [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]][4 * k / facets % 4];
    }
    let (s, c) = libm::sincos(TAU * k as f64 / facets as f64);
    [c, s]
}

fn centres_hull(facets: usize, c: &[XY]) -> Result<Vec<usize>> {
    ensure!(
        (3..=4096).contains(&facets),
        "unsupported profile facet count"
    );
    ensure!((1..=256).contains(&c.len()), "too many or no hull centres");
    ensure!(
        c.iter().all(|p| at(p).iter().all(|v| v.abs() < 1e9)),
        "invalid hull centre"
    );
    let mut ids: Vec<usize> = (0..c.len()).collect();
    ids.sort_by(|&i, &j| at(&c[i]).partial_cmp(&at(&c[j])).unwrap());
    ids.dedup_by(|i, j| at(&c[*i]) == at(&c[*j]));
    if ids.len() < 3 {
        return Ok(ids);
    }
    // Monotone chain. A small unresolved turn could add or remove an edge.
    let mut hull: Vec<usize> = vec![];
    for reversed in [false, true] {
        let base = hull.len();
        for &i in &ids {
            let [x, y] = at(&c[i]);
            while hull.len() >= base + 2 {
                let [a, b] = at(&c[hull[hull.len() - 2]]);
                let [u, v] = at(&c[hull[hull.len() - 1]]);
                let l = (u - a) * (y - b);
                let r = (v - b) * (x - a);
                ensure!(
                    l == r || (l - r).abs() > ROUNDOFF * (l.abs() + r.abs()),
                    "uncertain hull turn"
                );
                if l > r {
                    break;
                }
                hull.pop();
            }
            hull.push(i);
        }
        hull.pop();
        if !reversed {
            ids.reverse()
        }
    }
    Ok(hull)
}

fn normal(a: &XY, b: &XY) -> Vec2 {
    let ([x, y], [u, v]) = (at(a), at(b));
    let l = libm::hypot(u - x, v - y);
    [(v - y) / l, (x - u) / l]
}

/// CCW section vertices for any positive radius R are centres[id] + R*v.
/// Start with the support immediately CCW of +X. For an exposed vertical
/// segment, this is its upper endpoint. Each direction event updates one or
/// both summands. Simultaneous events form one edge, without a collinear split.
pub fn support(facets: usize, centres: &[XY]) -> Result<Vec<(usize, Vec2)>> {
    let h = centres_hull(facets, centres)?;
    let start = *h
        .iter()
        .max_by(|&&i, &&j| at(&centres[i]).partial_cmp(&at(&centres[j])).unwrap())
        .unwrap();
    let mut events = Vec::with_capacity(h.len() + facets);
    if h.len() > 1 {
        for i in 0..h.len() {
            let j = h[(i + 1) % h.len()];
            let n = normal(&centres[h[i]], &centres[j]);
            let theta = libm::atan2(n[1], n[0]).rem_euclid(TAU);
            if theta != 0. {
                ensure!(
                    theta > ROUNDOFF && TAU - theta > ROUNDOFF,
                    "uncertain initial support direction"
                );
                events.push((theta, Some(j), None));
            }
        }
    }
    for k in 0..facets {
        let theta = TAU * (k as f64 + 0.5) / facets as f64;
        events.push((theta, None, Some((k + 1) % facets)));
    }
    events.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut id, mut k) = (start, 0);
    let mut out = vec![(id, direction(k, facets))];
    let mut i = 0;
    while i < events.len() {
        let (angle, mut next, mut dir) = events[i];
        i += 1;
        if i < events.len() && events[i].0 - angle <= ROUNDOFF {
            let (_, oth, vertex) = events[i];
            ensure!(
                next.is_some() != oth.is_some(),
                "indistinguishable consecutive hull edges"
            );
            next = next.or(oth);
            dir = dir.or(vertex);
            i += 1;
        }
        id = next.unwrap_or(id);
        k = dir.unwrap_or(k);
        if (id, k) != (start, 0) {
            out.push((id, direction(k, facets)))
        }
    }
    Ok(out)
}
