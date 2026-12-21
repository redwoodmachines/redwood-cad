//! Validate closed sketch regions before publishing an editable sweep.
//! Polygon predicates use a 1e-8 mm grid. Areas use the unsnapped coordinates.
use super::{Contour, Region};
use anyhow::{Result, ensure};
use std::f64::consts::PI;

type Point = [i64; 2];
const SCALE: f64 = 1.0e8;
const LIMIT: f64 = 1.0e7;
const GAP: f64 = 4. / SCALE;
const MIN_AREA: f64 = 1.0e-10;

fn snap(v: [f64; 2]) -> Result<Point> {
    ensure!(
        v.iter().all(|x| x.abs() <= LIMIT),
        "invalid profile coordinate"
    );
    // Even lattice coordinates make midpoints of boundary fragments exact.
    Ok(v.map(|x| (x * SCALE).round() as i64 * 2))
}

fn unsnap(p: Point) -> [f64; 2] {
    p.map(|v| v as f64 / (2. * SCALE))
}

fn edges<T: Copy>(v: &[T]) -> impl Iterator<Item = (T, T)> + '_ {
    v.iter().copied().zip(v.iter().copied().cycle().skip(1))
}

fn orient(a: Point, b: Point, c: Point) -> i128 {
    let [ab, ac] = [b, c].map(|p| [i128::from(p[0] - a[0]), i128::from(p[1] - a[1])]);
    ab[0] * ac[1] - ab[1] * ac[0]
}

fn on_segment(p: Point, a: Point, b: Point) -> bool {
    orient(a, b, p) == 0 && a.min(b) <= p && p <= a.max(b)
}

fn crosses(a: Point, b: Point, c: Point, d: Point) -> bool {
    let [s, t] = [c, d].map(|p| orient(a, b, p).signum());
    let [u, v] = [a, b].map(|p| orient(c, d, p).signum());
    s * t < 0 && u * v < 0
}

fn touches(a: Point, b: Point, c: Point, d: Point) -> bool {
    crosses(a, b, c, d)
        || on_segment(a, c, d)
        || on_segment(b, c, d)
        || on_segment(c, a, b)
        || on_segment(d, a, b)
}

#[derive(PartialEq)]
enum Side {
    Inside,
    Boundary,
    Outside,
}

fn side(poly: &[Point], p: Point) -> Side {
    let mut inside = false;
    for (a, b) in edges(poly) {
        if on_segment(p, a, b) {
            return Side::Boundary;
        }
        // Horizontal ray cast with half-open intervals to count a vertex only once.
        if (a[1] > p[1]) != (b[1] > p[1]) && (orient(a, b, p) > 0) == (b[1] > a[1]) {
            inside = !inside;
        }
    }
    if inside { Side::Inside } else { Side::Outside }
}

fn sum(terms: impl Iterator<Item = f64>) -> f64 {
    let mut total = 0.;
    let mut carry = 0.;
    for term in terms {
        let corrected = term - carry;
        let updated = total + corrected;
        carry = (updated - total) - corrected;
        total = updated;
    }
    total
}

// Each ring is simple and counterclockwise when this is called. Reject
// an interior crossing, a shared edge with both interiors on the same
// side, or any open boundary interval lying inside the other polygon.
fn boundary_clear(first: &[Point], other: &[Point]) -> bool {
    let mut split = Vec::new();
    for (a, b) in edges(first) {
        split.clear();
        split.extend([a, b]);
        for (c, d) in edges(other) {
            if crosses(a, b, c, d) {
                return false;
            }
            if orient(a, b, c) == 0
                && orient(a, b, d) == 0
                && (a < b) == (c < d)
                && a.min(b).max(c.min(d)) < a.max(b).min(c.max(d))
            {
                return false;
            }
            if on_segment(c, a, b) {
                split.push(c)
            }
        }
        split.sort_unstable();
        split.dedup();
        for pair in split.windows(2) {
            let sample = std::array::from_fn(|i| (pair[0][i] + pair[1][i]) / 2);
            if side(other, sample) == Side::Inside {
                return false;
            }
        }
    }
    true
}

fn distance_sq([x, y]: [f64; 2], [u, v]: [f64; 2]) -> f64 {
    (x - u).powi(2) + (y - v).powi(2)
}

fn clear_circle(poly: &[Point], center: [f64; 2], radius: f64) -> bool {
    edges(poly).all(|(a, b)| {
        let [a, b] = [a, b].map(unsnap);
        let [dx, dy] = [b[0] - a[0], b[1] - a[1]];
        let t =
            (((center[0] - a[0]) * dx + (center[1] - a[1]) * dy) / distance_sq(a, b)).clamp(0., 1.);
        distance_sq(center, [a[0] + t * dx, a[1] + t * dy]) > (radius + GAP).powi(2)
    })
}

enum Ring {
    Poly(Vec<Point>),
    Disk([f64; 2], f64),
}

impl Ring {
    fn make(source: &Contour) -> Result<(Self, f64)> {
        match source {
            Contour::Circle {
                center_mm,
                radius_mm,
            } => {
                snap(*center_mm)?;
                ensure!(
                    *radius_mm > GAP && *radius_mm <= LIMIT,
                    "invalid profile radius"
                );
                Ok((Self::Disk(*center_mm, *radius_mm), PI * radius_mm.powi(2)))
            }
            Contour::Polygon { vertices_mm: v } => {
                ensure!(v.len() >= 3, "polygon has fewer than three vertices");
                let mut poly = v.iter().copied().map(snap).collect::<Result<Vec<_>>>()?;
                let n = poly.len();
                for (i, (a, b)) in edges(&poly).enumerate() {
                    let c = poly[(i + 2) % n];
                    ensure!(
                        a != b && !on_segment(c, a, b) && !on_segment(a, b, c),
                        "collapsed or retraced polygon edge"
                    );
                    for (j, (c, d)) in edges(&poly).enumerate().skip(i + 2) {
                        if i == 0 && j + 1 == n {
                            continue;
                        }
                        ensure!(!touches(a, b, c, d), "self-intersecting polygon");
                    }
                }
                let signed: i128 = edges(&poly).map(|(a, b)| orient(poly[0], a, b)).sum();
                let [x, y] = v[0];
                let area = 0.5
                    * sum(edges(v).map(|([a, b], [c, d])| (a - x) * (d - y) - (b - y) * (c - x)));
                ensure!(
                    area.abs() > MIN_AREA && signed != 0 && (signed > 0) == (area > 0.),
                    "degenerate or unstable polygon area"
                );
                if signed < 0 {
                    poly.reverse();
                }
                Ok((Self::Poly(poly), area.abs()))
            }
        }
    }

    fn contains(&self, other: &Self) -> Result<bool> {
        Ok(match (self, other) {
            (Self::Disk(a, r), Self::Disk(b, s)) => distance_sq(*a, *b).sqrt() + s + GAP < *r,
            (Self::Disk(c, r), Self::Poly(p)) => p
                .iter()
                .all(|&v| distance_sq(*c, unsnap(v)) < (r - GAP).powi(2)),
            (Self::Poly(p), Self::Disk(c, r)) => {
                side(p, snap(*c)?) == Side::Inside && clear_circle(p, *c, *r)
            }
            (Self::Poly(p), Self::Poly(q)) => {
                side(p, q[0]) == Side::Inside
                    && !edges(p).any(|(a, b)| edges(q).any(|(c, d)| touches(a, b, c, d)))
            }
        })
    }

    fn separate(&self, other: &Self, allow_shared: bool) -> Result<bool> {
        Ok(match (self, other) {
            (Self::Disk(a, r), Self::Disk(b, s)) => distance_sq(*a, *b) > (r + s + GAP).powi(2),
            (Self::Disk(c, r), Self::Poly(p)) | (Self::Poly(p), Self::Disk(c, r)) => {
                side(p, snap(*c)?) == Side::Outside && clear_circle(p, *c, *r)
            }
            (Self::Poly(p), Self::Poly(q)) if allow_shared => {
                boundary_clear(p, q) && boundary_clear(q, p)
            }
            (Self::Poly(p), Self::Poly(q)) => {
                side(p, q[0]) == Side::Outside
                    && side(q, p[0]) == Side::Outside
                    && !edges(p).any(|(a, b)| edges(q).any(|(c, d)| touches(a, b, c, d)))
            }
        })
    }
}

pub(super) fn area_mm2(regions: &[Region]) -> Result<f64> {
    let mut remaining = 2048usize;
    for region in regions {
        for contour in std::iter::once(&region.outer).chain(&region.holes) {
            let cost = match contour {
                Contour::Polygon { vertices_mm } => vertices_mm.len().max(1),
                Contour::Circle { .. } => 1,
            };
            ensure!(cost <= remaining, "too many profile boundary elements");
            remaining -= cost;
        }
    }
    let mut outers = Vec::new();
    let mut areas = Vec::new();
    for region in regions {
        let (outer, outer_area) = Ring::make(&region.outer)?;
        for prior in &outers {
            ensure!(
                outer.separate(prior, true)?,
                "overlapping or nested outer profiles"
            );
        }
        let mut holes = Vec::new();
        let mut removed = Vec::new();
        for contour in &region.holes {
            let (hole, area) = Ring::make(contour)?;
            ensure!(
                outer.contains(&hole)?,
                "hole not strictly inside outer profile"
            );
            for prior in &holes {
                ensure!(hole.separate(prior, false)?, "holes touch, overlap or nest");
            }
            holes.push(hole);
            removed.push(area);
        }
        let area = outer_area - sum(removed.into_iter());
        ensure!(area > MIN_AREA, "empty material profile");
        outers.push(outer);
        areas.push(area);
    }
    ensure!(!areas.is_empty(), "missing profile");
    Ok(sum(areas.into_iter()))
}
