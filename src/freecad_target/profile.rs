//! Fixed, simple XY rings for a native +Z extrusion. The first point is
//! implicit at closure. Preserve every authored index, including the seam.
use anyhow::{Result, ensure};

type Point = [f64; 2];

const MAX_VERTICES: usize = 4096;
const LINEAR_TOLERANCE_MM: f64 = 1e-7;

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}
fn cross(a: Point, b: Point) -> f64 {
    a[0].mul_add(b[1], -a[1] * b[0])
}

struct Edge {
    a: Point,
    b: Point,
    delta: Point,
    len: f64,
}
impl Edge {
    // Either line normal can be a separating axis. A strict offset is needed
    // at both endpoints to rule out a crossing, shared point or near contact.
    fn excludes(&self, other: &Self, tol: f64) -> bool {
        let a = cross(self.delta, sub(other.a, self.a));
        let b = cross(self.delta, sub(other.b, self.a));
        let margin = self.len * tol;
        a.min(b) > margin || a.max(b) < -margin
    }
    fn separated(&self, other: &Self, tol: f64) -> bool {
        // The axis tests also separate disjoint collinear edges.
        for k in 0..2 {
            if self.a[k].max(self.b[k]) + tol < other.a[k].min(other.b[k])
                || other.a[k].max(other.b[k]) + tol < self.a[k].min(self.b[k])
            {
                return true;
            }
        }
        self.excludes(other, tol) || other.excludes(self, tol)
    }
}

pub(super) fn check(vertices: &[[f64; 2]]) -> Result<()> {
    area_perimeter(vertices).map(|_| ())
}

/// Return area in mm² and perimeter in mm. Reject ambiguous or unsupported
/// geometry rather than snapping, sorting, reversing, or removing vertices.
pub(super) fn area_perimeter(vertices: &[[f64; 2]]) -> Result<(f64, f64)> {
    let n = vertices.len();
    ensure!(
        (3..=MAX_VERTICES).contains(&n),
        "unsupported polygon vertex count {n}"
    );
    let mut magnitude: f64 = 0.;
    for (i, v) in vertices.iter().enumerate() {
        for x in v {
            ensure!(
                x.is_finite() && x.abs() < 1e8,
                "invalid polygon coordinate at {i}"
            );
            magnitude = magnitude.max(x.abs());
        }
    }
    // Allow for finite precision in subtracting large absolute coordinates.
    let tol = LINEAR_TOLERANCE_MM + 64. * f64::EPSILON * magnitude;
    let mut edges = Vec::with_capacity(n);
    let origin = vertices[0];
    let (mut twice_area, mut correction, mut perimeter) = (0., 0., 0.);
    for (i, &a) in vertices.iter().enumerate() {
        let b = vertices[(i + 1) % n];
        let delta = sub(b, a);
        let len = libm::hypot(delta[0], delta[1]);
        ensure!(len > tol, "collapsed polygon edge {i}");
        edges.push(Edge { a, b, delta, len });
        // Translate to the first vertex and compensate signed fan terms.
        let term = cross(sub(a, origin), sub(b, origin)) - correction;
        let sum = twice_area + term;
        correction = (sum - twice_area) - term;
        twice_area = sum;
        perimeter += len;
    }
    ensure!(
        twice_area > tol * perimeter,
        "polygon requires a definite counterclockwise winding"
    );
    for (i, e) in edges.iter().enumerate() {
        let next = &edges[(i + 1) % n];
        ensure!(
            cross(e.delta, next.delta).abs() > tol * e.len.max(next.len),
            "ambiguous turn following polygon edge {i}"
        );
        // Consecutive edges intentionally share exactly one endpoint.
        for (j, other) in edges.iter().enumerate().skip(i + 2) {
            if i == 0 && j + 1 == n {
                continue;
            }
            ensure!(
                e.separated(other, tol),
                "polygon edges {i} and {j} intersect or touch within tolerance"
            );
        }
    }
    Ok((twice_area * 0.5, perimeter))
}
