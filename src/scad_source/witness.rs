//! Directed boundary diagnostic for a published mesh in the same frame.
//! A sampled agreement cannot rule out a missing feature or an extra solid.
use super::tree::{Csg, Dim, Node, Sweep};
use crate::{digest, mesh::stl_triangles, model::Point};
use anyhow::{Result, ensure};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

const OFFSET_MM: f64 = 0.005;
const MAX_NODE_VISITS: usize = 100_000_000;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoundaryReport {
    pub source_sha256: String,
    pub stl_sha256: String,
    pub offset_mm: f64,
    pub triangles: usize,
    pub congruent: usize,
    pub reversed: usize,
    pub same_side: usize,
    pub degenerate: usize,
    pub area_mm2: f64,
    pub congruent_area_fraction: f64,
    pub reversed_area_fraction: f64,
    pub same_side_area_fraction: f64,
}

fn bounded(x: f64) -> bool {
    x.is_finite() && x.abs() <= 1e9
}

#[derive(Clone, Copy)]
struct Bounds {
    lo: Point,
    hi: Point,
}

impl Bounds {
    fn cover(mut self, other: Self) -> Self {
        for i in 0..3 {
            self.lo[i] = self.lo[i].min(other.lo[i]);
            self.hi[i] = self.hi[i].max(other.hi[i]);
        }
        self
    }

    // Pad the broad phase only. Numeric roundoff near a transformed face
    // may cause extra tests but must never trim a narrow-phase primitive.
    fn padded(mut self) -> Self {
        for i in 0..3 {
            let delta = 128. * f64::EPSILON * (1. + self.lo[i].abs().max(self.hi[i].abs()));
            self.lo[i] -= delta;
            self.hi[i] += delta;
        }
        self
    }

    fn transformed(self, apply: impl Fn(Point) -> Point) -> Self {
        let mut out = Self {
            lo: [f64::INFINITY; 3],
            hi: [f64::NEG_INFINITY; 3],
        };
        for mask in 0..8 {
            let point = apply(std::array::from_fn(|i| {
                if mask & (1 << i) == 0 {
                    self.lo[i]
                } else {
                    self.hi[i]
                }
            }));
            out = out.cover(Self {
                lo: point,
                hi: point,
            });
        }
        out.padded()
    }

    fn contains(self, p: Point) -> bool {
        (0..3).all(|i| p[i] >= self.lo[i] && p[i] <= self.hi[i])
    }
}

type Angles = [(f64, f64); 3];

fn rotate(mut p: Point, axes: Angles, inverse: bool) -> Point {
    // For membership, undo Z, Y and X. For the bounds, apply X, Y and Z.
    for step in 0..3 {
        let axis = if inverse { 2 - step } else { step };
        let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
        let (s, c) = axes[axis];
        let s = if inverse { s } else { -s };
        (p[i], p[j]) = (c * p[i] + s * p[j], c * p[j] - s * p[i]);
    }
    p
}

type XY = [f64; 2];
type Edge = [XY; 2];
const BLOCK: usize = 8;

fn charge(left: &mut usize, n: usize) -> Result<()> {
    ensure!(*left >= n, "mesh and CSG exceed boundary sampling budget");
    *left -= n;
    Ok(())
}

fn side(a: XY, b: XY, p: XY) -> f64 {
    let l = (b[0] - a[0]) * (p[1] - a[1]);
    let r = (b[1] - a[1]) * (p[0] - a[0]);
    // Treat unresolved turns as collinear. In the simplicity check this
    // prevents accepting a crossing based on a vanishing determinant.
    if (l - r).abs() <= 32. * f64::EPSILON * (l.abs() + r.abs()) {
        0.
    } else {
        l - r
    }
}

fn interval([a, b]: Edge, i: usize) -> XY {
    [a[i].min(b[i]), a[i].max(b[i])]
}

/// A simple CCW boundary, with an implicit closing edge. A repeated vertex,
/// a retraced edge, or even one non-adjacent point contact is invalid.
pub fn validate_polygon(vertices: &[[f64; 2]]) -> Result<()> {
    let mut left = MAX_NODE_VISITS;
    polygon_edges(vertices, &mut left).map(drop)
}

fn polygon_edges(v: &[XY], left: &mut usize) -> Result<Vec<Edge>> {
    let n = v.len();
    ensure!(
        (3..=4096).contains(&n) && v.iter().flatten().copied().all(bounded),
        "invalid polygon vertices"
    );
    let mut start = 0;
    let mut edges = Vec::with_capacity(n);
    for i in 0..n {
        let [a, b, c] = [v[(i + n - 1) % n], v[i], v[(i + 1) % n]];
        ensure!(
            a != b
                && (side(a, b, c) != 0.
                    || (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) > 0.),
            "collapsed or retraced polygon edge"
        );
        if b < v[start] {
            start = i
        }
        edges.push([b, c]);
    }
    // A lexicographically extreme corner fixes the orientation of a simple
    // ring without summing a large number of signed (possibly offset) areas.
    ensure!(
        side(v[(start + n - 1) % n], v[start], v[(start + 1) % n]) > 0.,
        "expected CCW polygon"
    );
    let low = |i: usize| interval(edges[i], 1)[0];
    let mut order: Vec<_> = (0..n).collect();
    order.sort_unstable_by(|&i, &j| low(i).total_cmp(&low(j)));
    let separated = |[a, b]: Edge, [p, q]: Edge| {
        let (x, y) = (side(a, b, p), side(a, b, q));
        (x > 0. && y > 0.) || (x < 0. && y < 0.)
    };
    for (k, &i) in order.iter().enumerate() {
        let top = interval(edges[i], 1)[1];
        let [x0, x1] = interval(edges[i], 0);
        for &j in &order[k + 1..] {
            if low(j) > top {
                break;
            }
            charge(left, 1)?;
            if i.abs_diff(j) == 1 || i.abs_diff(j) == n - 1 {
                continue;
            }
            let [a, b] = interval(edges[j], 0);
            ensure!(
                b < x0 || a > x1 || separated(edges[i], edges[j]) || separated(edges[j], edges[i]),
                "self-intersecting polygon"
            );
        }
    }
    Ok(order.into_iter().map(|i| edges[i]).collect())
}

struct Polygon {
    height: f64,
    edges: Vec<Edge>,
    tops: Vec<f64>,
}

impl Polygon {
    fn contains(&self, [x, y, z]: Point, left: &mut usize) -> Result<bool> {
        if !(0. ..=self.height).contains(&z) {
            return Ok(false);
        }
        // Only blocks spanning the ray's Y can contribute. Straddling
        // uses a half-open Y interval to count shared endpoints correctly.
        let mut inside = false;
        for (block, &top) in self.edges.chunks(BLOCK).zip(&self.tops) {
            charge(left, 1)?;
            if interval(block[0], 1)[0] > y {
                break;
            }
            if y > top {
                continue;
            }
            charge(left, block.len())?;
            for &[a, b] in block {
                let [lo, hi] = interval([a, b], 1);
                if y < lo || y > hi {
                    continue;
                }
                let cross = side(a, b, [x, y]);
                if cross == 0. {
                    let [lo, hi] = interval([a, b], 0);
                    if (lo..=hi).contains(&x) {
                        return Ok(true);
                    }
                } else if (a[1] > y) != (b[1] > y) && (cross > 0.) == (b[1] > a[1]) {
                    inside = !inside;
                }
            }
        }
        Ok(inside)
    }
}

struct Radial {
    stations: Vec<XY>,
    // Fixed support order. At radius r a vertex is center + r * direction.
    ring: Vec<(XY, XY)>,
}

impl Radial {
    fn vertex(&self, index: usize, r: f64) -> XY {
        let (center, dir) = self.ring[index];
        [center[0] + r * dir[0], center[1] + r * dir[1]]
    }

    fn contains(&self, [x, y, z]: Point, left: &mut usize) -> Result<bool> {
        let stations = &self.stations;
        if z < stations[0][0] || z > stations[stations.len() - 1][0] {
            return Ok(false);
        }
        charge(left, stations.len().ilog2() as usize + 4)?;
        let i = stations.partition_point(|s| s[0] < z).max(1);
        let [z0, r0] = stations[i - 1];
        let [z1, r1] = stations[i];
        let t = (z - z0) / (z1 - z0);
        let point = |j| self.vertex(j, (1. - t) * r0 + t * r1);
        // Binary search the fan of the convex section without materializing
        // a new ring for each sample or tessellating its side faces.
        let p = [x, y];
        let a = point(0);
        let (mut lo, mut hi) = (1, self.ring.len() - 1);
        if side(a, point(lo), p) < 0. || side(a, point(hi), p) > 0. {
            return Ok(false);
        }
        while hi - lo > 1 {
            charge(left, 1)?;
            let m = (lo + hi) / 2;
            if side(a, point(m), p) >= 0. {
                lo = m
            } else {
                hi = m
            }
        }
        Ok(side(point(lo), point(hi), p) >= 0.)
    }
}

struct Plan {
    nodes: usize,
    samples: usize,
    left: usize,
}

impl Plan {
    fn reserve(&mut self, n: usize) -> Result<()> {
        ensure!(
            n <= 1_000_000 - self.samples,
            "sweep geometry budget exceeded"
        );
        self.samples += n;
        Ok(())
    }
}

struct Region {
    bounds: Bounds,
    op: Test,
}

enum Test {
    Polygon(Polygon),
    Radial(Radial),
    Box(Point, bool),
    Round {
        height: f64,
        center: bool,
        bottom: f64,
        top: f64,
        step: Option<f64>,
    },
    Translate(Point, Box<Region>),
    Rotate(Angles, Box<Region>),
    Union(Vec<Region>),
    Intersection(Vec<Region>),
    Cut(Box<Region>, Box<Region>),
}

impl Region {
    fn prepare(root: &Node) -> Result<(Self, usize)> {
        let mut plan = Plan {
            nodes: 0,
            samples: 0,
            left: MAX_NODE_VISITS,
        };
        let tree = Self::build(root, 0, &mut plan)?;
        Ok((tree, plan.left))
    }

    fn sweep(section: &Sweep, plan: &mut Plan) -> Result<Self> {
        let mut bounds = Bounds {
            lo: [f64::INFINITY; 3],
            hi: [f64::NEG_INFINITY; 3],
        };
        let mut add = |[x, y]: XY, z0: f64, z1: f64| {
            bounds = bounds.cover(Bounds {
                lo: [x, y, z0],
                hi: [x, y, z1],
            });
        };
        let op = match section {
            Sweep::Polygon { vertices, height } => {
                ensure!(
                    bounded(height.value) && height.value > 0.,
                    "invalid polygon extrusion height"
                );
                plan.reserve(vertices.len())?;
                let edges = polygon_edges(vertices, &mut plan.left)?;
                for &v in vertices {
                    add(v, 0., height.value)
                }
                let tops = edges
                    .chunks(BLOCK)
                    .map(|block| {
                        block
                            .iter()
                            .map(|&e| interval(e, 1)[1])
                            .fold(f64::NEG_INFINITY, f64::max)
                    })
                    .collect();
                Test::Polygon(Polygon {
                    height: height.value,
                    edges,
                    tops,
                })
            }
            Sweep::Radial {
                facets,
                centers,
                stations,
            } => {
                let xy = |p: &[Dim; 2]| [p[0].value, p[1].value];
                ensure!(
                    (2..=4096).contains(&stations.len())
                        && stations
                            .iter()
                            .all(|s| xy(s).into_iter().all(bounded) && s[1].value > 0.)
                        && stations.windows(2).all(|s| s[0][0].value < s[1][0].value),
                    "invalid radial sweep stations"
                );
                let support = super::support(*facets, centers)?;
                ensure!(support.len() >= 3, "empty radial section");
                plan.reserve(stations.len() + support.len())?;
                let radial = Radial {
                    stations: stations.iter().map(xy).collect(),
                    ring: support
                        .into_iter()
                        .map(|(i, d)| (xy(&centers[i]), d))
                        .collect(),
                };
                let (lo, hi) = radial
                    .stations
                    .iter()
                    .fold((f64::INFINITY, 0_f64), |(a, b), s| {
                        (a.min(s[1]), b.max(s[1]))
                    });
                let n = radial.ring.len();
                // Every intermediate ring is nested between the two extrema.
                for r in [lo, hi] {
                    for i in 0..n {
                        let v = radial.vertex(i, r);
                        ensure!(
                            v.into_iter().all(bounded)
                                && side(
                                    v,
                                    radial.vertex((i + 1) % n, r),
                                    radial.vertex((i + 2) % n, r)
                                ) > 0.,
                            "invalid or collapsed sweep section"
                        );
                        add(
                            v,
                            stations[0][0].value,
                            stations[stations.len() - 1][0].value,
                        );
                    }
                }
                Test::Radial(radial)
            }
        };
        Ok(Self {
            bounds: bounds.padded(),
            op,
        })
    }

    // Split large additive groups and cutter sets by the widest spread of
    // centers. Long parallel cylinders often have the same axial extent.
    fn union(mut children: Vec<Self>) -> Self {
        let bounds = children
            .iter()
            .skip(1)
            .fold(children[0].bounds, |a, b| a.cover(b.bounds));
        if children.len() > 4 {
            let key = |node: &Self, i: usize| node.bounds.lo[i] + node.bounds.hi[i];
            let mut spread = [0.; 3];
            for (i, span) in spread.iter_mut().enumerate() {
                let mut lo = f64::INFINITY;
                let mut hi = f64::NEG_INFINITY;
                for x in &children {
                    lo = lo.min(key(x, i));
                    hi = hi.max(key(x, i));
                }
                *span = hi - lo;
            }
            let axis = (0..3)
                .max_by(|&a, &b| spread[a].total_cmp(&spread[b]))
                .unwrap();
            let mid = children.len() / 2;
            children.select_nth_unstable_by(mid, |a, b| key(a, axis).total_cmp(&key(b, axis)));
            let right = children.split_off(mid);
            children = vec![Self::union(children), Self::union(right)];
        }
        Self {
            bounds,
            op: Test::Union(children),
        }
    }

    fn round(height: f64, center: bool, bottom: f64, top: f64, step: Option<f64>) -> Self {
        let radius = bottom.max(top);
        let z = if center { -0.5 * height } else { 0. };
        Self {
            bounds: Bounds {
                lo: [-radius, -radius, z],
                hi: [radius, radius, z + height],
            }
            .padded(),
            op: Test::Round {
                height,
                center,
                bottom,
                top,
                step,
            },
        }
    }

    // Validate even branches that a Boolean short circuit may never visit.
    fn build(node: &Node, depth: usize, plan: &mut Plan) -> Result<Self> {
        ensure!(
            depth <= 128 && plan.nodes < 24_000,
            "CSG traversal budget exceeded"
        );
        plan.nodes += 1;
        let positive = |d: &Dim| bounded(d.value) && d.value > 0.;
        Ok(match node {
            Node::Sweep(section) => return Self::sweep(section, plan),
            Node::Cube { size, center } => {
                ensure!(size.iter().all(positive), "invalid box dimensions");
                let size = size.each_ref().map(|d| d.value);
                let lo = if *center {
                    size.map(|x| -0.5 * x)
                } else {
                    [0.; 3]
                };
                Self {
                    bounds: Bounds {
                        lo,
                        hi: std::array::from_fn(|i| lo[i] + size[i]),
                    }
                    .padded(),
                    op: Test::Box(size, *center),
                }
            }
            Node::AnalyticCylinder {
                height,
                radius,
                center,
            } => {
                ensure!(
                    positive(height) && positive(radius),
                    "invalid circular cylinder"
                );
                Self::round(height.value, *center, radius.value, radius.value, None)
            }
            Node::AnalyticFrustum {
                height,
                bottom_radius,
                top_radius,
                center,
            } => {
                Node::check_frustum(height, bottom_radius, top_radius)?;
                Self::round(
                    height.value,
                    *center,
                    bottom_radius.value,
                    top_radius.value,
                    None,
                )
            }
            Node::Cylinder {
                height,
                bottom_radius,
                top_radius,
                facets,
                center,
            } => {
                let (lo, hi) = (bottom_radius.value, top_radius.value);
                ensure!(
                    positive(height)
                        && bounded(lo)
                        && bounded(hi)
                        && lo >= 0.
                        && hi >= 0.
                        && lo + hi > 0.
                        && (3..=4096).contains(facets),
                    "invalid polygonal cylinder or frustum"
                );
                Self::round(height.value, *center, lo, hi, Some(TAU / *facets as f64))
            }
            Node::Translate { offset, child } => {
                ensure!(offset.iter().all(|d| bounded(d.value)), "invalid transform");
                let shift = offset.each_ref().map(|d| d.value);
                let item = Box::new(Self::build(child, depth + 1, plan)?);
                let bounds = item
                    .bounds
                    .transformed(|p| std::array::from_fn(|i| p[i] + shift[i]));
                Self {
                    bounds,
                    op: Test::Translate(shift, item),
                }
            }
            Node::Rotate { degrees, child } => {
                ensure!(
                    degrees.iter().all(|d| bounded(d.value)),
                    "invalid transform"
                );
                let axes = degrees
                    .each_ref()
                    .map(|d| (d.value % 360.).to_radians().sin_cos());
                let item = Box::new(Self::build(child, depth + 1, plan)?);
                let bounds = item.bounds.transformed(|p| rotate(p, axes, false));
                Self {
                    bounds,
                    op: Test::Rotate(axes, item),
                }
            }
            Node::Union(nodes) | Node::Intersection(nodes) => {
                ensure!(!nodes.is_empty(), "empty Boolean operation");
                let items = nodes
                    .iter()
                    .map(|n| Self::build(n, depth + 1, plan))
                    .collect::<Result<Vec<_>>>()?;
                if matches!(node, Node::Union(_)) {
                    Self::union(items)
                } else {
                    Self {
                        bounds: items[0].bounds,
                        op: Test::Intersection(items),
                    }
                }
            }
            Node::Difference { base, tools } => {
                let base = Self::build(base, depth + 1, plan)?;
                if tools.is_empty() {
                    return Ok(base);
                }
                let cuts = tools
                    .iter()
                    .map(|n| Self::build(n, depth + 1, plan))
                    .collect::<Result<Vec<_>>>()?;
                Self {
                    bounds: base.bounds,
                    op: Test::Cut(Box::new(base), Box::new(Self::union(cuts))),
                }
            }
        })
    }

    fn contains(&self, p: Point, budget: &mut usize, depth: usize) -> Result<bool> {
        // Charge visits including rejected bounds and additional index nodes.
        ensure!(
            *budget > 0 && depth <= 256,
            "mesh and CSG exceed boundary sampling budget"
        );
        *budget -= 1;
        if !self.bounds.contains(p) {
            return Ok(false);
        }
        let along = |x: f64, length: f64, center: bool| if center { x + 0.5 * length } else { x };
        Ok(match &self.op {
            Test::Polygon(shape) => return shape.contains(p, budget),
            Test::Radial(shape) => return shape.contains(p, budget),
            Test::Box(size, center) => size
                .iter()
                .zip(p)
                .all(|(&d, x)| (0. ..=d).contains(&along(x, d, *center))),
            Test::Round {
                height,
                center,
                bottom,
                top,
                step,
            } => {
                let z = along(p[2], *height, *center);
                let t = z / height;
                if !(0. ..=1.).contains(&t) {
                    return Ok(false);
                }
                let r = if bottom == top {
                    *bottom
                } else {
                    (1. - t) * bottom + t * top
                };
                if let Some(step) = *step {
                    let offset = p[1].atan2(p[0]).rem_euclid(step) - step * 0.5;
                    p[0].hypot(p[1]) * offset.cos() <= r * (step * 0.5).cos()
                } else {
                    p[0] * p[0] + p[1] * p[1] <= r * r
                }
            }
            Test::Translate(shift, child) => {
                child.contains(std::array::from_fn(|i| p[i] - shift[i]), budget, depth + 1)?
            }
            Test::Rotate(axes, child) => {
                child.contains(rotate(p, *axes, true), budget, depth + 1)?
            }
            Test::Union(children) => {
                for x in children {
                    if x.contains(p, budget, depth + 1)? {
                        return Ok(true);
                    }
                }
                false
            }
            Test::Intersection(children) => {
                for x in children {
                    if !x.contains(p, budget, depth + 1)? {
                        return Ok(false);
                    }
                }
                true
            }
            Test::Cut(base, cut) => {
                base.contains(p, budget, depth + 1)? && !cut.contains(p, budget, depth + 1)?
            }
        })
    }
}

/// Query points in the source frame, in millimetres. Probe away from faces.
/// Boolean boundaries follow closed primitive membership and subtraction.
pub fn material_at(csg: &Csg, points: &[Point]) -> Result<Vec<bool>> {
    ensure!(points.len() <= 1_000_000, "too many material probes");
    let (root, mut budget) = Region::prepare(&csg.root)?;
    points
        .iter()
        .map(|&point| {
            ensure!(point.into_iter().all(bounded), "invalid material probe");
            root.contains(point, &mut budget, 0)
        })
        .collect()
}

/// For every nondegenerate STL facet, test the centroid displaced by 5 µm
/// in each direction. Outward winding gives inside on the negative side and
/// outside on the positive side. Stored STL normals are deliberately ignored.
pub fn check_mesh(csg: &Csg, mesh: &[u8]) -> Result<BoundaryReport> {
    check_mesh_at(csg, mesh, OFFSET_MM)
}

/// Evaluate the same directional samples at a caller-declared displacement.
/// A step larger than the local wall can cross an opposing face. A step
/// below the mesh's numeric resolution can instead expose rounding.
pub fn check_mesh_at(csg: &Csg, mesh: &[u8], offset_mm: f64) -> Result<BoundaryReport> {
    ensure!(
        offset_mm.is_finite() && offset_mm > 0. && offset_mm <= 1.,
        "invalid probe displacement"
    );
    let (root, mut budget) = Region::prepare(&csg.root)?;
    let mut counts = [0usize; 3];
    let mut areas = [0.; 3];
    let mut degenerate = 0;
    let mut triangles = 0;
    for [a, b, c] in stl_triangles(mesh)? {
        triangles += 1;
        ensure!(
            [a, b, c].into_iter().flatten().all(bounded),
            "invalid mesh coordinates"
        );
        let u: Point = std::array::from_fn(|i| b[i] - a[i]);
        let v: Point = std::array::from_fn(|i| c[i] - a[i]);
        let n: Point = std::array::from_fn(|i| {
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            u[j] * v[k] - u[k] * v[j]
        });
        let twice_area = n[0].hypot(n[1]).hypot(n[2]);
        if twice_area == 0. {
            degenerate += 1;
            continue;
        }
        let point = |distance: f64| {
            std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3. + distance * (n[i] / twice_area))
        };
        let class = match (
            root.contains(point(-offset_mm), &mut budget, 0)?,
            root.contains(point(offset_mm), &mut budget, 0)?,
        ) {
            (true, false) => 0,
            (false, true) => 1,
            _ => 2,
        };
        counts[class] += 1;
        areas[class] += twice_area / 2.;
    }
    let area_mm2 = areas.iter().sum::<f64>();
    ensure!(
        area_mm2.is_finite() && area_mm2 > 0.,
        "mesh has no measurable boundary"
    );
    Ok(BoundaryReport {
        source_sha256: csg.source_sha256.clone(),
        stl_sha256: digest(mesh),
        offset_mm,
        triangles,
        congruent: counts[0],
        reversed: counts[1],
        same_side: counts[2],
        degenerate,
        area_mm2,
        congruent_area_fraction: areas[0] / area_mm2,
        reversed_area_fraction: areas[1] / area_mm2,
        same_side_area_fraction: areas[2] / area_mm2,
    })
}
