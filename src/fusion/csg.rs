//! Project a validated, planar Fusion extrusion into Redwood's solid operations.
//! The sketch stays fixed. Every primitive shares the same positive depth driver.
use super::{Contour, Extrusion, Frame, profile};
use crate::scad_source::{Csg, Dim, Node};
use anyhow::{Result, ensure};

type Point = [f64; 2];
const EPS: f64 = 1e-9; // mm. Only merge roundoff at shared, straight boundaries.

fn fixed(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}

fn at(offset: [f64; 3], child: Node) -> Node {
    if offset == [0.; 3] {
        return child;
    }
    Node::Translate {
        offset: offset.map(fixed),
        child: Box::new(child),
    }
}

fn spin(degrees: [f64; 3], child: Node) -> Node {
    if degrees == [0.; 3] {
        return child;
    }
    Node::Rotate {
        degrees: degrees.map(fixed),
        child: Box::new(child),
    }
}

fn join(mut nodes: Vec<Node>) -> Result<Node> {
    ensure!(!nodes.is_empty(), "empty extrusion");
    Ok(if nodes.len() == 1 {
        nodes.remove(0)
    } else {
        Node::Union(nodes)
    })
}

// Columns of the local-to-model transform are sketch X, sketch Y and normal.
// Reversing both Y and Z is a proper rotation. Reflecting the polygon's local
// Y too keeps its footprint and start plane fixed through subsequent edits.
fn angles(frame: &Frame, sense: f64) -> Result<[f64; 3]> {
    let x = frame.x_axis;
    let y = frame.y_axis.map(|a| a * sense);
    let z = frame.normal.map(|a| a * sense);
    let cos_pitch = x[0].hypot(x[1]);
    let pitch = (-x[2]).atan2(cos_pitch);
    let (roll, yaw) = if cos_pitch > 1e-12 {
        (y[2].atan2(z[2]), x[1].atan2(x[0]))
    } else {
        (0., (-y[0]).atan2(y[1]))
    };
    // Check every component, including the singular pitch case.
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    let got = [
        [cp * cy, cp * sy, -sp],
        [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr],
        [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr],
    ];
    ensure!(
        got.into_iter()
            .flatten()
            .zip([x, y, z].into_iter().flatten())
            .all(|(a, b)| (a - b).abs() < 1e-10),
        "unsupported extrusion frame"
    );
    Ok([roll, pitch, yaw].map(|a| if a.abs() < 1e-14 { 0. } else { a.to_degrees() }))
}

fn edges(polygon: &[Point]) -> impl Iterator<Item = (Point, Point)> + '_ {
    polygon
        .iter()
        .copied()
        .zip(polygon.iter().copied().cycle().skip(1))
}

fn aligned(p: Point, q: Point) -> bool {
    (p[0] - q[0]).abs() <= EPS || (p[1] - q[1]).abs() <= EPS
}

fn prism(depth: &Dim, width: f64, height: f64) -> Node {
    Node::Cube {
        size: [fixed(width), fixed(height), depth.clone()],
        center: false,
    }
}

// Partition orthogonal profiles into disjoint horizontal slabs. Duplicate
// crossing coordinates cancel a shared border between neighboring regions.
// Coalesce identical spans across successive slabs before creating boxes.
fn slabs(polygons: &[Vec<Point>], depth: &Dim) -> Result<(Node, f64)> {
    let mut ys: Vec<_> = polygons.iter().flatten().map(|v| v[1]).collect();
    ys.sort_by(f64::total_cmp);
    ys.dedup_by(|a, b| (*a - *b).abs() <= EPS);
    let mut boxes: Vec<[f64; 4]> = Vec::new();
    for pair in ys.windows(2) {
        let (low, high) = (pair[0], pair[1]);
        let mid = (low + high) * 0.5;
        let mut hits = Vec::new();
        for ring in polygons {
            for (a, b) in edges(ring) {
                if (a[1] > mid) != (b[1] > mid) {
                    ensure!((a[0] - b[0]).abs() <= EPS, "unresolved scanline crossing");
                    hits.push((a[0] + b[0]) * 0.5);
                }
            }
        }
        hits.sort_by(f64::total_cmp);
        ensure!(hits.len() % 2 == 0, "odd crossing count in profile");
        let mut spans: Vec<[f64; 2]> = Vec::new();
        for span in hits.chunks_exact(2) {
            ensure!(span[1] - span[0] > EPS, "degenerate profile interval");
            if let Some(last) = spans.last_mut()
                && span[0] - last[1] <= EPS
            {
                last[1] = span[1];
            } else {
                spans.push([span[0], span[1]]);
            }
        }
        for [left, right] in spans {
            if let Some(b) = boxes
                .iter_mut()
                .find(|b| b[3] == low && (b[0] - left).abs() <= EPS && (b[2] - right).abs() <= EPS)
            {
                b[3] = high;
            } else {
                ensure!(boxes.len() < 1024, "too many rectangular pieces");
                boxes.push([left, low, right, high]);
            }
        }
    }
    let mut area = 0.;
    let mut nodes = Vec::new();
    for [x, y, x1, y1] in boxes {
        area += (x1 - x) * (y1 - y);
        nodes.push(at([x, y, 0.], prism(depth, x1 - x, y1 - y)));
    }
    Ok((join(nodes)?, area))
}

// Express a skew convex polygon as its bounding rectangle intersected with
// the interior half-planes of the oblique edges. The half-planes only need
// to cover the rectangle, so finite, rotated boxes suffice.
fn convex(points: &[Point], depth: &Dim) -> Result<(Node, f64)> {
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for p in points {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let area = edges(points)
        .map(|(a, b)| (a[0] - lo[0]) * (b[1] - lo[1]) - (b[0] - lo[0]) * (a[1] - lo[1]))
        .sum::<f64>()
        * 0.5;
    let (width, height) = (hi[0] - lo[0], hi[1] - lo[1]);
    let extent = 2. * width.hypot(height);
    let mut clips = vec![at([lo[0], lo[1], 0.], prism(depth, width, height))];
    for (a, b) in edges(points) {
        let (p, q) = if area > 0. { (a, b) } else { (b, a) };
        let [dx, dy] = [q[0] - p[0], q[1] - p[1]];
        let len = dx.hypot(dy);
        ensure!(len > EPS, "zero-length clipping line");
        let [x, y] = [dx / len, dy / len];
        ensure!(
            points
                .iter()
                .all(|v| (v[1] - p[1]) * x - (v[0] - p[0]) * y >= -EPS),
            "non-orthogonal concave profile requires another solid operation"
        );
        if aligned(p, q) {
            continue;
        }
        let angle = y.atan2(x).to_degrees();
        clips.push(at(
            [p[0] - x * extent, p[1] - y * extent, 0.],
            spin([0., 0., angle], prism(depth, 2. * extent, extent)),
        ));
    }
    Ok((Node::Intersection(clips), area.abs()))
}

fn oriented(points: &[Point], sense: f64) -> Vec<Point> {
    points.iter().map(|p| [p[0], p[1] * sense]).collect()
}

fn contour(ring: &Contour, sense: f64, depth: &Dim) -> Result<(Node, f64)> {
    match ring {
        Contour::Polygon { vertices_mm } => {
            let p = oriented(vertices_mm, sense);
            if edges(&p).all(|(a, b)| aligned(a, b)) {
                slabs(&[p], depth)
            } else {
                convex(&p, depth)
            }
        }
        Contour::Circle {
            center_mm: [u, v],
            radius_mm: r,
        } => {
            let cylinder = Node::AnalyticCylinder {
                height: depth.clone(),
                radius: fixed(*r),
                center: false,
            };
            Ok((
                at([*u, *v * sense, 0.], cylinder),
                std::f64::consts::PI * r * r,
            ))
        }
    }
}

pub(super) fn project(source_sha256: &str, solid: &Extrusion) -> Result<Csg> {
    ensure!(
        solid.depth_mm.is_finite() && solid.depth_mm > 0. && !solid.driver.is_empty(),
        "missing positive extrusion driver"
    );
    ensure!(
        solid.frame.origin_mm.iter().all(|a| a.is_finite()),
        "invalid sketch origin"
    );
    let expected = profile::area_mm2(&solid.regions)?;
    let sign = if solid.reversed { -1. } else { 1. };
    let degrees = angles(&solid.frame, sign)?;
    let depth = Dim {
        value: solid.depth_mm,
        binding: Some(solid.driver.clone()),
    };
    let mut nodes = Vec::new();
    let mut rectangles = Vec::new();
    let mut total = 0.;
    for region in &solid.regions {
        if let Contour::Polygon { vertices_mm } = &region.outer
            && region.holes.is_empty()
            && edges(vertices_mm).all(|(a, b)| aligned(a, b))
        {
            rectangles.push(oriented(vertices_mm, sign));
            continue;
        }
        let (base, area) = contour(&region.outer, sign, &depth)?;
        total += area;
        let mut tools = Vec::new();
        for hole in &region.holes {
            let (part, area) = contour(hole, sign, &depth)?;
            total -= area;
            tools.push(part);
        }
        nodes.push(if tools.is_empty() {
            base
        } else {
            Node::Difference {
                base: Box::new(base),
                tools,
            }
        });
    }
    if !rectangles.is_empty() {
        let (part, area) = slabs(&rectangles, &depth)?;
        total += area;
        nodes.push(part);
    }
    ensure!(
        (total - expected).abs() <= 1e-10_f64.max(expected * 1e-10),
        "projected profile area changed"
    );
    Ok(Csg {
        source_sha256: source_sha256.into(),
        root: at(solid.frame.origin_mm, spin(degrees, join(nodes)?)),
    })
}
