//! Build a planar and ruled-surface stock polyhedron. Directed shared edge
//! samples give both neighboring charts exactly the same ring positions.
mod motor;
pub(crate) use motor::{PlacedMesh, frozen_residual, project_stock};
mod residual;
pub(super) use residual::authored_residual;
#[cfg(test)]
mod tests;
mod uvmesh;
mod visibility;
use super::patterns::Pattern;
use anyhow::{Context, Result, bail, ensure};
use cadmpeg_ir::{
    CadIr, ReadOptions,
    eval::{admission::EvaluationAdmission, model_curve_point_by_id},
    geometry::{CurveGeometry, SolvedCurveGeometry, SolvedSurfaceGeometry, SurfaceGeometry},
    index::{ModelIndex, StandardIndex},
    topology::{EdgeCarrier, Face, Sense},
};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::{PI, TAU},
};

type P = [f64; 3];
type Uv = [f64; 2];
type Tri = [usize; 3];
const CHORD: f64 = 0.002;
const MAX_POINTS: usize = 250_000;
const ROUND: f64 = 1.0e8;
fn snapped(x: f64) -> f64 {
    let r = (x * ROUND).round() / ROUND;
    if r == 0. { 0. } else { r }
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: P, b: f64) -> P {
    [a[0] * b, a[1] * b, a[2] * b]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: P, b: P) -> P {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn dist(a: P, b: P) -> f64 {
    let d = sub(a, b);
    dot(d, d).sqrt()
}
/// The linear interpolation error of a curve on a parameter interval h
/// is bounded by h² max|C''| / 8. Bound C'' over the entire carrier segment
/// so a high-curvature section between sample points can't be overlooked.
fn acceleration(curve: &SolvedCurveGeometry, t0: f64, t1: f64) -> Result<f64> {
    use SolvedCurveGeometry as C;
    let bound = match curve {
        C::Line(_) => 0.,
        C::Circle(c) if (t1 - t0).abs() <= TAU + 1e-8 => c.radius().get(),
        C::Ellipse(c) if (t1 - t0).abs() <= TAU + 1e-8 => {
            c.major_radius().get().max(c.minor_radius().get())
        }
        C::Hyperbola(c) => {
            let u = t0.abs().max(t1.abs());
            (c.major_radius().get() * u.cosh()).hypot(c.minor_radius().get() * u.sinh())
        }
        C::Transformed(c) if c.transform().is_proper_rigid() => acceleration(c.basis(), t0, t1)?,
        C::Nurbs(c)
            if c.degree() == 1 && c.pole_count() == 2 && !c.periodic() && c.weights().is_none() =>
        {
            let k = c.knots().as_slice();
            ensure!(
                k.len() == 4
                    && k[0] == k[1]
                    && k[2] == k[3]
                    && t0.min(t1) >= k[1] - 1e-12
                    && t0.max(t1) <= k[2] + 1e-12,
                "bad linear spline"
            );
            0.
        }
        C::Nurbs(c) if !c.periodic() && c.weights().is_none() && (2..=16).contains(&c.degree()) => {
            let knots = c.knots().as_slice();
            let p = c.degree() as usize;
            let n = c.pole_count();
            ensure!(
                n > p
                    && n <= 4096
                    && knots.len() == n + p + 1
                    && t0.min(t1) >= knots[p] - 1e-12
                    && t0.max(t1) <= knots[n] + 1e-12
                    && knots[0] == knots[p]
                    && knots[n] == knots[n + p],
                "unclamped spline or trim outside spline domain"
            );
            // Two successive B-spline derivatives. Positive knot spans
            // ensure that the first derivative is continuous and the
            // second derivative is a convex combination of these poles.
            let mut poles: Vec<_> = c
                .control_points()
                .into_iter()
                .map(|q| {
                    let q = q.get();
                    [q.x, q.y, q.z]
                })
                .collect();
            for order in 1..=2 {
                for i in 0..poles.len() - 1 {
                    let h = knots[i + p + 1] - knots[i + order];
                    ensure!(h > 0., "insufficiently smooth spline trim");
                    poles[i] = scale(sub(poles[i + 1], poles[i]), (p + 1 - order) as f64 / h);
                    ensure!(
                        poles[i].iter().all(|x| x.is_finite()),
                        "invalid spline derivative"
                    );
                }
                poles.pop();
            }
            poles
                .into_iter()
                .map(|e| dot(e, e).sqrt())
                .fold(0., f64::max)
        }
        _ => bail!("unsupported edge carrier"),
    };
    ensure!(bound.is_finite(), "unbounded edge curvature");
    Ok(bound)
}

#[derive(Serialize, Deserialize, Clone, PartialEq, Debug)]
#[serde(deny_unknown_fields)]
pub struct Mesh {
    pub body: String,
    pub points: Vec<P>,
    pub faces: Vec<Tri>,
    pub volume_mm3: f64,
    pub bounds_mm: [P; 2],
}

#[derive(Debug)]
struct Chart {
    origin: P,
    x: P,
    y: P,
    normal: P,
    radius: f64,
    slope: f64,
}

impl Chart {
    fn new(surface: &SolvedSurfaceGeometry) -> Result<Chart> {
        use SolvedSurfaceGeometry as S;
        if let S::Transformed(p) = surface {
            let mut s = Self::new(p.basis())?;
            let m = p.transform().rows();
            let mul = |point: P| std::array::from_fn(|i| dot([m[i][0], m[i][1], m[i][2]], point));
            s.origin = add(mul(s.origin), [m[0][3], m[1][3], m[2][3]]);
            s.x = mul(s.x);
            s.y = mul(s.y);
            s.normal = mul(s.normal);
            ensure!(
                (dot(s.x, s.x) - 1.).abs() < 1e-10
                    && (dot(s.y, s.y) - 1.).abs() < 1e-10
                    && (dot(s.normal, s.normal) - 1.).abs() < 1e-10
                    && dist(cross(s.x, s.y), s.normal) < 1e-10,
                "non-rigid or reflected placement"
            );
            return Ok(s);
        }
        let (o, frame, radius, slope) = match surface {
            S::Plane(p) => (p.origin().get(), p.frame(), 0., 0.),
            S::Cylinder(c) => (c.origin().get(), c.frame(), c.radius().get(), 0.),
            S::Cone(c) if (c.ratio().get() - 1.).abs() < 1e-12 => (
                c.origin().get(),
                c.frame(),
                c.radius().get(),
                c.half_angle().get().tan(),
            ),
            _ => bail!("only planes and circular cylinders or cones are supported"),
        };
        let a = *frame.axis().as_raw();
        let b = *frame.reference().as_raw();
        let x = [b.x, b.y, b.z];
        let normal = [a.x, a.y, a.z];
        ensure!(
            radius >= 0. && slope.is_finite() && (radius > 0. || slope == 0.),
            "singular cone"
        );
        Ok(Chart {
            origin: [o.x, o.y, o.z],
            x,
            y: cross(normal, x),
            normal,
            radius,
            slope,
        })
    }
    fn period(&self) -> f64 {
        TAU * self.radius
    }
    fn uv(&self, p: P) -> Result<Uv> {
        let q = sub(p, self.origin);
        let x = dot(q, self.x);
        let y = dot(q, self.y);
        let z = dot(q, self.normal);
        let uv = if self.radius == 0. {
            ensure!(z.abs() < 1e-4, "trim is off plane by {z}");
            [x, y]
        } else {
            let r = self.radius + self.slope * z;
            let residual = (x * x + y * y).sqrt() - r;
            ensure!(
                r > 0. && residual.abs() < 1e-4,
                "trim radial residual {residual} at {p:?}"
            );
            [self.radius * y.atan2(x), z]
        };
        Ok(uv)
    }
    fn ring(&self, points: &[P], ids: &[usize]) -> Result<Vec<Uv>> {
        ensure!(ids.len() >= 3, "short ring");
        let mut ring = Vec::<Uv>::new();
        for &id in ids.iter().chain(ids.first()) {
            let mut p = self.uv(points[id])?;
            if let Some(last) = ring.last()
                && self.radius > 0.
            {
                p[0] += self.period() * ((last[0] - p[0]) / self.period()).round();
                ensure!(
                    (p[0] - last[0]).abs() < 0.49 * self.period(),
                    "ambiguous periodic trim"
                );
            }
            ring.push(p.map(snapped));
        }
        ensure!(
            ring.first() == ring.last(),
            "open or winding periodic ring {:?}",
            [ring.first(), ring.last()]
        );
        ring.pop();
        Ok(ring)
    }
}

#[derive(Default)]
struct Sampling {
    edge_chord: Option<f64>,
    points: Vec<P>,
    vertices: BTreeMap<String, usize>,
    edges: BTreeMap<String, Vec<usize>>,
}

impl Sampling {
    fn vertex(&mut self, idx: &ModelIndex<'_>, id: &str) -> Result<usize> {
        if let Some(&v) = self.vertices.get(id) {
            return Ok(v);
        }
        let (p, _) = idx.vertex_position(id).context("unresolved vertex")?;
        let v = self.points.len();
        self.points.push([p.x, p.y, p.z].map(snapped));
        self.vertices.insert(id.to_owned(), v);
        Ok(v)
    }
    fn edge(&mut self, idx: &ModelIndex<'_>, id: &str, chart: &Chart) -> Result<&[usize]> {
        if !self.edges.contains_key(id) {
            let e = idx.edges(id, StandardIndex).context("missing edge")?;
            let ends = e.ends.as_ref().context("missing edge vertices")?;
            let a = self.vertex(idx, ends.start.as_str())?;
            let b = self.vertex(idx, ends.end.as_str())?;
            let EdgeCarrier::Bounded(curve, range) = &e.carrier else {
                if a == b && matches!(e.carrier, EdgeCarrier::Free) && chart.apex(self.points[a]) {
                    self.edges.insert(id.to_owned(), vec![a]);
                    return Ok(&self.edges[id]);
                }
                bail!("unbounded curve")
            };
            let [t0, t1] = range.endpoints();
            let geometry = &idx
                .curves(curve.as_str(), StandardIndex)
                .context("missing edge carrier")?
                .geometry;
            let bound = match geometry {
                CurveGeometry::Solved(solved) => acceleration(solved, t0, t1)?,
                CurveGeometry::Procedural { construction, .. } => {
                    use cadmpeg_ir::geometry::procedural_curves::ProceduralCurveDefinition;
                    let proc = idx
                        .procedural_curves(construction.as_str(), StandardIndex)
                        .context("missing subset")?;
                    let ProceduralCurveDefinition::Subset(s) = proc.definition() else {
                        bail!("unsupported procedural edge")
                    };
                    let [u, v] = s.parameter_range().endpoints();
                    ensure!(
                        *s.sense() && u < v && t0 == 0. && t1 == v - u,
                        "unsupported subset interval"
                    );
                    let src = idx
                        .curves(s.source().as_str(), StandardIndex)
                        .context("missing subset carrier")?;
                    let CurveGeometry::Solved(solved) = &src.geometry else {
                        bail!("nested subset")
                    };
                    acceleration(solved, u, v)?
                }
            };
            ensure!(
                t0.is_finite() && t1.is_finite() && t0 != t1,
                "bad curve interval"
            );
            let eval = |t: f64| -> Result<P> {
                let p = model_curve_point_by_id(EvaluationAdmission::Standard, idx, curve, t)
                    .map_err(|_| anyhow::anyhow!("failed evaluation at {t}"))?
                    .get();
                Ok([p.x, p.y, p.z].map(snapped))
            };
            let d0 = dist(self.points[a], eval(t0)?);
            let d1 = dist(self.points[b], eval(t1)?);
            ensure!(
                d0 < 1e-4 && d1 < 1e-4,
                "curve endpoints differ {id} {d0} {d1}"
            );
            let mut stack = vec![(t0, a, t1, b, 0i32)];
            let mut sampled = vec![a];
            while let Some((u, i, v, j, depth)) = stack.pop() {
                ensure!(
                    depth < 19 && self.points.len() < MAX_POINTS,
                    "curve refinement limit"
                );
                let mid = 0.5 * (u + v);
                let p = eval(mid)?;
                let err = |t: f64, p: P| {
                    dist(
                        p,
                        add(scale(self.points[i], 1. - t), scale(self.points[j], t)),
                    )
                };
                let split = bound * (v - u) * (v - u) / 8. > self.edge_chord.unwrap_or(CHORD)
                    || err(0.5, p) > self.edge_chord.unwrap_or(CHORD)
                    || err(0.25, eval(u * 0.75 + v * 0.25)?) > self.edge_chord.unwrap_or(CHORD)
                    || err(0.75, eval(u * 0.25 + v * 0.75)?) > self.edge_chord.unwrap_or(CHORD);
                if split {
                    let k = self.points.len();
                    self.points.push(p);
                    stack.push((mid, k, v, j, depth + 1));
                    stack.push((u, i, mid, k, depth + 1));
                } else {
                    sampled.push(j)
                }
            }
            self.edges.insert(id.to_owned(), sampled);
        }
        Ok(&self.edges[id])
    }
    fn face(&mut self, idx: &ModelIndex<'_>, face: &Face) -> Result<(Chart, Vec<Vec<usize>>)> {
        let surface = idx
            .surfaces(face.surface.as_str(), StandardIndex)
            .context("missing face carrier")?;
        let SurfaceGeometry::Solved(solved) = &surface.geometry else {
            bail!("procedural surface")
        };
        let chart = Chart::new(solved)?;
        let mut count = 0usize;
        let mut rings = vec![];
        for id in face.loops.boundary().context("partial face")?.iter() {
            let l = idx
                .loops(id.as_str(), StandardIndex)
                .context("missing loop")?;
            let mut ids = Vec::new();
            let cadmpeg_ir::topology::LoopBoundary::Ring(r) = &l.boundary else {
                bail!("pole loop")
            };
            for c in r.coedges() {
                let co = idx
                    .coedges(c.as_str(), StandardIndex)
                    .context("missing coedge")?;
                ensure!(co.use_curve.is_none(), "unsupported private coedge carrier");
                let edge = self.edge(idx, co.edge.as_str(), &chart)?;
                count += edge.len() - 1;
                ensure!(count <= 16_384, "chart boundary sample limit exceeded");
                let backwards = co.sense == Sense::Reversed;
                if let Some(last) = ids.pop() {
                    ensure!(
                        last == if backwards {
                            edge[edge.len() - 1]
                        } else {
                            edge[0]
                        },
                        "unjoined loop {id}"
                    )
                }
                if backwards {
                    ids.extend(edge.iter().rev().copied())
                } else {
                    ids.extend_from_slice(edge)
                }
            }
            ensure!(
                ids.len() >= 4 && ids.first() == ids.last(),
                "unclosed loop {id}"
            );
            ids.pop();
            rings.push(ids);
        }
        ensure!(!rings.is_empty(), "face without boundaries");
        Ok((chart, rings))
    }
}

fn neutral(bytes: &[u8]) -> Result<CadIr> {
    let opts = ReadOptions {
        limits: cadmpeg_core::decode::DecodePolicy::service().limits,
        ..Default::default()
    };
    let (ir, report, _) = CadIr::read(bytes, &opts)?.without_sidecar();
    ensure!(report.is_empty(), "unexpected geometry normalization");
    Ok(ir)
}

fn cyclic(ids: &[usize]) -> impl Iterator<Item = (usize, usize)> + '_ {
    ids.iter().copied().zip(ids.iter().copied().cycle().skip(1))
}

impl Chart {
    fn apex(&self, p: P) -> bool {
        self.slope != 0.
            && dist(
                p,
                sub(self.origin, scale(self.normal, self.radius / self.slope)),
            ) < 1e-6
    }
    /// A singular cone has one collapsed edge at the apex and a repeated
    /// radial seam. Only support the full, circular, single-rim case.
    fn cap(&self, ring: &[usize], apex: usize, points: &[P], sense: Sense) -> Result<Vec<Tri>> {
        let mut ids = ring.to_vec();
        ids.rotate_left(apex);
        let (&tip, rim) = ids.split_first().context("empty cone")?;
        ensure!(
            rim.len() >= 9 && rim[0] == rim[rim.len() - 1],
            "partial cap or missing seam"
        );
        let level = self.uv(points[rim[0]])?[1];
        let mut angle = 0.;
        let mut triangles = Vec::new();
        for e in rim.windows(2) {
            let a = self.uv(points[e[0]])?;
            let mut b = self.uv(points[e[1]])?;
            b[0] += self.period() * ((a[0] - b[0]) / self.period()).round();
            let turn = (b[0] - a[0]) / self.radius;
            ensure!(
                (a[1] - level).abs() < 1e-6
                    && turn != 0.
                    && (angle == 0. || turn * angle > 0.)
                    && self.within_chord([a, a, b]),
                "irregular cone rim"
            );
            angle += turn;
            let mut t = [tip, e[0], e[1]];
            let [p, q, r] = t.map(|i| points[i]);
            let d = dot(cross(sub(q, p), sub(r, p)), self.outward(q));
            ensure!(d.abs() > 1e-14, "collapsed cone sector");
            if (d < 0.) == (sense == Sense::Forward) {
                t.swap(1, 2)
            }
            triangles.push(t);
        }
        ensure!((angle.abs() - TAU).abs() < 1e-7, "incomplete cone");
        Ok(triangles)
    }
    /// Bound the radial gap by projecting all three vertices onto one ray.
    /// A common angle exists if the three admissible angular intervals overlap.
    /// This handles cones with finer sampling at the larger rim.
    fn within_chord(&self, uv: [Uv; 3]) -> bool {
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for [u, v] in uv {
            let r = self.radius + self.slope * v;
            if r <= 0. {
                return false;
            }
            let delta = (1. - CHORD / r).max(-1.).acos();
            lo = lo.max(u / self.radius - delta);
            hi = hi.min(u / self.radius + delta);
        }
        lo <= hi
    }
    fn outward(&self, p: P) -> P {
        if self.radius == 0. {
            return self.normal;
        }
        let q = sub(p, self.origin);
        let radial = sub(q, scale(self.normal, dot(self.normal, q)));
        sub(
            radial,
            scale(self.normal, self.slope * dot(radial, radial).sqrt()),
        )
    }
    fn triangles(&self, rings: &[Vec<usize>], points: &[P], sense: Sense) -> Result<Vec<Tri>> {
        if self.slope != 0. {
            for ring in rings {
                if let Some(j) = ring.iter().position(|&i| self.apex(points[i])) {
                    ensure!(rings.len() == 1, "multiple cone rings");
                    return self.cap(ring, j, points, sense);
                }
            }
        }
        let charts: Vec<_> = rings
            .iter()
            .map(|r| self.ring(points, r))
            .collect::<Result<_>>()?;
        // Bias Delaunay diagonals along straight generators of ruled surfaces.
        // The chart metric guides triangulation only. Independently test the
        // angular span of every triangle against the radial tolerance below.
        let mut adjusted = charts.clone();
        if self.radius > 0. {
            for p in adjusted.iter_mut().flatten() {
                p[1] /= 1024.;
            }
        }
        let mut tris = uvmesh::triangulate(&adjusted)?;
        let ids: Vec<_> = rings.iter().flatten().copied().collect();
        let uv: Vec<_> = charts.into_iter().flatten().collect();
        for t in &mut tris {
            if self.radius > 0. {
                ensure!(
                    self.within_chord(t.map(|i| uv[i])),
                    "triangle exceeds angular chord tolerance"
                );
            }
            *t = t.map(|i| ids[i]);
            let [a, b, c] = t.map(|i| points[i]);
            let normal = cross(sub(b, a), sub(c, a));
            ensure!(
                dot(normal, self.outward(scale(add(a, add(b, c)), 1. / 3.))) > 0.,
                "folded chart triangle"
            );
            if sense == Sense::Reversed {
                t.swap(1, 2);
            }
        }
        Ok(tris)
    }
}

const MATCH: f64 = 1e-6;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Part {
    Entrance,
    Exit,
    OuterStep,
    InnerStep,
    BoreWall,
    ThroughWall,
}

/// Match all six boundaries per edited location in the *placed visible* BREP.
/// Pattern recovery already checks the independent raw terminal BREP and the
/// design intent. A mismatched placement or stale displayed body must fail.
struct Fill<'a> {
    pattern: &'a Pattern,
    found: BTreeSet<(usize, Part)>,
}
impl Fill<'_> {
    fn identify_ring(&self, points: &[P], ids: &[usize]) -> Result<Option<(usize, Part)>> {
        let p = self.pattern;
        let r = p.counterbore_mm * 0.5;
        let t = p.through_mm * 0.5;
        let mut found = None;
        for (i, &base) in p.centers.iter().enumerate() {
            for (part, level, radius, sign) in [
                (Part::Entrance, 0., r, 1.),
                (Part::Exit, p.thickness, t, -1.),
                (Part::OuterStep, p.depth_mm, r, -1.),
                (Part::InnerStep, p.depth_mm, t, 1.),
            ] {
                let center = add(base, scale(p.axis, level));
                if ids.len() < 8
                    || !ids.iter().all(|&id| {
                        let delta = sub(points[id], center);
                        dot(delta, p.axis).abs() < MATCH
                            && (dist(points[id], center) - radius).abs() < MATCH
                    })
                {
                    continue;
                }
                let signed = cyclic(ids)
                    .map(|(a, b)| {
                        dot(
                            cross(sub(points[a], center), sub(points[b], center)),
                            p.axis,
                        )
                    })
                    .sum::<f64>()
                    * 0.5;
                ensure!(
                    signed * sign > 0.
                        && (signed * sign - PI * radius * radius).abs() <= TAU * radius * CHORD,
                    "wrong ring orientation or incomplete circular trim"
                );
                ensure!(
                    found.replace((i, part)).is_none(),
                    "ambiguous circular trim"
                );
            }
        }
        Ok(found)
    }

    fn strip(
        &mut self,
        chart: &Chart,
        points: &[P],
        sense: Sense,
        rings: &mut Vec<Vec<usize>>,
    ) -> Result<()> {
        let p = self.pattern;
        let axial = dot(chart.normal, p.axis);
        if (axial.abs() - 1.).abs() > 1e-9 || chart.slope != 0. {
            return Ok(());
        }
        if chart.radius > 0. {
            for (i, &center) in p.centers.iter().enumerate() {
                let delta = sub(chart.origin, center);
                if dist(delta, scale(p.axis, dot(delta, p.axis))) >= MATCH {
                    continue;
                }
                for (part, lo, hi, radius) in [
                    (Part::BoreWall, 0., p.depth_mm, p.counterbore_mm * 0.5),
                    (
                        Part::ThroughWall,
                        p.depth_mm,
                        p.thickness,
                        p.through_mm * 0.5,
                    ),
                ] {
                    if (chart.radius - radius).abs() >= MATCH {
                        continue;
                    }
                    ensure!(
                        sense == Sense::Reversed && rings.len() == 1,
                        "not a simple inward-facing bore wall"
                    );
                    let ids = &rings[0];
                    let uv = chart.ring(points, ids)?;
                    let area = (0..uv.len())
                        .map(|j| {
                            let [x, y] = uv[j];
                            let [u, v] = uv[(j + 1) % uv.len()];
                            x * v - y * u
                        })
                        .sum::<f64>()
                        * 0.5;
                    ensure!(
                        (area + TAU * radius * (hi - lo)).abs() < MATCH * (radius + hi - lo)
                            && ids.iter().all(|&k| {
                                let h = dot(sub(points[k], center), p.axis);
                                h >= lo - MATCH && h <= hi + MATCH
                            }),
                        "wall dimensions disagree with native sketch"
                    );
                    ensure!(self.found.insert((i, part)), "duplicate bore wall");
                    rings.clear();
                    return Ok(());
                }
            }
            return Ok(());
        }

        let mut step = None;
        let mut keep = Vec::new();
        let original = rings.len();
        let outward = if sense == Sense::Forward {
            axial
        } else {
            -axial
        };
        for ids in std::mem::take(rings) {
            if let Some((i, part)) = self.identify_ring(points, &ids)? {
                ensure!(self.found.insert((i, part)), "duplicate bore trim");
                ensure!(
                    (part == Part::Exit) == (outward > 0.),
                    "bore face normal disagrees with sketch"
                );
                if matches!(part, Part::OuterStep | Part::InnerStep) {
                    ensure!(
                        step.replace(i).is_none_or(|prior| prior == i),
                        "counterbore annulus mismatch"
                    );
                }
            } else {
                keep.push(ids)
            }
        }
        ensure!(
            if step.is_some() {
                original == 2 && keep.is_empty()
            } else {
                !keep.is_empty()
            },
            "incomplete bore cap"
        );
        *rings = keep;
        Ok(())
    }
}

impl Mesh {
    fn assemble(
        body: String,
        samples: Vec<P>,
        mut faces: Vec<Tri>,
        source: &crate::model::Shape,
        pattern: Option<&Pattern>,
    ) -> Result<Self> {
        ensure!(!faces.is_empty(), "empty stock");
        let mut indices: Vec<_> = faces.iter().flatten().copied().collect();
        indices.sort_unstable();
        indices.dedup();
        indices.sort_by(|&a, &b| {
            let p = samples[a];
            let q = samples[b];
            p[0].total_cmp(&q[0])
                .then(p[1].total_cmp(&q[1]))
                .then(p[2].total_cmp(&q[2]))
        });
        let mut ids = vec![usize::MAX; samples.len()];
        let mut points = Vec::with_capacity(indices.len());
        for k in indices {
            let p = samples[k];
            ensure!(
                points.last() != Some(&p) && p.iter().all(|v| v.is_finite()),
                "coincident or invalid mesh vertices"
            );
            ids[k] = points.len();
            points.push(p);
        }
        for t in &mut faces {
            *t = t.map(|i| ids[i]);
            if t[1] < t[0] && t[1] < t[2] {
                t.rotate_left(1)
            } else if t[2] < t[0] {
                t.rotate_left(2)
            }
        }
        faces.sort_unstable();
        closed(points.len(), &faces)?;
        let origin = points[0];
        let mut bounds_mm = [origin, origin];
        for p in &points {
            for k in 0..3 {
                bounds_mm[0][k] = bounds_mm[0][k].min(p[k]);
                bounds_mm[1][k] = bounds_mm[1][k].max(p[k]);
            }
        }
        let mut volume_mm3 = 0.;
        let mut area = 0.;
        let mut moment = [0.; 3];
        for tri in &faces {
            let [a, b, c] = tri.map(|i| sub(points[i], origin));
            let n = cross(sub(b, a), sub(c, a));
            let d = dot(a, n) / 6.;
            let ar = dot(n, n).sqrt() * 0.5;
            ensure!(ar > 1e-12, "collapsed stock triangle");
            area += ar;
            volume_mm3 += d;
            moment = add(moment, scale(add(a, add(b, c)), d / 4.));
        }
        ensure!(volume_mm3 > 0., "nonpositive stock volume");
        let centroid = add(origin, scale(moment, 1. / volume_mm3));
        let mesh = Mesh {
            body,
            points,
            faces,
            volume_mm3,
            bounds_mm,
        };
        mesh.certify(source, pattern, area, centroid)?;
        Ok(mesh)
    }

    /// Compare with an independent BREP integration. Account analytically
    /// for the two filled cylindrical segments in each counterbored hole.
    fn certify(
        &self,
        source: &crate::model::Shape,
        pattern: Option<&Pattern>,
        area: f64,
        centroid: P,
    ) -> Result<()> {
        let mut volume = source.volume_mm3.context("missing BREP volume")?;
        let mut expected_area = source.area_mm2.context("missing BREP area")?;
        let mut moment = scale(source.centroid_mm.context("missing BREP centroid")?, volume);
        let bounds = source.bounds_mm.context("missing BREP bounds")?;
        ensure!(
            volume > 0. && expected_area > 0. && source.bounds_kind.as_deref() == Some("Tight"),
            "unreliable BREP measures"
        );
        let uncertainty = source
            .numeric_error_mm3
            .context("missing integration bound")?
            .abs()
            + source
                .model_uncertainty_mm3
                .context("missing BREP uncertainty")?
                .abs();
        ensure!(uncertainty / volume <= 0.0002, "BREP volume too uncertain");
        if let Some(p) = pattern {
            let r = p.counterbore_mm * 0.5;
            let t = p.through_mm * 0.5;
            for &base in &p.centers {
                for (radius, z0, z1) in [(r, 0., p.depth_mm), (t, p.depth_mm, p.thickness)] {
                    let dv = PI * radius * radius * (z1 - z0);
                    moment = add(moment, scale(add(base, scale(p.axis, (z0 + z1) * 0.5)), dv));
                    volume += dv;
                    expected_area -= TAU * radius * (z1 - z0);
                }
                expected_area += TAU * t * t;
            }
        }
        let centroid_error = dist(centroid, scale(moment, 1. / volume));
        let bound_error = bounds
            .iter()
            .flatten()
            .zip(self.bounds_mm.iter().flatten())
            .map(|(a, b)| (a - b).abs())
            .fold(0., f64::max);
        let volume_error = (self.volume_mm3 / volume - 1.).abs();
        let area_error = (area / expected_area - 1.).abs();
        ensure!(
            volume_error + uncertainty / volume <= 0.0002
                && area_error <= 0.0002
                && centroid_error <= 2. * CHORD
                && bound_error <= 1.25 * CHORD,
            "stock differs from BREP: relative volume {volume_error}, relative area {area_error}, centroid {centroid_error} mm, bounds {bound_error} mm"
        );
        Ok(())
    }
}

/// Each link is a single directed cycle. This tests both orientations of
/// every incident edge and also rules out pinched or disconnected shells.
fn closed(count: usize, faces: &[Tri]) -> Result<()> {
    let mut links = vec![BTreeMap::new(); count];
    for &[a, b, c] in faces {
        for [i, j, k] in [[a, b, c], [b, c, a], [c, a, b]] {
            ensure!(links[i].insert(j, k).is_none(), "reused directed edge");
        }
    }
    let mut stack = vec![0];
    let mut visited = vec![false; count];
    while let Some(i) = stack.pop() {
        if std::mem::replace(&mut visited[i], true) {
            continue;
        }
        let link = &mut links[i];
        let start = *link.keys().next().context("isolated vertex")?;
        let mut j = start;
        loop {
            if !visited[j] {
                stack.push(j)
            }
            j = link.remove(&j).context("unmatched triangle edge")?;
            if j == start {
                break;
            }
        }
        ensure!(link.is_empty(), "pinched stock vertex");
    }
    ensure!(visited.iter().all(|&v| v), "disconnected stock shell");
    Ok(())
}

pub(super) fn stock(bytes: &[u8], pattern: &Pattern) -> Result<Vec<Mesh>> {
    ensure!(
        (1..=1024).contains(&pattern.centers.len())
            && (dot(pattern.axis, pattern.axis) - 1.).abs() < 1e-9
            && pattern.through_mm > 0.
            && pattern.through_mm < pattern.counterbore_mm
            && pattern.depth_mm > 0.
            && pattern.depth_mm < pattern.thickness,
        "invalid counterbore parameters"
    );
    let (payload, expected) = visibility::project(bytes)?;
    let ir = neutral(&payload)?;
    ensure!(
        ir.geometry.faces.len() <= 4096 && ir.geometry.edges.len() <= 16384,
        "stock complexity limit exceeded"
    );
    let mut doc = crate::model::Document::new("cadir", &[]);
    crate::native::measure(
        &mut doc,
        cadmpeg_measure::MeasureInput {
            ir: &ir,
            fidelity: None,
            geometry_transferred: true,
        },
    )?;
    let g = &ir.geometry;
    ensure!(
        (1..=64).contains(&g.bodies.len()) && doc.bodies.len() == g.bodies.len(),
        "unsupported visible body selection"
    );
    let mut placed = BTreeSet::new();
    for o in &ir.model.occurrences {
        ensure!(
            o.transform.unwrap_or_default() == Default::default()
                && placed.insert(o.prototype.as_str())
                && o.overrides.is_empty()
                && o.suppressed != Some(true)
                && o.visible != Some(false),
            "unsupported body placement or reuse"
        );
    }
    let idx = ModelIndex::new_model_only(&ir);
    let mut names = BTreeSet::new();
    let mut stock = Vec::new();
    for b in &g.bodies {
        ensure!(
            b.transform.unwrap_or_default() == Default::default(),
            "unsupported body transform"
        );
        let def = one(ir
            .model
            .product_definitions
            .iter()
            .filter(|d| d.bodies.contains(&b.id)))?;
        let name = def.source_name.as_deref().context("missing body name")?;
        ensure!(
            names.insert(name) && def.bodies.len() == 1,
            "ambiguous body identity"
        );
        let region = one(g.regions.iter().filter(|r| r.body == b.id))?;
        let shell = one(g.shells.iter().filter(|s| s.region == region.id))?;
        ensure!(
            region.unstated.is_none() && shell.unstated.is_none() && shell.members.is_empty(),
            "partial shell"
        );
        let source = &one(doc.bodies.iter().filter(|x| x.id == b.id.as_str()))?.shape;
        let target = (name == pattern.body).then_some(pattern);
        let mut fill = Fill {
            pattern,
            found: BTreeSet::new(),
        };
        let mut sampling = Sampling::default();
        let mut faces = Vec::new();
        for face in g.faces.iter().filter(|f| f.shell == shell.id) {
            let (chart, mut rings) = sampling.face(&idx, face)?;
            if target.is_some() {
                fill.strip(&chart, &sampling.points, face.sense, &mut rings)?;
                if rings.is_empty() {
                    continue;
                }
            }
            faces.extend(
                chart
                    .triangles(&rings, &sampling.points, face.sense)
                    .with_context(|| format!("triangulate {}", face.id))?,
            );
        }
        if target.is_some() {
            ensure!(
                !pattern.centers.is_empty() && fill.found.len() == 6 * pattern.centers.len(),
                "incomplete counterbore evidence"
            );
        }
        stock.push(
            Mesh::assemble(name.to_owned(), sampling.points, faces, source, target)
                .with_context(|| format!("certify {name}"))?,
        );
    }
    ensure!(
        names.contains(pattern.body.as_str()),
        "editable body is hidden or absent"
    );
    ensure!(
        expected.len() == names.len() && expected.iter().all(|s| names.contains(s.as_str())),
        "displayed solids disagree with body visibility"
    );
    stock.sort_by(|a, b| a.body.cmp(&b.body));
    Ok(stock)
}

fn one<T>(mut rows: impl Iterator<Item = T>) -> Result<T> {
    let r = rows.next().context("missing stock relation")?;
    ensure!(rows.next().is_none(), "ambiguous stock relation");
    Ok(r)
}
