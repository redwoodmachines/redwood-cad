//! Motion bounds for a verified pattern drilled along local +Z.
//! The caller establishes the actual cut and ownership. These bounds protect
//! the arrangement of stock surfaces near the cutters. Recompute after edits.
use anyhow::{Context, Result, bail, ensure};
use cadmpeg_ir::{
    CadIr,
    geometry::{
        CurveGeometry, SolvedCurveGeometry as Curve, SolvedSurfaceGeometry as Surface,
        SurfaceGeometry,
    },
    index::{ModelIndex, StandardIndex},
    math::{Point3, Vector3},
    topology::{BodyKind, Edge, Sense},
    transform::Transform,
};
use std::{collections::BTreeMap, f64::consts::TAU};

type P = [f64; 3];
const ZERO: f64 = 1e-11;
const TOL: f64 = 1e-3;
const RESERVE: f64 = 10. * TOL;
const ORIGIN: P = [0.; 3];
fn bounded(p: P) -> bool {
    p.iter().all(|x| x.is_finite() && x.abs() <= 1e5)
}
fn xy(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
fn same(a: P, b: P) -> bool {
    xy(a, b) < TOL && (a[2] - b[2]).abs() < TOL
}
fn axial(v: P) -> bool {
    xy(v, ORIGIN) < ZERO && (v[2].abs() - 1.).abs() < ZERO
}
fn point(t: Transform, p: Point3) -> Result<P> {
    let p = t.apply_point(p).context("stock point transform")?.get();
    let a = [p.x, p.y, p.z];
    ensure!(bounded(a), "stock point out of bounds");
    Ok(a)
}
fn direction(t: Transform, v: Vector3) -> Result<P> {
    ensure!(t.is_proper_rigid(), "non-isometric stock placement");
    let v = t
        .apply_vector(v)
        .context("stock direction transform")?
        .get();
    Ok([v.x, v.y, v.z])
}

#[derive(Clone, Copy)]
enum Wall {
    Flat(f64, bool),
    Side(P, P),
    Round(P, f64),
}
impl Wall {
    fn on(self, p: P) -> bool {
        match self {
            Self::Flat(z, _) => (p[2] - z).abs() < TOL,
            Self::Side(o, n) => ((p[0] - o[0]) * n[0] + (p[1] - o[1]) * n[1]).abs() < TOL,
            Self::Round(o, r) => (xy(o, p) - r).abs() < TOL,
        }
    }
}
fn carrier(g: &SurfaceGeometry) -> Result<Wall> {
    let mut geom = match g {
        SurfaceGeometry::Solved(s) | SurfaceGeometry::Procedural { cache: Some(s), .. } => s,
        _ => bail!("unresolved stock surface"),
    };
    let mut t = Transform::identity();
    while let Surface::Transformed(s) = geom {
        t = t
            .compose(*s.transform())
            .context("stock surface placement")?;
        geom = s.basis();
    }
    Ok(match geom {
        Surface::Plane(s) => {
            let n = direction(t, *s.frame().axis().as_raw())?;
            let o = point(t, s.origin().get())?;
            if axial(n) {
                Wall::Flat(o[2], n[2] > 0.)
            } else {
                ensure!(n[2].abs() < ZERO, "oblique stock face");
                Wall::Side(o, n)
            }
        }
        Surface::Cylinder(s) => {
            ensure!(
                axial(direction(t, *s.frame().axis().as_raw())?) && s.radius().get() <= 1e5,
                "invalid stock cylinder"
            );
            Wall::Round(point(t, s.origin().get())?, s.radius().get())
        }
        _ => bail!("stock is not an axial extrusion"),
    })
}

#[derive(Clone, Copy)]
struct Arc {
    center: P,
    r: f64,
    start: f64,
    span: f64,
}
impl Arc {
    fn complete(self) -> bool {
        (self.span - TAU).abs() < 1e-7
    }
}
enum Trim {
    Line(P, P),
    Arc(Arc),
    Other,
}
fn trim(idx: &ModelIndex<'_>, edge: &Edge, wall: Wall) -> Result<Trim> {
    let ends = edge.ends.as_ref().context("open stock edge")?;
    let vertex = |id: &str| -> Result<P> {
        let p = idx.vertex_position(id).context("stock vertex")?.0;
        let p = [p.x, p.y, p.z];
        ensure!(bounded(p) && wall.on(p), "stock vertex off carrier");
        Ok(p)
    };
    let a = vertex(ends.start.as_str())?;
    let b = vertex(ends.end.as_str())?;
    let fits = |p, q| (same(a, p) && same(b, q)) || (same(a, q) && same(b, p));
    let curve = idx
        .curves(
            edge.curve().context("stock edge curve")?.as_str(),
            StandardIndex,
        )
        .context("missing stock curve")?;
    let mut geom = match &curve.geometry {
        CurveGeometry::Solved(c) | CurveGeometry::Procedural { cache: Some(c), .. } => c,
        _ => bail!("unresolved stock curve"),
    };
    let mut t = Transform::identity();
    while let Curve::Transformed(c) = geom {
        t = t.compose(*c.transform()).context("stock edge placement")?;
        geom = c.basis();
    }
    let [u, v] = edge.param_range().context("unbounded stock edge")?.get();
    ensure!(u.abs() <= 1e5 && v.abs() <= 1e5, "out of range stock trim");
    Ok(match geom {
        Curve::Line(l) => {
            let o = point(t, l.origin().get())?;
            let n = direction(t, *l.direction().as_raw())?;
            let at = |s: f64| std::array::from_fn(|i| o[i] + s * n[i]);
            ensure!(fits(at(u), at(v)), "detached stock line");
            Trim::Line(a, b)
        }
        Curve::Circle(c) => {
            let center = point(t, c.center().get())?;
            let r = c.radius().get();
            let axis = direction(t, *c.frame().axis().as_raw())?;
            let x = direction(t, *c.frame().reference().as_raw())?;
            let y = direction(t, *c.frame().binormal().as_raw())?;
            ensure!(axial(axis) && r <= 1e5, "non-horizontal stock arc");
            let at = |s: f64| {
                let (sin, cos) = s.sin_cos();
                std::array::from_fn(|i| center[i] + r * (cos * x[i] + sin * y[i]))
            };
            let (p, q) = (at(u), at(v));
            let span = (v - u).abs();
            ensure!(
                fits(p, q) && span > ZERO && span <= TAU + 1e-7,
                "detached stock arc"
            );
            let start = if (v - u) * axis[2] > 0. { p } else { q };
            let start = (start[1] - center[1])
                .atan2(start[0] - center[0])
                .rem_euclid(TAU);
            Trim::Arc(Arc {
                center,
                r,
                start,
                span,
            })
        }
        // A cylinder's entire XY carrier bounds even a spline-trimmed patch.
        Curve::Nurbs(_) if matches!(wall, Wall::Round(..)) => Trim::Other,
        _ => bail!("unsupported stock trim"),
    })
}

// A plane through the drill-tip interval may be skipped only if its two
// concentric loops are complete full turns outside every possible drill.
fn full_ring(trims: &[Trim]) -> Option<f64> {
    let mut arcs = trims
        .iter()
        .map(|t| match t {
            Trim::Arc(a) => Some(*a),
            _ => None,
        })
        .collect::<Option<Vec<_>>>()?;
    let r = arcs.first()?.r;
    if arcs
        .iter()
        .any(|a| xy(a.center, ORIGIN) > ZERO || (a.r - r).abs() > 1e-7)
    {
        return None;
    }
    arcs.sort_by(|a, b| a.start.total_cmp(&b.start));
    let mut cursor = arcs[0].start;
    for arc in &arcs {
        if (arc.start - cursor).abs() > 1e-7 {
            return None;
        }
        cursor += arc.span;
    }
    ((cursor - arcs[0].start - TAU).abs() < 1e-7).then_some(r)
}

enum Barrier {
    Level { z: f64, inner: f64 },
    Segment(P, P),
    Circle { center: P, r: f64, seam: Option<P> },
}
fn closed_seam(trims: &[Trim], center: P, r: f64) -> Option<P> {
    if xy(center, ORIGIN) > ZERO || trims.len() != 4 {
        return None;
    }
    let mut rings = Vec::new();
    let mut seams = Vec::new();
    for trim in trims {
        match trim {
            Trim::Arc(a)
                if a.complete() && xy(a.center, center) < ZERO && (a.r - r).abs() < 1e-7 =>
            {
                rings.push(a.center[2])
            }
            Trim::Line(a, b) if xy(*a, *b) < ZERO => seams.push((*a, *b)),
            _ => return None,
        }
    }
    if rings.len() != 2 || seams.len() != 2 || (rings[0] - rings[1]).abs() < TOL {
        return None;
    }
    let (a, b) = seams[0];
    (seams
        .iter()
        .all(|(p, q)| xy(*p, a) < TOL && xy(*q, a) < TOL)
        && rings
            .iter()
            .all(|z| (*z - a[2]).abs() < TOL || (*z - b[2]).abs() < TOL))
    .then_some(a)
}

pub(super) struct Stock {
    barriers: Vec<Barrier>,
    caps: Vec<Cap>,
    rings: Vec<Band>,
    exact_sections: bool,
}
struct Cap {
    z: f64,
    up: bool,
    loops: Vec<Vec<Trim>>,
}
struct Band {
    z: [f64; 2],
    radius: f64,
    outer: bool,
    joined: bool,
}

pub(super) fn inspect(ir: &CadIr) -> Result<Stock> {
    let g = &ir.geometry;
    ensure!(
        g.bodies.len() == 1
            && g.bodies[0].kind == BodyKind::Solid
            && g.bodies[0].transform.is_none()
            && g.regions.len() == 1
            && g.regions[0].body == g.bodies[0].id
            && g.shells.len() == 1
            && g.shells[0].members.is_empty()
            && g.shells[0].region == g.regions[0].id
            && g.regions[0].stated_shells().eq([&g.shells[0].id])
            && (1..=8192).contains(&g.faces.len())
            && g.bodies[0].unstated.is_none()
            && g.regions[0].unstated.is_none()
            && g.shells[0].unstated.is_none()
            && g.coedges.len() <= 65536
            && g.coedges.len() == 2 * g.edges.len(),
        "stock must be one complete solid"
    );
    let max_tol = g
        .faces
        .iter()
        .map(|f| f.tolerance)
        .chain(g.edges.iter().map(|e| e.tolerance))
        .chain(g.vertices.iter().map(|v| v.tolerance))
        .flatten()
        .map(|p| p.get())
        .fold(ir.tolerances.linear.get(), f64::max);
    ensure!(max_tol <= TOL, "stock exceeds admitted tolerance");
    let idx = ModelIndex::new_model_only(ir);
    let mut uses = BTreeMap::new();
    let mut result = Vec::new();
    let mut caps = Vec::new();
    let mut rings = Vec::new();
    let mut exact_sections = true;
    let mut ring_edges = Vec::new();
    for face in &g.faces {
        ensure!(face.shell == g.shells[0].id, "foreign stock face");
        let surface = idx
            .surfaces(face.surface.as_str(), StandardIndex)
            .context("stock surface")?;
        let wall = carrier(&surface.geometry)?;
        let mut loops = Vec::new();
        let mut seam_edges = Vec::new();
        let mut arc_edges = Vec::new();
        for lid in face
            .loops
            .boundary()
            .context("incomplete stock face")?
            .iter()
        {
            let l = idx
                .loops(lid.as_str(), StandardIndex)
                .context("stock loop")?;
            ensure!(
                l.face == face.id && !l.coedges().is_empty(),
                "detached stock loop"
            );
            let mut pieces = Vec::new();
            let mut degree = BTreeMap::new();
            for id in l.coedges() {
                let co = idx
                    .coedges(id.as_str(), StandardIndex)
                    .context("stock coedge")?;
                ensure!(
                    co.owner_loop == *lid && co.use_curve.is_none(),
                    "unsupported stock edge use"
                );
                let e = idx
                    .edges(co.edge.as_str(), StandardIndex)
                    .context("stock edge")?;
                let flags: &mut Vec<(Sense, bool)> = uses.entry(e.id.as_str()).or_default();
                flags.push((co.sense, matches!(wall, Wall::Flat(..))));
                if matches!(wall, Wall::Flat(..)) {
                    let ends = e.ends.as_ref().context("open stock cap")?;
                    for v in [&ends.start, &ends.end] {
                        *degree.entry(v.as_str()).or_insert(0usize) += 1;
                    }
                }
                let part = trim(&idx, e, wall)?;
                match (wall, &part) {
                    (Wall::Round(..), Trim::Line(..)) => seam_edges.push(e.id.as_str()),
                    (Wall::Side(..), Trim::Line(a, b)) => result.push(Barrier::Segment(*a, *b)),
                    (Wall::Side(..), _) => bail!("curved trim on vertical plane"),
                    (Wall::Round(c, r), Trim::Arc(a)) => {
                        ensure!(
                            xy(c, a.center) < TOL && (r - a.r).abs() < TOL,
                            "stock arc off cylinder"
                        );
                        if xy(c, ORIGIN) < TOL || xy(a.center, ORIGIN) < TOL {
                            exact_sections &=
                                xy(c, a.center) < SAME_LEVEL && (r - a.r).abs() < SAME_LEVEL;
                        }
                        arc_edges.push(e.id.as_str());
                    }
                    (Wall::Flat(z, _), Trim::Arc(a)) => {
                        ensure!((z - a.center[2]).abs() < TOL, "stock arc off cap");
                        if xy(a.center, ORIGIN) < TOL {
                            exact_sections &= (z - a.center[2]).abs() < SAME_LEVEL;
                        }
                    }
                    _ => (),
                }
                pieces.push(part);
            }
            exact_sections &= degree.values().all(|&d| d == 2);
            loops.push(pieces);
        }
        ensure!(!loops.is_empty(), "empty stock face");
        match wall {
            Wall::Side(..) => (),
            Wall::Flat(z, positive) => {
                let inner = match loops.as_slice() {
                    [one, two] => match (full_ring(one), full_ring(two)) {
                        (Some(a), Some(b)) if (a - b).abs() > TOL => a.min(b),
                        _ => 0.,
                    },
                    _ => 0.,
                };
                result.push(Barrier::Level { z, inner });
                caps.push(Cap {
                    z,
                    up: positive == (face.sense == Sense::Forward),
                    loops,
                });
            }
            Wall::Round(center, r) => {
                let seam = if loops.len() == 1 {
                    closed_seam(&loops[0], center, r)
                } else {
                    None
                };
                result.push(Barrier::Circle { center, r, seam });
                if seam.is_some() {
                    ring_edges.extend(arc_edges);
                    let mut heights = loops[0].iter().filter_map(|t| {
                        if let Trim::Arc(a) = t {
                            Some(a.center[2])
                        } else {
                            None
                        }
                    });
                    let mut z = [
                        heights.next().context("missing stock ring")?,
                        heights.next().context("missing paired stock ring")?,
                    ];
                    z.sort_by(f64::total_cmp);
                    rings.push(Band {
                        z,
                        radius: r,
                        outer: face.sense == Sense::Forward,
                        joined: matches!(seam_edges.as_slice(),[a,b] if a==b),
                    });
                }
            }
        }
    }
    // Every horizontal face is bounded by lateral walls. No change to its
    // incidence is possible without crossing one of those walls.
    ensure!(
        uses.len() == g.edges.len()
            && uses
                .values()
                .all(|u| u.len() == 2 && u[0].0 != u[1].0 && !(u[0].1 && u[1].1)),
        "non-manifold stock boundary"
    );
    // The full rings that establish a clipping radius must end on actual
    // horizontal caps. Do not infer a boss from a carrier alone.
    exact_sections &= ring_edges.iter().all(|edge| {
        uses.get(edge)
            .is_some_and(|u| u.iter().any(|(_, flat)| *flat))
    });
    Ok(Stock {
        exact_sections,
        barriers: result,
        caps,
        rings,
    })
}

fn segment_distance(p: P, a: P, b: P) -> f64 {
    let (u, v) = (b[0] - a[0], b[1] - a[1]);
    let n = u * u + v * v;
    if n == 0. {
        return xy(p, a);
    }
    let t = (((p[0] - a[0]) * u + (p[1] - a[1]) * v) / n).clamp(0., 1.);
    xy(p, [a[0] + t * u, a[1] + t * v, 0.])
}

/// Symmetric limits (radial mm, angle degrees, depth mm). Relative to the
/// same attested input, require |dr|/radial + |da|/angle <= 1 and |dz| <= depth.
/// Rotate all centers rigidly about the local origin, then move the selected
/// antipodal pair along their new radii. For each center, displacement is
/// bounded by R*|da in radians| + |dr|. Each planar or cylindrical obstruction
/// supplies both bounds using the same gap. The weighted sum spends that
/// gap at most once. A common rotation preserves distances between drills.
/// `nominal_depth_mm` ends the cylinder, `drill_extent_mm` ends its cone.
pub(super) fn limits(
    stock: &Stock,
    centers_mm: &[P],
    radial_pair: [usize; 2],
    diameter_mm: f64,
    nominal_depth_mm: f64,
    drill_extent_mm: f64,
) -> Result<(f64, f64, f64)> {
    let c = centers_mm;
    let [i, j] = radial_pair;
    ensure!(
        (2..=128).contains(&c.len()) && i < c.len() && j < c.len() && i != j,
        "invalid radial pair"
    );
    let z0 = c[0][2];
    ensure!(
        bounded([diameter_mm, nominal_depth_mm, drill_extent_mm])
            && diameter_mm > RESERVE
            && nominal_depth_mm > RESERVE
            && drill_extent_mm > nominal_depth_mm
            && c.iter()
                .all(|&p| bounded(p) && (p[2] - z0).abs() < ZERO && xy(p, ORIGIN) > RESERVE)
            && (c[i][0] + c[j][0]).hypot(c[i][1] + c[j][1]) < 1e-7,
        "invalid axial drill pattern"
    );
    let r = diameter_mm / 2.;
    let shoulder = z0 + nominal_depth_mm;
    let tip = z0 + drill_extent_mm;
    let walls = &stock.barriers;
    let mut radial = xy(c[i], ORIGIN) - RESERVE;
    let mut angle = f64::INFINITY;
    for (k, &p) in c.iter().enumerate() {
        let moving = radial_pair.contains(&k);
        for (l, &q) in c[..k].iter().enumerate() {
            let gap = xy(p, q) - diameter_mm - RESERVE;
            ensure!(gap > 0., "overlapping drill envelopes");
            let closing = usize::from(moving) + usize::from(radial_pair.contains(&l));
            if closing != 0 {
                radial = radial.min(gap / closing as f64);
            }
        }
        let reach = xy(p, ORIGIN);
        for wall in walls {
            let (distance, rotation_distance) = match *wall {
                Barrier::Level { .. } => continue,
                // The XY projection of a bounded vertical plane is covered
                // by its projected trim segments, including any cutouts.
                Barrier::Segment(a, b) => {
                    let d = segment_distance(p, a, b);
                    (d, d)
                }
                Barrier::Circle {
                    center,
                    r: radius,
                    seam,
                } => {
                    let d = (xy(p, center) - radius).abs();
                    // Rotation preserves incidence with complete concentric
                    // cylinders. Their seam still must not cross a drill.
                    (d, seam.map_or(d, |s| xy(p, s)))
                }
            };
            if moving {
                radial = radial.min(distance - r - RESERVE);
            }
            // A rotation through t radians moves a center at most reach*t.
            angle = angle.min((rotation_distance - r - RESERVE) / reach);
        }
    }
    // Rotation preserves radius. Include every possible radial displacement
    // in the swept footprint before excluding any horizontal annulus. Every
    // other cap must stay wholly above or below the complete taper interval.
    // All admitted lateral carriers are vertical, so the same projection
    // bounds remain valid at every admitted depth.
    let outer = c
        .iter()
        .enumerate()
        .map(|(k, &p)| {
            xy(p, ORIGIN)
                + r
                + if radial_pair.contains(&k) {
                    radial.max(0.)
                } else {
                    0.
                }
        })
        .fold(0f64, f64::max);
    let mut depth = nominal_depth_mm - RESERVE;
    for wall in walls {
        if let Barrier::Level { z, inner } = *wall
            && inner <= outer + RESERVE
        {
            depth = depth.min((shoulder - z).max(z - tip) - RESERVE);
        }
    }
    // Leave 1% of the certified gap unspent before rounding inward to
    // micrometres or millidegrees. Edits exactly at a limit should still
    // leave enough room to measure the new configuration.
    let inward = |x: f64| (x * 0.99 * 1000.).floor() / 1000.;
    let bounds = (inward(radial), inward(angle.to_degrees()), inward(depth));
    ensure!(
        bounds.0 > 0. && bounds.1 > 0. && bounds.2 > 0. && bounds.1.is_finite(),
        "no positive stock clearance {bounds:?}"
    );
    Ok(bounds)
}

/// A body-local annulus valid over the cutter footprints only. Distances are
/// in mm and heights are relative to the common drill entrance. Virtual
/// radii close the local integration domain and are not stock edges.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxialLayer {
    pub z_low: f64,
    pub z_high: f64,
    pub inner_radius_mm: f64,
    pub outer_radius_mm: f64,
    pub inner_virtual: bool,
    pub outer_virtual: bool,
}

impl Cap {
    // Cast a horizontal ray in the plane of this cap. Use exact line and
    // arc intersections, retrying on tangencies or near a trim endpoint.
    fn ray(&self, p: P, bearing: f64) -> Option<bool> {
        let (s, c) = bearing.sin_cos();
        let local = |q: P| {
            let (x, y) = (q[0] - p[0], q[1] - p[1]);
            (x * c + y * s, y * c - x * s)
        };
        let mut inside = false;
        for t in self.loops.iter().flatten() {
            match t {
                Trim::Line(a, b) => {
                    let ((x, y), (u, v)) = (local(*a), local(*b));
                    if y.abs() < TOL || v.abs() < TOL {
                        return None;
                    }
                    if (y > 0.) != (v > 0.) {
                        let hit = x + (u - x) * (y / (y - v));
                        if hit.abs() < TOL {
                            return None;
                        }
                        inside ^= hit > 0.;
                    }
                }
                Trim::Arc(a) => {
                    let (x, y) = local(a.center);
                    let gap = a.r - y.abs();
                    if gap < -TOL {
                        continue;
                    }
                    if gap < TOL {
                        return None;
                    }
                    if !a.complete() {
                        for end in [a.start, a.start + a.span] {
                            if (y + a.r * (end - bearing).sin()).abs() < TOL {
                                return None;
                            }
                        }
                    }
                    let dx = (gap * (a.r + y.abs())).sqrt();
                    for offset in [-dx, dx] {
                        let angle = (bearing + (-y).atan2(offset) - a.start).rem_euclid(TAU);
                        if a.complete() || angle < a.span {
                            let hit = x + offset;
                            if hit.abs() < TOL {
                                return None;
                            }
                            inside ^= hit > 0.;
                        }
                    }
                }
                Trim::Other => return None,
            }
        }
        Some(inside)
    }
    fn covers(&self, p: P) -> Result<bool> {
        let mut rays = (0..23).filter_map(|i| self.ray(p, (i as f64 + 0.25) * TAU / 23.));
        let inside = rays.next().context("ambiguous axial probe")?;
        ensure!(rays.next() == Some(inside), "ambiguous stock cap winding");
        Ok(inside)
    }
}

const SAME_LEVEL: f64 = 1e-7;
impl Stock {
    fn cover(&self, centers: &[P], r: f64) -> Result<f64> {
        let mut bound = 0_f64;
        for wall in &self.barriers {
            match *wall {
                Barrier::Level { .. } => (),
                Barrier::Segment(a, b) => {
                    bound = bound.max(xy(a, ORIGIN)).max(xy(b, ORIGIN));
                    ensure!(
                        centers
                            .iter()
                            .all(|&p| segment_distance(p, a, b) > r + RESERVE),
                        "drill crosses stock side"
                    );
                }
                Barrier::Circle {
                    center,
                    r: radius,
                    seam,
                } => {
                    bound = bound.max(xy(center, ORIGIN) + radius);
                    for &p in centers {
                        let d = (xy(p, center) - radius).abs();
                        ensure!(d > RESERVE, "axial probe lies on a stock wall");
                        ensure!(
                            d > r + RESERVE || seam.is_some_and(|s| xy(p, s) > r + RESERVE),
                            "unproved non-concentric stock clipping"
                        );
                    }
                }
            }
        }
        // Stock-only, so the integration boundary stays fixed across edits.
        // limits() allows radial travel strictly less than the moved radius.
        // Thus twice the largest initial radius bounds all future centers.
        let cover = (bound.ceil() as u32 + 1).next_power_of_two() as f64;
        ensure!(
            centers
                .iter()
                .all(|&p| 2. * xy(p, ORIGIN) + r + RESERVE < cover),
            "virtual radius fails to cover motion"
        );
        Ok(cover)
    }
    fn column_exit(&self, p: P) -> Result<f64> {
        let mut hits = Vec::new();
        for cap in &self.caps {
            if cap.covers(p)? {
                hits.push((cap.z, cap.up));
            }
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        ensure!(
            matches!(hits.as_slice(),[(z0,false),(z1,true)] if (*z0-p[2]).abs()<SAME_LEVEL && *z1>*z0+TOL),
            "stock probe does not enter and exit exactly once: {hits:?}"
        );
        Ok(hits[1].0)
    }
    fn clipping(&self, z: f64, outer: bool) -> Result<Option<f64>> {
        let mut bands = self
            .rings
            .iter()
            .filter(|b| b.outer == outer && b.z[0] < z && z < b.z[1]);
        let r = bands.next().map(|b| b.radius);
        ensure!(bands.next().is_none(), "multiple nested annular volumes");
        Ok(r)
    }
}

/// Recover actual clipping radii for non-overlapping drills. For each axial
/// interval, all walls meeting any drill disk must be complete concentric
/// cylinders. One oriented stock probe per disk then fixes which side holds
/// material. This rules out a missed step, void or locally detached boss.
/// The final interval ends at a stock boundary, never at the movable apex.
pub(super) fn layers(
    stock: &Stock,
    centers_mm: &[P],
    diameter_mm: f64,
    apex_depth_mm: f64,
) -> Result<Vec<AxialLayer>> {
    let c = centers_mm;
    ensure!(
        (1..=128).contains(&c.len())
            && bounded([diameter_mm, apex_depth_mm, 0.])
            && diameter_mm > RESERVE
            && apex_depth_mm > RESERVE,
        "invalid stock probe pattern"
    );
    let z0 = c[0][2];
    let r = diameter_mm / 2.;
    for (i, &p) in c.iter().enumerate() {
        ensure!(
            bounded(p) && (p[2] - z0).abs() < ZERO && xy(p, ORIGIN) > r + RESERVE,
            "invalid stock probe center"
        );
        ensure!(
            c[..i].iter().all(|&q| xy(p, q) > diameter_mm + RESERVE),
            "overlapping drills"
        );
    }
    ensure!(
        stock.exact_sections,
        "unproved stock ring topology or radius"
    );
    ensure!(
        stock.rings.iter().all(|b| b.joined),
        "unpaired cylindrical seam"
    );
    let cover = stock.cover(c, r)?;
    let exits = c
        .iter()
        .map(|&p| stock.column_exit(p))
        .collect::<Result<Vec<_>>>()?;
    let mut heights: Vec<_> = stock
        .caps
        .iter()
        .map(|cap| cap.z)
        .chain(stock.rings.iter().flat_map(|band| band.z))
        .collect();
    heights.sort_by(f64::total_cmp);
    heights.dedup_by(|a, b| (*a - *b).abs() < SAME_LEVEL);
    ensure!(
        heights
            .first()
            .is_some_and(|z| (*z - z0).abs() < SAME_LEVEL)
            && heights.last().is_some_and(|z| *z > z0 + apex_depth_mm),
        "unbracketed drilling interval"
    );
    let mut out = Vec::<AxialLayer>::new();
    for pair in heights.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        ensure!(b - a > TOL, "indistinguishable stock levels");
        let mid = (a + b) * 0.5;
        let inner = stock.clipping(mid, false)?;
        let outer = stock.clipping(mid, true)?;
        let (lo, hi) = (inner.unwrap_or(0.), outer.unwrap_or(cover));
        ensure!(hi > lo + TOL, "inverted stock radii");
        for (&p, &exit) in c.iter().zip(&exits) {
            let radius = xy(p, ORIGIN);
            ensure!(
                (radius > lo && radius < hi) == (mid < exit),
                "unproved stock occupancy"
            );
        }
        let interval = AxialLayer {
            z_low: a - z0,
            z_high: b - z0,
            inner_radius_mm: lo,
            outer_radius_mm: hi,
            inner_virtual: inner.is_none(),
            outer_virtual: outer.is_none(),
        };
        if let Some(last) = out.last_mut()
            && last.inner_virtual == interval.inner_virtual
            && last.outer_virtual == interval.outer_virtual
            && last.inner_radius_mm == lo
            && last.outer_radius_mm == hi
        {
            last.z_high = interval.z_high;
        } else {
            out.push(interval);
        }
    }
    out.retain(|l| l.z_low < apex_depth_mm);
    let first = out.first_mut().context("no proven stock layer")?;
    first.z_low = 0.;
    ensure!(
        c.iter().all(|&p| {
            let d = xy(p, ORIGIN);
            d - r > first.inner_radius_mm + RESERVE && d + r < first.outer_radius_mm - RESERVE
        }),
        "incomplete drill entrance"
    );
    Ok(out)
}
