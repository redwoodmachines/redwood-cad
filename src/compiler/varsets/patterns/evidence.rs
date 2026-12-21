//! Attest the local cut in the terminal body, including both circular trims,
//! their planar neighbors and material clearance. CADIR IDs are used only
//! inside this particular decoded body and are never shared between saves.
use super::*;
use cadmpeg_codec_freecad::{FcstdDocumentBuilder, FcstdPropertyValue};
use cadmpeg_ir::{
    geometry::{
        CurveGeometry, SolvedCurveGeometry as Curve, SolvedSurfaceGeometry as Surface,
        SurfaceGeometry,
    },
    index::{ModelIndex, StandardIndex},
    math::{Point3, Vector3},
    topology::{BodyKind, Edge, Sense},
    transform::Transform,
};

#[derive(Clone, Copy)]
struct Bounds {
    lo: P,
    hi: P,
}
impl Bounds {
    fn point(p: P) -> Self {
        Self { lo: p, hi: p }
    }
    fn merge(mut self, other: Self) -> Self {
        for i in 0..3 {
            self.lo[i] = self.lo[i].min(other.lo[i]);
            self.hi[i] = self.hi[i].max(other.hi[i]);
        }
        self
    }
    fn radial_bound(self, p: P) -> f64 {
        let d = |i: usize| (self.lo[i] - p[i]).max(p[i] - self.hi[i]).max(0.);
        d(0).hypot(d(1))
    }
}
fn place(t: Transform, p: Point3) -> Result<P> {
    let p = t.apply_point(p).context("invalid placed point")?.get();
    Ok([p.x, p.y, p.z])
}
fn direction(t: Transform, v: Vector3) -> Result<P> {
    ensure!(t.is_proper_rigid(), "non-rigid shape transform");
    let p = t.apply_vector(v).context("invalid placed normal")?.get();
    Ok([p.x, p.y, p.z])
}

#[derive(Clone, Copy)]
struct Axial {
    center: P,
    axis: P,
    radius: f64,
}
impl Axial {
    fn vertical(self) -> bool {
        self.axis[0].abs() < EPS && self.axis[1].abs() < EPS && close(self.axis[2].abs(), 1.)
    }
    fn matches(self, p: P, r: f64) -> bool {
        self.vertical()
            && close(self.radius, r)
            && close(p[0], self.center[0])
            && close(p[1], self.center[1])
    }
    fn disk(self) -> Bounds {
        let mut b = Bounds::point(self.center);
        for i in 0..3 {
            let d = self.radius * (1. - self.axis[i].powi(2)).max(0.).sqrt();
            b.lo[i] -= d;
            b.hi[i] += d;
        }
        b
    }
}

struct Trim {
    id: String,
    endpoints: [P; 2],
    circle: Option<Axial>,
    bounds: Bounds,
    full: bool,
    sense: Sense,
}
fn trim(index: &ModelIndex<'_>, e: &Edge, sense: Sense) -> Result<Trim> {
    let point = |v: &str| -> Result<P> {
        let p = index.vertex_position(v).context("missing vertex")?.0;
        Ok([p.x, p.y, p.z])
    };
    let ends = e.ends.as_ref().context("edge without endpoints")?;
    let (a, b) = (point(ends.start.as_str())?, point(ends.end.as_str())?);
    let curve = index
        .curves(
            e.curve().context("missing carrier")?.as_str(),
            StandardIndex,
        )
        .context("missing curve")?;
    let mut geom = match &curve.geometry {
        CurveGeometry::Solved(g) | CurveGeometry::Procedural { cache: Some(g), .. } => g,
        _ => anyhow::bail!("unresolved curve"),
    };
    let mut placement = Transform::identity();
    while let Curve::Transformed(t) = geom {
        placement = placement
            .compose(*t.transform())
            .context("invalid curve transform")?;
        geom = t.basis();
    }
    let mut result = Trim {
        id: e.id.to_string(),
        endpoints: [a, b],
        circle: None,
        bounds: Bounds::point(a).merge(Bounds::point(b)),
        full: false,
        sense,
    };
    let [u, v] = e.param_range().context("missing trim range")?.get();
    let endpoints =
        |start, end| (same(a, start) && same(b, end)) || (same(a, end) && same(b, start));
    match geom {
        Curve::Line(line) => {
            let base = place(placement, line.origin().get())?;
            let unit = direction(placement, *line.direction().as_raw())?;
            let point = |t: f64| std::array::from_fn(|i| base[i] + unit[i] * t);
            ensure!(
                ends.start != ends.end && !same(a, b) && endpoints(point(u), point(v)),
                "detached or collapsed line trim"
            );
        }
        Curve::Circle(c) => {
            let ring = Axial {
                center: place(placement, c.center().get())?,
                axis: direction(placement, *c.frame().axis().as_raw())?,
                radius: c.radius().get(),
            };
            let x = direction(placement, *c.frame().reference().as_raw())?;
            let y = direction(placement, *c.frame().binormal().as_raw())?;
            let point = |t: f64| {
                let (sin, cos) = t.sin_cos();
                std::array::from_fn(|i| ring.center[i] + ring.radius * (x[i] * cos + y[i] * sin))
            };
            ensure!(endpoints(point(u), point(v)), "detached circular trim");
            result.bounds = result.bounds.merge(ring.disk());
            result.full = ends.start == ends.end && close((v - u).abs(), std::f64::consts::TAU);
            result.circle = Some(ring);
        }
        _ => anyhow::bail!("unsupported edge for clearance"),
    }
    Ok(result)
}

enum Kind {
    Plane(P, f64),
    Cylinder(Axial),
}
struct Patch {
    kind: Kind,
    bounds: Bounds,
    sense: Sense,
    edges: Vec<Trim>,
    loops: usize,
}
fn patches(data: Vec<u8>) -> Result<Vec<Patch>> {
    let mut builder = FcstdDocumentBuilder::new("BREP");
    builder
        .add_object("Body", "Part::Feature")?
        .add_property(
            "Body",
            "Shape",
            "Part::PropertyPartShape",
            vec![FcstdPropertyValue::attribute(
                "Part",
                "file",
                "Body.Shape.brp",
            )],
        )?
        .add_side_entry("Body.Shape.brp", data)?;
    let ir = builder.build()?;
    let g = &ir.geometry;
    ensure!(
        g.bodies.len() == 1
            && g.bodies[0].kind == BodyKind::Solid
            && g.bodies[0].transform.is_none()
            && g.shells.len() == 1
            && (1..=8192).contains(&g.faces.len())
            && g.coedges.len() <= 65536,
        "expected one bounded solid"
    );
    let idx = ModelIndex::new_model_only(&ir);
    let mut patches = Vec::new();
    for face in &g.faces {
        let mut edges = Vec::new();
        let loops = face.loops.boundary().context("incomplete face")?;
        for l in loops.iter() {
            let boundary = idx
                .loops(l.as_str(), StandardIndex)
                .context("missing loop")?;
            ensure!(
                boundary.face == face.id && !boundary.coedges().is_empty(),
                "bad boundary loop"
            );
            for id in boundary.coedges() {
                let coedge = idx
                    .coedges(id.as_str(), StandardIndex)
                    .context("missing coedge")?;
                ensure!(
                    coedge.use_curve.is_none() && coedge.owner_loop == *l,
                    "unresolved edge use"
                );
                let e = idx
                    .edges(coedge.edge.as_str(), StandardIndex)
                    .context("missing edge")?;
                edges.push(trim(&idx, e, coedge.sense)?);
            }
        }
        let mut bounds = edges
            .iter()
            .map(|e| e.bounds)
            .reduce(Bounds::merge)
            .context("empty face")?;
        let surface = idx
            .surfaces(face.surface.as_str(), StandardIndex)
            .context("missing surface")?;
        let mut geom = match &surface.geometry {
            SurfaceGeometry::Solved(g) | SurfaceGeometry::Procedural { cache: Some(g), .. } => g,
            _ => anyhow::bail!("unresolved surface"),
        };
        let mut placement = Transform::identity();
        while let Surface::Transformed(t) = geom {
            placement = placement
                .compose(*t.transform())
                .context("invalid surface transform")?;
            geom = t.basis();
        }
        let kind = match geom {
            Surface::Plane(p) => Kind::Plane(
                direction(placement, *p.frame().axis().as_raw())?,
                place(placement, p.origin().get())?[2],
            ),
            Surface::Cylinder(c) => {
                let cylinder = Axial {
                    center: place(placement, c.origin().get())?,
                    axis: direction(placement, *c.frame().axis().as_raw())?,
                    radius: c.radius().get(),
                };
                // Along the cylinder axis extrema occur at the boundary.
                // Perpendicular directions use the entire circular envelope.
                let along = cylinder
                    .axis
                    .iter()
                    .position(|a| close(a.abs(), 1.))
                    .context("oblique cylinder")?;
                for i in 0..3 {
                    if i != along {
                        ensure!(cylinder.axis[i].abs() < EPS, "oblique cylinder");
                        bounds.lo[i] = bounds.lo[i].min(cylinder.center[i] - cylinder.radius);
                        bounds.hi[i] = bounds.hi[i].max(cylinder.center[i] + cylinder.radius);
                    }
                }
                Kind::Cylinder(cylinder)
            }
            _ => anyhow::bail!("unsupported face for pocket clearance"),
        };
        patches.push(Patch {
            kind,
            sense: face.sense,
            bounds,
            edges,
            loops: loops.len(),
        });
    }
    Ok(patches)
}

struct Wall<'a> {
    face: usize,
    low: &'a Trim,
    high: &'a Trim,
    top: f64,
}
fn wall(faces: &[Patch], p: P, r: f64, z: f64) -> Result<Wall<'_>> {
    let (face, f) = one(
        faces.iter().enumerate().filter(|(_, f)| {
            matches!(f.kind,Kind::Cylinder(c) if c.matches(p,r)) && close(f.bounds.lo[2], z)
        }),
        "inward cylindrical wall",
    )?;
    ensure!(
        f.sense == Sense::Reversed && f.loops == 1 && f.edges.len() == 4,
        "trimmed, split or exterior cylinder"
    );
    let seam = f
        .edges
        .iter()
        .filter(|e| e.circle.is_none())
        .collect::<Vec<_>>();
    let top = f.bounds.hi[2];
    ensure!(
        seam.len() == 2
            && seam[0].id == seam[1].id
            && seam[0].sense != seam[1].sense
            && close(seam[0].bounds.lo[2], z)
            && close(seam[0].bounds.hi[2], top)
            && top > z + EPS,
        "invalid cylindrical seam"
    );
    let ring = |at: f64| {
        one(
            f.edges.iter().filter(|e| {
                e.full
                    && e.circle
                        .is_some_and(|c| c.matches(p, r) && close(c.center[2], at))
            }),
            "full circular trim",
        )
    };
    Ok(Wall {
        face,
        low: ring(z)?,
        high: ring(top)?,
        top,
    })
}

fn neighbor(faces: &[Patch], wall: usize, edge: &Trim, z: f64, normal: f64) -> Result<usize> {
    let mut neighbors = Vec::new();
    for (at, face) in faces.iter().enumerate() {
        if at == wall {
            continue;
        }
        for e in &face.edges {
            if e.id == edge.id {
                ensure!(e.sense != edge.sense, "inconsistent ring use");
                neighbors.push(at);
            }
        }
    }
    let n = one(neighbors.into_iter(), "adjacent cap")?;
    let f = &faces[n];
    let s = if f.sense == Sense::Reversed { -1. } else { 1. };
    ensure!(
        matches!(f.kind, Kind::Plane(axis,h) if same(axis,[0.,0.,s*normal]) && close(h,z)),
        "wrong adjacent cap orientation"
    );
    Ok(n)
}

fn paired(out: &mut Pattern, raw: Vec<u8>) -> Result<()> {
    let faces = patches(raw)?;
    let mut radius = f64::INFINITY;
    for (i, &p) in out.centers.iter().enumerate() {
        let depth = p[2] + out.depth_mm;
        let blind = wall(&faces, p, out.counterbore_mm * 0.5, p[2])?;
        let bore = wall(&faces, p, out.through_mm * 0.5, depth)?;
        ensure!(close(blind.top, depth), "counterbore axial extent changed");
        let front = neighbor(&faces, blind.face, blind.low, p[2], -1.)?;
        let back = neighbor(&faces, bore.face, bore.high, bore.top, 1.)?;
        let ledge = neighbor(&faces, blind.face, blind.high, depth, -1.)?;
        ensure!(
            ledge == neighbor(&faces, bore.face, bore.low, depth, -1.)?
                && faces[ledge].loops == 2
                && faces[ledge].edges.len() == 2,
            "counterbore shoulder is not a single annulus"
        );
        let t = bore.top - p[2];
        if i == 0 && out.thickness == 0. {
            out.thickness = t;
        }
        ensure!(close(t, out.thickness), "unequal bore thickness");
        // Omit only this hole's two walls and its connected shoulder.
        // The outer caps must contain an unbroken neighborhood of both
        // rims. Every other nearby face can only reduce the admitted radius.
        for (k, f) in faces.iter().enumerate() {
            if [blind.face, bore.face, ledge].contains(&k) {
                continue;
            }
            if [front, back].contains(&k) {
                for edge in &f.edges {
                    if edge.id != blind.low.id && edge.id != bore.high.id {
                        radius = radius.min(edge.bounds.radial_bound(p));
                    }
                }
            } else if f.bounds.hi[2] >= p[2] - 0.1 && f.bounds.lo[2] <= bore.top + 0.1 {
                radius = radius.min(f.bounds.radial_bound(p));
            }
        }
        for other in &out.centers[..i] {
            radius = radius.min((p[0] - other[0]).hypot(p[1] - other[1]) * 0.5);
        }
    }
    ensure!(
        radius.is_finite() && radius > out.counterbore_mm * 0.5 + 0.1,
        "insufficient guaranteed radial clearance ({radius})"
    );
    // Round inward in micrometres, with explicit room for meshing tolerance.
    out.safe_radius_mm = out
        .safe_radius_mm
        .min(((radius - 0.05) * 1000.).floor() / 1000.);
    Ok(())
}

pub(super) fn attest(
    out: &mut Pattern,
    body: Vec<u8>,
    mut cache: impl FnMut(&str) -> Result<Vec<u8>>,
    faces: &[usize; 2],
) -> Result<()> {
    out.safe_radius_mm = f64::INFINITY;
    paired(out, body).context("terminal shape")?;
    let tip = cache(&out.tip)?;
    paired(out, tip).context("owning tip")?;
    let blind = cache(&out.counterbore_owner.feature)?;
    paired(out, blind).context("blind feature")?;
    let stock = patches(cache(&out.through_owner.support)?)?;
    let support = stock.get(faces[0]).context("missing stock face")?;
    for guide in out.guides.iter().filter(|g| g.linked) {
        let [a, b] = guide.endpoints;
        one(
            support.edges.iter().filter(|e| {
                let [x, y] = e.endpoints;
                e.circle.is_none() && ((same(a, x) && same(b, y)) || (same(a, y) && same(b, x)))
            }),
            "live guide edge on stock face",
        )?;
    }
    let sign = if support.sense == Sense::Reversed {
        -1.
    } else {
        1.
    };
    let through = patches(cache(&out.through_owner.feature)?)?;
    for &p in &out.centers {
        ensure!(
            matches!(support.kind,Kind::Plane(n,z) if same(n,[0.,0.,-sign]) && close(z,p[2]))
                && support.bounds.radial_bound(p) < EPS,
            "wrong stock support face"
        );
        let r = out.through_mm * 0.5;
        ensure!(
            !stock
                .iter()
                .any(|f| matches!(f.kind,Kind::Cylinder(c) if c.matches(p,r))),
            "bore already present on support"
        );
        let w = wall(&through, p, r, p[2])?;
        ensure!(
            close(w.top, p[2] + out.thickness)
                && neighbor(&through, w.face, w.low, p[2], -1.)? == faces[1],
            "wrong through feature extent or entrance"
        );
        neighbor(&through, w.face, w.high, w.top, 1.)?;
    }
    Ok(())
}
