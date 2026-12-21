//! Inspect the saved sketch, tool, stock, feature result and body result
//! independently. Only the cutter has six complete pointed solids. The
//! actual solid may clip a cone, split it at a seam, or exit before the tip.
use super::*;
use cadmpeg_codec_freecad::{FcstdDocumentBuilder, FcstdPropertyValue};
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
fn decode(bytes: Vec<u8>, kind: BodyKind, n: usize) -> Result<CadIr> {
    let mut b = FcstdDocumentBuilder::new("Brep");
    b.add_object("Feature", "Part::Feature")?
        .add_property(
            "Feature",
            "Shape",
            "Part::PropertyPartShape",
            vec![FcstdPropertyValue::attribute(
                "Part",
                "file",
                "Feature.Shape.brp",
            )],
        )?
        .add_side_entry("Feature.Shape.brp", bytes)?;
    let ir = b.build()?;
    let g = &ir.geometry;
    ensure!(
        g.bodies.len() == 1
            && g.bodies[0].kind == kind
            && g.shells.len() == n
            && g.faces.len() <= 4096
            && g.coedges.len() <= 65536,
        "unexpected BREP structure"
    );
    if kind == BodyKind::Wire {
        let frame = g.bodies[0].transform.context("missing wire placement")?;
        ensure!(
            same(place(frame, Point3::new(0., 0., 0.))?, [0.; 3])
                && same(axis(frame, Vector3::new(1., 0., 0.))?, [1., 0., 0.])
                && same(axis(frame, Vector3::new(0., 1., 0.))?, [0., -1., 0.]),
            "unexpected wire placement"
        );
    } else {
        ensure!(g.bodies[0].transform.is_none(), "placed solid cache");
    }
    Ok(ir)
}
fn place(t: Transform, p: Point3) -> Result<P> {
    let q = t.apply_point(p).context("invalid location")?.get();
    Ok([q.x, q.y, q.z])
}
fn axis(t: Transform, v: Vector3) -> Result<P> {
    ensure!(t.is_proper_rigid(), "non-rigid location");
    let q = t.apply_vector(v).context("invalid direction")?.get();
    Ok([q.x, q.y, q.z])
}
fn z(p: P, h: f64) -> P {
    [p[0], p[1], h]
}
#[derive(Clone, Copy)]
struct Mark {
    center: P,
    axis: P,
    r: f64,
}
impl Mark {
    fn at(self, p: P, r: f64) -> bool {
        same(self.center, p)
            && close(self.r, r)
            && close(self.axis[2].abs(), 1.)
            && close(self.axis[0], 0.)
            && close(self.axis[1], 0.)
    }
}
struct EdgeUse {
    id: String,
    ends: [P; 2],
    sense: Sense,
    ring: Option<Mark>,
    full: bool,
    line: bool,
}
fn edge(index: &ModelIndex<'_>, e: &Edge, sense: Sense) -> Result<EdgeUse> {
    let get = |v: &str| -> Result<P> {
        let q = index.vertex_position(v).context("missing vertex")?.0;
        Ok([q.x, q.y, q.z])
    };
    let ends = e.ends.as_ref().context("edge endpoints")?;
    let a = get(ends.start.as_str())?;
    let b = get(ends.end.as_str())?;
    let mut item = EdgeUse {
        id: e.id.to_string(),
        ends: [a, b],
        sense,
        ring: None,
        full: false,
        line: false,
    };
    if let Some(id) = e.curve() {
        let curve = index
            .curves(id.as_str(), StandardIndex)
            .context("missing edge curve")?;
        let mut c = match &curve.geometry {
            CurveGeometry::Solved(g) | CurveGeometry::Procedural { cache: Some(g), .. } => g,
            _ => anyhow::bail!("unsolved edge"),
        };
        let mut t = Transform::identity();
        while let Curve::Transformed(child) = c {
            t = t
                .compose(*child.transform())
                .context("bad curve placement")?;
            c = child.basis();
        }
        if let Curve::Circle(c) = c {
            let ring = Mark {
                center: place(t, c.center().get())?,
                axis: axis(t, *c.frame().axis().as_raw())?,
                r: c.radius().get(),
            };
            let [u, v] = e.param_range().context("missing circle trim")?.get();
            item.full = ends.start == ends.end && close((u - v).abs(), std::f64::consts::TAU);
            item.ring = Some(ring);
        }
        item.line = matches!(c, Curve::Line(_));
    }
    Ok(item)
}
impl EdgeUse {
    fn circular(&self, p: P, r: f64) -> bool {
        self.ring.is_some_and(|c| c.at(p, r))
            && self
                .ends
                .iter()
                .all(|e| close(e[2], p[2]) && close((e[0] - p[0]).hypot(e[1] - p[1]), r))
    }
}
#[derive(Clone, Copy)]
enum Kind {
    Plane(P, f64),
    Cylinder(Mark),
    Cone(Mark, f64),
    Other,
}
struct Patch {
    kind: Kind,
    sense: Sense,
    edges: Vec<EdgeUse>,
    loops: usize,
}
impl Patch {
    fn ring(&self, p: P, r: f64) -> Result<&EdgeUse> {
        one(
            self.edges.iter().filter(|e| e.full && e.circular(p, r)),
            "full circular rim",
        )
    }
    fn heights(&self) -> Result<(f64, f64)> {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for p in self.edges.iter().flat_map(|e| e.ends) {
            lo = lo.min(p[2]);
            hi = hi.max(p[2]);
        }
        ensure!(lo.is_finite() && hi.is_finite(), "empty patch");
        Ok((lo, hi))
    }
    fn planar(&self, h: f64, d: f64) -> bool {
        let s = if self.sense == Sense::Forward { d } else { -d };
        matches!(self.kind,Kind::Plane(n,z) if same(n,[0.,0.,s]) && close(z,h))
    }
}
fn patches(ir: &CadIr) -> Result<Vec<Patch>> {
    let idx = ModelIndex::new_model_only(ir);
    let mut result = Vec::new();
    for f in &ir.geometry.faces {
        let loops = f.loops.boundary().context("face without trim")?;
        let mut edges = Vec::new();
        for l in loops.iter() {
            let wire = idx
                .loops(l.as_str(), StandardIndex)
                .context("missing loop")?;
            ensure!(
                wire.face == f.id && !wire.coedges().is_empty(),
                "unowned loop"
            );
            for c in wire.coedges() {
                let use_ = idx
                    .coedges(c.as_str(), StandardIndex)
                    .context("missing use")?;
                ensure!(
                    use_.owner_loop == *l && use_.use_curve.is_none(),
                    "ambiguous edge use"
                );
                edges.push(edge(
                    &idx,
                    idx.edges(use_.edge.as_str(), StandardIndex)
                        .context("missing edge")?,
                    use_.sense,
                )?);
            }
        }
        let carrier = idx
            .surfaces(f.surface.as_str(), StandardIndex)
            .context("missing surface")?;
        let mut surface = match &carrier.geometry {
            SurfaceGeometry::Solved(g) | SurfaceGeometry::Procedural { cache: Some(g), .. } => g,
            _ => anyhow::bail!("unsolved surface"),
        };
        let mut t = Transform::identity();
        while let Surface::Transformed(child) = surface {
            t = t
                .compose(*child.transform())
                .context("bad carrier placement")?;
            surface = child.basis();
        }
        let kind = match surface {
            Surface::Plane(p) => Kind::Plane(
                axis(t, *p.frame().axis().as_raw())?,
                place(t, p.origin().get())?[2],
            ),
            Surface::Cylinder(c) => Kind::Cylinder(Mark {
                center: place(t, c.origin().get())?,
                axis: axis(t, *c.frame().axis().as_raw())?,
                r: c.radius().get(),
            }),
            Surface::Cone(c) if close(c.ratio().get(), 1.) => Kind::Cone(
                Mark {
                    center: place(t, c.origin().get())?,
                    axis: axis(t, *c.frame().axis().as_raw())?,
                    r: c.radius().get(),
                },
                c.half_angle().get().to_degrees(),
            ),
            _ => Kind::Other,
        };
        result.push(Patch {
            kind,
            sense: f.sense,
            edges,
            loops: loops.len(),
        });
    }
    Ok(result)
}
fn neighbor(faces: &[Patch], i: usize, e: &EdgeUse) -> Result<usize> {
    let opposite = faces
        .iter()
        .enumerate()
        .filter(|(k, _)| *k != i)
        .flat_map(|(k, f)| f.edges.iter().map(move |u| (k, u)))
        .filter(|(_, u)| u.id == e.id);
    let (k, u) = one(opposite, "adjacent face")?;
    ensure!(e.sense != u.sense, "misoriented shared rim");
    Ok(k)
}
fn pointed(f: &Patch, p: P, out: &Pattern) -> bool {
    matches!(f.kind,Kind::Cone(m,a) if m.at(z(p,out.nominal_depth_mm),0.5*out.diameter_mm)
        && same(m.axis,out.axis) && close(a,-out.point_angle_deg*0.5))
}
fn verify_cylinders(out: &Pattern, faces: &[Patch], tool: bool) -> Result<()> {
    let desired = if tool {
        Sense::Forward
    } else {
        Sense::Reversed
    };
    let mut used = BTreeSet::new();
    let r = out.diameter_mm * 0.5;
    let mut partial = 0;
    for (ordinal, &p) in out.centers_mm.iter().enumerate() {
        let (i, wall) = one(
            faces.iter().enumerate().filter(
                |(_, f)| matches!(f.kind,Kind::Cylinder(m) if m.at(p,r) && same(m.axis,out.axis)),
            ),
            "drilled wall",
        )?;
        ensure!(
            used.insert(i) && wall.sense == desired && wall.loops == 1,
            "inconsistent drill wall"
        );
        let entry = wall.ring(p, r)?;
        let front = neighbor(faces, i, entry)?;
        ensure!(faces[front].planar(p[2], -1.), "unattached entry");
        let (lo, hi) = wall.heights()?;
        ensure!(
            close(lo, p[2]) && hi > lo + EPS && hi <= out.nominal_depth_mm + EPS,
            "wrong axial drill extent"
        );
        for e in &wall.edges {
            for q in e.ends {
                ensure!(
                    close((q[0] - p[0]).hypot(q[1] - p[1]), r),
                    "wall trim off cylinder"
                );
            }
        }
        let cones = faces
            .iter()
            .enumerate()
            .filter(|(_, f)| pointed(f, p, out))
            .collect::<Vec<_>>();
        if tool {
            ensure!(
                wall.edges.len() == 4
                    && close(hi, out.nominal_depth_mm)
                    && faces[front].edges.len() == 1,
                "malformed complete drill tool"
            );
            let seam = wall.edges.iter().filter(|e| e.line).collect::<Vec<_>>();
            ensure!(
                seam.len() == 2 && seam[0].id == seam[1].id && seam[0].sense != seam[1].sense,
                "broken cutter seam"
            );
            let ring = wall.ring(z(p, hi), r)?;
            let k = neighbor(faces, i, ring)?;
            ensure!(
                cones.len() == 1 && cones[0].0 == k && used.insert(front) && used.insert(k),
                "unowned drill point"
            );
            let cone = &faces[k];
            let (base, apex) = cone.heights()?;
            ensure!(
                cone.sense == desired
                    && cone.loops == 1
                    && cone.edges.len() == 4
                    && close(base, hi)
                    && close(apex, out.apex_depth_mm),
                "wrong drill point interval"
            );
            ensure!(
                cone.edges
                    .iter()
                    .any(|e| e.ends.iter().all(|q| same(*q, z(p, apex)))),
                "off-axis tool apex"
            );
        } else if hi < out.nominal_depth_mm - EPS {
            let exit = wall.ring(z(p, hi), r)?;
            let back = neighbor(faces, i, exit)?;
            ensure!(
                out.radial_pair.contains(&ordinal)
                    && wall.edges.len() == 4
                    && cones.is_empty()
                    && faces[back].planar(hi, 1.),
                "unproved annular through cut"
            );
        } else {
            ensure!(
                !out.radial_pair.contains(&ordinal) && !cones.is_empty(),
                "missing residual pointed cut"
            );
            let mut shared = 0;
            for arc in wall.edges.iter().filter(|e| e.circular(z(p, hi), r)) {
                let k = neighbor(faces, i, arc)?;
                ensure!(
                    pointed(&faces[k], p, out),
                    "unattached cone at drill shoulder"
                );
                shared += 1;
            }
            ensure!(shared > 0, "missing cylindrical shoulder");
            for (_, cone) in cones {
                let (base, apex) = cone.heights()?;
                ensure!(
                    cone.sense == desired && close(base, hi) && apex <= out.apex_depth_mm + EPS,
                    "detached residual cone"
                );
                for q in cone.edges.iter().flat_map(|e| e.ends) {
                    let radius = r * (out.apex_depth_mm - q[2]) / (out.apex_depth_mm - hi);
                    ensure!(
                        close((q[0] - p[0]).hypot(q[1] - p[1]), radius),
                        "cone trim off surface"
                    );
                }
            }
            partial += 1;
        }
    }
    ensure!(
        if tool {
            used.len() == faces.len()
        } else {
            partial + 2 == out.centers_mm.len()
        },
        "unverified cutter topology"
    );
    Ok(())
}
fn wire(out: &Pattern, data: Vec<u8>) -> Result<()> {
    let ir = decode(data, BodyKind::Wire, out.centers_mm.len())?;
    let idx = ModelIndex::new_model_only(&ir);
    let edges = ir
        .geometry
        .edges
        .iter()
        .map(|e| edge(&idx, e, Sense::Forward))
        .collect::<Result<Vec<_>>>()?;
    ensure!(
        edges.len() == out.centers_mm.len(),
        "wrong profile wire count"
    );
    for &[x, y, _] in &out.centers_mm {
        one(
            edges
                .iter()
                .filter(|e| e.full && e.circular([x, -y, 0.], out.profile_mm * 0.5)),
            "cached sketch circle",
        )?;
    }
    Ok(())
}
pub(super) fn stock(raw: Vec<u8>) -> Result<CadIr> {
    ensure!(
        !raw.is_empty() && raw.len() <= 32 << 20,
        "invalid stock cache size"
    );
    decode(raw, BodyKind::Solid, 1)
}

pub(super) fn attest(
    out: &Pattern,
    face: usize,
    stock: &CadIr,
    mut cache: impl FnMut(&str, &str) -> Result<Vec<u8>>,
) -> Result<()> {
    wire(out, cache(&out.sketch, "Shape")?).context("sketch wire")?;
    let original = patches(stock)?;
    ensure!(
        original
            .get(face)
            .is_some_and(|f| f.planar(out.origin[2], -1.)),
        "wrong support normal"
    );
    for &p in &out.centers_mm {
        ensure!(
            !original
                .iter()
                .any(|f| matches!(f.kind,Kind::Cylinder(m) if m.at(p,out.diameter_mm*0.5))),
            "drill already on stock"
        );
    }
    let tool = patches(&decode(
        cache(&out.feature, "AddSubShape")?,
        BodyKind::Solid,
        out.centers_mm.len(),
    )?)?;
    verify_cylinders(out, &tool, true).context("complete drilling tool")?;
    for owner in [&out.feature, &out.body] {
        let faces = patches(&decode(cache(owner, "Shape")?, BodyKind::Solid, 1)?)?;
        verify_cylinders(out, &faces, false).with_context(|| format!("terminal {owner}"))?;
    }
    Ok(())
}
