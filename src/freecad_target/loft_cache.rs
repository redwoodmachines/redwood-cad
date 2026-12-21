//! Compare every oriented face of an ASCII OCCT ruled solid against the
//! corresponding indexed station. Preserve explicit section seams. Coincident
//! volume, bounds and vertex sets alone are insufficient for this check.
#[path = "loft_occ.rs"]
mod occ;
#[path = "wire_guard.rs"]
mod wire_guard;
use anyhow::{Context, Result, bail, ensure};
use occ::{Kind, Model, Point, Pose, Side, Use, add, cross, dot, norm, scale, sub};
use std::collections::{BTreeMap, HashMap};
pub(super) use wire_guard::check_wire;

const EPS: f64 = 1e-7;
const MAX_VERTICES: usize = 100_000;

type Key = [i64; 3];
fn bin(p: Point) -> Key {
    p.map(|x| (x / (EPS * 4.)).floor() as i64)
}

struct Expected {
    points: Vec<Point>,
    grid: HashMap<Key, usize>,
    outlines: BTreeMap<Vec<(usize, usize)>, Point>,
    edge_count: usize,
}

impl Expected {
    fn index(&self, p: Point) -> Result<usize> {
        ensure!(
            p.iter().all(|x| x.is_finite() && x.abs() <= 1e8),
            "invalid loft placement"
        );
        let [x, y, z] = bin(p);
        let mut found = None;
        for a in x - 1..=x + 1 {
            for b in y - 1..=y + 1 {
                for c in z - 1..=z + 1 {
                    if let Some(&i) = self.grid.get(&[a, b, c])
                        && norm(sub(self.points[i], p)) <= EPS
                    {
                        ensure!(found.is_none(), "ambiguous near-coincident station point");
                        found = Some(i);
                    }
                }
            }
        }
        found.context("loft vertex outside expected ring stations")
    }
    fn outline(&mut self, ids: &[usize]) -> Result<()> {
        let origin = self.points[ids[0]];
        let mut normal = [0.; 3];
        let mut edges = Vec::with_capacity(ids.len());
        for (&a, &b) in ids.iter().zip(ids.iter().cycle().skip(1)) {
            let u = sub(self.points[a], origin);
            let v = sub(self.points[b], origin);
            normal = add(normal, cross(u, v));
            edges.push((a, b));
        }
        let length = norm(normal);
        ensure!(length > 1e-12, "collapsed expected station face");
        normal = scale(normal, 1. / length);
        ensure!(
            ids.iter()
                .all(|&id| dot(normal, sub(self.points[id], origin)).abs() <= EPS),
            "nonplanar authored loft quad or cap"
        );
        edges.sort_unstable();
        ensure!(
            self.outlines.insert(edges, normal).is_none(),
            "repeated station face"
        );
        Ok(())
    }
    fn new(stations: &[Vec<Point>]) -> Result<Self> {
        let rows = stations.len();
        let n = stations.first().context("missing loft profile")?.len();
        ensure!(
            rows >= 2
                && n >= 3
                && n.saturating_mul(rows) <= MAX_VERTICES
                && stations.iter().all(|s| s.len() == n),
            "invalid station cardinality"
        );
        let mut expected = Self {
            points: stations.iter().flatten().copied().collect(),
            grid: HashMap::with_capacity(n * rows),
            outlines: BTreeMap::new(),
            edge_count: n * (2 * rows - 1),
        };
        for (id, &p) in expected.points.iter().enumerate() {
            ensure!(
                p.iter().all(|x| x.is_finite() && x.abs() <= 1e8),
                "invalid station coordinate"
            );
            ensure!(
                expected.grid.insert(bin(p), id).is_none(),
                "coincident loft station points"
            );
        }
        expected.outline(&(0..n).rev().collect::<Vec<_>>())?;
        expected.outline(&((rows - 1) * n..rows * n).collect::<Vec<_>>())?;
        for r in 0..rows - 1 {
            for j in 0..n {
                let a = r * n + j;
                let b = r * n + (j + 1) % n;
                expected.outline(&[a, b, b + n, a + n])?;
            }
        }
        Ok(expected)
    }
}

#[derive(Clone, Copy)]
struct Frame {
    pose: Pose,
    flip: bool,
}
impl Frame {
    fn child(self, m: &Model, u: Use) -> Result<Self> {
        ensure!(u.side != Side::Internal, "internal loft topology");
        Ok(Self {
            pose: self.pose.compose(m.locations[u.location]),
            flip: self.flip ^ (u.side == Side::Reverse),
        })
    }
}
struct Audit<'a> {
    model: &'a Model,
    expected: Expected,
    touched: Vec<bool>,
    vertices: HashMap<usize, usize>,
    // An unordered station pair identifies one physical edge, shared twice.
    edges: HashMap<(usize, usize), (usize, bool, u8)>,
}
impl Audit<'_> {
    fn vertex(
        &mut self,
        r: Use,
        pose: Pose,
        trim: Point,
        origin: Point,
        n: Point,
    ) -> Result<usize> {
        let v = &self.model.nodes[r.index];
        let Kind::Vertex { p, tol } = v.kind else {
            bail!("expected terminal loft vertex")
        };
        ensure!(
            v.uses.is_empty() && tol <= 1e-6,
            "unexpected vertex topology or tolerance"
        );
        self.touched[r.index] = true;
        let p = pose.compose(self.model.locations[r.location]).position(p);
        let id = self.expected.index(p)?;
        ensure!(
            norm(sub(p, trim)) <= EPS && dot(n, sub(trim, origin)).abs() <= EPS,
            "loft trim disagrees with its vertex or supporting plane"
        );
        if let Some(prior) = self.vertices.insert(id, r.index) {
            ensure!(prior == r.index, "split vertex at station index {id}");
        }
        Ok(id)
    }
    fn face(&mut self, parent: Frame, link: Use) -> Result<()> {
        let model = self.model;
        let face = &model.nodes[link.index];
        let Kind::Face {
            plane,
            location,
            tol,
        } = face.kind
        else {
            bail!("expected station face");
        };
        ensure!(tol <= 1e-6, "excessive face tolerance");
        self.touched[link.index] = true;
        let frame = parent.child(model, link)?;
        let plane = model.planes[plane];
        let support = frame.pose.compose(model.locations[location]);
        let origin = support.position(plane.origin);
        let normal = scale(
            support.vector(plane.normal),
            if frame.flip { -1. } else { 1. },
        );
        let &[wire] = face.uses.as_slice() else {
            bail!("expected one closed wire per station face");
        };
        let node = &model.nodes[wire.index];
        ensure!(
            matches!(node.kind, Kind::Wire)
                && node.uses.len() >= 3
                && node.uses.len() <= self.expected.points.len(),
            "invalid station wire"
        );
        self.touched[wire.index] = true;
        let frame = frame.child(model, wire)?;
        let mut boundary = Vec::with_capacity(node.uses.len());
        for &edge in &node.uses {
            let e = &model.nodes[edge.index];
            let Kind::Edge { points, tol } = e.kind else {
                bail!("expected station edge")
            };
            let &[a, b] = e.uses.as_slice() else {
                bail!("expected two edge endpoints")
            };
            ensure!(tol <= 1e-6, "excessive edge tolerance");
            self.touched[edge.index] = true;
            let edge_frame = frame.child(model, edge)?;
            let endpoints = match (a.side, b.side) {
                (Side::Forward, Side::Reverse) => [a, b],
                (Side::Reverse, Side::Forward) => [b, a],
                _ => bail!("ambiguous loft edge endpoints"),
            };
            let p = edge_frame.pose;
            let mut ids = [
                self.vertex(endpoints[0], p, p.position(points[0]), origin, normal)?,
                self.vertex(endpoints[1], p, p.position(points[1]), origin, normal)?,
            ];
            if edge_frame.flip {
                ids.reverse();
            }
            let [a, b] = ids;
            ensure!(a != b, "collapsed loft edge");
            let entry = self
                .edges
                .entry((a.min(b), a.max(b)))
                .or_insert((edge.index, a < b, 0));
            ensure!(
                entry.0 == edge.index && (entry.2 == 0 || (entry.2 == 1 && entry.1 != (a < b))),
                "non-manifold or branched loft seam"
            );
            entry.2 += 1;
            boundary.push((a, b));
        }
        boundary.sort_unstable();
        let wanted = self
            .expected
            .outlines
            .remove(&boundary)
            .context("changed loft connectivity, section indexing, or face winding")?;
        ensure!(
            norm(sub(normal, wanted)) <= 1e-7,
            "changed loft support orientation"
        );
        Ok(())
    }
    fn solid(mut self) -> Result<()> {
        let model = self.model;
        let solid = &model.nodes[model.root.index];
        self.touched[model.root.index] = true;
        ensure!(matches!(solid.kind, Kind::Solid), "expected one solid loft");
        let &[shell] = solid.uses.as_slice() else {
            bail!("unexpected shell count")
        };
        let sh = &model.nodes[shell.index];
        ensure!(
            matches!(sh.kind, Kind::Shell) && sh.uses.len() == self.expected.outlines.len(),
            "loft face inventory changed"
        );
        self.touched[shell.index] = true;
        let frame = Frame {
            pose: Pose::ID,
            flip: false,
        }
        .child(model, model.root)?
        .child(model, shell)?;
        for &face in &sh.uses {
            self.face(frame, face)?;
        }
        ensure!(
            self.expected.outlines.is_empty()
                && self.vertices.len() == self.expected.points.len()
                && self.edges.len() == self.expected.edge_count
                && self.edges.values().all(|v| v.2 == 2)
                && self.touched.iter().all(|&v| v),
            "incomplete, detached, or open loft topology"
        );
        Ok(())
    }
}

/// Stations are CCW, world-space section corners in increasing sweep order.
/// A valid cache contains a single complete shell with every expected side
/// quad, opposite cap windings, and the exact shared station seams.
pub(super) fn check(data: &[u8], stations: &[Vec<[f64; 3]>]) -> Result<()> {
    let expected = Expected::new(stations)?;
    audit(expected, occ::read(data)?)
}

/// A native straight extrusion references both caps through the same TShape
/// at different placements. Validate the placed corners and shared edges.
pub(super) fn check_extrusion(data: &[u8], base: &[[f64; 3]], vector: [f64; 3]) -> Result<()> {
    ensure!(
        (3..=4096).contains(&base.len())
            && vector.iter().all(|x| x.is_finite())
            && norm(vector) > EPS,
        "invalid extrusion profile or vector"
    );
    let stations = [
        base.to_vec(),
        base.iter().map(|p| add(*p, vector)).collect(),
    ];
    let expected = Expected::new(&stations)?;
    audit(expected, occ::read_extrusion(data)?)
}

fn audit(expected: Expected, model: Model) -> Result<()> {
    Audit {
        model: &model,
        expected,
        touched: vec![false; model.nodes.len()],
        vertices: HashMap::new(),
        edges: HashMap::new(),
    }
    .solid()
}
