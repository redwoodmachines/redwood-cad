//! Independent placed vertex evidence. This compares the observed vertex
//! clouds of two bodies, not surface interiors or topological identity.
use anyhow::{Context, Result};
use cadmpeg_ir::{
    CadIr,
    design::selection::StepRef,
    index::{ModelIndex, StandardIndex},
    math::Point3,
    products::Occurrence,
    transform::Transform,
};
use std::collections::{BTreeMap, BTreeSet};

/// Resolve each body's vertex references once, then reuse them for every placement.
pub(super) struct Vertices<'a> {
    points: BTreeMap<&'a str, (Transform, Vec<Point3>)>,
    placements: BTreeMap<&'a str, &'a Occurrence>,
}
impl<'a> Vertices<'a> {
    pub(super) fn new(ir: &'a CadIr) -> Result<Self> {
        let index = ModelIndex::new_model_only(ir);
        let children = index.child_lists();
        let mut points = BTreeMap::new();
        for body in &ir.geometry.bodies {
            let mut ids = BTreeSet::new();
            // Include isolated vertices, pole vertices and wire endpoints, even
            // when the incident faces do not own the edges directly.
            for region in children.stated_body_regions(&body.id) {
                for shell_id in region.stated_shells() {
                    let shell = index
                        .shells(shell_id.as_str(), StandardIndex)
                        .context("unresolved shell")?;
                    ids.extend(shell.free_vertices());
                    let mut edges: Vec<_> = shell.wire_edges().collect();
                    for face in children.stated_shell_faces(shell_id) {
                        for loop_id in face.loops.stated() {
                            let boundary = index
                                .loops(loop_id.as_str(), StandardIndex)
                                .context("unresolved boundary")?;
                            ids.extend(boundary.vertices());
                            for id in boundary.coedges() {
                                let use_ = index
                                    .coedges(id.as_str(), StandardIndex)
                                    .context("unresolved edge use")?;
                                edges.push(&use_.edge);
                            }
                        }
                    }
                    for edge in edges {
                        ids.extend(
                            index
                                .edges(edge.as_str(), StandardIndex)
                                .context("unresolved edge")?
                                .vertices(),
                        );
                    }
                }
            }
            let local = ids
                .into_iter()
                .map(|v| {
                    index
                        .vertex_position(v.as_str())
                        .map(|p| p.0)
                        .context("unresolved vertex")
                })
                .collect::<Result<Vec<_>>>()?;
            points.insert(
                body.id.as_str(),
                (body.transform.unwrap_or_default(), local),
            );
        }
        let placements = ir
            .model
            .occurrences
            .iter()
            .map(|o| (o.id.as_str(), o))
            .collect();
        Ok(Self { points, placements })
    }

    /// Chains come from the measurement pass, in root-to-leaf order. Resolve
    /// nested placement overrides from outermost to innermost, then place the
    /// body's own transform inside the composed occurrence transform.
    pub(super) fn witness(&self, body_id: &str, chain: &[String]) -> Result<Witness> {
        let (body, local) = self.points.get(body_id).context("unknown body")?;
        let path = chain
            .iter()
            .map(|id| {
                self.placements
                    .get(id.as_str())
                    .copied()
                    .context("unknown occurrence")
            })
            .collect::<Result<Vec<_>>>()?;
        let mut world = Transform::identity();
        for (depth, occurrence) in path.iter().enumerate() {
            let replacement = path[..depth].iter().enumerate().find_map(|(i, ancestor)| {
                ancestor.overrides.iter().find_map(|entry| {
                    let steps = &entry.path.0;
                    if steps.len() != depth - i {
                        return None;
                    }
                    steps
                        .iter()
                        .zip(&path[i + 1..=depth])
                        .all(|(s, node)| {
                            matches!(
                                &s.occurrence, StepRef::Occurrence(id) if *id == node.id
                            )
                        })
                        .then_some(entry.transform)
                        .flatten()
                })
            });
            world = world
                .compose(replacement.or(occurrence.transform).unwrap_or_default())
                .context("invalid occurrence placement")?;
        }
        let world = world.compose(*body).context("invalid body placement")?;
        let mut placed = Vec::with_capacity(local.len());
        for &point in local {
            let p = world
                .apply_point(point)
                .context("invalid placed vertex")?
                .get();
            placed.push([p.x, p.y, p.z]);
        }
        arrange(&mut placed, 0);
        Ok(Witness(placed))
    }
}

#[derive(Debug)]
pub(super) struct Witness(Vec<[f64; 3]>);
impl Witness {
    pub(super) fn len(&self) -> usize {
        self.0.len()
    }
    /// Symmetric containment within a Euclidean tolerance. Coincident points
    /// are allowed to have different multiplicity in the two encodings.
    pub(super) fn compare(&self, other: &Self, tolerance_mm: f64) -> Option<bool> {
        if self.len() == 0 || other.len() == 0 || !tolerance_mm.is_finite() || tolerance_mm < 0. {
            return None;
        }
        Some(
            self.0.iter().all(|p| near(&other.0, p, tolerance_mm, 0))
                && other.0.iter().all(|p| near(&self.0, p, tolerance_mm, 0)),
        )
    }
}

// Implicit balanced 3D search tree, stored in median order. Each partition
// admits a cheap rejection for points too far from the splitting plane.
fn arrange(points: &mut [[f64; 3]], axis: usize) {
    if points.len() <= 1 {
        return;
    }
    let (lo, _, hi) =
        points.select_nth_unstable_by(points.len() / 2, |a, b| a[axis].total_cmp(&b[axis]));
    arrange(lo, (axis + 1) % 3);
    arrange(hi, (axis + 1) % 3);
}
fn near(points: &[[f64; 3]], p: &[f64; 3], tol: f64, axis: usize) -> bool {
    if points.is_empty() {
        return false;
    }
    let mid = points.len() / 2;
    let q = points[mid];
    let delta = p[axis] - q[axis];
    if delta.abs() <= tol && (p[0] - q[0]).hypot(p[1] - q[1]).hypot(p[2] - q[2]) <= tol {
        return true;
    }
    let next = (axis + 1) % 3;
    (delta <= tol && near(&points[..mid], p, tol, next))
        || (delta >= -tol && near(&points[mid + 1..], p, tol, next))
}
