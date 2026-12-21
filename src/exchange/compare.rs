//! Match a multiset of placed solids. An encoder may change identifiers and
//! occurrence wrappers. One output body cannot satisfy two source instances.
use super::assembly::{Vertices, Witness};
use crate::{
    model::{Body, Document},
    native,
};
use anyhow::{Context, Result, bail, ensure};
use cadmpeg_ir::CadIr;
use cadmpeg_measure::MeasureInput;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, VecDeque};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tolerances {
    pub position_mm: f64,
    pub absolute_area_mm2: f64,
    pub absolute_volume_mm3: f64,
    pub absolute_moment_mm2: f64,
    pub relative: f64,
}
impl Default for Tolerances {
    fn default() -> Self {
        Self {
            position_mm: 1e-5,
            absolute_area_mm2: 1e-6,
            absolute_volume_mm3: 1e-6,
            absolute_moment_mm2: 1e-6,
            relative: 1e-6,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BodyCheck {
    pub before: Body,
    pub after: Body,
    pub before_vertex_count: usize,
    pub after_vertex_count: usize,
    pub equivalent_candidates: usize,
    pub fully_measured: bool,
    /// Absolute modeling and numeric uncertainty divided by measured volume.
    /// A ratio of one or more admits zero and requires review.
    pub before_volume_uncertainty_fraction: Option<f64>,
    pub after_volume_uncertainty_fraction: Option<f64>,
    pub volume_delta_mm3: Option<f64>,
    pub area_delta_mm2: Option<f64>,
    pub centroid_distance_mm: Option<f64>,
}

struct Instance {
    body: Body,
    vertices: Witness,
}

fn read(ir: &CadIr) -> Result<Vec<Instance>> {
    let mut doc = Document::new("cadir", &[]);
    native::measure(
        &mut doc,
        MeasureInput {
            ir,
            fidelity: None,
            geometry_transferred: true,
        },
    )?;
    ensure!(
        (1..=1024).contains(&doc.bodies.len()),
        "expected 1 to 1,024 placed solids"
    );
    let used: BTreeSet<_> = doc.bodies.iter().map(|b| b.id.as_str()).collect();
    ensure!(
        ir.geometry
            .bodies
            .iter()
            .all(|b| used.contains(b.id.as_str())),
        "a stored body has no measured occurrence"
    );
    let index = Vertices::new(ir)?;
    doc.bodies
        .into_iter()
        .map(|body| {
            ensure!(
                body.kind == "solid"
                    && body.visible != Some(false)
                    && body.shape.faces.is_some_and(|n| n > 0),
                "unexpected hidden, empty or non-solid body {}",
                body.id
            );
            let shape = &body.shape;
            // A centroid must lie in the physical envelope, even on a
            // non-convex body. A discrete vertex box is not such an envelope.
            if let (Some("Tight" | "Conservative"), Some([lo, hi]), Some(c)) = (
                shape.bounds_kind.as_deref(),
                shape.bounds_mm,
                shape.centroid_mm,
            ) {
                ensure!(
                    (0..3)
                        .all(|i| lo[i] <= hi[i] && c[i] >= lo[i] - 0.001 && c[i] <= hi[i] + 0.001),
                    "centroid outside the measured body envelope {}",
                    body.id
                );
            }
            let vertices = index.witness(&body.id, &body.chain)?;
            Ok(Instance { body, vertices })
        })
        .collect()
}

fn gap(a: &Body, b: &Body) -> Option<f64> {
    let [x, y, z] = a.shape.centroid_mm?;
    let [u, v, w] = b.shape.centroid_mm?;
    Some((x - u).hypot(y - v).hypot(z - w))
}

fn volume_uncertainty(body: &Body) -> Option<f64> {
    let s = &body.shape;
    let ratio = (s.numeric_error_mm3?.abs() + s.model_uncertainty_mm3?.abs()) / s.volume_mm3?;
    ratio.is_finite().then_some(ratio)
}

fn full(body: &Body) -> bool {
    let s = &body.shape;
    s.volume_mm3.is_some_and(|v| v > 0.)
        && volume_uncertainty(body).is_some_and(|ratio| ratio < 1.)
        && s.area_mm2.is_some_and(|v| v > 0.)
        && s.centroid_mm.is_some()
}

fn compatible(a: &Instance, b: &Instance, t: &Tolerances) -> bool {
    let (p, q) = (&a.body.shape, &b.body.shape);
    let close =
        |x: f64, y: f64, floor: f64| (x - y).abs() <= floor.max(t.relative * x.abs().max(y.abs()));
    let pair =
        |x: Option<f64>, y: Option<f64>, floor| x.zip(y).is_none_or(|(x, y)| close(x, y, floor));
    if p.faces != q.faces
        || !pair(p.area_mm2, q.area_mm2, t.absolute_area_mm2)
        || !pair(p.volume_mm3, q.volume_mm3, t.absolute_volume_mm3)
        || gap(&a.body, &b.body).is_some_and(|d| d > t.position_mm)
        || p.covariance_mm2
            .zip(q.covariance_mm2)
            .is_some_and(|(lhs, rhs)| {
                lhs.into_iter()
                    .zip(rhs)
                    .any(|(x, y)| !close(x, y, t.absolute_moment_mm2))
            })
    {
        return false;
    }
    // A sphere can lack explicit vertices. In that case require both full
    // measurements. Incomplete mass properties always need spatial witnesses.
    match a.vertices.compare(&b.vertices, t.position_mm) {
        Some(ok) => ok,
        None => a.vertices.len() == 0 && b.vertices.len() == 0 && full(&a.body) && full(&b.body),
    }
}

// Find a perfect matching by augmenting paths. The matching is evidence of a
// bijection under the observed tests. Ties carry no part-identity assertion.
fn assign(rows: &[Vec<usize>]) -> Result<Vec<usize>> {
    let n = rows.len();
    let mut matched: Vec<Option<usize>> = vec![None; n];
    let mut slot: Vec<Option<usize>> = vec![None; n];
    for start in 0..n {
        let mut predecessor = vec![None; n];
        let mut queue = VecDeque::from([start]);
        let mut free = None;
        'search: while let Some(row) = queue.pop_front() {
            for &candidate in &rows[row] {
                if predecessor[candidate].is_some() {
                    continue;
                }
                predecessor[candidate] = Some(row);
                if let Some(used) = matched[candidate] {
                    queue.push_back(used);
                } else {
                    free = Some(candidate);
                    break 'search;
                }
            }
        }
        let mut at = free.context("no one-to-one assignment of placed bodies")?;
        loop {
            let row = predecessor[at].context("missing matching predecessor")?;
            matched[at] = Some(row);
            if let Some(old) = slot[row].replace(at) {
                at = old;
            } else {
                break;
            }
        }
    }
    slot.into_iter()
        .map(|idx| idx.context("unassigned source body"))
        .collect()
}

pub(super) fn check(
    before: &CadIr,
    after: &CadIr,
    t: &Tolerances,
    allow_unmeasured: bool,
) -> Result<Vec<BodyCheck>> {
    let sources = read(before).context("source measures")?;
    let targets = read(after).context("readback measures")?;
    ensure!(
        sources.len() == targets.len(),
        "placed body count changed from {} to {}",
        sources.len(),
        targets.len()
    );
    for instance in sources.iter().chain(&targets) {
        let s = &instance.body.shape;
        if s.volume_mm3.is_some_and(|v| v <= 0.) || s.area_mm2.is_some_and(|v| v <= 0.) {
            bail!("invalid measured solid {}", instance.body.id);
        }
    }
    let rows: Vec<Vec<usize>> = sources
        .iter()
        .map(|a| {
            targets
                .iter()
                .enumerate()
                .filter_map(|(i, b)| compatible(a, b, t).then_some(i))
                .collect()
        })
        .collect();
    if let Some(i) = rows.iter().position(Vec::is_empty) {
        bail!(
            "STEP failed placed shape comparison for {} ({:?})",
            sources[i].body.id,
            sources[i].body.chain
        );
    }
    let map = assign(&rows)?;
    let mut checks = Vec::new();
    for (index, (lhs, slot)) in sources.into_iter().zip(map).enumerate() {
        let rhs = &targets[slot];
        let before = lhs.body;
        let after = rhs.body.clone();
        let fully_measured = full(&before) && full(&after);
        if !fully_measured && !allow_unmeasured {
            bail!(
                "unavailable measurements for {}: {}. --allow-unmeasured retains incomplete evidence for review",
                before.id,
                before
                    .shape
                    .volume_issue
                    .as_deref()
                    .or(after.shape.volume_issue.as_deref())
                    .unwrap_or(
                        "missing area, volume, centroid or a volume distinguishable from zero"
                    )
            );
        }
        checks.push(BodyCheck {
            before_vertex_count: lhs.vertices.len(),
            after_vertex_count: rhs.vertices.len(),
            fully_measured,
            before_volume_uncertainty_fraction: volume_uncertainty(&before),
            after_volume_uncertainty_fraction: volume_uncertainty(&after),
            equivalent_candidates: rows[index].len(),
            volume_delta_mm3: before
                .shape
                .volume_mm3
                .zip(after.shape.volume_mm3)
                .map(|(a, b)| b - a),
            area_delta_mm2: before
                .shape
                .area_mm2
                .zip(after.shape.area_mm2)
                .map(|(a, b)| b - a),
            centroid_distance_mm: gap(&before, &after),
            before,
            after,
        });
    }
    Ok(checks)
}
