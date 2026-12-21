//! Transfer a prismatic history with two outward end-face joins and a return cut.
//! Face IDs are scoped to the native input evaluation that resolved the selection.
//! A regenerated model retains each support as an end of the previous body,
//! rebuilding its complete section from the driving sketch and sweep dimensions.
mod prism;
mod select;
use super::{CapProof, History, Prefix, cap, csg_prefix};
use crate::scad_source::{Csg, Dim, Node};
use anyhow::{Context, Result, ensure};
pub(super) use select::capture;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

const EPS: f64 = 1e-7;
type Rect = [[f64; 2]; 2];
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < EPS
}
fn contains(r: &Rect, p: [f64; 2]) -> bool {
    (0..2).all(|i| r[0][i] < p[i] && p[i] < r[1][i])
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaceStep {
    pub name: String,
    pub feature_id: String,
    pub input_evaluation_id: String,
    pub evaluation_id: String,
    pub body_id: String,
    pub face_id: String,
    pub loop_ids: Vec<String>,
    pub native_pick: i64,
    pub parameter_id: String,
    pub driver: String,
    pub depth_mm: f64,
    pub support_z_mm: f64,
    pub outward_z: i8,
    pub cut: bool,
    pub depends_on: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SequenceProof {
    cap: CapProof,
    steps: [FaceStep; 3],
    section: Vec<Rect>,
    z_mm: [f64; 2],
    stop_reason: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sequence {
    pub model: Csg,
    pub drivers: BTreeMap<String, f64>,
    pub sweeps: Vec<String>,
    pub sweep_ids: Vec<String>,
    pub cap: CapProof,
    pub steps: Vec<FaceStep>,
    pub frozen_drivers: Vec<String>,
    pub stop_reason: String,
    pub limitations: String,
}

// The prefix compiler accepts more geometry than this consumer. Here each
// included sweep must be a single, axis-aligned box spanning the same Z range.
fn section(p: &Prefix) -> Result<(Vec<Rect>, [f64; 2])> {
    let Node::Union(nodes) = &p.model.root else {
        anyhow::bail!("expected joined prism")
    };
    ensure!(
        (3..=32).contains(&nodes.len()) && nodes.len() == p.sweep_ids.len(),
        "unsupported number of sweeps"
    );
    let mut profile = Vec::new();
    let mut z = [0.; 2];
    for (i, n) in nodes.iter().enumerate() {
        let b = cap::bounds(n).context("expected an axial sweep")?;
        let ends = b.map(|v| v[2]);
        if i == 0 {
            z = ends;
        }
        ensure!(
            close(ends[0], z[0]) && close(ends[1], z[1]),
            "partial-height sweep"
        );
        profile.push(b.map(|[x, y, _]| [x, y]));
    }
    Ok((profile, z))
}

// Admit one rectangle comprising the roof. Each vertical wall must keep a
// positive-width contact with it, a positive-height cavity and its base.
// Requiring the same ordered walls protects every opening, not just total area.
fn contacts(section: &[Rect], holes: usize) -> Result<()> {
    let (roof, rest) = section.split_last().context("missing roof")?;
    let (base, columns) = rest.split_first().context("missing base")?;
    ensure!(
        columns.len() >= 2 && columns.len() == holes + 1 && roof[0][1] > base[1][1] + EPS,
        "changed end openings"
    );
    let mut walls = columns.to_vec();
    walls.sort_by(|a, b| a[0][0].total_cmp(&b[0][0]));
    ensure!(
        close(walls[0][0][0], base[0][0])
            && close(walls.last().unwrap()[1][0], base[1][0])
            && close(roof[0][0], walls[0][1][0])
            && close(roof[1][1], walls[0][1][1])
            && roof[1][0] <= base[1][0] + EPS
            && walls.windows(2).all(|w| w[0][1][0] + EPS < w[1][0][0]),
        "roof or walls moved outside their support"
    );
    for (i, w) in walls.iter().enumerate() {
        ensure!(
            close(w[0][1], base[1][1])
                && w[1][1] + EPS >= roof[0][1]
                && w[1][1] <= roof[1][1] + EPS
                && (i == 0 || roof[1][0] > w[0][0] + EPS),
            "edit detached a wall or opened an end profile"
        );
    }
    Ok(())
}

fn fixed(value: f64) -> Dim {
    Dim {
        binding: None,
        value,
    }
}
fn bound(key: &str, value: f64) -> Dim {
    Dim {
        binding: Some(key.into()),
        value,
    }
}
fn spin(degrees: [f64; 3], child: Node) -> Node {
    Node::Rotate {
        degrees: degrees.map(fixed),
        child: Box::new(child),
    }
}
fn at(offset: [Dim; 3], child: Node) -> Node {
    Node::Translate {
        offset,
        child: Box::new(child),
    }
}

// A copied end profile keeps the two live roof dimensions and every frozen
// wall. All its boxes share one positive extent. Rotate a proper frame for
// negative Z, avoiding both scaled bindings and silently mirrored footprints.
fn layer(s: &[Rect], roof: [Dim; 2], step: &FaceStep, z: [f64; 2], support: &Dim) -> Node {
    let mut pieces = vec![];
    let forward = step.cut || step.outward_z > 0;
    for (i, r) in s.iter().enumerate() {
        let top = i + 1 == s.len();
        let mut size = if top {
            roof.clone()
        } else {
            std::array::from_fn(|j| fixed(r[1][j] - r[0][j]))
        };
        if forward && top {
            size.swap(0, 1);
        }
        let [x, y] = size;
        let solid = Node::Cube {
            size: [x, y, bound(&step.driver, step.depth_mm)],
            center: false,
        };
        let (start, axis) = if !forward {
            (r[1][1], spin([180., 0., 0.], solid))
        } else if top {
            (r[1][1], spin([0., 0., -90.], solid))
        } else {
            (r[0][1], solid)
        };
        pieces.push(at([r[0][0], start, 0.].map(fixed), axis));
    }
    let mut root = Node::Union(pieces);
    if step.cut {
        // The cut starts on the outward end created by the preceding join.
        // Its translation and that join height intentionally share one driver.
        let start = at(
            [fixed(0.), fixed(0.), support.clone()],
            spin([180., 0., 0.], root),
        );
        root = spin([180., 0., 0.], start);
    }
    at(
        [0., 0., z[usize::from(step.outward_z > 0)]].map(fixed),
        root,
    )
}

/// Rebuild the portable sequence from immutable native evidence and a sparse
/// map of absolute, positive millimetre values. Pass all retained edits when
/// starting from a new lift. The native F3D archive stays unchanged.
pub fn sequence(h: &History, edits: &BTreeMap<String, f64>) -> Result<Sequence> {
    let proof = h
        .sequence_evidence
        .as_ref()
        .context("no resolved prismatic end-face sequence")?;
    let mut history = h.clone();
    let cap = &proof.cap;
    let (sweep, depth) = history.depth_driver(&cap.feature_id)?;
    let mut drivers =
        BTreeMap::from([(sweep.clone(), depth), (cap.driver.clone(), cap.nominal_mm)]);
    let mut steps = proof.steps.clone();
    for step in &steps {
        ensure!(
            drivers.insert(step.driver.clone(), step.depth_mm).is_none(),
            "duplicated sequence driver"
        );
    }
    for (key, value) in edits {
        ensure!(
            (1e-6..=1e7).contains(value),
            "expected a positive sequence length in mm"
        );
        *drivers
            .get_mut(key)
            .context("unknown or protected Fusion sequence driver")? = *value;
    }
    history.set_depth(&cap.feature_id, drivers[&sweep])?;
    let mut prefix = csg_prefix(&history)?;
    let thickness = drivers[&cap.driver];
    cap::update(&history, &mut prefix.model, cap, thickness)?;
    let (profile, z) = section(&prefix)?;
    let (r, prev) = profile.split_last().context("missing cap")?;
    let (saved, orig) = proof
        .section
        .split_last()
        .context("missing source section")?;
    ensure!(
        z == proof.z_mm
            && prev == orig
            && r[0][0] == saved[0][0]
            && r[1][1] == saved[1][1]
            && close(r[1][0] - r[0][0], drivers[&sweep])
            && close(r[1][1] - r[0][1], thickness),
        "source section changed"
    );
    let openings = steps[0]
        .loop_ids
        .len()
        .checked_sub(1)
        .context("no end profile")?;
    contacts(&profile, openings)?;
    let roof = [
        bound(&sweep, drivers[&sweep]),
        bound(&cap.driver, thickness),
    ];
    let back = bound(&steps[1].driver, drivers[&steps[1].driver]);
    ensure!(
        drivers[&steps[2].driver] + EPS < back.value,
        "return cut must remain inside the preceding extension"
    );
    let mut input = prefix
        .evaluation_ids
        .last()
        .context("missing prefix evaluation")?
        .clone();
    let start = history.timelines[0]
        .iter()
        .position(|id| *id == cap.feature_id)
        .context("missing cap")?
        + 1;
    for (i, step) in steps.iter_mut().enumerate() {
        let (key, p) = history
            .parameters
            .iter()
            .find(|(_, p)| p.id == step.parameter_id)
            .context("missing face driver")?;
        ensure!(
            p.owner_id.as_deref() == Some(&step.feature_id)
                && step.input_evaluation_id == input
                && history.timelines[0].get(start + i) == Some(&step.feature_id)
                && history.features.iter().any(|f| f.id == step.feature_id
                    && f.suppressed == Some(false)
                    && f.operation == "extrude")
                && step.driver == super::depth_key(key, p.value.context("missing extent")?)
                && p.unit.as_deref() == Some("mm")
                && p.value.map(f64::abs) == Some(step.depth_mm)
                && step.cut == (i == 2)
                && step.outward_z == if i == 0 { 1 } else { -1 }
                && step.body_id == prefix.body_id
                && step.loop_ids.len() == openings + 1,
            "changed face evidence"
        );
        input.clone_from(&step.evaluation_id);
        step.depth_mm = drivers[&step.driver];
        step.support_z_mm = if i == 0 {
            z[1]
        } else if i == 1 {
            z[0]
        } else {
            z[0] - back.value
        };
        let tool = layer(&profile, roof.clone(), step, z, &back);
        prefix.model.root = if step.cut {
            Node::Difference {
                base: Box::new(prefix.model.root),
                tools: vec![tool],
            }
        } else {
            Node::Union(vec![prefix.model.root, tool])
        };
        prefix.sweeps.push(step.name.clone());
        prefix.sweep_ids.push(step.feature_id.clone());
    }
    Ok(Sequence {
        model: prefix.model,
        drivers,
        sweeps: prefix.sweeps,
        sweep_ids: prefix.sweep_ids,
        cap: cap.clone(),
        steps: steps.into(),
        frozen_drivers: prefix.frozen_drivers,
        stop_reason: proof.stop_reason.clone(),
        limitations: format!(
            "Partial prismatic history in mm. The earlier sketches stay fixed. The roof must contact every wall and retain {openings} openings. The return cut must be shallower than its supporting extension. Later features are omitted. The F3D stays unchanged."
        ),
    })
}
