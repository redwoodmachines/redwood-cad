//! Replay a single contiguous, add-only opening sequence. Each join must
//! name the body created by the first sweep, and an evaluated state must
//! independently identify that same solid in the same definition.
use super::{History, Intent, csg};
use crate::scad_source::{Csg, Node, Sweep};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Prefix {
    pub model: Csg,
    pub scope_id: String,
    pub timeline_id: String,
    pub body_id: String,
    pub sweeps: Vec<String>,
    pub sweep_ids: Vec<String>,
    pub evaluation_ids: Vec<String>,
    pub editable_driver: String,
    pub frozen_drivers: Vec<String>,
    pub stop_reason: String,
    pub limitations: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TimelineProof {
    scope_id: String,
    timeline_id: String,
    body_id: String,
    steps: Vec<Step>,
    stop_reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Step {
    feature_id: String,
    position: usize,
    sketch_id: String,
    sketch_owner: String,
    sketch_position: usize,
    parameter_id: String,
    evaluation_id: String,
}

fn only(v: &Value) -> Option<&Value> {
    let [one] = v.as_array()?.as_slice() else {
        return None;
    };
    Some(one)
}

fn map<'a>(v: &'a Value, key: &str) -> Option<BTreeMap<&'a str, &'a Value>> {
    let mut out = BTreeMap::new();
    for value in v[key].as_array()? {
        if out.insert(value["id"].as_str()?, value).is_some() {
            return None;
        }
    }
    Some(out)
}

fn evaluated_body(v: &Value) -> Option<&str> {
    let delta = &v["content"]["delta"];
    let body = only(&delta["records"]["bodies"])?;
    let identity = serde_json::json!([[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]]);
    (body["kind"] == "solid"
        && body["transform"] == identity
        && delta["instance_bodies"].as_array()?.is_empty()
        && delta["poses"].as_array()?.is_empty())
    .then(|| body["id"].as_str())?
}

fn targets_body(op: &Value, body: &str) -> Option<bool> {
    let t = &op["targets"];
    let hit = only(&only(&t["picks"]["value"])?["resolved"])?;
    Some(
        op["kind"] == "apply"
            && op["op"]["kind"] == "join"
            && t["kind"] == "selected"
            && t["at"]["kind"] == "input"
            && t["picks"]["kind"] == "named"
            && hit["kind"] == "body"
            && hit["value"] == body,
    )
}

pub(super) fn capture(design: &Value) -> Option<TimelineProof> {
    let s = only(&design["scopes"])?;
    let scope = s["definition"].as_str()?;
    let container = only(&design["containers"])?;
    let t = &container["value"];
    let members = t["members"].as_array()?;
    let last = only(&s["current"])?;
    if container["kind"] != "ordered"
        || t["kind"] != "timeline"
        || only(&s["roots"])? != &t["id"]
        || !s["occurrences"].as_object()?.is_empty()
        || !s["active_arrangements"].as_array()?.is_empty()
        || !s["unproduced"].as_array()?.is_empty()
        || last["status"] != "current"
        || last["at"]["kind"] != "after"
        || &last["at"]["value"] != members.last()?
        || !last["poses"].as_array()?.is_empty()
    {
        return None;
    }
    let features = map(design, "features")?;
    let sketches = map(design, "sketches")?;
    let params = map(design, "parameters")?;
    let mut after = BTreeMap::new();
    for v in design["evaluations"].as_array()? {
        let state = &v["of"]["value"];
        if v["scope"] != scope
            || v["status"] != "current"
            || v["of"]["kind"] != "state"
            || state["kind"] != "after"
            || state["value"]["kind"] != "feature"
        {
            continue;
        }
        if after.insert(state["value"]["value"].as_str()?, v).is_some() {
            return None;
        }
    }
    let mut seen = BTreeSet::new();
    let mut owners = BTreeMap::new();
    let mut proof = TimelineProof {
        scope_id: scope.into(),
        timeline_id: t["id"].as_str()?.into(),
        body_id: String::new(),
        steps: Vec::new(),
        stop_reason: "Reached the end of the recorded timeline.".into(),
    };
    for (position, m) in members.iter().enumerate() {
        if m["kind"] != "feature" {
            proof.stop_reason = format!(
                "Timeline member {} is not a standalone feature.",
                position + 1
            );
            break;
        }
        let id = m["value"].as_str()?;
        let f = *features.get(id)?;
        let name = f["name"].as_str().unwrap_or(id);
        let op = &f["definition"]["operation"];
        let e = &op["value"];
        let mut reason = || -> Option<&'static str> {
            if !seen.insert(id)
                || f["suppressed"]["kind"] != "literal"
                || f["suppressed"]["value"] != false
            {
                return Some("inactive, duplicate or unresolved timeline member");
            }
            if op["kind"] == "sketch" {
                let sketch_id = e.as_str()?;
                if sketches.get(sketch_id)?["owner"] != id
                    || owners.insert(sketch_id, (id, position)).is_some()
                {
                    return Some("ambiguous sketch ownership");
                }
                return Some("");
            }
            if op["kind"] != "extrude" {
                return Some("operation beyond sketch extrusion");
            }
            let pick = e["profile"]["picks"]["value"].as_array()?.first()?;
            if pick["target"]["kind"] != "sketch_region" {
                return Some("profile requires a native face or another unresolved reference");
            }
            let sketch_id = pick["target"]["value"]["sketch"].as_str()?;
            let &(owner, sketch_position) = owners.get(sketch_id)?;
            let param = e["span"]["end"]["value"]["value"].as_str()?;
            let p = *params.get(param)?;
            if p["scope"] != scope || p["owner"]["kind"] != "feature" || p["owner"]["value"] != id {
                return Some("sweep parameter belongs to another scope");
            }
            let evaluated = *after.get(id)?;
            let body = evaluated_body(evaluated)?;
            let boolean = &e["output"]["boolean"];
            if proof.steps.is_empty() {
                if boolean["kind"] != "new_body" {
                    return Some("opening sweep is not a new body");
                }
                proof.body_id = body.into();
            } else if body != proof.body_id || !targets_body(boolean, body)? {
                return Some("join target is not the original evaluated body");
            }
            proof.steps.push(Step {
                position,
                feature_id: id.into(),
                sketch_id: sketch_id.into(),
                sketch_position,
                sketch_owner: owner.into(),
                parameter_id: param.into(),
                evaluation_id: evaluated["id"].as_str()?.into(),
            });
            Some("")
        };
        let reason = reason().unwrap_or("missing evaluation, owner or target evidence");
        if !reason.is_empty() {
            proof.stop_reason = format!("Stopped before {name}. {reason}.");
            break;
        }
    }
    (!proof.steps.is_empty()).then_some(proof)
}

// Published sketches retain solved coordinates. A change to a supporting
// sweep could otherwise detach geometry still on its original sketch plane.
fn freeze(n: &mut Node) {
    match n {
        Node::Sweep(Sweep::Polygon { height, .. }) => height.binding = None,
        Node::Sweep(Sweep::Radial {
            centers, stations, ..
        }) => {
            for d in centers.iter_mut().chain(stations).flatten() {
                d.binding = None;
            }
        }
        Node::Cube { size, .. } => size[2].binding = None,
        Node::Cylinder { height, .. }
        | Node::AnalyticCylinder { height, .. }
        | Node::AnalyticFrustum { height, .. } => height.binding = None,
        Node::Translate { child, .. } | Node::Rotate { child, .. } => freeze(child),
        Node::Union(nodes) | Node::Intersection(nodes) => nodes.iter_mut().for_each(freeze),
        Node::Difference { base, tools } => {
            freeze(base);
            tools.iter_mut().for_each(freeze);
        }
    }
}

pub fn csg_prefix(history: &History) -> Result<Prefix> {
    let proof = history
        .prefix_evidence
        .as_ref()
        .context("no single-body opening sequence with evaluated targets")?;
    let [timeline] = history.timelines.as_slice() else {
        anyhow::bail!("expected one ordered timeline")
    };
    let features: BTreeMap<_, _> = history.features.iter().map(|f| (&f.id, f)).collect();
    ensure!(
        features.len() == history.features.len(),
        "duplicate feature IDs"
    );
    let active_sketch = |id: &String| {
        features
            .get(id)
            .is_some_and(|f| f.operation == "sketch" && f.suppressed == Some(false))
    };
    let mut nodes = Vec::new();
    let mut sweeps = Vec::new();
    let mut ids = Vec::new();
    let mut evaluations = Vec::new();
    let mut drivers = Vec::new();
    let mut edits = Vec::new();
    let mut stop_reason = proof.stop_reason.clone();
    let mut next = 0;
    for step in &proof.steps {
        let id = &step.feature_id;
        ensure!(
            timeline.get(step.position) == Some(id)
                && step.sketch_position < step.position
                && timeline.get(step.sketch_position) == Some(&step.sketch_owner)
                && step.position >= next
                && timeline[next..step.position].iter().all(active_sketch)
                && active_sketch(&step.sketch_owner),
            "inconsistent source timeline"
        );
        next = step.position + 1;
        let feature = features.get(id).context("missing feature")?;
        let name = feature.name.as_ref().unwrap_or(id);
        let solid = match history.extrusion(id) {
            Ok(v) => v,
            Err(e) => {
                stop_reason = format!("Stopped before {name}. {e}.");
                break;
            }
        };
        let p = &history.parameters[&solid.parameter_key];
        ensure!(
            p.id == step.parameter_id
                && solid.sketch_id == step.sketch_id
                && solid.source_intent
                    == if nodes.is_empty() {
                        Intent::NewBody
                    } else {
                        Intent::JoinTool
                    },
            "changed extrusion binding"
        );
        let tool = match csg::project(&history.source_sha256, solid) {
            Ok(v) => v,
            Err(e) => {
                stop_reason = format!("Stopped before {name}. {e}.");
                break;
            }
        };
        nodes.push(tool.root);
        sweeps.push(name.clone());
        ids.push(id.clone());
        evaluations.push(step.evaluation_id.clone());
        drivers.push(solid.driver.clone());
        edits.push(solid.depth_mm != p.value.context("missing source depth")?.abs());
    }
    let editable_driver = drivers.pop().context("no replayable opening sweep")?;
    edits.pop();
    ensure!(
        !edits.contains(&true),
        "an upstream depth edit requires a new native sketch solve"
    );
    ensure!(
        !drivers.contains(&editable_driver),
        "shared depth also affects an upstream feature"
    );
    let n = nodes.len() - 1;
    nodes[..n].iter_mut().for_each(freeze);
    let root = if n == 0 {
        nodes.remove(0)
    } else {
        Node::Union(nodes)
    };
    Ok(Prefix {
        model: Csg {
            source_sha256: history.source_sha256.clone(),
            root,
        },
        scope_id: proof.scope_id.clone(),
        timeline_id: proof.timeline_id.clone(),
        body_id: proof.body_id.clone(),
        sweeps,
        sweep_ids: ids,
        evaluation_ids: evaluations,
        editable_driver,
        frozen_drivers: drivers,
        stop_reason,
        limitations: concat!(
            "Partial native timeline. Retains evaluated sketch placements and a single active ",
            "depth on the last included sweep. Upstream depths are frozen because their edits ",
            "need a new native sketch solve. Check contact and validity after editing. ",
            "Later features are omitted."
        )
        .into(),
    })
}
