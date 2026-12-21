//! Native edit protocol. A no-op solve first establishes the host's own
//! representation of retained stock. The edit must reproduce that exact
//! stock and the predicted local response of the cylindrical cuts.
use super::{Pattern, Program, lift, surface};
use crate::{compiler::host_audit as host, freecad};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{collections::BTreeMap, f64::consts::PI, path::Path};

type Edits = BTreeMap<String, f64>;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Transfer {
    pub driver: String,
    pub native_property: String,
    pub old_mm: f64,
    pub new_mm: f64,
    pub source_sha256: String,
    pub saved_sha256: String,
    pub old_volume_mm3: f64,
    pub new_volume_mm3: f64,
    pub expected_volume_delta_mm3: f64,
    pub measured_area_delta_mm2: f64,
    pub expected_area_delta_mm2: f64,
    pub solver_dof: BTreeMap<String, u64>,
    pub native_version: Vec<String>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Report {
    pub terminal: String,
    pub steps: Vec<Transfer>,
    pub limitations: Vec<String>,
    pub frozen_baseline_max_sample_mm: BTreeMap<String, f64>,
    pub incoming_sha256: Option<String>,
}

impl Pattern {
    fn set(&mut self, name: &str, v: f64) -> Result<()> {
        if name == self.through {
            self.through_mm = v;
        } else if name == self.counterbore {
            self.counterbore_mm = v;
        } else {
            ensure!(name == self.depth, "unknown dimension");
            self.depth_mm = v;
        }
        Ok(())
    }

    /// Negative material volume and new wall + shoulder area, net of
    /// entrance and exit disks. All other surfaces must be unchanged.
    fn contribution(&self) -> [f64; 2] {
        let count = self.centers.len() as f64;
        let h = self.thickness - self.depth_mm;
        let (d, c, b) = (self.through_mm, self.counterbore_mm, self.depth_mm);
        [
            -count * PI * 0.25 * (d * d * h + c * c * b),
            count * PI * (d * h + c * b - d * d * 0.5),
        ]
    }
}

fn schedule(p: &Program, changes: &Edits) -> Result<Vec<(String, f64)>> {
    let mut goal = p.pattern.clone();
    let mut pending = Edits::new();
    for (name, &v) in changes {
        let path = p
            .bindings
            .get(name)
            .with_context(|| format!("unknown or protected input {name}"))?;
        ensure!(v.is_finite() && v > 0. && v < 1e6, "invalid dimension");
        goal.set(path, v)?;
        if p.drivers_mm[name] != v {
            pending.insert(name.clone(), v);
        }
    }
    goal.domain()?;
    let mut ordered = Vec::new();
    let mut current = p.pattern.clone();
    while !pending.is_empty() {
        // Grow the counterbore before expanding a larger through-hole;
        // shrink the through-hole first if the outside diameter decreases.
        let mut next = None;
        for (name, &v) in &pending {
            let mut trial = current.clone();
            trial.set(&p.bindings[name], v)?;
            if trial.domain().is_ok() {
                next = Some((name.clone(), v, trial));
                break;
            }
        }
        let (name, v, trial) = next.context("no safe intermediate dimensions")?;
        pending.remove(&name);
        ordered.push((name, v));
        current = trial;
    }
    Ok(ordered)
}

fn graph_change(old: &Program, new: &Program, changes: &Edits) -> Result<()> {
    let mut graph = old.graph.clone();
    let mut expected = old.pattern.clone();
    let mut inputs = old.drivers_mm.clone();
    for (name, &v) in changes {
        let path = old.bindings.get(name).context("unknown edited binding")?;
        expected.set(path, v)?;
        inputs.insert(name.clone(), v);
        graph
            .variables
            .get_mut(path)
            .context("missing VarSet quantity")?
            .value = v;
        let mut matches = 0;
        for formula in graph
            .formulas
            .values_mut()
            .filter(|f| f.references.contains(path))
        {
            ensure!(
                formula.references.len() == 1 && formula.result.unit == "mm",
                "unexpected derived relation"
            );
            formula.result.value = v;
            matches += 1;
        }
        ensure!(matches == 1, "ambiguous dimension consumer");
    }
    expected.domain()?;
    ensure!(
        old.id == new.id
            && old.schema == new.schema
            && old.bindings == new.bindings
            && old.terminal == new.terminal
            && old.frozen_bodies == new.frozen_bodies
            && inputs == new.drivers_mm
            && graph == new.graph
            && expected == new.pattern,
        "a protected feature, input, support reference or dimension changed"
    );
    Ok(())
}

fn baseline(old: &Program, solved: &Program) -> Result<BTreeMap<String, f64>> {
    graph_change(old, solved, &Edits::new())?;
    let mut residuals = BTreeMap::new();
    ensure!(
        old.stock.len() == solved.stock.len(),
        "native solve changed body count"
    );
    for (a, b) in old.stock.iter().zip(&solved.stock) {
        if a.body == old.terminal {
            ensure!(a == b, "native rebuild changed editable stock");
        } else {
            residuals.insert(a.body.clone(), surface::authored_residual(a, b)?);
        }
    }
    Ok(residuals)
}

fn live(old: &Program, new: &Program, audit: &Value) -> Result<BTreeMap<String, u64>> {
    let initial = &audit["initial"];
    let mut lengths = initial["pad_lengths_mm"].clone();
    let mut sketches = initial["sketches"].clone();
    let mut dof = BTreeMap::new();
    for (id, obj) in &old.graph.objects {
        let Some(saved) = &obj.sketch else {
            continue;
        };
        let name = format!("main/{id}");
        let s = &sketches[&name];
        ensure!(
            s["degrees_of_freedom"] == 0
                && s["geometry"]
                    .as_array()
                    .is_some_and(|g| g.len() == saved.geometry_ids.len())
                && s["constraints"]
                    .as_array()
                    .is_some_and(|c| c.len() == saved.constraints),
            "unresolved sketch or missing constraints on {id}"
        );
        dof.insert(id.clone(), 0);
    }
    ensure!(
        sketches.as_object().is_some_and(|s| s.len() == dof.len()),
        "unknown live solver object"
    );
    let p = &old.pattern;
    let q = &new.pattern;
    for (owner, old_d, new_d) in [
        (&p.through_owner, p.through_mm, q.through_mm),
        (&p.counterbore_owner, p.counterbore_mm, q.counterbore_mm),
    ] {
        let ids = &old
            .graph
            .objects
            .get(&owner.sketch)
            .and_then(|s| s.sketch.as_ref())
            .context("missing cut sketch")?
            .geometry_ids;
        let sketch = &mut sketches[format!("main/{}", owner.sketch)];
        let constraint = sketch["constraints"]
            .get_mut(owner.diameter_constraint)
            .context("missing diameter constraint")?;
        ensure!(
            constraint["kind"] == "Diameter"
                && constraint["driving"] == true
                && constraint["active"] == true
                && host::same_state(&constraint["value"], &Value::from(old_d)),
            "stale live diameter"
        );
        constraint["value"] = Value::from(new_d);
        for id in &owner.geometry_ids {
            let idx = ids
                .iter()
                .position(|x| x == id)
                .context("missing live cut geometry")?;
            let g = sketch["geometry"].get_mut(idx).context("missing circle")?;
            ensure!(
                g["type"] == "Part::GeomCircle"
                    && g["construction"] == false
                    && host::same_state(&g["radius_mm"], &Value::from(0.5 * old_d)),
                "wrong live bore radius"
            );
            g["radius_mm"] = Value::from(0.5 * new_d);
        }
    }
    let depth = format!("main/{}", p.counterbore_owner.feature);
    ensure!(
        host::same_state(&lengths[&depth], &Value::from(p.depth_mm)),
        "stale live cut depth"
    );
    lengths[&depth] = Value::from(q.depth_mm);
    for stage in ["edited", "redo", "reopened"] {
        ensure!(
            host::same_state(&lengths, &audit[stage]["pad_lengths_mm"])
                && host::same_state(&sketches, &audit[stage]["sketches"]),
            "unexpected native sketch, constraint or extrusion response at {stage}"
        );
    }
    Ok(dof)
}

fn check(
    old: &Program,
    new: &Program,
    canonical: &Program,
    name: &str,
    v: f64,
    proof: &Value,
) -> Result<Transfer> {
    graph_change(old, new, &Edits::from([(name.to_owned(), v)]))?;
    ensure!(
        new.stock == canonical.stock,
        "unowned stock changed relative to the no-op solve"
    );
    ensure!(
        proof["sha256"] == old.source_sha256
            && proof["saved_sha256"] == new.source_sha256
            && proof["exported_object"] == old.terminal,
        "mismatched native evidence"
    );
    let before = &proof["after_recompute"]["objects"][&old.terminal]["shape"];
    let after = &proof["after_edit"]["objects"][&new.terminal]["shape"];
    let metric = |shape: &Value, key: &str| {
        shape[key]
            .as_f64()
            .context("missing live solid measurement")
    };
    let old_volume_mm3 = metric(before, "volume_mm3")?;
    let new_volume_mm3 = metric(after, "volume_mm3")?;
    let measured_area_delta_mm2 = metric(after, "area_mm2")? - metric(before, "area_mm2")?;
    let [v0, a0] = old.pattern.contribution();
    let [v1, a1] = new.pattern.contribution();
    let response = |observed: f64, expected: f64| {
        (observed - expected).abs() <= 1e-7_f64.max(expected.abs() * 1e-9)
    };
    ensure!(
        response(new_volume_mm3 - old_volume_mm3, v1 - v0)
            && response(measured_area_delta_mm2, a1 - a0)
            && host::same_state(&before["bounds_mm"], &after["bounds_mm"]),
        "native volume, area or extent deviates from the analytic cut"
    );
    let solver_dof = live(old, new, &proof["audit"])?;
    Ok(Transfer {
        driver: name.into(),
        native_property: old.bindings[name].clone(),
        old_mm: old.drivers_mm[name],
        new_mm: v,
        source_sha256: old.source_sha256.clone(),
        saved_sha256: new.source_sha256.clone(),
        old_volume_mm3,
        new_volume_mm3,
        expected_volume_delta_mm3: v1 - v0,
        measured_area_delta_mm2,
        expected_area_delta_mm2: a1 - a0,
        solver_dof,
        native_version: serde_json::from_value(proof["version"].clone())?,
    })
}

/// One transaction per changed quantity. A rejected intermediate state
/// never escapes as a partial source file.
pub fn update(id: &str, bytes: &[u8], changes: &Edits, runner: &Path) -> Result<(Vec<u8>, Report)> {
    let mut old = lift(id, bytes)?;
    let plan = schedule(&old, changes)?;
    let mut result = Report {
        terminal: old.terminal.clone(),
        steps: Vec::new(),
        limitations: old.limitations.clone(),
        frozen_baseline_max_sample_mm: BTreeMap::new(),
        incoming_sha256: None,
    };
    if plan.is_empty() {
        return Ok((bytes.to_vec(), result));
    }
    let (reference, _) = host::varset_baseline(runner, bytes, &old.terminal)?;
    let canonical = lift(id, &reference)?;
    result.frozen_baseline_max_sample_mm = baseline(&old, &canonical)?;
    let mut source = bytes.to_vec();
    for (name, value_mm) in plan {
        let (owner, field) = old.bindings[&name]
            .split_once('.')
            .context("invalid native binding")?;
        let change = host::Change::Variable {
            owner,
            name: field,
            value_mm,
        };
        let (saved, proof) = host::run(runner, &source, &old.terminal, Some(change))?;
        let new = lift(id, &saved).context("re-lifting the saved VarSet graph")?;
        result
            .steps
            .push(check(&old, &new, &canonical, &name, value_mm, &proof)?);
        source = saved;
        old = new;
    }
    Ok((source, result))
}

/// A user-supplied save has no trusted transaction chain. Require every
/// visible incoming cache and the original caches to pass, then independently
/// replay the proposed dimensions and compare the complete solved object data.
pub fn accept_native(id: &str, base: &[u8], incoming: &[u8], runner: &Path) -> Result<Report> {
    let old = lift(id, base)?;
    let new = lift(id, incoming)?;
    let changes: Edits = new
        .drivers_mm
        .iter()
        .filter(|(k, v)| old.drivers_mm.get(*k) != Some(*v))
        .map(|(k, v)| (k.clone(), *v))
        .collect();
    ensure!(!changes.is_empty(), "no new native dimensions");
    graph_change(&old, &new, &changes)?;
    for body in &old.frozen_bodies {
        for file in [base, incoming] {
            host::varset_baseline(runner, file, body)
                .with_context(|| format!("unverified frozen native cache for {body}"))?;
        }
    }
    let (observed, _) = host::varset_baseline(runner, incoming, &old.terminal)?;
    baseline(&new, &lift(id, &observed)?)?;
    let (replayed, mut report) = update(id, base, &changes, runner)?;
    let expected = lift(id, &replayed)?;
    graph_change(&expected, &new, &Edits::new())?;
    ensure!(
        expected.stock == new.stock,
        "incoming retained stock differs from native replay"
    );
    let object_data = |bytes: &[u8]| -> Result<String> {
        let xml = freecad::xml(bytes)?;
        let tree = roxmltree::Document::parse(&xml)?;
        let node = tree
            .root_element()
            .children()
            .find(|n| n.has_tag_name("ObjectData"))
            .context("missing native features")?;
        Ok(xml[node.range()].to_owned())
    };
    ensure!(
        object_data(&replayed)? == object_data(incoming)?,
        "unsupported native property changed"
    );
    report.incoming_sha256 = Some(new.source_sha256);
    Ok(report)
}

#[cfg(test)]
mod tests;
