//! A saved derivative is never an alternate source. Check both archives,
//! all owners and each solved step independently. A moving hole may preserve
//! total volume, so Boolean material evidence is mandatory even for rotations.
use super::{Binding, Pattern, Program, assemble, initial, key};
use crate::compiler::host_audit::{drill as host, same_state};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{collections::BTreeMap as Map, path::Path};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Report {
    pub terminal: String,
    pub source_sha256: String,
    pub frozen_baseline_max_sample_mm: Map<String, f64>,
    pub steps: Vec<Transfer>,
    pub limitations: Vec<String>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Transfer {
    pub driver: String,
    pub binding: Binding,
    pub before: f64,
    pub requested: f64,
    pub previous_working_sha256: String,
    pub saved_working_sha256: String,
    pub old_volume_mm3: f64,
    pub new_volume_mm3: f64,
    pub added_mm3: f64,
    pub removed_mm3: f64,
    pub predicted_volume_delta_mm3: f64,
    pub symmetric_difference_lower_bound_mm3: f64,
    pub solver_dof: Map<String, u64>,
    pub native_version: Vec<String>,
}
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-7
}

fn dimensions(base: &Program, changes: &Map<String, f64>) -> Result<[f64; 3]> {
    let p = &base.pattern;
    for (key, v) in changes {
        ensure!(
            base.bindings.contains_key(key) && v.is_finite(),
            "unknown or invalid drill control {key}"
        );
    }
    let r = if let Some(driver) = &p.radial {
        changes.get(&key(driver)?).copied().unwrap_or(p.radial_mm)
    } else {
        p.radial_mm
    };
    let a = changes
        .get(&key(&p.angle)?)
        .copied()
        .unwrap_or(p.orientation_deg);
    let d = changes
        .get(&key(&p.depth)?)
        .copied()
        .unwrap_or(p.nominal_depth_mm);
    p.validate_edit(r, a, d)?;
    Ok([r, a, d])
}

fn pattern(old: &Pattern, new: &Pattern, [radial, angle, depth]: [f64; 3]) -> Result<()> {
    let positions = old.positions(radial, angle)?;
    let apex = old.apex_depth_mm + depth - old.nominal_depth_mm;
    ensure!(
        close(new.apex_depth_mm, apex)
            && close(new.orientation_deg, angle)
            && positions.len() == new.centers_mm.len()
            && positions
                .iter()
                .flatten()
                .zip(new.centers_mm.iter().flatten())
                .all(|(&a, &b)| close(a, b)),
        "center or drill point placement changed"
    );
    let mut p = old.clone();
    p.radial_mm = radial;
    // The spreadsheet literal must match exactly. The solver stores the
    // angle in radians and converts to degrees for the public interface.
    p.orientation_deg = new.orientation_deg;
    p.nominal_depth_mm = depth;
    for pair in &mut p.pairs {
        if pair.ordinals == p.radial_pair {
            pair.distance_mm = radial;
        }
    }
    // Compare only after independently checking the solved numbers. The
    // clearance envelope is recalculated from every newly trimmed solid.
    p.centers_mm.clone_from(&new.centers_mm);
    p.apex_depth_mm = new.apex_depth_mm;
    p.angle_margin_deg = new.angle_margin_deg;
    p.radial_margin_mm = new.radial_margin_mm;
    p.depth_margin_mm = new.depth_margin_mm;
    ensure!(
        p == *new,
        "changed drill ownership, support, cutter or layout"
    );
    Ok(())
}

fn graph(old: &Program, new: &Program, changes: &Map<String, f64>) -> Result<()> {
    ensure!(
        old.id == new.id
            && old.scope == new.scope
            && old.bindings == new.bindings
            && old.source_sha256 == new.source_sha256
            && old.terminal == new.terminal,
        "foreign working document or changed ownership"
    );
    pattern(&old.pattern, &new.pattern, dimensions(old, changes)?)?;
    let mut expected = old.graph.clone();
    let mut drivers = old.drivers.clone();
    for (k, &v) in changes {
        let b = &old.bindings[k];
        expected
            .cells
            .get_mut(&format!("{}.{}", b.owner, b.address))
            .context("missing driver")?
            .value = v;
        drivers
            .get_mut(k)
            .context("unbound spreadsheet input")?
            .value = v;
        let out = &mut expected
            .formulas
            .get_mut(&b.target)
            .context("no direct consumer")?
            .result;
        let requested = if out.unit == "rad" { v.to_radians() } else { v };
        let observed = &new
            .graph
            .formulas
            .get(&b.target)
            .context("missing receiver")?
            .result;
        ensure!(
            close(observed.value, requested),
            "receiver failed to follow edited input"
        );
        out.value = observed.value;
    }
    ensure!(drivers == new.drivers, "unrequested quantity changed");
    ensure!(
        expected == new.graph,
        "protected sheet, feature, alias, reference or constraint changed"
    );
    Ok(())
}

fn residuals(old: &Program, new: &Program) -> Result<Map<String, f64>> {
    ensure!(
        old.stock.len() == new.stock.len(),
        "working occurrence count changed"
    );
    let mut out = Map::new();
    for (u, v) in old.stock.iter().zip(&new.stock) {
        let path = u.path.join("/");
        let distance = super::surface::frozen_residual(u, v)
            .with_context(|| format!("frozen stock {path}"))?;
        ensure!(
            out.insert(path, distance).is_none(),
            "ambiguous occurrence identity"
        );
    }
    Ok(out)
}

pub(super) fn validate_overlay(old: &Program, new: &Program) -> Result<()> {
    let edits = new
        .drivers
        .iter()
        .filter(|(k, q)| old.drivers.get(*k) != Some(*q))
        .map(|(k, q)| (k.clone(), q.value))
        .collect();
    graph(old, new, &edits)?;
    ensure!(
        old.protected_metadata == new.protected_metadata,
        "unverified overlay metadata"
    );
    residuals(old, new)?;
    Ok(())
}

fn live(p: &Program, snapshot: &Value) -> Result<Map<String, u64>> {
    let mut dof = Map::new();
    let drill = &p.pattern;
    let sheet = &snapshot["cells"];
    for (k, b) in &p.bindings {
        let raw = sheet[format!("main/{}", b.owner)][&b.address]
            .as_str()
            .context("missing live input")?;
        let n = raw
            .trim_start_matches('=')
            .trim()
            .strip_suffix(&b.unit)
            .context("changed unit of measure")?
            .trim()
            .parse::<f64>()?;
        ensure!(p.drivers[k].value == n, "wrong live value");
    }
    let sketches = snapshot["sketches"].as_object().context("no solver data")?;
    for (name, object) in &p.graph.objects {
        if let Some(record) = &object.sketch {
            let data = sketches
                .get(&format!("main/{name}"))
                .context("missing solved sketch")?;
            ensure!(
                data["constraints"]
                    .as_array()
                    .is_some_and(|v| v.len() == record.constraints)
                    && data["geometry"]
                        .as_array()
                        .is_some_and(|v| v.len() == record.geometry_ids.len()),
                "incomplete live sketch {name}"
            );
            dof.insert(
                name.clone(),
                data["degrees_of_freedom"]
                    .as_u64()
                    .context("invalid solver status")?,
            );
        }
    }
    ensure!(
        dof.len() == sketches.len() && dof.get(&drill.sketch) == Some(&0),
        "active drill profile lacks a complete solve"
    );
    let sketch = &snapshot["sketches"][format!("main/{}", drill.sketch)];
    let record = p
        .graph
        .objects
        .get(&drill.sketch)
        .and_then(|o| o.sketch.as_ref())
        .context("unresolved drill profile")?;
    for (id, center) in drill.geometry_ids.iter().zip(&drill.centers_mm) {
        let idx = record
            .geometry_ids
            .iter()
            .position(|v| v == id)
            .context("unknown circle id")?;
        let g = &sketch["geometry"][idx];
        ensure!(
            g["type"] == "Part::GeomCircle"
                && g["construction"] == false
                && g["radius_mm"]
                    .as_f64()
                    .is_some_and(|r| close(r * 2., drill.profile_mm))
                && [center[0], -center[1], center[2]]
                    .iter()
                    .enumerate()
                    .all(|(i, &v)| g["Center"][i].as_f64().is_some_and(|n| close(n, v))),
            "live circle center or size does not match solved profile"
        );
    }
    let hole = &snapshot["holes"][format!("main/{}", drill.feature)];
    for (field, n) in [
        ("depth_mm", drill.nominal_depth_mm),
        ("diameter_mm", drill.diameter_mm),
        ("point_angle_deg", drill.point_angle_deg),
    ] {
        ensure!(
            hole[field].as_f64().is_some_and(|x| close(x, n)),
            "live drill {field} changed"
        );
    }
    ensure!(
        hole["threaded"] == false && hole["suppressed"] == false,
        "unexpected drill mode"
    );
    Ok(dof)
}

fn change<'a>(p: &'a Program, name: &str, v: f64) -> Result<host::Change<'a>> {
    let b = p.bindings.get(name).context("no native sheet coordinate")?;
    Ok(host::Change {
        owner: &b.owner,
        address: &b.address,
        alias: &b.alias,
        receiver: &b.receiver,
        property: &b.property,
        unit: &b.unit,
        old: p.drivers[name].value,
        value: v,
    })
}

fn check(
    old: &Program,
    new: &Program,
    canonical: &Program,
    driver: &str,
    requested: f64,
    proof: &Value,
) -> Result<Transfer> {
    graph(old, new, &Map::from([(driver.into(), requested)]))?;
    ensure!(
        new.stock == canonical.stock,
        "a nonparticipating body, placement or retained drill stock changed"
    );
    ensure!(
        new.protected_metadata == canonical.protected_metadata,
        "unrequested native property metadata change"
    );
    let before = &proof["audit"]["initial"];
    let solver_dof = live(old, before)?;
    let active = format!("main/{}", old.pattern.sketch);
    let feature = format!("main/{}", old.pattern.feature);
    for stage in ["edited", "redo", "reopened"] {
        let s = &proof["audit"][stage];
        ensure!(
            live(new, s)? == solver_dof && same_state(&s["placements"], &before["placements"]),
            "placement or solver stability changed"
        );
        for (id, sketch) in before["sketches"].as_object().context("no live sketches")? {
            if id != &active {
                ensure!(
                    same_state(sketch, &s["sketches"][id]),
                    "unrelated sketch changed"
                );
            }
        }
        for (id, hole) in before["holes"].as_object().context("no live drills")? {
            if id != &feature {
                ensure!(same_state(hole, &s["holes"][id]), "unrelated drill changed");
            }
        }
    }
    let delta = &proof["audit"]["edit_difference"]["boolean"];
    let read = |s: &str| {
        proof[s]["objects"][&old.terminal]["shape"]["volume_mm3"]
            .as_f64()
            .context("missing body volume")
    };
    let a = &old.pattern;
    let b = &new.pattern;
    let cut_before = a.material_removed_mm3(a.radial_mm, a.orientation_deg, a.nominal_depth_mm)?;
    let cut_after = a.material_removed_mm3(b.radial_mm, b.orientation_deg, b.nominal_depth_mm)?;
    let predicted_volume_delta_mm3 = cut_before - cut_after;
    let symmetric_difference_lower_bound_mm3 =
        a.symmetric_difference_lower_bound_mm3(b.radial_mm, b.orientation_deg, b.nominal_depth_mm)?;
    let added_mm3 = delta["added_mm3"]
        .as_f64()
        .context("missing added volume")?;
    let removed_mm3 = delta["removed_mm3"]
        .as_f64()
        .context("missing removed volume")?;
    let old_volume_mm3 = read("after_recompute")?;
    let new_volume_mm3 = read("after_edit")?;
    ensure!(
        (new_volume_mm3 - old_volume_mm3 - predicted_volume_delta_mm3).abs() <= 1e-6
            && added_mm3 + removed_mm3 + 1e-6 >= symmetric_difference_lower_bound_mm3,
        "native response disagrees with the layered stock and drill geometry"
    );
    Ok(Transfer {
        driver: driver.into(),
        binding: old.bindings[driver].clone(),
        before: old.drivers[driver].value,
        requested,
        previous_working_sha256: old.working_sha256.clone(),
        saved_working_sha256: new.working_sha256.clone(),
        old_volume_mm3,
        new_volume_mm3,
        added_mm3,
        removed_mm3,
        predicted_volume_delta_mm3,
        symmetric_difference_lower_bound_mm3,
        solver_dof,
        native_version: serde_json::from_value(proof["version"].clone())?,
    })
}

pub fn update(
    id: &str,
    source: &[u8],
    working: Option<&[u8]>,
    changes: &Map<String, f64>,
    runner: &Path,
) -> Result<(Vec<u8>, Report)> {
    let (mut old, mut bytes) = initial(id, source, working)?;
    dimensions(&old, changes)?;
    let mut report = Report {
        terminal: old.terminal.clone(),
        source_sha256: old.source_sha256.clone(),
        steps: vec![],
        limitations: old.limitations.clone(),
        frozen_baseline_max_sample_mm: Map::new(),
    };
    let (saved, baseline) = host::run(runner, &bytes, &old.terminal, None)?;
    let canonical = assemble(id, old.scope.clone(), &saved)?;
    graph(&old, &canonical, &Map::new())?;
    report.frozen_baseline_max_sample_mm = residuals(&old, &canonical)?;
    live(&old, &baseline["audit"]["initial"])?;
    live(&canonical, &baseline["audit"]["reopened"])?;
    for (name, &value) in changes {
        if value == old.drivers[name].value {
            continue;
        }
        dimensions(&old, &Map::from([(name.clone(), value)]))?;
        let (saved, proof) = host::run(
            runner,
            &bytes,
            &old.terminal,
            Some(change(&old, name, value)?),
        )?;
        let new = assemble(id, old.scope.clone(), &saved)?;
        report
            .steps
            .push(check(&old, &new, &canonical, name, value, &proof)?);
        old = new;
        bytes = saved;
    }
    ensure!(
        !report.steps.is_empty(),
        "missing a changed drill dimension"
    );
    Ok((bytes, report))
}
