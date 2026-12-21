use super::*;
use crate::compiler::host_audit::shell as host;
use serde_json::Value;
use std::{
    io::{Cursor, Read},
    path::Path,
};
use zip::ZipArchive;

#[derive(Debug, Serialize)]
pub struct Transfer {
    pub driver: String,
    pub old_mm: f64,
    pub new_mm: f64,
    pub source_sha256: String,
    pub saved_sha256: String,
    pub old_volume_mm3: f64,
    pub new_volume_mm3: f64,
    pub solver_dof: BTreeMap<String, u64>,
    pub material_change: Option<Value>,
    pub native_version: Vec<String>,
}
#[derive(Debug, Serialize)]
pub struct Report {
    pub terminal: String,
    pub steps: Vec<Transfer>,
    pub incoming_sha256: Option<String>,
    pub limitations: Vec<String>,
}

impl Program {
    fn set(&mut self, key: &str, value: f64) -> Result<()> {
        ensure!(
            value.is_finite() && value > MARGIN && value < 1e5,
            "invalid shell dimension"
        );
        let slot = self.bindings.get(key).context("unknown shell dimension")?;
        let prior = self
            .drivers_mm
            .get_mut(key)
            .context("unbound shell dimension")?;
        if let Binding::Dimension { sketch, index } = slot {
            let rule = self
                .sketches
                .get_mut(sketch)
                .and_then(|s| s.constraints.get_mut(*index))
                .context("missing sketch datum")?;
            ensure!(
                rule.value == *prior
                    && rule.driving
                    && rule.active
                    && matches!(rule.kind, 6..=8 | 18),
                "protected datum"
            );
            rule.value = value;
        }
        *prior = value;
        Ok(())
    }
    fn change<'a>(&'a self, key: &str, value: f64) -> Result<host::Change<'a>> {
        let (object, input) = match &self.bindings[key] {
            Binding::Length { object } => (object.as_str(), host::Input::Depth),
            Binding::Thickness { object } => (object.as_str(), host::Input::Thickness),
            Binding::Dimension { sketch, index } => {
                let kind = match self.sketches[sketch].constraints[*index].kind {
                    6 => "Distance",
                    7 => "DistanceX",
                    8 => "DistanceY",
                    18 => "Diameter",
                    _ => bail!("unsupported sketch datum"),
                };
                (
                    sketch.as_str(),
                    host::Input::Sketch {
                        index: *index,
                        kind,
                    },
                )
            }
        };
        Ok(host::Change {
            object,
            input,
            old: self.drivers_mm[key],
            value,
        })
    }
    fn measurements(&self, report: &Value, stage: &str) -> Result<()> {
        let expected = self.model.measured(&self.drivers_mm)?;
        let indices = [1, 2, 4, 6];
        ensure!(self.order.len() == 7, "unrecognized chain");
        for (&i, e) in indices.iter().zip(&expected) {
            let name = &self.order[i];
            let shape = &report[stage]["objects"][name]["shape"];
            for (k, v) in [("volume_mm3", e.volume), ("area_mm2", e.area)] {
                let actual = shape[k].as_f64().context("missing native measurement")?;
                ensure!(
                    (v - actual).abs() <= 1e-6_f64.max(v.abs() * 1e-8),
                    "unexpected {k} on {name} at {stage}"
                );
            }
        }
        Ok(())
    }
    fn solved(&self, view: &Value) -> Result<BTreeMap<String, u64>> {
        let mut dof = BTreeMap::new();
        for (key, s) in &self.sketches {
            let active = &view["sketches"][format!("main/{key}")];
            ensure!(
                active["degrees_of_freedom"] == 0
                    && active["fully_constrained"] == true
                    && active["geometry"]
                        .as_array()
                        .is_some_and(|g| g.len() == s.geometry.len())
                    && active["constraints"]
                        .as_array()
                        .is_some_and(|g| g.len() == s.constraints.len()),
                "unresolved live sketch {key}"
            );
            for (i, entry) in s.geometry.iter().enumerate() {
                let raw = &active["geometry"][i];
                let coordinate = |field: &str, p: &Xy| -> Result<()> {
                    for j in 0..3 {
                        let expected = if j == 2 {
                            0.
                        } else {
                            p[j].get(&self.drivers_mm)?
                        };
                        let x = raw[field][j]
                            .as_f64()
                            .context("missing native coordinate")?;
                        ensure!(
                            near(x, expected),
                            "unverified native coordinate on {key}.{i}"
                        );
                    }
                    Ok(())
                };
                let kind = match &entry.primitive {
                    Primitive::Point { .. } => "Part::GeomPoint",
                    Primitive::Line { a, b } => {
                        coordinate("StartPoint", a)?;
                        coordinate("EndPoint", b)?;
                        "Part::GeomLineSegment"
                    }
                    Primitive::Circle { center, radius } => {
                        coordinate("Center", center)?;
                        ensure!(
                            near(
                                raw["radius_mm"].as_f64().context("missing radius")?,
                                radius.get(&self.drivers_mm)?
                            ),
                            "unverified bore radius"
                        );
                        "Part::GeomCircle"
                    }
                };
                ensure!(
                    raw["type"] == kind && raw["construction"] == entry.construction,
                    "unverified native primitive {key}.{i}"
                );
            }
            for (j, c) in s.constraints.iter().enumerate() {
                let v = &active["constraints"][j];
                ensure!(
                    v["active"] == c.active && v["driving"] == c.driving,
                    "inactive native constraint"
                );
                for ([id, pos], field) in c.elements.iter().zip(["First", "Second", "Third"]) {
                    ensure!(
                        v[field] == *id && v[format!("{field}Pos")] == *pos,
                        "constraint operands changed"
                    );
                }
                if matches!(c.kind, 6..=8 | 18) {
                    ensure!(v["value"] == c.value, "unrequested live dimension on {key}")
                }
            }
            dof.insert(key.clone(), 0);
        }
        Ok(dof)
    }
}
fn compare(predicted: &Program, actual: &Program) -> Result<()> {
    let mut pinned = predicted.clone();
    pinned.source_sha256.clone_from(&actual.source_sha256);
    if !predicted.objects.values().any(|o| o.kind == "App::Point")
        && let Some((name, origin)) = actual.objects.iter().find(|(_, o)| o.kind == "App::Point")
    {
        ensure!(
            !pinned.objects.contains_key(name),
            "origin replaced an existing object"
        );
        pinned.objects.insert(name.clone(), origin.clone());
    }
    ensure!(
        pinned == *actual,
        "saved shell changed an unrequested feature, link, identity, equation, geometry or constraint"
    );
    Ok(())
}
pub fn update(
    id: &str,
    source: &[u8],
    changes: &Edits,
    runner: &Path,
) -> Result<(Vec<u8>, Report)> {
    let mut current = lift(id, source)?;
    ensure!(!changes.is_empty(), "no shell edit");
    let mut check = current.clone();
    for (key, &v) in changes {
        check.set(key, v)?;
        check.model.measured(&check.drivers_mm)?;
    }
    let mut bytes = source.to_vec();
    let mut steps = Vec::new();
    for (key, &v) in changes {
        let old = current.drivers_mm[key];
        ensure!((v - old).abs() > 1e-9, "no material input change");
        let change = current.change(key, v)?;
        let (saved, report) = host::run(runner, &bytes, &current.terminal, Some(change))?;
        current.measurements(&report, "after_recompute")?;
        current.solved(&report["audit"]["initial"])?;
        let next = lift(id, &saved)?;
        let mut predicted = current.clone();
        predicted.set(key, v)?;
        compare(&predicted, &next)?;
        next.measurements(&report, "after_edit")?;
        next.measurements(&report, "reopened")?;
        next.solved(&report["audit"]["edited"])?;
        let solver_dof = next.solved(&report["audit"]["reopened"])?;
        steps.push(Transfer {
            driver: key.clone(),
            old_mm: old,
            new_mm: v,
            source_sha256: current.source_sha256.clone(),
            saved_sha256: next.source_sha256.clone(),
            old_volume_mm3: current.model.measured(&current.drivers_mm)?[3].volume,
            new_volume_mm3: next.model.measured(&next.drivers_mm)?[3].volume,
            solver_dof,
            material_change: report["constraint"].get("change").cloned(),
            native_version: serde_json::from_value(report["version"].clone())?,
        });
        current = next;
        bytes = saved;
    }
    Ok((
        bytes,
        Report {
            terminal: current.terminal,
            steps,
            incoming_sha256: None,
            limitations: vec![
                "A headless save may remove appearance and preview data, add an origin point and rewrite native topology names. The selected geometry and its incidence are checked on each save.".into(),
                "The OpenSCAD recipient has editable dimensions and polygonal bores. The native sketch history and reference names remain on the FreeCAD side.".into(),
            ],
        },
    ))
}

/// FreeCAD rewrites its save time even when a native transaction is repeated
/// exactly. Compare all XML bytes outside that single UTC timestamp.
fn redact_saved_time(data: &mut [u8]) -> Result<()> {
    let range = {
        let xml = std::str::from_utf8(data)?;
        let tree = roxmltree::Document::parse(xml)?;
        let node = graph::field(tree.root_element(), "LastModifiedDate", "String")?;
        let date = node
            .attribute_node("value")
            .context("missing native save time")?;
        let span = date.range_value();
        let value = &data[span.clone()];
        let pattern = b"0000-00-00T00:00:00Z";
        ensure!(
            value.len() == pattern.len()
                && value.iter().zip(pattern).all(|(v, p)| {
                    if *p == b'0' {
                        v.is_ascii_digit()
                    } else {
                        v == p
                    }
                }),
            "unexpected native save time"
        );
        span
    };
    data[range].fill(0);
    Ok(())
}

pub(super) fn inventory(bytes: &[u8]) -> Result<BTreeMap<String, String>> {
    let mut archive = ZipArchive::new(Cursor::new(bytes))?;
    let mut files = BTreeMap::new();
    for i in 0..archive.len() {
        let mut entry = archive.by_index(i)?;
        let key = entry.name()?.into_owned();
        let mut data = Vec::new();
        entry.read_to_end(&mut data)?;
        if key == "Document.xml" {
            redact_saved_time(&mut data)?;
        }
        ensure!(
            files.insert(key, digest(&data)).is_none(),
            "conflicting archive members"
        );
    }
    Ok(files)
}
/// Native adoption requires an independent solve of the returned file and
/// exact agreement of the reproduced feature records and shape caches.
pub fn accept(id: &str, base: &[u8], incoming: &[u8], runner: &Path) -> Result<(Edits, Report)> {
    let mut expected = lift(id, base)?;
    let got = lift(id, incoming)?;
    let mut changes = Edits::new();
    for (k, &v) in &got.drivers_mm {
        if expected.drivers_mm.get(k) != Some(&v) {
            expected.set(k, v)?;
            changes.insert(k.clone(), v);
        }
    }
    ensure!(!changes.is_empty(), "no changed shell inputs");
    compare(&expected, &got)?;
    let (recomputed, record) = host::run(runner, incoming, &got.terminal, None)?;
    got.solved(&record["audit"]["initial"])?;
    got.measurements(&record, "after_recompute")?;
    compare(&got, &lift(id, &recomputed)?)?;
    let (replayed, mut report) = update(id, base, &changes, runner)?;
    ensure!(
        inventory(&replayed)? == inventory(incoming)?,
        "unexplained native object, appearance, topology or cache change"
    );
    report.incoming_sha256 = Some(got.source_sha256);
    Ok((changes, report))
}
