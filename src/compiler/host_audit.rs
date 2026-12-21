//! Check the native host's measured graph, transactions and saved solids.
//! Callers preflight the source and independently re-lift the result.
use crate::{compiler::host, digest};
use anyhow::{Context, Result, bail, ensure};
use host::{NATIVE_LIMIT, object_name};
use serde_json::Value;
use std::{io::Read, path::Path};
pub(crate) mod drill;
pub(crate) mod shell;

#[derive(Debug, Clone, Copy)]
pub(crate) enum Change<'a> {
    Length {
        object: &'a str,
        value_mm: f64,
    },
    Cell {
        owner: &'a str,
        address: &'a str,
        value_mm: f64,
        explicit_mm: bool,
    },
    Variable {
        owner: &'a str,
        name: &'a str,
        value_mm: f64,
    },
}

impl Change<'_> {
    fn value(self) -> f64 {
        match self {
            Self::Length { value_mm, .. }
            | Self::Cell { value_mm, .. }
            | Self::Variable { value_mm, .. } => value_mm,
        }
    }

    fn arguments(self) -> Result<Vec<String>> {
        let value = self.value();
        ensure!(value > 0. && value < 1e9, "invalid host dimension");
        match self {
            Self::Length { object, .. } => {
                object_name(object)?;
                Ok(vec![
                    "--pad-length".into(),
                    object.into(),
                    value.to_string(),
                ])
            }
            Self::Variable { owner, name, .. } => {
                object_name(owner)?;
                object_name(name)?;
                Ok(vec![
                    "--variable".into(),
                    owner.into(),
                    name.into(),
                    format!("{value}mm"),
                ])
            }
            Self::Cell {
                owner,
                address,
                explicit_mm,
                ..
            } => {
                object_name(owner)?;
                let row = address.trim_start_matches(|c: char| c.is_ascii_uppercase());
                ensure!(
                    row.len() < address.len()
                        && address.len() <= 16
                        && !row.starts_with('0')
                        && row.bytes().all(|c| c.is_ascii_digit())
                        && row.parse::<u32>().is_ok(),
                    "invalid cell address"
                );
                let literal = if explicit_mm {
                    format!("={value}mm")
                } else {
                    value.to_string()
                };
                Ok(vec!["--cell".into(), owner.into(), address.into(), literal])
            }
        }
    }
}

pub(crate) fn run(
    runner: &Path,
    bytes: &[u8],
    terminal: &str,
    change: Option<Change<'_>>,
) -> Result<(Vec<u8>, Value)> {
    let args = change
        .map(Change::arguments)
        .transpose()?
        .unwrap_or_default();
    let argv: Vec<_> = args.iter().map(String::as_str).collect();
    let (saved, report) = host::run(runner, bytes, terminal, &argv)?;
    verify(&report, bytes, &saved, terminal, change)?;
    Ok((saved, report))
}

/// Request the dedicated single-document VarSet preflight without editing.
pub(crate) fn varset_baseline(
    runner: &Path,
    bytes: &[u8],
    terminal: &str,
) -> Result<(Vec<u8>, Value)> {
    let (saved, report) = host::run(runner, bytes, terminal, &["--varset"])?;
    ensure!(
        report["archive_before"]["variable_object"].is_string(),
        "missing VarSet guard"
    );
    verify(&report, bytes, &saved, terminal, None)?;
    Ok((saved, report))
}

// The host is trusted to run the native kernel. Its report still has to
// identify this input, this edit, the selected solid and this exact output.
fn number(v: &Value) -> Result<f64> {
    v.as_f64()
        .filter(|n| n.is_finite())
        .context("missing finite host measurement")
}

fn count(v: &Value) -> Result<u64> {
    v.as_u64()
        .filter(|n| *n > 0)
        .context("missing positive count in host report")
}

fn literal(v: &Value, mm: bool) -> Result<f64> {
    let raw = v.as_str().context("missing driver readback")?;
    let text = raw.strip_prefix('=').unwrap_or(raw).trim();
    ensure!(text.ends_with("mm") == mm, "host changed the driver unit");
    let value = text
        .strip_suffix("mm")
        .unwrap_or(text)
        .trim()
        .parse::<f64>()?;
    ensure!(value.is_finite(), "invalid host driver");
    Ok(value)
}

fn volume(shape: &Value) -> Result<f64> {
    let volume = number(&shape["volume_mm3"])?;
    ensure!(
        shape["valid"] == true
            && shape["null"] == false
            && shape["solids"] == 1
            && volume > 0.
            && number(&shape["area_mm2"])? > 0.,
        "expected one valid solid"
    );
    count(&shape["edges"])?;
    count(&shape["faces"])?;
    Ok(volume)
}

fn same_metrics(a: &Value, b: &Value) -> Result<()> {
    volume(a)?;
    volume(b)?;
    for k in ["volume_mm3", "area_mm2"] {
        let x = number(&a[k])?;
        ensure!(
            (x - number(&b[k])?).abs() <= 1e-6 * x.max(1.),
            "inconsistent host {k}"
        );
    }
    for i in 0..6 {
        ensure!(
            (number(&a["bounds_mm"][i])? - number(&b["bounds_mm"][i])?).abs() <= 1e-5,
            "inconsistent host bounds"
        );
    }
    Ok(())
}

fn comparison(proof: &Value, source: &Value, result: &Value, cache: bool) -> Result<()> {
    let (a, b) = if cache {
        ("shape", "candidate_shape")
    } else {
        ("source", "result")
    };
    same_metrics(source, &proof[a])?;
    same_metrics(result, &proof[b])?;
    same_metrics(source, result)?;
    let delta = &proof["boolean"];
    let added = number(&delta["added_mm3"])?;
    let removed = number(&delta["removed_mm3"])?;
    let tolerance = number(&delta["tolerance_mm3"])?;
    ensure!(
        added >= 0.
            && removed >= 0.
            && added + removed <= tolerance
            && tolerance <= 1e-7 * volume(&proof[a])?.max(1.),
        "unverified Boolean comparison"
    );
    Ok(())
}

pub(super) fn same_state(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) if x.is_f64() && y.is_f64() => x
            .as_f64()
            .zip(y.as_f64())
            .is_some_and(|(m, n)| (m - n).abs() <= 1e-9),
        (Value::Array(x), Value::Array(y)) => {
            x.len() == y.len() && x.iter().zip(y).all(|(u, v)| same_state(u, v))
        }
        (Value::Object(x), Value::Object(y)) => {
            x.len() == y.len()
                && x.iter()
                    .all(|(k, v)| y.get(k).is_some_and(|o| same_state(v, o)))
        }
        _ => a == b,
    }
}

fn snapshot(view: &Value, initial: &Value) -> Result<()> {
    ensure!(
        view["uids"]["main"].as_str().is_some_and(|s| !s.is_empty())
            && view["transactions"]["main"]["pending"] == false
            && view["dependencies"]
                .as_array()
                .is_some_and(|s| !s.is_empty())
            && view["objects"].is_object()
            && view["additional_reverse"].is_array()
            && view["cells"].is_object()
            && view["pad_lengths_mm"].is_object(),
        "incomplete native graph"
    );
    for k in ["uids", "dependencies", "objects", "additional_reverse"] {
        ensure!(initial[k] == view[k], "native graph changed at {k}");
    }
    for k in ["unresolved", "missing_reverse"] {
        ensure!(
            view[k].as_array().is_some_and(Vec::is_empty),
            "incomplete native links at {k}"
        );
    }
    let sketches = view["sketches"].as_object().context("no sketch audit")?;
    let graph = view["objects"].as_object().context("no native graph")?;
    for (id, object) in graph {
        ensure!(
            id.starts_with("main/")
                && object["links"].is_object()
                && object["expressions"].is_array()
                && object["aliases"].is_object()
                && (object["type"] == "Sketcher::SketchObject") == sketches.contains_key(id),
            "incomplete audit of {id}"
        );
    }
    let previous = initial["sketches"]
        .as_object()
        .context("missing initial sketches")?;
    ensure!(
        !sketches.is_empty() && sketches.len() == previous.len(),
        "sketch set changed"
    );
    for (name, s) in sketches {
        let old = previous.get(name).context("unknown sketch")?;
        ensure!(
            s["solve_code"] == 0
                && s["degrees_of_freedom"].is_u64()
                && s["fully_constrained"] == (s["degrees_of_freedom"] == 0)
                && s["external"].is_array()
                && graph.contains_key(name),
            "unsolved native sketch {name}"
        );
        for k in ["degrees_of_freedom", "fully_constrained", "external"] {
            ensure!(s[k] == old[k], "changed {k} on {name}");
        }
        for k in [
            "ConflictingConstraints",
            "MalformedConstraints",
            "RedundantConstraints",
            "PartiallyRedundantConstraints",
        ] {
            ensure!(s[k].as_array().is_some_and(Vec::is_empty), "{k} on {name}");
        }
        for (key, fields) in [
            ("geometry", &["type", "construction"][..]),
            (
                "constraints",
                &[
                    "kind",
                    "name",
                    "active",
                    "driving",
                    "First",
                    "FirstPos",
                    "Second",
                    "SecondPos",
                    "Third",
                    "ThirdPos",
                ],
            ),
        ] {
            let items = s[key].as_array().context("missing sketch members")?;
            let reference = old[key]
                .as_array()
                .context("missing initial sketch members")?;
            ensure!(
                items.len() == reference.len()
                    && items
                        .iter()
                        .zip(reference)
                        .all(|(a, b)| fields.iter().all(|&k| !a[k].is_null() && a[k] == b[k])),
                "changed native {key} on {name}"
            );
        }
    }
    Ok(())
}

fn restored(expected: &Value, actual: &Value) -> Result<()> {
    for k in [
        "pad_lengths_mm",
        "cells",
        "sketches",
        "variables",
        "thickness_mm",
    ] {
        ensure!(
            same_state(&expected[k], &actual[k]),
            "native {k} did not replay"
        );
    }
    Ok(())
}

fn valid_document<'a>(report: &'a Value, step: &str, terminal: &str) -> Result<&'a Value> {
    let doc = &report[step];
    let graph = report["audit"]["initial"]["objects"]
        .as_object()
        .context("missing graph")?;
    let rows = doc["objects"]
        .as_object()
        .context("missing host object state")?;
    ensure!(
        doc["must_execute"] == false && rows.len() == graph.len(),
        "pending or incomplete {step}"
    );
    for (name, row) in rows {
        let kind = &row["kind"];
        let id = format!("main/{name}");
        ensure!(
            row["valid"] == true
                && kind.is_string()
                && graph.get(&id).is_some_and(|entry| kind == &entry["type"]),
            "unexpected or invalid {name} at {step}"
        );
        if name == terminal
            || matches!(
                kind.as_str(),
                Some(
                    "PartDesign::Pad"
                        | "PartDesign::Pocket"
                        | "PartDesign::Thickness"
                        | "PartDesign::Body"
                        | "PartDesign::Chamfer"
                        | "PartDesign::Fillet"
                        | "PartDesign::Groove"
                        | "PartDesign::Mirrored"
                )
            )
        {
            let shape = &row["shape"];
            volume(shape)?;
            let baseline = &report["after_recompute"]["objects"][name]["shape"];
            ensure!(
                shape["faces"] == baseline["faces"] && shape["edges"] == baseline["edges"],
                "topology changed on {name} at {step}"
            );
        }
    }
    let root = &doc["objects"][terminal]["shape"];
    volume(root)?;
    Ok(root)
}

fn driver_readback(report: &Value, edit: Change<'_>) -> Result<()> {
    let audit = &report["audit"];
    let before = &audit["initial"];
    let after = &audit["edited"];
    let requested = edit.value();
    let (old, mm) = match edit {
        Change::Length { object, .. } => {
            let event = &report["pad_length"];
            let name = format!("main/{object}");
            let old = number(&before["pad_lengths_mm"][&name])?;
            ensure!(
                event["object"] == object
                    && event["kind"] == before["objects"][&name]["type"]
                    && event["type_index"] == 0
                    && event["exported_object"] == report["exported_object"]
                    && event["old_mm"] == old
                    && event["requested_mm"] == requested
                    && event["after_mm"] == requested
                    && event["reopened_mm"] == requested
                    && number(&after["pad_lengths_mm"][&name])? == requested,
                "host returned the wrong feature length"
            );
            count(&event["recomputed"])?;
            let mut expected = before["pad_lengths_mm"].clone();
            expected[&name] = requested.into();
            ensure!(
                same_state(&expected, &after["pad_lengths_mm"])
                    && before["cells"] == after["cells"]
                    && same_state(&before["sketches"], &after["sketches"]),
                "unrelated native dimension changed"
            );
            let source = &report["after_recompute"]["objects"][object];
            let final_obj = &report["after_edit"]["objects"][object];
            let material = volume(&final_obj["shape"])? - volume(&source["shape"])?;
            let sign = match source["kind"].as_str() {
                Some("PartDesign::Pad") => 1.,
                Some("PartDesign::Pocket") => -1.,
                _ => bail!("length has no prismatic owner"),
            };
            ensure!(
                material.abs() > 1e-9 && material.signum() == (requested - old).signum() * sign,
                "feature material change does not match its requested depth"
            );
            (old, true)
        }
        Change::Cell {
            owner,
            address,
            explicit_mm,
            ..
        } => {
            let event = &report["cell"];
            let name = format!("main/{owner}");
            let old = literal(&before["cells"][&name][address], explicit_mm)?;
            ensure!(
                event["object"] == owner
                    && event["address"] == address
                    && literal(&event["old"], explicit_mm)? == old
                    && literal(&event["requested"], explicit_mm)? == requested
                    && literal(&event["after"], explicit_mm)? == requested
                    && literal(&event["reopened"], explicit_mm)? == requested
                    && literal(&after["cells"][&name][address], explicit_mm)? == requested,
                "host returned the wrong cell"
            );
            count(&event["recomputed"])?;
            let mut expected = before["cells"].clone();
            expected[&name][address] = after["cells"][&name][address].clone();
            ensure!(expected == after["cells"], "unrelated cell content changed");
            (old, explicit_mm)
        }
        Change::Variable { owner, name, .. } => {
            let event = &report["variable"];
            let key = format!("main/{owner}");
            let original = &before["variables"][&key][name];
            let old = number(&original["value"])?;
            ensure!(
                report["archive_before"]["variable_object"] == owner
                    && event["object"] == owner
                    && event["property"] == name
                    && event["kind"] == "App::PropertyLength"
                    && original["kind"] == event["kind"]
                    && event["exported_object"] == report["exported_object"]
                    && event["old_mm"] == old
                    && event["requested_mm"] == requested
                    && event["after_mm"] == requested
                    && event["reopened_mm"] == requested,
                "host returned the wrong variable"
            );
            count(&event["recomputed"])?;
            let mut expected = before["variables"].clone();
            expected[&key][name]["value"] = requested.into();
            ensure!(
                same_state(&expected, &after["variables"]) && before["cells"] == after["cells"],
                "unrelated variable changed"
            );
            (old, true)
        }
    };
    ensure!(
        (requested - old).abs() > 1e-9
            && literal(&audit["undo_value"], mm)? == old
            && literal(&audit["redo_value"], mm)? == requested
            && literal(&audit["reopened_value"], mm)? == requested,
        "driver did not survive undo, redo and reopen"
    );
    Ok(())
}

fn verify_cache(report: &Value, bytes: &[u8], terminal: &str, original: &Value) -> Result<()> {
    let cache = &report["cache_check"];
    let member = cache["member"].as_str().context("missing cache identity")?;
    ensure!(
        cache["object"] == terminal && member.ends_with(".brp") && !member.contains(['/', '\\']),
        "wrong host cache"
    );
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes))?;
    let entry = zip.by_name(member)?;
    let mut stored = Vec::new();
    entry.take(NATIVE_LIMIT + 1).read_to_end(&mut stored)?;
    ensure!(
        !stored.is_empty()
            && stored.len() as u64 <= NATIVE_LIMIT
            && cache["sha256"] == digest(&stored),
        "host cache digest mismatch"
    );
    for k in ["loaded_to_rebuilt", "stored_to_rebuilt"] {
        comparison(&cache[k], original, original, true)
            .with_context(|| format!("stale cache at {k}"))?;
    }
    Ok(())
}

fn verify(
    report: &Value,
    bytes: &[u8],
    saved: &[u8],
    terminal: &str,
    change: Option<Change<'_>>,
) -> Result<()> {
    verify_pass(report, bytes, saved, terminal, Pass::Standard(change))
}

enum Pass<'a> {
    Standard(Option<Change<'a>>),
    Shell(Option<shell::Change<'a>>),
    Drill(Option<drill::Change<'a>>),
}

fn verify_pass(
    report: &Value,
    bytes: &[u8],
    saved: &[u8],
    terminal: &str,
    pass: Pass<'_>,
) -> Result<()> {
    for stage in ["archive_before", "saved_archive"] {
        ensure!(
            report[stage].get("drill_profile").is_some() == matches!(&pass, Pass::Drill(_)),
            "unexpected drill verifier profile"
        );
        ensure!(
            report[stage].get("thickness_profile").is_some() == matches!(&pass, Pass::Shell(_)),
            "unexpected thickness verifier profile"
        );
    }
    let (change, wall, drilling) = match pass {
        Pass::Standard(change) => (change, None, None),
        Pass::Shell(edit) => {
            shell::inventory(report, edit)?;
            (None, edit, None)
        }
        Pass::Drill(edit) => {
            drill::inventory(report, edit)?;
            (None, None, edit)
        }
    };
    ensure!(
        report["ok"] == true
            && report.get("error").is_none()
            && report["forced_touch"] == true
            && report["sha256"] == digest(bytes)
            && report["saved_sha256"] == digest(saved)
            && report["exported_object"] == terminal
            && report["archive_before"]["invalid"] == 0
            && report["saved_archive"]["invalid"] == 0
            && report["saved_archive"]["touched"] == 0,
        "incomplete or mismatched native verification"
    );
    let audit = &report["audit"];
    let initial = &audit["initial"];
    for (field, expected) in [
        (
            "cell",
            drilling.is_some() || matches!(change, Some(Change::Cell { .. })),
        ),
        (
            "pad_length",
            matches!(change, Some(Change::Length { .. }))
                || wall.is_some_and(|e| e.field() == "pad_length"),
        ),
        ("variable", matches!(change, Some(Change::Variable { .. }))),
        (
            "constraint",
            wall.is_some_and(|e| e.field() == "constraint"),
        ),
        ("thickness", wall.is_some_and(|e| e.field() == "thickness")),
    ] {
        ensure!(
            report.get(field).is_some() == expected,
            "unexpected native {field} receipt"
        );
    }
    if let Some(owner) = report["archive_before"]["variable_object"].as_str() {
        let key = format!("main/{owner}");
        let dims = initial["variables"][&key]
            .as_object()
            .context("missing native VarSet")?;
        let n = dims.len() as u64;
        ensure!(
            n > 0
                && initial["variables"]
                    .as_object()
                    .is_some_and(|m| m.len() == 1)
                && initial["objects"][&key]["type"] == "App::VarSet"
                && report["saved_archive"]["variable_object"] == owner
                && report["archive_before"]["variables"] == n
                && report["saved_archive"]["variables"] == n,
            "native VarSet inventory mismatch"
        );
        for field in dims.values() {
            ensure!(
                matches!(
                    field["kind"].as_str(),
                    Some("App::PropertyAngle" | "App::PropertyLength")
                ),
                "unexpected native VarSet dimension"
            );
            number(&field["value"])?;
        }
    }
    let baseline = valid_document(report, "after_recompute", terminal)?;
    count(&report["recomputed"])?;
    verify_cache(report, bytes, terminal, baseline)?;
    snapshot(initial, initial)?;
    let (state, shape) = if change.is_some() || wall.is_some() || drilling.is_some() {
        let updated = valid_document(report, "after_edit", terminal)?;
        if let Some(edit) = wall {
            shell::response(report, edit, baseline, updated)?;
        } else if let Some(edit) = drilling {
            drill::response(report, edit, baseline, updated)?;
        } else {
            ensure!(
                (volume(updated)? - volume(baseline)?).abs() > 1e-9,
                "driver did not affect the final solid"
            );
        }
        for (stage, stack) in [("edited", "undo"), ("undo", "redo"), ("redo", "undo")] {
            snapshot(&audit[stage], initial)?;
            ensure!(
                audit[stage]["transactions"]["main"][stack][0] == "Redwood verification edit",
                "missing native {stage} transaction"
            );
        }
        for (key, expected, model) in [
            ("undo", initial, baseline),
            ("redo", &audit["edited"], updated),
        ] {
            count(&audit[format!("{key}_recomputed")])?;
            restored(expected, &audit[key])?;
            comparison(&audit[format!("{key}_comparison")], model, model, false)?;
        }
        if let Some(edit) = change {
            driver_readback(report, edit)?;
        }
        (&audit["edited"], updated)
    } else {
        ensure!(
            report.get("after_edit").is_none() && audit.get("edited").is_none(),
            "unexpected host edit"
        );
        (initial, baseline)
    };
    snapshot(&audit["reopened"], initial)?;
    count(&audit["reopened_recomputed"])?;
    restored(state, &audit["reopened"])?;
    let reopened = valid_document(report, "reopened", terminal)?;
    comparison(&audit["reopen_comparison"], shape, reopened, false)?;
    comparison(
        &audit["step_comparison"],
        shape,
        &report["step_readback"],
        false,
    )
}

/// Replays only a saved, reviewed RepRap motor-block edit. No CAD process runs.
#[test]
#[ignore = "set MCAD_HOST_EVIDENCE to the motor-depth evidence directory"]
fn reject_changed_motor_depth_receipts() -> Result<()> {
    let root = std::path::PathBuf::from(
        std::env::var_os("MCAD_HOST_EVIDENCE").context("missing evidence")?,
    );
    let input = std::fs::read(root.join("input.FCStd"))?;
    let saved = std::fs::read(root.join("native.FCStd"))?;
    let report: Value = serde_json::from_slice(&std::fs::read(root.join("report.json"))?)?;
    let edit = Change::Length {
        object: "Pocket",
        value_mm: 18.5,
    };
    let check = |r: &Value| verify(r, &input, &saved, "Pocket002", Some(edit));
    check(&report)?;
    for (key, replacement) in [
        ("/saved_sha256", "stale".into()),
        ("/cache_check/sha256", "stale".into()),
        (
            "/cache_check/stored_to_rebuilt/boolean/added_mm3",
            2.0.into(),
        ),
        ("/pad_length/type_index", 1.into()),
        ("/pad_length/after_mm", 18.4.into()),
        ("/after_edit/objects/Pocket002/shape/faces", 0.into()),
        (
            "/audit/edited/sketches/main~1Sketch/solve_code",
            (-1).into(),
        ),
        ("/audit/undo_value", "18 mm".into()),
        ("/audit/redo/transactions/main/undo", Value::Null),
        ("/audit/initial/dependencies/0/1", "main/Invalid".into()),
        (
            "/audit/reopened/sketches/main~1Sketch/constraints/0/FirstPos",
            13.into(),
        ),
        ("/audit/step_comparison/boolean", Value::Null),
    ] {
        let mut bad = report.clone();
        *bad.pointer_mut(key)
            .with_context(|| format!("missing {key}"))? = replacement;
        ensure!(check(&bad).is_err(), "accepted changed {key}");
    }
    Ok(())
}
