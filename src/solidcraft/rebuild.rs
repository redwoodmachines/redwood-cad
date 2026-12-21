//! Validation of a fresh, trusted SolidCraft CLI evaluation. The CLI does not
//! attest its input. The caller must own the invocation, require a successful
//! exit and pass the actual stdout. A digest marker catches stale or crossed
//! reports, but cannot authenticate externally supplied JSON.
use super::{Design, Package, digest, display, lift, program, solids, unfiltered_geometry};
use anyhow::{Context, Result, bail, ensure};
use serde::Serialize;
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Write},
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

#[derive(Debug, Serialize)]
pub struct RebuildReport {
    pub source_sha256: String,
    pub evaluated_sha256: String,
    pub report_sha256: String,
    pub instrumentation: &'static str,
    pub marker_parameter: String,
    pub parameters: usize,
    pub features: usize,
    pub sketches: usize,
    pub bodies: Vec<RebuiltBody>,
    pub warnings: Vec<RebuildWarning>,
}

#[derive(Debug, Serialize)]
pub struct RebuiltBody {
    pub name: String,
    /// Source visibility. The kernel reports all bodies, including hidden ones.
    pub hidden_in_source: bool,
    pub bounds_mm: [[f64; 3]; 2],
    pub volume_mm3: f64,
    pub projection_volume_error_mm3: f64,
    pub projection_volume_tolerance_mm3: f64,
    pub max_bounds_error_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct RebuildWarning {
    pub feature: u64,
    pub name: String,
    pub message: String,
}

struct Input {
    design: Design,
    bytes: Vec<u8>,
    marker_parameter: String,
    marker: String,
}

fn keys(v: &Value, allowed: &[&str]) -> Result<()> {
    for k in v.as_object().context("missing native record")?.keys() {
        ensure!(
            allowed.contains(&k.as_str()),
            "unsupported native rebuild field {k}"
        );
    }
    Ok(())
}

fn operation(kind: &str) -> Result<&'static str> {
    Ok(match kind {
        "box" => "BoxFeature",
        "cylinder" => "CylinderFeature",
        "fillet" => "FilletFeature",
        "shell" => "ShellFeature",
        "pattern" => "RectangularPatternFeature",
        "sketch" => "Sketch",
        "extrude" => "ExtrudeFeature",
        "chamfer" => "ChamferFeature",
        _ => bail!("unsupported native operation {kind}"),
    })
}

fn prepare(source: &[u8]) -> Result<Input> {
    // Accept only the checked, complete profiles. Never submit arbitrary ZIP
    // members, scripts, linked documents, partial projections or cached solids.
    let design = lift(source)?;
    ensure!(
        design.omitted_features.is_empty()
            && !design.projected_bodies.is_empty()
            && (program::eligible(&design)
                || solids::eligible(&design)
                || display::eligible(&design))
            && matches!(
                design.format.as_str(),
                "solidcraft/28" | "solidcraft/63" | "solidcraft/66" | "solidcraft/96"
            ),
        "native rebuild requires a complete, supported SolidCraft history"
    );
    for f in &design.features {
        operation(&f.kind)?;
        ensure!(!f.suppressed, "suppressed native operation");
    }
    let archive = ZipArchive::new(Cursor::new(source))?;
    for name in archive.file_names() {
        let name = name?;
        ensure!(
            matches!(
                name.as_ref(),
                "document.json"
                    | "container.json"
                    | "cache/model.json"
                    | "cache/bodies.bin"
                    | "cache/thumbnail.json"
                    | "cache/thumbnail.png"
            ),
            "unexpected native attachment"
        );
    }
    let doc = Package::read(source)?.document;
    let mut root: Value = serde_json::from_slice(&doc)?;
    ensure!(
        serde_json::to_vec(&root)? == doc,
        "ambiguous native input or noncanonical JSON"
    );
    keys(
        &root,
        &[
            "format",
            "name",
            "units",
            "params",
            "features",
            "next_id",
            "next_component_color_index",
            "first_box_picks",
            "appearances",
            "visibility",
        ],
    )?;
    if let Some(visibility) = root.get("visibility") {
        keys(
            visibility,
            &[
                "hidden_bodies",
                "hidden_occurrences",
                "hidden_origin",
                "hidden_sketches",
                "shown_sketches",
            ],
        )?;
        for key in [
            "hidden_origin",
            "hidden_occurrences",
            "hidden_sketches",
            "shown_sketches",
        ] {
            ensure!(
                visibility
                    .get(key)
                    .is_none_or(|v| v.as_array().is_some_and(Vec::is_empty)),
                "unsupported visibility settings for native rebuild"
            );
        }
    }
    if let Some(appearances) = root.get("appearances") {
        keys(appearances, &["bodies"])?;
        for style in appearances["bodies"]
            .as_object()
            .context("invalid body appearances")?
            .values()
        {
            keys(style, &["name", "opacity", "color"])?;
            let _: [u8; 3] = serde_json::from_value(style["color"].clone())?;
            ensure!(
                style["name"].is_string()
                    && style["opacity"]
                        .as_f64()
                        .is_some_and(|x| (0.0..=1.).contains(&x)),
                "invalid native appearance"
            );
        }
    }
    let params = root["params"]
        .as_array_mut()
        .context("missing parameters")?;
    for param in params.iter() {
        keys(param, &["name", "unit", "expr", "model", "comment"])?;
    }
    let first = params
        .first_mut()
        .context("no parameter available for the evaluation marker")?;
    let marker_parameter = first["name"].as_str().context("parameter name")?.to_owned();
    let marker = format!("MCAD.rebuild sha256 {}", design.source_sha256);
    first["comment"] = Value::String(marker.clone());
    let mut archive = ZipWriter::new(Cursor::new(Vec::new()));
    let opts = SimpleFileOptions::default()
        .compression_method(zip::CompressionMethod::Stored)
        .last_modified_time(zip::DateTime::default());
    archive.start_file("container.json", opts)?;
    archive.write_all(br#"{"format":"solidcraft-container/1"}"#)?;
    archive.start_file("document.json", opts)?;
    serde_json::to_writer(&mut archive, &root)?;
    Ok(Input {
        design,
        marker_parameter,
        marker,
        bytes: archive.finish()?.into_inner(),
    })
}

/// Produce a disposable two-member .sc ZIP with the exact authored history,
/// a source digest in the first parameter comment, and no cached geometry.
/// Leave the original bytes untouched. Only run this copy in the trusted host.
pub fn prepare_rebuild(source: &[u8]) -> Result<Vec<u8>> {
    Ok(prepare(source)?.bytes)
}

fn list<'a>(report: &'a Value, key: &str, count: usize) -> Result<&'a [Value]> {
    let rows = report[key]
        .as_array()
        .with_context(|| format!("missing {key}"))?;
    ensure!(rows.len() == count, "wrong reported {key} count");
    Ok(rows)
}

fn parameters(input: &Input, report: &Value) -> Result<()> {
    let params = &input.design.parameters;
    let mut seen = BTreeSet::new();
    for p in list(report, "params", params.len())? {
        let name = p["name"].as_str().context("parameter name")?;
        let expected = params.get(name).context("unexpected parameter")?;
        let comment = if name == input.marker_parameter {
            &input.marker
        } else {
            expected.comment.as_deref().unwrap_or_default()
        };
        ensure!(
            p["comment"] == comment,
            "missing or stale native source marker or comment at {name}"
        );
        let value = if expected.unit == "deg" {
            expected.value.to_radians()
        } else {
            expected.value
        };
        ensure!(
            seen.insert(name)
                && p["model"] == expected.model
                && p["unit"] == expected.unit
                && p["expression"] == expected.expr
                && p.get("error") == Some(&Value::Null)
                && p["value"]
                    .as_f64()
                    .is_some_and(|v| (v - value).abs() <= 1e-10 * value.abs().max(1.)),
            "native parameter mismatch at {name}"
        );
    }
    Ok(())
}

fn timeline(design: &Design, report: &Value) -> Result<(usize, Vec<RebuildWarning>)> {
    let mut warnings = vec![];
    let mut sketches = BTreeMap::new();
    for (f, row) in design
        .features
        .iter()
        .zip(list(report, "timeline", design.features.len())?)
    {
        ensure!(
            row["id"] == f.id
                && row["name"] == f.name
                && row["type"] == operation(&f.kind)?
                && row["suppressed"] == false
                && row["rolled_back"] == false
                && row.get("error") == Some(&Value::Null),
            "native feature changed, skipped or failed at F{} ({})",
            f.id,
            f.name
        );
        match row.get("warning") {
            Some(Value::Null) => (),
            Some(Value::String(message)) => warnings.push(RebuildWarning {
                feature: f.id,
                name: f.name.clone(),
                message: message.clone(),
            }),
            _ => bail!("unexpected native warning record"),
        }
        if f.kind == "sketch" {
            sketches.insert(f.id, &f.name);
        }
    }
    let n = sketches.len();
    for s in list(report, "sketches", n)? {
        let name = sketches
            .remove(&s["id"].as_u64().context("sketch ID")?)
            .context("unexpected native sketch")?;
        ensure!(
            s["name"] == name.as_str() && s["status"] == "solved" && s["wires_ok"] == true,
            "unresolved native sketch {name}"
        );
    }
    Ok((n, warnings))
}

fn bodies(design: &Design, report: &Value) -> Result<Vec<RebuiltBody>> {
    let projection = unfiltered_geometry(design)?;
    let mut expected = BTreeMap::new();
    for body in projection.bodies {
        ensure!(
            expected.insert(body.name.clone(), body).is_none(),
            "ambiguous projected body name"
        );
    }
    let estimated = design
        .projected_bodies
        .iter()
        .any(|b| b.volume_estimate.is_some());
    let mut out = vec![];
    let mut sum = 0.;
    ensure!(
        report["body_count"] == expected.len() && report["total"]["open_bodies_skipped"] == 0,
        "missing or open native body"
    );
    for body in list(report, "bodies", expected.len())? {
        let name = body["name"].as_str().context("missing native body name")?;
        let reference = expected
            .remove(name)
            .context("unexpected or duplicate native body")?;
        let volume = body["volume_mm3"]
            .as_f64()
            .context("missing native volume")?;
        ensure!(
            body["closed"] == true
                && volume > 0.
                && body["measured_by"] == "smlib"
                && body["kernel"]["shells"].as_u64().is_some_and(|n| n > 0)
                && body["notes"].as_array().is_some_and(Vec::is_empty),
            "native body is open, unmeasured or has diagnostics at {name}"
        );
        let bounds: [[f64; 3]; 2] = serde_json::from_value(Value::Array(vec![
            body["bbox"]["min"].clone(),
            body["bbox"]["max"].clone(),
        ]))?;
        let gap = bounds
            .iter()
            .flatten()
            .zip(reference.bounds_mm.iter().flatten())
            .map(|(a, b)| (a - b).abs())
            .fold(0., f64::max);
        let delta = (volume - reference.volume_mm3).abs();
        let tolerance = if estimated {
            1e-4 * volume
        } else {
            1e-6 + 1e-10 * volume
        };
        ensure!(
            gap <= 1e-6 && delta <= tolerance,
            "native shape disagrees with projection at {name}"
        );
        sum += volume;
        out.push(RebuiltBody {
            name: reference.name.clone(),
            hidden_in_source: design.hidden_bodies.contains(&reference.name),
            bounds_mm: bounds,
            volume_mm3: volume,
            projection_volume_error_mm3: delta,
            projection_volume_tolerance_mm3: tolerance,
            max_bounds_error_mm: gap,
        });
    }
    ensure!(
        report["total"]["volume_mm3"]
            .as_f64()
            .is_some_and(|v| (sum - v).abs() <= 1e-10 * sum),
        "inconsistent native volume total"
    );
    Ok(out)
}

/// Check a fresh successful `eval --profile --validation each_step` call on
/// exactly `prepare_rebuild(source)`. A raw JSON file is not proof of execution.
pub fn check_rebuild(
    source: &[u8],
    evaluated_sha256: &str,
    report: &[u8],
) -> Result<RebuildReport> {
    let input = prepare(source)?;
    ensure!(
        digest(&input.bytes) == evaluated_sha256,
        "wrong native evaluation input"
    );
    ensure!(
        report.len() <= 16 * 1024 * 1024,
        "oversized native evaluation"
    );
    let raw: Value = serde_json::from_slice(report)?;
    keys(
        &raw,
        &[
            "params",
            "timeline",
            "sketches",
            "body_count",
            "bodies",
            "total",
        ],
    )?;
    parameters(&input, &raw)?;
    let (sketch_count, warnings) = timeline(&input.design, &raw)?;
    let bodies = bodies(&input.design, &raw)?;
    Ok(RebuildReport {
        source_sha256: input.design.source_sha256,
        evaluated_sha256: evaluated_sha256.to_owned(),
        report_sha256: digest(report),
        instrumentation: "Disposable .sc with caches removed and first parameter comment replaced by the original source SHA-256. No dimensional or operation changes.",
        marker_parameter: input.marker_parameter,
        parameters: input.design.parameters.len(),
        features: input.design.features.len(),
        sketches: sketch_count,
        bodies,
        warnings,
    })
}
