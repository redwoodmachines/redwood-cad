//! A geometry-only lane for native solids. CADIR v11 carries BREP and placed
//! products. STEP is synthesized from the serialized payload with no native
//! source or replay sidecar. This never promotes a measured solid to a feature.
mod assembly;
mod compare;
mod visibility;

use crate::{FILE_LIMIT, digest, model::Diagnostic};
use anyhow::{Context, Result, anyhow, bail, ensure};
use cadmpeg_codec_step::StepCodec;
use cadmpeg_core::decode::{DecodeDemand, DecodeDepth, DecodePolicy, NativeDemand};
use cadmpeg_ir::{
    CadIr, Codec, DecodeOptions, ReadOptions,
    codec::write::{EncodeInput, Encoder},
    products::Storage,
    report::{Severity, export::WritePath, loss::LossNote},
    topology::BodyKind,
    validate_neutral,
};
pub use compare::{BodyCheck, Tolerances};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, io::Cursor, path::Path};

type Losses = BTreeMap<String, Diagnostic>;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Inventory {
    pub bodies: usize,
    pub hidden_bodies: usize,
    pub faces: usize,
    pub edges: usize,
    pub vertices: usize,
    pub products: usize,
    pub occurrences: usize,
}
impl Inventory {
    fn of(ir: &CadIr) -> Self {
        Self {
            bodies: ir.geometry.bodies.len(),
            hidden_bodies: ir
                .geometry
                .bodies
                .iter()
                .filter(|b| b.visible == Some(false))
                .count(),
            faces: ir.geometry.faces.len(),
            edges: ir.geometry.edges.len(),
            vertices: ir.geometry.vertices.len(),
            products: ir.model.product_definitions.len(),
            occurrences: ir.model.occurrences.len(),
        }
    }
}

/// Provenance of the authored file and the separate geometry attachment.
/// Inventory counts are before and after presentation-state filtering.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    pub format: String,
    pub sha256: String,
    pub payload_sha256: String,
    pub cadir_version: String,
    pub decoded: Inventory,
    pub inventory: Inventory,
    pub losses: Losses,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Check {
    pub payload_sha256: String,
    pub step_sha256: String,
    pub schema: String,
    pub payload_inventory: Inventory,
    pub step_inventory: Inventory,
    pub fully_measured: bool,
    pub tolerances: Tolerances,
    pub bodies: Vec<BodyCheck>,
    pub losses: Losses,
}

fn check_size(bytes: &[u8]) -> Result<()> {
    ensure!(
        !bytes.is_empty() && bytes.len() as u64 <= FILE_LIMIT,
        "expected a nonempty file up to 512 MiB"
    );
    Ok(())
}

fn note(losses: &mut Losses, key: String, message: &str, count: u64) {
    let sample = message.chars().take(300).collect::<String>();
    let entry = losses.entry(key).or_insert_with(|| Diagnostic {
        count: 0,
        example: sample.clone(),
    });
    entry.count = entry.count.saturating_add(count);
    if sample < entry.example {
        entry.example = sample;
    }
}

fn record(losses: &mut Losses, phase: &str, notes: &[LossNote]) -> Result<()> {
    for item in notes {
        ensure!(
            item.severity < Severity::Error,
            "{phase} reported {} ({}) {}",
            item.code,
            item.severity,
            item.message
        );
        let count = item.count.unwrap_or(1);
        note(
            losses,
            format!("{phase}.{}.{}", item.severity, item.code),
            &item.message,
            count,
        );
    }
    Ok(())
}

fn validate(ir: &CadIr, phase: &str, losses: &mut Losses) -> Result<()> {
    ensure!(
        !ir.geometry.bodies.is_empty() && !ir.geometry.faces.is_empty(),
        "{phase} has no boundary representation"
    );
    ensure!(
        !ir.model
            .product_definitions
            .iter()
            .any(|d| matches!(&d.storage, Storage::External(_))),
        "{phase} references external products, resolve dependencies first"
    );
    let report = validate_neutral(ir)?;
    for finding in report.findings {
        ensure!(
            finding.severity < Severity::Error,
            "{phase} failed neutral validation: {}",
            finding.message
        );
        note(
            losses,
            format!("{phase}.validation.{}.{:?}", finding.severity, finding.rule),
            &finding.message,
            1,
        );
    }
    Ok(())
}

fn require_solids(ir: &CadIr) -> Result<()> {
    ensure!(
        ir.geometry.regions.iter().all(|r| r.unstated.is_none())
            && ir.geometry.shells.iter().all(|s| s.unstated.is_none())
            && ir.geometry.faces.iter().all(|f| !f.loops.is_partial())
            && ir
                .model
                .product_definitions
                .iter()
                .all(|p| p.unstated.is_none() && p.active != Some(false)),
        "incomplete or inactive model topology"
    );
    ensure!(
        ir.geometry
            .bodies
            .iter()
            .all(|b| matches!(b.kind, BodyKind::Solid)
                && b.visible != Some(false)
                && b.unstated.is_none()),
        "geometry-only exchange requires explicit visible solids"
    );
    ensure!(
        !ir.model.occurrences.iter().any(|o| o.visible == Some(false)
            || o.suppressed == Some(true)
            || o.overrides
                .iter()
                .any(|e| e.visible == Some(false) || e.suppressed == Some(true))),
        "hidden or suppressed placements require explicit selection"
    );
    Ok(())
}
fn codec(ext: &str) -> Result<Box<dyn Codec>> {
    Ok(match ext {
        "step" | "stp" => Box::new(StepCodec::default()),
        "f3d" => Box::new(cadmpeg_codec_f3d::F3dCodec),
        "sldprt" | "sldasm" => Box::new(cadmpeg_codec_sldprt::SldprtCodec),
        "sc" | "solidcraft" => Box::new(cadmpeg_codec_solidcraft::SolidcraftCodec),
        "fcstd" => Box::new(cadmpeg_codec_freecad::FcstdCodec),
        _ => bail!("unsupported geometry source {ext}"),
    })
}

fn decode(ext: &str, bytes: &[u8], phase: &str, losses: &mut Losses) -> Result<CadIr> {
    check_size(bytes)?;
    let opts = DecodeOptions {
        demand: DecodeDemand::at(DecodeDepth::Geometry).with_native(NativeDemand::None),
        policy: DecodePolicy::service(),
        ..Default::default()
    };
    let result = codec(ext)?
        .decode(&mut Cursor::new(bytes), &opts)
        .map_err(|e| anyhow!("{phase}: {e}"))?;
    let (ir, report, _) = result.into_parts();
    ensure!(
        report.geometry_transferred(),
        "{phase} did not transfer geometry"
    );
    record(losses, phase, &report.losses)?;
    Ok(ir)
}

/// Read the exact model at geometry depth. No triangulation, geometric fitting,
/// design-history reconstruction or source application is used.
pub fn encode(source_path: &Path, bytes: &[u8]) -> Result<(Vec<u8>, Source)> {
    let ext = source_path
        .extension()
        .and_then(|v| v.to_str())
        .context("missing CAD extension")?
        .to_ascii_lowercase();
    let mut losses = Losses::new();
    let mut ir = decode(&ext, bytes, "source", &mut losses)?;
    let decoded = Inventory::of(&ir);
    if ext == "fcstd" {
        let (projected, normalized) = visibility::project(ir)?;
        ir = projected;
        if normalized > 0 {
            note(
                &mut losses,
                "source.info.analytic-edge-interval".into(),
                "Moved the full interval of a forward analytic subset onto its edge without changing its surface pcurves.",
                normalized as u64,
            );
        }
        note(
            &mut losses,
            "source.info.display-selection".into(),
            "Materialized visible FreeCAD solids. Hidden states, non-solids, presentation bindings and native references stay in the original.",
            1,
        );
    }
    validate(&ir, "payload", &mut losses)?;
    require_solids(&ir)?;
    let payload = ir.to_canonical_json()?.into_bytes();
    check_size(&payload)?;
    let source = Source {
        format: ext,
        sha256: digest(bytes),
        payload_sha256: digest(&payload),
        cadir_version: ir.ir_version().into(),
        decoded,
        inventory: Inventory::of(&ir),
        losses,
    };
    Ok((payload, source))
}

fn neutral(bytes: &[u8], losses: &mut Losses) -> Result<CadIr> {
    check_size(bytes)?;
    let opts = ReadOptions {
        limits: DecodePolicy::service().limits,
        ..Default::default()
    };
    let (ir, report, _) = CadIr::read(bytes, &opts)?.without_sidecar();
    ensure!(report.is_empty(), "canonical payload would require repairs");
    ensure!(
        ir.to_canonical_json()?.as_bytes() == bytes,
        "noncanonical payload"
    );
    validate(&ir, "payload", losses)?;
    require_solids(&ir)?;
    Ok(ir)
}

/// Synthesize a new STEP and read it back. The opt-in permits absent measures,
/// never conflicting observations, omitted bodies or a rejected neutral model.
pub fn step(payload: &[u8], allow_unmeasured: bool) -> Result<(Vec<u8>, Check)> {
    let mut losses = Losses::new();
    let ir = neutral(payload, &mut losses)?;
    let input = EncodeInput::new(&ir, None).with_limits(DecodePolicy::service().limits);
    let plan = StepCodec::default().plan(input)?;
    ensure!(
        matches!(plan.report().write_path(), WritePath::Synthesized { .. }),
        "unexpected source replay"
    );
    record(&mut losses, "writer", &plan.report().losses)?;
    let mut step = Vec::new();
    plan.write_to(&mut step)?;
    let schema = std::str::from_utf8(&step[..step.len().min(8192)])
        .ok()
        .and_then(|header| header.split_once("FILE_SCHEMA("))
        .and_then(|(_, tail)| tail.split_once(';'))
        .map(|(text, _)| {
            text.trim_end_matches(')')
                .trim_start_matches('(')
                .trim_matches('\'')
                .to_owned()
        })
        .context("missing STEP schema")?;
    let readback = decode("step", &step, "readback", &mut losses)?;
    validate(&readback, "readback", &mut losses)?;
    require_solids(&readback)?;
    let tolerances = Tolerances::default();
    let bodies = compare::check(&ir, &readback, &tolerances, allow_unmeasured)?;
    let check = Check {
        payload_sha256: digest(payload),
        step_sha256: digest(&step),
        schema,
        payload_inventory: Inventory::of(&ir),
        step_inventory: Inventory::of(&readback),
        fully_measured: bodies.iter().all(|b| b.fully_measured),
        tolerances,
        bodies,
        losses,
    };
    Ok((step, check))
}
