//! Lower a supported constructive solid geometry tree to an editable
//! FreeCAD document. Native features, links and a dimension sheet are the source
//! of truth. FreeCAD must recompute these features before exporting any geometry.
mod cache;
mod document;
mod geometry;
mod readback;

use crate::{
    digest,
    scad_source::{BoundCsg, Csg},
};
use anyhow::{Result, ensure};
use geometry::Plan;
use serde::Serialize;
use std::collections::BTreeMap;

/// The only writable return channel is the B column on Spreadsheet.
/// Properties and placements driven from the same source share one alias.
#[derive(Debug, Clone, Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Driver {
    pub address: String,
    pub alias: String,
    pub value_mm: f64,
    pub consumers: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Report {
    pub source_sha256: String,
    pub csg_sha256: String,
    pub native_sha256: String,
    pub document_uid: String,
    pub root_object: String,
    pub feature_counts: BTreeMap<String, usize>,
    pub drivers: BTreeMap<String, Driver>,
    pub native_recompute_required: bool,
    pub limits: Vec<String>,
}

/// Generates an ordinary FreeCAD ZIP archive. Its feature declarations are
/// marked for recompute. No external script is embedded or evaluated.
pub fn emit(csg: &Csg) -> Result<(Vec<u8>, Report)> {
    publish(csg, Plan::lower(csg)?)
}
/// Emit linked values with their complete linear dependency terms.
pub fn emit_bound(bound: &BoundCsg) -> Result<(Vec<u8>, Report)> {
    publish(&bound.csg, Plan::lower_bound(bound)?)
}

/// Tie the native document identity to its complete publication revision.
pub fn emit_scoped(csg: &Csg, revision: &str) -> Result<(Vec<u8>, Report)> {
    publish(csg, Plan::lower(csg)?.scoped(revision)?)
}

/// Emit linked values scoped to the publishing project and revision.
pub fn emit_bound_scoped(bound: &BoundCsg, revision: &str) -> Result<(Vec<u8>, Report)> {
    publish(&bound.csg, Plan::lower_bound(bound)?.scoped(revision)?)
}

fn publish(csg: &Csg, plan: Plan<'_>) -> Result<(Vec<u8>, Report)> {
    let native = document::archive(&plan)?;
    ensure!(
        readback::edits(&plan, &native)?.is_empty(),
        "FreeCAD write/read mismatch"
    );
    let mut feature_counts = BTreeMap::new();
    for feature in &plan.features {
        *feature_counts.entry(feature.kind.to_owned()).or_default() += 1;
    }
    let report = Report {
        source_sha256: csg.source_sha256.clone(),
        csg_sha256: plan.csg_sha256,
        native_sha256: digest(&native),
        document_uid: plan.uid,
        root_object: plan.root,
        feature_counts,
        drivers: plan.drivers,
        native_recompute_required: true,
        limits: vec![
            "No cached solid. Recompute in FreeCAD, check the result and save before downstream use.".into(),
            "Only named sheet drivers return to the input program. Rotations, facet counts and unbound values stay fixed.".into(),
            "Boolean validity and resulting topology depend on the target kernel. No feature ancestry is inferred from a mesh.".into(),
        ],
    };
    Ok((native, report))
}

/// A checked proposal. The caller must apply to the original text through its
/// source adapter, recompile the resulting program and validate the new view.
pub fn edits(base: &Csg, edited: &[u8]) -> Result<BTreeMap<String, f64>> {
    readback::edits(&Plan::lower(base)?, edited)
}

pub fn edits_bound(base: &BoundCsg, edited: &[u8]) -> Result<BTreeMap<String, f64>> {
    readback::edits(&Plan::lower_bound(base)?, edited)
}

/// Reject native files from another publication even if the geometry matches.
pub fn edits_scoped(base: &Csg, revision: &str, edited: &[u8]) -> Result<BTreeMap<String, f64>> {
    readback::edits(&Plan::lower(base)?.scoped(revision)?, edited)
}

/// Check the publication identity before proposing linked input edits.
pub fn edits_bound_scoped(
    base: &BoundCsg,
    revision: &str,
    edited: &[u8],
) -> Result<BTreeMap<String, f64>> {
    readback::edits(&Plan::lower_bound(base)?.scoped(revision)?, edited)
}

/// Read all exposed values, including the sign of zeros, so the source
/// adapter can check its own literal-preservation contract.
pub(crate) fn bound_inputs(
    base: &BoundCsg,
    revision: &str,
    edited: &[u8],
) -> Result<BTreeMap<String, f64>> {
    readback::inputs(&Plan::lower_bound(base)?.scoped(revision)?, edited)
}

/// Compare the result of applying a sheet proposal in the source language with
/// the native construction after that same edit. This also checks effects on
/// apparently fixed quantities that the source adapter could not symbolize.
pub fn check_projection(
    base: &Csg,
    changes: &BTreeMap<String, f64>,
    recomputed: &Csg,
) -> Result<()> {
    readback::check_projection(&Plan::lower(base)?, changes, &Plan::lower(recomputed)?)
}

pub fn check_bound_projection(
    base: &BoundCsg,
    changes: &BTreeMap<String, f64>,
    recomputed: &BoundCsg,
) -> Result<()> {
    readback::check_projection(
        &Plan::lower_bound(base)?,
        changes,
        &Plan::lower_bound(recomputed)?,
    )
}
