//! Expose only literal depths on witnessed extrusion histories. Original
//! sections, saved rollback and final faces are never rewritten as if a
//! source rebuild had occurred.
use super::{
    Program, Read, Via,
    profile::{layers, linear},
};
use crate::{construction::CIRCLE_CHORDS, scad_source::BoundCsg};
use anyhow::{Context, Result, ensure};
use cadmpeg_ir::CadIr;
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Extrusion {
    Prism(Box<linear::Linear>),
    Opposed(Box<layers::Stack>),
}

#[derive(Debug, Serialize)]
pub struct ExtrusionView {
    pub schema: &'static str,
    pub source_sha256: String,
    /// Original controls and witnesses describe the saved source only.
    pub original: Extrusion,
    pub bindings: BTreeMap<String, String>,
    pub drivers: BTreeMap<String, f64>,
    pub model: BoundCsg,
    pub scope: String,
    pub limitations: Vec<String>,
}

// A depth used by a second feature or a relation cannot be offered as
// independent while freezing all remaining controls.
fn independent(reads: &[Read], id: &str, owner: &str) -> Result<()> {
    let mut incoming = reads.iter().filter(|r| r.reads == id);
    ensure!(
        incoming
            .next()
            .is_some_and(|r| r.reader == owner && r.via == Via::Feature)
            && incoming.next().is_none()
            && !reads.iter().any(|r| r.reader == id),
        "missing, derived or shared depth at {id}"
    );
    Ok(())
}

pub(super) fn lift(ir: &CadIr, reads: &[Read]) -> Result<Extrusion> {
    match ir.design.features.len() {
        6 => {
            let p = linear::lift(ir)?;
            independent(reads, &p.length_id, &p.extrude)?;
            Ok(Extrusion::Prism(Box::new(p)))
        }
        8 => {
            let p = layers::candidate(ir)?;
            for layer in [&p.base, &p.bosses] {
                independent(reads, &layer.depth_id, &layer.feature_id)?;
            }
            Ok(Extrusion::Opposed(Box::new(p)))
        }
        _ => anyhow::bail!("unsupported extrusion sequence"),
    }
}

pub fn project_extrusion(
    program: &Program,
    edits: &BTreeMap<String, f64>,
) -> Result<ExtrusionView> {
    let original = program
        .extrusion
        .as_ref()
        .context("no witnessed extrusion")?;
    let hash = &program.source_sha256;
    let mut limitations = vec![
        "Sketch geometry, dimensions, constraints and placements stay fixed. No SOLIDWORKS solver replay or native write-back. The original SLDPRT and face witnesses describe the saved revision.".into()
    ];
    let (model, bindings, scope) = match original {
        Extrusion::Prism(p) => {
            let key = linear::INPUT;
            ensure!(
                edits.keys().all(|x| x == key),
                "unknown or frozen extrusion input"
            );
            let length = edits.get(key).copied().unwrap_or(p.length_mm);
            if let Some(bore) = &p.bore {
                let theta = std::f64::consts::PI / CIRCLE_CHORDS as f64;
                let deficit = bore.radius_mm * theta * theta / 2.;
                limitations.push(format!("FreeCAD uses a circular bore. OpenSCAD uses {CIRCLE_CHORDS} inscribed facets. Its maximum radial shortfall is {deficit} mm."));
                if bore.indexed_side.is_some() {
                    limitations.push("The sole circular opening agrees geometrically. Its generator is an unresolved index.".into());
                }
            }
            (
                p.project(hash, length)?,
                BTreeMap::from([(key.to_owned(), p.length_id.clone())]),
                "One blind extrusion length. The outer polygon and any through hole stay fixed."
                    .to_owned(),
            )
        }
        Extrusion::Opposed(p) => {
            limitations.push("The join selection is unread. Both saved boundaries agree with a single connected body. The receiving model holds the common sketch plane fixed.".into());
            if p.bosses.support_pick_unread {
                limitations.push("The second sketch uses its resolved plane. Its native support reference is unread.".into());
            }
            let bindings = BTreeMap::from([
                (layers::BASE.into(), p.base.depth_id.clone()),
                (layers::BOSS.into(), p.bosses.depth_id.clone()),
            ]);
            (
                p.project(hash, edits)?,
                bindings,
                "Two opposed depths on one joined body. All joined contours share the second depth.".to_owned(),
            )
        }
    };
    ensure!(
        model.inputs.keys().eq(bindings.keys()),
        "unmapped extrusion input"
    );
    Ok(ExtrusionView {
        schema: "mcad.solidworks-extrusion/1",
        source_sha256: hash.clone(),
        original: original.clone(),
        bindings,
        drivers: model.inputs.clone(),
        model,
        scope,
        limitations,
    })
}
