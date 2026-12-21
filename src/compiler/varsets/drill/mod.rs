//! A strictly scoped, spreadsheet-driven terminal drill array. The authored
//! archive is immutable. A separate mechanical working copy is eligible for
//! isolated, explicitly requested native verification.
mod graph;
mod guard;
mod motor_holes;
mod projection;
#[cfg(test)]
mod tests;
mod transition;
use super::{
    Quantity,
    surface::{self, PlacedMesh},
};
use crate::{compiler::ir::identifier, digest};
use anyhow::{Context, Result, ensure};
pub use graph::Graph;
pub use guard::Scope;
pub use motor_holes::{Driver, Pair, Pattern};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap as Map;
pub use transition::{Report, Transfer, update};

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Binding {
    pub owner: String,
    pub address: String,
    pub alias: String,
    pub receiver: String,
    pub property: String,
    pub target: String,
    pub unit: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Program {
    pub schema: String,
    pub id: String,
    pub source_sha256: String,
    pub working_sha256: String,
    pub terminal: String,
    pub scope: Scope,
    pub graph: Graph,
    pub protected_metadata: Map<String, String>,
    pub pattern: Pattern,
    pub bindings: Map<String, Binding>,
    pub drivers: Map<String, Quantity>,
    pub stock: Vec<PlacedMesh>,
    pub limitations: Vec<String>,
}

fn key(d: &Driver) -> Result<String> {
    let name = format!("{}_{}", d.sheet, d.cell);
    ensure!(
        identifier(&name) && identifier(&d.sheet) && identifier(&d.cell) && identifier(&d.alias),
        "unsafe spreadsheet identifier"
    );
    Ok(name)
}
fn bind(pattern: &Pattern) -> Result<Map<String, Binding>> {
    let mut all = Map::new();
    let mut add = |driver: &Driver, receiver: &str, property: String, unit: &str| -> Result<()> {
        let b = Binding {
            owner: driver.sheet.clone(),
            address: driver.cell.clone(),
            alias: driver.alias.clone(),
            receiver: receiver.into(),
            target: format!("{receiver}.{property}"),
            property,
            unit: unit.into(),
        };
        ensure!(
            all.insert(key(driver)?, b).is_none(),
            "colliding spreadsheet controls"
        );
        Ok(())
    };
    add(&pattern.depth, &pattern.feature, "Depth".into(), "mm")?;
    add(
        &pattern.angle,
        &pattern.sketch,
        format!("Constraints[{}]", pattern.angle_constraint),
        "deg",
    )?;
    if let Some(r) = &pattern.radial {
        let pair = pattern
            .pairs
            .iter()
            .find(|p| p.ordinals == pattern.radial_pair && p.source.as_ref() == Some(r))
            .context("unbound radial control")?;
        add(
            r,
            &pattern.sketch,
            format!("Constraints[{}]", pair.dimension),
            "mm",
        )?;
    }
    Ok(all)
}
fn graph_and_pattern(bytes: &[u8]) -> Result<(Graph, Pattern)> {
    let pattern = motor_holes::recover(bytes)?;
    let bindings = bind(&pattern)?;
    let graph = graph::read(bytes, &pattern, &bindings)?;
    Ok((graph, pattern))
}

fn assemble(id: &str, scope: Scope, working: &[u8]) -> Result<Program> {
    // Automatic datums can be synthesized on native migration. Only compare
    // through the audited view, keeping the original bytes for host and hash.
    let comparable = guard::semantic_view(working, &scope)?;
    let (graph, pattern) = graph_and_pattern(&comparable)?;
    let bindings = bind(&pattern)?;
    let mut drivers = Map::new();
    for (name, b) in &bindings {
        let value = graph
            .cells
            .get(&format!("{}.{}", b.owner, b.address))
            .context("missing literal input")?;
        ensure!(
            value.unit == b.unit && value.value > 0.,
            "invalid drill input"
        );
        drivers.insert(name.clone(), value.clone());
    }
    let terminal = pattern.body.clone();
    let stock = surface::project_stock(working, &terminal, &pattern.stock)?;
    ensure!(
        stock.iter().filter(|m| m.object == terminal).count() == 1,
        "ambiguous drill body placement"
    );
    let mut limitations = scope.limitations.clone();
    limitations.extend([
        "Working geometry is a mechanical derivative. The original file, its drawing paths, dimensions and included media stay unchanged. Do not rely on them after an edit.".into(),
        "The recipient shows body tips. Intermediate feature visibility, GUI state and drawing sheets are not reproduced.".into(),
        "Only the bound dimensions of one terminal drill feature can change. Stock is triangulated. Frozen occurrences remain visible in preview only. Rendering exports the drilled body alone.".into(),
        "The verified local cutter uses the active Hole diameter and drill point. The source circle diameters only locate hole centers.".into(),
    ]);
    Ok(Program {
        schema: "mcad.drill-array/1".into(),
        id: id.into(),
        source_sha256: scope.source_sha256.clone(),
        working_sha256: digest(working),
        terminal,
        scope,
        graph,
        protected_metadata: guard::retained_metadata(&comparable)?,
        pattern,
        bindings,
        drivers,
        stock,
        limitations,
    })
}

fn initial(id: &str, source: &[u8], working: Option<&[u8]>) -> Result<(Program, Vec<u8>)> {
    ensure!(
        !id.trim().is_empty() && id.len() <= 256 && !id.chars().any(char::is_control),
        "invalid design identifier"
    );
    let guard::WorkingCopy { bytes, scope } = guard::isolate(source)?;
    let baseline = assemble(id, scope, &bytes)?;
    if let Some(incoming) = working {
        let saved = assemble(id, baseline.scope.clone(), incoming)?;
        transition::validate_overlay(&baseline, &saved)?;
        return Ok((saved, incoming.to_vec()));
    }
    Ok((baseline, bytes))
}

pub fn lift(id: &str, source: &[u8], working: Option<&[u8]>) -> Result<Program> {
    initial(id, source, working).map(|(program, _)| program)
}
