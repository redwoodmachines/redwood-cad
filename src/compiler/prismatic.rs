//! An ordered PartDesign chain with literal depths or local sheet dimensions.
//! Lifting is inert. A native solve, undo/redo, reopen and independent STEP
//! round trip are required before returning any changed FreeCAD bytes.
mod adoption;
mod csg;
mod datum;
mod geometry;
mod graph;
mod screen;
mod sheet;
pub mod shell;
mod transition;

use super::{host_audit as runner, ir::identifier};
use crate::digest;
pub use adoption::{Acceptance, accept};
pub use geometry::Metrics;
pub type Measurements = BTreeMap<String, Metrics>;
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fmt::Write, path::Path};

type Item<'a> = roxmltree::Node<'a, 'a>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Link {
    pub object: String,
    pub subelement: String,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Constraint {
    pub kind: u32,
    pub name: String,
    pub active: bool,
    pub driving: bool,
    pub value: f64,
    pub elements: [[i32; 2]; 3],
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Placement {
    pub translation_mm: [f64; 3],
    pub orientation_xyzw: [f64; 4],
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Element {
    /// Scoped to this sketch. Constraint indices refer to vector offsets.
    pub native_id: Option<u64>,
    pub construction: bool,
    pub curve: super::profile::Curve,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProfileRef {
    pub name: String,
    pub object_id: Option<u32>,
    pub label: String,
    pub support: Option<Link>,
    pub external: Vec<Link>,
    pub placement: Placement,
    pub geometry: Vec<Element>,
    pub constraints: Vec<Constraint>,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    pub kind: String,
    pub label: String,
    pub object_id: Option<u32>,
    pub placement: Placement,
    pub profile: ProfileRef,
    pub base: Option<String>,
    /// None for a through-pocket, whose stored Length is inactive.
    pub depth_mm: Option<f64>,
    pub midplane: bool,
    pub reversed: bool,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Binding {
    Length {
        object: String,
    },
    Cell {
        owner: String,
        address: String,
        explicit_mm: bool,
        targets: Vec<String>,
    },
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Program {
    pub schema: String,
    pub id: String,
    pub source_sha256: String,
    pub document_id: Option<String>,
    pub uid: Option<String>,
    pub body: Option<String>,
    pub body_placement: Option<Placement>,
    pub terminal: String,
    pub features: BTreeMap<String, Feature>,
    pub drivers_mm: BTreeMap<String, f64>,
    pub bindings: BTreeMap<String, Binding>,
    /// A projection exists only when each driver is represented in the solid.
    pub projection: Option<String>,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TopologyChange {
    /// Counts on open and immediately after the forced rebuild, before edits.
    pub faces: [usize; 2],
    pub edges: [usize; 2],
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlanarSupport {
    pub normal: [f64; 3],
    pub signed_offset_mm: f64,
    pub boundary_edges: usize,
    pub moved_vertices: usize,
    pub max_vertex_residual_mm: f64,
}
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Migration {
    pub topology_changes: BTreeMap<String, TopologyChange>,
    pub planar_supports: BTreeMap<String, PlanarSupport>,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Transfer {
    pub driver: String,
    pub old_mm: f64,
    pub new_mm: f64,
    pub source_sha256: String,
    pub saved_sha256: String,
    pub old_volume_mm3: f64,
    pub new_volume_mm3: f64,
    pub solver_dof: BTreeMap<String, u64>,
    pub support_remaps: BTreeMap<String, [Link; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub migration: Option<Migration>,
    pub native_version: Vec<String>,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Report {
    pub terminal: String,
    pub steps: Vec<Transfer>,
    pub measurements: Measurements,
}

pub fn lift(id: &str, bytes: &[u8]) -> Result<Program> {
    Ok(inspect(id, bytes)?.0)
}

/// Measurements are deliberately separate from the canonical program.
pub fn inspect(id: &str, bytes: &[u8]) -> Result<(Program, Measurements)> {
    ensure!(
        !id.is_empty() && id.len() <= 256 && !id.chars().any(char::is_control),
        "invalid design identifier"
    );
    let xml = screen::read(bytes)?;
    let tree = roxmltree::Document::parse(&xml)?;
    let doc = tree.root_element();
    let mut p = Program {
        schema: "mcad.prismatic/1".into(),
        id: id.into(),
        source_sha256: digest(bytes),
        document_id: None,
        uid: None,
        body: None,
        body_placement: None,
        terminal: String::new(),
        features: BTreeMap::new(),
        drivers_mm: BTreeMap::new(),
        bindings: BTreeMap::new(),
        projection: None,
    };
    let mut measured = Measurements::new();
    graph::read(doc, bytes, &mut p, &mut measured)?;
    p.projection = csg::render(doc, &p.terminal, &p.drivers_mm).ok();
    Ok((p, measured))
}

impl Program {
    pub fn openscad(&self) -> Result<String> {
        let body = self
            .projection
            .as_deref()
            .context("cannot reproduce every driver in OpenSCAD")?;
        let mut view = format!("// MCAD prismatic {} | lengths in mm\n", self.source_sha256);
        for (key, value) in &self.drivers_mm {
            ensure!(
                identifier(key) && value.is_finite(),
                "invalid projection input"
            );
            writeln!(view, "rw_{key} = {value};")?;
        }
        view.push_str(body);
        Ok(view)
    }

    /// No offline edit can attest that the solver and saved BREP agree.
    pub fn verify_native_edit(&self, new: &Self) -> Result<()> {
        ensure!(
            self == new,
            "prismatic edits require an explicit native verifier"
        );
        Ok(())
    }
}

/// One isolated native transaction per changed input, in stable key order.
/// An error leaves the caller with its original source and no partial result.
pub fn update(
    id: &str,
    bytes: &[u8],
    changes: &BTreeMap<String, f64>,
    runner: &Path,
) -> Result<(Vec<u8>, Report)> {
    let (mut old, measurements) = inspect(id, bytes)?;
    for (key, value) in changes {
        ensure!(
            old.bindings.contains_key(key) && *value > 1e-6 && *value < 1e6,
            "invalid prismatic dimension {key}"
        );
    }
    let mut input = bytes.to_vec();
    let mut result = Report {
        terminal: old.terminal.clone(),
        steps: vec![],
        measurements,
    };
    for (key, &value_mm) in changes {
        if old.drivers_mm[key] == value_mm {
            continue;
        }
        let change = match &old.bindings[key] {
            Binding::Length { object } => runner::Change::Length { object, value_mm },
            Binding::Cell {
                owner,
                address,
                explicit_mm,
                ..
            } => runner::Change::Cell {
                owner,
                address,
                value_mm,
                explicit_mm: *explicit_mm,
            },
        };
        let (saved, audit) = runner::run(runner, &input, &old.terminal, Some(change))?;
        let (new, next) = inspect(id, &saved).context("re-lifting the saved prismatic graph")?;
        let mut step = transition::check(
            &old,
            &new,
            key,
            value_mm,
            &audit,
            &result.measurements,
            &next,
        )?;
        datum::validate(&old, &new, &input, &saved, &audit, &mut step)?;
        result.steps.push(step);
        result.measurements = next;
        input = saved;
        old = new;
    }
    Ok((input, result))
}
