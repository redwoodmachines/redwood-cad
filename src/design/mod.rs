//! The application boundary. A design packages a source complement, common
//! revision-bound input slots, and the strongest available data for each writer.
//! A route describes a capability. Export still has to pass that writer's checks.
mod assembly;
mod audit;
mod container;
mod delta;
mod emit;
mod host;
mod interface;
mod lift;
mod project;
mod quality;
mod refresh;
mod revise;

use crate::{FILE_LIMIT, compiler, digest, json, load};
use anyhow::{Context, Result, bail, ensure};
pub use audit::NativeAudit;
pub use delta::{Delta, FieldChange, RevisionSummary};
pub use emit::Export;
pub use host::NativeHost;
pub use interface::{Binding, Interface, ViewKind};
pub use project::{CheckIn, Origin};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fs, path::Path};

pub const SCHEMA: &str = "mcad.design/1";
const NATIVE: &str = "source.bin";
const MASTER: &str = "master.FCStd";
const WORKING: &str = "working.FCStd";
const OBSERVATIONS: &str = "observations.json";
const PROGRAM: &str = "program.json";
const SOLID: &str = "solid.cadir.json";
const CSG: &str = "csg.json";
const BOUND: &str = "formulas.json";
const MESH: &str = "mesh.json";
const VIEW: &str = "interface.scad";
type Files = BTreeMap<String, Vec<u8>>;
pub type Edits = BTreeMap<String, f64>;

/// Data that belongs to exactly one application. Neither field is a second
/// source of values for the shared parameter graph.
#[derive(Default, Clone, Copy)]
struct Complements<'a> {
    local: Option<&'a str>,
    working: Option<&'a [u8]>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Member {
    pub bytes: usize,
    pub sha256: String,
}

#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, clap::ValueEnum,
)]
#[serde(rename_all = "lowercase")]
pub enum Target {
    Original,
    Working,
    Observations,
    Program,
    Sheet,
    Openscad,
    Freecad,
    Step,
    Stl,
    #[serde(rename = "3mf")]
    #[value(name = "3mf")]
    ThreeMf,
    #[serde(rename = "3mf-assembly")]
    #[value(name = "3mf-assembly")]
    ThreeMfAssembly,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Driver {
    pub value: f64,
    pub unit: String,
    pub scope: Authority,
}

#[derive(Debug, Clone, PartialEq, Eq, Copy, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Authority {
    /// The writer updates the original application's file.
    Native,
    /// A selected operation is editable. The originating file stays frozen.
    Projection,
    /// A verified placement or linked dimension in a self-contained assembly.
    Assembly,
    /// A candidate native input. Verification and write-back require the
    /// originating application's solver and a successful cache comparison.
    FreecadSolver,
    /// The frozen source is preserved. Only a screened working copy can change.
    FreecadDerivative,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Options {
    pub assume_mm: bool,
    pub feature: Option<String>,
    /// Portable feature edits. They leave the originating proprietary file unchanged.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub edits_mm: Edits,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Metadata {
    pub schema: String,
    pub id: String,
    pub parent: Option<String>,
    pub name: String,
    pub format: String,
    pub source_sha256: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub origin: Option<Origin>,
    pub options: Options,
    pub drivers: BTreeMap<String, Driver>,
    pub features: Vec<String>,
    pub targets: BTreeMap<Target, String>,
    pub limitations: BTreeMap<String, String>,
    pub members: BTreeMap<String, Member>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Header {
    pub revision: String,
    pub design: Metadata,
}

pub struct Design {
    header: Header,
    files: Files,
}

impl Design {
    pub fn header(&self) -> &Header {
        &self.header
    }
    pub fn revision(&self) -> &str {
        &self.header.revision
    }
    pub fn meta(&self) -> &Metadata {
        &self.header.design
    }

    pub fn import(path: &Path, master: Option<&Path>, id: &str, options: Options) -> Result<Self> {
        let name = path
            .file_name()
            .and_then(|s| s.to_str())
            .context("missing source filename")?;
        ensure!(
            options.edits_mm.is_empty(),
            "use revise to change a projected parameter"
        );
        Self::build(
            name,
            load(path)?,
            master.map(load).transpose()?,
            id,
            options,
            None,
        )
    }
    fn get(&self, key: &str) -> Result<&[u8]> {
        Ok(self
            .files
            .get(key)
            .with_context(|| format!("missing member {key}"))?)
    }
    fn decode<T: serde::de::DeserializeOwned>(&self, key: &str) -> Result<T> {
        Ok(serde_json::from_slice(self.get(key)?)?)
    }
    fn master(&self) -> Option<Vec<u8>> {
        self.files.get(MASTER).cloned()
    }
    fn local_scad(&self) -> Result<Option<&str>> {
        if self.meta().format == "fcstd"
            && self.files.contains_key(VIEW)
            && !self.requires_solver()
            && !self.is_assembly()
        {
            let view = std::str::from_utf8(self.get(VIEW)?)?;
            return Ok(Some(compiler::openscad::local(view)?));
        }
        Ok(None)
    }

    fn managed_program(&self) -> Result<compiler::Program> {
        Ok(serde_json::from_slice::<Managed>(self.get(PROGRAM)?)?.program)
    }

    fn complements(&self) -> Result<Complements<'_>> {
        Ok(Complements {
            local: self.local_scad()?,
            working: self.files.get(WORKING).map(Vec::as_slice),
        })
    }
    fn slots(&self) -> BTreeMap<String, (f64, String)> {
        self.meta()
            .drivers
            .iter()
            .map(|(k, d)| (k.clone(), (d.value, d.unit.clone())))
            .collect()
    }

    /// Rebuild the sealed program, topology, native source and all attached
    /// objects byte for byte. Measurement receipts are separate evaluations.
    pub fn replay(&self) -> Result<()> {
        let m = self.meta();
        self.replay_links()?;
        let rebuilt = Self::assemble(
            &m.name,
            self.get(NATIVE)?.to_vec(),
            self.master(),
            &m.id,
            m.options.clone(),
            m.parent.clone(),
            self.complements()?,
        )?
        .inherit(self)?;
        if self.revision() != rebuilt.revision() {
            let changes: std::collections::BTreeSet<_> = m
                .members
                .keys()
                .chain(rebuilt.meta().members.keys())
                .filter(|k| m.members.get(*k) != rebuilt.meta().members.get(*k))
                .collect();
            bail!("replay differs from stored revision; changed members: {changes:?}");
        }
        Ok(())
    }
}
/// Both the standalone document and its master-linked variant contain a
/// checked program, with different surrounding native binding records.
#[derive(Deserialize)]
struct Managed {
    program: compiler::Program,
}

pub(super) fn limit(m: &mut Metadata, stage: &str, e: anyhow::Error) {
    m.limitations
        .insert(stage.into(), format!("{e:#}").chars().take(400).collect());
}
pub(super) fn route(m: &mut Metadata, target: Target, note: impl Into<String>) {
    m.targets.insert(target, note.into());
}
pub(super) fn insert<T: Serialize>(files: &mut Files, key: &str, value: &T) -> Result<()> {
    files.insert(key.into(), json(value)?);
    Ok(())
}
