//! Publish a versioned program, then reconcile typed edits against its common base.
mod annular;
mod fcstd;
pub(crate) mod host;
pub(crate) mod host_audit;
mod ir;
pub(crate) mod openscad;
mod pad;
pub mod prismatic;
pub mod profile;
pub mod refresh;
pub mod variables;
pub mod varsets;

use crate::{digest, json, load};
use anyhow::{Context, Result, ensure};
pub use ir::{Pad, Program, Quantity, Rule};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, path::Path};

#[derive(Serialize, Deserialize, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Revision {
    pub schema: String,
    pub program: Program,
    pub source_name: String,
    pub source_sha256: String,
    pub bindings: fcstd::Bindings,
    /// Bind the recipient text without hashing its self-referencing header.
    pub recipient_sha256: String,
}
fn recipient_hash(tail: &str) -> String {
    digest(tail.as_bytes())
}
impl Revision {
    fn from_source(native: &fcstd::Source<'_>, source_name: &str, source: &[u8]) -> Self {
        Self {
            schema: "mcad.program/1".into(),
            program: native.program.clone(),
            source_name: source_name.into(),
            source_sha256: digest(source),
            bindings: native.bindings.clone(),
            recipient_sha256: recipient_hash(openscad::default_tail(&native.program)),
        }
    }
    pub fn hash(&self) -> Result<String> {
        Ok(digest(&json(self)?))
    }
    /// Compare two independently lifted native files under the caller's pinned
    /// export receipt. Only the two-circle pad has complete driver ownership,
    /// solver metadata and topology checks for an application-authored update.
    pub fn verify_native_edit(&self, new: &Self) -> Result<()> {
        ensure!(
            self.bindings.annular.is_some()
                && new.bindings.annular.is_some()
                && self
                    .program
                    .solid
                    .as_ref()
                    .is_some_and(|p| p.profile.is_none()),
            "native edits require a fully bound annular sketch and pad"
        );
        ensure!(
            self.schema == "mcad.program/1"
                && self.schema == new.schema
                && self.bindings.continues(&new.bindings),
            "native edit changed document, topology or driver ownership"
        );
        // The same checked merge used for an OpenSCAD edit rejects changes
        // to feature identity, input units or any protected relationships.
        self.program.merge(&self.program, &new.program)?;
        Ok(())
    }
    /// A native save with no requested edits must also preserve all values.
    pub fn verify_resave(&self, new: &Self) -> Result<()> {
        self.verify_native_edit(new)?;
        ensure!(
            self.program == new.program,
            "native save changed program values"
        );
        Ok(())
    }
}
fn filename(path: &Path) -> Result<&str> {
    let name = path
        .file_name()
        .and_then(|s| s.to_str())
        .context("missing filename")?;
    ensure!(
        name.to_ascii_lowercase().ends_with(".fcstd") && !name.contains(['\\', ':']),
        "expected a native FreeCAD filename"
    );
    Ok(name)
}

/// Lift an editable source without publishing files.
pub fn read_program(path: &Path, id: &str) -> Result<Revision> {
    let bytes = load(path)?;
    read_program_bytes(&bytes, id, filename(path)?)
}

pub(crate) fn read_program_bytes(bytes: &[u8], id: &str, name: &str) -> Result<Revision> {
    let native = fcstd::lift(id, bytes)?;
    Ok(Revision::from_source(&native, name, bytes))
}

/// Compile the native complement with the recipient's local source, if any.
pub(crate) fn compile_bytes(
    bytes: &[u8],
    id: &str,
    name: &str,
    local: Option<&str>,
) -> Result<(Revision, String)> {
    let mut rev = read_program_bytes(bytes, id, name)?;
    let tail = local.unwrap_or_else(|| openscad::default_tail(&rev.program));
    rev.recipient_sha256 = recipient_hash(tail);
    let scad = openscad::checked_view(&rev.program, &rev.hash()?, tail)?;
    Ok((rev, scad))
}

/// Apply typed changes to the native complement in one transaction. The
/// writer re-lifts the emitted archive and checks its bindings and program.
pub(crate) fn update_bytes(
    bytes: &[u8],
    id: &str,
    changes: &BTreeMap<String, f64>,
) -> Result<Vec<u8>> {
    let original = fcstd::lift(id, bytes)?;
    let mut desired = original.program.clone();
    for (key, &value) in changes {
        desired.set(key, value)?;
    }
    original.emit(&desired.check()?)
}
