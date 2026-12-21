//! Redwood separates source observations, authored design intent and revision storage.
pub mod assembly;
pub mod compiler;
pub mod construction;
pub mod dependencies;
pub mod design;
pub mod exchange;
mod freecad;
pub mod freecad_target;
pub mod fusion;
pub mod history;
mod landmarks;
pub mod mesh;
pub mod model;
mod native;
pub mod pairs;
pub mod recognition;
pub mod review;
mod scad;
pub mod scad_source;
pub mod sheet;
pub mod snapshot;
pub mod solidcraft;
pub mod solidworks;
pub mod witness;

use anyhow::{Result, ensure};
use model::Document;
use sha2::{Digest, Sha256};
use std::{fmt::Write as _, fs, path::Path};

pub fn digest(bytes: &[u8]) -> String {
    hex_digest(Sha256::digest(bytes).into())
}

pub(crate) fn hex_digest(digest: [u8; 32]) -> String {
    let mut text = String::with_capacity(64);
    for b in digest {
        write!(text, "{b:02x}").unwrap();
    }
    text
}

pub fn json<T: serde::Serialize>(value: &T) -> Result<Vec<u8>> {
    let mut bytes = serde_json::to_vec_pretty(value)?;
    bytes.push(b'\n');
    Ok(bytes)
}

pub const FILE_LIMIT: u64 = 512 * 1024 * 1024;
pub fn load(path: &Path) -> Result<Vec<u8>> {
    let meta = fs::symlink_metadata(path)?;
    ensure!(
        meta.is_file() && meta.len() <= FILE_LIMIT,
        "expected a regular file up to 512 MiB at {}",
        path.display()
    );
    let bytes = fs::read(path)?;
    ensure!(
        !bytes.starts_with(b"version https://git-lfs.github.com/spec/"),
        "missing Git LFS payload for {}",
        path.display()
    );
    Ok(bytes)
}

/// A unitless file needs a caller-supplied scale before yielding physical quantities.
pub fn interpret(path: &Path, bytes: &[u8], assume_mm: bool) -> Result<Document> {
    ensure!(bytes.len() as u64 <= FILE_LIMIT, "input too large");
    let ext = path
        .extension()
        .and_then(|v| v.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let mut doc = Document::new(&ext, bytes);
    match ext.as_str() {
        "stl" | "brep" | "brp" if !assume_mm => doc.note(
            "units.unset",
            "unitless source retained. Specify --assume-mm to measure",
        ),
        "stl" => mesh::stl(&mut doc, bytes)?,
        "3mf" => mesh::three_mf(&mut doc, bytes)?,
        "scad" => scad::inventory(&mut doc, bytes)?,
        "step" | "stp" | "f3d" | "fcstd" | "sldprt" | "sldasm" | "sc" | "solidcraft" | "brep"
        | "brp" => {
            native::read(&mut doc, bytes)?;
            if ext == "fcstd" {
                freecad::references(&mut doc, bytes)?;
            }
        }
        _ => doc.note("format.opaque", "original retained, no reader"),
    }
    Ok(doc)
}
