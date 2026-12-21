//! A narrow two-document lens. The master alias owns the only editable
//! thickness. Its dependent pad, coordinate frame and caches travel together.
use super::{lift, linked, linked::Layer, only};
use crate::{
    compiler::{Program, Quantity, Rule, fcstd, ir::Extrusion, openscad, pad, recipient_hash},
    digest, freecad, interpret, json,
};
use anyhow::{Context, Result, ensure};
use roxmltree::Document;
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::Cursor,
};
use zip::ZipArchive;

#[derive(Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct LayerRevision {
    schema: String,
    program: Program,
    source_name: String,
    source_sha256: String,
    master_sha256: String,
    alias: String,
    master_field: String,
    pad_field: String,
    sketch_drivers: BTreeSet<String>,
    recipient_sha256: String,
}

struct LayerSource<'a> {
    native: &'a [u8],
    xml: String,
    layer: Layer,
    master: fcstd::Source<'a>,
    program: Program,
}

fn lengths(program: &Program) -> Result<BTreeMap<String, f64>> {
    Ok(program
        .check()?
        .values
        .into_iter()
        .filter_map(|(key, val)| {
            if let Quantity::Mm(n) = val {
                Some((key, n))
            } else {
                None
            }
        })
        .collect())
}

impl<'a> LayerSource<'a> {
    fn read(native: &'a [u8], sheet: &'a [u8], id: &str) -> Result<Self> {
        linked::verify_sheet(&freecad::xml(sheet)?)?;
        let master = fcstd::lift(id, sheet)?;
        let xml = freecad::xml(native)?;
        let layer = linked::inspect(&xml)?;
        ensure!(
            matches!(
                master.program.rules.get(&layer.alias),
                Some(Rule::Input(Quantity::Mm(_)))
            ),
            "layer thickness must resolve to an editable length"
        );
        layer.verify_master(&lengths(&master.program)?)?;
        let doc = Document::parse(&xml)?;
        let s = only(doc.root_element(), "ObjectData")?
            .children()
            .find(|n| {
                n.has_tag_name("Object") && n.attribute("name") == Some(layer.sketch.as_str())
            })
            .context("missing linked sketch")?;
        let program = lift(id, s, &layer.pad, &layer.alias, layer.length)?;
        let visible = interpret(std::path::Path::new("linked.FCStd"), native, false)?;
        let source = Self {
            native,
            xml,
            layer,
            master,
            program,
        };
        pad::verify_shape(
            source.part()?,
            &visible
                .single_part()
                .context("expected one visible layer solid")?
                .shape,
        )?;
        source.caches(source.layer.length)?;
        Ok(source)
    }

    fn part(&self) -> Result<Extrusion> {
        self.program
            .check()?
            .extrusion
            .context("missing layer extrusion")
    }

    fn revision(
        &self,
        name: &str,
        sheet: &[u8],
        recipient_sha256: String,
    ) -> Result<LayerRevision> {
        Ok(LayerRevision {
            schema: "mcad.layer/1".into(),
            program: self.program.clone(),
            source_name: name.into(),
            source_sha256: digest(self.native),
            master_sha256: digest(sheet),
            alias: self.layer.alias.clone(),
            master_field: self
                .master
                .bindings
                .fields
                .get(&self.layer.alias)
                .context("missing alias binding")?
                .clone(),
            pad_field: format!("{}.Length", self.layer.pad),
            sketch_drivers: self.layer.sketch_aliases.clone(),
            recipient_sha256,
        })
    }

    fn caches(&self, height: f64) -> Result<BTreeMap<String, Vec<u8>>> {
        let mut zip = ZipArchive::new(Cursor::new(self.native))?;
        let part = self.part()?;
        let mut files = BTreeMap::new();
        // Modern FreeCAD stores zero-length placeholders for inactive
        // shapes. Never leave a second, populated representation stale.
        for name in &self.layer.empty_caches {
            ensure!(
                fcstd::cache(&mut zip, name)?.is_empty(),
                "unexpected populated secondary cache {name}"
            );
        }
        for name in &self.layer.mapped_caches {
            self.layer
                .verify_map(name, &fcstd::topology_map(&mut zip, name)?)?;
        }
        for name in &self.layer.caches {
            let bytes = fcstd::cache(&mut zip, name)?;
            let edited = pad::rewrite_cache(&bytes, part, height)
                .with_context(|| format!("invalid cache {name}"))?;
            ensure!(
                files.insert(name.clone(), edited).is_none(),
                "duplicate layer cache"
            );
        }
        let frame = &self.layer.frame_cache;
        let next = self
            .layer
            .rewrite_frame(&fcstd::cache(&mut zip, frame)?, height)?;
        ensure!(
            files.insert(frame.clone(), next).is_none(),
            "duplicate frame cache"
        );
        Ok(files)
    }

    fn edit(&self, desired: &Program) -> Result<(Vec<u8>, Vec<u8>)> {
        let height = desired
            .check()?
            .extrusion
            .context("missing target layer")?
            .length;
        let mut sheet = self.master.program.clone();
        sheet.set(&self.layer.alias, height)?;
        let before = lengths(&self.master.program)?;
        let after = lengths(&sheet)?;
        for name in &self.layer.sketch_aliases {
            ensure!(
                before.contains_key(name) && before[name] == after[name],
                "thickness edit also changes the sketch driver {name}"
            );
        }
        let master = self.master.emit(&sheet.check()?)?;
        if height == self.layer.length {
            return Ok((self.native.to_vec(), master));
        }
        let mut replacements = self.caches(height)?;
        replacements.insert(
            "Document.xml".into(),
            self.layer.rewrite(&self.xml, height)?.into_bytes(),
        );
        let updated = fcstd::rewrite_archive(self.native, replacements)?;
        Ok((updated, master))
    }
}

/// The assembly path works on already resolved bytes. It uses the same
/// dependency, placement and cache checks as a standalone layer import.
pub(crate) fn layer_program(native: &[u8], sheet: &[u8], id: &str) -> Result<Program> {
    Ok(LayerSource::read(native, sheet, id)?.program)
}

pub(crate) fn edit_layer(
    native: &[u8],
    sheet: &[u8],
    id: &str,
    key: &str,
    height: f64,
) -> Result<(Vec<u8>, Vec<u8>)> {
    let source = LayerSource::read(native, sheet, id)?;
    ensure!(source.layer.alias == key, "layer alias mismatch");
    let mut desired = source.program.clone();
    desired.set(key, height)?;
    source.edit(&desired)
}

pub(crate) struct LayerOutput {
    pub program: Vec<u8>,
    pub view: String,
    pub alias: String,
    pub thickness_mm: f64,
}

pub(crate) fn compile_layer(
    name: &str,
    bytes: &[u8],
    sheet: &[u8],
    id: &str,
    local: Option<&str>,
) -> Result<LayerOutput> {
    let source = LayerSource::read(bytes, sheet, id)?;
    let tail = local.unwrap_or_else(|| openscad::default_tail(&source.program));
    let revision = source.revision(name, sheet, recipient_hash(tail))?;
    let program = json(&revision)?;
    Ok(LayerOutput {
        view: openscad::checked_view(&source.program, &digest(&program), tail)?,
        program,
        alias: revision.alias,
        thickness_mm: source.layer.length,
    })
}
