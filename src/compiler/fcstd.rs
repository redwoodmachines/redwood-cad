//! A small, fail-closed FreeCAD lens. Keep the original archive as the complement.
use super::{annular, ir::*, pad};
use crate::{freecad::xml, interpret};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::{Document, Node};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    io::{Cursor, Read, Write},
    ops::Range,
    path::Path,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bindings {
    pub uid: Option<String>,
    pub fields: BTreeMap<String, String>,
    pub annular: Option<annular::Bindings>,
}
impl Bindings {
    pub(super) fn continues(&self, new: &Self) -> bool {
        match (&self.annular, &new.annular) {
            (Some(old), Some(next)) => {
                self.fields == new.fields
                    && (self.uid.is_none() || self.uid == new.uid)
                    && self
                        .fields
                        .get("pad_length")
                        .and_then(|field| field.strip_suffix(".Length"))
                        .is_some_and(|pad| old.continues(next, pad))
            }
            _ => self == new,
        }
    }
}
pub(super) enum Cache {
    Sketch(Vec<u8>),
    Solid(Vec<u8>),
}
pub struct Source<'a> {
    pub(super) bytes: &'a [u8],
    pub program: Program,
    pub bindings: Bindings,
    pub(super) spans: BTreeMap<String, Vec<Range<usize>>>,
    pub(super) caches: BTreeMap<String, Cache>,
}

fn sheet_rule(content: &str) -> Result<Rule> {
    let raw = content.strip_prefix('=').unwrap_or(content).trim();
    if let Some(num) = raw.strip_suffix("mm")
        && let Ok(v) = num.trim().parse::<f64>()
    {
        return Ok(Rule::Input(Quantity::Mm(v)));
    }
    if let Ok(v) = raw.parse::<f64>() {
        return Ok(Rule::Input(Quantity::Scalar(v)));
    }
    ensure!(content.starts_with('='), "non-numeric alias {content}");
    if identifier(raw) {
        return Ok(Rule::Reference(raw.into()));
    }
    if let Some((name, term)) = raw.split_once('-')
        && identifier(name.trim())
        && let Some(mm) = term.trim().strip_suffix("mm")
    {
        return Ok(Rule::SubtractMm {
            from: name.trim().into(),
            mm: mm.trim().parse()?,
        });
    }
    bail!("unsupported spreadsheet expression {content}");
}

fn field<'a>(n: Node<'a, '_>, k: &str) -> Result<&'a str> {
    n.attribute(k).with_context(|| format!("missing {k}"))
}
pub(super) fn cache(zip: &mut ZipArchive<Cursor<&[u8]>>, path: &str) -> Result<Vec<u8>> {
    ensure!(path.ends_with(".brp"), "expected a local shape cache");
    shape_member(zip, path)
}
pub(super) fn topology_map(zip: &mut ZipArchive<Cursor<&[u8]>>, path: &str) -> Result<Vec<u8>> {
    ensure!(
        path.ends_with(".Map.txt") || path == "StringHasher.Table.txt",
        "expected a topology map"
    );
    shape_member(zip, path)
}
fn shape_member(zip: &mut ZipArchive<Cursor<&[u8]>>, path: &str) -> Result<Vec<u8>> {
    ensure!(!path.contains(['\\', '/']), "expected a local shape member");
    let mut bytes = vec![];
    zip.by_name(path)?.take(1_048_577).read_to_end(&mut bytes)?;
    ensure!(
        bytes.len() <= 1_048_576,
        "unexpectedly large extrusion cache"
    );
    Ok(bytes)
}

pub fn lift<'a>(id: &str, bytes: &'a [u8]) -> Result<Source<'a>> {
    let text = xml(bytes)?;
    let tree = Document::parse(&text)?;
    let root = tree.root_element();
    ensure!(
        root.has_tag_name("Document") && root.attribute("SchemaVersion") == Some("4"),
        "only FreeCAD schema 4 is writable"
    );
    let objects = root
        .children()
        .find(|n| n.has_tag_name("Objects"))
        .context("missing object list")?;
    let objects: Vec<_> = objects
        .children()
        .filter(|n| n.has_tag_name("Object"))
        .collect();
    let uid = root
        .descendants()
        .find(|n| n.has_tag_name("Uuid"))
        .and_then(|n| n.attribute("value"))
        .map(str::to_owned);
    let mut fields = BTreeMap::new();
    let mut spans = BTreeMap::new();
    let mut caches = BTreeMap::new();
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    let program = match objects.as_slice() {
        [obj] if obj.attribute("type") == Some("Spreadsheet::Sheet") => {
            let object = field(*obj, "name")?;
            let mut rules = BTreeMap::new();
            ensure!(
                !tree
                    .descendants()
                    .any(|n| n.has_tag_name("Expression") || n.has_tag_name("Part")),
                "unexpected expressions or cached geometry in spreadsheet"
            );
            let mut addresses = std::collections::BTreeSet::new();
            for n in tree.descendants().filter(|n| n.has_tag_name("Cell")) {
                let address = field(n, "address")?;
                ensure!(
                    addresses.insert(address),
                    "duplicate cell address {address}"
                );
                let Some(alias) = n.attribute("alias").filter(|a| !a.is_empty()) else {
                    continue;
                };
                ensure!(
                    n.attribute("displayUnit").is_none_or(str::is_empty),
                    "unexpected display unit at {address}"
                );
                ensure!(
                    n.ancestors()
                        .any(|p| p.has_tag_name("Object") && p.attribute("name") == Some(object)),
                    "wrong spreadsheet owner"
                );
                let attr = n.attribute_node("content").context("missing cell value")?;
                let rule = sheet_rule(attr.value())
                    .with_context(|| format!("cell {address}, alias {alias}"))?;
                ensure!(
                    rules.insert(alias.to_owned(), rule).is_none(),
                    "duplicate alias {alias}"
                );
                fields.insert(alias.to_owned(), format!("{object}.{address}"));
                spans.insert(alias.to_owned(), vec![attr.range_value()]);
            }
            Program {
                id: id.into(),
                rules,
                solid: None,
            }
        }
        [a, b]
            if [a, b]
                .iter()
                .any(|o| o.attribute("type") == Some("Sketcher::SketchObject"))
                && [a, b]
                    .iter()
                    .any(|o| o.attribute("type") == Some("PartDesign::Pad")) =>
        {
            // A fully circular sketch has a distinct constraint and cache contract.
            // A rejected circle pair never falls back to extrusion-only editing.
            let (a, b) = if a.attribute("type") == Some("Sketcher::SketchObject") {
                (a, b)
            } else {
                (b, a)
            };
            if root.descendants().any(|n| {
                n.has_tag_name("GeometryList")
                    && n.parent_element()
                        .is_some_and(|p| p.attribute("name") == Some("Geometry"))
                    && n.children()
                        .filter(Node::is_element)
                        .all(|g| g.attribute("type") == Some("Part::GeomCircle"))
            }) {
                return annular::lift(id, root, bytes);
            }
            let sketch = field(*a, "name")?;
            let name = field(*b, "name")?;
            let native = pad::lift(id, root, sketch, name)?;
            let part = native
                .program
                .check()?
                .extrusion
                .context("missing checked extrusion")?;
            let doc = interpret(Path::new("input.FCStd"), bytes, false)?;
            pad::verify_shape(
                part,
                &doc.single_part()
                    .context("expected exactly one visible solid")?
                    .shape,
            )?;
            for k in native.caches {
                let data = cache(&mut zip, &k)?;
                pad::rewrite_cache(&data, part, part.length)?;
                caches.insert(k, Cache::Solid(data));
            }
            fields.insert("pad_length".into(), format!("{name}.Length"));
            spans.insert("pad_length".into(), vec![native.length]);
            native.program
        }
        _ => bail!(
            "read-only feature graph. Expected a single dimension sheet or a supported sketch and pad"
        ),
    };
    program.check()?;
    Ok(Source {
        bytes,
        program,
        bindings: Bindings {
            uid,
            fields,
            annular: None,
        },
        spans,
        caches,
    })
}

impl Source<'_> {
    pub fn emit(&self, desired: &Checked<'_>) -> Result<Vec<u8>> {
        if self.program == *desired.source {
            return Ok(self.bytes.to_vec());
        }
        let mut text = xml(self.bytes)?;
        let mut edits = vec![];
        let mut replacements = BTreeMap::new();
        for (name, rule) in &desired.source.rules {
            if self.program.rules.get(name) == Some(rule) {
                continue;
            }
            let Rule::Input(value) = rule else {
                bail!("refusing to replace a protected expression")
            };
            let spans = self.spans.get(name).context("no writable binding")?;
            let literal = match (desired.extrusion, value) {
                (Some(_), Quantity::Mm(x)) => x.to_string(),
                (None, Quantity::Mm(x)) => format!("={x}mm"),
                (None, Quantity::Scalar(x)) => format!(
                    "{}{x}",
                    if text[spans[0].clone()].starts_with('=') {
                        "="
                    } else {
                        ""
                    }
                ),
                _ => bail!("invalid target units"),
            };
            edits.extend(spans.iter().cloned().map(|span| (span, literal.clone())));
        }
        edits.sort_by_key(|(s, _)| std::cmp::Reverse(s.start));
        for (span, value) in edits {
            text.replace_range(span, &value);
        }
        replacements.insert("Document.xml".to_string(), text.into_bytes());
        if let Some(next) = desired.extrusion {
            let part = self
                .program
                .check()?
                .extrusion
                .context("native target is missing its pad")?;
            for (name, stored) in &self.caches {
                let output = match (part.profile, stored) {
                    (None, _) => annular::rewrite(stored, part, next)?,
                    (Some(_), Cache::Solid(data)) => pad::rewrite_cache(data, part, next.length)?,
                    _ => bail!("unsupported sketch cache"),
                };
                let (Cache::Sketch(input) | Cache::Solid(input)) = stored;
                if output != *input {
                    replacements.insert(name.clone(), output);
                }
            }
        }
        let emitted = rewrite_archive(self.bytes, replacements)?;
        let readback = lift(&desired.source.id, &emitted)?;
        ensure!(
            readback.program == *desired.source && readback.bindings == self.bindings,
            "native readback did not match proposal"
        );
        Ok(emitted)
    }
}
pub(super) fn rewrite_archive(
    bytes: &[u8],
    mut replacements: BTreeMap<String, Vec<u8>>,
) -> Result<Vec<u8>> {
    let mut old = ZipArchive::new(Cursor::new(bytes))?;
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    writer.set_raw_comment(old.comment().to_vec().into_boxed_slice())?;
    for i in 0..old.len() {
        let entry = old.by_index(i)?;
        if let Some(data) = replacements.remove(entry.name()?.as_ref()) {
            let options = SimpleFileOptions::default()
                .last_modified_time(zip::DateTime::default())
                .compression_method(entry.compression());
            writer.start_file(entry.name()?, options)?;
            writer.write_all(&data)?;
        } else {
            writer.raw_copy_file(entry)?;
        }
    }
    ensure!(replacements.is_empty(), "missing archive member");
    Ok(writer.finish()?.into_inner())
}
