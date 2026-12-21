//! Inspect inert ZIP/XML data before handing a local profile to a CAD host.
//! This is a narrow input contract. It is not a sandbox for a native parser.
use super::Item;
use anyhow::{Context, Result, ensure};
use roxmltree::Document;
use std::{
    collections::BTreeSet,
    io::{Cursor, Read},
};
use zip::ZipArchive;

fn numeric_suffix(name: &str, prefix: &str) -> bool {
    name.strip_prefix(prefix)
        .is_some_and(|s| s.bytes().all(|b| b.is_ascii_digit()))
}
fn archive_member(name: &str) -> bool {
    if name == "thumbnails/Thumbnail.png" {
        return true;
    }
    name.len() <= 256
        && !name.starts_with('.')
        && !name.contains("..")
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.'))
        && (matches!(
            name,
            "Document.xml" | "GuiDocument.xml" | "StringHasher.Table.txt"
        ) || name.ends_with(".brp")
            || name.ends_with(".Map.txt")
            || [
                "LineColorArray",
                "PointColorArray",
                "DiffuseColor",
                "ShapeAppearance",
            ]
            .iter()
            .any(|p| numeric_suffix(name, p)))
}

fn visual(bytes: &[u8]) -> Result<()> {
    ensure!(
        matches!(bytes.len(), 40 | 76)
            && bytes[..4] == [1, 0, 0, 0]
            && bytes[36..40] == [u8::try_from(bytes.len() - 40)?, 0, 0, 0]
            && bytes[40..]
                .iter()
                .all(|c| c.is_ascii_hexdigit() || *c == b'-'),
        "unexpected shape appearance"
    );
    Ok(())
}
fn xml(doc: Item<'_>, gui: bool, names: &BTreeSet<String>) -> Result<()> {
    let mut aliases = BTreeSet::new();
    for n in doc.descendants().filter(|n| n.has_tag_name("Cell")) {
        if let Some(alias) = n.attribute("alias").filter(|a| !a.is_empty()) {
            ensure!(
                super::identifier(alias) && aliases.insert(alias),
                "ambiguous sheet alias"
            );
        }
    }
    for n in doc.descendants().filter(|n| n.is_element()) {
        let tag = n.tag_name();
        ensure!(
            tag.namespace().is_none()
                && !matches!(
                    tag.name(),
                    "XLink" | "Script" | "Macro" | "Proxy" | "Include" | "ExternalFile"
                ),
            "unsupported executable or external reference"
        );
        // Some stock GUI writers serialize a null temporary-visibility
        // property. Accept exactly the inert JSON null, nowhere in the model.
        if gui && n.has_tag_name("Property") && n.attribute("name") == Some("TempoVis") {
            let mut fields = n.children().filter(|v| v.is_element());
            let null = fields.next().context("missing temporary visibility")?;
            ensure!(
                n.attribute("type") == Some("App::PropertyPythonObject")
                    && n.attributes()
                        .all(|a| matches!(a.name(), "type" | "name" | "status"))
                    && fields.next().is_none()
                    && null.has_tag_name("Python")
                    && null.attributes().len() == 3
                    && !null.has_children()
                    && null.attribute("encoded") == Some("yes")
                    && null.attribute("json") == Some("yes")
                    && null.attribute("value") == Some("bnVsbA=="),
                "unsupported GUI metadata"
            );
            continue;
        }
        if n.has_tag_name("Python") {
            ensure!(
                gui && n.parent_element().is_some_and(
                    |p| p.has_tag_name("Property") && p.attribute("name") == Some("TempoVis")
                ),
                "unexpected executable data"
            );
            continue;
        }
        for ty in [n.attribute("type"), n.attribute("Type")]
            .into_iter()
            .flatten()
        {
            let ty = ty.to_ascii_lowercase();
            ensure!(
                !["python", "script", "macro", "proxy", "persistence"]
                    .iter()
                    .any(|s| ty.contains(s)),
                "unsupported dynamic type"
            );
        }
        ensure!(
            n.attribute("name") != Some("Proxy")
                && n.attribute("Touched").is_none_or(|v| v == "0")
                && n.attribute("Invalid").is_none_or(|v| v == "0"),
            "proxy, invalid or pending native object"
        );
        if let Some(path) = n.attribute("file").filter(|v| !v.is_empty()) {
            ensure!(
                (gui || matches!(tag.name(), "Part" | "ElementMap2" | "StringHasher2"))
                    && names.contains(path),
                "foreign file reference {path}"
            );
        }
        if let Some(expression) = n.attribute("expression") {
            ensure!(
                !gui && n.has_tag_name("Expression")
                    && expression
                        .strip_prefix("Spreadsheet.")
                        .is_some_and(|a| aliases.contains(a)),
                "unreviewed expression"
            );
        }
        ensure!(
            n.attribute("content")
                .is_none_or(|s| !s.trim().starts_with('=')),
            "formula-bearing spreadsheet"
        );
    }
    Ok(())
}

pub(super) fn read(bytes: &[u8]) -> Result<String> {
    let mut archive = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(
        archive.len() <= 1024 && !archive.has_duplicate_names(),
        "ambiguous or oversized FreeCAD archive"
    );
    archive.validate_header_consistency()?;
    let mut names = BTreeSet::new();
    let mut canonical = BTreeSet::new();
    let mut size = 0_u64;
    for i in 0..archive.len() {
        let mut entry = archive.by_index(i)?;
        let name = entry.name()?.into_owned();
        ensure!(
            entry.is_file()
                && !entry.is_symlink()
                && archive_member(&name)
                && canonical.insert(name.to_ascii_lowercase()),
            "unexpected archive member {name}"
        );
        size = size.checked_add(entry.size()).context("size overflow")?;
        ensure!(
            entry.size() <= 32 << 20 && size <= 128 << 20,
            "oversized prismatic document"
        );
        if name.starts_with("ShapeAppearance") {
            let mut bytes = vec![];
            entry.by_ref().take(77).read_to_end(&mut bytes)?;
            visual(&bytes)?;
        }
        names.insert(name);
    }
    let mut source = String::new();
    for file in ["GuiDocument.xml", "Document.xml"] {
        if !names.contains(file) {
            continue;
        }
        source.clear();
        archive
            .by_name(file)?
            .take((32 << 20) + 1)
            .read_to_string(&mut source)?;
        ensure!(source.len() <= 32 << 20, "oversized native metadata");
        let tree = Document::parse(&source)?;
        let root = tree.root_element();
        let gui = file == "GuiDocument.xml";
        ensure!(
            if gui {
                root.has_tag_name("Document")
            } else {
                root.has_tag_name("Document") && root.attribute("SchemaVersion") == Some("4")
            },
            "unsupported native XML schema"
        );
        xml(root, gui, &names)?;
    }
    ensure!(names.contains("Document.xml"), "missing model XML");
    Ok(source)
}
