use crate::model::{Binding, Document};
use anyhow::{Context, Result, ensure};
use std::io::{Cursor, Read};
use zip::ZipArchive;

pub(crate) fn xml(bytes: &[u8]) -> Result<String> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(
        !zip.has_duplicate_names(),
        "duplicate FreeCAD archive member"
    );
    let mut s = String::new();
    let entry = zip.by_name("Document.xml")?;
    ensure!(entry.size() <= 64 << 20, "Document.xml exceeds 64 MiB");
    entry.take((64 << 20) + 1).read_to_string(&mut s)?;
    ensure!(s.len() <= 64 << 20, "invalid inflated length");
    Ok(s)
}

/// Save As can change the document caption. Object labels still belong to
/// the author and a dimension-only return must leave them alone. A family of
/// separately published parts can share a document Id and all object names.
pub(crate) fn object_labels(bytes: &[u8]) -> Result<std::collections::BTreeMap<String, String>> {
    let text = xml(bytes)?;
    let tree = roxmltree::Document::parse(&text)?;
    let mut labels = std::collections::BTreeMap::new();
    let mut records = tree
        .root_element()
        .children()
        .filter(|n| n.has_tag_name("ObjectData"));
    let data = records.next().context("missing object data")?;
    ensure!(records.next().is_none(), "duplicate object data");
    for object in data.children().filter(|n| n.has_tag_name("Object")) {
        let name = object.attribute("name").context("object without a name")?;
        let mut values = object
            .children()
            .filter(|n| n.has_tag_name("Properties"))
            .flat_map(|p| p.children())
            .filter(|p| p.has_tag_name("Property") && p.attribute("name") == Some("Label"))
            .flat_map(|p| p.children())
            .filter(|n| n.has_tag_name("String"))
            .map(|v| v.attribute("value"));
        let label = values.next().flatten().context("missing object label")?;
        ensure!(
            values.next().is_none() && labels.insert(name.to_owned(), label.to_owned()).is_none(),
            "ambiguous FreeCAD label on {name}"
        );
    }
    Ok(labels)
}

pub(crate) fn references(doc: &mut Document, bytes: &[u8]) -> Result<()> {
    let source = xml(bytes)?;
    let tree = roxmltree::Document::parse(&source)?;
    let data = tree
        .descendants()
        .find(|n| n.has_tag_name("ObjectData"))
        .context("missing ObjectData")?;
    for object in data.children().filter(|n| n.has_tag_name("Object")) {
        let name = object.attribute("name").context("object without a name")?;
        for n in object.descendants().filter(|n| n.is_element()) {
            match n.tag_name().name() {
                "XLink" => {
                    if let Some(path) = n.attribute("file").filter(|s| !s.is_empty()) {
                        doc.external_files.push(path.to_owned());
                    }
                }
                "Cell" | "Expression" => {
                    let cell = n.has_tag_name("Cell");
                    if let (Some(k), Some(v)) = (
                        n.attribute(if cell { "address" } else { "path" }),
                        n.attribute(if cell { "content" } else { "expression" }),
                    ) {
                        doc.bindings.push(Binding {
                            object: name.into(),
                            field: k.into(),
                            expression: v.into(),
                            alias: n.attribute("alias").map(str::to_owned),
                        });
                    }
                }
                _ => {}
            }
        }
    }
    doc.external_files.sort();
    doc.external_files.dedup();
    doc.bindings
        .sort_by(|a, b| (&a.object, &a.field).cmp(&(&b.object, &b.field)));
    Ok(())
}
