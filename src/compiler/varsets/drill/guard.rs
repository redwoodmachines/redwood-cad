//! Derive a local mechanical working copy. The package keeps the entire
//! original separately. A host never receives a drawing, image, GUI or path.
mod attachments;
mod metadata;
pub(super) use metadata::retained_metadata;
mod motor_guard;
mod origin;
pub(super) use origin::semantic_view;
mod outer;
mod reference;

use crate::digest;
use anyhow::{Context, Result, ensure};
use motor_guard::{Entries, attr, one};
use roxmltree::Node;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    collections::{BTreeMap as Map, BTreeSet as Set},
    io::{Cursor, Write},
};
use zip::{CompressionMethod, ZipWriter, write::SimpleFileOptions};

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Scope {
    pub source_sha256: String,
    pub derivative_sha256: String,
    pub source_xml_sha256: String,
    pub derivative_xml_sha256: String,
    pub retained_members: Map<String, String>,
    pub excluded_members: Map<String, String>,
    pub retained_objects: Map<String, String>,
    pub excluded_objects: Map<String, String>,
    pub excluded_touched: Vec<String>,
    pub links: Map<String, Vec<String>>,
    pub embedded_assets: Value,
    pub gui_null_count: usize,
    pub working_identity: Value,
    pub limitations: Vec<String>,
}
pub(super) struct WorkingCopy {
    pub bytes: Vec<u8>,
    pub scope: Scope,
}

fn zip_document(
    source: &[u8],
    xml: &[u8],
    entries: &Entries,
    keep: &Map<String, String>,
) -> Result<Vec<u8>> {
    let mut zip = ZipWriter::new(Cursor::new(Vec::new()));
    // Stable across operating systems and compressor choices.
    let options = SimpleFileOptions::default()
        .compression_method(CompressionMethod::Stored)
        .last_modified_time(zip::DateTime::default())
        .unix_permissions(0o600);
    // FreeCAD restores auxiliary streams sequentially. Keep native relative
    // order and require the directory and physical records to agree.
    let mut original = zip::ZipArchive::new(Cursor::new(source))?;
    let mut previous = None;
    let mut emitted = 0;
    for i in 0..original.len() {
        let member = original.by_index(i)?;
        let file = member.name()?;
        let offset = member.header_start();
        ensure!(
            previous.is_none_or(|p| p < offset) && (i == 0) == (file == "Document.xml"),
            "ambiguous native stream order"
        );
        previous = Some(offset);
        if i == 0 {
            zip.start_file("Document.xml", options)?;
            zip.write_all(xml)?;
        } else if keep.contains_key(file.as_ref()) {
            zip.start_file(file.as_ref(), options)?;
            zip.write_all(&entries[file.as_ref()])?;
            emitted += 1;
        }
    }
    ensure!(emitted == keep.len(), "incomplete native stream set");
    Ok(zip.finish()?.into_inner())
}

pub(super) fn isolate(source: &[u8]) -> Result<WorkingCopy> {
    let entries = motor_guard::archive(source)?;
    let tree = motor_guard::model(&entries)?;
    let embedded_assets = attachments::inspect(&tree, &entries)?;
    let doc = tree.root_element();
    let object = one(doc, "Objects")?;
    let data = one(doc, "ObjectData")?;
    let mut retained_objects = Map::new();
    let mut excluded_objects = Map::new();
    let mut links = Map::new();
    let mut updated = Vec::new();
    let mut excluded_touched = Vec::new();
    let mut ids = Set::new();
    for n in object.children().filter(|c| c.has_tag_name("Object")) {
        let k = attr(n, "name")?;
        let ty = attr(n, "type")?;
        ensure!(
            ty != "App::Point",
            "authored datum points cannot be inferred as generated"
        );
        ensure!(
            motor_guard::name(k)
                && ids.insert(attr(n, "id")?.parse::<u64>()?)
                && !n.has_attribute("Invalid")
                && !retained_objects.contains_key(k)
                && !excluded_objects.contains_key(k),
            "invalid or duplicate object"
        );
        if ty.starts_with("TechDraw::") {
            if n.has_attribute("Touched") {
                ensure!(
                    ty == "TechDraw::DrawSVGTemplate" && attr(n, "Touched")? == "1",
                    "unexpected touched drawing"
                );
                excluded_touched.push(k.to_owned());
            }
            excluded_objects.insert(k.to_owned(), ty.to_owned());
            updated.push((n.range(), String::new()));
        } else {
            retained_objects.insert(k.to_owned(), ty.to_owned());
        }
    }
    for n in [object, data] {
        let count = n.attribute_node("Count").context("missing count")?;
        ensure!(
            count.value().parse::<usize>()? == ids.len(),
            "inconsistent object count"
        );
        updated.push((count.range_value(), retained_objects.len().to_string()));
    }
    for n in object.children().filter(|c| c.has_tag_name("ObjectDeps")) {
        let k = attr(n, "Name")?;
        let excluded = excluded_objects.contains_key(k);
        ensure!(
            excluded || retained_objects.contains_key(k),
            "unknown dependency owner"
        );
        let mut targets = Vec::new();
        for d in n.children().filter(Node::is_element) {
            let t = attr(d, "Name")?;
            ensure!(
                d.has_tag_name("Dep")
                    && (retained_objects.contains_key(t)
                        || (excluded && excluded_objects.contains_key(t))),
                "unresolved dependency or drawing required by mechanical graph"
            );
            targets.push(t.to_owned());
        }
        targets.sort_unstable();
        ensure!(
            targets.len() == attr(n, "Count")?.parse::<usize>()?
                && links.insert(k.to_owned(), targets).is_none(),
            "ambiguous dependency list"
        );
        if excluded {
            updated.push((n.range(), String::new()));
        }
    }
    ensure!(links.len() == ids.len(), "incomplete graph");
    let mut keep = Set::new();
    let mut omit = Set::new();
    let mut owners = Set::new();
    for (n, k) in data
        .children()
        .filter(Node::is_element)
        .map(|n| (n, n.attribute("name").unwrap_or("")))
    {
        ensure!(
            n.has_tag_name("Object")
                && owners.insert(k)
                && (retained_objects.contains_key(k) || excluded_objects.contains_key(k)),
            "unknown or duplicate object data"
        );
        if excluded_objects.contains_key(k) {
            updated.push((n.range(), String::new()));
        }
    }
    ensure!(owners.len() == ids.len(), "missing object data");
    for n in tree.descendants().filter(Node::is_element) {
        if let Some(file) = n.attribute("file").filter(|s| !s.is_empty()) {
            let owner = n
                .ancestors()
                .find(|o| o.has_tag_name("Object"))
                .and_then(|o| o.attribute("name"));
            let files = if owner.is_some_and(|k| excluded_objects.contains_key(k)) {
                &mut omit
            } else {
                &mut keep
            };
            ensure!(
                entries.contains_key(file) && files.insert(file.to_owned()),
                "missing or duplicate resource"
            );
        }
    }
    let gui_null_count = outer::check(&entries, &tree, &excluded_objects, &mut omit)?;
    ensure!(
        !keep.contains("Document.xml")
            && keep.is_disjoint(&omit)
            && keep.len() + omit.len() + 1 == entries.len(),
        "unbound or shared archive member"
    );
    let digests = |keys: Set<String>| {
        keys.into_iter()
            .map(|file| {
                let hash = digest(&entries[&file]);
                (file, hash)
            })
            .collect::<Map<_, _>>()
    };
    let retained_members = digests(keep);
    let excluded_members = digests(omit);
    let raw = tree.input_text();
    let xml = origin::patched(raw, updated)?;
    let bytes = zip_document(source, xml.as_bytes(), &entries, &retained_members)?;
    let result = motor_guard::inspect_archive(&bytes, false)?;
    let scope=Scope{
        source_sha256:digest(source),derivative_sha256:digest(&bytes),
        source_xml_sha256:digest(raw.as_bytes()),derivative_xml_sha256:digest(xml.as_bytes()),
        retained_members,excluded_members,retained_objects,excluded_objects,excluded_touched,links,embedded_assets,gui_null_count,
        working_identity:result["object_identity"].clone(),
        limitations:vec![
            "The native working copy contains the local mechanical graph only. Drawing geometry, saved views, thumbnails and GUI state remain in the original archive.".into(),
            "An isolated solve checks the selected terminal. Individual hidden feature caches and unsupported drawing references are not independently certified.".into(),
            "Verified FreeCAD origin points remain in the saved working document. For comparison, each origin retains its three authored axes and three authored planes.".into(),
            "Object numbers belong to their own native document. Generated point numbers can overlap those of omitted drawings. Never join these documents by numeric ID alone.".into(),
            "Drawing references and annotations can be stale after edits. Neither drawing refresh nor an edited whole-document save is verified.".into()
        ]
    };
    Ok(WorkingCopy { bytes, scope })
}

pub(super) fn inspect_working_copy(data: &[u8], scope: &Scope) -> Result<Value> {
    let mut result = motor_guard::inspect_archive(data, false)?;
    let points = origin::points(&result)?;
    let mut identity = result["object_identity"].clone();
    for key in points.keys() {
        ensure!(
            !scope.excluded_objects.contains_key(key) && !scope.retained_objects.contains_key(key),
            "generated datum collides with authored identity"
        );
        identity
            .as_object_mut()
            .context("missing identity table")?
            .remove(key)
            .context("missing generated point")?;
    }
    ensure!(
        scope.working_identity == identity,
        "native object ownership changed"
    );
    for name in scope.retained_objects.keys() {
        let expected = scope.links.get(name).context("missing retained links")?;
        let mut actual: Vec<String> = serde_json::from_value(result["dependencies"][name].clone())?;
        actual.retain(|k| !points.contains_key(k));
        ensure!(*expected == actual, "dependency changes at {name}");
    }
    result["topology_references"] = reference::inspect(data, &identity)?;
    Ok(result)
}

#[cfg(test)]
mod tests;
