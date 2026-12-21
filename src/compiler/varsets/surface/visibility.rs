//! A headless FreeCAD save retains object visibility in Document.xml but
//! omits GuiDocument.xml. Supply the exact same flags to the CADIR decoder
//! in memory only. These bytes are never returned to a caller or native host.
use super::one;
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use std::{
    borrow::Cow,
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Read, Write},
    path::Path,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

type Flags = BTreeMap<String, bool>;
fn child<'a>(n: Node<'a, 'a>, tag: &str) -> Result<Node<'a, 'a>> {
    one(n.children().filter(|e| e.has_tag_name(tag))).with_context(|| format!("expected one {tag}"))
}
fn attr<'a>(n: Node<'a, 'a>, key: &str) -> Result<&'a str> {
    n.attribute(key)
        .with_context(|| format!("missing visibility attribute {key}"))
}
fn flags(root: Node<'_, '_>, list: &str, tag: &str) -> Result<Flags> {
    let data = child(root, list)?;
    let mut values = BTreeMap::new();
    for n in data.children().filter(Node::is_element) {
        ensure!(n.has_tag_name(tag), "unexpected {list} member");
        let name = attr(n, "name")?;
        ensure!(
            (1..=128).contains(&name.len())
                && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'),
            "invalid object name"
        );
        let props = child(n, "Properties")?;
        let v = one(props
            .children()
            .filter(|p| p.has_tag_name("Property") && p.attribute("name") == Some("Visibility")))
        .with_context(|| format!("expected explicit {name}.Visibility"))?;
        let b = one(v.children().filter(Node::is_element))?;
        ensure!(
            attr(v, "type")? == "App::PropertyBool" && b.has_tag_name("Bool"),
            "invalid visibility type"
        );
        let visible = attr(b, "value")?.parse::<bool>()?;
        ensure!(
            values.insert(name.to_owned(), visible).is_none(),
            "duplicate visibility record"
        );
    }
    ensure!(
        values.len() == attr(data, "Count")?.parse::<usize>()?
            && (1..=4096).contains(&values.len()),
        "visibility count mismatch"
    );
    Ok(values)
}
fn with_flags(bytes: &[u8], props: &Flags) -> Result<Vec<u8>> {
    let mut zip = ZipWriter::new_append(Cursor::new(bytes.to_vec()))?;
    zip.start_file("GuiDocument.xml", SimpleFileOptions::default())?;
    write!(
        &mut zip,
        r#"<Document SchemaVersion="1"><ViewProviderData Count="{}">"#,
        props.len()
    )?;
    for (name, value) in props {
        write!(
            &mut zip,
            r#"<ViewProvider name="{name}"><Properties Count="1"><Property name="Visibility" type="App::PropertyBool"><Bool value="{value}"/></Property></Properties></ViewProvider>"#
        )?;
    }
    write!(&mut zip, "</ViewProviderData></Document>")?;
    Ok(zip.finish()?.into_inner())
}
pub(super) fn project(bytes: &[u8]) -> Result<(Vec<u8>, BTreeSet<String>)> {
    let xml = crate::freecad::xml(bytes)?;
    let doc = Document::parse(&xml)?;
    let root = doc.root_element();
    let props = flags(root, "ObjectData", "Object")?;
    let mut expected = BTreeSet::new();
    let mut seen = BTreeSet::new();
    let objects = child(root, "Objects")?;
    for o in objects.children().filter(|e| e.has_tag_name("Object")) {
        let name = attr(o, "name")?;
        ensure!(seen.insert(name), "repeated object declaration");
        let visible = *props.get(name).context("missing object visibility")?;
        if visible && attr(o, "type")? == "PartDesign::Body" {
            expected.insert(name.to_owned());
        }
    }
    ensure!(
        seen.len() == props.len()
            && seen.len() == attr(objects, "Count")?.parse::<usize>()?
            && !expected.is_empty(),
        "visible Body declaration mismatch"
    );
    let mut archive = ZipArchive::new(Cursor::new(bytes))?;
    let input = if archive.index_for_name("GuiDocument.xml").is_some() {
        let mut gui = String::new();
        let limit = 64 << 20;
        archive
            .by_name("GuiDocument.xml")?
            .take(limit + 1)
            .read_to_string(&mut gui)?;
        ensure!(gui.len() <= limit as usize, "oversized GUI document");
        let g = Document::parse(&gui)?;
        ensure!(
            props == flags(g.root_element(), "ViewProviderData", "ViewProvider")?,
            "visibility disagreement between GUI and document"
        );
        Cow::Borrowed(bytes)
    } else {
        Cow::Owned(with_flags(bytes, &props)?)
    };
    let (payload, _) = crate::exchange::encode(Path::new("model.FCStd"), &input)?;
    Ok((payload, expected))
}
