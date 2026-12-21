//! Inspect drawing attachments in an offline source inventory. This code
//! never opens file paths supplied by a document and never prepares an SVG
//! or image for display. Passing this check does not authorize opening the
//! original archive in an application.
use anyhow::{Context, Result, bail, ensure};
use roxmltree::{Document, Node};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
type Entries = BTreeMap<String, Vec<u8>>;
type Item<'a> = Node<'a, 'a>;
const PREVIEW: &str = "thumbnails/Thumbnail.png";
const SVG_NS: &str = "http://www.w3.org/2000/svg";
const CC_NS: &str = "http://creativecommons.org/ns#";
const DC_NS: &str = "http://purl.org/dc/elements/1.1/";
const RDF_NS: &str = "http://www.w3.org/1999/02/22-rdf-syntax-ns#";
const TEMPLATE: &str = "TechDraw::DrawSVGTemplate";
const IMAGE: &str = "TechDraw::DrawViewImage";
const PAGE: &str = "TechDraw::DrawPage";

fn digest(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    Sha256::digest(bytes)
        .iter()
        .fold(String::with_capacity(64), |mut s, v| {
            let _ = write!(&mut s, "{v:02x}");
            s
        })
}
fn one<T>(mut elements: impl Iterator<Item = T>) -> Result<T> {
    let val = elements.next().context("missing resource record")?;
    ensure!(elements.next().is_none(), "ambiguous resource record");
    Ok(val)
}
fn attr<'a>(n: Item<'a>, k: &str) -> Result<&'a str> {
    n.attribute(k).context("missing attachment field")
}
fn child<'a>(n: Item<'a>, tag: &str) -> Result<Item<'a>> {
    one(n.children().filter(|x| x.has_tag_name(tag)))
}
fn sole<'a>(n: Item<'a>, tag: &str) -> Result<Item<'a>> {
    let s = one(n.children().filter(Node::is_element))?;
    ensure!(s.has_tag_name(tag), "unexpected attachment payload");
    Ok(s)
}
fn property<'a>(n: Item<'a>, key: &str, ty: &str) -> Result<Item<'a>> {
    let p = one(child(n, "Properties")?
        .children()
        .filter(|x| x.has_tag_name("Property") && x.attribute("name") == Some(key)))?;
    ensure!(
        attr(p, "type")? == ty,
        "unexpected attachment property type"
    );
    Ok(p)
}
fn word(s: &str) -> bool {
    (1..=128).contains(&s.len())
        && s.starts_with(|c: char| c.is_ascii_alphabetic())
        && s.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
}
fn decimal(v: &str) -> Result<u32> {
    ensure!(
        (1..=6).contains(&v.len()) && v.bytes().all(|b| b.is_ascii_digit()),
        "invalid decimal"
    );
    Ok(v.parse()?)
}

// The supported blank drawing template has a canvas followed by descriptive
// metadata only. Recognize the exact namespace and attribute grammar. No
// shapes, active elements, handlers, styles, hrefs, DTDs or URI lookups.
fn blank_svg(bytes: &[u8]) -> Result<Value> {
    ensure!(
        !bytes.is_empty() && bytes.len() <= 4096 && bytes.is_ascii(),
        "oversized or non-ASCII SVG"
    );
    let text = std::str::from_utf8(bytes)?;
    let body = text
        .strip_prefix("<?xml version=\"1.0\" encoding=\"UTF-8\"?>")
        .context("unsupported SVG declaration")?;
    ensure!(
        !body.contains(['!', '&']) && !body.contains("<?"),
        "unsupported SVG markup"
    );
    let doc = Document::parse(text)?;
    let namespaces = BTreeMap::from([
        (None, SVG_NS),
        (Some("cc"), CC_NS),
        (Some("dc"), DC_NS),
        (Some("rdf"), RDF_NS),
    ]);
    let expected = [
        (SVG_NS, "svg", None, 5),
        (SVG_NS, "metadata", Some("svg"), 1),
        (RDF_NS, "RDF", Some("metadata"), 0),
        (CC_NS, "Work", Some("RDF"), 1),
        (DC_NS, "format", Some("Work"), 0),
        (DC_NS, "type", Some("Work"), 1),
    ];
    let mut tags = doc.descendants().filter(Node::is_element);
    for (ns, name, parent, count) in expected {
        let n = tags.next().context("missing template metadata")?;
        ensure!(
            n.has_tag_name((ns, name))
                && n.parent_element().map(|p| p.tag_name().name()) == parent
                && n.attributes().len() == count
                && n.namespaces()
                    .map(|x| (x.name(), x.uri()))
                    .collect::<BTreeMap<_, _>>()
                    == namespaces,
            "unsupported SVG structure"
        );
        match name {
            "svg" | "metadata" => ensure!(word(attr(n, "id")?), "invalid SVG identifier"),
            "Work" => ensure!(
                n.attribute((RDF_NS, "about")) == Some(""),
                "unsupported RDF subject"
            ),
            "format" => ensure!(n.text() == Some("image/svg+xml"), "invalid template type"),
            "type" => ensure!(
                n.attribute((RDF_NS, "resource")) == Some("http://purl.org/dc/dcmitype/StillImage"),
                "unsupported RDF reference"
            ),
            _ => (),
        }
    }
    ensure!(
        tags.next().is_none()
            && doc.descendants().all(|n| !n.is_text()
                || n.text().is_some_and(|s| s.trim().is_empty()
                    || (s == "image/svg+xml"
                        && n.parent_element()
                            .is_some_and(|p| p.has_tag_name((DC_NS, "format")))))),
        "unexpected SVG content"
    );
    let root = doc.root_element();
    let dimension = |k| {
        decimal(
            attr(root, k)?
                .strip_suffix("mm")
                .context("nonmetric template")?,
        )
    };
    let w = dimension("width")?;
    let h = dimension("height")?;
    ensure!(
        (1..=2048).contains(&w)
            && (1..=2048).contains(&h)
            && attr(root, "version")? == "1.1"
            && attr(root, "viewBox")? == format!("0 0 {w} {h}"),
        "unsupported template canvas"
    );
    Ok(json!({"width_mm":w,"height_mm":h,"geometry_elements":0,"metadata_only":true}))
}

fn be(bytes: &[u8]) -> Result<u32> {
    Ok(u32::from_be_bytes(bytes.try_into()?))
}

fn png_crc(chunk: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &byte in chunk {
        crc ^= byte as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 == 1 { 0xedb88320 } else { 0 };
        }
    }
    !crc
}

// Check RGB(A) chunk framing and checksums without rendering or
// decompressing the opaque attachment. Reject ancillary chunks except pHYs.
fn png(bytes: &[u8]) -> Result<Value> {
    ensure!(bytes.len() <= 8 << 20, "oversized PNG");
    let mut rest = bytes
        .strip_prefix(b"\x89PNG\r\n\x1a\n")
        .context("bad PNG signature")?;
    let mut dim = None;
    let mut density = false;
    let mut compressed = Vec::new();
    let mut chunks = 0;
    loop {
        chunks += 1;
        ensure!(
            chunks <= 2048 && rest.len() >= 12,
            "truncated or fragmented PNG"
        );
        let len = be(&rest[..4])? as usize;
        ensure!(len <= rest.len() - 12, "bad PNG chunk size");
        ensure!(
            png_crc(&rest[4..8 + len]) == be(&rest[len + 8..len + 12])?,
            "PNG checksum mismatch"
        );
        let tag = &rest[4..8];
        let block = &rest[8..8 + len];
        rest = &rest[12 + len..];
        match tag {
            b"IHDR" if chunks == 1 && len == 13 => {
                let w = be(&block[..4])? as usize;
                let h = be(&block[4..8])? as usize;
                ensure!(
                    (1..=2048).contains(&w)
                        && (1..=2048).contains(&h)
                        && matches!(&block[8..], [8, 2 | 6, 0, 0, 0]),
                    "unsupported PNG format"
                );
                dim = Some((w, h, if block[9] == 6 { 4 } else { 3 }));
            }
            b"pHYs" if dim.is_some() && !density && compressed.is_empty() && len == 9 => {
                ensure!(
                    block[8] == 1
                        && be(&block[..4])? == be(&block[4..8])?
                        && (1..=100_000).contains(&be(&block[..4])?),
                    "invalid pixel density"
                );
                density = true;
            }
            b"IDAT" if dim.is_some() && len > 0 => compressed.extend_from_slice(block),
            b"IEND" if len == 0 && rest.is_empty() && !compressed.is_empty() => break,
            _ => bail!("unsupported PNG payload"),
        }
    }
    let (w, h, c) = dim.context("no PNG dimensions")?;
    ensure!(
        compressed.len() >= 8
            && compressed[0] & 0xf == 8
            && compressed[0] >> 4 <= 7
            && compressed[1] & 0x20 == 0
            && u16::from_be_bytes(compressed[..2].try_into()?).is_multiple_of(31),
        "unsupported PNG stream header"
    );
    Ok(
        json!({"width":w,"height":h,"channels":c,"scanline_bytes_expected":(w*c+1)*h,"payload_decoded":false}),
    )
}

fn resource<'a>(obj: Item<'a>, source: &str, included: &str) -> Result<(&'a str, &'a str)> {
    let path = sole(property(obj, source, "App::PropertyFile")?, "String")?;
    let data = sole(
        property(obj, included, "App::PropertyFileIncluded")?,
        "FileIncluded",
    )?;
    ensure!(
        path.attributes().len() == 1
            && data.attributes().len() == 1
            && path.children().next().is_none()
            && data.children().next().is_none(),
        "unexpected file attribute"
    );
    Ok((attr(path, "value")?, attr(data, "file")?))
}
fn template_reference(path: &str, file: &str) -> Result<()> {
    let ext = ".svg";
    let orig = path
        .strip_prefix("/app/share/Mod/TechDraw/Templates/")
        .and_then(|v| v.strip_suffix(ext))
        .context("unknown template source class")?;
    let suffix = file
        .strip_suffix(ext)
        .and_then(|v| v.strip_prefix(orig))
        .context("unpaired template attachment")?;
    ensure!(
        word(orig) && (suffix.is_empty() || decimal(suffix)? > 0),
        "unexpected template member name"
    );
    Ok(())
}
fn image_reference(path: &str, file: &str, uid: &str) -> Result<()> {
    ensure!(
        uid.len() == 36
            && uid
                .bytes()
                .enumerate()
                .all(|(i, b)| if matches!(i, 8 | 13 | 18 | 23) {
                    b == b'-'
                } else {
                    b.is_ascii_hexdigit()
                }),
        "bad cache owner ID"
    );
    let (account, rest) = path
        .strip_prefix("/home/")
        .and_then(|v| v.split_once('/'))
        .context("unknown image origin")?;
    ensure!(word(account), "invalid home component");
    let cached = rest
        .strip_prefix(".var/app/org.freecad.FreeCAD/cache/FreeCAD/Cache/FreeCAD_Doc_")
        .and_then(|s| s.strip_prefix(uid))
        .and_then(|s| s.strip_prefix('_'))
        .context("unbound image cache")?;
    let (key, basename) = cached.split_once('/').context("unrecognized cache path")?;
    let (salt, index) = key.split_once('_').context("missing cache key")?;
    ensure!(
        salt.len() == 6
            && salt.bytes().all(|b| b.is_ascii_hexdigit())
            && decimal(index)? > 0
            && basename == file
            && file.strip_suffix(".png").is_some_and(word),
        "unpaired image attachment"
    );
    Ok(())
}

fn file_report(entries: &Entries, key: &str, template: bool) -> Result<Value> {
    let bytes = entries.get(key).context("missing retained resource")?;
    let meta = if template {
        blank_svg(bytes)?
    } else {
        png(bytes)?
    };
    Ok(json!({"name":key,"bytes":bytes.len(),"sha256":digest(bytes),"meta":meta}))
}
fn edges(tree: &Document<'_>, types: &BTreeMap<&str, &str>) -> Result<Vec<Value>> {
    let is_drawing = |name: &str| types.get(name).is_some_and(|t| t.starts_with("TechDraw::"));
    let mut deps = BTreeSet::new();
    let mut links = BTreeSet::new();
    for n in tree.descendants().filter(Node::is_element) {
        let tag = n.tag_name().name();
        let (owner, target) = match tag {
            "Dep" => {
                let node = n
                    .parent_element()
                    .filter(|x| x.has_tag_name("ObjectDeps"))
                    .context("unbound dependency")?;
                (attr(node, "Name")?, attr(n, "Name")?)
            }
            "Link" | "LinkSub" | "XLink" => {
                let Some(obj) = n.ancestors().find(|o| o.has_tag_name("Object")) else {
                    continue;
                };
                let key = attr(obj, "name")?;
                let value = if tag == "XLink" {
                    attr(n, "name")?
                } else {
                    ensure!(
                        n.has_attribute("value") != n.has_attribute("obj"),
                        "ambiguous link target"
                    );
                    n.attribute("value")
                        .or_else(|| n.attribute("obj"))
                        .context("missing link")?
                };
                if value.is_empty() {
                    continue;
                }
                (key, value)
            }
            _ => continue,
        };
        ensure!(
            types.contains_key(owner) && types.contains_key(target),
            "unbound drawing link"
        );
        if is_drawing(owner) == is_drawing(target) {
            continue;
        }
        ensure!(is_drawing(owner), "construction depends on a drawing");
        ensure!(
            matches!(
                types[owner],
                "TechDraw::DrawProjGroup" | "TechDraw::DrawProjGroupItem"
            ) && types[target] == "PartDesign::Body",
            "unsupported drawing dependency"
        );
        if tag == "Dep" {
            ensure!(
                deps.insert((owner, target)),
                "duplicate projection dependency"
            );
        } else {
            let p = n
                .ancestors()
                .find(|x| x.has_tag_name("Property"))
                .context("missing projection owner")?;
            ensure!(
                tag == "Link"
                    && attr(p, "name")? == "Source"
                    && attr(p, "type")? == "App::PropertyLinkList"
                    && links.insert((owner, target)),
                "unexpected projection link"
            );
        }
    }
    ensure!(deps == links, "inconsistent TechDraw dependencies");
    Ok(deps
        .into_iter()
        .map(|(owner, target)| json!({"owner":owner,"property":"Source","target":target}))
        .collect())
}

/// Evidence for a disconnected derivative only. The original retains external
/// source paths along with FileIncluded copies. Preserve those original bytes
/// as opaque provenance, never pass this archive to the native verifier.
pub fn inspect(tree: &Document<'_>, entries: &BTreeMap<String, Vec<u8>>) -> Result<Value> {
    let doc = tree.root_element();
    let declarations = child(doc, "Objects")?;
    let mut types = BTreeMap::new();
    for d in declarations.children().filter(|x| x.has_tag_name("Object")) {
        ensure!(
            types.insert(attr(d, "name")?, attr(d, "type")?).is_none(),
            "duplicate resource owner"
        );
    }
    let data = child(doc, "ObjectData")?;
    let find = |kind: &str| -> Result<_> {
        let name = one(types
            .iter()
            .filter(|(_, t)| **t == kind)
            .map(|(&key, _)| key))?;
        Ok((
            name,
            one(data
                .children()
                .filter(|x| x.has_tag_name("Object") && x.attribute("name") == Some(name)))?,
        ))
    };
    let (_, page) = find(PAGE)?;
    let (t, template) = find(TEMPLATE)?;
    let (i, image) = find(IMAGE)?;
    let uid = attr(
        sole(property(doc, "Uid", "App::PropertyUUID")?, "Uuid")?,
        "value",
    )?;
    let tpl = sole(property(page, "Template", "App::PropertyLink")?, "Link")?;
    let views = sole(
        property(page, "Views", "App::PropertyLinkList")?,
        "LinkList",
    )?;
    ensure!(
        attr(tpl, "value")? == t
            && views.children().filter(Node::is_element).count()
                == attr(views, "count")?.parse::<usize>()?
            && views
                .children()
                .filter(|n| n.has_tag_name("Link") && n.attribute("value") == Some(i))
                .count()
                == 1,
        "detached drawing attachments"
    );
    let (svg_path, svg_file) = resource(template, "Template", "PageResult")?;
    let (img_path, img_file) = resource(image, "ImageFile", "ImageIncluded")?;
    template_reference(svg_path, svg_file)?;
    image_reference(img_path, img_file, uid)?;
    for (key, type_name) in [
        ("type", "App::PropertyFile"),
        ("type", "App::PropertyFileIncluded"),
    ] {
        ensure!(
            tree.descendants()
                .filter(|n| n.attribute(key) == Some(type_name))
                .count()
                == 2,
            "additional external path or embedded payload"
        );
    }
    ensure!(
        tree.descendants()
            .filter(|n| n.has_tag_name("FileIncluded"))
            .count()
            == 2,
        "unbound resource references"
    );
    for file in [svg_file, img_file] {
        ensure!(
            tree.descendants()
                .filter(|n| n.attribute("file") == Some(file))
                .count()
                == 1,
            "shared file binding"
        );
    }
    for name in entries.keys() {
        let ext = name.rsplit_once('.').map(|p| p.1).unwrap_or("");
        ensure!(
            !(ext.eq_ignore_ascii_case("png") || ext.eq_ignore_ascii_case("svg"))
                || matches!(name.as_str(), PREVIEW)
                || name == svg_file
                || name == img_file,
            "unbound image payload"
        );
    }
    let preview = entries
        .contains_key(PREVIEW)
        .then(|| file_report(entries, PREVIEW, false))
        .transpose()?;
    let svg = file_report(entries, svg_file, true)?;
    let img = file_report(entries, img_file, false)?;
    let crossing = edges(tree, &types)?;
    Ok(json!({
        "scope":"offline_original_only",
        "original_host_eligible":false,
        "drawing_to_solid":crossing,
        "solid_to_drawing":[],
        "drawing_rebuild_required_after_solid_edit":!crossing.is_empty(),
        "template":{"owner":t,"origin":"installation_template","source_path_sha256":digest(svg_path.as_bytes()),"included":svg},
        "image":{"owner":i,"origin":"document_cache","source_path_sha256":digest(img_path.as_bytes()),"included":img},
        "thumbnail":preview
    }))
}

#[cfg(test)]
mod tests;
