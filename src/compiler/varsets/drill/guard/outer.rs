//! Parse the excluded records as inert metadata only. The delivery archive
//! retains all of these bytes. None is copied to the working document.
use super::*;
use motor_guard::{listed, name, uuid};
use roxmltree::Document;

type Item<'a> = Node<'a, 'a>;
const GUI_EXT: &str = "Gui::ViewProviderFaceTexture Gui::ViewProviderLinkObserver Gui::ViewProviderOriginGroupExtension Gui::ViewProviderSuppressibleExtension PartGui::ViewProviderAttachExtension PartGui::ViewProviderGridExtension TechDrawGui::ViewProviderDrawingViewExtension TechDrawGui::ViewProviderPageExtension TechDrawGui::ViewProviderTemplateExtension";
const DRAW: &str = "TechDraw::DrawPage TechDraw::DrawProjGroup TechDraw::DrawProjGroupItem TechDraw::DrawSVGTemplate TechDraw::DrawViewAnnotation TechDraw::DrawViewDimension TechDraw::DrawViewImage";
const COMMON: &str =
    "Angle Bool Color Distance Enumeration Float FloatConstraint Font Integer Length String Vector";
const DRAW_PROP: &str = "ExpressionEngine File FileIncluded Link LinkList LinkSubList Map QuantityConstraint StringList VectorList XLinkList";
const GUI_PROP: &str = "BoolList ColorList Material MaterialList Percent";
const DRAW_AUX: &str = "Part::PropertyTopoShapeList TechDraw::PropertyCenterLineList TechDraw::PropertyCosmeticEdgeList TechDraw::PropertyCosmeticVertexList TechDraw::PropertyGeomFormatList";
const DRAW_TAGS: &str = "Object ObjectDeps Dep Extensions Extension Properties Property Bool CenterLineList CosmeticEdgeList CosmeticVertexList ExpressionEngine FileIncluded Float GeomFormatList Integer Link LinkList LinkSubList Map PropertyColor PropertyVector ShapeList String StringList VectorList XLinkSubList TopoShape";
const GUI_TAGS: &str = "Document Camera Expand ViewProviderData ViewProvider Extensions Extension Property Properties Bool BoolList ColorList Float Integer MaterialList PersistentObject PropertyColor PropertyMaterial PropertyVector Python String VisualLayerList VisualLayer";

fn number(data: &[u8]) -> Result<usize> {
    Ok(u32::from_le_bytes(data.get(..4).context("truncated list count")?.try_into()?) as usize)
}
fn named(file: &str, prefix: &str) -> bool {
    file.strip_prefix(prefix)
        .is_some_and(|s| s.bytes().all(|b| b.is_ascii_digit()))
}

fn appearance(bytes: &[u8]) -> Result<()> {
    // Version 3 stores 4 colors and 2 float32 values per material,
    // then two absent image strings and an optional UUID for each.
    let count = number(bytes)?;
    ensure!(
        (1..=65536).contains(&count) && bytes.len() >= 4 + 36 * count,
        "unsupported material list size"
    );
    for item in bytes[4..4 + 24 * count].chunks_exact(24) {
        for f in item[16..].chunks_exact(4) {
            ensure!(
                f32::from_le_bytes(f.try_into()?).is_finite(),
                "nonfinite GUI material"
            );
        }
    }
    let mut rest = &bytes[4 + 24 * count..];
    for _ in 0..count {
        ensure!(rest.starts_with(&[0; 8]), "external material resource");
        let size = number(&rest[8..])?;
        ensure!(size == 0 || size == 36, "invalid material UUID");
        let id = rest.get(12..12 + size).context("truncated UUID")?;
        ensure!(
            id.is_empty() || uuid(std::str::from_utf8(id)?),
            "unknown material resource"
        );
        rest = &rest[12 + size..];
    }
    ensure!(rest.is_empty(), "trailing GUI material payload");
    Ok(())
}

fn camera(s: &str) -> Result<()> {
    let mut fields = s.split_ascii_whitespace();
    for key in "OrthographicCamera { viewportMapping ADJUST_CAMERA position # # # orientation # # # # nearDistance # farDistance # aspectRatio # focalDistance # height # }".split_ascii_whitespace(){
        let t=fields.next().context("truncated camera metadata")?;
        ensure!(if key=="#"{t.parse::<f64>()?.is_finite()}else{key==t},"unexpected camera setting");
    }
    ensure!(fields.next().is_none(), "unexpected camera payload");
    Ok(())
}

fn screened(node: Item<'_>, gui: bool) -> Result<()> {
    let tag = node.tag_name().name();
    ensure!(
        listed(if gui { GUI_TAGS } else { DRAW_TAGS }, tag)
            && node.tag_name().namespace().is_none(),
        "unexpected excluded record {tag}"
    );
    for a in node.attributes() {
        ensure!(
            a.namespace().is_none()
                && a.value().len() <= 4096
                && !listed(
                    "src href url proxy script module code path pathName fileName expression",
                    a.name()
                ),
            "unsafe metadata attribute"
        );
        if matches!(a.name(), "image" | "imagePath") {
            ensure!(a.value().is_empty(), "external material");
        }
        if a.name() == "file" {
            ensure!(
                if gui {
                    matches!(tag, "MaterialList" | "ColorList")
                } else {
                    matches!(tag, "VectorList" | "FileIncluded" | "TopoShape")
                },
                "foreign embedded file"
            );
        }
        if a.name() == "type" {
            ensure!(
                matches!(tag, "Object" | "Extension" | "Property"),
                "unexpected typed record"
            );
        }
    }
    match tag {
        "Extension" => {
            let ty = attr(node, "type")?;
            ensure!(
                ty.split_once("::")
                    .is_some_and(|(_, k)| node.attribute("name") == Some(k))
                    && (if gui {
                        listed(GUI_EXT, ty)
                    } else {
                        ty == "TechDraw::CosmeticExtension"
                    }),
                "unsupported excluded extension"
            );
        }
        "Properties" => {
            let mut names = Set::new();
            for child in node.children().filter(Node::is_element) {
                ensure!(
                    child.has_tag_name("Property") && names.insert(attr(child, "name")?),
                    "ambiguous excluded property"
                );
            }
            ensure!(
                names.len() == attr(node, "Count")?.parse::<usize>()?
                    && attr(node, "TransientCount")? == "0",
                "invalid excluded property count"
            );
        }
        "Property" => {
            let k = attr(node, "name")?;
            let ty = attr(node, "type")?;
            let plain = ty.strip_prefix("App::Property").is_some_and(|s| {
                listed(COMMON, s) || listed(if gui { GUI_PROP } else { DRAW_PROP }, s)
            });
            let special = if gui {
                match (k, ty) {
                    ("TempoVis", "App::PropertyPythonObject") => {
                        one(node, "Python").is_ok()
                            && node.children().filter(Node::is_element).count() == 1
                    }
                    ("ChildViewProvider", "App::PropertyPersistentObject") => {
                        one(node, "PersistentObject").is_ok()
                            && attr(one(node, "String")?, "value")?.is_empty()
                            && node.children().filter(Node::is_element).count() == 2
                    }
                    ("VisualLayerList", "BadType") => one(node, "VisualLayerList").is_ok(),
                    _ => false,
                }
            } else {
                listed(DRAW_AUX, ty)
            };
            ensure!(
                name(k.trim_start_matches('_')) && (plain || special),
                "unsupported excluded property {k} {ty}"
            );
        }
        "PersistentObject" => ensure!(
            node.attributes().len() == 0
                && !node.children().any(|n| n.is_element())
                && node
                    .parent_element()
                    .is_some_and(|p| p.attribute("name") == Some("ChildViewProvider")
                        && p.attribute("type") == Some("App::PropertyPersistentObject")),
            "persistent object contents"
        ),
        "Python" => {
            let parent = node.parent_element().context("detached GUI metadata")?;
            ensure!(
                gui && attr(parent, "name")? == "TempoVis"
                    && attr(parent, "type")? == "App::PropertyPythonObject"
                    && node.attributes().len() == 3
                    && attr(node, "value")? == "bnVsbA=="
                    && attr(node, "encoded")? == "yes"
                    && attr(node, "json")? == "yes"
                    && node.children().next().is_none(),
                "non-null GUI metadata"
            );
        }
        "Camera" => camera(attr(node, "settings")?)?,
        "ExpressionEngine" | "Map" | "XLinkSubList" | "CenterLineList" | "CosmeticEdgeList"
        | "CosmeticVertexList" | "GeomFormatList" => ensure!(
            attr(node, "count")? == "0" && !node.children().any(|n| n.is_element()),
            "active annotation or expression"
        ),
        "String" => {
            let s = attr(node, "value")?;
            let key = node
                .ancestors()
                .find(|p| p.has_tag_name("Property"))
                .and_then(|p| p.attribute("name"))
                .context("detached string")?;
            let allowed = match key {
                "EditingWorkbench" => gui && s == "SketcherWorkbench",
                "ChildViewProvider" => gui && s.is_empty(),
                "Font" => s == "osifont",
                "Template" | "ImageFile" => !gui, // Validated separately with their FileIncluded bindings.
                "FormatSpec" | "FormatSpecOverTolerance" | "FormatSpecUnderTolerance" => {
                    !gui && matches!(s, "%+.2w" | "%.2w" | "R%.2w" | "⌀%.2w")
                }
                "Label" | "Label2" | "Caption" | "Text" => {
                    !gui && s.chars().all(|c| c.is_alphanumeric() || " ._-".contains(c))
                }
                _ => false,
            };
            ensure!(allowed, "unexpected excluded text in {key}");
        }
        "BoolList" => ensure!(
            attr(node, "value")?.is_empty(),
            "unexpected GUI boolean list"
        ),
        "PropertyMaterial" => ensure!(
            attr(node, "image")?.is_empty()
                && attr(node, "imagePath")?.is_empty()
                && attr(node, "uuid")?.is_empty(),
            "external GUI material"
        ),
        _ => (),
    }
    Ok(())
}

pub(super) fn check(
    entries: &Entries,
    tree: &Document<'_>,
    excluded: &Map<String, String>,
    omit: &mut Set<String>,
) -> Result<usize> {
    let mut kinds = Map::new();
    for o in one(tree.root_element(), "Objects")?
        .children()
        .filter(|n| n.has_tag_name("Object"))
    {
        kinds.insert(attr(o, "name")?, attr(o, "type")?);
    }
    for ty in excluded.values() {
        ensure!(listed(DRAW, ty), "unsupported drawing class");
    }
    for n in tree.descendants().filter(Node::is_element) {
        let owner = n
            .ancestors()
            .find(|p| p.has_tag_name("Object") || p.has_tag_name("ObjectDeps"))
            .and_then(|p| p.attribute("name").or_else(|| p.attribute("Name")));
        if !owner.is_some_and(|k| excluded.contains_key(k)) {
            continue;
        }
        screened(n, false)?;
        if let Some(file) = n.attribute("file") {
            let data = entries.get(file).context("missing drawing member")?;
            match n.tag_name().name() {
                "VectorList" => {
                    ensure!(
                        named(file, "BoxCorners") && data.len() == 52 && number(data)? == 2,
                        "invalid drawing box"
                    );
                    for v in data[4..].chunks_exact(8) {
                        ensure!(
                            f64::from_le_bytes(v.try_into()?).is_finite(),
                            "invalid drawing coordinates"
                        );
                    }
                }
                "TopoShape" => ensure!(
                    file.ends_with(".brp")
                        && data.is_ascii()
                        && (data.is_empty()
                            || data.trim_ascii_start().starts_with(b"CASCADE Topology ")),
                    "invalid drawing cache"
                ),
                _ => ensure!(
                    n.has_tag_name("FileIncluded"),
                    "unexpected drawing resource"
                ),
            }
        }
    }
    let gui = Document::parse(std::str::from_utf8(
        entries.get("GuiDocument.xml").context("missing GUI")?,
    )?)?;
    ensure!(
        gui.root_element().has_tag_name("Document")
            && !gui
                .descendants()
                .any(|n| n.is_pi() || (n.is_text() && !n.text().unwrap_or("").trim().is_empty())),
        "unknown GUI payload"
    );
    for key in ["GuiDocument.xml", "thumbnails/Thumbnail.png"] {
        ensure!(
            entries.contains_key(key) && omit.insert(key.into()),
            "missing GUI member"
        );
    }
    let mut providers = Set::new();
    let mut inert = 0;
    for n in gui.descendants().filter(Node::is_element) {
        screened(n, true)?;
        if n.has_tag_name("ViewProvider") {
            let k = attr(n, "name")?;
            ensure!(
                providers.insert(k) && kinds.contains_key(k),
                "unknown view provider"
            );
        }
        if n.has_tag_name("Python") {
            let owner = n
                .ancestors()
                .find(|p| p.has_tag_name("ViewProvider"))
                .context("unbound GUI property")?;
            ensure!(
                kinds.get(attr(owner, "name")?) == Some(&"Sketcher::SketchObject"),
                "unexpected GUI metadata owner"
            );
            inert += 1;
        }
        if let Some(file) = n.attribute("file") {
            let field = n
                .parent_element()
                .and_then(|p| p.attribute("name"))
                .context("missing GUI field")?;
            if file.is_empty() {
                ensure!(
                    matches!(
                        (field, n.tag_name().name()),
                        ("MaterialList", "MaterialList") | ("OverrideColorList", "ColorList")
                    ),
                    "empty appearance binding"
                );
                continue;
            }
            let bytes = entries.get(file).context("missing GUI data")?;
            ensure!(omit.insert(file.to_owned()), "ambiguous GUI member");
            if n.has_tag_name("MaterialList") {
                ensure!(
                    field == "ShapeAppearance" && named(file, field) && attr(n, "version")? == "3",
                    "unknown appearance list"
                );
                appearance(bytes)?;
            } else {
                ensure!(
                    n.has_tag_name("ColorList")
                        && matches!(field, "PointColorArray" | "LineColorArray")
                        && named(file, field)
                        && bytes.len() == 8
                        && number(bytes)? == 1,
                    "invalid color array"
                );
            }
        }
    }
    ensure!(
        providers.len() == kinds.len()
            && inert
                == kinds
                    .values()
                    .filter(|t| **t == "Sketcher::SketchObject")
                    .count(),
        "GUI model mismatch"
    );
    Ok(inert)
}
