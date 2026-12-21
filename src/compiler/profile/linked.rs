//! Bound FreeCAD layer pad. Preserve the master expression and every sketch
//! constraint. Only change the cached extrusion height and the attached frame.
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use std::{
    collections::{BTreeMap, BTreeSet},
    ops::Range,
};
mod equations;
pub(crate) use equations::validate;
mod modern;
use modern::FaceName;

const INPUT: &str = "<<master>>#<<inputs>>.";
type Item<'a> = Node<'a, 'a>;

#[derive(PartialEq, Debug)]
pub(crate) struct Layer {
    pub sketch: String,
    pub pad: String,
    pub length: f64,
    pub alias: String,
    pub caches: Vec<String>,
    pub empty_caches: Vec<String>,
    pub mapped_caches: Vec<String>,
    pub frame_cache: String,
    pub sketch_aliases: BTreeSet<String>,
    shadow: Option<FaceName>,
    constraints: Vec<(String, f64)>,
    fields: [Range<usize>; 2],
}

fn one<'a>(mut items: impl Iterator<Item = Item<'a>>, what: &str) -> Result<Item<'a>> {
    let value = items.next().with_context(|| format!("missing {what}"))?;
    ensure!(items.next().is_none(), "ambiguous {what}");
    Ok(value)
}

fn child<'a>(node: Item<'a>, tag: &str) -> Result<Item<'a>> {
    one(node.children().filter(|n| n.has_tag_name(tag)), tag)
}

fn attr<'a>(node: Item<'a>, key: &str) -> Result<&'a str> {
    node.attribute(key)
        .with_context(|| format!("missing {}.{key}", node.tag_name().name()))
}

fn number(node: Item<'_>, key: &str) -> Result<f64> {
    let n = attr(node, key)?.parse::<f64>()?;
    ensure!(n.is_finite(), "invalid number in {key}");
    Ok(n)
}

fn property<'a>(object: Item<'a>, key: &str) -> Result<Item<'a>> {
    let properties = child(object, "Properties")?;
    one(
        properties
            .children()
            .filter(|n| n.has_tag_name("Property") && n.attribute("name") == Some(key)),
        key,
    )
}

fn prop<'a>(object: Item<'a>, key: &str, tag: &str) -> Result<Item<'a>> {
    let property = property(object, key)?;
    let value = one(property.children().filter(|n| n.is_element()), key)?;
    ensure!(value.has_tag_name(tag), "unexpected value for {key}");
    Ok(value)
}

fn value<'a>(object: Item<'a>, key: &str, tag: &str) -> Result<&'a str> {
    attr(prop(object, key, tag)?, "value")
}

fn placement<'a>(obj: Item<'a>, key: &str, z: f64) -> Result<Item<'a>> {
    let n = prop(obj, key, "PropertyPlacement")?;
    for (field, expected) in [
        ("Px", 0.),
        ("Py", 0.),
        ("Pz", z),
        ("Q0", 0.),
        ("Q1", 0.),
        ("Q2", 0.),
        ("Q3", 1.),
        ("A", 0.),
    ] {
        ensure!(number(n, field)? == expected, "unsupported {key}.{field}");
    }
    Ok(n)
}

fn support<'a>(obj: Item<'a>, kind: &str, modern: bool) -> Result<Item<'a>> {
    placement(obj, "AttachmentOffset", 0.)?;
    ensure!(
        value(obj, "AttacherType", "String")? == kind
            && value(obj, "MapMode", "Integer")? == "5"
            && value(obj, "MapReversed", "Bool")? == "false"
            && number(prop(obj, "MapPathParameter", "Float")?, "value")? == 0.,
        "unsupported attachment"
    );
    let key = if modern {
        let expected = if kind == "Attacher::AttachEnginePlane" {
            "Engine Plane"
        } else {
            "Engine 3D"
        };
        modern::custom_enum(obj, "AttacherEngine", expected)?;
        "AttachmentSupport"
    } else {
        "Support"
    };
    let links = prop(obj, key, "LinkSubList")?;
    ensure!(attr(links, "count")? == "1", "missing or ambiguous support");
    child(links, "Link")
}

fn part_cache_file<'a>(obj: Item<'a>, name: &str) -> Result<&'a str> {
    let file = attr(prop(obj, name, "Part")?, "file")?;
    let stem = file.strip_suffix(".brp").context("expected shape cache")?;
    ensure!(
        !stem.is_empty() && stem.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'),
        "unsafe cache path"
    );
    Ok(file)
}

fn engine(obj: Item<'_>) -> Result<Item<'_>> {
    let engine = prop(obj, "ExpressionEngine", "ExpressionEngine")?;
    let links = child(engine, "XLinks")?;
    let map = child(links, "DocMap")?;
    let link = child(links, "XLink")?;
    ensure!(
        attr(engine, "xlink")? == "1"
            && attr(links, "count")? == "1"
            && attr(links, "docs")? == "1"
            && attr(map, "name")? == "master"
            && attr(map, "label")? == "master"
            && attr(map, "index")? == "0"
            && attr(link, "file")? == "../master.FCStd"
            && attr(link, "name")? == "Spreadsheet",
        "unsupported external reference"
    );
    ensure!(
        attr(engine, "count")?.parse::<usize>()?
            == engine
                .children()
                .filter(|n| n.has_tag_name("Expression"))
                .count(),
        "expression count mismatch"
    );
    Ok(engine)
}

fn identifier(s: &str) -> bool {
    s.len() <= 128
        && s.as_bytes()
            .first()
            .is_some_and(|c| c.is_ascii_alphabetic() || *c == b'_')
        && s.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
}

/// Verify both labels used by expressions and the separate internal object
/// identifier used by XLink. Duplicate addresses or aliases are ambiguous.
pub(crate) fn verify_sheet(xml: &str) -> Result<()> {
    let doc = Document::parse(xml)?;
    let root = doc.root_element();
    let declaration = child(child(root, "Objects")?, "Object")?;
    let sheet = child(child(root, "ObjectData")?, "Object")?;
    ensure!(
        root.has_tag_name("Document")
            && attr(root, "SchemaVersion")? == "4"
            && value(root, "Label", "String")? == "master"
            && value(sheet, "Label", "String")? == "inputs"
            && attr(declaration, "type")? == "Spreadsheet::Sheet"
            && attr(declaration, "name")? == "Spreadsheet"
            && attr(sheet, "name")? == "Spreadsheet",
        "unexpected layer master or sheet owner"
    );
    let cells = prop(sheet, "cells", "Cells")?;
    let mut addresses = BTreeSet::new();
    let mut aliases = BTreeSet::new();
    for cell in root.descendants().filter(|n| n.has_tag_name("Cell")) {
        ensure!(
            cell.parent() == Some(cells)
                && addresses.insert(attr(cell, "address")?.to_ascii_uppercase()),
            "invalid cell address or owner"
        );
        if let Some(alias) = cell.attribute("alias") {
            ensure!(
                identifier(alias) && aliases.insert(alias.to_ascii_lowercase()),
                "duplicate or invalid master alias"
            );
        }
    }
    ensure!(
        !aliases.is_empty()
            && attr(cells, "Count")?.parse::<usize>()? == addresses.len()
            && !root.descendants().any(|n| n.has_tag_name("XLink")),
        "unexpected master cell set or external dependency"
    );
    Ok(())
}

fn sketch_inputs(sketch: Item<'_>, layer: &mut Layer) -> Result<()> {
    let list = prop(sketch, "Constraints", "ConstraintList")?;
    let constraints = list
        .children()
        .filter(|n| n.has_tag_name("Constrain"))
        .collect::<Vec<_>>();
    ensure!(
        attr(list, "count")?.parse::<usize>()? == constraints.len(),
        "constraint count mismatch"
    );
    let mut seen = BTreeSet::new();
    for n in engine(sketch)?
        .children()
        .filter(|n| n.has_tag_name("Expression"))
    {
        let key = attr(n, "path")?
            .strip_prefix("Constraints[")
            .and_then(|s| s.strip_suffix(']'))
            .context("unknown sketch dependency")?
            .parse::<usize>()?;
        let target = *constraints
            .get(key)
            .context("invalid constraint reference")?;
        ensure!(
            seen.insert(key)
                && attr(target, "IsActive")? == "1"
                && attr(target, "IsDriving")? == "1"
                && matches!(attr(target, "Type")?, "6" | "7" | "8" | "11"),
            "unsupported sketch constraint"
        );
        let expression = attr(n, "expression")?;
        ensure!(
            !expression.is_empty() && expression.len() <= 4096,
            "invalid sketch expression"
        );
        for token in expression
            .split(['+', '-', '*', '/', '(', ')'])
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            if let Some(name) = token.strip_prefix(INPUT) {
                ensure!(
                    identifier(name) && name != layer.alias,
                    "sketch depends on the extrusion or an invalid alias"
                );
                layer.sketch_aliases.insert(name.into());
            } else {
                // 26.3 inserts a space between a decimal and its length unit.
                let number = token.strip_suffix("mm").unwrap_or(token);
                let number = if layer.shadow.is_some() {
                    number.trim_end()
                } else {
                    number
                };
                ensure!(
                    number.parse::<f64>().is_ok_and(f64::is_finite),
                    "unsupported sketch dependency"
                );
            }
        }
        layer
            .constraints
            .push((expression.into(), number(target, "Value")?));
    }
    Ok(())
}

pub(crate) fn inspect(xml: &str) -> Result<Layer> {
    let doc = Document::parse(xml)?;
    let root = doc.root_element();
    ensure!(
        root.has_tag_name("Document")
            && attr(root, "SchemaVersion")? == "4"
            && attr(root, "FileVersion")? == "1",
        "unsupported layer schema"
    );
    let objects = child(root, "Objects")?;
    let data = child(root, "ObjectData")?;
    let modern = root.has_attribute("StringHasher");
    let object_count = if modern { 21 } else { 19 };
    let mut types = BTreeMap::new();
    for node in objects.children().filter(|n| n.has_tag_name("Object")) {
        let name = attr(node, "name")?;
        ensure!(
            identifier(name) && types.insert(name, attr(node, "type")?).is_none(),
            "ambiguous layer object"
        );
    }
    let rows = data
        .children()
        .filter(|n| n.has_tag_name("Object"))
        .collect::<Vec<_>>();
    ensure!(
        types.len() == object_count
            && rows.len() == types.len()
            && attr(data, "Count")?.parse::<usize>()? == object_count
            && attr(objects, "Count")?.parse::<usize>()? == object_count,
        "expected a single part with a body, sketch, pad and attached frame"
    );
    for (kind, count) in [("App::Origin", 2), ("App::Plane", 6), ("App::Line", 6)] {
        ensure!(
            types.values().filter(|v| **v == kind).count() == count,
            "unsupported layer objects"
        );
    }
    let by_name = |name: &str| {
        one(
            rows.iter()
                .copied()
                .filter(|n| n.attribute("name") == Some(name)),
            name,
        )
    };
    for name in types.keys() {
        by_name(name)?;
    }
    let get = |kind: &str| {
        one(
            rows.iter().copied().filter(|n| {
                n.attribute("name")
                    .and_then(|name| types.get(name))
                    .copied()
                    == Some(kind)
            }),
            kind,
        )
    };
    let part = get("App::Part")?;
    let body = get("PartDesign::Body")?;
    let sketch = get("Sketcher::SketchObject")?;
    let pad = get("PartDesign::Pad")?;
    let frame = get("PartDesign::CoordinateSystem")?;
    let sketch_name = attr(sketch, "name")?;
    let pad_name = attr(pad, "name")?;
    // Unknown pad properties can introduce a different extrusion semantics
    // (e.g. a draft angle) even with the same cached height.
    let pad_properties = child(pad, "Properties")?;
    let mut names = BTreeSet::new();
    for item in pad_properties
        .children()
        .filter(|n| n.has_tag_name("Property"))
    {
        let key = attr(item, "name")?;
        ensure!(
            matches!(
                key,
                "AddSubShape"
                    | "AllowMultiFace"
                    | "BaseFeature"
                    | "Direction"
                    | "ExpressionEngine"
                    | "Label"
                    | "Label2"
                    | "Length"
                    | "Length2"
                    | "Midplane"
                    | "Offset"
                    | "Placement"
                    | "Profile"
                    | "Refine"
                    | "Reversed"
                    | "Shape"
                    | "Type"
                    | "UpToFace"
                    | "UseCustomVector"
                    | "Visibility"
            ) || (modern && modern::pad_option(pad, key)?),
            "unsupported pad field {key}"
        );
        ensure!(names.insert(key), "duplicated pad field {key}");
    }
    ensure!(
        names.len() == if modern { 39 } else { 20 },
        "incomplete pad"
    );
    for (owner, expected) in [
        (part, [attr(body, "name")?, attr(frame, "name")?]),
        (body, [sketch_name, pad_name]),
    ] {
        let refs = prop(owner, "Group", "LinkList")?;
        let members = refs
            .children()
            .filter(|n| n.has_tag_name("Link"))
            .map(|link| attr(link, "value"))
            .collect::<Result<Vec<_>>>()?;
        ensure!(members == expected, "layer ownership mismatch");
    }
    for obj in [part, body, sketch, pad] {
        placement(obj, "Placement", 0.)?;
    }
    ensure!(
        value(body, "Tip", "Link")? == pad_name
            && value(body, "BaseFeature", "Link")?.is_empty()
            && value(pad, "BaseFeature", "Link")?.is_empty()
            && value(pad, "Profile", "LinkSub")? == sketch_name
            && attr(prop(pad, "Profile", "LinkSub")?, "count")? == "0"
            && value(pad, "Type", "Integer")? == "0"
            && value(pad, "UpToFace", "LinkSub")?.is_empty()
            && number(prop(pad, "Offset", "Float")?, "value")? == 0.,
        "unsupported pad profile or direction"
    );
    for flag in ["Midplane", "Reversed", "UseCustomVector", "Refine"] {
        ensure!(
            value(pad, flag, "Bool")? == "false",
            "unsupported pad option {flag}"
        );
    }
    let sketch_link = support(sketch, "Attacher::AttachEnginePlane", modern)?;
    let plane = attr(sketch_link, "obj")?;
    ensure!(
        types.get(plane) == Some(&"App::Plane")
            && attr(sketch_link, "sub")?.is_empty()
            && value(by_name(plane)?, "Role", "String")? == "XY_Plane"
            && value(sketch, "FullyConstrained", "Bool")? == "true"
            && attr(prop(sketch, "ExternalGeometry", "LinkSubList")?, "count")? == "0",
        "expected a constrained XY sketch"
    );
    placement(by_name(plane)?, "Placement", 0.)?;
    let length_value = prop(pad, "Length", "Float")?;
    ensure!(
        length_value.parent().and_then(|p| p.attribute("type")) == Some("App::PropertyLength"),
        "expected a length binding"
    );
    let length = number(length_value, "value")?;
    ensure!(length > 0. && length < 1e9, "invalid layer thickness");
    let expr = child(engine(pad)?, "Expression")?;
    let alias = attr(expr, "expression")?
        .strip_prefix(INPUT)
        .filter(|s| identifier(s))
        .context("expected a direct millimetre alias")?;
    ensure!(
        attr(expr, "path")? == "Length",
        "expected a linked pad length"
    );
    let frame_link = support(frame, "Attacher::AttachEngine3D", modern)?;
    let mut count = 0;
    for geom in prop(sketch, "Geometry", "GeometryList")?
        .children()
        .filter(|n| n.has_tag_name("Geometry"))
    {
        let mode = attr(
            child(child(geom, "GeoExtensions")?, "GeoExtension")?,
            "geometryModeFlags",
        )?;
        let flags = u32::from_str_radix(mode, 2)?;
        ensure!(matches!(flags, 0 | 2), "unsupported sketch mode");
        if flags == 0 && attr(geom, "type")? != "Part::GeomPoint" {
            count += 1;
        }
    }
    // The unrefined single extrusion has one side per active segment,
    // followed by its base and its top face, to which the frame is attached.
    ensure!(
        attr(frame_link, "obj")? == pad_name
            && attr(frame_link, "sub")? == format!("Face{}", count + 2),
        "unrecognized frame attachment"
    );
    let frame_pos = placement(frame, "Placement", length)?;
    let mut mapped_caches = Vec::new();
    let mut empty_caches = Vec::new();
    let shadow = if modern {
        modern::check_document(root, &types, by_name, part, body, sketch, plane)?;
        Some(FaceName::read(objects, sketch_name, frame_link, count + 2)?)
    } else {
        None
    };
    let mut cache = |obj, name, mapped| {
        if modern {
            modern::cache(obj, name, mapped, &mut mapped_caches)
        } else {
            part_cache_file(obj, name)
        }
    };
    let files = [
        cache(body, "Shape", true)?,
        cache(pad, "Shape", true)?,
        cache(pad, "AddSubShape", true)?,
        cache(frame, "Shape", false)?,
        cache(sketch, "Shape", true)?,
    ];
    if modern {
        empty_caches.push(cache(pad, "SuppressedShape", false)?.to_owned());
        empty_caches.push(cache(sketch, "InternalShape", false)?.to_owned());
        mapped_caches.push(modern::STRINGS.to_owned());
    }
    ensure!(
        files
            .iter()
            .copied()
            .chain(empty_caches.iter().map(String::as_str))
            .map(str::to_ascii_lowercase)
            .collect::<BTreeSet<_>>()
            .len()
            == files.len() + empty_caches.len(),
        "shared shape cache"
    );
    let mut layer = Layer {
        sketch: sketch_name.into(),
        pad: pad_name.into(),
        length,
        alias: alias.into(),
        caches: files[..3].iter().map(|s| s.to_string()).collect(),
        mapped_caches,
        empty_caches,
        shadow,
        frame_cache: files[3].into(),
        sketch_aliases: BTreeSet::new(),
        constraints: Vec::new(),
        fields: [
            length_value.attribute_node("value").unwrap().range_value(),
            frame_pos.attribute_node("Pz").unwrap().range_value(),
        ],
    };
    sketch_inputs(sketch, &mut layer)?;
    let n = |name: &str| root.descendants().filter(|n| n.has_tag_name(name)).count();
    ensure!(
        n("Expression") == layer.constraints.len() + 1
            && n("XLink") == 2
            && n("DocMap") == 2
            && n("Part") == files.len() + layer.empty_caches.len()
            && n("PropertyPlacement") == if modern { 23 } else { 19 }
            && root
                .descendants()
                .filter(|n| n.has_attribute("file"))
                .count()
                == 7 + layer.empty_caches.len() + layer.mapped_caches.len(),
        "unexpected external dependency or cached placement"
    );
    Ok(layer)
}

impl Layer {
    /// Check both the pad driver and all solved sketch dimensions against the
    /// supplied revision. A matching thickness alone cannot identify a sheet.
    pub fn verify_master(&self, values: &BTreeMap<String, f64>) -> Result<()> {
        ensure!(
            values.get(&self.alias) == Some(&self.length),
            "stale linked pad length for {}",
            self.alias
        );
        for (text, expected) in &self.constraints {
            equations::validate(text, *expected, values)
                .with_context(|| format!("in linked sketch {text}"))?;
        }
        Ok(())
    }

    pub fn rewrite(&self, xml: &str, next: f64) -> Result<String> {
        ensure!(*self == inspect(xml)?, "changed layer document");
        ensure!(next > 0. && next < 1e9, "invalid layer thickness");
        let mut result = xml.to_owned();
        if next != self.length {
            let mut spans = self.fields.clone();
            spans.sort_by_key(|s| std::cmp::Reverse(s.start));
            for field in spans {
                result.replace_range(field, &next.to_string());
            }
            ensure!(inspect(&result)?.length == next, "unverified layer height");
        }
        Ok(result)
    }

    // The attached coordinate system has its own OCCT plane cache. Its
    // location must move with the top face even though it has no solid.
    pub fn rewrite_frame(&self, bytes: &[u8], next: f64) -> Result<Vec<u8>> {
        ensure!(
            next > 0. && next < 1e9 && bytes.len() <= 4096,
            "invalid frame cache or thickness"
        );
        let text = std::str::from_utf8(bytes)?;
        let t = text.split_whitespace().collect::<Vec<_>>();
        let nums = |row: &[&str], expected: &[f64]| {
            row.iter()
                .zip(expected)
                .all(|(s, x)| s.parse::<f64>().is_ok_and(|v| v == *x))
        };
        ensure!(
            t.len() == 56
                && t[..8]
                    == [
                        "CASCADE",
                        "Topology",
                        "V1,",
                        "(c)",
                        "Matra-Datavision",
                        "Locations",
                        "1",
                        "1"
                    ]
                && nums(
                    &t[8..20],
                    &[1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., self.length]
                )
                && t[20..31]
                    == [
                        "Curve2ds",
                        "0",
                        "Curves",
                        "0",
                        "Polygon3D",
                        "0",
                        "PolygonOnTriangulations",
                        "0",
                        "Surfaces",
                        "1",
                        "1"
                    ]
                && nums(
                    &t[31..43],
                    &[0., 0., 0., 0., 0., 1., 1., 0., 0., 0., 1., 0.]
                )
                && t[43..49] == ["Triangulations", "0", "TShapes", "1", "Fa", "1"]
                && t[49].parse::<f64>()? == 1e-7
                && t[50..] == ["1", "0", "1111000", "*", "+1", "1"],
            "unsupported or stale coordinate-system cache"
        );
        let mut result = text.to_owned();
        if next != self.length {
            let end = text.split_once("Curve2ds").unwrap().0.trim_end().len();
            result.replace_range(end - t[19].len()..end, &next.to_string());
        }
        Ok(result.into_bytes())
    }
}
