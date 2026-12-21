//! Native preflight for a closed local mechanical dependency graph.
//! No TechDraw, GUI, embedded image, macro or file-link class reaches the host.
//! The isolated native parser is an additional, separate trust boundary.
use anyhow::{Context, Result, bail, ensure};
use roxmltree::{Document, Node};
use serde_json::{Value, json};
use std::{
    collections::{BTreeMap as Map, BTreeSet as Set},
    io::{Cursor, Read},
};

pub(super) type Entries = Map<String, Vec<u8>>;
type Item<'a> = Node<'a, 'a>;
pub(super) fn name(v: &str) -> bool {
    v.len() <= 128
        && v.starts_with(|c: char| c.is_ascii_alphabetic())
        && v.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
}
pub(super) fn listed(group: &str, value: &str) -> bool {
    group.split_ascii_whitespace().any(|x| x == value)
}
pub(super) fn attr<'a>(node: Item<'a>, key: &str) -> Result<&'a str> {
    node.attribute(key)
        .with_context(|| format!("missing {}.{key}", node.tag_name().name()))
}
pub(super) fn one<'a>(node: Item<'a>, tag: &str) -> Result<Item<'a>> {
    let mut q = node.children().filter(|c| c.has_tag_name(tag));
    let r = q.next().with_context(|| format!("missing {tag}"))?;
    ensure!(q.next().is_none(), "duplicate {tag}");
    Ok(r)
}
fn prop<'a>(node: Item<'a>, key: &str) -> Result<Item<'a>> {
    one(node, "Properties")?
        .children()
        .find(|c| c.has_tag_name("Property") && c.attribute("name") == Some(key))
        .with_context(|| format!("missing property {key}"))
}
pub(super) fn archive(data: &[u8]) -> Result<Entries> {
    ensure!(data.len() <= 128 << 20, "oversized archive");
    let mut z = zip::ZipArchive::new(Cursor::new(data))?;
    ensure!(
        z.len() <= 4096 && (z.comment().is_empty() || z.comment() == b"FreeCAD Document"),
        "oversized or annotated archive"
    );
    z.validate_header_consistency()?;
    let mut expanded = 0;
    let mut names = Set::new();
    let mut entries = Entries::new();
    for i in 0..z.len() {
        let m = z.by_index(i)?;
        let k = m.name()?.into_owned();
        let size = m.size();
        ensure!(
            m.is_file()
                && !m.is_symlink()
                && m.comment().is_empty()
                && size <= 32 << 20
                && names.insert(k.to_ascii_lowercase())
                && (k == "thumbnails/Thumbnail.png"
                    || (!k.is_empty()
                        && k.len() <= 210
                        && k.bytes()
                            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.'))
                        && !k.contains("..")
                        && !k.starts_with('.'))),
            "unsafe archive member"
        );
        expanded += size;
        ensure!(expanded <= 128 << 20, "oversized decompressed archive");
        let mut bytes = Vec::new();
        m.take(size + 1).read_to_end(&mut bytes)?;
        ensure!(bytes.len() as u64 == size, "invalid inflated size");
        entries.insert(k, bytes);
    }
    Ok(entries)
}

const CLASSES: &str = "App::Line App::Origin App::Part App::Plane App::Point App::Link PartDesign::Body PartDesign::Fillet PartDesign::Groove PartDesign::Hole PartDesign::Pad PartDesign::Pocket PartDesign::PolarPattern PartDesign::Revolution Sketcher::SketchObject Spreadsheet::Sheet";
const EXTENSIONS: &str = "App::GeoFeatureGroupExtension App::OriginGroupExtension App::LinkExtension App::SuppressibleExtension Part::AttachExtension Part::PreviewExtension Part::PolarPatternExtension";
const PROPERTY: &str = "Angle Bool BoolList Color Enumeration ExpressionEngine Float Integer IntegerConstraint Length Link LinkHidden LinkList LinkListHidden LinkSub LinkSubHidden LinkSubList Map Placement PlacementList Precision QuantityConstraint String UUID Vector VectorList XLink";

pub(super) fn model(data: &Entries) -> Result<Document<'_>> {
    let xml = std::str::from_utf8(data.get("Document.xml").context("missing document")?)?;
    ensure!(
        !xml.contains("<!DOCTYPE") && !xml.contains("<!ENTITY"),
        "unsupported XML declaration"
    );
    let tree = Document::parse(xml)?;
    let root = tree.root_element();
    ensure!(
        root.has_tag_name("Document")
            && attr(root, "SchemaVersion")? == "4"
            && attr(root, "FileVersion")? == "1",
        "unsupported FreeCAD version"
    );
    ensure!(
        !tree
            .descendants()
            .any(|n| n.is_pi() || (n.is_text() && !n.text().unwrap_or("").trim().is_empty())),
        "unexpected XML content"
    );
    Ok(tree)
}

pub(super) fn uuid(s: &str) -> bool {
    s.len() == 36
        && s.bytes().enumerate().all(|(i, b)| {
            if matches!(i, 8 | 13 | 18 | 23) {
                b == b'-'
            } else {
                b.is_ascii_hexdigit()
            }
        })
}

fn syntax(n: Item<'_>) -> Result<()> {
    let t = n.tag_name().name();
    let parent = n
        .parent_element()
        .map(|p| p.tag_name().name())
        .unwrap_or("root");
    let (parents, attributes) = match t {
        "Document" => (
            "root",
            "SchemaVersion ProgramVersion FileVersion StringHasher",
        ),
        "StringHasher" => ("Document", "saveall threshold count new"),
        "StringHasher2" => ("Document", "file"),
        "Objects" => ("Document", "Count Dependencies"),
        "ObjectData" => ("Document", "Count"),
        "Object" if parent == "Objects" => ("Objects", "type name id"),
        "Object" => ("ObjectData", "name Extensions"),
        "ObjectDeps" => ("Objects", "Name Count"),
        "Dep" => ("ObjectDeps", "Name"),
        "Extensions" => ("Object", "Count"),
        "Extension" => ("Extensions", "type name"),
        "Properties" => ("Document Object", "Count TransientCount"),
        "Property" | "_Property" => ("Properties", "name type status"),
        "LinkList" | "LinkSubList" | "Map" | "ConstraintList" | "CustomEnumList"
        | "ExpressionEngine" | "GeometryList" | "IntegerList" => ("Property", "count"),
        "FloatList" => ("Property", "file"),
        "I" => ("IntegerList", "v"),
        "Cells" => ("Property", "Count xlink"),
        "Cell" => ("Cells", "address content alias"),
        "XLinks" => ("Cells", "count"),
        "ColumnInfo" | "RowInfo" => ("Property", "Count"),
        "Column" => ("ColumnInfo", "name width"),
        "Expression" => ("ExpressionEngine", "path expression"),
        "Constrain" => (
            "ConstraintList",
            "Name Type Value First FirstPos Second SecondPos Third ThirdPos LabelDistance LabelPosition IsDriving IsInVirtualSpace IsActive MetaData IsVisible ElementIds ElementPositions Orientation",
        ),
        "Integer" => ("Property", "value CustomEnum"),
        "Bool" | "BoolList" | "Float" | "PropertyColor" | "String" | "Uuid" => {
            ("Property", "value")
        }
        "PropertyMaterial" => ("Property", "uuid"),
        "PropertyPlacement" => ("Property", "Px Py Pz Q0 Q1 Q2 Q3 A Ox Oy Oz"),
        "PropertyVector" => ("Property", "valueX valueY valueZ"),
        "Enum" => ("CustomEnumList", "value"),
        "Part" => ("Property", "ElementMap HasherIndex file"),
        "ElementMap" => ("Property", "new count"),
        "Element" => ("ElementMap", "key value"),
        "ElementMap2" | "PlacementList" | "VectorList" => ("Property", "file"),
        "Link" if parent == "LinkSubList" => ("LinkSubList", "obj sub shadow"),
        "Link" => ("Property LinkList", "value"),
        "LinkSub" => ("Property", "value count"),
        "Sub" => ("LinkSub", "value shadow"),
        "XLink" => ("Property", "file stamp name"),
        "Geometry" => ("GeometryList", "type id ref migrated"),
        "GeoExtensions" => ("Geometry", "count"),
        "GeoExtension" => (
            "GeoExtensions",
            "type id Ref Flags internalGeometryType geometryModeFlags geometryLayer",
        ),
        "ArcOfCircle" => (
            "Geometry",
            "CenterX CenterY CenterZ NormalX NormalY NormalZ AngleXU Radius StartAngle EndAngle",
        ),
        "Circle" => (
            "Geometry",
            "CenterX CenterY CenterZ NormalX NormalY NormalZ AngleXU Radius",
        ),
        "GeomPoint" => ("Geometry", "X Y Z"),
        "LineSegment" => ("Geometry", "StartX StartY StartZ EndX EndY EndZ"),
        "Construction" => ("Geometry", "value"),
        _ => bail!("unexpected element {t}"),
    };
    ensure!(
        listed(parents, parent) && n.tag_name().namespace().is_none(),
        "invalid {parent}/{t}"
    );
    for a in n.attributes() {
        let v = a.value();
        ensure!(
            a.namespace().is_none() && listed(attributes, a.name()) && v.len() <= 4096,
            "unexpected attribute {t}.{}",
            a.name()
        );
        if !matches!(t, "String" | "Cell" | "Expression" | "Document" | "Enum") {
            ensure!(
                !v.contains(['\\', '/', '\0']),
                "nonlocal attribute {t}.{}",
                a.name()
            );
        }
    }
    let child_count = || n.children().filter(Node::is_element).count();
    if listed("ColumnInfo RowInfo Extensions", t) {
        ensure!(
            attr(n, "Count")?.parse::<usize>()? == child_count(),
            "inconsistent list at {t}"
        );
    }
    for key in ["Ref", "ref", "shadow", "sub"] {
        if let Some(s) = n.attribute(key) {
            ensure!(
                s.bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b"#;:,._-".contains(&b))
                    && !s.contains(".."),
                "invalid subelement expression"
            );
        }
    }
    if let Some(count) = n.attribute("count").filter(|_| t != "StringHasher") {
        ensure!(
            count.parse::<usize>()? == child_count(),
            "wrong child count for {t}"
        );
    }
    match t {
        "Document" => {
            let version = attr(n, "ProgramVersion")?;
            ensure!(
                attr(n, "StringHasher")? == "1"
                    && version.len() <= 96
                    && version.starts_with(|c: char| c.is_ascii_digit())
                    && version
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b" ._+-()".contains(&b)),
                "unknown document options"
            );
        }
        "StringHasher" => ensure!(
            attr(n, "saveall")? == "0"
                && attr(n, "threshold")? == "0"
                && attr(n, "count")? == "0"
                && attr(n, "new")? == "1"
                && child_count() == 0,
            "unapproved string table mode"
        ),
        "Object" if parent == "Objects" => {
            ensure!(child_count() == 0, "unexpected declaration payload")
        }
        "Object" => {
            let extensions = n
                .children()
                .filter(|c| c.has_tag_name("Extensions"))
                .count();
            ensure!(
                extensions <= 1 && child_count() == 1 + extensions,
                "ambiguous object body"
            );
        }
        "Extension" => {
            let ty = attr(n, "type")?;
            ensure!(
                listed(EXTENSIONS, ty)
                    && ty
                        .split_once("::")
                        .is_some_and(|(_, k)| n.attribute("name") == Some(k)),
                "unsupported extension"
            );
        }
        "Properties" => {
            let mut keys = Set::new();
            let mut transient = 0;
            for p in n.children().filter(Node::is_element) {
                ensure!(keys.insert(attr(p, "name")?), "duplicate property");
                if p.has_tag_name("_Property") {
                    transient += 1;
                }
            }
            ensure!(
                attr(n, "Count")?.parse::<usize>()? == keys.len() - transient
                    && attr(n, "TransientCount")?.parse::<usize>()? == transient,
                "inconsistent property count"
            );
        }
        "Property" | "_Property" => {
            let key = attr(n, "name")?;
            let ty = attr(n, "type")?;
            if let Some(flags) = n.attribute("status") {
                flags.parse::<u64>().context("invalid property flags")?;
            }
            ensure!(
                name(key.trim_start_matches('_'))
                    && ((ty
                        .strip_prefix("App::Property")
                        .is_some_and(|s| listed(PROPERTY, s)))
                        || matches!(
                            ty,
                            "Materials::PropertyMaterial"
                                | "Part::PropertyGeometryList"
                                | "Part::PropertyPartShape"
                                | "Sketcher::PropertyConstraintList"
                        )
                        || matches!(
                            (key, ty),
                            ("cells", "Spreadsheet::PropertySheet")
                                | (
                                    "ExternalTypes" | "SuppressedIndices",
                                    "App::PropertyIntegerList"
                                )
                                | ("SpacingPattern" | "Spacings", "App::PropertyFloatList")
                                | ("columnWidths", "Spreadsheet::PropertyColumnWidths")
                                | ("rowHeights", "Spreadsheet::PropertyRowHeights")
                        )
                        || (ty == "App::PropertyFloatConstraint"
                            && key == "FuzzyTolerance"
                            && attr(one(n, "Float")?, "value")?.parse::<f64>()? == 0.)),
                "unsupported property {key} {ty}"
            );
            if t == "_Property" {
                ensure!(child_count() == 0, "transient property data");
            } else {
                strict_payload(n)?;
            }
            if key == "LinkExecute" {
                ensure!(
                    ty == "App::PropertyString" && attr(one(n, "String")?, "value")?.is_empty(),
                    "executable link"
                );
            }
        }
        "String" => {
            let p = n.parent_element().context("missing property")?;
            let k = attr(p, "name")?;
            let s = attr(n, "value")?;
            ensure!(
                attr(p, "type")? == "App::PropertyString"
                    && match k {
                        "LinkExecute" | "Type" => s.is_empty(),
                        "AttacherType" => s == "Attacher::AttachEnginePlane",
                        "LicenseURL" => s.is_empty()
                            || (s.starts_with("https://")
                                && s.bytes()
                                    .all(|b| b.is_ascii_alphanumeric() || b"/:._-".contains(&b))),
                        "Label" | "Label2" | "Id" | "CreatedBy" | "LastModifiedBy"
                        | "CreationDate" | "LastModifiedDate" | "License" | "Comment"
                        | "Company" | "Role" | "TipName" => s
                            .chars()
                            .all(|c| c.is_alphanumeric() || " :.,_+-()".contains(c)),
                        _ => false,
                    },
                "unsupported native text at {k}"
            );
        }
        "ExpressionEngine" => ensure!(
            n.parent_element().is_some_and(|p| p.attribute("type")
                == Some("App::PropertyExpressionEngine")
                && p.attribute("name") == Some("ExpressionEngine")),
            "unexpected expression engine"
        ),
        "Map" | "XLinks" => ensure!(child_count() == 0, "nonempty external mapping"),
        "Sub" => ensure!(
            attr(n, "value")?.is_empty() || name(attr(n, "value")?),
            "nonlocal subelement"
        ),
        "Element" => ensure!(
            attr(n, "key")? == "Dummy" && attr(n, "value")? == "Dummy",
            "unsupported inline element mapping"
        ),
        "Bool" | "Construction" => ensure!(
            matches!(attr(n, "value")?, "true" | "false" | "0" | "1"),
            "invalid boolean field"
        ),
        "Integer" => {
            attr(n, "value")?.parse::<i64>()?;
        }
        "Enum" => ensure!(
            attr(n, "value")?
                .chars()
                .all(|c| c.is_alphanumeric() || " .,-&()/+°".contains(c)),
            "unexpected enumeration data"
        ),
        "BoolList" => ensure!(attr(n, "value")?.is_empty(), "unsupported instancing"),
        "PropertyMaterial" => ensure!(uuid(attr(n, "uuid")?), "unresolved material identity"),
        "Uuid" => ensure!(uuid(attr(n, "value")?), "invalid identifier"),
        "Geometry" => ensure!(
            listed(
                "Part::GeomArcOfCircle Part::GeomCircle Part::GeomLineSegment Part::GeomPoint",
                attr(n, "type")?
            ),
            "unsupported curve"
        ),
        "GeoExtension" => ensure!(
            listed(
                "Sketcher::SketchGeometryExtension Sketcher::ExternalGeometryExtension",
                attr(n, "type")?
            ),
            "unsupported geometry extension"
        ),
        "Constrain" => constraint(n)?,
        "I" => ensure!(attr(n, "v")? == "0", "unreviewed external type"),
        "Float" => ensure!(
            attr(n, "value")?.parse::<f64>()?.is_finite(),
            "nonfinite property"
        ),
        "Circle" | "ArcOfCircle" | "LineSegment" | "GeomPoint" | "PropertyPlacement"
        | "PropertyVector" => {
            for a in n.attributes() {
                ensure!(a.value().parse::<f64>()?.is_finite(), "nonfinite geometry");
            }
        }
        _ => (),
    }
    Ok(())
}

fn constraint(n: Item<'_>) -> Result<()> {
    let kind = attr(n, "Type")?.parse::<u32>()?;
    let value = attr(n, "Value")?.parse::<f64>()?;
    ensure!(
        (1..=18).contains(&kind) && value.is_finite(),
        "unreviewed constraint"
    );
    let keys = [
        "MetaData",
        "IsVisible",
        "ElementIds",
        "ElementPositions",
        "Orientation",
    ];
    if keys.iter().any(|&k| n.has_attribute(k)) {
        ensure!(
            attr(n, "MetaData")?.is_empty() && attr(n, "IsVisible")? == "1",
            "unreviewed constraint metadata"
        );
        for (key, suffix) in [("ElementIds", ""), ("ElementPositions", "Pos")] {
            let fields = ["First", "Second", "Third"]
                .iter()
                .map(|s| attr(n, &format!("{s}{suffix}")))
                .collect::<Result<Vec<_>>>()?;
            ensure!(
                fields.join(" ") == attr(n, key)?,
                "inconsistent constraint selectors"
            );
        }
        let allowed = match (kind, attr(n, "Orientation")?) {
            (5, "1") => (value + std::f64::consts::FRAC_PI_2).abs() < 1e-12,
            (5, "2") => (value - std::f64::consts::FRAC_PI_2).abs() < 1e-12,
            (6, "2") => value > 0.0,
            (_, "0") => kind != 5,
            _ => false,
        };
        ensure!(allowed, "unsupported constraint orientation");
    }
    Ok(())
}
fn spacing(owner: Item<'_>, n: Item<'_>, file: &str, data: &[u8]) -> Result<()> {
    let field = n
        .parent_element()
        .and_then(|p| p.attribute("name"))
        .context("no pattern field")?;
    let suffix = file
        .strip_prefix(field)
        .context("misbound pattern stream")?;
    ensure!(
        suffix.is_empty() || (suffix.parse::<u32>()? > 0 && !suffix.starts_with('0')),
        "unsupported pattern stream name"
    );
    let elements = usize::try_from(u32::from_le_bytes(
        data.get(..4).context("empty pattern stream")?.try_into()?,
    ))?;
    let total = attr(one(prop(owner, "Occurrences")?, "Integer")?, "value")?.parse::<usize>()?;
    let (len, value) = match field {
        "SpacingPattern" => (1, 0f64),
        "Spacings" => (total.checked_sub(1).context("empty polar pattern")?, -1f64),
        _ => bail!("unrecognized angular list"),
    };
    ensure!(
        (2..=10000).contains(&total)
            && elements == len
            && data.len() == 4 + 8 * len
            && data[4..].chunks_exact(8).all(|v| v == value.to_le_bytes()),
        "nondefault polar spacing"
    );
    Ok(())
}

fn decimal(s: &str) -> Result<f64> {
    ensure!(
        !s.is_empty() && s.len() <= 32 && s.bytes().all(|c| c.is_ascii_digit() || c == b'.'),
        "nonliteral scalar"
    );
    let v = s.parse::<f64>()?;
    ensure!(v > 0. && v < 1e6, "invalid literal dimension");
    Ok(v)
}

type Aliases<'a> = Map<&'a str, (&'a str, Set<&'a str>)>;
fn sheet<'a>(obj: Item<'a>, key: &'a str, known: &mut Aliases<'a>) -> Result<Value> {
    let label = attr(one(prop(obj, "Label")?, "String")?, "value")?;
    ensure!(label.split(' ').all(name), "unsupported sheet label");
    let mut addresses = Set::new();
    let mut aliases = Set::new();
    let mut independent = Map::new();
    let cells = one(prop(obj, "cells")?, "Cells")?;
    ensure!(
        attr(cells, "xlink")? == "1" && attr(one(cells, "XLinks")?, "count")? == "0",
        "linked spreadsheet"
    );
    for c in cells.children().filter(|c| c.has_tag_name("Cell")) {
        let addr = attr(c, "address")?;
        let r = addr.trim_start_matches(|ch: char| ch.is_ascii_uppercase());
        ensure!(
            (1..=3).contains(&(addr.len() - r.len()))
                && !r.starts_with('0')
                && r.bytes().all(|b| b.is_ascii_digit())
                && r.parse::<u32>()? <= 100000
                && addresses.insert(addr),
            "invalid cell"
        );
        let value = attr(c, "content")?;
        if let Some(s) = value.strip_prefix('\'') {
            ensure!(
                c.attribute("alias").is_none()
                    && !s.is_empty()
                    && s.bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b" -_".contains(&b)),
                "nonliteral heading"
            );
            continue;
        }
        let (number, unit) = value
            .strip_prefix('=')
            .and_then(|v| v.split_once(' '))
            .context("nonliteral spreadsheet value")?;
        ensure!(matches!(unit, "mm" | "deg"), "unsupported unit");
        let number = decimal(number)?;
        if let Some(alias) = c.attribute("alias") {
            ensure!(
                name(alias) && aliases.insert(alias),
                "ambiguous sheet alias"
            );
            independent.insert(addr, json!({"unit":unit,"value":number,"alias":alias}));
        }
    }
    ensure!(
        !independent.is_empty()
            && addresses.len() <= 512
            && addresses.len() == attr(cells, "Count")?.parse::<usize>()?
            && known.insert(label, (key, aliases)).is_none(),
        "ambiguous or sparse cell data"
    );
    Ok(json!(independent))
}

fn formula(t: &str, sheets: &Aliases<'_>, deps: &[&str]) -> Result<()> {
    ensure!(t.len() <= 1024, "large expression");
    for term in t
        .strip_prefix('-')
        .unwrap_or(t)
        .split(" + ")
        .flat_map(|f| f.split(" - "))
    {
        let token = term.strip_suffix(" / 2").unwrap_or(term);
        if let Some(value) = token.strip_suffix(" mm") {
            decimal(value)?;
            continue;
        }
        let (label, alias) = token
            .strip_prefix("<<")
            .and_then(|s| s.split_once(">>."))
            .context("unreviewed expression token")?;
        let (owner, words) = sheets.get(label).context("foreign sheet")?;
        ensure!(
            words.contains(alias) && deps.contains(owner),
            "unresolved spreadsheet reference"
        );
    }
    Ok(())
}

fn cache(owner: &str, n: Item<'_>, file: &str, bytes: &[u8]) -> Result<()> {
    let tag = n.tag_name().name();
    let field = n
        .parent_element()
        .and_then(|p| p.attribute("name"))
        .unwrap_or("");
    let valid = match tag {
        "Part" => {
            file == format!("{owner}.{field}.brp")
                && (bytes.is_empty()
                    || bytes.is_ascii()
                        && bytes.trim_ascii_start().starts_with(b"CASCADE Topology "))
        }
        "ElementMap2" => {
            file == format!("{owner}.{field}.Map.txt")
                && bytes.is_ascii()
                && bytes.trim_ascii_start().starts_with(b"BeginElementMap v1")
        }
        "StringHasher2" => {
            file == "StringHasher.Table.txt"
                && bytes.is_ascii()
                && bytes
                    .trim_ascii_start()
                    .starts_with(b"StringTableStart v1 ")
        }
        "PlacementList" | "VectorList" => {
            matches!(
                (tag, field),
                ("PlacementList", "PlacementList") | ("VectorList", "ScaleList")
            ) && file == field
                && bytes == [0; 4]
        }
        _ => false,
    };
    ensure!(
        valid,
        "unsupported {tag} binding at {owner}.{field} for {file}"
    );
    if !bytes.is_empty() && matches!(tag, "Part" | "ElementMap2" | "StringHasher2") {
        cache_syntax(tag, bytes).with_context(|| format!("checking cache envelope {file}"))?;
    }
    Ok(())
}

/// Check the container and lexical bounds only. Hidden shape semantics,
/// topology and geometric equality require independent host measurements.
fn cache_syntax(tag: &str, bytes: &[u8]) -> Result<()> {
    let punctuation: &[u8] = match tag {
        "Part" => b"\n\r ()*+,-.",
        "ElementMap2" => b"\n\r #$,-.:;_",
        "StringHasher2" => b"\n\r #(),-.:;_|",
        _ => bail!("unsupported cache type"),
    };
    ensure!(
        bytes
            .iter()
            .all(|b| b.is_ascii_alphanumeric() || punctuation.contains(b)),
        "nonlocal or binary cache payload"
    );
    let text = std::str::from_utf8(bytes)?.trim();
    ensure!(
        text.lines().all(|line| line.len() <= 65536),
        "oversized cache line"
    );
    let mut lines = text.lines();
    let first = lines.next().context("empty cache")?;
    match tag {
        "Part" => {
            ensure!(
                first == "CASCADE Topology V1, (c) Matra-Datavision",
                "unreviewed native topology version"
            );
            let mut sections = [
                "Locations",
                "Curve2ds",
                "Curves",
                "Polygon3D",
                "PolygonOnTriangulations",
                "Surfaces",
                "Triangulations",
                "TShapes",
            ]
            .into_iter();
            let mut records = 0;
            let mut count = None;
            for line in lines.filter(|s| s.starts_with(|c: char| c.is_ascii_alphabetic())) {
                let mut fields = line.split_ascii_whitespace();
                let key = fields.next().context("missing section")?;
                if listed("Ve Ed Wi Fa Sh So Co", key) {
                    ensure!(
                        count.is_some() && fields.next().is_none(),
                        "unsupported shape syntax"
                    );
                    records += 1;
                } else {
                    let n = fields.next().context("missing count")?.parse::<usize>()?;
                    ensure!(
                        sections.next() == Some(key)
                            && n <= bytes.len().min(1_000_000)
                            && fields.next().is_none(),
                        "unsupported native section {key}"
                    );
                    if key == "TShapes" {
                        count = Some(n);
                    }
                }
            }
            ensure!(
                count == Some(records) && records > 0,
                "inconsistent shape record count"
            );
        }
        "ElementMap2" => ensure!(
            first == "BeginElementMap v1" && lines.next_back() == Some("EndMap"),
            "incomplete element map"
        ),
        "StringHasher2" => {
            let n = first
                .strip_prefix("StringTableStart v1 ")
                .context("invalid string table")?
                .parse::<usize>()?;
            ensure!(
                n <= 1_000_000 && n == lines.count(),
                "inconsistent string table count"
            );
        }
        _ => unreachable!(),
    }
    Ok(())
}

/// A valid map of names to bytes is insufficient. Restore consumes streams in
/// document order. Check both physical and central-directory ordering.
fn stream_order(data: &[u8], root: Item<'_>) -> Result<()> {
    let mut z = zip::ZipArchive::new(Cursor::new(data))?;
    let mut previous = None;
    let expected = std::iter::once("Document.xml").chain(
        root.descendants()
            .filter_map(|n| n.attribute("file"))
            .filter(|s| !s.is_empty()),
    );
    let mut count = 0;
    for (i, name) in expected.enumerate() {
        let m = z.by_index(i)?;
        ensure!(
            m.name()? == name && previous.is_none_or(|offset| offset < m.header_start()),
            "native stream order mismatch at member {i}"
        );
        previous = Some(m.header_start());
        count += 1;
    }
    ensure!(count == z.len(), "native stream count mismatch");
    Ok(())
}

/// Only isolated, drawing-free documents enter this function. Every byte stream
/// outside Document.xml must belong to a retained mechanical property.
pub fn inspect_archive(data: &[u8], linked: bool) -> Result<Value> {
    ensure!(
        !linked,
        "an isolated mechanical graph cannot have linked documents"
    );
    let entries = archive(data)?;
    let tree = model(&entries)?;
    let root = tree.root_element();
    let objs = one(root, "Objects")?;
    let records = one(root, "ObjectData")?;
    one(root, "Properties")?;
    one(root, "StringHasher")?;
    one(root, "StringHasher2")?;
    let mut kinds = Map::new();
    let mut ids = Set::new();
    let mut objects = Map::new();
    let mut identity = Map::new();
    let mut deps = Map::new();
    let mut sheets = Map::new();
    let mut cells = Map::new();
    let mut used = Set::from(["Document.xml"]);
    let mut empty = vec![];
    let mut caches = 0;
    let mut local_links = 0;
    let mut expressions = 0;
    let mut targets = Set::new();
    for o in objs.children().filter(|n| n.has_tag_name("Object")) {
        let id = attr(o, "id")?.parse::<u64>()?;
        let k = attr(o, "name")?;
        let ty = attr(o, "type")?;
        ensure!(
            id > 0
                && ids.insert(id)
                && name(k)
                && listed(CLASSES, ty)
                && kinds.insert(k, ty).is_none(),
            "unexpected, duplicate or unsupported object {ty}"
        );
        identity.insert(k, json!({"class":ty,"id":id}));
    }
    ensure!(
        kinds.len() <= 1024
            && kinds.len() == attr(objs, "Count")?.parse::<usize>()?
            && attr(objs, "Dependencies")? == "1"
            && kinds.values().any(|k| *k == "PartDesign::Hole"),
        "invalid declaration table"
    );
    for o in objs.children().filter(|n| n.has_tag_name("ObjectDeps")) {
        let owner = attr(o, "Name")?;
        let mut links = Vec::new();
        for e in o.children().filter(Node::is_element) {
            let dep = attr(e, "Name")?;
            ensure!(
                e.has_tag_name("Dep") && kinds.contains_key(dep) && dep != owner,
                "missing or self-referential dependency"
            );
            links.push(dep);
        }
        links.sort_unstable();
        ensure!(
            kinds.contains_key(owner)
                && links.len() == attr(o, "Count")?.parse::<usize>()?
                && deps.insert(owner, links).is_none(),
            "ambiguous dependencies at {owner}"
        );
    }
    ensure!(deps.len() == kinds.len(), "missing dependency set");
    for o in records.children().filter(Node::is_element) {
        let key = attr(o, "name")?;
        ensure!(
            o.has_tag_name("Object") && kinds.contains_key(key) && objects.insert(key, o).is_none(),
            "unresolved object data"
        );
        let label = attr(one(prop(o, "Label")?, "String")?, "value")?;
        identity.get_mut(key).context("missing owner")?["label"] = json!(label);
        if kinds[key] == "App::Link" {
            ensure!(
                attr(one(prop(o, "LinkExecute")?, "String")?, "value")?.is_empty(),
                "unreviewed link callback"
            );
        }
        if kinds[key] == "Spreadsheet::Sheet" {
            cells.insert(key, sheet(o, key, &mut sheets)?);
        }
    }
    ensure!(
        !sheets.is_empty()
            && objects.len() == kinds.len()
            && objects.len() == attr(records, "Count")?.parse::<usize>()?,
        "incomplete object table"
    );
    for label in sheets.keys() {
        let count = objects
            .values()
            .filter(|&&o| {
                prop(o, "Label")
                    .and_then(|p| one(p, "String"))
                    .is_ok_and(|s| s.attribute("value") == Some(*label))
            })
            .count();
        ensure!(count == 1, "ambiguous spreadsheet label");
    }
    for n in tree.descendants().filter(Node::is_element) {
        syntax(n)?;
        let owner = n
            .ancestors()
            .find(|o| o.has_tag_name("Object"))
            .and_then(|o| o.attribute("name"))
            .unwrap_or("");
        let t = n.tag_name().name();
        if let Some(reference) = n
            .attribute("Ref")
            .or_else(|| n.attribute("ref"))
            .filter(|s| !s.is_empty())
        {
            let (object, sub) = reference
                .split_once('.')
                .context("incomplete external geometry binding")?;
            ensure!(
                kinds.contains_key(object)
                    && sub.starts_with(";#")
                    && deps.get(owner).is_some_and(|v| v.contains(&object)),
                "foreign reference"
            );
        }
        match t {
            "Extension" if n.attribute("name") == Some("PolarPatternExtension") => ensure!(
                kinds.get(owner) == Some(&"PartDesign::PolarPattern"),
                "misplaced pattern extension"
            ),
            "IntegerList" => {
                let key = n.parent_element().and_then(|p| p.attribute("name"));
                ensure!(
                    matches!(
                        (key, kinds.get(owner).copied(), attr(n, "count")?),
                        (Some("ExternalTypes"), Some("Sketcher::SketchObject"), "1")
                            | (
                                Some("SuppressedIndices"),
                                Some("PartDesign::PolarPattern"),
                                "0"
                            )
                    ),
                    "unverified integer list"
                );
            }
            "FloatList" => {
                ensure!(
                    kinds.get(owner) == Some(&"PartDesign::PolarPattern"),
                    "misplaced polar spacing"
                );
                let file = attr(n, "file")?;
                ensure!(used.insert(file), "duplicate spacing stream");
                spacing(
                    objects[owner],
                    n,
                    file,
                    entries.get(file).context("missing angular list")?,
                )?;
            }
            "Part" | "ElementMap2" | "StringHasher2" | "PlacementList" | "VectorList" => {
                let file = attr(n, "file")?;
                let data = entries.get(file).context("missing part cache")?;
                ensure!(used.insert(file), "duplicate part cache");
                cache(owner, n, file, data)?;
                if t == "Part" {
                    if data.is_empty() {
                        empty.push(file);
                    } else {
                        caches += 1;
                    }
                }
            }
            "Cells" => ensure!(
                kinds.get(owner) == Some(&"Spreadsheet::Sheet")
                    && one(prop(objects[owner], "cells")?, "Cells")? == n
                    && n.parent_element().is_some_and(|p| p.attribute("type")
                        == Some("Spreadsheet::PropertySheet")
                        && p.attribute("name") == Some("cells")),
                "unknown spreadsheet owner"
            ),
            "Link" | "LinkSub" => {
                let target = n
                    .attribute("value")
                    .or_else(|| n.attribute("obj"))
                    .context("missing target")?;
                ensure!(
                    target.is_empty() || kinds.contains_key(target),
                    "nonlocal target"
                );
            }
            "XLink" => {
                let target = attr(n, "name")?;
                let field = n
                    .parent_element()
                    .and_then(|p| p.attribute("name"))
                    .context("missing link owner")?;
                ensure!(
                    attr(n, "file")?.is_empty()
                        && attr(n, "stamp")?.is_empty()
                        && kinds.get(owner) == Some(&"App::Link")
                        && ((field == "LinkedObject"
                            && kinds.get(target) == Some(&"PartDesign::Body")
                            && deps[owner].contains(&target))
                            || (field == "LinkCopyOnChangeSource" && target.is_empty())),
                    "foreign object link"
                );
                if !target.is_empty() {
                    local_links += 1;
                }
            }
            "Expression" => {
                let class = kinds.get(owner).context("unknown expression owner")?;
                let path = attr(n, "path")?;
                let target = match *class {
                    "Sketcher::SketchObject" => {
                        let index = path
                            .strip_prefix("Constraints[")
                            .and_then(|s| s.strip_suffix(']'))
                            .context("unsupported sketch target")?;
                        let constraint =
                            one(prop(objects[owner], "Constraints")?, "ConstraintList")?
                                .children()
                                .filter(|c| c.has_tag_name("Constrain"))
                                .nth(index.parse()?)
                                .context("missing sketch expression target")?;
                        attr(constraint, "IsDriving")? == "1"
                            && attr(constraint, "IsActive")? == "1"
                    }
                    "PartDesign::Hole" => path == "Depth",
                    "PartDesign::Pad" | "PartDesign::Pocket" => path == "Length",
                    "PartDesign::Body" | "App::Link" => path == ".Placement.Base.z",
                    _ => false,
                };
                ensure!(
                    target && targets.insert((owner, path)),
                    "unsupported or repeated expression target"
                );
                formula(attr(n, "expression")?, &sheets, &deps[owner])?;
                expressions += 1;
            }
            _ => (),
        }
    }
    ensure!(
        used.len() == entries.len() && expressions > 0 && caches > 0,
        "unreviewed payload or missing solid graph"
    );
    check_dependencies(&kinds, &objects, &deps, &sheets)?;
    let generated = origin_points(&kinds, &objects, &deps, &identity)?;
    stream_order(data, root)?;
    let edges: usize = deps.values().map(Vec::len).sum();
    Ok(
        json!({"objects":kinds.len(),"invalid":0,"touched":0,"caches":caches,"empty_caches":empty,"master_links":0,"local_links":local_links,
        "expressions":expressions,"recorded_dependencies":edges,"drill_profile":true,"literal_cells":cells,"object_identity":identity,"dependencies":deps,"generated_origin_points":generated}),
    )
}
fn strict_payload(p: Item<'_>) -> Result<()> {
    if p.has_tag_name("_Property") {
        return Ok(());
    }
    let ty = attr(p, "type")?;
    let tags = p
        .children()
        .filter(Node::is_element)
        .map(|t| t.tag_name().name())
        .collect::<Vec<_>>();
    let ok = match ty {
        "App::PropertyAngle"
        | "App::PropertyFloat"
        | "App::PropertyLength"
        | "App::PropertyPrecision"
        | "App::PropertyQuantityConstraint"
        | "App::PropertyFloatConstraint" => tags == ["Float"],
        "App::PropertyBool" => tags == ["Bool"],
        "App::PropertyBoolList" => tags == ["BoolList"],
        "App::PropertyIntegerList" => tags == ["IntegerList"],
        "App::PropertyFloatList" => tags == ["FloatList"],
        "App::PropertyColor" => tags == ["PropertyColor"],
        "App::PropertyEnumeration" => tags == ["Integer"] || tags == ["Integer", "CustomEnumList"],
        "App::PropertyExpressionEngine" => tags == ["ExpressionEngine"],
        "App::PropertyInteger" | "App::PropertyIntegerConstraint" => tags == ["Integer"],
        "App::PropertyLink" => tags == ["Link"],
        "App::PropertyLinkList" | "App::PropertyLinkListHidden" => tags == ["LinkList"],
        "App::PropertyLinkSub" | "App::PropertyLinkSubHidden" => tags == ["LinkSub"],
        "App::PropertyLinkSubList" => tags == ["LinkSubList"],
        "App::PropertyMap" => tags == ["Map"],
        "App::PropertyPlacement" => tags == ["PropertyPlacement"],
        "App::PropertyPlacementList" => tags == ["PlacementList"],
        "App::PropertyString" => tags == ["String"],
        "App::PropertyUUID" => tags == ["Uuid"],
        "App::PropertyVector" => tags == ["PropertyVector"],
        "App::PropertyVectorList" => tags == ["VectorList"],
        "App::PropertyXLink" => tags == ["XLink"],
        "Materials::PropertyMaterial" => tags == ["PropertyMaterial"],
        "Part::PropertyGeometryList" => tags == ["GeometryList"],
        "Part::PropertyPartShape" => {
            tags == ["Part", "ElementMap"] || tags == ["Part", "ElementMap", "ElementMap2"]
        }
        "Sketcher::PropertyConstraintList" => tags == ["ConstraintList"],
        "Spreadsheet::PropertyColumnWidths" => tags == ["ColumnInfo"],
        "Spreadsheet::PropertyRowHeights" => tags == ["RowInfo"],
        "Spreadsheet::PropertySheet" => tags == ["Cells"],
        _ => false,
    };
    ensure!(
        ok,
        "unverified native property payload {} ({ty}) = {tags:?}",
        attr(p, "name")?
    );
    Ok(())
}
/// Cross-check the dependency multiset independently of the declaration table.
/// A Body owns its features. Transient _Body properties add a reciprocal
/// ownership edge that does not participate in the forward solve.
fn check_dependencies<'a>(
    kinds: &Map<&'a str, &'a str>,
    objects: &Map<&'a str, Item<'a>>,
    deps: &Map<&'a str, Vec<&'a str>>,
    sheets: &Aliases<'a>,
) -> Result<()> {
    let mut parent = Map::new();
    for (&name, &obj) in objects {
        if kinds[name] != "PartDesign::Body" {
            continue;
        }
        let group = one(prop(obj, "Group")?, "LinkList")?;
        for link in group.children().filter(Node::is_element) {
            let child = attr(link, "value")?;
            ensure!(
                parent.insert(child, name).is_none(),
                "multiple native body owners for {child}"
            );
        }
    }
    let mut waiting = Map::<&str, Vec<&str>>::new();
    let mut needed = Map::new();
    let mut ready = Vec::new();
    for (&name, &obj) in objects {
        let mut local = Vec::new();
        let mut inverse = None;
        let mut sheets_seen = Set::new();
        let mut refs = Vec::new();
        let mut shadows = Vec::new();
        for p in one(obj, "Properties")?.children().filter(Node::is_element) {
            if attr(p, "name")? == "_Body" {
                ensure!(
                    p.has_tag_name("_Property")
                        && attr(p, "type")? == "App::PropertyLinkHidden"
                        && kinds[name].starts_with("PartDesign::")
                        && kinds[name] != "PartDesign::Body",
                    "invalid owner role"
                );
                inverse = Some(*parent.get(name).context("missing native body owner")?);
            }
            for n in p.descendants().skip(1).filter(Node::is_element) {
                if let Some(shadow) = n.attribute("shadow").filter(|s| !s.is_empty()) {
                    let key = n
                        .attribute("sub")
                        .or_else(|| n.attribute("value"))
                        .context("missing element name")?;
                    let (stable, sub) = shadow
                        .rsplit_once('.')
                        .context("incomplete topology shadow")?;
                    ensure!(
                        stable.starts_with(';') && !key.is_empty() && key == sub,
                        "inconsistent native shadow on {name}"
                    );
                    if p.attribute("name") == Some("ExternalGeometry") {
                        shadows.push((attr(n, "obj")?, stable));
                    }
                }
                match n.tag_name().name() {
                    "Link" | "LinkSub" | "XLink" => {
                        let target = n
                            .attribute("value")
                            .or_else(|| n.attribute("obj"))
                            .or_else(|| n.attribute("name"))
                            .context("missing local target")?;
                        if !target.is_empty() {
                            local.push(target);
                        }
                    }
                    "Expression" => {
                        for token in attr(n, "expression")?.split("<<").skip(1) {
                            let label = token.split_once(">>.").context("missing sheet alias")?.0;
                            sheets_seen.insert(sheets.get(label).context("unknown sheet")?.0);
                        }
                    }
                    "GeoExtension" | "Geometry" => {
                        if let Some(s) = n
                            .attribute("Ref")
                            .or_else(|| n.attribute("ref"))
                            .filter(|s| !s.is_empty())
                        {
                            ensure!(
                                p.attribute("name") == Some("ExternalGeo")
                                    && kinds[name] == "Sketcher::SketchObject",
                                "unapproved geometry reference"
                            );
                            if n.has_tag_name("Geometry") {
                                let extensions = one(n, "GeoExtensions")?;
                                ensure!(
                                    extensions
                                        .children()
                                        .filter(|x| x.attribute("Ref") == Some(s))
                                        .count()
                                        == 1,
                                    "missing persistent sketch reference"
                                );
                                refs.push(s.split_once('.').context("invalid reference")?);
                            } else {
                                ensure!(
                                    n.attribute("type")
                                        == Some("Sketcher::ExternalGeometryExtension")
                                        && n.parent_element()
                                            .and_then(|q| q.parent_element())
                                            .and_then(|q| q.attribute("ref"))
                                            == Some(s),
                                    "changed external geometry binding"
                                );
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        ensure!(refs == shadows, "unlinked external geometry at {name}");
        ensure!(
            inverse.is_some()
                == (kinds[name].starts_with("PartDesign::") && kinds[name] != "PartDesign::Body"),
            "missing body backreference"
        );
        // The expression engine records both ordinary and label dependencies.
        // This profile accepts only label-addressed local sheets.
        for target in sheets_seen {
            local.extend([target, target]);
        }
        if local.is_empty() {
            ready.push(name);
        }
        needed.insert(name, local.len());
        for &target in &local {
            waiting.entry(target).or_default().push(name);
        }
        local.extend(inverse);
        local.sort_unstable();
        ensure!(
            local == deps[name],
            "inconsistent native dependency inventory at {name}"
        );
    }
    let mut visited = 0;
    while let Some(node) = ready.pop() {
        visited += 1;
        for owner in waiting.remove(node).unwrap_or_default() {
            let count = needed.get_mut(owner).context("unknown solve owner")?;
            *count = count.checked_sub(1).context("duplicate solve edge")?;
            if *count == 0 {
                ready.push(owner);
            }
        }
    }
    ensure!(visited == objects.len(), "circular native dependency");
    Ok(())
}

/// Only one inert generated datum point may be owned per local origin.
/// Host-created points cannot participate in another feature's dependencies.
fn origin_points<'a>(
    classes: &Map<&'a str, &'a str>,
    objects: &Map<&'a str, Item<'a>>,
    deps: &Map<&'a str, Vec<&'a str>>,
    identities: &Map<&'a str, Value>,
) -> Result<Value> {
    let points = classes
        .iter()
        .filter_map(|(&n, &ty)| (ty == "App::Point").then_some(n))
        .collect::<Set<_>>();
    let mut proof = Map::new();
    if !points.is_empty() {
        for (&owner, &obj) in objects {
            let links = deps[owner]
                .iter()
                .filter(|k| points.contains(**k))
                .collect::<Vec<_>>();
            if classes[owner] != "App::Origin" {
                ensure!(links.is_empty(), "datum point referenced by {owner}");
                continue;
            }
            ensure!(links.len() == 1, "ambiguous origin point ownership");
            let features = one(prop(obj, "OriginFeatures")?, "LinkList")?;
            let axes = features
                .children()
                .filter(Node::is_element)
                .map(|n| attr(n, "value"))
                .collect::<Result<Vec<_>>>()?;
            ensure!(
                axes.len() == 7 && axes[6] == *links[0] && deps[owner].len() == 7,
                "unsupported origin schema"
            );
            for (target, role) in axes.iter().zip([
                "X_Axis", "Y_Axis", "Z_Axis", "XY_Plane", "XZ_Plane", "YZ_Plane",
            ]) {
                let class = if role.ends_with("_Axis") {
                    "App::Line"
                } else {
                    "App::Plane"
                };
                ensure!(
                    classes[*target] == class
                        && attr(one(prop(objects[*target], "Role")?, "String")?, "value")? == role,
                    "changed origin axis or plane"
                );
            }
            let key = axes[6];
            let p = objects[key];
            check_point(key, p)?;
            ensure!(proof.insert(key,json!({"origin":owner,"class":"App::Point","id":identities[key]["id"],"label":identities[key]["label"],"role":"Origin"})).is_none(),"ambiguous datum owner");
        }
        ensure!(proof.len() == points.len(), "unowned datum point");
    }
    Ok(json!({"count":proof.len(),"points":proof}))
}

fn check_point(key: &str, point: Item<'_>) -> Result<()> {
    ensure!(
        key.strip_prefix("Origin")
            .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
            && !point.has_attribute("Extensions")
            && point.children().filter(Node::is_element).count() == 1,
        "not a native origin point"
    );
    let props = one(point, "Properties")?;
    ensure!(
        attr(props, "Count")? == "6" && attr(props, "TransientCount")? == "1",
        "unexpected origin properties"
    );
    let expected = [
        ("_ElementMapVersion", "App::PropertyString", "234881024"),
        (
            "ExpressionEngine",
            "App::PropertyExpressionEngine",
            "67108864",
        ),
        ("Label", "App::PropertyString", "134217728"),
        ("Label2", "App::PropertyString", "67108992"),
        ("Placement", "App::PropertyPlacement", "8388616"),
        ("Role", "App::PropertyString", "16777224"),
        ("Visibility", "App::PropertyBool", "648"),
    ];
    for (name, ty, flags) in expected {
        let p = props
            .children()
            .find(|c| c.attribute("name") == Some(name))
            .context("missing datum property")?;
        ensure!(
            p.has_tag_name(if name.starts_with('_') {
                "_Property"
            } else {
                "Property"
            }) && attr(p, "type")? == ty
                && attr(p, "status")? == flags,
            "non-native datum property at {key}.{name}"
        );
    }
    for (name, expected) in [
        ("Label", "Origin-Point"),
        ("Label2", ""),
        ("Role", "Origin"),
    ] {
        ensure!(
            attr(one(prop(point, name)?, "String")?, "value")? == expected,
            "unexpected origin text at {key}.{name}"
        );
    }
    ensure!(
        attr(one(prop(point, "Visibility")?, "Bool")?, "value")? == "true"
            && attr(
                one(prop(point, "ExpressionEngine")?, "ExpressionEngine")?,
                "count"
            )? == "0",
        "changed origin visibility or expression"
    );
    let placement = one(prop(point, "Placement")?, "PropertyPlacement")?;
    for name in [
        "Px", "Py", "Pz", "Q0", "Q1", "Q2", "Q3", "A", "Ox", "Oy", "Oz",
    ] {
        let expected = if matches!(name, "Q3" | "Oz") {
            1.0
        } else {
            0.0
        };
        ensure!(
            attr(placement, name)?.parse::<f64>()? == expected,
            "moved native datum {key}"
        );
    }
    Ok(())
}
