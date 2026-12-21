//! Exempt a dependency from invalidation only after checking every imported
//! expression against unchanged, independent lengths and its saved value.
//! This check concerns dependency invalidation only. The geometry stays opaque.
use super::{
    Pose,
    layers::linked_to,
    xml::{attr, child, identifier, number, property},
};
use crate::{
    compiler::profile::{validate, verify_sheet},
    freecad,
};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::{Document, Node};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::Cursor,
};
use zip::ZipArchive;

type Item<'a> = Node<'a, 'a>;
type Lengths = BTreeMap<String, f64>;
type Scalars = BTreeMap<String, String>;
const INPUT: &str = "<<master>>#<<inputs>>.";

/// The caller supplies only checked mm aliases from this master, excluding
/// edited inputs and the transitive closure of their dependents.
pub(super) fn unaffected(
    path: &str,
    bytes: &[u8],
    master: &str,
    master_bytes: &[u8],
    untouched: &Lengths,
) -> bool {
    linked_to(path, master) && prove(bytes, master_bytes, untouched).is_ok()
}

pub(super) fn check_sheet(master: &[u8], lengths: &Lengths) -> Result<()> {
    checked_scalars(master, lengths).map(drop)
}

fn checked_scalars(master: &[u8], lengths: &Lengths) -> Result<Scalars> {
    let sheet = freecad::xml(master)?;
    verify_sheet(&sheet)?;
    let doc = Document::parse(&sheet)?;
    let mut aliases = BTreeSet::new();
    let mut scalars = Scalars::new();
    for n in doc.descendants().filter(|n| n.is_element()) {
        ensure!(!n.has_attribute("file"), "external sheet reference");
        match n.tag_name().name() {
            "Property" if n.attribute("name") == Some("UnitSystem") => {
                ensure!(
                    attr(n, "type")? == "App::PropertyEnumeration"
                        && attr(child(n, "Integer")?, "value")? == "0",
                    "unsupported unit system"
                );
            }
            "StringHasher" => ensure!(attr(n, "count")? == "0", "unexpected master metadata"),
            "Integer" | "CustomEnumList" | "Enum" => ensure!(
                n.ancestors().any(
                    |p| p.has_tag_name("Property") && p.attribute("name") == Some("UnitSystem")
                ),
                "unexpected enumeration"
            ),
            "Object" => ensure!(
                n.attribute("Invalid").is_none_or(|s| s == "0")
                    && n.attribute("Touched").is_none_or(|s| s == "0"),
                "invalid or stale master"
            ),
            "Property" | "_Property" => ensure!(
                matches!(
                    attr(n, "type")?,
                    "App::PropertyBool"
                        | "App::PropertyExpressionEngine"
                        | "App::PropertyLink"
                        | "App::PropertyMap"
                        | "App::PropertyString"
                        | "App::PropertyUUID"
                        | "Spreadsheet::PropertyColumnWidths"
                        | "Spreadsheet::PropertyRowHeights"
                        | "Spreadsheet::PropertySheet"
                ) && !matches!(attr(n, "name")?, "Proxy" | "Script"),
                "unknown sheet property"
            ),
            "ExpressionEngine" | "XLinks" => {
                ensure!(attr(n, "count")? == "0", "external sheet dependency")
            }
            "Cell" => {
                if let Some(alias) = n.attribute("alias") {
                    let digits = alias.trim_start_matches(|c: char| c.is_ascii_alphabetic());
                    ensure!(
                        digits.is_empty() || !digits.bytes().all(|c| c.is_ascii_digit()),
                        "cell address used as alias"
                    );
                    aliases.insert(alias);
                    // The assembly editor changes only mm inputs and verifies
                    // that every other master rule and value is unchanged.
                    // A raw unitless decimal has no transitive dependencies.
                    let raw = attr(n, "content")?;
                    if n.attributes().len() == 3
                        && (1..=64).contains(&raw.len())
                        && raw.bytes().all(|b| b.is_ascii_digit() || b == b'.')
                        && raw.parse::<f64>().is_ok_and(|v| v.is_finite() && v < 1e9)
                    {
                        ensure!(!lengths.contains_key(alias), "conflicting units");
                        scalars.insert(alias.into(), raw.into());
                    }
                } else {
                    ensure!(
                        !attr(n, "content")?.trim_start().starts_with('='),
                        "unbound formula"
                    );
                }
            }
            "Document" | "Objects" | "ObjectDeps" | "ObjectData" | "Properties" | "Map"
            | "Bool" | "String" | "Uuid" | "ColumnInfo" | "Column" | "RowInfo" | "Cells" => {}
            _ => bail!("unsupported sheet dependency"),
        }
    }
    ensure!(
        lengths.keys().all(|k| aliases.contains(k.as_str())),
        "unbound length"
    );
    Ok(scalars)
}

/// Substitute whole tokens only, parenthesized to keep adjacent units,
/// digits or identifiers from joining into a different token. The existing
/// dimensional parser still validates the entire expression and its cache.
fn validate_bound(expr: &str, expected: f64, lengths: &Lengths, scalars: &Scalars) -> Result<()> {
    ensure!(
        expr.len() <= 4096 && expr.is_ascii(),
        "unsupported expression"
    );
    let mut out = String::new();
    let mut tail = 0;
    for (start, _) in expr.match_indices(INPUT) {
        let key = start + INPUT.len();
        let n = expr[key..]
            .bytes()
            .take_while(|b| b.is_ascii_alphanumeric() || *b == b'_')
            .count();
        if let Some(raw) = scalars.get(&expr[key..key + n]) {
            out.push_str(&expr[tail..start]);
            out.push('(');
            out.push_str(raw);
            out.push(')');
            tail = key + n;
        }
    }
    if tail == 0 {
        return validate(expr, expected, lengths);
    }
    out.push_str(&expr[tail..]);
    validate(&out, expected, lengths)
}

fn prove(bytes: &[u8], master: &[u8], lengths: &Lengths) -> Result<()> {
    let scalars = checked_scalars(master, lengths)?;
    let text = freecad::xml(bytes)?;
    let tree = Document::parse(&text)?;
    let root = tree.root_element();
    ensure!(
        root.has_tag_name("Document") && attr(root, "SchemaVersion")? == "4",
        "unsupported document"
    );
    let declarations = child(root, "Objects")?;
    let data = child(root, "ObjectData")?;
    let mut objects = BTreeMap::new();
    for n in declarations.children().filter(|n| n.has_tag_name("Object")) {
        let kind = attr(n, "type")?;
        ensure!(
            matches!(
                kind,
                "App::Part"
                    | "App::Line"
                    | "App::Plane"
                    | "App::Origin"
                    | "Sketcher::SketchObject"
                    | "PartDesign::Body"
                    | "PartDesign::CoordinateSystem"
                    | "PartDesign::Plane"
                    | "PartDesign::Pad"
                    | "PartDesign::Pocket"
            ),
            "unsupported object {kind}"
        );
        ensure!(
            objects
                .insert(identifier(attr(n, "name")?)?, kind)
                .is_none(),
            "ambiguous object"
        );
    }
    ensure!(
        attr(declarations, "Count")?.parse::<usize>()? == objects.len()
            && attr(data, "Count")?.parse::<usize>()? == objects.len(),
        "incomplete object table"
    );

    let mut visited = BTreeMap::new();
    let mut supports = BTreeMap::new();
    let has_datums = objects.values().any(|kind| *kind == "PartDesign::Plane");
    let mut engines = 0;
    let mut expressions = 0;
    for row in data.children().filter(|n| n.is_element()) {
        let name = attr(row, "name")?;
        ensure!(
            row.has_tag_name("Object") && !visited.contains_key(name),
            "ambiguous object data"
        );
        let kind = *objects.get(name).context("unknown object")?;
        let count = check_engine(row, kind, lengths, &scalars)?;
        let driven_frame =
            kind == "PartDesign::Plane" || (kind == "PartDesign::CoordinateSystem" && count > 0);
        if driven_frame {
            ensure!(count == 1, "expected one imported frame offset");
        }
        if driven_frame || (has_datums && kind == "Sketcher::SketchObject") {
            let target = frame(row, kind, &objects, &visited)?;
            supports.insert(name, target);
        }
        visited.insert(name, row);
        engines += usize::from(count > 0);
        expressions += count;
    }
    ensure!(
        engines > 0 && visited.len() == objects.len(),
        "no imported expressions or incomplete data"
    );

    let archive = ZipArchive::new(Cursor::new(bytes))?;
    let members = archive.file_names().collect::<Result<BTreeSet<_>, _>>()?;
    let totals = check_references(root, &objects, &members, &supports)?;
    ensure!(
        totals == [objects.len(), engines, engines, engines, expressions],
        "unverified dependency"
    );
    Ok(())
}

// Reject any additional reference outside the checked engines, including
// foreign property classes or dormant script-backed declarations.
fn check_references(
    root: Item<'_>,
    objects: &BTreeMap<&str, &str>,
    members: &BTreeSet<std::borrow::Cow<'_, str>>,
    supports: &BTreeMap<&str, &str>,
) -> Result<[usize; 5]> {
    let declarations = child(root, "Objects")?;
    let data = child(root, "ObjectData")?;
    let mut dependencies = BTreeSet::new();
    let mut totals = [0usize; 5];
    for n in root.descendants().filter(|n| n.is_element()) {
        let tag = n.tag_name().name();
        if tag == "ObjectDeps"
            && let Some(target) = supports.get(attr(n, "Name")?)
        {
            ensure!(
                attr(child(n, "Dep")?, "Name")? == *target,
                "inconsistent frame dependency"
            );
        }
        if n.has_attribute("file") && tag != "XLink" {
            ensure!(
                tag == "Part" && members.contains(attr(n, "file")?),
                "external or missing file"
            );
            identifier(
                attr(n, "file")?
                    .strip_suffix(".brp")
                    .context("foreign shape")?,
            )?;
        }
        match tag {
            "ExpressionEngine" => totals[0] += 1,
            "XLinks" => totals[1] += 1,
            "DocMap" => totals[2] += 1,
            "XLink" => totals[3] += 1,
            "Expression" => totals[4] += 1,
            "Object" => ensure!(
                (n.parent() == Some(declarations) || n.parent() == Some(data))
                    && n.attribute("Invalid").is_none_or(|s| s == "0")
                    && n.attribute("Touched").is_none_or(|s| s == "0"),
                "misplaced, invalid or stale object"
            ),
            "Property" | "_Property" => ensure!(
                matches!(
                    attr(n, "type")?,
                    "App::PropertyBool"
                        | "App::PropertyColor"
                        | "App::PropertyEnumeration"
                        | "App::PropertyExpressionEngine"
                        | "App::PropertyFloat"
                        | "App::PropertyLength"
                        | "App::PropertyLink"
                        | "App::PropertyLinkHidden"
                        | "App::PropertyLinkList"
                        | "App::PropertyLinkSub"
                        | "App::PropertyLinkSubList"
                        | "App::PropertyMap"
                        | "App::PropertyPlacement"
                        | "App::PropertyString"
                        | "App::PropertyUUID"
                        | "App::PropertyVector"
                        | "Part::PropertyGeometryList"
                        | "Part::PropertyPartShape"
                        | "Sketcher::PropertyConstraintList"
                ) && !matches!(attr(n, "name")?, "Proxy" | "Script"),
                "unsupported property"
            ),
            "Extension" => ensure!(
                matches!(
                    attr(n, "type")?,
                    "App::GeoFeatureGroupExtension"
                        | "App::OriginGroupExtension"
                        | "Part::AttachExtension"
                ),
                "unsupported extension"
            ),
            "GeoExtension" => ensure!(
                attr(n, "type")? == "Sketcher::SketchGeometryExtension",
                "unsupported sketch extension"
            ),
            "Geometry" => ensure!(
                matches!(
                    attr(n, "type")?,
                    "Part::GeomArcOfCircle"
                        | "Part::GeomCircle"
                        | "Part::GeomLineSegment"
                        | "Part::GeomPoint"
                ),
                "unsupported geometry"
            ),
            "Link" | "LinkSub" => {
                ensure!(
                    n.attributes()
                        .all(|a| matches!(a.name(), "value" | "obj" | "sub" | "count")),
                    "unknown link attribute"
                );
                let key = match (n.attribute("obj"), n.attribute("value")) {
                    (Some(k), None) | (None, Some(k)) => k,
                    _ => bail!("ambiguous internal link"),
                };
                ensure!(
                    key.is_empty() || objects.contains_key(key),
                    "missing internal link"
                );
            }
            "ObjectDeps" => ensure!(
                n.parent() == Some(declarations)
                    && objects.contains_key(attr(n, "Name")?)
                    && dependencies.insert(attr(n, "Name")?)
                    && n.children().filter(|c| c.has_tag_name("Dep")).count()
                        == attr(n, "Count")?.parse::<usize>()?,
                "ambiguous or incomplete dependency list"
            ),
            "Dep" => ensure!(
                objects.contains_key(attr(n, "Name")?),
                "missing object dependency"
            ),
            "Document" | "Objects" | "ObjectData" | "Properties" | "Extensions"
            | "GeoExtensions" | "GeometryList" | "ConstraintList" | "Constrain" | "LinkList"
            | "LinkSubList" | "Part" | "PropertyPlacement" | "PropertyColor" | "PropertyVector"
            | "ArcOfCircle" | "Circle" | "LineSegment" | "GeomPoint" | "Bool" | "Integer"
            | "Float" | "String" | "Map" | "Uuid" => {}
            _ => bail!("unknown element {tag}"),
        }
    }
    ensure!(
        dependencies.len() == objects.len(),
        "incomplete dependency index"
    );
    Ok(totals)
}

fn typed<'a>(obj: Item<'a>, key: &str, ty: &str, tag: &str) -> Result<Item<'a>> {
    let p = property(obj, key)?;
    ensure!(
        attr(p, "type")? == ty && p.children().filter(|n| n.is_element()).count() == 1,
        "invalid {key}"
    );
    child(p, tag)
}

fn check_engine(row: Item<'_>, kind: &str, lengths: &Lengths, scalars: &Scalars) -> Result<usize> {
    let engine = typed(
        row,
        "ExpressionEngine",
        "App::PropertyExpressionEngine",
        "ExpressionEngine",
    )?;
    let count = attr(engine, "count")?.parse::<usize>()?;
    if count == 0 {
        ensure!(
            !engine.has_attribute("xlink") && !engine.children().any(|n| n.is_element()),
            "empty imported engine"
        );
        return Ok(0);
    }
    let links = child(engine, "XLinks")?;
    let map = child(links, "DocMap")?;
    let x = child(links, "XLink")?;
    ensure!(
        attr(engine, "xlink")? == "1"
            && engine.attributes().len() == 2
            && links.attributes().len() == 2
            && map.attributes().len() == 3
            && attr(links, "count")? == "1"
            && attr(links, "docs")? == "1"
            && attr(map, "name")? == "master"
            && attr(map, "label")? == "master"
            && attr(map, "index")? == "0"
            && attr(x, "file")? == "../master.FCStd"
            && attr(x, "name")? == "Spreadsheet"
            && x.attributes()
                .all(|a| matches!(a.name(), "file" | "name" | "stamp")),
        "foreign master"
    );
    let mut constraints = Vec::new();
    if kind == "Sketcher::SketchObject" {
        let list = typed(
            row,
            "Constraints",
            "Sketcher::PropertyConstraintList",
            "ConstraintList",
        )?;
        constraints.extend(list.children().filter(|n| n.has_tag_name("Constrain")));
        ensure!(
            attr(list, "count")?.parse::<usize>()? == constraints.len(),
            "constraint count mismatch"
        );
    }
    let mut paths = BTreeSet::new();
    for e in engine.children().filter(|n| n.has_tag_name("Expression")) {
        let path = attr(e, "path")?;
        let expr = attr(e, "expression")?;
        ensure!(
            paths.insert(path)
                && e.attributes().len() == 2
                && ((expr == "0" && kind == "Sketcher::SketchObject") || expr.contains(INPUT)),
            "unrecognized or repeated expression"
        );
        let saved = match (kind, path) {
            ("PartDesign::Pad" | "PartDesign::Pocket", "Length") => number(
                typed(row, "Length", "App::PropertyLength", "Float")?,
                "value",
            )?,
            (
                "Sketcher::SketchObject" | "PartDesign::Plane" | "PartDesign::CoordinateSystem",
                ".AttachmentOffset.Base.z",
            ) => number(
                typed(
                    row,
                    "AttachmentOffset",
                    "App::PropertyPlacement",
                    "PropertyPlacement",
                )?,
                "Pz",
            )?,
            ("Sketcher::SketchObject", _) => {
                let index = path
                    .strip_prefix("Constraints[")
                    .and_then(|p| p.strip_suffix(']'))
                    .context("unknown expression target")?
                    .parse::<usize>()?;
                let c = *constraints.get(index).context("missing constraint")?;
                ensure!(
                    path == format!("Constraints[{index}]")
                        && attr(c, "IsActive")? == "1"
                        && attr(c, "IsDriving")? == "1"
                        && matches!(attr(c, "Type")?, "6" | "7" | "8" | "11"),
                    "unsupported constraint at {path}"
                );
                number(c, "Value")?
            }
            _ => bail!("unsupported target {kind}.{path}"),
        };
        validate_bound(expr, saved, lengths, scalars)?;
    }
    ensure!(paths.len() == count, "expression count mismatch");
    Ok(count)
}

// Only saved, axis-aligned Z datums with an earlier local support are
// admissible. Checking a stored edge attachment does not resolve its BREP.
fn frame<'a>(
    row: Item<'a>,
    kind: &str,
    kinds: &BTreeMap<&str, &str>,
    prior: &BTreeMap<&str, Item<'a>>,
) -> Result<&'a str> {
    let links = typed(row, "Support", "App::PropertyLinkSubList", "LinkSubList")?;
    let link = child(links, "Link")?;
    let target = attr(link, "obj")?;
    let parent = *prior
        .get(target)
        .context("missing or forward frame support")?;
    let parent_kind = *kinds.get(target).context("unknown frame support")?;
    let sub = attr(link, "sub")?;
    let mode = attr(
        typed(row, "MapMode", "App::PropertyEnumeration", "Integer")?,
        "value",
    )?;
    let engine = attr(
        typed(row, "AttacherType", "App::PropertyString", "String")?,
        "value",
    )?;
    ensure!(
        attr(links, "count")? == "1"
            && attr(
                typed(row, "MapReversed", "App::PropertyBool", "Bool")?,
                "value"
            )? == "false"
            && number(
                typed(row, "MapPathParameter", "App::PropertyFloat", "Float")?,
                "value"
            )? == 0.,
        "unsupported frame attachment"
    );
    let z = |obj, name: &str, allow_yaw: bool| -> Result<f64> {
        let p = typed(obj, name, "App::PropertyPlacement", "PropertyPlacement")?;
        for key in ["Px", "Py", "Q0", "Q1"] {
            ensure!(number(p, key)? == 0., "non-axial frame");
        }
        let (q, r) = (number(p, "Q2")?, number(p, "Q3")?);
        ensure!(allow_yaw || (q == 0. && r == 1.), "unsupported rotation");
        let z = number(p, "Pz")?;
        Pose {
            mm: [0., 0., z],
            xyzw: [0., 0., q, r],
        }
        .checked(
            [number(p, "Ox")?, number(p, "Oy")?, number(p, "Oz")?],
            number(p, "A")?,
        )?;
        Ok(z)
    };
    let edge = kind == "PartDesign::CoordinateSystem";
    if edge {
        let id = sub.strip_prefix("Edge").context("expected edge")?;
        ensure!(
            matches!(parent_kind, "PartDesign::Pad" | "PartDesign::Pocket")
                && mode == "11"
                && engine == "Attacher::AttachEngine3D"
                && id.bytes().all(|b| b.is_ascii_digit())
                && !id.starts_with('0')
                && id.parse::<u32>().is_ok(),
            "unsupported axis attachment"
        );
    } else {
        ensure!(
            matches!(parent_kind, "App::Plane" | "PartDesign::Plane")
                && sub.is_empty()
                && matches!(mode, "2" | "5")
                && engine == "Attacher::AttachEnginePlane",
            "unsupported datum support"
        );
    }
    let expected = z(parent, "Placement", false)? + z(row, "AttachmentOffset", false)?;
    ensure!(
        (z(row, "Placement", edge)? - expected).abs() <= 1e-8,
        "stale frame placement"
    );
    Ok(target)
}
