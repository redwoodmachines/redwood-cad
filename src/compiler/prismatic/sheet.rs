//! Local, literal FreeCAD spreadsheet dimensions. A bare decimal is a
//! scalar in the sheet. Admit it as millimetres only when every use is a
//! verified length or radius, keeping its original unit convention.
use anyhow::{Context, Result, ensure};
use roxmltree::Node;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

type Item<'a> = Node<'a, 'a>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Driver {
    pub owner: String,
    pub alias: String,
    pub address: String,
    pub value_mm: f64,
    pub explicit_mm: bool,
    pub targets: Vec<String>,
}

fn attr<'a>(n: Item<'a>, key: &str) -> Result<&'a str> {
    n.attribute(key)
        .with_context(|| format!("missing {}.{key}", n.tag_name().name()))
}

fn one<'a>(mut rows: impl Iterator<Item = Item<'a>>, what: &str) -> Result<Item<'a>> {
    let first = rows.next().with_context(|| format!("missing {what}"))?;
    ensure!(rows.next().is_none(), "ambiguous {what}");
    Ok(first)
}

fn child<'a>(n: Item<'a>, tag: &str) -> Result<Item<'a>> {
    one(n.children().filter(|x| x.has_tag_name(tag)), tag)
}

fn field<'a>(obj: Item<'a>, name: &str, kind: &str, tag: &str) -> Result<Item<'a>> {
    let row = one(
        child(obj, "Properties")?
            .children()
            .filter(|n| n.has_tag_name("Property") && n.attribute("name") == Some(name)),
        name,
    )?;
    let value = one(row.children().filter(Node::is_element), name)?;
    ensure!(
        attr(row, "type")? == kind && value.has_tag_name(tag),
        "unexpected {name} type"
    );
    Ok(value)
}

fn identifier(s: &str) -> bool {
    s.len() <= 128
        && s.starts_with(|c: char| c.is_ascii_alphabetic())
        && s.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
}

fn address(s: &str) -> bool {
    let n = s.bytes().take_while(u8::is_ascii_uppercase).count();
    (1..=3).contains(&n)
        && s.len() <= 10
        && !s[n..].starts_with('0')
        && s[n..].bytes().all(|v| v.is_ascii_digit())
        && s[n..]
            .parse::<u32>()
            .is_ok_and(|v| (1..=1_048_576).contains(&v))
}

fn literal(raw: &str) -> Result<(f64, bool)> {
    let raw = raw.strip_prefix('=').unwrap_or(raw);
    let length = raw.strip_suffix("mm");
    let decimal = length
        .map(|s| s.strip_suffix(' ').unwrap_or(s))
        .unwrap_or(raw);
    let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    ensure!(
        decimal.len() <= 64
            && decimal
                .split_once('.')
                .map_or_else(|| digits(decimal), |(a, b)| digits(a) && digits(b)),
        "expected a literal decimal or mm quantity"
    );
    let value = decimal.parse::<f64>()?;
    ensure!(value > 0. && value < 1e9, "invalid sheet dimension");
    Ok((value, length.is_some()))
}

fn cells(sheet: Item<'_>) -> Result<BTreeMap<String, Driver>> {
    let owner = attr(sheet, "name")?;
    let list = field(sheet, "cells", "Spreadsheet::PropertySheet", "Cells")?;
    ensure!(
        attr(list, "xlink")? == "1" && attr(child(list, "XLinks")?, "count")? == "0",
        "unexpected local spreadsheet link table"
    );
    let mut aliases = BTreeSet::new();
    let mut addresses = BTreeSet::new();
    let mut rows = BTreeMap::new();
    for cell in list.children().filter(Node::is_element) {
        if cell.has_tag_name("XLinks") {
            ensure!(
                attr(cell, "count")? == "0" && !cell.children().any(|n| n.is_element()),
                "linked spreadsheet not supported"
            );
            continue;
        }
        ensure!(
            cell.has_tag_name("Cell")
                && !cell.has_children()
                && cell.attributes().all(|a| match a.name() {
                    "address" | "content" | "alias" => true,
                    // Native 26.3 saves emit RGBA style metadata after a cell edit.
                    "foregroundColor" | "backgroundColor" => a
                        .value()
                        .strip_prefix('#')
                        .is_some_and(|s| s.len() == 8 && s.bytes().all(|b| b.is_ascii_hexdigit())),
                    _ => false,
                }),
            "unexpected sheet record"
        );
        let addr = attr(cell, "address")?;
        ensure!(
            address(addr) && addresses.insert(addr),
            "duplicate or invalid spreadsheet address"
        );
        let raw = attr(cell, "content")?;
        let Some(alias) = cell.attribute("alias") else {
            ensure!(
                identifier(raw.strip_prefix('\'').unwrap_or(raw)),
                "unreviewed sheet formula or label"
            );
            continue;
        };
        ensure!(
            identifier(alias)
                && !address(&alias.to_ascii_uppercase())
                && aliases.insert(alias.to_ascii_lowercase()),
            "ambiguous or invalid spreadsheet alias"
        );
        let (value_mm, explicit_mm) = literal(raw)?;
        rows.insert(
            alias.into(),
            Driver {
                owner: owner.into(),
                alias: alias.into(),
                address: addr.into(),
                value_mm,
                explicit_mm,
                targets: vec![],
            },
        );
    }
    ensure!(
        addresses.len() == attr(list, "Count")?.parse::<usize>()?,
        "cell count mismatch"
    );
    Ok(rows)
}

fn matches_value(n: Item<'_>, key: &str, value: f64) -> Result<()> {
    let cached = attr(n, key)?.parse::<f64>()?;
    ensure!(
        cached.is_finite() && (cached - value).abs() <= 1e-8,
        "stale sheet target {key}"
    );
    Ok(())
}

fn row<'a>(list: Item<'a>, tag: &str, index: usize) -> Result<Item<'a>> {
    let mut rows = list.children().filter(Node::is_element);
    ensure!(
        rows.clone().count() == attr(list, "count")?.parse::<usize>()?,
        "unexpected {tag} count"
    );
    rows.nth(index)
        .filter(|r| r.has_tag_name(tag))
        .with_context(|| format!("bad {tag} index"))
}

fn binding(obj: Item<'_>, kind: &str, path: &str, value: f64) -> Result<()> {
    if matches!(kind, "PartDesign::Pad" | "PartDesign::Pocket") {
        if child(obj, "Properties")?
            .children()
            .any(|n| n.has_tag_name("Property") && n.attribute("name") == Some("Suppressed"))
        {
            ensure!(
                attr(
                    field(obj, "Suppressed", "App::PropertyBool", "Bool")?,
                    "value"
                )? == "false",
                "suppressed depth consumer"
            );
        }
        ensure!(
            path == "Length"
                && attr(
                    field(obj, "Type", "App::PropertyEnumeration", "Integer")?,
                    "value"
                )? == "0",
            "expected fixed pad or pocket depth"
        );
        return matches_value(
            field(obj, "Length", "App::PropertyLength", "Float")?,
            "value",
            value,
        );
    }
    ensure!(
        kind == "Sketcher::SketchObject"
            && attr(
                field(obj, "FullyConstrained", "App::PropertyBool", "Bool")?,
                "value"
            )? == "true",
        "expected a fully constrained sketch"
    );
    let index = path
        .strip_prefix("Constraints[")
        .and_then(|s| s.strip_suffix(']'))
        .context("expected a direct constraint index")?
        .parse::<usize>()?;
    ensure!(
        path == format!("Constraints[{index}]"),
        "noncanonical constraint index"
    );
    let list = field(
        obj,
        "Constraints",
        "Sketcher::PropertyConstraintList",
        "ConstraintList",
    )?;
    let c = row(list, "Constrain", index)?;
    ensure!(
        attr(c, "IsActive")? == "1"
            && attr(c, "IsDriving")? == "1"
            && attr(c, "Type")? == "11"
            && attr(c, "FirstPos")? == "0"
            && attr(c, "Second")? == "-2000"
            && attr(c, "Third")? == "-2000"
            && attr(c, "SecondPos")? == "0"
            && attr(c, "ThirdPos")? == "0",
        "unsupported radius constraint"
    );
    let index = attr(c, "First")?.parse::<usize>()?;
    if let Some(ids) = c.attribute("ElementIds") {
        ensure!(
            ids == format!("{index} -2000 -2000") && attr(c, "ElementPositions")? == "0 0 0",
            "stale radius element references"
        );
    }
    matches_value(c, "Value", value)?;
    let geometry = row(
        field(
            obj,
            "Geometry",
            "Part::PropertyGeometryList",
            "GeometryList",
        )?,
        "Geometry",
        index,
    )?;
    // A construction circle may drive a nut pocket. The native solver
    // recomputes dependent geometry, including equal radii and polygons.
    let curve = match attr(geometry, "type")? {
        "Part::GeomCircle" => "Circle",
        "Part::GeomArcOfCircle" => "ArcOfCircle",
        _ => anyhow::bail!("unrecognized radius geometry"),
    };
    matches_value(child(geometry, curve)?, "Radius", value)
}

fn preflight(doc: Item<'_>) -> Result<()> {
    for n in doc.descendants().filter(Node::is_element) {
        ensure!(
            n.tag_name().namespace().is_none()
                && !n.has_tag_name("XLink")
                && !n.has_tag_name("DocMap")
                && n.attribute("Touched").unwrap_or("0") == "0"
                && n.attribute("Invalid").unwrap_or("0") == "0",
            "external, invalid or pending native object"
        );
        for token in [
            n.tag_name().name(),
            n.attribute("type").unwrap_or(""),
            n.attribute("Type").unwrap_or(""),
            n.attribute("name").unwrap_or(""),
        ] {
            let t = token.to_ascii_lowercase();
            ensure!(
                !["python", "macro", "script", "proxy", "persistence"]
                    .iter()
                    .any(|term| t.contains(term)),
                "scriptable or unsupported native element"
            );
        }
        ensure!(
            (!n.has_attribute("expression") || n.has_tag_name("Expression"))
                && (!n.has_attribute("content") || n.has_tag_name("Cell")),
            "untracked native expression"
        );
        if let Some(file) = n.attribute("file") {
            ensure!(
                matches!(
                    n.tag_name().name(),
                    "Part" | "ElementMap2" | "StringHasher2"
                ) && !file.contains("..")
                    && file
                        .bytes()
                        .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'.'))
                    && (file.ends_with(".brp")
                        || file.ends_with(".Map.txt")
                        || file == "StringHasher.Table.txt"),
                "foreign spreadsheet document reference"
            );
        }
    }
    Ok(())
}

pub(super) fn inspect(doc: Item<'_>) -> Result<Vec<Driver>> {
    ensure!(
        doc.has_tag_name("Document") && attr(doc, "SchemaVersion")? == "4",
        "unsupported sheet schema"
    );
    preflight(doc)?;
    let decl = child(doc, "Objects")?;
    let data = child(doc, "ObjectData")?;
    let mut kinds = BTreeMap::new();
    let mut objects = BTreeMap::new();
    for n in decl.children().filter(|n| n.has_tag_name("Object")) {
        let name = attr(n, "name")?;
        ensure!(
            identifier(name) && kinds.insert(name, attr(n, "type")?).is_none(),
            "ambiguous object declaration"
        );
    }
    for n in data.children().filter(|n| n.has_tag_name("Object")) {
        let name = attr(n, "name")?;
        ensure!(
            kinds.contains_key(name) && objects.insert(name, n).is_none(),
            "ambiguous sheet consumer"
        );
    }
    ensure!(
        objects.len() == kinds.len()
            && attr(decl, "Count")?.parse::<usize>()? == objects.len()
            && attr(data, "Count")?.parse::<usize>()? == objects.len(),
        "missing native object"
    );
    let all = |tag: &str| doc.descendants().filter(|n| n.has_tag_name(tag)).count();
    let mut sheets = kinds
        .iter()
        .filter(|(_, kind)| **kind == "Spreadsheet::Sheet");
    let Some((&owner, _)) = sheets.next() else {
        ensure!(
            all("Cell") == 0 && all("Expression") == 0,
            "unowned expression"
        );
        return Ok(vec![]);
    };
    ensure!(
        sheets.next().is_none()
            && all("Cells") == 1
            && all("XLinks") == 1
            && all("ExpressionEngine") == objects.len(),
        "expected one local spreadsheet"
    );
    let sheet = objects[owner];
    ensure!(
        attr(
            field(sheet, "Label", "App::PropertyString", "String")?,
            "value"
        )? == owner,
        "ambiguous spreadsheet label"
    );
    ensure!(
        !doc.descendants()
            .any(|n| matches!(n.tag_name().name(), "Link" | "LinkSub")
                && (n.attribute("value") == Some(owner) || n.attribute("obj") == Some(owner))),
        "unsupported direct link to sheet"
    );
    let mut rows = cells(sheet)?;
    let cell_list = field(sheet, "cells", "Spreadsheet::PropertySheet", "Cells")?;
    ensure!(
        doc.descendants()
            .filter(|n| n.has_tag_name("Cell"))
            .all(|c| c.parent() == Some(cell_list)),
        "misplaced sheet cell"
    );
    let mut consumers = BTreeSet::new();
    let mut targets = BTreeSet::new();
    for (&name, &obj) in &objects {
        let engine = field(
            obj,
            "ExpressionEngine",
            "App::PropertyExpressionEngine",
            "ExpressionEngine",
        )?;
        let exprs = engine.children().filter(Node::is_element);
        ensure!(
            exprs.clone().count() == attr(engine, "count")?.parse::<usize>()?,
            "expression count mismatch"
        );
        for exp in exprs {
            ensure!(
                exp.has_tag_name("Expression")
                    && exp.attributes().len() == 2
                    && !exp.has_children(),
                "unsupported sheet dependency"
            );
            let path = attr(exp, "path")?;
            let (source, alias) = attr(exp, "expression")?
                .split_once('.')
                .context("expected direct spreadsheet reference")?;
            ensure!(
                source == owner && targets.insert((name, path)),
                "wrong owner or duplicate target"
            );
            let dim = rows
                .get_mut(alias)
                .context("unbound alias or compound expression")?;
            binding(obj, kinds[name], path, dim.value_mm)
                .with_context(|| format!("{name}.{path}"))?;
            dim.targets.push(format!("{name}.{path}"));
            consumers.insert(name);
        }
    }
    ensure!(
        targets.len() == all("Expression"),
        "unowned native expression"
    );
    let mut dependencies = BTreeSet::new();
    for record in decl.children().filter(|n| n.has_tag_name("ObjectDeps")) {
        let name = attr(record, "Name")?;
        let mut links = record.children().filter(Node::is_element);
        ensure!(
            kinds.contains_key(name)
                && dependencies.insert(name)
                && links.clone().count() == attr(record, "Count")?.parse::<usize>()?
                && links.clone().all(|l| l.has_tag_name("Dep")
                    && l.attribute("Name").is_some_and(|k| kinds.contains_key(k))),
            "ambiguous object dependencies"
        );
        ensure!(
            name != owner || links.clone().next().is_none(),
            "dependent spreadsheet unsupported"
        );
        let reads = links.any(|link| link.attribute("Name") == Some(owner));
        ensure!(
            reads == consumers.contains(name),
            "unexpected sheet dependency on {name}"
        );
    }
    ensure!(
        dependencies.len() == objects.len(),
        "missing sheet dependency records"
    );
    Ok(rows
        .into_values()
        .filter(|d| !d.targets.is_empty())
        .map(|mut d| {
            d.targets.sort();
            d
        })
        .collect())
}
