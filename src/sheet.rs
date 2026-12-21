//! Revision-bound FreeCAD driver sheets. The typed input table travels between
//! editors without carrying geometry. Only B-column literals may be changed.
use crate::{digest, freecad::xml};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::{Document, Node};
use std::{
    collections::BTreeMap,
    fmt::Write as _,
    io::{Cursor, Write},
};
use zip::{DateTime, ZipWriter, write::SimpleFileOptions};

type Drivers = BTreeMap<String, (f64, String)>;
const HEADERS: [(&str, &str); 3] = [("A1", "Driver"), ("B1", "Edit value"), ("C1", "Unit")];
const OWNER: &str = "Spreadsheet";
const SCHEMA: &str = "redwood.drivers/1";

fn text(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('"', "&quot;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}
fn unit_label(unit: &str) -> &str {
    if unit.is_empty() { "unitless" } else { unit }
}
fn valid_text(value: &str) -> bool {
    !value
        .chars()
        .any(|c| c.is_control() || matches!(c, '\u{fffe}' | '\u{ffff}'))
}
fn validate(value: f64, unit: &str) -> Result<()> {
    ensure!(
        value.is_finite() && value.abs() <= 1e12,
        "invalid driver magnitude"
    );
    match unit {
        "count" => ensure!(
            value >= 0. && value.fract() == 0.,
            "count must be an unsigned integer"
        ),
        "mm" | "deg" | "rad" | "" | "scalar" | "unitless" => {}
        _ => bail!("unsupported driver unit {unit}"),
    }
    Ok(())
}

struct Model {
    identity: String,
    uid: String,
}

impl Model {
    fn new(revision: &str, drivers: &Drivers) -> Result<Self> {
        ensure!(
            !revision.trim().is_empty() && revision.len() <= 256 && valid_text(revision),
            "invalid revision"
        );
        ensure!(
            (1..=4096).contains(&drivers.len()),
            "expected 1 to 4096 literal drivers"
        );
        for (key, (val, unit)) in drivers {
            ensure!(
                !key.is_empty()
                    && key.len() <= 512
                    && key.trim() == key
                    && valid_text(key)
                    && !key.starts_with(['=', '\'']),
                "invalid driver identifier"
            );
            validate(*val, unit).with_context(|| format!("driver {key}"))?;
        }
        // The UID identifies the sheet definition. Id also records the parent
        // revision and complete binding digest so two input sets never mix.
        let hash = digest(&serde_json::to_vec(&(SCHEMA, revision, drivers))?);
        let uid = format!(
            "{}-{}-8{}-a{}-{}",
            &hash[..8],
            &hash[8..12],
            &hash[13..16],
            &hash[17..20],
            &hash[20..32]
        );
        Ok(Self {
            identity: format!("{SCHEMA} {revision} {hash}"),
            uid,
        })
    }
}
pub(crate) fn alias(key: &str) -> String {
    format!("rw_{}", &digest(key.as_bytes())[..24])
}

pub(crate) fn input_row(index: usize) -> usize {
    index + 2
}

/// Publish a native worksheet. Unit cells carry the scale even for bare
/// numeric literals. FreeCAD does not need to evaluate any imported expression.
pub fn emit(revision: &str, drivers: &Drivers) -> Result<Vec<u8>> {
    let model = Model::new(revision, drivers)?;
    let mut contents = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<Document SchemaVersion="4" ProgramVersion="1.0" FileVersion="1">
    <Properties Count="3" TransientCount="0">
        <Property name="Id" type="App::PropertyString"><String value="{}"/></Property>
        <Property name="Label" type="App::PropertyString"><String value="Redwood drivers"/></Property>
        <Property name="Uid" type="App::PropertyUUID" status="16777217"><Uuid value="{}"/></Property>
    </Properties>
    <Objects Count="1" Dependencies="1">
        <ObjectDeps Name="Spreadsheet" Count="0"/>
        <Object type="Spreadsheet::Sheet" name="Spreadsheet" id="1"/>
    </Objects>
    <ObjectData Count="1">
        <Object name="Spreadsheet">
            <Properties Count="5" TransientCount="0">
                <Property name="ExpressionEngine" type="App::PropertyExpressionEngine"><ExpressionEngine count="0"/></Property>
                <Property name="Label" type="App::PropertyString"><String value="Redwood inputs"/></Property>
                <Property name="Visibility" type="App::PropertyBool"><Bool value="true"/></Property>
                <Property name="cells" type="Spreadsheet::PropertySheet">
                    <Cells Count="{}" xlink="1">
                        <XLinks count="0"/>
"#,
        text(&model.identity),
        model.uid,
        3 * (1 + drivers.len())
    );
    for (address, label) in HEADERS {
        writeln!(
            contents,
            r#"                        <Cell address="{address}" content="{label}"/>"#
        )?;
    }
    for (i, (key, (val, unit))) in drivers.iter().enumerate() {
        let row = input_row(i);
        writeln!(
            contents,
            r#"                        <Cell address="A{row}" content="{}"/>
                        <Cell address="B{row}" content="{val}" alias="{}"/>
                        <Cell address="C{row}" content="{}"/>"#,
            text(key),
            alias(key),
            unit_label(unit)
        )?;
    }
    contents.push_str(
        r#"                    </Cells>
                </Property>
                <Property name="columnWidths" type="Spreadsheet::PropertyColumnWidths">
                    <ColumnInfo Count="3">
                        <Column name="A" width="350"/>
                        <Column name="B" width="170"/>
                        <Column name="C" width="120"/>
                    </ColumnInfo>
                </Property>
            </Properties>
        </Object>
    </ObjectData>
</Document>
"#,
    );
    let mut zip = ZipWriter::new(Cursor::new(Vec::new()));
    zip.set_comment("FreeCAD Document")?;
    zip.start_file(
        "Document.xml",
        SimpleFileOptions::default().last_modified_time(DateTime::default()),
    )?;
    zip.write_all(contents.as_bytes())?;
    Ok(zip.finish()?.into_inner())
}

type Element<'a> = Node<'a, 'a>;
fn child<'a>(parent: Element<'a>, tag: &str, key: Option<&str>) -> Result<Element<'a>> {
    let mut matching = parent.children().filter(|n| {
        n.has_tag_name(tag) && key.is_none_or(|name| n.attribute("name") == Some(name))
    });
    let result = matching
        .next()
        .with_context(|| format!("missing {tag} {key:?}"))?;
    ensure!(matching.next().is_none(), "duplicate {tag} {key:?}");
    Ok(result)
}

fn number(content: &str, unit: &str) -> Result<f64> {
    let trimmed = content.trim();
    let raw = trimmed.strip_prefix('=').unwrap_or(trimmed).trim();
    let numeric = match unit {
        "mm" | "deg" | "rad" => raw.strip_suffix(unit).unwrap_or(raw).trim_end(),
        _ => raw,
    };
    let value = numeric
        .parse::<f64>()
        .context("expected a literal in the declared unit")?;
    validate(value, unit)?;
    Ok(value)
}

fn sheet_cells<'a>(root: Element<'a>, model: &Model) -> Result<Element<'a>> {
    ensure!(
        root.has_tag_name("Document") && root.attribute("SchemaVersion") == Some("4"),
        "unsupported FreeCAD sheet schema"
    );
    let props = child(root, "Properties", None)?;
    let id = child(child(props, "Property", Some("Id"))?, "String", None)?;
    let uid = child(child(props, "Property", Some("Uid"))?, "Uuid", None)?;
    ensure!(
        id.attribute("value") == Some(&model.identity)
            && uid.attribute("value") == Some(&model.uid),
        "wrong revision or driver definition"
    );
    let objects = child(root, "Objects", None)?;
    ensure!(
        objects.attribute("Count") == Some("1"),
        "expected exactly one sheet"
    );
    let def = child(objects, "Object", None)?;
    ensure!(
        def.attribute("type") == Some("Spreadsheet::Sheet") && def.attribute("name") == Some(OWNER),
        "expected Redwood spreadsheet"
    );
    let data = child(root, "ObjectData", None)?;
    ensure!(
        data.attribute("Count") == Some("1"),
        "unexpected document objects"
    );
    let object = child(data, "Object", None)?;
    ensure!(
        object.attribute("name") == Some(OWNER),
        "sheet owner changed"
    );
    let values = child(
        child(object, "Properties", None)?,
        "Property",
        Some("cells"),
    )?;
    ensure!(
        values.attribute("type") == Some("Spreadsheet::PropertySheet"),
        "sheet type changed"
    );
    let cells = child(values, "Cells", None)?;
    for n in root.descendants().filter(Node::is_element) {
        match n.tag_name().name() {
            "Expression" | "XLink" | "Part" => {
                bail!("unexpected dependent content in driver sheet")
            }
            "Cell" => ensure!(n.parent() == Some(cells), "unexpected cell owner"),
            _ => {}
        }
    }
    Ok(cells)
}

/// Return changed keys only. Accept bare numbers and native literals with
/// matching unit suffixes. Reject formulas, extra rows, moved or renamed
/// aliases, foreign revisions and attempts to change the declared unit.
pub fn edits(revision: &str, drivers: &Drivers, edited: &[u8]) -> Result<BTreeMap<String, f64>> {
    let mut changes = inputs(revision, drivers, edited)?;
    changes.retain(|name, amount| *amount != drivers[name].0);
    Ok(changes)
}

/// Read the full validated table before applying an owner's comparison rule.
pub(crate) fn inputs(
    revision: &str,
    drivers: &Drivers,
    edited: &[u8],
) -> Result<BTreeMap<String, f64>> {
    let model = Model::new(revision, drivers)?;
    let data = xml(edited)?;
    let tree = Document::parse(&data)?;
    let cells = sheet_cells(tree.root_element(), &model)?;
    let expected_count = 3 * (1 + drivers.len());
    ensure!(
        cells.attribute("Count").and_then(|s| s.parse().ok()) == Some(expected_count),
        "unexpected declared cell count"
    );
    let mut values = BTreeMap::new();
    for cell in cells.children().filter(|n| n.has_tag_name("Cell")) {
        let address = cell.attribute("address").context("missing cell address")?;
        let content = cell.attribute("content").context("missing cell value")?;
        // FreeCAD persists a display override independently, even on bare
        // numbers. The unit in C must be the only scale for those numbers.
        ensure!(
            cell.attribute("displayUnit").is_none_or(str::is_empty),
            "unexpected display unit at {address}"
        );
        let alias = cell.attribute("alias").filter(|a| !a.is_empty());
        ensure!(
            values.insert(address, (content, alias)).is_none(),
            "duplicate cell {address}"
        );
    }
    ensure!(values.len() == expected_count, "unexpected cell count");
    let get = |address: &str, expected: Option<&str>| -> Result<&str> {
        let (actual, key) = values
            .get(address)
            .with_context(|| format!("missing cell {address}"))?;
        ensure!(*key == expected, "alias changed at {address}");
        // FreeCAD prefixes text cells with an apostrophe on its first save.
        // Numeric inputs must remain numbers, never quoted text.
        Ok(if expected.is_none() {
            actual.strip_prefix('\'').unwrap_or(actual)
        } else {
            actual
        })
    };
    for (address, label) in HEADERS {
        ensure!(get(address, None)? == label, "header changed at {address}");
    }
    let mut inputs = BTreeMap::new();
    for (i, (name, (_, unit))) in drivers.iter().enumerate() {
        let row = input_row(i);
        ensure!(
            get(&format!("A{row}"), None)? == name,
            "driver changed at A{row}"
        );
        ensure!(
            get(&format!("C{row}"), None)? == unit_label(unit),
            "unit changed at C{row}"
        );
        let input = get(&format!("B{row}"), Some(&alias(name)))?;
        let amount = number(input, unit).with_context(|| format!("{name} at B{row}"))?;
        inputs.insert(name.to_owned(), amount);
    }
    Ok(inputs)
}
