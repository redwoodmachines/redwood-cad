//! Deterministic FreeCAD schema 4 archive. Source strings become escaped cell
//! labels, never native formulas. Only generated alias names occur in expressions.
use super::geometry::{Feature, Field, Length, Plan};
use anyhow::{Result, ensure};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write as _,
    io::{Cursor, Write},
};
use zip::{ZipWriter, write::SimpleFileOptions};

fn escape(input: &str) -> String {
    input
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
fn property(name: &str, class: &str, data: &str) -> String {
    format!("<Property name=\"{name}\" type=\"{class}\">{data}</Property>\n")
}
fn label(name: &str) -> String {
    property(
        "Label",
        "App::PropertyString",
        &format!("<String value=\"{name}\"/>"),
    )
}
fn visibility(visible: bool) -> String {
    property(
        "Visibility",
        "App::PropertyBool",
        &format!("<Bool value=\"{visible}\"/>"),
    )
}
fn start_object(out: &mut String, name: &str, count: usize) -> Result<()> {
    writeln!(
        out,
        "<Object name=\"{name}\"><Properties Count=\"{count}\" TransientCount=\"0\">"
    )?;
    out.push_str(&label(name));
    Ok(())
}
fn sheet(out: &mut String, plan: &Plan) -> Result<()> {
    start_object(out, "Spreadsheet", 4)?;
    out.push_str(&visibility(true));
    let mut cells = format!(
        "<Cells Count=\"{}\" xlink=\"1\"><XLinks count=\"0\"></XLinks>\n",
        plan.drivers.len() * 2
    );
    for (i, (name, driver)) in plan.drivers.iter().enumerate() {
        // A fixed prefix keeps a source name from becoming an expression.
        writeln!(
            cells,
            "<Cell address=\"A{}\" content=\"Input {}\"/>",
            i + 1,
            escape(name)
        )?;
        writeln!(
            cells,
            "<Cell address=\"{}\" content=\"={}mm\" alias=\"{}\"/>",
            driver.address, driver.value_mm, driver.alias
        )?;
    }
    cells.push_str("</Cells>");
    out.push_str(&property("cells", "Spreadsheet::PropertySheet", &cells));
    out.push_str(&property("columnWidths","Spreadsheet::PropertyColumnWidths","<ColumnInfo Count=\"2\"><Column name=\"A\" width=\"340\"/><Column name=\"B\" width=\"110\"/></ColumnInfo>"));
    out.push_str("</Properties></Object>\n");
    Ok(())
}

fn formula(length: &Length, plan: &Plan) -> Result<String> {
    let mut output = String::new();
    if length.constant != 0. {
        write!(output, "{} mm", length.constant)?;
    }
    for (key, scale) in &length.terms {
        if *scale < 0. {
            output.push_str(if output.is_empty() { "-" } else { " - " });
        } else if !output.is_empty() {
            output.push_str(" + ");
        }
        write!(output, "Spreadsheet.{}", plan.drivers[key].alias)?;
        if scale.abs() != 1. {
            write!(output, " * {}", scale.abs())?;
        }
    }
    Ok(output)
}

pub fn expressions(f: &Feature, plan: &Plan) -> Result<BTreeMap<String, String>> {
    f.lengths()
        .filter(|(_, l)| !l.terms.is_empty())
        .map(|(name, l)| Ok((name.to_owned(), formula(l, plan)?)))
        .chain(f.fields.iter().filter_map(|(k, v)| {
            if let Field::Wire(w) = v
                && w.dynamic()
            {
                Some(w.expression(plan).map(|s| (k.to_string(), s)))
            } else {
                None
            }
        }))
        .collect()
}

pub fn dependencies(f: &Feature) -> BTreeSet<&str> {
    let mut deps = BTreeSet::new();
    if f.lengths().any(|(_, v)| !v.terms.is_empty()) {
        deps.insert("Spreadsheet");
    }
    for (_, field) in &f.fields {
        match field {
            Field::Wire(w) if w.dynamic() => {
                deps.insert("Spreadsheet");
            }
            Field::Link(s) => {
                deps.insert(s.as_str());
            }
            Field::Links(links) => deps.extend(links.iter().map(String::as_str)),
            _ => (),
        }
    }
    deps
}

fn feature(out: &mut String, plan: &Plan, f: &Feature) -> Result<()> {
    let count = f
        .fields
        .iter()
        .filter(|(_, v)| !matches!(v,Field::Wire(w)if w.dynamic()))
        .count();
    start_object(out, &f.name, 4 + count)?;
    out.push_str(&visibility(f.name == plan.root));
    let expr = expressions(f, plan)?;
    let mut encoded = format!("<ExpressionEngine count=\"{}\">", expr.len());
    for (path, rule) in expr {
        write!(
            encoded,
            "<Expression path=\"{path}\" expression=\"{}\"/>",
            escape(&rule)
        )?;
    }
    encoded.push_str("</ExpressionEngine>");
    out.push_str(&property(
        "ExpressionEngine",
        "App::PropertyExpressionEngine",
        &encoded,
    ));
    let [x, y, z] = f.pose.translation.each_ref().map(|l| l.nominal);
    let [a, b, c, d] = f.pose.rotation;
    // FreeCAD gives A/Ox/Oy/Oz precedence if present. Emit a quaternion only.
    out.push_str(&property("Placement","App::PropertyPlacement",&format!(
        "<PropertyPlacement Px=\"{x}\" Py=\"{y}\" Pz=\"{z}\" Q0=\"{a}\" Q1=\"{b}\" Q2=\"{c}\" Q3=\"{d}\"/>")));
    for (key, field) in &f.fields {
        let (kind, value) = match field {
            Field::Wire(w) if w.dynamic() => continue,
            Field::Wire(_) => (
                "App::PropertyVectorList",
                format!("<VectorList file=\"{}.Nodes\"/>", f.name),
            ),
            Field::Direction([x, y, z]) => (
                "App::PropertyVector",
                format!("<PropertyVector valueX=\"{x}\" valueY=\"{y}\" valueZ=\"{z}\"/>"),
            ),
            Field::Length(l) => (
                if *key == "LengthFwd" {
                    "App::PropertyDistance"
                } else {
                    "App::PropertyLength"
                },
                format!("<Float value=\"{}\"/>", l.nominal),
            ),
            Field::Polygon(n) => (
                "App::PropertyIntegerConstraint",
                format!("<Integer value=\"{n}\"/>"),
            ),
            Field::Bool(v) => ("App::PropertyBool", format!("<Bool value=\"{v}\"/>")),
            Field::Link(s) => ("App::PropertyLink", format!("<Link value=\"{s}\"/>")),
            Field::Links(links) => {
                let mut list = format!("<LinkList count=\"{}\">", links.len());
                for target in links {
                    write!(list, "<Link value=\"{target}\"/>")?;
                }
                list.push_str("</LinkList>");
                ("App::PropertyLinkList", list)
            }
        };
        out.push_str(&property(key, kind, &value));
    }
    out.push_str("</Properties></Object>\n");
    Ok(())
}

pub fn archive(plan: &Plan) -> Result<Vec<u8>> {
    let mut out = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Document SchemaVersion=\"4\" FileVersion=\"1\" ProgramVersion=\"1.0\">\n<Properties Count=\"2\">\n",
    );
    out.push_str(&label("Redwood"));
    out.push_str(&property(
        "Uid",
        "App::PropertyUUID",
        &format!("<Uuid value=\"{}\"/>", plan.uid),
    ));
    let sheet_needed = !plan.drivers.is_empty();
    let count = plan.features.len() + usize::from(sheet_needed);
    writeln!(
        out,
        "</Properties>\n<Objects Count=\"{count}\" Dependencies=\"1\">"
    )?;
    if sheet_needed {
        out.push_str("<ObjectDeps Name=\"Spreadsheet\" Count=\"0\"/>\n");
    }
    for f in &plan.features {
        let deps = dependencies(f);
        writeln!(
            out,
            "<ObjectDeps Name=\"{}\" Count=\"{}\">",
            f.name,
            deps.len()
        )?;
        for name in deps {
            writeln!(out, "<Dep Name=\"{name}\"/>")?;
        }
        out.push_str("</ObjectDeps>\n");
    }
    if sheet_needed {
        out.push_str(
            "<Object type=\"Spreadsheet::Sheet\" name=\"Spreadsheet\" id=\"1\" Touched=\"1\"/>\n",
        );
    }
    for (i, f) in plan.features.iter().enumerate() {
        writeln!(
            out,
            "<Object type=\"{}\" name=\"{}\" id=\"{}\" Touched=\"1\"/>",
            f.kind,
            f.name,
            i + 1 + usize::from(sheet_needed)
        )?;
    }
    writeln!(out, "</Objects>\n<ObjectData Count=\"{count}\">")?;
    if sheet_needed {
        sheet(&mut out, plan)?;
    }
    for f in &plan.features {
        feature(&mut out, plan, f)?;
    }
    out.push_str("</ObjectData>\n</Document>\n");
    ensure!(
        out.len() <= 64 << 20,
        "compiled document exceeds the reader limit"
    );
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    writer.start_file(
        "Document.xml",
        SimpleFileOptions::default()
            .last_modified_time(zip::DateTime::default())
            .compression_method(zip::CompressionMethod::Deflated),
    )?;
    writer.write_all(out.as_bytes())?;
    for f in &plan.features {
        for (_, field) in &f.fields {
            if let Field::Wire(w) = field
                && !w.dynamic()
            {
                writer.start_file(
                    format!("{}.Nodes", f.name),
                    SimpleFileOptions::default()
                        .last_modified_time(zip::DateTime::default())
                        .compression_method(zip::CompressionMethod::Deflated),
                )?;
                writer.write_all(&super::geometry::nodes::bytes(&w.nominal())?)?;
            }
        }
    }
    Ok(writer.finish()?.into_inner())
}
