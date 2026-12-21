//! Verified spreadsheet bindings and the protected mechanical graph.
//! Recompute the bounded saved linear arithmetic without asking a host to
//! interpret any expression. Object and sheet labels are distinct namespaces.
use super::super::{
    Feature, Formula, Quantity,
    graph::{links, sketch, typed},
};
use super::{Binding, Pattern};
use crate::{
    compiler::{
        ir::identifier,
        variables::{self, Kind},
    },
    digest, freecad,
};
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap as Map, BTreeSet as Set};
type N<'a> = Node<'a, 'a>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Graph {
    pub uid: String,
    pub objects: Map<String, Feature>,
    pub protected_properties: Map<String, String>,
    pub cells: Map<String, Quantity>,
    pub aliases: Map<String, String>,
    pub formulas: Map<String, Formula>,
}

fn attr<'a>(n: N<'a>, name: &str) -> Result<&'a str> {
    n.attribute(name).with_context(|| format!("missing {name}"))
}
fn child<'a>(n: N<'a>, name: &str) -> Result<N<'a>> {
    let mut iter = n.children().filter(|v| v.has_tag_name(name));
    let row = iter.next().with_context(|| format!("missing {name}"))?;
    ensure!(iter.next().is_none(), "ambiguous {name}");
    Ok(row)
}

fn evaluate(f: &Formula, cells: &Map<String, Quantity>, names: &Map<String, String>) -> Result<()> {
    let mut pending = f.expression.as_str();
    let mut refs = Set::new();
    let mut sum = 0.;
    let mut sign = 1.;
    if let Some(rest) = pending.strip_prefix('-') {
        sign = -1.;
        pending = rest;
    }
    loop {
        let (quantity, tail) = if pending.starts_with("<<") {
            let (_, after) = pending.split_once(">>.").context("missing alias")?;
            let end = after.find(' ').unwrap_or(after.len());
            let n = pending.len() - after.len() + end;
            let id = names
                .get(&pending[..n])
                .context("unknown spreadsheet alias")?;
            refs.insert(id.clone());
            (cells[id].clone(), &pending[n..])
        } else {
            let (n, rest) = pending
                .split_once(" mm")
                .context("expected a length literal")?;
            (
                Quantity {
                    value: n.parse()?,
                    unit: "mm".into(),
                },
                rest,
            )
        };
        let mut value = quantity.value;
        if quantity.unit == "deg" && f.result.unit == "rad" {
            value = value.to_radians();
        } else {
            ensure!(quantity.unit == f.result.unit, "formula unit mismatch");
        }
        pending = tail;
        if let Some(term) = pending.strip_prefix(" / ") {
            let n = term.find(' ').unwrap_or(term.len());
            let divisor = term[..n].parse::<f64>()?;
            ensure!(
                divisor > 0. && divisor.is_finite(),
                "invalid quantity divisor"
            );
            value /= divisor;
            pending = &term[n..];
        }
        sum += sign * value;
        if pending.is_empty() {
            break;
        }
        if let Some(stub) = pending.strip_prefix(" + ") {
            sign = 1.;
            pending = stub;
        } else {
            sign = -1.;
            pending = pending
                .strip_prefix(" - ")
                .context("unsupported spreadsheet arithmetic")?;
        }
    }
    ensure!(
        refs == f.references && (sum - f.result.value).abs() < 1e-8,
        "stale or inconsistent expression result"
    );
    Ok(())
}

fn property<'a>(n: N<'a>, name: &str) -> Result<N<'a>> {
    let mut items = child(n, "Properties")?
        .children()
        .filter(|p| p.has_tag_name("Property") && p.attribute("name") == Some(name));
    let v = items.next().context("missing property")?;
    ensure!(items.next().is_none(), "duplicate property");
    Ok(v)
}

fn frozen(node: N<'_>, pattern: &Pattern, bindings: &Map<String, Binding>) -> Result<String> {
    let name = attr(node, "name")?;
    let mut state = Map::new();
    let writable = bindings
        .values()
        .filter(|b| b.receiver == name)
        .filter_map(|b| {
            b.property
                .strip_prefix("Constraints[")?
                .strip_suffix(']')?
                .parse::<usize>()
                .ok()
        })
        .collect::<Set<_>>();
    for p in child(node, "Properties")?
        .children()
        .filter(Node::is_element)
    {
        let field = attr(p, "name")?;
        let kind = attr(p, "type")?;
        if kind.starts_with("App::PropertyLink")
            || kind.starts_with("App::PropertyXLink")
            || matches!(
                kind,
                "Part::PropertyPartShape" | "App::PropertyExpressionEngine"
            )
        {
            // Links and formulas are captured as typed records. Regenerated
            // BREP payloads are checked separately against the retained stock.
            continue;
        }
        if field == "FuzzyTolerance" {
            ensure!(
                attr(child(p, "Float")?, "value")?.parse::<f64>()? == 0.,
                "nonzero fuzzy tolerance"
            );
            continue;
        }
        let mut rows = Vec::new();
        let mut constraint = 0;
        for part in p.descendants().skip(1).filter(Node::is_element) {
            let tag = part.tag_name().name();
            let controlled = tag == "Cell"
                && bindings.values().any(|b| {
                    b.owner == name && Some(b.address.as_str()) == part.attribute("address")
                });
            let mut attrs = Map::new();
            for a in part.attributes() {
                let k = a.name();
                if (field == "Depth" && pattern.feature == name && k == "value")
                    || (controlled && k == "content")
                    || (tag == "Constrain" && k == "Value" && writable.contains(&constraint))
                    || (field == "Geometry"
                        && name == pattern.sketch
                        && matches!(tag, "Circle" | "LineSegment")
                        && matches!(
                            k,
                            "CenterX" | "CenterY" | "StartX" | "StartY" | "EndX" | "EndY"
                        ))
                {
                    continue;
                }
                let value = if a.value().contains('.')
                    && !matches!(tag, "Cell" | "String" | "Label" | "Enum")
                {
                    if let Ok(x) = a.value().parse::<f64>() {
                        ensure!(x.is_finite(), "invalid dimensional property");
                        format!("{:.8}", if x.abs() < 5e-9 { 0. } else { x })
                    } else {
                        a.value().to_owned()
                    }
                } else {
                    a.value().to_owned()
                };
                attrs.insert(k, value);
            }
            if tag == "Constrain" {
                constraint += 1;
            }
            rows.push((tag, attrs));
        }
        ensure!(
            state.insert(field, (kind, rows)).is_none(),
            "duplicate protected property"
        );
    }
    Ok(digest(&serde_json::to_vec(&state)?))
}

pub(super) fn read(
    bytes: &[u8],
    pattern: &Pattern,
    bindings: &Map<String, Binding>,
) -> Result<Graph> {
    let xml = freecad::xml(bytes)?;
    let tree = Document::parse(&xml)?;
    let root = tree.root_element();
    let uid = typed(root, "Uid", "Uuid")?;
    ensure!(
        uid.len() == 36
            && uid
                .bytes()
                .enumerate()
                .all(|(i, c)| if matches!(i, 8 | 13 | 18 | 23) {
                    c == b'-'
                } else {
                    c.is_ascii_hexdigit()
                }),
        "invalid document identifier"
    );
    let summary = variables::inspect(bytes)?;
    let mut declaration = Map::new();
    let mut ids = Set::new();
    for obj in child(root, "Objects")?
        .children()
        .filter(|o| o.has_tag_name("Object"))
    {
        let id = attr(obj, "id")?.parse::<u64>()?;
        let name = attr(obj, "name")?;
        ensure!(
            identifier(name)
                && ids.insert(id)
                && declaration.insert(name, id).is_none()
                && !obj.has_attribute("Invalid")
                && !obj.has_attribute("Touched")
                && !attr(obj, "type")?.starts_with("TechDraw::"),
            "incomplete isolated object graph"
        );
    }
    let mut objects = Map::new();
    let mut protected_properties = Map::new();
    let mut placements = Map::new();
    for n in child(root, "ObjectData")?
        .children()
        .filter(Node::is_element)
    {
        let name = attr(n, "name")?;
        let id = *declaration.get(name).context("missing declared object")?;
        let v = summary
            .objects
            .get(name)
            .context("missing observed object")?;
        let class = v.kind.clone();
        let label = v.label.clone().context("unlabeled object")?;
        ensure!(
            v.dependencies
                .iter()
                .all(|key| declaration.contains_key(key.as_str())),
            "unbound dependency"
        );
        let sketch = if class == "Sketcher::SketchObject" {
            Some(sketch(n)?)
        } else {
            None
        };
        if matches!(
            class.as_str(),
            "PartDesign::Body" | "App::Link" | "App::Part"
        ) {
            let p = child(property(n, "Placement")?, "PropertyPlacement")?;
            let z = attr(p, "Pz")?.parse::<f64>()?;
            ensure!(z.is_finite(), "invalid placement");
            placements.insert(
                format!("{name}.Placement.Base.z"),
                Quantity {
                    unit: "mm".into(),
                    value: z,
                },
            );
        }
        let entry = Feature {
            id,
            class,
            label,
            dependencies: v.dependencies.clone(),
            links_sha256: links(n)?,
            sketch,
        };
        ensure!(
            objects.insert(name.into(), entry).is_none(),
            "duplicate object"
        );
        protected_properties.insert(name.into(), frozen(n, pattern, bindings)?);
    }
    ensure!(objects.len() == declaration.len(), "missing object data");
    let mut cells = Map::new();
    let mut aliases = Map::new();
    let mut names = Map::new();
    for var in summary.variables {
        let (sheet, _) = var
            .id
            .split_once('.')
            .context("invalid spreadsheet member")?;
        let owner = objects.get(sheet).context("missing spreadsheet owner")?;
        let saved = var.saved.context("unevaluated spreadsheet value")?;
        ensure!(
            owner.class == "Spreadsheet::Sheet"
                && var.kind == Kind::Literal
                && matches!(saved.unit, "mm" | "deg")
                && identifier(&var.name),
            "untyped sheet input"
        );
        let expr = format!("<<{}>>.{}", owner.label, var.name);
        ensure!(
            names.insert(expr, var.id.clone()).is_none(),
            "ambiguous sheet reference"
        );
        aliases.insert(var.id.clone(), var.name);
        let q = Quantity {
            value: saved.value,
            unit: saved.unit.to_owned(),
        };
        ensure!(
            cells.insert(var.id, q).is_none(),
            "duplicate spreadsheet value"
        );
    }
    let mut formulas = Map::new();
    for e in summary.expressions {
        ensure!(e.unresolved.is_empty(), "unresolved expression reference");
        let result = if let Some(saved) = e.saved {
            Quantity {
                value: saved.value,
                unit: saved.unit.to_owned(),
            }
        } else {
            placements
                .get(&e.target)
                .context("untyped expression result")?
                .clone()
        };
        let f = Formula {
            expression: e.expression,
            references: e.references,
            result,
        };
        evaluate(&f, &cells, &names).with_context(|| format!("checking {}", e.target))?;
        ensure!(
            formulas.insert(e.target, f).is_none(),
            "overlapping expression ownership"
        );
    }
    for b in bindings.values() {
        let path = format!("{}.{}", b.owner, b.address);
        let target = format!("{}.{}", b.receiver, b.property);
        ensure!(
            aliases.get(&path) == Some(&b.alias)
                && cells.get(&path).is_some_and(|q| q.unit == b.unit)
                && formulas
                    .get(&target)
                    .is_some_and(|f| f.references.len() == 1 && f.references.contains(&path))
                && formulas
                    .values()
                    .filter(|f| f.references.contains(&path))
                    .count()
                    == 1,
            "missing, ambiguous or shared driver {path}"
        );
    }
    Ok(Graph {
        uid,
        objects,
        protected_properties,
        cells,
        aliases,
        formulas,
    })
}
