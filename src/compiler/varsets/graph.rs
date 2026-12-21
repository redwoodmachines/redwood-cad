//! The protected native graph. Re-evaluate all saved formulas without an
//! expression interpreter. Only sums of real literals and first-order terms
//! may reach the editable counterbore projection.
use crate::{
    compiler::variables::{self, Kind},
    digest, freecad, json,
};
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
type Names = BTreeSet<String>;
type Item<'a> = Node<'a, 'a>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Graph {
    pub document_uid: String,
    pub owner: String,
    pub owner_label: String,
    pub objects: BTreeMap<String, Feature>,
    pub variables: BTreeMap<String, Quantity>,
    pub formulas: BTreeMap<String, Formula>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    pub id: u64,
    pub class: String,
    pub label: String,
    pub dependencies: Names,
    pub links_sha256: String,
    pub sketch: Option<Sketch>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sketch {
    pub constraints: usize,
    pub geometry_ids: Vec<u64>,
    pub constraint_bindings_sha256: String,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Quantity {
    pub value: f64,
    pub unit: String,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Formula {
    pub expression: String,
    pub references: Names,
    pub result: Quantity,
}

fn attr<'a>(n: Item<'a>, key: &str) -> Result<&'a str> {
    n.attribute(key)
        .with_context(|| format!("missing {}.{key}", n.tag_name().name()))
}
fn one<'a>(n: Item<'a>, tag: &str) -> Result<Item<'a>> {
    let mut s = n.children().filter(|v| v.has_tag_name(tag));
    let x = s.next().with_context(|| format!("expected {tag}"))?;
    ensure!(s.next().is_none(), "ambiguous {tag}");
    Ok(x)
}
fn prop<'a>(n: Item<'a>, key: &str) -> Result<Item<'a>> {
    let mut found = one(n, "Properties")?
        .children()
        .filter(|p| p.has_tag_name("Property") && p.attribute("name") == Some(key));
    let r = found.next().with_context(|| format!("missing {key}"))?;
    ensure!(found.next().is_none(), "duplicate property {key}");
    Ok(r)
}
pub(super) fn typed(owner: Item<'_>, property: &str, tag: &str) -> Result<String> {
    Ok(attr(one(prop(owner, property)?, tag)?, "value")?.into())
}
fn variable_name(v: &str) -> bool {
    v.len() <= 128
        && v.starts_with(|c: char| c.is_ascii_alphabetic())
        && v.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
}

pub(super) fn sketch(node: Item<'_>) -> Result<Sketch> {
    let mut bindings = Vec::new();
    let mut geometry = Vec::new();
    let con = one(prop(node, "Constraints")?, "ConstraintList")?;
    let geom = one(prop(node, "Geometry")?, "GeometryList")?;
    for c in con.children().filter(Node::is_element) {
        ensure!(c.has_tag_name("Constrain"), "malformed sketch constraint");
        let mut fields = BTreeMap::new();
        for key in [
            "Type",
            "Name",
            "First",
            "FirstPos",
            "Second",
            "SecondPos",
            "Third",
            "ThirdPos",
            "IsDriving",
            "IsActive",
            "ElementIds",
            "ElementPositions",
        ] {
            if let Some(value) = c.attribute(key) {
                fields.insert(key, value);
            }
        }
        ensure!(
            fields.contains_key("Type") && fields.contains_key("First"),
            "unbound sketch constraint"
        );
        bindings.push(fields);
    }
    for g in geom.children().filter(Node::is_element) {
        ensure!(g.has_tag_name("Geometry"), "malformed sketch geometry");
        geometry.push((
            attr(g, "id")?.parse::<u64>()?,
            attr(g, "type")?,
            typed_geometry(g)?,
        ));
    }
    ensure!(
        !geometry.is_empty()
            && geometry.len() == attr(geom, "count")?.parse::<usize>()?
            && bindings.len() == attr(con, "count")?.parse::<usize>()?,
        "sketch dimensions do not match"
    );
    let geometry_ids: Vec<u64> = geometry.iter().map(|(id, _, _)| *id).collect();
    ensure!(
        geometry_ids.iter().collect::<BTreeSet<_>>().len() == geometry.len(),
        "ambiguous geometry reference"
    );
    Ok(Sketch {
        constraints: bindings.len(),
        geometry_ids,
        constraint_bindings_sha256: digest(&json(&(geometry, bindings))?),
    })
}
fn typed_geometry(n: Item<'_>) -> Result<String> {
    let x = one(one(n, "GeoExtensions")?, "GeoExtension")?;
    ensure!(
        attr(x, "type")? == "Sketcher::SketchGeometryExtension" && attr(x, "id")? == attr(n, "id")?,
        "unbound sketch geometry"
    );
    Ok(attr(x, "geometryModeFlags")?.into())
}

pub(super) fn links(node: Item<'_>) -> Result<String> {
    let mut refs = BTreeMap::new();
    for p in one(node, "Properties")?
        .children()
        .filter(|v| v.has_tag_name("Property"))
    {
        let kind = attr(p, "type")?;
        // FreeCAD initializes the absent "start from sketch" link on migration. A populated reference still changes ownership.
        if attr(p, "name")? == "StartReference" && kind == "App::PropertyLinkSub" {
            let reference = one(p, "LinkSub")?;
            ensure!(
                attr(reference, "value")?.is_empty()
                    && attr(reference, "count")? == "0"
                    && !reference.children().any(|x| x.is_element()),
                "unsupported extrusion start reference"
            );
            continue;
        }
        if !(kind.starts_with("App::PropertyLink") || kind.starts_with("App::PropertyXLink")) {
            continue;
        }
        let items: Vec<_> = p
            .descendants()
            .skip(1)
            .filter(Node::is_element)
            .map(|n| {
                let attrs: BTreeMap<_, _> = n
                    .attributes()
                    .filter(|a| a.name() != "shadow")
                    .map(|a| (a.name(), a.value()))
                    .collect();
                (n.tag_name().name(), attrs)
            })
            .collect();
        ensure!(
            refs.insert(attr(p, "name")?, (kind, items)).is_none(),
            "duplicate link property"
        );
    }
    Ok(digest(&json(&refs)?))
}

fn eval(
    owner: &str,
    label: &str,
    target: &str,
    f: &Formula,
    values: &BTreeMap<String, Quantity>,
) -> Result<()> {
    let prefix = format!("<<{label}>>.");
    let current = target.split_once('.').context("unbound formula")?.0;
    let mut refs = Names::new();
    let mut sum = 0.;
    for term in f.expression.split(" + ") {
        let mut v = 1.;
        let mut units = None;
        for t in term.split(" * ") {
            if let Ok(n) = t.parse::<f64>() {
                ensure!(n.is_finite(), "invalid factor");
                v *= n;
                continue;
            }
            ensure!(units.is_none(), "nonlinear units");
            if let Some(lit) = t.strip_suffix(" mm") {
                units = Some("mm");
                v *= lit.parse::<f64>()?;
                continue;
            }
            let key = if current == owner {
                t
            } else {
                t.strip_prefix(&prefix).context("unbound VarSet label")?
            };
            ensure!(variable_name(key), "unsupported variable reference");
            let key = format!("{owner}.{key}");
            let n = values.get(&key).context("unrecognized variable")?;
            refs.insert(key);
            units = Some(n.unit.as_str());
            v *= n.value;
        }
        if units == Some("deg") && f.result.unit == "rad" {
            v = v.to_radians()
        } else {
            ensure!(
                units == Some(f.result.unit.as_str()),
                "unit mismatch at {target}"
            )
        }
        sum += v;
    }
    ensure!(
        refs == f.references && (sum - f.result.value).abs() < 1e-8,
        "stale or mismatched {target}"
    );
    Ok(())
}

pub(super) fn read(bytes: &[u8]) -> Result<Graph> {
    let observed = variables::inspect(bytes)?;
    let xml = freecad::xml(bytes)?;
    let document = Document::parse(&xml)?;
    let root = document.root_element();
    let uid = typed(root, "Uid", "Uuid")?;
    ensure!(
        uid.len() == 36
            && uid.bytes().any(|b| b.is_ascii_hexdigit() && b != b'0')
            && uid
                .bytes()
                .enumerate()
                .all(|(i, b)| if matches!(i, 8 | 13 | 18 | 23) {
                    b == b'-'
                } else {
                    b.is_ascii_hexdigit()
                }),
        "invalid native document ID"
    );
    let mut ids = BTreeMap::new();
    let mut stable = BTreeSet::new();
    for n in one(root, "Objects")?
        .children()
        .filter(|p| p.has_tag_name("Object"))
    {
        let id = attr(n, "id")?.parse::<u64>()?;
        let ty = attr(n, "type")?;
        ensure!(
            matches!(
                ty,
                "App::Line"
                    | "App::Origin"
                    | "App::Plane"
                    | "App::Point"
                    | "App::VarSet"
                    | "Part::DatumPlane"
                    | "PartDesign::Body"
                    | "PartDesign::Pad"
                    | "PartDesign::Pocket"
                    | "PartDesign::Chamfer"
                    | "PartDesign::Fillet"
                    | "PartDesign::Mirrored"
                    | "PartDesign::Groove"
                    | "PartDesign::SubShapeBinder"
                    | "Sketcher::SketchObject"
            ),
            "unsupported object {ty}"
        );
        ensure!(
            id > 0
                && stable.insert(id)
                && ids.insert(attr(n, "name")?, id).is_none()
                && !n.has_attribute("Invalid")
                && !n.has_attribute("Touched"),
            "ambiguous or pending object"
        );
    }
    let mut objects = BTreeMap::new();
    let mut set = None;
    for n in one(root, "ObjectData")?.children().filter(Node::is_element) {
        let key = attr(n, "name")?;
        let obj = observed.objects.get(key).context("missing object")?;
        ensure!(
            variable_name(key)
                && obj
                    .dependencies
                    .iter()
                    .all(|d| ids.contains_key(d.as_str())),
            "unresolved dependency"
        );
        let class = obj.kind.clone();
        let label = obj.label.clone().context("missing native label")?;
        let sketch = if class == "Sketcher::SketchObject" {
            Some(sketch(n)?)
        } else {
            None
        };
        if class == "App::VarSet" {
            ensure!(
                set.replace((key.to_owned(), label.clone())).is_none(),
                "ambiguous VarSet"
            );
        }
        let f = Feature {
            id: *ids.get(key).context("missing object ID")?,
            class,
            label,
            sketch,
            dependencies: obj.dependencies.clone(),
            links_sha256: links(n)?,
        };
        ensure!(
            objects.insert(key.to_owned(), f).is_none(),
            "duplicate feature"
        );
    }
    ensure!(objects.len() == ids.len(), "missing native object data");
    let (owner, label) = set.context("missing VarSet")?;
    ensure!(
        variable_name(&label) && objects.values().filter(|x| x.label == label).count() == 1,
        "ambiguous VarSet label"
    );
    let mut pending: BTreeMap<String, Names> = BTreeMap::new();
    let mut vars = BTreeMap::new();
    for v in observed.variables {
        let q = v.saved.context("unknown FreeCAD quantity")?;
        ensure!(
            variable_name(&v.name)
                && v.id == format!("{owner}.{}", v.name)
                && matches!(q.unit, "mm" | "deg")
                && v.kind != Kind::Unsupported,
            "unbound variable"
        );
        vars.insert(
            v.id,
            Quantity {
                value: q.value,
                unit: q.unit.to_owned(),
            },
        );
    }
    let mut formulas = BTreeMap::new();
    for e in observed.expressions {
        let q = e.saved.context("unsupported expression quantity")?;
        ensure!(
            e.unresolved.is_empty() && !e.references.is_empty(),
            "unresolved formula"
        );
        if vars.contains_key(&e.target) {
            pending.insert(e.target.clone(), e.references.clone());
        }
        let f = Formula {
            expression: e.expression,
            references: e.references,
            result: Quantity {
                value: q.value,
                unit: q.unit.to_owned(),
            },
        };
        eval(&owner, &label, &e.target, &f, &vars)?;
        ensure!(formulas.insert(e.target, f).is_none(), "duplicate formula");
    }
    while !pending.is_empty() {
        let keys: Names = pending.keys().cloned().collect();
        pending.retain(|_, deps| !deps.is_disjoint(&keys));
        ensure!(pending.len() < keys.len(), "cyclic VarSet");
    }
    Ok(Graph {
        document_uid: uid,
        owner,
        owner_label: label,
        variables: vars,
        formulas,
        objects,
    })
}
