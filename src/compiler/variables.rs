//! Read-only FreeCAD variables and dependency evidence. An XML property
//! value is a saved observation. It is never authority to rewrite a model.
use crate::{digest, freecad};
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

type Names = BTreeSet<String>;

#[derive(Debug, Serialize)]
pub struct Report {
    pub schema: String,
    pub source_sha256: String,
    pub read_only: bool,
    pub variables: Vec<Variable>,
    pub expressions: Vec<Dependency>,
    pub objects: BTreeMap<String, Object>,
    pub limitations: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct Object {
    pub kind: String,
    pub label: Option<String>,
    pub dependencies: Names,
    /// Archive member names, including potentially empty shape placeholders.
    pub caches: Names,
}

#[derive(Debug, Serialize)]
pub struct Variable {
    /// Internal object name and property or cell address, independent of labels.
    pub id: String,
    pub name: String,
    pub property_type: String,
    pub source: String,
    pub kind: Kind,
    pub saved: Option<Quantity>,
    pub direct_targets: Names,
    /// Transitive expression targets, followed through local object dependencies.
    pub downstream_objects: Names,
}

#[derive(Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Literal,
    Formula,
    Unsupported,
}

#[derive(Debug, Serialize)]
pub struct Quantity {
    pub value: f64,
    pub unit: &'static str,
}

#[derive(Debug, Serialize)]
pub struct Dependency {
    pub target: String,
    pub expression: String,
    pub references: Names,
    pub unresolved: Names,
    pub saved: Option<Quantity>,
}

type Item<'a> = Node<'a, 'a>;

fn field<'a>(node: Item<'a>, name: &str) -> Result<&'a str> {
    node.attribute(name)
        .filter(|s| !s.is_empty())
        .with_context(|| format!("missing {}.{name}", node.tag_name().name()))
}

fn child<'a>(n: Item<'a>, tag: &str) -> Option<Item<'a>> {
    n.children().find(|n| n.has_tag_name(tag))
}

fn property<'a>(obj: Item<'a>, name: &str) -> Option<Item<'a>> {
    child(obj, "Properties")?
        .children()
        .find(|n| n.has_tag_name("Property") && n.attribute("name") == Some(name))
}

fn quantity(text: &str, unit: &'static str) -> Option<Quantity> {
    let value = text.trim().parse::<f64>().ok()?;
    value.is_finite().then_some(Quantity { value, unit })
}

fn literal(text: &str) -> Option<Quantity> {
    let raw = text.strip_prefix('=').unwrap_or(text).trim();
    for unit in ["mm", "deg", "rad"] {
        if let Some(value) = raw.strip_suffix(unit) {
            return quantity(value, unit);
        }
    }
    quantity(raw, "unitless")
}

fn property_number(p: Item<'_>) -> Option<Quantity> {
    let unit = match p.attribute("type")? {
        "App::PropertyLength" | "App::PropertyDistance" => "mm",
        "App::PropertyAngle" => "deg",
        "App::PropertyFloat" | "App::PropertyInteger" => "unitless",
        "App::PropertyQuantityConstraint" if matches!(p.attribute("name")?, "Size" | "Radius") => {
            "mm"
        }
        _ => return None,
    };
    quantity(
        p.children().find(|n| n.is_element())?.attribute("value")?,
        unit,
    )
}

/// FreeCAD stores sketch angular constraints in radians. Variable properties
/// may use degrees, so the original unit is part of each observation.
fn cached(obj: Item<'_>, path: &str) -> Option<Quantity> {
    if let Some(index) = path
        .strip_prefix("Constraints[")
        .and_then(|s| s.strip_suffix(']'))
    {
        let p = property(obj, "Constraints")?;
        let c = child(p, "ConstraintList")?
            .children()
            .filter(|n| n.has_tag_name("Constrain"))
            .nth(index.parse().ok()?)?;
        let unit = match c.attribute("Type")? {
            "6" | "7" | "8" | "11" | "18" => "mm",
            "9" => "rad",
            _ => return None,
        };
        return quantity(c.attribute("Value")?, unit);
    }
    if path == ".AttachmentOffset.Base.z" {
        let p = property(obj, "AttachmentOffset")?;
        return quantity(child(p, "PropertyPlacement")?.attribute("Pz")?, "mm");
    }
    property_number(property(obj, path)?)
}

fn key(owner: &str, field: &str) -> String {
    format!("{owner}.{}", field.trim_start_matches('.'))
}

#[derive(Default)]
struct Index {
    labels: BTreeMap<String, Option<String>>,
    names: BTreeMap<String, String>,
    variables: BTreeMap<String, Variable>,
    formulas: BTreeMap<String, (String, String, Option<Quantity>)>,
    limitations: Names,
}

impl Index {
    fn formula(
        &mut self,
        owner: &str,
        path: &str,
        text: &str,
        saved: Option<Quantity>,
    ) -> Result<()> {
        let id = key(owner, path);
        ensure!(
            text.len() <= 16384 && path.len() <= 512 && self.formulas.len() < 16384,
            "expression report limit"
        );
        ensure!(
            self.formulas
                .insert(id.clone(), (owner.into(), text.into(), saved))
                .is_none(),
            "ambiguous expression {id}"
        );
        Ok(())
    }

    fn variable(
        &mut self,
        owner: &str,
        property: &str,
        alias: &str,
        ty: &str,
        source: &str,
        saved: Option<Quantity>,
    ) -> Result<()> {
        ensure!(
            property.len() <= 256
                && alias.len() <= 256
                && source.len() <= 16384
                && self.variables.len() < 4096,
            "variable report limit"
        );
        let id = key(owner, property);
        for name in [property, alias] {
            let previous = self.names.insert(key(owner, name), id.clone());
            ensure!(
                previous.is_none_or(|v| v == id),
                "ambiguous variable {owner}.{name}"
            );
        }
        let kind = if self.formulas.contains_key(&id) {
            Kind::Formula
        } else if saved.is_some() {
            Kind::Literal
        } else {
            Kind::Unsupported
        };
        if kind == Kind::Unsupported {
            self.limitations.insert(
                "Some inputs have unrecognized types or units. Their source text is retained."
                    .into(),
            );
        }
        let v = Variable {
            id: id.clone(),
            name: alias.into(),
            property_type: ty.into(),
            source: source.into(),
            kind,
            saved,
            direct_targets: Names::new(),
            downstream_objects: Names::new(),
        };
        ensure!(
            self.variables.insert(id.clone(), v).is_none(),
            "duplicate variable {id}"
        );
        Ok(())
    }

    fn scan(&mut self, owner: &str, obj: Item<'_>, record: &mut Object) -> Result<()> {
        let Some(props) = child(obj, "Properties") else {
            self.limitations
                .insert("Missing object properties may hide further dependencies.".into());
            return Ok(());
        };
        if let Some(label) = property(obj, "Label")
            .and_then(|p| child(p, "String"))
            .and_then(|s| s.attribute("value"))
            .filter(|s| !s.is_empty())
        {
            record.label = Some(label.into());
            self.labels
                .entry(label.into())
                .and_modify(|v| *v = None)
                .or_insert_with(|| Some(owner.into()));
        }
        for n in props.descendants().filter(Node::is_element) {
            match n.tag_name().name() {
                "Expression" => {
                    let path = field(n, "path")?;
                    self.formula(owner, path, field(n, "expression")?, cached(obj, path))?;
                }
                "Part" | "ElementMap2" => {
                    if let Some(name) = n.attribute("file").filter(|f| !f.is_empty()) {
                        record.caches.insert(name.into());
                    }
                }
                "XLink" if n.attribute("file").is_some_and(|s| !s.is_empty()) => {
                    self.limitations
                        .insert("External document links were not followed.".into());
                }
                _ => (),
            }
        }
        match record.kind.as_str() {
            "App::VarSet" => {
                for p in props.children().filter(|n| n.has_tag_name("Property")) {
                    let name = field(p, "name")?;
                    if matches!(name, "Label" | "Label2" | "Visibility" | "ExpressionEngine") {
                        continue;
                    }
                    let raw = p
                        .children()
                        .find(|n| n.is_element())
                        .and_then(|v| v.attribute("value"))
                        .unwrap_or("");
                    self.variable(
                        owner,
                        name,
                        name,
                        field(p, "type")?,
                        raw,
                        property_number(p),
                    )?;
                }
            }
            "Spreadsheet::Sheet" => {
                for cell in props.descendants().filter(|n| n.has_tag_name("Cell")) {
                    let address = field(cell, "address")?;
                    let text = cell.attribute("content").unwrap_or("");
                    let alias = cell.attribute("alias").filter(|s| !s.is_empty());
                    let saved = literal(text);
                    if saved.is_none() && text.starts_with('=') {
                        self.formula(owner, address, text, None)?;
                    } else if saved.is_none() && alias.is_none() {
                        continue;
                    }
                    self.variable(
                        owner,
                        address,
                        alias.unwrap_or(address),
                        "Spreadsheet::Cell",
                        text,
                        saved,
                    )?;
                }
            }
            kind if kind.contains("Python") => {
                self.limitations.insert(format!("Scripted object {owner} ({kind}) was not executed. Its dependencies may be incomplete."));
            }
            _ => (),
        }
        Ok(())
    }

    /// Recognize only direct names, unambiguous labels and simple arithmetic.
    /// Missing references are recorded explicitly and never treated as inputs.
    fn reference(&self, owner: &str, token: &str) -> Option<&String> {
        let (owner, name) = if let Some(label) = token.strip_prefix("<<") {
            let (label, name) = label.split_once(">>.")?;
            (self.labels.get(label)?.as_deref()?, name)
        } else {
            token.split_once('.').unwrap_or((owner, token))
        };
        if name.contains('.') || name.is_empty() {
            return None;
        }
        self.names.get(&key(owner, name))
    }

    fn finish(&mut self, objects: &BTreeMap<String, Object>) -> Result<Vec<Dependency>> {
        let mut expressions = Vec::new();
        for (target, (owner, expression, saved)) in std::mem::take(&mut self.formulas) {
            let mut references = Names::new();
            let mut unresolved = Names::new();
            let text = expression.strip_prefix('=').unwrap_or(&expression);
            for token in text
                .split(['+', '-', '*', '/', '(', ')'])
                .map(str::trim)
                .filter(|t| !t.is_empty())
            {
                if literal(token).is_some() {
                    continue;
                }
                if let Some(id) = self.reference(&owner, token) {
                    references.insert(id.clone());
                } else {
                    unresolved.insert(token.to_owned());
                }
            }
            if !unresolved.is_empty() {
                self.limitations.insert("Some expression operands are unresolved. A missing reference does not establish independence.".into());
            }
            for id in &references {
                self.variables
                    .get_mut(id)
                    .context("missing variable")?
                    .direct_targets
                    .insert(target.clone());
            }
            expressions.push(Dependency {
                target,
                expression,
                references,
                unresolved,
                saved,
            });
        }
        let mut reverse: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
        for (name, record) in objects {
            for dep in &record.dependencies {
                reverse.entry(dep).or_default().push(name);
                if !objects.contains_key(dep) {
                    self.limitations
                        .insert("Some dependency targets are outside this document.".into());
                }
            }
        }
        let mut budget = 500_000usize;
        let mut impact = BTreeMap::new();
        for v in self.variables.values() {
            let mut downstream = Names::new();
            let mut seen = BTreeSet::new();
            let mut pending = vec![v.id.as_str()];
            while let Some(id) = pending.pop() {
                budget = budget.checked_sub(1).context("dependency report limit")?;
                if !seen.insert(id) {
                    continue;
                }
                if let Some(input) = self.variables.get(id) {
                    for target in &input.direct_targets {
                        pending.push(if self.variables.contains_key(target) {
                            target.as_str()
                        } else {
                            target.split_once('.').context("invalid property path")?.0
                        });
                    }
                } else {
                    downstream.insert(id.into());
                    if let Some(next) = reverse.get(id) {
                        pending.extend(next.iter().copied());
                    }
                }
            }
            impact.insert(v.id.clone(), downstream);
        }
        for (id, downstream) in impact {
            self.variables.get_mut(&id).unwrap().downstream_objects = downstream;
        }
        Ok(expressions)
    }
}

/// Inspect saved variables without interpreting executable objects, evaluating
/// expressions, following external files or granting any write capability.
pub fn inspect(bytes: &[u8]) -> Result<Report> {
    let xml = freecad::xml(bytes)?;
    let doc = Document::parse(&xml)?;
    let root = doc.root_element();
    ensure!(root.has_tag_name("Document"), "invalid FreeCAD document");
    let declarations = child(root, "Objects").context("missing object declarations")?;
    let data = child(root, "ObjectData").context("missing object data")?;
    let mut objects = BTreeMap::new();
    let mut index = Index::default();
    for obj in declarations.children().filter(|o| o.has_tag_name("Object")) {
        let name = field(obj, "name")?;
        ensure!(
            objects.len() < 16384 && name.len() <= 256 && !name.contains('.'),
            "invalid or excessive object names"
        );
        let item = Object {
            kind: field(obj, "type")?.into(),
            label: None,
            dependencies: Names::new(),
            caches: Names::new(),
        };
        ensure!(
            objects.insert(name.to_owned(), item).is_none(),
            "duplicate object {name}"
        );
    }
    let mut owners = Names::new();
    for deps in declarations
        .children()
        .filter(|o| o.has_tag_name("ObjectDeps"))
    {
        let name = field(deps, "Name")?;
        ensure!(
            owners.insert(name.into()),
            "duplicate object dependencies for {name}"
        );
        let obj = objects.get_mut(name).context("unknown dependency owner")?;
        let mut count = 0;
        for dep in deps.children().filter(|d| d.has_tag_name("Dep")) {
            count += 1;
            obj.dependencies.insert(field(dep, "Name")?.into());
        }
        if deps
            .attribute("Count")
            .and_then(|n| n.parse::<usize>().ok())
            != Some(count)
        {
            index
                .limitations
                .insert("Object dependency counts disagree with the saved graph.".into());
        }
    }
    if owners.len() != objects.len() {
        index
            .limitations
            .insert("The saved object dependency graph is incomplete.".into());
    }
    let mut visited = Names::new();
    for obj in data.children().filter(|o| o.has_tag_name("Object")) {
        let name = field(obj, "name")?;
        ensure!(visited.insert(name.into()), "duplicate object data {name}");
        index.scan(
            name,
            obj,
            objects.get_mut(name).context("unknown object owner")?,
        )?;
    }
    ensure!(!index.variables.is_empty(), "no saved FreeCAD variables");
    if visited.len() != objects.len() {
        index
            .limitations
            .insert("Some declared objects have no saved properties.".into());
    }
    let expressions = index.finish(&objects)?;
    index.limitations.insert(
        "Values and references come from the saved document. No solver or formula was run.".into(),
    );
    index.limitations.insert("Downstream objects follow recorded expressions and reverse object dependencies, including structural links. Cache names may refer to empty placeholders.".into());
    Ok(Report {
        schema: "mcad.freecad-variables/1".into(),
        source_sha256: digest(bytes),
        read_only: true,
        variables: index.variables.into_values().collect(),
        expressions,
        objects,
        limitations: index.limitations.into_iter().collect(),
    })
}
