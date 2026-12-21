//! Coaxial through holes with a second, blind cylindrical cut. The sketch
//! constraints, support links and the terminal trimmed solid must agree.
//! These fields describe an editable local region only. The rest of each
//! body still belongs to the source feature tree.
mod element_map;
mod evidence;
#[cfg(test)]
mod tests;

use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Read},
};
use zip::ZipArchive;

type P = [f64; 3];
type N<'a> = Node<'a, 'a>;
type Zip<'a> = ZipArchive<Cursor<&'a [u8]>>;
const EPS: f64 = 1e-7;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Owner {
    pub feature: String,
    pub feature_id: u64,
    pub sketch: String,
    pub sketch_id: u64,
    pub diameter_constraint: usize,
    pub equal_constraints: Vec<usize>,
    pub geometry_ids: Vec<u64>,
    pub support: String,
    pub support_ref: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Guide {
    pub source: String,
    /// False denotes saved construction geometry with no live edge link.
    pub linked: bool,
    pub geometry_id: u64,
    pub constraint: usize,
    pub endpoints: [P; 2],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Pattern {
    pub body: String,
    pub body_id: u64,
    pub tip: String,
    pub through: String,
    pub counterbore: String,
    pub depth: String,
    pub centers: Vec<P>,
    /// Unit vector directed from the counterbore entrance into the material.
    pub axis: P,
    pub thickness: f64,
    pub through_mm: f64,
    pub counterbore_mm: f64,
    pub depth_mm: f64,
    /// Conservative common patch radius in the terminal solid.
    pub safe_radius_mm: f64,
    pub through_owner: Owner,
    pub counterbore_owner: Owner,
    /// Through sketch construction references. A saved line without a live
    /// attachment is retained here and never advertised as an editable link.
    pub guides: Vec<Guide>,
    /// Saved geometric references, ordered with centers and geometry ids.
    pub references: Vec<String>,
}

fn one<T>(mut i: impl Iterator<Item = T>, what: &str) -> Result<T> {
    let result = i.next().with_context(|| format!("missing {what}"))?;
    ensure!(i.next().is_none(), "ambiguous {what}");
    Ok(result)
}
fn attr<'a>(n: N<'a>, name: &str) -> Result<&'a str> {
    n.attribute(name).with_context(|| format!("missing {name}"))
}
fn child<'a>(n: N<'a>, tag: &str) -> Result<N<'a>> {
    one(n.children().filter(|c| c.has_tag_name(tag)), tag)
}
fn prop<'a>(obj: N<'a>, name: &str) -> Result<N<'a>> {
    one(
        child(obj, "Properties")?
            .children()
            .filter(|c| c.has_tag_name("Property") && c.attribute("name") == Some(name)),
        name,
    )
}
fn node<'a>(obj: N<'a>, name: &str, tag: &str) -> Result<N<'a>> {
    child(prop(obj, name)?, tag)
}
fn value<'a>(obj: N<'a>, name: &str, tag: &str) -> Result<&'a str> {
    attr(node(obj, name, tag)?, "value")
}
fn list<'a>(n: N<'a>, tag: &str) -> Result<Vec<N<'a>>> {
    let items: Vec<_> = n.children().filter(Node::is_element).collect();
    ensure!(
        items.len() == attr(n, "count")?.parse::<usize>()?
            && items.iter().all(|c| c.has_tag_name(tag)),
        "inconsistent {tag} list"
    );
    Ok(items)
}
fn expressions(obj: N<'_>) -> Result<Vec<N<'_>>> {
    list(
        node(obj, "ExpressionEngine", "ExpressionEngine")?,
        "Expression",
    )
}
fn number(n: N<'_>, name: &str) -> Result<f64> {
    let v = attr(n, name)?.parse::<f64>()?;
    ensure!(v.is_finite() && v.abs() <= 1e7, "invalid {name}");
    Ok(v)
}
fn xyz(n: N<'_>, names: [&str; 3]) -> Result<P> {
    Ok([
        number(n, names[0])?,
        number(n, names[1])?,
        number(n, names[2])?,
    ])
}
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < EPS
}
fn same(a: P, b: P) -> bool {
    (0..3).all(|i| close(a[i], b[i]))
}
fn identity(obj: N<'_>) -> Result<()> {
    identity_placement(obj, "Placement")
}
fn identity_placement(obj: N<'_>, name: &str) -> Result<()> {
    let n = node(obj, name, "PropertyPlacement")?;
    ensure!(
        same(xyz(n, ["Px", "Py", "Pz"])?, [0.; 3])
            && same(xyz(n, ["Q0", "Q1", "Q2"])?, [0.; 3])
            && close(number(n, "Q3")?.abs(), 1.),
        "nonidentity object placement"
    );
    Ok(())
}
fn read(zip: &mut Zip<'_>, name: &str) -> Result<Vec<u8>> {
    let f = zip.by_name(name)?;
    ensure!(
        f.is_file() && !f.is_symlink() && f.size() <= 64 << 20,
        "invalid pocket member"
    );
    let mut raw = vec![];
    f.take((64 << 20) + 1).read_to_end(&mut raw)?;
    ensure!(raw.len() <= 64 << 20, "oversized pocket member");
    Ok(raw)
}

struct Graph<'a> {
    decl: BTreeMap<&'a str, N<'a>>,
    data: BTreeMap<&'a str, N<'a>>,
    objects: N<'a>,
}
impl<'a> Graph<'a> {
    fn new(doc: N<'a>) -> Result<Self> {
        let mut decl = BTreeMap::new();
        let mut ids = BTreeSet::new();
        let mut data = BTreeMap::new();
        let objects = child(doc, "Objects")?;
        let saved = child(doc, "ObjectData")?;
        for obj in objects.children().filter(|c| c.has_tag_name("Object")) {
            let name = attr(obj, "name")?;
            let id = attr(obj, "id")?.parse::<u64>()?;
            ensure!(
                id != 0
                    && ids.insert(id)
                    && !name.is_empty()
                    && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
                    && decl.insert(name, obj).is_none(),
                "ambiguous FreeCAD object"
            );
            ensure!(
                ["Invalid", "Touched"]
                    .into_iter()
                    .all(|flag| matches!(obj.attribute(flag), None | Some("0" | "false"))),
                "pocket graph requires a clean recompute"
            );
        }
        for obj in saved.children().filter(|c| c.has_tag_name("Object")) {
            ensure!(
                data.insert(attr(obj, "name")?, obj).is_none(),
                "duplicate object data"
            );
        }
        ensure!(
            decl.len() <= 1024
                && decl.keys().eq(data.keys())
                && attr(objects, "Count")?.parse::<usize>()? == decl.len()
                && attr(saved, "Count")?.parse::<usize>()? == data.len(),
            "invalid object inventory"
        );
        Ok(Self {
            decl,
            data,
            objects,
        })
    }
    fn depends(&self, name: &str, expected: &[&str]) -> Result<()> {
        let row = one(
            self.objects
                .children()
                .filter(|n| n.has_tag_name("ObjectDeps") && n.attribute("Name") == Some(name)),
            "dependency owner",
        )?;
        let deps = row
            .children()
            .filter(Node::is_element)
            .map(|n| {
                ensure!(n.has_tag_name("Dep"), "unknown dependency");
                attr(n, "Name")
            })
            .collect::<Result<Vec<_>>>()?;
        ensure!(
            attr(row, "Count")?.parse::<usize>()? == deps.len()
                && deps.into_iter().collect::<BTreeSet<_>>() == expected.iter().copied().collect(),
            "unexpected dependencies for {name}"
        );
        Ok(())
    }
    fn get(&self, name: &str, kind: &str) -> Result<N<'a>> {
        ensure!(
            attr(*self.decl.get(name).context("unresolved feature")?, "type")? == kind,
            "wrong feature type for {name}"
        );
        Ok(self.data[name])
    }
    fn id(&self, name: &str) -> Result<u64> {
        Ok(attr(*self.decl.get(name).context("undeclared object")?, "id")?.parse()?)
    }
    fn kind(&self, name: &str) -> Option<&str> {
        self.decl.get(name)?.attribute("type")
    }
    fn driver(&self, expr: &str, mm: f64) -> Result<String> {
        let (prefix, key) = expr
            .split_once('.')
            .context("expected direct VarSet reference")?;
        ensure!(
            !key.is_empty() && key.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'),
            "expected literal property name"
        );
        let owner =
            if let Some(label) = prefix.strip_prefix("<<").and_then(|s| s.strip_suffix(">>")) {
                one(
                    self.data
                        .iter()
                        .filter(|(_, obj)| value(**obj, "Label", "String").ok() == Some(label))
                        .map(|(&k, _)| k),
                    "VarSet label",
                )?
            } else {
                prefix
            };
        let var = self.get(owner, "App::VarSet")?;
        let p = prop(var, key)?;
        ensure!(
            attr(p, "type")? == "App::PropertyLength"
                && attr(p, "ro")? == "0"
                && attr(p, "hide")? == "0"
                && close(number(child(p, "Float")?, "value")?, mm)
                && mm > EPS,
            "diameter/depth must match a writable length"
        );
        ensure!(
            expressions(var)?
                .iter()
                .all(|e| e.attribute("path") != Some(key)),
            "indirect length driver"
        );
        // Deny any other formula consuming this field, including a second
        // occurrence via another alias. A coordinated change would need a
        // wider authored projection.
        let mut uses = 0;
        for obj in self.data.values() {
            for e in obj.descendants().filter(|n| n.has_tag_name("Expression")) {
                for word in
                    attr(e, "expression")?.split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
                {
                    uses += usize::from(word == key);
                }
            }
        }
        ensure!(uses == 1, "shared length needs a wider projection");
        Ok(format!("{owner}.{key}"))
    }
}

struct Section<'a> {
    sketch: N<'a>,
    support: N<'a>,
    owner: Owner,
    diameter_key: String,
    diameter: f64,
    centers: BTreeMap<usize, (P, u64)>,
    origin: P,
    axis: P,
}
fn circle(g: N<'_>, origin: P, diameter: f64) -> Result<P> {
    ensure!(
        attr(g, "type")? == "Part::GeomCircle",
        "profile contains noncircular edges"
    );
    let c = child(g, "Circle")?;
    let local = xyz(c, ["CenterX", "CenterY", "CenterZ"])?;
    ensure!(
        close(local[2], 0.)
            && same(xyz(c, ["NormalX", "NormalY", "NormalZ"])?, [0., 0., 1.])
            && close(2. * number(c, "Radius")?, diameter),
        "stored circle disagrees with diameter"
    );
    // The admitted plane is a translated XY plane with local Y reversed.
    Ok([origin[0] + local[0], origin[1] - local[1], origin[2]])
}
fn mode(g: N<'_>) -> Result<bool> {
    let c = attr(child(g, "Construction")?, "value")?;
    let x = one(
        child(g, "GeoExtensions")?
            .children()
            .filter(|x| x.attribute("type") == Some("Sketcher::SketchGeometryExtension")),
        "geometry flags",
    )?;
    let flags = u32::from_str_radix(attr(x, "geometryModeFlags")?, 2)?;
    ensure!(
        matches!((c, flags), ("1", 2) | ("0", 0))
            && attr(x, "internalGeometryType")? == "0"
            && attr(x, "id")? == attr(g, "id")?,
        "inconsistent construction flags"
    );
    Ok(c == "0")
}

fn endpoints(g: N<'_>, origin: P) -> Result<[P; 2]> {
    ensure!(
        attr(g, "type")? == "Part::GeomLineSegment" && !mode(g)?,
        "unsupported center anchor"
    );
    let line = child(g, "LineSegment")?;
    let point = |keys| -> Result<P> {
        let [x, y, z] = xyz(line, keys)?;
        ensure!(close(z, 0.), "nonplanar construction line");
        Ok([origin[0] + x, origin[1] - y, origin[2]])
    };
    let pair = [
        point(["StartX", "StartY", "StartZ"])?,
        point(["EndX", "EndY", "EndZ"])?,
    ];
    ensure!(!same(pair[0], pair[1]), "zero length guide");
    Ok(pair)
}

fn endpoint(pair: [P; 2], pos: &str) -> Result<P> {
    match pos {
        "1" => Ok(pair[0]),
        "2" => Ok(pair[1]),
        _ => anyhow::bail!("invalid line endpoint"),
    }
}

fn anchor<'a>(
    g: N<'a>,
    owner: &str,
    link: Option<N<'_>>,
    map: &element_map::ElementMap,
) -> Result<&'a str> {
    let ext = one(
        child(g, "GeoExtensions")?
            .children()
            .filter(|x| x.attribute("type") == Some("Sketcher::ExternalGeometryExtension")),
        "external edge reference",
    )?;
    let source = attr(g, "ref")?;
    let flags = attr(ext, "Flags")?;
    ensure!(
        source == attr(ext, "Ref")?
            && source.starts_with(&format!("{owner}.;#"))
            && g.attribute("flags").unwrap_or("0") == flags
            && !mode(g)?,
        "detached external geometry"
    );
    if let Some(reference) = link {
        map.check(reference, "Edge")?;
        let suffix = format!(".{}", attr(reference, "sub")?);
        let key = attr(reference, "shadow")?
            .strip_suffix(&suffix)
            .context("missing referenced edge")?;
        ensure!(
            attr(reference, "obj")? == owner && source == format!("{owner}.{key}") && flags == "0",
            "unbound external geometry"
        );
    } else {
        ensure!(flags == "8", "missing live attachment");
    }
    Ok(source)
}

fn guides(a: &Section<'_>, map: &element_map::ElementMap) -> Result<Vec<Guide>> {
    let external = list(node(a.sketch, "ExternalGeo", "GeometryList")?, "Geometry")?;
    let references = list(node(a.sketch, "ExternalGeometry", "LinkSubList")?, "Link")?;
    let geometry = list(node(a.sketch, "Geometry", "GeometryList")?, "Geometry")?;
    let constraints = list(
        node(a.sketch, "Constraints", "ConstraintList")?,
        "Constrain",
    )?;
    let mut lines = Vec::new();
    ensure!(
        external.len() >= 2 && (references.is_empty() || references.len() + 2 == external.len()),
        "unsupported mixed attachment modes"
    );
    for (i, &g) in external[2..].iter().enumerate() {
        let link = references.get(i).copied();
        let source = anchor(g, &a.owner.support, link, map)?;
        let ends = endpoints(g, a.origin)?;
        let key = format!("-{}", i + 3);
        let (constraint, c) = one(
            constraints.iter().copied().enumerate().filter(|(_, c)| {
                ["First", "Second", "Third"]
                    .into_iter()
                    .any(|name| c.attribute(name) == Some(&key))
            }),
            "guide endpoint relation",
        )?;
        ensure!(
            attr(c, "Type")? == "1"
                && attr(c, "IsActive")? == "1"
                && attr(c, "IsDriving")? == "1"
                && attr(c, "Second")? == key,
            "unresolved guide attachment"
        );
        let line = geometry
            .get(attr(c, "First")?.parse::<usize>()?)
            .context("missing guide anchor")?;
        ensure!(
            same(
                endpoint(endpoints(*line, a.origin)?, attr(c, "FirstPos")?)?,
                endpoint(ends, attr(c, "SecondPos")?)?
            ),
            "guide and construction endpoints disagree"
        );
        lines.push(Guide {
            source: source.into(),
            linked: link.is_some(),
            geometry_id: attr(g, "id")?.parse()?,
            constraint,
            endpoints: ends,
        });
    }
    Ok(lines)
}
fn section<'a>(graph: &Graph<'a>, name: &str, mode_code: &str) -> Result<Section<'a>> {
    let pocket = graph.get(name, "PartDesign::Pocket")?;
    identity(pocket)?;
    ensure!(
        value(pocket, "Type", "Integer")? == mode_code
            && value(pocket, "SideType", "Integer")? == "0"
            && value(pocket, "AlongSketchNormal", "Bool")? == "true",
        "unsupported pocket extent"
    );
    for k in ["Reversed", "Suppressed", "Midplane", "UseCustomVector"] {
        ensure!(
            value(pocket, k, "Bool")? == "false",
            "unsupported pocket flag {k}"
        );
    }
    for k in ["Offset", "TaperAngle"] {
        ensure!(
            number(node(pocket, k, "Float")?, "value")? == 0.,
            "unsupported pocket setting {k}"
        );
    }
    let profile = node(pocket, "Profile", "LinkSub")?;
    let sketch_name = attr(profile, "value")?;
    ensure!(
        attr(profile, "count")? == "1" && attr(child(profile, "Sub")?, "value")?.is_empty(),
        "partial sketch selection"
    );
    let reference = node(pocket, "ReferenceAxis", "LinkSub")?;
    ensure!(
        attr(reference, "value")? == sketch_name
            && attr(reference, "count")? == "1"
            && attr(child(reference, "Sub")?, "value")? == "N_Axis",
        "unbound pocket axis"
    );
    let sketch = graph.get(sketch_name, "Sketcher::SketchObject")?;
    identity_placement(sketch, "AttachmentOffset")?;
    ensure!(
        value(sketch, "MapReversed", "Bool")? == "false"
            && value(sketch, "AttacherType", "String")? == "Attacher::AttachEnginePlane",
        "unsupported attachment mode"
    );
    let support = one(
        list(node(sketch, "AttachmentSupport", "LinkSubList")?, "Link")?.into_iter(),
        "sketch support",
    )?;
    let support_name = value(pocket, "BaseFeature", "Link")?;
    ensure!(
        attr(support, "obj")? == support_name
            && attr(support, "sub")?.starts_with("Face")
            && value(sketch, "FullyConstrained", "Bool")? == "true"
            && value(sketch, "MapMode", "Integer")? == "5",
        "unsupported or unconstrained sketch"
    );
    let place = node(sketch, "Placement", "PropertyPlacement")?;
    let origin = xyz(place, ["Px", "Py", "Pz"])?;
    let axis = xyz(
        node(pocket, "Direction", "PropertyVector")?,
        ["valueX", "valueY", "valueZ"],
    )?;
    ensure!(
        same(axis, [0., 0., 1.])
            && close(number(place, "Q0")?.abs(), 1.)
            && same(xyz(place, ["Q1", "Q2", "Q3"])?, [0.; 3]),
        "only +Z pockets on downward XY sketches are supported"
    );
    let rules = list(node(sketch, "Constraints", "ConstraintList")?, "Constrain")?;
    let (index, c) = one(
        rules
            .iter()
            .copied()
            .enumerate()
            .filter(|(_, c)| c.attribute("Type") == Some("18")),
        "diameter constraint",
    )?;
    ensure!(
        attr(c, "IsDriving")? == "1"
            && attr(c, "IsActive")? == "1"
            && attr(c, "FirstPos")? == "0"
            && attr(c, "Second")? == "-2000"
            && attr(c, "Third")? == "-2000",
        "expected active driving diameter"
    );
    let diameter = number(c, "Value")?;
    let path = format!("Constraints[{index}]");
    let expr = one(
        expressions(sketch)?
            .into_iter()
            .filter(|e| e.attribute("path") == Some(&path)),
        "diameter expression",
    )?;
    let diameter_key = graph.driver(attr(expr, "expression")?, diameter)?;
    let mut centers = BTreeMap::new();
    let mut ids = BTreeSet::new();
    let geometry = list(node(sketch, "Geometry", "GeometryList")?, "Geometry")?;
    for (i, &g) in geometry.iter().enumerate() {
        let id = attr(g, "id")?.parse::<u64>()?;
        ensure!(
            id != 0 && ids.insert(id),
            "duplicate sketch geometry identity"
        );
        if mode(g)? {
            centers.insert(i, (circle(g, origin, diameter)?, id));
        }
    }
    let root = attr(c, "First")?.parse::<usize>()?;
    ensure!(
        (1..=64).contains(&centers.len()) && centers.contains_key(&root),
        "diameter missing a profile circle"
    );
    let mut links = Vec::new();
    let mut positions = BTreeSet::new();
    for (i, c) in rules.iter().enumerate() {
        for (packed, keys) in [
            ("ElementIds", ["First", "Second", "Third"]),
            ("ElementPositions", ["FirstPos", "SecondPos", "ThirdPos"]),
        ] {
            let fields = keys
                .map(|k| attr(*c, k))
                .into_iter()
                .collect::<Result<Vec<_>>>()?;
            ensure!(
                attr(*c, packed)?.split_whitespace().eq(fields),
                "divergent constraint elements"
            );
        }
        let parse = |key| {
            c.attribute(key)
                .and_then(|s| s.parse::<usize>().ok())
                .filter(|id| centers.contains_key(id))
        };
        let a = parse("First");
        let b = parse("Second");
        ensure!(parse("Third").is_none(), "complex circle constraint");
        if a.is_none() && b.is_none() {
            continue;
        }
        ensure!(
            attr(*c, "IsActive")? == "1"
                && attr(*c, "IsDriving")? == "1"
                && attr(*c, "Third")? == "-2000"
                && attr(*c, "ThirdPos")? == "0",
            "inactive circle constraint"
        );
        match attr(*c, "Type")? {
            "1" if a.is_some() && attr(*c, "FirstPos")? == "3" && b.is_none() => {
                let k = a.context("missing circle")?;
                ensure!(positions.insert(k), "ambiguous center position");
                if mode_code == "1" {
                    let line = *geometry
                        .get(attr(*c, "Second")?.parse::<usize>()?)
                        .context("missing center anchor")?;
                    ensure!(
                        same(
                            endpoint(endpoints(line, origin)?, attr(*c, "SecondPos")?)?,
                            centers[&k].0
                        ),
                        "detached center anchor"
                    );
                }
            }
            "12" if attr(*c, "FirstPos")? == "0" && attr(*c, "SecondPos")? == "0" => {
                links.push((
                    i,
                    a.context("external radius binding")?,
                    b.context("external radius binding")?,
                ));
            }
            "18" if i == index => (),
            _ => anyhow::bail!("unsupported circle dependency"),
        }
    }
    ensure!(
        positions.len() == centers.len() && links.len() + 1 == centers.len(),
        "incomplete equal-circle pattern"
    );
    let mut reached = BTreeSet::from([root]);
    for _ in 0..links.len() {
        for &(_, a, b) in &links {
            if reached.contains(&a) || reached.contains(&b) {
                reached.extend([a, b]);
            }
        }
    }
    ensure!(reached.len() == centers.len(), "unbound circle diameter");
    let owner = Owner {
        feature: name.into(),
        feature_id: graph.id(name)?,
        sketch: sketch_name.into(),
        sketch_id: graph.id(sketch_name)?,
        diameter_constraint: index,
        equal_constraints: links.into_iter().map(|(i, _, _)| i).collect(),
        geometry_ids: centers.values().map(|&(_, id)| id).collect(),
        support: support_name.into(),
        support_ref: attr(support, "shadow")?.into(),
    };
    Ok(Section {
        sketch,
        support,
        owner,
        diameter_key,
        diameter,
        centers,
        origin,
        axis,
    })
}

fn pair(graph: &Graph<'_>, zip: &mut Zip<'_>, first: &str, last: &str) -> Result<Pattern> {
    let a = section(graph, first, "1")?;
    let mut b = section(graph, last, "0")?;
    ensure!(
        a.centers.len() == b.centers.len()
            && same(a.origin, b.origin)
            && same(a.axis, b.axis)
            && a.diameter < b.diameter - EPS
            && b.owner.support == first,
        "incompatible coaxial profiles"
    );
    let depth_obj = graph.data[last];
    ensure!(
        expressions(graph.data[first])?.is_empty(),
        "through length must remain dormant"
    );
    let depth_expr = one(expressions(depth_obj)?.into_iter(), "length control")?;
    ensure!(
        attr(depth_expr, "path")? == "Length",
        "expected a blind length control"
    );
    let depth_mm = number(node(depth_obj, "Length", "Float")?, "value")?;
    let depth = graph.driver(attr(depth_expr, "expression")?, depth_mm)?;
    ensure!(
        a.diameter_key != b.diameter_key && depth != a.diameter_key && depth != b.diameter_key,
        "coupled pocket drivers"
    );
    let support_map = element_map::ElementMap::read(graph, zip, &a.owner.support)?;
    let bore_map = element_map::ElementMap::read(graph, zip, first)?;
    let support_face = support_map.check(a.support, "Face")?;
    let first_face = bore_map.check(b.support, "Face")?;
    let guides = guides(&a, &support_map)?;
    let external = list(node(b.sketch, "ExternalGeo", "GeometryList")?, "Geometry")?;
    let refs = list(node(b.sketch, "ExternalGeometry", "LinkSubList")?, "Link")?;
    let constraints = list(
        node(b.sketch, "Constraints", "ConstraintList")?,
        "Constrain",
    )?;
    ensure!(
        refs.len() == b.centers.len() && external.len() == refs.len() + 2,
        "ambiguous center references"
    );
    let mut centers = Vec::new();
    let mut references = Vec::new();
    let mut used = BTreeSet::new();
    b.owner.geometry_ids.clear();
    for &(center, source_id) in a.centers.values() {
        let (&i, &(_, id)) = one(
            b.centers.iter().filter(|(_, v)| same(center, v.0)),
            "matching counterbore center",
        )?;
        let constraint = one(
            constraints.iter().copied().filter(|c| {
                c.attribute("Type") == Some("1")
                    && c.attribute("First").and_then(|v| v.parse().ok()) == Some(i)
            }),
            "center attachment",
        )?;
        let k = attr(constraint, "Second")?.parse::<i64>()?;
        ensure!(
            attr(constraint, "SecondPos")? == "3"
                && k <= -3
                && k >= -(external.len() as i64)
                && used.insert(k),
            "invalid center binding"
        );
        let idx = (-k - 3) as usize;
        let reference = refs[idx];
        let g = external[idx + 2];
        let shadow = attr(reference, "shadow")?;
        let anchor = anchor(g, first, Some(reference), &bore_map)?;
        let local_id = shadow
            .split(';')
            .nth(1)
            .and_then(|field| field.split_once(':'))
            .map(|(_, s)| s)
            .context("missing source sketch identity")?;
        ensure!(
            u64::from_str_radix(local_id, 16)? == source_id,
            "mismatched source sketch geometry"
        );
        ensure!(
            same(circle(g, b.origin, a.diameter)?, center),
            "detached counterbore reference"
        );
        centers.push(center);
        b.owner.geometry_ids.push(id);
        references.push(anchor.to_owned());
    }

    let required = [
        first,
        last,
        a.owner.sketch.as_str(),
        b.owner.sketch.as_str(),
    ];
    let mut owners = Vec::new();
    for (&name, &obj) in &graph.data {
        if graph.kind(name) != Some("PartDesign::Body") {
            continue;
        }
        let group = list(node(obj, "Group", "LinkList")?, "Link")?
            .into_iter()
            .map(|l| attr(l, "value"))
            .collect::<Result<Vec<_>>>()?;
        if required
            .iter()
            .all(|k| group.iter().filter(|g| *g == k).count() == 1)
        {
            owners.push((name, obj, group));
        }
    }
    let (body, obj, group) = one(owners.into_iter(), "owning body")?;
    ensure!(
        group.contains(&a.owner.support.as_str()),
        "support outside active body"
    );
    let mut sources = Vec::new();
    for key in [&a.diameter_key, &b.diameter_key, &depth] {
        let (source, _) = key.split_once('.').context("invalid driver")?;
        ensure!(group.contains(&source), "control outside active body");
        sources.push(source);
    }
    graph.depends(&a.owner.sketch, &[sources[0], &a.owner.support])?;
    graph.depends(&b.owner.sketch, &[sources[1], first])?;
    graph.depends(first, &[&a.owner.sketch, &a.owner.support, body])?;
    graph.depends(last, &[&b.owner.sketch, first, body, sources[2]])?;
    identity(obj)?;
    let tip = value(obj, "Tip", "Link")?;
    ensure!(
        value(obj, "Visibility", "Bool")? == "true" && group.contains(&tip),
        "body not visible or missing tip"
    );
    let mut chain = vec![tip];
    while let Some(&k) = chain.last() {
        if k == first {
            break;
        }
        let parent = value(
            *graph.data.get(k).context("feature chain unresolved")?,
            "BaseFeature",
            "Link",
        )?;
        ensure!(
            group.contains(&parent) && !chain.contains(&parent),
            "invalid body chain"
        );
        chain.push(parent);
    }
    ensure!(chain.contains(&last), "inactive counterbore");
    let mut shape = Pattern {
        body: body.into(),
        body_id: graph.id(body)?,
        tip: tip.into(),
        through: a.diameter_key,
        counterbore: b.diameter_key,
        depth,
        centers,
        axis: a.axis,
        thickness: 0.,
        through_mm: a.diameter,
        counterbore_mm: b.diameter,
        depth_mm,
        safe_radius_mm: 0.,
        through_owner: a.owner,
        counterbore_owner: b.owner,
        guides,
        references,
    };
    let mut cache = |name: &str| -> Result<Vec<u8>> {
        let source = *graph.data.get(name).context("missing shape owner")?;
        let file = attr(node(source, "Shape", "Part")?, "file")?;
        ensure!(file == format!("{name}.Shape.brp"), "unowned body cache");
        read(zip, file)
    };
    evidence::attest(&mut shape, cache(body)?, cache, &[support_face, first_face])?;
    Ok(shape)
}

/// Read only an already preflighted, isolated FreeCAD VarSet model. No
/// geometry across document links or assembled placements is inferred.
pub fn recover(bytes: &[u8]) -> Result<Vec<Pattern>> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(
        zip.len() <= 8192 && !zip.has_duplicate_names(),
        "invalid FreeCAD pocket archive"
    );
    let raw = read(&mut zip, "Document.xml")?;
    let tree = Document::parse(std::str::from_utf8(&raw)?)?;
    let graph = Graph::new(tree.root_element())?;
    let mut result = Vec::new();
    for (&last, &obj) in &graph.data {
        if graph.kind(last) != Some("PartDesign::Pocket")
            || value(obj, "Type", "Integer")? != "0"
            || !expressions(obj)?
                .iter()
                .any(|e| e.attribute("path") == Some("Length"))
        {
            continue;
        }
        let first = value(obj, "BaseFeature", "Link")?;
        if graph.kind(first) != Some("PartDesign::Pocket")
            || value(graph.data[first], "Type", "Integer")? != "1"
        {
            continue;
        }
        let sketch = graph.get(value(obj, "Profile", "LinkSub")?, "Sketcher::SketchObject")?;
        let external = list(node(sketch, "ExternalGeo", "GeometryList")?, "Geometry")?;
        if external.len() < 3
            || !external[2..]
                .iter()
                .all(|c| c.attribute("type") == Some("Part::GeomCircle"))
        {
            continue;
        }
        ensure!(
            result.is_empty(),
            "more than one pattern needs a joint clearance check"
        );
        result.push(
            pair(&graph, &mut zip, first, last)
                .with_context(|| format!("unverified counterbore {last}"))?,
        );
    }
    ensure!(!result.is_empty(), "no supported counterbore profile pair");
    Ok(result)
}
