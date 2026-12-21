//! Accept sheet inputs alone. A native re-save can add display data, attachment
//! defaults and recomputed caches. Never evaluate a formula from an edited file.
use super::{
    document,
    geometry::{Feature, Field, Length, Plan, Rotation},
};
use crate::freecad;
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use std::collections::{BTreeMap, BTreeSet};
use std::io::{Cursor, Read};
use zip::ZipArchive;

#[path = "loft_cache.rs"]
mod loft_cache;

fn attr<'a>(n: Node<'a, '_>, key: &str) -> Result<&'a str> {
    n.attribute(key).with_context(|| format!("missing {key}"))
}
fn child<'a, 'b>(n: Node<'a, 'b>, tag: &str) -> Result<Node<'a, 'b>> {
    let mut nodes = n.children().filter(|c| c.has_tag_name(tag));
    let elem = nodes.next().with_context(|| format!("missing {tag}"))?;
    ensure!(nodes.next().is_none(), "duplicate {tag}");
    Ok(elem)
}
fn keyed<'a, 'b>(n: Node<'a, 'b>, tag: &str, key: &str) -> Result<BTreeMap<&'a str, Node<'a, 'b>>> {
    let mut out = BTreeMap::new();
    for item in n.children().filter(|c| c.has_tag_name(tag)) {
        let name = attr(item, key)?;
        ensure!(out.insert(name, item).is_none(), "duplicate {tag} {name}");
    }
    let counter = if tag == "Expression" {
        "count"
    } else {
        "Count"
    };
    ensure!(
        attr(n, counter)?.parse::<usize>()? == out.len(),
        "incorrect {tag} count"
    );
    Ok(out)
}

// A host save can repeat a spreadsheet dependency for one feature. The
// serialized count must still cover the full list, including duplicates.
fn check_deps(node: Node<'_, '_>, expected: BTreeSet<&str>) -> Result<()> {
    let names = node
        .children()
        .filter(|c| c.has_tag_name("Dep"))
        .map(|n| attr(n, "Name"))
        .collect::<Result<Vec<_>>>()?;
    ensure!(
        names.len() == attr(node, "Count")?.parse::<usize>()?
            && names.into_iter().collect::<BTreeSet<_>>() == expected,
        "native dependencies changed"
    );
    Ok(())
}
type Props<'a, 'b> = BTreeMap<&'a str, Node<'a, 'b>>;
fn prop<'a, 'b>(map: &Props<'a, 'b>, name: &str, kind: &str, tag: &str) -> Result<Node<'a, 'b>> {
    let v = map.get(name).with_context(|| format!("missing {name}"))?;
    ensure!(
        attr(*v, "type")? == kind,
        "property type changed for {name}"
    );
    child(*v, tag)
}
fn numeric(n: Node<'_, '_>, key: &str) -> Result<f64> {
    let v = attr(n, key)?.parse::<f64>()?;
    ensure!(v.is_finite(), "invalid number in {key}");
    Ok(v)
}
fn close(x: f64, y: f64) -> bool {
    (x - y).abs() <= 1e-8_f64.max(x.abs().max(y.abs()) * 1e-12)
}
fn check_length(
    value: f64,
    dim: &Length,
    values: &BTreeMap<String, f64>,
    positive: bool,
    pending: bool,
) -> Result<()> {
    let proposal = dim.evaluate(values)?;
    ensure!(
        !positive || proposal > 1e-7,
        "invalid dimension after native edit"
    );
    // Only the original, cacheless document can have a new sheet value
    // alongside its old driven field. A native save must agree throughout.
    ensure!(
        close(value, proposal) || (pending && close(value, dim.nominal)),
        "stale driven field or native edit outside the sheet"
    );
    Ok(())
}
fn check_rotation(prop: Node<'_, '_>, expected: Rotation) -> Result<()> {
    let same = |q: Rotation| {
        [1., -1.]
            .iter()
            .any(|s| q.iter().zip(expected).all(|(a, b)| close(*a, b * s)))
    };
    let q = [
        numeric(prop, "Q0")?,
        numeric(prop, "Q1")?,
        numeric(prop, "Q2")?,
        numeric(prop, "Q3")?,
    ];
    ensure!(same(q), "quaternion changed outside the sheet");
    // FreeCAD restores axis/angle in preference to Q0..3. Check both
    // encodings so different consumers cannot read different placements.
    if ["A", "Ox", "Oy", "Oz"]
        .iter()
        .any(|k| prop.has_attribute(*k))
    {
        let (sin, cos) = libm::sincos(numeric(prop, "A")? * 0.5);
        let x = numeric(prop, "Ox")?;
        let y = numeric(prop, "Oy")?;
        let z = numeric(prop, "Oz")?;
        let norm = libm::hypot(libm::hypot(x, y), z);
        ensure!(norm > 0. || sin.abs() < 1e-12, "zero rotation axis");
        let k = if norm > 0. { sin / norm } else { 0. };
        ensure!(
            same([x * k, y * k, z * k, cos]),
            "rotation changed outside the sheet"
        );
    }
    Ok(())
}

fn read_drivers(props: &Props<'_, '_>, plan: &Plan) -> Result<BTreeMap<String, f64>> {
    ensure!(
        props.keys().all(|k| matches!(
            *k,
            "ExpressionEngine"
                | "Label"
                | "Label2"
                | "Visibility"
                | "cells"
                | "columnWidths"
                | "rowHeights"
        )),
        "unexpected spreadsheet property"
    );
    if props.contains_key("ExpressionEngine") {
        let engine = prop(
            props,
            "ExpressionEngine",
            "App::PropertyExpressionEngine",
            "ExpressionEngine",
        )?;
        ensure!(
            keyed(engine, "Expression", "path")?.is_empty(),
            "native sheet expression added"
        );
    }
    let sheet = prop(props, "cells", "Spreadsheet::PropertySheet", "Cells")?;
    let links = child(sheet, "XLinks")?;
    ensure!(
        attr(links, "count")? == "0" && !links.children().any(|n| n.is_element()),
        "unexpected external sheet links"
    );
    let cells = keyed(sheet, "Cell", "address")?;
    ensure!(
        cells.len() == plan.drivers.len() * 2,
        "changed native sheet layout"
    );
    let mut values = BTreeMap::new();
    for (name, d) in &plan.drivers {
        let addr = format!("A{}", &d.address[1..]);
        let title = *cells.get(addr.as_str()).context("missing native label")?;
        let label = attr(title, "content")?;
        ensure!(
            label.strip_prefix('\'').unwrap_or(label) == format!("Input {name}")
                && !title.has_attribute("alias"),
            "driver label changed"
        );
        let cell = *cells
            .get(d.address.as_str())
            .context("native input moved")?;
        ensure!(
            attr(cell, "alias")? == d.alias,
            "native input alias changed"
        );
        ensure!(
            cell.attribute("displayUnit").is_none_or(str::is_empty),
            "unexpected display unit for {name}"
        );
        let content = attr(cell, "content")?.trim();
        let value = content
            .strip_prefix('=')
            .unwrap_or(content)
            .trim()
            .strip_suffix("mm")
            .context("expected millimetres on the sheet")?
            .trim()
            .parse::<f64>()?;
        ensure!(
            value.is_finite() && value.abs() < 1e8,
            "invalid driver {name}"
        );
        values.insert(name.clone(), value);
    }
    Ok(values)
}

// FreeCAD prints coefficients with a fixed decimal precision. Compare their
// parsed values, keeping operator tokens and reference identities exact.
fn same_expression(native: &str, rule: &str) -> bool {
    let mut parts = native.split_whitespace();
    for token in rule.split_whitespace() {
        let Some(actual) = parts.next() else {
            return false;
        };
        if actual == token {
            continue;
        }
        let (Ok(a), Ok(b)) = (actual.parse::<f64>(), token.parse::<f64>()) else {
            return false;
        };
        if !a.is_finite() || (a - b).abs() > 8. * f64::EPSILON * b.abs() {
            return false;
        }
    }
    parts.next().is_none()
}

fn check_feature(
    props: &Props<'_, '_>,
    plan: &Plan,
    f: &Feature,
    values: &BTreeMap<String, f64>,
    pending: bool,
) -> Result<()> {
    for key in props.keys() {
        let permitted = match *key {
            "Placement" | "ExpressionEngine" | "Label" | "Label2" | "Visibility" | "Shape"
            | "ShapeMaterial" => true,
            "AttacherEngine" | "AttacherType" | "AttachmentOffset" | "AttachmentSupport"
            | "MapMode" | "MapPathParameter" | "MapReversed" => matches!(
                f.kind,
                "Part::Box"
                    | "Part::Cylinder"
                    | "Part::Cone"
                    | "Part::Prism"
                    | "Part::RegularPolygon"
                    | "Part::Vertex"
            ),
            "FirstAngle" | "SecondAngle" => matches!(f.kind, "Part::Prism" | "Part::Cylinder"),
            "Angle" => matches!(f.kind, "Part::Cylinder" | "Part::Cone"),
            "Linearize" | "MaxDegree" => f.kind == "Part::Loft",
            "InnerWireTaper" | "DirMode" | "DirLink" | "LengthRev" | "Reversed" | "Symmetric"
            | "TaperAngle" | "TaperAngleRev" | "FaceMakerClass" | "FaceMakerMode" => {
                !pending && f.kind == "Part::Extrusion"
            }
            "X" | "Y" | "Z" => f.kind == "Part::Vertex",
            _ => f.fields.iter().any(|(field, _)| field == key),
        };
        ensure!(permitted, "unexpected property {key}");
    }
    let pose = prop(
        props,
        "Placement",
        "App::PropertyPlacement",
        "PropertyPlacement",
    )?;
    for (s, v) in ["Px", "Py", "Pz"].iter().zip(&f.pose.translation) {
        check_length(numeric(pose, s)?, v, values, false, pending)?;
    }
    check_rotation(pose, f.pose.rotation)?;
    let engine = prop(
        props,
        "ExpressionEngine",
        "App::PropertyExpressionEngine",
        "ExpressionEngine",
    )?;
    let expressions = keyed(engine, "Expression", "path")?;
    let expected = document::expressions(f, plan)?;
    ensure!(
        expressions.len() == expected.len(),
        "added or removed expressions"
    );
    for (key, rule) in expected {
        let expr = *expressions
            .get(key.as_str())
            .or_else(|| expressions.get(format!(".{key}").as_str()))
            .context("missing native driver")?;
        let native = attr(expr, "expression")?;
        if key == "Nodes" && f.kind == "Part::Polygon" {
            super::geometry::profile_fields::same_nodes(native, &rule)?;
            continue;
        }
        ensure!(
            same_expression(native, &rule),
            "changed expression {key}: {native}, expected {rule}"
        );
    }
    for (name, field) in &f.fields {
        match field {
            Field::Length(d) => {
                let v = prop(
                    props,
                    name,
                    if *name == "LengthFwd" {
                        "App::PropertyDistance"
                    } else {
                        "App::PropertyLength"
                    },
                    "Float",
                )?;
                check_length(numeric(v, "value")?, d, values, true, pending)?;
            }
            Field::Direction(d) => {
                let p = prop(props, name, "App::PropertyVector", "PropertyVector")?;
                for (k, t) in ["valueX", "valueY", "valueZ"].into_iter().zip(d) {
                    ensure!(close(numeric(p, k)?, *t), "changed extrusion direction")
                }
            }
            Field::Wire(w) => {
                w.evaluated(values)?;
            }
            Field::Polygon(sides) => {
                let p = prop(props, name, "App::PropertyIntegerConstraint", "Integer")?;
                ensure!(
                    attr(p, "value")?.parse::<usize>()? == *sides,
                    "changed facet count"
                );
            }
            Field::Bool(value) => {
                let p = prop(props, name, "App::PropertyBool", "Bool")?;
                ensure!(
                    attr(p, "value")?.parse::<bool>()? == *value,
                    "changed {name}"
                );
            }
            Field::Link(target) => {
                let p = prop(props, name, "App::PropertyLink", "Link")?;
                ensure!(attr(p, "value")? == target, "changed operand {name}");
            }
            Field::Links(links) => {
                let list = prop(props, name, "App::PropertyLinkList", "LinkList")?;
                let mut entries = list.children().filter(|n| n.is_element());
                ensure!(
                    attr(list, "count")?.parse::<usize>()? == links.len(),
                    "changed {name} count"
                );
                for target in links {
                    let entry = entries.next().context("missing native link")?;
                    ensure!(
                        entry.has_tag_name("Link") && attr(entry, "value")? == target,
                        "changed or reordered {name} links"
                    );
                }
                ensure!(entries.next().is_none(), "extra {name} link");
            }
        }
    }
    if f.kind == "Part::Extrusion" && !pending {
        if props.contains_key("InnerWireTaper") {
            ensure!(
                attr(
                    prop(
                        props,
                        "InnerWireTaper",
                        "App::PropertyEnumeration",
                        "Integer"
                    )?,
                    "value"
                )? == "1",
                "unexpected extrusion wire taper"
            );
        }
        for (key, kind) in [
            ("LengthRev", "App::PropertyDistance"),
            ("TaperAngle", "App::PropertyAngle"),
            ("TaperAngleRev", "App::PropertyAngle"),
        ] {
            ensure!(
                close(numeric(prop(props, key, kind, "Float")?, "value")?, 0.),
                "unexpected extrusion {key}"
            );
        }
        for key in ["Reversed", "Symmetric"] {
            ensure!(
                attr(prop(props, key, "App::PropertyBool", "Bool")?, "value")? == "false",
                "unexpected extrusion {key}"
            );
        }
        for (key, value) in [("DirMode", "0"), ("FaceMakerMode", "2")] {
            ensure!(
                attr(
                    prop(props, key, "App::PropertyEnumeration", "Integer")?,
                    "value"
                )? == value,
                "unexpected extrusion mode {key}"
            );
        }
        let dir = prop(props, "DirLink", "App::PropertyLinkSub", "LinkSub")?;
        ensure!(
            attr(dir, "value")?.is_empty()
                && attr(dir, "count")? == "0"
                && !dir.children().any(|c| c.is_element()),
            "unexpected extrusion direction link"
        );
        ensure!(
            attr(
                prop(props, "FaceMakerClass", "App::PropertyString", "String")?,
                "value"
            )? == "Part::FaceMakerExtrusion",
            "changed extrusion facemaker"
        );
    }
    for key in [
        "FirstAngle",
        "SecondAngle",
        "X",
        "Y",
        "Z",
        "MapPathParameter",
    ] {
        if let Some(p) = props.get(key) {
            ensure!(
                close(numeric(child(*p, "Float")?, "value")?, 0.),
                "unexpected {key}"
            );
        }
    }
    if matches!(f.kind, "Part::Cylinder" | "Part::Cone")
        && let Some(p) = props.get("Angle")
    {
        ensure!(
            close(numeric(child(*p, "Float")?, "value")?, 360.),
            "analytic cylinder angle changed"
        );
    }
    if let Some(p) = props.get("MapMode") {
        ensure!(
            attr(child(*p, "Integer")?, "value")? == "0",
            "native attachment changed"
        );
    }
    if let Some(p) = props.get("AttacherEngine") {
        ensure!(
            attr(child(*p, "Integer")?, "value")? == "0",
            "native attacher changed"
        );
    }
    if let Some(p) = props.get("AttacherType") {
        ensure!(
            attr(child(*p, "String")?, "value")? == "Attacher::AttachEngine3D",
            "native attacher type changed"
        );
    }
    if let Some(p) = props.get("AttachmentSupport") {
        let support = child(*p, "LinkSubList")?;
        ensure!(
            attr(support, "count")? == "0" && !support.children().any(|n| n.is_element()),
            "unexpected native attachment support"
        );
    }
    if let Some(p) = props.get("AttachmentOffset") {
        let offset = child(*p, "PropertyPlacement")?;
        for pos in ["Px", "Py", "Pz"] {
            ensure!(
                close(numeric(offset, pos)?, 0.),
                "native attachment offset changed"
            );
        }
        check_rotation(offset, [0., 0., 0., 1.])?;
    }
    for key in ["MapReversed", "Linearize"] {
        if let Some(p) = props.get(key) {
            ensure!(
                attr(child(*p, "Bool")?, "value")? == "false",
                "unexpected {key}"
            );
        }
    }
    if let Some(p) = props.get("MaxDegree") {
        ensure!(
            attr(child(*p, "Integer")?, "value")? == "5",
            "loft maximum degree changed"
        );
    }
    Ok(())
}

// Cacheless exports are driver proposals. Once FreeCAD has saved its BREP
// results we require a complete, clean graph and the native property values
// computed from those same cells. Never propagate opaque cache data upstream.
struct Caches<'a> {
    zip: ZipArchive<Cursor<&'a [u8]>>,
    pending: bool,
    remaining: BTreeSet<String>,
    budget: u64,
}
impl<'a> Caches<'a> {
    fn new(bytes: &'a [u8]) -> Result<Self> {
        let zip = ZipArchive::new(Cursor::new(bytes))?;
        let mut remaining = BTreeSet::new();
        let mut nodes = 0;
        for path in zip.file_names() {
            let path = path?;
            let is_nodes = path.ends_with(".Nodes")
                || path
                    .strip_prefix("Nodes")
                    .is_some_and(|s| s.bytes().all(|c| c.is_ascii_digit()));
            if is_nodes {
                nodes += 1;
            }
            if path.ends_with(".brp") || path.ends_with(".Shape.Map.txt") || is_nodes {
                ensure!(
                    remaining.insert(path.into_owned()),
                    "duplicate native cache"
                );
            }
        }
        let pending = remaining.len() == nodes;
        ensure!(
            !pending || zip.len() == 1 + nodes,
            "unexpected members in a cacheless export"
        );
        Ok(Self {
            zip,
            pending,
            remaining,
            budget: 512 << 20,
        })
    }
    fn take(&mut self, name: &str, limit: u64) -> Result<Vec<u8>> {
        ensure!(
            self.remaining.remove(name),
            "missing or reused native cache {name}"
        );
        let entry = self.zip.by_name(name)?;
        let size = entry.size();
        ensure!(
            (1..=limit).contains(&size) && size <= self.budget,
            "invalid or oversized native cache {name}"
        );
        self.budget -= size;
        let mut bytes = Vec::new();
        entry.take(size + 1).read_to_end(&mut bytes)?;
        ensure!(bytes.len() as u64 == size, "incomplete native cache");
        Ok(bytes)
    }
    fn check(
        &mut self,
        props: &Props<'_, '_>,
        f: &Feature,
        values: &BTreeMap<String, f64>,
        sections: Option<&[Vec<[f64; 3]>]>,
        section: Option<&[[f64; 3]]>,
        plan: &Plan,
    ) -> Result<()> {
        let mut outline = None;
        if f.kind == "Part::Polygon" {
            let wire = f
                .fields
                .iter()
                .find_map(|(_, v)| {
                    if let Field::Wire(w) = v {
                        Some(w)
                    } else {
                        None
                    }
                })
                .context("missing wire")?;
            if self.pending && wire.dynamic() {
                ensure!(
                    !props.contains_key("Nodes"),
                    "unexpected precomputed dynamic wire"
                );
            } else {
                let p = prop(props, "Nodes", "App::PropertyVectorList", "VectorList")?;
                let name = attr(p, "file")?;
                let own = name == format!("{}.Nodes", f.name);
                ensure!(
                    own || (!self.pending
                        && name
                            .strip_prefix("Nodes")
                            .is_some_and(|s| s.bytes().all(|c| c.is_ascii_digit()))),
                    "unrelated vector list"
                );
                let raw = self.take(name, 64 << 20)?;
                let positions = wire.evaluated(values)?;
                super::geometry::nodes::check(
                    &raw,
                    &positions,
                    if wire.dynamic() { 1e-8 } else { 0. },
                )?;
                outline = Some(positions);
            }
        }
        if self.pending {
            ensure!(!props.contains_key("Shape"), "native shape cache omitted");
            return Ok(());
        }
        let shape = prop(props, "Shape", "Part::PropertyPartShape", "Part")?;
        let expected = format!("{}.Shape.brp", f.name);
        ensure!(
            attr(shape, "file")? == expected,
            "native shape reference changed"
        );
        // The checked name belongs to a compiled feature. Native ASCII
        // shapes of heavily perforated parts exceed 64 MiB. Cap them at
        // 128 MiB each before reading, within the shared 512 MiB budget.
        let data = self.take(&expected, 128 << 20)?;
        if let Some(vertices) = section.or(outline.as_deref()) {
            loft_cache::check_wire(&data, vertices)?;
        }
        let count = if f.kind == "Part::Extrusion" {
            let name = f
                .fields
                .iter()
                .find_map(|(k, v)| {
                    if let Field::Link(s) = v
                        && *k == "Base"
                    {
                        Some(s)
                    } else {
                        None
                    }
                })
                .context("missing extrusion base")?;
            let base = plan
                .features
                .iter()
                .find(|q| q.name == *name)
                .context("missing extrusion outline")?;
            let wire = base
                .fields
                .iter()
                .find_map(|(_, v)| {
                    if let Field::Wire(w) = v {
                        Some(w)
                    } else {
                        None
                    }
                })
                .context("missing extrusion wire")?;
            let direction = f
                .fields
                .iter()
                .find_map(|(_, v)| {
                    if let Field::Direction(x) = v {
                        Some(*x)
                    } else {
                        None
                    }
                })
                .context("missing extrusion direction")?;
            let h = f
                .lengths()
                .find(|(k, _)| *k == "LengthFwd")
                .context("missing forward length")?
                .1
                .evaluate(values)?;
            let xyz = wire.evaluated(values)?;
            loft_cache::check_extrusion(&data, &xyz, direction.map(|v| v * h))?;
            Some(xyz.len())
        } else {
            None
        };
        super::cache::check(&data, f, values, count)?;
        if let Some(rings) = sections {
            loft_cache::check(&data, rings)?;
        }
        let data = props["Shape"];
        if data.children().any(|n| n.has_tag_name("ElementMap2")) {
            let map = child(data, "ElementMap2")?;
            let expected = format!("{}.Shape.Map.txt", f.name);
            ensure!(attr(map, "file")? == expected, "native element map changed");
            ensure!(
                self.take(&expected, 64 << 20)?
                    .starts_with(b"BeginElementMap "),
                "invalid native element map"
            );
        }
        Ok(())
    }
}

pub fn edits(plan: &Plan, bytes: &[u8]) -> Result<BTreeMap<String, f64>> {
    let mut values = inputs(plan, bytes)?;
    values.retain(|name, value| *value != plan.drivers[name].value_mm);
    Ok(values)
}

pub(super) fn inputs(plan: &Plan, bytes: &[u8]) -> Result<BTreeMap<String, f64>> {
    let xml = freecad::xml(bytes)?;
    let tree = Document::parse(&xml)?;
    let root = tree.root_element();
    ensure!(
        root.has_tag_name("Document") && root.attribute("SchemaVersion") == Some("4"),
        "unsupported native schema"
    );
    let metadata = keyed(child(root, "Properties")?, "Property", "name")?;
    let uid = prop(&metadata, "Uid", "App::PropertyUUID", "Uuid")?;
    ensure!(
        attr(uid, "value")? == plan.uid,
        "stale or unrelated FreeCAD revision"
    );
    let inventory = child(root, "Objects")?;
    ensure!(
        attr(inventory, "Dependencies")? == "1",
        "missing native dependencies"
    );
    let types = keyed(inventory, "Object", "name")?;
    let deps = keyed(inventory, "ObjectDeps", "Name")?;
    let objects = keyed(child(root, "ObjectData")?, "Object", "name")?;
    ensure!(
        types.len() == plan.features.len() + usize::from(!plan.drivers.is_empty())
            && objects.len() == types.len(),
        "native feature count changed"
    );
    let mut caches = Caches::new(bytes)?;
    let pending = caches.pending;
    let fields = |name: &str, kind: &str, id: usize| {
        let declaration = *types.get(name).context("missing native feature")?;
        ensure!(attr(declaration, "type")? == kind, "feature type changed");
        ensure!(
            attr(declaration, "id")?.parse::<usize>()? == id,
            "native object identity changed"
        );
        ensure!(
            matches!(declaration.attribute("Invalid"), None | Some("0" | "false")),
            "native feature failed"
        );
        ensure!(
            if pending {
                declaration.attribute("Touched") == Some("1")
            } else {
                matches!(declaration.attribute("Touched"), None | Some("0" | "false"))
            },
            "incomplete native recompute"
        );
        let object = *objects.get(name).context("missing native data")?;
        if object.children().any(|n| n.has_tag_name("Extensions")) {
            let list = keyed(child(object, "Extensions")?, "Extension", "name")?;
            for (key, ext) in list {
                ensure!(
                    matches!(key, "AttachExtension" | "PrismExtension")
                        && attr(ext, "type")? == format!("Part::{key}")
                        && !ext.children().any(|n| n.is_element()),
                    "unexpected native extension"
                );
            }
        }
        let props = keyed(child(object, "Properties")?, "Property", "name")?;
        ensure!(
            attr(
                prop(&props, "Label", "App::PropertyString", "String")?,
                "value"
            )? == name,
            "feature label changed"
        );
        Ok::<_, anyhow::Error>(props)
    };
    let values = if plan.drivers.is_empty() {
        BTreeMap::new()
    } else {
        check_deps(
            *deps
                .get("Spreadsheet")
                .context("missing sheet dependencies")?,
            BTreeSet::new(),
        )?;
        read_drivers(&fields("Spreadsheet", "Spreadsheet::Sheet", 1)?, plan)?
    };
    // Preserve section order for the independently saved wires as well as
    // their loft. A geometrically correct loft cannot certify its old wires.
    let rings = plan
        .features
        .iter()
        .map(|f| super::geometry::station_rings(plan, f, &values))
        .collect::<Result<Vec<_>>>()?;
    let mut wires = BTreeMap::new();
    for (f, layers) in plan.features.iter().zip(&rings) {
        if let Some(layers) = layers {
            let names = f
                .fields
                .iter()
                .find_map(|(key, v)| {
                    if let Field::Links(names) = v
                        && *key == "Sections"
                    {
                        Some(names)
                    } else {
                        None
                    }
                })
                .context("missing loft sections")?;
            ensure!(names.len() == layers.len(), "missing loft profile");
            for (name, points) in names.iter().zip(layers) {
                ensure!(
                    wires.insert(name.as_str(), points.as_slice()).is_none(),
                    "ambiguous loft profile"
                );
            }
        }
    }
    for (i, f) in plan.features.iter().enumerate() {
        check_deps(
            *deps
                .get(f.name.as_str())
                .context("missing feature dependencies")?,
            document::dependencies(f),
        )
        .with_context(|| f.name.clone())?;
        let props = fields(
            &f.name,
            f.kind,
            i + 1 + usize::from(!plan.drivers.is_empty()),
        )?;
        check_feature(&props, plan, f, &values, pending).with_context(|| f.name.clone())?;
        caches
            .check(
                &props,
                f,
                &values,
                rings[i].as_deref(),
                wires.get(f.name.as_str()).copied(),
                plan,
            )
            .with_context(|| f.name.clone())?;
    }
    ensure!(
        caches.remaining.is_empty(),
        "unreferenced native shape cache"
    );
    Ok(values)
}

pub fn check_projection(
    before: &Plan<'_>,
    changes: &BTreeMap<String, f64>,
    after: &Plan<'_>,
) -> Result<()> {
    ensure!(
        before.root == after.root
            && before.features.len() == after.features.len()
            && before.drivers.keys().eq(after.drivers.keys()),
        "the edit changed the native feature or input inventory"
    );
    let mut values: BTreeMap<_, _> = before
        .drivers
        .iter()
        .map(|(name, d)| (name.clone(), d.value_mm))
        .collect();
    for (key, after_value) in changes {
        *values.get_mut(key).context("edit outside the driver set")? = *after_value;
    }
    for (key, d) in &after.drivers {
        ensure!(
            d.value_mm == values[key] && before.drivers[key].consumers == d.consumers,
            "source did not preserve the expected driver {key}"
        );
    }
    for (a, b) in before.features.iter().zip(&after.features) {
        ensure!(
            a.name == b.name
                && a.kind == b.kind
                && a.fields.len() == b.fields.len()
                && a.pose
                    .rotation
                    .iter()
                    .zip(b.pose.rotation)
                    .all(|(x, y)| close(*x, y)),
            "feature graph or orientation changed for {}",
            a.name
        );
        for ((an, av), (bn, bv)) in a.fields.iter().zip(&b.fields) {
            if let (Field::Wire(w), Field::Wire(next)) = (av, bv) {
                ensure!(an == bn);
                w.compatible(next, &values)?;
                continue;
            }
            // A length operand is compared below, including placed coordinates.
            ensure!(
                an == bn && (matches!((av, bv), (Field::Length(_), Field::Length(_))) || av == bv),
                "change in protected operation {}.{an}",
                a.name
            );
        }
        for ((an, av), (bn, bv)) in a.lengths().zip(b.lengths()) {
            ensure!(
                an == bn
                    && av.terms == bv.terms
                    && close(av.constant, bv.constant)
                    && close(av.evaluate(&values)?, bv.nominal),
                "unrepresented downstream change at {}.{an}",
                a.name
            );
        }
    }
    Ok(())
}
