//! Solved planar profiles with independent normal extrusion lengths.
//! Follow native support links. A cut follows its support plane when a
//! preceding pad gets taller. The profile itself must remain stationary in
//! that plane. Any dependency we cannot represent declines this projection.
mod radii;
use super::super::{
    ir::identifier,
    pad::{attr, value},
    profile::{self, Curve, Profile},
};
use super::graph::{child, field, indexed_ref, property, subelement, text as scalar};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::Node;
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};

type Item<'a> = Node<'a, 'a>;
const EPS: f64 = 1e-8;
const PAD: &str = "PartDesign::Pad";
const POCKET: &str = "PartDesign::Pocket";
const ID: [[i8; 3]; 3] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

fn checked_switch(obj: Item<'_>, name: &str, expected: bool) -> Result<()> {
    if property(obj, name)?.is_some() {
        ensure!(
            scalar(obj, name, "Bool")? == if expected { "true" } else { "false" },
            "unsupported {name}"
        );
    }
    Ok(())
}

/// Only orthogonal sketch frames are accepted. Rounding removes the
/// representation noise of 90-degree rotations in older native saves.
struct Frame {
    p: [f64; 3],
    rotation: [[i8; 3]; 3],
    axis: usize,
}
impl Frame {
    fn read(obj: Item<'_>, field_name: &str) -> Result<Self> {
        let t = field(obj, field_name, "PropertyPlacement")?;
        let mut p = [0.; 3];
        for (i, k) in ["Px", "Py", "Pz"].into_iter().enumerate() {
            let x = value(t, k)?;
            ensure!(x.abs() < 1e6, "unsupported translation");
            if x.abs() > EPS {
                p[i] = x;
            }
        }
        let [x, y, z, w] = ["Q0", "Q1", "Q2", "Q3"].map(|k| value(t, k));
        let (x, y, z, w) = (x?, y?, z?, w?);
        ensure!(
            (x * x + y * y + z * z + w * w - 1.).abs() < EPS,
            "invalid rotation"
        );
        let matrix = [
            [
                1. - 2. * (y * y + z * z),
                2. * (x * y - z * w),
                2. * (x * z + y * w),
            ],
            [
                2. * (x * y + z * w),
                1. - 2. * (x * x + z * z),
                2. * (y * z - x * w),
            ],
            [
                2. * (x * z - y * w),
                2. * (y * z + x * w),
                1. - 2. * (x * x + y * y),
            ],
        ];
        ensure!(
            matrix
                .iter()
                .flatten()
                .all(|v| (*v - v.round()).abs() < EPS),
            "oblique prism"
        );
        let rotation = matrix.map(|r| r.map(|v| v.round() as i8));
        let axis = rotation
            .iter()
            .position(|r| r[2] != 0)
            .context("missing extrusion axis")?;
        Ok(Self { p, rotation, axis })
    }
    fn identity(&self) -> bool {
        self.p == [0.; 3] && self.rotation == ID
    }
    fn transform(&self, start: &str, pocket: bool) -> String {
        let mut rows = Vec::new();
        for (i, [x, y, z]) in self.rotation.into_iter().enumerate() {
            let depth = if pocket { -z } else { z };
            let t = if self.axis == i { start } else { "0" };
            rows.push(format!("[{x},{y},{depth},{t}]"));
        }
        format!("multmatrix([{},[0,0,0,1]])", rows.join(","))
    }
}
/// Decode both historical LinkSub and current LinkSubList spellings.
fn support<'a>(sketch: Item<'a>) -> Result<Option<(&'a str, &'a str)>> {
    let p = match (
        property(sketch, "Support")?,
        property(sketch, "AttachmentSupport")?,
    ) {
        (Some(p), None) | (None, Some(p)) => p,
        _ => bail!("ambiguous attachment"),
    };
    let (target, face) = if p.attribute("type") == Some("App::PropertyLinkSub") {
        let link = child(p, "LinkSub")?;
        let name = attr(link, "value")?;
        if name.is_empty() {
            ensure!(
                attr(link, "count")? == "0" && !link.children().any(|n| n.is_element()),
                "unknown support"
            );
            return Ok(None);
        }
        ensure!(attr(link, "count")? == "1", "multiple support faces");
        (name, subelement(child(link, "Sub")?, "value")?)
    } else {
        ensure!(
            attr(p, "type")? == "App::PropertyLinkSubList",
            "unknown support property"
        );
        let list = child(p, "LinkSubList")?;
        if attr(list, "count")? == "0" {
            ensure!(
                !list.children().any(|n| n.is_element()),
                "empty support mismatch"
            );
            return Ok(None);
        }
        ensure!(attr(list, "count")? == "1", "multiple support references");
        let link = child(list, "Link")?;
        (attr(link, "obj")?, subelement(link, "sub")?)
    };
    Ok(Some((target, face)))
}
fn sketch_name<'a>(op: Item<'a>) -> Result<&'a str> {
    match (property(op, "Sketch")?, property(op, "Profile")?) {
        (Some(s), None) => attr(child(s, "Link")?, "value"),
        (None, Some(p)) => {
            let link = child(p, "LinkSub")?;
            ensure!(
                attr(link, "count")?.parse::<usize>()?
                    == link.children().filter(Node::is_element).count()
                    && link
                        .children()
                        .filter(Node::is_element)
                        .all(|n| n.has_tag_name("Sub") && n.attribute("value") == Some("")),
                "selected profile subelements"
            );
            attr(link, "value")
        }
        _ => bail!("missing or ambiguous operation profile"),
    }
}

struct Step<'a> {
    name: &'a str,
    pocket: bool,
    object: Item<'a>,
    sketch: Item<'a>,
    base: Option<&'a str>,
}

fn chain<'a>(doc: Item<'a>, terminal: &str) -> Result<Vec<Step<'a>>> {
    let mut data = BTreeMap::new();
    for o in child(doc, "ObjectData")?
        .children()
        .filter(|o| o.has_tag_name("Object"))
    {
        ensure!(
            data.insert(attr(o, "name")?, o).is_none(),
            "duplicate native object"
        );
    }
    let mut kinds = BTreeMap::new();
    let mut tips = 0;
    for decl in child(doc, "Objects")?
        .children()
        .filter(|o| o.has_tag_name("Object"))
    {
        let (name, kind) = (attr(decl, "name")?, attr(decl, "type")?);
        ensure!(
            identifier(name) && kinds.insert(name, kind).is_none(),
            "object identity"
        );
        if kind == "PartDesign::Body" {
            tips += 1;
            let body = *data.get(name).context("missing body")?;
            ensure!(
                tips == 1
                    && scalar(body, "Tip", "Link")? == terminal
                    && Frame::read(body, "Placement")?.identity(),
                "unsupported body placement or tip"
            );
        }
    }
    let mut steps = BTreeMap::new();
    for (&name, &kind) in &kinds {
        if !matches!(kind, PAD | POCKET) {
            continue;
        }
        let object = *data.get(name).context("missing operation")?;
        let profile_name = sketch_name(object)?;
        ensure!(
            kinds.get(profile_name) == Some(&"Sketcher::SketchObject"),
            "non-sketch extrusion"
        );
        let sketch = *data.get(profile_name).context("missing sketch")?;
        let base = match support(sketch)? {
            None => None,
            Some((name, ""))
                if kinds.get(name) == Some(&"App::Plane") && name.starts_with("XY_Plane") =>
            {
                ensure!(
                    Frame::read(*data.get(name).context("missing plane")?, "Placement")?.identity(),
                    "unsupported reference plane"
                );
                None
            }
            Some((name, face)) => {
                ensure!(
                    indexed_ref(face, "Face")
                        && kinds
                            .get(name)
                            .is_some_and(|kind| matches!(*kind, PAD | POCKET)),
                    "unresolved face attachment"
                );
                Some(name)
            }
        };
        if let Some(parent) = property(object, "BaseFeature")? {
            let owner = attr(child(parent, "Link")?, "value")?;
            // A migrated pre-Body model retains links on its sketches, and
            // FreeCAD writes an empty BaseFeature on the operation itself.
            ensure!(
                owner == base.unwrap_or("") || (tips == 0 && owner.is_empty()),
                "sketch is attached outside the operation chain"
            );
        }
        steps.insert(
            name,
            Step {
                name,
                pocket: kind == POCKET,
                object,
                sketch,
                base,
            },
        );
    }
    ensure!(
        (2..=32).contains(&steps.len()),
        "unsupported operation count"
    );
    let mut result = vec![];
    let mut next = Some(terminal);
    while let Some(id) = next {
        let op = steps
            .remove(id)
            .context("missing or cyclic operation owner")?;
        next = op.base;
        result.push(op);
    }
    ensure!(steps.is_empty(), "multiple independent operation chains");
    result.reverse();
    ensure!(!result[0].pocket, "a cut requires an existing pad");
    Ok(result)
}

/// The standard profile checker handles nested contours. For a multi-tool
/// sketch, also accept independent loops when their bounding boxes prove
/// disjointness. A failed path check must never be treated as an extra hole.
fn profiles(sketch: Item<'_>) -> Result<Vec<Profile>> {
    let list = field(sketch, "Geometry", "GeometryList")?;
    let count = attr(list, "count")?.parse::<usize>()?;
    ensure!(
        count <= 1024 && count == list.children().filter(Node::is_element).count(),
        "invalid geometry list"
    );
    let mut edges = Vec::new();
    for item in list.children().filter(Node::is_element) {
        ensure!(item.has_tag_name("Geometry"), "unknown geometry item");
        if let Some(edge) = profile::geometry(item)? {
            edges.push(edge);
        }
    }
    let merged = Profile::assemble(edges)?;
    if merged.check().is_ok() {
        return Ok(vec![merged]);
    }
    let mut boxes: Vec<[[f64; 2]; 2]> = vec![];
    let mut result = vec![];
    for outer in std::iter::once(merged.outer).chain(merged.holes) {
        let one = Profile {
            outer,
            holes: vec![],
        };
        let b = one.check()?.bounds_mm;
        ensure!(
            boxes
                .iter()
                .all(|g| (0..2).any(|i| g[1][i] + EPS < b[0][i] || b[1][i] + EPS < g[0][i])),
            "uncertain profile containment"
        );
        boxes.push(b);
        result.push(one);
    }
    Ok(result)
}

#[derive(Default)]
struct Solid {
    height: f64,
    top: String,
    // Side holes may only attach to a fixed, straight prism wall.
    walls: Vec<Curve>,
    side_cut: bool,
    variable_bores: bool,
}
impl Solid {
    fn anchor(&self, op: &Step<'_>, f: &Frame) -> Result<String> {
        let axis = f.axis;
        let external = field(op.sketch, "ExternalGeometry", "LinkSubList")?;
        let refs: Vec<_> = external.children().filter(Node::is_element).collect();
        ensure!(
            attr(external, "count")?.parse::<usize>()? == refs.len(),
            "external geometry list"
        );
        for link in refs {
            // Orthogonal projection of an edge to a parallel end plane
            // preserves its in-plane coordinates for a normal extrusion.
            ensure!(
                axis == 2
                    && !self.side_cut
                    && (!self.variable_bores || has_expressions(op.sketch))
                    && link.has_tag_name("Link")
                    && link.attribute("obj") == op.base
                    && indexed_ref(subelement(link, "sub")?, "Edge"),
                "unsupported external sketch dependency"
            );
        }
        if op.base.is_none() {
            ensure!(f.identity(), "expected XY base pad");
            return Ok("0".into());
        }
        ensure!(
            (0..3).all(|i| i == axis || f.p[i] == 0.),
            "translated support frame"
        );
        if axis == 2 {
            if f.rotation[2][2] == 1 {
                ensure!(
                    (f.p[2] - self.height).abs() < EPS,
                    "unknown upper attachment plane"
                );
                return Ok(self.top.clone());
            }
            ensure!(op.pocket && f.p[2] == 0., "unknown lower attachment plane");
            return Ok("0".into());
        }
        let on_wall = self.walls.iter().any(|edge| {
            matches!(edge, Curve::Line{start, end}
                if (start[axis]-f.p[axis]).abs() < EPS
                && (end[axis]-f.p[axis]).abs() < EPS)
        });
        ensure!(op.pocket && on_wall, "unbound side attachment");
        Ok(f.p[axis].to_string())
    }
}

fn has_expressions(o: Item<'_>) -> bool {
    o.descendants().any(|n| n.has_tag_name("Expression"))
}

pub(super) fn render(
    doc: Item<'_>,
    terminal: &str,
    drivers: &BTreeMap<String, f64>,
) -> Result<String> {
    let mut body = String::new();
    let mut solid = Solid::default();
    let mut tools = String::new();
    let mut used = BTreeSet::new();
    let mut seq = 0;
    for op in chain(doc, terminal)? {
        let o = op.object;
        let sketch = op.sketch;
        ensure!(!has_expressions(o), "unsupported extrusion expression");
        ensure!(
            Frame::read(o, "Placement")?.identity(),
            "unsupported operation placement"
        );
        if property(sketch, "AttachmentOffset")?.is_some() {
            ensure!(
                Frame::read(sketch, "AttachmentOffset")?.identity(),
                "offset support"
            );
        }
        if property(sketch, "MapMode")?.is_some() {
            let mode = scalar(sketch, "MapMode", "Integer")?;
            ensure!(
                mode == "5" || (mode == "0" && support(sketch)?.is_none()),
                "unsupported sketch attachment"
            );
        }
        checked_switch(sketch, "MapReversed", false)?;
        checked_switch(o, "AlongSketchNormal", true)?;
        for k in ["Midplane", "Reversed", "Suppressed", "UseCustomVector"] {
            checked_switch(o, k, false)?;
        }
        for k in [
            "TaperAngle",
            "TaperAngle2",
            "Offset",
            "Offset2",
            "StartOffset",
        ] {
            if property(o, k)?.is_some() {
                ensure!(
                    value(field(o, k, "Float")?, "value")? == 0.,
                    "unsupported prism option {k}"
                );
            }
        }
        for k in ["SideType", "StartType"] {
            if property(o, k)?.is_some() {
                ensure!(
                    scalar(o, k, "Integer")? == "0",
                    "unsupported extrusion mode"
                );
            }
        }
        let f = Frame::read(sketch, "Placement")?;
        let anchor = solid.anchor(&op, &f)?;
        let height = value(field(o, "Length", "Float")?, "value")?;
        let mode = scalar(o, "Type", "Integer")?;
        let length = match mode {
            "0" => {
                let key = format!("{}_length", op.name);
                ensure!(
                    drivers.get(&key) == Some(&height) && height > 0. && used.insert(key.clone()),
                    "missing or inconsistent {key}"
                );
                format!("rw_{key}")
            }
            "1" if op.pocket => {
                if f.axis == 2 {
                    solid.top.clone()
                } else {
                    let span = solid
                        .walls
                        .iter()
                        .map(|edge| match edge {
                            Curve::Line { start, end } => (start[f.axis] - f.p[f.axis])
                                .abs()
                                .max((end[f.axis] - f.p[f.axis]).abs()),
                            Curve::Circle { center, radius }
                            | Curve::Arc { center, radius, .. } => {
                                (center[f.axis] - f.p[f.axis]).abs() + radius
                            }
                        })
                        .fold(0., f64::max);
                    ensure!(span > EPS, "unbounded transverse cut");
                    (span + 1.).to_string()
                }
            }
            _ => bail!("unsupported extrusion type"),
        };
        let sections = profiles(sketch).with_context(|| format!("profile of {}", op.name))?;
        let mut tool = String::new();
        if has_expressions(sketch) {
            ensure!(op.pocket && f.axis == 2, "expected planar bore operation");
            let circles =
                radii::tools(sketch, &sections, drivers, &mut used, solid.variable_bores)?;
            let name = format!("rw_profile_{seq}");
            seq += 1;
            writeln!(
                tools,
                "module {name}(rw_depth) {{\n  linear_extrude(height = rw_depth)\n    union() {{\n{circles}    }}\n}}"
            )?;
            writeln!(tool, "{} {name}({length});", f.transform(&anchor, true))?;
            solid.variable_bores = true;
        } else {
            for p in &sections {
                let name = format!("rw_profile_{seq}");
                seq += 1;
                let definition = p.openscad("depth");
                tools.push_str(&definition.replacen(
                    "module rw_part()",
                    &format!("module {name}(rw_depth)"),
                    1,
                ));
                writeln!(
                    tool,
                    "{} {name}({length});",
                    f.transform(&anchor, op.pocket)
                )?;
            }
        }
        if !op.pocket {
            ensure!(
                f.rotation == ID && (sections.len() == 1 || op.base.is_some()),
                "unsupported additive section"
            );
            solid.height += height;
            solid.top = if solid.top.is_empty() {
                length
            } else {
                format!("{} + {length}", solid.top)
            };
            for section in sections {
                solid.walls.extend(section.outer);
            }
        } else if f.axis != 2 {
            solid.side_cut = true;
        }
        if body.is_empty() {
            body = tool;
        } else {
            let kind = if op.pocket { "difference" } else { "union" };
            body = format!("{kind}() {{\n{body}{tool}}}\n");
        }
    }
    ensure!(
        used.len() == drivers.len(),
        "unrepresented sketch or sheet driver"
    );
    Ok(format!(
        "{tools}module rw_part() {{\n{body}}}\nrw_part();\n"
    ))
}
