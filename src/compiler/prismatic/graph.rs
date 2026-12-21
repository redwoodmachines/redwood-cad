//! Structural feature bindings. Treat an attachment target, the selected
//! face and the plane orientation as separate pieces of the contract.
use super::super::pad::{attr, value};
use super::{
    Binding, Constraint, Feature, Item, Link, ProfileRef, Program, geometry, identifier, sheet,
};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::Node;
use std::collections::{BTreeMap, BTreeSet};

const SKETCH: &str = "Sketcher::SketchObject";
const PAD: &str = "PartDesign::Pad";
const POCKET: &str = "PartDesign::Pocket";
const BODY: &str = "PartDesign::Body";
const SHEET: &str = "Spreadsheet::Sheet";

fn unique<'a>(mut nodes: impl Iterator<Item = Item<'a>>, what: &str) -> Result<Item<'a>> {
    let first = nodes.next().with_context(|| format!("missing {what}"))?;
    ensure!(nodes.next().is_none(), "ambiguous {what}");
    Ok(first)
}
pub(super) fn child<'a>(node: Item<'a>, tag: &str) -> Result<Item<'a>> {
    unique(node.children().filter(|n| n.has_tag_name(tag)), tag)
}
pub(super) fn property<'a>(node: Item<'a>, key: &str) -> Result<Option<Item<'a>>> {
    let mut nodes = child(node, "Properties")?
        .children()
        .filter(|n| n.has_tag_name("Property") && n.attribute("name") == Some(key));
    let field = nodes.next();
    ensure!(nodes.next().is_none(), "ambiguous property {key}");
    Ok(field)
}
pub(super) fn field<'a>(o: Item<'a>, key: &str, tag: &str) -> Result<Item<'a>> {
    child(
        property(o, key)?.with_context(|| format!("missing {key}"))?,
        tag,
    )
}
pub(super) fn text<'a>(o: Item<'a>, key: &str, tag: &str) -> Result<&'a str> {
    attr(field(o, key, tag)?, "value")
}
pub(super) fn label(o: Item<'_>) -> Result<String> {
    Ok(text(o, "Label", "String")?.into())
}
pub(super) fn uid(raw: &str) -> Result<String> {
    ensure!(
        raw.len() == 36
            && raw.bytes().enumerate().all(|(i, c)| {
                if matches!(i, 8 | 13 | 18 | 23) {
                    c == b'-'
                } else {
                    c.is_ascii_hexdigit()
                }
            })
            && raw.bytes().any(|b| b.is_ascii_hexdigit() && b != b'0'),
        "invalid native document identifier"
    );
    Ok(raw.into())
}
pub(super) fn indexed_ref(name: &str, prefix: &str) -> bool {
    name.strip_prefix(prefix)
        .filter(|s| !s.starts_with('0') && s.bytes().all(|c| c.is_ascii_digit()))
        .and_then(|s| s.parse::<u32>().ok())
        .is_some_and(|n| n > 0)
}

/// The opaque portion of a native naming token can change on re-save.
/// Its explicit face or edge suffix must agree with the selected element.
pub(super) fn subelement<'a>(link: Item<'a>, key: &str) -> Result<&'a str> {
    let selected = attr(link, key)?;
    if let Some(shadow) = link.attribute("shadow").filter(|s| !s.is_empty()) {
        ensure!(
            shadow
                .rsplit_once('.')
                .is_some_and(|(_, id)| id == selected),
            "conflicting native topology reference"
        );
    }
    Ok(selected)
}

pub(super) fn links(o: Item<'_>, name: &str) -> Result<Vec<Link>> {
    let Some(p) = property(o, name)? else {
        return Ok(vec![]);
    };
    let group = unique(p.children().filter(Node::is_element), name)?;
    let mut out = Vec::new();
    let count = attr(group, "count")?.parse::<usize>()?;
    let make = |object: &str, sub: &str| -> Result<Link> {
        ensure!(
            identifier(object)
                && (sub.is_empty()
                    || ["Edge", "Vertex", "Face"]
                        .iter()
                        .any(|s| indexed_ref(sub, s))),
            "unsupported selection {object}.{sub}"
        );
        Ok(Link {
            object: object.into(),
            subelement: sub.into(),
        })
    };
    if group.has_tag_name("LinkSubList") {
        for l in group.children().filter(Node::is_element) {
            ensure!(l.has_tag_name("Link"), "unsupported sketch reference");
            out.push(make(attr(l, "obj")?, subelement(l, "sub")?)?);
        }
    } else {
        ensure!(
            group.has_tag_name("LinkSub"),
            "unsupported sketch attachment"
        );
        let object = attr(group, "value")?;
        ensure!(!object.is_empty() || count == 0, "orphaned selection");
        for l in group.children().filter(Node::is_element) {
            ensure!(l.has_tag_name("Sub"), "unsupported selection");
            out.push(make(object, subelement(l, "value")?)?);
        }
        ensure!(count > 0 || object.is_empty(), "unbounded sketch support");
    }
    ensure!(out.len() == count, "stale selection count");
    Ok(out)
}
pub(super) fn placement(o: Item<'_>) -> Result<super::Placement> {
    read_placement(o, "Placement")
}
pub(super) fn read_placement(o: Item<'_>, key: &str) -> Result<super::Placement> {
    let p = field(o, key, "PropertyPlacement")?;
    let q = [
        value(p, "Q0")?,
        value(p, "Q1")?,
        value(p, "Q2")?,
        value(p, "Q3")?,
    ];
    ensure!(
        (q.iter().map(|n| n * n).sum::<f64>() - 1.).abs() < 1e-7,
        "unresolved placement orientation"
    );
    Ok(super::Placement {
        translation_mm: [value(p, "Px")?, value(p, "Py")?, value(p, "Pz")?],
        orientation_xyzw: q,
    })
}
pub(super) fn read_constraints(
    o: Item<'_>,
    geometry_count: usize,
    external_count: usize,
) -> Result<Vec<Constraint>> {
    let name = attr(o, "name")?;
    let rules = field(o, "Constraints", "ConstraintList")?;
    let mut constraints = Vec::new();
    for c in rules.children().filter(Node::is_element) {
        ensure!(
            c.has_tag_name("Constrain") && !c.has_attribute("Driving"),
            "unknown constraint"
        );
        let integer = |key| -> Result<i32> { Ok(attr(c, key)?.parse()?) };
        let flag = |key| -> Result<bool> {
            match c.attribute(key).unwrap_or("1") {
                "1" => Ok(true),
                "0" => Ok(false),
                _ => bail!("invalid constraint flag"),
            }
        };
        let elements = [
            [integer("First")?, integer("FirstPos")?],
            [integer("Second")?, integer("SecondPos")?],
            [integer("Third")?, integer("ThirdPos")?],
        ];
        let minimum = -2 - i32::try_from(external_count)?;
        let maximum = i32::try_from(geometry_count)?;
        for [index, position] in elements {
            ensure!(
                (index == -2000 || (minimum..maximum).contains(&index))
                    && (0..=3).contains(&position),
                "unknown constraint reference on {name}"
            );
        }
        if c.has_attribute("ElementIds") || c.has_attribute("ElementPositions") {
            for (column, key) in ["ElementIds", "ElementPositions"].into_iter().enumerate() {
                let values = attr(c, key)?
                    .split_ascii_whitespace()
                    .map(str::parse::<i32>)
                    .collect::<std::result::Result<Vec<_>, _>>()?;
                ensure!(
                    values == elements.map(|pair| pair[column]),
                    "conflicting constraint references on {name}"
                );
            }
        }
        constraints.push(Constraint {
            kind: attr(c, "Type")?.parse()?,
            name: attr(c, "Name")?.into(),
            active: flag("IsActive")?,
            driving: flag("IsDriving")?,
            value: value(c, "Value")?,
            elements,
        });
    }
    ensure!(
        constraints.len() == attr(rules, "count")?.parse::<usize>()? && constraints.len() <= 4096,
        "unexpected sketch constraint count"
    );
    Ok(constraints)
}

fn sketch(o: Item<'_>, id: Option<u32>) -> Result<ProfileRef> {
    let name = attr(o, "name")?;
    let mut support = links(o, "AttachmentSupport")?;
    support.extend(links(o, "Support")?);
    ensure!(support.len() <= 1, "ambiguous support plane");
    let external = links(o, "ExternalGeometry")?;
    let list = field(o, "Geometry", "GeometryList")?;
    let mut geometry = Vec::new();
    let mut native_ids = BTreeSet::new();
    for g in list.children().filter(Node::is_element) {
        ensure!(g.has_tag_name("Geometry"), "unexpected sketch member");
        let native_id = g.attribute("id").map(str::parse::<u64>).transpose()?;
        ensure!(
            native_id.is_none_or(|i| i > 0 && native_ids.insert(i)),
            "ambiguous per-sketch geometry id"
        );
        let (construction, curve) = super::super::profile::sketch_curve(g)?;
        geometry.push(super::Element {
            native_id,
            construction,
            curve,
        });
    }
    ensure!(
        !geometry.is_empty()
            && geometry.len() == attr(list, "count")?.parse::<usize>()?
            && (native_ids.is_empty() || native_ids.len() == geometry.len()),
        "incomplete sketch"
    );
    let constraints = read_constraints(o, geometry.len(), external.len())?;
    Ok(ProfileRef {
        name: name.into(),
        object_id: id,
        label: label(o)?,
        support: support.pop(),
        external,
        placement: placement(o)?,
        geometry,
        constraints,
    })
}

pub(super) fn sketch_name(o: Item<'_>) -> Result<&str> {
    let reference = property(o, "Profile")?;
    if let Some(r) = reference {
        ensure!(property(o, "Sketch")?.is_none(), "ambiguous sketch owner");
        let link = child(r, "LinkSub")?;
        let subs = link.children().filter(Node::is_element).collect::<Vec<_>>();
        ensure!(
            subs.len() <= 1
                && subs.len() == attr(link, "count")?.parse::<usize>()?
                && subs
                    .iter()
                    .all(|s| s.has_tag_name("Sub") && s.attribute("value") == Some("")),
            "partial sketch selection"
        );
        attr(link, "value")
    } else {
        text(o, "Sketch", "Link")
    }
}
pub(super) fn validate_mode(o: Item<'_>) -> Result<()> {
    for key in [
        "Offset",
        "Offset2",
        "StartOffset",
        "TaperAngle",
        "TaperAngle2",
    ] {
        if let Some(p) = property(o, key)? {
            ensure!(value(child(p, "Float")?, "value")? == 0., "nonzero {key}");
        }
    }
    for key in ["Suppressed", "UseCustomVector"] {
        if let Some(p) = property(o, key)? {
            ensure!(
                attr(child(p, "Bool")?, "value")? == "false",
                "unsupported {key}"
            );
        }
    }
    if let Some(p) = property(o, "SideType")? {
        ensure!(
            matches!(attr(child(p, "Integer")?, "value")?, "0" | "2"),
            "unsupported second side"
        );
    }
    Ok(())
}
pub(super) fn flag(o: Item<'_>, key: &str) -> Result<bool> {
    match text(o, key, "Bool")? {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => bail!("unknown native flag"),
    }
}

pub(super) fn read(
    doc: Item<'_>,
    bytes: &[u8],
    out: &mut Program,
    metrics: &mut super::Measurements,
) -> Result<()> {
    let types = child(doc, "Objects")?;
    let data = child(doc, "ObjectData")?;
    let mut declarations = BTreeMap::new();
    let mut ids = BTreeSet::new();
    for o in types.children().filter(|n| n.has_tag_name("Object")) {
        let kind = attr(o, "type")?;
        let name = attr(o, "name")?;
        let id = o.attribute("id").map(str::parse::<u32>).transpose()?;
        ensure!(
            matches!(
                kind,
                PAD | POCKET
                    | BODY
                    | SKETCH
                    | SHEET
                    | "App::Line"
                    | "App::Plane"
                    | "App::Point"
                    | "App::Origin"
                    | "PartDesign::CoordinateSystem"
                    | "PartDesign::Plane"
                    | "PartDesign::Line"
            ),
            "unsupported native object {kind}"
        );
        ensure!(
            identifier(name)
                && declarations.insert(name, (kind, id)).is_none()
                && id.is_none_or(|i| i != 0 && ids.insert(i)),
            "ambiguous native object {name}"
        );
    }
    let mut objects = BTreeMap::new();
    for o in data.children().filter(|n| n.has_tag_name("Object")) {
        let key = attr(o, "name")?;
        ensure!(
            declarations.contains_key(key) && objects.insert(key, o).is_none(),
            "unmatched object data {key}"
        );
    }
    ensure!(
        objects.len() <= 128
            && objects.len() == declarations.len()
            && attr(types, "Count")?.parse::<usize>()? == objects.len()
            && attr(data, "Count")?.parse::<usize>()? == objects.len(),
        "invalid feature graph count"
    );
    if let Some(field) = property(doc, "Uid")? {
        out.uid = Some(uid(attr(child(field, "Uuid")?, "value")?)?);
    }
    if let Some(field) = property(doc, "Id")? {
        let value = attr(child(field, "String")?, "value")?;
        if !value.is_empty() {
            out.document_id = Some(uid(value)?);
        }
    }
    ensure!(
        out.uid.is_some() || out.document_id.is_some(),
        "missing native identity"
    );
    let bodies = declarations
        .iter()
        .filter(|(_, (kind, _))| *kind == BODY)
        .map(|(key, _)| *key)
        .collect::<Vec<_>>();
    ensure!(bodies.len() <= 1, "multiple bodies");
    let mut sheets = 0;
    for (name, (kind, _)) in &declarations {
        if *kind == SHEET {
            ensure!(*name == "Spreadsheet", "unexpected sheet source");
            sheets += 1;
        }
    }
    let mut owned = BTreeSet::new();
    if sheets > 0 {
        for dim in sheet::inspect(doc)? {
            let key = format!("{}_{}", dim.owner, dim.alias);
            ensure!(
                identifier(&key) && out.drivers_mm.insert(key.clone(), dim.value_mm).is_none(),
                "ambiguous sheet driver"
            );
            for field in &dim.targets {
                ensure!(owned.insert(field.clone()), "multiply bound alias");
            }
            out.bindings.insert(
                key,
                Binding::Cell {
                    owner: dim.owner,
                    address: dim.address,
                    explicit_mm: dim.explicit_mm,
                    targets: dim.targets,
                },
            );
        }
    }
    for e in doc.descendants().filter(|n| n.has_tag_name("Expression")) {
        let owner = e
            .ancestors()
            .find(|n| n.has_tag_name("Object"))
            .context("orphaned expression")?;
        ensure!(
            owned.contains(&format!("{}.{}", attr(owner, "name")?, attr(e, "path")?)),
            "unowned native expression"
        );
    }
    let mut evidence = geometry::Evidence::new(doc, bytes)?;
    let mut used = BTreeSet::new();
    let mut parents = BTreeSet::new();
    for (&name, &(kind, id)) in &declarations {
        if !matches!(kind, PAD | POCKET) {
            continue;
        }
        let o = objects[name];
        let sketch_key = sketch_name(o)?;
        let &(sketch_kind, sketch_id) = declarations.get(sketch_key).context("missing profile")?;
        ensure!(
            sketch_kind == SKETCH && used.insert(sketch_key),
            "a profile must own one operation"
        );
        let profile = sketch(objects[sketch_key], sketch_id)?;
        let base = property(o, "BaseFeature")?
            .map(|p| attr(child(p, "Link")?, "value"))
            .transpose()?
            .filter(|s| !s.is_empty());
        let base = base.or_else(|| {
            profile
                .support
                .as_ref()
                .map(|s| s.object.as_str())
                .filter(|name| {
                    declarations
                        .get(name)
                        .is_some_and(|(kind, _)| matches!(*kind, PAD | POCKET))
                })
        });
        if let Some(key) = base {
            ensure!(
                declarations
                    .get(key)
                    .is_some_and(|(kind, _)| matches!(*kind, PAD | POCKET))
                    && parents.insert(key.to_owned()),
                "ambiguous parent feature"
            );
        } else {
            ensure!(kind == PAD, "pocket has no parent");
        }
        let base = base.map(str::to_owned);
        validate_mode(o)?;
        let depth = match text(o, "Type", "Integer")? {
            "0" => {
                let length = value(field(o, "Length", "Float")?, "value")?;
                ensure!(
                    length > 1e-6
                        && length < 1e6
                        && attr(property(o, "Length")?.unwrap(), "type")? == "App::PropertyLength",
                    "invalid depth parameter"
                );
                if !owned.contains(&format!("{name}.Length")) {
                    let key = format!("{name}_length");
                    ensure!(
                        identifier(&key) && out.drivers_mm.insert(key.clone(), length).is_none(),
                        "duplicate native dimension"
                    );
                    out.bindings.insert(
                        key,
                        Binding::Length {
                            object: name.into(),
                        },
                    );
                }
                evidence
                    .check_tool(name, kind, length)
                    .with_context(|| format!("invalid {name} tool"))?;
                Some(length)
            }
            "1" if kind == POCKET => None,
            _ => bail!("unknown extrusion limit"),
        };
        let measured = evidence
            .measure(name, kind, base.as_deref())
            .with_context(|| format!("invalid {name} shape"))?;
        metrics.insert(name.into(), measured);
        out.features.insert(
            name.into(),
            Feature {
                kind: kind.into(),
                label: label(o)?,
                object_id: id,
                placement: placement(o)?,
                profile,
                base,
                depth_mm: depth,
                midplane: flag(o, "Midplane")?
                    || property(o, "SideType")?.is_some() && text(o, "SideType", "Integer")? == "2",
                reversed: flag(o, "Reversed")?,
            },
        );
    }
    ensure!(
        out.features.len() >= 2
            && out.features.len() <= 32
            && used.len()
                == declarations
                    .values()
                    .filter(|(kind, _)| *kind == SKETCH)
                    .count()
            && out.drivers_mm.len() >= 2,
        "expected a connected sequence with independent dimensions"
    );
    let tips = out
        .features
        .keys()
        .filter(|k| !parents.contains(*k))
        .cloned()
        .collect::<Vec<_>>();
    ensure!(tips.len() == 1, "expected a single terminal feature");
    out.terminal = tips[0].clone();
    if let Some(&body) = bodies.first() {
        ensure!(
            text(objects[body], "Tip", "Link")? == out.terminal,
            "Body.Tip and operation graph disagree"
        );
        out.body = Some(body.into());
        out.body_placement = Some(placement(objects[body])?);
    }
    let mut seen = BTreeSet::new();
    let mut key = Some(&out.terminal);
    while let Some(name) = key {
        ensure!(seen.insert(name), "cyclic prismatic graph");
        let feature = &out.features[name];
        if let Some(support) = &feature.profile.support {
            let (kind, _) = declarations
                .get(support.object.as_str())
                .context("missing support object")?;
            if matches!(*kind, PAD | POCKET) {
                let face = support
                    .subelement
                    .strip_prefix("Face")
                    .context("expected a support face")?
                    .parse::<usize>()?;
                ensure!(
                    !seen.contains(&support.object)
                        && face > 0
                        && face <= metrics[&support.object].faces,
                    "missing or cyclic support face"
                );
            } else {
                ensure!(
                    matches!(*kind, "App::Plane" | "PartDesign::Plane")
                        && support.subelement.is_empty(),
                    "unsupported attachment plane"
                );
            }
        }
        for reference in &feature.profile.external {
            ensure!(
                out.features.contains_key(&reference.object)
                    && !seen.contains(&reference.object)
                    && !reference.subelement.is_empty(),
                "dangling or cyclic projected reference"
            );
        }
        key = feature.base.as_ref();
    }
    ensure!(
        seen.len() == out.features.len(),
        "disconnected operation chain"
    );
    Ok(())
}
