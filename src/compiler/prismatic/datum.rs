//! Coordinate systems and hole axes may reference different EdgeN numbers
//! after a FreeCAD schema migration. Verify the ordered selections before
//! accepting a rebuilt part, including references outside its sketches.
#[cfg(test)]
mod tests;
mod witness;

use super::super::pad::{attr, value};
use super::geometry::Evidence;
use super::graph::{child, field, flag, label, links, placement, property, read_placement, text};
use super::{Binding, Item, Link, Placement, Program, Transfer, screen, transition};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::Document;
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

const SUPPORT: &str = "AttachmentSupport";
const LCS: &str = "PartDesign::CoordinateSystem";
const AXIS: &str = "PartDesign::Line";
const PLANE: &str = "PartDesign::Plane";

#[derive(PartialEq)]
struct Identity<'a> {
    id: u32,
    kind: &'a str,
    label: String,
    mode: u32,
    reversed: bool,
    parameter: f64,
    offset: Placement,
}

struct Datum<'a> {
    identity: Identity<'a>,
    frame: Placement,
    support: Vec<Link>,
    names: Vec<Option<&'a str>>,
}

fn read<'a>(node: Item<'a>, kind: &'a str, id: u32) -> Result<Datum<'a>> {
    let mode = text(node, "MapMode", "Integer")?.parse()?;
    let (key, support_property) = match (property(node, SUPPORT)?, property(node, "Support")?) {
        (Some(p), None) => (SUPPORT, p),
        (None, Some(p)) => ("Support", p),
        _ => bail!("missing or ambiguous datum support"),
    };
    ensure!(
        attr(support_property, "type")? == "App::PropertyLinkSubList",
        "unsupported datum reference class"
    );
    let support = links(node, key)?;
    let names = field(node, key, "LinkSubList")?
        .children()
        .filter(|link| link.has_tag_name("Link"))
        .map(|link| link.attribute("shadow").filter(|s| !s.is_empty()))
        .collect::<Vec<_>>();
    let (engine, index, prefix) = match (kind, mode, support.len()) {
        (LCS, 11, 1) | (LCS, 45, 2..=4) => ("Attacher::AttachEngine3D", "0", "Edge"),
        (AXIS, 19, 1) => ("Attacher::AttachEngineLine", "2", "Edge"),
        (PLANE, 5, 1) => ("Attacher::AttachEnginePlane", "1", "Face"),
        _ => bail!("unsupported datum attachment"),
    };
    let mut seen = BTreeSet::new();
    ensure!(
        names.len() == support.len()
            && text(node, "AttacherType", "String")? == engine
            && (property(node, "AttacherEngine")?.is_none()
                || text(node, "AttacherEngine", "Integer")? == index)
            && support.iter().all(|link| link.object == support[0].object
                && link.subelement.starts_with(prefix)
                && seen.insert(&link.subelement)),
        "inconsistent datum attachment"
    );
    Ok(Datum {
        identity: Identity {
            id,
            kind,
            label: label(node)?,
            mode,
            reversed: flag(node, "MapReversed")?,
            parameter: value(field(node, "MapPathParameter", "Float")?, "value")?,
            offset: read_placement(node, "AttachmentOffset")?,
        },
        frame: placement(node)?,
        support,
        names,
    })
}

#[derive(PartialEq)]
struct Body<'a> {
    id: u32,
    label: String,
    members: Vec<&'a str>,
}

// graph::read has already proved unique declarations, IDs and object data.
fn inventory<'a>(
    doc: Item<'a>,
    program: &Program,
) -> Result<(Option<Body<'a>>, BTreeMap<&'a str, Datum<'a>>)> {
    let object = |name: &str| {
        child(doc, "ObjectData")?
            .children()
            .find(|n| n.has_tag_name("Object") && n.attribute("name") == Some(name))
            .context("missing datum or body")
    };
    let mut datums = BTreeMap::new();
    let declarations = child(doc, "Objects")?;
    for o in declarations.children().filter(|n| n.has_tag_name("Object")) {
        let kind = attr(o, "type")?;
        if matches!(kind, LCS | AXIS | PLANE) {
            let name = attr(o, "name")?;
            let datum = read(object(name)?, kind, attr(o, "id")?.parse()?)
                .with_context(|| format!("invalid datum {name}"))?;
            datums.insert(name, datum);
        }
    }
    if datums.is_empty() {
        return Ok((None, datums));
    }
    let body = program.body.as_deref().context("datum without a body")?;
    let declaration = declarations
        .children()
        .find(|n| {
            n.has_tag_name("Object")
                && n.attribute("type") == Some("PartDesign::Body")
                && n.attribute("name") == Some(body)
        })
        .context("unknown datum body")?;
    let o = object(body)?;
    let group = field(o, "Group", "LinkList")?;
    let mut expected: BTreeSet<_> = datums.keys().copied().collect();
    for (key, feature) in &program.features {
        expected.extend([key.as_str(), feature.profile.name.as_str()]);
    }
    let mut members = vec![];
    for link in group.children().filter(roxmltree::Node::is_element) {
        let name = attr(link, "value")?;
        ensure!(
            link.has_tag_name("Link") && expected.remove(name),
            "unknown or repeated body member"
        );
        members.push(name);
    }
    ensure!(
        expected.is_empty() && members.len() == attr(group, "count")?.parse::<usize>()?,
        "incomplete datum body"
    );
    Ok((
        Some(Body {
            id: attr(declaration, "id")?.parse()?,
            label: label(o)?,
            members,
        }),
        datums,
    ))
}

// Only a normal-depth edit may translate a derived datum frame. A radius
// edit may move the edge seam but must leave the entire frame unchanged.
fn frame_shift(
    old: &Placement,
    new: &Placement,
    program: &Program,
    step: &Transfer,
) -> Result<f64> {
    let same = |a: f64, b: f64| (a - b).abs() <= 1e-10;
    ensure!(
        [1., -1.].into_iter().any(|s| old
            .orientation_xyzw
            .iter()
            .zip(new.orientation_xyzw)
            .all(|(&a, b)| same(a, s * b)))
            && old.translation_mm[..2]
                .iter()
                .zip(new.translation_mm)
                .all(|(&a, b)| same(a, b)),
        "datum orientation or in-plane origin changed"
    );
    let dz = new.translation_mm[2] - old.translation_mm[2];
    if same(dz, 0.) {
        return Ok(0.);
    }
    let object =
        match &program.bindings[&step.driver] {
            Binding::Length { object } => object.as_str(),
            Binding::Cell { targets, .. } if targets.len() == 1 => targets[0]
                .strip_suffix(".Length")
                .context("unrelated datum displacement")?,
            _ => bail!("unsupported datum displacement"),
        };
    let f = program.features.get(object).context("unbound depth")?;
    let normal = f.profile.placement.normal();
    let sign = if (f.kind == "PartDesign::Pocket") != f.reversed {
        -1.
    } else {
        1.
    };
    let expected = sign * normal[2].signum() * (step.new_mm - step.old_mm);
    ensure!(
        !f.midplane
            && same(normal[0], 0.)
            && same(normal[1], 0.)
            && same(normal[2].abs(), 1.)
            && same(dz, expected),
        "datum did not follow its depth driver"
    );
    Ok(expected)
}

#[derive(Default)]
struct Selection {
    pairs: BTreeMap<(usize, usize), bool>,
    shift: f64,
}

impl Selection {
    fn push(&mut self, first: &Link, last: &Link, dz: f64) -> Result<()> {
        let index = |s: &str| -> Result<usize> {
            Ok(s.strip_prefix("Edge")
                .context("expected an edge")?
                .parse()?)
        };
        let pair = (index(&first.subelement)?, index(&last.subelement)?);
        ensure!(
            first.object == last.object
                && self
                    .pairs
                    .keys()
                    .all(|(a, b)| (*a == pair.0) == (*b == pair.1)),
            "ambiguous edge mapping"
        );
        let moving = dz != 0.;
        ensure!(
            self.pairs
                .insert(pair, moving)
                .is_none_or(|previous| previous == moving),
            "inconsistent datum motion"
        );
        if dz != 0. {
            ensure!(
                self.shift == 0. || self.shift == dz,
                "inconsistent edge motion"
            );
            self.shift = dz;
        }
        Ok(())
    }
}

fn radius(program: &Program, step: &Transfer) -> Option<(f64, f64)> {
    let Binding::Cell { targets, .. } = &program.bindings[&step.driver] else {
        return None;
    };
    for target in targets {
        let (sketch, index) = target.strip_suffix(']')?.split_once(".Constraints[")?;
        let f = program
            .features
            .values()
            .find(|f| f.profile.name == sketch)?;
        let c = f.profile.constraints.get(index.parse::<usize>().ok()?)?;
        if c.kind != 11 || !c.active || !c.driving {
            return None;
        }
    }
    (!targets.is_empty()).then_some((step.old_mm, step.new_mm))
}

fn selections(
    program: &Program,
    before: Item<'_>,
    after: Item<'_>,
    report: &Value,
    step: &mut Transfer,
) -> Result<BTreeMap<String, Selection>> {
    let (body, old) = inventory(before, program)?;
    let (next, new) = inventory(after, program)?;
    ensure!(
        body == next && old.keys().eq(new.keys()),
        "body or datum membership changed"
    );
    if let Some(body) = body {
        let key = format!(
            "main/{}",
            program.body.as_deref().context("missing datum body")?
        );
        let members = report["audit"]["initial"]["objects"][key]["links"]["Group"]["references"]
            .as_array()
            .context("missing live datum body")?;
        ensure!(
            members.len() == body.members.len()
                && members
                    .iter()
                    .zip(body.members)
                    .all(|(rec, name)| rec["target"] == format!("main/{name}")
                        && rec["subelements"].as_array().is_some_and(Vec::is_empty)),
            "live body membership differs"
        );
    }
    let mut selected = BTreeMap::<String, Selection>::new();
    for (name, a) in old {
        let b = &new[name];
        let live = &report["audit"]["initial"]["objects"][format!("main/{name}")];
        ensure!(
            a.identity == b.identity
                && a.names
                    .iter()
                    .zip(&b.names)
                    .all(|(x, y)| x.is_none() || x == y)
                && live["type"] == a.identity.kind
                && live["links"][SUPPORT]["type"] == "App::PropertyLinkSubList",
            "datum identity changed on {name}"
        );
        let dz = frame_shift(&a.frame, &b.frame, program, step)
            .with_context(|| format!("datum {name} moved"))?;
        transition::remap(report, name, SUPPORT, &a.support, &b.support, step)?;
        for (first, last) in a.support.iter().zip(&b.support) {
            ensure!(
                program
                    .features
                    .get(&first.object)
                    .is_some_and(|f| f.object_id.is_some()),
                "datum target lacks a persistent feature ID"
            );
            if a.identity.kind == PLANE {
                ensure!(first == last && dz == 0., "unproved datum plane change");
                continue;
            }
            selected
                .entry(first.object.clone())
                .or_default()
                .push(first, last, dz)?;
        }
    }
    // A changed external edge can silently project a geometrically similar
    // hole from another location. Its ordinal also needs a physical witness.
    for (key, [first, last]) in &step.support_remaps {
        if key.contains(".ExternalGeometry[") {
            selected
                .entry(first.object.clone())
                .or_default()
                .push(first, last, 0.)?;
        }
    }
    Ok(selected)
}

pub(super) fn validate(
    program: &Program,
    next: &Program,
    source: &[u8],
    saved: &[u8],
    report: &Value,
    step: &mut Transfer,
) -> Result<()> {
    let source_xml = screen::read(source)?;
    let saved_xml = screen::read(saved)?;
    let before = Document::parse(&source_xml)?;
    let after = Document::parse(&saved_xml)?;
    let selected = selections(
        program,
        before.root_element(),
        after.root_element(),
        report,
        step,
    )?;
    let mut first = Evidence::new(before.root_element(), source)?;
    let mut last = Evidence::new(after.root_element(), saved)?;
    for (name, feature) in &program.features {
        let profile = &feature.profile;
        let updated = &next.features[name].profile;
        let Some(link) = profile
            .support
            .as_ref()
            .filter(|s| s.subelement.starts_with("Face"))
        else {
            continue;
        };
        let owner = &link.object;
        let topology = step
            .migration
            .as_ref()
            .and_then(|m| m.topology_changes.get(owner));
        if topology.is_none() && profile.support == updated.support {
            continue;
        }
        let proof = witness::side::verify(
            [&first.solid_cache(owner)?, &last.solid_cache(owner)?],
            [&program.features[owner], &next.features[owner]],
            [profile, updated],
            topology,
        )
        .with_context(|| format!("unproved face support on {}", profile.name))?;
        step.migration
            .get_or_insert_default()
            .planar_supports
            .insert(format!("{}.{SUPPORT}[0]", profile.name), proof);
    }
    let radius = radius(program, step);
    for (name, selection) in selected {
        let original = first.solid_cache(&name)?;
        let updated = last.solid_cache(&name)?;
        for moving in [false, true] {
            let pairs = selection
                .pairs
                .iter()
                .filter_map(|(pair, &motion)| (motion == moving).then_some(*pair))
                .collect::<Vec<_>>();
            if !pairs.is_empty() {
                witness::validate_depth(
                    &original,
                    &updated,
                    &pairs,
                    if moving { selection.shift } else { 0. },
                    radius,
                )
                .with_context(|| format!("unproven edge identity on {name}"))?;
            }
        }
    }
    Ok(())
}
