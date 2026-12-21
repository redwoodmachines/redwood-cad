//! Checked radius constraints and positive normal extrusion on an annular pad.
//! Each circle retains its original sketch index and constraint ownership.
//! No solver is run on import. Whenever a native save is supplied, compare
//! the solved design and persistent bindings before accepting the round trip.
mod cache;
mod modern;

use super::{
    Pad, Program, Quantity, Rule, fcstd,
    ir::Extrusion,
    pad,
    pad::{attr, value as number},
};
use crate::{digest, interpret};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::Node;
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::Cursor,
    ops::Range,
    path::Path,
};
use zip::ZipArchive;

const FIELDS: [&str; 3] = ["inner_radius", "outer_radius", "pad_length"];
type Item<'a> = Node<'a, 'a>;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CircleBinding {
    /// FreeCAD position in the saved sketch, distinct from any generated face number.
    pub geometry_index: usize,
    pub geometry_id: Option<u64>,
    pub origin_constraint: usize,
    pub radius_constraint: usize,
    pub origin_name: String,
    pub radius_name: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bindings {
    pub document_id: String,
    /// A Save As can preserve both the document ID and the native object IDs.
    /// Keep explicitly named variants distinct in a dimension-only transaction.
    pub object_labels: BTreeMap<String, String>,
    pub sketch_object_id: Option<u32>,
    pub pad_object_id: Option<u32>,
    pub inner_radius: CircleBinding,
    pub outer_radius: CircleBinding,
    pub expanded_map: bool,
    pub topology_maps: BTreeMap<String, String>,
    pub has_thumbnail: bool,
}

impl Bindings {
    /// An older FreeCAD document acquires native object, geometry and map
    /// identities at its first application save. Once present they are pinned.
    pub(super) fn continues(&self, new: &Self, pad: &str) -> bool {
        let circles = [
            (&self.inner_radius, &new.inner_radius),
            (&self.outer_radius, &new.outer_radius),
        ];
        if self.document_id != new.document_id
            || self.object_labels != new.object_labels
            || !circles.into_iter().all(|(old, new)| {
                old.geometry_index == new.geometry_index
                    && old.origin_constraint == new.origin_constraint
                    && old.radius_constraint == new.radius_constraint
                    && old.origin_name == new.origin_name
                    && old.radius_name == new.radius_name
                    && (old.geometry_id.is_none() || old.geometry_id == new.geometry_id)
            })
        {
            return false;
        }
        if self.sketch_object_id.is_none() {
            return true;
        }
        // The second save of a migrated model expands four encoded suffixes
        // in each solid map. Both forms must pass the complete map validator.
        self.sketch_object_id == new.sketch_object_id
            && self.pad_object_id == new.pad_object_id
            && (self.topology_maps == new.topology_maps
                || (!self.expanded_map
                    && new.expanded_map
                    && self.topology_maps.keys().eq(new.topology_maps.keys())
                    && self.topology_maps.iter().all(|(key, hash)| {
                        key.split_once('.').is_some_and(|(owner, _)| owner == pad)
                            || new.topology_maps.get(key) == Some(hash)
                    })))
    }
}

fn unique<'a>(mut items: impl Iterator<Item = Item<'a>>, what: &str) -> Result<Item<'a>> {
    let value = items.next().with_context(|| format!("missing {what}"))?;
    ensure!(items.next().is_none(), "duplicate {what}");
    Ok(value)
}

fn child<'a>(node: Item<'a>, tag: &str) -> Result<Item<'a>> {
    unique(node.children().filter(|n| n.has_tag_name(tag)), tag)
}

fn property<'a>(obj: Item<'a>, key: &str) -> Result<Item<'a>> {
    unique(
        child(obj, "Properties")?
            .children()
            .filter(|n| n.has_tag_name("Property") && n.attribute("name") == Some(key)),
        key,
    )
}

fn prop<'a>(obj: Item<'a>, key: &str, tag: &str) -> Result<Item<'a>> {
    child(property(obj, key)?, tag)
}

fn span(n: Item<'_>, key: &str) -> Result<Range<usize>> {
    Ok(n.attribute_node(key)
        .context("missing dimension data")?
        .range_value())
}

fn validate_sketch_link(sketch: Item<'_>, pad: Item<'_>) -> Result<()> {
    for (obj, fields) in [
        (
            sketch,
            &[
                "Constraints",
                "ExternalGeometry",
                "Geometry",
                "Label",
                "Placement",
                "Pos",
                "Shape",
                "Support",
            ][..],
        ),
        (
            pad,
            &[
                "AddShape",
                "Label",
                "Length",
                "Length2",
                "Midplane",
                "Placement",
                "Pos",
                "Reversed",
                "Shape",
                "Sketch",
                "Type",
                "UpToFace",
            ][..],
        ),
    ] {
        let props = child(obj, "Properties")?;
        ensure!(
            props.children().filter(Node::is_element).count() == fields.len()
                && attr(props, "Count")?.parse::<usize>()? == fields.len()
                && obj.children().filter(Node::is_element).count() == 1,
            "unsupported feature properties"
        );
        for &field in fields {
            let p = property(obj, field)?;
            let class = match field {
                "Constraints" => "Sketcher::PropertyConstraintList",
                "ExternalGeometry" => "App::PropertyLinkSubList",
                "Geometry" => "Part::PropertyGeometryList",
                "Label" => "App::PropertyString",
                "Placement" => "App::PropertyPlacement",
                "Pos" => "App::PropertyPlacementLink",
                "Shape" | "AddShape" => "Part::PropertyPartShape",
                "Support" | "UpToFace" => "App::PropertyLinkSub",
                "Length" | "Length2" => "App::PropertyLength",
                "Midplane" | "Reversed" => "App::PropertyBool",
                "Sketch" => "App::PropertyLink",
                "Type" => "App::PropertyEnumeration",
                _ => bail!("unsupported annular property"),
            };
            ensure!(
                attr(p, "type")? == class && p.children().filter(Node::is_element).count() == 1,
                "ambiguous annular field {field}"
            );
        }
        ensure!(
            attr(prop(obj, "Pos", "Link")?, "value")?.is_empty(),
            "bound position"
        );
    }
    for (o, k) in [(sketch, "Support"), (pad, "UpToFace")] {
        let link = prop(o, k, "LinkSub")?;
        ensure!(
            attr(link, "value")?.is_empty()
                && attr(link, "count")? == "0"
                && !link.children().any(|n| n.is_element()),
            "unsupported feature support"
        );
    }
    ensure!(
        attr(prop(pad, "Sketch", "Link")?, "value")? == attr(sketch, "name")?,
        "wrong profile owner"
    );
    Ok(())
}

fn pair<'a>(root: Item<'a>) -> Result<(Item<'a>, Item<'a>)> {
    let types = child(root, "Objects")?;
    let data = child(root, "ObjectData")?;
    for n in [types, data] {
        ensure!(
            attr(n, "Count")? == "2"
                && n.children().filter(|o| o.has_tag_name("Object")).count() == 2,
            "expected a sketch and one pad"
        );
    }
    let read = |kind: &str| {
        let decl = unique(
            types
                .children()
                .filter(|o| o.has_tag_name("Object") && o.attribute("type") == Some(kind)),
            kind,
        )?;
        let id = attr(decl, "name")?;
        ensure!(super::ir::identifier(id), "unsupported object name");
        unique(
            data.children()
                .filter(|n| n.has_tag_name("Object") && n.attribute("name") == Some(id)),
            id,
        )
    };
    let sketch = read("Sketcher::SketchObject")?;
    let pad = read("PartDesign::Pad")?;
    ensure!(sketch != pad, "ambiguous feature owner");
    for o in [sketch, pad] {
        let t = prop(o, "Placement", "PropertyPlacement")?;
        for k in ["Px", "Py", "Pz", "Q0", "Q1", "Q2", "Q3"] {
            ensure!(
                number(t, k)? == if k == "Q3" { 1. } else { 0. },
                "unsupported placement"
            );
        }
    }
    let ext = prop(sketch, "ExternalGeometry", "LinkSubList")?;
    ensure!(
        attr(ext, "count")? == "0" && !ext.children().any(|n| n.is_element()),
        "external sketch dependency"
    );
    for field in ["Midplane", "Reversed"] {
        ensure!(
            attr(prop(pad, field, "Bool")?, "value")? == "false",
            "unsupported pad direction"
        );
    }
    ensure!(
        attr(prop(pad, "Type", "Integer")?, "value")? == "0",
        "unsupported pad type"
    );
    Ok((sketch, pad))
}

struct Circle {
    value: f64,
    binding: CircleBinding,
    spans: [Range<usize>; 2],
}

fn circles(sketch: Item<'_>, modern: bool) -> Result<[Circle; 2]> {
    let list = prop(sketch, "Geometry", "GeometryList")?;
    let geometry: Vec<_> = list.children().filter(Node::is_element).collect();
    let constraints = prop(sketch, "Constraints", "ConstraintList")?;
    let rules: Vec<_> = constraints.children().filter(Node::is_element).collect();
    ensure!(
        attr(list, "count")? == "2"
            && geometry.len() == 2
            && attr(constraints, "count")? == "4"
            && rules.len() == 4,
        "expected two circles, two origin constraints and two radii"
    );
    let mut values = Vec::new();
    for (i, g) in geometry.into_iter().enumerate() {
        ensure!(
            g.has_tag_name("Geometry")
                && attr(g, "type")? == "Part::GeomCircle"
                && (modern || g.children().filter(Node::is_element).count() == 2)
                && attr(child(g, "Construction")?, "value")? == "0",
            "expected two non-construction circles"
        );
        let c = child(g, "Circle")?;
        for k in [
            "CenterX", "CenterY", "CenterZ", "NormalX", "NormalY", "NormalZ",
        ] {
            ensure!(
                number(c, k)? == if k == "NormalZ" { 1. } else { 0. },
                "circle is not in the origin XY plane"
            );
        }
        ensure!(
            c.attribute("AngleXU").unwrap_or("0").parse::<f64>()? == 0.,
            "rotated circle seam"
        );
        let radius = number(c, "Radius")?;
        let mut origin = None;
        let mut size = None;
        for (j, &rule) in rules.iter().enumerate() {
            if attr(rule, "First")?.parse::<usize>()? != i {
                continue;
            }
            ensure!(
                rule.has_tag_name("Constrain")
                    && !rule.has_attribute("Driving")
                    && rule.attribute("IsActive").unwrap_or("1") == "1"
                    && rule.attribute("IsDriving").unwrap_or("1") == "1"
                    && attr(rule, "Third")? == "-2000"
                    && attr(rule, "ThirdPos")? == "0",
                "inactive, reference or unsupported constraint"
            );
            let signature = (
                attr(rule, "Type")?,
                attr(rule, "FirstPos")?,
                attr(rule, "Second")?,
                attr(rule, "SecondPos")?,
            );
            match signature {
                ("1", "3", "-1", "1") if number(rule, "Value")? == 0. && origin.is_none() => {
                    origin = Some(j)
                }
                ("11", "0", "-2000", "0") if size.is_none() => {
                    // FreeCAD can save the solved circle one ULP away from
                    // its driving datum. The datum owns the editable value.
                    let datum = number(rule, "Value")?;
                    ensure!(
                        datum.to_bits().abs_diff(radius.to_bits()) <= 1,
                        "sketch and radius constraint {j} disagree"
                    );
                    size = Some(j)
                }
                _ => bail!("unsupported or stale driving constraint {j}"),
            }
        }
        let center = origin.context("missing circle center constraint")?;
        let constraint = size.context("missing driving radius constraint")?;
        let native_id = g.attribute("id").map(str::parse::<u64>).transpose()?;
        ensure!(
            native_id.is_some() == modern,
            "unexpected circle identity encoding"
        );
        values.push(Circle {
            value: number(rules[constraint], "Value")?,
            binding: CircleBinding {
                geometry_index: i,
                geometry_id: native_id,
                origin_constraint: center,
                radius_constraint: constraint,
                origin_name: attr(rules[center], "Name")?.to_owned(),
                radius_name: attr(rules[constraint], "Name")?.to_owned(),
            },
            spans: [span(c, "Radius")?, span(rules[constraint], "Value")?],
        });
    }
    values.sort_by(|a, b| a.value.total_cmp(&b.value));
    values
        .try_into()
        .map_err(|_| anyhow::anyhow!("incomplete ring"))
}

fn document_id(doc: Item<'_>, key: &str, tag: &str) -> Result<String> {
    let id = attr(prop(doc, key, tag)?, "value")?;
    ensure!(
        id.len() == 36
            && id.bytes().enumerate().all(|(i, c)| {
                if matches!(i, 8 | 13 | 18 | 23) {
                    c == b'-'
                } else {
                    c.is_ascii_hexdigit()
                }
            })
            && id.bytes().any(|c| c.is_ascii_hexdigit() && c != b'0'),
        "missing or invalid document {key}"
    );
    Ok(id.into())
}

pub(super) fn lift<'a>(id: &str, doc: Item<'_>, bytes: &'a [u8]) -> Result<fcstd::Source<'a>> {
    ensure!(
        !doc.descendants().any(|n| n.has_tag_name("Expression")
            || n.has_tag_name("XLink")
            || n.attribute("Invalid").is_some_and(|v| v != "0")
            || n.attribute("Touched").is_some_and(|v| v != "0")
            || n.attribute("type").is_some_and(|s| s.contains("Python"))),
        "pending, scripted or dependent feature graph"
    );
    let (s, p) = pair(doc)?;
    let is_modern = doc.has_attribute("StringHasher");
    let [inner, outer] = circles(s, is_modern)?;
    let length = prop(p, "Length", "Float")?;
    let values = [inner.value, outer.value, number(length, "value")?];
    let spans = BTreeMap::from([
        (FIELDS[0].into(), inner.spans.into()),
        (FIELDS[1].into(), outer.spans.into()),
        (FIELDS[2].into(), vec![span(length, "value")?]),
    ]);
    let sketch = attr(s, "name")?;
    let pad = attr(p, "name")?;
    let program = Program {
        id: id.into(),
        rules: FIELDS
            .into_iter()
            .zip(values)
            .map(|(k, v)| (k.into(), Rule::Input(Quantity::Mm(v))))
            .collect(),
        solid: Some(Pad {
            sketch: sketch.into(),
            pad: pad.into(),
            inner: FIELDS[0].into(),
            outer: FIELDS[1].into(),
            length: FIELDS[2].into(),
            profile: None,
        }),
    };
    let part = program
        .check()?
        .extrusion
        .context("missing checked extrusion")?;
    let members = [
        attr(prop(s, "Shape", "Part")?, "file")?.to_owned(),
        attr(prop(p, "Shape", "Part")?, "file")?.to_owned(),
        attr(
            prop(
                p,
                if is_modern { "AddSubShape" } else { "AddShape" },
                "Part",
            )?,
            "file",
        )?
        .to_owned(),
    ];
    ensure!(
        members.iter().collect::<BTreeSet<_>>().len() == 3,
        "ambiguous shape cache"
    );
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(zip.len() <= 32, "unexpected annular document size");
    let mut files = BTreeMap::new();
    let mut has_thumbnail = false;
    let mut maps = BTreeMap::new();
    let mut names = BTreeSet::new();
    for i in 0..zip.len() {
        let name = zip.by_index(i)?.name()?.into_owned();
        ensure!(
            names.insert(name.clone()),
            "duplicate archive member {name}"
        );
        if name.ends_with(".brp") {
            files.insert(name.clone(), fcstd::cache(&mut zip, &name)?);
        } else if name.ends_with(".Map.txt") || name == "StringHasher.Table.txt" {
            let map = fcstd::topology_map(&mut zip, &name)?;
            maps.insert(name.clone(), digest(&map));
            files.insert(name, map);
        } else if name == "thumbnails/Thumbnail.png" {
            has_thumbnail = true;
        } else {
            ensure!(
                matches!(
                    name.as_str(),
                    "Document.xml" | "GuiDocument.xml" | "DiffuseColor" | "DiffuseColor1"
                ),
                "unknown annular archive member {name}"
            );
        }
    }
    let expanded_map = if is_modern {
        modern::validate(doc, s, p, &files)?
    } else {
        validate_sketch_link(s, p)?;
        ensure!(
            files.len() == 3 && maps.is_empty(),
            "unexpected annular cache"
        );
        false
    };
    let mut caches = BTreeMap::new();
    for (i, name) in members.into_iter().enumerate() {
        let data = files.remove(&name).context("missing shape member")?;
        if i == 0 {
            cache::sketch(&data, values, values)?;
            caches.insert(name, fcstd::Cache::Sketch(data));
        } else {
            cache::solid(&data, values, values)?;
            let measured = interpret(Path::new("part.brep"), &data, true)?;
            pad::verify_shape(
                part,
                &measured.single_part().context("expected one solid")?.shape,
            )?;
            caches.insert(name, fcstd::Cache::Solid(data));
        }
    }
    let native = interpret(Path::new("part.FCStd"), bytes, false)?;
    pad::verify_shape(
        part,
        &native
            .single_part()
            .context("expected a single visible extrusion")?
            .shape,
    )?;
    let uid = if is_modern {
        Some(document_id(doc, "Uid", "Uuid")?)
    } else {
        ensure!(
            !doc.descendants().any(|n| n.has_tag_name("Uuid")),
            "unknown native UID"
        );
        None
    };
    let object_id = |name: &str| -> Result<Option<u32>> {
        let decl = unique(
            child(doc, "Objects")?
                .children()
                .filter(|o| o.has_tag_name("Object") && o.attribute("name") == Some(name)),
            name,
        )?;
        let id = decl.attribute("id").map(str::parse::<u32>).transpose()?;
        ensure!(id.is_some() == is_modern, "unexpected object id");
        Ok(id)
    };
    let fields = BTreeMap::from([
        (
            FIELDS[0].to_owned(),
            format!("{sketch}.Constraints[{}]", inner.binding.radius_constraint),
        ),
        (
            FIELDS[1].to_owned(),
            format!("{sketch}.Constraints[{}]", outer.binding.radius_constraint),
        ),
        (FIELDS[2].to_owned(), format!("{pad}.Length")),
    ]);
    let annular = Bindings {
        document_id: document_id(doc, "Id", "String")?,
        object_labels: crate::freecad::object_labels(bytes)?,
        sketch_object_id: object_id(sketch)?,
        pad_object_id: object_id(pad)?,
        inner_radius: inner.binding,
        outer_radius: outer.binding,
        topology_maps: maps,
        expanded_map,
        has_thumbnail,
    };
    Ok(fcstd::Source {
        bytes,
        program,
        bindings: fcstd::Bindings {
            uid,
            fields,
            annular: Some(annular),
        },
        spans,
        caches,
    })
}

pub(super) fn rewrite(
    stored: &fcstd::Cache,
    part: Extrusion,
    target: Extrusion,
) -> Result<Vec<u8>> {
    let dims = |p: Extrusion| [p.inner, p.outer, p.length];
    match stored {
        fcstd::Cache::Sketch(data) => cache::sketch(data, dims(part), dims(target)),
        fcstd::Cache::Solid(data) => cache::solid(data, dims(part), dims(target)),
    }
}
