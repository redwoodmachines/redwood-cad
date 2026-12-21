//! Two-circle sketches from older FreeCAD files migrated by the 26.3 writer. Retain
//! native geometry IDs and maps only when they describe the same two rings.
use super::{Item, attr, child, number, prop, property};
use anyhow::{Context, Result, ensure};
use std::collections::{BTreeMap, BTreeSet};

type Files = BTreeMap<String, Vec<u8>>;
const TABLE: &str = "StringHasher.Table.txt";

/// Returns true only for a complete pair of expanded native pad name maps.
/// Both layouts are valid in isolation. The caller checks revision ancestry.
pub(super) fn validate(
    root: Item<'_>,
    sketch: Item<'_>,
    pad: Item<'_>,
    files: &Files,
) -> Result<bool> {
    let hasher = child(root, "StringHasher")?;
    ensure!(
        attr(root, "ProgramVersion")?.starts_with("26.3R")
            && attr(root, "FileVersion")? == "1"
            && attr(root, "StringHasher")? == "1"
            && attr(hasher, "new")? == "1"
            && attr(hasher, "count")? == "0"
            && attr(hasher, "saveall")? == "0"
            && attr(hasher, "threshold")? == "0"
            && attr(child(root, "StringHasher2")?, "file")? == TABLE,
        "unsupported FreeCAD migration version"
    );
    let objects = child(root, "Objects")?;
    let (s, p) = (attr(sketch, "name")?, attr(pad, "name")?);
    let mut ids = BTreeMap::new();
    for n in objects.children().filter(|n| n.has_tag_name("Object")) {
        let id = attr(n, "id")?.parse::<u32>()?;
        ensure!(
            id != 0 && ids.insert(attr(n, "name")?, id).is_none(),
            "invalid object identity"
        );
    }
    let sketch_id = *ids.get(s).context("missing sketch id")?;
    ensure!(
        ids.get(p).is_some_and(|id| *id != sketch_id),
        "ambiguous pad identity"
    );
    let mut owners = BTreeSet::new();
    for n in objects.children().filter(|n| n.has_tag_name("ObjectDeps")) {
        let owner = attr(n, "Name")?;
        ensure!(
            owners.insert(owner)
                && match owner {
                    v if v == s => attr(n, "Count")? == "0" && elements(n) == 0,
                    v if v == p =>
                        attr(n, "Count")? == "1"
                            && elements(n) == 1
                            && attr(child(n, "Dep")?, "Name")? == s,
                    _ => false,
                },
            "unexpected pad dependency"
        );
    }
    ensure!(
        attr(objects, "Dependencies")? == "1" && owners.len() == 2,
        "missing dependency graph"
    );
    metadata(
        sketch,
        25,
        &["Part::AttachExtension"],
        &["_ElementMapVersion"],
    )?;
    metadata(
        pad,
        39,
        &["App::SuppressibleExtension", "Part::PreviewExtension"],
        &["PreviewShape", "_Body", "_ElementMapVersion"],
    )?;
    let [inner, outer] = migrated_sketch(sketch)?;
    pad_options(pad, s)?;
    ensure!(
        root.descendants()
            .filter(|n| n.has_attribute("file"))
            .count()
            == 9
            && files.len() == 9,
        "unexpected annular shape cache set"
    );
    for (o, key) in [(sketch, "InternalShape"), (pad, "SuppressedShape")] {
        cache(files, o, key, false)?;
    }
    let sketch_map = cache(files, sketch, "Shape", true)?;
    let additive = cache(files, pad, "AddSubShape", true)?;
    let result = cache(files, pad, "Shape", true)?;
    let table = std::str::from_utf8(files.get(TABLE).context("missing string table")?)?;
    name_maps(sketch_id, inner, outer, table, sketch_map, additive, result)
}

fn elements(node: Item<'_>) -> usize {
    node.children().filter(|n| n.is_element()).count()
}

// A Float payload alone cannot distinguish a length, angle or tolerance.
// The declared property classes carry that distinction in the native file.
fn field_class(name: &str) -> Result<&'static str> {
    Ok(match name {
        "Label" | "Label2" | "AttacherType" => "App::PropertyString",
        "Placement" | "AttachmentOffset" => "App::PropertyPlacement",
        "ShapeMaterial" => "Materials::PropertyMaterial",
        "ArcFitTolerance" => "App::PropertyPrecision",
        "AttacherEngine" | "MapMode" | "Operation" | "Type" | "Type2" | "StartType"
        | "SideType" => "App::PropertyEnumeration",
        "AttachmentSupport" | "ExternalGeometry" | "UpToShape" | "UpToShape2" => {
            "App::PropertyLinkSubList"
        }
        "Constraints" => "Sketcher::PropertyConstraintList",
        "Exports" => "App::PropertyLinkListHidden",
        "ExpressionEngine" => "App::PropertyExpressionEngine",
        "Geometry" | "ExternalGeo" => "Part::PropertyGeometryList",
        "ExternalTypes" => "App::PropertyIntegerList",
        "Shape" | "InternalShape" | "AddSubShape" | "SuppressedShape" => "Part::PropertyPartShape",
        "MapPathParameter" => "App::PropertyFloat",
        "_InternalFaceVersion" => "App::PropertyInteger",
        "BaseFeature" => "App::PropertyLink",
        "Direction" => "App::PropertyVector",
        "FuzzyTolerance" => "App::PropertyFloatConstraint",
        "Length" | "Length2" | "Offset" | "Offset2" | "StartOffset" => "App::PropertyLength",
        "TaperAngle" | "TaperAngle2" => "App::PropertyAngle",
        "Profile" | "ReferenceAxis" | "StartReference" | "UpToFace" | "UpToFace2" => {
            "App::PropertyLinkSub"
        }
        "Visibility"
        | "FullyConstrained"
        | "MakeInternals"
        | "MapReversed"
        | "AllowMultiFace"
        | "AlongSketchNormal"
        | "Midplane"
        | "Refine"
        | "Reversed"
        | "Suppressed"
        | "UseCustomVector"
        | "UseLegacyTaperDirection" => "App::PropertyBool",
        _ => anyhow::bail!("unexpected annulus property {name}"),
    })
}

fn metadata(obj: Item<'_>, count: usize, extensions: &[&str], transient: &[&str]) -> Result<()> {
    let ext = child(obj, "Extensions")?;
    ensure!(
        attr(ext, "Count")?.parse::<usize>()? == extensions.len()
            && ext
                .children()
                .filter(|n| n.is_element())
                .map(|n| n.attribute("type"))
                .eq(extensions.iter().copied().map(Some)),
        "unsupported object extension"
    );
    let fields = child(obj, "Properties")?;
    ensure!(
        attr(fields, "Count")?.parse::<usize>()? == count
            && attr(fields, "TransientCount")?.parse::<usize>()? == transient.len()
            && elements(fields) == count + transient.len()
            && fields
                .children()
                .filter(|n| n.has_tag_name("_Property"))
                .map(|n| n.attribute("name"))
                .eq(transient.iter().copied().map(Some)),
        "unsupported property set"
    );
    let mut seen = BTreeSet::new();
    for n in fields.children().filter(|n| n.has_tag_name("Property")) {
        let name = attr(n, "name")?;
        ensure!(
            seen.insert(name) && attr(n, "type")? == field_class(name)?,
            "unexpected or duplicate native property {name}"
        );
        // A pending 26.3 sketch save also sets this low bit on Geometry,
        // Constraints and FullyConstrained. Reject pending solve data even
        // if the top-level Touched marker has been removed.
        if matches!(
            name,
            "Geometry"
                | "Constraints"
                | "FullyConstrained"
                | "Length"
                | "Placement"
                | "Shape"
                | "AddSubShape"
        ) {
            let status = n.attribute("status").unwrap_or("0").parse::<u32>()?;
            ensure!(status & 1 == 0, "pending annulus property {name}");
        }
        let dual = matches!(
            name,
            "AttacherEngine" | "Operation" | "InternalShape" | "SuppressedShape"
        );
        let mapped = matches!(name, "Shape" | "AddSubShape");
        ensure!(
            elements(n)
                == if mapped {
                    3
                } else if dual {
                    2
                } else {
                    1
                },
            "ambiguous {name}"
        );
    }
    ensure!(seen.len() == count, "incomplete property set");
    for k in ["Label", "Label2", "Visibility", "ShapeMaterial"] {
        property(obj, k)?;
    }
    empty(prop(obj, "ExpressionEngine", "ExpressionEngine")?)?;
    placement(obj, "Placement")
}

fn placement(obj: Item<'_>, key: &str) -> Result<()> {
    let pos = prop(obj, key, "PropertyPlacement")?;
    for k in ["Px", "Py", "Pz", "Q0", "Q1", "Q2", "Q3", "A"] {
        ensure!(
            number(pos, k)? == if k == "Q3" { 1. } else { 0. },
            "unsupported {key}.{k}"
        );
    }
    Ok(())
}

fn empty(list: Item<'_>) -> Result<()> {
    ensure!(
        attr(list, "count")? == "0" && elements(list) == 0,
        "unexpected linked selection"
    );
    Ok(())
}

fn option(obj: Item<'_>, key: &str, index: usize, choices: &[&str]) -> Result<()> {
    let mode = prop(obj, key, "Integer")?;
    let list = prop(obj, key, "CustomEnumList")?;
    ensure!(
        attr(mode, "value")?.parse::<usize>()? == index
            && attr(mode, "CustomEnum")? == "true"
            && attr(list, "count")?.parse::<usize>()? == choices.len()
            && list
                .children()
                .filter(|n| n.has_tag_name("Enum"))
                .map(|n| n.attribute("value"))
                .eq(choices.iter().copied().map(Some)),
        "unsupported {key}"
    );
    Ok(())
}

fn pad_options(pad: Item<'_>, sketch: &str) -> Result<()> {
    option(pad, "Operation", 0, &["Union"])?;
    let direction = prop(pad, "Direction", "PropertyVector")?;
    ensure!(
        number(direction, "valueX")? == 0.
            && number(direction, "valueY")? == 0.
            && number(direction, "valueZ")? == 1.
            && attr(prop(pad, "BaseFeature", "Link")?, "value")?.is_empty()
            && number(prop(pad, "Length2", "Float")?, "value")? == 100.,
        "unsupported pad direction or length"
    );
    for key in ["Type", "Type2", "StartType", "SideType"] {
        ensure!(
            attr(prop(pad, key, "Integer")?, "value")? == "0",
            "unsupported pad mode {key}"
        );
    }
    for key in [
        "FuzzyTolerance",
        "Offset",
        "Offset2",
        "StartOffset",
        "TaperAngle",
        "TaperAngle2",
    ] {
        ensure!(
            number(prop(pad, key, "Float")?, "value")? == 0.,
            "unsupported pad parameter {key}"
        );
    }
    for key in [
        "AlongSketchNormal",
        "Refine",
        "AllowMultiFace",
        "Midplane",
        "Reversed",
        "Suppressed",
        "UseCustomVector",
        "UseLegacyTaperDirection",
    ] {
        let expected = if matches!(key, "AlongSketchNormal" | "Refine") {
            "true"
        } else {
            "false"
        };
        ensure!(
            attr(prop(pad, key, "Bool")?, "value")? == expected,
            "unsupported pad switch {key}"
        );
    }
    for key in [
        "Profile",
        "ReferenceAxis",
        "StartReference",
        "UpToFace",
        "UpToFace2",
    ] {
        let link = prop(pad, key, "LinkSub")?;
        empty(link)?;
        ensure!(
            attr(link, "value")? == if key == "Profile" { sketch } else { "" },
            "unexpected pad reference {key}"
        );
    }
    for key in ["UpToShape", "UpToShape2"] {
        empty(prop(pad, key, "LinkSubList")?)?;
    }
    Ok(())
}

fn migrated_sketch(sketch: Item<'_>) -> Result<[u32; 2]> {
    placement(sketch, "AttachmentOffset")?;
    option(
        sketch,
        "AttacherEngine",
        1,
        &["Engine 3D", "Engine Plane", "Engine Line", "Engine Point"],
    )?;
    for key in ["AttachmentSupport", "ExternalGeometry"] {
        empty(prop(sketch, key, "LinkSubList")?)?;
    }
    empty(prop(sketch, "Exports", "LinkList")?)?;
    let external = prop(sketch, "ExternalTypes", "IntegerList")?;
    ensure!(
        attr(child(external, "I")?, "v")? == "0"
            && attr(external, "count")? == "1"
            && attr(prop(sketch, "AttacherType", "String")?, "value")?
                == "Attacher::AttachEnginePlane"
            && attr(prop(sketch, "MapMode", "Integer")?, "value")? == "0"
            && attr(prop(sketch, "_InternalFaceVersion", "Integer")?, "value")? == "1"
            && attr(prop(sketch, "MapReversed", "Bool")?, "value")? == "false"
            && attr(prop(sketch, "MakeInternals", "Bool")?, "value")? == "false"
            && attr(prop(sketch, "FullyConstrained", "Bool")?, "value")? == "true"
            && number(prop(sketch, "MapPathParameter", "Float")?, "value")? == 0.
            && number(prop(sketch, "ArcFitTolerance", "Float")?, "value")? == 0.,
        "unsupported migrated sketch"
    );
    let list = prop(sketch, "Constraints", "ConstraintList")?;
    for c in list.children().filter(|n| n.has_tag_name("Constrain")) {
        ensure!(
            attr(c, "IsActive")? == "1"
                && attr(c, "IsDriving")? == "1"
                && attr(c, "Orientation")? == "0"
                && attr(c, "MetaData")?.is_empty(),
            "inactive or unsupported radial constraint"
        );
        for (key, suffix) in [("ElementIds", ""), ("ElementPositions", "Pos")] {
            let [a, b, d] = ["First", "Second", "Third"].map(|k| attr(c, &format!("{k}{suffix}")));
            ensure!(
                attr(c, key)? == [a?, b?, d?].join(" "),
                "inconsistent migrated constraint {key}"
            );
        }
    }
    let mut ids = [0; 2];
    let mut radii = [0.; 2];
    for (key, axis) in [("ExternalGeo", true), ("Geometry", false)] {
        let list = prop(sketch, key, "GeometryList")?;
        ensure!(
            attr(list, "count")? == "2" && elements(list) == 2,
            "unexpected {key} count"
        );
        for (i, g) in list.children().filter(|g| g.is_element()).enumerate() {
            let id = attr(g, "id")?;
            let exts = child(g, "GeoExtensions")?;
            let mut ext = exts.children().filter(|n| n.has_tag_name("GeoExtension"));
            let mode = ext.next().context("missing geometry mode")?;
            ensure!(
                g.has_tag_name("Geometry")
                    && attr(g, "migrated")? == "1"
                    && elements(g) == 3
                    && attr(mode, "type")? == "Sketcher::SketchGeometryExtension"
                    && attr(mode, "id")? == id
                    && attr(mode, "internalGeometryType")? == "0"
                    && attr(mode, "geometryLayer")? == "0"
                    && u32::from_str_radix(attr(mode, "geometryModeFlags")?, 2)?
                        == if axis { 2 } else { 0 }
                    && attr(child(g, "Construction")?, "value")? == if axis { "1" } else { "0" }
                    && attr(exts, "count")?.parse::<usize>()? == elements(exts)
                    && elements(exts) == if axis { 2 } else { 1 },
                "unexpected migrated geometry mode"
            );
            if axis {
                let x = ext.next().context("missing axis extension")?;
                ensure!(
                    attr(g, "type")? == "Part::GeomLineSegment"
                        && id == ["-1", "-2"][i]
                        && attr(x, "type")? == "Sketcher::ExternalGeometryExtension"
                        && attr(x, "Ref")?.is_empty()
                        && attr(x, "Flags")? == "0",
                    "external geometry in annulus"
                );
                let line = child(g, "LineSegment")?;
                for k in ["StartX", "StartY", "StartZ", "EndX", "EndY", "EndZ"] {
                    ensure!(
                        number(line, k)? == if k == ["EndX", "EndY"][i] { 1. } else { 0. },
                        "invalid sketch axis"
                    );
                }
            } else {
                let circle = child(g, "Circle")?;
                ensure!(
                    attr(g, "type")? == "Part::GeomCircle" && number(circle, "AngleXU")? == 0.,
                    "unsupported circle seam"
                );
                ids[i] = id.parse()?;
                radii[i] = number(circle, "Radius")?;
            }
        }
    }
    ensure!(
        !ids.contains(&0) && ids[0] != ids[1] && radii[0] > 0. && radii[0] < radii[1],
        "expected distinct native circles ordered inner then outer"
    );
    Ok(ids)
}

fn cache<'a>(files: &'a Files, obj: Item<'_>, key: &str, mapped: bool) -> Result<&'a str> {
    let stem = format!("{}.{key}", attr(obj, "name")?);
    let shape = prop(obj, key, "Part")?;
    let file = attr(shape, "file")?;
    let map = prop(obj, key, "ElementMap")?;
    ensure!(
        attr(shape, "ElementMap")? == "15.70200.5"
            && file == format!("{stem}.brp")
            && files.get(file).is_some_and(|v| v.is_empty() != mapped),
        "unexpected shape cache {key}"
    );
    if !mapped {
        ensure!(
            elements(map) == 0 && !shape.has_attribute("HasherIndex"),
            "unexpected empty cache map"
        );
        return Ok("");
    }
    let path = attr(prop(obj, key, "ElementMap2")?, "file")?;
    let dummy = child(map, "Element")?;
    ensure!(
        path == format!("{stem}.Map.txt")
            && attr(shape, "HasherIndex")? == "0"
            && attr(map, "count")? == "1"
            && attr(map, "new")? == "1"
            && attr(dummy, "key")? == "Dummy"
            && attr(dummy, "value")? == "Dummy",
        "unexpected topology map for {key}"
    );
    Ok(std::str::from_utf8(
        files.get(path).context("missing annular map")?,
    )?)
}

// This writer uses a 17-entry table for the sketch, two seam vertices and
// their extrusions. IDs in the sketch map are decimal, in the pad maps hex.
// Check the complete known layout rather than guessing how to rewrite a map
// whose references differ. The original bytes are always kept.
fn name_maps(
    sketch: u32,
    inner: u32,
    outer: u32,
    table: &str,
    sketch_map: &str,
    additive: &str,
    result: &str,
) -> Result<bool> {
    let owner = format!(";:H{sketch:x}");
    let expected = format!(
        "StringTableStart v1 17
-1.0 0:;SKT
-1.c.1 g{inner}v1
-1.0 0:g
-1.1c.3.1
-1.c.0 g{outer}v1
-1.0 0:{owner},E
-1.4c.1.3
-1.0 0:{owner},V
-1.2c.1.4
-1.2c.0.-3
-1.0 0:;FAC{owner}:4,F
-1.4c.1.5
-1.0 0:;:G;XTR{owner}:7,F
-1.4c.1.7
-1.0 0:;:G;XTR{owner}:7,E
-1.2c.1.7
-1.2c.0.1"
    );
    ensure!(
        table.strip_suffix('\n') == Some(expected.as_str()),
        "unsupported or stale topology string table"
    );
    let circles = [inner, outer];
    let edge = circles.map(|v| format!(";g{v}.3"));
    let vertex = circles.map(|v| format!(";g{v}v1.3"));
    check_map(
        sketch_map,
        1,
        &[";SKT".into()],
        &[("Edge", &edge), ("Vertex", &vertex)],
    )?;
    let suffixes = [
        format!(";:U;XTR{owner}:7,V"),
        format!("{owner},V"),
        format!("{owner},E"),
        format!(";:G;XTR{owner}:7,F"),
        format!(";FAC{owner}:4,F"),
        format!(";:G;XTR{owner}:7,E"),
        format!(";:G0;XTR{owner}:8,F"),
        format!(";:U;XTR{owner}:7,E"),
    ];
    // The initial migration abbreviates four outer-circle names. A later
    // native save can expand all four in both maps. Use one candidate layout
    // for the pair, then validate every record. A mixed pair cannot match.
    let expanded_key = format!("$#e:{outer:x}.b.4.7 0");
    let expanded = additive.lines().any(|row| row == expanded_key);
    let (reference, chain) = if expanded { (".4", ".4.7") } else { ("", "") };
    // Outer then inner cylinder. Each contributes a seam and two circular
    // edges. The other two faces are the lower and upper annuli.
    let edges = [
        "$#9.9".into(),
        format!("$#4:{outer:x}.6"),
        format!("$#e:{outer:x}.b{chain}"),
        "$#a.9".into(),
        format!("$#4:{inner:x}.6"),
        format!("$#e:{inner:x}.b.4.7"),
    ];
    let faces = [
        format!("$#7:{outer:x}.7{reference}"),
        format!("$#7:{inner:x}.7.4"),
        format!("$#7:{outer:x}.8{reference}"),
        format!("$#c:{outer:x}.a{chain}"),
    ];
    let vertices = ["$#5.5", "$#10.4", "$#2.5", "$#11.4"].map(String::from);
    for (map, id) in [(additive, 2), (result, 3)] {
        check_map(
            map,
            id,
            &suffixes,
            &[("Edge", &edges), ("Face", &faces), ("Vertex", &vertices)],
        )?;
    }
    Ok(expanded)
}

fn check_map(
    text: &str,
    id: u32,
    suffixes: &[String],
    classes: &[(&str, &[String])],
) -> Result<()> {
    // Compare separators too. The only changed bytes accepted across a
    // compact-to-expanded save must be the four suffixes in each pad map.
    let mut rows = text
        .strip_suffix('\n')
        .context("incomplete name map")?
        .split('\n');
    let mut expect = |s: &str| -> Result<()> {
        ensure!(
            rows.next() == Some(s),
            "unsupported or stale topology map {id}, expected {s}"
        );
        Ok(())
    };
    expect("BeginElementMap v1")?;
    expect(&format!(
        "{id} PostfixCount {}",
        classes.len() + suffixes.len()
    ))?;
    for (kind, _) in classes {
        expect(kind)?;
    }
    for suffix in suffixes {
        expect(suffix)?;
    }
    expect("")?;
    expect("MapCount 1")?;
    expect("")?;
    expect(&format!("ElementMap 1 {id} {}", classes.len()))?;
    for &(kind, entries) in classes {
        expect("")?;
        expect(kind)?;
        expect("")?;
        expect("ChildCount 0")?;
        expect("")?;
        expect(&format!("NameCount {}", entries.len() + 1))?;
        expect("0")?;
        for key in entries {
            expect(&format!("{key} 0"))?;
        }
    }
    expect("")?;
    expect("EndMap")?;
    ensure!(rows.next().is_none(), "unexpected trailing topology data");
    Ok(())
}
