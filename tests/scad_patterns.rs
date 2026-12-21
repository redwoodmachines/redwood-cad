//! Previously unsupported projects, now used as development cases.
//! Their sources and matching exports remain in the pinned external corpus.
use anyhow::{Context, Result};
use redwood_cad::{
    digest, interpret, load,
    scad_source::{Node, Unit, affine, check_mesh, compile, patch, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

#[path = "scad_patterns/clamp.rs"]
mod clamp;
#[path = "scad_patterns/controls.rs"]
mod controls;
#[path = "scad_patterns/disk.rs"]
mod disk;
#[path = "scad_patterns/lists.rs"]
mod lists;
#[path = "scad_patterns/ps2.rs"]
mod ps2;
#[path = "scad_patterns/sections.rs"]
mod sections;

const HEIGHT: &str = "ScanseToActobotics_bracket_height_mm";
const DEPTH: &str = "group_0_screw_plate_dimensions_z";
const WIDTH: &str = "group_0_screw_plate_dimensions_x";
const HOLE: &str = "group_0_cylinder_3_r";

fn bracket() -> Result<PathBuf> {
    // process1183/scanse-sweep-actobotics-bracket at 9f4f0dcc3d98e3c6c19024cf27652c9d9ecdc00a.
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("holdout/sources/scanse-sweep-actobotics-bracket/ScanseToActobotics.scad"),
    )
}

fn tools(node: &Node) -> &[Node] {
    let Node::Difference { tools, .. } = node else {
        panic!("expected bracket cut")
    };
    assert_eq!(tools.len(), 5);
    tools
}

fn pattern(node: &Node, offset_mm: f64, r: f64, h: f64) {
    let Node::Union(copies) = node else {
        panic!("expected hole pattern")
    };
    assert_eq!(copies.len(), 4);
    for (n, copy) in copies.iter().enumerate() {
        let Node::Rotate { degrees, child } = copy else {
            panic!("expected polar rotation")
        };
        assert_eq!(
            degrees.each_ref().map(|d| d.value),
            [0., 0., 45. + 90. * n as f64]
        );
        assert!(degrees.iter().all(|d| d.binding.is_none()));
        let Node::Translate { offset, child } = child.as_ref() else {
            panic!("expected radial offset")
        };
        assert_eq!(offset.each_ref().map(|d| d.value), [offset_mm, 0., 0.]);
        let hole = if let Node::Union(pair) = child.as_ref() {
            assert_eq!(pair.len(), 2);
            let Node::Cylinder {
                height,
                bottom_radius,
                top_radius,
                facets,
                ..
            } = &pair[1]
            else {
                panic!("expected countersink")
            };
            assert_eq!(
                (height.value, bottom_radius.value, top_radius.value, *facets),
                (2.5, 2.6, 0., 64)
            );
            &pair[0]
        } else {
            child.as_ref()
        };
        let Node::Cylinder {
            height,
            bottom_radius,
            top_radius,
            facets,
            ..
        } = hole
        else {
            panic!("expected through-hole")
        };
        assert_eq!(
            (height.value, bottom_radius.value, top_radius.value, *facets),
            (h, r, r, 64)
        );
        assert_eq!(height.binding.as_deref(), Some(HEIGHT));
    }
}

#[test]
#[ignore = "requires the collected Scanse source and STL"]
fn repeated_bores_and_vector_pocket_match_the_published_mesh() -> Result<()> {
    let file = bracket()?;
    let bytes = load(&file)?;
    let mesh_file = file.with_extension("stl");
    let mesh = load(&mesh_file)?;
    assert_eq!(
        digest(&bytes),
        "88121b198ef6cba968ee5eb102cb53a72d605f5cd4d546deafbaf625772c60f3"
    );
    assert_eq!(
        digest(&mesh),
        "8679ddb173dbf079b221e84a1b7062a5e80d6651c9136deb3f8287c4013e45e5"
    );
    let bound = affine(&bytes)?;
    let cut = tools(&bound.csg.root);
    pattern(&cut[1], 9.779, 1.778, 5.);
    pattern(&cut[4], 21.2132, 1.45, 5.);
    let formula = |name: &str| &bound.formulas[&format!("group_0_translate_{name}")];
    assert_eq!(formula("2_x").terms[WIDTH], -0.5);
    assert_eq!(formula("2_z").terms[HEIGHT], 1.);
    assert_eq!(formula("2_z").terms[DEPTH], -1.);
    assert_eq!(
        formula("3_y").terms["group_0_cable_channel_dimensions_y"],
        -0.5
    );
    let agreement = check_mesh(&bound.csg, &mesh)?;
    assert_eq!((agreement.triangles, agreement.congruent), (4060, 4060));
    let measured = interpret(&mesh_file, &mesh, true)?;
    let shape = &measured.single_part().context("expected one mesh")?.shape;
    assert_eq!(shape.bounds_mm, Some([[-25., -25., 0.], [25., 25., 5.]]));
    assert!(shape.centroid_mm.unwrap()[0] < -0.54);
    // Independent regular-polygon sections, accounting for the overlap
    // of the cable slot and center bore and the conical clearance cuts.
    let (volume, area) = sections::bracket(&read(&bytes)?);
    assert!(
        (shape.volume_mm3.unwrap() - volume).abs() < 0.001,
        "{volume}"
    );
    assert!((shape.area_mm2.unwrap() - area).abs() < 0.001, "{area}");
    Ok(())
}

#[test]
#[ignore = "requires the collected Scanse source and STL"]
fn bracket_edits_fan_out_and_restore_the_published_source() -> Result<()> {
    let file = bracket()?;
    let bytes = load(&file)?;
    let source = read(&bytes)?;
    let edits = BTreeMap::from([
        (HEIGHT.to_owned(), 6.),
        (WIDTH.to_owned(), 21.1),
        (HOLE.to_owned(), 1.8),
    ]);
    let mut restore = BTreeMap::new();
    for name in edits.keys() {
        let site = &source.bindings[name];
        assert_eq!(site.unit, Unit::Length);
        assert!(site.writable);
        restore.insert(name.clone(), site.value.unwrap());
    }
    let child = patch(&bytes, &source.source_sha256, &edits)?;
    let model = affine(&child)?;
    let cut = tools(&model.csg.root);
    pattern(&cut[1], 9.779, 1.8, 6.);
    pattern(&cut[4], 21.2132, 1.45, 6.);
    let Node::Translate {
        offset,
        child: box_op,
    } = &cut[2]
    else {
        panic!("expected translated pocket")
    };
    assert_eq!(offset.each_ref().map(|x| x.value), [-10.55, -10.05, 2.8]);
    let Node::Cube { size, .. } = box_op.as_ref() else {
        panic!("expected plate dimensions")
    };
    assert_eq!(size.each_ref().map(|v| v.value), [21.1, 20.1, 3.2]);
    assert_eq!(patch(&child, &digest(&child), &restore)?, bytes);
    let report = check_mesh(&model.csg, &load(&file.with_extension("stl"))?)?;
    assert!(report.congruent < report.triangles);
    Ok(())
}

#[test]
#[ignore = "requires the collected Scanse source"]
fn invalid_ranges_and_vector_sizes_are_rejected() -> Result<()> {
    let bytes = load(&bracket()?)?;
    let source = std::str::from_utf8(&bytes)?;
    for range in [
        "45:0:315",
        "45:90:-315",
        "0:4096",
        "0:0.1:1",
        "0:1000], j=[0:1000",
    ] {
        let modified = source.replace("45:90:315", range);
        assert!(compile(modified.as_bytes()).is_err(), "{range}");
    }
    assert!(
        patch(
            &bytes,
            &digest(&bytes),
            &BTreeMap::from([(WIDTH.to_owned(), -1.)])
        )
        .is_err()
    );
    // The loop angle shadows the declaration in its containing module.
    let shadow = source.replace(
        "bracket_radius_mm = 25.0;",
        "angle=0; bracket_radius_mm = 25.0;",
    );
    assert_eq!(compile(shadow.as_bytes())?.root, compile(&bytes)?.root);
    Ok(())
}

// Simulate only the sheet edit. Test the real Rust FCStd writer, reverse
// reader and projection check without launching either CAD application.
fn native_change(bytes: &[u8], key: &str, value: f64) -> Result<Vec<u8>> {
    use redwood_cad::freecad_target;
    use std::io::{Cursor, Read, Write};
    use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};
    let old = affine(bytes)?;
    let parent = digest(bytes);
    let (native, report) = freecad_target::emit_bound_scoped(&old, &parent)?;
    let input = report
        .drivers
        .get(key)
        .with_context(|| format!("missing length {key}"))?;
    assert!(!input.consumers.is_empty());
    let mut xml = String::new();
    let mut original = ZipArchive::new(Cursor::new(&native))?;
    original.by_name("Document.xml")?.read_to_string(&mut xml)?;
    let literal = |v: f64| format!("address=\"{}\" content=\"={v}mm\"", input.address);
    let latest = xml.replacen(&literal(input.value_mm), &literal(value), 1);
    assert_ne!(latest, xml);
    let mut archive = ZipWriter::new(Cursor::new(Vec::new()));
    archive.start_file("Document.xml", SimpleFileOptions::default())?;
    archive.write_all(latest.as_bytes())?;
    // Preserve native binary wire members when simulating a spreadsheet
    // edit. Removing even one profile is an unrelated structural change.
    for i in 0..original.len() {
        let entry = original.by_index(i)?;
        if entry.name()? != "Document.xml" {
            archive.raw_copy_file(entry)?;
        }
    }
    let edited = archive.finish()?.into_inner();
    let edits = freecad_target::edits_bound_scoped(&old, &parent, &edited)?;
    assert_eq!(edits, BTreeMap::from([(key.into(), value)]));
    let source = patch(bytes, &parent, &edits)?;
    freecad_target::check_bound_projection(&old, &edits, &affine(&source)?)?;
    assert!(freecad_target::edits_bound_scoped(&old, &digest(&source), &edited).is_err());
    Ok(source)
}

#[test]
#[ignore = "requires the collected Scanse source"]
fn two_native_bracket_changes_then_an_authored_clearance_change() -> Result<()> {
    use redwood_cad::scad_source::material_at;
    let initial = load(&bracket()?)?;
    let taller = native_change(&initial, HEIGHT, 6.)?;
    let wider = native_change(&taller, "ScanseToActobotics_bracket_radius_mm", 26.)?;
    let authored = std::str::from_utf8(&wider)?.replace("r=1.778,", "r=1.8,");
    assert_eq!(
        authored.as_bytes(),
        patch(
            &wider,
            &digest(&wider),
            &BTreeMap::from([(HOLE.into(), 1.8)])
        )?
    );
    let pts = [
        [23., 0., 5.5],
        [25.5, 0., 1.],
        [8.703797213, 6.914797213, 1.],
    ];
    for (bytes, expected, predicted) in [
        (&initial[..], [false, false, true], 7725.428660355),
        (&taller[..], [true, false, true], 9407.254366714),
        (&wider[..], [true, true, true], 10368.485205499),
        (authored.as_bytes(), [true, true, false], 10365.719964128),
    ] {
        let model = affine(bytes)?;
        assert_eq!(material_at(&model.csg, &pts)?, expected);
        let (volume, _) = sections::bracket(&read(bytes)?);
        assert!((volume - predicted).abs() < 1e-6, "{volume}");
    }
    let current = affine(authored.as_bytes())?;
    let (_, report) = redwood_cad::freecad_target::emit_bound(&current)?;
    assert_eq!(report.drivers[HOLE].consumers.len(), 4);
    assert_eq!(report.drivers[HOLE].value_mm, 1.8);
    Ok(())
}

fn shelf() -> Result<PathBuf> {
    // RichSteele/under-desk-shelf at 2e89930241f477262e0b0fecae1d88f71d9bbfd3.
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("holdout/sources/under-desk-shelf/Shelf.scad"),
    )
}

#[test]
#[ignore = "requires the collected shelf and STL"]
fn shelf_modules_and_minkowski_match_the_published_mesh() -> Result<()> {
    let file = shelf()?;
    let bytes = load(&file)?;
    let mesh_file = file.with_extension("stl");
    let mesh = load(&mesh_file)?;
    assert_eq!(
        digest(&bytes),
        "324155f98d759bc637ab79313ce4cff49e9a592a87df5ac376feab4fb7c9cc8e"
    );
    assert_eq!(
        digest(&mesh),
        "a48a809b9f9499e06f43f1d450bb52ebe3e7eb3471501fc652c19710ed15659f"
    );
    let bound = affine(&bytes)?;
    assert_eq!(bound.inputs["size_y"], 105.);
    assert_eq!(bound.inputs["mountingHoles_side_offset"], 20.);
    for source_only in ["size_x", "size_z", "cornerRadius", "ventHoleSpacing"] {
        assert!(
            !bound.inputs.contains_key(source_only),
            "affects loop bounds"
        );
    }
    let report = check_mesh(&bound.csg, &mesh)?;
    assert_eq!((report.triangles, report.congruent), (169780, 169780));
    let measured = interpret(&mesh_file, &mesh, true)?;
    let shape = &measured.single_part().context("expected one mesh")?.shape;
    let (volume, area) = sections::shelf(&read(&bytes)?);
    assert!(
        (shape.volume_mm3.unwrap() - volume).abs() < 0.01,
        "{volume}"
    );
    assert!((shape.area_mm2.unwrap() - area).abs() < 0.01, "{area}");
    Ok(())
}

#[test]
#[ignore = "requires the collected shelf source"]
fn nested_module_controls_survive_two_native_edits_and_one_source_edit() -> Result<()> {
    use redwood_cad::scad_source::material_at;
    let initial = load(&shelf()?)?;
    let longer = native_change(&initial, "size_y", 106.)?;
    let shifted = native_change(&longer, "mountingHoles_side_offset", 21.)?;
    let authored = std::str::from_utf8(&shifted)?.replace("size_z = 122;", "size_z = 121;");
    assert_eq!(
        authored.as_bytes(),
        patch(
            &shifted,
            &digest(&shifted),
            &BTreeMap::from([("size_z".into(), 121.)])
        )?
    );
    // Equal-volume screw moves require positional evidence in addition to volume.
    let pts = [
        [44., 105.5, 4.],
        [1., 18., 20.],
        [1., 23., 21.],
        [1., 50., 121.5],
        [9., 1., 9.],
        [9., 1., 12.25],
    ];
    for (bytes, expected, predicted) in [
        (
            &initial[..],
            [false, false, true, true, false, true],
            74813.949295162,
        ),
        (
            &longer[..],
            [true, false, true, true, false, true],
            75301.989295162,
        ),
        (
            &shifted[..],
            [true, true, false, true, false, true],
            75301.989295162,
        ),
        (
            authored.as_bytes(),
            [true, true, false, false, false, true],
            74537.989295162,
        ),
    ] {
        let model = affine(bytes)?;
        assert_eq!(material_at(&model.csg, &pts)?, expected);
        let (volume, _) = sections::shelf(&read(bytes)?);
        assert!((volume - predicted).abs() < 1e-6, "{volume}");
    }
    let final_part = affine(authored.as_bytes())?;
    let (_, report) = redwood_cad::freecad_target::emit_bound(&final_part)?;
    assert!(report.drivers["size_y"].consumers.len() > 266);
    assert_eq!(report.drivers["mountingHoles_side_offset"].value_mm, 21.);
    Ok(())
}

#[test]
#[ignore = "requires the collected shelf source"]
fn refuse_unsupported_sweeps_and_recursive_specializations() -> Result<()> {
    let initial = load(&shelf()?)?;
    let original = std::str::from_utf8(&initial)?;
    for (from, to) in [
        ("$fn=100;", "$fn=99;"),
        ("r=cornerRadius, h=0.01", "r1=cornerRadius, r2=2, h=0.01"),
        ("ventHole(radius, area_depth)", "ventHole(radius)"),
        (
            "module ventHole(radius, length) {",
            "module ventHole(radius, length) { ventHole(radius,length);",
        ),
        ("radius+spacing*2", "radius-2.5"),
    ] {
        assert!(
            compile(original.replace(from, to).as_bytes()).is_err(),
            "{to}"
        );
    }
    Ok(())
}
