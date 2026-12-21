//! All inputs from the real github collector. REDWOOD_DATA points at the directory
//! containing corpus/. No network access or authoring host is needed.
use anyhow::{Context, Result};
use redwood_cad::{
    design::{Design, Options, Target},
    interpret, json, load,
    mesh::portable::{Check, Source, emit, encode},
};
use std::{
    env, fs,
    path::{Path, PathBuf},
};

fn input(name: &str) -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("corpus")
            .join(name),
    )
}

#[test]
#[ignore = "requires the collected projects"]
fn roundtrip_button_requires_declared_stl_units() -> Result<()> {
    let file = input("p4/wave_43/exports/Button.stl")?;
    let bytes = load(&file)?;
    assert!(encode(&file, &bytes, false).is_err());
    let tmp = tempfile::tempdir()?;
    let dir = tmp.path().join("view");
    let unitless = Design::import(&file, None, "p4/button", Options::default())?;
    assert!(unitless.export(Target::ThreeMf, &dir, false, true).is_err());
    assert!(!dir.exists());
    let package = tmp.path().join("button.mcad");
    Design::import(
        &file,
        None,
        "p4/button",
        Options {
            assume_mm: true,
            ..Options::default()
        },
    )?
    .write(&package)?;
    let part = Design::open(&package)?;
    let tree = tmp.path().join("unpacked");
    part.unpack(&tree)?;
    let retained: Source = serde_json::from_slice(&load(&tree.join("mesh-report.json"))?)?;
    assert!(retained.assumed_mm);
    let original = tmp.path().join("source");
    let native = part.export(Target::Original, &original, false, false)?;
    assert_eq!(load(&original.join(native.file))?, bytes);
    let view = part.export(Target::ThreeMf, &dir, false, false)?;
    let verified = part.verify_export(&dir)?;
    assert_eq!(json(&verified)?, json(&view)?);
    let check: Check = serde_json::from_value(verified.validation)?;
    assert!(check.graph_preserved);
    assert_eq!(view.sha256, check.output_sha256);
    let saved = dir.join(view.file);
    let (graph, _) = encode(&saved, &load(&saved)?, false)?;
    let (stl, check) = emit(&graph, "stl", true)?;
    assert_eq!(check.max_vertex_error_mm, 0.);
    let imported = Design::import(&saved, None, "p4/button-3mf", Options::default())?;
    let returned = tmp.path().join("stl");
    let round_trip = imported.export(Target::Stl, &returned, false, true)?;
    assert_eq!(load(&returned.join(round_trip.file))?, stl);
    assert_eq!(
        imported.verify_export(&returned)?.sha256,
        check.output_sha256
    );
    let before = interpret(&file, &bytes, true)?;
    let after = interpret(&file, &stl, true)?;
    assert_eq!(
        before.bodies[0].shape.triangles,
        after.bodies[0].shape.triangles
    );
    assert_eq!(
        before.bodies[0].shape.bounds_mm,
        after.bodies[0].shape.bounds_mm
    );
    assert_eq!(
        before.bodies[0].shape.volume_mm3,
        after.bodies[0].shape.volume_mm3
    );
    fs::write(&saved, b"altered")?;
    assert!(part.verify_export(&dir).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn color_and_material_groups_survive_3mf_only() -> Result<()> {
    for (name, instances, palettes, triangles) in [
        ("p4/wave_43/exports/wave43_case.3mf", 4, 1, 45438),
        (
            "umbilical/V0-Umbilical/STLs/Multicolor PCB Cover/PCB_Multicolor.3mf",
            6,
            6,
            6880,
        ),
    ] {
        let path = input(name)?;
        let original = load(&path)?;
        let (payload, source) = encode(&path, &original, false)?;
        assert_eq!(
            (
                source.instances,
                source.palette_count,
                source.placed_triangles
            ),
            (instances, palettes, triangles)
        );
        let (model, check) = emit(&payload, "3mf", false)?;
        assert!(check.graph_preserved && check.losses.is_empty());
        let (reimported, _) = encode(&path, &model, false)?;
        let graph = |bytes: &[u8]| -> Result<serde_json::Value> {
            Ok(serde_json::from_slice::<serde_json::Value>(bytes)?["scene"].take())
        };
        assert_eq!(graph(&reimported)?, graph(&payload)?);
        assert!(emit(&payload, "stl", false).is_err());
        let (_, flat) = emit(&payload, "stl", true)?;
        assert_eq!(flat.triangles, triangles);
        assert!(!flat.graph_preserved && flat.losses.iter().any(|w| w.contains("material")));
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn reused_instances_keep_their_own_placement_and_extruder() -> Result<()> {
    let path = input("p4/FreeCAD_legacy/waveshare_4_3/KernWaveshare4.3.3mf")?;
    let raw = load(&path)?;
    let (payload, source) = encode(&path, &raw, false)?;
    assert_eq!(
        (
            source.instances,
            source.mesh_definitions,
            source.component_definitions,
            source.placed_triangles
        ),
        (9, 5, 9, 103190)
    );
    assert_eq!(source.slicer_extruders["3D/3dmodel.model#13"], "2");
    assert_eq!(source.slicer_extruders["3D/3dmodel.model#11"], "3");
    assert!(emit(&payload, "3mf", false).is_err());
    let (exported, checked) = emit(&payload, "3mf", true)?;
    assert!(checked.losses.iter().any(|s| s.contains("extruder")));
    // The observation reader follows independent external component
    // resolution and provides a second check on transformed body order and bounds.
    let before = interpret(&path, &raw, false)?;
    let after = interpret(&path, &exported, false)?;
    assert_eq!(after.occurrences.len(), 18);
    for (a, b) in before.bodies.iter().zip(&after.bodies) {
        assert_eq!(a.shape.bounds_mm, b.shape.bounds_mm);
        assert_eq!(a.shape.triangles, b.shape.triangles);
    }
    let (stl, check) = emit(&payload, "stl", true)?;
    assert_eq!(check.triangles, 103190);
    assert!(check.max_vertex_error_mm > 0. && check.max_vertex_error_mm < 0.001);
    let single = interpret(Path::new("flat.stl"), &stl, true)?;
    assert_eq!(single.bodies[0].shape.triangles, Some(103190));
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn assembly_preserves_relative_placement_but_changes_printable_grouping() -> Result<()> {
    let path = input("umbilical/V0-Umbilical/STLs/Multicolor PCB Cover/PCB_Multicolor.3mf")?;
    let raw = load(&path)?;
    let (payload, source) = encode(&path, &raw, false)?;
    assert_eq!(source.build_items, 6);
    assert!(emit(&payload, "3mf-assembly", false).is_err());
    let tmp = tempfile::tempdir()?;
    let dir = tmp.path().join("assembly");
    let package = tmp.path().join("cover.mcad");
    Design::import(&path, None, "umbilical/pcb-cover", Options::default())?.write(&package)?;
    let cover = Design::open(&package)?;
    let tree = tmp.path().join("unpacked");
    cover.unpack(&tree)?;
    let retained: Source = serde_json::from_slice(&load(&tree.join("mesh-report.json"))?)?;
    assert_eq!(source, retained);
    assert_eq!(load(&tree.join("mesh.json"))?, payload);
    assert!(
        cover
            .export(Target::ThreeMfAssembly, &dir, false, false)
            .is_err()
    );
    assert!(!dir.exists());
    let mut issued = cover.export(Target::ThreeMfAssembly, &dir, false, true)?;
    let verified = cover.verify_export(&dir)?;
    assert_eq!(json(&verified)?, json(&issued)?);
    let check: Check = serde_json::from_value(verified.validation)?;
    assert_eq!(check.format, "3mf");
    assert!(check.as_assembly && !check.graph_preserved);
    assert!(
        check
            .losses
            .iter()
            .any(|l| l.contains("separate build items"))
    );
    let (grouped, info) = encode(&path, &load(&dir.join(&issued.file))?, false)?;
    assert_eq!(info.build_items, 1);
    assert_eq!(info.instances, source.instances);
    assert_eq!(info.component_definitions, source.component_definitions + 1);
    assert_eq!(info.palette_count, source.palette_count);
    assert_eq!(info.placed_triangles, source.placed_triangles);
    assert_eq!(
        emit(&grouped, "stl", true)?.0,
        emit(&payload, "stl", true)?.0
    );
    assert!(emit(&grouped, "3mf-assembly", true).is_err());

    // Negative cases only change metadata on the published model.
    let mut graph: serde_json::Value = serde_json::from_slice(&payload)?;
    graph["scene"]["build"][0]["part_number"] = "part-1".into();
    let numbered = serde_json::to_vec(&graph)?;
    assert!(emit(&numbered, "3mf", true).is_ok());
    assert!(emit(&numbered, "3mf-assembly", true).is_err());
    graph["scene"]["build"][0]["part_number"] = serde_json::Value::Null;
    graph["scene"]["build"][0]["printable"] = false.into();
    graph["source"]["nonprintable_items"] = 1.into();
    let hidden = serde_json::to_vec(&graph)?;
    assert!(emit(&hidden, "3mf", true).is_ok());
    assert!(emit(&hidden, "3mf-assembly", true).is_err());

    issued.validation["as_assembly"] = false.into();
    fs::write(dir.join("export.json"), json(&issued)?)?;
    assert!(cover.verify_export(&dir).is_err());
    assert!(cover.accept(&dir).is_err());
    Ok(())
}
