//! Test complete user-visible packages from published designs. Reader and writer
//! tests cover individual translators. These cases cover their composition.
use anyhow::{Context, Result};
use redwood_cad::{
    design::{Authority, Design, Edits, Options, Target, ViewKind},
    digest, load,
};
use std::{
    env, fs,
    path::{Path, PathBuf},
};

fn spacer() -> Result<Design> {
    Design::import(
        Path::new("tests/fixtures/reprap/spacer-7mm.FCStd"),
        None,
        "reprap/spacer",
        Options::default(),
    )
}

fn data(file: &str) -> Result<PathBuf> {
    Ok(PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?).join(file))
}

#[test]
fn transferred_controls_are_traced_to_the_actual_recipient() -> Result<()> {
    let fixture = Path::new("tests/fixtures/hose/before.scad");
    let hose = Design::import(
        fixture,
        None,
        "mo271/models/hose_adapter",
        Options {
            assume_mm: true,
            ..Options::default()
        },
    )?;
    let target = hose.interface(Target::Freecad)?;
    assert_eq!(target.kind, ViewKind::Geometry);
    assert_eq!(target.inputs.len(), 8);
    assert_eq!(target.omitted_inputs.len(), 1);
    assert!(target.omitted_inputs.contains_key("smoothness"));
    let saw = &target.inputs["adapter_inner_diameter_saw"];
    assert_eq!(saw.field, "Spreadsheet.B1");
    assert_eq!(saw.alias.as_deref(), Some("rw_dim_0001"));
    assert_eq!(saw.driver.value, 43.);
    assert_eq!(saw.consumers, ["RwPrism0002.Circumradius"]);
    let dir = tempfile::tempdir()?;
    let receipt = hose.export(Target::Freecad, &dir.path().join("editor"), false, false)?;
    assert_eq!(target.recipient_sha256, receipt.sha256);
    assert_eq!(target.revision, receipt.revision);
    let sheet = hose.interface(Target::Sheet)?;
    assert_eq!(sheet.kind, ViewKind::Parameters);
    assert_eq!(sheet.inputs.len(), 9);
    assert_eq!(
        sheet.inputs["adapter_inner_diameter_saw"].field,
        "Spreadsheet.B2"
    );
    assert!(sheet.omitted_inputs.is_empty());
    let part = spacer()?;
    assert!(part.interface(Target::Step).is_err());
    let program = part.interface(Target::Openscad)?;
    assert_eq!(program.inputs.len(), 3);
    assert_eq!(program.inputs["inner_radius"].field, "rw_inner_radius");
    let next = part.revise(Edits::from([("inner_radius".into(), 2.5)]))?;
    let new = next.interface(Target::Openscad)?;
    assert_ne!(new.recipient_sha256, program.recipient_sha256);
    assert_eq!(new.inputs["inner_radius"].driver.value, 2.5);
    assert_eq!(
        new.inputs["inner_radius"].field,
        program.inputs["inner_radius"].field
    );
    Ok(())
}

#[test]
fn package_overwrite_integrity_and_native_step_transfer() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    let base = spacer()?;
    let archive = root.join("before.mcad");
    base.write(&archive)?;
    let mislabeled = root.join("archive.zip");
    fs::copy(&archive, &mislabeled)?;
    assert!(Design::open(&mislabeled).is_err());
    assert!(base.write(&archive).is_err());
    assert!(base.write(&root.join("wrong.FCStd")).is_err());
    let bytes = load(&archive)?;
    let opened = Design::open(&archive)?;
    opened.replay()?;
    assert_eq!(opened.revision(), base.revision());
    let tree = root.join("parts");
    opened.unpack(&tree)?;
    assert!(opened.unpack(&tree).is_err());
    let repacked = root.join("repacked.mcad");
    Design::open(&tree)?.write(&repacked)?;
    assert_eq!(bytes, load(&repacked)?);
    let out = root.join("step");
    let step = base.export(Target::Step, &out, false, false)?;
    assert_eq!(step.validation["fully_measured"], true);
    assert_eq!(digest(&load(&out.join(step.file))?), step.sha256);
    let original = root.join("native");
    let receipt = base.export(Target::Original, &original, false, false)?;
    assert_eq!(
        load(&original.join(receipt.file))?,
        include_bytes!("fixtures/reprap/spacer-7mm.FCStd")
    );
    let refused = root.join("unsupported");
    assert!(
        base.export(Target::Freecad, &refused, false, false)
            .is_err()
    );
    assert!(!refused.exists());
    assert!(Design::open(&archive)?.accept(&out).is_err());
    fs::copy(
        "tests/fixtures/reprap/spacer-9mm4.FCStd",
        tree.join("source.bin"),
    )?;
    assert!(Design::open(&tree).is_err());
    // A renamed local ZIP header must not be masked by the central index.
    let mut bad = bytes;
    let offset = bad
        .windows(10)
        .position(|s| s == b"source.bin")
        .context("source ZIP entry")?;
    bad[offset] = b'x';
    fs::write(root.join("bad.mcad"), bad)?;
    assert!(Design::open(&root.join("bad.mcad")).is_err());
    Ok(())
}

#[test]
fn managed_scad_only_changes_the_bound_native_dimension() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let out = tmp.path().join("view");
    let base = spacer()?;
    let receipt = base.export(Target::Openscad, &out, false, false)?;
    let program = out.join(receipt.file);
    let text = fs::read_to_string(&program)?;
    let revision = base.revision().to_owned();
    assert!(text.contains(&revision));
    assert_eq!(spacer()?.accept(&out)?.revision(), revision);
    fs::write(
        &program,
        text.replace("rw_pad_length = 7;", "rw_pad_length = 9.4;"),
    )?;
    let edited = base.accept(&out)?;
    edited.replay()?;
    assert_eq!(edited.meta().parent.as_ref(), Some(&revision));
    assert_eq!(edited.meta().drivers["pad_length"].value, 9.4);
    assert_eq!(
        edited.revision(),
        spacer()?
            .revise(Edits::from([("pad_length".into(), 9.4)]))?
            .revision()
    );
    let after = edited.export(Target::Step, &tmp.path().join("after"), false, false)?;
    assert_eq!(after.validation["fully_measured"], true);
    assert!(edited.accept(&out).is_err());
    fs::write(&program, format!("{text}\n// additional recipient text\n"))?;
    let with_comment = spacer()?.accept(&out)?;
    assert!(
        with_comment
            .meta()
            .limitations
            .contains_key("recipient_code")
    );
    with_comment.replay()?;
    for (key, n) in [
        ("pad_length", 0.),
        ("pad_length", f64::NAN),
        ("inner_radius", 14.),
    ] {
        assert!(spacer()?.revise(Edits::from([(key.into(), n)])).is_err());
    }
    Ok(())
}

#[test]
fn ordinary_git_files_do_not_become_mechanical_programs() -> Result<()> {
    use redwood_cad::snapshot;
    let tmp = tempfile::tempdir()?;
    let source = tmp.path().join("project");
    fs::create_dir(&source)?;
    let code = source.join("main.rs");
    let actual = include_bytes!("../src/main.rs");
    fs::write(&code, actual)?;
    assert!(Design::import(&code, None, "software", Options::default()).is_err());
    let tree = tmp.path().join("tree");
    snapshot::capture(&source, &tree, false, &[])?;
    let restored = tmp.path().join("restored");
    snapshot::restore(&tree, &restored)?;
    assert_eq!(load(&restored.join("main.rs"))?, actual);
    Ok(())
}

#[test]
fn measured_values_are_recomputed_outside_the_design_digest() -> Result<()> {
    let base = spacer()?;
    let tmp = tempfile::tempdir()?;
    let root = tmp.path().join("checkout");
    base.unpack(&root)?;
    let stored: redwood_cad::model::Document =
        serde_json::from_slice(&load(&root.join("observations.json"))?)?;
    let shape = &stored.single_part().context("archived topology")?.shape;
    assert_eq!(shape.faces, Some(4));
    assert!(shape.volume_mm3.is_none() && shape.numeric_error_mm3.is_none());
    assert!(stored.diagnostics.contains_key("measure.on_export"));
    let metrics = tmp.path().join("metrics");
    let receipt = base.export(Target::Observations, &metrics, false, false)?;
    let observed: redwood_cad::model::Document =
        serde_json::from_slice(&load(&metrics.join(receipt.file))?)?;
    assert_eq!(stored.source_sha256, observed.source_sha256);
    let measured = &observed.single_part().context("measured part")?.shape;
    assert_eq!(measured.faces, shape.faces);
    let analytic = std::f64::consts::PI * (25. - 2.25 * 2.25) * 7.;
    assert!((measured.volume_mm3.unwrap() - analytic).abs() < 1e-8);
    assert!(measured.numeric_error_mm3.is_some());
    assert_eq!(receipt.validation["authoritative_for_edits"], false);
    assert_eq!(base.revision(), receipt.revision);
    Design::open(&root)?.replay()
}

#[test]
fn incoming_annular_save_must_prove_native_identity() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let exported = tmp.path().join("source");
    let base = spacer()?;
    assert_eq!(base.meta().drivers.len(), 3);
    let receipt = base.export(Target::Original, &exported, false, false)?;
    let file = exported.join(receipt.file);
    assert_eq!(spacer()?.accept(&exported)?.revision(), base.revision());
    let edited = spacer()?.revise(Edits::from([
        ("inner_radius".into(), 2.5),
        ("outer_radius".into(), 5.5),
    ]))?;
    let output = tmp.path().join("edited");
    let saved = edited.export(Target::Original, &output, false, false)?;
    fs::copy(output.join(saved.file), &file)?;
    let returned = spacer()?.accept(&exported)?;
    returned.replay()?;
    assert_eq!(returned.revision(), edited.revision());
    assert_eq!(returned.meta().parent.as_deref(), Some(base.revision()));
    assert_eq!(returned.meta().source_sha256, digest(&load(&file)?));
    assert!(returned.accept(&exported).is_err());
    // The alternate published part has the same document Id and constraint
    // addresses. Its different feature label is outside our edit contract.
    fs::copy("tests/fixtures/reprap/spacer-9mm4.FCStd", file)?;
    assert!(base.accept(&exported).is_err());
    Ok(())
}

#[test]
fn incoming_native_program_owns_its_exact_literal_spelling() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let before = || {
        Design::import(
            Path::new("tests/fixtures/hose/before.scad"),
            None,
            "hose",
            Options {
                assume_mm: true,
                ..Default::default()
            },
        )
    };
    let out = tmp.path().join("export");
    let name = before()?.export(Target::Original, &out, false, false)?.file;
    let file = out.join(name);
    let published = include_str!("fixtures/hose/mid.scad");
    let edited = published.replace("= 43.5;", "= +4.3500e1;");
    assert_ne!(edited, published);
    fs::write(&file, &edited)?;
    let next = before()?.accept(&out)?;
    next.replay()?;
    assert_eq!(
        next.meta().drivers["adapter_inner_diameter_saw"].value,
        43.5
    );
    assert_eq!(next.meta().parent.as_deref(), Some(before()?.revision()));
    assert_eq!(next.meta().source_sha256, digest(edited.as_bytes()));
    let recovered = tmp.path().join("recovered");
    let copy = next.export(Target::Original, &recovered, false, false)?;
    assert_eq!(load(&recovered.join(copy.file))?, edited.as_bytes());
    assert!(next.accept(&out).is_err());
    fs::write(&file, published.replace("difference()", "union()"))?;
    assert!(before()?.accept(&out).is_err());
    Ok(())
}

#[test]
#[ignore = "requires real saved FreeCAD and OpenSCAD edits from the spacer demonstration"]
fn four_edits_across_a_native_freecad_save_replay_exactly() -> Result<()> {
    let root = PathBuf::from(env::var_os("MCAD_EVIDENCE").context("set MCAD_EVIDENCE")?)
        .join("examples/spacer");
    let mut current = spacer()?;
    for (view, label) in [
        ("bore-scad", "bore"),
        ("outer-scad", "outer"),
        ("length-original", "length"),
        ("follow-up-scad", "follow-up"),
    ] {
        let previous = current.revision().to_owned();
        current = current.accept(&root.join(view))?;
        assert_eq!(current.meta().parent, Some(previous));
        current.replay()?;
        let expected = Design::open(&root.join(format!("{label}.mcad")))?;
        assert_eq!(current.revision(), expected.revision());
    }
    assert_eq!(current.meta().drivers["pad_length"].value, 9.4);
    assert_eq!(current.meta().drivers["inner_radius"].value, 2.75);
    assert_eq!(current.meta().drivers["outer_radius"].value, 5.5);
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn fusion_sequence_keeps_support_references_after_three_projected_edits() -> Result<()> {
    let path = data("corpus/picotty/Enclosure Cad/PICOTTY-ENCLOSURE.f3d")?;
    let start = || {
        Design::import(
            &path,
            None,
            "picotty",
            Options {
                feature: Some("sequence".into()),
                ..Default::default()
            },
        )
    };
    let tmp = tempfile::tempdir()?;
    let export_program = |design: &Design, name: &str| -> Result<serde_json::Value> {
        let dest = tmp.path().join(name);
        let written = design.export(Target::Program, &dest, false, false)?;
        Ok(serde_json::from_slice(&load(&dest.join(written.file))?)?)
    };
    let mut current = start()?;
    assert_eq!(current.meta().drivers.len(), 5);
    assert!(
        current
            .meta()
            .drivers
            .values()
            .all(|d| d.scope == Authority::Projection)
    );
    let first = export_program(&current, "first")?;
    assert_eq!(first["sweeps"].as_array().unwrap().len(), 10);
    assert_eq!(first["steps"].as_array().unwrap().len(), 3);
    for (key, v) in [("d39", 2.), ("depth_d41", 0.55), ("d35", 87.5)] {
        let dir = tmp.path().join(key);
        let view = current.export(Target::Openscad, &dir, false, false)?;
        let file = dir.join(view.file);
        let before = fs::read_to_string(&file)?;
        let old = format!("rw_{key} = {};", current.meta().drivers[key].value);
        assert_eq!(before.matches(&old).count(), 1);
        fs::write(&file, before.replace(&old, &format!("rw_{key} = {v};")))?;
        let parent = current.revision().to_owned();
        current = current.accept(&dir)?;
        assert_eq!(current.meta().parent, Some(parent));
        assert_eq!(current.meta().drivers[key].value, v);
    }
    current.replay()?;
    assert_eq!(current.meta().drivers["d39"].value, 2.);
    assert_eq!(current.meta().drivers["depth_d41"].value, 0.55);
    let last = export_program(&current, "last")?;
    for i in 0..3 {
        for k in ["face_id", "loop_ids", "depends_on", "evaluation_id"] {
            assert!(!first["steps"][i][k].is_null());
            assert_eq!(first["steps"][i][k], last["steps"][i][k]);
        }
    }
    let z = |p: &serde_json::Value| p["steps"][2]["support_z_mm"].as_f64().unwrap();
    assert!((z(&first) + 37.7).abs() < 1e-8);
    assert!((z(&last) + 38.3).abs() < 1e-8);
    let original = tmp.path().join("original");
    let file = current.export(Target::Original, &original, false, false)?;
    assert_eq!(load(&original.join(file.file))?, load(&path)?);
    assert!(!current.meta().targets.contains_key(&Target::Step));
    let fc = tmp.path().join("native");
    current.export(Target::Freecad, &fc, false, false)?;
    let revision = current.revision().to_owned();
    assert_eq!(current.accept(&fc)?.revision(), revision);
    for (k, v) in [("d39", 0.3), ("d35", 86.5)] {
        assert!(start()?.revise(Edits::from([(k.into(), v)])).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn fusion_prefix_returns_depth_and_preserves_archive() -> Result<()> {
    let src = data("corpus/picotty/Enclosure Cad/PICOTTY-ENCLOSURE.f3d")?;
    let base = Design::import(
        &src,
        None,
        "picotty",
        Options {
            feature: Some("prefix".into()),
            ..Default::default()
        },
    )?;
    let tmp = tempfile::tempdir()?;
    let view = tmp.path().join("view");
    assert_eq!(base.meta().drivers["d35"].scope, Authority::Projection);
    assert_eq!(base.meta().drivers["d35"].value, 88.);
    assert!(!base.meta().targets.contains_key(&Target::Step));
    let receipt = base.export(Target::Openscad, &view, false, false)?;
    let file = view.join(receipt.file);
    let text = fs::read_to_string(&file)?;
    assert!(text.contains("rw_d35 = 88;"));
    fs::write(&file, text.replace("rw_d35 = 88;", "rw_d35 = 86.5;"))?;
    let next = base.accept(&view)?;
    next.replay()?;
    assert_eq!(next.meta().drivers["d35"].value, 86.5);
    let out = tmp.path().join("original");
    let native = next.export(Target::Original, &out, false, false)?;
    assert_eq!(load(&out.join(native.file))?, load(&src)?);
    let fc = tmp.path().join("native");
    next.export(Target::Freecad, &fc, false, false)?;
    let revision = next.revision().to_string();
    assert_eq!(next.accept(&fc)?.revision(), revision);
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn lossy_projection_is_explicit_and_drops_stale_solid_cache() -> Result<()> {
    let src = data("corpus/p4/p4_pico/back_shell.sc")?;
    let base = Design::import(&src, None, "p4/enclosure", Options::default())?;
    let tmp = tempfile::tempdir()?;
    for target in [Target::Freecad, Target::Openscad] {
        let out = tmp.path().join(format!("{target:?}"));
        assert!(base.export(target, &out, false, false).is_err());
        assert!(!out.exists());
        base.export(target, &out, false, true)?;
    }
    assert!(base.meta().targets.contains_key(&Target::Step));
    let changed = base.revise(Edits::from([("floor_t".into(), 1.7)]))?;
    changed.replay()?;
    assert!(!changed.meta().targets.contains_key(&Target::Step));
    Ok(())
}
