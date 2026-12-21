//! Git snapshot to .mcad, back to a new Git snapshot. Every CAD byte
//! comes from the original GitHub selections, with their published spelling.
use anyhow::{Context, Result};
use redwood_cad::{
    design::{Design, Edits, Options, Target},
    load, snapshot,
};
use std::{
    env, fs,
    path::{Path, PathBuf},
};

#[test]
fn original_program_return_and_check_in_preserve_literal_spelling() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let raw = tmp.path().join("raw");
    fs::create_dir(&raw)?;
    fs::copy("tests/fixtures/hose/before.scad", raw.join("hose.scad"))?;
    let before = tmp.path().join("before");
    let after = tmp.path().join("after");
    snapshot::capture(&raw, &before, true, &[])?;
    let design = Design::checkout(&before, "hose.scad", None, "hose", None, None)?;
    let dir = tmp.path().join("host");
    let receipt = design.export(Target::Original, &dir, false, false)?;
    let proposed = include_str!("fixtures/hose/mid.scad").replace("= 43.5;", "= +4.350e1;");
    fs::write(dir.join(receipt.file), &proposed)?;
    let next = design.accept(&dir)?;
    let checked = next.check_in(&before, Some(&after), false)?;
    assert_eq!(checked.replacements.len(), 1);
    assert_eq!(load(&after.join("sources/hose.scad"))?, proposed.as_bytes());
    assert_eq!(
        load(&before.join("sources/hose.scad"))?,
        include_bytes!("fixtures/hose/before.scad")
    );
    snapshot::verify(&after, true)?;
    Ok(())
}

#[test]
#[ignore = "requires the collected LMN-3 project"]
fn linked_assembly_round_trips_exact_paths_and_withholds_scripted_followers() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let raw = tmp.path().join("raw");
    let before = tmp.path().join("before");
    let after = tmp.path().join("after");
    let root = PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
        .join("corpus/lmn-before");
    let source = "assemblies/assembly.FCStd";
    for file in [
        source,
        "bottom_layer/bottom_layer.FCStd",
        "hyperpixel/hyperpixel.FCStd",
        "lower_layer/lower_layer.FCStd",
        "master.FCStd",
        "pcb/pcb.FCStd",
        "raspberry_pi/raspberry_pi_4.FCStd",
        "switch_layer/switch_layer.FCStd",
        "top_layer/top_layer.FCStd",
        "top_layer/top_layer_thin.FCStd",
    ] {
        let target = raw.join(file);
        fs::create_dir_all(target.parent().unwrap())?;
        fs::copy(root.join(file), target)?;
    }
    snapshot::capture(&raw, &before, false, &[])?;
    let base = Design::checkout(&before, source, None, "keyboard", None, None)?;
    assert_eq!(base.meta().origin.as_ref().unwrap().attachments.len(), 9);
    assert!(base.meta().limitations.contains_key("partial_projection"));
    assert_eq!(
        base.meta().drivers["master.lower_layer_thickness"].value,
        3.
    );
    let file = tmp.path().join("keyboard.mcad");
    base.write(&file)?;
    let out = tmp.path().join("recipient");
    assert!(base.export(Target::Openscad, &out, false, false).is_err());
    let view = base.export(Target::Openscad, &out, false, true)?;
    let scad = out.join(view.file);
    let text = fs::read_to_string(&scad)?;
    assert_eq!(text.matches("multmatrix(").count(), 8);
    fs::write(
        &scad,
        text.replace(
            "rw_lower_layer_thickness = 3;",
            "rw_lower_layer_thickness = 4;",
        )
        .replace(
            "rw_top_layer_thickness = 3;",
            "rw_top_layer_thickness = 4.25;",
        ),
    )?;
    let new = Design::open(&file)?.accept(&out)?;
    new.replay()?;
    let delta = base.delta(&new)?;
    assert_eq!(delta.drivers.len(), 2);
    assert_eq!(
        new.meta()
            .origin
            .as_ref()
            .unwrap()
            .unresolved_followers
            .len(),
        8
    );
    assert!(new.check_in(&before, Some(&after), false).is_err());
    assert!(!after.exists());
    let planned = new.check_in(&before, Some(&after), true)?;
    assert!(planned.pending_rebuild.contains(source));
    assert_eq!(planned.replacements.len(), 4);
    let restored = tmp.path().join("native");
    new.export(Target::Original, &restored, false, false)?;
    let checked = snapshot::verify(&after, true)?;
    assert!(checked.pending_rebuild.contains(source));
    for name in checked.files.keys() {
        assert_eq!(
            load(&after.join("sources").join(name))?,
            load(&restored.join("source").join(name))?
        );
    }
    assert!(Design::checkout(&after, source, None, "keyboard", None, None).is_err());
    assert!(new.accept(&out).is_err());
    Ok(())
}

#[test]
fn checked_out_edit_preserves_but_invalidates_its_published_derivative() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let root = tmp.path();
    let before = root.join("before");
    let after = root.join("after");
    let source = "spacer-9mm4.FCStd";
    let step = "spacer-9mm4.step";
    let rule = format!("{source}={step}");
    let original = snapshot::capture(Path::new("tests/fixtures/reprap"), &before, false, &[rule])?;
    let d = Design::checkout(&before, source, None, "reprap/9", None, None)?;
    d.replay()?;
    let next = d.revise(Edits::from([("pad_length".into(), 16.4)]))?;
    next.replay()?;
    let plan = next.check_in(&before, None, false)?;
    assert_eq!(plan.pending_rebuild, [step.to_string()].into());
    assert_eq!(plan.withdrawn_exports.len(), 1);
    assert_eq!(plan.replacements.len(), 1);
    assert!(next.check_in(&before, Some(&after), false).is_err());
    assert!(!after.exists());
    next.check_in(&before, Some(&after), true)?;
    let updated = snapshot::verify(&after, true)?;
    assert!(updated.exports.is_empty());
    assert_eq!(updated.pending_rebuild, plan.pending_rebuild);
    assert_eq!(updated.files[source].sha256, next.meta().source_sha256);
    for name in [step, "spacer-7mm.FCStd", "spacer-16mm4.FCStd"] {
        assert_eq!(updated.files[name].sha256, original.files[name].sha256);
        assert_eq!(
            updated.files[name].view_sha256,
            original.files[name].view_sha256
        );
    }
    assert!(Design::checkout(&after, step, None, "obsolete", None, None).is_err());
    Design::checkout(&after, source, None, "reprap/9", None, None)?.replay()?;
    assert!(next.check_in(&after, None, false).is_err());
    assert_eq!(snapshot::verify(&before, true)?.exports.len(), 1);
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn master_closure_roundtrips_and_invalidation_reaches_other_layers() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let root = tmp.path();
    let data =
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?).join("corpus");
    let top = "lmn-before/top_layer/top_layer.FCStd";
    let lower = "lmn-before/lower_layer/lower_layer.FCStd";
    let master = "lmn-before/master.FCStd";
    let raw = root.join("input");
    let single = Design::import(&data.join(top), None, "panel", Options::default())?;
    assert!(
        single
            .meta()
            .limitations
            .contains_key("external_dependencies")
    );
    for name in [top, lower, master] {
        let dest = raw.join(name);
        fs::create_dir_all(dest.parent().unwrap())?;
        fs::copy(data.join(name), dest)?;
    }
    let tree = root.join("base");
    snapshot::capture(&raw, &tree, false, &[])?;
    let checkout = |m| Design::checkout(&tree, top, m, "panel", Some("lmn-before"), None);
    assert!(checkout(Some(lower)).is_err());
    let packed = root.join("bound.mcad");
    checkout(None)?.write(&packed)?;
    let frozen = Design::open(&packed)?;
    frozen.replay()?;
    let origin = frozen.meta().origin.as_ref().unwrap();
    assert!(origin.attachments.contains_key(master));
    let out = root.join("pair");
    let receipt = frozen.export(Target::Original, &out, false, false)?;
    assert_eq!(receipt.file, format!("source/{top}"));
    for name in [top, master] {
        assert_eq!(
            load(&out.join("source").join(name))?,
            load(&data.join(name))?
        );
    }
    assert!(!out.join("source").join(lower).exists());
    let draft = checkout(Some(master))?;
    assert!(
        !draft
            .meta()
            .limitations
            .contains_key("external_dependencies")
    );
    let edit = draft.revise(Edits::from([("top_layer_thickness".into(), 4.25)]))?;
    edit.replay()?;
    let next = root.join("successor");
    let plan = edit.check_in(&tree, Some(&next), true)?;
    assert_eq!(plan.replacements.len(), 2);
    assert_eq!(plan.pending_rebuild, [lower.to_owned()].into());
    let revised = Design::checkout(&next, top, Some(master), "panel", Some("lmn-before"), None)?;
    assert_eq!(revised.meta().drivers["top_layer_thickness"].value, 4.25);
    assert!(Design::checkout(&next, lower, Some(master), "other", None, None).is_err());
    Ok(())
}
