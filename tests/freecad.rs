//! Opt-in round trips and adversarial edits on the upstream profiles.
use anyhow::{Context, Result};
use redwood_cad::{
    compiler,
    design::{Design, Options, Target},
    interpret, load,
};
use std::{
    fs,
    path::{Path, PathBuf},
};

fn path(name: &str) -> Result<PathBuf> {
    Ok(PathBuf::from(std::env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?).join(name))
}

fn volume(file: &Path) -> Result<f64> {
    interpret(file, &load(file)?, false)?
        .single_part()
        .context("one solid")?
        .shape
        .volume_mm3
        .context("missing volume")
}

fn export(design: &Design, target: Target, dir: &Path) -> Result<PathBuf> {
    let receipt = design.export(target, dir, false, false)?;
    assert_eq!(receipt.revision, design.revision());
    Ok(dir.join(receipt.file))
}

fn program(design: &Design, dir: &Path) -> Result<compiler::Program> {
    #[derive(serde::Deserialize)]
    struct Model {
        program: compiler::Program,
    }
    let path = export(design, Target::Program, dir)?;
    Ok(serde_json::from_slice::<Model>(&load(&path)?)?.program)
}

fn analytic_volume(program: &compiler::Program) -> Result<f64> {
    Ok(program
        .check()?
        .extrusion
        .context("missing extrusion")?
        .volume())
}

/// A no-edit return must preserve every byte, including both linked files,
/// the typed program and the recipient's local OpenSCAD region.
fn check_noop(design: &Design, dir: &Path) -> Result<PathBuf> {
    fs::create_dir(dir)?;
    let before = dir.join("before.mcad");
    let after = dir.join("after.mcad");
    let recipient = dir.join("recipient");
    design.write(&before)?;
    let reopened = Design::open(&before)?;
    reopened.replay()?;
    export(&reopened, Target::Openscad, &recipient)?;
    let unchanged = reopened.accept(&recipient)?;
    assert_eq!(unchanged.revision(), design.revision());
    unchanged.write(&after)?;
    assert!(
        load(&before)? == load(&after)?,
        "no-edit return changed the package"
    );
    Ok(recipient)
}

fn edit(design: Design, dir: &Path, key: &str, old: f64, new: f64) -> Result<Design> {
    assert_eq!(design.meta().drivers[key].value, old);
    fs::create_dir(dir)?;
    let recipient = dir.join("recipient");
    let file = export(&design, Target::Openscad, &recipient)?;
    let view = fs::read_to_string(&file)?;
    let mut updated = view.replace(&format!("rw_{key} = {old};"), &format!("rw_{key} = {new};"));
    assert_ne!(view, updated);
    let tail = format!("local_height = rw_{key} * 2;\n");
    if !updated.ends_with(&tail) {
        updated.push_str(&tail);
    }
    fs::write(file, updated)?;
    let parent = design.revision().to_owned();
    let changed = design.accept(&recipient)?;
    let archive = dir.join("changed.mcad");
    changed.write(&archive)?;
    let reopened = Design::open(&archive)?;
    reopened.replay()?;
    assert_eq!(reopened.meta().parent.as_ref(), Some(&parent));
    assert_eq!(reopened.meta().drivers[key].value, new);
    let scad = export(&reopened, Target::Openscad, &dir.join("returned"))?;
    assert!(fs::read_to_string(scad)?.ends_with(&tail));
    Ok(reopened)
}

#[test]
#[ignore = "requires the collected projects"]
fn slotted_plate_replays_without_rewriting_other_equal_numbers() -> Result<()> {
    let work = tempfile::tempdir()?;
    let root = work.path();
    let file = path("corpus/reprap/src/Z-nut-4.FCStd")?;
    let published = volume(&path("corpus/reprap/step/Z-nut-4.step")?)?;
    let mut base = Design::import(&file, None, "reprap/z-nut", Options::default())?;
    let initial = program(&base, &root.join("before"))?;
    assert!((analytic_volume(&initial)? - published).abs() < 1e-6);
    check_noop(&base, &root.join("noop"))?;
    let mut height = 5.;
    // The 40 mm original width must survive even when temporary height equals it.
    for next in [40., 7., 5.] {
        let dir = root.join(format!("height-{next}"));
        base = edit(base, &dir, "pad_length", height, next)?;
        let native = export(&base, Target::Original, &dir.join("native"))?;
        assert!((volume(&native)? - published * next / 5.).abs() < 1e-6);
        let mut expected = initial.clone();
        expected.set("pad_length", next)?;
        assert_eq!(program(&base, &dir.join("program"))?, expected);
        height = next;
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn coincident_and_inverted_voids_fail_closed() -> Result<()> {
    let source = path("corpus/reprap/src/Z-nut-4.FCStd")?;
    let mut p = compiler::read_program(&source, "reprap/z-nut")?.program;
    let profile = p.solid.as_mut().unwrap().profile.as_mut().unwrap();
    assert_eq!(profile.holes.len(), 3);
    profile.holes.push(profile.holes[0].clone());
    assert!(profile.check().is_err());
    profile.holes.pop();
    std::mem::swap(&mut profile.outer, &mut profile.holes[0]);
    assert!(p.check().is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn sheet_driven_panels_retain_the_link_across_two_edits() -> Result<()> {
    let work = tempfile::tempdir()?;
    let root = work.path();
    let master = path("corpus/lmn-before/master.FCStd")?;
    let file = path("corpus/lmn-before/top_layer/top_layer.FCStd")?;
    let thin = path("corpus/lmn-before/top_layer/top_layer_thin.FCStd")?;
    let original = volume(&file)?;
    let mut base = Design::import(&file, Some(&master), "lmn/top", Options::default())?;
    let key = "top_layer_thickness";
    assert_eq!(base.meta().drivers[key].value, 3.);
    let unchanged = check_noop(&base, &root.join("noop"))?;
    let mut height = 3.;
    // Check the first edit against the separate published thin variant.
    for (next, expected) in [(1.5, volume(&thin)?), (3., original)] {
        let dir = root.join(format!("thickness-{next}"));
        base = edit(base, &dir, key, height, next)?;
        assert!((analytic_volume(&program(&base, &dir.join("program"))?)? - expected).abs() < 1e-6);
        let out = dir.join("native");
        let native = export(&base, Target::Original, &out)?;
        assert_eq!(native, out.join("layer/top_layer.FCStd"));
        assert!((volume(&native)? - expected).abs() < 1e-6);
        let doc = interpret(&native, &load(&native)?, false)?;
        assert!(doc.external_files.contains(&"../master.FCStd".into()));
        let sheet = compiler::read_program(&out.join("master.FCStd"), "lmn/master")?;
        assert_eq!(sheet.program.check()?.values[key].value(), next);
        if next == 1.5 {
            // The unchanged thin pad must not mask a swapped 3 mm companion.
            fs::copy(&master, out.join("master.FCStd"))?;
            let mismatched = Design::open(&dir.join("changed.mcad"))?;
            let err = mismatched
                .accept(&out)
                .err()
                .context("accepted stale master")?;
            assert!(
                format!("{err:#}").contains("changed linked master"),
                "{err:#}"
            );
        }
        height = next;
    }
    // Reverting thickness is insufficient to make a stale pre-tail copy valid.
    let rejected = root.join("stale.mcad");
    let err = base
        .accept(&unchanged)
        .and_then(|d| d.write(&rejected))
        .unwrap_err();
    assert!(format!("{err:#}").contains("stale"), "{err:#}");
    assert!(!rejected.exists());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn matching_thickness_cannot_hide_a_stale_sketch() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let root = tmp.path();
    let panel = path("corpus/lmn/top_layer/top_layer.FCStd")?;
    let master = path("corpus/lmn/master.FCStd")?;
    let base = Design::import(&master, None, "lmn/master", Options::default())?;
    let before = program(&base, &root.join("before"))?;
    let changed = edit(base, &root.join("edit"), "hyperpixel_width", 98., 100.)?;
    let after = program(&changed, &root.join("after"))?;
    assert_eq!(
        before.check()?.values["top_layer_thickness"],
        after.check()?.values["top_layer_thickness"]
    );
    let updated = export(&changed, Target::Original, &root.join("native"))?;
    let output = root.join("stale.mcad");
    let err = Design::import(&panel, Some(&updated), "lmn/top", Options::default())
        .and_then(|d| d.write(&output))
        .unwrap_err();
    assert!(
        format!("{err:#}").contains("stale sketch constraint"),
        "{err:#}"
    );
    assert!(!output.exists());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn attached_frame_must_move_with_the_pad() -> Result<()> {
    use std::fs::File;
    use zip::{ZipArchive, ZipWriter};
    let tmp = tempfile::tempdir()?;
    let panel = tmp.path().join("top_layer.FCStd");
    let output = tmp.path().join("stale.mcad");
    let source = path("corpus/lmn-before/top_layer")?;
    let mut thick = ZipArchive::new(File::open(source.join("top_layer.FCStd"))?)?;
    let mut thin = ZipArchive::new(File::open(source.join("top_layer_thin.FCStd"))?)?;
    let mut writer = ZipWriter::new(File::create(&panel)?);
    // Keep the full 3 mm panel, with only the 1.5 mm variant's frame plane.
    for i in 0..thick.len() {
        let member = thick.by_index(i)?;
        if member.name()? == "PartShape4.brp" {
            writer.raw_copy_file(thin.by_name("PartShape4.brp")?)?;
        } else {
            writer.raw_copy_file(member)?;
        }
    }
    writer.finish()?;
    let master = path("corpus/lmn-before/master.FCStd")?;
    let err = Design::import(&panel, Some(&master), "lmn/top", Options::default())
        .and_then(|d| d.write(&output))
        .unwrap_err();
    assert!(
        format!("{err:#}").contains("stale coordinate-system cache"),
        "{err:#}"
    );
    assert!(!output.exists());
    Ok(())
}

/// REDWOOD_FREECAD_RESAVES optionally points to six native FreeCAD 26.3
/// saves. Each <layer>[-edited] folder has master.FCStd and layer/native.FCStd.
/// The plain saves were recomputed at 4.25 mm, the edited ones reset to 3 mm.
#[test]
#[ignore = "requires REDWOOD_DATA, optionally REDWOOD_FREECAD_RESAVES"]
fn three_layer_profiles_and_optional_native_saves() -> Result<()> {
    let host = std::env::var_os("REDWOOD_FREECAD_RESAVES").map(PathBuf::from);
    let master = path("corpus/lmn/master.FCStd")?;
    for name in ["top", "lower", "bottom"] {
        let tmp = tempfile::tempdir()?;
        let work = tmp.path();
        let id = format!("lmn/{name}");
        let input = path(&format!("corpus/lmn/{name}_layer/{name}_layer.FCStd"))?;
        let base = Design::import(&input, Some(&master), &id, Options::default())?;
        let alias = format!("{name}_layer_thickness");
        let before = program(&base, &work.join("before"))?;
        let changed = edit(base, &work.join("edit"), &alias, 3., 4.25)?;
        let after = program(&changed, &work.join("after"))?;
        let reference = volume(&input)?;
        assert!((analytic_volume(&after)? - reference * 4.25 / 3.).abs() < 1e-6);
        let Some(host) = &host else { continue };
        for (suffix, expected, old, next) in
            [("", &after, 4.25, 3.), ("-edited", &before, 3., 4.25)]
        {
            let folder = host.join(format!("{name}{suffix}"));
            let native = folder.join("layer/native.FCStd");
            let sheet = folder.join("master.FCStd");
            let base = Design::import(&native, Some(&sheet), &id, Options::default())?;
            assert_eq!(
                &program(&base, &work.join(format!("program{suffix}")))?,
                expected
            );
            check_noop(&base, &work.join(format!("noop{suffix}")))?;
            let changed = edit(
                base,
                &work.join(format!("edit-native{suffix}")),
                &alias,
                old,
                next,
            )?;
            let out = work.join(format!("out{suffix}"));
            let updated = export(&changed, Target::Original, &out)?;
            assert_eq!(updated, out.join("layer/native.FCStd"));
            assert!((volume(&updated)? - reference * next / 3.).abs() < 1e-6);
            let sheet = compiler::read_program(&out.join("master.FCStd"), "lmn/master")?;
            assert_eq!(sheet.program.check()?.values[&alias].value(), next);
        }
    }
    Ok(())
}
