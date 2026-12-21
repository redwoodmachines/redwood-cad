//! The inputs are pinned public FreeCAD projects. No CAD host executes here.
use anyhow::{Context, Result};
use redwood_cad::{assembly, snapshot};
use std::{
    collections::BTreeMap,
    env, fs,
    path::{Path, PathBuf},
};

fn data(subdir: &str) -> Result<PathBuf> {
    Ok(PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?).join(subdir))
}

#[test]
fn a_native_part_alone_has_no_assembly_graph() -> Result<()> {
    let work = tempfile::tempdir()?;
    let base = work.path().join("base");
    let native = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/reprap");
    snapshot::capture(&native, &base, false, &[])?;
    assert!(assembly::inspect(&base, "spacer-7mm.FCStd").is_err());
    assert!(assembly::inspect(&base, "../spacer-7mm.FCStd").is_err());
    let record = base.join("redwood.json");
    let mut tree: serde_json::Value = serde_json::from_slice(&fs::read(&record)?)?;
    assert_eq!(tree["pending_owners"], serde_json::json!({}));
    for invalid in [
        serde_json::json!({"missing.FCStd": ["Screw"]}),
        serde_json::json!({"spacer-7mm.FCStd": []}),
        serde_json::json!({"spacer-7mm.FCStd": [""]}),
    ] {
        tree["pending_owners"] = invalid;
        fs::write(&record, serde_json::to_vec_pretty(&tree)?)?;
        assert!(snapshot::verify(&base, false).is_err());
    }
    tree.as_object_mut().unwrap().remove("pending_owners");
    fs::write(record, serde_json::to_vec_pretty(&tree)?)?;
    assert!(snapshot::verify(&base, false).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn thor_recomputes_rotated_descendants_and_refuses_stale_controls() -> Result<()> {
    let work = tempfile::tempdir()?;
    let root = work.path();
    let native = data("robotics/thor/freecad-src")?;
    let input = root.join("thor");
    fs::create_dir(&input)?;
    // Only the seven documents on this level. The inner parts are missing
    // intentionally, so the dependency report must disclose that limitation.
    let source = "Assembly.FCStd";
    for name in [
        source,
        "AssemblyBase.FCStd",
        "AssemblyArt1.FCStd",
        "AssemblyArt2.FCStd",
        "AssemblyArt3.FCStd",
        "AssemblyArt4.FCStd",
        "AssemblyArt56.FCStd",
    ] {
        fs::copy(native.join(name), input.join(name))?;
    }
    let base = root.join("base");
    snapshot::capture(&input, &base, false, &[])?;
    let original = assembly::inspect(&base, source)?;
    assert_eq!(original.occurrences.len(), 6);
    assert!(original.incomplete_dependencies.contains(source));
    assert_eq!(
        original.occurrences["AssemblyArt56"].parent.as_deref(),
        Some("AssemblyArt4")
    );
    assert!(assembly::panels(&base, source).is_err());
    let sheet = original.sheet()?;
    let unchanged = assembly::edit_sheet(&base, source, &sheet, &root.join("noop"))?;
    assert_eq!(unchanged.assembly.revision, original.revision);
    assert!(unchanged.changed_files.is_empty());

    let a = root.join("a");
    let b = root.join("b");
    let delta = BTreeMap::from([
        ("AssemblyArt1.angle".into(), 300.),
        ("AssemblyArt3.angle".into(), 60.),
    ]);
    let first = assembly::edit(&base, source, &delta, &a)?;
    assert_eq!(first.changed_files.len(), 1);
    assert_eq!(first.moved.len(), 5);
    assert_eq!(
        first.assembly.revision,
        assembly::inspect(&a, source)?.revision
    );
    assert!(assembly::edit_sheet(&a, source, &sheet, &b).is_err());
    assert!(!b.exists());
    let second = assembly::edit(
        &a,
        source,
        &BTreeMap::from([("AssemblyArt3.angle".into(), 75.)]),
        &b,
    )?;
    assert_eq!(second.moved.len(), 3);
    for (state, angle) in [(first, 60_f64), (second, 75_f64)] {
        // Independent pivot construction from the source dimensions.
        let [x, y, z] = state.assembly.occurrences["AssemblyArt56"].saved.mm;
        let radial = 194. * angle.to_radians().cos();
        assert!((x - radial * 0.5).abs() < 1e-9);
        assert!((y + radial * 30_f64.to_radians().cos()).abs() < 1e-9);
        assert!((z - (362. + 194. * angle.to_radians().sin())).abs() < 1e-9);
        for (key, node) in state.assembly.occurrences {
            let old = &original.occurrences[&key];
            assert_eq!(node.expression, old.expression);
            assert_eq!(node.parent, old.parent);
            assert_eq!(node.to.support, old.to.support);
            assert!(node.residual_mm < 1e-9 && node.residual_rad < 1e-9);
        }
    }
    // Exact dependencies stay mandatory even on case-insensitive volumes.
    fs::rename(
        input.join("AssemblyArt1.FCStd"),
        input.join("AssemblyArt1.fcstd"),
    )?;
    let mismatch = root.join("mismatch");
    snapshot::capture(&input, &mismatch, false, &[])?;
    assert!(assembly::inspect(&mismatch, source).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn lmn_two_shared_thicknesses_then_another_master_edit() -> Result<()> {
    let work = tempfile::tempdir()?;
    let root = work.path();
    let base = root.join("base");
    snapshot::capture(&data("corpus/lmn-before")?, &base, false, &[])?;
    let source = "assemblies/assembly.FCStd";
    let original = assembly::inspect(&base, source)?;
    assert_eq!(original.occurrences.len(), 13);
    assert_eq!(
        original
            .occurrences
            .values()
            .filter(|o| o.driven_z.is_some())
            .count(),
        9
    );
    assert_eq!(original.linked_pads.len(), 3);
    assert_eq!(original.opaque_references.len(), 24);
    assert!(
        !original
            .drivers
            .contains_key("master.switch_layer_thickness")
    );
    assert!(!original.drivers.contains_key("lower_layer_part_1.z"));
    let scad = assembly::panels(&base, source)?;
    assert_eq!(scad.matches("multmatrix(").count(), 8);
    let edited = scad
        .replace(
            "rw_lower_layer_thickness = 3;",
            "rw_lower_layer_thickness = 4;",
        )
        .replace(
            "rw_top_layer_thickness = 3;",
            "rw_top_layer_thickness = 4.25;",
        );
    let a = root.join("a");
    for bad in [
        edited.replace("4.25;", "3 + 1.25;"),
        edited.replace("4.25;", "-1;"),
        edited.replacen(
            "mcad_pose_lower_layer_part_1",
            "mcad_pose_lower_layer_part_2",
            1,
        ),
    ] {
        assert!(assembly::edit_panels(&base, source, &bad, &a).is_err());
        assert!(!a.exists());
    }
    for key in [
        "Screw.z",
        "lower_layer_part_1.z",
        "master.switch_layer_thickness",
    ] {
        assert!(assembly::edit(&base, source, &BTreeMap::from([(key.into(), 4.)]), &a).is_err());
        assert!(!a.exists());
    }
    let first = assembly::edit_panels(&base, source, &edited, &a)?;
    assert_eq!(first.moved.len(), 9);
    assert_eq!(first.changed_files.len(), 4);
    assert_eq!(first.unresolved_followers.len(), 8);
    let owners = first.unresolved_followers.clone();
    assert_eq!(snapshot::verify(&a, false)?.pending_owners[source], owners);
    assert_eq!(assembly::inspect(&a, source)?.unresolved_followers, owners);
    // A new edit can move a different part. Previously stale screws must
    // remain explicit, even though no additional screws moved on this edit.
    let detached = root.join("pi-offset");
    let shifted = assembly::edit(
        &a,
        source,
        &BTreeMap::from([("raspberry_pi_4_part.z".into(), 2.8)]),
        &detached,
    )?;
    assert_eq!(shifted.moved.len(), 2);
    assert!(shifted.unresolved_followers.is_superset(&owners));
    assert_eq!(
        assembly::inspect(&detached, source)?.unresolved_followers,
        shifted.unresolved_followers
    );
    // Exact copies retain the same risk in an incremental capture and
    // cannot serve as fresh evidence for a declared export.
    let copied = root.join("copied");
    fs::create_dir(&copied)?;
    fs::copy(a.join("sources").join(source), copied.join("renamed.FCStd"))?;
    fs::copy(a.join("sources/master.FCStd"), copied.join("other.FCStd"))?;
    let pending = first
        .pending_rebuild
        .first()
        .context("missing stale part")?;
    fs::copy(
        a.join("sources").join(pending),
        copied.join("old-part.FCStd"),
    )?;
    let reusable = root.join("retained");
    let retained = snapshot::capture_incremental(&copied, &reusable, false, &[], Some(&a))?;
    assert_eq!(retained.pending_owners["renamed.FCStd"], owners);
    assert!(retained.pending_rebuild.contains("old-part.FCStd"));
    let blocked = root.join("false-certificate");
    for edge in ["renamed.FCStd=other.FCStd", "other.FCStd=old-part.FCStd"] {
        assert!(
            snapshot::capture_incremental(&copied, &blocked, false, &[edge.to_owned()], Some(&a))
                .is_err()
        );
        assert!(!blocked.exists());
    }
    assert_eq!(first.unaffected_consumers.len(), 3);
    assert_eq!(
        first.assembly.linked_pads["lower_layer_thickness"]
            .occurrences
            .len(),
        5
    );
    assert!(
        (first.assembly.linked_pads["top_layer_thickness"].volume_mm3 - 20403.02053942484).abs()
            < 1e-6
    );
    assert_eq!(
        first.assembly.occurrences["lower_layer_part_1"].saved.mm[2],
        0.
    );
    assert_eq!(
        first.assembly.occurrences["switch_layer_part"].saved.mm[2],
        30.
    );
    let b = root.join("b");
    assert!(assembly::edit_panels(&a, source, &edited, &b).is_err());
    let second = assembly::edit(
        &a,
        source,
        &BTreeMap::from([("master.lower_layer_thickness".into(), 3.5)]),
        &b,
    )?;
    assert_eq!(second.moved.len(), 9);
    assert_eq!(
        second.assembly.occurrences["switch_layer_part"].saved.mm[2],
        27.5
    );
    assert!((second.assembly.occurrences["pcb_part"].saved.mm[2] - 23.9).abs() < 1e-10);
    let returned = fs::read(b.join("sources/master.FCStd"))?;
    let c = root.join("native-input");
    assert!(assembly::edit_master(&a, source, &original.revision, &returned, &c).is_err());
    assert!(!c.exists());
    let native = assembly::edit_master(&a, source, &first.assembly.revision, &returned, &c)?;
    assert_eq!(native.changed_files, second.changed_files);
    assert_eq!(native.assembly.revision, second.assembly.revision);
    assert_eq!(
        assembly::inspect(&base, source)?.revision,
        original.revision
    );
    Ok(())
}

const ROOT: &str = "assemblies/assembly.FCStd";
fn lmn_files(older: bool) -> Result<assembly::Files> {
    let dir = data(if older {
        "corpus/lmn-before"
    } else {
        "corpus/lmn"
    })?;
    let mut names = vec![
        ROOT,
        "master.FCStd",
        "bottom_layer/bottom_layer.FCStd",
        "hyperpixel/hyperpixel.FCStd",
        "lower_layer/lower_layer.FCStd",
        "pcb/pcb.FCStd",
        "raspberry_pi/raspberry_pi_4.FCStd",
        "switch_layer/switch_layer.FCStd",
        "top_layer/top_layer.FCStd",
    ];
    if older {
        names.push("top_layer/top_layer_thin.FCStd");
    } else {
        names.extend(["encoder_knob/encoder_knob.FCStd", "keycaps/keycaps.FCStd"]);
    }
    names
        .into_iter()
        .map(|n| Ok((n.into(), fs::read(dir.join(n))?)))
        .collect()
}

#[test]
#[ignore = "requires the collected projects"]
fn matched_native_paths_and_attachment_set_are_mandatory() -> Result<()> {
    let mut original = lmn_files(true)?;
    assert!(assembly::candidate(&original[ROOT]));
    assert!(!assembly::candidate(&original["master.FCStd"]));
    let master = original.remove("master.FCStd").unwrap();
    assert!(assembly::inspect_files(ROOT, &original).is_err());
    original.insert("master.fcstd".into(), master.clone());
    assert!(assembly::inspect_files(ROOT, &original).is_err());
    original.insert("master.FCStd".into(), master.clone());
    assert!(assembly::inspect_files(ROOT, &original).is_err());
    original.remove("master.fcstd");
    original.insert("extra.FCStd".into(), master);
    assert!(assembly::inspect_files(ROOT, &original).is_err());
    original.remove("extra.FCStd");

    let base = assembly::inspect_files(ROOT, &original)?;
    let edited = base
        .panels()?
        .replace(
            "rw_lower_layer_thickness = 3;",
            "rw_lower_layer_thickness = 4;",
        )
        .replace(
            "rw_top_layer_thickness = 3;",
            "rw_top_layer_thickness = 4.25;",
        );
    let deltas = base.read_panels(&edited)?;
    assert_eq!(deltas.len(), 2);
    let mut files = original.clone();
    let mut bad = deltas.clone();
    bad.insert("master.top_layer_thickness".into(), -1.);
    assert!(assembly::edit_files(ROOT, &mut files, &bad).is_err());
    assert_eq!(files, original);
    let a = assembly::edit_files(ROOT, &mut files, &deltas)?;
    assert!(a.pending_rebuild.contains(ROOT));
    assert_eq!(a.unresolved_followers.len(), 8);
    assert_eq!(a.changed_files.len(), 4);
    assert_eq!(
        a.assembly.revision,
        assembly::inspect_files(ROOT, &files)?.revision
    );
    assert!(a.assembly.read_panels(&edited).is_err());
    assert!(a.assembly.read_sheet(&base.sheet()?).is_err());
    for (name, bytes) in &original {
        if !a.changed_files.contains_key(name) {
            assert_eq!(&files[name], bytes);
        }
    }
    // Same document, but a native master return must only touch a single
    // independent input of the nominated companion. The two-edit view above
    // is not valid as an original-master return.
    let master = "master.FCStd";
    let read = |path: &str, edited: &[u8]| assembly::read_master_files(ROOT, &files, path, edited);
    assert!(read(master, &original[master]).is_err());
    assert!(read(master, &files[master]).is_err());
    let mut returned = files.clone();
    let lower = BTreeMap::from([("master.lower_layer_thickness".to_owned(), 3.5)]);
    assembly::edit_files(ROOT, &mut returned, &lower)?;
    assert!(read("master.fcstd", &returned[master]).is_err());
    assert_eq!(read(master, &returned[master])?, lower);
    files.insert("master.FCStd".into(), original["master.FCStd"].clone());
    assert!(assembly::inspect_files(ROOT, &files).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn pi_offset_predicts_a_published_dependent_placement() -> Result<()> {
    let mut old = lmn_files(true)?;
    let published = assembly::inspect_files(ROOT, &lmn_files(false)?)?;
    assert_eq!(published.occurrences.len(), 17);
    let input = "raspberry_pi_4_part.z";
    let delta = BTreeMap::from([(input.into(), published.drivers[input].0)]);
    let result = assembly::edit_files(ROOT, &mut old, &delta)?;
    assert_eq!(result.moved.len(), 2);
    for name in ["raspberry_pi_4_part", "hyperpixel_part"] {
        assert!(result.moved.contains(name));
        assert_eq!(
            result.assembly.occurrences[name].saved,
            published.occurrences[name].saved
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn later_lmn_encoder_instances_follow_the_pcb_without_editing_the_knob() -> Result<()> {
    let mut files = lmn_files(false)?;
    let before = assembly::inspect_files(ROOT, &files)?;
    let edits = BTreeMap::from([
        ("master.lower_layer_thickness".into(), 4.),
        ("master.top_layer_thickness".into(), 4.25),
    ]);
    let result = assembly::edit_files(ROOT, &mut files, &edits)?;
    assert_eq!(result.unaffected_consumers.len(), 4);
    assert_eq!(result.changed_files.len(), 4);
    assert_eq!(result.moved.len(), 13);
    assert!(
        result
            .unaffected_consumers
            .contains("encoder_knob/encoder_knob.FCStd")
    );
    let mut knobs = 0;
    for (key, node) in &result.assembly.occurrences {
        let old = &before.occurrences[key];
        let rise = if key.starts_with("lower_layer_part_") {
            key.rsplit_once('_').unwrap().1.parse::<f64>()? - 1.
        } else if key.starts_with("encoder_knob_part") {
            knobs += 1;
            assert_eq!(node.parent.as_deref(), Some("pcb_part"));
            assert_eq!(node.to.support, old.to.support);
            assert_eq!(node.to.support, [("Pocket".into(), "Edge2".into())]);
            7.5
        } else {
            match key.as_str() {
                "top_layer_part_1" => 5.,
                "top_layer_part_2" => 6.25,
                "switch_layer_part" | "pcb_part" | "keycaps_part" => 7.5,
                _ => 0.,
            }
        };
        assert!(
            (node.saved.mm[2] - old.saved.mm[2] - rise).abs() < 1e-9,
            "{key}"
        );
    }
    assert_eq!(knobs, 4);
    Ok(())
}
