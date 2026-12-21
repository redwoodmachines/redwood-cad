//! Exchange checks use the original authoring files and exports from GitHub.
use anyhow::{Context, Result};
use redwood_cad::{
    design::{Design, Options, Target},
    digest, exchange, json, load,
};
use std::{
    fs,
    path::{Path, PathBuf},
};

fn fixture(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/reprap")
        .join(name)
}
fn project(name: &str) -> Result<PathBuf> {
    Ok(PathBuf::from(
        std::env::var_os("REDWOOD_DATA").context("provide the collected GitHub project root")?,
    )
    .join(name))
}

#[test]
fn one_visible_freecad_solid_survives_a_detached_step_export() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let package = dir.path().join("spacer.mcad");
    let original = fixture("spacer-7mm.FCStd");
    Design::import(&original, None, "reprap/spacer", Options::default())?.write(&package)?;
    let part = Design::open(&package)?;
    part.replay()?;
    assert!(part.write(&package).is_err());
    let tree = dir.path().join("unpacked");
    part.unpack(&tree)?;
    let source: exchange::Source =
        serde_json::from_slice(&load(&tree.join("geometry-report.json"))?)?;
    assert_eq!(
        (source.decoded.bodies, source.decoded.hidden_bodies),
        (2, 1)
    );
    assert_eq!(source.inventory.bodies, 1);
    assert_eq!(part.meta().source_sha256, source.sha256);
    let native = dir.path().join("native");
    let document = part.export(Target::Original, &native, false, false)?;
    assert_eq!(load(&original)?, load(&native.join(document.file))?);
    part.verify_export(&native)?;
    let out = dir.path().join("step");
    let issued = part.export(Target::Step, &out, false, false)?;
    assert!(part.export(Target::Step, &out, false, false).is_err());
    let verified = part.verify_export(&out)?;
    assert_eq!(json(&issued)?, json(&verified)?);
    let check: exchange::Check = serde_json::from_value(verified.validation)?;
    assert_eq!(check.payload_sha256, source.payload_sha256);
    assert_eq!(check.step_sha256, issued.sha256);
    assert_eq!(check.step_inventory.faces, 4);
    assert!(check.fully_measured);
    assert_eq!(check.bodies.len(), 1);
    let solid = &check.bodies[0];
    assert_eq!(solid.before_vertex_count, solid.after_vertex_count);
    assert!(solid.volume_delta_mm3.unwrap().abs() < 1e-7);
    assert!((solid.after.shape.volume_mm3.unwrap() - 438.4485247166255).abs() < 1e-6);
    let payload = load(&tree.join("solid.cadir.json"))?;
    let step = load(&out.join(issued.file))?;
    assert!(part.accept(&out).is_err(), "STEP has no edit contract");
    dir.close()?;
    let (regenerated, checked) = exchange::step(&payload, false)?;
    assert_eq!(step, regenerated);
    assert_eq!(checked.step_sha256, digest(&regenerated));
    assert_eq!(checked.payload_sha256, digest(&payload));
    Ok(())
}

#[test]
fn independent_step_is_synthesized_and_stale_outputs_are_refused() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("reference.mcad");
    let source = fixture("spacer-9mm4.step");
    Design::import(&source, None, "reprap/reference", Options::default())?.write(&path)?;
    let part = Design::open(&path)?;
    let tree = dir.path().join("unpacked");
    part.unpack(&tree)?;
    let out = dir.path().join("step");
    let issued = part.export(Target::Step, &out, false, false)?;
    assert_ne!(part.meta().source_sha256, issued.sha256);
    part.verify_export(&out)?;
    let neutral = tree.join("solid.cadir.json");
    let mut payload = load(&neutral)?;
    payload.push(b'\n');
    assert!(exchange::step(&payload, true).is_err());
    fs::write(neutral, &payload)?;
    assert!(Design::open(&tree).is_err());
    fs::copy(&source, out.join(issued.file))?;
    assert!(part.verify_export(&out).is_err());
    Ok(())
}

#[test]
fn export_verification_checks_managed_paths_without_following_replacements() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let root = tmp.path();
    let part = Design::import(
        &fixture("spacer-7mm.FCStd"),
        None,
        "reprap/spacer",
        Options::default(),
    )?;
    let native = root.join("native");
    let mut issued = part.export(Target::Original, &native, false, false)?;
    fs::write(native.join("application-backup"), b"unmanaged")?;
    part.verify_export(&native)?;
    let receipt = native.join("export.json");
    let original = load(&receipt)?;
    let duplicate = root.join("unchanged.FCStd");
    fs::copy(native.join(&issued.file), &duplicate)?;
    issued.file = "../unchanged.FCStd".into();
    fs::write(&receipt, json(&issued)?)?;
    assert!(part.verify_export(&native).is_err());
    fs::write(&receipt, original)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        let saved = root.join("saved");
        let source = native.join("source");
        fs::rename(&source, &saved)?;
        symlink(&saved, &source)?;
        assert!(part.verify_export(&native).is_err());
        assert!(part.accept(&native).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn linked_panel_verification_includes_its_master_sheet() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let layer = project("corpus/lmn-before/top_layer/top_layer.FCStd")?;
    let master = project("corpus/lmn-before/master.FCStd")?;
    let part = Design::import(&layer, Some(&master), "lmn/top", Options::default())?;
    let native = tmp.path().join("native");
    part.export(Target::Original, &native, false, false)?;
    part.verify_export(&native)?;
    fs::copy(
        project("corpus/lmn/master.FCStd")?,
        native.join("master.FCStd"),
    )?;
    assert!(part.verify_export(&native).is_err());
    assert!(part.accept(&native).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn assembly_occurrences_and_hidden_construction_states() -> Result<()> {
    for (name, instances, faces, vertices) in [
        ("corpus/reprap/src/Z-motor-mount.FCStd", 1, 19, 28),
        (
            "corpus/umbilical/V0-Umbilical/Kicad/Toolhead_PCB/Library/3D_Packages/SOT753.step",
            7,
            62,
            202,
        ),
        (
            "components/sparkfun/production_parts/semiconductors/IC_SMD/WSON/WSON-8/source_solidworks/UserLibrary_SDC08B_Fusion.sldprt",
            9,
            55,
            74,
        ),
        ("corpus/p4/p4_pico/back_shell.sc", 1, 121, 203),
    ] {
        let path = project(name)?;
        let (payload, _) = exchange::encode(&path, &load(&path)?)?;
        let (_, check) = exchange::step(&payload, false)?;
        assert!(check.fully_measured);
        assert_eq!(check.bodies.len(), instances, "{name}");
        assert_eq!(check.step_inventory.faces, faces, "{name}");
        assert_eq!(
            check
                .bodies
                .iter()
                .map(|b| b.before_vertex_count)
                .sum::<usize>(),
            vertices,
            "{name}"
        );
        assert!(check.bodies.iter().all(|b| b.equivalent_candidates == 1));
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn missing_fusion_measurements_require_explicit_review() -> Result<()> {
    let path = project("corpus/picotty/Enclosure Cad/PICOTTY-ENCLOSURE.f3d")?;
    let tmp = tempfile::tempdir()?;
    let out = tmp.path().join("review");
    let part = Design::import(&path, None, "picotty/enclosure", Options::default())?;
    assert!(part.export(Target::Step, &out, false, false).is_err());
    assert!(!out.exists());
    let mut issued = part.export(Target::Step, &out, true, false)?;
    assert_eq!(
        part.verify_export(&out)?.validation["fully_measured"],
        false
    );
    issued.validation["fully_measured"] = true.into();
    fs::write(out.join("export.json"), json(&issued)?)?;
    assert!(part.verify_export(&out).is_err());
    let (payload, source) = exchange::encode(&path, &load(&path)?)?;
    assert_eq!(source.inventory.faces, 339);
    assert!(exchange::step(&payload, false).is_err());
    let (_, review) = exchange::step(&payload, true)?;
    assert!(!review.fully_measured);
    assert_eq!(review.step_inventory.faces, 339);
    assert_eq!(review.bodies.len(), 3);
    assert_eq!(review.bodies.iter().filter(|b| b.fully_measured).count(), 2);
    assert!(
        review
            .bodies
            .iter()
            .any(|b| b.before.shape.volume_issue.is_some())
    );
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn forward_analytic_subsets_keep_the_final_freecad_fillet() -> Result<()> {
    let path = project("corpus/reprap-fixed/src/Z-motor-mount.FCStd")?;
    let (payload, source) = exchange::encode(&path, &load(&path)?)?;
    assert_eq!(
        source.losses["source.info.analytic-edge-interval"].count,
        12
    );
    let (step, check) = exchange::step(&payload, false)?;
    assert_eq!(check.step_inventory.faces, 32);
    assert_eq!(check.bodies.len(), 1);
    assert!(check.fully_measured);
    assert!(std::str::from_utf8(&step)?.contains("PCURVE("));
    let body = &check.bodies[0];
    assert!(body.after_volume_uncertainty_fraction.unwrap() < 0.00001);
    assert!((body.after.shape.volume_mm3.unwrap() - 38_366.284_391).abs() < 0.01);
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn volume_intervals_including_zero_require_review() -> Result<()> {
    let path = project("corpus/voron/CAD/Hotend Mounts/Standard/Hotend_Mount_Bambu_X1C.step")?;
    let (payload, _) = exchange::encode(&path, &load(&path)?)?;
    let (_, review) = exchange::step(&payload, true)?;
    assert_eq!(review.bodies.len(), 17);
    assert_eq!(review.bodies.iter().filter(|b| b.fully_measured).count(), 8);
    let broad = review
        .bodies
        .iter()
        .filter(|b| {
            b.before_volume_uncertainty_fraction
                .is_some_and(|ratio| ratio >= 1.)
        })
        .collect::<Vec<_>>();
    assert_eq!(broad.len(), 4);
    assert!(broad.iter().all(|b| !b.fully_measured));
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn impossible_centroids_fail_even_in_review_mode() -> Result<()> {
    let path = project(
        "components/sparkfun/production_parts/semiconductors/IC_SMD/LGA/LGA-16-3X3/source_solidworks/LGA-16_3x3x1mm.SLDPRT",
    )?;
    let (payload, _) = exchange::encode(&path, &load(&path)?)?;
    let err = exchange::step(&payload, true).unwrap_err();
    assert!(format!("{err:#}").contains("centroid outside"));
    Ok(())
}
