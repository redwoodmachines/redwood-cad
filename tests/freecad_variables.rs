//! Read-only observations on the GitHub projects in REDWOOD_DATA/holdout/sources.
use anyhow::{Context, Result};
use redwood_cad::{
    compiler::variables::{Kind, Report, Variable, inspect},
    digest, load,
};
use std::{
    io::{Cursor, Read, Write},
    path::{Path, PathBuf},
};

fn file(name: &str) -> Result<Vec<u8>> {
    let root = PathBuf::from(std::env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?);
    load(&root.join("holdout/sources").join(name))
}

fn find<'a>(report: &'a Report, name: &str) -> &'a Variable {
    report.variables.iter().find(|v| v.name == name).unwrap()
}

#[test]
fn a_constrained_spacer_has_no_variable_report() -> Result<()> {
    let bytes = load(Path::new("tests/fixtures/reprap/spacer-7mm.FCStd"))?;
    assert!(inspect(&bytes).is_err());
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA/holdout/sources"]
fn camera_variants_keep_distinct_targets_and_native_angle_units() -> Result<()> {
    for (suffix, target) in [("", "Pad003.Length"), ("_copy", "Pocket.Length")] {
        let bytes = file(&format!(
            "muscle_camera_mount_plate/freecad/mount_plate{suffix}.FCStd"
        ))?;
        let report = inspect(&bytes)?;
        assert!(report.read_only);
        assert_eq!(report.source_sha256, digest(&bytes));
        assert_eq!(report.variables.len(), 33);
        assert_eq!(
            report
                .variables
                .iter()
                .filter(|v| v.kind == Kind::Formula)
                .count(),
            6
        );
        assert_eq!(report.expressions.len(), 39);
        assert!(report.expressions.iter().all(|e| e.unresolved.is_empty()));
        let step = find(&report, "base_height_step");
        assert!(step.direct_targets.contains(target));
        assert_eq!(step.saved.as_ref().unwrap().value, 4.63);
        let angle = find(&report, "tube_clamp_setscrew_angle");
        let degrees = angle.saved.as_ref().unwrap();
        assert_eq!((degrees.value, degrees.unit), (30., "deg"));
        let rad = report
            .expressions
            .iter()
            .find(|e| e.target == "Sketch011.Constraints[1]")
            .unwrap()
            .saved
            .as_ref()
            .unwrap();
        assert_eq!(rad.unit, "rad");
        assert!((rad.value - degrees.value.to_radians()).abs() < 1e-12);
        let flat = find(&report, "tube_clamp_setscrew_flat_width");
        assert!(flat.direct_targets.contains("Sketch012.Constraints[5]"));
        for obj in [
            "Sketch012",
            "Pocket008",
            "Mirrored002",
            "Chamfer001",
            "Body001",
        ] {
            assert!(flat.downstream_objects.contains(obj), "{obj}");
        }
        // Propagation through two derived VarSet fields reaches the profile.
        let length = find(&report, "base_length_tube_gap");
        assert!(
            length
                .direct_targets
                .contains("VarSet.base_length_minus_step")
        );
        assert!(length.downstream_objects.contains("Sketch"));
        assert_eq!(
            serde_json::to_vec(&report)?,
            serde_json::to_vec(&inspect(&bytes)?)?
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA/holdout/sources"]
fn rail_sheet_keeps_aliases_and_does_not_run_the_array() -> Result<()> {
    let bytes = file("din-rail-case/din-case.FCStd")?;
    let report = inspect(&bytes)?;
    assert!(report.read_only);
    assert_eq!(report.variables.len(), 8);
    assert_eq!(report.expressions.len(), 27);
    assert!(report.expressions.iter().all(|e| e.unresolved.is_empty()));
    assert!(
        report
            .limitations
            .iter()
            .any(|s| s.contains("FeaturePython"))
    );
    let input = find(&report, "connector_width");
    assert_eq!(input.id, "Spreadsheet.B4");
    assert_eq!(input.source, "=10 mm");
    assert!(input.direct_targets.contains("Sketch012.Constraints[10]"));
    assert!(input.downstream_objects.contains("Body002"));
    let expr = report
        .expressions
        .iter()
        .find(|e| e.target == "Sketch012.Constraints[10]")
        .unwrap();
    assert_eq!(expr.expression, "<<Values>>.connector_width - 0.2 mm");
    assert_eq!(expr.saved.as_ref().unwrap().value, 9.8);
    assert!(expr.references.contains(&input.id));
    assert!(report.objects["Pad009"].caches.contains("Pad009.Shape.brp"));
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA/holdout/sources"]
fn missing_label_is_disclosed_without_guessing_a_target() -> Result<()> {
    let bytes = file("din-rail-case/din-case.FCStd")?;
    let mut archive = zip::ZipArchive::new(Cursor::new(bytes))?;
    let mut xml = String::new();
    archive.by_name("Document.xml")?.read_to_string(&mut xml)?;
    let changed = xml.replacen(
        "<String value=\"Values\"/>",
        "<String value=\"OldValues\"/>",
        1,
    );
    assert_ne!(changed, xml);
    let mut copy = zip::ZipWriter::new(Cursor::new(Vec::new()));
    copy.start_file("Document.xml", zip::write::SimpleFileOptions::default())?;
    copy.write_all(changed.as_bytes())?;
    let report = inspect(&copy.finish()?.into_inner())?;
    assert!(report.expressions.iter().all(|e| !e.unresolved.is_empty()));
    assert!(report.variables.iter().all(|v| v.direct_targets.is_empty()));
    assert!(report.limitations.iter().any(|s| s.contains("unresolved")));
    Ok(())
}
