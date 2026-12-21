//! Re-run inspections on the unmodified public projects. No host is invoked
//! until an operator explicitly chooses the second test with a trusted runner.
use anyhow::{Context, Result, ensure};
use redwood_cad::{
    compiler::prismatic::{self, Binding, Program},
    digest, json, load,
};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

type Part = (&'static str, &'static str);
const BEARING: Part = (
    "robotics/thor/freecad-src/CommonBearingFix.fcstd",
    "cf0d6322f0c0a947079c2a3782dcf878feb71a0e34b0de220c3722a24ec8e72b",
);
const MOTOR: Part = (
    "corpus/reprap-before/src/motor-block.FCStd",
    "ec42bf5113c0cc6b5dfae0e56fb795dd504b1d5cad82b975fae4fbc89279a654",
);
const RAMPS: Part = (
    "corpus/reprap-before/src/RAMPS-mount-1.FCStd",
    "ab39ec5d5a08a3fc64f9558ddf8f035db419d5ba895c63af34451ecf6dbf537f",
);
const UNSOLVED: Part = (
    "corpus/reprap-before/src/Z-nut-1.FCStd",
    "0023b96c31dfec486a305c965fbcc813071eb0c1d0d4c404bb7fbc4b7998bbef",
);
const BORE: &str = "Spreadsheet_M3BoltBodyRadius";
const HEAD: &str = "Spreadsheet_M3BoltHeadRadius";
const COVER: Part = (
    "robotics/thor/freecad-src/Art2BodyACover1.fcstd",
    "2ed0c298cbd55af72065d8a850f20b23f2dcd72de8c79ee9d6384bc4c537d514",
);
const OPTIC: Part = (
    "robotics/thor/freecad-src/Art23Optodisk.fcstd",
    "c81e788792edea63c7e73a12b06dc8073668a6b899f8d46ea5c3d9d399de431c",
);
const THROUGH: Part = (
    "robotics/thor/freecad-src/CommonBearingFixThrough.fcstd",
    "ea66043a24b3b93c3722ad48ce4a0830f1561a6a925818b5d1dcf7d411a25517",
);
const OPPOSITE: Part = (
    "robotics/thor/freecad-src/Art2BodyACover2.fcstd",
    "83dae954cbbab7b380094033d0c689d774862878f809f5f9e2e31c9bbb9bbde3",
);
const FAN: Part = (
    "robotics/thor/freecad-src/Art1FanHolder.FCStd",
    "df43383d3d3a81f95af8ed3c9c589ac679e3f1eda0c60e642f292480c834e985",
);

fn source((name, hash): Part) -> Result<Vec<u8>> {
    let data = PathBuf::from(std::env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?);
    let bytes = load(&data.join(name))?;
    ensure!(
        digest(&bytes) == hash,
        "expected the reviewed upstream revision of {name}"
    );
    Ok(bytes)
}

fn change_xml(bytes: &[u8], from: &str, to: &str) -> Result<Vec<u8>> {
    use std::io::{Cursor, Read, Write};
    use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    for i in 0..zip.len() {
        let mut member = zip.by_index(i)?;
        if member.name()? == "Document.xml" {
            let mut before = String::new();
            member.read_to_string(&mut before)?;
            let after = before.replacen(from, to, 1);
            assert_ne!(before, after);
            out.start_file("Document.xml", SimpleFileOptions::default())?;
            out.write_all(after.as_bytes())?;
        } else {
            out.raw_copy_file(member)?;
        }
    }
    Ok(out.finish()?.into_inner())
}

#[test]
#[ignore = "requires REDWOOD_DATA with THOR sources"]
fn stale_or_unbound_sources_are_rejected_offline() -> Result<()> {
    let bytes = source(BEARING)?;
    for (old, new) in [
        ("PartDesign::Pad", "PartDesign::FeaturePython"),
        ("PartShape1.brp", "PartShape2.brp"),
        (r#"obj="Pad" sub="Face10""#, r#"obj="Pad" sub="Face1000""#),
        (r#"obj="Pad" sub="Face10""#, r#"obj="Missing" sub="Face10""#),
        (
            r#"obj="Pad" sub="Face10""#,
            r#"obj="Pad" sub="Face10" shadow=";#7:1,F.Face9""#,
        ),
        (
            r#"<Constrain Name="#,
            r#"<Constrain ElementIds="999 999 999" ElementPositions="0 0 0" Name="#,
        ),
        (
            r#"<Float value="4.0000000000000000"/>"#,
            r#"<Float value="4.5"/>"#,
        ),
        (r#"content="1.7""#, r#"content="1.8""#),
        (
            "Spreadsheet.M3BoltBodyRadius",
            "Spreadsheet.M3BoltBodyRadius + 1",
        ),
        ("Spreadsheet.M3BoltBodyRadius", "Other.M3BoltBodyRadius"),
    ] {
        let damaged = change_xml(&bytes, old, new)?;
        assert!(
            prismatic::lift("bearing", &damaged).is_err(),
            "accepted {new}"
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA with RepRap and THOR sources"]
fn local_sheet_and_depth_bindings_are_unambiguous() -> Result<()> {
    let bytes = source(BEARING)?;
    let (p, metrics) = prismatic::inspect("bearing", &bytes)?;
    assert_eq!(p.terminal, "Pocket001");
    assert!((metrics[&p.terminal].volume_mm3 - 983.171647519).abs() < 1e-6);
    assert!(p.features["Pocket"].depth_mm.is_none());
    let through = &p.features["Pocket"].profile;
    assert_eq!(through.placement.translation_mm, [0., 0., 4.]);
    assert_eq!(through.geometry.len(), 2);
    assert_eq!(
        through.geometry[0].curve,
        redwood_cad::compiler::profile::Curve::Circle {
            center: [11., 0.],
            radius: 1.7
        }
    );
    assert!(!through.geometry[0].construction);
    assert!(through.geometry[0].native_id.is_none());
    assert_eq!(p.features["Pocket001"].base.as_deref(), Some("Pocket"));
    assert_eq!(
        p.bindings[BORE],
        Binding::Cell {
            owner: "Spreadsheet".into(),
            address: "B2".into(),
            explicit_mm: false,
            targets: vec!["Sketch001.Constraints[4]".into()]
        }
    );
    assert_eq!(p.drivers_mm.len(), 4);
    let view = p.openscad()?;
    for (key, value) in &p.drivers_mm {
        assert_eq!(view.matches(&format!("rw_{key} = {value};")).count(), 1);
        assert!(view.matches(&format!("rw_{key}")).count() >= 2);
    }
    for op in ["difference()", "linear_extrude", "rw_part();"] {
        assert!(view.contains(op));
    }
    let wire = String::from_utf8(json(&p)?)?;
    assert!(!wire.contains("volume_mm3"));
    assert_eq!(serde_json::from_str::<Program>(&wire)?, p);
    let mut invalid = serde_json::to_value(&p)?;
    invalid["features"]["Pocket"]["alternate_depth"] = 1.into();
    assert!(serde_json::from_value::<Program>(invalid).is_err());
    let missing = Path::new("absent");
    let (same, receipt) = prismatic::update("bearing", &bytes, &p.drivers_mm, missing)?;
    assert_eq!(same, bytes);
    assert!(receipt.steps.is_empty());
    for (key, value) in [("Pocket_length", 1.), (BORE, f64::NAN), (HEAD, -1.)] {
        let edits = BTreeMap::from([(key.to_string(), value)]);
        assert!(
            prismatic::update("bearing", &bytes, &edits, missing)
                .unwrap_err()
                .to_string()
                .contains("invalid prismatic dimension")
        );
    }
    let motor = prismatic::lift("motor", &source(MOTOR)?)?;
    assert_eq!(motor.terminal, "Pocket002");
    assert_eq!(motor.drivers_mm["Pocket_length"], 19.);
    assert_eq!(motor.drivers_mm.len(), 3);
    let cover = prismatic::lift("cover", &source(COVER)?)?;
    let Binding::Cell { targets, .. } = &cover.bindings[BORE] else {
        panic!("expected a sheet cell")
    };
    assert_eq!(
        targets,
        &["Sketch001.Constraints[17]", "Sketch001.Constraints[25]"]
    );
    assert_eq!(cover.openscad()?.matches("hull() {").count(), 8);
    let members = &cover.features["Pocket"].profile.geometry;
    assert_eq!(members.iter().filter(|g| g.construction).count(), 4);
    assert_eq!(members.len(), 24);
    let ramps = prismatic::lift("ramps", &source(RAMPS)?)?;
    assert_ne!(
        ramps.bindings["Pad_length"],
        ramps.bindings["Pad001_length"]
    );
    assert_eq!(
        ramps.drivers_mm["Pad_length"],
        ramps.drivers_mm["Pad001_length"]
    );
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA and an explicit trusted MCAD_FREECAD_RUNNER"]
fn historical_topology_changes_are_measured_before_the_edit() -> Result<()> {
    let runner =
        PathBuf::from(std::env::var_os("MCAD_FREECAD_RUNNER").context("set MCAD_FREECAD_RUNNER")?);
    for (part, key, value) in [(MOTOR, "Pocket_length", 18.5), (RAMPS, "Pad_length", 5.5)] {
        let changes = BTreeMap::from([(key.to_owned(), value)]);
        let (_, receipt) = prismatic::update("migration", &source(part)?, &changes, &runner)?;
        let migration = receipt.steps[0]
            .migration
            .as_ref()
            .context("missing pre-edit migration")?;
        if part == MOTOR {
            assert_eq!(migration.topology_changes["Pocket"].edges, [129, 125]);
            assert_eq!(migration.topology_changes["Pocket002"].edges, [132, 128]);
            let side = &migration.planar_supports["Sketch003.AttachmentSupport[0]"];
            assert_eq!(side.boundary_edges, 12);
            assert_eq!(side.moved_vertices, 4);
        } else {
            let pad = &migration.topology_changes["Pad001"];
            assert_eq!(pad.faces, [19, 15]);
            assert_eq!(pad.edges, [45, 39]);
            assert!(migration.planar_supports.is_empty());
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA and an explicit trusted MCAD_FREECAD_RUNNER"]
fn migrated_references_follow_the_same_holes_after_a_pocket_edit() -> Result<()> {
    let runner =
        PathBuf::from(std::env::var_os("MCAD_FREECAD_RUNNER").context("set MCAD_FREECAD_RUNNER")?);
    let changes = BTreeMap::from([("Pocket_length".into(), 3.1)]);
    let (saved, report) = prismatic::update("optic", &source(OPTIC)?, &changes, &runner)?;
    let p = prismatic::lift("optic", &saved)?;
    assert_eq!(p.drivers_mm["Pocket_length"], 3.1);
    assert_eq!(report.steps.len(), 1);
    let step = &report.steps[0];
    assert!((step.new_volume_mm3 - 1739.844204459).abs() < 1e-6);
    assert_eq!(step.support_remaps.len(), 6);
    for (reference, owner, from, to) in [
        (
            "Sketch002.ExternalGeometry[0]",
            "Pad001",
            "Edge30",
            "Edge32",
        ),
        (
            "Sketch002.ExternalGeometry[1]",
            "Pad001",
            "Edge32",
            "Edge30",
        ),
        (
            "LCS_Art23Optodisk.AttachmentSupport[0]",
            "Pocket",
            "Edge14",
            "Edge13",
        ),
        (
            "LCS_Art23Optodisk.AttachmentSupport[1]",
            "Pocket",
            "Edge13",
            "Edge14",
        ),
        (
            "HoleAxis_1.AttachmentSupport[0]",
            "Pocket",
            "Edge50",
            "Edge48",
        ),
        (
            "HoleAxis_2.AttachmentSupport[0]",
            "Pocket",
            "Edge48",
            "Edge50",
        ),
    ] {
        let [old, new] = &step.support_remaps[reference];
        assert_eq!(old.object, owner);
        assert_eq!(new.object, owner);
        assert_eq!(old.subelement, from);
        assert_eq!(new.subelement, to);
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA and an explicit trusted MCAD_FREECAD_RUNNER"]
fn signed_axis_placements_preserve_the_ordered_datum_references() -> Result<()> {
    let runner =
        PathBuf::from(std::env::var_os("MCAD_FREECAD_RUNNER").context("set MCAD_FREECAD_RUNNER")?);
    for (part, driver, value, volume, count) in [
        (THROUGH, BORE, 1.8, 666.813267302, 0),
        (OPPOSITE, "Pocket001_length", 3.1, 43588.816542640, 4),
    ] {
        let changes = BTreeMap::from([(driver.to_string(), value)]);
        let (_, report) = prismatic::update("placed", &source(part)?, &changes, &runner)?;
        assert_eq!(report.steps.len(), 1);
        let step = &report.steps[0];
        assert!(step.solver_dof.values().all(|&n| n == 0));
        assert!((step.new_volume_mm3 - volume).abs() < 1e-6);
        assert_eq!(step.support_remaps.len(), count);
        if part == OPPOSITE {
            for (i, (from, to)) in [(14, 12), (15, 13), (13, 15), (12, 14)]
                .into_iter()
                .enumerate()
            {
                let [old, new] = &step.support_remaps[&format!("LCS_Union.AttachmentSupport[{i}]")];
                assert_eq!(old.subelement, format!("Edge{from}"));
                assert_eq!(new.subelement, format!("Edge{to}"));
            }
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA and an explicit trusted MCAD_FREECAD_RUNNER"]
fn a_shared_hole_axis_and_sketch_link_migrate_once_across_two_edits() -> Result<()> {
    let runner =
        PathBuf::from(std::env::var_os("MCAD_FREECAD_RUNNER").context("set MCAD_FREECAD_RUNNER")?);
    let mut bytes = source(FAN)?;
    for (key, value, volume, count) in [
        ("Pocket002_length", 2.6, 1291.091004413, 19),
        ("Spreadsheet_M3NutCircumradius", 3.45, 1273.452275799, 0),
    ] {
        let changes = BTreeMap::from([(key.to_owned(), value)]);
        let (saved, report) = prismatic::update("fan", &bytes, &changes, &runner)?;
        let model = prismatic::lift("fan", &saved)?;
        assert_eq!(model.drivers_mm[key], value);
        assert_eq!(model.drivers_mm["Pocket002_length"], 2.6);
        assert_eq!(report.steps.len(), 1);
        let step = &report.steps[0];
        assert_eq!(step.support_remaps.len(), count);
        assert!(step.solver_dof.values().all(|&n| n == 0));
        assert!((step.new_volume_mm3 - volume).abs() < 1e-6);
        if count > 0 {
            let shared = &step.support_remaps["HoleAxis_3.AttachmentSupport[0]"];
            assert_eq!(
                shared,
                &step.support_remaps["Sketch002.ExternalGeometry[3]"]
            );
            assert_eq!(shared[0].subelement, "Edge27");
            assert_eq!(shared[1].subelement, "Edge26");
        }
        bytes = saved;
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA and an explicit trusted MCAD_FREECAD_RUNNER"]
fn four_independent_drivers_rebuild_and_an_invalid_sketch_is_rejected() -> Result<()> {
    let runner =
        PathBuf::from(std::env::var_os("MCAD_FREECAD_RUNNER").context("set MCAD_FREECAD_RUNNER")?);
    let mut bytes = source(BEARING)?;
    let mut last = prismatic::lift("bearing", &bytes)?;
    for (key, value, volume) in [
        (BORE, 1.8, 980.972532661),
        (HEAD, 3.1, 963.866560663),
        ("Pad_length", 4.5, 1099.358839648),
        ("Pocket001_length", 2.75, 1109.364812250),
    ] {
        let changes = BTreeMap::from([(key.to_string(), value)]);
        let (saved, report) = prismatic::update("bearing", &bytes, &changes, &runner)?;
        let p = prismatic::lift("bearing", &saved)?;
        assert!(last.verify_native_edit(&p).is_err());
        assert_eq!(report.steps.len(), 1);
        if key == "Pad_length" {
            let (received, proof) = prismatic::accept("bearing", &bytes, &saved, &runner)?;
            assert_eq!(received, changes);
            assert_eq!(proof.edited_sha256, digest(&saved));
            assert!(proof.matched_breps > 0 && proof.matched_maps > 0);
            assert_eq!(proof.cache_boolean_delta_mm3, 0.);
            assert!(proof.drift.max_absolute_mm <= 1e-12 && proof.drift.max_ulps <= 16);
            assert_eq!(proof.replay.steps.len(), 1);
            assert_eq!(proof.replay.steps[0].source_sha256, digest(&bytes));
        }
        let step = &report.steps[0];
        assert_eq!(step.source_sha256, digest(&bytes));
        assert_eq!(step.saved_sha256, digest(&saved));
        assert_eq!(step.solver_dof.len(), 3);
        assert!((step.new_volume_mm3 - volume).abs() < 1e-6);
        assert_eq!(last.bindings, p.bindings);
        assert_eq!(last.projection, p.projection);
        let through = &p.features["Pocket"].profile;
        assert_eq!(
            through.placement.translation_mm[2],
            p.drivers_mm["Pad_length"]
        );
        for (name, f) in &p.features {
            for (old, new) in last.features[name]
                .profile
                .geometry
                .iter()
                .zip(&f.profile.geometry)
            {
                assert!(new.native_id.is_some());
                assert!(old.native_id.is_none() || old.native_id == new.native_id);
                assert_eq!(old.construction, new.construction);
            }
        }
        last.drivers_mm.insert(key.to_string(), value);
        assert_eq!(last.drivers_mm, p.drivers_mm);
        last = p;
        bytes = saved;
    }
    let changes = BTreeMap::from([("Pad_length".into(), 21.)]);
    let err = prismatic::update("unsolved", &source(UNSOLVED)?, &changes, &runner).unwrap_err();
    assert!(err.to_string().contains("invalid solver state"));
    Ok(())
}
