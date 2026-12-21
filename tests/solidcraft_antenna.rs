//! Four pinned native revisions, including two adjacent literal-only changes.
//! These files belong to one family in the released development cohort.
use anyhow::{Context, Result};
use redwood_cad::{
    design::{Design, Options, Target},
    digest, load,
    solidcraft::{
        check_rebuild, edits, lift, native_edits, openscad, patch, prepare_rebuild, reconcile,
    },
};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    env, fs,
    io::{Cursor, Read},
    path::PathBuf,
};

const REVISIONS: [&str; 4] = ["6c8ab41", "ad77845", "3400393", "3f4dae4"];

fn source(pin: &str) -> Result<PathBuf> {
    let root = env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA to the study root")?;
    Ok(PathBuf::from(root).join(format!(
        "blind/sources/antenna-{pin}/vtx-antenna-mount/crux35_vtx_antenna_mount.sc"
    )))
}

fn document(input: &[u8]) -> Result<Vec<u8>> {
    let mut archive = zip::ZipArchive::new(Cursor::new(input))?;
    let mut out = Vec::new();
    archive.by_name("document.json")?.read_to_end(&mut out)?;
    Ok(out)
}

#[test]
#[ignore = "requires the four released Crux35 revisions under REDWOOD_DATA/blind"]
fn ordered_body_edits_derive_every_input_and_keep_both_edge_producers() -> Result<()> {
    // Independent signed SolidCraft rebuilds of the published states, in mm³.
    for (pin, volume) in REVISIONS.into_iter().zip([
        3608.4168086145755,
        3819.7194726746666,
        3348.875284249702,
        3322.093206877849,
    ]) {
        let bytes = load(&source(pin)?)?;
        assert_eq!(patch(&bytes, &BTreeMap::new())?, bytes);
        let model = lift(&bytes)?;
        let channel = pin == "6c8ab41";
        let n = if channel { 14 } else { 12 };
        assert_eq!(model.features.len(), n);
        assert_eq!(model.projected_features, n);
        assert!(model.omitted_features.is_empty());
        assert_eq!(model.projected_bodies.len(), 1);
        let body = &model.projected_bodies[0];
        assert!(body.volume_estimate.is_some());
        assert!((body.volume_mm3 - volume).abs() < 0.01);
        assert_eq!(model.drivers().len(), n + 3);
        assert_eq!(model.drivers()["ant_ang"], (-45., "deg".into()));
        assert_eq!(model.features[3].depends_on, [1, 3]);
        assert_eq!(model.features[4].depends_on, [11]);
        assert_eq!(model.features[11].depends_on, [3, 4, 10]);
        let mut affected = vec![4, 5, 6, 7, 8, 9, 10, 12];
        if channel {
            affected.extend([13, 14]);
        }
        assert_eq!(model.affected("ant_ang")?, affected);
        let scad = openscad(&model)?;
        let shape = scad
            .split_once("module rw_body_0")
            .context("projected body")?
            .1;
        for key in model.drivers().keys() {
            assert!(!model.affected(key)?.is_empty(), "unused driver {key}");
            assert!(
                shape
                    .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
                    .any(|s| s == format!("rw_{key}"))
            );
        }
        let angle = scad.replacen("rw_ant_ang = -45;", "rw_ant_ang = -42;", 1);
        let patched = reconcile(&bytes, &angle)?;
        let changed = lift(&patched)?;
        assert_eq!(changed.parameters["ant_ang"].value, -42.);
        assert_eq!(changed.features, model.features);
        assert!(changed.cache_members.is_empty());
        assert_ne!(changed.projected_bodies, model.projected_bodies);
        assert_eq!(
            openscad(&changed)?
                .split_once("module rw_body_0")
                .unwrap()
                .1,
            shape
        );
        assert!(edits(&changed, &angle).is_err(), "stale projection");
        assert!(
            edits(
                &model,
                &angle.replacen("sin(rw_ant_ang)", "cos(rw_ant_ang)", 1)
            )
            .is_err()
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires the four released Crux35 revisions under REDWOOD_DATA/blind"]
fn published_adjacent_changes_are_exact_at_the_authored_document_boundary() -> Result<()> {
    for (before, after, edits) in [
        ("ad77845", "3400393", [("clip_h", 14.), ("z0", 6.)]),
        (
            "3400393",
            "3f4dae4",
            [("coax_free", 22.), ("stem_grip", 28.)],
        ),
    ] {
        let a = load(&source(before)?)?;
        let b = load(&source(after)?)?;
        let map = BTreeMap::from(edits.map(|(k, v)| (k.to_owned(), v)));
        assert_eq!(native_edits(&a, &b)?, map);
        let result = patch(&a, &map)?;
        assert_eq!(document(&result)?, document(&b)?);
        assert!(lift(&result)?.cache_members.is_empty());
        assert_eq!(lift(&result)?.projected_bodies, lift(&b)?.projected_bodies);
    }
    let a = load(&source("6c8ab41")?)?;
    let b = load(&source("ad77845")?)?;
    assert!(
        native_edits(&a, &b).is_err(),
        "deleted feature pair is not a literal edit"
    );
    Ok(())
}

#[test]
#[ignore = "requires the four released Crux35 revisions under REDWOOD_DATA/blind"]
fn reject_wrong_units_unsafe_functions_ambiguous_edges_and_edited_formulas() -> Result<()> {
    let bytes = load(&source("6c8ab41")?)?;
    let doc = document(&bytes)?;
    for (path, change) in [
        ("/features/4/axis/1", json!("sin(clip_h)")),
        ("/features/4/axis/1", json!("cos(45)")),
        (
            "/features/4/axis/1",
            json!("cos(ant_ang); import(\"foreign.stl\")"),
        ),
        ("/features/4/axis/2", json!("ant_ang")),
        ("/features/4/axis/2", json!(0)),
        ("/features/11/edge_names/0", json!("F3:-y|F4:side~1")),
        ("/features/11/edge_names/0", json!("F3:-y|F13:side~2")),
        ("/features/11/edge_names/0", json!("F3:-y|F4:+z")),
        ("/features/0/suppressed", json!(true)),
        ("/features/2/param_names/0", json!("d1")),
    ] {
        let mut value: Value = serde_json::from_slice(&doc)?;
        *value.pointer_mut(path).context("test mutation")? = change;
        assert!(
            lift(&serde_json::to_vec(&value)?).is_err(),
            "accepted {path}"
        );
    }
    let mut changed: Value = serde_json::from_slice(&doc)?;
    changed["features"][3]["radius"] = json!("1.45");
    let changed = serde_json::to_vec(&changed)?;
    assert!(lift(&changed).is_ok());
    assert!(native_edits(&doc, &changed).is_err());
    assert!(patch(&bytes, &BTreeMap::from([("tube_od".into(), -1.)])).is_err());
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA/blind plus native saves in ANTENNA_NATIVE"]
fn native_resave_and_later_openscad_edit_replay_as_distinct_revisions() -> Result<()> {
    let root = PathBuf::from(
        env::var_os("ANTENNA_NATIVE").context("set ANTENNA_NATIVE to native save directory")?,
    );
    for pin in REVISIONS {
        let path = source(pin)?;
        let mut model = Design::import(&path, None, &format!("mount-{pin}"), Options::default())?;
        let temp = tempfile::tempdir()?;
        let native = root.join(format!("{pin}/vendor/crux35_vtx_antenna_mount.sc"));
        let saved = load(&native)?;
        let incoming = temp.path().join("incoming");
        let receipt = model.export(Target::Original, &incoming, false, false)?;
        fs::write(incoming.join(receipt.file), &saved)?;
        let prior = model.revision().to_owned();
        model = model.accept(&incoming)?;
        assert_eq!(model.meta().parent.as_ref(), Some(&prior));
        assert_eq!(model.meta().drivers["ant_ang"].value, -42.);
        let view = temp.path().join("view");
        let file = view.join(model.export(Target::Openscad, &view, false, false)?.file);
        let script = fs::read_to_string(&file)?;
        fs::write(
            file,
            script.replacen("rw_coax_bore = 3.6;", "rw_coax_bore = 3.5;", 1),
        )?;
        let final_state = model.accept(&view)?;
        let package = temp.path().join("continued.mcad");
        final_state.write(&package)?;
        let reopened = Design::open(&package)?;
        reopened.replay()?;
        let destination = temp.path().join("return");
        let bytes = load(
            &destination.join(
                reopened
                    .export(Target::Original, &destination, false, false)?
                    .file,
            ),
        )?;
        assert_eq!(
            bytes,
            patch(&saved, &BTreeMap::from([("coax_bore".into(), 3.5)]))?
        );
        assert!(
            reopened
                .export(Target::Step, &temp.path().join("stale-step"), true, false)
                .is_err()
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires ANTENNA_NATIVE pointing to examples/antenna"]
fn cache_free_native_rebuilds_bind_the_input_and_reject_stale_reports() -> Result<()> {
    let root = PathBuf::from(env::var_os("ANTENNA_NATIVE").context("set ANTENNA_NATIVE")?);
    for pin in REVISIONS {
        let mut prior: Option<Vec<u8>> = None;
        for stage in ["published", "span", "pair", "vendor", "continued"] {
            let state = format!("{pin}/{stage}");
            let source = load(&root.join(&state).join("crux35_vtx_antenna_mount.sc"))?;
            let files = root.join("instrumentation").join(&state);
            let prepared = prepare_rebuild(&source)?;
            assert_eq!(prepared, load(&files.join("input.sc"))?);
            let mut unmarked: Value = serde_json::from_slice(&document(&prepared)?)?;
            let raw: Value = serde_json::from_slice(&document(&source)?)?;
            assert_eq!(
                unmarked["params"][0]
                    .as_object_mut()
                    .unwrap()
                    .remove("comment"),
                Some(json!(format!("MCAD.rebuild sha256 {}", digest(&source))))
            );
            assert_eq!(raw, unmarked);
            assert_eq!(zip::ZipArchive::new(Cursor::new(&prepared))?.len(), 2);
            let witness = load(&files.join("instrumented.json"))?;
            let hash = digest(&prepared);
            let report = check_rebuild(&source, &hash, &witness)?;
            assert_eq!(report.source_sha256, digest(&source));
            assert_eq!(report.report_sha256, digest(&witness));
            assert_eq!(report.bodies.len(), 1);
            assert_eq!(
                report
                    .warnings
                    .iter()
                    .map(|w| w.feature)
                    .collect::<Vec<_>>(),
                [2, 12]
            );
            assert!(check_rebuild(&source, &digest(&source), &witness).is_err());
            // The real unmarked evaluation gives the same geometry. It must
            // still be rejected because it lacks the current source marker.
            let unmarked = load(&root.join(&state).join("reopened.json"))?;
            assert!(check_rebuild(&source, &hash, &unmarked).is_err());
            if let Some(stale) = prior.take() {
                assert!(check_rebuild(&source, &hash, &stale).is_err());
            }
            prior = Some(witness);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires ANTENNA_NATIVE pointing to examples/antenna"]
fn native_rebuild_rejects_incomplete_timelines_unit_confusion_and_wrong_geometry() -> Result<()> {
    let root = PathBuf::from(env::var_os("ANTENNA_NATIVE").context("set ANTENNA_NATIVE")?);
    let src = load(&root.join("6c8ab41/published/crux35_vtx_antenna_mount.sc"))?;
    let hash = digest(&prepare_rebuild(&src)?);
    let witness = load(&root.join("instrumentation/6c8ab41/published/instrumented.json"))?;
    for (key, bad) in [
        ("/timeline/11/rolled_back", json!(true)),
        ("/timeline/11/error", json!("blend failed")),
        ("/timeline/0/type", json!("BoxFeature")),
        ("/timeline/1/id", json!(1)),
        ("/params/8/value", json!(-45.)),
        ("/params/8/expression", json!("-0.7853981633974483")),
        ("/bodies/0/closed", json!(false)),
        ("/bodies/0/bbox/max/1", json!(31.)),
        ("/bodies/0/volume_mm3", json!(4500.)),
        ("/total/open_bodies_skipped", json!(1)),
    ] {
        let mut actual: Value = serde_json::from_slice(&witness)?;
        *actual.pointer_mut(key).context("witness field")? = bad;
        assert!(
            check_rebuild(&src, &hash, &serde_json::to_vec(&actual)?).is_err(),
            "accepted {key}"
        );
    }
    let mut partial: Value = serde_json::from_slice(&document(&src)?)?;
    partial["features"][11]["edge_names"][1] = json!("F3:-y|F4:side~3");
    let partial = serde_json::to_vec(&partial)?;
    assert_eq!(lift(&partial)?.projected_features, 11);
    assert!(prepare_rebuild(&partial).is_err());
    Ok(())
}
