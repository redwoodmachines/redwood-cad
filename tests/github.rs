//! Integration tests against pinned, locally collected GitHub sources.
//! REDWOOD_DATA points to the folder containing the directories produced by
//! the redwood-github collector. These tests never contact GitHub themselves.
use anyhow::{Context, Result};
use redwood_cad::{
    compiler,
    design::{Design, Options, Target},
    digest, interpret, json, load,
    model::Document,
    pairs, review, snapshot,
};
use std::{env, fs, path::PathBuf};

fn path(name: &str) -> Result<PathBuf> {
    Ok(PathBuf::from(
        env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA to the collected dataset")?,
    )
    .join(name))
}
fn read(name: &str) -> Result<Document> {
    let source = path(name)?;
    interpret(&source, &load(&source)?, true)
}

#[test]
#[ignore = "requires the collected projects"]
fn same_face_count_different_design_information() -> Result<()> {
    let fusion = read("corpus/picotty/Enclosure Cad/PICOTTY-ENCLOSURE.f3d")?;
    let step = read("corpus/picotty/Enclosure Cad/PICOTTY-ENCLOSURE.step")?;
    for doc in [&fusion, &step] {
        assert_eq!(doc.bodies.len(), 3);
        assert_eq!(
            doc.bodies
                .iter()
                .filter_map(|b| b.shape.faces)
                .sum::<usize>(),
            339
        );
    }
    assert_eq!((fusion.features.len(), fusion.parameters.len()), (85, 248));
    assert!(step.features.is_empty() && step.parameters.is_empty());
    let asm = read("corpus/umbilical/V0-Umbilical/CAD/Toolhead_PCB/Toolhead_PCB.SLDASM")?;
    assert_eq!((asm.occurrences.len(), asm.external_files.len()), (13, 4));
    assert!(asm.bodies.is_empty());
    let scad = read("corpus/prusa/Printed-Parts/SCAD/Einsy-base.scad")?;
    assert_eq!(scad.features.len(), 11);
    assert!(scad.bodies.is_empty() && scad.diagnostics.contains_key("scad.static"));
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn package_and_individual_meshes() -> Result<()> {
    let base = "corpus/p4/crowpanel_7/exports/";
    let package = read(&format!("{base}crowpanel_7_case.3mf"))?;
    assert_eq!(package.bodies.len(), 2);
    for name in ["Case.stl", "Frame.stl"] {
        let path = path(&format!("{base}{name}"))?;
        let bytes = load(&path)?;
        assert!(interpret(&path, &bytes, false)?.bodies.is_empty());
        let stl = interpret(&path, &bytes, true)?;
        let mesh = &stl.single_part().unwrap().shape;
        let found = package
            .bodies
            .iter()
            .find(|b| b.shape.triangles == mesh.triangles)
            .unwrap();
        assert!((found.shape.volume_mm3.unwrap() - mesh.volume_mm3.unwrap()).abs() < 0.05);
    }
    let hierarchy = read("corpus/p4/FreeCAD_legacy/waveshare_4_3/KernWaveshare4.3.3mf")?;
    assert_eq!(
        (hierarchy.occurrences.len(), hierarchy.bodies.len()),
        (18, 9)
    );
    assert!(hierarchy.bodies.iter().all(|b| b.chain.len() == 2));
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn linked_sheet_refresh_and_rule_change() -> Result<()> {
    let before = read("corpus/lmn-before/hyperpixel/hyperpixel.FCStd")?;
    let after = read("corpus/lmn-linked/hyperpixel/hyperpixel.FCStd")?;
    let diff = review::diff(&before, &after);
    assert_eq!(diff.expressions.len(), 11);
    assert!(diff.changed_measurements.is_empty());
    assert_eq!(diff.external_references[0].key, "../master.FCStd");
    let tmp = tempfile::tempdir()?;
    let values = |version: &str| -> Result<_> {
        let file = path(&format!("corpus/{version}/master.FCStd"))?;
        let sheet = Design::import(&file, None, "lmn/master", Options::default())?;
        let dir = tmp.path().join(version);
        let program = sheet.export(Target::Program, &dir, false, false)?;
        let published: compiler::Revision =
            serde_json::from_slice(&load(&dir.join(program.file))?)?;
        assert_eq!(published.source_sha256, sheet.meta().source_sha256);
        Ok(published.program.check()?.values)
    };
    let old = values("lmn-before-touch")?;
    let new = values("lmn-touch")?;
    assert_eq!(old["hyperpixel_width"], new["hyperpixel_width"]);
    assert_eq!(old["hyperpixel_screen_width"], compiler::Quantity::Mm(92.));
    assert_eq!(new["hyperpixel_screen_width"], compiler::Quantity::Mm(98.));
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn repeated_components_keep_separate_paths() -> Result<()> {
    let root = tempfile::tempdir()?;
    let tree = root.path().join("bot");
    snapshot::capture(&path("confirmation/botbrain/hardware")?, &tree, true, &[])?;
    let check = pairs::compare(&tree, None, "step", "stl", true)?;
    assert_eq!(check.sources, 13);
    assert_eq!(check.destinations, 13);
    assert_eq!(
        check
            .identical_content
            .values()
            .filter(|v| v.len() == 3)
            .count(),
        2
    );
    for board in ["G1", "Go2", "Tita"] {
        let file = format!(
            "{board}/{}_interface_screw.step",
            board.to_ascii_lowercase()
        );
        assert!(check.decisions[&file].proposal.is_none());
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn curved_edge_samples_separate_two_homing_keycaps() -> Result<()> {
    let part = |profile: &str, ext: &str| {
        load(&path(&format!(
            "components/klp/{}/MX Stem + Choc Size/MX_Stem_Choc_Size_{profile}_Homing.{ext}",
            ext.to_ascii_uppercase()
        ))?)
    };
    let normal = part("Normal", "step")?;
    let saddle = part("Saddle", "step")?;
    let a = part("Normal", "stl")?;
    let b = part("Saddle", "stl")?;
    for (step, mesh, expected, misses) in [
        (&normal, &a, 462, 0),
        (&saddle, &b, 546, 0),
        (&normal, &b, 462, 12),
        (&saddle, &a, 546, 60),
    ] {
        let report = redwood_cad::witness::check(step, mesh)?;
        assert_eq!(report.total_edges, report.sampled_edges);
        assert_eq!(report.sampled_points, expected);
        assert_eq!(report.missed_points, misses);
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn upstream_sheet_refresh_preserves_aliases_and_invalidates_stale_review() -> Result<()> {
    let work = tempfile::tempdir()?;
    let archive = work.path().join("base.mcad");
    let output = work.path().join("refreshed.mcad");
    let original = path("corpus/lmn-before-touch/master.FCStd")?;
    let touch = path("corpus/lmn-touch/master.FCStd")?;
    let latest = path("corpus/lmn/master.FCStd")?;
    let base = Design::import(&original, None, "lmn/master", Options::default())?;
    base.write(&archive)?;
    // A receipt for the file does not authorize a change in the rules.
    let native = work.path().join("native");
    let issued = base.export(Target::Original, &native, false, false)?;
    fs::copy(&touch, native.join(issued.file))?;
    assert!(Design::open(&archive)?.accept(&native).is_err());
    assert!(base.preview_refresh(&original).is_err());
    let initial = base.preview_refresh(&touch)?;
    let delta = &initial.plan.changes["hyperpixel_screen_width"];
    assert_eq!(delta.before.as_ref().unwrap().field, "Spreadsheet.B21");
    assert_eq!(delta.after.field, "Spreadsheet.B22");
    assert_eq!(
        delta.before.as_ref().unwrap().value,
        compiler::Quantity::Mm(92.)
    );
    assert_eq!(delta.after.value, compiler::Quantity::Mm(98.));
    assert!(base.refresh(&latest, &initial.plan_sha256).is_err());
    let editor = work.path().join("openscad");
    let view = base.export(Target::Openscad, &editor, false, false)?;
    let scad = editor.join(view.file);
    let generated = fs::read_to_string(&scad)?;
    let edit = generated.replace("rw_hyperpixel_width = 98;", "rw_hyperpixel_width = 100;");
    assert_ne!(edit, generated);
    fs::write(&scad, edit)?;
    let locally_edited = Design::open(&archive)?.accept(&editor)?;
    assert!(
        locally_edited
            .refresh(&touch, &initial.plan_sha256)
            .is_err()
    );
    // A newly introduced alias must not capture a local, previously unbound reference.
    fs::write(&scad, format!("{generated}d = rw_hyperpixel_depth;\n"))?;
    let shadowed = Design::open(&archive)?.accept(&editor)?;
    assert!(shadowed.preview_refresh(&touch).is_err());
    // An alias mentioned only inside a comment must not block the update.
    let local =
        "// old clearance: rw_hyperpixel_depth\r\ncutout_width = rw_hyperpixel_screen_width;\n";
    fs::write(&scad, format!("{generated}{local}"))?;
    let returned = Design::open(&archive)?.accept(&editor)?;
    assert_eq!(returned.meta().source_sha256, base.meta().source_sha256);
    assert_ne!(returned.revision(), base.revision());
    assert!(returned.refresh(&touch, &initial.plan_sha256).is_err());
    let revised = returned.preview_refresh(&touch)?;
    let current = returned.interface(Target::Openscad)?;
    assert_eq!(revised.plan.local_references.len(), 1);
    assert_eq!(revised.plan.parent, returned.revision());
    assert_eq!(revised.plan.native_before, returned.meta().source_sha256);
    assert_eq!(revised.plan.scad_before, current.recipient_sha256);
    assert_eq!(revised.plan_sha256, digest(&json(&revised.plan)?));
    assert!(
        revised
            .plan
            .local_references
            .contains("hyperpixel_screen_width")
    );
    assert_ne!(revised.plan_sha256, initial.plan_sha256);
    returned
        .refresh(&touch, &revised.plan_sha256)?
        .write(&output)?;
    let result = Design::open(&output)?;
    result.replay()?;
    assert_eq!(result.meta().parent.as_deref(), Some(returned.revision()));
    assert_eq!(result.revision(), revised.plan.revision);
    assert_eq!(result.meta().source_sha256, revised.plan.native_after);
    let updated = work.path().join("updated");
    let refreshed = result.export(Target::Original, &updated, false, false)?;
    assert_eq!(load(&touch)?, load(&updated.join(refreshed.file))?);
    let projection = work.path().join("reissued");
    let new_view = result.export(Target::Openscad, &projection, false, false)?;
    assert_eq!(new_view.sha256, revised.plan.scad_after);
    assert!(fs::read_to_string(projection.join(new_view.file))?.ends_with(local));
    assert!(
        result.preview_refresh(&original).is_err(),
        "removed aliases"
    );
    let after = result.preview_refresh(&latest)?;
    let moved = &after.plan.changes["printer_tolerance"];
    assert_eq!(moved.before.as_ref().unwrap().field, "Spreadsheet.B53");
    assert_eq!(moved.after.field, "Spreadsheet.B55");
    assert_eq!(moved.before.as_ref().unwrap().rule, moved.after.rule);
    assert!(result.refresh(&latest, &revised.plan_sha256).is_err());
    let final_sheet = result.refresh(&latest, &after.plan_sha256)?;
    assert_eq!(
        final_sheet.meta().parent.as_deref(),
        Some(result.revision())
    );
    assert_eq!(final_sheet.meta().source_sha256, digest(&load(&latest)?));
    let final_dir = work.path().join("last-recipient");
    let final_view = final_sheet.export(Target::Openscad, &final_dir, false, false)?;
    assert_eq!(final_view.sha256, after.plan.scad_after);
    assert!(fs::read_to_string(final_dir.join(final_view.file))?.ends_with(local));
    Ok(())
}
