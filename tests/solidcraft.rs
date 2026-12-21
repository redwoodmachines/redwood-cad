//! Regression checks on the pinned SolidCraft sources and their actual exports.
use anyhow::{Context, Result};
use redwood_cad::{
    design::{Design as Project, Options, Target},
    freecad_target, interpret, load,
    solidcraft::{self, Design, lift, openscad, patch},
};
use std::{
    collections::BTreeMap,
    env, fs,
    io::{Cursor, Read},
    path::{Path, PathBuf},
};

fn source(file: &str) -> Result<PathBuf> {
    Ok(PathBuf::from(
        env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA to the GitHub dataset")?,
    )
    .join("corpus")
    .join(file))
}
fn edit(key: &str, value: f64) -> BTreeMap<String, f64> {
    BTreeMap::from([(key.to_owned(), value)])
}

fn compare_step(design: &Design, step: &Path) -> Result<()> {
    let uploaded = interpret(step, &load(step)?, false)?;
    let mut bodies = uploaded.bodies;
    for body in &design.projected_bodies {
        let matches: Vec<_> = bodies
            .iter()
            .enumerate()
            .filter(|(_, candidate)| {
                let s = &candidate.shape;
                s.volume_mm3
                    .is_some_and(|v| (v - body.volume_mm3).abs() < 1e-6)
                    && s.bounds_mm.is_some_and(|b| {
                        b.iter()
                            .flatten()
                            .zip(body.bounds_mm.iter().flatten())
                            .all(|(a, b)| (a - b).abs() < 1e-7)
                    })
            })
            .map(|(i, _)| i)
            .collect();
        assert_eq!(
            matches.len(),
            1,
            "no unique STEP counterpart for {}",
            body.name
        );
        bodies.remove(matches[0]);
    }
    assert!(bodies.is_empty());
    Ok(())
}

#[test]
#[ignore = "requires the collected P4Enclosures projects"]
fn real_display_analytic_bodies_match_independent_step() -> Result<()> {
    let bytes = load(&source("p4/p4_pico/display_5in_dsi.sc")?)?;
    let design = lift(&bytes)?;
    assert_eq!(design.projected_features, 10);
    assert!(design.omitted_features.is_empty());
    assert_eq!(design.projected_bodies.len(), 11);
    assert_eq!(design.drivers().len(), 3);
    assert!(solidcraft::enclosure_prefix(&design)?.is_none());
    let step = source("p4/p4_pico/exports/display_5in_dsi.step")?;
    compare_step(&design, &step)?;
    for index in 0..design.projected_bodies.len() {
        let scad = solidcraft::body_openscad(&design, index)?;
        assert!(scad.contains(&format!("module rw_body_{index}()")));
    }
    assert!(solidcraft::body_openscad(&design, 11).is_err());
    let original = openscad(&design)?;
    let restored: Design = serde_json::from_slice(&serde_json::to_vec(&design)?)?;
    assert_eq!(openscad(&restored)?, original);
    let mut linked = design.clone();
    linked.features[0].source["sketch"]["points"][1]["exprs"] = serde_json::json!({"x": "panel_t"});
    assert!(
        openscad(&linked).is_err(),
        "cannot freeze a driven sketch point"
    );
    let mut unsupported = design.clone();
    unsupported.features[0].suppressed = true;
    assert!(
        openscad(&unsupported).is_err(),
        "cannot export an empty view"
    );
    for (key, value, changed) in [
        ("panel_t", 5., 2),
        ("plate_t", 3., 1),
        ("standoff_h", 6., 8),
    ] {
        let edited = patch(&bytes, &edit(key, value))?;
        let new = lift(&edited)?;
        assert!(new.cache_members.is_empty());
        assert_eq!(new.parameters[key].value, value);
        assert_eq!(
            new.projected_bodies
                .iter()
                .zip(&design.projected_bodies)
                .filter(|(a, b)| a != b)
                .count(),
            changed
        );
        let text = openscad(&new)?;
        assert!(text.contains(&format!("rw_{key} = {value};")));
        assert_eq!(
            text.split_once("module ").unwrap().1,
            original.split_once("module ").unwrap().1
        );
        assert_eq!(patch(&edited, &edit(key, value))?, edited);
    }
    assert!(patch(&bytes, &edit("panel_t", 0.05)).is_err());
    assert!(patch(&bytes, &edit("d1", 3.)).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected P4Enclosures projects"]
fn native_revision_changes_a_driver_to_a_protected_relationship() -> Result<()> {
    let rel = "crowpanel_7/crowpanel_7_case.sc";
    let before = load(&source(&format!("p4-before/{rel}"))?)?;
    let current = load(&source(&format!("p4/{rel}"))?)?;
    let old = lift(&before)?;
    let new = lift(&current)?;
    assert_eq!(new.projected_features, 4);
    assert_eq!(new.omitted_features.first(), Some(&5));
    assert!(openscad(&new)?.contains("PARTIAL GEOMETRY"));
    assert_eq!(old.drivers()["plate_gap"].0, 0.35);
    assert_eq!(new.parameters["plate_gap"].depends_on, ["rim_lift"]);
    assert!(!new.drivers().contains_key("plate_gap"));
    assert!(patch(&current, &edit("plate_gap", 0.35)).is_err());
    assert_eq!(patch(&current, &BTreeMap::new())?, current);
    let new_round = new.parameters["rim_round"].value;
    let revised = patch(&before, &edit("rim_round", new_round))?;
    let model = lift(&revised)?;
    assert_eq!(model.parameters["rim_round"].value, new_round);
    assert_eq!(model.parameters["plate_gap"], old.parameters["plate_gap"]);
    assert_ne!(model.source_sha256, old.source_sha256);
    assert_eq!(model.features, old.features);
    assert!(!old.cache_members.is_empty() && model.cache_members.is_empty());
    let lifted = lift(&patch(&current, &edit("rim_lift", 0.5))?)?;
    assert_eq!(lifted.parameters["plate_gap"].value, 0.5);
    assert_eq!(lifted.parameters["plate_gap"].expr, "rim_lift");
    let pattern = new.features.iter().find(|op| op.id == 25).unwrap();
    assert_eq!(pattern.depends_on, [24]);
    assert_eq!(pattern.parameters, ["grille_n", "grille_pitch", "grille_x"]);
    assert!(new.affected("grille_x")?.contains(&25));
    assert!(patch(&current, &edit("grille_n", 1.5)).is_err());
    assert!(patch(&current, &edit("wall", f64::NAN)).is_err());
    assert!(patch(&current, &edit("wall", 0.)).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected P4Enclosures projects"]
fn parametric_pockets_recheck_derived_geometry() -> Result<()> {
    let f = source("p4/wave_5/wave5_case.sc")?;
    let bytes = load(&f)?;
    let design = lift(&bytes)?;
    assert_eq!(design.projected_features, 8);
    assert!((design.projected_bodies[0].volume_mm3 - 40522.4653804489).abs() < 1e-6);
    let wall = lift(&load(&source("p4/p4_pico/back_shell.sc")?)?)?.parameters["wall"].value;
    let revised = patch(&bytes, &edit("wall", wall))?;
    let changed = lift(&revised)?;
    assert!((changed.parameters["d3"].value - design.parameters["d3"].value - 0.8).abs() < 1e-8);
    assert!((changed.projected_bodies[0].bounds_mm[1][0] - 65.7).abs() < 1e-8);
    let check = interpret(&f, &revised, false)?;
    assert!(
        check
            .parameters
            .iter()
            .any(|v| v.name.as_deref() == Some("wall") && v.scalar == Some(wall))
    );
    let smaller = lift(&load(&source("p4/wave_43/wave43_case.sc")?)?)?.parameters["glass_w"].value;
    assert!(
        patch(&bytes, &edit("glass_w", smaller)).is_err(),
        "pocket crosses stock"
    );
    let mut invalid = design.clone();
    invalid.parameters.get_mut("wall").unwrap().expr = "d3".to_string();
    assert!(openscad(&invalid).is_err(), "cyclic binding");
    invalid = design;
    invalid.parameters.get_mut("wall").unwrap().expr = "25 deg".to_string();
    assert!(openscad(&invalid).is_err(), "incompatible units");
    Ok(())
}

#[test]
#[ignore = "requires the collected P4Enclosures projects"]
fn enclosure_prefix_keeps_native_expressions_and_reports_its_limits() -> Result<()> {
    let bytes = load(&source("p4/wave_5/wave5_case.sc")?)?;
    let design = lift(&bytes)?;
    let prefix = solidcraft::enclosure_prefix(&design)?.context("expected Wave5 prefix")?;
    assert_eq!(design.projected_features, 8);
    assert_eq!(design.omitted_features.len(), 46);
    assert_eq!(prefix.inputs.len(), 13);
    assert_eq!(prefix.inputs["wall"], 1.6);
    for (key, value) in &prefix.inputs {
        assert_eq!(design.drivers()[key], (*value, "mm".into()));
    }
    let (native, report) = freecad_target::emit_bound(&prefix)?;
    assert!(freecad_target::edits_bound(&prefix, &native)?.is_empty());
    assert_eq!(report.feature_counts["Part::Cylinder"], 8);
    assert_eq!(report.feature_counts["Part::Cut"], 2);
    assert_eq!(report.drivers["wall"].consumers.len(), 8);
    let shell = lift(&load(&source("p4/p4_pico/back_shell.sc")?)?)?;
    let proposal = edit("wall", shell.parameters["wall"].value);
    let updated = lift(&patch(&bytes, &proposal)?)?;
    let next = solidcraft::enclosure_prefix(&updated)?.context("missing edited prefix")?;
    freecad_target::check_bound_projection(&prefix, &proposal, &next)?;
    assert!(freecad_target::check_bound_projection(&prefix, &proposal, &prefix).is_err());
    assert!(freecad_target::edits_bound(&next, &native).is_err());
    let mut stale = design;
    stale.omitted_features.clear();
    assert!(solidcraft::enclosure_prefix(&stale).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected P4Enclosures projects"]
fn open_scad_edit_returns_to_native_and_invalidates_stale_caches() -> Result<()> {
    let source = source("p4/p4_pico/display_5in_dsi.sc")?;
    let bytes = load(&source)?;
    let published = openscad(&lift(&bytes)?)?;
    assert_eq!(solidcraft::reconcile(&bytes, &published)?, bytes);
    let edit = published.replace("rw_panel_t = 5.6;", "rw_panel_t = 5;");
    let changed = solidcraft::reconcile(&bytes, &edit)?;
    let revised = lift(&changed)?;
    assert_eq!(revised.parameters["panel_t"].value, 5.);
    assert_eq!(revised.projected_bodies[0].bounds_mm[1][2], 5.);
    assert!(revised.cache_members.is_empty());
    assert!(
        solidcraft::reconcile(&changed, &edit).is_err(),
        "stale source"
    );
    for bad in [
        published.replace("rw_panel_t = 5.6;", "rw_panel_t = 6/2;"),
        published.replace("rw_d1 = 4;", "rw_d1 = 5;"),
        published.replace("module rw_body_0()", "module rw_body_13()"),
        format!("{published}rw_panel_t = 4;\n"),
    ] {
        assert!(solidcraft::reconcile(&bytes, &bad).is_err());
    }
    Ok(())
}

// These files were a first-pass failure and are now regression data.
fn kitchen() -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("holdout/sources/kitchen-shelf-boxes/outputs"),
    )
}
fn member(bytes: &[u8], name: &str) -> Result<String> {
    let mut archive = zip::ZipArchive::new(Cursor::new(bytes))?;
    let mut text = String::new();
    archive.by_name(name)?.read_to_string(&mut text)?;
    Ok(text)
}

#[test]
#[ignore = "requires the kitchen-shelf-boxes sources and published STEP exports"]
fn kitchen_63_driver_edit_replays_through_project_and_matches_published_variants() -> Result<()> {
    let root = kitchen()?;
    for (stem, operations, visible) in [
        ("Kuechenregal-Kisten", 12, 3),
        ("V2_Kisten_verbunden", 25, 6),
        ("V3_Kisten_Steckverbindung", 85, 6),
    ] {
        let file = root.join(format!("{stem}.sc"));
        let bytes = load(&file)?;
        let design = lift(&bytes)?;
        assert_eq!(design.format, "solidcraft/63");
        assert_eq!(design.drivers().len(), 7);
        assert_eq!(design.projected_features, operations);
        assert!(design.omitted_features.is_empty());
        assert_eq!(design.projected_bodies.len(), visible);
        compare_step(&design, &file.with_extension("step"))?;

        let given = Project::import(&file, None, stem, Options::default())?;
        let tmp = tempfile::tempdir()?;
        let package = tmp.path().join("original.mcad");
        given.write(&package)?;
        let original = Project::open(&package)?;
        original.replay()?;
        let folder = tmp.path().join("view");
        let view = original.export(Target::Openscad, &folder, false, false)?;
        let script = folder.join(view.file);
        let scad = fs::read_to_string(&script)?;
        let same = original.accept(&folder)?;
        assert_eq!(same.revision(), given.revision());
        assert_eq!(patch(&bytes, &edit("H117", 107.))?, bytes);

        // Use the height of a second real size in the same file. After the
        // edit its STEP counterpart differs only by a translation in X.
        let donor = design.parameters["H132"].value;
        let proposal = edit("H117", donor);
        fs::write(
            &script,
            scad.replace("rw_H117 = 107;", &format!("rw_H117 = {donor};")),
        )?;
        let accepted = same.accept(&folder)?;
        assert_eq!(accepted.meta().parent.as_deref(), Some(given.revision()));
        assert_eq!(
            accepted.revision(),
            given.revise(proposal.clone())?.revision()
        );
        let revised = tmp.path().join("revised.mcad");
        accepted.write(&revised)?;
        let reopened = Project::open(&revised)?;
        reopened.replay()?;
        let out = tmp.path().join("out");
        let receipt = reopened.export(Target::Original, &out, false, false)?;
        let changed = load(&out.join(receipt.file))?;
        assert_eq!(changed, patch(&bytes, &proposal)?);
        assert_eq!(
            member(&changed, "container.json")?,
            member(&bytes, "container.json")?
        );
        assert_eq!(
            member(&changed, "document.json")?,
            member(&bytes, "document.json")?.replacen("\"107 mm\"", "\"122 mm\"", 1)
        );
        let native = interpret(&file, &changed, false)?;
        assert!(
            native
                .parameters
                .iter()
                .any(|p| p.name.as_deref() == Some("H117") && p.scalar == Some(donor))
        );
        let after = lift(&changed)?;
        assert!(after.cache_members.is_empty());
        assert_eq!(after.features, design.features);
        let mut changed_bodies = 0;
        for (body, before) in after.projected_bodies.iter().zip(&design.projected_bodies) {
            if !body.name.contains("117") {
                assert_eq!(body, before);
                continue;
            }
            changed_bodies += 1;
            let reference = design
                .projected_bodies
                .iter()
                .find(|other| other.name == body.name.replace("117", "132"))
                .context("missing second bin size")?;
            assert!((body.volume_mm3 - reference.volume_mm3).abs() < 1e-6);
            for (side, expected) in body.bounds_mm.iter().zip(reference.bounds_mm) {
                assert!((side[0] + 280. - expected[0]).abs() < 1e-7);
                assert_eq!(side[1..], expected[1..]);
            }
        }
        assert_eq!(changed_bodies, if visible == 3 { 1 } else { 2 });
        assert!(patch(&bytes, &edit("Wand", 6.)).is_err());
        assert!(patch(&bytes, &edit("H117", 20.)).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the original display and SOLIDCRAFT_NATIVE host-saved designs"]
fn native_display_resave_guards_chamfers_and_reopens_all_drivers() -> Result<()> {
    let base = source("p4/p4_pico/display_5in_dsi.sc")?;
    let saved = PathBuf::from(env::var_os("SOLIDCRAFT_NATIVE").context("set SOLIDCRAFT_NATIVE")?);
    let original = load(&base)?;
    let first = load(&saved.join("display_5in_dsi.sc"))?;
    let second = load(&saved.join("checked-again/display_5in_dsi.sc"))?;
    let panel = edit("panel_t", 5.);
    let plate = edit("plate_t", 3.);
    assert_eq!(solidcraft::native_edits(&original, &first)?, panel);
    assert_eq!(solidcraft::native_edits(&first, &second)?, plate);
    let prior = lift(&patch(&original, &panel)?)?;
    let migrated = lift(&first)?;
    assert_eq!(prior.parameters, migrated.parameters);
    assert_eq!(prior.projected_bodies, migrated.projected_bodies);
    assert_eq!(prior.affected("panel_t")?, migrated.affected("panel_t")?);
    assert_eq!(migrated.format, "solidcraft/96");
    assert_eq!(migrated.projected_bodies.len(), 11);
    let tmp = tempfile::tempdir()?;
    let mut project = Project::import(&base, None, "display", Options::default())?;
    for (name, input) in [("first", first), ("second", second)] {
        let dir = tmp.path().join(name);
        let proposal = dir.join(project.export(Target::Original, &dir, false, false)?.file);
        fs::write(proposal, &input)?;
        project = project.accept(&dir)?;
        project.replay()?;
        assert_eq!(project.meta().source_sha256, redwood_cad::digest(&input));
    }
    let updated = project.revise(edit("standoff_h", 6.))?;
    updated.replay()?;
    assert_eq!(updated.meta().drivers["standoff_h"].value, 6.);
    assert_eq!(updated.meta().drivers["plate_t"].value, 3.);
    assert_eq!(updated.meta().drivers["panel_t"].value, 5.);
    let mut unsupported = migrated;
    unsupported.features[2].source["measure"] = serde_json::json!("changed");
    assert!(openscad(&unsupported).is_err());
    Ok(())
}

// Host fixtures are SolidCraft CLI 0.68.0 saves of each returned kitchen
// design after H117=122 mm. The CLI migrates documents and rebuilds caches.
#[test]
#[ignore = "requires original kitchen files and SOLIDCRAFT_NATIVE host-saved designs"]
fn native_resaves_reimport_relations_and_support_another_edit() -> Result<()> {
    let base = kitchen()?;
    let saved = PathBuf::from(env::var_os("SOLIDCRAFT_NATIVE").context("set SOLIDCRAFT_NATIVE")?);
    for file in [
        "Kuechenregal-Kisten.sc",
        "V2_Kisten_verbunden.sc",
        "V3_Kisten_Steckverbindung.sc",
    ] {
        let before = lift(&patch(&load(&base.join(file))?, &edit("H117", 122.))?)?;
        let path = saved.join(file);
        let bytes = load(&path)?;
        let after = lift(&bytes)?;
        let original = load(&base.join(file))?;
        assert_eq!(
            solidcraft::native_edits(&original, &bytes)?,
            edit("H117", 122.)
        );
        let noop = load(&saved.join("checked-noop").join(file))?;
        assert!(solidcraft::native_edits(&original, &noop)?.is_empty());
        let again = load(&saved.join("checked-again").join(file))?;
        assert_eq!(
            solidcraft::native_edits(&bytes, &again)?,
            edit("H134", 107.)
        );
        assert!(solidcraft::native_edits(&bytes, &original).is_err());
        assert_eq!(after.format, "solidcraft/96");
        assert_eq!(after.parameters, before.parameters);
        assert_eq!(after.projected_bodies, before.projected_bodies);
        assert_eq!(after.hidden_bodies, before.hidden_bodies);
        assert_eq!(after.features.len(), before.features.len());
        for (a, b) in after.features.iter().zip(&before.features) {
            assert_eq!((a.id, &a.kind, &a.name), (b.id, &b.kind, &b.name));
            assert_eq!(a.parameters, b.parameters);
            assert_eq!(a.depends_on, b.depends_on);
        }
        assert!(!after.cache_members.is_empty());
        assert_eq!(patch(&bytes, &edit("H117", 122.))?, bytes);

        let project = Project::import(&path, None, "resaved", Options::default())?;
        let tmp = tempfile::tempdir()?;
        let start = Project::import(&base.join(file), None, "native", Options::default())?;
        let first = tmp.path().join("published");
        let proposal = first.join(start.export(Target::Original, &first, false, false)?.file);
        fs::write(&proposal, &bytes)?;
        let parent = start.revision().to_owned();
        let accepted = start.accept(&first)?;
        accepted.replay()?;
        assert_eq!(accepted.meta().parent.as_deref(), Some(parent.as_str()));
        assert_eq!(accepted.meta().drivers["H117"].value, 122.);
        assert!(
            accepted
                .export(Target::Step, &tmp.path().join("step"), true, true)
                .is_err()
        );
        let second = tmp.path().join("second");
        let follow = second.join(
            accepted
                .export(Target::Original, &second, false, false)?
                .file,
        );
        assert_eq!(load(&follow)?, bytes);
        fs::write(follow, &again)?;
        let updated = accepted.accept(&second)?;
        updated.replay()?;
        assert_eq!(updated.meta().drivers["H134"].value, 107.);
        assert!(updated.accept(&first).is_err());
        let package = tmp.path().join("saved.mcad");
        project.write(&package)?;
        let changed = Project::open(&package)?.revise(edit("H134", 107.))?;
        changed.replay()?;
        let out = tmp.path().join("native");
        let native = out.join(changed.export(Target::Original, &out, false, false)?.file);
        let edited = load(&native)?;
        let actual = lift(&edited)?;
        assert_eq!(actual.features, after.features);
        assert_eq!(actual.hidden_bodies, after.hidden_bodies);
        assert!(actual.cache_members.is_empty());
        assert_ne!(actual.projected_bodies, after.projected_bodies);
        assert_eq!(actual.parameters["H117"].value, 122.);
        assert_eq!(actual.parameters["H134"].value, 107.);
        let source = member(&bytes, "document.json")?;
        let published = member(&original, "document.json")?;
        assert_eq!(
            solidcraft::native_edits(published.as_bytes(), source.as_bytes())?,
            edit("H117", 122.)
        );
        assert_eq!(
            member(&edited, "document.json")?,
            source.replace("\"expr\":\"124 mm\"", "\"expr\":\"107 mm\"")
        );
        let doc: serde_json::Value = serde_json::from_str(&source)?;
        for key in ["name", "next_id", "extra"] {
            let mut invalid = doc.clone();
            invalid[key] = serde_json::json!("foreign");
            assert!(
                solidcraft::native_edits(published.as_bytes(), &serde_json::to_vec(&invalid)?)
                    .is_err()
            );
        }
        let mut invalid = doc.clone();
        invalid["features"][0]["name"] = serde_json::json!("retargeted");
        assert!(
            solidcraft::native_edits(published.as_bytes(), &serde_json::to_vec(&invalid)?).is_err()
        );
        let mut invalid = doc.clone();
        invalid["features"][1]["overflow"] = serde_json::json!("unknown");
        assert!(lift(&serde_json::to_vec(&invalid)?).is_err());
        let mut invalid = doc;
        invalid["first_box_picks"] = serde_json::json!([1]);
        assert!(lift(&serde_json::to_vec(&invalid)?).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the kitchen-shelf-boxes sources and published coupon STLs"]
fn kitchen_63_hidden_history_stays_live_and_honors_pattern_cut_order() -> Result<()> {
    let root = kitchen()?;
    let bytes = load(&root.join("V3_Kisten_Steckverbindung.sc"))?;
    let design = lift(&bytes)?;
    assert_eq!(design.hidden_bodies.len(), 8);
    assert_eq!(design.features[24].depends_on, [16, 20, 24]);
    assert_eq!(design.features[82].depends_on, [49, 54]);
    assert!(design.affected("H117")?.contains(&85));
    let mut doc: serde_json::Value = serde_json::from_str(&member(&bytes, "document.json")?)?;
    doc["visibility"]["hidden_bodies"] = serde_json::json!([]);
    let shown = lift(&serde_json::to_vec(&doc)?)?;
    assert_eq!(shown.projected_bodies.len(), 14);
    for end in ["Vorn", "Hinten"] {
        let coupon = shown
            .projected_bodies
            .iter()
            .find(|b| b.name == format!("V3_Test_{end}"))
            .context("missing coupon")?;
        let file = root.join(format!("V3_Passprobe_{end}.stl"));
        let mesh = interpret(&file, &load(&file)?, true)?;
        let shape = &mesh.single_part().context("missing closed coupon")?.shape;
        assert!((shape.volume_mm3.context("open coupon")? - coupon.volume_mm3).abs() < 0.03);
        assert!(
            shape
                .bounds_mm
                .context("missing coupon bounds")?
                .iter()
                .flatten()
                .zip(coupon.bounds_mm.iter().flatten())
                .all(|(a, b)| (a - b).abs() < 0.0001)
        );
    }
    let mut wrong = design.clone();
    wrong.features[9].source["corner"][2] = serde_json::json!("H117 - 18 deg");
    assert!(openscad(&wrong).is_err());
    let mut wrong = design;
    wrong.features[82].source["body_names"][0] = serde_json::json!("V3_117_Vorn");
    assert!(openscad(&wrong).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the kitchen-shelf-boxes sources"]
fn kitchen_mcad_reopens_two_edits_then_changes_wall_thickness() -> Result<()> {
    let source = kitchen()?.join("V2_Kisten_verbunden.sc");
    let base = Project::import(&source, None, "linked-bins", Options::default())?;
    let tmp = tempfile::tempdir()?;
    let first = tmp.path().join("first");
    let path = first.join(base.export(Target::Openscad, &first, false, false)?.file);
    let old = fs::read_to_string(&path)?;
    assert!(old.contains("translate([0, rw_T, 0])"));
    assert!(old.contains("rw_H117 - 18") && old.contains("rw_H117 - 15"));
    // Both values come from real variants. V3's rear stock is 169.7 mm deep.
    let proposal = old
        .replace("rw_H117 = 107;", "rw_H117 = 122;")
        .replace("rw_T = 169;", "rw_T = 169.7;");
    fs::write(&path, proposal)?;
    let changed = base.accept(&first)?;
    let saved = tmp.path().join("bins.mcad");
    changed.write(&saved)?;
    let current = Project::open(&saved)?;
    current.replay()?;
    let output = tmp.path().join("source");
    let native = output.join(
        current
            .export(Target::Original, &output, false, false)?
            .file,
    );
    let rows = lift(&load(&native)?)?;
    assert_eq!(rows.parameters["H117"].value, 122.);
    for i in 0..3 {
        let front = &rows.projected_bodies[i];
        let rear = &rows.projected_bodies[i + 3];
        for (a, b) in front.bounds_mm.iter().zip(rear.bounds_mm) {
            assert!((b[1] - a[1] - 169.7).abs() < 1e-7);
        }
        assert!((rear.bounds_mm[1][1] - 254.9).abs() < 1e-7);
    }
    let reopened = Project::import(&native, None, "linked-bins", Options::default())?;
    let next = tmp.path().join("second");
    let path = next.join(reopened.export(Target::Openscad, &next, false, false)?.file);
    let text = fs::read_to_string(&path)?;
    assert_eq!(
        text.split_once("module ").unwrap().1,
        old.split_once("module ").unwrap().1
    );
    fs::write(&path, text.replace("rw_Wand = 3;", "rw_Wand = 3.4;"))?;
    let after = reopened.accept(&next)?;
    after.replay()?;
    let out = tmp.path().join("thicker");
    let returned = out.join(after.export(Target::Original, &out, false, false)?.file);
    let final_bytes = load(&returned)?;
    assert_eq!(
        final_bytes,
        patch(
            &load(&source)?,
            &BTreeMap::from([
                ("H117".into(), 122.),
                ("T".into(), 169.7),
                ("Wand".into(), 3.4)
            ])
        )?
    );
    let last = lift(&final_bytes)?;
    for (new, old) in last.projected_bodies.iter().zip(rows.projected_bodies) {
        assert_eq!(new.bounds_mm, old.bounds_mm);
        assert!(new.volume_mm3 > old.volume_mm3);
    }
    assert!(after.accept(&first).is_err(), "stale proposal");
    Ok(())
}
