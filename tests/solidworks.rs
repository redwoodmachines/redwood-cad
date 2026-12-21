//! Exercises the upstream Omni Wheel assembly, SparkFun parts and PICOTTY rail.
use anyhow::{Context, Result};
use redwood_cad::{
    construction,
    design::{Authority, Design, Edits, Options, Target},
    digest, freecad_target, load, scad_source, solidworks,
};
use std::{
    env, fs,
    path::{Path, PathBuf},
};

fn cad() -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("MCAD_EVIDENCE").context("set MCAD_EVIDENCE")?)
            .join("blind/sources/wheel-ead42a3/cad"),
    )
}

fn part(dir: &Path, key: &str) -> Result<solidworks::Program> {
    solidworks::lift(&load(&dir.join(format!("Parts/{key}.SLDPRT")))?)
}

#[test]
#[ignore = "requires the collected Omni Wheel revision in MCAD_EVIDENCE"]
fn four_parts_do_not_cover_all_external_references() -> Result<()> {
    let dir = cad()?;
    let root = solidworks::lift(&load(&dir.join("Omni_Wheel_Assembly.SLDASM"))?)?;
    let graph = root.assembly.as_ref().context("missing assembly")?;
    assert_eq!(graph.occurrences.len(), 17);
    assert!(
        graph.occurrences.iter().all(|o| o.transform.is_some()
            && o.visible == Some(true)
            && o.suppressed == Some(false))
    );
    assert_eq!(graph.mates.len(), 6);
    assert_eq!(graph.mates.iter().filter(|j| j.kind == "native").count(), 2);
    let connectors = graph.mates.iter().flat_map(|m| m.connectors.iter());
    assert_eq!(
        connectors
            .clone()
            .filter(|c| !c.occurrence_paths.is_empty())
            .count(),
        10
    );
    assert_eq!(
        connectors
            .map(|c| c.picks_with_resolved_entities)
            .sum::<usize>(),
        0
    );
    let mut parts = ["Mounting_Flange", "Roller", "Roller_Sleeve", "Wheel_Hub"]
        .iter()
        .map(|key| part(&dir, key))
        .collect::<Result<Vec<_>>>()?;
    assert_eq!(parts.iter().map(|p| p.parameters.len()).sum::<usize>(), 43);
    assert_eq!(
        parts
            .iter()
            .map(|p| p.sketch_constraints.len())
            .sum::<usize>(),
        120
    );
    assert_eq!(parts.iter().filter(|p| p.profile.is_some()).count(), 2);
    let report = solidworks::candidates(&root, &parts)?;
    assert_eq!(report.external.len(), 4);
    assert_eq!(report.unreferenced_input_indices, [0]);
    let covered = |r: &solidworks::CandidateReview| {
        r.external
            .iter()
            .filter(|x| x.matching_input_indices.len() == 1)
            .map(|x| x.occurrences.len())
            .sum::<usize>()
    };
    assert_eq!(covered(&report), 12);
    // Two supplied paths with the same stored identity remain ambiguous.
    parts.push(part(&dir, "Roller_Sleeve")?);
    assert_eq!(covered(&solidworks::candidates(&root, &parts)?), 7);
    parts.pop();
    parts[2].identity.folder = None;
    parts[1].identity.configuration = None;
    parts[3].scopes[0].active_configuration = None;
    assert_eq!(covered(&solidworks::candidates(&root, &parts)?), 0);
    Ok(())
}

#[test]
#[ignore = "requires the collected Omni Wheel revision in MCAD_EVIDENCE"]
fn chamfer_reads_the_extrusion_and_its_own_dimension() -> Result<()> {
    let sleeve = part(&cad()?, "Roller_Sleeve")?;
    let p = sleeve
        .profile
        .as_ref()
        .context("expected a two-ended chamfer")?;
    assert!(p.diameter_is_driven);
    for (reader, reads) in [
        (&p.extrude, &p.length_id),
        (&p.chamfer, &p.extrude),
        (&p.chamfer, &p.bevel_id),
        (&p.chamfer, &p.angle_id),
    ] {
        assert!(sleeve.dependencies.iter().any(|e| e.reader == *reader
            && e.reads == *reads
            && e.via == solidworks::Via::Feature));
    }
    let before = solidworks::project(&sleeve, &Edits::new())?;
    assert_eq!(before.bindings["extrude_length"], p.length_id);
    assert_eq!(before.bindings["chamfer_length"], p.bevel_id);
    assert!(before.radial_deficit_bound_mm < 1e-5);
    for (key, value) in [
        ("diameter", 3.7),
        ("chamfer_length", 1.51),
        ("extrude_length", 0.39),
    ] {
        assert!(solidworks::project(&sleeve, &Edits::from([(key.into(), value)])).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected Omni Wheel revision in MCAD_EVIDENCE"]
fn flange_keeps_the_bolt_circle_and_drives_both_bore_tapers() -> Result<()> {
    let flange = part(&cad()?, "Mounting_Flange")?;
    let before = solidworks::project(&flange, &Edits::new())?;
    let updates = Edits::from([
        ("extrude_length".into(), 18.6),
        ("chamfer_length".into(), 0.65),
    ]);
    let after = solidworks::project(&flange, &updates)?;
    assert_eq!(after.edited.through_holes, before.edited.through_holes);
    assert_eq!(after.edited.guide, before.edited.guide);
    assert_eq!(after.edited.bore, before.edited.bore);
    assert_eq!(after.edited.edges, before.edited.edges);
    assert!(after.radial_deficit_bound_mm < 0.000125);
    for (p, l, b) in [(&before, 18., 0.45), (&after, 18.6, 0.65)] {
        let probes = [
            [0., l / 2., -18.], // through hole
            [0., l / 2., 18.],  // uncut material opposite the hole
            [15.588457, l / 2., 9.],
            [-15.588457, l / 2., 9.],
            [0., b / 2., 10.8 + b / 2. - 0.025],
            [0., b / 2., 10.8 + b / 2. + 0.025],
            [0., l - b / 2., 10.8 + b / 2. - 0.025],
            [0., l - b / 2., 10.8 + b / 2. + 0.025],
            [0., b / 2., 23. - b / 2. - 0.025],
            [0., l - b / 2., 23. - b / 2. + 0.025],
            [0., l + 0.025, 18.],
        ];
        let text = construction::openscad_bound(&p.model)?;
        let faceted = scad_source::compile(text.as_bytes())?;
        assert_eq!(text.matches("$fn = 960").count(), 9);
        for shape in [&p.model.csg, &faceted] {
            assert_eq!(
                scad_source::material_at(shape, &probes)?,
                [
                    false, true, false, false, false, true, false, true, true, false, false
                ]
            );
        }
        let (doc, report) = freecad_target::emit_bound_scoped(&p.model, &digest(text.as_bytes()))?;
        assert_eq!(report.feature_counts["Part::Cone"], 4);
        assert_eq!(report.feature_counts["Part::Cylinder"], 5);
        assert_eq!(report.drivers["extrude_length"].consumers.len(), 7);
        assert_eq!(report.drivers["chamfer_length"].consumers.len(), 14);
        assert!(
            freecad_target::edits_bound_scoped(&p.model, &digest(text.as_bytes()), &doc)?
                .is_empty()
        );
        assert!(
            freecad_target::edits_bound_scoped(&p.model, &digest(b"foreign revision"), &doc)
                .is_err()
        );
    }
    freecad_target::check_bound_projection(&before.model, &updates, &after.model)?;
    for (key, value) in [
        ("guide_diameter", 37.),
        ("hole_count", 4.),
        ("bevel_angle", 1.),
        ("chamfer_length", 2.29995), // tangent at target resolution
        ("extrude_length", 0.9),
        ("extrude_length", f64::NAN),
    ] {
        assert!(solidworks::project(&flange, &Edits::from([(key.into(), value)])).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected Omni Wheel revision in MCAD_EVIDENCE"]
fn two_projection_edits_keep_the_solidworks_original() -> Result<()> {
    let dir = cad()?;
    let source = dir.join("Parts/Roller_Sleeve.SLDPRT");
    let start = |path: &Path| {
        Design::import(
            path,
            None,
            "wheel/sleeve",
            Options {
                feature: Some("profile".into()),
                ..Default::default()
            },
        )
    };
    assert!(start(&dir.join("Omni_Wheel_Assembly.SLDASM")).is_err());
    assert!(start(&dir.join("Parts/Roller.SLDPRT")).is_err());
    let mut current = start(&source)?;
    let tmp = tempfile::tempdir()?;
    for (key, new) in [("extrude_length", 40.3), ("chamfer_length", 0.35)] {
        let output = tmp.path().join(key);
        let field = &current.meta().drivers[key];
        assert_eq!(field.scope, Authority::Projection);
        let original = format!("rw_{key} = {};", field.value);
        let edited = format!("rw_{key} = {new};");
        let receipt = current.export(Target::Openscad, &output, false, false)?;
        let path = output.join(receipt.file);
        let text = fs::read_to_string(&path)?;
        assert_eq!(text.matches(&original).count(), 1);
        fs::write(&path, text.replace(&original, &edited))?;
        current = current.accept(&output)?;
        current.replay()?;
        assert_eq!(current.meta().drivers[key].value, new);
        assert_eq!(current.meta().source_sha256, digest(&load(&source)?));
        assert!(!current.meta().targets.contains_key(&Target::Step));
    }
    let original = tmp.path().join("original");
    let receipt = current.export(Target::Original, &original, false, false)?;
    assert_eq!(load(&original.join(receipt.file))?, load(&source)?);
    let output = tmp.path().join("recipient");
    current.export(Target::Freecad, &output, false, false)?;
    let revision = current.revision().to_string();
    assert_eq!(current.accept(&output)?.revision(), revision);
    Ok(())
}

/// Change a generated recipient's text in memory only. No edited document is
/// passed to a CAD application or applied to a native SOLIDWORKS source.
fn changed_member(input: &[u8], name: &str, before: &str, after: &str) -> Result<Vec<u8>> {
    use std::io::{Cursor, Read, Write};
    use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};
    let mut archive = ZipArchive::new(Cursor::new(input))?;
    let mut text = String::new();
    archive
        .by_name(name)?
        .take(1 << 20)
        .read_to_string(&mut text)?;
    assert!(text.contains(before));
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    out.start_file(name, SimpleFileOptions::default())?;
    out.write_all(text.replacen(before, after, 1).as_bytes())?;
    for i in 0..archive.len() {
        let entry = archive.by_index(i)?;
        if entry.name()? != name {
            out.raw_copy_file(entry)?;
        }
    }
    Ok(out.finish()?.into_inner())
}

#[test]
#[ignore = "requires the native FreeCAD returns under MCAD_EVIDENCE/examples/wheel"]
fn saved_part_cones_must_match_the_sheet_and_cached_boundaries() -> Result<()> {
    let evidence = PathBuf::from(env::var_os("MCAD_EVIDENCE").context("set MCAD_EVIDENCE")?)
        .join("examples/wheel");
    for (part_name, folder, length, bevel) in [
        ("Roller_Sleeve", "sleeve", 40.3, 0.35),
        ("Mounting_Flange", "flange", 18.6, 0.65),
    ] {
        let program = part(&cad()?, part_name)?;
        let mut inputs = Edits::new();
        for (stage, key, target) in [
            ("s0", "extrude_length", length),
            ("s1", "chamfer_length", bevel),
        ] {
            let dir = evidence.join(folder).join(format!("{stage}-edited-fc"));
            let receipt: serde_json::Value =
                serde_json::from_slice(&load(&dir.join("export.json"))?)?;
            let revision = receipt["revision"].as_str().context("missing revision")?;
            let model = solidworks::project(&program, &inputs)?.model;
            let saved = load(&dir.join("design.FCStd"))?;
            let read = |bytes: &[u8]| freecad_target::edits_bound_scoped(&model, revision, bytes);
            assert_eq!(read(&saved)?, Edits::from([(key.to_string(), target)]));
            assert!(
                freecad_target::edits_bound_scoped(&model, &digest(b"stale publication"), &saved)
                    .is_err()
            );
            for (member, old, new) in [
                (
                    "Document.xml",
                    "360.0000000000000000",
                    "270.0000000000000000",
                ),
                ("Document.xml", "path=\"Radius1\"", "path=\"Radius2\""),
                (
                    "Document.xml",
                    "file=\"RwCone0001.Shape.brp\"",
                    "file=\"RwCone0004.Shape.brp\"",
                ),
                ("RwCone0001.Shape.brp", "Curve2ds 6", "Curve2ds 5"),
                ("RwCone0001.Shape.brp", "Curves 3", "Curves 2"),
                ("RwCone0001.Shape.brp", "Surfaces 3", "Surfaces 2"),
                ("RwCone0001.Shape.brp", "0.785398", "0.585398"),
                ("RwCone0004.Shape.brp", "-0.785398", "0.785398"),
                ("RwCone0004.Shape.brp", "+1 1 ", "+1 0 "),
            ] {
                assert!(
                    read(&changed_member(&saved, member, old, new)?).is_err(),
                    "accepted changed {member} {old}"
                );
            }
            inputs.insert(key.to_string(), target);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires MCAD_ARTIFACTS with the indexed PICOTTY snapshot"]
fn picotty_preserves_the_slots_and_bore_when_depth_changes() -> Result<()> {
    let path = PathBuf::from(env::var_os("MCAD_ARTIFACTS").context("set MCAD_ARTIFACTS")?)
        .join("corpus/picotty/Enclosure Cad/Aluminium extrusion 20x20x1000.sldprt");
    let raw = fs::read(path)?;
    assert_eq!(
        digest(&raw),
        "a4dc44d36c600e2c37d80f108d315acdffd9404e738fe8e1477fb3227321af76"
    );
    let program = solidworks::lift(&raw)?;
    let Some(solidworks::Extrusion::Prism(p)) = &program.extrusion else {
        anyhow::bail!("missing single extrusion");
    };
    assert_eq!(p.length_name, "D1@Boss-Extrude1");
    assert_eq!(p.length_mm, 1000.);
    assert!(p.length_native_ref.is_none());
    assert_eq!(p.side_faces.len(), 44);
    assert_eq!(p.boundary.point_ids.len(), 44);
    assert_eq!(p.construction_ids.len(), 11);
    assert_eq!(p.frozen_parameters.len(), 18);
    assert_eq!(p.frozen_relations.len(), 3);
    let hole = p.bore.as_ref().context("missing bore")?;
    assert_eq!(hole.indexed_side, Some(51));
    assert!((hole.radius_mm - 2.15).abs() < 1e-8);
    let base = solidworks::project_extrusion(&program, &Edits::new())?;
    let changes = Edits::from([("extrude_length".to_string(), 825.5)]);
    let edited = solidworks::project_extrusion(&program, &changes)?;
    assert_eq!(
        edited.bindings,
        std::collections::BTreeMap::from([("extrude_length".into(), p.length_id.clone())])
    );
    assert_eq!(edited.drivers, changes);
    let text = construction::openscad_bound(&base.model)?;
    let proposal = text.replace("rw_extrude_length = 1000;", "rw_extrude_length = 825.5;");
    assert_eq!(construction::edits_bound(&base.model, &proposal)?, changes);
    let faceted = scad_source::compile(proposal.as_bytes())?;
    let probes = [
        [9., 100., 9.],
        [9., 100., 0.], // corner and side slot
        [0., 100., 0.],
        [2.14, 100., 0.],
        [2.16, 100., 0.], // bore
        [9., 825.49, 9.],
        [9., 825.51, 9.],
        [9., -0.01, 9.],
    ];
    for shape in [&edited.model.csg, &faceted] {
        assert_eq!(
            scad_source::material_at(shape, &probes)?,
            [true, false, false, false, true, true, false, false]
        );
    }
    assert_eq!(
        scad_source::material_at(&base.model.csg, &[probes[6]])?,
        [true]
    );
    freecad_target::check_bound_projection(&base.model, &changes, &edited.model)?;
    let (doc, report) = freecad_target::emit_bound(&base.model)?;
    assert_eq!(report.drivers["extrude_length"].consumers.len(), 2);
    assert!(freecad_target::edits_bound(&base.model, &doc)?.is_empty());
    for (key, v) in [
        ("extrude_length", 0.),
        ("extrude_length", f64::NAN),
        (&p.frozen_parameters[0], 20.),
        ("bore_diameter", 4.5),
    ] {
        assert!(solidworks::project_extrusion(&program, &Edits::from([(key.into(), v)])).is_err());
    }
    Ok(())
}

fn sparkfun_model(path: &str) -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("MCAD_ARTIFACTS").context("set MCAD_ARTIFACTS")?)
            .join("components/sparkfun/production_parts/semiconductors/IC_SMD")
            .join(path),
    )
}

#[test]
#[ignore = "requires the collected SparkFun 3D_models revision in MCAD_ARTIFACTS"]
fn separate_solids_and_invalid_records_stay_read_only() -> Result<()> {
    for (path, checksum) in [
        (
            "LGA/LGA14/source_solidworks/LGA14.SLDPRT",
            "83ee87032aacb45934ad4a1fc0c2ffbf092c424b8b80ecb6aba62af5f0de2c67",
        ),
        (
            "QFN/QFN-44/source_solidworks/QFN-44-NP.SLDPRT",
            "e86fef9c9d4636917936e78fa9c64410b41c7ed281bc9da7a200c1efd6b144e7",
        ),
        (
            "WSON/WSON-12/source_solidworks/WSON-12.SLDPRT",
            "ea30fb26dff3ef69733ec53df1e7fdf2f3767dc168b96b3f09ebb7dca0d91b66",
        ),
    ] {
        let raw = load(&sparkfun_model(path)?)?;
        assert_eq!(digest(&raw), checksum);
        let part = solidworks::lift(&raw)?;
        assert!(part.extrusion.is_none());
        assert!(solidworks::project_extrusion(&part, &Edits::new()).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected SparkFun 3D_models revision in MCAD_ARTIFACTS"]
fn two_opposed_depths_move_their_own_faces_and_keep_the_common_plane() -> Result<()> {
    let source = sparkfun_model("QFN/QFN-24/source_solidworks/QFN-24-NP.SLDPRT")?;
    let raw = load(&source)?;
    assert_eq!(
        digest(&raw),
        "95e979f1bd6fedb6dae61b9e5b5756e0c686e32baa2d371c33095eac345f605e"
    );
    let part = solidworks::lift(&raw)?;
    let Some(solidworks::Extrusion::Opposed(p)) = &part.extrusion else {
        anyhow::bail!("expected two opposed extrusions");
    };
    assert_eq!(p.stock_boundary.faces, 6);
    assert_eq!(p.joined_boundary.faces, 126);
    assert_eq!(p.joined_boundary.coedges, 600);
    assert_eq!(p.joined_boundary.tiles, 742);
    assert!(p.joined_boundary.max_snap_mm < 1e-10);
    assert!((p.joined_boundary.volume_mm3 - 16.0375).abs() < 1e-10);
    assert_eq!(p.base.frozen_parameters.len(), 2);
    assert_eq!(p.bosses.frozen_parameters.len(), 6);
    assert_eq!(p.bosses.contours.len(), 24);
    assert!(p.bosses.support_pick_unread);
    let base = solidworks::project_extrusion(&part, &Edits::new())?;
    assert_eq!(base.bindings["base_depth"], p.base.depth_id);
    assert_eq!(base.bindings["join_depth"], p.bosses.depth_id);
    let (doc, report) = freecad_target::emit_bound(&base.model)?;
    assert_eq!(report.drivers["base_depth"].consumers.len(), 1);
    assert_eq!(report.drivers["join_depth"].consumers.len(), 48);
    assert!(freecad_target::edits_bound(&base.model, &doc)?.is_empty());
    for (k, v) in [
        ("base_depth", -1.),
        ("join_depth", 0.),
        ("join_depth", f64::NAN),
        ("pitch", 0.125),
    ] {
        assert!(solidworks::project_extrusion(&part, &Edits::from([(k.into(), v)])).is_err());
    }
    let mut probes = vec![[0., 1.02, 0.], [0., -0.02, 0.], [2.01, 0.10, 0.]];
    for t in [-1.25, -0.75, -0.25, 0.25, 0.75, 1.25] {
        for r in [-1.7, 1.7] {
            probes.extend([[t, -0.082, r], [r, -0.082, t]]);
        }
    }
    for (a, b) in [(1.05, 0.075), (0.9925, 0.09), (0.85, 0.125), (1.05, 0.09)] {
        let edits = Edits::from([("base_depth".into(), a), ("join_depth".into(), b)]);
        let updated = solidworks::project_extrusion(&part, &edits)?;
        let text = construction::openscad_bound(&updated.model)?;
        let faceted = scad_source::compile(text.as_bytes())?;
        let mut expected = vec![a > 1.02, false, false];
        expected.extend([b > 0.082; 24]);
        for shape in [&updated.model.csg, &faceted] {
            assert_eq!(scad_source::material_at(shape, &probes)?, expected);
        }
        freecad_target::check_bound_projection(&base.model, &edits, &updated.model)?;
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected SparkFun 3D_models revision in MCAD_ARTIFACTS"]
fn opposed_depth_returns_bind_to_the_selected_mcad_revision() -> Result<()> {
    let source = sparkfun_model("QFN/QFN-24/source_solidworks/QFN-24-NP.SLDPRT")?;
    let start = |feature: Option<&str>| {
        Design::import(
            &source,
            None,
            "sparkfun/qfn24",
            Options {
                feature: feature.map(str::to_owned),
                ..Default::default()
            },
        )
    };
    assert!(start(Some("profile")).is_err());
    let unselected = start(None)?;
    assert!(unselected.meta().drivers.is_empty());
    assert_eq!(unselected.meta().features, ["extrusion"]);
    let mut design = start(Some("extrusion"))?;
    let tmp = tempfile::tempdir()?;
    for (key, new) in [("base_depth", 1.05), ("join_depth", 0.09)] {
        let output = tmp.path().join(key);
        let field = &design.meta().drivers[key];
        assert_eq!(field.scope, Authority::Projection);
        let old = format!("rw_{key} = {};", field.value);
        let edited = format!("rw_{key} = {new};");
        let receipt = design.export(Target::Openscad, &output, false, false)?;
        let f = output.join(receipt.file);
        let text = fs::read_to_string(&f)?;
        assert_eq!(text.matches(&old).count(), 1);
        fs::write(&f, text.replacen(&old, &edited, 1))?;
        design = design.accept(&output)?;
        design.replay()?;
        assert_eq!(design.meta().drivers[key].value, new);
        let package = tmp.path().join(format!("{key}.mcad"));
        design.write(&package)?;
        assert!(Design::open(&package)?.accept(&output).is_err());
    }
    assert_eq!(design.meta().drivers["base_depth"].value, 1.05);
    let returned = tmp.path().join("original");
    let receipt = design.export(Target::Original, &returned, false, false)?;
    assert_eq!(load(&returned.join(receipt.file))?, load(&source)?);
    Ok(())
}
