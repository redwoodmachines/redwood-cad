//! Real OpenSCAD history and independent upstream meshes. No CAD scripts run.
use anyhow::{Context, Result};
use redwood_cad::{
    digest, interpret, load,
    scad_source::{Node, Unit, affine, check_mesh, compile, patch, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

const BEFORE: &[u8] = include_bytes!("fixtures/hose/before.scad");
const MID: &[u8] = include_bytes!("fixtures/hose/mid.scad");
const AFTER: &[u8] = include_bytes!("fixtures/hose/after.scad");

#[test]
fn replay_two_published_edits_exactly() -> Result<()> {
    for (input, expected, edits) in [
        (
            BEFORE,
            MID,
            [
                ("adapter_inner_diameter_saw", 43.5),
                ("adapter_inner_diameter_vacuum", 45.1),
            ],
        ),
        (
            MID,
            AFTER,
            [("adapter_inner_diameter_saw", 37.16), ("epsilon", 0.025)],
        ),
    ] {
        let prior = read(input)?;
        let changes = edits
            .into_iter()
            .map(|(key, value)| (key.to_owned(), value))
            .collect();
        let output = patch(input, &prior.source_sha256, &changes)?;
        assert_eq!(output, expected);
        assert_eq!(patch(input, &prior.source_sha256, &BTreeMap::new())?, input);
        assert_eq!(compile(&output)?, compile(expected)?);
        assert!(patch(expected, &prior.source_sha256, &changes).is_err());
    }
    Ok(())
}

fn cylinder(n: &Node) -> (&redwood_cad::scad_source::Dim, f64, usize) {
    let Node::Cylinder {
        bottom_radius,
        top_radius,
        height,
        facets,
        center,
    } = n
    else {
        panic!("expected cylinder")
    };
    assert!(!center);
    assert_eq!(bottom_radius, top_radius);
    (bottom_radius, height.value, *facets)
}

#[test]
fn trace_the_real_diameters_and_cut_depths() -> Result<()> {
    let mut volumes = vec![];
    for (bytes, saw, vac, epsilon) in [
        (BEFORE, 43., 44.4, 0.015),
        (MID, 43.5, 45.1, 0.015),
        (AFTER, 37.16, 45.1, 0.025),
    ] {
        let source = read(bytes)?;
        assert_eq!(source.source_sha256, digest(bytes));
        assert_eq!(
            source.bindings["adapter_inner_diameter_saw"].unit,
            Unit::Length
        );
        assert_eq!(source.bindings["smoothness"].unit, Unit::Count);
        let diameter = &source.bindings["adapter_outer_diameter"];
        assert!(!diameter.writable);
        assert_eq!(
            diameter.dependencies,
            ["adapter_inner_diameter_vacuum", "min_wall_thickness"]
        );
        assert_eq!(diameter.value, Some(vac + 4.));
        let tree = compile(bytes)?;
        let Node::Difference { base, tools } = tree.root else {
            panic!("expected subtraction")
        };
        assert_eq!(tools.len(), 2);
        let (outer, total, n) = cylinder(&base);
        let (inlet, h, _) = cylinder(&tools[0]);
        let Node::Translate { offset, child } = &tools[1] else {
            panic!("expected second chamber")
        };
        let (outlet, b, _) = cylinder(child);
        assert_eq!((n, total), (200, 57.));
        assert_eq!(outer.value, (vac + 4.) / 2.);
        assert_eq!(outer.binding, None);
        assert_eq!(inlet.value, saw / 2.);
        assert_eq!(outlet.value, vac / 2.);
        assert_eq!(
            inlet.binding.as_deref(),
            Some("diameter:adapter_inner_diameter_saw")
        );
        assert_eq!(
            outlet.binding.as_deref(),
            Some("diameter:adapter_inner_diameter_vacuum")
        );
        assert_eq!(offset[2].value, 22.);
        assert_eq!(
            offset[2].binding.as_deref(),
            Some("saw_side_adapter_length")
        );
        assert_eq!((h, b), (22. + epsilon, 35. + epsilon));
        let k = n as f64 * (std::f64::consts::TAU / n as f64).sin() / 2.;
        // The wider bore removes the overlapped epsilon at the transition.
        volumes.push(
            k * (outer.value.powi(2) * total
                - inlet.value.powi(2) * 22.
                - outlet.value.powi(2) * 35.),
        );
    }
    // Measured separately from the published STL at each commit.
    for (actual, published) in volumes
        .into_iter()
        .zip([18728.91649, 19314.72797, 28149.36219])
    {
        assert!(
            (actual - published).abs() < 0.001,
            "{actual} vs {published}"
        );
    }
    Ok(())
}

#[test]
fn protected_rules_and_invalid_drivers_reject_updates() {
    for (name, value) in [
        ("adapter_outer_diameter", 46.),
        ("adapter_total_length", 100.),
        ("min_wall_thickness", f64::NAN),
        ("min_wall_thickness", -1.),
        ("min_wall_thickness", 0.),
        ("adapter_inner_diameter_saw", 50.),
        ("epsilon", -0.025),
        ("adapter_inner_diameter_vacuum", -5.),
        ("adapter_inner_diameter_saw", 0.),
        ("smoothness", 2.),
        ("smoothness", 1_000_000.),
        ("not_a_real_name", 0.),
    ] {
        assert!(
            patch(
                BEFORE,
                &digest(BEFORE),
                &BTreeMap::from([(name.into(), value)])
            )
            .is_err(),
            "{name}"
        );
    }
}

#[test]
#[ignore = "requires the collected Prusa files"]
fn prusa_scope_and_direct_fields() -> Result<()> {
    let dir = PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
        .join("corpus/prusa/Printed-Parts/SCAD");
    let bearing = load(&dir.join("bearing.scad"))?;
    let source = read(&bearing)?;
    assert_eq!(source.bindings["bearing_size"].value, Some(20.95));
    assert!(!source.bindings["bearing_size"].writable);
    assert!(
        compile(&bearing).is_err(),
        "imports need explicit resolution"
    );
    let endstop = load(&dir.join("endstop-block.scad"))?;
    let state = read(&endstop)?;
    let hole = "endstop_block_cylinder_1_r";
    assert_eq!(state.bindings[hole].unit, Unit::Length);
    assert_eq!(state.bindings[hole].value, Some(1.65));
    let tree = compile(&endstop)?;
    assert!(matches!(tree.root, Node::Rotate { .. }));
    let mut updates = BTreeMap::new();
    updates.insert(hole.to_owned(), 1.75);
    let edited = patch(&endstop, &state.source_sha256, &updates)?;
    updates.insert(hole.to_owned(), 1.65);
    assert_eq!(patch(&edited, &digest(&edited), &updates)?, endstop);
    let mesh = dir.parent().unwrap().join("STL/endstop-block.stl");
    let published = load(&mesh)?;
    assert!(!interpret(&mesh, &published, true)?.bodies.is_empty());
    let report = check_mesh(&tree, &published)?;
    assert_eq!((report.triangles, report.congruent), (308, 308));
    let changed = check_mesh(&compile(&edited)?, &published)?;
    assert!(changed.congruent < report.congruent);
    Ok(())
}

#[test]
fn derive_linear_dependencies_from_each_real_revision() -> Result<()> {
    for b in [BEFORE, MID, AFTER] {
        let package = affine(b)?;
        let inputs = &package.inputs;
        assert!(!inputs.contains_key("smoothness"));
        assert_eq!(inputs["min_wall_thickness"], 2.);
        let formula = |field: &str| {
            &package.formulas[&format!("stepped_adapter_no_overhang_cylinder_{field}")]
        };
        let outside = formula("1_d");
        assert_eq!(outside.constant, 0.);
        assert_eq!(outside.terms["adapter_inner_diameter_vacuum"], 0.5);
        assert_eq!(outside.terms["min_wall_thickness"], 1.);
        assert_eq!(formula("1_h").terms["saw_side_adapter_length"], 1.);
        assert_eq!(formula("1_h").terms["vacuum_side_adapter_length"], 1.);
        assert_eq!(formula("2_h").terms["epsilon"], 1.);
        assert_eq!(formula("3_h").terms["epsilon"], 1.);
        assert_eq!(package.formulas.len(), 4);
        let Node::Difference { base, tools } = package.csg.root else {
            panic!("expected subtraction")
        };
        assert_eq!(
            cylinder(&base).0.binding.as_deref(),
            Some("expr:stepped_adapter_no_overhang_cylinder_1_d")
        );
        assert_eq!(
            cylinder(&tools[0]).0.binding.as_deref(),
            Some("diameter:adapter_inner_diameter_saw")
        );
    }
    Ok(())
}

#[test]
fn partial_linkage_cannot_leave_stale_dependent_geometry() -> Result<()> {
    // Mutate a rule in the first authored revision without changing its
    // numeric result. A nominal check alone would miss this dependency.
    let src = std::str::from_utf8(BEFORE)?;
    let modified = src
        .replace(
            "2 * min_wall_thickness",
            "min_wall_thickness * min_wall_thickness",
        )
        .replace(
            "epsilon = 0.015",
            "epsilon = min_wall_thickness / 2 - 0.985",
        );
    let package = affine(modified.as_bytes())?;
    assert!(!package.inputs.contains_key("min_wall_thickness"));
    assert!(!package.inputs.contains_key("adapter_inner_diameter_vacuum"));
    let bore = &package.formulas["stepped_adapter_no_overhang_cylinder_2_h"];
    assert_eq!(
        bore.terms,
        BTreeMap::from([("saw_side_adapter_length".into(), 1.)])
    );
    assert!((bore.constant - 0.015).abs() < 1e-12);
    let dynamic = src.replace(
        "smoothness = 200",
        "smoothness = 178 + saw_side_adapter_length",
    );
    let controlled = affine(dynamic.as_bytes())?;
    assert!(!controlled.inputs.contains_key("saw_side_adapter_length"));
    assert_eq!(controlled.inputs["vacuum_side_adapter_length"], 35.);
    Ok(())
}

#[test]
fn distinguish_complete_subtraction_from_single_end_facing() -> Result<()> {
    let src = std::str::from_utf8(BEFORE)?;
    let faced = src.replace("min_wall_thickness = 2", "min_wall_thickness = 0");
    let empty = src.replace("min_wall_thickness = 2", "min_wall_thickness = -1");
    assert!(compile(faced.as_bytes()).is_ok());
    assert!(compile(empty.as_bytes()).is_err());
    Ok(())
}
