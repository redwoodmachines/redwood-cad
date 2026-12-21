//! Verified native literal edits against published project sources.
use anyhow::{Context, Result};
use redwood_cad::{
    load,
    scad_source::{Unit, accept, affine, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

const A: &str = include_str!("fixtures/hose/before.scad");
const B: &str = include_str!("fixtures/hose/mid.scad");
const C: &str = include_str!("fixtures/hose/after.scad");

#[test]
fn typed_uses_survive_local_parameters_sums_and_trigonometry() -> Result<()> {
    let input = |placement: &str| C.replace("stepped_adapter_no_overhang();", placement);
    let placed = input(
        "q=35; t=45; u=10; scale_factor=1.2;
         module placed(a) {
             half=a/2;
             rotate([0,0,-90-half])
             translate([sin(t/2),cos(u+2),0])
             scale([scale_factor,1,1]) stepped_adapter_no_overhang();
         }
         placed(a=q);",
    );
    let source = read(placed.as_bytes())?;
    for key in ["q", "placed_half", "t", "u"] {
        assert_eq!(source.bindings[key].unit, Unit::Degrees, "{key}");
    }
    assert_eq!(source.bindings["scale_factor"].unit, Unit::Unitless);
    assert!(source.bindings["scale_factor"].unit_conflicts.is_empty());
    let mixed = input("rotate([0,0,adapter_inner_diameter_saw/2]) stepped_adapter_no_overhang();");
    let source = read(mixed.as_bytes())?;
    let shared = &source.bindings["adapter_inner_diameter_saw"];
    assert_eq!(shared.unit, Unit::Unitless);
    assert_eq!(shared.unit_conflicts, [Unit::Length, Unit::Degrees]);
    assert!(shared.writable);
    let bound = affine(mixed.as_bytes())?;
    assert!(!bound.inputs.contains_key("adapter_inner_diameter_saw"));
    assert!(bound.inputs.contains_key("adapter_inner_diameter_vacuum"));
    Ok(())
}

#[test]
fn no_inferred_angle_from_an_axis_index_or_custom_function() -> Result<()> {
    let mixed = C.replace(
        "stepped_adapter_no_overhang();",
        "function sin(q)=q;
         axis=1; index=3; p=2; q=4; r=1; s=3;
         translate([sin(p),0,0]) rotate(a=index*45,v=[0,0,axis])
         rotate(q*r) rotate(360/s) stepped_adapter_no_overhang();",
    );
    let source = read(mixed.as_bytes())?;
    for key in ["axis", "index", "p", "q", "r", "s"] {
        assert_eq!(source.bindings[key].unit, Unit::Unitless, "{key}");
        assert!(source.bindings[key].unit_conflicts.is_empty());
    }
    Ok(())
}

#[test]
fn accepts_the_two_published_native_transitions() -> Result<()> {
    assert!(accept(A.as_bytes(), A.as_bytes())?.is_empty());
    assert_eq!(
        accept(A.as_bytes(), B.as_bytes())?,
        BTreeMap::from([
            ("adapter_inner_diameter_saw".into(), 43.5),
            ("adapter_inner_diameter_vacuum".into(), 45.1)
        ])
    );
    assert_eq!(
        accept(B.as_bytes(), C.as_bytes())?,
        BTreeMap::from([
            ("adapter_inner_diameter_saw".into(), 37.16),
            ("epsilon".into(), 0.025)
        ])
    );
    assert_eq!(accept(C.as_bytes(), B.as_bytes())?["epsilon"], 0.015);
    Ok(())
}

#[test]
fn keeps_intentional_numeric_spelling_changes() -> Result<()> {
    let new = A
        .replace("= 43;", "= +4.3000e1;")
        .replace("= 35;", "= 36.5000;")
        .replace("= 0.015;", "= .025;");
    let changes = accept(A.as_bytes(), new.as_bytes())?;
    assert_eq!(changes.len(), 3);
    assert_eq!(changes["adapter_inner_diameter_saw"], 43.);
    assert_eq!(changes["vacuum_side_adapter_length"], 36.5);
    assert_eq!(changes["epsilon"], 0.025);
    assert_eq!(
        read(new.as_bytes())?.bindings["adapter_total_length"].value,
        Some(58.5)
    );
    Ok(())
}

#[test]
fn untouched_anchors_cover_comments_roles_operations_and_formulas() {
    for change in [
        B.replace("Adapter for", "Mount for"),
        B.replace('\n', "\r\n"),
        B.replace("43.5;", " 43.5;"),
        B.replace("43.5;", "43.5/*mm*/;"),
        B.replace("43.5;", "43+0.5;"),
        B.replace("43.5;", "1e999;"),
        B.replace("difference()", "union()"),
        B.replace("center = false", "center = true"),
        B.replace("(2 * min_wall_thickness)", "(min_wall_thickness * 2)"),
        B.replace("min_wall_thickness = 2;", "min_wall_thickness = 0;"),
        B.replace("epsilon = 0.015;", "epsilon = -0.1;"),
        B.replace("smoothness = 200;", "smoothness = 2;"),
        B.replace("adapter_inner_diameter_saw", "different_name"),
        format!("{B}\nstepped_adapter_no_overhang();"),
        format!("use <other.scad>\n{B}"),
    ] {
        assert_ne!(change, B);
        assert!(accept(A.as_bytes(), change.as_bytes()).is_err());
    }
}

#[test]
#[ignore = "requires the collected Scanse bracket and shelf sources"]
fn accepts_signed_vector_tokens_but_rejects_pattern_and_module_rewrites() -> Result<()> {
    let base = PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
        .join("holdout/sources");
    let bytes = load(&base.join("scanse-sweep-actobotics-bracket/ScanseToActobotics.scad"))?;
    let bracket = std::str::from_utf8(&bytes)?;
    let edited = bracket
        .replace("[9.779, 0, 0]", "[9.779, -0.01, 0]")
        .replace("[20.1, 20.1, 3.2]", "[20.1, 20.400, 3.2]");
    let edits = accept(&bytes, edited.as_bytes())?;
    assert_eq!(edits["group_0_translate_1_y"], -0.01);
    assert_eq!(edits["group_0_screw_plate_dimensions_y"], 20.4);
    assert!(accept(&bytes, edited.replace("45:90:315", "45:45:315").as_bytes()).is_err());
    let bytes = load(&base.join("under-desk-shelf/Shelf.scad"))?;
    let source = std::str::from_utf8(&bytes)?;
    let edited = source.replace("size_y = 105;", "size_y = +1.060E2;");
    assert_eq!(accept(&bytes, edited.as_bytes())?["size_y"], 106.);
    assert!(
        accept(
            &bytes,
            edited
                .replace("ventHole(radius, area_depth)", "ventHole(1,area_depth)")
                .as_bytes()
        )
        .is_err()
    );
    Ok(())
}
