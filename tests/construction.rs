//! Published CAD inputs and revisions exercise the generated target. Only
//! the complete regenerated template may return edits to the source driver map.
use anyhow::{Context, Result};
use redwood_cad::{
    construction, fusion, load,
    scad_source::{self, Csg},
};
use serde_json::Value;
use std::{collections::BTreeMap, path::PathBuf};

fn project(path: &str) -> Result<Vec<u8>> {
    let root = PathBuf::from(std::env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?);
    load(&root.join("corpus").join(path))
}

// Input identifiers change when generated source is independently parsed.
// Compare the full ordered operations and all resulting numerical values.
fn geometry(model: &Csg) -> Result<Value> {
    fn ignore_names(x: &mut Value) {
        match x {
            Value::Object(m) => {
                m.remove("binding");
                m.values_mut().for_each(ignore_names);
            }
            Value::Array(a) => a.iter_mut().for_each(ignore_names),
            _ => {}
        }
    }
    let mut v = serde_json::to_value(&model.root)?;
    ignore_names(&mut v);
    Ok(v)
}

#[test]
fn published_hose_diameters_drive_shared_affine_formulas() -> Result<()> {
    let a = scad_source::affine(include_bytes!("fixtures/hose/before.scad"))?;
    let b = scad_source::affine(include_bytes!("fixtures/hose/mid.scad"))?;
    assert!(construction::openscad(&a.csg).is_err());
    let program = construction::openscad_bound(&a)?;
    assert!(program.contains("d = rw_adapter_inner_diameter_saw"));
    assert!(program.contains("$fn = 200"));
    assert!(construction::edits_bound(&a, &program)?.is_empty());
    assert_eq!(
        geometry(&a.csg)?,
        geometry(&scad_source::compile(program.as_bytes())?)?
    );
    let edited = program
        .replace(
            "rw_adapter_inner_diameter_saw = 43;",
            "rw_adapter_inner_diameter_saw = 43.5;",
        )
        .replace(
            "rw_adapter_inner_diameter_vacuum = 44.4;",
            "rw_adapter_inner_diameter_vacuum = 45.1;",
        );
    let changes = construction::edits_bound(&a, &edited)?;
    assert_eq!(
        changes,
        BTreeMap::from([
            ("adapter_inner_diameter_saw".into(), 43.5),
            ("adapter_inner_diameter_vacuum".into(), 45.1)
        ])
    );
    assert_eq!(
        geometry(&b.csg)?,
        geometry(&scad_source::compile(edited.as_bytes())?)?
    );
    assert!(construction::edits_bound(&b, &edited).is_err());
    assert!(
        construction::edits_bound(
            &a,
            &program.replace("rw_min_wall_thickness = 2;", "rw_min_wall_thickness = 0;")
        )
        .is_err()
    );
    assert!(construction::edits_bound(&a, &program.replace("$fn = 200", "$fn = 100")).is_err());
    let mut stale = a.clone();
    stale.formulas.values_mut().next().unwrap().constant += 1.;
    assert!(construction::openscad_bound(&stale).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected GitHub projects"]
fn real_prefix_has_one_reversible_driver_and_no_editable_geometry() -> Result<()> {
    let mut h = fusion::lift(&project("picotty/Enclosure Cad/PICOTTY-ENCLOSURE.f3d")?)?;
    let p = fusion::csg_prefix(&h)?;
    let text = construction::openscad(&p.model)?;
    assert_eq!(text.lines().filter(|s| s.starts_with("rw_")).count(), 1);
    assert_eq!(
        geometry(&p.model)?,
        geometry(&scad_source::compile(text.as_bytes())?)?
    );
    let assignment = "rw_d35 = 88;";
    assert!(text.contains(assignment));
    assert!(construction::edits(&p.model, &text)?.is_empty());
    for replace in [
        "rw_d14 = 88;",
        "rw_d35 = 0;",
        "rw_d35 = -1;",
        "rw_d35 = 1e999;",
        "rw_d35 = 88+1;",
        "rw_d35 = 88;\nrw_d35 = 20;",
    ] {
        assert!(construction::edits(&p.model, &text.replace(assignment, replace)).is_err());
    }
    assert!(construction::edits(&p.model, &text.replace("union()", "difference()")).is_err());
    let edited = text.replace(assignment, "rw_d35 = 86.5;");
    let changes = construction::edits(&p.model, &edited)?;
    assert_eq!(changes, BTreeMap::from([("d35".into(), 86.5)]));
    let last = p.sweeps.last().unwrap();
    h.set_depth(last, changes[&p.editable_driver])?;
    let new = fusion::csg_prefix(&h)?;
    assert_eq!(
        geometry(&new.model)?,
        geometry(&scad_source::compile(edited.as_bytes())?)?
    );
    assert!(construction::edits(&new.model, &edited).is_err());
    for feature in h.csg_features() {
        let model = fusion::csg(&h, &feature)?;
        let program = construction::openscad(&model)?;
        assert!(construction::edits(&model, &program)?.is_empty());
        if matches!(feature.as_str(), "Extrude55" | "Extrude56") {
            assert!(program.contains("256 inscribed chords"));
            assert!(program.contains("$fn = 256"));
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected GitHub projects"]
fn prusa_taper_and_nested_rotations_keep_their_order() -> Result<()> {
    let p = scad_source::compile(&project("prusa/Printed-Parts/SCAD/print-fan-support.scad")?)?;
    let text = construction::openscad(&p)?;
    assert!(text.contains("$fn = 6"));
    assert!(text.contains("r2 = rw_main_cylinder_5_r2"));
    assert_eq!(
        geometry(&p)?,
        geometry(&scad_source::compile(text.as_bytes())?)?
    );
    assert!(construction::edits(&p, &text)?.is_empty());
    Ok(())
}
