//! Offline compiler tests on two authored revisions of the same motor.
//! No FreeCAD or OpenSCAD process is launched here.
use super::*;
use std::{fs, path::PathBuf};

fn source(key: &str) -> Result<Vec<u8>> {
    let root = std::env::var_os("MCAD_MOTOR_FIXTURES").context("set MCAD_MOTOR_FIXTURES")?;
    Ok(fs::read(
        PathBuf::from(root).join(key).join("BE4108.FCStd"),
    )?)
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES with the two disclosed snapshots"]
fn scoped_stock_units_and_native_bindings() -> Result<()> {
    for (revision, features, omitted, literals, formulas, bodies, controls) in [
        ("motor-31cd107", 89, 19, 26, 34, 4, 3),
        ("motor-de2210f", 114, 18, 31, 43, 6, 2),
    ] {
        let bytes = source(revision)?;
        let (mut p, working) = initial("motor", &bytes, None)?;
        assert_eq!(p.source_sha256, digest(&bytes));
        assert_ne!(p.source_sha256, p.working_sha256);
        assert_eq!(p.working_sha256, digest(&working));
        assert_eq!(p.working_sha256, p.scope.derivative_sha256);
        assert_eq!(p.scope.retained_objects.len(), features);
        assert_eq!(p.scope.excluded_objects.len(), omitted);
        assert_eq!(p.graph.objects.len(), features);
        assert_eq!(p.graph.cells.len(), literals);
        assert_eq!(p.graph.formulas.len(), formulas);
        assert_eq!(p.stock.len(), bodies);
        assert_eq!(p.drivers.len(), controls);
        assert_eq!(p.drivers.contains_key("Spreadsheet_B24"), controls == 3);
        assert_eq!(p.drivers["Spreadsheet_B25"].unit, "mm");
        assert_eq!(p.drivers["Spreadsheet_B26"].unit, "deg");
        assert_eq!(p.bindings["Spreadsheet_B25"].target, "Hole001.Depth");
        assert_eq!(
            p.bindings["Spreadsheet_B26"].target,
            "Sketch015.Constraints[18]"
        );
        let view = p.openscad()?;
        assert_eq!(
            view.lines()
                .filter(|s| s.starts_with("%mcad_part_"))
                .count(),
            bodies - 1
        );
        assert_eq!(
            view.lines().filter(|s| s.starts_with("mcad_part_")).count(),
            1
        );
        assert!(!view.contains("import("));
        assert!(!view.contains("include <"));
        assert!(!view.contains("TechDraw"));
        assert!(!view.contains(".svg"));
        assert!(guard::inspect_working_copy(&bytes, &p.scope).is_err());
        p.drivers.get_mut("Spreadsheet_B26").unwrap().value = 135.15;
        p.drivers.get_mut("Spreadsheet_B25").unwrap().value = 7.2;
        let edited = p.openscad()?;
        assert!(edited.contains("rw_Spreadsheet_B25 = 7.2;"));
        assert!(edited.contains("rw_Spreadsheet_B26 = 135.15;"));
        p.drivers.get_mut("Spreadsheet_B26").unwrap().unit = "mm".to_owned();
        assert!(p.openscad().is_err());
        p.drivers.get_mut("Spreadsheet_B26").unwrap().unit = "deg".to_owned();
        p.drivers.get_mut("Spreadsheet_B26").unwrap().value = 90.;
        assert!(p.openscad().is_err());
    }
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES with the two disclosed snapshots"]
fn reject_foreign_working_copy_and_unrequested_changes() -> Result<()> {
    let (p, _) = initial("motor", &source("motor-31cd107")?, None)?;
    let foreign = guard::isolate(&source("motor-de2210f")?)?;
    assert!(guard::inspect_working_copy(&foreign.bytes, &p.scope).is_err());
    let reject = |mutate: fn(&mut Program)| {
        let mut foreign = p.clone();
        mutate(&mut foreign);
        assert!(transition::validate_overlay(&p, &foreign).is_err());
    };
    reject(|q| q.graph.uid.clear());
    reject(|q| q.protected_metadata.clear());
    reject(|q| q.graph.cells.get_mut("Spreadsheet.B8").unwrap().value += 0.25);
    reject(|q| q.graph.aliases.clear());
    reject(|q| q.pattern.diameter_mm = q.pattern.profile_mm);
    reject(|q| q.pattern.centers_mm[3][0] += 0.002);
    reject(|q| q.pattern.orientation_deg += 0.1);
    reject(|q| q.pattern.layers.clear());
    reject(|q| q.drivers.get_mut("Spreadsheet_B25").unwrap().value = 7.2);
    reject(|q| q.bindings.get_mut("Spreadsheet_B25").unwrap().owner = "Other".into());
    reject(|q| q.stock[0].transform[0][3] += 1.);
    reject(|q| {
        q.stock.pop();
    });
    Ok(())
}
