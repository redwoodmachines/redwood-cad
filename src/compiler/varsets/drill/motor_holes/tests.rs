//! Only the two disclosed training inputs. Mutants remain in memory and are
//! never opened by a CAD host.
use super::*;
use std::{io::Write, path::PathBuf};
use zip::{ZipWriter, write::SimpleFileOptions};

const DOC: &str = "Document.xml";
fn source(second: bool) -> Vec<u8> {
    let root =
        PathBuf::from(std::env::var_os("MCAD_MOTOR_FIXTURES").expect("set MCAD_MOTOR_FIXTURES"));
    let directory = if second {
        "motor-de2210f"
    } else {
        "motor-31cd107"
    };
    std::fs::read(root.join(directory).join("BE4108.FCStd")).unwrap()
}
fn change(src: &[u8], file: &str, edit: impl FnOnce(String) -> String) -> Result<Vec<u8>> {
    let mut zip = ZipArchive::new(Cursor::new(src))?;
    let mut old = String::new();
    zip.by_name(file)?.read_to_string(&mut old)?;
    let next = edit(old.clone());
    assert_ne!(old, next, "mutation must target a real source record");
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    for i in 0..zip.len() {
        let member = zip.by_index(i)?;
        if member.name()? == file {
            out.start_file(file, SimpleFileOptions::default())?;
            out.write_all(next.as_bytes())?;
        } else {
            out.raw_copy_file(member)?;
        }
    }
    Ok(out.finish()?.into_inner())
}
fn after(x: String, start: &str, old: &str, new: &str) -> String {
    let k = x.find(start).unwrap();
    format!("{}{}", &x[..k], x[k..].replacen(old, new, 1))
}
fn reject(file: &str, reason: &str, edit: impl FnOnce(String) -> String) {
    let raw = change(&source(false), file, edit).unwrap();
    let err = recover(&raw).unwrap_err();
    assert!(
        format!("{err:#}").contains(reason),
        "expected {reason}, got {err:#}"
    );
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn distinguishes_native_control_and_literal() -> Result<()> {
    let a = recover(&source(false))?;
    let b = recover(&source(true))?;
    assert_eq!(a.radial.as_ref().unwrap().cell, "B24");
    assert!(b.radial.is_none());
    assert!(b.positions(12.51, 135.).is_err());
    assert!(b.pairs.iter().all(|p| p.source.is_none()));
    assert_eq!(
        a.pairs
            .iter()
            .flat_map(|p| p.source.iter())
            .map(|s| s.cell.as_str())
            .collect::<Vec<_>>(),
        ["B22", "B24", "B23"]
    );
    for x in [&a, &b] {
        assert_eq!(x.centers_mm.len(), 6);
        assert_eq!(x.radial_pair, [3, 1]);
        assert_eq!((x.profile_mm, x.diameter_mm), (2.7, 2.9));
        assert_eq!((x.nominal_depth_mm, x.point_angle_deg), (7., 118.));
        assert!(close(x.apex_depth_mm, 7.87124789759));
        assert_eq!(x.depth.cell, "B25");
        assert_eq!(x.angle.cell, "B26");
        assert_eq!(x.profile_constraint, 0);
        assert_eq!(x.angle_constraint, 18);
        assert_eq!(x.geometry_ids, [1, 2, 3, 4, 5, 6]);
        assert_eq!(x.guide_ids, [7, 8]);
        assert_eq!(x.equality_constraints, [7, 8, 9, 10, 11]);
        assert_eq!(x.centers_mm, a.centers_mm);
        assert!(
            x.positions(12.5, 135.)?
                .into_iter()
                .zip(&x.centers_mm)
                .all(|(p, q)| same(p, *q))
        );
        assert_eq!(
            serde_json::from_slice::<Pattern>(&serde_json::to_vec(x)?)?,
            *x
        );
    }
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn dormant_sheet_value_never_promoted() -> Result<()> {
    let b = source(true);
    let mutant = change(&b, DOC, |x| {
        x.replace(
            "content=\"=12.5 mm\" alias=\"Hole2D\"",
            "content=\"=17 mm\" alias=\"Hole2D\"",
        )
    })?;
    assert_eq!(recover(&mutant)?, recover(&b)?);
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn no_alias_or_owner_name_assumptions() -> Result<()> {
    let altered = change(&source(false), DOC, |x| {
        x.replace("Hole2D", "RadialSpacing")
            .replace("HoleDepth", "Travel")
            .replace("HolesAngle", "GuideDirection")
            .replace("&lt;&lt;Params&gt;&gt;.", "SheetA.")
            .replace("\"Spreadsheet\"", "\"SheetA\"")
    })?;
    let x = recover(&altered)?;
    assert_eq!(x.depth.sheet, "SheetA");
    assert_eq!(x.radial.unwrap().alias, "RadialSpacing");
    assert_eq!(x.depth.alias, "Travel");
    assert_eq!(x.angle.alias, "GuideDirection");
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn geometric_edit_envelope_and_parent_frame() -> Result<()> {
    let x = recover(&source(false))?;
    let (dr, da, dd) = (x.radial_margin_mm, x.angle_margin_deg, x.depth_margin_mm);
    assert!(dr > 0.05 && da > 0.2 && dd > 0.25);
    x.validate_edit(12.55, 135.2, 7.25)?;
    x.validate_edit(12.5 + dr, 135., 7. + dd)?;
    x.validate_edit(12.5, 135. - da, 7. - dd)?;
    for (r, a, d) in [
        (12.5 + dr, 135. + da, 7.),
        (12.5, 135., 7. + dd + 0.001),
        (f64::NAN, 135., 7.),
        (12.5, f64::INFINITY, 7.),
        (12.5, 135., f64::NAN),
    ] {
        assert!(x.validate_edit(r, a, d).is_err());
    }
    let [tx, ty, tz, qx, qy, qz, qw] = x.container_placement;
    assert_eq!([tx, ty, tz, qx, qy], [0.; 5]);
    let (c, s) = (1. - 2. * qz * qz, 2. * qw * qz);
    let p = x.positions(12.55, 135.2)?;
    let expected: [(f64, f64); 6] = [
        (8., -105.2),
        (12.55, 74.8),
        (8., 74.8),
        (12.55, -105.2),
        (9.5, -15.2),
        (9.5, 164.8),
    ];
    for ([x, y, z], (r, deg)) in p.into_iter().zip(expected) {
        let a = deg.to_radians();
        assert!(same(
            [c * x - s * y, s * x + c * y, z],
            [r * a.cos(), r * a.sin(), 0.]
        ));
    }
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_shared_depth() {
    reject(DOC, "sheet control is shared", |x| {
        x.replace(".BaseBottomThickness", ".HoleDepth")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_stale_distance() {
    reject(DOC, "sheet and solved feature disagree", |x| {
        x.replace("=12.5 mm\" alias=\"Hole2D", "=12.51 mm\" alias=\"Hole2D")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_stale_depth_with_consistent_sheet_and_feature() {
    reject(DOC, "drilling tool", |x| {
        after(
            x.replace("=7 mm\" alias=\"HoleDepth", "=7.1 mm\" alias=\"HoleDepth"),
            "<Object name=\"Hole001\"",
            "value=\"7.0000000000000000\"",
            "value=\"7.1\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_inactive_orientation() {
    reject(DOC, "inactive or reference", |x| {
        after(
            x,
            "<Object name=\"Sketch015\"",
            "IsActive=\"1\"",
            "IsActive=\"0\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_wrong_origin() {
    reject(DOC, "broken central symmetry", |x| {
        after(
            x,
            "<Object name=\"Sketch015\"",
            "Third=\"-1\" ThirdPos=\"1\"",
            "Third=\"-1\" ThirdPos=\"2\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_wrong_point_owner() {
    reject(DOC, "detached guide endpoint", |x| {
        after(
            x,
            "<Object name=\"Sketch015\"",
            "First=\"6\" FirstPos=\"2\" Second=\"3\"",
            "First=\"6\" FirstPos=\"2\" Second=\"0\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_conical_convention_change() {
    reject(DOC, "DrillForDepth", |x| {
        after(
            x,
            "<Object name=\"Hole001\"",
            "<Bool value=\"false\"",
            "<Bool value=\"true\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_aliased_formula() {
    reject(DOC, "literal cell alias", |x| {
        x.replace(".HolesAngle\"", ".HolesAngle * 1\"")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_corrupted_support_map() {
    reject("Hole.Shape.Map.txt", "stale Face7", |x| {
        x.replace("$#d77:26.b 0", "$#d77:27.b 0")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_corrupted_tool() {
    reject("Hole001.AddSubShape.brp", "drilling tool", |x| {
        after(x, "Surfaces ", "1.44999999999999996", "1.46")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_corrupted_profile() {
    reject("Sketch015.Shape.brp", "sketch wire", |x| {
        after(x, "Curves ", "1.35000000000000009", "1.36")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_stale_tip_and_body() {
    for file in ["Hole001.Shape.brp", "Body001.Shape.brp"] {
        reject(file, "terminal", |x| {
            after(x, "Surfaces ", "1.44999999999999996", "1.46")
                .replace("1.44999999999999996", "1.46")
        });
    }
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_secondary_coordinate_reference() {
    reject(DOC, "coordinate-based secondary consumer", |x| {
        x.replacen(
            "Params&gt;&gt;.BaseBottomThickness",
            "Params&gt;&gt;.B25",
            1,
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_absolute_secondary_reference() {
    reject(DOC, "literal cell alias", |x| {
        x.replacen(
            "Params&gt;&gt;.BaseBottomThickness",
            "Params&gt;&gt;.$B$25",
            1,
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_consumer_of_derived_hole_depth() {
    reject(DOC, "wrong feature type", |x| {
        x.replacen(
            "&lt;&lt;Params&gt;&gt;.BaseBottomThickness",
            "Hole001.Depth",
            1,
        )
    });
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn verifies_cut_volume_against_native_stock_difference() -> Result<()> {
    let p = recover(&source(false))?;
    let q = recover(&source(true))?;
    assert_eq!(p.layers, q.layers);
    let [base, boss] = p.layers.as_slice() else {
        anyhow::bail!("expected two local axial bands")
    };
    assert!(
        base.outer_virtual && !base.inner_virtual && !boss.outer_virtual && !boss.inner_virtual
    );
    assert!(
        close(base.z_low, 0.)
            && close(base.z_high, 3.5)
            && close(boss.z_low, 3.5)
            && close(boss.z_high, 8.5)
    );
    assert!(
        close(base.inner_radius_mm, 5.5)
            && close(boss.inner_radius_mm, 5.5)
            && close(boss.outer_radius_mm, 9.25)
    );
    // Independent stock minus saved final body on the two actual models.
    for x in [p, q] {
        let v = x.material_removed_mm3(x.radial_mm, x.orientation_deg, x.nominal_depth_mm)?;
        assert!((v - 205.870180879).abs() < 1e-6);
        assert_eq!(
            x.symmetric_difference_lower_bound_mm3(
                x.radial_mm,
                x.orientation_deg,
                x.nominal_depth_mm
            )?,
            0.
        );
        let more =
            x.material_removed_mm3(x.radial_mm, x.orientation_deg, x.nominal_depth_mm + 0.2)?;
        assert!((more - 209.417644899).abs() < 1e-6);
        assert_eq!(
            x.symmetric_difference_lower_bound_mm3(
                x.radial_mm,
                x.orientation_deg,
                x.nominal_depth_mm + 0.2
            )?,
            0.
        );
    }
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn equal_volume_does_not_hide_spatial_change() -> Result<()> {
    let x = recover(&source(false))?;
    let old = x.material_removed_mm3(12.5, 135., 7.)?;
    for (dr, da) in [
        (0., 0.15),
        (0., -0.15),
        (0.05, 0.),
        (-0.05, 0.),
        (0.05, 0.20),
    ] {
        let (r, a) = (12.5 + dr, 135. + da);
        let volume = x.material_removed_mm3(r, a, 7.)?;
        assert!((volume - old).abs() < 1e-8);
        let bound = x.symmetric_difference_lower_bound_mm3(r, a, 7.)?;
        let new = x.positions(r, a)?;
        let radius = x.diameter_mm * 0.5;
        // Independent form using the ordinary intersection of equal disks.
        let expected = 3.5
            * x.centers_mm
                .iter()
                .zip(&new)
                .map(|(p, q)| {
                    let d = (p[0] - q[0]).hypot(p[1] - q[1]);
                    let common = 2. * radius.powi(2) * (d / (2. * radius)).acos()
                        - 0.5 * d * (4. * radius.powi(2) - d * d).sqrt();
                    2. * (std::f64::consts::PI * radius.powi(2) - common)
                })
                .sum::<f64>();
        assert!(bound > 2. && bound <= expected && expected - bound < 0.0001);
    }
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn layers_recovered_from_stock_stay_fixed_under_allowed_drill_movement() -> Result<()> {
    let raw = source(false);
    let x = recover(&raw)?;
    let mut archive = ZipArchive::new(Cursor::new(raw.as_slice()))?;
    let stock = read(&mut archive, &format!("{}.Shape.brp", x.stock))?;
    let stock = clearance::inspect(&evidence::stock(stock)?)?;
    for (dr, da, dd) in [(0.05, 0.2, 0.25), (-0.05, -0.2, -0.25)] {
        let centers = x.positions(x.radial_mm + dr, x.orientation_deg + da)?;
        let measured = clearance::layers(&stock, &centers, x.diameter_mm, x.apex_depth_mm + dd)?;
        assert_eq!(x.layers, measured);
    }
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD motor sources"]
fn rejects_uncertified_axial_bands_and_clipped_virtual_walls() -> Result<()> {
    let x = recover(&source(false))?;
    let mut incomplete = x.clone();
    incomplete.layers.truncate(1);
    assert!(incomplete.material_removed_mm3(12.5, 135., 7.).is_err());
    let mut virtual_cut = x.clone();
    virtual_cut.layers[0].outer_radius_mm = 12.6;
    assert!(virtual_cut.material_removed_mm3(12.5, 135., 7.).is_err());
    assert!(
        virtual_cut
            .symmetric_difference_lower_bound_mm3(12.5, 135.2, 7.)
            .is_err()
    );
    let mut discontinuous = x;
    discontinuous.layers[1].z_low += 0.1;
    assert!(discontinuous.material_removed_mm3(12.5, 135., 7.).is_err());
    Ok(())
}
