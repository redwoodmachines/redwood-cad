//! Run against an explicit directory containing the two disclosed FCStd inputs.
//! Mutants stay in memory and are never opened by a host.
use super::{Pattern, recover};
use anyhow::Result;
use std::{
    io::{Cursor, Read, Write},
    path::PathBuf,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

fn original(copy: bool) -> Vec<u8> {
    let dir =
        PathBuf::from(std::env::var_os("MCAD_PLATE_FIXTURES").expect("set MCAD_PLATE_FIXTURES"));
    std::fs::read(dir.join(if copy {
        "mount_plate_copy.FCStd"
    } else {
        "mount_plate.FCStd"
    }))
    .unwrap()
}

fn change(source: &[u8], file: &str, edit: impl FnOnce(String) -> String) -> Result<Vec<u8>> {
    let mut zip = ZipArchive::new(Cursor::new(source))?;
    let mut old = String::new();
    zip.by_name(file)?.read_to_string(&mut old)?;
    let updated = edit(old.clone());
    assert_ne!(updated, old, "test must mutate a real record");
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    for i in 0..zip.len() {
        let member = zip.by_index(i)?;
        if member.name()? == file {
            out.start_file(file, SimpleFileOptions::default())?;
            out.write_all(updated.as_bytes())?;
        } else {
            out.raw_copy_file(member)?;
        }
    }
    Ok(out.finish()?.into_inner())
}

fn reject(file: &str, expected: &str, edit: impl FnOnce(String) -> String) {
    let bytes = change(&original(false), file, edit).unwrap();
    let err = recover(&bytes).unwrap_err();
    assert!(
        format!("{err:#}").contains(expected),
        "expected {expected}, got {err:#}"
    );
}

fn after(data: String, start: &str, old: &str, new: &str) -> String {
    let i = data.find(start).unwrap();
    format!("{}{}", &data[..i], data[i..].replacen(old, new, 1))
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn real_profiles() -> Result<()> {
    let mut a = recover(&original(false))?;
    let mut b = recover(&original(true))?;
    assert_eq!(a.len(), 1);
    assert_eq!(b.len(), 1);
    assert_eq!(a[0].guides.len(), 1);
    assert_eq!(b[0].guides.len(), 1);
    assert!(!a[0].guides[0].linked);
    assert!(b[0].guides[0].linked);
    assert_eq!(
        a[0].guides[0].endpoints,
        [[-29.5, 36., 0.], [-29.5, -36., 0.]]
    );
    assert_eq!(a[0].guides[0].endpoints, b[0].guides[0].endpoints);
    for p in [&a[0], &b[0]] {
        assert_eq!(p.body, "Body");
        assert_eq!(p.through_owner.geometry_ids, [12, 13, 14, 15]);
        assert_eq!(p.counterbore_owner.geometry_ids, [5, 8, 6, 7]);
        assert_eq!(p.through_owner.equal_constraints, [26, 27, 28]);
        assert_eq!(p.counterbore_owner.equal_constraints, [4, 5, 6]);
        assert_eq!(p.through_owner.diameter_constraint, 29);
        assert_eq!(p.counterbore_owner.diameter_constraint, 7);
        assert_eq!(
            p.centers,
            [
                [-20.4, -25.4, 0.],
                [-20.4, 25.4, 0.],
                [30.4, -25.4, 0.],
                [30.4, 25.4, 0.]
            ]
        );
        assert_eq!(p.axis, [0., 0., 1.]);
        assert_eq!(
            (
                p.through_mm,
                p.counterbore_mm,
                p.depth_mm,
                p.thickness,
                p.safe_radius_mm
            ),
            (6.858, 12., 7., 12.7, 9.05)
        );
        assert_eq!(p.through, "VarSet.base_mount_hole_diameter");
        assert_eq!(p.counterbore, "VarSet.base_mount_hole_countersink_diameter");
        assert_eq!(p.depth, "VarSet.base_mount_hole_countersink_depth");
        let mut v = serde_json::to_value(p)?;
        assert_eq!(serde_json::from_value::<Pattern>(v.clone())?, *p);
        v["admin"] = true.into();
        assert!(serde_json::from_value::<Pattern>(v).is_err());
    }
    assert_ne!(
        a[0].counterbore_owner.support_ref,
        b[0].counterbore_owner.support_ref
    );
    for x in [&mut a[0], &mut b[0]] {
        x.counterbore_owner.support_ref.clear();
        x.through_owner.support_ref.clear();
        x.guides.clear();
    }
    assert_eq!(a, b);
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn renamed_controls_keep_geometric_roles() -> Result<()> {
    let bytes = change(&original(false), "Document.xml", |x| {
        x.replace("base_mount_hole_diameter", "drilling_size")
            .replace("base_mount_hole_countersink_diameter", "cap_size")
            .replace("base_mount_hole_countersink_depth", "z_limit")
            .replace("&lt;&lt;Param&gt;&gt;.", "VarSet.")
    })?;
    let p = &recover(&bytes)?[0];
    assert_eq!(
        (&*p.through, &*p.counterbore, &*p.depth),
        ("VarSet.drilling_size", "VarSet.cap_size", "VarSet.z_limit")
    );
    Ok(())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_stale_authoritative_shape() {
    reject("Document.xml", "terminal shape", |x| {
        x.replace("6.8579999999999997", "7.1000000000000000")
            .replace("3.4289999999999998", "3.5500000000000000")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_disconnected_equal_graph() {
    reject("Document.xml", "unbound circle diameter", |x| {
        x
        .replace("First=\"11\" FirstPos=\"0\" Second=\"13\" SecondPos=\"0\" Third=\"-2000\" ThirdPos=\"0\" ElementIds=\"11 13 -2000\"",
            "First=\"11\" FirstPos=\"0\" Second=\"10\" SecondPos=\"0\" Third=\"-2000\" ThirdPos=\"0\" ElementIds=\"11 10 -2000\"")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_inactive_driver() {
    reject("Document.xml", "active driving diameter", |x| {
        after(
            x,
            "<Constrain Name=\"\" Type=\"18\" Value=\"6.857",
            "IsActive=\"1\"",
            "IsActive=\"0\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_reference_constraint() {
    reject("Document.xml", "active driving diameter", |x| {
        after(
            x,
            "<Constrain Name=\"\" Type=\"18\" Value=\"6.857",
            "IsDriving=\"1\"",
            "IsDriving=\"0\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_mismatched_solver_indices() {
    reject("Document.xml", "divergent constraint elements", |x| {
        after(
            x,
            "<Object name=\"Sketch003\"",
            "ElementIds=\"10 5 -2000\"",
            "ElementIds=\"10 6 -2000\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_detached_anchor() {
    reject("Document.xml", "detached center anchor", |x| {
        after(
            x,
            "<Object name=\"Sketch003\"",
            "StartX=\"-20.3999999999999986\"",
            "StartX=\"-20.5\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_uncommitted_geometry() {
    reject("Document.xml", "clean recompute", |x| {
        x.replace(
            "name=\"Sketch003\" id=",
            "name=\"Sketch003\" Touched=\"1\" id=",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_shared_driver() {
    reject("Document.xml", "shared length", |x| {
        x.replace(
            "Param&gt;&gt;.base_mount_hole_offset",
            "Param&gt;&gt;.base_mount_hole_diameter",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_unwritable_variable() {
    reject("Document.xml", "writable length", |x| {
        after(
            x,
            "<Property name=\"base_mount_hole_diameter\"",
            "ro=\"0\"",
            "ro=\"1\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_formula_control() {
    reject("Document.xml", "literal property", |x| {
        x.replace(
            "Param&gt;&gt;.base_mount_hole_diameter",
            "Param&gt;&gt;.base_mount_hole_diameter * 1.0",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_wrong_depth_mode() {
    reject("Document.xml", "no supported counterbore", |x| {
        after(
            x,
            "<Object name=\"Pocket002\"",
            "name=\"Type\" type=\"App::PropertyEnumeration\">\n                    <Integer value=\"1\"",
            "name=\"Type\" type=\"App::PropertyEnumeration\">\n                    <Integer value=\"0\"",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_unbound_reference() {
    reject("Document.xml", "stale Edge23", |x| {
        x.replace("Edge22", "Edge23")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_stale_element_map() {
    reject("Pocket002.Shape.Map.txt", "stale Edge22", |x| {
        x.replace("$#9b:c.8 0", "$#9b:f.8 0")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_substituted_geometry_owner() {
    reject("Document.xml", "mismatched source sketch geometry", |x| {
        after(x,"<Object name=\"Sketch003\"","type=\"Part::GeomCircle\" id=\"12\"","type=\"Part::GeomCircle\" id=\"27\"")
        .replacen("id=\"27\" migrated=\"1\">\n                            <GeoExtensions count=\"1\">\n                                <GeoExtension type=\"Sketcher::SketchGeometryExtension\" id=\"12\"","id=\"27\" migrated=\"1\">\n                            <GeoExtensions count=\"1\">\n                                <GeoExtension type=\"Sketcher::SketchGeometryExtension\" id=\"27\"",1)
    });
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_corrupt_analytic_wall_at_each_saved_stage() {
    for (file, reason) in [
        ("Body.Shape.brp", "terminal shape"),
        ("Chamfer.Shape.brp", "owning tip"),
        ("Pocket003.Shape.brp", "blind feature"),
        ("Pocket002.Shape.brp", "inward cylindrical wall"),
    ] {
        reject(file, reason, |x| {
            after(x, "Surfaces ", "3.42899999999999983", "3.43000000000000000")
        });
    }
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_corrupt_ring_even_with_unmodified_wall() {
    reject("Body.Shape.brp", "detached circular trim", |x| {
        after(x, "Curves ", "3.42899999999999983", "3.43000000000000000")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_unowned_control() {
    reject("Document.xml", "control outside active body", |x| {
        after(
            x,
            "<Object name=\"Body\"",
            "<Link value=\"VarSet\"/>",
            "<Link value=\"Origin\"/>",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_map_describing_another_face() {
    reject("Pocket001.Shape.Map.txt", "stale Face8", |x| {
        x.replace("$#816:a.a 0", "$#816:b.a 0")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_reversed_pocket() {
    reject("Document.xml", "unsupported pocket flag Reversed", |x| {
        after(
            x,
            "<Object name=\"Pocket003\"",
            "<Property name=\"Reversed\" type=\"App::PropertyBool\">\n                    <Bool value=\"false\"",
            "<Property name=\"Reversed\" type=\"App::PropertyBool\">\n                    <Bool value=\"true\"",
        )
    });
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_fake_dep_sources() {
    reject("Document.xml", "unexpected dependencies", |x| {
        after(
            x,
            "<ObjectDeps Name=\"Sketch003\"",
            "<Dep Name=\"VarSet\"/>",
            "<Dep Name=\"Body001\"/>",
        )
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_detached_guide() {
    reject(
        "Document.xml",
        "guide and construction endpoints disagree",
        |x| {
            after(
                x,
                "<Object name=\"Sketch003\"",
                "EndY=\"36.0000000000000000\"",
                "EndY=\"35.9000000000000000\"",
            )
        },
    );
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_saved_guide_falsely_marked_live() {
    reject("Document.xml", "missing live attachment", |x| {
        x.replace("flags=\"8\" migrated=", "flags=\"0\" migrated=")
            .replace("Flags=\"8\"/>", "Flags=\"0\"/>")
    });
}
#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn rejects_flagged_external_hole() {
    reject("Document.xml", "detached external geometry", |x| {
        after(
            x,
            "<Geometry type=\"Part::GeomCircle\" id=\"1\" ref=\"Pocket002.",
            "Flags=\"0\"",
            "Flags=\"8\"",
        )
    });
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn renamed_owners_and_shape_members_keep_geometry() -> Result<()> {
    // Rename the internal model identifiers and member names consistently.
    // Keep type names and topology maps intact. This is a reader-only mutation.
    let rename = |s: &str| {
        s.replace("VarSet", "Dims")
            .replace("App::Dims", "App::VarSet")
            .replace("Body", "Workpiece")
            .replace("PartDesign::Workpiece", "PartDesign::Body")
            .replace("Pocket001", "Stock")
            .replace("Pocket002", "Drill")
            .replace("Pocket003", "Seat")
            .replace("Sketch003", "HoleProfile")
            .replace("Sketch004", "StepProfile")
            .replace("Chamfer", "Finish")
            .replace("PartDesign::Finish", "PartDesign::Chamfer")
    };
    let source = original(false);
    let expected = &recover(&source)?[0];
    let mut zip = ZipArchive::new(Cursor::new(&source))?;
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    for i in 0..zip.len() {
        let mut member = zip.by_index(i)?;
        let name = rename(&member.name()?);
        if name == "Document.xml" {
            let mut xml = String::new();
            member.read_to_string(&mut xml)?;
            out.start_file(name, SimpleFileOptions::default())?;
            out.write_all(rename(&xml).as_bytes())?;
        } else {
            out.raw_copy_file_rename(member, name)?;
        }
    }
    let bytes = out.finish()?.into_inner();
    let p = &recover(&bytes)?[0];
    assert_eq!(p.body, "Workpiece");
    assert_eq!(p.through_owner.feature, "Drill");
    assert_eq!(p.counterbore_owner.feature, "Seat");
    assert_eq!(p.through_owner.sketch, "HoleProfile");
    assert_eq!(p.counterbore_owner.sketch, "StepProfile");
    assert_eq!(p.through, "Dims.base_mount_hole_diameter");
    assert_eq!(p.centers, expected.centers);
    assert_eq!(p.thickness, expected.thickness);
    assert_eq!(p.safe_radius_mm, expected.safe_radius_mm);
    assert_eq!(
        p.references,
        expected
            .references
            .iter()
            .map(|s| rename(s))
            .collect::<Vec<_>>()
    );
    Ok(())
}
