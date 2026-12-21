//! Optional checks on three isolated angle-clamp operations and five real
//! FreeCAD saves. Point MCAD_SWEEP_CASES at their verified case bundle.
use anyhow::{Context, Result, ensure};
use redwood_cad::{digest, freecad_target as fc, scad_source::BoundCsg};
use std::{
    collections::BTreeMap,
    env, fs,
    io::{Cursor, Read, Write},
    path::Path,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

fn file(name: &str) -> Result<Vec<u8>> {
    let root = env::var_os("MCAD_SWEEP_CASES").context("set MCAD_SWEEP_CASES")?;
    let path = Path::new(&root).join(name);
    fs::read(&path).with_context(|| format!("reading {}", path.display()))
}

fn input(id: &str) -> Result<BoundCsg> {
    Ok(serde_json::from_slice(&file(&format!("{id}/bound.json"))?)?)
}

fn native(id: &str) -> Result<Vec<u8>> {
    file(&format!("{id}.FCStd"))
}

// These isolated operation probes use the source digest as their publication scope.
fn proposal(p: &BoundCsg) -> Result<Vec<u8>> {
    Ok(fc::emit_bound_scoped(p, &p.csg.source_sha256)?.0)
}

fn edits(p: &BoundCsg, bytes: &[u8]) -> Result<BTreeMap<String, f64>> {
    fc::edits_bound_scoped(p, &p.csg.source_sha256, bytes)
}

fn changed(src: &[u8], member: &str, modify: impl Fn(&mut Vec<u8>)) -> Result<Vec<u8>> {
    let mut input = ZipArchive::new(Cursor::new(src))?;
    let mut output = ZipWriter::new(Cursor::new(Vec::new()));
    let mut matched = 0;
    for i in 0..input.len() {
        let mut f = input.by_index(i)?;
        if f.name()? != member {
            output.raw_copy_file(f)?;
            continue;
        }
        matched += 1;
        let mut buf = Vec::new();
        f.read_to_end(&mut buf)?;
        let old = digest(&buf);
        modify(&mut buf);
        ensure!(old != digest(&buf), "mutation did not change {member}");
        output.start_file(
            member,
            SimpleFileOptions::default().compression_method(zip::CompressionMethod::Deflated),
        )?;
        output.write_all(&buf)?;
    }
    ensure!(matched == 1);
    Ok(output.finish()?.into_inner())
}
fn xml_edit(src: &[u8], old: &str, new: &str) -> Result<Vec<u8>> {
    changed(src, "Document.xml", |b| {
        *b = std::str::from_utf8(b)
            .unwrap()
            .replacen(old, new, 1)
            .into_bytes()
    })
}
fn verify_negative(p: &BoundCsg, b: &[u8], changes: &[(&str, &str)]) -> Result<()> {
    for &(old, new) in changes {
        let altered = xml_edit(b, old, new)?;
        ensure!(
            edits(p, &altered).is_err(),
            "accepted {old} changed to {new}"
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires the native FreeCAD cases in MCAD_SWEEP_CASES"]
fn ordered_round_saves() -> Result<()> {
    let p = input("round")?;
    for (id, key, value) in [
        ("round/width", "clamp_arm_width", 15.1),
        ("round/height", "clamp_arm_height", 20.25),
        ("round/fillet", "fillet", 2.1),
    ] {
        ensure!(edits(&p, &native(id)?)? == BTreeMap::from([(key.to_owned(), value)]));
    }
    let data = native("round/width")?;
    verify_negative(
        &p,
        &data,
        &[
            ("content=\"=15.1 mm\"", "content=\"=15.2 mm\""),
            ("Pz=\"0.0096305466556061\"", "Pz=\"0.0196305466556061\""),
            (
                "Spreadsheet.rw_dim_0002 * 0.5 - Spreadsheet.rw_dim_0003",
                "Spreadsheet.rw_dim_0002 * 0.4 - Spreadsheet.rw_dim_0003",
            ),
            (
                "<Link value=\"RwRegularPolygon0001\"/>",
                "<Link value=\"RwRegularPolygon0002\"/>",
            ),
            ("<Integer value=\"64\"/>", "<Integer value=\"63\"/>"),
        ],
    )?;
    Ok(())
}
#[test]
#[ignore = "requires the native FreeCAD cases in MCAD_SWEEP_CASES"]
fn protected_gear() -> Result<()> {
    let p = input("gear")?;
    let data = native("gear/height")?;
    ensure!(
        edits(&p, &data)? == BTreeMap::from([("section_linear_extrude_1_height".to_owned(), 20.)])
    );
    verify_negative(
        &p,
        &data,
        &[
            ("content=\"=20 mm\"", "content=\"=20.1 mm\""),
            (
                "<Float value=\"20.0000000000000000\"/>",
                "<Float value=\"20.0100000000000000\"/>",
            ),
            (
                "valueZ=\"1.0000000000000000\"",
                "valueZ=\"-1.0000000000000000\"",
            ),
            (
                "<VectorList file=\"Nodes\"/>",
                "<VectorList file=\"RwPolygon0001.Shape.brp\"/>",
            ),
            (
                "path=\"LengthFwd\" expression=\"Spreadsheet.rw_dim_0001\"",
                "path=\"LengthFwd\" expression=\"Spreadsheet.rw_dim_0001 * 1\"",
            ),
        ],
    )?;
    for (bytes, key) in [(&data, "Nodes"), (&proposal(&p)?, "RwPolygon0001.Nodes")] {
        for index in [0, 4, 87, 12387] {
            let edit = changed(bytes, key, |v| v[index] ^= 1)?;
            ensure!(edits(&p, &edit).is_err(), "modified vector member accepted");
        }
    }
    Ok(())
}
#[test]
#[ignore = "requires the native FreeCAD cases in MCAD_SWEEP_CASES"]
fn support_order_and_orientation() -> Result<()> {
    let p = input("arm")?;
    let data = proposal(&p)?;
    verify_negative(
        &p,
        &data,
        &[
            ("content=\"=90mm\"", "content=\"=-90mm\""),
            ("content=\"=90mm\"", "content=\"=0mm\""),
            ("content=\"=20mm\"", "content=\"=3mm\""),
            ("content=\"=2mm\"", "content=\"=8mm\""),
            (
                "Spreadsheet.rw_dim_0002 / (1 mm)",
                "Spreadsheet.rw_dim_0001 / (1 mm)",
            ),
            ("0.4975923633", "0.4975923733"),
            ("; 0; 0);", "; 1; 0);"),
            (
                "<Link value=\"RwPolygon0001\"/>",
                "<Link value=\"RwPolygon0002\"/>",
            ),
        ],
    )?;
    let edited = xml_edit(&data, "content=\"=90mm\"", "content=\"=90.1mm\"")?;
    ensure!(edits(&p, &edited)? == BTreeMap::from([("clamp_arm_length".to_owned(), 90.1)]));
    let save = native("arm/length")?;
    ensure!(edits(&p, &save)? == edits(&p, &edited)?);
    verify_negative(
        &p,
        &save,
        &[
            ("content=\"=90.099999999999994 mm\"", "content=\"=90.2 mm\""),
            (
                "<VectorList file=\"Nodes\"/>",
                "<VectorList file=\"Nodes1\"/>",
            ),
            (
                "Spreadsheet.rw_dim_0002 / 1 mm",
                "Spreadsheet.rw_dim_0003 / 1 mm",
            ),
        ],
    )?;
    let changed_vertex = changed(&save, "Nodes", |v| v[11] ^= 1)?;
    ensure!(
        edits(&p, &changed_vertex).is_err(),
        "accepted changed arm vertex"
    );
    Ok(())
}

#[test]
#[ignore = "requires the native FreeCAD cases in MCAD_SWEEP_CASES"]
fn source_returns_and_replays() -> Result<()> {
    for (case, edit) in [("round", "width"), ("arm", "length"), ("gear", "height")] {
        let source = input(case)?;
        let next: BoundCsg = serde_json::from_slice(&file(&format!("{case}/returned.json"))?)?;
        let saved = native(&format!("{case}/{edit}"))?;
        let changes = edits(&source, &saved)?;
        ensure!(changes.len() == 1, "expected one change to {case}");
        fc::check_bound_projection(&source, &changes, &next)?;
        ensure!(
            edits(&next, &saved).is_err(),
            "{case} accepted a stale save"
        );
        ensure!(edits(&next, &proposal(&next)?)?.is_empty());
    }
    Ok(())
}

#[test]
#[ignore = "requires the native FreeCAD cases in MCAD_SWEEP_CASES"]
fn reject_shape_cache_damage_with_unchanged_driver_values() -> Result<()> {
    // These changes leave every title, spreadsheet cell, formula and profile
    // control unchanged. A properties-only check cannot detect them.
    for (case, edit, shape, old, new) in [
        (
            "round",
            "width",
            "RwRegularPolygon0001",
            "\n1 5.54999999999999982 ",
            "\n1 5.64999999999999982 ",
        ),
        (
            "arm",
            "length",
            "RwPolygon0001",
            "\n1 95.59999999999999432 ",
            "\n1 95.69999999999999432 ",
        ),
        (
            "gear",
            "height",
            "RwPolygon0001",
            "\n1 -9.45469918847084045 ",
            "\n1 -9.35469918847084045 ",
        ),
        (
            "round",
            "height",
            "RwLoft0035",
            "4 C0 2 6 3 6",
            "4 C0 2 6 3 7",
        ),
        (
            "round",
            "height",
            "RwLoft0035",
            "2 2 2 2 5.50000000000000000",
            "2 2 2 2 5.50010000000000000",
        ),
        (
            "arm",
            "length",
            "RwLoft0035",
            "95.79603428065911430",
            "95.79703428065911430",
        ),
        (
            "gear",
            "height",
            "RwExtrusion0002",
            "1.000000000000000 20.000000000000000 ",
            "1.000000000000000 20.100000000000000 ",
        ),
        (
            "gear",
            "height",
            "RwExtrusion0002",
            "0101000\n+",
            "0101000\n-",
        ),
    ] {
        let saved = native(&format!("{case}/{edit}"))?;
        let bad = changed(&saved, &format!("{shape}.Shape.brp"), |bytes| {
            let text = std::str::from_utf8(bytes).expect("ASCII BREP fixture");
            *bytes = text.replacen(old, new, 1).into_bytes();
        })?;
        ensure!(
            edits(&input(case)?, &bad).is_err(),
            "accepted damaged {case} cache"
        );
    }
    Ok(())
}
