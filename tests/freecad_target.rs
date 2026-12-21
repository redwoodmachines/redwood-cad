//! Regression tests on published OpenSCAD parts. These inspect the written
//! FreeCAD feature graph. Independent kernel checks require an installed host.
use anyhow::{Context, Result};
use redwood_cad::{freecad_target, scad_source};
use std::{
    env, fs,
    io::{Cursor, Read, Write},
    path::PathBuf,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

fn part(name: &str) -> Result<Vec<u8>> {
    let root = PathBuf::from(env::var_os("REDWOOD_DATA").context("missing GitHub corpus")?);
    Ok(fs::read(
        root.join("corpus/prusa/Printed-Parts/SCAD").join(name),
    )?)
}

// A changed cell models the declarative document before a host recompute.
// No hand-constructed CAD model is used.
fn replace(bytes: &[u8], before: &str, after: &str) -> Result<Vec<u8>> {
    replace_entry(bytes, "Document.xml", before, after)
}
fn replace_entry(bytes: &[u8], entry: &str, before: &str, after: &str) -> Result<Vec<u8>> {
    let mut old = ZipArchive::new(Cursor::new(bytes))?;
    let mut xml = String::new();
    old.by_name(entry)?.read_to_string(&mut xml)?;
    assert!(xml.contains(before), "fixture did not contain {before}");
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    writer.start_file(entry, SimpleFileOptions::default())?;
    writer.write_all(xml.replacen(before, after, 1).as_bytes())?;
    for i in 0..old.len() {
        let file = old.by_index(i)?;
        if file.name()? != entry {
            writer.raw_copy_file(file)?;
        }
    }
    Ok(writer.finish()?.into_inner())
}

#[test]
#[ignore = "requires the collected projects"]
fn upstream_endstop_roundtrip_binds_a_real_freecad_dimension() -> Result<()> {
    let source = part("endstop-block.scad")?;
    let program = scad_source::compile(&source)?;
    let (document, report) = freecad_target::emit(&program)?;
    assert_eq!(report.feature_counts["Part::Box"], 6);
    assert_eq!(report.feature_counts["Part::Prism"], 2);
    assert_eq!(report.feature_counts["Part::Cut"], 5);
    assert_eq!(report.feature_counts["Part::Fuse"], 2);
    assert!(report.native_recompute_required);
    assert_eq!(document, freecad_target::emit(&program)?.0);
    assert!(freecad_target::edits(&program, &document)?.is_empty());
    let (key, driver) = report
        .drivers
        .iter()
        .find(|(_, d)| d.consumers.iter().any(|s| s == "RwBox0001.Length"))
        .context("missing first box length")?;
    assert_eq!(driver.value_mm, 12.);
    let cell = |content: &str| format!("address=\"{}\" content=\"={content}\"", driver.address);
    let changed = replace(&document, &cell("12mm"), &cell("13mm"))?;
    let updates = freecad_target::edits(&program, &changed)?;
    assert_eq!(updates.len(), 1);
    assert_eq!(updates[key], 13.);
    let revised = scad_source::patch(&source, &program.source_sha256, &updates)?;
    let after = scad_source::compile(&revised)?;
    let (new_doc, new_report) = freecad_target::emit(&after)?;
    assert_eq!(new_report.drivers[key].value_mm, 13.);
    assert!(freecad_target::edits(&after, &new_doc)?.is_empty());
    assert!(
        freecad_target::edits(&after, &document).is_err(),
        "stale parent"
    );
    for bad in ["13deg", "0mm", "-8mm", "20mm + 2mm", "NaNmm"] {
        assert!(
            freecad_target::edits(&program, &replace(&document, &cell("12mm"), &cell(bad))?)
                .is_err()
        );
    }
    for (old, new) in [
        ("<Integer value=\"30\"/>", "<Integer value=\"12\"/>"),
        ("type=\"Part::Cut\"", "type=\"Part::Fuse\""),
        ("path=\"Length\"", "path=\"Height\""),
        ("<Link value=\"RwBox0001\"/>", "<Link value=\"RwBox0002\"/>"),
        ("Q3=\"1\"", "Q3=\"0.6\""),
    ] {
        assert!(freecad_target::edits(&program, &replace(&document, old, new)?).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn upstream_polygonal_tapers_retain_sections_and_orientation() -> Result<()> {
    let src = part("print-fan-support.scad")?;
    let program = scad_source::compile(&src)?;
    let (document, report) = freecad_target::emit(&program)?;
    assert_eq!(report.feature_counts["Part::RegularPolygon"], 2);
    assert_eq!(report.feature_counts["Part::Loft"], 1);
    let mut zip = ZipArchive::new(Cursor::new(&document))?;
    let mut xml = String::new();
    zip.by_name("Document.xml")?.read_to_string(&mut xml)?;
    let tree = roxmltree::Document::parse(&xml)?;
    assert!(
        tree.descendants()
            .any(|n| n.has_tag_name("Integer") && n.attribute("value") == Some("6"))
    );
    let rotations: Vec<f64> = tree
        .descendants()
        .filter(|n| n.has_tag_name("PropertyPlacement"))
        .filter_map(|n| n.attribute("Q0")?.parse().ok())
        .collect();
    assert!(
        rotations
            .iter()
            .any(|&v| (v - 24_f64.to_radians().sin()).abs() < 1e-10)
    );
    assert!(
        freecad_target::edits(
            &program,
            &replace(
                &document,
                "<LinkList count=\"2\">",
                "<LinkList count=\"2\"><Link value=\"RwBox0002\"/>"
            )?
        )
        .is_err()
    );
    Ok(())
}

#[test]
fn released_adapter_revisions_replay_through_the_native_sheet() -> Result<()> {
    let revisions: &[&[u8]] = &[
        include_bytes!("fixtures/hose/before.scad"),
        include_bytes!("fixtures/hose/mid.scad"),
        include_bytes!("fixtures/hose/after.scad"),
    ];
    for pair in revisions.windows(2) {
        let [source, expected] = pair else {
            unreachable!()
        };
        let old = scad_source::affine(source)?;
        let new = scad_source::affine(expected)?;
        let (document, report) = freecad_target::emit_bound(&old)?;
        let vacuum = &report.drivers["adapter_inner_diameter_vacuum"];
        assert_eq!(vacuum.consumers.len(), 2);
        assert_eq!(report.drivers["epsilon"].consumers.len(), 2);
        let mut edited = document.clone();
        for (name, driver) in &report.drivers {
            if new.inputs[name] == driver.value_mm {
                continue;
            }
            let current = |v: f64| format!("address=\"{}\" content=\"={v}mm\"", driver.address);
            edited = replace(
                &edited,
                &current(driver.value_mm),
                &current(new.inputs[name]),
            )?;
        }
        let delta = freecad_target::edits_bound(&old, &edited)?;
        assert_eq!(delta.len(), 2);
        let returned = scad_source::patch(source, &old.csg.source_sha256, &delta)?;
        assert_eq!(
            returned, *expected,
            "native edits did not reproduce the next published file"
        );
        freecad_target::check_bound_projection(&old, &delta, &scad_source::affine(&returned)?)?;
        assert!(freecad_target::edits_bound(&new, &document).is_err());
        // Plain source literals omit the outer diameter and clearance-depth
        // dependencies. The native result would disagree with its source.
        let unbound = scad_source::compile(source)?;
        let after = scad_source::compile(expected)?;
        let flat_delta = delta
            .iter()
            .filter(|(k, _)| k.as_str() != "epsilon")
            .map(|(k, v)| (k.clone(), *v))
            .collect();
        assert!(freecad_target::check_projection(&unbound, &flat_delta, &after).is_err());
    }
    Ok(())
}

#[test]
fn stale_affine_operand_cannot_be_published() -> Result<()> {
    let raw = include_bytes!("fixtures/hose/before.scad");
    let mut linked = scad_source::affine(raw)?;
    linked.inputs.insert("min_wall_thickness".into(), 0.);
    assert!(freecad_target::emit_bound(&linked).is_err());
    assert!(freecad_target::emit(&linked.csg).is_err());
    Ok(())
}

#[test]
fn malformed_native_inventory_cannot_propose_a_driver_edit() -> Result<()> {
    let source = scad_source::affine(include_bytes!("fixtures/hose/before.scad"))?;
    let (document, _) = freecad_target::emit_bound(&source)?;
    let proposal = replace(&document, "content=\"=43mm\"", "content=\"=43.5mm\"")?;
    assert_eq!(freecad_target::edits_bound(&source, &proposal)?.len(), 1);
    for (old, changed) in [
        (
            "name=\"RwPrism0001\" id=\"2\"",
            "name=\"RwPrism0001\" id=\"3\"",
        ),
        ("Touched=\"1\"", "Touched=\"0\""),
        ("Q3=\"1\"", "Q3=\"0.5\" A=\"0\" Ox=\"0\" Oy=\"0\" Oz=\"1\""),
        (
            "<XLinks count=\"0\">",
            "<XLinks count=\"1\"><XLink file=\"other.FCStd\"/>",
        ),
        (
            "content=\"=43.5mm\"",
            "content=\"=43.5mm\" displayUnit=\"in\"",
        ),
        ("<Objects Count=\"6\"", "<Objects Count=\"5\""),
        ("<ObjectData Count=\"6\"", "<ObjectData Count=\"5\""),
        ("<Cells Count=\"16\"", "<Cells Count=\"15\""),
        (
            "<ExpressionEngine count=\"2\"",
            "<ExpressionEngine count=\"1\"",
        ),
        ("<Dep Name=\"Spreadsheet\"/>", "<Dep Name=\"RwCut0005\"/>"),
        (
            "<Cell address=\"A1\"",
            "<Cell address=\"A1\" alias=\"rw_dim_0001\"",
        ),
    ] {
        let malformed = replace(&proposal, old, changed)?;
        assert!(
            freecad_target::edits_bound(&source, &malformed).is_err(),
            "accepted {changed}"
        );
    }
    Ok(())
}

/// The optional fixture is the scoped Prusa export saved by FreeCAD 26.3
/// after changing its first spreadsheet value from 12 to 13 mm. Keep its
/// export receipt with the saved design.FCStd.
#[test]
#[ignore = "requires REDWOOD_DATA, optionally REDWOOD_EDITED_ENDSTOP for native cache mutations"]
fn endstop_bindings_survive_republication_and_optional_native_save() -> Result<()> {
    let source = part("endstop-block.scad")?;
    let model = scad_source::affine(&source)?;
    let (base, initial) = freecad_target::emit_bound(&model)?;
    let left = replace(&base, "content=\"=12mm\"", "content=\"=13mm\"")?;
    let both = replace(&left, "content=\"=1.65mm\"", "content=\"=1.8mm\"")?;
    let edits = freecad_target::edits_bound(&model, &both)?;
    assert_eq!(edits.len(), 2);
    let patched = scad_source::patch(&source, &model.csg.source_sha256, &edits)?;
    let merged = scad_source::affine(&patched)?;
    freecad_target::check_bound_projection(&model, &edits, &merged)?;
    let (native, next) = freecad_target::emit_bound(&merged)?;
    assert_eq!(initial.root_object, next.root_object);
    for (name, driver) in initial.drivers {
        assert_eq!(driver.alias, next.drivers[&name].alias);
        assert_eq!(driver.address, next.drivers[&name].address);
        assert_eq!(driver.consumers, next.drivers[&name].consumers);
    }
    let further = replace(&native, "content=\"=3.1mm\"", "content=\"=3.3mm\"")?;
    let edits = freecad_target::edits_bound(&merged, &further)?;
    let returned = scad_source::patch(&patched, &merged.csg.source_sha256, &edits)?;
    freecad_target::check_bound_projection(&merged, &edits, &scad_source::affine(&returned)?)?;
    let expected = std::str::from_utf8(&source)?
        .replace("cube([12,9,14])", "cube([13,9,14])")
        .replace("cylinder(r=1.65, h=10", "cylinder(r=1.8, h=10")
        .replace("cylinder(r=3.1, h=10", "cylinder(r=3.3, h=10");
    assert_eq!(returned, expected.as_bytes());
    let Some(dir) = env::var_os("REDWOOD_EDITED_ENDSTOP").map(PathBuf::from) else {
        return Ok(());
    };
    let manifest: serde_json::Value = serde_json::from_slice(&fs::read(dir.join("export.json"))?)?;
    let revision = manifest["revision"].as_str().context("export revision")?;
    let saved = fs::read(dir.join("design.FCStd"))?;
    let read = |bytes: &[u8]| freecad_target::edits_bound_scoped(&model, revision, bytes);
    let edits = read(&saved)?;
    assert_eq!(edits.len(), 1);
    assert_eq!(edits["endstop_block_cube_1_x"], 13.);
    for (old, new) in [
        ("content=\"=9 mm\"", "content=\"=10 mm\""),
        (
            "<Float value=\"13.0000000000000000\"/>",
            "<Float value=\"12.0000000000000000\"/>",
        ),
        ("Px=\"-1.0000000000000000\"", "Px=\"-3.0000000000000000\""),
        ("Q1=\"1.0000000000000000\"", "Q1=\"0.0000000000000000\""),
        ("id=\"2\" />", "id=\"2\" Touched=\"1\" />"),
        (
            "<Link value=\"RwPrism0006\"/>",
            "<Link value=\"RwPrism0008\"/>",
        ),
        (
            "file=\"RwBox0001.Shape.brp\"",
            "file=\"RwBox0002.Shape.brp\"",
        ),
        (
            "file=\"RwFuse0003.Shape.Map.txt\"",
            "file=\"RwCut0015.Shape.Map.txt\"",
        ),
        (
            "<LinkSubList count=\"0\">",
            "<LinkSubList count=\"1\"><Link value=\"RwBox0002\"/>",
        ),
    ] {
        assert!(read(&replace(&saved, old, new)?).is_err(), "accepted {new}");
    }
    // Changing a sheet value and the corresponding typed property together
    // still leaves the archived box corners at the old dimension.
    let stale = replace(&saved, "content=\"=13 mm\"", "content=\"=12 mm\"")?;
    let stale = replace(
        &stale,
        "<Float value=\"13.0000000000000000\"/>",
        "<Float value=\"12.0000000000000000\"/>",
    )?;
    assert!(read(&stale).is_err());
    let damaged = replace_entry(&saved, "RwCut0015.Shape.brp", "+1 1 ", "+2 1 ")?;
    assert!(read(&damaged).is_err());
    Ok(())
}

#[test]
fn two_publications_of_the_same_adapter_reject_each_others_files() -> Result<()> {
    use freecad_target::{edits_bound_scoped, edits_scoped, emit_bound_scoped, emit_scoped};
    let source = include_bytes!("fixtures/hose/before.scad");
    let plain = scad_source::compile(source)?;
    let linked = scad_source::affine(source)?;
    let a = redwood_cad::digest(b"project A");
    let b = redwood_cad::digest(b"project B");
    let (original, original_info) = freecad_target::emit(&plain)?;
    let (first, info) = emit_scoped(&plain, &a)?;
    let (second, other_info) = emit_scoped(&plain, &b)?;
    assert_eq!(first, emit_scoped(&plain, &a.to_uppercase())?.0);
    assert_eq!(info.csg_sha256, original_info.csg_sha256);
    assert_eq!(info.csg_sha256, other_info.csg_sha256);
    assert_ne!(info.document_uid, original_info.document_uid);
    assert_ne!(info.document_uid, other_info.document_uid);
    assert_ne!(info.native_sha256, other_info.native_sha256);
    assert!(edits_scoped(&plain, &a, &first)?.is_empty());
    assert!(edits_scoped(&plain, &a, &second).is_err());
    assert!(edits_scoped(&plain, &a, &original).is_err());
    assert!(freecad_target::edits(&plain, &first).is_err());
    assert!(emit_scoped(&plain, "missing").is_err());
    assert!(emit_bound_scoped(&linked, &"z".repeat(64)).is_err());
    let (bound, _) = emit_bound_scoped(&linked, &a)?;
    let proposal = replace(&bound, "content=\"=43mm\"", "content=\"=43.5mm\"")?;
    let updates = edits_bound_scoped(&linked, &a, &proposal)?;
    assert_eq!(updates["adapter_inner_diameter_saw"], 43.5);
    assert!(edits_bound_scoped(&linked, &b, &proposal).is_err());
    assert!(freecad_target::edits_bound(&linked, &proposal).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected RichSteele shelf source"]
fn shelf_vent_union_preserves_ordered_links_and_driven_heights() -> Result<()> {
    // RichSteele/under-desk-shelf 2e89930241f477262e0b0fecae1d88f71d9bbfd3,
    // now development data alongside the scad_patterns regression.
    let root = PathBuf::from(env::var_os("REDWOOD_DATA").context("missing GitHub corpus")?);
    let source = fs::read(root.join("holdout/sources/under-desk-shelf/Shelf.scad"))?;
    assert_eq!(
        redwood_cad::digest(&source),
        "324155f98d759bc637ab79313ce4cff49e9a592a87df5ac376feab4fb7c9cc8e"
    );
    let model = scad_source::affine(&source)?;
    let (doc, report) = freecad_target::emit_bound(&model)?;
    assert_eq!(report.feature_counts["Part::MultiFuse"], 1);
    let driver = &report.drivers["size_y"];
    let mut xml = String::new();
    ZipArchive::new(Cursor::new(&doc))?
        .by_name("Document.xml")?
        .read_to_string(&mut xml)?;
    let tree = roxmltree::Document::parse(&xml)?;
    let operands = tree
        .descendants()
        .find(|n| n.has_tag_name("Property") && n.attribute("name") == Some("Shapes"))
        .context("missing union operands")?;
    let links: Vec<_> = operands
        .descendants()
        .filter(|n| n.has_tag_name("Link"))
        .filter_map(|n| n.attribute("value"))
        .collect();
    assert_eq!(links.len(), 266);
    for link in &links {
        assert!(driver.consumers.contains(&format!("{link}.Height")));
    }
    let cell = |v: u32| format!("address=\"{}\" content=\"={v}mm\"", driver.address);
    let edit = replace(&doc, &cell(105), &cell(106))?;
    let changes = freecad_target::edits_bound(&model, &edit)?;
    assert_eq!(changes.len(), 1);
    assert_eq!(changes["size_y"], 106.);
    let next = scad_source::patch(&source, &model.csg.source_sha256, &changes)?;
    freecad_target::check_bound_projection(&model, &changes, &scad_source::affine(&next)?)?;
    let pair = |a: usize, b: usize| {
        format!(
            "<Link value=\"{}\"/><Link value=\"{}\"/>",
            links[a], links[b]
        )
    };
    for altered in [
        pair(1, 0),
        pair(0, 0),
        String::new(),
        format!("{}<Other/>", pair(0, 1)),
    ] {
        let changed = replace(&edit, &pair(0, 1), &altered)?;
        assert!(freecad_target::edits_bound(&model, &changed).is_err());
    }
    let wrong_count = replace(
        &edit,
        "<LinkList count=\"266\">",
        "<LinkList count=\"265\">",
    )?;
    assert!(freecad_target::edits_bound(&model, &wrong_count).is_err());
    Ok(())
}
