//! Edits on published parameter sets. The XML changes here exercise the native
//! document protocol independently of the optional FreeCAD host checks.
use anyhow::{Result, ensure};
use redwood_cad::{
    design::{Design, Edits, Options, Target},
    digest,
    scad_source::{self, Unit},
    sheet::{edits, emit},
};
use std::{
    collections::BTreeMap,
    fs,
    io::{Cursor, Read, Write},
    path::Path,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

const BEFORE: &[u8] = include_bytes!("fixtures/hose/before.scad");
const MID: &[u8] = include_bytes!("fixtures/hose/mid.scad");
const AFTER: &[u8] = include_bytes!("fixtures/hose/after.scad");

type Drivers = BTreeMap<String, (f64, String)>;
fn controls(bytes: &[u8]) -> Result<Drivers> {
    Ok(scad_source::read(bytes)?
        .bindings
        .into_iter()
        .filter(|(_, b)| b.writable)
        .map(|(key, b)| {
            let unit = match b.unit {
                Unit::Unitless => "",
                Unit::Length => "mm",
                Unit::Count => "count",
                Unit::Degrees => "deg",
            };
            (key, (b.value.unwrap(), unit.to_owned()))
        })
        .collect())
}

fn change(sheet: &[u8], changes: &[(&str, &str)]) -> Result<Vec<u8>> {
    let mut xml = String::new();
    ZipArchive::new(Cursor::new(sheet))?
        .by_name("Document.xml")?
        .read_to_string(&mut xml)?;
    for (before, after) in changes {
        ensure!(xml.contains(before), "missing {before}");
        xml = xml.replacen(before, after, 1);
    }
    let mut zip = ZipWriter::new(Cursor::new(Vec::new()));
    zip.start_file("Document.xml", SimpleFileOptions::default())?;
    zip.write_all(xml.as_bytes())?;
    Ok(zip.finish()?.into_inner())
}

#[test]
fn scad_host_returns_cannot_silently_normalize_signed_zero() -> Result<()> {
    let temp = tempfile::tempdir()?;
    for (target, before, after) in [
        (Target::Sheet, r#"content="-0""#, r#"content="0""#),
        (Target::Freecad, r#"content="=-0mm""#, r#"content="=0mm""#),
    ] {
        let base = Design::import(
            Path::new("tests/fixtures/hose/before.scad"),
            None,
            "hose",
            Options {
                assume_mm: true,
                ..Default::default()
            },
        )?
        .revise(Edits::from([("epsilon".into(), -0.)]))?;
        let dir = temp.path().join(format!("{target:?}"));
        let recipe = base.export(target, &dir, false, false)?;
        let file = dir.join(recipe.file);
        let data = fs::read(&file)?;
        let revision = base.revision().to_owned();
        let unchanged = base.accept(&dir)?;
        assert_eq!(unchanged.revision(), revision);
        fs::write(file, change(&data, &[(before, after)])?)?;
        let error = unchanged.accept(&dir).err().expect("lost the minus sign");
        assert!(
            error.to_string().contains("ambiguous zero sign at epsilon"),
            "{error:#}"
        );
    }
    Ok(())
}

#[test]
fn two_freecad_sheet_edits_recover_upstream_openscad_history() -> Result<()> {
    for (input, reference, rows) in [
        (
            BEFORE,
            MID,
            [
                (
                    r#"address="B2" content="43""#,
                    r#"address="B2" content="43.5""#,
                ),
                (
                    r#"address="B3" content="44.4""#,
                    r#"address="B3" content="45.1""#,
                ),
            ],
        ),
        (
            MID,
            AFTER,
            [
                (
                    r#"address="B2" content="43.5""#,
                    r#"address="B2" content="37.16""#,
                ),
                (
                    r#"address="B4" content="0.015""#,
                    r#"address="B4" content="0.025""#,
                ),
            ],
        ),
    ] {
        let drivers = controls(input)?;
        assert!(
            !drivers.contains_key("adapter_outer_diameter"),
            "computed dimension exposed as a driver"
        );
        let revision = digest(input);
        let file = emit(&revision, &drivers)?;
        assert_eq!(file, emit(&revision, &drivers)?);
        assert!(edits(&revision, &drivers, &file)?.is_empty());
        let patched = change(&file, &rows)?;
        // FreeCAD 26.3 prefixes text on save and expands floating-point literals.
        let patched = change(
            &patched,
            &[
                (r#"content="Driver""#, r#"content="&apos;Driver""#),
                (r#"content="mm""#, r#"content="&apos;mm""#),
                (
                    r#"content="adapter_inner_diameter_saw""#,
                    r#"content="&apos;adapter_inner_diameter_saw""#,
                ),
                (r#"content="45.1""#, r#"content="45.100000000000001""#),
            ],
        )?;
        let delta = edits(&revision, &drivers, &patched)?;
        assert_eq!(delta.len(), 2);
        assert_eq!(scad_source::patch(input, &revision, &delta)?, reference);
        assert!(edits(&digest(reference), &drivers, &patched).is_err());
        assert!(edits(&revision, &controls(reference)?, &patched).is_err());
    }
    Ok(())
}

#[test]
fn sheet_rejects_foreign_rows_aliases_formulas_and_units() -> Result<()> {
    let inputs = controls(BEFORE)?;
    let revision = digest(BEFORE);
    let base = emit(&revision, &inputs)?;
    for edit in [
        (
            "adapter_inner_diameter_saw",
            "adapter_inner_diameter_vacuum",
        ),
        (r#"alias="rw_"#, r#"alias="other_"#),
        (r#"address="B2""#, r#"address="B3""#),
        (r#"address="A1""#, r#"address="D1""#),
        (r#"content="43""#, r#"content="=43 + 1""#),
        (r#"content="43""#, r#"content="=43deg""#),
        (r#"content="43""#, r#"content="NaN""#),
        (r#"content="43""#, r#"content="&apos;45""#),
        (r#"content="mm""#, r#"content="deg""#),
        (
            "</Cells>",
            r#"<Cell address="A99" content="extra"/></Cells>"#,
        ),
        (r#"type="Spreadsheet::Sheet""#, r#"type="Part::Box""#),
        (r#"<Cells Count="30""#, r#"<Cells Count="2""#),
        (r#"<Uuid value=""#, r#"<Uuid value="foreign-"#),
    ] {
        assert!(
            edits(&revision, &inputs, &change(&base, &[edit])?).is_err(),
            "accepted {edit:?}"
        );
    }
    Ok(())
}

#[test]
fn real_prusa_driver_types_are_checked() -> Result<()> {
    // Original Prusa i3, bc7818d10d57f30d17bde0574f4be1c39c957a27,
    // Printed-Parts/SCAD/endstop-block.scad. Explicit mm convention.
    let drivers = Drivers::from([
        ("endstop_block_cylinder_1_fn".into(), (30., "count".into())),
        ("endstop_block_cylinder_1_r".into(), (1.65, "mm".into())),
        ("endstop_block_rotate_1_z".into(), (45., "deg".into())),
        ("endstop_block_translate_6_z".into(), (-0., "mm".into())),
    ]);
    let revision = digest(&serde_json::to_vec(&drivers)?);
    let bytes = emit(&revision, &drivers)?;
    let edited = change(
        &bytes,
        &[
            (r#"content="1.65""#, r#"content="=3.1 mm""#),
            (r#"content="45""#, r#"content="=90deg""#),
            (r#"content="-0""#, r#"content="0""#),
        ],
    )?;
    let result = edits(&revision, &drivers, &edited)?;
    assert_eq!(result.len(), 2);
    assert_eq!(result["endstop_block_cylinder_1_r"], 3.1);
    assert_eq!(result["endstop_block_rotate_1_z"], 90.);
    for edit in [
        (r#"content="30""#, r#"content="30.5""#),
        (r#"content="45""#, r#"content="=1rad""#),
        (r#"content="1.65""#, r#"content="=3.1in""#),
        (r#"content="1.65""#, r#"content="3.1" displayUnit="in""#),
    ] {
        assert!(edits(&revision, &drivers, &change(&bytes, &[edit])?).is_err());
    }
    Ok(())
}
