//! RepRap-XY annular sketches. Use actual CAD input and edits to its native
//! dimensions, including a washer with a different constraint ordering.
use anyhow::{Context, Result};
use redwood_cad::{
    compiler::{Revision, Rule, read_program},
    design::{Design, Edits, Options, Target},
    digest, interpret, load,
};
use std::{
    fs,
    io::{Cursor, Read, Write},
    path::{Path, PathBuf},
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

const ID: &str = "reprap/spacer";
const PART: &str = "spacer-7mm.FCStd";
const INPUTS: [&str; 3] = ["inner_radius", "outer_radius", "pad_length"];

fn source() -> PathBuf {
    Path::new("tests/fixtures/reprap").join(PART)
}
fn roundtrip_archive(design: Design, path: &Path) -> Result<Design> {
    design.write(path)?;
    let reopened = Design::open(path)?;
    reopened.replay()?;
    assert_eq!(reopened.revision(), design.revision());
    Ok(reopened)
}
fn program(design: &Design, dir: &Path) -> Result<Revision> {
    let receipt = design.export(Target::Program, dir, false, false)?;
    let rev: Revision = serde_json::from_slice(&load(&dir.join(receipt.file))?)?;
    assert_eq!(rev.source_sha256, design.meta().source_sha256);
    Ok(rev)
}
fn edit_view(design: &Design, dir: &Path, values: [f64; 3]) -> Result<()> {
    let bindings = design.interface(Target::Openscad)?;
    let receipt = design.export(Target::Openscad, dir, false, false)?;
    assert_eq!(receipt.sha256, bindings.recipient_sha256);
    let output = dir.join(receipt.file);
    let mut text = fs::read_to_string(&output)?;
    for (key, value) in INPUTS.into_iter().zip(values) {
        let binding = &bindings.inputs[key];
        assert_eq!(binding.field, format!("rw_{key}"));
        assert_eq!(binding.driver.unit, "mm");
        let old = binding.driver.value;
        let expected = format!("{} = {old};", binding.field);
        assert_eq!(text.matches(&expected).count(), 1);
        text = text.replace(&expected, &format!("{} = {value};", binding.field));
    }
    fs::write(output, text)?;
    Ok(())
}

fn check(file: &Path, dims: [f64; 3]) -> Result<Revision> {
    let parsed = read_program(file, ID)?;
    for (key, value) in INPUTS.into_iter().zip(dims) {
        let Rule::Input(q) = parsed.program.rules[key] else {
            panic!("missing input {key}")
        };
        assert_eq!(q.value(), value);
    }
    let [inner, outer, length] = dims;
    let expected = std::f64::consts::PI * (outer * outer - inner * inner) * length;
    let doc = interpret(file, &load(file)?, false)?;
    let measured = doc
        .single_part()
        .context("one solid")?
        .shape
        .volume_mm3
        .unwrap();
    assert!((measured - expected).abs() < 1e-8);
    Ok(parsed)
}

/// Optionally provide four native FreeCAD forced rebuilds under
/// MCAD_FREECAD_ANNULAR/stage{1..4}/reimported/spacer-7mm.FCStd.
#[test]
fn three_drivers_survive_repeated_recipient_and_native_edits() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    let host = std::env::var_os("MCAD_FREECAD_ANNULAR").map(PathBuf::from);
    let mut base = roundtrip_archive(
        Design::import(&source(), None, ID, Options::default())?,
        &root.join("source.mcad"),
    )?;
    let initial = check(&source(), [2.25, 5., 7.])?;
    assert_eq!(program(&base, &root.join("initial-program"))?, initial);
    let ring = initial.bindings.annular.as_ref().unwrap();
    assert_eq!(ring.inner_radius.origin_constraint, 0);
    assert_eq!(ring.inner_radius.radius_constraint, 3);
    assert_eq!(ring.outer_radius.origin_constraint, 1);
    assert_eq!(ring.outer_radius.radius_constraint, 2);
    assert_eq!(
        initial.bindings.fields["inner_radius"],
        "Sketch.Constraints[3]"
    );
    assert_eq!(
        initial.bindings.fields["outer_radius"],
        "Sketch.Constraints[2]"
    );
    assert_eq!(initial.bindings.fields["pad_length"], "Pad.Length");
    for (n, dims) in [
        [2.5, 5.5, 7.],
        [2.5, 5.5, 9.4],
        [2.75, 5.5, 9.4],
        [2.25, 5., 7.],
    ]
    .into_iter()
    .enumerate()
    {
        let stage = format!("stage{}", n + 1);
        let edited = root.join(format!("recipient{n}"));
        edit_view(&base, &edited, dims)?;
        let prior = program(&base, &root.join(format!("prior{n}")))?;
        let parent = base.revision().to_owned();
        let archive = root.join(format!("{stage}.mcad"));
        base = roundtrip_archive(base.accept(&edited)?, &archive)?;
        assert_eq!(base.meta().parent.as_ref(), Some(&parent));
        assert!(Design::open(&archive)?.accept(&edited).is_err());

        let native = root.join(&stage);
        let receipt = base.export(Target::Original, &native, false, false)?;
        let file = native.join(&receipt.file);
        let written = check(&file, dims)?;
        assert_eq!(written.bindings, prior.bindings);
        assert_eq!(written.source_sha256, receipt.sha256);
        let noop = Design::open(&archive)?.accept(&native)?;
        assert_eq!(noop.revision(), base.revision());
        let replay = root.join(format!("noop{n}"));
        let repeated = noop.export(Target::Original, &replay, false, false)?;
        assert_eq!(load(&file)?, load(&replay.join(repeated.file))?);
        if let Some(host) = &host {
            let host = host.join(stage);
            let saved = host.join("reimported").join(PART);
            let evidence: serde_json::Value =
                serde_json::from_slice(&load(&host.join("report.json"))?)?;
            assert_eq!(evidence["sha256"], written.source_sha256);
            assert_eq!(evidence["saved_sha256"], digest(&load(&saved)?));
            assert_eq!(evidence["forced_touch"], true);
            assert_eq!(evidence["recomputed"], 2);
            assert_eq!(evidence["ok"], true);
            written.verify_resave(&check(&saved, dims)?)?;
            let audit: serde_json::Value =
                serde_json::from_slice(&load(&host.join("solver-audit.json"))?)?;
            assert_eq!(audit["sha256"], written.source_sha256);
            assert_eq!(audit["ok"], true);
            for moment in ["initial", "reopened"] {
                let state = &audit["audit"][moment];
                assert_eq!(
                    state["dependencies"],
                    serde_json::json!([["main/Pad", "main/Sketch"]])
                );
                let solver = &state["sketches"]["main/Sketch"];
                assert_eq!(solver["solve_code"], 0);
                assert_eq!(solver["degrees_of_freedom"], 0);
                assert_eq!(solver["fully_constrained"], true);
                let rules = solver["constraints"].as_array().unwrap();
                assert_eq!(rules.len(), 4);
                assert!(
                    rules
                        .iter()
                        .all(|r| r["active"] == true && r["driving"] == true)
                );
                assert_eq!(rules[3]["value"], dims[0]);
                assert_eq!(rules[2]["value"], dims[1]);
            }
            for route in ["reopen_comparison", "step_comparison"] {
                let delta = &audit["audit"][route]["boolean"];
                assert_eq!(delta["added_mm3"], 0.);
                assert_eq!(delta["removed_mm3"], 0.);
            }
            fs::copy(&saved, &file)?;
            base = roundtrip_archive(base.accept(&native)?, &root.join(format!("saved{n}.mcad")))?;
            let reimported = root.join(format!("reimport{n}"));
            let returned = base.export(Target::Original, &reimported, false, false)?;
            assert_eq!(load(&reimported.join(returned.file))?, load(&saved)?);
        }
    }
    initial.verify_resave(&program(&base, &root.join("final-program"))?)?;
    Ok(())
}

#[test]
fn native_edit_requires_unchanged_annular_driver_ownership() -> Result<()> {
    let small = read_program(&source(), ID)?;
    let variant = Path::new("tests/fixtures/reprap/spacer-9mm4.FCStd");
    assert!(
        small
            .verify_native_edit(&read_program(variant, ID)?)
            .is_err()
    );
    let t = tempfile::tempdir()?;
    let archive = t.path().join("source.mcad");
    let base = roundtrip_archive(
        Design::import(&source(), None, ID, Options::default())?,
        &archive,
    )?;
    let native = t.path().join("native");
    let receipt = base.export(Target::Original, &native, false, false)?;
    let same_label = native.join(receipt.file);
    fs::copy(variant, &same_label)?;
    assert!(Design::open(&archive)?.accept(&native).is_err());
    let edit = t.path().join("recipient");
    edit_view(&base, &edit, [2.25, 5., 9.4])?;
    let changed = base.accept(&edit)?;
    let regenerated = t.path().join("regenerated");
    let emitted = changed.export(Target::Original, &regenerated, false, false)?;
    fs::copy(regenerated.join(emitted.file), &same_label)?;
    let accepted = Design::open(&archive)?.accept(&native)?;
    assert_eq!(accepted.revision(), changed.revision());
    let mut other = read_program(&same_label, ID)?;
    small.verify_native_edit(&other)?;
    assert!(small.verify_resave(&other).is_err());
    assert!(
        small
            .verify_native_edit(&read_program(&same_label, "another-design")?)
            .is_err()
    );
    other
        .bindings
        .annular
        .as_mut()
        .unwrap()
        .outer_radius
        .radius_constraint = 3;
    assert!(small.verify_native_edit(&other).is_err());
    let mut owner = read_program(&same_label, ID)?;
    owner.program.solid.as_mut().unwrap().sketch = "AnotherSketch".into();
    assert!(small.verify_native_edit(&owner).is_err());
    let mut missing = read_program(&same_label, ID)?;
    missing.bindings.annular = None;
    assert!(missing.verify_native_edit(&missing).is_err());
    Ok(())
}

#[test]
fn merge_checks_combined_wall_and_retains_distinct_native_and_view_dimensions() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    let archive = root.join("base.mcad");
    let base = roundtrip_archive(
        Design::import(&source(), None, ID, Options::default())?,
        &archive,
    )?;
    let native = root.join("native");
    let receipt = base.export(Target::Original, &native, false, false)?;
    let resized = Design::open(&archive)?.revise(Edits::from([("inner_radius".into(), 3.)]))?;
    let regenerated = root.join("regenerated");
    let emitted = resized.export(Target::Original, &regenerated, false, false)?;
    fs::copy(regenerated.join(emitted.file), native.join(receipt.file))?;
    let left = Design::open(&archive)?.accept(&native)?;
    assert_eq!(left.revision(), resized.revision());
    let rejected = root.join("rejected.mcad");
    for (n, invalid) in [[2.25, 3., 7.], [2.25, 2.95, 7.], [3.1, 5., 7.]]
        .into_iter()
        .enumerate()
    {
        let edited = root.join(format!("conflict{n}"));
        edit_view(&base, &edited, invalid)?;
        // A valid independent edit can conflict on the same input, or
        // collapse the wall when combined with the native inner radius.
        let right = Design::open(&archive)?.accept(&edited)?;
        assert!(
            base.reconcile(&left, &right)
                .and_then(|m| m.write(&rejected))
                .is_err()
        );
        assert!(base.reconcile(&right, &left).is_err());
        assert!(!rejected.exists());
    }
    for (n, invalid) in [[0., 5., 7.], [2.25, 5., 1e-9]].into_iter().enumerate() {
        let edited = root.join(format!("invalid{n}"));
        edit_view(&base, &edited, invalid)?;
        assert!(
            Design::open(&archive)?
                .accept(&edited)
                .and_then(|m| m.write(&rejected))
                .is_err()
        );
        assert!(!rejected.exists());
    }
    // Radius and pad length may coincide. Rewriting every equal number
    // would overwrite labels, placements or unrelated caches.
    let edited = root.join("recipient");
    edit_view(&base, &edited, [2.25, 7., 7.])?;
    let right = Design::open(&archive)?.accept(&edited)?;
    let merged = roundtrip_archive(base.reconcile(&left, &right)?, &root.join("merged.mcad"))?;
    assert_eq!(merged.revision(), base.reconcile(&right, &left)?.revision());
    let result = root.join("result");
    let receipt = merged.export(Target::Original, &result, false, false)?;
    check(&result.join(receipt.file), [3., 7., 7.])?;
    Ok(())
}

fn mutate(source: &Path, member: &str, from: &str, to: &str) -> Result<Vec<u8>> {
    let mut zip = ZipArchive::new(Cursor::new(load(source)?))?;
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    let mut found = false;
    for i in 0..zip.len() {
        let mut entry = zip.by_index(i)?;
        if entry.name()? == member {
            let mut old = String::new();
            entry.read_to_string(&mut old)?;
            let new = old.replacen(from, to, 1);
            assert_ne!(new, old);
            writer.start_file(member, SimpleFileOptions::default())?;
            writer.write_all(new.as_bytes())?;
            found = true;
        } else {
            writer.raw_copy_file(entry)?;
        }
    }
    assert!(found);
    Ok(writer.finish()?.into_inner())
}

#[test]
fn unsupported_sketch_does_not_fall_back_to_a_length_only_edit() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let archive = tmp.path().join("base.mcad");
    let base = roundtrip_archive(
        Design::import(&source(), None, ID, Options::default())?,
        &archive,
    )?;
    let native = tmp.path().join("native");
    let receipt = base.export(Target::Original, &native, false, false)?;
    let file = native.join(receipt.file);
    for (key, from, to) in [
        (
            "Document.xml",
            "Type=\"11\" Value=\"5.",
            "Type=\"11\" Value=\"6.",
        ),
        ("Document.xml", "Radius=\"2.25", "Radius=\"2.26"),
        ("Document.xml", "Type=\"11\"", "Type=\"11\" IsDriving=\"0\""),
        ("Document.xml", "Type=\"1\"", "Type=\"1\" IsActive=\"0\""),
        ("Document.xml", "FirstPos=\"3\"", "FirstPos=\"1\""),
        (
            "Document.xml",
            "Link value=\"Sketch\"",
            "Link value=\"Other\"",
        ),
        ("Document.xml", "CenterX=\"0.", "CenterX=\"1."),
        ("Document.xml", "App::PropertyLength", "App::PropertyAngle"),
        (
            "Document.xml",
            "d4af7970-b520-4feb-ae22-917d0a633e00",
            "00000000-0000-0000-0000-000000000000",
        ),
        (
            "Document.xml",
            "<Object name=\"Sketch\">",
            "<Object name=\"Sketch\" Touched=\"1\">",
        ),
        ("PartShape.brp", "2.25", "2.3"),
        ("PartShape1.brp", "2.25", "2.3"),
        ("PartShape2.brp", "2.25", "2.3"),
    ] {
        fs::write(&file, mutate(&source(), key, from, to)?)?;
        assert!(read_program(&file, ID).is_err(), "{key}: {from}");
        assert!(
            Design::open(&archive)?.accept(&native).is_err(),
            "accepted damaged native file at {key} / {from}"
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA"]
fn real_snapshots_and_alternate_constraint_order() -> Result<()> {
    let data = PathBuf::from(std::env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?);
    let mut unique = std::collections::BTreeSet::new();
    for project in ["reprap", "reprap-before", "reprap-fixed"] {
        for file in [
            PART,
            "spacer-9mm4.FCStd",
            "spacer-16mm4.FCStd",
            "washer-M4.FCStd",
        ] {
            let path = data.join("corpus").join(project).join("src").join(file);
            let scratch = tempfile::tempdir()?;
            let work = scratch.path();
            let base = roundtrip_archive(
                Design::import(&path, None, ID, Options::default())?,
                &work.join("base.mcad"),
            )?;
            let original = program(&base, &work.join("program"))?;
            unique.insert(original.source_sha256.clone());
            let ring = original.bindings.annular.as_ref().unwrap();
            if file == "washer-M4.FCStd" {
                assert!(ring.has_thumbnail);
                assert_eq!(ring.inner_radius.radius_constraint, 1);
            }
            let edited = work.join("recipient");
            edit_view(&base, &edited, [2.5, 5.5, 9.4])?;
            let changed = roundtrip_archive(base.accept(&edited)?, &work.join("changed.mcad"))?;
            let native = work.join("native");
            let receipt = changed.export(Target::Original, &native, false, false)?;
            let after = check(&native.join(receipt.file), [2.5, 5.5, 9.4])?;
            assert_eq!(after.bindings, original.bindings);
        }
    }
    assert_eq!(unique.len(), 4);
    Ok(())
}
