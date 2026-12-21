//! Published files supply all geometry. The two branches split the actual
//! upstream edits so the full source of the next commit is an independent check.
use anyhow::{Context, Result};
use redwood_cad::{
    design::{Design, Edits, Header, Options, Target},
    digest, json, load,
};
use std::{
    env, fs,
    path::{Path, PathBuf},
};

const ID: &str = "mo271/models/hose_adapter";
const SAW: &str = "adapter_inner_diameter_saw";
const VAC: &str = "adapter_inner_diameter_vacuum";

fn hose() -> Result<Design> {
    Design::import(
        Path::new("tests/fixtures/hose/before.scad"),
        None,
        ID,
        Options {
            assume_mm: true,
            ..Default::default()
        },
    )
}

fn edit(key: &str, value: f64) -> Edits {
    Edits::from([(key.into(), value)])
}

#[test]
fn reconcile_split_changes_to_two_successive_published_files() -> Result<()> {
    let mut base = hose()?;
    for (fixture, (a, x), (b, y)) in [
        ("mid", (SAW, 43.5), (VAC, 45.1)),
        ("after", (SAW, 37.16), ("epsilon", 0.025)),
    ] {
        let temp = tempfile::tempdir()?;
        let file = temp.path().join("base.mcad");
        base.write(&file)?;
        let left = Design::open(&file)?.revise(edit(a, x))?;
        let right = Design::open(&file)?.revise(edit(b, y))?;
        assert_eq!(left.delta(&right)?.declared_relation, "siblings");
        let merged = base.reconcile(&left, &right)?;
        merged.replay()?;
        assert_eq!(merged.revision(), base.reconcile(&right, &left)?.revision());
        let delta = base.delta(&merged)?;
        assert_eq!(delta.declared_relation, "after_is_child");
        assert_eq!(delta.after.parent.as_deref(), Some(base.revision()));
        assert_eq!(delta.drivers.len(), 2);
        for (key, value) in [(a, x), (b, y)] {
            let change = &delta.drivers[key];
            assert_eq!(change.before.as_ref(), Some(&base.meta().drivers[key]));
            assert_eq!(change.after.as_ref().unwrap().value, value);
            assert_eq!(change.after.as_ref().unwrap().unit, "mm");
        }
        let expected = fs::read(format!("tests/fixtures/hose/{fixture}.scad"))?;
        assert_eq!(delta.after.source_sha256, digest(&expected));
        assert_eq!(
            delta.members["source.bin"].after.as_ref().unwrap().sha256,
            digest(&expected)
        );
        let out = temp.path().join("native");
        let receipt = merged.export(Target::Original, &out, false, false)?;
        assert_eq!(load(&out.join(receipt.file))?, expected);
        assert_eq!(json(&delta)?, json(&Design::open(&file)?.delta(&merged)?)?);
        base = merged;
    }
    Ok(())
}

#[test]
fn spacer_accepts_equal_and_one_sided_changes_but_reports_both_lengths() -> Result<()> {
    let spacer = || {
        Design::import(
            Path::new("tests/fixtures/reprap/spacer-7mm.FCStd"),
            None,
            "reprap/spacer",
            Options::default(),
        )
    };
    let base = spacer()?;
    let left = spacer()?.revise(edit("pad_length", 9.4))?;
    let right = spacer()?.revise(edit("pad_length", 16.4))?;
    for (a, b, expected) in [
        (&base, &base, &base),
        (&base, &left, &left),
        (&left, &base, &left),
        (&left, &left, &left),
    ] {
        assert_eq!(base.reconcile(a, b)?.revision(), expected.revision());
    }
    let error = base
        .reconcile(&left, &right)
        .err()
        .context("unexpected merge")?
        .to_string();
    assert!(
        error.contains("pad_length (mm), base 7, left 9.4, right 16.4"),
        "{error}"
    );
    let unrelated = hose()?;
    assert!(base.delta(&unrelated).is_err());
    assert!(base.reconcile(&left, &unrelated).is_err());
    let grandchild = left.revise(edit("pad_length", 16.4))?;
    assert!(base.reconcile(&base, &grandchild).is_err());
    Ok(())
}

#[test]
fn disjoint_inputs_cannot_remove_an_existing_wall() -> Result<()> {
    let left = hose()?.revise(edit(SAW, 47.))?;
    let right = hose()?.revise(edit("min_wall_thickness", 1.))?;
    let error = hose()?
        .reconcile(&left, &right)
        .err()
        .context("unexpected merge")?;
    assert!(
        format!("{error:#}").contains("continuous wall"),
        "{error:#}"
    );
    Ok(())
}

#[test]
fn distinct_native_zero_literals_conflict_in_either_order() -> Result<()> {
    let positive = hose()?.revise(edit("epsilon", 0.))?;
    let negative = hose()?.revise(edit("epsilon", -0.))?;
    assert_ne!(positive.meta().source_sha256, negative.meta().source_sha256);
    assert!(positive.delta(&negative)?.drivers.contains_key("epsilon"));
    let base = hose()?;
    assert!(base.reconcile(&positive, &negative).is_err());
    assert!(base.reconcile(&negative, &positive).is_err());
    Ok(())
}

#[test]
fn switching_a_zero_literal_survives_cli_native_return_and_merge() -> Result<()> {
    for (old, new, from, to) in [(0., -0_f64, "0", "-0"), (-0., 0_f64, "-0", "0")] {
        let temp = tempfile::tempdir()?;
        let root = temp.path();
        let base = hose()?.revise(edit("epsilon", old))?;
        let archive = root.join("base.mcad");
        let command = root.join("edited.mcad");
        base.write(&archive)?;
        let result = std::process::Command::new(env!("CARGO_BIN_EXE_redwood-cad"))
            .arg("revise")
            .arg(&archive)
            .args(["--set", &format!("epsilon={to}"), "--out"])
            .arg(&command)
            .output()?;
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
        let changed = Design::open(&command)?;
        changed.replay()?;
        assert_eq!(changed.meta().parent.as_deref(), Some(base.revision()));
        assert_eq!(
            changed.meta().drivers["epsilon"].value.to_bits(),
            new.to_bits()
        );
        assert_eq!(
            changed.revision(),
            base.reconcile(&base, &changed)?.revision()
        );
        assert_eq!(
            changed.revision(),
            base.reconcile(&changed, &base)?.revision()
        );
        let view = root.join("original");
        let source = base.export(Target::Original, &view, false, false)?;
        let file = view.join(source.file);
        let text = fs::read_to_string(&file)?;
        // Native returns may carry both a new sign and a distinct spelling.
        let literal = if new.is_sign_negative() {
            "-0.00"
        } else {
            "+0e0"
        };
        let spelled = text.replace(
            &format!("epsilon = {from};"),
            &format!("epsilon = {literal};"),
        );
        fs::write(&file, &spelled)?;
        let exact = Design::open(&archive)?.accept(&view)?;
        assert_eq!(
            exact.meta().drivers["epsilon"].value.to_bits(),
            new.to_bits()
        );
        assert_eq!(exact.meta().source_sha256, digest(spelled.as_bytes()));
        exact.replay()?;
        let edited = text.replace(&format!("epsilon = {from};"), &format!("epsilon = {to};"));
        assert_ne!(text, edited);
        fs::write(file, &edited)?;
        let returned = base.accept(&view)?;
        assert_eq!(changed.revision(), returned.revision());
        assert_eq!(returned.meta().source_sha256, digest(edited.as_bytes()));
        assert_eq!(
            returned.revise(edit("epsilon", old))?.meta().source_sha256,
            source.sha256
        );
    }
    Ok(())
}

#[test]
fn individually_exportable_edits_can_break_the_combined_freecad_view() -> Result<()> {
    // Only the sum of these two inputs falls below FreeCAD's length tolerance.
    let left = hose()?.revise(edit("epsilon", 0.))?;
    let right = hose()?.revise(edit("saw_side_adapter_length", 5e-8))?;
    let error = hose()?
        .reconcile(&left, &right)
        .err()
        .context("lost FreeCAD export")?;
    assert!(
        error.to_string().contains("break Freecad export"),
        "{error:#}"
    );
    Ok(())
}

#[test]
fn replayable_native_change_cannot_be_discarded_by_claiming_a_parent() -> Result<()> {
    let base = hose()?;
    let temp = tempfile::tempdir()?;
    let source = temp.path().join(&base.meta().name);
    let mut native = fs::read("tests/fixtures/hose/mid.scad")?;
    // One extra line ending is opaque to the driver table.
    native.push(b'\n');
    fs::write(&source, native)?;
    let imported = Design::import(&source, None, ID, base.meta().options.clone())?;
    assert_eq!(base.delta(&imported)?.declared_relation, "unlinked");
    let dir = temp.path().join("branch");
    imported.unpack(&dir)?;
    let path = dir.join("design.json");
    let mut h: Header = serde_json::from_slice(&load(&path)?)?;
    h.design.parent = Some(base.revision().into());
    h.revision = digest(&json(&h.design)?);
    fs::write(&path, json(&h)?)?;
    let branch = Design::open(&dir)?;
    branch.replay()?;
    assert_eq!(base.delta(&branch)?.declared_relation, "after_is_child");
    let error = base
        .reconcile(&base, &branch)
        .err()
        .context("lost line ending")?;
    assert!(
        error
            .to_string()
            .contains("outside the reproducible driver edits"),
        "{error:#}"
    );
    Ok(())
}

#[test]
#[ignore = "requires the collected P4 and LMN project histories"]
fn authored_and_linked_changes_show_removed_drivers_and_both_sources() -> Result<()> {
    let root = PathBuf::from(env::var_os("REDWOOD_DATA").context("missing corpus")?).join("corpus");
    let crowd = |folder: &str| {
        Design::import(
            &root.join(folder).join("crowpanel_7/crowpanel_7_case.sc"),
            None,
            "crowpanel",
            Options::default(),
        )
    };
    let (old, new) = (crowd("p4-before")?, crowd("p4")?);
    let delta = old.delta(&new)?;
    let gap = &delta.drivers["plate_gap"];
    assert_eq!(gap.before.as_ref().unwrap().value, 0.35);
    assert!(gap.after.is_none());
    assert!(new.delta(&old)?.drivers["plate_gap"].before.is_none());

    let panel = || {
        Design::import(
            &root.join("lmn-before/top_layer/top_layer.FCStd"),
            Some(&root.join("lmn-before/master.FCStd")),
            "lmn/top",
            Options::default(),
        )
    };
    let changed = panel()?.revise(edit("top_layer_thickness", 4.25))?;
    let delta = panel()?.delta(&changed)?;
    assert_ne!(delta.before.master_sha256, delta.after.master_sha256);
    assert_ne!(delta.before.source_sha256, delta.after.source_sha256);
    assert!(delta.members.contains_key("master.FCStd"));
    Ok(())
}
