//! Offline regression tests use the original RepRap-XY authoring files and reference export.
use anyhow::Result;
use redwood_cad::{
    design::{Design, Edits, Options, Target},
    digest, interpret, load, review, snapshot,
};
use std::{
    fs,
    path::{Path, PathBuf},
};

fn part(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/reprap")
        .join(name)
}
const SMALL: &str = "spacer-7mm.FCStd";
const MEDIUM: &str = "spacer-9mm4.FCStd";
const LARGE: &str = "spacer-16mm4.FCStd";
const REFERENCE: &str = "spacer-9mm4.step";

#[test]
fn native_and_two_recipient_edits() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let root = tmp.path();
    let spacer = |file| Design::import(&part(file), None, "mount/spacer", Options::default());
    let a = spacer(SMALL)?;
    let base = root.join("original.mcad");
    a.write(&base)?;
    let editor = root.join("openscad");
    let view = a.export(Target::Openscad, &editor, false, false)?;
    let unchanged = Design::open(&base)?.accept(&editor)?;
    unchanged.replay()?;
    let check = root.join("unchanged.mcad");
    unchanged.write(&check)?;
    assert!(load(&base)? == load(&check)?, "no-op changed the archive");
    let edit = editor.join(view.file);
    let scad = fs::read_to_string(&edit)?;
    let residual = "own_wall = rw_outer_radius - rw_inner_radius;\n";
    let length = spacer(MEDIUM)?.meta().drivers["pad_length"].value;
    fs::write(
        &edit,
        scad.replace("rw_pad_length = 7;", &format!("rw_pad_length = {length};")) + residual,
    )?;
    let next = Design::open(&base)?.accept(&editor)?;
    assert_ne!(a.revision(), next.revision());
    assert_eq!(next.meta().parent.as_deref(), Some(a.revision()));
    assert_eq!(next.meta().drivers["pad_length"].value, length);
    let child = root.join("edited.mcad");
    next.write(&child)?;
    Design::open(&child)?.replay()?;
    let native = root.join("freecad");
    let file = native.join(next.export(Target::Original, &native, false, false)?.file);
    let fresh = interpret(&file, &load(&file)?, false)?;
    let expected = interpret(&part(REFERENCE), &load(&part(REFERENCE))?, false)?;
    let observed = fresh.single_part().unwrap().shape.volume_mm3.unwrap();
    assert!((observed - expected.single_part().unwrap().shape.volume_mm3.unwrap()).abs() < 1e-5);
    // Published variants carry measured dimensions and distinct document labels.
    for variant in [MEDIUM, LARGE] {
        fs::copy(part(variant), &file)?;
        assert!(Design::open(&child)?.accept(&native).is_err());
    }
    let height = spacer(LARGE)?.meta().drivers["pad_length"].value;
    let tall = Design::open(&base)?.revise(Edits::from([("pad_length".into(), height)]))?;
    let same_document = root.join("tall");
    let tall_view = tall.export(Target::Original, &same_document, false, false)?;
    fs::copy(same_document.join(tall_view.file), &file)?;
    let returned = Design::open(&child)?.accept(&native)?;
    returned.replay()?;
    assert_eq!(returned.meta().parent.as_deref(), Some(next.revision()));
    assert_eq!(returned.meta().drivers["pad_length"].value, height);
    let last = root.join("returned");
    let original = returned.export(Target::Original, &last, false, false)?;
    assert_eq!(load(&last.join(original.file))?, load(&file)?);
    let last_scad = root.join("returned-scad");
    let scad = returned.export(Target::Openscad, &last_scad, false, false)?;
    let projection = last_scad.join(scad.file);
    let text = fs::read_to_string(&projection)?;
    assert!(text.ends_with(residual));
    assert!(text.contains(&format!("rw_pad_length = {height};")));
    fs::write(
        &projection,
        text.replace("rw_inner_radius = 2.25;", "rw_inner_radius = 2.5;"),
    )?;
    let follow_up = returned.accept(&last_scad)?;
    follow_up.replay()?;
    assert_eq!(follow_up.meta().drivers["pad_length"].value, height);
    assert_eq!(follow_up.meta().drivers["inner_radius"].value, 2.5);
    let final_native = root.join("follow-up");
    let receipt = follow_up.export(Target::Original, &final_native, false, false)?;
    let file_after = final_native.join(receipt.file);
    let body = interpret(&file_after, &load(&file_after)?, false)?;
    let expected = std::f64::consts::PI * (25. - 2.5 * 2.5) * height;
    let observed = body.single_part().unwrap().shape.volume_mm3.unwrap();
    assert!((observed - expected).abs() < 1e-8);

    let earlier = root.join("earlier");
    let old = a.export(Target::Original, &earlier, false, false)?;
    fs::copy(&file, earlier.join(old.file))?;
    let competing = Design::open(&base)?.accept(&earlier)?;
    assert!(a.reconcile(&next, &competing).is_err());
    let no_tail = Design::open(&base)?.revise(Edits::from([("pad_length".into(), length)]))?;
    let conflict = a
        .reconcile(&no_tail, &competing)
        .err()
        .expect("competing lengths");
    assert!(conflict.to_string().contains("pad_length"), "{conflict:#}");
    assert!(Design::open(&child)?.accept(&editor).is_err());
    assert!(Design::open(&child)?.accept(&earlier).is_err());
    assert_eq!(Design::open(&child)?.revision(), next.revision());
    Ok(())
}

#[test]
fn protected_rules_and_invalid_edits_do_not_publish() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let base = tmp.path().join("spacer.mcad");
    let design = Design::import(&part(SMALL), None, "spacer", Options::default())?;
    design.write(&base)?;
    let editor = tmp.path().join("openscad");
    let view = design.export(Target::Openscad, &editor, false, false)?;
    let edited = editor.join(view.file);
    let before = fs::read_to_string(&edited)?;
    let out = tmp.path().join("result");
    for after in [
        before.replace("rw_inner_radius = 2.25", "rw_inner_radius = 5"),
        before.replace("linear_extrude", "rotate_extrude"),
        before.replace("= 7;", "= -1;"),
        before.replace("= 7;", "= 1e999;"),
        before.clone() + "rw_pad_length = 99;\n",
        before.clone() + "module rw_part() { }\n",
        before.clone() + "include <other.scad>\n",
        before.clone() + "use <other.scad>\n",
    ] {
        assert_ne!(before, after);
        fs::write(&edited, after)?;
        assert!(Design::open(&base)?.accept(&editor).is_err());
        assert_eq!(Design::open(&base)?.revision(), design.revision());
    }
    let reference = Design::import(&part(REFERENCE), None, "unknown", Options::default())?;
    assert!(reference.meta().drivers.is_empty());
    assert!(
        reference
            .export(Target::Openscad, &out, false, false)
            .is_err()
    );
    assert!(!out.exists());
    Ok(())
}
#[test]
fn snapshot_replays_and_rejects_changed_views_and_missing_endpoints() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let source = part("");
    let capture = |dest: &str, pairs: &[String]| {
        snapshot::capture(&source, &tmp.path().join(dest), false, pairs)
    };
    assert!(capture("dangling", &[format!("{SMALL}=absent")]).is_err());
    assert!(
        capture(
            "cycle",
            &[
                format!("{MEDIUM}={REFERENCE}"),
                format!("{REFERENCE}={MEDIUM}")
            ]
        )
        .is_err()
    );
    let tree = tmp.path().join("captured");
    let snapshot = capture("captured", &[format!("{MEDIUM}={REFERENCE}")])?;
    assert!(capture("captured", &[]).is_err());
    assert_eq!(snapshot.exports.len(), 1);
    assert_eq!(
        snapshot.exports[0].to_sha256,
        digest(&load(&part(REFERENCE))?)
    );
    snapshot::verify(&tree, true)?;
    let second = tmp.path().join("incremental");
    snapshot::capture_incremental(
        &source,
        &second,
        false,
        &[format!("{MEDIUM}={REFERENCE}")],
        Some(&tree),
    )?;
    assert_eq!(
        load(&tree.join("redwood.json"))?,
        load(&second.join("redwood.json"))?
    );
    assert!(
        snapshot::capture_incremental(
            &source,
            &tmp.path().join("wrong-units"),
            true,
            &[],
            Some(&tree)
        )
        .is_err()
    );
    let originals = tmp.path().join("restored");
    snapshot::restore(&tree, &originals)?;
    for name in snapshot.files.keys() {
        assert_eq!(load(&originals.join(name))?, load(&part(name))?);
    }
    let original = load(&tree.join("redwood.json"))?;
    let mut edited: serde_json::Value = serde_json::from_slice(&original)?;
    edited["files"][SMALL]["status"] = "opaque".into();
    fs::write(tree.join("redwood.json"), redwood_cad::json(&edited)?)?;
    assert!(snapshot::verify(&tree, false).is_err());
    fs::write(tree.join("redwood.json"), original)?;
    fs::write(tree.join(format!("views/{SMALL}.json")), b"{}")?;
    assert!(
        snapshot::capture_incremental(
            &source,
            &tmp.path().join("bad-cache"),
            false,
            &[],
            Some(&tree)
        )
        .is_err()
    );
    assert!(snapshot::verify(&tree, false).is_err());
    assert!(snapshot::restore(&tree, &tmp.path().join("unsafe")).is_err());
    Ok(())
}
#[test]
fn native_revision_change_and_no_invented_step_history() -> Result<()> {
    let read = |s: &str| interpret(&part(s), &load(&part(s))?, false);
    let a = read(SMALL)?;
    let b = read(MEDIUM)?;
    let c = read(REFERENCE)?;
    assert_eq!(a.features.len(), 2);
    assert!(c.features.is_empty());
    let delta = review::diff(&a, &b);
    assert_eq!(delta.changed_measurements.len(), 1);
    assert!(
        delta
            .parameters
            .iter()
            .any(|p| p.key.ends_with("#Pad:Length"))
    );
    Ok(())
}

#[test]
fn committed_variants_compare_without_touching_the_checkout() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let repo = tmp.path().join("repo");
    fs::create_dir(&repo)?;
    let git = |args: &[&str]| -> Result<Vec<u8>> {
        let out = std::process::Command::new("git")
            .current_dir(&repo)
            .args([
                "-c",
                "core.hooksPath=/dev/null",
                "-c",
                "user.name=CAD test",
                "-c",
                "user.email=test@redwood.invalid",
            ])
            .args(args)
            .output()?;
        anyhow::ensure!(
            out.status.success(),
            "git failed {}",
            String::from_utf8_lossy(&out.stderr)
        );
        Ok(out.stdout)
    };
    git(&["init", "--quiet", "--initial-branch=ray/fixture"])?;
    for name in [SMALL, MEDIUM] {
        let source = tmp.path().join(name);
        fs::create_dir(&source)?;
        fs::copy(part(name), source.join("spacer.FCStd"))?;
        let snap = tmp.path().join(format!("snap-{name}"));
        let manifest = snapshot::capture(&source, &snap, false, &[])?;
        for path in [
            ".gitattributes",
            "redwood.json",
            "sources/spacer.FCStd",
            "views/spacer.FCStd.json",
        ] {
            let dest = repo.join(path);
            fs::create_dir_all(dest.parent().unwrap())?;
            fs::copy(snap.join(path), dest)?;
        }
        assert_eq!(manifest.files.len(), 1);
        git(&["add", "--force", "--all"])?;
        git(&["commit", "--quiet", "--no-gpg-sign", "-m", name])?;
    }
    let id = git(&["rev-parse", "HEAD"])?;
    let out = redwood_cad::history::compare(&repo, "HEAD~1", "HEAD")?;
    let change = &out.differences["spacer.FCStd"];
    assert_eq!(change.before_sha256, digest(&load(&part(SMALL))?));
    assert_eq!(change.after_sha256, digest(&load(&part(MEDIUM))?));
    assert_eq!(change.changed_measurements.len(), 1);
    assert_eq!(git(&["rev-parse", "HEAD"])?, id);
    assert!(git(&["status", "--porcelain"])?.is_empty());
    assert!(redwood_cad::history::compare(&repo, "HEAD~200", "HEAD").is_err());
    Ok(())
}
