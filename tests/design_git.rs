//! Exercise Git's file selection and checkout transformations, then verify that
//! a native recipient belongs to the package receiving its edits. Git runs in
//! a temporary repository and never creates a commit or calls a remote.
use anyhow::{Context, Result, ensure};
use redwood_cad::{
    design::{Design, Options, Target},
    load,
};
use std::{
    env, fs,
    io::{Cursor, Read, Write},
    path::Path,
    process::Command,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

fn git(repo: &Path, args: &[&str]) -> Result<()> {
    let mut git = Command::new("git");
    // Ignore the caller's index, hooks, templates, LFS, and global attributes.
    git.current_dir(repo)
        .env_clear()
        .env("PATH", env::var_os("PATH").context("missing PATH")?)
        .env("HOME", repo)
        .env("GIT_CONFIG_NOSYSTEM", "1")
        .env("GIT_ATTR_NOSYSTEM", "1")
        .args([
            "-c",
            "core.autocrlf=true",
            "-c",
            "filter.upstream.required=true",
        ]);
    let result = git.args(args).output()?;
    ensure!(
        result.status.success(),
        "git {args:?} failed, {}",
        String::from_utf8_lossy(&result.stderr)
    );
    Ok(())
}

#[test]
fn design_survives_inherited_git_attributes_and_ignore_patterns() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let repo = tmp.path();
    git(repo, &["init", "-q"])?;
    // Simulate a parent repository that normally excludes generated CAD,
    // checks out CRLF, and requires an external filter for binary assets.
    fs::write(
        repo.join(".gitignore"),
        "*.bin\n*.json\n*.FCStd\n*.scad\n*.bak\n",
    )?;
    fs::write(
        repo.join(".gitattributes"),
        "* text eol=crlf ident\n*.bin filter=upstream\n*.FCStd filter=upstream\n",
    )?;
    let mut saved = Vec::new();
    for (dir, source, mm) in [
        ("spacer", "tests/fixtures/reprap/spacer-7mm.FCStd", false),
        ("hose", "tests/fixtures/hose/before.scad", true),
    ] {
        let design = Design::import(
            Path::new(source),
            None,
            dir,
            Options {
                assume_mm: mm,
                ..Default::default()
            },
        )?;
        let archive = repo.join(format!("{dir}.mcad"));
        design.write(&archive)?;
        Design::open(&archive)?.unpack(&repo.join(dir))?;
        saved.push((dir, source, design, archive));
    }
    // Only the package's own members may override the repository's ignore rules.
    fs::copy(
        "tests/fixtures/hose/mid.scad",
        repo.join("hose/auto-save.bak"),
    )?;
    // No "-f" override. The package must carry its own member rules.
    git(repo, &["add", "--", "spacer", "hose"])?;
    git(repo, &["checkout-index", "--all", "--prefix=checkout/"])?;
    ensure!(!repo.join("checkout/hose/auto-save.bak").exists());
    for (dir, source, design, archive) in saved {
        let restored = repo.join("checkout").join(dir);
        if dir == "hose" {
            // Git worktrees and submodules can use a regular .git file.
            git(
                repo,
                &[
                    "init",
                    "-q",
                    "--separate-git-dir",
                    "hose-index",
                    "checkout/hose",
                ],
            )?;
            ensure!(restored.join(".git").is_file());
        }
        let checked = Design::open(&restored)?;
        ensure!(
            load(&restored.join("source.bin"))? == load(Path::new(source))?,
            "Git changed native bytes of {source}"
        );
        assert_eq!(checked.revision(), design.revision());
        checked.replay()?;
        let second = repo.join(format!("{dir}-restored.mcad"));
        checked.write(&second)?;
        ensure!(
            load(&archive)? == load(&second)?,
            "Git changed packed {dir}"
        );
    }
    Ok(())
}
// Apply the exact two bore edits in the next upstream mo271 revision.
fn fit_hose(bytes: &[u8]) -> Result<Vec<u8>> {
    let mut old = ZipArchive::new(Cursor::new(bytes))?;
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    for i in 0..old.len() {
        let mut f = old.by_index(i)?;
        if f.name()? != "Document.xml" {
            out.raw_copy_file(f)?;
            continue;
        }
        let mut xml = String::new();
        f.read_to_string(&mut xml)?;
        for (before, after) in [("=43mm", "=43.5mm"), ("=44.4mm", "=45.1mm")] {
            ensure!(xml.matches(before).count() == 1, "ambiguous {before}");
            xml = xml.replace(before, after);
        }
        out.start_file("Document.xml", SimpleFileOptions::default())?;
        out.write_all(xml.as_bytes())?;
    }
    Ok(out.finish()?.into_inner())
}

#[test]
fn freecad_edit_follows_the_recipient_document_even_with_identical_sources() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let import = |id: &str| {
        Design::import(
            Path::new("tests/fixtures/hose/before.scad"),
            None,
            id,
            Options {
                assume_mm: true,
                ..Default::default()
            },
        )
    };
    let left = import("left")?;
    let right = import("right")?;
    assert_ne!(left.revision(), right.revision());
    let a = tmp.path().join("a");
    let b = tmp.path().join("b");
    let export_a = left.export(Target::Freecad, &a, false, false)?;
    let export_b = right.export(Target::Freecad, &b, false, false)?;
    let edited = fit_hose(&load(&b.join(&export_b.file))?)?;
    fs::write(b.join(&export_b.file), &edited)?;
    let result = right.accept(&b)?;
    let out = tmp.path().join("result");
    let source = result.export(Target::Original, &out, false, false)?;
    ensure!(
        load(&out.join(source.file))? == include_bytes!("fixtures/hose/mid.scad"),
        "legitimate native update didn't reproduce the next upstream source"
    );
    // Keep A's original receipt. A common Save As mistake replaces just
    // its FreeCAD document with B's edited copy.
    fs::write(a.join(&export_a.file), edited)?;
    ensure!(
        left.accept(&a).is_err(),
        "accepted a foreign FreeCAD document with another package's receipt"
    );
    Ok(())
}

#[test]
#[ignore = "requires the collected P4Enclosures project"]
fn same_source_openscad_edit_is_bound_to_its_design() -> Result<()> {
    let data = env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA to the GitHub dataset")?;
    let source = Path::new(&data).join("corpus/p4/p4_pico/display_5in_dsi.sc");
    let left = Design::import(&source, None, "left", Options::default())?;
    let right = Design::import(&source, None, "right", Options::default())?;
    let tmp = tempfile::tempdir()?;
    let a = tmp.path().join("a");
    let b = tmp.path().join("b");
    let export_a = left.export(Target::Openscad, &a, false, false)?;
    let export_b = right.export(Target::Openscad, &b, false, false)?;
    let saved = b.join(export_b.file);
    let edit = fs::read_to_string(&saved)?.replace("rw_panel_t = 5.6;", "rw_panel_t = 5;");
    fs::write(saved, &edit)?;
    assert_eq!(right.accept(&b)?.meta().drivers["panel_t"].value, 5.);
    fs::write(a.join(export_a.file), edit)?;
    assert!(left.accept(&a).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected SparkFun project"]
fn package_discloses_inconsistent_physical_measurements() -> Result<()> {
    let data = env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA to the GitHub dataset")?;
    let root = Path::new(&data).join("components/sparkfun/production_parts/semiconductors/IC_SMD");
    for (file, flag) in [
        ("WSON/WSON-8/stl/WSON-8-PAD.STL", "volume_bounds"),
        (
            "LGA/LGA-16-3X3/source_solidworks/LGA-16_3x3x1mm.SLDPRT",
            "centroid_bounds",
        ),
    ] {
        let raw = root.join(file);
        let design = Design::import(
            &raw,
            None,
            file,
            Options {
                assume_mm: true,
                ..Default::default()
            },
        )?;
        ensure!(
            design.meta().limitations.contains_key(flag),
            "missing {flag} for {file}"
        );
        let tmp = tempfile::tempdir()?;
        let out = tmp.path().join("source");
        let receipt = design.export(Target::Original, &out, false, false)?;
        ensure!(load(&out.join(receipt.file))? == load(&raw)?);
    }
    Ok(())
}
