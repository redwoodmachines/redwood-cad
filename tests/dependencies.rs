//! Only the original GitHub files supply links. Small captures preserve the
//! upstream directory layout, including case mismatches in the Thor project.
use anyhow::{Context, Result};
use redwood_cad::{
    dependencies::{Status, analyze, inspect},
    snapshot,
};
use std::{
    collections::BTreeSet,
    env, fs,
    path::{Path, PathBuf},
};

fn subset(work: &Path, collection: &str, files: &[&str]) -> Result<PathBuf> {
    let data =
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?).join(collection);
    let source = work.join("source");
    for name in files {
        let dest = source.join(name);
        fs::create_dir_all(dest.parent().context("missing parent")?)?;
        fs::copy(data.join(name), dest).with_context(|| format!("copy {name}"))?;
    }
    let tree = work.join("snapshot");
    snapshot::capture(&source, &tree, false, &[])?;
    Ok(tree)
}

#[test]
fn standalone_spacer_requires_a_verified_inventory() -> Result<()> {
    let work = tempfile::tempdir()?;
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/reprap");
    let tree = work.path().join("snapshot");
    let manifest = snapshot::capture(&source, &tree, false, &[])?;
    let report = analyze(&tree, &manifest, None)?;
    let part = "spacer-7mm.FCStd";
    assert!(report.closed(part));
    assert_eq!(report.closure(part)?, BTreeSet::from([part.to_owned()]));
    assert!(!report.closed("README.md"));
    assert!(!report.closed("absent.FCStd"));
    assert!(report.dependents(part).is_empty());
    assert!(inspect(&tree, Some("../reprap")).is_err());

    // Another valid upstream part still invalidates this pinned snapshot.
    fs::copy(
        source.join("spacer-9mm4.FCStd"),
        tree.join("sources").join(part),
    )?;
    assert!(inspect(&tree, None).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn lmn_links_obey_owner_paths_and_project_boundaries() -> Result<()> {
    let work = tempfile::tempdir()?;
    let top = "lmn-before/top_layer/top_layer.FCStd";
    let master = "lmn-before/master.FCStd";
    let bottom = "lmn-before/3D_printed_parts/bottom_layer/bottom_layer_after_split.FCStd";
    let sibling = "lmn-before-touch/top_layer/top_layer.FCStd";
    let tree = subset(work.path(), "corpus", &[top, master, bottom, sibling])?;
    let report = inspect(&tree, Some("lmn-before"))?;
    assert_eq!(report.references.len(), 2);
    assert!(report.has_exact(top, master));
    assert!(report.closed(top));
    assert_eq!(
        report.closure(top)?,
        BTreeSet::from([top.to_owned(), master.to_owned()])
    );
    let matched = report
        .references
        .iter()
        .find(|r| r.owner == top)
        .context("missing LMN link")?;
    assert_eq!(matched.resolved.as_deref(), Some(master));
    assert_eq!(
        matched.target_sha256,
        Some(redwood_cad::digest(&fs::read(
            tree.join("sources").join(master)
        )?))
    );
    assert!(!report.closed(sibling));
    assert_eq!(report.dependents(master), BTreeSet::from([top.to_owned()]));

    // The bottom panel spells the same link from one directory deeper.
    assert!(!report.has_exact(bottom, master));
    assert!(!report.closed(bottom));
    assert!(report.references.iter().any(|r| {
        r.owner == bottom && r.raw == "../master.FCStd" && r.status == Status::Missing
    }));
    let narrow = inspect(&tree, Some("lmn-before/top_layer"))?;
    assert_eq!(narrow.references.len(), 1);
    assert_eq!(narrow.references[0].status, Status::Escaping);
    assert!(!narrow.has_exact(top, master));
    assert!(!narrow.closed(top));
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn thor_case_mismatch_propagates_to_the_parent_assembly() -> Result<()> {
    let work = tempfile::tempdir()?;
    let assembly = "thor/freecad-src/Assembly.FCStd";
    let arm = "thor/freecad-src/AssemblyArt2.FCStd";
    let pulley = "thor/freecad-src/Art3TensionerPulley.fcstd";
    let tree = subset(work.path(), "robotics", &[assembly, arm, pulley])?;
    let report = inspect(&tree, Some("thor"))?;
    let reference = report
        .references
        .iter()
        .find(|r| r.owner == arm && r.raw == "Art3TensionerPulley.FCStd")
        .context("missing original Thor pulley link")?;
    assert_eq!(reference.status, Status::CaseOnly);
    assert_eq!(reference.candidates, [pulley]);
    assert!(!report.has_exact(arm, pulley));
    assert!(report.closure(arm).is_err());
    assert!(report.has_exact(assembly, arm));
    assert!(report.closed(pulley));
    assert!(!report.closed(arm));
    assert!(!report.closed(assembly));
    assert_eq!(
        report.dependents(pulley),
        BTreeSet::from([arm.to_owned(), assembly.to_owned()])
    );
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn prusa_exact_first_hop_requires_the_transitive_includes() -> Result<()> {
    let idler = "prusa/Printed-Parts/SCAD/x-end-idler.scad";
    let end = "prusa/Printed-Parts/SCAD/x-end.scad";
    let bearing = "prusa/Printed-Parts/SCAD/bearing.scad";
    let holes = "prusa/Printed-Parts/SCAD/polyholes.scad";
    let files = [idler, end, bearing, holes];
    for n in [3, 4] {
        let work = tempfile::tempdir()?;
        let tree = subset(work.path(), "corpus", &files[..n])?;
        let report = inspect(&tree, Some("prusa"))?;
        assert!(report.has_exact(idler, end));
        assert!(report.has_exact(end, bearing));
        assert_eq!(report.closed(idler), n == 4);
        if n == 4 {
            assert_eq!(
                report.closure(idler)?,
                files.into_iter().map(String::from).collect()
            );
            // polyholes.scad is included both directly and via bearing.scad.
            assert_eq!(
                report.dependents(holes),
                BTreeSet::from([idler.to_owned(), end.to_owned(), bearing.to_owned()])
            );
        } else {
            assert!(report.incomplete.contains(idler));
            assert!(report.closure(idler).is_err());
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected projects"]
fn solidworks_windows_paths_stay_unresolved_on_every_host() -> Result<()> {
    let work = tempfile::tempdir()?;
    let assembly = "umbilical/V0-Umbilical/CAD/Toolhead_PCB/Toolhead_PCB.SLDASM";
    let tree = subset(work.path(), "corpus", &[assembly])?;
    let report = inspect(&tree, Some("umbilical"))?;
    assert_eq!(report.references.len(), 4);
    assert!(!report.closed(assembly));
    for link in &report.references {
        assert_eq!(link.owner, assembly);
        assert!(link.raw.starts_with("C:\\"));
        assert_eq!(link.status, Status::Absolute);
        assert!(link.resolved.is_none() && link.candidates.is_empty());
    }
    Ok(())
}
