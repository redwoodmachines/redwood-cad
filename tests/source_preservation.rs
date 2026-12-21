//! Use the published RepRap spacer. Code below the generated boundary belongs
//! to the OpenSCAD user, even when there is no corresponding FreeCAD input.
use anyhow::Result;
use redwood_cad::design::{Design, Edits, Options, Target};
use std::{fs, path::Path};

fn spacer() -> Result<Design> {
    Design::import(
        Path::new("tests/fixtures/reprap/spacer-7mm.FCStd"),
        None,
        "mount/spacer",
        Options::default(),
    )
}

fn export_text(design: &Design, folder: &Path) -> Result<String> {
    let export = design.export(Target::Openscad, folder, false, false)?;
    Ok(fs::read_to_string(folder.join(export.file))?)
}

#[test]
fn recipient_source_has_revision_identity_and_round_trips_in_git() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    let base = spacer()?;
    let view = root.join("view");
    let original = export_text(&base, &view)?;
    let local = "// Workshop sketch · Ø\r\nwall_mm = rw_outer_radius - rw_inner_radius;\r\n";
    fs::write(view.join("interface.scad"), original.clone() + local)?;
    let accepted = spacer()?.accept(&view)?;
    assert_ne!(base.revision(), accepted.revision());
    assert_eq!(base.meta().source_sha256, accepted.meta().source_sha256);
    assert_eq!(base.meta().drivers, accepted.meta().drivers);
    assert_eq!(accepted.meta().parent.as_deref(), Some(base.revision()));
    assert!(accepted.meta().limitations.contains_key("recipient_code"));

    let package = root.join("part.mcad");
    let tree = root.join("git");
    accepted.write(&package)?;
    Design::open(&package)?.unpack(&tree)?;
    let latest = Design::open(&tree)?;
    latest.replay()?;
    let repacked = root.join("repacked.mcad");
    latest.write(&repacked)?;
    assert_eq!(fs::read(&package)?, fs::read(repacked)?);
    let unedited = root.join("unedited");
    let text = export_text(&latest, &unedited)?;
    assert!(text.ends_with(local));
    assert_eq!(latest.accept(&unedited)?.revision(), accepted.revision());
    fs::write(
        view.join("interface.scad"),
        original.replace("rw_pad_length = 7;", "rw_pad_length = 9.4;"),
    )?;
    assert!(Design::open(&package)?.accept(&view).is_err());
    let changed = accepted.revise(Edits::from([("pad_length".into(), 9.4)]))?;
    changed.replay()?;
    let updated = export_text(&changed, &root.join("updated"))?;
    assert!(updated.contains("rw_pad_length = 9.4;"));
    assert!(updated.ends_with(local));
    assert_eq!(changed.interface(Target::Openscad)?.inputs.len(), 3);
    Ok(())
}

#[test]
fn collaborator_changes_preserve_local_code_or_report_conflict() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    let base = spacer()?;
    let original = export_text(&base, &root.join("view"))?;
    let edit = |code: &str| -> Result<Design> {
        fs::write(root.join("view/interface.scad"), original.clone() + code)?;
        spacer()?.accept(&root.join("view"))
    };
    let tail = "wall_mm = rw_outer_radius - rw_inner_radius;\n";
    let a = edit(tail)?;
    let b = spacer()?.revise(Edits::from([("outer_radius".into(), 5.5)]))?;
    let merged = base.reconcile(&a, &b)?;
    assert_eq!(merged.revision(), base.reconcile(&b, &a)?.revision());
    assert_eq!(a.revision(), base.reconcile(&a, &a)?.revision());
    assert_eq!(merged.meta().source_sha256, b.meta().source_sha256);
    assert!(export_text(&merged, &root.join("merged"))?.ends_with(tail));
    let competing = edit("wall_mm = 3;\n")?;
    assert!(base.reconcile(&a, &competing).is_err());
    assert!(base.reconcile(&competing, &a).is_err());
    for invalid in [
        "rw_outer_radius = 7;\n",
        "include <uncertain.scad>\n",
        "module rw_part() {}\n",
        "// End Redwood\n",
    ] {
        assert!(edit(invalid).is_err(), "{invalid}");
    }
    Ok(())
}
