//! All documents come from the two pinned revisions of the wall fixture.
//! Negative controls mutate copies in memory and never reach a native host.
use super::*;
use std::{
    fs,
    io::{Cursor, Read, Write},
    path::PathBuf,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

fn sources() -> Result<[Vec<u8>; 2]> {
    let root =
        PathBuf::from(std::env::var_os("MCAD_SHELL_FIXTURES").context("set MCAD_SHELL_FIXTURES")?);
    let fetch = |slug: &str| fs::read(root.join(slug).join("pironman wallmount.FCStd"));
    let old = fetch("wall-e3a2c8b")?;
    let current = fetch("wall-30e3b97")?;
    assert_eq!(
        digest(&old),
        "0fa61c2c4b037363c89fe4696c0af34e43fe0aa6e6ff185039d020e2be94b90a"
    );
    assert_eq!(
        digest(&current),
        "385c43674836e04b790eb2714452381a6792ecd02fa05de848a038e8daa777da"
    );
    Ok([old, current])
}
#[test]
#[ignore = "set MCAD_SHELL_FIXTURES to the disclosed GitHub source set"]
fn recover_solved_relationships() -> Result<()> {
    for src in sources()? {
        let (program, bodies) = inspect("wall", &src)?;
        assert_eq!(program.drivers_mm.len(), 9);
        assert_eq!(
            program
                .sketches
                .values()
                .map(|s| s.constraints.len())
                .sum::<usize>(),
            28
        );
        assert_eq!(bodies.len(), 5);
        assert!(near(bodies["Pocket"].volume_mm3, 33209.809294599));
        let mut edited = program.drivers_mm.clone();
        edited.insert("Pad001_length".into(), 20.1);
        edited.insert("Pad_length".into(), 13.1);
        let before = program.model.measured(&edited)?;
        assert!(near(before[3].volume, 33309.409294599));
        for bore in &program.model.bores {
            assert!(near(bore.center_xz[1].get(&edited)?, 24.2));
        }
        edited.insert("Sketch002_c3".into(), 80.1);
        assert!(near(
            program.model.measured(&edited)?[3].volume,
            before[3].volume
        ));
        assert!(near(
            program.model.bores[0].center_xz[0].get(&edited)?,
            -40.05
        ));
        edited.insert("Sketch002_c3".into(), 2.9);
        assert!(program.model.measured(&edited).is_err());
        for name in program.drivers_mm.keys() {
            assert_eq!(
                program
                    .openscad()?
                    .matches(&format!("rw_{name} = "))
                    .count(),
                1
            );
        }
    }
    Ok(())
}
fn altered(src: &[u8], old: &str, new: &str) -> Result<Vec<u8>> {
    let mut input = ZipArchive::new(Cursor::new(src))?;
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    for i in 0..input.len() {
        let mut entry = input.by_index(i)?;
        if entry.name()? == "Document.xml" {
            let mut xml = String::new();
            entry.read_to_string(&mut xml)?;
            let replacement = xml.replacen(old, new, 1);
            assert_ne!(replacement, xml);
            out.start_file("Document.xml", SimpleFileOptions::default())?;
            out.write_all(replacement.as_bytes())?;
        } else {
            out.raw_copy_file(entry)?;
        }
    }
    Ok(out.finish()?.into_inner())
}
#[test]
#[ignore = "set MCAD_SHELL_FIXTURES to the disclosed GitHub source set"]
fn refuse_stale_or_misbound_dimensions() -> Result<()> {
    let src = &sources()?[1];
    for (old, new) in [
        ("Type=\"6\" Value=\"110.", "Type=\"6\" Value=\"111."),
        (
            "<Float value=\"2.0000000000000000\"/>",
            "<Float value=\"2.0100000000000000\"/>",
        ),
        (
            "<Float value=\"13.0000000000000000\"/>",
            "<Float value=\"13.5000000000000000\"/>",
        ),
        (
            "<Link obj=\"Thickness\" sub=\"Vertex9\"",
            "<Link obj=\"Thickness\" sub=\"Vertex8\"",
        ),
        ("Type=\"13\"", "Type=\"11\""),
        ("Type=\"14\"", "Type=\"1\""),
        ("<Link value=\"Pocket\"", "<Link value=\"Pad\""),
        ("IsDriving=\"1\"", "IsDriving=\"0\""),
        ("IsActive=\"1\"", "IsActive=\"0\""),
        (
            "<Extension type=\"App::SuppressibleExtension\"",
            "<Extension type=\"Part::FeaturePython\"",
        ),
        ("<Circle CenterX=\"-40.", "<Circle CenterX=\"-39."),
        ("<GeomPoint X=\"-57.", "<GeomPoint X=\"-56."),
    ] {
        assert!(
            lift("wall", &altered(src, old, new)?).is_err(),
            "unnoticed mutation {old}"
        );
    }
    Ok(())
}

#[test]
#[ignore = "set MCAD_SHELL_FIXTURES to the disclosed GitHub source set"]
fn native_replay_preserves_metadata() -> Result<()> {
    let src = &sources()?[1];
    let expected = transition::inventory(src)?;
    assert_eq!(
        expected,
        transition::inventory(&altered(
            src,
            "2026-02-01T05:19:28Z",
            "2026-02-01T05:19:29Z"
        )?)?
    );
    assert_ne!(
        expected,
        transition::inventory(&altered(
            src,
            "2026-02-01T04:19:57Z",
            "2026-02-01T04:19:58Z"
        )?)?
    );
    assert!(
        transition::inventory(&altered(
            src,
            "2026-02-01T05:19:28Z",
            "2026-02-01T05:19:XXZ"
        )?)
        .is_err()
    );
    Ok(())
}
