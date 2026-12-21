//! Mutations stay in memory. No host or renderer is used.
use super::*;
use std::{
    io::{Cursor, Read},
    path::PathBuf,
};

fn source(case: &str) -> Result<Entries> {
    let root =
        PathBuf::from(std::env::var_os("MCAD_MOTOR_FIXTURES").context("set MCAD_MOTOR_FIXTURES")?);
    let archive = std::fs::read(root.join(case).join("BE4108.FCStd"))?;
    let mut zip = zip::ZipArchive::new(Cursor::new(archive))?;
    zip.validate_header_consistency()?;
    let mut entries = Entries::new();
    for i in 0..zip.len() {
        let item = zip.by_index(i)?;
        let key = item.name()?.to_string();
        let data = entries.entry(key).or_default();
        ensure!(item.size() < 32 << 20, "oversized member");
        item.take(32 << 20).read_to_end(data)?;
    }
    Ok(entries)
}
const CASES: [(&str, usize); 2] = [("motor-31cd107", 0), ("motor-de2210f", 4)];

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to both local motor snapshots"]
fn drawing_resources_are_provenance_only() -> Result<()> {
    for (case, count) in CASES {
        let files = source(case)?;
        let tree = Document::parse(std::str::from_utf8(&files["Document.xml"])?)?;
        let report = inspect(&tree, &files)?;
        assert_eq!(report["original_host_eligible"], false);
        assert_eq!(report["drawing_to_solid"].as_array().unwrap().len(), count);
        assert_eq!(report["solid_to_drawing"], json!([]));
        assert_eq!(report["image"]["included"]["meta"]["height"], 1024);
        assert_eq!(report["thumbnail"]["meta"]["channels"], 3);
        assert_eq!(
            report["template"]["included"]["meta"]["geometry_elements"],
            0
        );
        let mut changed = files.clone();
        let key = report["image"]["included"]["name"].as_str().unwrap();
        changed.remove(key);
        assert!(inspect(&tree, &changed).is_err());
        let mut changed = files.clone();
        changed.insert("extra.svg".into(), vec![]);
        assert!(inspect(&tree, &changed).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to both local motor snapshots"]
fn drawing_paths_and_model_dependencies_cannot_be_rebound() -> Result<()> {
    for (case, _) in CASES {
        let files = source(case)?;
        let text = std::str::from_utf8(&files["Document.xml"])?;
        let mut changes = vec![
            ("/home/", "/tmp/"),
            (
                "/app/share/Mod/TechDraw/Templates/",
                "/app/share/Mod/TechDraw/Templates/../",
            ),
            ("FreeCAD_Doc_", "FreeCAD_Doc_0000"),
            ("name=\"ImageFile\"", "name=\"OtherFile\""),
            ("<Link value=\"Template\"", "<Link value=\"View\""),
            ("<Link value=\"ActiveView\"", "<Link value=\"View\""),
            (
                "<Dep Name=\"Origin",
                "<Dep Name=\"Template\"/><Dep Name=\"Origin",
            ),
        ];
        if case == CASES[1].0 {
            changes.push((
                "<ObjectDeps Name=\"View\" Count=\"1\">",
                "<ObjectDeps Name=\"View\" Count=\"1\"><Dep Name=\"Body001\"/>",
            ));
        }
        for (from, to) in changes {
            let mutation = text.replacen(from, to, 1);
            assert_ne!(mutation, text, "missing mutation for {from}");
            let tree = Document::parse(&mutation)?;
            assert!(
                inspect(&tree, &files).is_err(),
                "missed mutation for {from}"
            );
        }
    }
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to both local motor snapshots"]
fn reject_active_or_malformed_attachment_payloads() -> Result<()> {
    for (case, _) in CASES {
        let files = source(case)?;
        let svg = files.iter().find(|(k, _)| k.ends_with(".svg")).unwrap().1;
        let text = std::str::from_utf8(svg)?;
        for (from, to) in [
            ("<svg ", "<svg onload=\"\" "),
            ("<metadata ", "<image href=\"unresolved\"/><metadata "),
            ("<rdf:RDF>", "<rdf:RDF><path/>"),
            ("</svg>", "</svg><?other value?>"),
            ("image/svg+xml", "image/png"),
            ("0 0 297 210", "0 0 1 1"),
            ("http://purl.org/dc/dcmitype/StillImage", "alternate"),
        ] {
            let changed = text.replacen(from, to, 1);
            assert_ne!(changed, text);
            assert!(
                blank_svg(changed.as_bytes()).is_err(),
                "missed SVG mutation for {from}"
            );
        }
        for (_, pngdata) in files.iter().filter(|(name, _)| name.ends_with(".png")) {
            let mut corrupt = pngdata.clone();
            corrupt[29] ^= 1;
            assert!(png(&corrupt).is_err());
            let mut oversized = pngdata.clone();
            oversized[16..20].copy_from_slice(&2049u32.to_be_bytes());
            let crc = png_crc(&oversized[12..29]);
            oversized[29..33].copy_from_slice(&crc.to_be_bytes());
            assert!(png(&oversized).is_err());
            let mut extra = pngdata.clone();
            extra.push(0);
            assert!(png(&extra).is_err());
            let mut unsupported = pngdata.clone();
            unsupported[37..41].copy_from_slice(b"tEXt");
            let crc = png_crc(&unsupported[37..50]);
            unsupported[50..54].copy_from_slice(&crc.to_be_bytes());
            assert!(png(&unsupported).is_err());
            assert!(png(&pngdata[..pngdata.len() - 1]).is_err());
        }
    }
    Ok(())
}
