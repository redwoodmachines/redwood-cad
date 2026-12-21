use super::super::inspect;
use super::*;
use std::path::PathBuf;

#[test]
#[ignore = "requires MCAD_DATUM_EVIDENCE from a native Thor Art23Optodisk 3 to 3.1 mm Pocket transaction"]
fn remap_requires_native_and_physical_evidence() -> Result<()> {
    let root =
        PathBuf::from(std::env::var_os("MCAD_DATUM_EVIDENCE").context("missing datum evidence")?);
    let src = crate::load(&root.join("input.FCStd"))?;
    ensure!(
        crate::digest(&src) == "c81e788792edea63c7e73a12b06dc8073668a6b899f8d46ea5c3d9d399de431c",
        "unexpected source"
    );
    let saved = crate::load(&root.join("native.FCStd"))?;
    let report: Value = serde_json::from_slice(&crate::load(&root.join("report.json"))?)?;
    let (old, before) = inspect("optic", &src)?;
    let (new, after) = inspect("optic", &saved)?;
    let check = |audit: &Value| -> Result<Transfer> {
        let mut step = transition::check(&old, &new, "Pocket_length", 3.1, audit, &before, &after)?;
        validate(&old, &new, &src, &saved, audit, &mut step)?;
        Ok(step)
    };
    let step = check(&report)?;
    assert_eq!(step.support_remaps.len(), 6);
    let [x, y] = &step.support_remaps["HoleAxis_1.AttachmentSupport[0]"];
    assert_eq!((&x.subelement[..], &y.subelement[..]), ("Edge50", "Edge48"));
    let original = screen::read(&src)?;
    let first = Document::parse(&original)?;
    let xml = screen::read(&saved)?;
    let verify = |candidate: &str| -> Result<()> {
        let last = Document::parse(candidate)?;
        let mut transfer = step.clone();
        transfer.support_remaps.clear();
        selections(
            &old,
            first.root_element(),
            last.root_element(),
            &report,
            &mut transfer,
        )?;
        Ok(())
    };
    verify(&xml)?;
    for (from, to) in [
        (
            r#"name="HoleAxis_1" id="2953""#,
            r#"name="HoleAxis_1" id="12953""#,
        ),
        (
            r#"<String value="HoleAxis_1"/>"#,
            r#"<String value="HoleAxis_2"/>"#,
        ),
        (
            r#"<Link value="HoleAxis_1"/>"#,
            r#"<Link value="HoleAxis_2"/>"#,
        ),
        ("Attacher::AttachEngineLine", "Attacher::AttachEnginePlane"),
        (r#"<Integer value="19"/>"#, r#"<Integer value="11"/>"#),
        (
            r#"obj="Pocket" sub="Edge48""#,
            r#"obj="Pad001" sub="Edge48""#,
        ),
        (r#"Px="-25."#, r#"Px="-24."#),
    ] {
        let candidate = xml.replacen(from, to, 1);
        assert_ne!(candidate, xml);
        assert!(verify(&candidate).is_err(), "accepted change to {from}");
    }
    for path in [
        "/loaded_links/main~1HoleAxis_1/0/subelements/0",
        "/audit/initial/objects/main~1HoleAxis_1/links/AttachmentSupport/references/0/subelements/0",
        "/audit/undo/objects/main~1LCS_Art23Optodisk/links/AttachmentSupport/references/0/subelements/0",
        "/audit/redo/objects/main~1Sketch002/links/ExternalGeometry/references/0/subelements/0",
        "/audit/initial/objects/main~1Body/links/Group/references/0/target",
    ] {
        let mut damaged = report.clone();
        *damaged
            .pointer_mut(path)
            .context("missing native selection")? = Value::Null;
        assert!(check(&damaged).is_err(), "accepted missing {path}");
    }
    let read = |bytes: &[u8]| -> Result<Vec<u8>> {
        let xml = screen::read(bytes)?;
        let tree = Document::parse(&xml)?;
        Evidence::new(tree.root_element(), bytes)?.solid_cache("Pocket")
    };
    let a = read(&src)?;
    let b = read(&saved)?;
    // Keeping the old edge numbers still resolves two equal-radius circles,
    // each on the opposite side of the disk, fifty millimetres away.
    assert!(witness::validate_depth(&a, &b, &[(50, 50), (48, 48)], -0.1, None).is_err());
    assert!(witness::validate_depth(&a, &b, &[(50, 48), (48, 50)], 0., None).is_err());
    Ok(())
}
