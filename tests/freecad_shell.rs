//! Two revisions of one released wall project, with an optional complete
//! recipient / solver session. These tests only read documents and receipts.
use anyhow::{Context, Result, ensure};
use redwood_cad::{
    design::{Design, Options, Target},
    digest, load,
};
use std::{
    env, fs,
    io::{Cursor, Read},
    path::PathBuf,
};
use zip::ZipArchive;

const REVISIONS: [(&str, &str, &str); 2] = [
    (
        "earlier",
        "wall-e3a2c8b",
        "0fa61c2c4b037363c89fe4696c0af34e43fe0aa6e6ff185039d020e2be94b90a",
    ),
    (
        "current",
        "wall-30e3b97",
        "385c43674836e04b790eb2714452381a6792ecd02fa05de848a038e8daa777da",
    ),
];
const STEPS: [&str; 5] = [
    "00-original",
    "01-rim",
    "02-body",
    "03-diameter",
    "04-combined",
];

/// Check all nine original property values directly, independently of the
/// compiler's binding table. The other bore never changes diameter.
fn check(design: &Design, stage: usize) -> Result<Vec<u8>> {
    design.replay()?;
    let dir = tempfile::tempdir()?;
    let out = dir.path().join("raw");
    let receipt = design.export(Target::Original, &out, false, false)?;
    let bytes = load(&out.join(receipt.file))?;
    assert_eq!(digest(&bytes), design.meta().source_sha256);
    let mut zip = ZipArchive::new(Cursor::new(&bytes))?;
    let mut xml = String::new();
    zip.by_name("Document.xml")?
        .take(2 << 20)
        .read_to_string(&mut xml)?;
    let doc = roxmltree::Document::parse(&xml)?;
    let view = design.interface(Target::Openscad)?;
    assert!(view.requires_solver_on_return && view.omitted_inputs.is_empty());
    assert_eq!(view.inputs.len(), 9);
    let delta = |limit| if stage >= limit { 0.1 } else { 0. };
    for (key, owner, field, index, mm) in [
        ("Pad_length", "Pad", "Length", None, 13. + delta(2)),
        ("Pad001_length", "Pad001", "Length", None, 20. + delta(1)),
        ("Thickness_value", "Thickness", "Value", None, 2. + delta(4)),
        ("Sketch_c9", "Sketch", "Constraints", Some(9), 110.),
        ("Sketch_c10", "Sketch", "Constraints", Some(10), 78.),
        (
            "Sketch002_c0",
            "Sketch002",
            "Constraints",
            Some(0),
            3.1 + delta(3),
        ),
        ("Sketch002_c1", "Sketch002", "Constraints", Some(1), 3.1),
        (
            "Sketch002_c3",
            "Sketch002",
            "Constraints",
            Some(3),
            80. + delta(4),
        ),
        ("Sketch002_c4", "Sketch002", "Constraints", Some(4), 9.),
    ] {
        let property = doc
            .descendants()
            .filter(|n| n.has_tag_name("Object") && n.attribute("name") == Some(owner))
            .flat_map(|n| n.descendants())
            .find(|n| n.has_tag_name("Property") && n.attribute("name") == Some(field))
            .context("missing native property")?;
        let observed = if let Some(i) = index {
            let c = property
                .descendants()
                .filter(|n| n.has_tag_name("Constrain"))
                .nth(i)
                .context("missing constraint")?;
            ensure!(c.attribute("IsActive") == Some("1") && c.attribute("IsDriving") == Some("1"));
            c.attribute("Value")
        } else {
            property
                .descendants()
                .find(|n| n.has_tag_name("Float"))
                .and_then(|n| n.attribute("value"))
        }
        .context("missing dimension")?
        .parse::<f64>()?;
        assert!((observed - mm).abs() < 1e-9, "{key} at step {stage}");
        assert_eq!(view.inputs[key].driver.value, observed);
        assert_eq!(view.inputs[key].field, format!("rw_{key}"));
    }
    // Two separate pad edits must move both hole centers. Only the left bore
    // changes size and the pitch edit must move the pair symmetrically.
    let circles: Vec<_> = doc
        .descendants()
        .filter(|n| n.has_tag_name("Circle"))
        .collect();
    assert_eq!(circles.len(), 2);
    for (i, circle) in circles.iter().enumerate() {
        let x = (80. + delta(4)) / 2.;
        let r = if i == 0 { (3.1 + delta(3)) / 2. } else { 1.55 };
        for (field, expected) in [
            ("CenterX", if i == 0 { -x } else { x }),
            ("CenterY", 24. + delta(1) + delta(2)),
            ("CenterZ", 0.),
            ("Radius", r),
        ] {
            let actual = circle
                .attribute(field)
                .context("missing bore coordinate")?
                .parse::<f64>()?;
            assert!((actual - expected).abs() < 1e-8, "{field} at step {stage}");
        }
    }
    Ok(bytes)
}

#[test]
#[ignore = "requires MCAD_SHELL_FIXTURES pointing to the published second set"]
fn recover_public_wall_mount() -> Result<()> {
    let root =
        PathBuf::from(env::var_os("MCAD_SHELL_FIXTURES").context("set MCAD_SHELL_FIXTURES")?);
    for (slug, folder, sha) in REVISIONS {
        let file = root.join(folder).join("pironman wallmount.FCStd");
        let original = load(&file)?;
        ensure!(digest(&original) == sha, "unknown fixture");
        let design = Design::import(&file, None, &format!("wall-{slug}"), Options::default())?;
        assert_eq!(check(&design, 0)?, original);
    }
    Ok(())
}
#[test]
#[ignore = "requires MCAD_SHELL_SESSION pointing to the recorded wall example"]
fn replay_both_wall_sessions() -> Result<()> {
    let root = PathBuf::from(env::var_os("MCAD_SHELL_SESSION").context("set MCAD_SHELL_SESSION")?);
    for (slug, _, sha) in REVISIONS {
        let dir = root.join(slug);
        let mut previous = None;
        for (stage, key) in STEPS.iter().enumerate() {
            let design = Design::open(&dir.join(format!("{key}.mcad")))?;
            assert_eq!(design.meta().parent, previous);
            assert_eq!(design.meta().id, format!("wall-{slug}"));
            previous = Some(design.revision().to_owned());
            let bytes = check(&design, stage)?;
            if stage == 0 {
                assert_eq!(digest(&bytes), sha);
                assert!(
                    design
                        .accept(&dir.join("b1"))
                        .err()
                        .context("missing host should block adoption")?
                        .to_string()
                        .contains("--freecad-runner")
                );
            } else if stage == 4 {
                // Independent circle overlap calculation for the pitch move.
                // The shell is still 2 mm thick until the following operation.
                let report: serde_json::Value =
                    serde_json::from_slice(&load(&dir.join("04-combined.json"))?)?;
                let step = &report["native_validation"]["steps"][0];
                assert_eq!(step["driver"], "Sketch002_c3");
                assert_eq!(step["old_volume_mm3"], step["new_volume_mm3"]);
                let moved = [1.60_f64, 1.55]
                    .into_iter()
                    .map(|r| {
                        let d = 0.05_f64;
                        let crescent = 2. * r * r * (d / (2. * r)).asin()
                            + d / 2. * (4. * r * r - d * d).sqrt();
                        2. * crescent
                    })
                    .sum::<f64>();
                for field in ["added_mm3", "removed_mm3"] {
                    let reported = step["material_change"][field]
                        .as_f64()
                        .context("missing Boolean mass change")?;
                    assert!((reported - moved).abs() < 1e-7);
                }
            } else if stage == 3 {
                assert_eq!(bytes, fs::read(dir.join("freecad-edit/native.FCStd"))?);
            }
        }
    }
    Ok(())
}
