//! Raw coordinates before any offset, extrusion or intersection.
use super::{Span, analyze, points::coordinates};
use anyhow::{Context, Result};
use std::{collections::BTreeMap, env, fs, path::PathBuf};

fn source(revision: &str) -> Result<String> {
    let file = PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
        .join("blind/sources")
        .join(revision)
        .join("angle-clamp.scad");
    Ok(fs::read_to_string(file)?)
}

fn polygon(text: &str, segments: Option<f64>) -> Result<Vec<[f64; 2]>> {
    let a = analyze(text.as_bytes())?;
    let ((scope, _), _) = a
        .file
        .variables
        .iter()
        .find(|((_, name), _)| name == "gear_points")
        .context("missing knob points")?;
    let index = a
        .tokens
        .iter()
        .rposition(|t| t.text == "gear_points")
        .context("missing polygon argument")?;
    let mut locals = BTreeMap::new();
    if let Some(count) = segments {
        let id = a
            .file
            .lookup(scope, "segments_override")
            .context("missing parameter")?;
        locals.insert(id.clone(), Some(count));
    }
    coordinates(&a, scope, Span(index, index + 1), &locals)
}

#[test]
#[ignore = "requires both published clamp revisions"]
fn both_knob_profiles_match_their_angular_and_radial_sequences() -> Result<()> {
    for (revision, outer, inner) in [("clamp-58cf8b9", 14.25, 8.55), ("clamp-d0bf3a7", 10.7, 7.2)] {
        let text = source(revision)?;
        let profile = polygon(&text, None)?;
        assert_eq!(profile.len(), 24);
        let mut area = 0.;
        for (i, &[x, y]) in profile.iter().enumerate() {
            let theta = std::f64::consts::TAU * i as f64 / 24.;
            let radius = if i % 2 == 0 { outer } else { inner };
            assert!((x - radius * theta.cos()).abs() < 1e-12);
            assert!((y - radius * theta.sin()).abs() < 1e-12);
            let [u, v] = profile[(i + 1) % profile.len()];
            area += (x * v - y * u) * 0.5;
        }
        let expected = 12. * outer * inner * (std::f64::consts::PI / 12.).sin();
        assert!((area - expected).abs() < 1e-10);
        let shadowed = text.replace("gear_segments = 24;", "i=24; r=1; gear_segments = i;");
        assert_eq!(polygon(&shadowed, None)?, profile);
        let parametric = text
            .replace("module knob() {", "module knob(segments_override) {")
            .replace("gear_segments = 24;", "gear_segments = segments_override;");
        assert_eq!(polygon(&parametric, Some(20.))?.len(), 20);
        assert_eq!(polygon(&parametric, Some(24.))?, profile);
    }
    Ok(())
}

#[test]
#[ignore = "requires a published clamp source"]
fn explicit_pairs_exact_ranges_and_invalid_point_expressions() -> Result<()> {
    let text = source("clamp-d0bf3a7")?;
    let a = analyze(text.as_bytes())?;
    let (_, key) = a
        .file
        .variables
        .iter()
        .find(|((_, name), _)| name == "gear_points")
        .context("missing knob points")?;
    let raw = a.file.fields[key].body;
    let original = &text[a.tokens[raw.0].start..a.tokens[raw.1 - 1].end];
    let check = |s: &str| polygon(&text.replace(original, s), None);
    assert_eq!(
        check("[[0,0],[3,0],[0,knob_height]]")?,
        [[0., 0.], [3., 0.], [0., 20.]]
    );
    assert_eq!(
        check("[for(x=[1:-0.5:0], y=(x==0.5)? 3:4) [x,y]]")?,
        [[1., 4.], [0.5, 3.], [0., 4.]]
    );
    assert_eq!(
        check("[for(i=[0:1], j=[i:i+1]) [i,j]]")?,
        [[0., 0.], [0., 1.], [1., 1.], [1., 2.]]
    );
    for invalid in [
        "[for(i=[0:0:12]) [i,i]]",
        "[for(i=[0:0.1:1]) [i,i]]",
        "[for(i=[0:4096]) [i,i]]",
        "[for(i=[0:1000], j=[0:1000]) [i,j]]",
        "[for(i=[0:-2]) [i,i]]",
        "[for(i=[0:2], i=2) [i,i]]",
        "[for(i=[0:2]) [cos(unknown),2]]",
        "[for(i=[0:2]) [2/0,3]]",
        "[for(i=[0:2]) [1e300,2]]",
        "[for(i=[0:2]) [2,3,4]]",
        "[for(i=[0:2]) [i]]",
        "[]",
        "gear_points",
    ] {
        assert!(check(invalid).is_err(), "{invalid}");
    }
    Ok(())
}
