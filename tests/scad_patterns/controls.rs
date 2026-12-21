//! Both published ORTF microphone clip revisions, released for development
//! after the second evaluation. These tests never invoke an external program.
use super::native_change;
use anyhow::{Context, Result};
use redwood_cad::{
    digest, load,
    scad_source::{Unit, accept, affine, check_mesh, compile, material_at, patch, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

const PRIOR: &str = "clip-c125d8b";
const CURRENT: &str = "clip-451ed6e";

fn clip(revision: &str) -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("blind/sources")
            .join(revision)
            .join("ORTF_clip_Lewitt_pencil_condenser_mics.scad"),
    )
}

#[test]
#[ignore = "requires both collected ORTF clip revisions and STLs"]
fn both_authored_clips_match_published_surfaces_with_microphones_hidden() -> Result<()> {
    for (revision, triangles) in [(PRIOR, 1180), (CURRENT, 2100)] {
        let file = clip(revision)?;
        let original = load(&file)?;
        let model = affine(&original)?;
        let source = read(&original)?;
        let angle = &source.bindings["mic_angle"];
        assert_eq!(angle.unit, Unit::Degrees);
        assert!(angle.unit_conflicts.is_empty());
        assert_eq!(angle.expression, "110");
        // A renamed literal, different spelling, no author unit hint.
        let renamed = std::str::from_utf8(&original)?
            .replace("mic_angle", "v")
            .replace("v=110;", "v=1.10e2;")
            .replace("// angle (in degrees)", "");
        let m = read(renamed.as_bytes())?;
        assert_eq!(m.bindings["v"].unit, Unit::Degrees);
        assert_eq!(m.bindings["v"].expression, "1.10e2");
        let next = renamed.replace("1.10e2;", "112.000;");
        assert_eq!(
            accept(renamed.as_bytes(), next.as_bytes())?,
            BTreeMap::from([("v".into(), 112.)])
        );
        let flag = &source.bindings["microphone_visible"];
        assert!(!flag.writable);
        assert_eq!(flag.expression, "false");
        assert!(!model.inputs.contains_key("mic_angle"));
        let check = check_mesh(&model.csg, &load(&file.with_extension("stl"))?)?;
        assert_eq!((check.triangles, check.congruent), (triangles, triangles));
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected ORTF clip source"]
fn render_flags_resolve_lexically_and_reject_unknown_or_ambiguous_conditions() -> Result<()> {
    let bytes = load(&clip(CURRENT)?)?;
    let source = std::str::from_utf8(&bytes)?;
    let expected = compile(&bytes)?.root;
    let toggled = source.replace("microphone_visible = false;", "microphone_visible = true;");
    assert!(accept(&bytes, toggled.as_bytes()).is_err());
    let shadowed = toggled.replace(
        "module microphones(){",
        "module microphones(){ microphone_visible = false;",
    );
    assert_eq!(compile(shadowed.as_bytes())?.root, expected);
    let render = source
        .replace("$fn=100;", "$fn = $preview ? 12 : 100;")
        .replace(
            "microphone_visible = false;",
            "show = !$preview; microphone_visible = !(show);",
        )
        .replace(
            "clip();\r\nmicrophones();",
            "if ($preview) microphone(); else clip();\r\nmicrophones();",
        );
    assert!(render.contains("else clip();"));
    assert_eq!(compile(render.as_bytes())?.root, expected);
    for declaration in [
        "microphone_visible = missing;",
        "microphone_visible = show; show = microphone_visible;",
        "microphone_visible = false; microphone_visible = true;",
        "microphone_visible = mic_d;",
        "microphone_visible = $preview; $preview = false;",
    ] {
        let changed = source.replace("microphone_visible = false;", declaration);
        assert!(compile(changed.as_bytes()).is_err(), "{declaration}");
    }
    for guard in [
        "if (false,) clip();",
        "if (false) hidden=3;",
        "if (true) { module clip() {} }",
    ] {
        let changed = format!("{source}\n{guard}");
        assert!(compile(changed.as_bytes()).is_err(), "{guard}");
    }
    Ok(())
}

#[test]
#[ignore = "requires the current ORTF clip source and STL"]
fn current_clip_lexical_plan_extends_tool_widens_mount_and_refuses_bore_caps() -> Result<()> {
    let file = clip(CURRENT)?;
    let bytes = load(&file)?;
    let extended = native_change(&bytes, "bridge_cylinder_1_h", 10.1)?;
    // The original 10 mm tool already projects through the 8 mm plate.
    let check = check_mesh(&compile(&extended)?, &load(&file.with_extension("stl"))?)?;
    assert_eq!((check.triangles, check.congruent), (2100, 2100));
    let wider = native_change(&extended, "bridge_cylinder_1_r", 2.6)?;
    let capped = std::str::from_utf8(&wider)?.replace("h=14,", "h=14.1,");
    let probes = [[0., 2.55, 15.], [-18.025, 0., 15.], [-3.975, 0., 15.]];
    for (data, expected) in [
        (&bytes[..], [true, false, false]),
        (&extended[..], [true, false, false]),
        (&wider[..], [false, false, false]),
        (capped.as_bytes(), [false, true, true]),
    ] {
        assert_eq!(material_at(&compile(data)?, &probes)?, expected);
    }
    // A fresh solid can have end caps. A returned driver change cannot
    // silently seal the parent bore with two 0.045 mm caps.
    let refusal = accept(&wider, capped.as_bytes()).unwrap_err();
    assert!(refusal.to_string().contains("through-bore"), "{refusal}");
    Ok(())
}

#[test]
#[ignore = "requires the prior ORTF clip source"]
fn prior_clip_lexical_plan_extends_plate_then_deepens_trim() -> Result<()> {
    let bytes = load(&clip(PRIOR)?)?;
    let taller = native_change(&bytes, "bridge_ph", 25.1)?;
    let longer = native_change(&taller, "bridge_pl", 133.6)?;
    let trimmed = std::str::from_utf8(&longer)?.replace("cube([5,140,50]", "cube([5.1,140,50]");
    assert_eq!(
        accept(&longer, trimmed.as_bytes())?,
        BTreeMap::from([("clip_cube_1_x".into(), 5.1)])
    );
    let probes = [[0., 0., 25.05], [-2., 66.775, 2.], [0., 0., 0.025]];
    for (data, expected) in [
        (&bytes[..], [false, false, true]),
        (&taller[..], [true, false, true]),
        (&longer[..], [true, true, true]),
        (trimmed.as_bytes(), [true, true, false]),
    ] {
        assert_eq!(material_at(&compile(data)?, &probes)?, expected);
    }
    Ok(())
}

#[test]
#[ignore = "requires both ORTF clip revisions"]
fn both_clips_retain_independent_plate_wall_and_angle_edits() -> Result<()> {
    for (revision, plate) in [(PRIOR, 5.), (CURRENT, 8.)] {
        let bytes = load(&clip(revision)?)?;
        let thicker = native_change(&bytes, "plate_thick", plate + 1.)?;
        let stronger = native_change(&thicker, "thick", 3.5)?;
        let rotated = std::str::from_utf8(&stronger)?.replace("mic_angle=110;", "mic_angle=112;");
        assert_eq!(
            accept(&stronger, rotated.as_bytes())?,
            BTreeMap::from([("mic_angle".into(), 112.)])
        );
        // The +Y cradle section uses U = 12 - x and V = cos(a)(y-85)
        // + sin(a)z, with a = mic_angle/2. Wall radii span 12 to 12 + thick.
        // The lip cut starts at V = 6. At y=62 and z=23, V moves from
        // 5.648 to 6.206, clearing the lip. The other side is mirrored.
        for side in [-1., 1.] {
            let probes = [
                [plate / 2. + 0.25, 0., 6.],
                [side * 27.25, side * 56., 20.],
                [side * 25., side * 62., 23.],
                [side * 23., side * 56., 20.],
                [side * 25., side * 56., 20.],
            ];
            for (data, expected) in [
                (&bytes[..], [false, false, true, false, true]),
                (&thicker[..], [true, false, true, false, true]),
                (&stronger[..], [true, true, true, false, true]),
                (rotated.as_bytes(), [true, true, false, false, true]),
            ] {
                assert_eq!(
                    material_at(&compile(data)?, &probes)?,
                    expected,
                    "{revision}"
                );
            }
        }
        let restore = BTreeMap::from([
            ("plate_thick".into(), plate),
            ("thick".into(), 3.),
            ("mic_angle".into(), 110.),
        ]);
        let last = rotated.as_bytes();
        assert_eq!(patch(last, &digest(last), &restore)?, bytes);
    }
    Ok(())
}
