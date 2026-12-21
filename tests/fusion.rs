// The original PICOTTY mesh exports are of the final bodies. Later features
// can cover or erase sketch corners. Test only known surviving planar patches.
mod published_patches {
    use redwood_cad::fusion::{self, Contour, Extrusion};
    use std::{env, fs, path::PathBuf};

    type P = [f64; 3];
    type Bounds = [P; 2];
    fn bounds<'a>(op: &Extrusion, rings: impl Iterator<Item = &'a Contour>) -> Bounds {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        let f = &op.frame;
        let end = if op.reversed {
            -op.depth_mm
        } else {
            op.depth_mm
        };
        for ring in rings {
            let Contour::Polygon { vertices_mm } = ring else {
                panic!("expected a polygon")
            };
            for [x, y] in vertices_mm {
                for z in [0., end] {
                    for k in 0..3 {
                        let v =
                            f.origin_mm[k] + x * f.x_axis[k] + y * f.y_axis[k] + z * f.normal[k];
                        lo[k] = lo[k].min(v);
                        hi[k] = hi[k].max(v);
                    }
                }
            }
        }
        [lo, hi]
    }

    // Clip each coplanar STL triangle against the footprint. Positive and
    // negative cap normals must agree with the published mesh winding.
    fn patch(stl: &[u8], [lo, hi]: Bounds, axis: usize, positive: bool) -> f64 {
        let plane = if positive { hi[axis] } else { lo[axis] };
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let n = u32::from_le_bytes(stl[80..84].try_into().unwrap()) as usize;
        assert_eq!(stl.len(), 84 + 50 * n);
        let mut total = 0.;
        for tri in stl[84..].chunks_exact(50) {
            let mut poly: Vec<P> = tri[12..48]
                .chunks_exact(12)
                .map(|raw| {
                    std::array::from_fn(|j| {
                        f32::from_le_bytes(raw[4 * j..4 * j + 4].try_into().unwrap()) as f64
                    })
                })
                .collect();
            if poly.iter().any(|p| (p[axis] - plane).abs() > 5e-6) {
                continue;
            }
            for d in [u, v] {
                for (edge, sign) in [(lo[d], 1.), (hi[d], -1.)] {
                    let Some(mut a) = poly.last().copied() else {
                        break;
                    };
                    for b in std::mem::take(&mut poly) {
                        let inside = |p: P| (p[d] - edge) * sign >= 0.;
                        if inside(a) != inside(b) {
                            let t = (edge - a[d]) / (b[d] - a[d]);
                            poly.push(std::array::from_fn(|i| a[i] + t * (b[i] - a[i])));
                        }
                        if inside(b) {
                            poly.push(b);
                        }
                        a = b;
                    }
                }
            }
            for (a, b) in poly.iter().zip(poly.iter().cycle().skip(1)) {
                total += (a[u] * b[v] - a[v] * b[u]) * 0.5;
            }
        }
        if positive { total } else { -total }
    }

    #[test]
    #[ignore = "requires the collected GitHub projects"]
    fn surviving_picotty_surfaces_in_the_published_stls() -> anyhow::Result<()> {
        let root = PathBuf::from(env::var("REDWOOD_DATA")?).join("corpus/picotty/Enclosure Cad");
        let h = fusion::lift(&fs::read(root.join("PICOTTY-ENCLOSURE.f3d"))?)?;
        let case = fs::read(root.join("Enclosure Body.stl"))?;
        let mount = fs::read(root.join("Lab Mount Box.stl"))?;
        for (id, stl, axis, positive, area, volume) in [
            ("Extrude2", &case, 0, true, 6468.66, 9702.99),
            ("Extrude20", &case, 0, true, 24.12630181553, 120.63150907765),
            ("Extrude24", &case, 0, false, 50., 250.),
            ("Extrude47", &mount, 2, false, 298., 596.),
        ] {
            let op = h.extrusion(id)?;
            assert!((op.area_mm2()? - area).abs() < 1e-7, "{id}");
            assert!((op.area_mm2()? * op.depth_mm - volume).abs() < 1e-7, "{id}");
            let outer = bounds(op, op.regions.iter().map(|r| &r.outer));
            let mut actual = patch(stl, outer, axis, positive);
            if id == "Extrude47" {
                assert_eq!(op.regions[0].holes.len(), 1);
                actual -= patch(stl, bounds(op, op.regions[0].holes.iter()), axis, positive);
            }
            // Extrude2's upper cap was cut later. Check both surviving side faces.
            let expected = if id == "Extrude2" {
                assert!((patch(stl, outer, axis, false) - 108.9).abs() < 0.0002);
                108.9
            } else {
                area
            };
            assert!(
                (actual - expected).abs() < 0.0002,
                "{id} patch {actual} mm²"
            );
        }
        Ok(())
    }
}

use anyhow::{Context, Result};
use redwood_cad::{
    design::{Authority, Design, Options, Target},
    fusion::{self, Intent},
    json, load,
};
use std::{env, fs, path::PathBuf};

fn data() -> Result<PathBuf> {
    Ok(PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?).join("corpus"))
}
fn picotty() -> Result<PathBuf> {
    Ok(data()?.join("picotty/Enclosure Cad/PICOTTY-ENCLOSURE.f3d"))
}

#[test]
#[ignore = "requires the collected GitHub projects"]
fn picotty_face_references_survive_successive_recipient_edits() -> Result<()> {
    use redwood_cad::construction;
    use std::collections::BTreeMap;
    let bytes = load(&picotty()?)?;
    let h = fusion::lift(&bytes)?;
    let mut changes = BTreeMap::new();
    let initial = fusion::sequence(&h, &changes)?;
    // Place each box before the union. Translating a completed Boolean
    // detached the contacting end face when rendered by OpenSCAD 2021.01.
    let generated = construction::openscad(&initial.model)?;
    for z in [-36.3, 36.3] {
        assert_eq!(
            generated
                .matches(&format!("translate([0, 0, {z}])"))
                .count(),
            if z > 0. { 7 } else { 8 }
        );
    }
    assert_eq!(initial.sweeps.len(), 10);
    assert!(initial.stop_reason.contains("Sketch6"));
    assert_eq!(initial.drivers.len(), 5);
    assert_eq!(
        initial
            .steps
            .iter()
            .map(|s| s.face_id.as_str())
            .collect::<Vec<_>>(),
        [
            "f3d:brep:entity#14383",
            "f3d:brep:entity#14391",
            "f3d:brep:entity#15643"
        ]
    );
    assert_eq!(initial.steps[2].depends_on, ["d35", "d34", "d39"]);
    assert!(initial.steps.iter().all(|s| s.loop_ids.len() == 5));
    let restored: fusion::History = serde_json::from_slice(&json(&h)?)?;
    let mut model = fusion::sequence(&restored, &changes)?;
    assert_eq!(json(&initial)?, json(&model)?);
    for (key, new) in [
        ("d39", 2.),
        ("depth_d41", 0.55),
        ("d35", 87.5),
        ("d34", 1.6),
        ("d37", 1.4),
    ] {
        let original = construction::openscad(&model.model)?;
        let text = original.replacen(
            &format!("rw_{key} = {};", model.drivers[key]),
            &format!("rw_{key} = {new};"),
            1,
        );
        let read = construction::edits(&model.model, &text)?;
        assert_eq!(read, BTreeMap::from([(key.to_owned(), new)]));
        changes.extend(read);
        model = fusion::sequence(&h, &changes)?;
        assert!(construction::edits(&model.model, &text).is_err());
        assert!(changes.iter().all(|(k, v)| model.drivers[k] == *v));
        assert!((model.steps[2].support_z_mm + 38.3).abs() < 1e-9);
        assert_eq!(
            model.steps[2].input_evaluation_id,
            model.steps[1].evaluation_id
        );
        for (saved, updated) in initial.steps.iter().zip(&model.steps) {
            assert_eq!(saved.face_id, updated.face_id);
            assert_eq!(saved.loop_ids, updated.loop_ids);
        }
    }
    for (key, value) in [
        ("d14", 2.),
        ("d35", 86.5),
        ("d34", 1.),
        ("d39", 0.3),
        ("depth_d41", 1.4),
        ("d37", 0.),
    ] {
        assert!(
            fusion::sequence(&h, &BTreeMap::from([(key.into(), value)])).is_err(),
            "{key}"
        );
    }
    assert_eq!(
        json(&initial)?,
        json(&fusion::sequence(&h, &BTreeMap::new())?)?
    );
    assert_eq!(bytes, load(&picotty()?)?);
    Ok(())
}

#[test]
#[ignore = "requires the collected GitHub projects"]
fn fusion_projection_round_trips_checked_depth_only() -> Result<()> {
    let source = picotty()?;
    let bytes = load(&source)?;
    let h = fusion::lift(&bytes)?;
    assert_eq!(
        (h.features.len(), h.parameters.len(), h.drivers().len()),
        (85, 248, 247)
    );
    assert_eq!(h.available_features().len(), 26);
    assert_eq!(h.available_features(), h.csg_features());
    let prefix = fusion::csg_prefix(&h)?;
    assert_eq!(
        prefix.sweeps,
        [
            "Extrude2", "Extrude3", "Extrude4", "Extrude5", "Extrude6", "Extrude7", "Extrude8"
        ]
    );
    assert_eq!(prefix.editable_driver, "d35");
    assert_eq!(
        prefix.frozen_drivers,
        ["d14", "d24", "d26", "d28", "d30", "d32"]
    );
    assert!(prefix.stop_reason.contains("Extrude9"));
    let mut changed = h.clone();
    changed.set_depth("Extrude8", h.depth_driver("Extrude20")?.1)?;
    assert_ne!(fusion::csg_prefix(&changed)?.model, prefix.model);
    changed.set_depth("Extrude2", h.depth_driver("Extrude20")?.1)?;
    assert!(
        fusion::csg_prefix(&changed).is_err(),
        "upstream sketch needs a new solve"
    );
    assert_eq!(
        h.features
            .iter()
            .filter(|f| f.operation == "extrude" && f.extrusion.is_none())
            .count(),
        30
    );
    assert_eq!(
        h.available_features()
            .iter()
            .filter(|key| h.extrusion(key).unwrap().source_intent == Intent::NewBody)
            .count(),
        4
    );
    assert_eq!(h.depth_driver("Extrude47")?, ("d217".into(), 2.));
    assert_eq!(h.extrusion("Extrude47")?.regions[0].holes.len(), 1);
    assert!(h.extrusion("Extrude14")?.reversed);
    assert_eq!(h.drivers()["d53"], (-73., "mm".into()));
    assert_eq!(h.depth_driver("Extrude14")?, ("depth_d53".into(), 73.));
    let text = fusion::openscad(&h, "Extrude47")?;
    assert_eq!(json(&h.read_edit("Extrude47", &text)?)?, json(&h)?);
    // Borrow the magnitude of a second real feature without copying its sketch.
    let depth = h.depth_driver("Extrude24")?.1;
    let edit = text.replace("rw_d217 = 2;", &format!("rw_d217 = {depth};"));
    let updated = h.read_edit("Extrude47", &edit)?;
    assert_eq!(h.drivers(), updated.drivers());
    assert!((updated.extrusion("Extrude47")?.volume_mm3()? - 298. * depth).abs() < 1e-6);
    assert!(
        updated.read_edit("Extrude47", &edit).is_err(),
        "stale input"
    );
    assert!(
        h.read_edit("Extrude47", &text.replace("= 2;", "= -1;"))
            .is_err()
    );
    assert!(
        h.read_edit("Extrude47", &text.replace("= 2;", "= 2+3;"))
            .is_err()
    );
    assert!(
        h.read_edit("Extrude47", &text.replace("polygon(", "circle("))
            .is_err()
    );
    assert!(h.read_edit("Extrude20", &text).is_err());
    assert!(
        fusion::openscad(&h, "Extrude9").is_err(),
        "face-only profile"
    );
    assert!(fusion::openscad(&h, "Sketch1").is_err());
    assert!(fusion::openscad(&h, "unknown").is_err());
    let tmp = tempfile::tempdir()?;
    let select = |feature: &str| {
        Design::import(
            &source,
            None,
            "picotty/enclosure",
            Options {
                feature: Some(feature.into()),
                ..Options::default()
            },
        )
    };
    let invalid = tmp.path().join("missing.mcad");
    assert!(select("Extrude9").and_then(|d| d.write(&invalid)).is_err());
    assert!(!invalid.exists());
    let package = tmp.path().join("extrude47.mcad");
    select("Extrude47")?.write(&package)?;
    let part = Design::open(&package)?;
    assert_eq!(part.meta().source_sha256, h.source_sha256);
    assert_eq!(part.meta().drivers["d217"].scope, Authority::Projection);
    let program = tmp.path().join("history");
    let history = part.export(Target::Program, &program, false, false)?;
    assert_eq!(load(&program.join(history.file))?, json(&h)?);
    part.verify_export(&program)?;
    let out = tmp.path().join("openscad");
    let view = part.export(Target::Openscad, &out, false, false)?;
    let recipient = out.join(&view.file);
    let header = format!("// Redwood recipient {}\n", part.revision());
    assert_eq!(fs::read_to_string(&recipient)?, format!("{header}{text}"));
    assert_eq!(part.verify_export(&out)?.sha256, view.sha256);
    let unchanged = Design::open(&package)?.accept(&out)?;
    assert_eq!(unchanged.revision(), part.revision());
    fs::write(&recipient, format!("{header}{edit}"))?;
    assert!(part.verify_export(&out).is_err());
    let child = part.accept(&out)?;
    child.replay()?;
    assert_eq!(child.meta().parent.as_deref(), Some(view.revision.as_str()));
    assert_eq!(child.meta().drivers["d217"].value, depth);
    let revised = tmp.path().join("updated");
    let projected = child.export(Target::Program, &revised, false, false)?;
    assert_eq!(load(&revised.join(projected.file))?, json(&updated)?);
    let original = tmp.path().join("original");
    let native = child.export(Target::Original, &original, false, false)?;
    assert!(
        load(&original.join(native.file))? == bytes,
        "changed the F3D"
    );
    assert!(child.accept(&out).is_err());
    assert_eq!(bytes, load(&source)?);
    Ok(())
}

#[test]
#[ignore = "requires the GitHub project collection"]
fn fusion_pcb_holes_follow_native_records() -> Result<()> {
    for (name, expected, depth) in [("Fan", 4, 1.5), ("Hotend", 6, 1.47), ("Supply", 4, 1.575)] {
        let file = format!("umbilical/V0_PCB_Mod/PCBs/{name}_PCB/CAD/{name}_PCB_V1.0.f3d");
        let h = fusion::lift(&load(&data()?.join(file))?)?;
        assert!(h.available_features().is_empty());
        assert_eq!(h.pcb_holes.len(), expected);
        assert_eq!(
            h.pcb_holes
                .iter()
                .filter(|p| (p.diameter_mm - 1.6).abs() < 1e-8)
                .count(),
            if name == "Hotend" { 4 } else { 0 }
        );
        for hole in &h.pcb_holes {
            assert!((hole.depth_mm - depth).abs() < 1e-8);
            assert_eq!(
                h.parameters[&hole.depth_key].owner_id.as_ref(),
                Some(&hole.feature_id)
            );
            assert_eq!(
                h.parameters[&hole.diameter_key].owner_id.as_ref(),
                Some(&hole.feature_id)
            );
        }
    }
    Ok(())
}
