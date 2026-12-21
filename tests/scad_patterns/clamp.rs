//! The full angle-clamp family from the released second evaluation. The
//! source, independent STL exports and native document are checked separately.
use super::native_change;
use anyhow::{Context, Result};
use redwood_cad::{
    construction, digest, freecad_target, load,
    scad_source::{Node, Sweep, accept, affine, check_mesh_at, compile, material_at, patch, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

fn clamp(rev: &str) -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("blind/sources")
            .join(rev)
            .join("angle-clamp.scad"),
    )
}

fn sweeps<'a>(n: &'a Node, items: &mut Vec<&'a Sweep>) {
    match n {
        Node::Sweep(s) => items.push(s),
        Node::Union(children) | Node::Intersection(children) => {
            for p in children {
                sweeps(p, items);
            }
        }
        Node::Translate { child, .. } | Node::Rotate { child, .. } => sweeps(child, items),
        Node::Difference { base, tools } => {
            sweeps(base, items);
            for t in tools {
                sweeps(t, items);
            }
        }
        _ => {}
    }
}

// The two published binary meshes have different stale features. Locate the
// 45-degree counterbore floor by its coplanar triangles in the large arm
// and the knob center by the extrema of the separate, symmetric component.
fn measured_seat_and_knob(stl: &[u8]) -> (f64, [f64; 2]) {
    let mut planes = BTreeMap::<i32, usize>::new();
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for triangle in stl[84..].chunks_exact(50) {
        let mut plane = Vec::new();
        for point in triangle[12..48].chunks_exact(12) {
            let [x, y, z] = std::array::from_fn(|i| {
                f32::from_le_bytes(point[4 * i..4 * i + 4].try_into().unwrap()) as f64
            });
            if y < -33. {
                for (axis, v) in [x, y].into_iter().enumerate() {
                    low[axis] = low[axis].min(v);
                    high[axis] = high[axis].max(v);
                }
            } else if y > 5. {
                let depth = (x + z - 7.5) / 2f64.sqrt();
                if (-7.4..-4.).contains(&depth) {
                    plane.push((depth * 10000.).round() as i32);
                }
            }
        }
        if let [a, b, c] = plane[..]
            && a == b
            && b == c
        {
            *planes.entry(a).or_default() += 1;
        }
    }
    let (d, count) = planes.into_iter().max_by_key(|p| p.1).unwrap();
    assert!(count > 10);
    (
        d as f64 / 10000.,
        std::array::from_fn(|i| (high[i] + low[i]) / 2.),
    )
}

#[test]
#[ignore = "requires both collected angle-clamp sources and STL files"]
fn clamp_profiles_and_original_mesh_remain_separate_evidence() -> Result<()> {
    for (rev, count, relocated) in [("clamp-58cf8b9", 564, false), ("clamp-d0bf3a7", 516, true)] {
        let file = clamp(rev)?;
        let src = load(&file)?;
        let bound = affine(&src)?;
        let mut profiles = Vec::new();
        sweeps(&bound.csg.root, &mut profiles);
        let mut rings = Vec::new();
        let mut outlines = 0;
        for p in profiles {
            match p {
                Sweep::Radial {
                    facets,
                    centers,
                    stations,
                } => {
                    let m = redwood_cad::scad_source::support(*facets, centers)?;
                    rings.push((m.len(), stations.len()));
                }
                Sweep::Polygon { vertices, height } => {
                    assert_eq!(vertices.len(), count);
                    assert_eq!(height.value, 20.);
                    outlines += 1;
                }
            }
        }
        rings.sort_unstable();
        assert_eq!(
            rings,
            [
                // The translating segment is parallel to two hexagon
                // edges, lengthening those faces without new vertices.
                (6, 2),
                (64, 34),
                (66, 34),
                (66, 34),
                (66, 34),
                (66, 34),
                (66, 34),
                (66, 34),
                (67, 34)
            ]
        );
        assert_eq!(outlines, 1);
        let mesh = load(&file.with_extension("stl"))?;
        let report = check_mesh_at(&bound.csg, &mesh, 0.00001)?;
        assert!(report.congruent + 1000 < report.triangles);
        let (plane, [x, y]) = measured_seat_and_knob(&mesh);
        assert_eq!(plane, if relocated { -4.65 } else { -5.1 });
        assert!(x.abs() < 1e-4);
        assert!((y + if relocated { 43.1 } else { 46.65 }).abs() < 1e-4);
        // Both authors specify -width/2 + bolt_width_across_corners/4
        // (-4.65). In d0bf3a7 the knob moves to [5.35, -46.1].
        let seat = |d: f64| [d / 2f64.sqrt(), 25.2, 7.5 + d / 2f64.sqrt()];
        let probes = [seat(-5.08), seat(-4.66), seat(-4.64), [0., -46.65, 5.]];
        assert_eq!(
            material_at(&bound.csg, &probes)?,
            [false, false, true, relocated]
        );
        let fresh = construction::openscad_bound(&bound)?;
        assert!(construction::edits_bound(&bound, &fresh)?.is_empty());
        let check = check_mesh_at(&compile(fresh.as_bytes())?, &mesh, 0.00001)?;
        assert_eq!(check.congruent, report.congruent);
    }
    Ok(())
}

#[test]
#[ignore = "requires both collected angle-clamp sources"]
fn two_clamp_sheet_changes_and_a_native_spacing_edit() -> Result<()> {
    for (rev, knob_center) in [
        ("clamp-58cf8b9", [0., -46.65]),
        ("clamp-d0bf3a7", [5.35, -46.1]),
    ] {
        let original = load(&clamp(rev)?)?;
        let first = native_change(&original, "clamp_arm_width", 15.1)?;
        let both = native_change(&first, "knob_height", 20.1)?;
        let edited = std::str::from_utf8(&both)?.replace(
            "[ 0, 5, clamp_arm_width / 2 ]",
            "[ 0, 5.1, clamp_arm_width / 2 ]",
        );
        let third = edited.as_bytes();
        assert_eq!(
            accept(&both, third)?,
            BTreeMap::from([("main_translate_2_y".into(), 5.1)])
        );
        // The outer end of the short arm, top wall of the knob and start
        // face of the big arm move independently under the three changes.
        let probes = [
            [67.825, -10., 7.5],
            [knob_center[0] + 6.5, knob_center[1], 20.05],
            [45., 5.05, 7.55],
        ];
        for (src, expected) in [
            (&original[..], [false, false, true]),
            (&first[..], [true, false, true]),
            (&both[..], [true, true, true]),
            (third, [true, true, false]),
        ] {
            let bound = affine(src)?;
            assert_eq!(material_at(&bound.csg, &probes)?, expected, "{rev}");
            assert_eq!(material_at(&compile(src)?, &probes)?, expected, "{rev}");
        }
        let final_doc = affine(third)?;
        let (_, report) = freecad_target::emit_bound(&final_doc)?;
        for id in ["clamp_arm_width", "knob_height", "main_translate_2_y"] {
            assert_eq!(
                report.drivers[id].value_mm,
                read(third)?.bindings[id].value.unwrap()
            );
        }
        assert!(!report.drivers.contains_key("fillet"));
        let undo = BTreeMap::from([
            ("clamp_arm_width".into(), 15.),
            ("knob_height".into(), 20.),
            ("main_translate_2_y".into(), 5.),
        ]);
        assert_eq!(patch(third, &digest(third), &undo)?, original);
    }
    Ok(())
}

#[test]
#[ignore = "requires the current collected angle-clamp source"]
fn reject_unsupported_profile_edits_instead_of_dropping_a_component() -> Result<()> {
    let bytes = load(&clamp("clamp-d0bf3a7")?)?;
    let src = std::str::from_utf8(&bytes)?;
    for (old, new) in [
        ("gear_segments = 24", "gear_segments = 5000"),
        ("offset(-fillet)", "offset(-1000)"),
        ("clamp_angle = 90", "clamp_angle = 91"),
        ("r - f, h ]", "-r, h ]"),
        ("rotate_extrude()", "rotate_extrude(angle=95)"),
        ("offset(fillet / 2)", "offset(delta=fillet / 2)"),
    ] {
        let changed = src.replace(old, new);
        assert_ne!(src, changed);
        assert!(compile(changed.as_bytes()).is_err(), "{new}");
    }
    Ok(())
}
