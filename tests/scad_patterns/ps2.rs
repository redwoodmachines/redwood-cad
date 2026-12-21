//! jinnatar/ps2clamp. The two complete revisions differ only by a comment
//! and have the same published mesh. The earlier partial cut has no paired STL.
use super::native_change;
use anyhow::{Context, Result};
use redwood_cad::{
    digest, interpret, load,
    scad_source::{Node, Source, accept, affine, check_mesh, compile, material_at, patch, read},
};
use std::{
    collections::BTreeMap,
    env,
    f64::consts::{PI, TAU},
    path::PathBuf,
};

const CURRENT: &str = "p15-995de5ef24";
const PREVIOUS: &str = "p15-4e45df2a44";
const FIRST: &str = "p15-3ef15957cb";

fn source(rev: &str) -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("unseen/sources")
            .join(rev)
            .join("ps2clamp.scad"),
    )
}

// Integrate the plate minus four disjoint, full-depth regular polygons.
// These geometric preconditions apply to this edit sequence only.
fn section(src: &Source) -> (f64, f64, [f64; 3]) {
    let v = |k: &str| src.bindings[k].value.unwrap();
    let [l, w, t] = ["length", "width", "thickness"].map(v);
    let mut area = l * w;
    let mut perimeter = 2. * (l + w);
    let mut mx = area * l / 2.;
    let mut my = area * w / 2.;
    let mut previous: Vec<(f64, f64, f64)> = Vec::new();
    for i in 1..=4 {
        let pos = |field| v(&format!("main_translate_{i}_{field}"));
        let hole = |field| v(&format!("main_cylinder_{i}_{field}"));
        let (x, y, z) = (pos("x"), pos("y"), pos("z"));
        let (n, r) = (hole("fn"), hole("r1"));
        assert_eq!(n, 1000.);
        assert_eq!(r, hole("r2"));
        assert!(r > 0. && z < 0. && z + hole("h") > t);
        assert!(x > r && y > r && l - x > r && w - y > r);
        for &(a, b, s) in &previous {
            assert!((x - a).hypot(y - b) > r + s);
        }
        previous.push((x, y, r));
        let removed = n * r * r * (TAU / n).sin() / 2.;
        area -= removed;
        perimeter += 2. * n * r * (PI / n).sin();
        mx -= x * removed;
        my -= y * removed;
    }
    (
        area * t,
        2. * area + perimeter * t,
        [mx / area, my / area, t / 2.],
    )
}

#[test]
#[ignore = "requires the two published PS2 clamp source and STL pairs"]
fn highlighted_holes_preserve_the_published_plate_and_report_reversed_slivers() -> Result<()> {
    let path = source(CURRENT)?;
    let mesh_path = path.with_extension("stl");
    let mesh = load(&mesh_path)?;
    assert_eq!(mesh, load(&source(PREVIOUS)?.with_extension("stl"))?);
    let measured = interpret(&mesh_path, &mesh, true)?;
    let shape = &measured.single_part().context("expected one clamp")?.shape;
    assert_eq!(shape.bounds_mm, Some([[0.; 3], [50., 20., 5.]]));
    for rev in [PREVIOUS, CURRENT] {
        let bytes = load(&source(rev)?)?;
        let model = affine(&bytes)?;
        let report = check_mesh(&model.csg, &mesh)?;
        // Three horizontal slivers in the upstream ASCII STL have vertex
        // winding opposed to their stored normals. Keep this discrepancy.
        assert_eq!((report.triangles, report.congruent), (16028, 16025));
        assert_eq!(
            (report.reversed, report.same_side, report.degenerate),
            (3, 0, 0)
        );
        assert!(report.reversed_area_fraction * report.area_mm2 < 0.000206);
        let (volume, surface, center) = section(&read(&bytes)?);
        assert!((shape.volume_mm3.unwrap() - volume).abs() < 0.001);
        assert!((shape.area_mm2.unwrap() - surface).abs() < 0.002);
        for (actual, expected) in shape.centroid_mm.unwrap().into_iter().zip(center) {
            assert!((actual - expected).abs() < 1e-6);
        }
        // Preview emphasis doesn't change F6 geometry. It is still authored
        // source, so removing it cannot pass as a returned dimension edit.
        let plain = std::str::from_utf8(&bytes)?.replace("#cylinder", "cylinder");
        assert_eq!(compile(&bytes)?.root, compile(plain.as_bytes())?.root);
        assert!(accept(&bytes, plain.as_bytes()).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "requires the published current PS2 clamp source"]
fn socket_radius_and_length_changes_then_equal_volume_socket_shift() -> Result<()> {
    let initial = load(&source(CURRENT)?)?;
    let larger = native_change(&initial, "PS2radius", 6.1)?;
    let longer = native_change(&larger, "length", 50.1)?;
    let moved =
        std::str::from_utf8(&longer)?.replace("translate([16,10,-1])", "translate([16.1,10,-1])");
    let edits = BTreeMap::from([("main_translate_1_x".into(), 16.1)]);
    assert_eq!(accept(&longer, moved.as_bytes())?, edits);
    assert_eq!(patch(&longer, &digest(&longer), &edits)?, moved.as_bytes());
    // First the two sockets grow. Length then moves both the end face and
    // the right screw bore. Moving the first socket restores X symmetry
    // without changing volume or surface area.
    let probes = [
        [9.95, 10., 2.5],
        [40.05, 10., 2.5],
        [50.05, 2., 2.5],
        [44.05, 10., 2.5],
        [47.05, 10., 2.5],
        [22.15, 10., 2.5],
    ];
    for (bytes, material, vol, cx) in [
        (
            &initial[..],
            [true, true, false, false, true, true],
            3798.348716587,
            25.,
        ),
        (
            &larger[..],
            [false, false, false, false, true, true],
            3760.335695595,
            25.,
        ),
        (
            &longer[..],
            [false, false, true, true, false, true],
            3770.335695595,
            25.065502319,
        ),
        (
            moved.as_bytes(),
            [true, false, true, true, false, false],
            3770.335695595,
            25.05,
        ),
    ] {
        let model = affine(bytes)?;
        let (volume, _, center) = section(&read(bytes)?);
        assert!((volume - vol).abs() < 1e-6);
        assert!((center[0] - cx).abs() < 1e-8);
        assert_eq!(material_at(&model.csg, &probes)?, material);
        for z in [0.01, 4.99] {
            let bores = [16., 34., 4.5, 45.5].map(|x| [x, 10., z]);
            assert_eq!(material_at(&model.csg, &bores)?, [false; 4]);
        }
    }
    let restore = BTreeMap::from([
        ("PS2radius".into(), 6.),
        ("length".into(), 50.),
        ("main_translate_1_x".into(), 16.),
    ]);
    assert_eq!(
        patch(moved.as_bytes(), &digest(moved.as_bytes()), &restore)?,
        initial
    );
    for key in ["PS2radius", "screwradius", "thickness"] {
        assert!(
            patch(
                &initial,
                &digest(&initial),
                &BTreeMap::from([(key.into(), 0.)])
            )
            .is_err()
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires the first PS2 clamp revision, without a published export"]
fn first_partial_socket_uses_a_taper_and_implicit_facets() -> Result<()> {
    let bytes = load(&source(FIRST)?)?;
    let revised = patch(
        &bytes,
        &digest(&bytes),
        &BTreeMap::from([("PS2radius".into(), 6.1)]),
    )?;
    for (data, r, n) in [(&bytes, 6., 19), (&revised, 6.1, 20)] {
        let csg = compile(data)?;
        let Node::Difference { tools, .. } = &csg.root else {
            panic!("expected a cut")
        };
        let [Node::Translate { child, .. }] = tools.as_slice() else {
            panic!("expected one translated tool")
        };
        let Node::Cylinder {
            height,
            bottom_radius,
            top_radius,
            facets,
            ..
        } = child.as_ref()
        else {
            panic!("expected a frustum")
        };
        assert_eq!(
            (height.value, bottom_radius.value, top_radius.value, *facets),
            (6., r, 1., n)
        );
        let probes = [[15., 0.5, 4.9], [15., 4., 1.], [15., 4., 4.], [15., 7., 1.]];
        assert_eq!(material_at(&csg, &probes)?, [false, false, true, true]);
    }
    Ok(())
}
