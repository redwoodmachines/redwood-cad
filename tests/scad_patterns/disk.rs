//! Independent section integrals for the released SATA bracket edit sequence.
//! The two corner cutouts are quarters of regular polygons. Only the
//! right-hand cutout is stretched, so its area scales by sx while its
//! perimeter must be summed edge by edge. The base has three bores. Above
//! the base there are three posts, only the center post is drilled.
pub fn disk(v: impl Fn(&str) -> f64, sx: f64) -> (f64, f64) {
    use std::f64::consts::{PI, TAU};
    let (w, l, b) = (v("tray_width"), v("tray_length"), v("baseplate_height"));
    let (h, r, a) = (
        v("spacer_height"),
        v("spacer_diam") / 2.,
        v("screwdiam") / 2.,
    );
    let n = v("special_fn");
    let left = v("baseplate_cylinder_1_d") / 2.;
    let right = v("baseplate_cylinder_2_d") / 2.;
    assert_eq!(n % 4., 0.);
    assert!(h > b && r > a && w > left + sx * right && l > left.max(right));
    let area = |radius: f64| radius.powi(2) * n * (TAU / n).sin() / 2.;
    let side = |radius: f64| radius * 2. * n * (PI / n).sin();
    let base = w * l - (area(left) + sx * area(right)) / 4. - 3. * area(a);
    let posts = 3. * area(r) - area(a);
    let right_arc: f64 = (0..(n as usize / 4))
        .map(|i| {
            let t = TAU / n * (i as f64 + 0.5);
            (sx * t.sin()).hypot(t.cos())
        })
        .sum::<f64>()
        * side(right)
        / n;
    let outer = 2. * (w + l) - 2. * left - (1. + sx) * right + side(left) / 4. + right_arc;
    let volume = b * base + (h - b) * posts;
    let surface = 2. * base + b * (outer + 3. * side(a)) + (h - b) * (3. * side(r) + side(a));
    (volume, surface)
}

use super::native_change;
use anyhow::{Context, Result};
use redwood_cad::{
    digest, interpret, load,
    scad_source::{accept, affine, check_mesh, compile, material_at, patch, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

const LEFT: &str = "baseplate_cylinder_1_d";
const RIGHT: &str = "baseplate_cylinder_2_d";
const PLATE: &str = "baseplate_height";
const SX: f64 = 63. / 55.;

fn bracket(rev: &str) -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("blind/sources")
            .join(rev)
            .join("bracket.scad"),
    )
}

#[test]
#[ignore = "requires the four SATA bracket source and mesh pairs"]
fn distinct_source_versions_reveal_a_stale_reference_mesh() -> Result<()> {
    let current = load(&bracket("disk-dd87b51")?)?;
    let original = load(&bracket("disk-4f06217")?.with_extension("stl"))?;
    for (rev, sx, stale) in [
        ("disk-4f06217", 1., false),
        ("disk-4a39a93", SX, true),
        ("disk-dd87b51", SX, false),
        ("disk-e124757", SX, false),
    ] {
        let file = bracket(rev)?;
        let bytes = load(&file)?;
        assert_eq!(bytes == current, sx == SX);
        let stl = file.with_extension("stl");
        let mesh = load(&stl)?;
        let check = check_mesh(&affine(&bytes)?.csg, &mesh)?;
        assert_eq!(check.triangles, 1584);
        let src = read(&bytes)?;
        let (volume, area) = disk(|key| src.bindings[key].value.unwrap(), sx);
        let measured = interpret(&stl, &mesh, true)?;
        let shape = &measured.single_part().context("expected mesh")?.shape;
        let dv = (shape.volume_mm3.unwrap() - volume).abs();
        let da = (shape.area_mm2.unwrap() - area).abs();
        if stale {
            // The source changed at this revision but the STL did not.
            assert_eq!(mesh, original);
            assert_eq!(check.congruent, 833);
            assert!(dv > 172. && da > 174.);
        } else {
            assert_eq!(check.congruent, check.triangles);
            assert!(dv < 0.01 && da < 0.01);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires the current SATA bracket source"]
fn two_corner_edits_and_a_returned_plate_edit_have_distinct_effects() -> Result<()> {
    let initial = load(&bracket("disk-dd87b51")?)?;
    let model = affine(&initial)?;
    assert_eq!(model.inputs[LEFT], 55.);
    assert_eq!(model.inputs[RIGHT], 55.);
    assert!(model.inputs.keys().all(|k| !k.contains("_scale_")));
    let first = native_change(&initial, LEFT, 55.1)?;
    let second = native_change(&first, RIGHT, 55.1)?;
    let authored =
        std::str::from_utf8(&second)?.replace("baseplate_height = 2.0;", "baseplate_height = 2.1;");
    assert_eq!(
        accept(&second, authored.as_bytes())?,
        BTreeMap::from([(PLATE.into(), 2.1)])
    );
    // The diagonal probes straddle a flat, not a circumcircle. The second
    // lies in the reflected and horizontally stretched right-hand cutout.
    let q = 27.525 * (std::f64::consts::PI / 60.).cos() / 2_f64.sqrt();
    let points = [
        [q, q, 1.],
        [70. - SX * q, q, 1.],
        [35., 25., 2.05],
        [33., 5., 1.],
        [33., 5., 2.05],
    ];
    for (data, expected, volume) in [
        (
            &initial[..],
            [true, true, false, false, false],
            4873.6401888241,
        ),
        (
            &first[..],
            [false, true, false, false, false],
            4869.3244698969,
        ),
        (
            &second[..],
            [false, false, false, false, false],
            4864.3810100349,
        ),
        (
            authored.as_bytes(),
            [false, false, true, false, false],
            5076.7463940339,
        ),
    ] {
        let src = read(data)?;
        let (oracle, _) = disk(|k| src.bindings[k].value.unwrap(), SX);
        assert!((volume - oracle).abs() < 1e-7);
        assert_eq!(material_at(&affine(data)?.csg, &points)?, expected);
        assert_eq!(material_at(&compile(data)?, &points)?, expected);
    }
    let mut undo = BTreeMap::from([(LEFT.into(), 55.), (RIGHT.into(), 55.)]);
    assert_eq!(patch(&second, &digest(&second), &undo)?, initial);
    // Preserve the exact submitted text for a native revert. The scalar
    // 2 alone cannot reveal whether the author originally wrote 2 or 2.0.
    undo.insert(PLATE.into(), 2.);
    assert_eq!(accept(authored.as_bytes(), &initial)?, undo);
    let reset = patch(authored.as_bytes(), &digest(authored.as_bytes()), &undo)?;
    assert_eq!(accept(authored.as_bytes(), &reset)?, undo);
    assert_eq!(compile(&reset)?.root, compile(&initial)?.root);
    Ok(())
}

#[test]
#[ignore = "requires the current SATA bracket source"]
fn dimensionless_scale_links_are_source_only_and_invalid_scales_are_refused() -> Result<()> {
    let bytes = load(&bracket("disk-dd87b51")?)?;
    let original = std::str::from_utf8(&bytes)?;
    let named = original.replace("63/55, 1, 1", "tray_width/55, 1, 1");
    let model = affine(named.as_bytes())?;
    assert!(!model.inputs.contains_key("tray_width"));
    assert!(model.inputs.contains_key(RIGHT));
    for operation in [
        "scale([0, 1, 1])",
        "scale([1, 2, 1]) rotate([0,0,45])",
        "mirror([1,1,0])",
    ] {
        let modified = original.replace("scale([63/55, 1, 1])", operation);
        assert!(compile(modified.as_bytes()).is_err(), "{operation}");
    }
    let original_tree = compile(&bytes)?;
    let points = [
        [35., 25., 1.],
        [33., 5., 1.],
        [12., 42., 5.],
        [12., -42., 5.],
    ];
    let expected = material_at(&original_tree, &points)?;
    let reflected = original.replace(
        "difference(){\n    baseplate();",
        "mirror([0,1,0]) difference(){\n    baseplate();",
    );
    assert_ne!(reflected, original);
    let reflected_points = points.map(|[x, y, z]| [x, -y, z]);
    assert_eq!(
        material_at(&affine(reflected.as_bytes())?.csg, &reflected_points)?,
        expected
    );
    Ok(())
}
