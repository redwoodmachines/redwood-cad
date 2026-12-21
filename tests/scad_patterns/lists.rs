//! Released window stop and neighboring sources. The original authored
//! loop order, not the coordinates of the exported mesh, defines each copy.
use super::native_change;
use anyhow::{Context, Result};
use redwood_cad::{
    digest, freecad_target, load,
    scad_source::{Node, Unit, accept, affine, check_mesh, compile, material_at, patch, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

fn file(name: &str) -> Result<PathBuf> {
    Ok(
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("unseen/sources/p16-9f68663d5c")
            .join(name),
    )
}
fn group(node: &Node) -> &[Node] {
    let Node::Union(nodes) = node else {
        panic!("expected an implicit union")
    };
    nodes
}
fn offset(node: &Node) -> [f64; 3] {
    let Node::Translate { offset, .. } = node else {
        panic!("expected a positioned copy")
    };
    offset.each_ref().map(|d| d.value)
}
fn ends(node: &Node) -> (&[Node], &[Node]) {
    let Node::Difference { base, tools } = node else {
        panic!("expected a cut")
    };
    (group(&group(base)[0]), group(&tools[0]))
}

const EAR: &str = "main_cylinder_1_r";
const BORE: &str = "main_cylinder_3_r";
const TAPER: &str = "main_cylinder_2_h";

#[test]
#[ignore = "requires the collected window stop and STL"]
fn paired_ears_and_bores_match_the_published_mesh() -> Result<()> {
    let bytes = load(&file("window_stop.scad")?)?;
    let bound = affine(&bytes)?;
    let (ears, bores) = ends(&bound.csg.root);
    for instances in [ears, bores] {
        assert_eq!(
            instances.iter().map(offset).collect::<Vec<_>>(),
            [[15., 0., 0.], [-15., 0., 0.]]
        );
    }
    let (_, native) = freecad_target::emit_bound(&bound)?;
    for key in [EAR, BORE] {
        assert_eq!(native.drivers[key].consumers.len(), 2);
    }
    let upstream = load(&file("window_stop.stl")?)?;
    let check = check_mesh(&bound.csg, &upstream)?;
    assert_eq!((check.congruent, check.triangles), (932, 932));
    // Sum plate faces, end and bore walls and the visible tapered boss.
    // The 50-sided ends meet the rectangle at a chord between facet centers.
    let (s, c) = (std::f64::consts::PI / 50.).sin_cos();
    let k = 50. * s * c;
    let flange = 30. * 12. + k * (6. * 6. - 2. * 2. * 2.);
    let perimeter = 2. * (30. + 12.) - 4. * 6. * c + 100. * s * (6. + 2. * 2.);
    let slope = (13.5_f64).hypot((3.85 - 2.5) * c);
    let area = 2. * flange
        + 3. * perimeter
        + k * (2.5 * 2.5 - 3.85 * 3.85)
        + 50. * s * (3.85 + 2.5) * slope;
    assert!((check.area_mm2 - area).abs() < 0.01, "{area}");
    Ok(())
}

#[test]
#[ignore = "requires the collected window stop source"]
fn first_three_positive_plate_lengths_change_independent_material_regions() -> Result<()> {
    let original = load(&file("window_stop.scad")?)?;
    let bound = affine(&original)?;
    let positive: Vec<_> = bound
        .inputs
        .iter()
        .filter(|(_, value)| **value > 0.)
        .take(3)
        .map(|(name, _)| name.as_str())
        .collect();
    assert_eq!(
        positive,
        ["main_cube_1_x", "main_cube_1_y", "main_cube_1_z"]
    );
    let longer = native_change(&original, positive[0], 30.1)?;
    let wider = native_change(&longer, positive[1], 12.1)?;
    let thicker =
        std::str::from_utf8(&wider)?.replace("cube([30.1, 12.1, 3]", "cube([30.1, 12.1, 3.1]");
    assert_eq!(
        accept(&wider, thicker.as_bytes())?,
        BTreeMap::from([(positive[2].to_owned(), 3.1)])
    );
    // The regular 50-gon has a flat at y = 6 cos(π/50), just below
    // y = 6. Extending X adds only four narrow strips against those flats.
    for side in [-1., 1.] {
        let probes = [
            [side * 15.025, 5.994, 0.],
            [0., side * 6.025, 0.],
            [8., 0., side * 1.525],
        ];
        for (state, expected) in [
            (&original[..], [false, false, false]),
            (&longer[..], [true, false, false]),
            (&wider[..], [true, true, false]),
            (thicker.as_bytes(), [true, true, true]),
        ] {
            assert_eq!(material_at(&compile(state)?, &probes)?, expected);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected window stop source"]
fn both_copies_track_two_native_changes_and_an_authored_taper_edit() -> Result<()> {
    let original = load(&file("window_stop.scad")?)?;
    let narrower = native_change(&original, EAR, 5.8)?;
    let bored = native_change(&narrower, BORE, 2.25)?;
    let taller = std::str::from_utf8(&bored)?.replace("h =15", "h =16");
    assert_eq!(
        accept(&bored, taller.as_bytes())?,
        BTreeMap::from([(TAPER.into(), 16.)])
    );
    for side in [-1., 1.] {
        let points = [[side * 20.9, 0., 0.], [side * 17.1, 0., 0.], [0., 0., 15.5]];
        for (data, expected) in [
            (&original[..], [true, true, false]),
            (&narrower[..], [false, true, false]),
            (&bored[..], [false, false, false]),
            (taller.as_bytes(), [false, false, true]),
        ] {
            assert_eq!(material_at(&compile(data)?, &points)?, expected);
        }
    }
    let restore = BTreeMap::from([(EAR.into(), 6.), (BORE.into(), 2.), (TAPER.into(), 15.)]);
    assert_eq!(
        patch(taller.as_bytes(), &digest(taller.as_bytes()), &restore)?,
        original
    );
    Ok(())
}

#[test]
#[ignore = "requires the neighboring clamp and TinyISP sources"]
fn signed_lists_keep_trailing_commas_fractions_and_nested_order() -> Result<()> {
    let clamps = load(&file("clamps.scad")?)?;
    let Node::Difference { base, tools } = affine(&clamps)?.csg.root else {
        panic!("expected table clamp cut")
    };
    let ends = group(&group(&base)[1]);
    assert_eq!([offset(&ends[0])[0], offset(&ends[1])[0]], [18., -18.]);
    for (node, value) in group(&group(&base)[2]).iter().zip([220., 140.]) {
        let Node::Rotate { degrees, .. } = node else {
            panic!("expected two rotated connectors")
        };
        assert_eq!(degrees[2].value, value);
        assert!(degrees[2].binding.is_none());
    }
    let cutters = group(&group(&tools[0])[2]);
    assert_eq!(
        [offset(&cutters[0])[1], offset(&cutters[1])[1]],
        [0.3 * 24., 1.2 * 24.]
    );
    // Isolate the actual rounded_cube definition from the display wrappers.
    let case = load(&file("TinyISPCase.scad")?)?;
    let rounded = std::str::from_utf8(&case)?.replace("TinyISPBox();", "rounded_cube(w,h,ww);");
    let model = compile(rounded.as_bytes())?;
    let copies = group(&group(&model.root)[0]);
    assert_eq!(copies.len(), 2);
    for (row, x) in copies.iter().zip([-21.5, 21.5]) {
        let pair = group(row);
        assert_eq!(
            [offset(&pair[0]), offset(&pair[1])],
            [[x, -21.5, 0.], [x, 21.5, 0.]]
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected window stop source"]
fn list_parameters_retain_affine_links_and_conflicting_roles_stay_frozen() -> Result<()> {
    let bytes = load(&file("window_stop.scad")?)?;
    let source = std::str::from_utf8(&bytes)?;
    let list = format!(
        "pitch=15;\n{}",
        source
            .replace("[1,-1]", "[pitch,-pitch]")
            .replace("15*i", "i")
    );
    let bound = affine(list.as_bytes())?;
    assert_eq!(bound.inputs["pitch"], 15.);
    let shifted = native_change(list.as_bytes(), "pitch", 14.5)?;
    let moved = affine(&shifted)?;
    let (ears, bores) = ends(&moved.csg.root);
    for pair in [ears, bores] {
        assert_eq!([offset(&pair[0])[0], offset(&pair[1])[0]], [14.5, -14.5]);
    }
    let angles = list.replace("translate([i,0,0])", "rotate([0,0,i]) translate([15,0,0])");
    assert_eq!(
        read(angles.as_bytes())?.bindings["pitch"].unit,
        Unit::Degrees
    );
    let conflict = list.replace("translate([i,0,0])", "rotate([0,0,i]) translate([i,0,0])");
    let roles = read(conflict.as_bytes())?;
    assert_eq!(
        roles.bindings["pitch"].unit_conflicts,
        [Unit::Length, Unit::Degrees]
    );
    for fixed in [angles, conflict] {
        assert!(!affine(fixed.as_bytes())?.inputs.contains_key("pitch"));
    }
    Ok(())
}

#[test]
#[ignore = "requires the collected window stop source"]
fn conditionals_exact_ranges_and_bounded_list_products() -> Result<()> {
    let bytes = load(&file("window_stop.scad")?)?;
    let source = std::str::from_utf8(&bytes)?;
    let baseline = compile(&bytes)?;
    for list in [
        "[+1,-1,]",
        "[max(0,1),-1]",
        "[1:-2:-1]",
        "[$preview ? 0 : 1, -1]",
    ] {
        let same = source.replace("[1,-1]", list);
        assert_eq!(compile(same.as_bytes())?.root, baseline.root);
        assert!(
            accept(&bytes, same.as_bytes()).is_err(),
            "loop syntax is protected"
        );
    }
    let product = source
        .replace("i = [1,-1]", "i = [1,-1], j = [-0.5:1:0.5]")
        .replace("15*i,0,0", "15*i,j,0");
    let expanded = compile(product.as_bytes())?;
    let (ears, _) = ends(&expanded.root);
    assert_eq!(
        ears.iter().map(offset).collect::<Vec<_>>(),
        [
            [15., -0.5, 0.],
            [15., 0.5, 0.],
            [-15., -0.5, 0.],
            [-15., 0.5, 0.]
        ]
    );
    for bad in [
        "i=[]",
        "i=[1,,2]",
        "i=[1,missing]",
        "i=[[1,2],3]",
        "i=[1/0,-1]",
        "i=[1:0:5]",
        "i=[1:0.1:2]",
        "i=[1:-1]",
        "i=[0:4096]",
        "i=[1,-1],i=[1,-1]",
        "i=[1,-1],j=[i,-i]",
        "i=[1,-1],j=[0:2048]",
        "i=[1,-1]+[2,3]",
    ] {
        let modified = source.replace("i = [1,-1]", bad);
        assert!(compile(modified.as_bytes()).is_err(), "{bad}");
    }
    Ok(())
}
