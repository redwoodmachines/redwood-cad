//! Language checks based on the published hose and two angle-clamp revisions.
//! Wrapping an existing call isolates argument semantics from geometry coverage.
use anyhow::{Context, Result};
use redwood_cad::{
    digest, load,
    scad_source::{Node, accept, affine, compile, patch, read},
};
use std::{collections::BTreeMap, env, path::PathBuf};

const HOSE: &str = include_str!("fixtures/hose/after.scad");
const CALL: &str = "stepped_adapter_no_overhang();";

#[test]
fn forwarded_children_retain_the_callers_dimensions() -> Result<()> {
    let wrapped = HOSE.replace(
        CALL,
        r#"module place(length, hidden) {
              if (!hidden) translate([length, 0]) children();
           }
           module mount(distance, visible) {
              if (visible) place(length=distance) rotate([90]) children();
           }
           mount(visible=true, distance=saw_side_adapter_length) stepped_adapter_no_overhang();"#,
    );
    let bound = affine(wrapped.as_bytes())?;
    let Node::Translate { offset, child } = &bound.csg.root else {
        panic!("expected mounted adapter")
    };
    assert_eq!(offset.each_ref().map(|x| x.value), [22., 0., 0.]);
    assert!(offset[2].binding.is_none());
    let id = offset[0]
        .binding
        .as_ref()
        .unwrap()
        .strip_prefix("expr:")
        .unwrap();
    assert_eq!(bound.formulas[id].terms["saw_side_adapter_length"], 1.);
    let Node::Rotate { degrees, child } = child.as_ref() else {
        panic!("expected Euler rotation")
    };
    assert_eq!(degrees.each_ref().map(|d| d.value), [90., 0., 0.]);
    assert_eq!(child.as_ref(), &affine(HOSE.as_bytes())?.csg.root);
    for args in [
        "true, visible=true",
        "22, distance=22",
        "visible=true, 22",
        "visible=true, unknown=22",
        "visible=true",
        "distance=22, visible=1",
    ] {
        let bad = wrapped.replace("visible=true, distance=saw_side_adapter_length", args);
        assert!(compile(bad.as_bytes()).is_err(), "{args}");
    }
    Ok(())
}

#[test]
fn omitted_flags_can_disable_a_tool_but_cannot_promote_a_tool_to_the_base() -> Result<()> {
    let src = HOSE.replace("no_overhang() {", "no_overhang(enabled) {");
    let optional = src.replace("translate([", "if (enabled) translate([");
    let Node::Difference { tools, .. } = compile(optional.as_bytes())?.root else {
        panic!("expected stepped adapter")
    };
    assert_eq!(tools.len(), 1);
    let enabled = optional.replace(CALL, "stepped_adapter_no_overhang(enabled=true);");
    assert_eq!(
        compile(enabled.as_bytes())?.root,
        compile(HOSE.as_bytes())?.root
    );
    let no_base = src.replacen("cylinder(h =", "if (enabled) cylinder(h =", 1);
    assert!(compile(no_base.as_bytes()).is_err());
    Ok(())
}

#[test]
#[ignore = "requires both released angle-clamp sources"]
fn released_clamps_keep_their_exact_control_flow_and_profile_operations() -> Result<()> {
    let root = PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?);
    for rev in ["clamp-58cf8b9", "clamp-d0bf3a7"] {
        let file = root
            .join("blind/sources")
            .join(rev)
            .join("angle-clamp.scad");
        let bytes = load(&file)?;
        let source = read(&bytes)?;
        assert_eq!(source.bindings["special_fn"].value, Some(64.));
        assert_eq!(source.bindings["main_translate_2_y"].value, Some(5.));
        for series in [
            [
                ("clamp_arm_width", 15.1),
                ("knob_height", 20.1),
                ("main_translate_2_y", 5.1),
            ],
            [
                ("clamp_arm_length", 92.),
                ("knob_height", 22.),
                ("bolt_thread_diameter", 6.),
            ],
        ] {
            let mut current = bytes.clone();
            let mut restore = BTreeMap::new();
            for (name, value) in series {
                restore.insert(name.to_owned(), source.bindings[name].value.unwrap());
                let edit = BTreeMap::from([(name.to_owned(), value)]);
                let next = patch(&current, &digest(&current), &edit)?;
                assert_eq!(accept(&current, &next)?, edit);
                current = next;
            }
            assert_eq!(patch(&current, &digest(&current), &restore)?, bytes);
            for revision in [&bytes, &current] {
                let model = affine(revision)?;
                assert!(model.inputs.contains_key("clamp_arm_width"));
                assert!(model.inputs.contains_key("knob_height"));
                assert!(!model.inputs.contains_key("fillet"));
            }
        }
    }
    Ok(())
}
