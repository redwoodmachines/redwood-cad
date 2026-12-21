//! Source-bound FreeCAD adapter for a solved sketch and a single normal pad.
use super::ir::*;
use crate::{interpret, model::Shape};
use anyhow::{Context, Result, ensure};
use roxmltree::Node;
use std::{ops::Range, path::Path};

pub struct NativePad {
    pub program: Program,
    pub length: Range<usize>,
    pub caches: [String; 2],
}
pub(super) fn only<'a, 'b>(n: Node<'a, 'b>, tag: &str) -> Result<Node<'a, 'b>> {
    let mut matches = n.descendants().filter(|n| n.has_tag_name(tag));
    let node = matches.next().with_context(|| format!("expected {tag}"))?;
    ensure!(matches.next().is_none(), "ambiguous {tag}");
    Ok(node)
}
fn property<'a, 'b>(n: Node<'a, 'b>, name: &str, tag: &str) -> Result<Node<'a, 'b>> {
    let mut matches = n
        .descendants()
        .filter(|n| n.has_tag_name("Property") && n.attribute("name") == Some(name));
    let v = only(
        matches.next().with_context(|| format!("missing {name}"))?,
        tag,
    )?;
    ensure!(matches.next().is_none(), "ambiguous {name}");
    Ok(v)
}
pub(super) fn attr<'a>(n: Node<'a, '_>, key: &str) -> Result<&'a str> {
    n.attribute(key).with_context(|| format!("missing {key}"))
}
pub(super) fn value(n: Node<'_, '_>, name: &str) -> Result<f64> {
    let x = attr(n, name)?.parse::<f64>()?;
    ensure!(x.is_finite(), "invalid {name}");
    Ok(x)
}
pub fn lift(id: &str, xml: Node<'_, '_>, sketch: &str, pad: &str) -> Result<NativePad> {
    let data = only(xml, "ObjectData")?;
    let object = |name| {
        data.children()
            .find(|n| n.has_tag_name("Object") && n.attribute("name") == Some(name))
            .context("object has no data")
    };
    let s = object(sketch)?;
    let p = object(pad)?;
    ensure!(
        data.children().filter(|n| n.has_tag_name("Object")).count() == 2
            && !data.descendants().any(|n| n.has_tag_name("Expression")),
        "unsupported pad dependencies"
    );
    for o in [s, p] {
        let t = property(o, "Placement", "PropertyPlacement")?;
        for key in ["Px", "Py", "Pz", "Q0", "Q1", "Q2", "Q3"] {
            ensure!(
                value(t, key)? == if key == "Q3" { 1. } else { 0. },
                "transformed sketches require a different writer"
            );
        }
    }
    ensure!(
        attr(property(s, "Support", "LinkSub")?, "value")?.is_empty()
            && attr(property(p, "Sketch", "Link")?, "value")? == sketch
            && attr(property(p, "Midplane", "Bool")?, "value")? == "false"
            && attr(property(p, "Reversed", "Bool")?, "value")? == "false"
            && attr(property(p, "Type", "Integer")?, "value")? == "0",
        "unsupported sketch support or pad direction"
    );
    let input = property(p, "Length", "Float")?;
    let length = value(input, "value")?;
    ensure!(
        attr(property(s, "ExternalGeometry", "LinkSubList")?, "count")? == "0",
        "external sketch constraint"
    );
    let program = super::profile::lift(id, s, pad, "pad_length", length)?;
    let caches = [
        attr(property(p, "AddShape", "Part")?, "file")?.into(),
        attr(property(p, "Shape", "Part")?, "file")?.into(),
    ];
    ensure!(caches[0] != caches[1], "unexpected shared cache");
    Ok(NativePad {
        program,
        length: input
            .attribute_node("value")
            .context("missing pad length")?
            .range_value(),
        caches,
    })
}
pub fn verify_shape(part: Extrusion, shape: &Shape) -> Result<()> {
    if let Some(metrics) = part.profile {
        return super::profile::verify_shape(metrics, part.length, shape);
    }
    let volume = shape.volume_mm3.context("unverified solid volume")?;
    ensure!(
        (volume - part.volume()).abs() <= 1e-6_f64.max(part.volume() * 1e-7),
        "pad and stored volume disagree"
    );
    let r = part.outer;
    let bounds = shape.bounds_mm.context("missing pad bounds")?;
    let expected = [[-r, -r, 0.], [r, r, part.length]];
    ensure!(
        bounds
            .iter()
            .flatten()
            .zip(expected.iter().flatten())
            .all(|(x, y)| (x - y).abs() < 1e-6),
        "pad and stored extents disagree"
    );
    let area = 2.
        * std::f64::consts::PI
        * (part.outer + part.inner)
        * (part.outer - part.inner + part.length);
    ensure!(
        shape.faces == Some(4)
            && (shape.area_mm2.context("missing pad area")? - area).abs()
                <= 1e-6_f64.max(area * 1e-7),
        "pad surface mismatch"
    );
    Ok(())
}

fn check_brep(bytes: &[u8], part: Extrusion) -> Result<()> {
    let doc = interpret(Path::new("cache.brep"), bytes, true)?;
    verify_shape(
        part,
        &doc.single_part()
            .context("expected one cached solid")?
            .shape,
    )
}

/// Follow OCCT location and edge references for both shared and separate caps.
/// Validate the analytic profile against each stored solid before and after.
pub fn rewrite_cache(bytes: &[u8], part: Extrusion, new_height: f64) -> Result<Vec<u8>> {
    check_brep(bytes, part)?;
    let segments = part
        .profile
        .context("missing checked curve profile")?
        .segments;
    let output = super::profile::cache::rewrite(bytes, part.length, new_height, segments)?;
    if part.length != new_height {
        check_brep(
            &output,
            Extrusion {
                length: new_height,
                ..part
            },
        )?;
    }
    Ok(output)
}
