//! One projected rectangular wall and a directly dimensioned strip at its top.
//! Resolve the dimension from the selected sketch entities. Check the exposed
//! face against the original prefix before binding either editable dimension.
use super::{History, Intent, prefix, safe_key};
use crate::scad_source::{Csg, Dim, Node};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;

#[path = "cap_constraints.rs"]
mod constraints;

type Point = [f64; 3];
type Bounds = [Point; 2];
const EPS: f64 = 1e-8; // mm
const AXES: [Point; 3] = [[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]];

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CapProof {
    pub driver: String,
    pub nominal_mm: f64,
    pub feature_id: String,
    pub sketch_id: String,
    pub parameter_id: String,
    pub constraint_id: String,
    pub projection_id: i64,
    pub depth_parameter_id: String,
    sketch_owner: String,
    origin_mm: Point,
    u_range: [f64; 2],
    v_range: [f64; 2],
    base_v: f64,
}

fn only(v: &Value) -> Option<&Value> {
    let [one] = v.as_array()?.as_slice() else {
        return None;
    };
    Some(one)
}

fn row<'a>(design: &'a Value, field: &str, id: &str) -> Option<&'a Value> {
    let mut hits = design[field].as_array()?.iter().filter(|r| r["id"] == id);
    let found = hits.next()?;
    hits.next().is_none().then_some(found)
}

fn vector(v: &Value) -> Option<Point> {
    Some([v["x"].as_f64()?, v["y"].as_f64()?, v["z"].as_f64()?])
}

fn literal_mm(txt: &str) -> Option<f64> {
    let mm = txt.strip_suffix("[mm]")?.trim().parse::<f64>().ok()?;
    (mm.is_finite() && mm > EPS).then_some(mm)
}

// Only a fresh sketch immediately followed by the last sketch-based sweep
// qualifies. Prefix validation separately checks the scope and join target.
fn terminal_pair(d: &Value) -> Option<(&Value, &Value)> {
    let timeline = only(&d["containers"])?;
    if timeline["kind"] != "ordered" || timeline["value"]["kind"] != "timeline" {
        return None;
    }
    let mut by_id = BTreeMap::new();
    for f in d["features"].as_array()? {
        if by_id.insert(f["id"].as_str()?, f).is_some() {
            return None;
        }
    }
    let mut sketch = None;
    let mut pair = None;
    for member in timeline["value"]["members"].as_array()? {
        if member["kind"] != "feature" {
            break;
        }
        let f = *by_id.get(member["value"].as_str()?)?;
        if f["suppressed"]["kind"] != "literal" || f["suppressed"]["value"] != false {
            break;
        }
        let op = &f["definition"]["operation"];
        match op["kind"].as_str()? {
            "sketch" => sketch = Some(f),
            "extrude"
                if op["value"]["profile"]["picks"]["value"][0]["target"]["kind"]
                    == "sketch_region" =>
            {
                pair = sketch.take().map(|s| (s, f));
            }
            _ => break,
        }
    }
    pair
}

pub(super) fn capture(design: &Value) -> Option<CapProof> {
    let (owner, f) = terminal_pair(design)?;
    let scope = only(&design["scopes"])?["definition"].as_str()?;
    let op = &f["definition"]["operation"]["value"];
    let profile = &op["profile"];
    let hit = &only(&profile["picks"]["value"])?["target"]["value"];
    let id = hit["sketch"].as_str()?;
    let s = row(design, "sketches", id)?;
    let plane = &s["plane"];
    let frame = &plane["resolved"];
    let origin_mm = vector(&frame["origin"])?;
    let axes = [
        vector(&frame["x_axis"])?,
        vector(&frame["y_axis"])?,
        vector(&frame["z_axis"])?,
    ];
    let span = &op["span"];
    if axes != AXES
        || plane["kind"] != "placed"
        || !plane["after"].as_array()?.is_empty()
        || !plane["resolved_in"].as_object()?.is_empty()
        || owner["id"] != s["owner"]
        || owner["definition"]["operation"]["value"] != id
        || profile["at"]["kind"] != "input"
        || profile["picks"]["kind"] != "named"
        || !hit["region"]["holes"].as_array()?.is_empty()
        || op["output"]["boolean"]["op"]["kind"] != "join"
        || op["output"]["body"]["kind"] != "solid"
        || !op["native_options"].as_object()?.is_empty()
        || !op["source_settings"].as_object()?.is_empty()
        || op["origin"]["kind"] != "profile_plane"
        || op["direction"]["kind"] != "profile_normal"
        || op["direction"]["reversed"]["kind"] != "literal"
        || op["direction"]["reversed"]["value"] != false
        || span["kind"] != "between"
        || span["start"]["kind"] != "at_origin"
        || span["end"]["kind"] != "amount"
        || span["end"]["value"]["kind"] != "parameter"
    {
        return None;
    }
    let c = constraints::capture(design, id, hit["region"]["outer"].as_array()?)?;
    let depth_id = span["end"]["value"]["value"].as_str()?;
    let depth = row(design, "parameters", depth_id)?;
    let expr = &depth["definition"]["value"];
    let raw = literal_mm(expr["value"]["text"].as_str()?)?;
    let unit = only(&depth["unit"])?;
    if !safe_key(&c.driver)
        || !safe_key(depth["name"].as_str()?)
        || depth["name"] == c.driver
        || depth_id == c.parameter_id
        || row(design, "parameters", &c.parameter_id)?["scope"] != scope
        || depth["scope"] != scope
        || depth["owner"]["kind"] != "feature"
        || depth["owner"]["value"] != f["id"]
        || depth["value"]["kind"] != "number"
        || depth["kind"]["kind"] != "quantity"
        || unit["symbol"] != "mm"
        || unit["power"] != 1
        || depth["definition"]["kind"] != "expression"
        || expr["kind"] != "neutral"
        || !expr["value"]["refs"].as_array()?.is_empty()
        || !expr["value"]["measures"].as_array()?.is_empty()
        || (raw - depth["value"]["value"].as_f64()?).abs() > EPS
    {
        return None;
    }
    Some(CapProof {
        driver: c.driver,
        nominal_mm: c.nominal_mm,
        feature_id: f["id"].as_str()?.into(),
        sketch_id: id.into(),
        sketch_owner: s["owner"].as_str()?.into(),
        depth_parameter_id: depth_id.into(),
        parameter_id: c.parameter_id,
        constraint_id: c.constraint_id,
        projection_id: c.projection_id,
        origin_mm,
        u_range: c.u_range,
        v_range: c.v_range,
        base_v: c.base_v,
    })
}

// Evaluate only true axis-aligned boxes. A general rotated bounding box
// cannot prove that material exists where the sketch claims support.
pub(super) fn bounds(node: &Node) -> Option<Bounds> {
    let b = match node {
        Node::Cube {
            size,
            center: false,
        } => [[0.; 3], std::array::from_fn(|k| size[k].value)],
        Node::Translate { offset, child } => {
            bounds(child)?.map(|p| std::array::from_fn(|k| p[k] + offset[k].value))
        }
        Node::Rotate { degrees, child } => {
            let [mut lo, mut hi] = bounds(child)?;
            for (i, d) in degrees.iter().enumerate() {
                let angle = d.value / 90.;
                if angle.abs() > 4. || angle.fract() != 0. {
                    return None;
                }
                let (a, b) = ((i + 1) % 3, (i + 2) % 3);
                for _ in 0..(angle as i32).rem_euclid(4) {
                    [lo[a], hi[a], lo[b], hi[b]] = [-hi[b], -lo[b], lo[a], hi[a]];
                }
            }
            [lo, hi]
        }
        _ => return None,
    };
    (b.iter().flatten().all(|v| v.is_finite()) && (0..3).all(|i| b[1][i] - b[0][i] > EPS))
        .then_some(b)
}

fn agrees(a: Bounds, b: Bounds) -> bool {
    a.into_iter()
        .flatten()
        .zip(b.into_iter().flatten())
        .all(|(x, y)| (x - y).abs() <= EPS)
}

// The native projection number is opaque. Independently require one exposed
// +X face exactly matching the projected rectangle, and no obstructing solid.
fn exposed(previous: &[Node], face: Bounds) -> Result<()> {
    let mut seen = false;
    for node in previous {
        let [lo, hi] = bounds(node).context("cap support needs orthogonal boxes")?;
        let plane = face[0][0];
        if hi[0] < plane - EPS
            || lo[0] > plane + EPS
            || (1..3).any(|i| hi[i] <= face[0][i] + EPS || lo[i] >= face[1][i] - EPS)
        {
            continue;
        }
        ensure!(
            !seen && agrees([[hi[0], lo[1], lo[2]], hi], face),
            "ambiguous or obstructed support face"
        );
        seen = true;
    }
    ensure!(seen, "missing supporting wall");
    Ok(())
}

fn fixed(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}

pub(super) fn update(h: &History, model: &mut Csg, cap: &CapProof, thickness: f64) -> Result<()> {
    let original = prefix::csg_prefix(h)?;
    ensure!(
        original.model == *model && original.sweep_ids.last() == Some(&cap.feature_id),
        "expected the matching unmodified prefix ending at the cap"
    );
    let solid = h.extrusion(&cap.feature_id)?;
    let p = h
        .parameters
        .get(&cap.driver)
        .context("missing thickness parameter")?;
    let depth = h
        .parameters
        .get(&solid.parameter_key)
        .context("missing cap depth")?;
    let sketch = h
        .features
        .iter()
        .find(|f| f.id == cap.sketch_owner)
        .context("missing cap sketch")?;
    ensure!(
        safe_key(&cap.driver)
            && cap.driver != solid.driver
            && p.id == cap.parameter_id
            && p.name.as_ref() == Some(&cap.driver)
            && p.owner_id.as_ref() == Some(&cap.sketch_owner)
            && p.unit.as_deref() == Some("mm")
            && p.value == Some(cap.nominal_mm)
            && p.expression
                .as_deref()
                .and_then(literal_mm)
                .is_some_and(|v| (v - cap.nominal_mm).abs() <= EPS)
            && sketch.suppressed == Some(false)
            && sketch.operation == "sketch"
            && sketch.parameter_keys.contains(&cap.driver)
            && depth.id == cap.depth_parameter_id
            && depth.name.as_ref() == Some(&solid.driver)
            && depth
                .expression
                .as_deref()
                .and_then(literal_mm)
                .zip(depth.value)
                .is_some_and(|(a, b)| (a - b).abs() <= EPS)
            && solid.sketch_id == cap.sketch_id
            && solid.source_intent == Intent::JoinTool
            && !solid.reversed
            && solid.frame.origin_mm == cap.origin_mm
            && [solid.frame.x_axis, solid.frame.y_axis, solid.frame.normal] == AXES,
        "changed cap sketch or source bindings"
    );

    let Node::Union(nodes) = &mut model.root else {
        anyhow::bail!("cap requires an additive prefix")
    };
    let (last, previous) = nodes.split_last_mut().context("missing cap sweep")?;
    let [x, y, z] = cap.origin_mm;
    let [u0, u1] = cap.u_range;
    let [low, high] = cap.v_range;
    ensure!(
        u1 - u0 > EPS
            && high - low > EPS
            && low - cap.base_v > EPS
            && (high - low - cap.nominal_mm).abs() <= EPS
            && thickness > EPS
            && high - thickness - cap.base_v > EPS,
        "cap thickness must remain inside the projected wall"
    );
    let face = [[x, y + cap.base_v, z - u1], [x, y + high, z - u0]];
    exposed(previous, face)?;
    let span = |start| {
        [
            [x, y + start, z - u1],
            [x + solid.depth_mm, y + high, z - u0],
        ]
    };
    ensure!(
        agrees(bounds(last).context("nonrectangular cap")?, span(low)),
        "selected strip and cap sweep disagree"
    );

    // Local +X follows the sweep. Local +Y points downward from the fixed
    // top and local +Z runs across the strip, so both edits use direct lengths.
    let replacement = Node::Translate {
        offset: face[1].map(fixed),
        child: Box::new(Node::Rotate {
            degrees: [180., 0., 0.].map(fixed),
            child: Box::new(Node::Cube {
                center: false,
                size: [
                    Dim {
                        binding: Some(solid.driver.clone()),
                        value: solid.depth_mm,
                    },
                    Dim {
                        binding: Some(cap.driver.clone()),
                        value: thickness,
                    },
                    fixed(u1 - u0),
                ],
            }),
        }),
    };
    ensure!(
        agrees(
            bounds(&replacement).context("invalid cap")?,
            span(high - thickness)
        ),
        "edited cap escaped the specified bounds"
    );
    *last = replacement;
    Ok(())
}
