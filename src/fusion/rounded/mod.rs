//! The first stock operation when a complete authored sketch can
//! be attached to its own solved sketch and its own evaluated solid. Sketch
//! dimensions remain independent even when their cached numeric values match.
mod angle;
#[cfg(test)]
mod checks;
mod constraints;
mod geometry;
mod native;
mod projection;
mod ring;
mod shoulder;
mod tab;
use super::{History, Intent, lift, safe_key};
use crate::scad_source::{BoundCsg, Dim};
pub(super) use angle::capture as capture_angle;
pub use angle::{Angle, AngleProof, angle};
use anyhow::{Context, Result, bail, ensure};
use cadmpeg_ir::CadIr;
use serde::{Deserialize, Serialize};
use serde_json::Value;
pub(super) use shoulder::capture as capture_shoulder;
pub use shoulder::{Shoulder, ShoulderProof, shoulder};
use std::{collections::BTreeMap, f64::consts::PI};

const EPS: f64 = 1e-7;
type Point = [f64; 2];
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= EPS
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Ring {
    edge_ids: Vec<String>,
    corners: [Point; 4],
    radii_mm: [f64; 4],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
enum Dimensions {
    Rounded(Box<constraints::Proof>),
    Sharp(Box<constraints::SharpProof>),
    Tab(Box<tab::Proof>),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoundedProof {
    source_sha256: String,
    sketch_feature_id: String,
    sketch_id: String,
    feature_id: String,
    feature: String,
    sketch_origin_mm: [f64; 3],
    #[serde(default, skip_serializing_if = "geometry::Basis::is_identity")]
    basis: geometry::Basis,
    ring: Ring,
    dimensions: Dimensions,
    depth_key: String,
    depth_parameter_id: String,
    nominal_depth_mm: f64,
    native: native::Proof,
    stop_reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rounded {
    pub model: BoundCsg,
    pub drivers: BTreeMap<String, f64>,
    pub feature: String,
    pub width_mm: f64,
    pub height_mm: f64,
    pub depth_mm: f64,
    /// SW, SE, NE, NW in the fixed sketch frame.
    pub radii_mm: [f64; 4],
    pub corner_drivers: Vec<String>,
    pub anchor_corner: Option<usize>,
    /// Chosen recipient datum for a freely translating source sketch.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub held_endpoint_mm: Option<Point>,
    pub bounds_mm: [[f64; 3]; 2],
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub tolerance_mm: f64,
    pub nominal: RoundedProof,
    pub stop_reason: String,
    pub limitations: String,
}

fn row<'a>(d: &'a Value, key: &str, id: &str) -> Result<&'a Value> {
    let mut found = d[key]
        .as_array()
        .context("missing source table")?
        .iter()
        .filter(|v| v["id"] == id);
    let result = found.next().context("missing source identity")?;
    ensure!(found.next().is_none(), "ambiguous source identity");
    Ok(result)
}

fn roots(d: &Value) -> Result<(&str, &str)> {
    let [container] = d["containers"]
        .as_array()
        .context("missing source timeline")?
        .as_slice()
    else {
        bail!("a single timeline is required")
    };
    let graph = &container["value"];
    let members = graph["members"]
        .as_array()
        .context("missing timeline members")?;
    ensure!(
        container["kind"] == "ordered"
            && graph["kind"] == "timeline"
            && graph["rollback"]["kind"] == "end"
            && members.len() >= 2
            && members[..2].iter().all(|m| m["kind"] == "feature"),
        "rolled back or unordered timeline"
    );
    Ok((
        members[0]["value"].as_str().context("no first operation")?,
        members[1]["value"]
            .as_str()
            .context("no second operation")?,
    ))
}

fn stock_profile(
    ir: &CadIr,
    d: &Value,
    sketch: &str,
    profile: &Value,
) -> Result<(Ring, Dimensions)> {
    let multiple = profile["picks"]["value"]
        .as_array()
        .is_some_and(|v| v.len() == 3);
    let single = if multiple {
        None
    } else {
        Some(ring::read(d, sketch, profile)?)
    };
    let ns = ir
        .native
        .namespace("f3d")
        .context("missing native Fusion records")?;
    let mut fields = serde_json::Map::new();
    for key in [
        "sketch_points",
        "sketch_curve_identities",
        "sketch_relations",
        "design_dimension_locus_groups",
        "design_parameters",
        "design_dimension_annotation_frames",
        "design_parameter_scopes",
        "design_parameter_owners",
    ] {
        fields.insert(key.into(), Value::Array(ns.arena_as::<Value>(key)?));
    }
    let native = Value::Object(fields);
    let Some(ring) = single else {
        let (ring, proof) = tab::resolve(d, &native, sketch, profile)?;
        return Ok((ring, Dimensions::Tab(Box::new(proof))));
    };
    let edges = ring.edge_ids.as_slice();
    if edges.len() == 4 {
        let sharp = constraints::sharp(d, &native, sketch, edges.try_into()?, ring.corners)?;
        Ok((ring, Dimensions::Sharp(Box::new(sharp))))
    } else {
        let rounded = constraints::constraints(
            d,
            &native,
            sketch,
            edges.try_into()?,
            ring.corners,
            ring.radii_mm,
        )?;
        Ok((ring, Dimensions::Rounded(Box::new(rounded))))
    }
}

fn stock_depth(
    d: &Value,
    h: &History,
    links: &BTreeMap<String, String>,
    feature: &Value,
) -> Result<lift::Sweep> {
    let id = feature["id"].as_str().context("missing feature ID")?;
    let sweep = lift::normal_sweep(feature, &h.parameters, links)?;
    let solid = &feature["definition"]["operation"]["value"];
    ensure!(
        sweep.source_intent == Intent::NewBody
            && !sweep.reversed
            && sweep.depth_mm > 1e-6
            && solid["span"]["end"]["value"]["kind"] == "parameter"
            && sweep.key == sweep.driver,
        "requires a positive stock extrusion"
    );
    let p = &h.parameters[&sweep.key];
    let relation = &row(d, "parameters", &p.id)?["definition"];
    ensure!(
        p.role.as_deref() == Some("AlongDistance")
            && relation["kind"] == "expression"
            && relation["value"]["kind"] == "neutral"
            && ["refs", "measures"]
                .iter()
                .all(|k| relation["value"]["value"][k]
                    .as_array()
                    .is_some_and(Vec::is_empty))
            && h.parameters
                .iter()
                .filter(|(_, q)| q.owner_id.as_deref() == Some(id))
                .all(|(name, q)| name == &sweep.key
                    || (q.role.as_deref() == Some("TaperAngle")
                        && q.unit.as_deref() == Some("rad")
                        && q.value == Some(0.)
                        && q.expression
                            .as_deref()
                            .and_then(|x| x.strip_suffix("[deg]"))
                            .and_then(|v| v.parse::<f64>().ok())
                            == Some(0.))),
        "unresolved stock depth or additional parameters"
    );
    Ok(sweep)
}

pub(super) fn capture(
    ir: &CadIr,
    d: &Value,
    h: &History,
    links: &BTreeMap<String, String>,
) -> Result<RoundedProof> {
    let (owner, id) = roots(d)?;
    let sketch_op = row(d, "features", owner)?;
    let feature = row(d, "features", id)?;
    let sketch = sketch_op["definition"]["operation"]["value"]
        .as_str()
        .context("first operation is not a sketch")?;
    let s = row(d, "sketches", sketch)?;
    ensure!(
        s["owner"] == owner
            && feature["definition"]["operation"]["kind"] == "extrude"
            && feature["component"] == sketch_op["component"],
        "expected a sketch and its extrusion"
    );
    let sweep = stock_depth(d, h, links, feature)?;
    let solid = &feature["definition"]["operation"]["value"];
    let frame = lift::frame(s)?;
    let basis = geometry::Basis::new([frame.x_axis, frame.y_axis, frame.normal])?;
    let p = &h.parameters[&sweep.key];
    let (ring, dimensions) = stock_profile(ir, d, sketch, &solid["profile"])?;
    let [x, y, z] = basis.local(frame.origin_mm);
    let [sw, _, ne, _] = ring.corners;
    let bounds = [
        [x + sw[0], y + sw[1], z],
        [x + ne[0], y + ne[1], z + sweep.depth_mm],
    ];
    let native = if matches!(dimensions, Dimensions::Tab(_)) {
        native::validate_cap(ir, id, bounds, ring.radii_mm[1], basis)?
    } else {
        native::validate(ir, id, bounds, ring.radii_mm, basis)?
    };
    let stop_reason = match h.features.get(2) {
        Some(next) => format!(
            "Stopped before {}. Its dependencies are outside the verified stock operation.",
            next.name.as_deref().unwrap_or(&next.operation)
        ),
        None => "End of the verified stock operation.".into(),
    };
    let proof = RoundedProof {
        source_sha256: h.source_sha256.clone(),
        sketch_feature_id: owner.into(),
        sketch_id: sketch.into(),
        feature_id: id.into(),
        feature: feature["name"].as_str().unwrap_or(id).into(),
        sketch_origin_mm: frame.origin_mm,
        basis,
        ring,
        dimensions,
        depth_key: sweep.key,
        depth_parameter_id: p.id.clone(),
        nominal_depth_mm: sweep.depth_mm,
        native,
        stop_reason,
    };
    let nominal = project(h, &proof, &BTreeMap::new())?;
    let agrees = |a: f64, b: f64| (a - b).abs() <= EPS.max(1e-10 * a.abs());
    ensure!(
        agrees(nominal.volume_mm3, proof.native.volume_mm3)
            && agrees(nominal.area_mm2, proof.native.area_mm2)
            && nominal
                .bounds_mm
                .iter()
                .flatten()
                .zip(proof.native.bounds_mm.iter().flatten())
                .all(|(&a, &b)| close(a, b)),
        "nominal rounded solid differs from historical evaluation"
    );
    Ok(proof)
}

fn source(h: &History, key: &str, id: &str, owner: &str, mm: f64) -> Result<()> {
    let p = h.parameters.get(key).context("missing source driver")?;
    ensure!(
        safe_key(key)
            && p.id == id
            && p.owner_id.as_deref() == Some(owner)
            && p.unit.as_deref() == Some("mm")
            && p.value.is_some_and(|v| close(v, mm)),
        "driver lost source identity or value"
    );
    Ok(())
}

fn project(h: &History, p: &RoundedProof, edits: &BTreeMap<String, f64>) -> Result<Rounded> {
    let [timeline] = h.timelines.as_slice() else {
        bail!("ambiguous timeline")
    };
    ensure!(
        p.source_sha256 == h.source_sha256
            && timeline.first() == Some(&p.sketch_feature_id)
            && timeline.get(1) == Some(&p.feature_id)
            && [&p.sketch_feature_id, &p.feature_id]
                .into_iter()
                .zip(["sketch", "extrude"])
                .all(|(id, kind)| h
                    .features
                    .iter()
                    .any(|f| &f.id == id && f.operation == kind && f.suppressed == Some(false))),
        "stock evidence no longer matches source"
    );
    source(
        h,
        &p.depth_key,
        &p.depth_parameter_id,
        &p.feature_id,
        p.nominal_depth_mm,
    )?;
    let mut inputs = BTreeMap::from([(p.depth_key.clone(), p.nominal_depth_mm)]);
    let mut datum = None;
    let tab = matches!(p.dimensions, Dimensions::Tab(_));
    let (anchor_corner, spans, radii): (_, _, &[constraints::Driver]) = match &p.dimensions {
        Dimensions::Rounded(d) => (
            d.anchor.as_ref().map(|v| v.corner),
            [&d.width_witness, &d.height_witness],
            &d.radii,
        ),
        Dimensions::Sharp(d) => {
            ensure!(
                d.pinned_corner.is_some() == d.constraint_id.is_some()
                    && (d.pinned_corner.is_some() ^ d.datum.is_some()),
                "ambiguous datum"
            );
            datum = d.datum.as_ref();
            (d.pinned_corner, [&d.width_witness, &d.height_witness], &[])
        }
        Dimensions::Tab(t) => {
            let d = &t.dimensions;
            ensure!(
                d.main.pinned_corner.is_none()
                    && d.main.constraint_id.is_none()
                    && d.main
                        .datum
                        .as_ref()
                        .is_some_and(|x| matches!(x.corner, 0 | 3)),
                "missing free tab datum"
            );
            datum = d.main.datum.as_ref();
            let radius = d.diameter.nominal_mm * 0.5;
            ensure!(
                close(d.main.height_witness.nominal_mm, 2. * radius)
                    && d.offsets.iter().all(|v| close(v.nominal_mm, radius))
                    && p.ring.radii_mm == [0., radius, radius, 0.],
                "tab carrier changed"
            );
            for driver in d.offsets.iter().chain([&d.diameter]) {
                source(
                    h,
                    &driver.driver,
                    &driver.parameter_id,
                    &p.sketch_feature_id,
                    driver.nominal_mm,
                )?;
            }
            (None, [&d.main.width_witness, &d.main.height_witness], &[])
        }
    };
    ensure!(
        p.ring.edge_ids.len() == 4 + radii.len(),
        "inconsistent stock profile"
    );
    let fixed = anchor_corner
        .or_else(|| datum.map(|v| v.corner))
        .unwrap_or(0);
    let anchor = p
        .ring
        .corners
        .get(fixed)
        .context("invalid corner identity")?;
    let original = [
        p.ring.corners[2][0] - p.ring.corners[0][0],
        p.ring.corners[2][1] - p.ring.corners[0][1],
    ];
    for (i, v) in radii.iter().chain(spans).enumerate() {
        source(
            h,
            &v.driver,
            &v.parameter_id,
            &p.sketch_feature_id,
            v.nominal_mm,
        )?;
        let actual = if i < radii.len() {
            p.ring.radii_mm[i]
        } else {
            original[i - radii.len()]
        };
        ensure!(close(actual, v.nominal_mm), "sketch witness mismatch");
        if i < radii.len()
            || anchor_corner.is_some()
            || (datum.is_some() && (!tab || i == radii.len()))
        {
            ensure!(
                inputs.insert(v.driver.clone(), v.nominal_mm).is_none(),
                "duplicate source length"
            );
        }
    }
    for (key, &value) in edits {
        ensure!(value > 1e-6 && value <= 1e7, "invalid rounded stock input");
        *inputs
            .get_mut(key)
            .context("unknown or frozen rounded stock input")? = value;
    }
    let direct = |key: &str| Dim {
        value: inputs[key],
        binding: Some(key.into()),
    };
    let [width, height] = spans.map(|v| {
        if inputs.contains_key(&v.driver) {
            direct(&v.driver)
        } else {
            Dim {
                value: v.nominal_mm,
                binding: None,
            }
        }
    });
    let depth = direct(&p.depth_key);
    let corner_drivers = radii.iter().map(|v| v.driver.clone()).collect::<Vec<_>>();
    let radii = std::array::from_fn(|i| match corner_drivers.get(i) {
        Some(key) => direct(key),
        None => Dim {
            value: p.ring.radii_mm[i],
            binding: None,
        },
    });
    let radii_mm = std::array::from_fn(|i| radii[i].value);
    let [w, h, t] = [width.value, height.value, depth.value];
    if let Dimensions::Sharp(d) = &p.dimensions {
        for (max, span) in [(d.max_width_mm, w), (d.max_height_mm, h)] {
            ensure!(
                max.is_none_or(|limit| span + EPS < limit),
                "edited rectangle reaches its surrounding profile"
            );
        }
    }
    let [u, v, z] = p.basis.local(p.sketch_origin_mm);
    let point = if anchor_corner.is_some() {
        ensure!(
            close(anchor[0], 0.) && close(anchor[1], 0.),
            "invalid pinned origin"
        );
        [u, v, z]
    } else if let Some(d) = datum {
        ensure!(
            !d.entity_id.is_empty()
                && close(anchor[0], d.position_mm[0])
                && close(anchor[1], d.position_mm[1]),
            "detached shared endpoint"
        );
        [u + d.position_mm[0], v + d.position_mm[1], z]
    } else {
        [u + anchor[0], v + anchor[1], z]
    };
    let x = point[0] - if matches!(fixed, 1 | 2) { w } else { 0. };
    let y = point[1] - if fixed >= 2 { h } else { 0. };
    let model = p.basis.place(if tab {
        tab::model(&p.source_sha256, [x, y, z], width, h, depth, None)?
    } else {
        geometry::project(&p.source_sha256, fixed, point, width, height, depth, radii)?
    });
    ensure!(model.inputs == inputs, "incomplete binding");
    let section = w * h - (1. - PI / 4.) * radii_mm.iter().map(|r| r * r).sum::<f64>();
    let perimeter = 2. * (w + h) - (2. - PI / 2.) * radii_mm.iter().sum::<f64>();
    let anchor_note = if anchor_corner.is_some() {
        "The two spans preserve their pinned corner."
    } else if datum.is_some() {
        "The source sketch can translate freely. This projection holds the shared dimension endpoint at its source position."
    } else {
        "Width and height stay fixed because the span anchor could not be attached."
    };
    let plane = if p.basis.is_identity() {
        "XY"
    } else {
        "axis-aligned sketch"
    };
    let mut limits = match &p.dimensions {
        Dimensions::Rounded(_) => format!(
            "The initial rounded stock uses a fixed {plane} frame. {anchor_note} Each radius and its clearance to either half-span must exceed 0.000001 mm. Later features are omitted. The F3D stays unchanged."
        ),
        Dimensions::Tab(_) => format!(
            "The initial tab uses a fixed {plane} frame. {anchor_note} Its two center offsets, height and diameter remain separate fixed dimensions to preserve the three selected regions. Width must exceed the diameter by more than 0.000001 mm. Later features are omitted. The F3D stays unchanged."
        ),
        Dimensions::Sharp(d) => {
            let extra = match (d.max_width_mm, d.max_height_mm) {
                (Some(x), Some(y)) => format!(
                    " The surrounding profile requires width below {x} mm and height below {y} mm."
                ),
                _ => String::new(),
            };
            format!(
                "The initial rectangular stock uses a fixed {plane} frame. {anchor_note}{extra} Later features are omitted. The F3D stays unchanged."
            )
        }
    };
    if !p.native.omitted_occurrences.is_empty() {
        limits.push_str(&format!(
            " Component-local body only. {} child occurrences are omitted.",
            p.native.omitted_occurrences.len()
        ));
    }
    Ok(Rounded {
        model,
        drivers: inputs,
        feature: p.feature.clone(),
        width_mm: w,
        height_mm: h,
        depth_mm: t,
        radii_mm,
        corner_drivers,
        anchor_corner,
        held_endpoint_mm: datum.map(|v| v.position_mm),
        bounds_mm: p.basis.bounds([[x, y, z], [x + w, y + h, z + t]]),
        volume_mm3: section * t,
        area_mm2: 2. * section + perimeter * t,
        tolerance_mm: EPS,
        nominal: p.clone(),
        stop_reason: p.stop_reason.clone(),
        limitations: limits,
    })
}

pub fn rounded(h: &History, edits: &BTreeMap<String, f64>) -> Result<Rounded> {
    project(
        h,
        h.rounded_evidence
            .as_ref()
            .context("no verified rounded stock")?,
        edits,
    )
}

#[cfg(test)]
mod tests;
