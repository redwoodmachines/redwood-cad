//! Stock consisting of a planar constant-thickness bend with two trimmed
//! legs. Each edit moves one trim along its solved rails. The chosen datum is
//! a recipient decision and never represented as a fixed Fusion constraint.
use super::{EPS, History, close, geometry, lift, native, roots, row, source, stock_depth};
use crate::scad_source::{BoundCsg, Dim};
use anyhow::{Context, Result, ensure};
use cadmpeg_ir::CadIr;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{collections::BTreeMap, f64::consts::FRAC_PI_2};

mod sketch;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AngleProof {
    source_sha256: String,
    sketch_feature_id: String,
    sketch_id: String,
    feature_id: String,
    feature: String,
    sketch_component: String,
    body_component: String,
    frame_origin_mm: [f64; 3],
    basis: geometry::Basis,
    dimensions: sketch::Proof,
    depth_key: String,
    depth_parameter_id: String,
    depth_owner_record: i64,
    nominal_depth_mm: f64,
    native: native::Proof,
    stop_reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Angle {
    pub feature: String,
    pub model: BoundCsg,
    pub drivers: BTreeMap<String, f64>,
    pub held_datum_mm: [f64; 2],
    pub leg_spans_mm: [f64; 2],
    pub depth_mm: f64,
    pub bounds_mm: [[f64; 3]; 2],
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub tolerance_mm: f64,
    pub nominal: AngleProof,
    pub stop_reason: String,
    pub limitations: String,
}

fn bounds(center: [f64; 3], legs: [f64; 2], radii: [f64; 2], depth: f64) -> [[f64; 3]; 2] {
    let [x, y, z] = center;
    let [inner, outer] = radii;
    [
        [x - outer, y + inner - legs[1], z],
        [x - inner + legs[0], y + outer, z + depth],
    ]
}

pub(in crate::fusion) fn capture(
    ir: &CadIr,
    d: &Value,
    h: &History,
    links: &BTreeMap<String, String>,
) -> Result<AngleProof> {
    let (owner, id) = roots(d)?;
    let first = row(d, "features", owner)?;
    let feature = row(d, "features", id)?;
    let op = &feature["definition"]["operation"];
    let picks = &op["value"]["profile"]["picks"]["value"];
    ensure!(
        first["definition"]["operation"]["kind"] == "sketch"
            && first["suppressed"]["value"] == false
            && first["placement"].is_null()
            && first["unstated"].is_null()
            && op["kind"] == "extrude"
            && picks.as_array().is_some_and(|v| v.len() == 1)
            && picks[0]["target"]["value"]["region"]["outer"]
                .as_array()
                .is_some_and(|v| v.len() == 8),
        "expected an initial bent profile"
    );
    let sketch = first["definition"]["operation"]["value"]
        .as_str()
        .context("missing sketch")?;
    let s = row(d, "sketches", sketch)?;
    let origin = first["component"]
        .as_str()
        .context("missing sketch owner")?;
    let component = feature["component"]
        .as_str()
        .context("missing feature owner")?;
    ensure!(
        s["owner"] == owner && d["scopes"][0]["definition"] == origin,
        "ambiguous sketch ownership"
    );
    let sweep = stock_depth(d, h, links, feature)?;
    let frame = lift::frame(s)?;
    let basis = geometry::Basis::new([frame.x_axis, frame.y_axis, frame.normal])?;
    let (dim, depth_owner_record) = sketch::recover(ir, d, sketch, feature)?;
    let [x, y, z] = basis.local(frame.origin_mm);
    let center = [x + dim.center_mm[0], y + dim.center_mm[1], z];
    let extent = bounds(
        center,
        [dim.leg_x_mm, dim.leg_y_mm],
        [dim.inner_mm, dim.outer_mm],
        sweep.depth_mm,
    );
    let native = native::validate_angle(ir, id, extent, dim.inner_mm, dim.outer_mm, basis)?;
    let proof = AngleProof {
        source_sha256: h.source_sha256.clone(),
        sketch_feature_id: owner.into(),
        sketch_id: sketch.into(),
        feature_id: id.into(),
        feature: feature["name"].as_str().unwrap_or(id).into(),
        sketch_component: origin.into(),
        body_component: component.into(),
        frame_origin_mm: frame.origin_mm,
        basis,
        dimensions: dim,
        depth_parameter_id: h.parameters[&sweep.key].id.clone(),
        depth_key: sweep.key,
        depth_owner_record,
        nominal_depth_mm: sweep.depth_mm,
        native,
        stop_reason: match h.features.get(2) {
            Some(f) => format!(
                "Stopped before {} and excluded all later operations.",
                f.name.as_deref().unwrap_or(&f.operation)
            ),
            None => "End of the verified stock operation.".into(),
        },
    };
    let initial = project(h, &proof, &BTreeMap::new())?;
    ensure!(
        close(initial.volume_mm3, proof.native.volume_mm3)
            && close(initial.area_mm2, proof.native.area_mm2),
        "sketch and historical stock measures disagree"
    );
    Ok(proof)
}

fn project(h: &History, p: &AngleProof, edits: &BTreeMap<String, f64>) -> Result<Angle> {
    let [timeline] = h.timelines.as_slice() else {
        anyhow::bail!("ambiguous timeline")
    };
    ensure!(
        p.source_sha256 == h.source_sha256
            && p.depth_owner_record > 0
            && p.native.owner_occurrence.is_some() == (p.sketch_component != p.body_component)
            && [&p.sketch_feature_id, &p.feature_id]
                .into_iter()
                .zip(["sketch", "extrude"])
                .enumerate()
                .all(|(i, (key, kind))| timeline.get(i) == Some(key)
                    && h.features.get(i).is_some_and(|f| &f.id == key
                        && f.operation == kind
                        && f.suppressed == Some(false))),
        "stock ownership or timeline changed"
    );
    let d = &p.dimensions;
    let mut drivers = BTreeMap::new();
    let mut length = |key: &str, id: &str, owner: &str, nominal: f64| -> Result<Dim> {
        source(h, key, id, owner, nominal)?;
        let value = edits.get(key).copied().unwrap_or(nominal);
        ensure!(
            value.is_finite() && drivers.insert(key.to_owned(), value).is_none(),
            "invalid or duplicate length"
        );
        Ok(Dim {
            value,
            binding: Some(key.to_owned()),
        })
    };
    let x = length(&d.leg_x_key, &d.leg_x_id, &p.sketch_feature_id, d.leg_x_mm)?;
    let y = length(&d.leg_y_key, &d.leg_y_id, &p.sketch_feature_id, d.leg_y_mm)?;
    let depth = length(
        &p.depth_key,
        &p.depth_parameter_id,
        &p.feature_id,
        p.nominal_depth_mm,
    )?;
    ensure!(
        edits.keys().all(|k| drivers.contains_key(k)),
        "expected supported stock lengths only"
    );
    let legs = [x.value, y.value];
    let [ri, ro] = [d.inner_mm, d.outer_mm];
    ensure!(
        x.value < d.max_x_mm - EPS
            && y.value < d.max_y_mm - EPS
            && legs.iter().all(|v| *v > ri + EPS),
        "each cap must remain strictly between the bend tangency and both original rail ends"
    );
    let [u, v, z] = p.basis.local(p.frame_origin_mm);
    let center = [u + d.center_mm[0], v + d.center_mm[1], z];
    let height = depth.value;
    let model = p.basis.place(geometry::angle(
        &p.source_sha256,
        center,
        [x, y],
        [ri, ro],
        depth,
    )?);
    let straight = legs[0] + legs[1] - 2. * ri;
    let section = (ro - ri) * straight + 0.5 * FRAC_PI_2 * (ro * ro - ri * ri);
    let perimeter = 2. * (straight + ro - ri) + FRAC_PI_2 * (ro + ri);
    Ok(Angle {
        feature: p.feature.clone(),
        model,
        drivers,
        held_datum_mm: [d.center_mm[0] - ri, d.center_mm[1] + ri],
        leg_spans_mm: legs,
        depth_mm: height,
        bounds_mm: p.basis.bounds(bounds(center, legs, [ri, ro], height)),
        volume_mm3: section * height,
        area_mm2: 2. * section + perimeter * height,
        tolerance_mm: EPS,
        nominal: p.clone(),
        stop_reason: p.stop_reason.clone(),
        limitations: format!(
            "Initial stock in sketch coordinates. The recipient holds the free span datum, bend radii and rails at their solved values. The two spans move the end caps within their original rails. {} other occurrence(s) excluded. The original Fusion file stays unchanged.",
            p.native.omitted_occurrences.len()
        ),
    })
}

/// Replay supported span and depth edits against the measured first body.
pub fn angle(history: &History, edits: &BTreeMap<String, f64>) -> Result<Angle> {
    let proof = history
        .angle_evidence
        .as_ref()
        .context("no verified bent stock")?;
    project(history, proof, edits)
}

#[cfg(test)]
#[test]
#[ignore = "MCAD_ANGLE_F3D names a public file starting with a bent stock extrusion"]
fn independently_trimmed_stock() -> Result<()> {
    use crate::{construction, freecad_target, fusion, load};
    let path = std::env::var_os("MCAD_ANGLE_F3D").context("missing MCAD_ANGLE_F3D")?;
    let bytes = load(std::path::Path::new(&path))?;
    let h = fusion::lift(&bytes)?;
    let restored: History = serde_json::from_slice(&crate::json(&h)?)?;
    let base = angle(&restored, &BTreeMap::new())?;
    let p = &base.nominal;
    let d = &p.dimensions;
    ensure!(
        base.drivers.len() == 3 && base.model.inputs == base.drivers,
        "expected three independent bindings"
    );
    ensure!(
        close(p.native.area_mm2, base.area_mm2) && close(p.native.volume_mm3, base.volume_mm3),
        "native angle measures differ"
    );
    let mut edits = BTreeMap::new();
    let mut before = base.clone();
    for (i, (name, value)) in [
        (&d.leg_x_key, 0.5 * (d.leg_x_mm + d.inner_mm)),
        (&d.leg_y_key, 0.5 * (d.leg_y_mm + d.max_y_mm)),
        (&p.depth_key, p.nominal_depth_mm * 0.9),
    ]
    .into_iter()
    .enumerate()
    {
        edits.insert(name.clone(), value);
        let view = angle(&restored, &edits)?;
        let old = before.drivers[name];
        let expected = if i == 2 {
            before.volume_mm3 * value / old
        } else {
            before.volume_mm3 + (value - old) * (d.outer_mm - d.inner_mm) * before.depth_mm
        };
        ensure!(
            close(view.volume_mm3, expected) && before.held_datum_mm == view.held_datum_mm,
            "dependent dimensions changed"
        );
        let text = construction::openscad_bound(&view.model)?;
        ensure!(
            construction::edits_bound(&view.model, &text)?.is_empty(),
            "spurious SCAD edit"
        );
        let (fc, _) = freecad_target::emit_bound(&view.model)?;
        ensure!(
            freecad_target::edits_bound(&view.model, &fc)?.is_empty(),
            "spurious FreeCAD edit"
        );
        before = view;
    }
    for (key, v) in [
        (&d.leg_x_key, d.inner_mm),
        (&d.leg_x_key, d.max_x_mm),
        (&d.leg_y_key, d.max_y_mm),
        (&p.depth_key, 0.),
        (&p.depth_key, f64::NAN),
    ] {
        ensure!(
            angle(&h, &BTreeMap::from([(key.clone(), v)])).is_err(),
            "accepted invalid stock extent"
        );
    }
    let mut stale = h;
    stale.features[1].suppressed = Some(true);
    ensure!(angle(&stale, &edits).is_err(), "stale stock accepted");
    Ok(())
}
