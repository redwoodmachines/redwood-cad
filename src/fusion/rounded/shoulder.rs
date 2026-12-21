//! A concentric shoulder on a verified tab. The stock's forward cap is a
//! derived reference. Never search a later BRep for an old face number.
use super::{
    Dimensions, EPS, History, Intent, RoundedProof, close, lift, native, project, projection, row,
    source, tab,
};
use crate::scad_source::{BoundCsg, Dim};
use anyhow::{Context, Result, ensure};
use cadmpeg_ir::CadIr;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{collections::BTreeMap, f64::consts::PI};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShoulderProof {
    source_sha256: String,
    stock_feature_id: String,
    /// An intermediate tab whose shape was recovered from a scoped solid.
    /// Its through-cut profile is opaque, so no edit may cross this point.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fixed_support: Option<FixedSupport>,
    support: projection::Proof,
    cut_driver: String,
    native: native::Proof,
    stop_reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct FixedSupport {
    sketch_feature_id: String,
    feature_id: String,
    feature: String,
    cut_parameter_id: String,
    cut_key: String,
    cut_mm: f64,
    native: native::Proof,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Shoulder {
    pub model: BoundCsg,
    pub drivers: BTreeMap<String, f64>,
    pub feature: String,
    pub width_mm: f64,
    pub height_mm: f64,
    pub depth_mm: f64,
    pub diameter_mm: f64,
    pub cut_mm: f64,
    pub residual_mm: f64,
    pub bounds_mm: [[f64; 3]; 2],
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub tolerance_mm: f64,
    pub stock: RoundedProof,
    pub nominal: ShoulderProof,
    pub limitations: String,
    pub stop_reason: String,
}

pub(in crate::fusion) fn capture(
    ir: &CadIr,
    d: &Value,
    h: &History,
    links: &BTreeMap<String, String>,
) -> Result<ShoulderProof> {
    let s = h.rounded_evidence.as_ref().context("no certified stock")?;
    let [x, y, z] = s.basis.local(s.sketch_origin_mm);
    let [a, _, b, _] = s.ring.corners;
    let bounds = [
        [x + a[0], y + a[1], z],
        [x + b[0], y + b[1], z + s.nominal_depth_mm],
    ];
    let fixed_support = match &s.dimensions {
        Dimensions::Tab(_) => None,
        Dimensions::Sharp(_) => {
            let timeline = h.timelines.first().context("no active timeline")?;
            let sketch_feature_id = timeline.get(2).context("missing support sketch")?;
            let id = timeline.get(3).context("missing support cut")?;
            let op = row(d, "features", id)?;
            let sweep = lift::normal_sweep(op, &h.parameters, links)?;
            ensure!(
                sweep.source_intent == Intent::CutTool
                    && sweep.reversed
                    && sweep.depth_mm > s.nominal_depth_mm + 1e-6,
                "no complete through cut"
            );
            let native = native::boss::checkpoint(ir, id, bounds, s.basis)?;
            let parameter = &h.parameters[&sweep.key];
            Some(FixedSupport {
                sketch_feature_id: sketch_feature_id.clone(),
                feature_id: id.clone(),
                feature: op["name"].as_str().unwrap_or(id).into(),
                cut_parameter_id: parameter.id.clone(),
                cut_key: sweep.key,
                cut_mm: sweep.depth_mm,
                native,
            })
        }
        _ => anyhow::bail!("requires tab stock"),
    };
    let checkpoint = fixed_support.as_ref().map(|p| &p.native);
    let support = projection::capture(ir, d, s, checkpoint)?;
    let sweep = lift::normal_sweep(
        row(d, "features", &support.feature_id)?,
        &h.parameters,
        links,
    )?;
    ensure!(
        sweep.source_intent == Intent::CutTool
            && sweep.reversed
            && sweep.key == support.cut_key
            && close(sweep.depth_mm, support.cut_mm),
        "the shoulder must cut back from the projected cap"
    );
    let native = native::boss::validate(
        ir,
        &support.feature_id,
        bounds,
        checkpoint.unwrap_or(&s.native).radii_mm[1],
        s.basis,
        support.diameter_mm * 0.5,
        support.cut_mm,
    )?;
    let stop_reason = match h.features.get(if checkpoint.is_some() { 6 } else { 4 }) {
        Some(next) => format!(
            "Stopped before {}. Later support relationships are outside the verified shoulder.",
            next.name.as_deref().unwrap_or(&next.operation)
        ),
        None => "End of the verified shoulder.".into(),
    };
    let p = ShoulderProof {
        source_sha256: h.source_sha256.clone(),
        stock_feature_id: s.feature_id.clone(),
        fixed_support,
        support,
        cut_driver: sweep.driver,
        native,
        stop_reason,
    };
    let solved = solve(h, &p, &BTreeMap::new())?;
    let same = |a: f64, b: f64| (a - b).abs() <= EPS.max(a.abs() * 1e-10);
    ensure!(
        same(solved.volume_mm3, p.native.volume_mm3)
            && same(solved.area_mm2, p.native.area_mm2)
            && solved
                .bounds_mm
                .into_iter()
                .flatten()
                .zip(p.native.bounds_mm.into_iter().flatten())
                .all(|(a, b)| close(a, b)),
        "sweep disagrees with evaluated boss"
    );
    Ok(p)
}

fn solve(h: &History, p: &ShoulderProof, edits: &BTreeMap<String, f64>) -> Result<Shoulder> {
    let s = h
        .rounded_evidence
        .as_ref()
        .context("missing shoulder support")?;
    let r = &p.support;
    let timeline = h.timelines.first().context("no timeline")?;
    let (base, i) = match (&s.dimensions, &p.fixed_support) {
        (Dimensions::Tab(_), None) => (&s.native, 2),
        (Dimensions::Sharp(_), Some(c)) => {
            ensure!(
                timeline.get(2) == Some(&c.sketch_feature_id)
                    && timeline.get(3) == Some(&c.feature_id)
                    && [&c.sketch_feature_id, &c.feature_id]
                        .into_iter()
                        .zip(["sketch", "extrude"])
                        .all(|(id, op)| h.features.iter().any(|f| &f.id == id
                            && f.operation == op
                            && f.suppressed == Some(false)))
                    && c.cut_mm > s.nominal_depth_mm + 1e-6
                    && c.native.body_id == s.native.body_id
                    && c.native.evaluation_id != s.native.evaluation_id
                    && s.native
                        .bounds_mm
                        .iter()
                        .flatten()
                        .zip(c.native.bounds_mm.iter().flatten())
                        .all(|(a, b)| close(*a, *b)),
                "through cut detached from original stock"
            );
            source(h, &c.cut_key, &c.cut_parameter_id, &c.feature_id, -c.cut_mm)?;
            (&c.native, 4)
        }
        _ => anyhow::bail!("missing support for shoulder"),
    };
    ensure!(
        h.source_sha256 == p.source_sha256
            && p.stock_feature_id == s.feature_id
            && base.evaluation_id == r.input_evaluation_id
            && base.body_id == r.body_id
            && base.end_face_ids[1] == r.support_face_id
            && p.native.body_id == r.body_id
            && p.native.evaluation_id == r.output_evaluation_id
            && timeline.get(i) == Some(&r.sketch_feature_id)
            && timeline.get(i + 1) == Some(&r.feature_id)
            && [&r.sketch_feature_id, &r.feature_id]
                .into_iter()
                .zip(["sketch", "extrude"])
                .all(|(id, kind)| h
                    .features
                    .iter()
                    .any(|f| &f.id == id && f.operation == kind && f.suppressed == Some(false))),
        "shoulder lost its feature, input body or evaluation"
    );
    source(
        h,
        &r.diameter_key,
        &r.diameter_parameter_id,
        &r.sketch_feature_id,
        r.diameter_mm,
    )?;
    source(h, &r.cut_key, &r.cut_parameter_id, &r.feature_id, -r.cut_mm)?;
    ensure!(
        p.cut_driver == super::super::depth_key(&r.cut_key, -r.cut_mm)
            && !h.parameters.contains_key(&p.cut_driver),
        "ambiguous signed depth"
    );
    let mut stock_edits = edits.clone();
    let diameter = stock_edits.remove(&r.diameter_key).unwrap_or(r.diameter_mm);
    let cut = stock_edits.remove(&p.cut_driver).unwrap_or(r.cut_mm);
    let checkpoint = p.fixed_support.is_some();
    ensure!(
        !checkpoint || stock_edits.is_empty(),
        "earlier geometry is fixed at its evaluated support"
    );
    let stock = project(h, s, &stock_edits)?;
    let mut drivers = if checkpoint {
        BTreeMap::new()
    } else {
        stock.drivers
    };
    ensure!(
        drivers.insert(r.diameter_key.clone(), diameter).is_none()
            && drivers.insert(p.cut_driver.clone(), cut).is_none(),
        "duplicate shoulder control"
    );
    let direct = |k: &str| Dim {
        value: drivers[k],
        binding: Some(k.into()),
    };
    let [u, v, z] = s.basis.local(s.sketch_origin_mm);
    let (origin, width, depth, section, perimeter) = if let Dimensions::Tab(tab) = &s.dimensions {
        let d = tab
            .dimensions
            .main
            .datum
            .as_ref()
            .context("missing tab datum")?;
        let [x, y] = d.position_mm;
        let origin = [
            u + x,
            v + y - if d.corner == 3 { stock.height_mm } else { 0. },
            z,
        ];
        let section = stock.volume_mm3 / stock.depth_mm;
        (
            origin,
            direct(&tab.dimensions.main.width_witness.driver),
            direct(&s.depth_key),
            section,
            (stock.area_mm2 - 2. * section) / stock.depth_mm,
        )
    } else {
        let [x, y] = s.ring.corners[0];
        let r = stock.height_mm * 0.5;
        ensure!(
            base.radii_mm
                .into_iter()
                .zip([0., r, r, 0.])
                .all(|(a, b)| close(a, b)),
            "checkpoint has lost its semicircular end"
        );
        let fixed = |value| Dim {
            value,
            binding: None,
        };
        let length = stock.width_mm - r;
        (
            [u + x, v + y, z],
            fixed(stock.width_mm),
            fixed(stock.depth_mm),
            length * stock.height_mm + 0.5 * PI * r * r,
            2. * length + stock.height_mm + PI * r,
        )
    };
    let model = s.basis.place(tab::model(
        &h.source_sha256,
        origin,
        width,
        stock.height_mm,
        depth,
        Some((direct(&r.diameter_key), direct(&p.cut_driver))),
    )?);
    ensure!(
        model.inputs == drivers,
        "shoulder projection lost a driving parameter"
    );
    let radius = diameter * 0.5;
    let residual_mm = stock.depth_mm - cut;
    let limitations = if let Some(fixed) = &p.fixed_support {
        format!(
            "{} The tab after {} is fixed at its evaluated shape. Its cut regions are unresolved. Only the subsequent concentric boss diameter and inward cut {} can change. The boss must fit inside the tab, and the cut must leave positive stock. Later operations are omitted. The F3D stays unchanged.",
            r.support_limitation, fixed.feature, p.cut_driver
        )
    } else {
        format!(
            "{} The recipient reuses the moving forward cap and concentric axis. The source sketch can translate freely, so this projection holds the shared dimension endpoint fixed. Outer height, offsets and diameter stay fixed. Width must exceed the outer diameter, boss diameter must fit inside it, and {} is a positive inward cut shorter than the stock thickness. Later operations are omitted. The F3D stays unchanged.",
            r.support_limitation, p.cut_driver
        )
    };
    Ok(Shoulder {
        model,
        drivers,
        feature: if let Some(fixed) = &p.fixed_support {
            format!("{} on fixed {} support", r.feature, fixed.feature)
        } else {
            format!("{} through {}", s.feature, r.feature)
        },
        width_mm: stock.width_mm,
        height_mm: stock.height_mm,
        depth_mm: stock.depth_mm,
        diameter_mm: diameter,
        cut_mm: cut,
        residual_mm,
        bounds_mm: stock.bounds_mm,
        volume_mm3: section * residual_mm + PI * radius * radius * cut,
        area_mm2: 2. * section + perimeter * residual_mm + 2. * PI * radius * cut,
        tolerance_mm: EPS,
        stock: s.clone(),
        nominal: p.clone(),
        limitations,
        stop_reason: p.stop_reason.clone(),
    })
}

pub fn shoulder(h: &History, edits: &BTreeMap<String, f64>) -> Result<Shoulder> {
    solve(
        h,
        h.shoulder_evidence
            .as_ref()
            .context("no verified shoulder")?,
        edits,
    )
}

#[test]
#[ignore = "MCAD_SHOULDER_F3D names a released file with a two-stage tab and concentric shoulder"]
fn native_projected_shoulder() -> Result<()> {
    use crate::{construction, freecad_target};
    use cadmpeg_core::decode::DecodePolicy;
    use cadmpeg_ir::{Codec, DecodeOptions};
    let path = std::env::var_os("MCAD_SHOULDER_F3D").context("missing MCAD_SHOULDER_F3D")?;
    let bytes = crate::load(std::path::Path::new(&path))?;
    let h = lift::lift(&bytes)?;
    let decoded = cadmpeg_codec_f3d::F3dCodec
        .decode(
            &mut std::io::Cursor::new(bytes),
            &DecodeOptions {
                policy: DecodePolicy::service(),
                ..Default::default()
            },
        )
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    let ir = decoded.ir();
    let d = serde_json::to_value(&ir.design)?;
    let links = h
        .parameters
        .iter()
        .map(|(k, v)| (v.id.clone(), k.clone()))
        .collect();
    let p = capture(ir, &d, &h, &links)?;
    let u = shoulder(&h, &BTreeMap::new())?;
    let fixed = p.fixed_support.as_ref();
    projection::reject_mutations(ir, &d, &u.stock, fixed.map(|c| &c.native))?;
    assert_eq!(u.drivers.len(), if fixed.is_some() { 2 } else { 4 });
    if let Some(c) = fixed {
        let earlier = project(&h, &u.stock, &BTreeMap::new())?;
        for (k, v) in earlier.drivers {
            assert!(shoulder(&h, &BTreeMap::from([(k, v - 0.1)])).is_err());
        }
        assert!(shoulder(&h, &BTreeMap::from([(c.cut_key.clone(), c.cut_mm)])).is_err());
        let mut corrupt = p.clone();
        let loc = corrupt.fixed_support.as_mut().unwrap();
        loc.cut_mm = u.depth_mm;
        assert!(solve(&h, &corrupt, &BTreeMap::new()).is_err());
        let mut corrupt = p.clone();
        corrupt.fixed_support.as_mut().unwrap().native.evaluation_id =
            u.stock.native.evaluation_id.clone();
        assert!(solve(&h, &corrupt, &BTreeMap::new()).is_err());
        let mut corrupt = p.clone();
        corrupt.fixed_support.as_mut().unwrap().native.bounds_mm[1][0] += 0.001;
        assert!(solve(&h, &corrupt, &BTreeMap::new()).is_err());
        let mut corrupt = p.clone();
        corrupt.fixed_support = None;
        assert!(solve(&h, &corrupt, &BTreeMap::new()).is_err());
    }
    assert_eq!(u.nominal.native, p.native);
    let text = construction::openscad_bound(&u.model)?;
    assert!(construction::edits_bound(&u.model, &text)?.is_empty());
    let (document, _) = freecad_target::emit_bound(&u.model)?;
    assert!(freecad_target::edits_bound(&u.model, &document)?.is_empty());
    let mut current = u.clone();
    let mut changes = BTreeMap::new();
    for (key, &v) in &u.drivers {
        let after = v * 0.98;
        let edited = BTreeMap::from([(key.clone(), after)]);
        let program = construction::openscad_bound(&current.model)?;
        let prefix = format!("rw_{key} = ");
        let old = program
            .lines()
            .find(|s| s.starts_with(&prefix))
            .context("missing control")?;
        let new = program.replacen(old, &format!("{prefix}{after};"), 1);
        assert_eq!(construction::edits_bound(&current.model, &new)?, edited);
        changes.extend(edited.clone());
        let next = shoulder(&h, &changes)?;
        freecad_target::check_bound_projection(&current.model, &edited, &next.model)?;
        assert!(!close(current.volume_mm3, next.volume_mm3));
        assert_eq!(next.nominal.native, u.nominal.native);
        assert_eq!(next.stock.native, u.stock.native);
        current = next;
    }
    for (driver, x) in [
        (&p.cut_driver, u.depth_mm),
        (&p.support.diameter_key, u.height_mm),
        (&p.support.cut_key, u.cut_mm),
        (&p.cut_driver, -u.cut_mm),
    ] {
        assert!(shoulder(&h, &BTreeMap::from([(driver.clone(), x)])).is_err());
    }
    let mut later = h.clone();
    later.timelines[0].swap(1, 3);
    assert!(shoulder(&later, &BTreeMap::new()).is_err());
    let mut lost = p.clone();
    lost.support.support_face_id = u.stock.native.end_face_ids[0].clone();
    assert!(solve(&h, &lost, &BTreeMap::new()).is_err());
    lost = p;
    lost.support.output_evaluation_id = lost.support.input_evaluation_id.clone();
    assert!(solve(&h, &lost, &BTreeMap::new()).is_err());
    Ok(())
}
