//! Exercise the actual extracted records, then perturb individual links.
//! A shared reference point is distinct from a source pin.
use super::*;
use crate::{construction, freecad_target, fusion, load};
use cadmpeg_core::decode::DecodePolicy;
use cadmpeg_ir::{Codec, DecodeOptions};
use std::{env, io::Cursor, path::Path};

fn edits(history: &History) -> Result<()> {
    let stock = rounded(history, &BTreeMap::new())?;
    let nominal = &stock.nominal;
    let tab = matches!(nominal.dimensions, Dimensions::Tab(_));
    if let Some(i) = stock.anchor_corner {
        assert!(nominal.ring.corners[i].iter().all(|&v| close(v, 0.)));
        assert!(stock.held_endpoint_mm.is_none());
    } else {
        let p = stock.held_endpoint_mm.context("missing free datum")?;
        assert!(
            nominal
                .ring
                .corners
                .iter()
                .any(|q| close(p[0], q[0]) && close(p[1], q[1]))
        );
    }
    assert_eq!(
        stock.drivers.len(),
        3 + stock.corner_drivers.len() - usize::from(tab)
    );
    assert!(close(stock.volume_mm3, nominal.native.volume_mm3));
    assert!(close(stock.area_mm2, nominal.native.area_mm2));
    assert_eq!(stock.model.inputs, stock.drivers);
    let text = construction::openscad_bound(&stock.model)?;
    assert!(construction::edits_bound(&stock.model, &text)?.is_empty());
    let (document, _) = freecad_target::emit_bound(&stock.model)?;
    assert!(freecad_target::edits_bound(&stock.model, &document)?.is_empty());

    for (key, &value) in &stock.drivers {
        let next = value * 0.99;
        let change = BTreeMap::from([(key.clone(), next)]);
        let updated = rounded(history, &change)?;
        assert!(!close(stock.volume_mm3, updated.volume_mm3));
        assert_eq!(
            stock.model.csg.source_sha256,
            updated.model.csg.source_sha256
        );
        assert_eq!(stock.anchor_corner, updated.anchor_corner);
        assert_eq!(stock.held_endpoint_mm, updated.held_endpoint_mm);
        assert_eq!(stock.nominal.native, updated.nominal.native);
        freecad_target::check_bound_projection(&stock.model, &change, &updated.model)?;
        for (name, d) in &updated.drivers {
            assert_eq!(
                *d,
                if name == key {
                    next
                } else {
                    stock.drivers[name]
                }
            );
        }
        if let Some(slot) = stock.corner_drivers.iter().position(|s| s == key) {
            let mut expected = stock.radii_mm;
            expected[slot] = next;
            assert_eq!(updated.radii_mm, expected);
            assert_eq!(updated.bounds_mm, stock.bounds_mm);
            let limit = stock.width_mm.min(stock.height_mm) * 0.5;
            assert!(rounded(history, &BTreeMap::from([(key.clone(), limit)])).is_err());
        }
        let prefix = format!("rw_{key} = ");
        let old = text
            .lines()
            .find(|s| s.starts_with(&prefix))
            .context("missing assignment")?;
        let modified = text.replacen(old, &format!("{prefix}{next};"), 1);
        assert_eq!(construction::edits_bound(&stock.model, &modified)?, change);
    }
    if let Dimensions::Sharp(d) = &nominal.dimensions {
        for (key, limit) in [
            (&d.width_witness.driver, d.max_width_mm),
            (&d.height_witness.driver, d.max_height_mm),
        ] {
            if let Some(boundary) = limit {
                assert!(rounded(history, &BTreeMap::from([(key.clone(), boundary)])).is_err());
            }
        }
    }
    if let Dimensions::Tab(p) = &nominal.dimensions {
        let d = &p.dimensions;
        for q in d
            .offsets
            .iter()
            .chain([&d.main.height_witness, &d.diameter])
        {
            assert!(
                rounded(
                    history,
                    &BTreeMap::from([(q.driver.clone(), q.nominal_mm - 0.1)])
                )
                .is_err()
            );
        }
        assert!(
            rounded(
                history,
                &BTreeMap::from([(d.main.width_witness.driver.clone(), d.diameter.nominal_mm)])
            )
            .is_err()
        );
    }
    let mut detached = history.clone();
    detached.timelines[0].swap(0, 1);
    assert!(rounded(&detached, &BTreeMap::new()).is_err());
    let mut detached = history.clone();
    detached
        .parameters
        .get_mut(&nominal.depth_key)
        .unwrap()
        .owner_id = None;
    assert!(rounded(&detached, &BTreeMap::new()).is_err());
    Ok(())
}

fn malformed(bytes: &[u8], history: &History) -> Result<()> {
    let result = cadmpeg_codec_f3d::F3dCodec
        .decode(
            &mut Cursor::new(bytes),
            &DecodeOptions {
                policy: DecodePolicy::service(),
                ..Default::default()
            },
        )
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    let ir = result.ir();
    let mut d = serde_json::to_value(&ir.design)?;
    let links = history
        .parameters
        .iter()
        .map(|(k, v)| (v.id.clone(), k.clone()))
        .collect();
    let verified = capture(ir, &d, history, &links)?;
    let p = history
        .rounded_evidence
        .as_ref()
        .context("missing stock proof")?;
    assert_eq!(serde_json::to_value(&verified)?, serde_json::to_value(p)?);
    let changed = |d: &Value| capture(ir, d, history, &links).is_err();
    assert!(!changed(&d));
    // Rename neither operation. This check must reject a foreign delivery even
    // in an assembly with multiple identical display names for its extrusions.
    let feature = d["features"]
        .as_array()
        .unwrap()
        .iter()
        .position(|f| f["id"] == p.feature_id)
        .unwrap();
    let path = format!(
        "/features/{feature}/definition/operation/value/profile/picks/value/0/target/value/region/outer"
    );
    let outer = d.pointer_mut(&path).unwrap().as_array_mut().unwrap();
    outer.swap(0, 1);
    assert!(changed(&d));
    d.pointer_mut(&path)
        .unwrap()
        .as_array_mut()
        .unwrap()
        .swap(0, 1);
    let rotated = d.pointer_mut(&path).unwrap().as_array_mut().unwrap();
    rotated.rotate_left(1);
    assert!(!changed(&d));
    if matches!(p.dimensions, Dimensions::Tab(_)) {
        let mut invalid = d.clone();
        let item = invalid
            .pointer_mut(&path)
            .unwrap()
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .find(|q| q["fragment"]["count"] == 3)
            .unwrap();
        item["fragment"]["index"] = serde_json::json!(2);
        assert!(changed(&invalid));
        let mut invalid = d.clone();
        let item = invalid
            .pointer_mut(&path)
            .unwrap()
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .find(|q| q["fragment"]["count"] == 2)
            .unwrap();
        item["fragment"]["ends"][0]["u"] = serde_json::json!(0.);
        assert!(changed(&invalid));
    }
    if let Dimensions::Rounded(dims) = &p.dimensions {
        let [a, b, _, _] = &dims.radii;
        // Equal measured radii do not grant permission to swap their slots.
        for constraint in d["sketch_constraints"].as_array_mut().unwrap() {
            let link = &constraint["relation"]["value"]["value"]["value"];
            let replacement = if link.as_str() == Some(a.parameter_id.as_str()) {
                &b.parameter_id
            } else if link.as_str() == Some(b.parameter_id.as_str()) {
                &a.parameter_id
            } else {
                continue;
            };
            constraint["relation"]["value"]["value"]["value"] = Value::String(replacement.clone());
        }
        assert!(changed(&d));
    }
    let [lo, hi] = p.native.bounds_mm.map(|v| p.basis.local(v));
    let mut shifted = [
        std::array::from_fn(|i| lo[i].min(hi[i])),
        std::array::from_fn(|i| lo[i].max(hi[i])),
    ];
    shifted[0][0] -= 1e-3;
    if matches!(p.dimensions, Dimensions::Tab(_)) {
        assert!(
            native::validate_cap(ir, &p.feature_id, shifted, p.ring.radii_mm[1], p.basis).is_err()
        );
    } else {
        assert!(native::validate(ir, &p.feature_id, shifted, p.native.radii_mm, p.basis).is_err());
    }
    Ok(())
}

fn check(path: &Path) -> Result<()> {
    let bytes = load(path)?;
    let history = fusion::lift(&bytes)?;
    let encoded = serde_json::to_vec(&history)?;
    let restored: History = serde_json::from_slice(&encoded)?;
    assert_eq!(encoded, serde_json::to_vec(&restored)?);
    malformed(&bytes, &restored)?;
    edits(&restored)
}

#[test]
#[ignore = "MCAD_STOCK_F3D holds one or more public rectangular Fusion source paths"]
fn native_stock_dimensions_and_references() -> Result<()> {
    let paths = env::var_os("MCAD_STOCK_F3D").context("expected MCAD_STOCK_F3D")?;
    for src in env::split_paths(&paths) {
        check(&src).with_context(|| src.display().to_string())?;
    }
    Ok(())
}
