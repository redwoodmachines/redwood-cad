//! Read the board-plane point of Fusion PCBHole version 0 records.
//! Both slots belong to the native feature and its typed placement operand.
//! This observed layout is intentionally narrow. Unrecognized records have
//! no exported position. The occurrence transform and PCB Z are separate.
use anyhow::{Result, ensure};
use cadmpeg_ir::{
    CadIr,
    design::{dimension::Dimension, feature::FeatureOperation},
};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Read},
};
use zip::ZipArchive;

const BULK: &str = "FusionAssetName[Active]/Design1/BulkStream.dat";
const HOLE: &str = "3E2187AA-75CC-4375-A509-3909CA4BFA26";
const POINT: &str = "69EE2FA7-BCC7-449E-9CA9-976CEFDFED44";

fn typed_records(types: &[Value], guid: &str, version: u64) -> BTreeSet<u64> {
    types
        .iter()
        .filter(|t| {
            t["module"] == "Fusion"
                && t["type_guid"] == guid
                && t["version"] == version
                && t["id"].as_str().is_some_and(|s| {
                    s.starts_with("f3d:FusionAssetName[Active]/Design1/MetaStream.dat:design-type#")
                })
        })
        .filter_map(|t| t["entity_ids"].as_array())
        .flatten()
        .filter_map(Value::as_u64)
        .collect()
}

fn record<'a>(bulk: &'a [u8], header: &Value, bytes: usize) -> Option<&'a [u8]> {
    let offset = usize::try_from(header["byte_offset"].as_u64()?).ok()?;
    let view = bulk.get(offset..)?.get(..bytes)?;
    let tag = header["class_tag"].as_str()?.as_bytes();
    let number = header["record_index"].as_u64()?;
    (tag.len() == 3
        && view.get(..4)? == 3_u32.to_le_bytes()
        && view.get(4..7)? == tag
        && view.get(7..15)? == number.to_le_bytes())
    .then_some(view)
}

fn xy(view: &[u8], offset: usize) -> Option<[f64; 2]> {
    let field = |i: usize| Some(f64::from_le_bytes(view.get(i..i + 8)?.try_into().ok()?) * 10.);
    let point = [field(offset)?, field(offset + 8)?];
    point
        .iter()
        .all(|n| n.is_finite() && n.abs() < 1e7)
        .then_some(point)
}

pub(super) fn centers(ir: &CadIr, archive: &[u8]) -> Result<BTreeMap<String, [f64; 2]>> {
    let mut result = BTreeMap::new();
    let mut live = BTreeMap::new();
    for feature in &ir.design.features {
        if !matches!(&feature.definition.operation,FeatureOperation::Native{kind,..} if kind.to_string()=="f3d:PCBHole")
            || !matches!(feature.suppressed, Some(Dimension::Literal(false)))
            || feature.placement.is_some()
        {
            continue;
        }
        if let (Some(id), Some(owner)) = (&feature.native_ref, &feature.component) {
            ensure!(
                live.insert(id.to_string(), owner.to_string()).is_none(),
                "duplicate PCB hole identity"
            );
        }
    }
    if live.is_empty() {
        return Ok(result);
    }
    let Some(ns) = ir.native.namespace("f3d") else {
        return Ok(result);
    };
    let types = ns.arena_as::<Value>("design_types")?;
    let hole_ids = typed_records(&types, HOLE, 0);
    let point_ids = typed_records(&types, POINT, 2);
    if hole_ids.is_empty() || point_ids.is_empty() {
        return Ok(result);
    }
    let scopes = ns.arena_as::<Value>("design_parameter_scopes")?;
    let headers = ns.arena_as::<Value>("design_record_headers")?;
    let mut zip = ZipArchive::new(Cursor::new(archive))?;
    let Ok(entry) = zip.by_name(BULK) else {
        return Ok(result);
    };
    const LIMIT: u64 = 64 << 20;
    if entry.size() > LIMIT {
        return Ok(result);
    }
    let mut bulk = vec![];
    entry.take(LIMIT + 1).read_to_end(&mut bulk)?;
    ensure!(
        bulk.len() as u64 <= LIMIT,
        "PCB design stream exceeds limit"
    );
    for scope in scopes {
        let Some(key) = scope["id"].as_str() else {
            continue;
        };
        let Some(owner) = live.get(key) else { continue };
        let point = (|| {
            let offset = scope["byte_offset"].as_u64()?;
            let index = scope["record_index"].as_u64()?;
            let flag = &scope["tail_flags"];
            let output = scope["output_bodies"].as_array()?;
            if key != format!("f3d:{BULK}:design-parameter-scope#{offset}")
                || !hole_ids.contains(&index)
                || scope["kind"] != "PCBHole"
                || scope["frame_length"] != 482
                || scope["product_owner"]["value"].as_str()? != owner
                || output.len() != 1
                || !ir
                    .geometry
                    .bodies
                    .iter()
                    .any(|b| b.id.to_string() == output[0].as_str().unwrap_or_default())
                || flag["no_result"] != false
                || flag["unevaluated"] != false
                || flag["rolled_back"] != false
                || flag["suppression"] != serde_json::json!([false, false])
            {
                return None;
            }
            let raw = record(&bulk, &scope, 482)?;
            let child = scope["reference_members"][2].as_u64()?;
            if scope["reference_members"].as_array()?.len() != 10
                || scope["reference_member_offsets"][2] != offset + 296
                || !point_ids.contains(&child)
                || raw[295] != 1
                || raw[296..304] != child.to_le_bytes()
                || scope["kind_offset"] != offset + 391
                || raw[391..405] != *b"P\0C\0B\0H\0o\0l\0e\0"
            {
                return None;
            }
            let mut linked = headers.iter().filter(|h| h["record_index"] == child);
            let header = linked.next()?;
            if linked.next().is_some()
                || header["id"]
                    != format!(
                        "f3d:{BULK}:design-record-header#{}",
                        header["byte_offset"].as_u64()?
                    )
            {
                return None;
            }
            // +25 is a different, face-local pair. +42 duplicates the feature's
            // board coordinates. Its following Z can differ from HoleDepth.
            let other = record(&bulk, header, 66)?;
            let center = xy(raw, 21)?;
            // Rounding to the neighboring representable float is possible
            // between these independently serialized values (Supply PCB).
            let same = xy(other, 42)?
                .into_iter()
                .zip(center)
                .all(|(a, b)| (a - b).abs() <= 4.0 * f64::EPSILON * a.abs().max(b.abs()).max(1.0));
            same.then_some(center)
        })();
        if let Some(p) = point {
            ensure!(
                result.insert(key.to_owned(), p).is_none(),
                "ambiguous native PCB hole"
            );
        }
    }
    Ok(result)
}
