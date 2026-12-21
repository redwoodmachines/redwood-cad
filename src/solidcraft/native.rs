//! Recreate a native save from a literal patch on the base document and
//! account for every authored field. The native file can be archived as is,
//! but its opaque caches are never evidence of a successful rebuild.
use super::{Design, display, lift, package, patch, program, solids};
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::collections::BTreeMap;

/// Derive writable literal changes only. No geometry is certified by this
/// check. Rebuild from the authored history before using saved measurements.
pub fn native_edits(base: &[u8], incoming: &[u8]) -> Result<BTreeMap<String, f64>> {
    let before = lift(base)?;
    let after = lift(incoming)?;
    let drivers = before.drivers();
    let proposed = after.drivers();
    ensure!(
        drivers.keys().eq(proposed.keys()),
        "native driver set changed"
    );
    let mut edits = BTreeMap::new();
    for (key, (value, unit)) in proposed {
        let (old, previous_unit) = &drivers[&key];
        ensure!(unit == *previous_unit, "native unit changed at {key}");
        if value != *old {
            edits.insert(key, value);
        }
    }
    package::check_companions(base, incoming)?;
    let expected = package::Package::read(&patch(base, &edits)?)?.document;
    let returned = package::Package::read(incoming)?.document;
    if before.format == after.format {
        ensure!(
            expected == returned,
            "unexpected authored SolidCraft changes"
        );
    } else {
        ensure!(
            after.format == "solidcraft/96",
            "unsupported SolidCraft migration"
        );
        ensure!(
            migrated(&before, &expected)? == returned,
            "unexpected SolidCraft changes during host migration"
        );
    }
    Ok(edits)
}

/// Model the deterministic fields added by the 0.68.0 writer on the
/// supported solid history. Check before insertion so a pre-existing field
/// (including an unknown extension) cannot be silently replaced.
fn migrated(before: &Design, source: &[u8]) -> Result<Vec<u8>> {
    let panel = before.format == "solidcraft/28" && display::eligible(before);
    let primitives = before.format == "solidcraft/66" && program::eligible(before);
    ensure!(
        primitives
            || ((panel || before.format == "solidcraft/63" && solids::eligible(before))
                && before.omitted_features.is_empty()),
        "migration requires a supported native history"
    );
    let mut doc: Value = serde_json::from_slice(source)?;
    // Refuse ambiguous reserialization, including duplicate or reordered keys.
    ensure!(
        serde_json::to_vec(&doc)? == source,
        "noncanonical migration source"
    );
    let mut picks = vec![];
    if panel {
        ensure!(
            doc.get("next_component_color_index").is_none(),
            "pre-existing colour index"
        );
        doc["next_component_color_index"] = json!(0);
    }
    let timeline = doc["features"].as_array_mut().context("missing timeline")?;
    for f in timeline {
        let op = f.as_object_mut().context("malformed feature")?;
        let option = match op["type"].as_str() {
            Some("chamfer") if panel => Some(("measure", json!("as_before"))),
            Some("pattern") => {
                picks.push(op["id"].clone());
                None
            }
            Some("fillet") => {
                if primitives {
                    picks.push(op["id"].clone());
                }
                Some(("overflow", json!("roll_past")))
            }
            Some("shell") => Some(("plain_face_names", json!(true))),
            _ => None,
        };
        for (key, value) in [("least_face_piece_order", json!(true))]
            .into_iter()
            .chain(panel.then_some(("kernel_piece_order", json!(true))))
            .chain(option)
        {
            ensure!(op.insert(key.into(), value).is_none(), "pre-existing {key}");
        }
    }
    doc["format"] = json!("solidcraft/96");
    ensure!(
        doc.get("first_box_picks").is_none(),
        "pre-existing selection settings"
    );
    if !picks.is_empty() {
        doc["first_box_picks"] = Value::Array(picks);
    }
    Ok(serde_json::to_vec(&doc)?)
}
