//! Receive a native FreeCAD save only when its edit can be independently
//! reproduced from the exported parent. Compare data before opening the
//! returned file. A successful replay alone says nothing about its caches.
use super::{Program, Report, inspect, lift, runner, screen, transition, update};
use crate::{digest, json};
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    io::{Cursor, Read},
    path::Path,
};
use zip::ZipArchive;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Acceptance {
    pub edited_sha256: String,
    pub replayed_sha256: String,
    pub verified_sha256: String,
    pub member_index_sha256: String,
    pub matched_breps: usize,
    pub matched_maps: usize,
    pub drift: CoordinateDrift,
    pub cache_boolean_delta_mm3: f64,
    pub replay: Report,
}

/// A repeated native solve can shift a line endpoint by one binary64
/// representable value. Require both limits and report every occurrence.
#[derive(Debug, Default, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CoordinateDrift {
    pub changed_coordinates: usize,
    pub max_absolute_mm: f64,
    pub max_ulps: u64,
}
impl CoordinateDrift {
    fn compare(&mut self, expected: &str, actual: &str) -> Result<()> {
        if expected == actual {
            return Ok(());
        }
        let decimal = |s: &str| {
            s.strip_prefix('-')
                .unwrap_or(s)
                .split_once('.')
                .is_some_and(|(whole, frac)| {
                    !whole.is_empty()
                        && !frac.is_empty()
                        && whole
                            .bytes()
                            .chain(frac.bytes())
                            .all(|b| b.is_ascii_digit())
                })
        };
        ensure!(
            decimal(expected)
                && decimal(actual)
                && expected.len() == actual.len()
                && expected.find('.') == actual.find('.'),
            "expected a fixed-point coordinate"
        );
        let a = expected.parse::<f64>()?;
        let b = actual.parse::<f64>()?;
        let abs = (a - b).abs();
        let ulps = a.to_bits().abs_diff(b.to_bits());
        ensure!(
            a.is_finite() && b.is_finite() && abs <= 1e-12 && ulps <= 16,
            "native coordinate drift exceeds tolerance"
        );
        self.changed_coordinates += 1;
        self.max_absolute_mm = self.max_absolute_mm.max(abs);
        self.max_ulps = self.max_ulps.max(ulps);
        Ok(())
    }
}

// Keep authored quantities, expressions, labels and metadata exact. Mask
// document Save As name, modification date and a UUID assigned at migration.
// Compare the XY coordinates of sketch elements separately and in order.
fn document(mut xml: String, new_uid: bool) -> Result<(String, Vec<String>)> {
    let tree = Document::parse(&xml)?;
    let doc = tree.root_element();
    let fields = super::graph::child(doc, "Properties")?;
    let mut ranges = Vec::new();
    for property in fields.children().filter(|n| n.has_tag_name("Property")) {
        let tag = match property.attribute("name") {
            Some("Label" | "LastModifiedDate") => "String",
            Some("Uid") if new_uid => "Uuid",
            _ => continue,
        };
        let mut values = property.children().filter(Node::is_element);
        let value = values.next().context("missing document property")?;
        ensure!(
            values.next().is_none()
                && value.has_tag_name(tag)
                && !value.has_children()
                && value.attributes().len() == 1
                && value.has_attribute("value"),
            "unexpected document property"
        );
        ranges.push(value.range());
    }
    let mut values = Vec::new();
    for g in doc.descendants().filter(|n| {
        n.has_tag_name("Geometry")
            && n.ancestors().nth(2).is_some_and(|p| {
                p.has_tag_name("Property") && p.attribute("name") == Some("Geometry")
            })
    }) {
        for obj in g.children().filter(Node::is_element) {
            let attrs: &[&str] = match obj.tag_name().name() {
                "LineSegment" => &["StartX", "StartY", "EndX", "EndY"],
                "Circle" | "ArcOfCircle" => &["CenterX", "CenterY"],
                _ => continue,
            };
            for key in attrs {
                let range = obj
                    .attribute_node(*key)
                    .context("missing geometry coordinate")?
                    .range_value();
                values.push(xml[range.clone()].to_string());
                ranges.push(range);
            }
        }
    }
    ranges.sort_by_key(|r| r.start);
    for range in ranges.into_iter().rev() {
        xml.replace_range(range, "");
    }
    Ok((digest(xml.as_bytes()), values))
}

// The exact replay supplies the grammar. Only a vertex position, line
// origin or plane origin is a coordinate. Directions, radii, tolerances,
// topology references and all non-coordinate fields remain byte-identical.
fn brep(expected: &[u8], actual: &[u8], differences: &mut CoordinateDrift) -> Result<()> {
    let expected = std::str::from_utf8(expected)?;
    let mut other = std::str::from_utf8(actual)?.split_terminator('\n');
    ensure!(
        expected.len() == actual.len() && expected.ends_with('\n') == actual.ends_with(b"\n"),
        "BREP record layout changed"
    );
    let mut end = 0;
    let mut fields = 0;
    let mut vertex = None;
    for (i, row) in expected.split_terminator('\n').enumerate() {
        let edited = other.next().context("missing BREP record")?;
        if let Some((tag, count)) = row.split_once(' ')
            && matches!(tag, "Curves" | "Surfaces")
        {
            fields = if tag == "Curves" { 7 } else { 13 };
            end = i
                .checked_add(count.trim().parse()?)
                .context("invalid section size")?;
        }
        if row == "Ve" {
            vertex = Some(i + 2)
        }
        if row == edited {
            continue;
        }
        let (offset, n) = if vertex == Some(i) {
            (0, 3)
        } else {
            ensure!(
                i <= end && row.starts_with("1 "),
                "unexpected changed BREP record"
            );
            (1, fields)
        };
        let a = row.split(' ').collect::<Vec<_>>();
        let b = edited.split(' ').collect::<Vec<_>>();
        ensure!(
            a.len() == b.len() && a.iter().filter(|v| !v.is_empty()).count() == n,
            "invalid BREP field count"
        );
        for (j, (x, y)) in a.iter().zip(b).enumerate() {
            if (offset..offset + 3).contains(&j) {
                differences.compare(x, y)?;
            } else {
                ensure!(*x == y, "changed non-coordinate BREP field");
            }
        }
    }
    ensure!(other.next().is_none(), "unexpected trailing BREP data");
    Ok(())
}

fn member(zip: &mut ZipArchive<Cursor<&[u8]>>, name: &str) -> Result<Vec<u8>> {
    let entry = zip.by_name(name)?;
    let size = entry.size();
    let mut buffer = Vec::new();
    entry.take(size + 1).read_to_end(&mut buffer)?;
    ensure!(
        buffer.len() as u64 == size,
        "unexpected native member length"
    );
    Ok(buffer)
}
fn compare_members(
    replay: &[u8],
    edited: &[u8],
    new_uid: bool,
    drift: &mut CoordinateDrift,
) -> Result<BTreeMap<String, String>> {
    let (a, refs) = document(screen::read(replay)?, new_uid)?;
    let (b, coords) = document(screen::read(edited)?, new_uid)?;
    ensure!(
        a == b && refs.len() == coords.len(),
        "changed native document metadata or feature definition"
    );
    for (x, y) in refs.iter().zip(coords) {
        drift.compare(x, &y)?;
    }
    let mut expected = ZipArchive::new(Cursor::new(replay))?;
    let mut got = ZipArchive::new(Cursor::new(edited))?;
    ensure!(expected.len() == got.len(), "native member set changed");
    let mut members = BTreeMap::new();
    for i in 0..expected.len() {
        let name = expected.by_index(i)?.name()?.into_owned();
        let bytes = member(&mut got, &name)?;
        if name != "Document.xml" {
            let source = member(&mut expected, &name)?;
            if bytes != source {
                ensure!(name.ends_with(".brp"), "changed non-geometry member {name}");
                brep(&source, &bytes, drift).with_context(|| format!("changed {name}"))?;
            }
        }
        members.insert(name, digest(&bytes));
    }
    Ok(members)
}

fn changes(old: &Program, edited: &Program) -> Result<BTreeMap<String, f64>> {
    ensure!(
        old.id == edited.id
            && old.body == edited.body
            && old.terminal == edited.terminal
            && old.document_id == edited.document_id
            && (old.uid.is_none() || old.uid == edited.uid)
            && old.bindings == edited.bindings
            && old.features.keys().eq(edited.features.keys())
            && old.projection == edited.projection
            && old.drivers_mm.keys().eq(edited.drivers_mm.keys()),
        "the returned FreeCAD document has a different graph"
    );
    let result: BTreeMap<_, _> = edited
        .drivers_mm
        .iter()
        .filter(|(k, v)| old.drivers_mm[*k] != **v)
        .map(|(k, v)| (k.clone(), *v))
        .collect();
    ensure!(!result.is_empty(), "no supported native driver changed");
    Ok(result)
}

#[test]
fn replay_coordinate_drift_requires_both_limits() -> Result<()> {
    let mut drift = CoordinateDrift::default();
    let moved = |x: f64, steps: u64| format!("{:.17}", f64::from_bits(x.to_bits() + steps));
    let value = format!("{:.17}", 3.25);
    drift.compare(&value, &moved(3.25, 16))?;
    assert_eq!(drift.max_ulps, 16);
    assert!(drift.compare(&value, &moved(3.25, 17)).is_err());
    let large = 32768.;
    assert!(
        drift
            .compare(&format!("{large:.17}"), &moved(large, 1))
            .is_err()
    );
    assert!(drift.compare(&value, "NaN").is_err());
    assert_eq!(drift.changed_coordinates, 1);
    Ok(())
}

/// The caller verifies its parent export receipt and keeps the exact returned
/// bytes on success. The runner is supplied explicitly by the operator.
pub fn accept(
    id: &str,
    original: &[u8],
    edited: &[u8],
    runner: &Path,
) -> Result<(BTreeMap<String, f64>, Acceptance)> {
    let old = lift(id, original)?;
    let mut returned = lift(id, edited)?;
    let changes = changes(&old, &returned)?;
    let (replayed, replay) = update(id, original, &changes, runner)
        .context("reapplying the returned dimensions to the parent")?;
    let mut expected = lift(id, &replayed)?;
    let replayed_sha256 = expected.source_sha256.clone();
    let edited_sha256 = returned.source_sha256.clone();
    expected.source_sha256 = edited_sha256.clone();
    if old.uid.is_none() {
        expected.uid.clone_from(&returned.uid);
    }
    ensure!(
        expected.drivers_mm == returned.drivers_mm
            && runner::same_state(
                &serde_json::to_value(&expected)?,
                &serde_json::to_value(&returned)?
            ),
        "the returned native graph differs from the independent replay"
    );
    let mut drift = CoordinateDrift::default();
    let index = compare_members(&replayed, edited, old.uid.is_none(), &mut drift)?;
    // Verify the candidate, including a second forced rebuild and STEP
    // readback. The saved audit copy never replaces the user's actual save.
    let (checked, record) = runner::run(runner, edited, &returned.terminal, None)?;
    let mut cache_boolean_delta_mm3 = 0.;
    for key in ["loaded_to_rebuilt", "stored_to_rebuilt"] {
        let delta = &record["cache_check"][key]["boolean"];
        for field in ["added_mm3", "removed_mm3"] {
            cache_boolean_delta_mm3 += delta[field]
                .as_f64()
                .context("missing cache comparison")?
                .abs();
        }
        ensure!(
            cache_boolean_delta_mm3 == 0.,
            "nonzero native cache Boolean residual"
        );
    }
    let (fresh, _) = inspect(id, &checked)?;
    returned.source_sha256.clone_from(&fresh.source_sha256);
    ensure!(
        returned.drivers_mm == fresh.drivers_mm
            && runner::same_state(
                &serde_json::to_value(&returned)?,
                &serde_json::to_value(&fresh)?
            ),
        "the returned graph did not survive a native rebuild"
    );
    let last = replay.steps.last().context("missing replay")?;
    for (p, stage) in [(&returned, "initial"), (&fresh, "reopened")] {
        for f in p.features.values() {
            let name = &f.profile.name;
            let live = &record["audit"][stage]["sketches"][format!("main/{name}")];
            transition::match_sketch(&f.profile, live)?;
            ensure!(
                live["degrees_of_freedom"].as_u64() == last.solver_dof.get(name).copied(),
                "changed solver state on {name}"
            );
        }
    }
    Ok((
        changes,
        Acceptance {
            edited_sha256,
            replayed_sha256,
            verified_sha256: fresh.source_sha256,
            member_index_sha256: digest(&json(&index)?),
            matched_breps: index.keys().filter(|k| k.ends_with(".brp")).count(),
            matched_maps: index.keys().filter(|k| k.ends_with(".Map.txt")).count(),
            drift,
            cache_boolean_delta_mm3,
            replay,
        },
    ))
}
