//! Reconcile independent XML and cached-solid measurements with the native
//! solve. Face numbers may change on first load of an older FreeCAD file.
//! Require the same owner, an observed pre-edit migration and a stable
//! recipient program. Never infer a face renumbering from a final volume.
use super::super::profile::Curve;
use super::{Binding, Link, Measurements, Metrics, ProfileRef, Program, TopologyChange, Transfer};
use super::{Element, Placement};
use anyhow::{Context, Result, ensure};
use serde_json::Value;
use std::collections::BTreeMap;

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-7_f64.max(1e-8 * b.abs())
}

impl Placement {
    pub(super) fn normal(&self) -> [f64; 3] {
        let [x, y, z, w] = self.orientation_xyzw;
        [
            2. * (x * z + y * w),
            2. * (y * z - x * w),
            1. - 2. * (x * x + y * y),
        ]
    }
    /// The normal extrusion can translate its next sketch along the
    /// support normal. Preserve both in-plane coordinates and orientation.
    pub(super) fn agrees(&self, other: &Self, allow_normal: bool) -> bool {
        let normal = self.normal();
        let delta =
            std::array::from_fn::<_, 3, _>(|k| other.translation_mm[k] - self.translation_mm[k]);
        let d = if allow_normal {
            normal.iter().zip(delta).map(|(n, v)| n * v).sum::<f64>()
        } else {
            0.
        };
        [1., -1.].iter().any(|s| {
            self.orientation_xyzw
                .iter()
                .zip(other.orientation_xyzw)
                .all(|(a, b)| near(*a, s * b))
        }) && delta.iter().zip(normal).all(|(v, n)| near(*v, n * d))
    }
}

fn agrees_with_solver(element: &Element, actual: &Value) -> bool {
    let point = |field: &str, xy: [f64; 2]| {
        let a = &actual[field];
        a.as_array().is_some_and(|v| {
            v.len() == 3
                && v.iter()
                    .zip([xy[0], xy[1], 0.])
                    .all(|(x, y)| x.as_f64().is_some_and(|x| near(x, y)))
        })
    };
    let circle = |center, radius| {
        point("Center", center)
            && actual["radius_mm"]
                .as_f64()
                .is_some_and(|v| near(v, radius))
    };
    actual["construction"] == element.construction
        && match element.curve {
            Curve::Line { start, end } => {
                actual["type"] == "Part::GeomLineSegment"
                    && point("StartPoint", start)
                    && point("EndPoint", end)
            }
            Curve::Circle { center, radius } => {
                actual["type"] == "Part::GeomCircle" && circle(center, radius)
            }
            Curve::Arc { center, radius, .. } => {
                actual["type"] == "Part::GeomArcOfCircle"
                    && circle(center, radius)
                    && point("StartPoint", element.curve.start())
                    && point("EndPoint", element.curve.end())
            }
        }
}

pub(super) fn match_sketch(profile: &ProfileRef, live: &Value) -> Result<()> {
    let items = live["geometry"]
        .as_array()
        .context("missing solver geometry")?;
    ensure!(
        items.len() == profile.geometry.len(),
        "changed solver geometry count"
    );
    for (index, (element, actual)) in profile.geometry.iter().zip(items).enumerate() {
        ensure!(
            agrees_with_solver(element, actual),
            "{}.Geometry[{index}] disagrees with solver",
            profile.name
        );
    }
    Ok(())
}

fn shape(m: &Metrics, host: &Value) -> Result<()> {
    for (k, v) in [("volume_mm3", m.volume_mm3), ("area_mm2", m.area_mm2)] {
        ensure!(
            host[k].as_f64().is_some_and(|x| near(v, x)),
            "cached and live {k} differ"
        );
    }
    for (index, v) in m.bounds_mm.iter().flatten().enumerate() {
        ensure!(
            host["bounds_mm"][index]
                .as_f64()
                .is_some_and(|x| near(*v, x)),
            "cached and live bounds differ"
        );
    }
    Ok(())
}

fn observed(rows: &Value, filter: Option<&str>, links: &[Link]) -> Result<()> {
    let mut expected = links.iter();
    for row in rows.as_array().context("missing live dependency list")? {
        if filter.is_some_and(|k| row["property"] != k) {
            continue;
        }
        let selected = row["subelements"]
            .as_array()
            .context("missing subelements")?;
        ensure!(!selected.is_empty(), "empty live selection");
        for sub in selected {
            let link = expected.next().context("extra live dependency")?;
            ensure!(
                row["target"] == format!("main/{}", link.object) && sub == &link.subelement,
                "live dependency mismatch"
            );
        }
    }
    ensure!(expected.next().is_none(), "incomplete dependency proof");
    Ok(())
}

// A historical cache may contain additional split edges or coplanar faces.
// Report that migration separately. The actual edit must preserve counts.
fn topology(
    report: &Value,
    name: &str,
    before: &Metrics,
    after: &Metrics,
    step: &mut Transfer,
) -> Result<()> {
    let counts = |shape: &Value| -> Result<[usize; 2]> {
        let count = |key: &str| -> Result<usize> {
            Ok(usize::try_from(
                shape[key]
                    .as_u64()
                    .filter(|n| *n > 0)
                    .context("missing native count")?,
            )?)
        };
        ensure!(
            shape["valid"] == true && shape["null"] == false && shape["solids"] == 1,
            "invalid feature"
        );
        Ok([count("faces")?, count("edges")?])
    };
    let view = |stage: &str| &report[stage]["objects"][name]["shape"];
    let original = view("on_open");
    let rebuilt = view("after_recompute");
    let edited = view("after_edit");
    let saved = view("reopened");
    shape(before, original)?;
    shape(before, rebuilt)?;
    shape(after, edited)?;
    shape(after, saved)?;
    let a = counts(original)?;
    let b = counts(rebuilt)?;
    ensure!(
        a[0] == before.faces && b[0] == after.faces && b == counts(edited)? && b == counts(saved)?,
        "topology changed during the dimension edit"
    );
    if report["exported_object"] == name {
        for source in ["loaded_to_rebuilt", "stored_to_rebuilt"] {
            let comparison = &report["cache_check"][source];
            ensure!(
                counts(&comparison["shape"])? == a && counts(&comparison["candidate_shape"])? == b,
                "terminal cache topology inconsistent with native rebuild"
            );
        }
    }
    if a != b {
        step.migration
            .get_or_insert_default()
            .topology_changes
            .insert(
                name.into(),
                TopologyChange {
                    faces: [a[0], b[0]],
                    edges: [a[1], b[1]],
                },
            );
    }
    Ok(())
}

pub(super) fn remap(
    report: &Value,
    sketch: &str,
    property: &str,
    old: &[Link],
    new: &[Link],
    step: &mut Transfer,
) -> Result<()> {
    if old.is_empty() && new.is_empty() {
        return Ok(());
    }
    ensure!(old.len() == new.len(), "dependency count changed");
    let id = format!("main/{sketch}");
    observed(&report["loaded_links"][&id], Some(property), old)
        .with_context(|| format!("unobserved {property} change on {sketch}"))?;
    for stage in ["initial", "edited", "undo", "redo", "reopened"] {
        let live = &report["audit"][stage]["objects"][&id]["links"][property]["references"];
        observed(live, None, new).with_context(|| format!("unstable {property} on {sketch}"))?;
    }
    for (i, (first, last)) in old.iter().zip(new).enumerate() {
        if first == last {
            continue;
        }
        ensure!(
            first.object == last.object
                && ["Face", "Edge", "Vertex"]
                    .iter()
                    .any(|prefix| first.subelement.starts_with(prefix)
                        && last.subelement.starts_with(prefix)),
            "dependency changed owner or topology type"
        );
        let existing = step.support_remaps.insert(
            format!("{sketch}.{property}[{i}]"),
            [first.clone(), last.clone()],
        );
        ensure!(existing.is_none(), "duplicate dependency remap");
    }
    Ok(())
}

fn profile(
    a: &ProfileRef,
    b: &ProfileRef,
    report: &Value,
    step: &mut Transfer,
    changes: &impl Fn(&str) -> bool,
) -> Result<()> {
    let name = &a.name;
    ensure!(
        name == &b.name
            && a.label == b.label
            && (a.object_id.is_none() || a.object_id == b.object_id)
            && a.geometry.len() == b.geometry.len()
            && a.geometry
                .iter()
                .zip(&b.geometry)
                .all(|(x, y)| x.construction == y.construction
                    && std::mem::discriminant(&x.curve) == std::mem::discriminant(&y.curve)
                    && (x.native_id.is_none() || x.native_id == y.native_id))
            && a.constraints.len() == b.constraints.len(),
        "profile identity or references changed on {name}"
    );
    ensure!(
        a.placement.agrees(&b.placement, a.support.is_some()),
        "unrelated sketch plane movement on {name}"
    );
    remap(
        report,
        name,
        "AttachmentSupport",
        a.support.as_slice(),
        b.support.as_slice(),
        step,
    )?;
    remap(
        report,
        name,
        "ExternalGeometry",
        &a.external,
        &b.external,
        step,
    )?;
    let live = &report["audit"]["reopened"]["sketches"][format!("main/{name}")];
    match_sketch(
        a,
        &report["audit"]["initial"]["sketches"][format!("main/{name}")],
    )?;
    match_sketch(b, live)?;
    let dof = live["degrees_of_freedom"]
        .as_u64()
        .context("missing native sketch")?;
    step.solver_dof.insert(name.clone(), dof);
    ensure!(
        live["constraints"]
            .as_array()
            .is_some_and(|v| v.len() == a.constraints.len()),
        "native constraint count changed on {name}"
    );
    for (i, (x, y)) in a.constraints.iter().zip(&b.constraints).enumerate() {
        let target = format!("{name}.Constraints[{i}]");
        let expected = if changes(&target) {
            step.new_mm
        } else {
            x.value
        };
        ensure!(
            x.kind == y.kind
                && x.name == y.name
                && x.active == y.active
                && x.driving == y.driving
                && x.elements == y.elements
                && near(expected, y.value),
            "unrelated or stale constraint {target}"
        );
        if changes(&target) {
            ensure!(
                live["constraints"][i]["value"]
                    .as_f64()
                    .is_some_and(|v| near(y.value, v)),
                "unapplied native constraint {target}"
            );
        }
    }
    Ok(())
}

pub(super) fn check(
    old: &Program,
    new: &Program,
    key: &str,
    value: f64,
    report: &Value,
    before: &Measurements,
    after: &Measurements,
) -> Result<Transfer> {
    ensure!(
        old.id == new.id
            && old.schema == new.schema
            && old.document_id == new.document_id
            && (old.uid.is_none() || old.uid == new.uid)
            && new.uid.as_deref() == report["audit"]["reopened"]["uids"]["main"].as_str()
            && old.body == new.body
            && old.body_placement == new.body_placement
            && old.terminal == new.terminal
            && old.features.keys().eq(new.features.keys())
            && old.bindings == new.bindings,
        "native graph identity changed"
    );
    ensure!(
        old.projection == new.projection,
        "edited native shape no longer matches the projection"
    );
    let mut expected = old.drivers_mm.clone();
    expected.insert(key.into(), value);
    ensure!(
        new.drivers_mm == expected,
        "some dimensions were not read back exactly"
    );
    let changes = |target: &str| match &old.bindings[key] {
        Binding::Length { object } => target == format!("{object}.Length"),
        Binding::Cell { targets, .. } => targets.iter().any(|t| t == target),
    };
    let depth_only = match &old.bindings[key] {
        Binding::Length { .. } => true,
        Binding::Cell { targets, .. } => targets.iter().all(|t| t.ends_with(".Length")),
    };
    let mut step = Transfer {
        driver: key.into(),
        old_mm: old.drivers_mm[key],
        new_mm: value,
        source_sha256: old.source_sha256.clone(),
        saved_sha256: new.source_sha256.clone(),
        old_volume_mm3: before[&old.terminal].volume_mm3,
        new_volume_mm3: after[&new.terminal].volume_mm3,
        solver_dof: BTreeMap::new(),
        support_remaps: BTreeMap::new(),
        migration: None,
        native_version: serde_json::from_value(report["version"].clone())?,
    };
    for (name, a) in &old.features {
        let b = &new.features[name];
        // A support plane may move when the previous pad gets taller.
        // Its local profile must still be the same after a pure depth edit.
        if depth_only {
            let sketch = format!("main/{}", a.profile.name);
            let local = |stage: &str| &report["audit"][stage]["sketches"][&sketch]["geometry"];
            let initial = local("initial");
            ensure!(
                initial
                    .as_array()
                    .is_some_and(|v| v.len() == a.profile.geometry.len())
                    && super::runner::same_state(initial, local("edited"))
                    && super::runner::same_state(initial, local("reopened")),
                "a depth change moved the local profile on {name}"
            );
        }
        let length = if changes(&format!("{name}.Length")) {
            Some(value)
        } else {
            a.depth_mm
        };
        ensure!(
            a.kind == b.kind
                && a.label == b.label
                && (a.object_id.is_none() || a.object_id == b.object_id)
                && a.base == b.base
                && a.placement.agrees(&b.placement, false)
                && a.midplane == b.midplane
                && a.reversed == b.reversed
                && b.depth_mm == length,
            "feature identity or depth changed on {name}"
        );
        topology(report, name, &before[name], &after[name], &mut step)
            .with_context(|| format!("topology on {name}"))?;
        profile(&a.profile, &b.profile, report, &mut step, &changes)?;
    }
    Ok(step)
}

#[test]
#[ignore = "set MCAD_HOST_EVIDENCE to the motor-depth evidence directory"]
fn reject_unobserved_placement_geometry_or_attachment() -> Result<()> {
    let root = std::path::PathBuf::from(
        std::env::var_os("MCAD_HOST_EVIDENCE").context("missing evidence")?,
    );
    let input = crate::load(&root.join("input.FCStd"))?;
    let output = crate::load(&root.join("native.FCStd"))?;
    let (old, before) = super::inspect("motor", &input)?;
    let (saved, after) = super::inspect("motor", &output)?;
    let report: Value = serde_json::from_slice(&crate::load(&root.join("report.json"))?)?;
    let proof = |candidate: &Program| {
        check(
            &old,
            candidate,
            "Pocket_length",
            18.5,
            &report,
            &before,
            &after,
        )
    };
    let mut event = proof(&saved)?;
    super::datum::validate(&old, &saved, &input, &output, &report, &mut event)?;
    let migration = event.migration.as_ref().context("missing migration")?;
    assert_eq!(migration.topology_changes["Pocket"].edges, [129, 125]);
    assert_eq!(migration.topology_changes["Pocket002"].edges, [132, 128]);
    let side = &migration.planar_supports["Sketch003.AttachmentSupport[0]"];
    assert_eq!(side.boundary_edges, 12);
    assert_eq!(side.moved_vertices, 4);
    assert!(side.max_vertex_residual_mm < 1e-10);
    let change = &event.support_remaps["Sketch003.AttachmentSupport[0]"];
    assert_eq!(change[0].subelement, "Face3");
    assert_eq!(change[1].subelement, "Face1");
    for path in [
        "/cache_check/stored_to_rebuilt/shape/edges",
        "/on_open/objects/Pocket002/shape/edges",
        "/after_recompute/objects/Pocket/shape/edges",
        "/after_edit/objects/Pocket/shape/faces",
        "/reopened/objects/Pocket/shape/edges",
    ] {
        let mut bad = report.clone();
        *bad.pointer_mut(path).context("missing count")? = 999.into();
        assert!(
            check(&old, &saved, "Pocket_length", 18.5, &bad, &before, &after).is_err(),
            "accepted {path}"
        );
    }
    for case in 0..4 {
        let mut bad = saved.clone();
        let profile = &mut bad.features.get_mut("Pocket002").unwrap().profile;
        match case {
            0 => profile.support.as_mut().unwrap().subelement = "Face3".into(),
            1 => profile.placement.translation_mm[1] += 0.25,
            2 => bad.features.get_mut("Pocket").unwrap().depth_mm = Some(18.7),
            _ => bad.features.get_mut("Pocket").unwrap().reversed = true,
        }
        let mut evidence = event.clone();
        assert!(
            super::datum::validate(&old, &bad, &input, &output, &report, &mut evidence).is_err(),
            "accepted invalid planar support {case}"
        );
    }
    for case in 0..4 {
        let mut bad = saved.clone();
        let p = &mut bad.features.get_mut("Pocket002").unwrap().profile;
        assert!(p.geometry[0].native_id.is_some());
        match case {
            0 => p.placement.translation_mm[0] += 0.25,
            1 => p.support.as_mut().unwrap().subelement = "Face4".into(),
            2 => p.geometry[0].construction = true,
            _ => {
                if let Curve::Circle { radius, .. } = &mut p.geometry[0].curve {
                    *radius += 0.1
                } else {
                    panic!("expected circular pocket")
                }
            }
        }
        assert!(proof(&bad).is_err());
    }
    Ok(())
}
