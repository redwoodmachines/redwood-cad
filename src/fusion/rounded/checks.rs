//! Optional source-driven regression checks for a free rectangle or circular tab.
//! Include as a sibling of constraints. Verify the untouched decoded source,
//! then corrupt only in-memory copies of its provenance and authoring records.
use super::constraints;
use anyhow::{Context, Result, ensure};
use serde_json::Value;

fn table<'a>(d: &'a Value, key: &str) -> Result<&'a [Value]> {
    d[key]
        .as_array()
        .map(Vec::as_slice)
        .with_context(|| format!("no {key} table"))
}

fn index(d: &Value, key: &str, id: &Value) -> Result<usize> {
    table(d, key)?
        .iter()
        .position(|v| &v["id"] == id)
        .with_context(|| format!("unknown {key} record"))
}

pub(super) fn verify(design: &Value, native: &Value) -> Result<usize> {
    let items = &design["containers"][0]["value"]["members"];
    let sketch = &design["features"][index(design, "features", &items[0]["value"])?]["definition"]
        ["operation"]["value"];
    let id = sketch.as_str().context("expected initial sketch")?;
    let op = &design["features"][index(design, "features", &items[1]["value"])?]["definition"]["operation"]
        ["value"];
    let picks = table(&op["profile"]["picks"], "value")?;
    let tab = picks.len() == 3;
    ensure!(
        tab || picks.len() == 1,
        "expected a single rectangle or a circular tab"
    );
    let mut edges = Vec::new();
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    if !tab {
        for item in table(&picks[0]["target"]["value"]["region"], "outer")? {
            let edge = &item["entity"];
            let geom = &design["sketch_entities"][index(design, "sketch_entities", edge)?]["definition"]
                ["value"]["value"];
            for end in ["start", "end"] {
                for (axis, key) in ["u", "v"].into_iter().enumerate() {
                    let x = geom[end][key].as_f64().context("line coordinate")?;
                    lo[axis] = lo[axis].min(x);
                    hi[axis] = hi[axis].max(x);
                }
            }
            edges.push(edge.as_str().context("missing selected edge")?.to_owned());
        }
    }
    let corners = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
    let capture = |d: &Value, n: &Value| -> Result<Value> {
        Ok(if tab {
            serde_json::to_value(constraints::tab(d, n, id)?)?
        } else {
            serde_json::to_value(constraints::sharp(
                d,
                n,
                id,
                edges.as_slice().try_into()?,
                corners,
            )?)?
        })
    };
    let original = capture(design, native)?;
    let main = if tab { &original["main"] } else { &original };
    ensure!(
        main.get("pinned_corner").is_none()
            && main.get("constraint_id").is_none()
            && main["datum"]["entity_id"].is_string()
            && main["datum"]["position_mm"].is_array(),
        "free source acquired a pin or lost its endpoint"
    );

    let mut changes = Vec::<(bool, String, Value)>::new();
    let mut dimensions = Vec::new();
    for (i, c) in table(design, "sketch_constraints")?
        .iter()
        .enumerate()
        .filter(|(_, c)| &c["sketch"] == sketch)
    {
        let relation = &c["relation"];
        let base = format!("/sketch_constraints/{i}/relation");
        changes.push((false, format!("{base}/kind"), Value::Null));
        if matches!(relation["kind"].as_str(), Some("distance" | "radial")) {
            let p = &relation["value"]["value"]["value"];
            let j = index(design, "parameters", p)?;
            let parameter = &design["parameters"][j];
            dimensions.push((
                format!("{base}/value/value/value"),
                p.clone(),
                parameter["value"]["value"].clone(),
            ));
            changes.push((
                false,
                format!("/parameters/{j}/definition/kind"),
                "driven".into(),
            ));
            changes.push((false, format!("/parameters/{j}/value/value"), 0.into()));
            let f = index(
                native,
                "design_dimension_annotation_frames",
                &c["native_ref"],
            )?;
            changes.push((
                true,
                format!("/design_dimension_annotation_frames/{f}/governing_owner_record_index"),
                Value::Null,
            ));
            changes.push((
                true,
                format!("/design_dimension_annotation_frames/{f}/operands/1/geometry_record_index"),
                Value::Null,
            ));
            if relation["kind"] == "radial" {
                changes.push((false, format!("{base}/value/measure"), "radius".into()));
            }
        } else {
            let j = index(native, "sketch_relations", &c["native_ref"])?;
            changes.push((
                true,
                format!("/sketch_relations/{j}/unknown_constraint_bits"),
                1.into(),
            ));
            changes.push((
                true,
                format!("/sketch_relations/{j}/return_members/0"),
                Value::Null,
            ));
        }
    }
    for (path, driver, v) in &dimensions {
        for (_, other, w) in &dimensions {
            if other != driver && v == w {
                changes.push((false, path.clone(), other.clone()));
            }
        }
    }
    let mut d = design.clone();
    let mut n = native.clone();
    let count = changes.len();
    for (source, path, bad) in changes {
        let table = if source { &mut n } else { &mut d };
        let slot = table
            .pointer_mut(&path)
            .with_context(|| format!("missing source field {path}"))?;
        ensure!(*slot != bad, "unchanged mutation at {path}");
        let saved = std::mem::replace(slot, bad);
        ensure!(
            capture(&d, &n).is_err(),
            "incorrectly accepted changed source field {path}"
        );
        let table = if source { &mut n } else { &mut d };
        *table.pointer_mut(&path).context("missing restore field")? = saved;
    }
    // Record arrays need not be ordered by identity or geometry.
    for key in ["sketch_constraints", "sketch_entities", "parameters"] {
        d[key]
            .as_array_mut()
            .context("missing decoded rows")?
            .reverse();
    }
    ensure!(
        capture(&d, &n)? == original,
        "capture depends on input row order"
    );
    Ok(count)
}

#[test]
#[ignore = "requires decoded Fusion IR paths in MCAD_PROFILE_IR"]
fn free_profile_source_checks() -> Result<()> {
    let paths = std::env::var_os("MCAD_PROFILE_IR").context("supply decoded full JSON paths")?;
    for path in std::env::split_paths(&paths) {
        let doc: Value = serde_json::from_slice(&std::fs::read(path)?)?;
        let rejected = verify(&doc["design"], &doc["native"]["f3d"])?;
        ensure!(rejected > 0, "no mutation controls exercised");
    }
    Ok(())
}
