//! Resolve each face in its input evaluation, never in the final BRep.
use super::*;
use cadmpeg_core::decode::DecodePolicy;
use cadmpeg_ir::CadIr;
use serde_json::Value;

fn only(v: &Value) -> Result<&Value> {
    let [one] = v.as_array().context("expected candidates")?.as_slice() else {
        anyhow::bail!("ambiguous native pick")
    };
    Ok(one)
}
fn exact<'a>(mut rows: impl Iterator<Item = &'a Value>) -> Result<&'a Value> {
    let row = rows.next().context("missing source evidence")?;
    ensure!(rows.next().is_none(), "ambiguous source evidence");
    Ok(row)
}

fn selected(v: &Value) -> Result<&Value> {
    ensure!(
        v["at"]["kind"] == "input" && v["picks"]["kind"] == "named",
        "unsupported profile selection"
    );
    only(&v["picks"]["value"])
}
fn pick(v: &Value) -> Result<i64> {
    let n = &v["native"];
    ensure!(
        v["target"]["kind"] == "native" && n["codec"] == "f3d" && n["value"]["kind"] == "integers",
        "missing native reference"
    );
    only(&n["value"]["value"])?
        .as_i64()
        .context("invalid pick ID")
}
fn operation<'a>(d: &'a Value, id: &str, body: &str, cut: bool) -> Result<&'a Value> {
    let f = exact(
        d["features"]
            .as_array()
            .context("no features")?
            .iter()
            .filter(|f| f["id"] == id),
    )?;
    let op = &f["definition"]["operation"];
    let e = &op["value"];
    ensure!(
        f["suppressed"]["kind"] == "literal"
            && f["suppressed"]["value"] == false
            && op["kind"] == "extrude"
            && e["output"]["body"]["kind"] == "solid"
            && e["origin"]["kind"] == "profile_plane"
            && e["direction"]["kind"] == "profile_normal"
            && e["direction"]["reversed"]["kind"] == "literal"
            && e["direction"]["reversed"]["value"] == cut
            && e["span"]["kind"] == "between"
            && e["span"]["start"]["kind"] == "at_origin"
            && e["span"]["end"]["kind"] == "amount"
            && ["draft", "fit", "outside", "sheet_cut", "loops"]
                .iter()
                .all(|k| e[k].is_null())
            && ["native_options", "source_settings"]
                .iter()
                .all(|k| e[k].as_object().is_some_and(|x| x.is_empty())),
        "requires active normal face sweep"
    );
    let boolean = &e["output"]["boolean"];
    let t = &boolean["targets"];
    let target = selected(t)?;
    let resolved = only(&target["resolved"])?;
    ensure!(
        boolean["kind"] == "apply"
            && boolean["op"]["kind"] == if cut { "cut" } else { "join" }
            && t["kind"] == "selected"
            && resolved["kind"] == "body"
            && resolved["value"] == body,
        "different Boolean target"
    );
    pick(target)?;
    Ok(e)
}

fn parameter(
    d: &Value,
    h: &History,
    e: &Value,
    feature: &str,
    scope: &str,
    cut: bool,
) -> Result<(String, String, f64)> {
    let amount = &e["span"]["end"]["value"];
    ensure!(
        amount["kind"] == if cut { "negated" } else { "parameter" },
        "unsupported directed amount"
    );
    let id = amount["value"].as_str().context("unresolved extent")?;
    let row = exact(
        d["parameters"]
            .as_array()
            .context("parameters")?
            .iter()
            .filter(|r| r["id"] == id),
    )?;
    let def = &row["definition"];
    let expr = &def["value"];
    let (key, p) = h
        .parameters
        .iter()
        .find(|(_, p)| p.id == id)
        .context("missing length")?;
    let value = p.value.context("missing depth")?;
    let literal = p
        .expression
        .as_deref()
        .and_then(|s| s.strip_suffix("[mm]"))
        .and_then(|s| s.parse::<f64>().ok())
        .context("requires source mm literal")?;
    ensure!(
        row["scope"] == scope
            && row["owner"]["kind"] == "feature"
            && row["owner"]["value"] == feature
            && p.unit.as_deref() == Some("mm")
            && p.role.as_deref() == Some("AlongDistance")
            && def["kind"] == "expression"
            && expr["kind"] == "neutral"
            && ["refs", "measures"]
                .iter()
                .all(|k| expr["value"][k].as_array().is_some_and(Vec::is_empty))
            && close(value, literal)
            && (value < 0.) == cut
            && (1e-6..=1e7).contains(&value.abs()),
        "requires own literal normal distance"
    );
    Ok((id.into(), super::super::depth_key(key, value), value.abs()))
}

fn after<'a>(d: &'a Value, id: &str, scope: &str) -> Result<&'a str> {
    let eval = exact(
        d["evaluations"]
            .as_array()
            .context("no evaluations")?
            .iter()
            .filter(|r| {
                let state = &r["of"]["value"];
                r["scope"] == scope
                    && r["configuration"].is_null()
                    && r["of"]["kind"] == "state"
                    && state["kind"] == "after"
                    && state["value"]["kind"] == "feature"
                    && state["value"]["value"] == id
            }),
    )?;
    ensure!(
        eval["status"] == "current" && eval["content"].is_object(),
        "stale state"
    );
    eval["id"].as_str().context("missing state ID")
}

pub(in crate::fusion) fn capture(ir: &CadIr, d: &Value, h: &History) -> Result<SequenceProof> {
    let cap = cap::capture(d).context("no verified cap sketch")?;
    let mut p = csg_prefix(h)?;
    cap::update(h, &mut p.model, &cap, cap.nominal_mm)?;
    let (rects, z) = section(&p)?;
    let members = only(&d["containers"])?["value"]["members"]
        .as_array()
        .context("missing timeline")?;
    let start = members
        .iter()
        .position(|m| m["value"] == cap.feature_id)
        .context("missing cap operation")?
        + 1;
    let next = members
        .get(start..start + 3)
        .context("insufficient timeline")?;
    let mut prior = p
        .evaluation_ids
        .last()
        .context("missing input state")?
        .as_str();
    let mut resolver = ir.evaluation_resolver().with_max_cached_states(3);
    let mut resolve = |id: &str, extent| -> Result<_> {
        let ev = ir
            .design
            .evaluations
            .iter()
            .find(|v| v.id.as_str() == id)
            .context("missing evaluation")?;
        let state = resolver.resolve(&ev.id, &DecodePolicy::service().limits)?;
        ensure!(
            state.owners().len() == 1
                && state.owners().values().all(|v| v.as_str() == p.scope_id)
                && state.members().is_empty()
                && state.poses().is_empty()
                && state.instance_bodies().is_empty(),
            "unsupported placement"
        );
        prism::check(state.records(), &p.body_id, &rects, extent)
    };
    let mut extent = z;
    let mut ends = resolve(prior, extent)?;
    let holes = ends[0]
        .loops
        .len()
        .checked_sub(1)
        .context("missing closed section")?;
    contacts(&rects, holes)?;
    let mut steps: Vec<FaceStep> = vec![];
    for (i, member) in next.iter().enumerate() {
        ensure!(member["kind"] == "feature", "non-feature timeline member");
        let feature = member["value"].as_str().context("missing feature id")?;
        let current = after(d, feature, &p.scope_id)?;
        let cut = i == 2;
        let e = operation(d, feature, &p.body_id, cut)?;
        let sel = selected(&e["profile"])?;
        let native_pick = pick(sel)?;
        let hit = only(&sel["resolved"])?;
        let side = usize::from(i == 0);
        let end = &ends[side];
        let normal = if side == 1 { 1 } else { -1 };
        let plane = &sel["witness"]["surface"];
        ensure!(
            hit["kind"] == "face"
                && hit["value"] == end.id
                && plane["kind"] == "plane"
                && prism::vector(&plane["normal"])? == [0., 0., normal as f64]
                && close(prism::vector(&plane["origin"])?[2], end.z)
                && end.loops.len() == holes + 1,
            "native input face mismatch"
        );
        let (parameter_id, driver, depth_mm) = parameter(d, h, e, feature, &p.scope_id, cut)?;
        let mut depends_on = vec![p.editable_driver.clone(), cap.driver.clone()];
        if cut {
            ensure!(
                depth_mm + EPS < steps[1].depth_mm,
                "cut beyond preceding extension"
            );
            depends_on.push(steps[1].driver.clone());
        }
        let name = h
            .features
            .iter()
            .find(|f| f.id == feature)
            .context("missing operation")?
            .name
            .as_deref()
            .unwrap_or(feature);
        steps.push(FaceStep {
            name: name.into(),
            feature_id: feature.into(),
            input_evaluation_id: prior.into(),
            evaluation_id: current.into(),
            body_id: p.body_id.clone(),
            face_id: end.id.clone(),
            loop_ids: end.loops.clone(),
            native_pick,
            parameter_id,
            driver,
            depth_mm,
            support_z_mm: end.z,
            outward_z: normal,
            cut,
            depends_on,
        });
        extent[side] += depth_mm * if cut { 1. } else { normal as f64 };
        ends = resolve(current, extent)?;
        ensure!(
            ends.iter().all(|e| e.loops.len() == holes + 1),
            "face topology changed"
        );
        prior = current;
    }
    let stop_reason = match members.get(start + 3) {
        Some(member) => {
            let name = h
                .features
                .iter()
                .find(|f| f.id == member["value"])
                .and_then(|f| f.name.as_deref())
                .unwrap_or("the next timeline item");
            format!("Stopped before {name}. Its references have not been reattached.")
        }
        None => "Reached the end of the recorded timeline.".into(),
    };
    Ok(SequenceProof {
        cap,
        steps: steps
            .try_into()
            .map_err(|_| anyhow::anyhow!("incomplete sequence"))?,
        section: rects,
        z_mm: z,
        stop_reason,
    })
}
