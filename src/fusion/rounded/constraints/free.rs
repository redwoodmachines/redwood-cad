//! A free sketch leaves translation undetermined. The native constraint
//! records prove which endpoint the two dimensions share. They do not pin it.
use super::*;

pub(super) fn owns_parameter(d: &Value, scope: &Value, owner: &str, p: &Value) -> bool {
    let product = &scope["product_owner"];
    match product["kind"].as_str() {
        Some("component") => p["scope"] == product["value"] && p["scope"].is_string(),
        Some("document") => {
            // Bind the root through the timeline containing this sketch rather
            // than treating a missing component as an inferred product ID.
            let Some([timeline]) = d["containers"].as_array().map(Vec::as_slice) else {
                return false;
            };
            let Some([root]) = d["scopes"].as_array().map(Vec::as_slice) else {
                return false;
            };
            let graph = &timeline["value"];
            let first = &graph["members"][0];
            timeline["kind"] == "ordered"
                && graph["kind"] == "timeline"
                && graph["id"].is_string()
                && graph["rollback"]["kind"] == "end"
                && first["kind"] == "feature"
                && first["value"] == owner
                && root["roots"]
                    .as_array()
                    .is_some_and(|v| v.len() == 1 && v[0] == graph["id"])
                && p["scope"].is_string()
                && root["definition"] == p["scope"]
        }
        _ => false,
    }
}

fn native_members(values: &Value, expected: &[u64]) -> bool {
    values.as_array().is_some_and(|v| {
        v.len() == expected.len() && expected.iter().all(|id| v.iter().any(|x| x == id))
    })
}

fn check_relations(n: &Native<'_>, scope: &Value, rows: &[&Value]) -> Result<()> {
    let local = |v: &Value| {
        v["id"]
            .as_str()
            .and_then(|id| id.rsplit_once(':'))
            .is_some_and(|(stream, _)| stream == n.stream)
    };
    let mut ids = BTreeSet::new();
    let mut dimensions = 0;
    for table in ["sketch_relations", "design_dimension_annotation_frames"] {
        for source in n.tables[table]
            .as_array()
            .context("missing source constraints")?
            .iter()
            .filter(|s| local(s) && s["owner_reference"] == n.owner)
        {
            let id = source["id"]
                .as_str()
                .context("missing source constraint ID")?;
            ensure!(ids.insert(id), "duplicate native constraint");
            let row = only(rows.iter().copied().filter(|r| r["native_ref"] == id))
                .context("unresolved source constraint")?;
            let r = &row["relation"];
            let kind = r["kind"].as_str().context("invalid relation")?;
            if table == "design_dimension_annotation_frames" {
                ensure!(matches!(kind, "distance" | "radial"), "missing dimension");
                dimensions += 1;
                continue;
            }
            let v = &r["value"];
            let a = *n
                .records
                .get(target(&v["a"])?)
                .context("missing first member")?;
            let (state, expected) = match kind {
                "horizontal" => (64, vec![a]),
                "vertical" => (128, vec![a]),
                "coincident" => {
                    let b = *n
                        .records
                        .get(target(&v["b"])?)
                        .context("missing second member")?;
                    ensure!(a != b, "degenerate coincidence");
                    (1, vec![a, b])
                }
                _ => bail!("unsupported free sketch relation"),
            };
            ensure!(
                source["owner_entity_id"] == scope["entity_id"]
                    && source["state"] == state
                    && source["unknown_constraint_bits"] == 0
                    && source["pattern"].is_null()
                    && source["auxiliary_references"]
                        .as_array()
                        .is_some_and(Vec::is_empty)
                    && source["constraint_kinds"]
                        .as_array()
                        .is_some_and(|v| v.len() == 1 && v[0] == kind)
                    && native_members(&source["members"], &expected)
                    && native_members(&source["return_members"], &expected),
                "native constraint members disagree"
            );
        }
    }
    let owners = n.tables["design_parameter_owners"]
        .as_array()
        .context("missing native parameter ownership")?;
    ensure!(
        ids.len() == rows.len()
            && dimensions
                == owners
                    .iter()
                    .filter(|p| local(p) && p["scope_record_index"] == scope["record_index"])
                    .count(),
        "incomplete native constraints"
    );
    // The unreferenced sketch origin may be present only as an isolated
    // point. No extra sketch geometry may participate in the support graph.
    let mut missing = n.records.values().copied().collect::<BTreeSet<_>>();
    let mut origin = false;
    for table in ["sketch_points", "sketch_curve_identities"] {
        for source in n.tables[table]
            .as_array()
            .context("missing native geometry")?
            .iter()
            .filter(|s| local(s) && s["owner_reference"] == n.owner)
        {
            let index = source["record_index"]
                .as_u64()
                .context("invalid geometry record")?;
            if missing.remove(&index) {
                continue;
            }
            ensure!(
                table == "sketch_points"
                    && !origin
                    && source["closure"]["state"] == 0
                    && source["companion"]["incident_curves"]
                        .as_array()
                        .is_some_and(Vec::is_empty)
                    && uv(&source["coordinates"]).is_some_and(|p| same(p, [0., 0.])),
                "unaccounted sketch geometry"
            );
            origin = true;
        }
    }
    ensure!(missing.is_empty(), "missing native geometry records");
    Ok(())
}

pub(super) fn datum(
    d: &Value,
    n: &Native<'_>,
    scope: &Value,
    rows: &[&Value],
    rect: &Rect<'_>,
    spans: [&Value; 2],
) -> Result<Endpoint> {
    ensure!(
        scope["product_owner"]["kind"] == "document",
        "unsupported free component sketch"
    );
    check_relations(n, scope, rows)?;
    let mut shared = rect.points.into_iter().collect::<BTreeSet<_>>();
    for span in spans {
        let value = &span["relation"]["value"];
        let a = target(&value["a"])?;
        let b = target(&value["b"])?;
        shared.retain(|&p| p == a || p == b);
    }
    let id = only(shared.into_iter()).context("no unique common dimension endpoint")?;
    let corner = rect
        .points
        .iter()
        .position(|&p| p == id)
        .context("missing dimension endpoint")?;
    let point = row(d, "sketch_entities", id).context("ambiguous endpoint entity")?;
    let position_mm =
        uv(&point["definition"]["value"]["value"]).context("unknown endpoint position")?;
    ensure!(
        same(position_mm, rect.corners[corner]),
        "conflicting common endpoint"
    );
    Ok(Endpoint {
        corner,
        entity_id: id.to_owned(),
        position_mm,
    })
}
