//! An evaluated stock-cap witness for one projected, concentric recess.
//! Fusion's projection record names its source, but the decoded reference
//! has no resolved face. Only admit a complete copy of the sole forward
//! boundary of a proven single-body stock or intermediate tab. The face ID below
//! identifies that evaluated boundary, never a persistent Fusion selection.
use super::{Dimensions, RoundedProof, close, lift, native::Proof as NativeProof, row};
use anyhow::{Context, Result, ensure};
use cadmpeg_ir::CadIr;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Proof {
    pub sketch_id: String,
    pub sketch_feature_id: String,
    pub feature_id: String,
    pub feature: String,
    pub body_id: String,
    pub outer_ids: [String; 4],
    pub circle_id: String,
    pub input_evaluation_id: String,
    pub output_evaluation_id: String,
    pub support_face_id: String,
    pub source_reference: i64,
    pub derivation_record: i64,
    pub projected_records: [i64; 4],
    pub diameter_parameter_id: String,
    pub diameter_key: String,
    pub diameter_mm: f64,
    pub cut_parameter_id: String,
    pub cut_key: String,
    /// Positive magnitude. The source is a negative AlongDistance.
    pub cut_mm: f64,
    pub support_limitation: String,
}

fn list(v: &Value) -> Result<&[Value]> {
    Ok(v.as_array().context("missing Fusion list")?)
}
fn one(v: &Value) -> Result<&Value> {
    let [a] = list(v)? else {
        anyhow::bail!("expected one selection")
    };
    Ok(a)
}
fn id(v: &Value) -> Result<&str> {
    v.as_str()
        .filter(|s| !s.is_empty())
        .context("missing Fusion identity")
}
fn index(v: &Value) -> Result<i64> {
    v.as_i64()
        .filter(|n| *n > 0)
        .context("missing Fusion index")
}
fn number(v: &Value) -> Result<f64> {
    v.as_f64()
        .filter(|x| x.is_finite())
        .context("missing measurement")
}
fn find<'a>(v: &'a Value, field: &str, value: &Value) -> Result<&'a Value> {
    let mut it = list(v)?.iter().filter(|r| r[field] == *value);
    let next = it.next().context("missing Fusion link")?;
    ensure!(it.next().is_none(), "ambiguous Fusion link");
    Ok(next)
}
fn native<'a>(n: &'a Value, key: &str, obj: &Value) -> Result<&'a Value> {
    row(n, key, id(&obj["native_ref"])?)
}
fn select(v: &Value) -> Result<&Value> {
    ensure!(
        v["at"]["kind"] == "input" && v["picks"]["kind"] == "named",
        "selection is not in input state"
    );
    one(&v["picks"]["value"])
}
fn pick_id(sel: &Value) -> Result<i64> {
    let n = &sel["native"];
    ensure!(
        sel["target"]["kind"] == "native"
            && n["codec"] == "f3d"
            && n["value"]["kind"] == "integers",
        "missing native pick"
    );
    index(one(&n["value"]["value"])?)
}

fn after<'a>(d: &'a Value, owner: &str, scope: &str) -> Result<&'a str> {
    let target =
        json!({"kind":"state","value":{"kind":"after","value":{"kind":"feature","value":owner}}});
    let e = find(&d["evaluations"], "of", &target)?;
    ensure!(
        e["scope"] == scope
            && e["configuration"].is_null()
            && e["status"] == "current"
            && e["content"].is_object(),
        "missing current evaluation"
    );
    id(&e["id"])
}

fn frame_check(
    d: &Value,
    n: &Value,
    stock: &RoundedProof,
    sk: &Value,
    owner: &Value,
) -> Result<()> {
    let first = lift::frame(row(d, "sketches", &stock.sketch_id)?)?;
    let second = lift::frame(sk)?;
    let placement = native(n, "design_sketch_placements", sk)?;
    let m = &placement["transform"];
    ensure!(
        placement["entity_id"] == owner["entity_id"]
            && placement["scope_record_index"] == owner["record_index"]
            && second.x_axis == first.x_axis
            && second.y_axis == first.y_axis
            && second.normal == first.normal
            && m[3] == json!([0., 0., 0., 1.])
            && sk["plane"]["after"] == json!([])
            && sk["plane"]["inputs"]
                == json!([{"reference":{"kind":"picks","value":{"at":{"kind":"input"},"picks":{"kind":"unread"}}}}]),
        "unsupported sketch frame or external reference"
    );
    for i in 0..3 {
        ensure!(
            close(first.origin_mm[i], stock.sketch_origin_mm[i])
                && close(
                    second.origin_mm[i],
                    first.origin_mm[i] + first.normal[i] * stock.nominal_depth_mm
                )
                && close(number(&m[i][3])? * 10., second.origin_mm[i])
                && close(number(&m[i][0])?, second.x_axis[i])
                && close(number(&m[i][1])?, second.y_axis[i])
                && close(number(&m[i][2])?, second.normal[i]),
            "projection differs from stock end frame"
        );
    }
    Ok(())
}

// The design edge ID must be the curve's original native operand. A cached
// circle of the same radius from a different sketch cannot stand in for it.
fn uv(v: &Value, p: [f64; 2]) -> Result<bool> {
    Ok(close(number(&v["u"])?, p[0]) && close(number(&v["v"])?, p[1]))
}
fn xy(v: &Value, p: [f64; 2]) -> Result<bool> {
    Ok(close(number(&v["x"])?, p[0])
        && close(number(&v["y"])?, p[1])
        && close(number(&v["z"])?, 0.))
}
fn circle(s: &Value, g: &Value, center: [f64; 2], r: f64, half: bool) -> Result<()> {
    let v = &s["value"];
    let (direction, end) = if half {
        (json!({"x":0.,"y":-1.,"z":0.}), PI)
    } else {
        (json!({"x":1.,"y":0.,"z":0.}), TAU)
    };
    ensure!(
        g["kind"] == "arc"
            && g["normal"] == json!({"x":0.,"y":0.,"z":1.})
            && g["reference_direction"] == direction
            && xy(&g["center"], center)?
            && uv(&v["center"], center)?
            && close(number(&g["radius"])?, r)
            && close(number(&v["radius"])?, r)
            && close(number(&g["start_angle"])?, 0.)
            && close(number(&g["end_angle"])?, end)
            && if half {
                s["kind"] == "arc"
                    && close(number(&v["start"])?, -FRAC_PI_2)
                    && close(number(&v["end"])?, FRAC_PI_2)
            } else {
                s["kind"] == "circle"
            },
        "inconsistent projected arc or concentric circle"
    );
    Ok(())
}

pub(super) fn measurement<'a>(
    d: &'a Value,
    n: &'a Value,
    key: &str,
    owner: &Value,
    role: &str,
) -> Result<(&'a str, f64, i64)> {
    let p = row(d, "parameters", key)?;
    let raw = native(n, "design_parameters", p)?;
    let scope = native(n, "design_parameter_scopes", owner)?;
    let link = find(
        &n["design_parameter_owners"],
        "parameter_record_index",
        &raw["record_index"],
    )?;
    let ref_id = index(&link["record_index"])?;
    let def = &p["definition"];
    let expr = &def["value"]["value"];
    let unit = if role == "TaperAngle" { "deg" } else { "mm" };
    let val = id(&expr["text"])?
        .strip_suffix(&format!("[{unit}]"))
        .context("expected literal expression")?
        .parse::<f64>()?;
    let raw_val = id(&raw["expression"])?
        .strip_suffix(unit)
        .context("missing source unit")?
        .trim()
        .parse::<f64>()?;
    let name = id(&p["name"])?;
    ensure!(
        p["owner"] == json!({"kind":"feature","value":owner["id"]})
            && p["scope"] == one(&d["scopes"])?["definition"]
            && def["kind"] == "expression"
            && def["value"]["kind"] == "neutral"
            && list(&expr["refs"])?.is_empty()
            && list(&expr["measures"])?.is_empty()
            && p["value"]["kind"] == "number"
            && close(number(&p["value"]["value"])?, val)
            && p["unit"] == json!([{"symbol":unit,"power":1}])
            && p["source_settings"]["f3d:role"]["value"]["value"] == role
            && raw["name"] == name
            && raw["unit"] == unit
            && raw["source_kind"] == role
            && close(raw_val, val)
            && raw["owner_record_index"] == ref_id
            && link["scope_record_index"] == scope["record_index"]
            && list(&scope["reference_members"])?.contains(&link["record_index"])
            && [raw, link].iter().all(|r| r["evaluated_value"]
                .as_f64()
                .is_some_and(|x| close(10. * x, val))),
        "unverified parameter ownership or cached value"
    );
    Ok((name, val, ref_id))
}

fn constraints<'a>(
    d: &'a Value,
    n: &'a Value,
    sketch: &Value,
    sk_feature: &Value,
    arc: &Value,
    hole: &Value,
) -> Result<(&'a str, &'a str, f64)> {
    let rows = list(&d["sketch_constraints"])?
        .iter()
        .filter(|r| r["sketch"] == sketch["id"])
        .collect::<Vec<_>>();
    let [a, b] = rows.as_slice() else {
        anyhow::bail!("unexpected projected sketch constraint count")
    };
    let (dim, same) = if a["relation"]["kind"] == "radial" {
        (*a, *b)
    } else {
        (*b, *a)
    };
    let diam = &dim["relation"]["value"];
    let pair = &same["relation"]["value"];
    let key = id(&diam["value"]["value"])?;
    let (name, value, owner) = measurement(d, n, key, sk_feature, "Diameter Dimension-2")?;
    let anno = native(n, "design_dimension_annotation_frames", dim)?;
    let relation = native(n, "sketch_relations", same)?;
    let curved = native(n, "sketch_curve_identities", arc)?;
    let round = native(n, "sketch_curve_identities", hole)?;
    let oid = &round["owner_reference"];
    ensure!(
        dim["relation"]["kind"] == "radial"
            && diam["of"] == hole["id"]
            && diam["measure"] == "diameter"
            && diam["value"]["kind"] == "parameter"
            && same["relation"]["kind"] == "concentric"
            && pair["a"] == json!({"kind":"entity","value":hole["id"]})
            && pair["b"] == json!({"kind":"entity","value":arc["id"]})
            && relation["constraint_kinds"] == json!(["concentric"])
            && relation["owner_reference"] == *oid
            && relation["members"] == json!([curved["record_index"], round["record_index"]])
            && anno["owner_reference"] == *oid
            && anno["governing_owner_record_index"] == owner
            && one(&anno["return_members"])? == &round["record_index"]
            && list(&anno["operands"])?.len() == 2
            && anno["operands"][0]["geometry_record_index"] == 0
            && anno["operands"][1]["geometry_record_index"] == round["record_index"],
        "unlinked native diameter or center"
    );
    Ok((key, name, value))
}

struct Boundary {
    source: i64,
    derivation: i64,
    records: [i64; 4],
}

fn boundary(
    d: &Value,
    n: &Value,
    (stock, input): (&RoundedProof, &NativeProof),
    (sk, sketch_scope): (&Value, &Value),
    profile: &Value,
    selected: &Value,
    diameter: f64,
) -> Result<Boundary> {
    let sketch = id(&sk["id"])?;
    let scope = &sketch_scope["record_index"];
    let entity = &sketch_scope["entity_id"];
    let suffix = &sketch_scope["entity_suffix"];
    let header = find(&n["design_entity_headers"], "entity_id", entity)?;
    let der = find(&n["sketch_derivations"], "sketch_reference", scope)?;
    let source = index(&der["source_reference"])?;
    let derivation = index(&der["record_index"])?;
    let records: [i64; 4] = serde_json::from_value(der["results"].clone())?;
    let members = list(&sketch_scope["reference_members"])?;
    let raw = &profile["region_selection"]["regions"];
    let [outer, hole] = list(raw)? else {
        anyhow::bail!("expected one outer and one circular hole")
    };
    let ids = list(&outer["members"])?;
    ensure!(
        der["kind"] == 1
            && der["projected"] == true
            && source != derivation
            && members.contains(&der["source_reference"])
            && members.contains(&der["record_index"])
            && find(
                &n["design_record_headers"],
                "record_index",
                &der["source_reference"]
            )
            .is_ok()
            && profile["entity_id"] == *entity
            && profile["entity_suffix"] == *suffix
            && header["module"] == "MSketch"
            && outer["hole"].is_null()
            && hole["hole"] == true
            && ids.len() == 4,
        "incomplete projection lineage"
    );
    let [sw, se, ne, nw] = stock.ring.corners;
    let [a, r, b, c] = input.radii_mm;
    let center = [se[0] - r, sw[1] + r];
    ensure!(
        a == 0.
            && c == 0.
            && close(b, r)
            && close(ne[1] - se[1], 2. * r)
            && center[0] > sw[0]
            && diameter > 1e-6
            && diameter * 0.5 + super::EPS < r
            && diameter * 0.5 + super::EPS < center[0] - sw[0],
        "stock is not a single D-end or shoulder circle would break through"
    );
    let vertices = [[center[0], sw[1]], [center[0], nw[1]], nw, sw];
    let curve_selections = list(&selected["outer"])?;
    let circ = one(one(&selected["holes"])?)?;
    let mut seen = std::collections::BTreeSet::new();
    for (i, edge) in curve_selections.iter().chain([circ]).enumerate() {
        let e = row(d, "sketch_entities", id(&edge["entity"])?)?;
        let raw = native(n, "sketch_curve_identities", e)?;
        let pid = index(&raw["primary_id"])?;
        let rec = index(&raw["record_index"])?;
        let g = &raw["geometry"];
        ensure!(
            e["sketch"] == sketch
                && e["construction"] == false
                && raw["construction"] == false
                && raw["owner_reference"] == *suffix
                && raw["secondary_id"] == 0
                && seen.insert(pid)
                && list(&header["member_indices"])?.contains(&raw["record_index"]),
            "missing native profile curve"
        );
        let pick = if i == 4 {
            one(&hole["members"])?
        } else {
            find(&outer["members"], "curve_primary_id", &raw["primary_id"])?
        };
        ensure!(
            pick["kind"] == 3
                && pick["curve_primary_id"] == pid
                && pick["incidence_words"]
                    == if i == 4 {
                        json!([0, 0, 0, 1, 1, 1, 0, 0])
                    } else {
                        json!([0, 0, 0, 0, 1, 1, 0, 0])
                    },
            "partial or unrelated profile member"
        );
        let def = &e["definition"];
        if i == 4 {
            ensure!(def["kind"] == "free", "expected independent circle");
            circle(&def["value"], g, center, diameter / 2., false)?;
            continue;
        }
        let form = &def["value"]["form"];
        let derived = &form["value"];
        let src = select(&derived["source"])?;
        ensure!(
            rec == records[i]
                && def["kind"] == "defined"
                && form["kind"] == "derived"
                && derived["mode"]["kind"] == "project"
                && derived["piece"] == i
                && pick_id(src)? == source
                && src["resolved"].is_null(),
            "missing unique source projection"
        );
        let solved = &def["value"]["solved"];
        if i == 0 {
            circle(solved, g, center, r, true)?;
        } else {
            let (p, q) = (vertices[i], vertices[(i + 1) % 4]);
            ensure!(
                solved["kind"] == "line"
                    && g["kind"] == "line"
                    && uv(&solved["value"]["start"], p)?
                    && uv(&solved["value"]["end"], q)?
                    && xy(&g["start"], p)?
                    && xy(&g["end"], q)?,
                "projected line disagrees with complete stock cap"
            );
        }
    }
    Ok(Boundary {
        source,
        derivation,
        records,
    })
}

fn body_check(
    n: &Value,
    input: &NativeProof,
    first: &Value,
    op: &Value,
    sweep: &Value,
) -> Result<()> {
    let target = &sweep["output"]["boolean"];
    let selected = select(&target["targets"])?;
    let num = pick_id(selected)?;
    let recipe = find(
        &n["design_body_recipe_operands"],
        "scope_record_index",
        &op["record_index"],
    )?;
    let slots = list(&recipe["resolved_body_face_slots"])?;
    let body = &input.body_id;
    let state = index(&first["history_state_id"])?;
    let prologue = &op["extrude_prologue"];
    ensure!(
        target["kind"] == "apply"
            && target["op"]["kind"] == "cut"
            && target["targets"]["kind"] == "selected"
            && one(&selected["resolved"])? == &json!({"kind":"body","value":body})
            && recipe["record_index"] == num
            && list(&op["reference_members"])?.contains(&recipe["record_index"])
            && recipe["resolved_body_state_id"] == state
            && op["previous_history_state_id"] == state
            && index(&op["history_state_id"])? != state
            && one(&first["output_bodies"])? == body
            && one(&op["output_bodies"])? == body
            && *body == format!("f3d:brep:entity#{}", index(&recipe["resolved_body_slot"])?)
            && slots.len() == 6
            && slots
                .iter()
                .map(index)
                .collect::<Result<std::collections::BTreeSet<_>>>()?
                .len()
                == 6
            && input
                .end_face_ids
                .iter()
                .all(|f| slots.iter().any(|s| f == &format!("f3d:brep:entity#{s}")))
            && prologue["operation"] == "cut"
            && prologue["solid_operation"] == true
            && prologue["extent"] == "one_sided_distance"
            && prologue["start"] == "profile_plane"
            && prologue["direction_reversed"] == false
            && sweep["output"]["body"]["kind"] == "solid"
            && sweep["origin"]["kind"] == "profile_plane"
            && sweep["direction"]
                == json!({"kind":"profile_normal","reversed":{"kind":"literal","value":true}})
            && sweep["span"]["kind"] == "between"
            && sweep["span"]["start"]["kind"] == "at_origin"
            && sweep["span"]["end"]["kind"] == "amount"
            && sweep["span"]["end"]["value"]["kind"] == "negated"
            && ["draft", "fit", "outside", "sheet_cut", "loops"]
                .iter()
                .all(|k| sweep[k].is_null())
            && sweep["native_options"] == json!({})
            && sweep["source_settings"] == json!({}),
        "unsupported shoulder or different input body"
    );
    Ok(())
}

pub(super) fn capture(
    ir: &CadIr,
    d: &Value,
    stock: &RoundedProof,
    checkpoint: Option<&NativeProof>,
) -> Result<Proof> {
    read(d, &native_tables(ir)?, stock, checkpoint)
}

fn native_tables(ir: &CadIr) -> Result<Value> {
    let ns = ir
        .native
        .namespace("f3d")
        .context("missing Fusion namespace")?;
    let mut tables = serde_json::Map::new();
    for key in [
        "design_parameter_scopes",
        "design_parameter_owners",
        "design_parameters",
        "design_dimension_annotation_frames",
        "design_body_recipe_operands",
        "design_entity_headers",
        "design_record_headers",
        "design_sketch_placements",
        "sketch_derivations",
        "sketch_curve_identities",
        "sketch_relations",
    ] {
        tables.insert(key.into(), Value::Array(ns.arena_as::<Value>(key)?));
    }
    Ok(Value::Object(tables))
}

struct Pair<'a> {
    def: &'a Value,
    sketch: &'a Value,
    cut: &'a Value,
    sweep: &'a Value,
    sketch_scope: &'a Value,
    cut_scope: &'a Value,
}

// Bind a sketch/cut pair both to its own scope and to the preceding
// evaluation. A body or face number can survive several history states.
fn linked_pair<'a>(
    d: &'a Value,
    n: &'a Value,
    stock: &RoundedProof,
    input: &NativeProof,
    first: &Value,
    members: &[Value],
) -> Result<Pair<'a>> {
    let [a, b] = members else {
        anyhow::bail!("expected sketch and cut")
    };
    let owner = id(&a["value"])?;
    let feature = id(&b["value"])?;
    let def = row(d, "features", owner)?;
    let cut = row(d, "features", feature)?;
    let sk = id(&def["definition"]["operation"]["value"])?;
    let sketch = row(d, "sketches", sk)?;
    let sweep = &cut["definition"]["operation"]["value"];
    ensure!(
        def["definition"]["operation"]["kind"] == "sketch"
            && sketch["owner"] == owner
            && cut["definition"]["operation"]["kind"] == "extrude"
            && [def, cut].iter().all(|r| r["suppressed"]
                == json!({"kind":"literal","value":false})
                && r["component"] == first["component"]
                && r["placement"].is_null()
                && r["unstated"].is_null()),
        "requires an active linked sketch and cut"
    );
    let native_scope = |r: &Value| native(n, "design_parameter_scopes", r);
    let s = native_scope(def)?;
    let c = native_scope(cut)?;
    for scope in [s, c] {
        let t = &scope["tail_flags"];
        ensure!(
            t["rolled_back"] == false
                && t["no_result"] == false
                && t["unevaluated"] == false
                && t["suppression"] == json!([false, false]),
            "inactive native operation"
        );
    }
    frame_check(d, n, stock, sketch, s)?;
    body_check(n, input, native_scope(first)?, c, sweep)?;
    let profile = &c["extrude_profile"];
    let ordinal = usize::try_from(
        profile["scope_reference_ordinal"]
            .as_u64()
            .context("missing profile ordinal")?,
    )?;
    ensure!(
        s["kind"] == "Sketch"
            && c["kind"] == "Extrude"
            && profile["entity_id"] == s["entity_id"]
            && profile["entity_suffix"] == s["entity_suffix"]
            && list(&c["reference_members"])?.get(ordinal) == Some(&profile["record_index"]),
        "cut lost its original sketch reference"
    );
    Ok(Pair {
        def,
        sketch,
        cut,
        sweep,
        sketch_scope: s,
        cut_scope: c,
    })
}

fn amount<'a>(d: &'a Value, n: &'a Value, pair: &Pair<'a>) -> Result<(&'a str, &'a str, f64)> {
    let sweep = pair.sweep;
    let key = id(&sweep["span"]["end"]["value"]["value"])?;
    let (name, signed, distance_owner) = measurement(d, n, key, pair.cut, "AlongDistance")?;
    let owned = list(&d["parameters"])?
        .iter()
        .filter(|r| r["owner"]["value"] == pair.cut["id"])
        .collect::<Vec<_>>();
    let tap = owned
        .iter()
        .find(|r| r["id"] != key)
        .context("missing taper")?;
    let (_, taper, taper_owner) = measurement(d, n, id(&tap["id"])?, pair.cut, "TaperAngle")?;
    let fixed = &pair.cut_scope["fixed_extrude_parameters"];
    let dist = &fixed["along_distance"];
    ensure!(
        owned.len() == 2
            && taper == 0.
            && signed < -1e-6
            && dist["carrier"] == "fixed_scalar"
            && dist["scalar"]["record_index"] == distance_owner
            && close(number(&dist["scalar"]["value"])? * 10., signed)
            && fixed["taper_angle"]["record_index"] == taper_owner
            && number(&fixed["taper_angle"]["value"])? == 0.,
        "nonliteral, tapered or nonnegative cut"
    );
    Ok((key, name, -signed))
}

// An unresolved native pick still has an owning sketch and a profile
// record. Verify origin only. Do not interpret split intervals as complete
// curves or synthesize a tab from their coordinates.
fn through_profile(n: &Value, pair: &Pair<'_>) -> Result<()> {
    let selected = select(&pair.sweep["profile"])?;
    let raw = &pair.cut_scope["extrude_profile"];
    ensure!(
        selected["target"]["value"]["within"] == json!({"kind":"sketch","value":pair.sketch["id"]})
            && pick_id(selected)? == index(&raw["record_index"])?,
        "through-cut lost its native profile"
    );
    if raw["region_selection"].is_null() {
        return Ok(());
    }
    let header = find(&n["design_entity_headers"], "entity_id", &raw["entity_id"])?;
    let ids = list(&header["member_indices"])?;
    let mut owned = std::collections::BTreeSet::new();
    for curve in list(&n["sketch_curve_identities"])?
        .iter()
        .filter(|v| v["owner_reference"] == raw["entity_suffix"] && v["construction"] == false)
    {
        ensure!(
            curve["secondary_id"] == 0
                && ids.contains(&curve["record_index"])
                && owned.insert(index(&curve["primary_id"])?),
            "ambiguous through-cut curve owner"
        );
    }
    let regions = list(&raw["region_selection"]["regions"])?;
    ensure!(!regions.is_empty(), "empty through-cut selection");
    for region in regions {
        let members = list(&region["members"])?;
        ensure!(!members.is_empty(), "empty through-cut loop");
        for m in members {
            ensure!(
                m["kind"] == 3 && owned.contains(&index(&m["curve_primary_id"])?),
                "through-cut referenced a different sketch"
            );
        }
    }
    Ok(())
}

fn read(
    d: &Value,
    n: &Value,
    stock: &RoundedProof,
    checkpoint: Option<&NativeProof>,
) -> Result<Proof> {
    let scope = id(&one(&d["scopes"])?["definition"])?;
    let timeline = one(&d["containers"])?;
    let graph = &timeline["value"];
    let members = list(&graph["members"])?;
    let start = if checkpoint.is_some() { 4 } else { 2 };
    ensure!(
        stock.native.omitted_occurrences.is_empty()
            && timeline["kind"] == "ordered"
            && graph["kind"] == "timeline"
            && graph["rollback"]["kind"] == "end"
            && members.len() >= start + 2
            && members[..start + 2].iter().all(|m| m["kind"] == "feature")
            && members[0]["value"] == stock.sketch_feature_id
            && members[1]["value"] == stock.feature_id
            && after(d, &stock.feature_id, scope)? == stock.native.evaluation_id,
        "not the immediate continuation of the verified stock"
    );
    let first = row(d, "features", &stock.feature_id)?;
    let (input, prior) = if let Some(tab) = checkpoint {
        // The intermediate outline is certified independently by the full
        // shell validator. Only verify where its raw profile came from here.
        // Its split regions do not authorize editing that sketch.
        let bridge = linked_pair(d, n, stock, &stock.native, first, &members[2..4])?;
        through_profile(n, &bridge)?;
        let (_, _, depth) = amount(d, n, &bridge)?;
        ensure!(
            matches!(stock.dimensions, Dimensions::Sharp(_))
                && stock.native.radii_mm == [0.; 4]
                && depth > stock.nominal_depth_mm + super::EPS
                && after(d, id(&bridge.cut["id"])?, scope)? == tab.evaluation_id
                && tab.evaluation_id != stock.native.evaluation_id
                && tab.body_id == stock.native.body_id
                && tab.omitted_occurrences.is_empty()
                && tab
                    .bounds_mm
                    .iter()
                    .flatten()
                    .zip(stock.native.bounds_mm.iter().flatten())
                    .all(|(a, b)| close(*a, *b)),
            "unverified intermediate tab or through-cut input"
        );
        (tab, bridge.cut)
    } else {
        ensure!(
            matches!(stock.dimensions, Dimensions::Tab(_)),
            "requires the original tab or a verified checkpoint"
        );
        (&stock.native, first)
    };
    let pair = linked_pair(d, n, stock, input, prior, &members[start..start + 2])?;
    let Pair {
        def,
        sketch,
        cut,
        sweep,
        sketch_scope: s,
        cut_scope: c,
    } = pair;
    let owner = id(&def["id"])?;
    let feature = id(&cut["id"])?;
    let sk = id(&sketch["id"])?;
    let target = &select(&sweep["profile"])?["target"];
    let region = &target["value"]["region"];
    let selected = one(&c["profile_regions"])?;
    let raw = &c["extrude_profile"];
    ensure!(
        target["kind"] == "sketch_region"
            && target["value"]["sketch"] == sk
            && selected["selected"]["sketch"] == sk
            && one(&selected["selected"]["regions"])? == region
            && selected["record_index"] == raw["record_index"]
            && list(&c["reference_members"])?.contains(&raw["record_index"]),
        "cut profile detached from sketch"
    );
    let outer_ids: [String; 4] = list(&region["outer"])?
        .iter()
        .map(|e| Ok(id(&e["entity"])?.to_owned()))
        .collect::<Result<Vec<_>>>()?
        .try_into()
        .map_err(|_| anyhow::anyhow!("expected four projections"))?;
    let circle_id = id(&one(one(&region["holes"])?)?["entity"])?;
    let arc = row(d, "sketch_entities", &outer_ids[0])?;
    let hole = row(d, "sketch_entities", circle_id)?;
    let (diameter_parameter_id, diameter_key, diameter_mm) =
        constraints(d, n, sketch, def, arc, hole)?;
    let witness = boundary(d, n, (stock, input), (sketch, s), raw, region, diameter_mm)?;
    let (cut_parameter_id, cut_key, cut_mm) = amount(d, n, &pair)?;
    ensure!(
        list(&d["parameters"])?
            .iter()
            .filter(|p| p["owner"]["value"] == owner)
            .count()
            == 1
            && cut_mm + super::EPS < stock.nominal_depth_mm,
        "unexpected sketch driver or through cut"
    );
    Ok(Proof {
        sketch_id: sk.into(),
        sketch_feature_id: owner.into(),
        feature_id: feature.into(),
        feature: id(&cut["name"])?.into(),
        body_id: input.body_id.clone(),
        outer_ids,
        circle_id: circle_id.into(),
        input_evaluation_id: input.evaluation_id.clone(),
        output_evaluation_id: after(d, feature, scope)?.into(),
        support_face_id: input.end_face_ids[1].clone(),
        source_reference: witness.source,
        derivation_record: witness.derivation,
        projected_records: witness.records,
        diameter_parameter_id: diameter_parameter_id.into(),
        diameter_key: diameter_key.into(),
        diameter_mm,
        cut_parameter_id: cut_parameter_id.into(),
        cut_key: cut_key.into(),
        cut_mm,
        support_limitation: concat!(
            "The complete projected boundary matches the unique forward stock end at this ",
            "evaluation. The native source reference has no decoded face identity."
        )
        .into(),
    })
}

// Replay the released source and remove one link at a time. Use native IDs
// from the admitted proof so these checks survive changes to record order.
#[cfg(test)]
pub(super) fn reject_mutations(
    ir: &CadIr,
    d: &Value,
    stock: &RoundedProof,
    checkpoint: Option<&NativeProof>,
) -> Result<()> {
    fn pos(rows: &Value, field: &str, target: &Value) -> Result<usize> {
        list(rows)?
            .iter()
            .position(|v| v[field] == *target)
            .context("missing mutation target")
    }
    let mut n = native_tables(ir)?;
    let mut d = d.clone();
    let p = read(&d, &n, stock, checkpoint)?;
    let sketch = pos(&d["sketches"], "id", &json!(p.sketch_id))?;
    let find_scope = |key: &str| -> Result<usize> {
        pos(
            &n["design_parameter_scopes"],
            "id",
            &row(&d, "features", key)?["native_ref"],
        )
    };
    let owner = find_scope(&p.sketch_feature_id)?;
    let cut = find_scope(&p.feature_id)?;
    let through = if checkpoint.is_some() {
        Some(find_scope(id(
            &d["containers"][0]["value"]["members"][3]["value"]
        )?)?)
    } else {
        None
    };
    let op = &n["design_parameter_scopes"][cut];
    let output_state = op["history_state_id"].clone();
    let recipe = pos(
        &n["design_body_recipe_operands"],
        "scope_record_index",
        &op["record_index"],
    )?;
    let derivation = pos(
        &n["sketch_derivations"],
        "record_index",
        &json!(p.derivation_record),
    )?;
    let constraint = |kind: &str| -> Result<usize> {
        list(&d["sketch_constraints"])?
            .iter()
            .position(|r| r["sketch"] == p.sketch_id && r["relation"]["kind"] == kind)
            .context("missing sketch constraint")
    };
    let center = constraint("concentric")?;
    let diameter = constraint("radial")?;
    let annotation = pos(
        &n["design_dimension_annotation_frames"],
        "id",
        &d["sketch_constraints"][diameter]["native_ref"],
    )?;
    let mut sources = n["design_parameter_scopes"][owner]["reference_members"].clone();
    sources
        .as_array_mut()
        .context("missing references")?
        .retain(|r| r != p.source_reference);
    let moved = number(&d["sketches"][sketch]["plane"]["resolved"]["origin"]["x"])? + 1.;
    macro_rules! reject {
        ($place:expr,$replacement:expr) => {{
            let old = std::mem::replace(&mut $place, $replacement);
            let result = read(&d, &n, stock, checkpoint);
            $place = old;
            ensure!(
                result.is_err(),
                "accepted broken reference {}",
                stringify!($place)
            );
        }};
    }
    reject!(
        n["design_parameter_scopes"][owner]["reference_members"],
        sources
    );
    reject!(
        n["sketch_derivations"][derivation]["results"][0],
        json!(p.projected_records[1])
    );
    reject!(
        d["sketches"][sketch]["plane"]["resolved"]["origin"]["x"],
        json!(moved)
    );
    reject!(d["sketch_constraints"][center]["relation"], Value::Null);
    reject!(
        n["design_dimension_annotation_frames"][annotation]["operands"][1]["geometry_record_index"],
        json!(p.projected_records[0])
    );
    reject!(
        n["design_body_recipe_operands"][recipe]["resolved_body_state_id"],
        output_state
    );
    reject!(
        n["design_parameter_scopes"][cut]["extrude_profile"]["region_selection"]["regions"][1]["members"],
        json!([])
    );
    reject!(
        n["design_parameter_scopes"][cut]["tail_flags"]["rolled_back"],
        json!(true)
    );
    if let (Some(tab), Some(i)) = (checkpoint, through) {
        ensure!(
            read(&d, &n, stock, None).is_err() && read(&d, &n, stock, Some(&stock.native)).is_err(),
            "accepted missing or substituted historical tab"
        );
        let mut stale = tab.clone();
        stale.evaluation_id.clone_from(&stock.native.evaluation_id);
        ensure!(
            read(&d, &n, stock, Some(&stale)).is_err(),
            "accepted a stale input evaluation"
        );
        let mut sharp = tab.clone();
        sharp.radii_mm = [0.; 4];
        ensure!(
            read(&d, &n, stock, Some(&sharp)).is_err(),
            "reused the original rectangular projection"
        );
        let mut moved = tab.clone();
        moved.bounds_mm[1][0] += 1.;
        ensure!(
            read(&d, &n, stock, Some(&moved)).is_err(),
            "accepted a different intermediate envelope"
        );
        reject!(
            n["design_parameter_scopes"][i]["previous_history_state_id"],
            Value::Null
        );
        reject!(
            n["design_parameter_scopes"][i]["extrude_profile"]["entity_id"],
            Value::Null
        );
        reject!(
            n["design_parameter_scopes"][i]["extrude_profile"]["record_index"],
            Value::Null
        );
        if !n["design_parameter_scopes"][i]["extrude_profile"]["region_selection"].is_null() {
            reject!(
                n["design_parameter_scopes"][i]["extrude_profile"]["region_selection"]["regions"]
                    [0]["members"][0]["curve_primary_id"],
                Value::Null
            );
        }
        reject!(
            n["design_parameter_scopes"][i]["history_state_id"],
            Value::Null
        );
        reject!(
            n["design_parameter_scopes"][i]["fixed_extrude_parameters"]["along_distance"]["scalar"]
                ["value"],
            json!(0.0)
        );
    }
    read(&d, &n, stock, checkpoint)?;
    Ok(())
}
