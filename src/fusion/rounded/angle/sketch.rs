//! A trimmed constant-thickness angle. The only moving sketch entities are the
//! two transverse caps and their construction-line endpoints. The recipient
//! holds the solved rails and bend fixed, including the unpinned span datum.
use anyhow::{Context, Result};
use cadmpeg_ir::CadIr;
use serde::{Deserialize, Serialize};
use serde_json::{Value as V, json};
use std::collections::{BTreeMap as Map, BTreeSet as Set};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Proof {
    pub(super) leg_x_key: String,
    pub(super) leg_y_key: String,
    pub(super) leg_x_id: String,
    pub(super) leg_y_id: String,
    pub(super) leg_x_mm: f64,
    pub(super) leg_y_mm: f64,
    pub(super) max_x_mm: f64,
    pub(super) max_y_mm: f64,
    pub(super) inner_mm: f64,
    pub(super) outer_mm: f64,
    pub(super) center_mm: [f64; 2],
    datum_id: String,
    cap_ids: [String; 2],
    dimension_ids: [String; 2],
}

const TABLES: [&str; 8] = [
    "sketch_points",
    "sketch_curve_identities",
    "sketch_relations",
    "design_dimension_locus_groups",
    "design_parameters",
    "design_dimension_annotation_frames",
    "design_parameter_scopes",
    "design_parameter_owners",
];

pub(super) fn recover(ir: &CadIr, d: &V, sketch: &str, feature: &V) -> Result<(Proof, i64)> {
    let ns = ir
        .native
        .namespace("f3d")
        .context("missing native sketch records")?;
    let mut native = serde_json::Map::new();
    for table in TABLES {
        native.insert(table.to_owned(), V::Array(ns.arena_as::<V>(table)?));
    }
    let n = V::Object(native);
    let op = &feature["definition"]["operation"]["value"];
    let proof = prove(d, &n, sketch, &op["profile"])
        .context("incomplete trimmed angle dimensions or selection")?;
    let key = op["span"]["end"]["value"]["value"]
        .as_str()
        .context("missing stock parameter")?;
    let (_, _, owner) =
        super::super::projection::measurement(d, &n, key, feature, "AlongDistance")?;
    Ok((proof, owner))
}

type Pt = [f64; 2];
const EPS: f64 = 1e-8;
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= EPS
}
fn same(a: Pt, b: Pt) -> bool {
    libm::hypot(a[0] - b[0], a[1] - b[1]) <= EPS
}
fn uv(p: &V) -> Option<Pt> {
    Some([p["u"].as_f64()?, p["v"].as_f64()?])
}
fn xy(p: &V) -> Option<Pt> {
    near(p["z"].as_f64()?, 0.).then_some([p["x"].as_f64()?, p["y"].as_f64()?])
}
fn empty(v: &V) -> bool {
    v.as_object().is_some_and(|o| o.is_empty())
}
fn check(b: bool) -> Option<()> {
    b.then_some(())
}
fn only<T>(mut it: impl Iterator<Item = T>) -> Option<T> {
    let v = it.next()?;
    it.next().is_none().then_some(v)
}
fn one(v: &V) -> Option<&V> {
    only(v.as_array()?.iter())
}
fn row<'a>(d: &'a V, key: &str, id: &str) -> Option<&'a V> {
    only(d[key].as_array()?.iter().filter(|x| x["id"] == id))
}
fn pair(v: &V, a: u64, b: u64) -> bool {
    v.as_array()
        .is_some_and(|p| p.len() == 2 && ((p[0] == a && p[1] == b) || (p[0] == b && p[1] == a)))
}

struct Source<'a> {
    d: &'a V,
    n: &'a V,
    scope: &'a V,
    stream: &'a str,
    sketch: &'a str,
    feature: &'a str,
    owner: u64,
}
impl<'a> Source<'a> {
    fn read(d: &'a V, n: &'a V, sketch: &'a str) -> Option<Self> {
        let s = row(d, "sketches", sketch)?;
        let feature = s["owner"].as_str()?;
        let f = row(d, "features", feature)?;
        let reference = f["native_ref"].as_str()?;
        let stream = reference.rsplit_once(':')?.0;
        let scope = row(n, "design_parameter_scopes", reference)?;
        let flags = &scope["tail_flags"];
        check(
            s["solve"]["status"] == "current"
                && s["loops"].as_array()?.is_empty()
                && empty(&s["native_options"])
                && empty(&s["source_settings"])
                && f["suppressed"] == json!({"kind":"literal","value":false})
                && f["definition"]["operation"] == json!({"kind":"sketch","value":sketch})
                && scope["kind"] == "Sketch"
                && scope["product_owner"]["kind"] == "component"
                && f["component"].is_string()
                && scope["product_owner"]["value"] == f["component"]
                && flags["no_result"] == false
                && flags["rolled_back"] == false
                && flags["unevaluated"] == false
                && flags["suppression"] == json!([false, false]),
        )?;
        Some(Self {
            d,
            n,
            scope,
            stream,
            sketch,
            feature,
            owner: scope["entity_suffix"].as_u64()?,
        })
    }
    fn local(&self, v: &V) -> bool {
        v["id"]
            .as_str()
            .and_then(|id| id.rsplit_once(':'))
            .is_some_and(|(s, _)| s == self.stream)
    }
    fn matches(&self, v: &V) -> bool {
        self.local(v) && v["owner_reference"] == self.owner
    }
}

#[derive(Default)]
struct Graph<'a> {
    raw: Map<&'a str, &'a V>,
    points: Map<&'a str, Pt>,
    roles: Map<(&'a str, &'a str), &'a str>,
    lines: Map<&'a str, (Pt, Pt)>,
    arcs: Map<&'a str, (Pt, f64)>,
    construction: Set<&'a str>,
}
impl<'a> Graph<'a> {
    fn index(&self, id: &str) -> Option<u64> {
        self.raw.get(id)?["record_index"].as_u64()
    }
    fn endpoint(&self, id: &str, kind: &str) -> Option<&'a str> {
        self.roles.get(&(id, kind)).copied()
    }
    fn pos(&self, id: &str, kind: &str) -> Option<Pt> {
        self.points.get(self.endpoint(id, kind)?).copied()
    }
    fn line(&self, id: &str, p: Pt, q: Pt) -> Option<()> {
        let &(a, b) = self.lines.get(id)?;
        check(same(a, p) && same(b, q))
    }

    fn read(src: &Source<'a>) -> Option<Self> {
        let mut g = Self::default();
        let mut used = Set::new();
        let mut checks = Vec::new();
        for e in src.d["sketch_entities"]
            .as_array()?
            .iter()
            .filter(|v| v["sketch"] == src.sketch)
        {
            let id = e["id"].as_str()?;
            let curve = &e["definition"]["value"];
            let kind = curve["kind"].as_str()?;
            let p = &curve["value"];
            let table = if kind == "point" {
                "sketch_points"
            } else {
                "sketch_curve_identities"
            };
            let raw = row(src.n, table, e["native_ref"].as_str()?)?;
            check(
                src.matches(raw)
                    && !id.is_empty()
                    && g.raw.insert(id, raw).is_none()
                    && used.insert(raw["record_index"].as_u64()?)
                    && e["definition"]["kind"] == "free"
                    && raw["fixed"] != true
                    && e["centerline"] != true
                    && empty(&e["source_settings"]),
            )?;
            let roles = e["roles"].as_array()?;
            if kind == "point" {
                let pt = uv(p)?;
                check(
                    e["native_options"]
                        .as_object()?
                        .keys()
                        .all(|k| k == "f3d:point_flags")
                        && same(pt, uv(&raw["coordinates"])?)
                        && near(raw["depth"].as_f64()?, 0.)
                        && raw["closure"]["state"] == 1,
                )?;
                g.points.insert(id, pt);
                for r in roles {
                    check(
                        g.roles
                            .insert((r["of"].as_str()?, r["role"]["kind"].as_str()?), id)
                            .is_none(),
                    )?;
                }
                checks.push((roles, raw));
                continue;
            }
            check(
                roles.is_empty()
                    && empty(&e["native_options"])
                    && e["construction"] == raw["construction"],
            )?;
            if e["construction"].as_bool()? {
                g.construction.insert(id);
            }
            let native = &raw["geometry"];
            check(native["kind"] == kind)?;
            match kind {
                "line" => {
                    let (p, q) = (uv(&p["start"])?, uv(&p["end"])?);
                    check(
                        raw["fixed"] == false
                            && same(p, xy(&native["start"])?)
                            && same(q, xy(&native["end"])?),
                    )?;
                    g.lines.insert(id, (p, q));
                }
                "arc" => {
                    let center = uv(&p["center"])?;
                    let radius = p["radius"].as_f64()?;
                    let half = std::f64::consts::FRAC_PI_2;
                    check(
                        radius > EPS
                            && near(radius, native["radius"].as_f64()?)
                            && same(center, xy(&native["center"])?)
                            && near(p["start"].as_f64()?, half)
                            && near(p["end"].as_f64()?, 2. * half)
                            && near(native["start_angle"].as_f64()?, 0.)
                            && near(native["end_angle"].as_f64()?, half)
                            && same(xy(&native["reference_direction"])?, [0., 1.])
                            && native["normal"] == json!({"x":0.0,"y":0.0,"z":1.0}),
                    )?;
                    g.arcs.insert(id, (center, radius));
                }
                _ => return None,
            }
        }
        check(
            g.lines.len() == 10
                && g.arcs.len() == 2
                && g.roles.len() == 26
                && g.construction.len() == 2,
        )?;
        for (&id, &(p, q)) in &g.lines {
            check(same(g.pos(id, "start")?, p) && same(g.pos(id, "end")?, q))?;
        }
        for (&id, &([x, y], r)) in &g.arcs {
            check(
                same(g.pos(id, "start")?, [x, y + r])
                    && same(g.pos(id, "end")?, [x - r, y])
                    && same(g.pos(id, "center")?, [x, y]),
            )?;
        }
        for (roles, raw) in checks {
            let members = raw["companion"]["incident_curves"].as_array()?;
            check(members.len() == roles.len() && roles.len() <= 2)?;
            for r in roles {
                let i = g.index(r["of"].as_str()?)?;
                check(members.iter().any(|v| v == i))?;
            }
        }
        // The decoder omits the isolated sketch-frame origin. No other
        // native curve or point may be silently discarded.
        let mut origin = false;
        for table in ["sketch_points", "sketch_curve_identities"] {
            for raw in src.n[table].as_array()?.iter().filter(|v| src.matches(v)) {
                if used.remove(&raw["record_index"].as_u64()?) {
                    continue;
                }
                check(
                    !origin
                        && table == "sketch_points"
                        && raw["closure"]["state"] == 0
                        && raw["companion"]["incident_curves"].as_array()?.is_empty()
                        && same(uv(&raw["coordinates"])?, [0., 0.]),
                )?;
                origin = true;
            }
        }
        check(used.is_empty())?;
        Some(g)
    }
}

// Orient the closed cycle by its inner arc. Retain the source trim intervals
// and prove each member against its native primary/secondary curve identities.
fn selection<'a>(
    src: &Source<'a>,
    g: &Graph<'a>,
    profile: &'a V,
) -> Option<([&'a str; 8], [&'a V; 8])> {
    let target = &one(&profile["picks"]["value"])?["target"];
    let region = &target["value"]["region"];
    check(
        profile["at"]["kind"] == "input"
            && profile["picks"]["kind"] == "named"
            && target["kind"] == "sketch_region"
            && target["value"]["sketch"] == src.sketch
            && region["holes"].as_array()?.is_empty(),
    )?;
    let f = only(src.d["features"].as_array()?.iter().filter(|v| {
        let op = &v["definition"]["operation"];
        op["kind"] == "extrude" && &op["value"]["profile"] == profile
    }))?;
    let scope = row(src.n, "design_parameter_scopes", f["native_ref"].as_str()?)?;
    let swept = &scope["swept_selection"]["profile"];
    let native = &scope["extrude_profile"];
    check(
        src.local(scope)
            && scope["kind"] == "Extrude"
            && swept["kind"] == "regions"
            && swept["value"]["sketch"] == src.sketch
            && one(&swept["value"]["regions"])? == region
            && native["entity_id"] == src.scope["entity_id"]
            && native["entity_suffix"] == src.owner,
    )?;
    let members = one(&native["region_selection"]["regions"])?["members"].as_array()?;
    let mut picks: [&V; 8] = region["outer"]
        .as_array()?
        .iter()
        .collect::<Vec<_>>()
        .try_into()
        .ok()?;
    let (&inner, _) = g.arcs.iter().min_by(|a, b| a.1.1.total_cmp(&b.1.1))?;
    let index = picks.iter().position(|p| p["entity"] == inner)?;
    picks.rotate_left((index + 7) % 8);
    let mut ids = [""; 8];
    let mut used = Set::new();
    for (i, p) in picks.iter().enumerate() {
        let id = p["entity"].as_str()?;
        ids[i] = id;
        let rev = matches!(i, 0 | 1 | 4 | 7);
        let raw = g.raw.get(id)?;
        let primary = raw["primary_id"].as_u64()?;
        let secondary = raw["secondary_id"].as_u64()?;
        let m = only(members.iter().filter(|m| m["curve_primary_id"] == primary))?;
        let trimmed = matches!(i, 0 | 2 | 4 | 6);
        let count = if trimmed { 2 } else { 1 };
        check(
            used.insert(id)
                && !g.construction.contains(id)
                && p["reversed"] == rev
                && m["kind"] == 3
                && m["incidence_words"] == json!([0, secondary, 0, u8::from(rev), 1, count, 0, 0]),
        )?;
        if trimmed {
            check(p["fragment"]["index"] == 0 && p["fragment"]["count"] == 2)?;
        } else {
            check(p.get("fragment").is_none())?
        }
    }
    check(members.len() == 8)?;
    Some((ids, picks))
}

fn dim(src: &Source<'_>, c: &V, frame: &V, nominal: f64) -> Option<(String, String, f64, String)> {
    let reference = &c["relation"]["value"]["value"];
    let id = reference["value"].as_str()?;
    let p = row(src.d, "parameters", id)?;
    let name = p["name"].as_str()?;
    let raw = row(src.n, "design_parameters", p["native_ref"].as_str()?)?;
    let link = only(
        src.n["design_parameter_owners"]
            .as_array()?
            .iter()
            .filter(|v| src.local(v) && v["record_index"] == raw["owner_record_index"]),
    )?;
    let expr = &p["definition"]["value"];
    let literal = expr["value"]["text"]
        .as_str()?
        .strip_suffix("[mm]")?
        .trim()
        .parse::<f64>()
        .ok()?;
    let original = raw["expression"]
        .as_str()?
        .strip_suffix("mm")?
        .trim()
        .parse::<f64>()
        .ok()?;
    check(
        reference["kind"] == "parameter"
            && !name.is_empty()
            && src.local(raw)
            && only(
                src.d["parameters"]
                    .as_array()?
                    .iter()
                    .filter(|v| v["name"] == name && v["scope"] == p["scope"]),
            )
            .is_some()
            && p["scope"] == src.scope["product_owner"]["value"]
            && p["owner"]["kind"] == "feature"
            && p["owner"]["value"] == src.feature
            && p["kind"]
                == json!({"kind":"quantity","value":{"length":1,"time":0,"mass":0,"angle":0}})
            && p["unit"] == json!([{"symbol":"mm","power":1}])
            && empty(&p["native_options"])
            && p["definition"]["kind"] == "expression"
            && expr["kind"] == "neutral"
            && expr["value"]["refs"].as_array()?.is_empty()
            && expr["value"]["measures"].as_array()?.is_empty()
            && p["value"]["kind"] == "number"
            && near(p["value"]["value"].as_f64()?, literal)
            && raw["name"] == name
            && raw["kind"] == "dimension"
            && raw["unit"] == "mm"
            && raw["driven"] != true
            && raw["source_kind"]
                .as_str()?
                .starts_with("Linear Dimension-")
            && raw["source_kind"] == p["source_settings"]["f3d:role"]["value"]["value"]
            && frame["governing_owner_record_index"] == link["record_index"]
            && frame["governing_companion_record_index"] == link["companion_record_index"]
            && link["scope_record_index"] == src.scope["record_index"]
            && link["parameter_record_index"] == raw["record_index"]
            && src.scope["reference_members"]
                .as_array()?
                .contains(&link["record_index"])
            && near(original, literal)
            && near(nominal, literal)
            && near(raw["evaluated_value"].as_f64()? * 10., literal)
            && near(link["evaluated_value"].as_f64()? * 10., literal),
    )?;
    Some((
        name.to_owned(),
        id.to_owned(),
        literal,
        c["id"].as_str()?.to_owned(),
    ))
}

fn relation<'a>(kind: &'a str, a: &'a str, b: &'a str) -> (&'a str, &'a str, &'a str) {
    (kind, a.min(b), a.max(b))
}
fn prove<'a>(d: &'a V, n: &'a V, sketch: &'a str, profile: &'a V) -> Option<Proof> {
    let s = Source::read(d, n, sketch)?;
    let g = Graph::read(&s)?;
    let ([iv, ia, ih, cx, oh, oa, ov, cy], picks) = selection(&s, &g, profile)?;
    let &([x, y], r) = g.arcs.get(ia)?;
    let &(outer_center, big) = g.arcs.get(oa)?;
    check(big > r + EPS && same([x, y], outer_center))?;
    let (left, top) = (x - r, y + r);
    let (left_outer, top_outer) = (x - big, y + big);
    let (u, v) = (g.pos(cx, "start")?[0], g.pos(cy, "start")?[1]);
    let (max_u, min_v) = (g.pos(ih, "end")?[0], g.pos(iv, "end")?[1]);
    check(u > x + EPS && u + EPS < max_u && v < y - EPS && v - EPS > min_v)?;
    let start = |id: &str| g.endpoint(id, "start");
    let end = |id: &str| g.endpoint(id, "end");
    let datum_line = |cap: &str| {
        only(
            g.construction
                .iter()
                .copied()
                .filter(|line| end(line) == start(cap)),
        )
    };
    let (dx, dy) = (datum_line(cx)?, datum_line(cy)?);
    let datum = start(dx)?;
    check(
        dx != dy
            && datum == start(dy)?
            && start(iv)? == end(ia)?
            && start(ia)? == start(ih)?
            && start(ov)? == end(oa)?
            && start(oa)? == start(oh)?,
    )?;
    let closure = |a: &str, b: &str| {
        only(
            g.lines
                .keys()
                .copied()
                .filter(|id| start(id) == end(a) && end(id) == end(b)),
        )
    };
    let (stop_x, stop_y) = (closure(oh, ih)?, closure(ov, iv)?);
    check(Set::from([iv, ih, cx, oh, ov, cy, dx, dy, stop_x, stop_y]).len() == 10)?;
    g.line(stop_x, [max_u, top_outer], [max_u, top])?;
    g.line(stop_y, [left_outer, min_v], [left, min_v])?;
    g.line(dx, [left, top], [u, top])?;
    g.line(dy, [left, top], [left, v])?;
    g.line(cx, [u, top], [u, top_outer])?;
    g.line(cy, [left, v], [left_outer, v])?;
    for (i, line, a, b, cut) in [
        (0, iv, [left, y], [left, min_v], [left, v]),
        (2, ih, [x, top], [max_u, top], [u, top]),
        (4, oh, [x, top_outer], [max_u, top_outer], [u, top_outer]),
        (6, ov, [left_outer, y], [left_outer, min_v], [left_outer, v]),
    ] {
        g.line(line, a, b)?;
        let [p, q] = picks[i]["fragment"]["ends"].as_array()?.as_slice() else {
            return None;
        };
        check(same(uv(p)?, a) && same(uv(q)?, cut))?;
    }
    let mut required = Set::from([
        relation("tangent", iv, ia),
        relation("tangent", ia, ih),
        relation("tangent", ov, oa),
        relation("tangent", oa, oh),
        relation("perpendicular", stop_x, ih),
        relation("perpendicular", stop_y, iv),
        relation("perpendicular", iv, dx),
        relation("perpendicular", dx, dy),
        relation("perpendicular", ov, cy),
        relation("perpendicular", oh, cx),
        relation("coincident", ov, end(cy)?),
        relation("coincident", oh, end(cx)?),
    ]);
    let mut records = Map::new();
    for key in [
        "design_dimension_annotation_frames",
        "sketch_relations",
        "design_dimension_locus_groups",
    ] {
        for raw in n[key].as_array()?.iter().filter(|v| s.matches(v)) {
            check(records.insert(raw["id"].as_str()?, (key, raw)).is_none())?;
        }
    }
    let mut ids = Set::new();
    let mut dims = [None, None];
    for c in d["sketch_constraints"]
        .as_array()?
        .iter()
        .filter(|c| c["sketch"] == sketch)
    {
        check(
            ids.insert(c["id"].as_str()?)
                && empty(&c["native_options"])
                && empty(&c["source_settings"]),
        )?;
        let (table, raw) = records.remove(c["native_ref"].as_str()?)?;
        let kind = c["relation"]["kind"].as_str()?;
        let pair_data = &c["relation"]["value"];
        check(pair_data["a"]["kind"] == "entity" && pair_data["b"]["kind"] == "entity")?;
        let (a, b) = (
            pair_data["a"]["value"].as_str()?,
            pair_data["b"]["value"].as_str()?,
        );
        let (ra, rb) = (g.index(a)?, g.index(b)?);
        check(ra != rb && pair(&raw["return_members"], ra, rb))?;
        if kind == "distance" {
            let [zero, first, last] = raw["operands"].as_array()?.as_slice() else {
                return None;
            };
            check(
                table == "design_dimension_annotation_frames"
                    && zero["geometry_record_index"] == 0
                    && pair(
                        &json!([
                            first["geometry_record_index"],
                            last["geometry_record_index"]
                        ]),
                        ra,
                        rb,
                    ),
            )?;
            let (axis, line, span) = match pair_data["along"]["kind"].as_str()? {
                "horizontal" => (0, dx, u - left),
                "vertical" => (1, dy, top - v),
                _ => return None,
            };
            check(
                relation(kind, a, b) == relation(kind, datum, end(line)?)
                    && dims[axis].replace(dim(&s, c, raw, span)?).is_none(),
            )?;
            continue;
        }
        let role = match kind {
            "tangent" => 256,
            "perpendicular" => 32,
            "coincident" => 1,
            _ => return None,
        };
        check(required.remove(&relation(kind, a, b)) && raw["unknown_constraint_bits"] == 0)?;
        match table {
            "sketch_relations" => check(
                raw["state"] == role
                    && raw["owner_entity_id"] == s.scope["entity_id"]
                    && one(&raw["constraint_kinds"])? == kind
                    && pair(&raw["members"], ra, rb)
                    && raw["pattern"].is_null()
                    && raw["auxiliary_references"].as_array()?.is_empty(),
            )?,
            "design_dimension_locus_groups" => {
                let [p, q] = raw["loci"].as_array()?.as_slice() else {
                    return None;
                };
                check(
                    raw["state"] == 0
                        && raw["owner_role"] == role
                        && one(&raw["constraint_kinds"])? == "coincident"
                        && pair(
                            &json!([p["geometry_record_index"], q["geometry_record_index"]]),
                            ra,
                            rb,
                        ),
                )?;
            }
            _ => return None,
        }
    }
    let [
        Some((leg_x_key, leg_x_id, leg_x_mm, xid)),
        Some((leg_y_key, leg_y_id, leg_y_mm, yid)),
    ] = dims
    else {
        return None;
    };
    check(
        required.is_empty() && records.is_empty() && leg_x_id != leg_y_id && leg_x_key != leg_y_key,
    )?;
    Some(Proof {
        leg_x_key,
        leg_x_id,
        leg_x_mm,
        leg_y_key,
        leg_y_id,
        leg_y_mm,
        max_x_mm: max_u - left,
        max_y_mm: top - min_v,
        inner_mm: r,
        outer_mm: big,
        center_mm: [x, y],
        datum_id: datum.to_owned(),
        cap_ids: [cx.to_owned(), cy.to_owned()],
        dimension_ids: [xid, yid],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use anyhow::ensure;

    fn at(table: &V, id: &V) -> Result<usize> {
        table
            .as_array()
            .context("missing table")?
            .iter()
            .position(|v| &v["id"] == id)
            .context("missing record")
    }
    #[test]
    #[ignore = "supply a decoded source through MCAD_ANGLE_IR"]
    fn angle_provenance() -> Result<()> {
        let file = std::env::var_os("MCAD_ANGLE_IR").context("MCAD_ANGLE_IR")?;
        let mut ir: V = serde_json::from_slice(&std::fs::read(file)?)?;
        let d = &ir["design"];
        let n = &ir["native"]["f3d"];
        let first = &d["containers"][0]["value"]["members"];
        let op = at(&d["features"], &first[1]["value"])?;
        let sketch=d["features"][at(&d["features"],&first[0]["value"])?]["definition"]["operation"]["value"]
           .as_str().context("no initial sketch")?.to_owned();
        let capture = |s: &V| {
            let d = &s["design"];
            prove(
                d,
                &s["native"]["f3d"],
                &sketch,
                &d["features"][op]["definition"]["operation"]["value"]["profile"],
            )
        };
        let original = capture(&ir).context("valid angle source rejected")?;
        ensure!(
            original.leg_x_mm < original.max_x_mm
                && original.leg_y_mm < original.max_y_mm
                && original.leg_x_mm > original.inner_mm
                && original.leg_y_mm > original.inner_mm,
            "invalid trim intervals"
        );
        let mut changes = Vec::<(String, V)>::new();
        let mut swaps = Vec::new();
        for (i, c) in d["sketch_constraints"]
            .as_array()
            .context("no constraints")?
            .iter()
            .enumerate()
            .filter(|(_, c)| c["sketch"] == sketch)
        {
            let path = format!("/design/sketch_constraints/{i}/relation");
            changes.push((format!("{path}/kind"), V::Null));
            if c["relation"]["kind"] == "distance" {
                let reference = &c["relation"]["value"]["value"]["value"];
                let p = at(&d["parameters"], reference)?;
                let a = at(&n["design_dimension_annotation_frames"], &c["native_ref"])?;
                swaps.push((format!("{path}/value/value/value"), reference.clone()));
                changes.push((
                    format!("/design/parameters/{p}/definition/kind"),
                    "driven".into(),
                ));
                changes.push((format!("/design/parameters/{p}/value/value"), 0.into()));
                changes.push((format!("/native/f3d/design_dimension_annotation_frames/{a}/governing_owner_record_index"),V::Null));
                changes.push((format!("/native/f3d/design_dimension_annotation_frames/{a}/operands/1/geometry_record_index"),V::Null));
            } else {
                let table = if at(&n["sketch_relations"], &c["native_ref"]).is_ok() {
                    "sketch_relations"
                } else {
                    "design_dimension_locus_groups"
                };
                let i = at(&n[table], &c["native_ref"])?;
                changes.push((
                    format!("/native/f3d/{table}/{i}/unknown_constraint_bits"),
                    1.into(),
                ));
                changes.push((format!("/native/f3d/{table}/{i}/return_members/0"), V::Null));
            }
        }
        let scope = at(
            &n["design_parameter_scopes"],
            &d["features"][op]["native_ref"],
        )?;
        let base = format!("/native/f3d/design_parameter_scopes/{scope}");
        let members =
            n["design_parameter_scopes"][scope]["extrude_profile"]["region_selection"]["regions"]
                [0]["members"]
                .as_array()
                .context("selection")?;
        for i in 0..members.len() {
            changes.push((format!("{base}/extrude_profile/region_selection/regions/0/members/{i}/incidence_words/5"),0.into()));
        }
        for (path, bad) in &changes {
            let item = ir
                .pointer_mut(path)
                .with_context(|| format!("missing {path}"))?;
            ensure!(item != bad, "no mutation");
            let old = std::mem::replace(item, bad.clone());
            ensure!(
                capture(&ir).is_none(),
                "accepted stale or missing evidence at {path}"
            );
            *ir.pointer_mut(path).context("lost field")? = old;
        }
        let [(p, a), (q, b)] = swaps.as_slice() else {
            anyhow::bail!("expected two independent spans")
        };
        *ir.pointer_mut(p).context("missing span")? = b.clone();
        *ir.pointer_mut(q).context("missing span")? = a.clone();
        ensure!(
            capture(&ir).is_none(),
            "accepted swapped dimension references"
        );
        *ir.pointer_mut(p).context("missing span")? = a.clone();
        *ir.pointer_mut(q).context("missing span")? = b.clone();
        // Change both decoded selections together. The underlying cap and
        // rail identities must still prove each individual fragment.
        let selected = format!(
            "/design/features/{op}/definition/operation/value/profile/picks/value/0/target/value/region/outer"
        );
        let swept = format!("{base}/swept_selection/profile/value/regions/0/outer");
        for i in 0..8 {
            let field = format!("{i}/fragment/ends/1");
            let Some(endpoint) = ir.pointer(&format!("{selected}/{field}")).cloned() else {
                continue;
            };
            let mut changed = endpoint.clone();
            changed["u"] = V::from(endpoint["u"].as_f64().context("u coordinate")? + 0.25);
            for key in [&selected, &swept] {
                *ir.pointer_mut(&format!("{key}/{field}"))
                    .context("missing fragment")? = changed.clone();
            }
            ensure!(capture(&ir).is_none(), "accepted wrong fragment endpoint");
            for key in [&selected, &swept] {
                *ir.pointer_mut(&format!("{key}/{field}"))
                    .context("missing fragment")? = endpoint.clone();
            }
        }
        for key in ["sketch_entities", "sketch_constraints", "parameters"] {
            ir["design"][key]
                .as_array_mut()
                .context("missing records")?
                .reverse();
        }
        ensure!(
            capture(&ir).as_ref() == Some(&original),
            "proof depends on input row order"
        );
        Ok(())
    }
}
