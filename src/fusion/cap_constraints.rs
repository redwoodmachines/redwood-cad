//! One selected strip at the upper edge of an explicitly projected rectangle.
//! Projection keys are evidence of a common source. They do not resolve a face.
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub(super) struct Constraint {
    pub driver: String,
    pub parameter_id: String,
    pub constraint_id: String,
    pub projection_id: i64,
    pub u_range: [f64; 2],
    pub v_range: [f64; 2],
    pub base_v: f64,
    pub nominal_mm: f64,
}

type Point = [f64; 2];
const EPS: f64 = 1e-8;

fn require(test: bool) -> Option<()> {
    test.then_some(())
}

fn unique<T>(mut iter: impl Iterator<Item = T>) -> Option<T> {
    let one = iter.next()?;
    iter.next().is_none().then_some(one)
}

fn same(a: Point, b: Point) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) <= EPS
}

fn uv(p: &Value) -> Option<Point> {
    Some([p["u"].as_f64()?, p["v"].as_f64()?])
}

#[derive(Clone, Copy)]
struct Segment<'a> {
    id: &'a str,
    start: Point,
    end: Point,
    projection: Option<(i64, u64)>,
}

fn segment(entity: &Value) -> Option<Segment<'_>> {
    require(
        entity["construction"] == false
            && entity["centerline"] != true
            && entity["roles"].as_array()?.is_empty()
            && entity["native_options"].as_object()?.is_empty()
            && entity["source_settings"].as_object()?.is_empty(),
    )?;
    let def = &entity["definition"];
    let (line, projection) = match def["kind"].as_str()? {
        "free" => (&def["value"], None),
        "defined" => {
            let form = &def["value"]["form"];
            let source = &form["value"]["source"];
            require(
                form["kind"] == "derived"
                    && form["value"]["mode"]["kind"] == "project"
                    && source["at"]["kind"] == "input"
                    && source["picks"]["kind"] == "named",
            )?;
            let pick = unique(source["picks"]["value"].as_array()?.iter())?;
            let native = &pick["native"];
            require(
                pick["target"]["kind"] == "native"
                    && native["codec"] == "f3d"
                    && native["value"]["kind"] == "integers",
            )?;
            let id = unique(native["value"]["value"].as_array()?.iter())?.as_i64()?;
            (
                &def["value"]["solved"],
                Some((id, form["value"]["piece"].as_u64()?)),
            )
        }
        _ => return None,
    };
    require(line["kind"] == "line")?;
    Some(Segment {
        id: entity["id"].as_str()?,
        start: uv(&line["value"]["start"])?,
        end: uv(&line["value"]["end"])?,
        projection,
    })
}

fn fragment(item: &Value, index: usize, a: Point, b: Point) -> Option<()> {
    let part = &item["fragment"];
    let [p, q] = part["ends"].as_array()?.as_slice() else {
        return None;
    };
    require(part["count"] == 2 && part["index"] == index && same(uv(p)?, a) && same(uv(q)?, b))
}

// Endpoint roles prove identity even where projected and authored points coincide.
fn attach<'a>(
    entities: &BTreeMap<&'a str, &'a Value>,
    lines: &[Segment<'a>; 4],
) -> Option<[&'a str; 4]> {
    let mut ids = [""; 4];
    for (i, line) in lines.iter().enumerate() {
        let previous = lines[(i + 3) % 4];
        let point = unique(entities.values().filter(|p| {
            let has = |edge: &str, role: &str| {
                p["roles"].as_array().is_some_and(|roles| {
                    roles
                        .iter()
                        .any(|r| r["of"] == edge && r["role"]["kind"] == role)
                })
            };
            has(line.id, "start") && has(previous.id, "end")
        }))?;
        let def = &point["definition"];
        require(
            def["kind"] == "free"
                && def["value"]["kind"] == "point"
                && point["roles"].as_array()?.len() == 2
                && point["source_settings"].as_object()?.is_empty()
                && point["native_options"]
                    .as_object()?
                    .keys()
                    .all(|k| k == "f3d:point_flags")
                && same(uv(&def["value"]["value"])?, line.start)
                && same(line.start, previous.end),
        )?;
        ids[i] = point["id"].as_str()?;
    }
    Some(ids)
}

// Require each side of the two rectangles and match the six relevant
// constraints. Any other constraint on a movable element is a blocker.
pub(super) fn capture(d: &Value, sketch: &str, picks: &[Value]) -> Option<Constraint> {
    let row = |field: &str, id: &str| {
        unique(
            d[field]
                .as_array()?
                .iter()
                .filter(|record| record["id"] == id),
        )
    };
    let s = row("sketches", sketch)?;
    require(
        s["solve"]["status"] == "current"
            && s["loops"].as_array()?.is_empty()
            && s["native_options"].as_object()?.is_empty()
            && s["source_settings"].as_object()?.is_empty(),
    )?;
    let owner = s["owner"].as_str()?;
    let feature = row("features", owner)?;
    require(
        feature["suppressed"]["kind"] == "literal"
            && feature["suppressed"]["value"] == false
            && feature["definition"]["operation"]["kind"] == "sketch"
            && feature["definition"]["operation"]["value"] == sketch,
    )?;
    let mut entities = BTreeMap::new();
    for e in d["sketch_entities"]
        .as_array()?
        .iter()
        .filter(|e| e["sketch"] == sketch)
    {
        require(entities.insert(e["id"].as_str()?, e).is_none())?;
    }
    // Two closed rectangular chains, plus at most one isolated interior
    // line with its own two free endpoints. Count every sketch entity.
    require(matches!(entities.len(), 16 | 19))?;
    let lines = entities
        .values()
        .filter_map(|e| segment(e))
        .collect::<Vec<_>>();
    let picked = |p: &Value| lines.iter().copied().find(|l| p["entity"] == l.id);
    require(picks.len() == 4 && picks.iter().all(|p| p["reversed"] == false))?;
    let k = unique(
        picks
            .iter()
            .enumerate()
            .filter(|(_, p)| picked(p).is_some_and(|l| l.projection.is_none())),
    )?
    .0;
    let at = |i: usize| &picks[(k + i) % 4];
    let (strip, right, top, left) = (
        picked(at(0))?,
        picked(at(1))?,
        picked(at(2))?,
        picked(at(3))?,
    );
    let id = right.projection?.0;
    let bottom = unique(lines.iter().copied().filter(|l| {
        l.projection.is_some_and(|p| p.0 == id)
            && l.id != right.id
            && l.id != top.id
            && l.id != left.id
    }))?;
    let projected = [bottom, right, top, left];
    let mut parts = BTreeSet::new();
    for line in projected {
        let (source, part) = line.projection?;
        require(source == id && part < 4 && parts.insert(part))?;
    }
    let corners = attach(&entities, &projected)?;
    let [u0, base] = bottom.start;
    let [u1, hi] = top.start;
    let lo = strip.start[1];
    require(
        u1 - u0 > EPS
            && lo - base > EPS
            && hi - lo > EPS
            && same(right.start, [u1, base])
            && same(left.start, [u0, hi])
            && same(strip.start, [u0, lo])
            && same(strip.end, [u1, lo])
            && at(0).get("fragment").is_none()
            && at(2).get("fragment").is_none(),
    )?;
    fragment(at(1), 1, strip.end, top.start)?;
    fragment(at(3), 0, left.start, strip.start)?;
    let free = |a, b| {
        unique(
            lines
                .iter()
                .copied()
                .filter(|l| l.projection.is_none() && same(l.start, a) && same(l.end, b)),
        )
    };
    let movable = [
        strip,
        free(strip.end, top.start)?,
        free(top.start, top.end)?,
        free(left.start, strip.start)?,
    ];
    let pts = attach(&entities, &movable)?;
    let represented: BTreeSet<_> = projected
        .iter()
        .chain(&movable)
        .map(|l| l.id)
        .chain(corners)
        .chain(pts)
        .collect();
    require(represented.len() == 16)?;
    let mut expected = BTreeSet::from([
        ("coincident", pts[3], corners[3]),
        ("coincident", pts[1], right.id),
        ("coincident", pts[2], corners[2]),
        ("perpendicular", movable[3].id, top.id),
        ("perpendicular", strip.id, right.id),
    ]);
    // The optional line is outside the selected boundary. It can only depend
    // on a fixed projected side and must have its own unshared endpoints.
    if entities.len() == 19 {
        let extra = unique(lines.iter().filter(|l| !represented.contains(l.id)))?;
        require(
            extra.projection.is_none()
                && (extra.start[1] - extra.end[1]).abs() <= EPS
                && (extra.start[0] - extra.end[0]).abs() > EPS,
        )?;
        for (role, pos) in [("start", extra.start), ("end", extra.end)] {
            let point = unique(entities.values().filter(|p| {
                p["roles"][0]["of"] == extra.id && p["roles"][0]["role"]["kind"] == role
            }))?;
            let def = &point["definition"];
            require(
                point["roles"].as_array()?.len() == 1
                    && def["kind"] == "free"
                    && def["value"]["kind"] == "point"
                    && point["source_settings"].as_object()?.is_empty()
                    && point["native_options"].as_object()?.is_empty()
                    && same(uv(&def["value"]["value"])?, pos)
                    && pos[0] > u0 + EPS
                    && pos[0] < u1 - EPS
                    && pos[1] > lo + EPS
                    && pos[1] < hi - EPS,
            )?;
        }
        expected.insert(("perpendicular", extra.id, left.id));
    }
    let mut dimension = None;
    let mut seen = BTreeSet::new();
    for constraint in d["sketch_constraints"]
        .as_array()?
        .iter()
        .filter(|c| c["sketch"] == sketch)
    {
        let rel = &constraint["relation"];
        let pair = &rel["value"];
        let kind = rel["kind"].as_str()?;
        require(
            seen.insert(constraint["id"].as_str()?)
                && constraint.as_object()?.keys().all(|k| {
                    matches!(
                        k.as_str(),
                        "id" | "sketch"
                            | "relation"
                            | "native_ref"
                            | "native_options"
                            | "source_settings"
                    )
                })
                && pair["a"]["kind"] == "entity"
                && pair["b"]["kind"] == "entity"
                && constraint["native_options"].as_object()?.is_empty()
                && constraint["source_settings"].as_object()?.is_empty(),
        )?;
        let a = pair["a"]["value"].as_str()?;
        let b = pair["b"]["value"].as_str()?;
        if kind == "distance" && a == pts[0] && b == pts[3] {
            require(
                pair["along"]["kind"] == "vertical"
                    && pair["value"]["kind"] == "parameter"
                    && dimension
                        .replace((constraint["id"].as_str()?, pair["value"]["value"].as_str()?))
                        .is_none(),
            )?;
        } else {
            require(expected.remove(&(kind, a, b)) || expected.remove(&(kind, b, a)))?;
        }
    }
    require(expected.is_empty())?;
    let (constraint_id, param_id) = dimension?;
    let p = row("parameters", param_id)?;
    let driver = p["name"].as_str()?;
    require(
        !driver.is_empty()
            && d["parameters"]
                .as_array()?
                .iter()
                .filter(|v| v["scope"] == p["scope"] && v["name"] == driver)
                .count()
                == 1,
    )?;
    let expr = &p["definition"]["value"];
    let dim = &p["kind"]["value"];
    let unit = unique(p["unit"].as_array()?.iter())?;
    require(
        p["owner"]["kind"] == "feature"
            && p["owner"]["value"] == owner
            && p["value"]["kind"] == "number"
            && p["native_options"].as_object()?.is_empty()
            && p["kind"]["kind"] == "quantity"
            && dim["length"] == 1
            && dim["angle"] == 0
            && dim["time"] == 0
            && dim["mass"] == 0
            && unit["symbol"] == "mm"
            && unit["power"] == 1
            && p["definition"]["kind"] == "expression"
            && expr["kind"] == "neutral"
            && expr["value"]["refs"].as_array()?.is_empty()
            && expr["value"]["measures"].as_array()?.is_empty(),
    )?;
    let nominal_mm = p["value"]["value"].as_f64()?;
    let literal = expr["value"]["text"]
        .as_str()?
        .strip_suffix("[mm]")?
        .trim()
        .parse::<f64>()
        .ok()?;
    require((literal - nominal_mm).abs() <= EPS && (nominal_mm - (hi - lo)).abs() <= EPS)?;
    Some(Constraint {
        driver: driver.to_owned(),
        parameter_id: param_id.to_owned(),
        constraint_id: constraint_id.to_owned(),
        projection_id: id,
        u_range: [u0, u1],
        v_range: [lo, hi],
        base_v: base,
        nominal_mm,
    })
}
