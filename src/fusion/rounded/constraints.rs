//! Evidence for the independent dimensions of sharp and rounded rectangles.
//! Corner order is SW, SE, NE, NW. A width or height matching a bounding
//! box is only a witness until the native point-on-line links are proven.
use anyhow::{Context, Result, bail, ensure};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

#[path = "sharp.rs"]
mod rectangular;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SharpProof {
    pub width_witness: Driver,
    pub height_witness: Driver,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pinned_corner: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub constraint_id: Option<String>,
    /// For a freely translating sketch, the point shared by both span dimensions.
    /// Preserving it on edit is a projection convention, not a source constraint.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum: Option<Endpoint>,
    /// Strict bounds. Equality would make one margin zero and change the profile.
    pub max_width_mm: Option<f64>,
    pub max_height_mm: Option<f64>,
    pub support: Option<Support>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Endpoint {
    pub corner: usize,
    pub entity_id: String,
    pub position_mm: [f64; 2],
}

/// Independent dimensions for a circular end located by a second rectangle.
/// Both sets of side IDs are ordered south, east, north, west.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TabProof {
    pub main: SharpProof,
    pub offsets: [Driver; 2],
    pub diameter: Driver,
    pub sides: [String; 4],
    pub offset_sides: [String; 4],
    pub circle: String,
    pub center_mm: [f64; 2],
    pub corners: [[f64; 2]; 4],
    pub center_constraint_id: String,
}

pub(super) fn tab(design: &Value, native_f3d: &Value, sketch: &str) -> Result<TabProof> {
    rectangular::capped::prove(design, native_f3d, sketch)
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Support {
    pub width: Driver,
    pub height: Driver,
    /// Horizontal then vertical gap. Sides are indexed south, east, north, west.
    pub fixed_margins: [Driver; 2],
    pub fixed_sides: [usize; 2],
    pub measured_margin_ids: [String; 2],
    pub measured_constraint_ids: [String; 2],
}

pub(super) fn sharp(
    design: &Value,
    native_f3d: &Value,
    sketch: &str,
    edges: &[String; 4],
    corners: [Point; 4],
) -> Result<SharpProof> {
    rectangular::prove(design, native_f3d, sketch, edges, corners)
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Driver {
    pub driver: String,
    pub parameter_id: String,
    pub constraint_ids: Vec<String>,
    pub nominal_mm: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Anchor {
    pub corner: usize,
    pub constraint_id: String,
    pub locus_ids: [String; 6],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Proof {
    pub radii: [Driver; 4],
    pub width_witness: Driver,
    pub height_witness: Driver,
    pub anchor: Option<Anchor>,
}

type Point = [f64; 2];
const EPS: f64 = 1e-8;

fn same(a: Point, b: Point) -> bool {
    libm::hypot(a[0] - b[0], a[1] - b[1]) <= EPS
}

fn uv(p: &Value) -> Option<Point> {
    Some([p["u"].as_f64()?, p["v"].as_f64()?])
}

fn only<T>(mut xs: impl Iterator<Item = T>) -> Option<T> {
    let x = xs.next()?;
    xs.next().is_none().then_some(x)
}

fn row<'a>(d: &'a Value, table: &str, id: &str) -> Option<&'a Value> {
    only(d[table].as_array()?.iter().filter(|x| x["id"] == id))
}

fn blank(x: &Value) -> bool {
    x.as_object().is_some_and(|o| o.is_empty())
}

// Equal nominal radii cannot distinguish corners. Follow the annotation's
// operands back to sketch geometry and its owner back to the native parameter.
fn binding(
    native: &Native<'_>,
    p: &Value,
    relation: &Value,
    annotation: &str,
    literal: f64,
) -> Option<()> {
    let parameter = p["native_ref"].as_str()?;
    let src = row(native.tables, "design_parameters", parameter)?;
    let frame = row(
        native.tables,
        "design_dimension_annotation_frames",
        annotation,
    )?;
    let owner = frame["governing_owner_record_index"].as_u64()?;
    let expression = src["expression"]
        .as_str()?
        .strip_suffix("mm")?
        .trim()
        .parse::<f64>()
        .ok()?;
    // Fusion stores evaluated lengths in centimetres, even for mm literals.
    let evaluated = src["evaluated_value"].as_f64()? * 10.0;
    if parameter.rsplit_once(':')?.0 != native.stream
        || annotation.rsplit_once(':')?.0 != native.stream
        || frame["owner_reference"] != native.owner
        || src["owner_record_index"] != owner
        || src["kind"] != "dimension"
        || src["unit"] != "mm"
        || src["name"] != p["name"]
        || src["source_kind"] != p["source_settings"]["f3d:role"]["value"]["value"]
        || !expression.is_finite()
        || (expression - literal).abs() > EPS
        || (evaluated - literal).abs() > EPS
    {
        return None;
    }
    let value = &relation["value"];
    let mut expected = if relation["kind"] == "radial" {
        vec![*native.records.get(value["of"].as_str()?)?]
    } else {
        vec![
            *native.records.get(value["a"]["value"].as_str()?)?,
            *native.records.get(value["b"]["value"].as_str()?)?,
        ]
    };
    let (header, operands) = frame["operands"].as_array()?.split_first()?;
    if header["geometry_record_index"] != 0 {
        return None;
    }
    let mut operands = operands
        .iter()
        .map(|x| x["geometry_record_index"].as_u64())
        .collect::<Option<Vec<_>>>()?;
    let mut members = frame["return_members"]
        .as_array()?
        .iter()
        .map(Value::as_u64)
        .collect::<Option<Vec<_>>>()?;
    expected.sort_unstable();
    operands.sort_unstable();
    members.sort_unstable();
    (expected == operands && expected == members).then_some(())
}

fn check_parameter(
    design: &Value,
    evidence: &Native<'_>,
    owner: &str,
    records: &[&Value],
    nominal: f64,
    radial: bool,
) -> Result<Driver> {
    let first = records.first().context("no dimensional constraint")?;
    let parameter = &first["relation"]["value"]["value"];
    ensure!(parameter["kind"] == "parameter", "non-parameter dimension");
    let id = parameter["value"].as_str().context("no parameter id")?;
    let p = row(design, "parameters", id).context("ambiguous dimension parameter")?;
    let name = p["name"].as_str().context("no dimension name")?;
    ensure!(
        !name.is_empty()
            && only(
                design["parameters"]
                    .as_array()
                    .context("missing parameters")?
                    .iter()
                    .filter(|v| v["scope"] == p["scope"] && v["name"] == name)
            )
            .is_some(),
        "ambiguous dimension name"
    );
    let quantity = &p["kind"]["value"];
    let expr = &p["definition"]["value"];
    let unit =
        only(p["unit"].as_array().context("missing unit")?.iter()).context("non-simple unit")?;
    ensure!(
        p["owner"]["kind"] == "feature"
            && p["owner"]["value"] == owner
            && p["kind"]["kind"] == "quantity"
            && quantity["length"] == 1
            && quantity["mass"] == 0
            && quantity["time"] == 0
            && quantity["angle"] == 0
            && unit["symbol"] == "mm"
            && unit["power"] == 1
            && p["value"]["kind"] == "number"
            && p["definition"]["kind"] == "expression"
            && expr["kind"] == "neutral"
            && expr["value"]["refs"].as_array().is_some_and(Vec::is_empty)
            && expr["value"]["measures"]
                .as_array()
                .is_some_and(Vec::is_empty)
            && blank(&p["native_options"]),
        "non-independent dimension {name}"
    );
    let settings = p["source_settings"]
        .as_object()
        .context("parameter settings")?;
    if !settings.is_empty() {
        let role = &p["source_settings"]["f3d:role"];
        let kind = if first["relation"]["kind"] == "radial"
            && first["relation"]["value"]["measure"] == "diameter"
        {
            "Diameter Dimension-"
        } else if radial {
            "Radial Dimension-"
        } else {
            "Linear Dimension-"
        };
        ensure!(
            settings.len() == 1
                && role["kind"] == "text"
                && role["value"]["kind"] == "literal"
                && role["value"]["value"]
                    .as_str()
                    .is_some_and(|s| s.starts_with(kind)),
            "inconsistent dimension role {name}"
        );
    }
    let literal = expr["value"]["text"]
        .as_str()
        .and_then(|s| s.strip_suffix("[mm]"))
        .context("expected millimetre literal")?
        .trim()
        .parse::<f64>()?;
    let cached = p["value"]["value"]
        .as_f64()
        .context("missing cached dimension")?;
    ensure!(
        literal > 0.0
            && cached > 0.0
            && (literal - cached).abs() <= EPS
            && (literal - nominal).abs() <= EPS,
        "dimension and solved geometry differ for {name}"
    );

    // One annotation may have a second decoding of its locus pair. Retain
    // both identities only when they are the same relation at the same record.
    let mut source = None;
    let mut kinds = BTreeSet::new();
    let mut annotation = None;
    let mut constraint_ids = Vec::new();
    for c in records {
        let native = c["native_ref"]
            .as_str()
            .context("missing dimension source")?;
        let (head, offset) = native.rsplit_once('#').context("missing record offset")?;
        let (stream, kind) = head.rsplit_once(':').context("missing record type")?;
        if kind == "design-dimension-annotation-frame" {
            annotation = Some(native);
        }
        let pair_kind = if radial {
            "design-dimension-null-locus-pair"
        } else {
            "design-dimension-locus-pair"
        };
        ensure!(
            c["relation"] == first["relation"]
                && (kind == "design-dimension-annotation-frame" || kind == pair_kind)
                && kinds.insert(kind)
                && source.get_or_insert((stream, offset)) == &(stream, offset),
            "conflicting dimension evidence"
        );
        constraint_ids.push(c["id"].as_str().context("missing dimension id")?.to_owned());
    }
    binding(
        evidence,
        p,
        &first["relation"],
        annotation.context("missing dimension annotation")?,
        literal,
    )
    .with_context(|| format!("native geometry or owner mismatch for {name}"))?;
    constraint_ids.sort();
    Ok(Driver {
        driver: name.to_owned(),
        parameter_id: id.to_owned(),
        constraint_ids,
        nominal_mm: literal,
    })
}

struct Boundary<'a> {
    // Side i joins corners i and (i+1)%4. IDs refer to the decoded sketch.
    sides: [&'a str; 4],
    arcs: [&'a str; 4],
    witnesses: BTreeMap<&'a str, usize>,
    entities: BTreeMap<&'a str, &'a Value>,
}

fn boundary<'a>(
    design: &'a Value,
    sketch: &str,
    edges: &[String; 8],
    corners: [Point; 4],
    radii: [f64; 4],
) -> Result<Boundary<'a>> {
    let [[x0, y0], se, [x1, y1], nw] = corners;
    ensure!(
        x1 > x0 && y1 > y0 && same(se, [x1, y0]) && same(nw, [x0, y1]),
        "invalid corner order"
    );
    let mut centers = [[0.0; 2]; 4];
    let mut entry = centers;
    let mut exit = centers;
    for i in 0..4 {
        let [x, y] = corners[i];
        let r = radii[i];
        let width = if i % 2 == 0 { x1 - x0 } else { y1 - y0 };
        ensure!(
            r > EPS && r + radii[(i + 1) % 4] + EPS < width,
            "collapsed rounded side"
        );
        let cx = if i == 0 || i == 3 { x + r } else { x - r };
        let cy = if i < 2 { y + r } else { y - r };
        centers[i] = [cx, cy];
        let (h, v) = ([cx, y], [x, cy]);
        (entry[i], exit[i]) = if i % 2 == 0 { (v, h) } else { (h, v) };
    }
    let mut g = Boundary {
        sides: [""; 4],
        arcs: [""; 4],
        witnesses: BTreeMap::new(),
        entities: BTreeMap::new(),
    };
    let mut roles = BTreeMap::new();
    let mut points = Vec::new();
    let mut selected: BTreeSet<_> = edges.iter().map(String::as_str).collect();
    ensure!(selected.len() == 8, "duplicate selected edge");
    for e in design["sketch_entities"]
        .as_array()
        .context("missing entities")?
        .iter()
        .filter(|e| e["sketch"] == sketch)
    {
        let id = e["id"].as_str().context("unnamed entity")?;
        let def = &e["definition"];
        ensure!(
            !id.is_empty()
                && g.entities.insert(id, e).is_none()
                && def["kind"] == "free"
                && blank(&e["source_settings"])
                && e["centerline"] != true,
            "unexpected sketch entity"
        );
        let curve = &def["value"];
        let data = &curve["value"];
        if curve["kind"] == "point" {
            ensure!(
                e["native_options"]
                    .as_object()
                    .is_some_and(|obj| obj.keys().all(|k| k == "f3d:point_flags")),
                "unsupported point options"
            );
            points.push((id, &e["roles"], uv(data).context("point coordinates")?));
            continue;
        }
        ensure!(
            selected.remove(id)
                && e["construction"] == false
                && blank(&e["native_options"])
                && e["roles"].as_array().is_some_and(Vec::is_empty),
            "non-boundary geometry"
        );
        let (start, end) = if curve["kind"] == "line" {
            let a = uv(&data["start"]).context("line start")?;
            let b = uv(&data["end"]).context("line end")?;
            let i = only((0..4).filter(|&i| {
                let (p, q) = (exit[i], entry[(i + 1) % 4]);
                (same(a, p) && same(b, q)) || (same(a, q) && same(b, p))
            }))
            .context("unexpected side endpoints")?;
            ensure!(g.sides[i].is_empty(), "duplicate side");
            g.sides[i] = id;
            (a, b)
        } else {
            ensure!(curve["kind"] == "arc", "expected a corner arc");
            let center = uv(&data["center"]).context("arc center")?;
            let radius = data["radius"].as_f64().context("arc radius")?;
            let from = data["start"].as_f64().context("arc start")?;
            let to = data["end"].as_f64().context("arc end")?;
            let i = only(
                (0..4).filter(|&i| same(center, centers[i]) && (radius - radii[i]).abs() <= EPS),
            )
            .context("unexpected corner radius or center")?;
            let sample = |a: f64| {
                [
                    center[0] + radius * libm::cos(a),
                    center[1] + radius * libm::sin(a),
                ]
            };
            ensure!(
                g.arcs[i].is_empty()
                    && (to - from - std::f64::consts::FRAC_PI_2).abs() <= EPS
                    && same(sample(from), entry[i])
                    && same(sample(to), exit[i]),
                "unexpected arc span"
            );
            g.arcs[i] = id;
            roles.insert((id, "center"), center);
            (entry[i], exit[i])
        };
        roles.insert((id, "start"), start);
        roles.insert((id, "end"), end);
    }
    ensure!(
        selected.is_empty()
            && points.len() == 15
            && !g.arcs.contains(&"")
            && !g.sides.contains(&""),
        "incomplete rounded boundary"
    );

    let mut virtual_corners = BTreeSet::new();
    for (id, attachments, point) in points {
        let links = attachments.as_array().context("point attachments")?;
        if links.is_empty() {
            let i = only((0..4).filter(|&i| same(point, corners[i])))
                .context("unknown reference point")?;
            ensure!(virtual_corners.insert(i), "duplicate corner witness");
            g.witnesses.insert(id, i);
            continue;
        }
        let mut attached = BTreeSet::new();
        for link in links {
            let edge = link["of"].as_str().context("point edge")?;
            let role = link["role"]["kind"].as_str().context("point role")?;
            let expected = roles
                .remove(&(edge, role))
                .context("unknown or duplicate endpoint role")?;
            ensure!(
                same(expected, point)
                    && attached.insert(edge)
                    && ((role == "center" && links.len() == 1)
                        || (role != "center" && links.len() == 2)),
                "inconsistent endpoint roles"
            );
        }
        ensure!(
            attached.iter().filter(|id| g.arcs.contains(id)).count() == 1,
            "missing arc attachment"
        );
    }
    ensure!(
        roles.is_empty() && g.witnesses.len() == 3,
        "missing point roles"
    );
    Ok(g)
}

// Map the source records once. Record numbers are local to a stream.
struct Native<'a> {
    tables: &'a Value,
    stream: &'a str,
    owner: u64,
    records: BTreeMap<&'a str, u64>,
    expected: BTreeSet<(u64, u64, u64)>,
}

fn source_geometry<'a>(
    native: &'a Value,
    stream: &str,
    owner: u64,
    entity: &Value,
) -> Option<&'a Value> {
    let reference = entity["native_ref"].as_str()?;
    let kind = entity["definition"]["value"]["kind"].as_str()?;
    let table = if kind == "point" {
        "sketch_points"
    } else {
        "sketch_curve_identities"
    };
    let src = row(native, table, reference)?;
    if reference.rsplit_once(':')?.0 != stream
        || src["owner_reference"] != owner
        || src["fixed"] == true
        || src["construction"] == true
    {
        return None;
    }
    let data = &entity["definition"]["value"]["value"];
    let geom = &src["geometry"];
    let xyz = |p: &Value| {
        if p["z"].as_f64()?.abs() > EPS {
            return None;
        }
        Some([p["x"].as_f64()?, p["y"].as_f64()?])
    };
    let matches = if table == "sketch_points" {
        same(uv(&src["coordinates"])?, uv(data)?)
    } else if matches!(kind, "arc" | "circle") {
        geom["kind"] == "arc"
            && same(xyz(&geom["center"])?, uv(&data["center"])?)
            && (geom["radius"].as_f64()? - data["radius"].as_f64()?).abs() <= EPS
            && (kind == "arc"
                || ((geom["end_angle"].as_f64()?
                    - geom["start_angle"].as_f64()?
                    - std::f64::consts::TAU)
                    .abs()
                    <= EPS
                    && geom["normal"]["x"].as_f64()?.abs() <= EPS
                    && geom["normal"]["y"].as_f64()?.abs() <= EPS
                    && (geom["normal"]["z"].as_f64()? - 1.).abs() <= EPS))
    } else {
        geom["kind"] == "line"
            && same(xyz(&geom["start"])?, uv(&data["start"])?)
            && same(xyz(&geom["end"])?, uv(&data["end"])?)
    };
    if !matches {
        return None;
    }
    Some(src)
}

fn evidence<'a>(native: &'a Value, g: &Boundary<'a>) -> Option<Native<'a>> {
    let first_entity: &'a Value = g.entities.get(g.sides[0]).copied()?;
    let first = first_entity["native_ref"].as_str()?;
    let stream = first.rsplit_once(':')?.0;
    let owner = row(native, "sketch_curve_identities", first)?["owner_reference"].as_u64()?;
    let record = |id: &str| {
        source_geometry(native, stream, owner, g.entities.get(id)?)?["record_index"].as_u64()
    };
    let mut used = BTreeSet::new();
    let mut sides = [0; 4];
    for (index, id) in g.sides.iter().enumerate() {
        sides[index] = record(id)?;
        if !used.insert(sides[index]) {
            return None;
        }
    }
    let mut expected = BTreeSet::new();
    let mut records = BTreeMap::new();
    for (id, i) in g
        .witnesses
        .iter()
        .map(|(&id, &i)| (id, i))
        .chain(g.arcs.iter().copied().enumerate().map(|(i, id)| (id, i)))
    {
        let point = g.witnesses.contains_key(id);
        let r = record(id)?;
        if r == 0 || !used.insert(r) {
            return None;
        }
        records.insert(id, r);
        for side in [sides[i], sides[(i + 3) % 4]] {
            // Native owner role 1 joins the point to its supporting line.
            // Role 256 joins the tangent line and the arc.
            expected.insert(if point {
                (1u64, r, side)
            } else {
                (256u64, side, r)
            });
        }
    }
    Some(Native {
        tables: native,
        stream,
        owner,
        records,
        expected,
    })
}

// The neutral sketch contains three untrimmed corner points but no endpoint
// roles tying them to the trimmed lines. The native support loci supply that
// missing incidence.
fn support_anchor(native: Native<'_>, corner: usize, constraint_id: &str) -> Option<Anchor> {
    let Native {
        tables,
        stream,
        owner,
        mut expected,
        ..
    } = native;
    let mut loci = Vec::new();
    let mut seen = BTreeSet::new();
    for group in tables["design_dimension_locus_groups"]
        .as_array()?
        .iter()
        .filter(|g| g["owner_reference"] == owner)
    {
        let id = group["id"].as_str()?;
        if id.rsplit_once(':')?.0 != stream {
            continue;
        }
        let [a, b] = group["loci"].as_array()?.as_slice() else {
            return None;
        };
        let role = group["owner_role"].as_u64()?;
        let x = a["geometry_record_index"].as_u64()?;
        let y = b["geometry_record_index"].as_u64()?;
        let members = group["return_members"].as_array()?;
        if !seen.insert(id)
            || group["state"] != 0
            || group["unknown_constraint_bits"] != 0
            || only(group["constraint_kinds"].as_array()?.iter())? != "coincident"
            || members.len() != 2
            || members[0] != x
            || members[1] != y
            || !expected.remove(&(role, x, y))
        {
            return None;
        }
        if role == 1 {
            loci.push(id.to_owned());
        }
    }
    if !expected.is_empty() {
        return None;
    }
    loci.sort();
    Some(Anchor {
        corner,
        constraint_id: constraint_id.to_owned(),
        locus_ids: loci.try_into().ok()?,
    })
}

fn target(x: &Value) -> Result<&str> {
    ensure!(x["kind"] == "entity", "expected an entity reference");
    x["value"].as_str().context("invalid entity reference")
}

fn active_sketch<'a>(design: &'a Value, sketch: &str) -> Result<(&'a str, &'a Value)> {
    let s = row(design, "sketches", sketch).context("missing or ambiguous sketch")?;
    let owner = s["owner"].as_str().context("missing sketch owner")?;
    let f = row(design, "features", owner).context("missing or ambiguous owner")?;
    ensure!(
        s["solve"]["status"] == "current"
            && s["loops"].as_array().is_some_and(Vec::is_empty)
            && blank(&s["source_settings"])
            && blank(&s["native_options"])
            && f["definition"]["operation"]["kind"] == "sketch"
            && f["definition"]["operation"]["value"] == sketch
            && f["suppressed"]["kind"] == "literal"
            && f["suppressed"]["value"] == false,
        "inactive or unresolved sketch"
    );
    Ok((owner, f))
}

fn relations<'a>(design: &'a Value, sketch: &str) -> Result<Vec<&'a Value>> {
    let mut ids = BTreeSet::new();
    let mut rows = Vec::new();
    for c in design["sketch_constraints"]
        .as_array()
        .context("missing constraints")?
        .iter()
        .filter(|c| c["sketch"] == sketch)
    {
        let id = c["id"].as_str().context("missing constraint id")?;
        ensure!(
            !id.is_empty()
                && ids.insert(id)
                && blank(&c["native_options"])
                && blank(&c["source_settings"])
                && c.as_object().is_some_and(|o| o.keys().all(|k| matches!(
                    k.as_str(),
                    "id" | "sketch"
                        | "relation"
                        | "native_ref"
                        | "native_options"
                        | "source_settings"
                ))),
            "unsupported sketch constraint metadata"
        );
        rows.push(c);
    }
    Ok(rows)
}

pub(super) fn constraints(
    design: &Value,
    native_f3d: &Value,
    sketch: &str,
    edges: &[String; 8],
    corners: [Point; 4],
    radii: [f64; 4],
) -> Result<Proof> {
    let (owner, _) = active_sketch(design, sketch)?;
    let g = boundary(design, sketch, edges, corners, radii)?;
    let native = evidence(native_f3d, &g).context("missing or inconsistent native geometry")?;
    let mut directions = BTreeSet::new();
    let mut tangencies = BTreeSet::new();
    for i in 0..4 {
        directions.insert((
            if i % 2 == 0 { "horizontal" } else { "vertical" },
            g.sides[i],
        ));
        tangencies.insert((g.sides[i], g.arcs[i]));
        tangencies.insert((g.sides[(i + 3) % 4], g.arcs[i]));
    }
    let mut origin = None;
    let mut dimensions: [Vec<&Value>; 6] = Default::default();
    let mut pairs = [None, None];
    for c in relations(design, sketch)? {
        let id = c["id"].as_str().context("missing constraint id")?;
        let rel = &c["relation"];
        let kind = rel["kind"].as_str().context("missing constraint kind")?;
        let pair = &rel["value"];
        match kind {
            "horizontal" | "vertical" => {
                ensure!(
                    pair.get("b").is_none() && directions.remove(&(kind, target(&pair["a"])?)),
                    "invalid side orientation"
                );
            }
            "tangent" => {
                let (a, b) = (target(&pair["a"])?, target(&pair["b"])?);
                ensure!(
                    tangencies.remove(&(a, b)) || tangencies.remove(&(b, a)),
                    "unexpected tangency"
                );
            }
            "coincident" => {
                let a = &pair["a"];
                let b = &pair["b"];
                let (point, frame) = if b["kind"] == "frame" {
                    (target(a)?, b)
                } else {
                    (target(b)?, a)
                };
                let index = *g
                    .witnesses
                    .get(point)
                    .context("anchor does not reference a corner point")?;
                ensure!(
                    frame["kind"] == "frame"
                        && frame["value"] == "origin"
                        && same(corners[index], [0.0, 0.0])
                        && origin.replace((index, id)).is_none(),
                    "ambiguous anchor"
                );
            }
            "radial" => {
                let arc = pair["of"].as_str().context("missing arc reference")?;
                let index = g
                    .arcs
                    .iter()
                    .position(|&id| id == arc)
                    .context("radius refers to an unknown arc")?;
                ensure!(pair["measure"] == "radius", "unsupported radial measure");
                dimensions[index].push(c);
            }
            "distance" => {
                let a = *g
                    .witnesses
                    .get(target(&pair["a"])?)
                    .context("missing start witness")?;
                let b = *g
                    .witnesses
                    .get(target(&pair["b"])?)
                    .context("missing end witness")?;
                let axis = match pair["along"]["kind"].as_str() {
                    Some("horizontal") => 0,
                    Some("vertical") => 1,
                    _ => bail!("non-axial dimension"),
                };
                ensure!(
                    a != b
                        && (corners[a][1 - axis] - corners[b][1 - axis]).abs() <= EPS
                        && pairs[axis].get_or_insert([a, b]) == &[a, b],
                    "inconsistent corner witnesses"
                );
                dimensions[4 + axis].push(c);
            }
            _ => bail!("unsupported rounded sketch relation {kind}"),
        }
    }
    ensure!(
        directions.is_empty() && tangencies.is_empty(),
        "incomplete rounded sketch constraints"
    );
    let (corner, constraint_id) = origin.context("missing anchor")?;
    ensure!(
        pairs.iter().all(|p| p.is_some_and(|p| p.contains(&corner))),
        "dimensions do not share the fixed corner"
    );
    let mut drivers = Vec::new();
    let mut names = BTreeSet::new();
    for (i, records) in dimensions.iter().enumerate() {
        let nominal = if i < 4 {
            radii[i]
        } else {
            corners[2][i - 4] - corners[0][i - 4]
        };
        let driver = check_parameter(design, &native, owner, records, nominal, i < 4)?;
        ensure!(
            names.insert(driver.driver.clone()),
            "shared dimension driver"
        );
        drivers.push(driver);
    }
    let height_witness = drivers.pop().context("missing height")?;
    let width_witness = drivers.pop().context("missing width")?;
    Ok(Proof {
        radii: drivers.try_into().ok().context("incorrect radius count")?,
        width_witness,
        height_witness,
        anchor: support_anchor(native, corner, constraint_id),
    })
}
