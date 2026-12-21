//! Closed axis-aligned rectangle, optionally contained by one other rectangle.
//! Both loops use authored shared endpoints. A contextual loop may translate
//! only if one gap per axis is fixed and the opposite one is a driven readout.
use super::*;

#[path = "constraints/free.rs"]
mod free;

#[path = "constraints/tab.rs"]
pub(super) mod capped;

struct Rect<'a> {
    corners: [Point; 4],
    sides: [&'a str; 4],
    points: [&'a str; 4],
}

impl Rect<'_> {
    fn span(&self, axis: usize) -> f64 {
        self.corners[2][axis] - self.corners[0][axis]
    }
}

type Roles<'a> = BTreeMap<(&'a str, &'a str), (&'a str, Point)>;

fn rectangle<'a>(lines: &[(&'a str, Point, Point)], roles: &mut Roles<'a>) -> Option<Rect<'a>> {
    if lines.len() != 4 {
        return None;
    }
    let [mut x, mut y] = lines[0].1;
    let (mut right, mut top) = (x, y);
    for &(_, a, b) in lines {
        for [u, v] in [a, b] {
            x = x.min(u);
            right = right.max(u);
            y = y.min(v);
            top = top.max(v);
        }
    }
    if right - x <= EPS || top - y <= EPS {
        return None;
    }
    let corners = [[x, y], [right, y], [right, top], [x, top]];
    let mut sides = [""; 4];
    let mut points = [""; 4];
    for &(id, a, b) in lines {
        let mut ends = [0; 2];
        for (k, (pos, role)) in [(a, "start"), (b, "end")].into_iter().enumerate() {
            let (point, p) = roles.remove(&(id, role))?;
            let i = only((0..4).filter(|&i| same(corners[i], pos)))?;
            if !same(pos, p) || (!points[i].is_empty() && points[i] != point) {
                return None;
            }
            ends[k] = i;
            points[i] = point;
        }
        let i = only((0..4).filter(|&i| ends.contains(&i) && ends.contains(&((i + 1) % 4))))?;
        if !sides[i].is_empty() {
            return None;
        }
        sides[i] = id;
    }
    if points.iter().collect::<BTreeSet<_>>().len() != 4 {
        return None;
    }
    Some(Rect {
        corners,
        sides,
        points,
    })
}

fn loops<'a>(
    d: &'a Value,
    sketch: &str,
    edges: &[String; 4],
    native: &mut Native<'a>,
) -> Option<Vec<Rect<'a>>> {
    let mut selected = edges.iter().map(String::as_str).collect::<BTreeSet<_>>();
    if selected.len() != 4 {
        return None;
    }
    let mut lines = [Vec::new(), Vec::new()];
    let mut roles = Roles::new();
    let mut records = BTreeSet::new();
    let mut incident = Vec::new();
    for e in d["sketch_entities"]
        .as_array()?
        .iter()
        .filter(|e| e["sketch"] == sketch)
    {
        let id = e["id"].as_str()?;
        let src = source_geometry(native.tables, native.stream, native.owner, e)?;
        let index = src["record_index"].as_u64()?;
        let def = &e["definition"];
        let data = &def["value"]["value"];
        if id.is_empty()
            || index == 0
            || !records.insert(index)
            || native.records.insert(id, index).is_some()
            || def["kind"] != "free"
            || e["centerline"] == true
            || !blank(&e["source_settings"])
        {
            return None;
        }
        match def["value"]["kind"].as_str()? {
            "line" => {
                if e["construction"] != false
                    || src["construction"] != false
                    || src["fixed"] != false
                    || !blank(&e["native_options"])
                    || !e["roles"].as_array()?.is_empty()
                {
                    return None;
                }
                let group = usize::from(!selected.remove(id));
                lines[group].push((id, uv(&data["start"])?, uv(&data["end"])?));
            }
            "point" => {
                let tags = e["native_options"].as_object()?;
                if !tags.keys().all(|k| k == "f3d:point_flags")
                    || src["depth"].as_f64()?.abs() > EPS
                {
                    return None;
                }
                let [a, b] = e["roles"].as_array()?.as_slice() else {
                    return None;
                };
                for role in [a, b] {
                    let key = (role["of"].as_str()?, role["role"]["kind"].as_str()?);
                    if roles.insert(key, (id, uv(data)?)).is_some() {
                        return None;
                    }
                }
                incident.push((a["of"].as_str()?, b["of"].as_str()?, src));
            }
            _ => return None,
        }
    }
    for (a, b, src) in incident {
        let [x, y] = src["companion"]["incident_curves"].as_array()?.as_slice() else {
            return None;
        };
        let pair = [x.as_u64()?, y.as_u64()?];
        if a == b
            || !pair.contains(native.records.get(a)?)
            || !pair.contains(native.records.get(b)?)
        {
            return None;
        }
    }
    let inner = rectangle(&lines[0], &mut roles)?;
    let mut out = vec![inner];
    if !lines[1].is_empty() {
        out.push(rectangle(&lines[1], &mut roles)?)
    }
    (selected.is_empty() && roles.is_empty()).then_some(out)
}

// Match each neutral annotation, native parameter and owner back to this
// sketch's scope. A driven gap never becomes an editable driver.
fn dimension(
    d: &Value,
    n: &Native<'_>,
    scope: &Value,
    owner: &str,
    c: &Value,
    nominal: f64,
) -> Result<(Driver, bool)> {
    let q = &c["relation"]["value"]["value"];
    let id = q["value"].as_str().context("missing dimension id")?;
    let p = row(d, "parameters", id).context("no unique dimension")?;
    let name = p["name"].as_str().context("missing dimension name")?;
    let src = row(
        n.tables,
        "design_parameters",
        p["native_ref"]
            .as_str()
            .context("missing native dimension")?,
    )
    .context("ambiguous native dimension")?;
    let owner_id = src["owner_record_index"]
        .as_u64()
        .context("missing parameter owner")?;
    let link = only(
        n.tables["design_parameter_owners"]
            .as_array()
            .context("missing owners")?
            .iter()
            .filter(|r| {
                r["record_index"] == owner_id
                    && r["id"]
                        .as_str()
                        .and_then(|s| s.rsplit_once(':'))
                        .is_some_and(|(s, _)| s == n.stream)
            }),
    )
    .context("no unique parameter owner")?;
    ensure!(
        nominal > EPS
            && q["kind"] == "parameter"
            && p["owner"]["kind"] == "feature"
            && p["owner"]["value"] == owner
            && free::owns_parameter(d, scope, owner, p)
            && link["scope_record_index"] == scope["record_index"]
            && link["parameter_record_index"] == src["record_index"]
            && src["record_index"].is_u64()
            && scope["reference_members"]
                .as_array()
                .is_some_and(|ids| ids.contains(&link["record_index"]))
            && link["evaluated_value"]
                .as_f64()
                .is_some_and(|v| (v * 10.0 - nominal).abs() <= EPS),
        "dimension does not belong to the active sketch"
    );
    if src["driven"] != true {
        return Ok((check_parameter(d, n, owner, &[c], nominal, false)?, false));
    }
    let annotation = c["native_ref"].as_str().context("missing readout")?;
    let role = &p["source_settings"]["f3d:role"]["value"]["value"];
    ensure!(
        p["definition"]["kind"] == "driven"
            && blank(&p["native_options"])
            && p["value"]["kind"] == "number"
            && p["value"]["value"]
                .as_f64()
                .is_some_and(|v| (v - nominal).abs() <= EPS)
            && p["source_settings"]["f3d:literal"]["value"]["value"] == src["expression"]
            && role
                .as_str()
                .is_some_and(|s| s.starts_with("Linear Dimension-"))
            && binding(n, p, &c["relation"], annotation, nominal).is_some(),
        "unsupported driven margin"
    );
    Ok((
        Driver {
            driver: name.to_owned(),
            parameter_id: id.to_owned(),
            nominal_mm: nominal,
            constraint_ids: vec![c["id"].as_str().context("missing readout id")?.to_owned()],
        },
        true,
    ))
}

fn active_scope<'a>(
    design: &'a Value,
    native_f3d: &'a Value,
    sketch: &str,
) -> Result<(&'a str, &'a Value, Native<'a>)> {
    let (owner, f) = active_sketch(design, sketch)?;
    let reference = f["native_ref"].as_str().context("sketch source")?;
    let stream = reference.rsplit_once(':').context("sketch stream")?.0;
    let scope =
        row(native_f3d, "design_parameter_scopes", reference).context("missing sketch scope")?;
    let flags = &scope["tail_flags"];
    ensure!(
        scope["kind"] == "Sketch"
            && scope["record_index"].is_u64()
            && match scope["product_owner"]["kind"].as_str() {
                Some("component") =>
                    f["component"].is_string() && scope["product_owner"]["value"] == f["component"],
                Some("document") =>
                    f.get("component").is_none() && scope["product_owner"].get("value").is_none(),
                _ => false,
            }
            && flags["no_result"] == false
            && flags["rolled_back"] == false
            && flags["unevaluated"] == false
            && flags["suppression"]
                .as_array()
                .is_some_and(|v| !v.is_empty() && v.iter().all(|b| b == false)),
        "unsupported or inactive sketch component"
    );
    let n = Native {
        tables: native_f3d,
        stream,
        owner: scope["entity_suffix"].as_u64().context("sketch owner")?,
        records: BTreeMap::new(),
        expected: BTreeSet::new(),
    };
    let groups = n.tables["design_dimension_locus_groups"]
        .as_array()
        .context("missing native constraint table")?;
    ensure!(
        !groups.iter().any(|r| r["owner_reference"] == n.owner
            && r["id"]
                .as_str()
                .and_then(|id| id.rsplit_once(':'))
                .is_some_and(|(s, _)| s == stream)),
        "additional native sketch constraints"
    );
    Ok((owner, scope, n))
}

pub(super) fn prove(
    design: &Value,
    native_f3d: &Value,
    sketch: &str,
    edges: &[String; 4],
    corners: [Point; 4],
) -> Result<SharpProof> {
    let (owner, scope, mut n) = active_scope(design, native_f3d, sketch)?;
    let rects = loops(design, sketch, edges, &mut n).context("unsupported rectangular boundary")?;
    let inner = &rects[0];
    ensure!(
        corners
            .into_iter()
            .zip(inner.corners)
            .all(|(a, b)| same(a, b)),
        "rectangle corners disagree"
    );
    let mut directions = BTreeSet::new();
    for r in &rects {
        for (i, side) in r.sides.iter().enumerate() {
            directions.insert((if i % 2 == 0 { "horizontal" } else { "vertical" }, *side));
        }
    }
    let mut pin = None;
    let mut spans = BTreeMap::new();
    let mut gaps = BTreeMap::new();
    let constraints = relations(design, sketch)?;
    for &c in &constraints {
        let rel = &c["relation"];
        let value = &rel["value"];
        let kind = rel["kind"].as_str().context("invalid constraint")?;
        match kind {
            "horizontal" | "vertical" => ensure!(
                value.get("b").is_none() && directions.remove(&(kind, target(&value["a"])?)),
                "unexpected side direction"
            ),
            "coincident" => {
                let (p, frame) = if value["b"]["kind"] == "frame" {
                    (&value["a"], &value["b"])
                } else {
                    (&value["b"], &value["a"])
                };
                let point = target(p)?;
                let k = inner
                    .points
                    .iter()
                    .position(|&id| id == point)
                    .context("unknown pin")?;
                ensure!(
                    frame["kind"] == "frame"
                        && frame["value"] == "origin"
                        && same(inner.corners[k], [0.0, 0.0])
                        && pin
                            .replace((k, c["id"].as_str().context("pin id")?.to_owned()))
                            .is_none(),
                    "ambiguous pin"
                );
            }
            "distance" => {
                let (a, b) = (target(&value["a"])?, target(&value["b"])?);
                let mode = value["along"]["kind"]
                    .as_str()
                    .context("distance direction")?;
                if mode == "aligned" {
                    let outer = rects.get(1).context("unexpected offset")?;
                    let k = only((0..4).filter(|&k| {
                        [a, b].contains(&inner.sides[k]) && [a, b].contains(&outer.sides[k])
                    }))
                    .context("unmatched gap")?;
                    ensure!(gaps.insert(k, c).is_none(), "duplicate margin");
                } else {
                    let axis = match mode {
                        "horizontal" => 0,
                        "vertical" => 1,
                        _ => bail!("non-axial distance"),
                    };
                    let (r, i, j) = only(rects.iter().enumerate().filter_map(|(k, r)| {
                        Some((
                            k,
                            r.points.iter().position(|&id| id == a)?,
                            r.points.iter().position(|&id| id == b)?,
                        ))
                    }))
                    .context("unsupported span endpoints")?;
                    ensure!(
                        i != j
                            && (rects[r].corners[i][1 - axis] - rects[r].corners[j][1 - axis])
                                .abs()
                                <= EPS
                            && spans.insert((r, axis), c).is_none(),
                        "inconsistent span"
                    );
                }
            }
            _ => bail!("unsupported rectangle constraint {kind}"),
        }
    }
    ensure!(directions.is_empty(), "unconstrained rectangle sides");
    let (pinned_corner, constraint_id, datum) = match pin {
        Some((corner, id)) => (Some(corner), Some(id), None),
        None => {
            ensure!(
                rects.len() == 1 && spans.len() == 2 && gaps.is_empty(),
                "ambiguous free sketch"
            );
            let point = free::datum(
                design,
                &n,
                scope,
                &constraints,
                inner,
                [
                    *spans.get(&(0, 0)).context("missing width")?,
                    *spans.get(&(0, 1)).context("missing height")?,
                ],
            )?;
            (None, None, Some(point))
        }
    };
    let mut names = BTreeSet::new();
    let mut read = |c: &Value, v: f64, driven: bool| -> Result<Driver> {
        let (driver, state) = dimension(design, &n, scope, owner, c, v)?;
        ensure!(
            driven == state && names.insert(driver.driver.clone()),
            "inconsistent driver identity"
        );
        Ok(driver)
    };
    let mut span = |r: usize, axis: usize| {
        read(
            spans.get(&(r, axis)).context("missing span")?,
            rects[r].span(axis),
            false,
        )
    };
    let width_witness = span(0, 0)?;
    let height_witness = span(0, 1)?;
    let support = if let Some(outer) = rects.get(1) {
        let width = span(1, 0)?;
        let height = span(1, 1)?;
        let mut pair = |axis: usize| -> Result<(usize, Driver, Driver)> {
            let (lo, hi) = if axis == 0 { (3, 1) } else { (0, 2) };
            let a = *gaps.get(&lo).context("missing low margin")?;
            let b = *gaps.get(&hi).context("missing high margin")?;
            let low = inner.corners[0][axis] - outer.corners[0][axis];
            let high = outer.corners[2][axis] - inner.corners[2][axis];
            let p = a["relation"]["value"]["value"]["value"]
                .as_str()
                .context("margin reference")?;
            let low_driven = row(design, "parameters", p).context("margin parameter")?["definition"]
                ["kind"]
                == "driven";
            let left = read(a, low, low_driven)?;
            let right = read(b, high, !low_driven)?;
            Ok(if low_driven {
                (hi, right, left)
            } else {
                (lo, left, right)
            })
        };
        let (sx, mx, rx) = pair(0)?;
        let (sy, my, ry) = pair(1)?;
        Some(Support {
            width,
            height,
            fixed_margins: [mx, my],
            fixed_sides: [sx, sy],
            measured_margin_ids: [rx.parameter_id, ry.parameter_id],
            measured_constraint_ids: [rx.constraint_ids[0].clone(), ry.constraint_ids[0].clone()],
        })
    } else {
        None
    };
    Ok(SharpProof {
        width_witness,
        height_witness,
        pinned_corner,
        constraint_id,
        datum,
        max_width_mm: support
            .as_ref()
            .map(|s| s.width.nominal_mm - s.fixed_margins[0].nominal_mm),
        max_height_mm: support
            .as_ref()
            .map(|s| s.height.nominal_mm - s.fixed_margins[1].nominal_mm),
        support,
    })
}
