//! Two dimensioned rectangles share one topological vertex. The circle is
//! attached to the opposite vertex of the smaller rectangle by coincidence.
//! Equal radius, offsets and half-height are a condition on this projection.
//! No equality or tangency constraint between those dimensions is inferred.
use super::*;

struct Diagram<'a> {
    rectangles: [Rect<'a>; 2],
    junction: &'a str,
    circle: &'a str,
    center_point: &'a str,
    center: Point,
    radius: f64,
}

fn diagram<'a>(d: &'a Value, sketch: &str, n: &mut Native<'a>) -> Option<Diagram<'a>> {
    let mut lines = Vec::new();
    let mut vertices = Vec::new();
    let mut records = BTreeSet::new();
    let mut circle = None;
    for e in d["sketch_entities"]
        .as_array()?
        .iter()
        .filter(|e| e["sketch"] == sketch)
    {
        let id = e["id"].as_str()?;
        let src = source_geometry(n.tables, n.stream, n.owner, e)?;
        let record = src["record_index"].as_u64()?;
        if id.is_empty()
            || record == 0
            || !records.insert(record)
            || n.records.insert(id, record).is_some()
            || e["definition"]["kind"] != "free"
            || e["centerline"] == true
            || !blank(&e["source_settings"])
        {
            return None;
        }
        let def = &e["definition"]["value"];
        let g = &def["value"];
        if def["kind"] == "point" {
            if !e["native_options"].as_object()?.is_empty() || src["depth"].as_f64()?.abs() > EPS {
                return None;
            }
            vertices.push((id, uv(g)?, e["roles"].as_array()?, src));
            continue;
        }
        if e["construction"] != false
            || src["construction"] != false
            || !blank(&e["native_options"])
            || !e["roles"].as_array()?.is_empty()
        {
            return None;
        }
        if def["kind"] == "line" && src["fixed"] == false {
            lines.push((id, uv(&g["start"])?, uv(&g["end"])?));
        } else if def["kind"] == "circle" && circle.is_none() {
            circle = Some((id, uv(&g["center"])?, g["radius"].as_f64()?));
        } else {
            return None;
        }
    }
    let (circle, center, radius) = circle?;
    if lines.len() != 8 || vertices.len() != 8 || radius <= EPS {
        return None;
    }
    let mut junction = None;
    let mut center_point = None;
    let mut links = Vec::new();
    let mut roles = Roles::new();
    for (id, p, row, src) in vertices {
        let mut edges = BTreeSet::new();
        let incident = src["companion"]["incident_curves"].as_array()?;
        if incident.len() != row.len() {
            return None;
        }
        for link in row {
            let edge = link["of"].as_str()?;
            let role = link["role"]["kind"].as_str()?;
            let index = *n.records.get(edge)?;
            if !edges.insert(edge) || !incident.iter().any(|r| r == index) {
                return None;
            }
            if edge == circle {
                if row.len() != 1
                    || role != "center"
                    || !same(center, p)
                    || center_point.replace(id).is_some()
                {
                    return None;
                }
            } else if !matches!(role, "start" | "end")
                || roles.insert((edge, role), (id, p)).is_some()
            {
                return None;
            }
        }
        match row.as_slice() {
            [_] if edges.contains(circle) => {}
            [a, b] => links.push((a["of"].as_str()?, b["of"].as_str()?)),
            [_, _, _, _] if junction.replace(id).is_none() => {}
            _ => return None,
        }
    }
    // Cut only the unique valence-four junction. The remaining authored
    // endpoint incidences must partition the sides into two closed cycles.
    let mut first = BTreeSet::from([lines[0].0]);
    loop {
        let count = first.len();
        for &(a, b) in &links {
            if first.contains(a) || first.contains(b) {
                first.extend([a, b]);
            }
        }
        if count == first.len() {
            break;
        }
    }
    let (one, two): (Vec<_>, Vec<_>) = lines.into_iter().partition(|(id, _, _)| first.contains(id));
    let rectangles = [rectangle(&one, &mut roles)?, rectangle(&two, &mut roles)?];
    if !roles.is_empty() {
        return None;
    }
    Some(Diagram {
        rectangles,
        junction: junction?,
        circle,
        center_point: center_point?,
        center,
        radius,
    })
}

fn axis_pair(rects: &[Rect<'_>; 2], a: &str, b: &str, axis: usize) -> Option<usize> {
    only((0..2).filter(|&k| {
        let r = &rects[k];
        a != b
            && (axis..4)
                .step_by(2)
                .any(|i| [a, b].contains(&r.points[i]) && [a, b].contains(&r.points[(i + 1) % 4]))
    }))
}

pub fn prove(d: &Value, native: &Value, sketch: &str) -> Result<TabProof> {
    let (owner, scope, mut n) = active_scope(d, native, sketch)?;
    let g = diagram(d, sketch, &mut n).context("unsupported circular end graph")?;
    let rows = relations(d, sketch)?;
    let mut directions = BTreeSet::new();
    for r in &g.rectangles {
        for (i, &side) in r.sides.iter().enumerate() {
            directions.insert((if i % 2 == 0 { "horizontal" } else { "vertical" }, side));
        }
    }
    let mut spans = [[None; 2]; 2];
    let mut coincident = None;
    let mut diameter = None;
    for &c in &rows {
        let rel = &c["relation"];
        let v = &rel["value"];
        let kind = rel["kind"].as_str().context("missing tab relation")?;
        match kind {
            "horizontal" | "vertical" => ensure!(
                v.get("b").is_none() && directions.remove(&(kind, target(&v["a"])?)),
                "unexpected tab side constraint"
            ),
            "distance" => {
                let axis = match v["along"]["kind"].as_str() {
                    Some("horizontal") => 0,
                    Some("vertical") => 1,
                    _ => bail!("non-axial span"),
                };
                let rect = axis_pair(&g.rectangles, target(&v["a"])?, target(&v["b"])?, axis)
                    .context("invalid span endpoints")?;
                ensure!(spans[rect][axis].replace(c).is_none(), "duplicate tab span");
            }
            "coincident" => {
                let a = target(&v["a"])?;
                let b = target(&v["b"])?;
                let point = if a == g.center_point {
                    b
                } else if b == g.center_point {
                    a
                } else {
                    bail!("unrelated coincidence")
                };
                let k = only((0..2).filter(|&k| g.rectangles[k].points[3] == point))
                    .context("circle center does not reference an offset corner")?;
                ensure!(
                    coincident
                        .replace((k, c["id"].as_str().context("missing center constraint")?))
                        .is_none(),
                    "duplicate center link"
                );
            }
            "radial" => ensure!(
                v["of"] == g.circle && v["measure"] == "diameter" && diameter.replace(c).is_none(),
                "unexpected circle dimension"
            ),
            _ => bail!("unsupported free tab constraint {kind}"),
        }
    }
    ensure!(directions.is_empty(), "missing axis constraints");
    let (k, center_constraint_id) = coincident.context("missing center constraint")?;
    let (main, offset) = (&g.rectangles[1 - k], &g.rectangles[k]);
    ensure!(
        main.points[1] == g.junction
            && offset.points[1] == g.junction
            && same(g.center, offset.corners[3])
            && main.span(0) > 2. * g.radius + EPS
            && (main.span(1) - 2. * g.radius).abs() <= EPS
            && (offset.span(0) - g.radius).abs() <= EPS
            && (offset.span(1) - g.radius).abs() <= EPS,
        "circular end placement is not preserved"
    );
    let [Some(width), Some(height)] = spans[1 - k] else {
        bail!("missing tab dimensions")
    };
    let [Some(dx), Some(dy)] = spans[k] else {
        bail!("missing circle offsets")
    };
    let datum = free::datum(d, &n, scope, &rows, main, [width, height])?;
    ensure!(
        matches!(datum.corner, 0 | 3),
        "width datum is on the circular end"
    );
    let mut names = BTreeSet::new();
    let mut driver = |c: &Value, length: f64| -> Result<Driver> {
        let (driver, driven) = dimension(d, &n, scope, owner, c, length)?;
        ensure!(
            !driven && names.insert(driver.driver.clone()),
            "ambiguous or dependent dimension"
        );
        Ok(driver)
    };
    let main_proof = SharpProof {
        width_witness: driver(width, main.span(0))?,
        height_witness: driver(height, main.span(1))?,
        pinned_corner: None,
        constraint_id: None,
        datum: Some(datum),
        max_width_mm: None,
        max_height_mm: None,
        support: None,
    };
    let offsets = [driver(dx, offset.span(0))?, driver(dy, offset.span(1))?];
    let diameter = driver(diameter.context("missing diameter")?, g.radius * 2.)?;
    Ok(TabProof {
        main: main_proof,
        offsets,
        diameter,
        sides: main.sides.map(str::to_owned),
        offset_sides: offset.sides.map(str::to_owned),
        circle: g.circle.to_owned(),
        center_mm: g.center,
        corners: main.corners,
        center_constraint_id: center_constraint_id.to_owned(),
    })
}
