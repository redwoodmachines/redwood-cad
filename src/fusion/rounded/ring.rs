//! Recognize one complete analytic rounded rectangle, in the solved plane.
//! Use the selected curve identities in native order. A matching bounding
//! box or coincident arc center alone cannot bind a corner to a parameter.
use super::{EPS, Point, Ring, close, row};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::{
    collections::BTreeSet,
    f64::consts::{FRAC_PI_2, PI},
};

fn point(v: &Value) -> Result<Point> {
    let q = [
        v["u"].as_f64().context("missing u")?,
        v["v"].as_f64().context("missing v")?,
    ];
    ensure!(
        q.into_iter().all(|x| x.abs() <= 1e7),
        "invalid sketch coordinate"
    );
    Ok(q)
}
fn same(a: Point, b: Point) -> bool {
    libm::hypot(a[0] - b[0], a[1] - b[1]) <= EPS
}

struct Edge<'a> {
    id: &'a str,
    reversed: Option<bool>,
    geometry: &'a Value,
}

fn curve<'a>(d: &'a Value, sketch: &str, selected: &'a Value) -> Result<Edge<'a>> {
    let id = selected["entity"].as_str().context("no curve id")?;
    let entity = row(d, "sketch_entities", id)?;
    ensure!(
        entity["sketch"] == sketch
            && entity["construction"] == false
            && entity["centerline"] != true
            && selected.get("fragment").is_none(),
        "expected a complete contour curve in the selected sketch"
    );
    let def = &entity["definition"];
    ensure!(
        def["kind"] == "free",
        "requires directly solved sketch curves"
    );
    let reversed = selected
        .get("reversed")
        .map(|r| r.as_bool().context("invalid orientation"))
        .transpose()?;
    Ok(Edge {
        id,
        reversed,
        geometry: &def["value"],
    })
}

pub(super) fn read(d: &Value, sketch: &str, profile: &Value) -> Result<Ring> {
    ensure!(
        profile["picks"]["kind"] == "named" && profile["at"]["kind"] == "input",
        "unresolved profile"
    );
    let [one] = profile["picks"]["value"]
        .as_array()
        .context("no region")?
        .as_slice()
    else {
        bail!("requires exactly one selected region");
    };
    let target = &one["target"];
    let region = &target["value"]["region"];
    ensure!(
        target["kind"] == "sketch_region"
            && target["value"]["sketch"] == sketch
            && region["holes"].as_array().is_some_and(Vec::is_empty),
        "requires a solid sketch region"
    );
    let selected = region["outer"].as_array().context("missing outer ring")?;
    ensure!(
        matches!(selected.len(), 4 | 8),
        "requires four complete lines with optional quarter arcs"
    );
    let edges = selected
        .iter()
        .map(|e| curve(d, sketch, e))
        .collect::<Result<Vec<_>>>()?;
    ensure!(
        edges.iter().map(|e| e.id).collect::<BTreeSet<_>>().len() == edges.len(),
        "duplicate edge"
    );
    let mut axes = [vec![], vec![]];
    for e in &edges {
        let g = &e.geometry["value"];
        match e.geometry["kind"].as_str() {
            Some("arc") => continue,
            Some("line") => {
                let a = point(&g["start"])?;
                let b = point(&g["end"])?;
                let k = match (close(a[0], b[0]), close(a[1], b[1])) {
                    (true, false) => 0,
                    (false, true) => 1,
                    _ => bail!("not an axis-aligned support"),
                };
                axes[k].push(a[k]);
            }
            _ => bail!("requires lines and analytic arcs"),
        }
    }
    for axis in &mut axes {
        ensure!(axis.len() == 2, "requires two parallel lines on each axis");
        axis.sort_by(f64::total_cmp);
    }
    let [x, y] = axes;
    let corners = [[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]]];
    let mut radii = [0.; 4];
    // Every arc is a counter-clockwise quarter circle in the native plane.
    // Orientations below are relative to a CCW walk, starting with the SW arc.
    let mut starts = corners;
    let mut ends = corners;
    let count = edges.len();
    let sharp = count == 4;
    let mut order = vec![(0_usize, false); count];
    for (i, e) in edges
        .iter()
        .enumerate()
        .filter(|(_, e)| e.geometry["kind"] == "arc")
    {
        let g = &e.geometry["value"];
        let center = point(&g["center"])?;
        let r = g["radius"].as_f64().context("missing radius")?;
        let a = g["start"].as_f64().context("missing angle")?;
        let b = g["end"].as_f64().context("missing angle")?;
        ensure!(
            (1e-6..=1e7).contains(&r)
                && a.abs() <= 8. * PI
                && b.abs() <= 8. * PI
                && ((b - a) - FRAC_PI_2).abs() <= 1e-8,
            "invalid quarter arc"
        );
        let at = |theta: f64| {
            [
                center[0] + r * libm::cos(theta),
                center[1] + r * libm::sin(theta),
            ]
        };
        let c = (0..4)
            .find(|&c| {
                let a0 = PI + (c as f64) * FRAC_PI_2;
                same(at(a), at(a0)) && same(at(b), at(a0 + FRAC_PI_2))
            })
            .context("unexpected arc tangency")?;
        let sx = if c == 0 || c == 3 { 1. } else { -1. };
        let sy = if c < 2 { 1. } else { -1. };
        ensure!(
            radii[c] == 0. && same(center, [corners[c][0] + sx * r, corners[c][1] + sy * r]),
            "arc center does not match both corner tangents"
        );
        starts[c] = at(a);
        ends[c] = at(b);
        radii[c] = r;
        order[i] = (2 * c, false);
    }
    let span = (x[1] - x[0]).min(y[1] - y[0]);
    ensure!(
        span > 1e-6 && (sharp || radii.iter().all(|r| *r > 1e-6 && 2. * r + 2e-6 < span)),
        "overlapping or degenerate fillets"
    );
    for (i, e) in edges
        .iter()
        .enumerate()
        .filter(|(_, e)| e.geometry["kind"] == "line")
    {
        let g = &e.geometry["value"];
        let a = point(&g["start"])?;
        let b = point(&g["end"])?;
        order[i] = (0..4)
            .find_map(|k| {
                let l = ends[k];
                let r = starts[(k + 1) % 4];
                let pos = if sharp { k } else { 2 * k + 1 };
                if same(a, l) && same(b, r) {
                    Some((pos, false))
                } else if same(b, l) && same(a, r) {
                    Some((pos, true))
                } else {
                    None
                }
            })
            .context("line endpoints disagree with arc tangents")?;
    }
    let aligned = |cw: bool| {
        order.iter().enumerate().all(|(i, &(pos, reverse))| {
            let step = if cw { count - 1 } else { 1 };
            (pos + step) % count == order[(i + 1) % count].0
                && edges[i].reversed.is_none_or(|r| r == (reverse ^ cw))
        })
    };
    ensure!(
        aligned(false) || aligned(true),
        "inconsistent fillet ordering or traversal"
    );
    let edge_ids = edges.iter().map(|e| e.id.to_owned()).collect();
    Ok(Ring {
        edge_ids,
        corners,
        radii_mm: radii,
    })
}
