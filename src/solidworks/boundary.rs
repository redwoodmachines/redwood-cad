//! Check each analytic wall, each ring and its two uses at both saved
//! histories. The common end caps can have any number of disjoint holes.
use super::{ANGLE, MM, Profile, close, cross, dot, find, minus, one, rows, text, xyz};
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Value as V, json};
use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::{FRAC_PI_4, PI, TAU},
};

type Vec3 = [f64; 3];

fn point(o: Vec3, a: Vec3, s: f64) -> Vec3 {
    std::array::from_fn(|i| o[i] + a[i] * s)
}
fn scaled(v: Vec3, s: f64) -> Vec3 {
    v.map(|x| x * s)
}
fn near(v: &V, n: f64, tol: f64) -> bool {
    v.as_f64().is_some_and(|x| (x - n).abs() < tol)
}
fn uv(v: &V, u: f64, w: f64) -> bool {
    near(&v["u"], u, MM) && near(&v["v"], w, MM)
}
fn vector(v: &V, x: Vec3, tol: f64) -> bool {
    xyz(v).is_ok_and(|p| close(p, x, tol))
}
fn get<'a>(g: &'a V, k: &str, id: &V) -> Result<&'a V> {
    find(&g[k], text(id)?)
}

struct Wall<'a> {
    p: &'a Profile,
    origin: Vec3,
    reference: Vec3,
    generator: &'a str,
    inner: bool,
    z: [f64; 4],
    r: [f64; 4],
}

impl<'a> Wall<'a> {
    fn new(
        p: &'a Profile,
        origin: Vec3,
        reference: Vec3,
        generator: &'a str,
        inner: bool,
        r: f64,
        b: f64,
    ) -> Self {
        let end = if inner { r + b } else { r - b };
        Self {
            p,
            origin,
            reference,
            generator,
            inner,
            z: [0., b, p.length_mm - b, p.length_mm],
            r: [end, r, r, end],
        }
    }
    fn beveled(&self) -> bool {
        self.z[1] > 0.
    }
    fn span(&self) -> [usize; 2] {
        if self.beveled() { [1, 2] } else { [0, 3] }
    }
    fn center(&self, i: usize) -> Vec3 {
        point(self.origin, self.p.axis, self.z[i])
    }
    fn vertex(&self, i: usize) -> Vec3 {
        point(self.center(i), self.reference, self.r[i])
    }

    // Edges 0 and 3 lie in the caps. Edges 1 and 2 are the optional
    // shoulders. Edge 4 is the cylinder seam, used in both directions.
    fn edge(&self, c: &V) -> Option<usize> {
        match c["kind"].as_str()? {
            "line" => self
                .span()
                .into_iter()
                .find(|&i| vector(&c["origin"], self.vertex(i), MM))
                .map(|_| 4),
            "circle" => (0..4).find(|&i| {
                (self.beveled() || i == 0 || i == 3)
                    && near(&c["radius"], self.r[i], MM)
                    && vector(&c["center"], self.center(i), MM)
            }),
            _ => None,
        }
    }

    fn check_edge(&self, g: &V, e: &V, c: &V, i: usize) -> Result<bool> {
        let range = &e["carrier"]["param_range"];
        ensure!(
            rows(range)?.len() == 2 && near(&range[0], 0., ANGLE),
            "unexpected curve domain"
        );
        let endpoint = |key: &str| -> Result<&V> {
            let v = get(g, "vertices", &e["ends"][key])?;
            Ok(&get(g, "points", &v["point"])?["position"])
        };
        if i == 4 {
            let [lo, hi] = self.span();
            let up = vector(&c["direction"], self.p.axis, ANGLE);
            let (start, end) = if up { (lo, hi) } else { (hi, lo) };
            ensure!(
                (up || vector(&c["direction"], scaled(self.p.axis, -1.), ANGLE))
                    && vector(&c["origin"], self.vertex(start), MM)
                    && near(&range[1], self.z[hi] - self.z[lo], MM)
                    && vector(endpoint("start")?, self.vertex(start), MM)
                    && vector(endpoint("end")?, self.vertex(end), MM),
                "detached seam"
            );
            return Ok(up);
        }
        ensure!(
            vector(&c["axis"], self.p.axis, ANGLE)
                && vector(&c["ref_direction"], self.reference, ANGLE)
                && near(&range[1], TAU, ANGLE)
                && e["ends"]["start"] == e["ends"]["end"]
                && vector(endpoint("start")?, self.vertex(i), MM),
            "unclosed or moved ring"
        );
        Ok(false)
    }

    // Face positions alternate along a cross-section:
    // start cap, lower cone, cylinder, upper cone, end cap.
    fn face(&self, s: &V, sense: &V) -> Result<usize> {
        if s["kind"] == "plane" {
            let pos = if sense == "reversed" { 0 } else { 4 };
            ensure!(
                (pos == 0 || sense == "forward")
                    && vector(&s["normal"], self.p.axis, ANGLE)
                    && vector(&s["u_axis"], self.reference, ANGLE)
                    && vector(
                        &s["origin"],
                        if pos == 0 {
                            self.p.start_mm
                        } else {
                            point(self.p.start_mm, self.p.axis, self.p.length_mm)
                        },
                        MM
                    ),
                "cap frame mismatch"
            );
            return Ok(pos);
        }
        ensure!(
            *sense == if self.inner { "reversed" } else { "forward" },
            "inverted wall"
        );
        let up = vector(&s["axis"], self.p.axis, ANGLE);
        let k = if up { 1. } else { -1. };
        ensure!(
            vector(&s["axis"], scaled(self.p.axis, k), ANGLE)
                && vector(&s["ref_direction"], scaled(self.reference, k), ANGLE),
            "wrong wall axis"
        );
        let (face, i, r) = if s["kind"] == "cone" && self.beveled() {
            ensure!(
                near(&s["ratio"], 1., ANGLE) && near(&s["half_angle"], FRAC_PI_4, ANGLE),
                "unsupported chamfer"
            );
            let face = if up != self.inner { 1 } else { 3 };
            let i = face - usize::from(self.inner);
            (face, i, self.r[i])
        } else {
            ensure!(s["kind"] == "cylinder" && !up, "unexpected wall surface");
            (2, 3, self.r[1])
        };
        ensure!(
            vector(&s["origin"], self.center(i), MM) && near(&s["radius"], r, MM),
            "incorrect axial section"
        );
        Ok(face)
    }

    fn trim(&self, t: &V, face: usize, edge: usize, forward: bool, seam_up: bool) -> Result<()> {
        if face == 0 || face == 4 {
            let local = minus(self.origin, self.p.start_mm);
            let x = self.reference;
            let y = cross(self.p.axis, x);
            ensure!(
                t["kind"] == "circle"
                    && uv(&t["center"], dot(local, x), dot(local, y))
                    && uv(&t["x_axis"], 1., 0.)
                    && uv(&t["y_axis"], 0., 1.)
                    && near(&t["radius"], self.r[edge], MM),
                "cap trim mismatch"
            );
        } else {
            let (u, v, du, dv) = if edge == 4 {
                let angle = if forward ^ self.inner ^ seam_up {
                    PI
                } else {
                    -PI
                };
                let [lo, hi] = self.span();
                (
                    angle,
                    self.z[3] - self.z[if seam_up { lo } else { hi }],
                    0.,
                    if seam_up { -1. } else { 1. },
                )
            } else if face == 2 {
                (PI, self.z[3] - self.z[edge], -1., 0.)
            } else {
                let i = face - usize::from(self.inner);
                if (face == 1) != self.inner {
                    (0., self.z[edge] - self.z[i], 1., 0.)
                } else {
                    (PI, self.z[i] - self.z[edge], -1., 0.)
                }
            };
            ensure!(
                t["kind"] == "line" && uv(&t["origin"], u, v) && uv(&t["direction"], du, dv),
                "incorrect surface trim"
            );
        }
        Ok(())
    }
}

fn native(names: &V, kind: &str, id: &V) -> Result<(V, Vec<u32>)> {
    let el = rows(names)?
        .iter()
        .find(|n| n[0]["kind"] == kind && n[0]["value"] == *id)
        .context("unbound name")?;
    let v = &el[1]["native"];
    ensure!(
        v["codec"] == "sldprt" && v["value"]["kind"] == "integers",
        "missing face reference"
    );
    Ok((
        el[1]["name"].clone(),
        serde_json::from_value(v["value"]["value"].clone())?,
    ))
}

// The codec publishes numeric SOLIDWORKS face classes in design_v11/names.rs.
// For a merged cap every contributing index must be physically present in the
// native record. The assignment of chamfer ordinals to picks stays opaque.
fn owner(
    names: &V,
    id: &V,
    face: usize,
    wall: &Wall<'_>,
    blends: &mut BTreeSet<u32>,
) -> Result<(u32, u32)> {
    let (claim, raw) = native(names, "face", id)?;
    let [class, producer, time, 0, fields @ ..] = raw.as_slice() else {
        bail!("invalid owner")
    };
    let p = wall.p;
    match (*class, fields, face) {
        (72, [index], 1 | 3) => {
            ensure!(
                blends.insert(*index)
                    && claim
                        == json!({"kind":"blend","value":{"feature":p.chamfer,"between":[],"index":index}}),
                "incorrect chamfer ownership"
            );
        }
        (74, [_], 2) => {
            ensure!(
                claim
                    == json!({"kind":"generated","value":{"kind":"face","feature":p.extrude,
                 "generator":{"kind":"sketch_entity","value":wall.generator},"role":{"kind":"side"}}}),
                "wrong sketch generator"
            );
        }
        (40, _, 0 | 4) => {
            ensure!(raw.len() % 6 == 0, "invalid native cap region");
            let from = if claim["kind"] == "merged" {
                rows(&claim["value"]["from"])?
            } else {
                std::slice::from_ref(&claim)
            };
            ensure!(
                from.len() == raw.len() / 6 && (from.len() == 1) == (claim["kind"] != "merged"),
                "missing cap regions"
            );
            let mut unique = BTreeSet::new();
            for chunk in raw.chunks_exact(6) {
                let index = chunk[5];
                ensure!(
                    chunk[..5] == [40, *producer, *time, 0, u32::from(face == 4)]
                        && unique.insert(index)
                        && from.contains(
                            &json!({"kind":"generated","value":{"kind":"face","feature":p.extrude,
                        "index":index,"role":{"kind":if face==0{"start"}else{"end"}}}})
                        ),
                    "incorrect cap ownership"
                );
            }
        }
        _ => bail!("unexpected face class"),
    }
    Ok((*producer, *time))
}

/// Replay the complete topology delta. Off-axis holes can have untouched
/// loops and edges. Do not discard a record just because a replacement
/// list for the same arena is present.
pub(super) fn check_stock(g: &V, names: &V, delta: &V, p: &Profile) -> Result<()> {
    ensure!(
        delta["owners"] == json!({})
            && delta["members"] == json!({})
            && delta["instance_bodies"] == json!([]),
        "unexpected historical owner changes"
    );
    let mut stock = delta["records"].clone();
    let mut removed = BTreeSet::new();
    for r in rows(&delta["removed"])? {
        ensure!(
            removed.insert((text(&r["kind"])?, text(&r["value"])?)),
            "duplicate delta removal"
        );
    }
    for (k, items) in g.as_object().context("missing topology")? {
        let kind = match k.as_str() {
            "bodies" => "body",
            "vertices" => "vertex",
            k => k.strip_suffix('s').context("unknown arena")?,
        };
        let records = stock[k].as_array_mut().context("missing topology delta")?;
        for row in rows(items)? {
            let id = text(&row["id"])?;
            let replaced = records.iter().any(|r| r["id"] == id);
            if removed.remove(&(kind, id)) {
                ensure!(!replaced, "removed and replaced topology");
            } else if !replaced {
                records.push(row.clone())
            }
        }
    }
    ensure!(removed.is_empty(), "unknown removal");
    let mut retained = Vec::new();
    let dropped = rows(&delta["names"])?;
    for entry in rows(names)? {
        if entry[1]["name"]["kind"] == "blend" {
            ensure!(
                dropped.contains(&json!([entry[0], null])),
                "chamfer face in stock"
            );
        } else {
            retained.push(entry.clone())
        }
    }
    ensure!(
        dropped.len() + retained.len() == rows(names)?.len(),
        "unexpected historical names"
    );
    check(&stock, &V::Array(retained), p, true)
}

pub(super) fn check(g: &V, names: &V, p: &Profile, stock: bool) -> Result<()> {
    let plane = rows(&g["surfaces"])?
        .iter()
        .map(|r| &r["geometry"]["value"])
        .find(|s| s["kind"] == "plane")
        .context("missing end cap")?;
    let reference = xyz(&plane["u_axis"])?;
    ensure!(
        dot(reference, p.axis) == 0.
            && dot(reference, reference) == 1.
            && reference.iter().all(|x| x.abs() == 1. || *x == 0.),
        "unsupported reference direction"
    );
    let b = if stock { 0. } else { p.bevel_mm };
    let mut walls = vec![Wall::new(
        p,
        p.start_mm,
        reference,
        &p.circle,
        false,
        p.diameter_mm / 2.,
        b,
    )];
    if let Some(inner) = &p.bore {
        walls.push(Wall::new(
            p,
            p.start_mm,
            reference,
            &inner.circle,
            true,
            inner.diameter_mm / 2.,
            b,
        ));
    }
    for h in &p.through_holes {
        walls.push(Wall::new(
            p,
            p.center(h.center_mm),
            reference,
            &h.circle,
            true,
            h.diameter_mm / 2.,
            0.,
        ));
    }
    let n = walls.len();
    let cones = walls.iter().filter(|w| w.beveled()).count() * 2;
    let faces = n + cones + 2;
    let ne = 3 * n + cones;
    for (kind, size) in [
        ("bodies", 1),
        ("regions", 1),
        ("shells", 1),
        ("faces", faces),
        ("surfaces", faces),
        ("loops", 3 * n + 2 * cones),
        ("edges", ne),
        ("curves", ne),
        ("pcurves", 2 * ne),
        ("coedges", 2 * ne),
        ("points", ne - n),
        ("vertices", ne - n),
        ("subds", 0),
        ("procedural_curves", 0),
        ("procedural_surfaces", 0),
    ] {
        let mut distinct = BTreeSet::new();
        let a = rows(&g[kind])?;
        ensure!(
            a.len() == size
                && a.iter().all(|r| r["id"]
                    .as_str()
                    .is_some_and(|id| !id.is_empty() && distinct.insert(id))),
            "unsupported {kind} inventory"
        );
    }
    let shell = one(&g["shells"])?;
    let region = one(&g["regions"])?;
    let body = one(&g["bodies"])?;
    ensure!(
        body["kind"] == "solid"
            && region["body"] == body["id"]
            && region["shells"] == json!([shell["id"]])
            && shell["region"] == region["id"]
            && shell["members"] == json!([])
            && rows(names)?.len() == faces + 1
            && native(names, "body", &body["id"])?.1.len() == 1,
        "expected a single solid shell"
    );
    let mut edge_keys = BTreeMap::new();
    let mut edges = BTreeMap::new();
    let mut seams = vec![false; n];
    for e in rows(&g["edges"])? {
        let curve = &get(g, "curves", &e["carrier"]["curve"])?["geometry"];
        ensure!(curve["kind"] == "solved", "unsolved edge");
        let candidates = walls
            .iter()
            .enumerate()
            .filter_map(|(j, w)| w.edge(&curve["value"]).map(|i| (j, i)))
            .collect::<Vec<_>>();
        let &[(j, i)] = candidates.as_slice() else {
            bail!("unmatched or ambiguous wall edge")
        };
        let up = walls[j].check_edge(g, e, &curve["value"], i)?;
        if i == 4 {
            seams[j] = up;
        }
        ensure!(edges.insert((j, i), e).is_none(), "duplicate ring");
        edge_keys.insert(text(&e["id"])?, (j, i));
    }
    for (j, w) in walls.iter().enumerate() {
        let [lo, hi] = w.span();
        let (start, end) = if seams[j] { (lo, hi) } else { (hi, lo) };
        let seam = &edges.get(&(j, 4)).context("missing seam")?["ends"];
        ensure!(
            seam["start"] == edges.get(&(j, start)).context("missing start ring")?["ends"]["start"]
                && seam["end"]
                    == edges.get(&(j, end)).context("missing end ring")?["ends"]["start"],
            "broken seam endpoints"
        );
    }
    let mut seen = BTreeSet::new();
    let mut trims = BTreeSet::new();
    let mut blends = BTreeSet::new();
    let mut producers = [None, None];
    for f in rows(&g["faces"])? {
        let surface = &get(g, "surfaces", &f["surface"])?["geometry"];
        ensure!(
            surface["kind"] == "solved"
                && f["shell"] == shell["id"]
                && f["loops"]["kind"] == "unspecified",
            "unsupported surface"
        );
        let loops = rows(&f["loops"]["loops"])?;
        let first = get(g, "loops", loops.first().context("empty face")?)?;
        let ce = get(g, "coedges", &first["boundary"]["coedges"][0])?;
        let (j, _) = *edge_keys
            .get(text(&ce["edge"])?)
            .context("missing first edge")?;
        let wall = &walls[j];
        let pos = wall.face(&surface["value"], &f["sense"])?;
        let cap = pos == 0 || pos == 4;
        ensure!(
            seen.insert((if cap { 0 } else { j }, pos)),
            "duplicate face"
        );
        let pair = owner(names, &f["id"], pos, wall, &mut blends)?;
        ensure!(
            *producers[pos % 2].get_or_insert(pair) == pair,
            "inconsistent face producers"
        );
        let mut expected = BTreeSet::new();
        if cap {
            for (k, w) in walls.iter().enumerate() {
                expected.insert((k, if pos == 0 { 0 } else { 3 }, (pos == 4) != w.inner));
            }
        } else {
            let [low, high] = if pos == 2 {
                wall.span()
            } else {
                [pos - 1, pos]
            };
            expected.insert((j, low, !wall.inner));
            expected.insert((j, high, wall.inner));
            if pos == 2 {
                expected.extend([(j, 4, true), (j, 4, false)])
            }
        }
        for id in loops {
            let ring = get(g, "loops", id)?;
            let boundary = &ring["boundary"];
            let uses = rows(&boundary["coedges"])?;
            ensure!(
                ring["face"] == f["id"]
                    && boundary["kind"] == "ring"
                    && boundary["vertex_uses"] == json!([])
                    && uses.len() == if pos == 2 { 4 } else { 1 },
                "invalid loop"
            );
            let mut chain = Vec::new();
            for key in uses {
                let c = get(g, "coedges", key)?;
                let mate = get(g, "coedges", &c["radial_next"])?;
                ensure!(
                    c["owner_loop"] == *id
                        && mate["edge"] == c["edge"]
                        && mate["sense"] != c["sense"]
                        && mate["radial_next"] == *key,
                    "broken radial pair"
                );
                let &(k, i) = edge_keys
                    .get(text(&c["edge"])?)
                    .context("unknown ring edge")?;
                let forward = c["sense"] == "forward";
                ensure!(
                    (forward || c["sense"] == "reversed") && expected.remove(&(k, i, forward)),
                    "incorrect adjacency or orientation"
                );
                let ends = &edges.get(&(k, i)).context("unbound trim edge")?["ends"];
                chain.push(if forward {
                    (&ends["start"], &ends["end"])
                } else {
                    (&ends["end"], &ends["start"])
                });
                let trim = &one(&c["pcurves"])?["pcurve"];
                ensure!(trims.insert(text(trim)?), "duplicate trim");
                walls[k].trim(
                    &get(g, "pcurves", trim)?["geometry"],
                    pos,
                    i,
                    forward,
                    seams[k],
                )?;
            }
            ensure!(
                chain
                    .iter()
                    .zip(chain.iter().cycle().skip(1))
                    .all(|(a, b)| a.1 == b.0),
                "broken loop"
            );
        }
        ensure!(expected.is_empty(), "incomplete face");
    }
    ensure!(
        producers[0] != producers[1]
            && stock == producers[1].is_none()
            && blends.iter().copied().eq(1..=cones as u32),
        "incorrect bevel producer or ordinals"
    );
    Ok(())
}
