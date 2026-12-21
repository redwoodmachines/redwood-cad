//! Certify that a resolved, single-body Fusion state is the direct product of
//! one occupied XY profile and a Z interval. Each end must be a single face.
//! Every side must span the full interval and be paired to both end loops.
use super::{EPS, Rect, close, contains};
use anyhow::{Context, Result, ensure};
use cadmpeg_ir::document::Topology;
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

type Pt = [f64; 3];
type Arena<'a> = BTreeMap<&'a str, BTreeMap<&'a str, &'a Value>>;

pub(super) fn vector(v: &Value) -> Result<Pt> {
    let n = |k: &str| v[k].as_f64().context("incomplete vector");
    Ok([n("x")?, n("y")?, n("z")?])
}
fn get<'a>(a: &Arena<'a>, table: &str, id: &Value) -> Result<&'a Value> {
    a.get(table)
        .and_then(|m| m.get(id.as_str()?))
        .copied()
        .context("missing historical entity")
}
fn point(a: &Arena<'_>, id: &Value) -> Result<Pt> {
    vector(&get(a, "points", &get(a, "vertices", id)?["point"])?["position"])
}

#[derive(Debug)]
pub(super) struct End {
    pub id: String,
    pub loops: Vec<String>,
    pub z: f64,
}

// A rectangle is admitted only from four complete, oriented straight edges.
// The carrier checks make a polygonal approximation of a curved edge impossible.
fn corners(a: &Arena<'_>, lid: &Value, f: &Value, axis: usize, at: f64) -> Result<[Pt; 4]> {
    let l = get(a, "loops", lid)?;
    let ring = &l["boundary"];
    ensure!(
        l["face"] == f["id"]
            && ring["kind"] == "ring"
            && ring["vertex_uses"].as_array().is_some_and(Vec::is_empty),
        "incomplete boundary"
    );
    let co = ring["coedges"].as_array().context("missing coedges")?;
    ensure!(co.len() == 4, "unsupported boundary");
    let mut out = [[0.; 3]; 4];
    let mut prior = None;
    let mut first = None;
    for (i, cid) in co.iter().enumerate() {
        let use_ = get(a, "coedges", cid)?;
        let other = get(a, "coedges", &use_["radial_next"])?;
        ensure!(
            use_["owner_loop"] == *lid
                && other["radial_next"] == *cid
                && other["edge"] == use_["edge"]
                && other["sense"] != use_["sense"]
                && use_["use_curve"].is_null(),
            "unpaired coedge"
        );
        let edge = get(a, "edges", &use_["edge"])?;
        let curve = &get(a, "curves", &edge["carrier"]["curve"])?["geometry"];
        ensure!(
            curve["kind"] == "solved" && curve["value"]["kind"] == "line",
            "nonlinear edge"
        );
        let origin = vector(&curve["value"]["origin"])?;
        let dir = vector(&curve["value"]["direction"])?;
        let ends = &edge["ends"];
        let mut ids = [&ends["start"], &ends["end"]];
        for (k, v) in ids.iter().enumerate() {
            let p = point(a, v)?;
            let t = edge["carrier"]["param_range"][k]
                .as_f64()
                .context("missing line range")?;
            ensure!(
                (0..3).all(|j| close(p[j], origin[j] + dir[j] * t)) && close(p[axis], at),
                "off-plane endpoint"
            );
        }
        if use_["sense"] == "reversed" {
            ids.swap(0, 1);
        }
        ensure!(
            prior.is_none_or(|v| v == ids[0]),
            "discontinuous coedge ring"
        );
        first.get_or_insert(ids[0]);
        prior = Some(ids[1]);
        out[i] = point(a, ids[0])?;
    }
    ensure!(prior == first, "open ring");
    let u = (axis + 1) % 3;
    let v = (axis + 2) % 3;
    let along_u = |i: usize| close(out[i][v], out[(i + 1) % 4][v]);
    for i in 0..4 {
        ensure!(
            along_u(i) != close(out[i][u], out[(i + 1) % 4][u])
                && along_u(i) != along_u((i + 1) % 4),
            "non-rectangular end or wall"
        );
    }
    Ok(out)
}

fn same_profile(native: &[Rect], projected: &[Rect]) -> Result<()> {
    let mut split: [Vec<f64>; 2] = Default::default();
    for r in native.iter().chain(projected) {
        for (axis, values) in split.iter_mut().enumerate() {
            values.extend([r[0][axis], r[1][axis]]);
        }
    }
    for values in &mut split {
        values.sort_by(f64::total_cmp);
        values.dedup_by(|x, y| close(*x, *y));
        ensure!(
            values.windows(2).all(|v| v[1] - v[0] > 2. * EPS),
            "ambiguous profile"
        );
    }
    for x in split[0].windows(2) {
        for y in split[1].windows(2) {
            let p = [(x[0] + x[1]) / 2., (y[0] + y[1]) / 2.];
            let solid = native.iter().filter(|r| contains(r, p)).count() % 2 == 1;
            ensure!(
                solid == projected.iter().any(|r| contains(r, p)),
                "historical profile does not match sweep footprints"
            );
        }
    }
    Ok(())
}

/// Return the -Z and +Z face IDs together with their exact input loop IDs.
pub(super) fn check(t: &Topology, body: &str, profile: &[Rect], z: [f64; 2]) -> Result<[End; 2]> {
    ensure!(
        t.bodies.len() == 1
            && t.regions.len() == 1
            && t.shells.len() == 1
            && t.faces.len() <= 132
            && t.coedges.len() <= 1024,
        "unsupported historical solid"
    );
    let data = serde_json::to_value(t)?;
    let mut a = Arena::new();
    for name in [
        "points", "vertices", "curves", "surfaces", "edges", "coedges", "loops", "faces",
    ] {
        let mut table = BTreeMap::new();
        for row in data[name].as_array().context("missing topology arena")? {
            ensure!(
                table
                    .insert(row["id"].as_str().context("absent identity")?, row)
                    .is_none(),
                "duplicate entity"
            );
        }
        a.insert(name, table);
    }
    let b = &data["bodies"][0];
    let r = &data["regions"][0];
    let shell = &data["shells"][0];
    ensure!(
        b["id"] == body
            && b["kind"] == "solid"
            && r["body"] == b["id"]
            && shell["region"] == r["id"]
            && b["transform"]
                == serde_json::json!([[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]])
            && [b, r, shell].iter().all(|v| v["unstated"].is_null()),
        "unsupported shell"
    );
    let mut ends: [Option<End>; 2] = [None, None];
    let mut used = BTreeSet::new();
    let mut side_edges: BTreeMap<&str, usize> = BTreeMap::new();
    let mut end_edges: BTreeMap<&str, usize> = BTreeMap::new();
    for face in a["faces"].values() {
        ensure!(
            face["shell"] == shell["id"] && face["loops"]["kind"] == "unspecified",
            "invalid face"
        );
        let surf = &get(&a, "surfaces", &face["surface"])?["geometry"];
        ensure!(
            surf["kind"] == "solved" && surf["value"]["kind"] == "plane",
            "expected planar carrier"
        );
        let plane = &surf["value"];
        let n = vector(&plane["normal"])?;
        let k = n
            .iter()
            .position(|x| close(x.abs(), 1.))
            .context("non-axial surface")?;
        ensure!((0..3).all(|j| j == k || close(n[j], 0.)), "oblique plane");
        let at = vector(&plane["origin"])?[k];
        let rings = face["loops"]["loops"].as_array().context("no loops")?;
        ensure!(
            !rings.is_empty() && rings.len() <= 33 && (k == 2 || rings.len() == 1),
            "non-prismatic face"
        );
        let mut xy = vec![];
        for lid in rings {
            ensure!(
                used.insert(lid.as_str().context("invalid loop id")?),
                "duplicate loop"
            );
            let p = corners(&a, lid, face, k, at)?;
            let ring = get(&a, "loops", lid)?;
            let owners = ring["boundary"]["coedges"]
                .as_array()
                .context("missing edges")?;
            for i in 0..4 {
                if close(p[i][2], p[(i + 1) % 4][2]) {
                    let edge = get(&a, "coedges", &owners[i])?["edge"]
                        .as_str()
                        .context("absent edge")?;
                    let target = if k == 2 {
                        &mut end_edges
                    } else {
                        &mut side_edges
                    };
                    *target.entry(edge).or_insert(0) += 1;
                }
            }
            if k == 2 {
                xy.push([
                    std::array::from_fn(|j| p[0][j].min(p[2][j])),
                    std::array::from_fn(|j| p[0][j].max(p[2][j])),
                ]);
            } else {
                ensure!(
                    close(p[0][2].min(p[2][2]), z[0]) && close(p[0][2].max(p[2][2]), z[1]),
                    "partial-height side face"
                );
            }
        }
        if k == 2 {
            let index = usize::from((n[2] > 0.) == (face["sense"] == "forward"));
            ensure!(
                ends[index].is_none() && close(at, z[index]),
                "end is split or displaced"
            );
            same_profile(&xy, profile)?;
            ends[index] = Some(End {
                id: face["id"].as_str().context("missing face ID")?.into(),
                loops: serde_json::from_value(face["loops"]["loops"].clone())?,
                z: at,
            });
        }
    }
    ensure!(
        used.len() == t.loops.len()
            && end_edges == side_edges
            && end_edges.values().all(|&v| v == 1),
        "incomplete side coverage"
    );
    let [Some(a), Some(b)] = ends else {
        anyhow::bail!("missing complete end faces")
    };
    Ok([a, b])
}
