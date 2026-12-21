//! Recover a single, concentric boss from a historical solid. The shoulder
//! and the boss top have identical circular traces. Prove the two rings and
//! their shared cylinder before separating those records in a working copy.
//! The remaining outer loop then closes the underlying semicircular stock.
use super::*;
use std::f64::consts::TAU;

struct Boss {
    xy: [f64; 2],
    radius: f64,
    // The two adjacent +Z planes, ordered from shoulder to circular cap.
    levels: [f64; 2],
    faces: [String; 2],
}

fn axial_unit(a: &Arena<'_>, g: &Value) -> Result<f64> {
    let axis = a.vector(&g["axis"])?;
    let v = a.vector(&g["ref_direction"])?;
    ensure!(
        near(axis[0], 0.)
            && near(axis[1], 0.)
            && near(axis[2].abs(), 1.)
            && near(v[2], 0.)
            && near(libm::hypot(v[0], v[1]), 1.),
        "invalid circular axes"
    );
    Ok(axis[2].signum())
}

// Validate a one-edge closed ring including the native curve's parameter
// interval. A repeated endpoint alone cannot distinguish one turn from two.
fn circle(a: &Arena<'_>, edge: &Value, wall: &Value, radius: f64) -> Result<(f64, f64)> {
    let carrier = &edge["carrier"];
    let g = a.geometry("curves", &carrier["curve"])?;
    let [x, y, z] = a.vector(&g["center"])?;
    let [cx, cy, _] = a.vector(&wall["origin"])?;
    let axis = axial_unit(a, g)?;
    let [u, v, _] = a.vector(&g["ref_direction"])?;
    let [start, end] = items(&carrier["param_range"])? else {
        anyhow::bail!("invalid circular interval")
    };
    let lo = start.as_f64().context("missing start")?;
    let hi = end.as_f64().context("missing end")?;
    let p = a.point(&edge["ends"]["start"])?;
    let on = |t| {
        let (s, c) = libm::sincos(t);
        [
            x + radius * (u * c - axis * v * s),
            y + radius * (v * c + axis * u * s),
            z,
        ]
    };
    ensure!(
        g["kind"] == "circle"
            && near(x, cx)
            && near(y, cy)
            && g["radius"].as_f64().is_some_and(|r| near(r, radius))
            && edge["ends"]["start"] == edge["ends"]["end"]
            && (hi - lo - TAU).abs() * radius.max(1.) <= EPS
            && same(on(lo), p)
            && same(on(hi), p),
        "boss trace is not a complete circle on the wall"
    );
    Ok((z, axis))
}

fn ring<'a>(a: &Arena<'a>, loop_id: &Value) -> Result<&'a Value> {
    let boundary = &a.get("loops", loop_id)?["boundary"];
    let [use_id] = items(&boundary["coedges"])? else {
        anyhow::bail!("expected one circular edge")
    };
    let c = a.get("coedges", use_id)?;
    ensure!(
        boundary["kind"] == "ring"
            && items(&boundary["vertex_uses"])?.is_empty()
            && c["owner_loop"] == *loop_id
            && c["use_curve"].is_null()
            && items(&c["pcurves"])?.is_empty(),
        "invalid boss boundary"
    );
    Ok(c)
}

// All references to the separated records must be exhausted. The remaining
// arena will undergo the same identity, adjacency and carrier checks as a
// single stock operation, including every radial pair on the outer shell.
fn partition(data: &Value, basis: Basis) -> Result<(Boss, Value)> {
    let a = Arena::load(data, 8, 10, 10, 14, basis)?;
    let mut walls = a.0["faces"].values().copied().filter(|f| {
        f["loops"]["loops"].as_array().is_some_and(|l| l.len() == 2)
            && a.geometry("surfaces", &f["surface"])
                .is_ok_and(|g| g["kind"] == "cylinder")
    });
    let wall = walls.next().context("missing closed boss wall")?;
    let carrier = a.geometry("surfaces", &wall["surface"])?;
    let radius = carrier["radius"].as_f64().context("missing boss radius")?;
    let [cx, cy, _] = a.vector(&carrier["origin"])?;
    axial_unit(&a, carrier)?;
    ensure!(
        walls.next().is_none()
            && wall["loops"]["kind"] == "unspecified"
            && wall["shell"] == data["shells"][0]["id"]
            && sense(wall)? > 0.
            && radius > 4. * EPS,
        "ambiguous or inverted boss wall"
    );
    let mut boss = Boss {
        xy: [cx, cy],
        radius,
        levels: [0.; 2],
        faces: Default::default(),
    };
    let mut omit = BTreeMap::<&str, BTreeSet<&str>>::new();
    let mut remove = |table: &'static str, key: &str| -> Result<()> {
        // Use the arena's borrowed key so no edit depends on a face number.
        let stored = *a.0[table]
            .get_key_value(key)
            .context("dangling boss reference")?
            .0;
        ensure!(
            omit.entry(table).or_default().insert(stored),
            "reused boss record"
        );
        Ok(())
    };
    remove("faces", id(&wall["id"])?)?;
    remove("surfaces", id(&wall["surface"])?)?;
    let mut shoulder_loop = None;
    for lid in items(&wall["loops"]["loops"])? {
        let c = ring(&a, lid)?;
        let mate = a.get("coedges", &c["radial_next"])?;
        let peer_id = &mate["owner_loop"];
        let peer_loop = a.get("loops", peer_id)?;
        let peer = a.get("faces", &peer_loop["face"])?;
        let next = ring(&a, peer_id)?;
        let edge = a.get("edges", &c["edge"])?;
        let (z, axis) = circle(&a, edge, carrier, radius)?;
        let plane = a.geometry("surfaces", &peer["surface"])?;
        let contours = items(&peer["loops"]["loops"])?;
        let end = match contours.len() {
            2 => 0,
            1 => 1,
            _ => anyhow::bail!("unexpected boss attachment"),
        };
        ensure!(
            boss.faces[end].is_empty()
                && a.get("loops", lid)?["face"] == wall["id"]
                && next["id"] == mate["id"]
                && mate["edge"] == c["edge"]
                && mate["radial_next"] == c["id"]
                && sense(mate)? == -sense(c)?
                && axis * sense(mate)? == if end == 0 { -1. } else { 1. }
                && peer["shell"] == wall["shell"]
                && peer["loops"]["kind"] == "unspecified"
                && contours.iter().filter(|l| *l == peer_id).count() == 1
                && plane["kind"] == "plane"
                && same(a.vector(&plane["normal"])?, [0., 0., sense(peer)?])
                && near(a.vector(&plane["origin"])?[2], z),
            "disconnected or inverted boss boundary"
        );
        boss.faces[end] = id(&peer["id"])?.to_owned();
        boss.levels[end] = z;
        if end == 1 {
            remove("faces", id(&peer["id"])?)?;
            remove("surfaces", id(&peer["surface"])?)?;
        } else {
            shoulder_loop = Some(peer_id);
        }
        let vertex = a.get("vertices", &edge["ends"]["start"])?;
        for (key, v) in [
            ("loops", lid),
            ("loops", peer_id),
            ("coedges", &c["id"]),
            ("coedges", &mate["id"]),
            ("edges", &edge["id"]),
            ("curves", &edge["carrier"]["curve"]),
            ("vertices", &vertex["id"]),
            ("points", &vertex["point"]),
        ] {
            remove(key, id(v)?)?;
        }
    }
    ensure!(
        boss.levels[1] - boss.levels[0] > 4. * EPS,
        "degenerate raised boss"
    );
    let shoulder_loop = shoulder_loop.context("missing shoulder")?;
    let mut stock = data.clone();
    for (table, keys) in omit {
        stock[table]
            .as_array_mut()
            .context("missing table")?
            .retain(|v| v["id"].as_str().is_none_or(|k| !keys.contains(k)));
    }
    let shoulder = stock["faces"]
        .as_array_mut()
        .context("faces")?
        .iter_mut()
        .find(|f| f["id"] == boss.faces[0])
        .context("missing shoulder face")?;
    shoulder["loops"]["loops"]
        .as_array_mut()
        .context("loops")?
        .retain(|l| l != shoulder_loop);
    Ok((boss, stock))
}

fn evaluated_cut(ir: &CadIr, feature: &str) -> Result<(String, Value, f64)> {
    let [scope] = ir.design.scopes.as_slice() else {
        anyhow::bail!("expected one boss scope")
    };
    ensure!(
        !ir.fragment
            && scope.active_configuration.is_none()
            && scope.occurrences.is_empty()
            && scope.active_arrangements.is_empty(),
        "unsupported assembly or configuration"
    );
    let mut matches = ir
        .design
        .features
        .iter()
        .filter(|f| f.id.as_str() == feature);
    let f = matches.next().context("missing boss feature")?;
    let row = serde_json::to_value(f)?;
    let op = &row["definition"]["operation"];
    let e = &op["value"];
    let boolean = &e["output"]["boolean"];
    let target = &boolean["targets"];
    let amount = &e["span"]["end"]["value"];
    ensure!(
        matches.next().is_none()
            && f.component
                .as_ref()
                .is_none_or(|owner| owner == &scope.definition)
            && row["suppressed"] == json!({"kind":"literal","value":false})
            && row["placement"].is_null()
            && row["unstated"].is_null()
            && op["kind"] == "extrude"
            && e["output"]["body"]["kind"] == "solid"
            && boolean["kind"] == "apply"
            && boolean["op"]["kind"] == "cut"
            && target["kind"] == "selected"
            && target["at"]["kind"] == "input"
            && target["picks"]["kind"] == "named"
            && e["origin"]["kind"] == "profile_plane"
            && e["direction"]["kind"] == "profile_normal"
            && e["direction"]["reversed"] == json!({"kind":"literal","value":true})
            && e["span"]["kind"] == "between"
            && e["span"]["start"]["kind"] == "at_origin"
            && e["span"]["end"]["kind"] == "amount"
            && amount["kind"] == "negated",
        "unsupported boss cut"
    );
    let [pick] = items(&target["picks"]["value"])? else {
        anyhow::bail!("ambiguous cut target")
    };
    let depth = id(&amount["value"])?;
    let mut ps = ir
        .design
        .parameters
        .iter()
        .filter(|p| p.id.as_str() == depth);
    let p = serde_json::to_value(ps.next().context("missing cut depth")?)?;
    ensure!(
        ps.next().is_none()
            && p["scope"] == scope.definition.as_str()
            && p["owner"]["kind"] == "feature"
            && p["owner"]["value"] == feature
            && p["unit"] == json!([{"symbol":"mm","power":1}])
            && p["value"]["kind"] == "number",
        "unresolved cut depth"
    );
    let cut = -p["value"]["value"].as_f64().context("missing cut depth")?;
    let mut states = ir.design.evaluations.iter().filter(
        |ev| matches!(&ev.of,Evaluated::State(Position::After(Member::Feature(k))) if k==&f.id),
    );
    let ev = states.next().context("missing cut evaluation")?;
    ensure!(
        states.next().is_none()
            && ev.scope == scope.definition
            && ev.configuration.is_none()
            && ev.status == EvaluationStatus::Current
            && ev.content.is_some(),
        "ambiguous or stale cut evaluation"
    );
    let mut resolver = ir.evaluation_resolver().with_max_cached_states(1);
    let state = resolver.resolve(&ev.id, &DecodePolicy::service().limits)?;
    let t = state.records();
    let [body] = t.bodies.as_slice() else {
        anyhow::bail!("expected one cut body")
    };
    ensure!(
        state.owners().len() == 1
            && state.owners().get(&body.id) == Some(&scope.definition)
            && state.members().is_empty()
            && state.poses().is_empty()
            && state.instance_bodies().is_empty()
            && matches!((t.faces.len(), t.coedges.len()), (6, 24) | (8, 28))
            && pick["resolved"] == json!([{"kind":"body","value":body.id.as_str()}]),
        "body ownership, placement or cut target changed"
    );
    if t.faces.len() == 6 {
        // Keep the through distance frozen. A cached value cannot prove
        // continued clearance when its expression depends on other inputs.
        let expr = &p["definition"]["value"]["value"];
        ensure!(
            p["source_settings"]["f3d:role"]["value"]
                == json!({"kind":"literal","value":"AlongDistance"})
                && p["definition"]["kind"] == "expression"
                && p["definition"]["value"]["kind"] == "neutral"
                && items(&expr["refs"])?.is_empty()
                && items(&expr["measures"])?.is_empty()
                && expr["text"]
                    .as_str()
                    .and_then(|s| s.strip_suffix("[mm]"))
                    .and_then(|s| s.parse::<f64>().ok())
                    .is_some_and(|v| near(-v, cut)),
            "unproven through distance"
        );
    }
    Ok((ev.id.as_str().to_owned(), serde_json::to_value(t)?, cut))
}

/// Witness a tab left by a through cut. The nominal prism is measured
/// independently, then compared to the supplied stock envelope. This
/// does not assign identities to the omitted cutting sketch's edges.
pub(in crate::fusion::rounded) fn checkpoint(
    ir: &CadIr,
    feature: &str,
    oriented_bounds: Bounds,
    basis: Basis,
) -> Result<Proof> {
    let (evaluation_id, data, cut) = evaluated_cut(ir, feature)?;
    let a = Arena::read(&data, basis)?;
    let section = Section::infer_cap(&a)?;
    let (end_face_ids, volume_mm3, area_mm2) = check_shell(&a, &section, &data["shells"][0]["id"])?;
    let [lo, hi] = oriented_bounds;
    let radius = (hi[1] - lo[1]) * 0.5;
    let measured = section.bounds[1][2] - section.bounds[0][2];
    ensure!(
        radius > 4. * EPS
            && cut > (hi[2] - lo[2]).max(measured) + EPS
            && section
                .bounds
                .into_iter()
                .zip(oriented_bounds)
                .all(|(p, q)| same(p, q))
            && section
                .radii
                .into_iter()
                .zip([0., radius, radius, 0.])
                .all(|(a, b)| near(a, b)),
        "through cut disagrees with the tab envelope or fails to clear the stock"
    );
    Ok(Proof {
        evaluation_id,
        body_id: id(&data["bodies"][0]["id"])?.to_owned(),
        bounds_mm: basis.bounds(section.bounds),
        radii_mm: section.radii,
        volume_mm3,
        area_mm2,
        end_face_ids,
        tolerance_mm: EPS,
        omitted_occurrences: vec![],
        owner_occurrence: None,
    })
}

fn measure(data: &Value, basis: Basis, evaluation_id: String) -> Result<(Proof, f64, f64)> {
    let (boss, stock) = partition(data, basis)?;
    let a = Arena::read(&stock, basis)?;
    let section = Section::infer_cap(&a)?;
    let ([base, shoulder], volume, area) = check_shell(&a, &section, &stock["shells"][0]["id"])?;
    let [cx, cy, _] = section.centers[1];
    let r = boss.radius;
    let h = boss.levels[1] - boss.levels[0];
    ensure!(
        shoulder == boss.faces[0]
            && near(section.bounds[1][2], boss.levels[0])
            && near(boss.xy[0], cx)
            && near(boss.xy[1], cy)
            && r + 4. * EPS < section.radii[1]
            && r + 4. * EPS < cx - section.bounds[0][0],
        "boss meets the outer boundary or is not concentric"
    );
    let mut bounds = section.bounds;
    bounds[1][2] = boss.levels[1];
    let proof = Proof {
        evaluation_id,
        body_id: id(&data["bodies"][0]["id"])?.to_owned(),
        bounds_mm: basis.bounds(bounds),
        radii_mm: section.radii,
        volume_mm3: volume + PI * r * r * h,
        // The cap replaces exactly the disk removed from the shoulder.
        area_mm2: area + TAU * r * h,
        end_face_ids: [base, boss.faces[1].clone()],
        tolerance_mm: EPS,
        omitted_occurrences: vec![],
        owner_occurrence: None,
    };
    Ok((proof, r, h))
}

pub(in crate::fusion::rounded) fn validate(
    ir: &CadIr,
    feature_id: &str,
    oriented_bounds: Bounds,
    radius_mm: f64,
    basis: Basis,
    inner_radius_mm: f64,
    cut_mm: f64,
) -> Result<Proof> {
    let (evaluation_id, data, depth) = evaluated_cut(ir, feature_id)?;
    let (proof, r, h) = measure(&data, basis, evaluation_id)?;
    ensure!(
        near(cut_mm, depth)
            && near(h, depth)
            && near(inner_radius_mm, r)
            && near(radius_mm, proof.radii_mm[1])
            && basis
                .bounds(oriented_bounds)
                .into_iter()
                .zip(proof.bounds_mm)
                .all(|(p, q)| same(p, q)),
        "boss shell disagrees with authored dimensions"
    );
    Ok(proof)
}

#[test]
#[ignore = "MCAD_BOSS_F3D names a public source with one concentric shoulder cut"]
fn boss_boundary() -> Result<()> {
    use cadmpeg_ir::{Codec, DecodeOptions};
    let path = std::env::var_os("MCAD_BOSS_F3D").context("missing MCAD_BOSS_F3D")?;
    let bytes = crate::load(std::path::Path::new(&path))?;
    let decoded = cadmpeg_codec_f3d::F3dCodec
        .decode(
            &mut std::io::Cursor::new(bytes),
            &DecodeOptions {
                policy: DecodePolicy::service(),
                ..Default::default()
            },
        )
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    let ir = decoded.ir();
    // Discover the candidate and orientation entirely from resolved states.
    let mut found = None;
    for feature in &ir.design.features {
        let Ok((ev, records, depth)) = evaluated_cut(ir, feature.id.as_str()) else {
            continue;
        };
        for x in -3_i8..=3 {
            for y in -3_i8..=3 {
                for z in -3_i8..=3 {
                    let Ok(frame) = Basis::try_from([x, y, z]) else {
                        continue;
                    };
                    if let Ok((proof, _, h)) = measure(&records, frame, ev.clone()) {
                        ensure!(near(depth, h), "cut depth disagrees with boss height");
                        ensure!(found.is_none(), "ambiguous boss fixture");
                        found = Some((frame, proof, records.clone()));
                    }
                }
            }
        }
    }
    let (basis, proof, mut data) = found.context("no complete boss in source")?;
    let check = |data: &Value| measure(data, basis, proof.evaluation_id.clone());
    for key in [
        "faces", "surfaces", "loops", "edges", "curves", "vertices", "coedges",
    ] {
        data[key].as_array_mut().unwrap().reverse();
    }
    assert_eq!(check(&data)?.0, proof);
    for (i, e) in items(&data["edges"])?.iter().enumerate() {
        if e["ends"]["start"] == e["ends"]["end"] {
            let mut corrupt = data.clone();
            let hi = &mut corrupt["edges"][i]["carrier"]["param_range"][1];
            *hi = json!(hi.as_f64().unwrap() + TAU);
            assert!(check(&corrupt).is_err(), "accepted two coincident turns");
        }
    }
    for (i, c) in items(&data["coedges"])?.iter().enumerate() {
        let mut corrupt = data.clone();
        corrupt["coedges"][i]["sense"] = json!(if sense(c)? > 0. {
            "reversed"
        } else {
            "forward"
        });
        assert!(check(&corrupt).is_err(), "accepted inverted radial pair");
    }
    for (i, f) in items(&data["surfaces"])?.iter().enumerate() {
        if f["geometry"]["value"]["kind"] == "cylinder" {
            let mut corrupt = data.clone();
            let r = &mut corrupt["surfaces"][i]["geometry"]["value"]["radius"];
            *r = json!(r.as_f64().unwrap() + 0.001);
            assert!(check(&corrupt).is_err(), "accepted mismatched wall");
        }
    }
    Ok(())
}
