//! A generated face identifies each segment. Its radial neighbour identifies
//! the segment on each cap. Compare every oriented edge and every vertex in
//! that graph to the expected prism, without closest-point matching.
use super::*;
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Role {
    Cap(bool),
    Side(usize),
    Bore,
}
use Role::*;

type Corner = (usize, bool);
type Index<'a> = BTreeMap<&'a str, &'a Value>;
struct Tables<'a>(BTreeMap<&'static str, Index<'a>>);

impl<'a> Tables<'a> {
    fn new(g: &'a Value, n: usize, h: usize) -> Result<Self> {
        let mut tabs = BTreeMap::new();
        let w = n + h;
        for (k, size) in [
            ("bodies", 1),
            ("regions", 1),
            ("shells", 1),
            ("faces", w + 2),
            ("surfaces", w + 2),
            ("loops", w + 2 + 2 * h),
            ("edges", 3 * w),
            ("curves", 3 * w),
            ("coedges", 6 * w),
            ("pcurves", 6 * w),
            ("points", 2 * w),
            ("vertices", 2 * w),
            ("subds", 0),
            ("procedural_curves", 0),
            ("procedural_surfaces", 0),
        ] {
            let r = rows(&g[k])?;
            ensure!(r.len() == size, "unexpected {k} inventory");
            let mut records = Index::new();
            for x in r {
                ensure!(
                    records.insert(text(&x["id"])?, x).is_none(),
                    "duplicate {k} identity"
                );
            }
            tabs.insert(k, records);
        }
        Ok(Self(tabs))
    }
    fn get(&self, k: &str, ref_id: &Value) -> Result<&'a Value> {
        let id = text(ref_id)?;
        self.0
            .get(k)
            .and_then(|m| m.get(id))
            .copied()
            .with_context(|| format!("unbound {k} {id}"))
    }
    fn role(&self, map: &BTreeMap<&str, Role>, co: &Value) -> Result<Role> {
        let wire = self.get("loops", &co["owner_loop"])?;
        map.get(text(&wire["face"])?)
            .copied()
            .context("missing adjacent face")
    }
    fn surface(&self, face: &Value) -> Result<&'a Value> {
        let s = &self.get("surfaces", &face["surface"])?["geometry"];
        ensure!(s["kind"] == "solved", "unsolved surface");
        Ok(&s["value"])
    }
}

fn identify<'a>(p: &mut Linear, names: &'a Value, body: &Value) -> Result<BTreeMap<&'a str, Role>> {
    let mut map = BTreeMap::new();
    let by_line = p
        .boundary
        .edge_ids
        .iter()
        .enumerate()
        .map(|(i, k)| (k.as_str(), i))
        .collect::<BTreeMap<_, _>>();
    let mut unique = BTreeSet::new();
    let mut indexed = BTreeSet::new();
    let mut producer = None;
    let mut owner = None;
    p.side_faces = vec![String::new(); by_line.len()];
    for row in rows(names)? {
        let id = text(&row[0]["value"])?;
        let native = &row[1]["native"];
        ensure!(
            native["codec"] == "sldprt" && native["value"]["kind"] == "integers",
            "missing generator token"
        );
        let token = rows(&native["value"]["value"])?
            .iter()
            .map(|x| x.as_u64().context("invalid generator"))
            .collect::<Result<Vec<_>>>()?;
        if row[0]["kind"] == "body" {
            ensure!(
                row[0]["value"] == body["id"]
                    && token.len() == 1
                    && owner.replace(token[0]).is_none(),
                "invalid owner"
            );
            continue;
        }
        let name = &row[1]["name"];
        let x = &name["value"];
        ensure!(
            row[0]["kind"] == "face"
                && name["kind"] == "generated"
                && x["kind"] == "face"
                && x["feature"] == p.extrude,
            "unattributed face"
        );
        let role = match token.as_slice() {
            [40, _, _, 0, cap, 0] if *cap < 2 => {
                let end = *cap == 1;
                ensure!(
                    x["role"]["kind"] == if end { "end" } else { "start" }
                        && x["index"] == 0
                        && x.get("generator").is_none(),
                    "wrong cap"
                );
                p.cap_faces[*cap as usize] = id.into();
                Cap(end)
            }
            [74, _, _, 0, index] => {
                ensure!(
                    indexed.insert(*index) && x["role"]["kind"] == "side",
                    "wrong side"
                );
                let source = if let Some(r) = x.get("generator") {
                    ensure!(
                        r["kind"] == "sketch_entity" && x.get("index").is_none(),
                        "ambiguous side role"
                    );
                    Some(text(&r["value"])?)
                } else {
                    ensure!(x["index"] == *index, "unevidenced side index");
                    None
                };
                if let Some(&i) = source.and_then(|s| by_line.get(s)) {
                    p.side_faces[i] = id.into();
                    Side(i)
                } else {
                    let bore = p.bore.as_mut().context("unresolved generator")?;
                    ensure!(
                        source.is_none_or(|s| s == bore.sketch_circle.id),
                        "unsupported generator"
                    );
                    bore.face_id = id.into();
                    bore.indexed_side = source.is_none().then_some(*index);
                    Bore
                }
            }
            _ => bail!("unsupported extrusion face token"),
        };
        let source = (token[1], token[2]);
        ensure!(
            producer.replace(source).is_none_or(|old| old == source)
                && map.insert(id, role).is_none()
                && unique.insert(role),
            "duplicate or mixed generator identities"
        );
    }
    ensure!(
        map.len() == p.side_faces.len() + 2 + usize::from(p.bore.is_some())
            && owner.is_some()
            && producer.map(|s| s.0) == owner,
        "incomplete or foreign generator set"
    );
    Ok(map)
}

// Directed coedge endpoints as seen from outside the material.
fn ends(a: Role, b: Role, forward: bool, n: usize) -> Result<[Corner; 2]> {
    let next = |i| (i + 1) % n;
    Ok(match (a, b) {
        (Cap(end), Side(i)) | (Side(i), Cap(end)) => {
            let mut ids = [(i, end), (next(i), end)];
            if end != matches!(a, Cap(_)) {
                ids.reverse();
            }
            ids
        }
        (Side(i), Side(j)) if next(i) == j => [(j, false), (j, true)],
        (Side(i), Side(j)) if next(j) == i => [(i, true), (i, false)],
        (Cap(end), Bore) | (Bore, Cap(end)) => {
            ensure!(
                forward == (end == (a == Bore)),
                "incorrect circular trim orientation"
            );
            [(n, end); 2]
        }
        (Bore, Bore) => [(n, forward), (n, !forward)],
        _ => bail!("unexpected adjacency {a:?}/{b:?}"),
    })
}

fn scale(v: Xyz, s: f64) -> Xyz {
    v.map(|x| x * s)
}
fn unit(v: Xyz) -> Result<Xyz> {
    let m = dot(v, v).sqrt();
    ensure!(m > 1e-7 && m.is_finite(), "degenerate edge");
    Ok(scale(v, 1. / m))
}
fn uv(p: &Value) -> Result<[f64; 2]> {
    Ok([value(&p["u"])?, value(&p["v"])?])
}
fn near(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) < MM
}
fn forward(item: &Value) -> Result<bool> {
    match text(&item["sense"])? {
        "forward" => Ok(true),
        "reversed" => Ok(false),
        _ => bail!("unknown orientation"),
    }
}

fn orient(p: &Linear, role: Role, face: &Value, s: &Value) -> Result<()> {
    if role == Bore {
        let h = p.bore.as_ref().context("unknown bore")?;
        let u = xyz(&s["ref_direction"])?;
        ensure!(
            !forward(face)?
                && s["kind"] == "cylinder"
                && close(xyz(&s["axis"])?, scale(p.axis, -1.), ANGLE)
                && dot(u, p.axis).abs() < ANGLE
                && (dot(u, u) - 1.).abs() < ANGLE
                && close(xyz(&s["origin"])?, p.world(h.center_mm, true), MM)
                && (value(&s["radius"])? - h.radius_mm).abs() < MM,
            "incorrect bore surface"
        );
        return Ok(());
    }
    let (expected, point) = match role {
        Cap(end) => (
            scale(p.axis, if end { 1. } else { -1. }),
            p.world([0.; 2], end),
        ),
        Side(i) => {
            let v = &p.boundary.vertices_mm;
            let a = p.world(v[i], false);
            let b = p.world(v[(i + 1) % v.len()], false);
            (unit(cross(minus(b, a), p.axis))?, a)
        }
        Bore => unreachable!(),
    };
    let normal = xyz(&s["normal"])?;
    let u = xyz(&s["u_axis"])?;
    ensure!(
        s["kind"] == "plane"
            && close(
                scale(normal, if forward(face)? { 1. } else { -1. }),
                expected,
                MM
            )
            && dot(normal, u).abs() < ANGLE
            && (dot(u, u) - 1.).abs() < ANGLE
            && dot(normal, minus(point, xyz(&s["origin"])?)).abs() < MM,
        "misplaced plane {role:?}"
    );
    Ok(())
}

fn trim(
    t: &Tables<'_>,
    s: &Value,
    edge: &Value,
    co: &Value,
    role: Role,
    a: Xyz,
    b: Xyz,
) -> Result<()> {
    let curve = &t.get("curves", &edge["carrier"]["curve"])?["geometry"];
    let pc = &t.get("pcurves", &one(&co["pcurves"])?["pcurve"])?["geometry"];
    ensure!(curve["kind"] == "solved", "unsolved curve");
    let c = &curve["value"];
    let start = xyz(&s["origin"])?;
    if role == Bore {
        let o = uv(&pc["origin"])?;
        let d = uv(&pc["direction"])?;
        let z = xyz(&s["axis"])?;
        ensure!(pc["kind"] == "line", "unknown bore trace");
        if c["kind"] == "circle" {
            ensure!(
                near(o, [PI, dot(minus(a, start), z)])
                    && near(d, [-1., 0.])
                    && close(
                        xyz(&c["ref_direction"])?,
                        scale(xyz(&s["ref_direction"])?, -1.),
                        MM
                    )
                    && close(xyz(&c["axis"])?, scale(z, -1.), MM)
                    && (value(&s["radius"])? - value(&c["radius"])?).abs() < MM,
                "bad bore trace"
            );
        } else {
            ensure!(
                near(o, [if forward(co)? { -PI } else { PI }, 0.])
                    && near(d, [0., 1.])
                    && close(xyz(&c["direction"])?, z, ANGLE)
                    && close(xyz(&c["origin"])?, a, MM),
                "bad bore seam"
            );
        }
        return Ok(());
    }
    let u = xyz(&s["u_axis"])?;
    let v = cross(xyz(&s["normal"])?, u);
    let project = |d| [dot(d, u), dot(d, v)];
    if c["kind"] == "circle" {
        let center = xyz(&c["center"])?;
        let x = xyz(&c["ref_direction"])?;
        let r = value(&c["radius"])?;
        ensure!(
            pc["kind"] == "circle"
                && (r - value(&pc["radius"])?).abs() < MM
                && close(minus(a, center), scale(x, r), MM)
                && near(uv(&pc["center"])?, project(minus(center, start)))
                && near(uv(&pc["x_axis"])?, project(x))
                && near(uv(&pc["y_axis"])?, project(cross(xyz(&c["axis"])?, x))),
            "cap circle differs from trim"
        );
    } else {
        let dir = xyz(&c["direction"])?;
        let origin = xyz(&c["origin"])?;
        ensure!(
            pc["kind"] == "line"
                && c["kind"] == "line"
                && close(dir, unit(minus(b, a))?, MM)
                && close(cross(dir, minus(a, origin)), [0.; 3], MM)
                && near(uv(&pc["origin"])?, project(minus(origin, start)))
                && near(uv(&pc["direction"])?, project(dir)),
            "inconsistent line trace on {role:?}"
        );
    }
    Ok(())
}

pub(super) fn verify(p: &mut Linear, names: &Value, g: &Value) -> Result<()> {
    let n = p.boundary.vertices_mm.len();
    let h = usize::from(p.bore.is_some());
    let t = Tables::new(g, n, h)?;
    let shell = one(&g["shells"])?;
    let region = one(&g["regions"])?;
    let body = one(&g["bodies"])?;
    ensure!(
        body["kind"] == "solid"
            && region["body"] == body["id"]
            && one(&region["shells"])? == &shell["id"]
            && shell["region"] == region["id"]
            && shell["members"] == json!([]),
        "inconsistent shell"
    );
    let roles = identify(p, names, body)?;
    let mut trace = Vec::new();
    let mut seen = BTreeSet::new();
    let mut corners = BTreeMap::new();
    let mut coedge_keys = BTreeSet::new();
    let mut seen_once = |id: &Value| -> Result<()> {
        ensure!(
            seen.insert(text(id)?.to_owned()),
            "reused topology identifier {id}"
        );
        Ok(())
    };
    for f in rows(&g["faces"])? {
        let id = text(&f["id"])?;
        let role = *roles.get(id).context("face lacks generator")?;
        let surface = t.surface(f)?;
        seen_once(&f["surface"])?;
        let wires = rows(&f["loops"]["loops"])?;
        ensure!(
            f["shell"] == shell["id"]
                && f["loops"]["kind"] == "unspecified"
                && wires.len() == 1 + if matches!(role, Cap(_)) { h } else { 0 },
            "face has wrong boundaries"
        );
        for wire in wires {
            seen_once(wire)?;
            let wire = t.get("loops", wire)?;
            let boundary = &wire["boundary"];
            let uses = rows(&boundary["coedges"])?;
            let expected = if matches!(role, Cap(_)) {
                if h == 1 && uses.len() == 1 { 1 } else { n }
            } else {
                4
            };
            ensure!(
                wire["face"] == id
                    && boundary["kind"] == "ring"
                    && boundary["vertex_uses"] == json!([])
                    && uses.len() == expected,
                "invalid boundary"
            );
            let mut directed = Vec::new();
            for use_id in uses {
                seen_once(use_id)?;
                let co = t.get("coedges", use_id)?;
                let twin = t.get("coedges", &co["radial_next"])?;
                let other = t.role(&roles, twin)?;
                let fwd = forward(co)?;
                let mut key = ends(role, other, fwd, n)?;
                ensure!(
                    co["owner_loop"] == wire["id"]
                        && twin["radial_next"] == *use_id
                        && twin["edge"] == co["edge"]
                        && fwd != forward(twin)?
                        && coedge_keys.insert((role, key)),
                    "broken radial link"
                );
                directed.push(key);
                if !fwd {
                    key.reverse();
                }
                let edge = t.get("edges", &co["edge"])?;
                if fwd {
                    seen_once(&edge["id"])?;
                    seen_once(&edge["carrier"]["curve"])?;
                }
                seen_once(&one(&co["pcurves"])?["pcurve"])?;
                let mut ends = [[0.; 3]; 2];
                for (i, slot) in ["start", "end"].iter().enumerate() {
                    let v = t.get("vertices", &edge["ends"][*slot])?;
                    let point = xyz(&t.get("points", &v["point"])?["position"])?;
                    if let Some((prior, _)) = corners.insert(key[i], (text(&v["id"])?, point)) {
                        ensure!(prior == v["id"], "inconsistent corner identity");
                    } else {
                        seen_once(&v["id"])?;
                        seen_once(&v["point"])?;
                    }
                    ends[i] = point;
                }
                let curve = &t.get("curves", &edge["carrier"]["curve"])?["geometry"]["value"];
                if key[0] == key[1] || role == Bore && other == Bore {
                    let circle = key[0] == key[1];
                    let params = rows(&edge["carrier"]["param_range"])?;
                    ensure!(
                        curve["kind"] == if circle { "circle" } else { "line" }
                            && params.len() == 2
                            && value(&params[0])?.abs() < ANGLE
                            && (value(&params[1])? - if circle { TAU } else { p.length_mm }).abs()
                                < MM,
                        "bad trim extent"
                    );
                } else {
                    ensure!(
                        curve["kind"] == "line" && edge["carrier"].get("param_range").is_none(),
                        "nonlinear boundary edge"
                    );
                }
                trim(&t, surface, edge, co, role, ends[0], ends[1])
                    .with_context(|| format!("coedge {use_id}"))?;
            }
            ensure!(
                directed
                    .iter()
                    .zip(directed.iter().cycle().skip(1))
                    .all(|(a, b)| a[1] == b[0]),
                "broken directed loop"
            );
        }
        trace.push((role, f, surface));
    }
    ensure!(corners.len() == 2 * (n + h), "incomplete prism");
    for i in 0..n + h {
        let (a, b) = (
            corners.get(&(i, false)).context("no start point")?.1,
            corners.get(&(i, true)).context("no end point")?.1,
        );
        let reference = if i == n {
            let h = p.bore.as_mut().context("missing bore")?;
            let face = find(&g["faces"], &h.face_id)?;
            let surface = t.surface(face)?;
            let origin = xyz(&surface["origin"])?;
            let r = value(&surface["radius"])?;
            let uv = [dot(origin, p.x_axis), dot(origin, cross(p.axis, p.x_axis))];
            let d = (uv[0] - h.center_mm[0])
                .hypot(uv[1] - h.center_mm[1])
                .max((r - h.radius_mm).abs());
            ensure!(d < MM, "bore does not match the sketch circle");
            p.max_sketch_delta_mm = p.max_sketch_delta_mm.max(d);
            h.center_mm = uv;
            h.radius_mm = r;
            let offset = scale(xyz(&surface["ref_direction"])?, r);
            let projected = minus(origin, offset);
            [
                dot(projected, p.x_axis),
                dot(projected, cross(p.axis, p.x_axis)),
            ]
        } else {
            let xy = [dot(a, p.x_axis), dot(a, cross(p.axis, p.x_axis))];
            let [u, v] = p.boundary.vertices_mm[i];
            let d = (xy[0] - u).hypot(xy[1] - v);
            ensure!(d < MM, "sketch and boundary differ by {d} mm at {i}");
            p.max_sketch_delta_mm = p.max_sketch_delta_mm.max(d);
            p.boundary.vertices_mm[i] = xy;
            xy
        };
        ensure!(
            close(a, p.world(reference, false), MM) && close(b, p.world(reference, true), MM),
            "incorrect axial span or placement at {i}"
        );
    }
    for (role, face, surface) in trace {
        orient(p, role, face, surface)?;
    }
    Ok(())
}
