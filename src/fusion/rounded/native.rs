//! Measure a stock extrusion in its own oriented axes. All native geometry
//! is rotated into those coordinates, including curve and surface directions.
//! The shell supplies every metric. Use sketch dimensions only for comparison.
use super::geometry::Basis;
use anyhow::{Context, Result, ensure};
use cadmpeg_core::decode::DecodePolicy;
use cadmpeg_ir::CadIr;
use cadmpeg_ir::design::{
    evaluation::EvaluationStatus,
    refs::{Evaluated, Member, Position},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, PI};

const EPS: f64 = 1e-7;
type Pt = [f64; 3];
type Bounds = [Pt; 2];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Proof {
    pub evaluation_id: String,
    pub body_id: String,
    pub bounds_mm: [[f64; 3]; 2],
    /// SW, SE, NE, NW in the sketch axes. A single east semicircle
    /// occupies both eastern radii. Four zeros denote a sharp rectangle.
    /// For a bent angle, slots 1 and 3 hold its inner and outer radii.
    pub radii_mm: [f64; 4],
    pub volume_mm3: f64,
    pub area_mm2: f64,
    /// End faces ordered against, then along, the positive sweep axis.
    pub end_face_ids: [String; 2],
    pub tolerance_mm: f64,
    /// Child products belong to the edited component but are not stock
    /// geometry. No geometry or world placement is inferred from these IDs.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub omitted_occurrences: Vec<String>,
    /// A definition-local body may live in a single identity child of the
    /// sketch owner. The historical state must agree with this occurrence.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub owner_occurrence: Option<String>,
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= EPS
}
fn same(a: Pt, b: Pt) -> bool {
    (0..3).all(|i| near(a[i], b[i]))
}
fn vector(v: &Value) -> Result<Pt> {
    let n = |k: &str| v[k].as_f64().context("incomplete native vector");
    Ok([n("x")?, n("y")?, n("z")?])
}
fn id(v: &Value) -> Result<&str> {
    v.as_str()
        .filter(|s| !s.is_empty())
        .context("missing native id")
}
fn items(v: &Value) -> Result<&[Value]> {
    Ok(v.as_array().context("missing native records")?)
}
fn sense(v: &Value) -> Result<f64> {
    match id(&v["sense"])? {
        "forward" => Ok(1.),
        "reversed" => Ok(-1.),
        _ => anyhow::bail!("unsupported orientation"),
    }
}

struct Arena<'a>(BTreeMap<&'static str, BTreeMap<&'a str, &'a Value>>, Basis);
impl<'a> Arena<'a> {
    fn read(data: &'a Value, basis: Basis) -> Result<Self> {
        // A prism over an n-segment outline has n walls, two caps and
        // three n-edge cycles or sets (two outlines and n axial edges).
        let sides = match items(&data["faces"])?.len() {
            6 => 4,
            10 => 8,
            _ => anyhow::bail!("unsupported prism face count"),
        };
        Self::load(data, sides + 2, sides + 2, 2 * sides, 3 * sides, basis)
    }

    fn load(
        data: &'a Value,
        faces: usize,
        loops: usize,
        vertices: usize,
        edges: usize,
        basis: Basis,
    ) -> Result<Self> {
        let mut tables = BTreeMap::new();
        for (key, n) in [
            ("bodies", 1),
            ("regions", 1),
            ("shells", 1),
            ("faces", faces),
            ("loops", loops),
            ("surfaces", faces),
            ("vertices", vertices),
            ("points", vertices),
            ("coedges", 2 * edges),
            ("edges", edges),
            ("curves", edges),
            ("subds", 0),
            ("pcurves", 0),
            ("procedural_surfaces", 0),
            ("procedural_curves", 0),
        ] {
            let rows = items(&data[key])?;
            ensure!(rows.len() == n, "unexpected count of {key}");
            let mut table = BTreeMap::new();
            for r in rows {
                ensure!(
                    table.insert(id(&r["id"])?, r).is_none(),
                    "duplicate {key} id"
                );
            }
            tables.insert(key, table);
        }
        let (b, r, s) = (&data["bodies"][0], &data["regions"][0], &data["shells"][0]);
        ensure!(
            [b, r, s].iter().all(|v| v["unstated"].is_null())
                && b["kind"] == "solid"
                && b["transform"] == json!([[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]])
                && r["body"] == b["id"]
                && s["region"] == r["id"]
                && items(&r["shells"])?.len() == 1
                && r["shells"][0] == s["id"]
                && items(&s["members"])?.is_empty(),
            "incomplete or placed solid"
        );
        Ok(Self(tables, basis))
    }
    fn get(&self, key: &str, v: &Value) -> Result<&'a Value> {
        self.0[key]
            .get(id(v)?)
            .copied()
            .context("missing native reference")
    }
    fn vector(&self, v: &Value) -> Result<Pt> {
        Ok(self.1.local(vector(v)?))
    }
    fn point(&self, v: &Value) -> Result<Pt> {
        self.vector(&self.get("points", &self.get("vertices", v)?["point"])?["position"])
    }
    // A cylindrical support can start beyond its trimmed face and run back
    // toward the sketch. This changes the axial coordinate, not the outward
    // normal. The loops, edge parameters and face sense prove orientation.
    fn wall_axis(&self, wall: &Value, semicircle: bool) -> Result<bool> {
        let [u, v, n] = self.vector(&wall["axis"])?;
        Ok(near(u, 0.) && near(v, 0.) && near(if semicircle { n.abs() } else { n }, 1.))
    }
    fn geometry(&self, key: &str, v: &Value) -> Result<&'a Value> {
        let g = &self.get(key, v)?["geometry"];
        ensure!(g["kind"] == "solved", "unsolved geometry");
        Ok(&g["value"])
    }
}

// Label each native vertex by its geometric role. The +Z ring runs CCW from
// SW (or its south tangent). The lower ring shares these XY labels.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Profile {
    Rectangle,
    Cap,
    Angle,
}
struct Section {
    profile: Profile,
    bounds: Bounds,
    radii: [f64; 4],
    outline: Vec<Pt>,
    centers: [Pt; 4],
}
impl Section {
    /// Two concentric circles define a bent angle in the NW quadrant. Infer
    /// their values independently, then let the shell checks prove all six
    /// straight walls, both arc senses, all tangencies and both caps.
    fn infer_angle(a: &Arena<'_>) -> Result<Self> {
        let mut walls = Vec::new();
        for face in a.0["faces"].values() {
            let surf = a.geometry("surfaces", &face["surface"])?;
            if surf["kind"] == "cylinder" {
                let [x, y, _] = a.vector(&surf["origin"])?;
                let r = surf["radius"].as_f64().context("missing angle radius")?;
                walls.push((r, x, y));
            }
        }
        walls.sort_by(|a, b| a.0.total_cmp(&b.0));
        let &[(inner, x, y), (outer, u, v)] = walls.as_slice() else {
            anyhow::bail!("expected two bend radii")
        };
        ensure!(
            near(x, u) && near(y, v) && inner > 4. * EPS && outer > inner + 4. * EPS,
            "expected distinct concentric bend radii"
        );
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for vertex in a.0["vertices"].values() {
            let p = a.point(&vertex["id"])?;
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        let ([west, south, z], [east, north, top]) = (lo, hi);
        ensure!(
            near(west, x - outer)
                && near(north, y + outer)
                && east > x + 4. * EPS
                && y > south + 4. * EPS
                && top > z + 4. * EPS,
            "invalid angle leg or sweep extent"
        );
        Ok(Self {
            profile: Profile::Angle,
            bounds: [lo, hi],
            radii: [0., inner, 0., outer],
            outline: vec![
                [west, south, z],
                [x - inner, south, z],
                [x - inner, y, z],
                [x, y + inner, z],
                [east, y + inner, z],
                [east, north, z],
                [x, north, z],
                [west, y, z],
            ],
            centers: [[x, y, z]; 4],
        })
    }

    /// Infer the section using only the evaluated body. The two tangent
    /// vertices have the same X, so vertex bounds alone omit the entire nose.
    /// The shared edge and shell checks still have to prove both half-turns,
    /// their orientation, and the wall connections.
    fn infer_cap(a: &Arena<'_>) -> Result<Section> {
        ensure!(a.0["faces"].len() == 6, "expected four stock walls");
        let mut cylinder = None;
        for f in a.0["faces"].values() {
            let g = a.geometry("surfaces", &f["surface"])?;
            match id(&g["kind"])? {
                "plane" => continue,
                "cylinder" => ensure!(cylinder.replace(g).is_none(), "multiple curved walls"),
                _ => anyhow::bail!("unexpected stock surface"),
            }
        }
        let wall = cylinder.context("missing semicircular wall")?;
        let [cx, cy, _] = a.vector(&wall["origin"])?;
        let r = wall["radius"].as_f64().context("missing wall radius")?;
        let reference = a.vector(&wall["ref_direction"])?;
        ensure!(
            r > 4. * EPS
                && a.wall_axis(wall, true)?
                && near(reference[2], 0.)
                && near(libm::hypot(reference[0], reference[1]), 1.),
            "invalid semicircular wall"
        );

        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for v in a.0["vertices"].values() {
            let p = a.point(&v["id"])?;
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        let [x, y, z] = lo;
        let [tangent, v, top] = hi;
        ensure!(
            cx - x > 4. * EPS
                && top - z > 4. * EPS
                && near(tangent, cx)
                && near(y, cy - r)
                && near(v, cy + r)
                && (cx + r).is_finite(),
            "semicircular wall and stock extents disagree"
        );
        let center = [cx, cy, z];
        Ok(Section {
            bounds: [lo, [cx + r, v, top]],
            radii: [0., r, r, 0.],
            outline: vec![[x, y, z], [cx, y, z], [cx, v, z], [x, v, z]],
            centers: [[x, y, z], center, center, [x, v, z]],
            profile: Profile::Cap,
        })
    }

    fn infer(a: &Arena<'_>) -> Result<Self> {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for v in a.0["vertices"].values() {
            let p = a.point(&v["id"])?;
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        ensure!(
            (0..3).all(|i| hi[i] - lo[i] > 4. * EPS),
            "degenerate extents"
        );
        let mut radii = [0.; 4];
        let mut seen = [0; 4];
        for e in a.0["edges"].values() {
            let c = a.geometry("curves", &e["carrier"]["curve"])?;
            if c["kind"] != "circle" {
                continue;
            }
            let center = a.vector(&c["center"])?;
            let r = c["radius"].as_f64().context("missing radius")?;
            let (p, q) = (a.point(&e["ends"]["start"])?, a.point(&e["ends"]["end"])?);
            // Sum the two radial vectors. Its signs identify the quadrant,
            // even when one radius exceeds half a bounding-box dimension.
            let d = |i: usize| (p[i] - center[i]) + (q[i] - center[i]);
            ensure!(
                r > 4. * EPS && near(d(0).abs(), r) && near(d(1).abs(), r),
                "non-quadrant arc"
            );
            let k = match (d(0) > 0., d(1) > 0.) {
                (false, false) => 0,
                (true, false) => 1,
                (true, true) => 2,
                (false, true) => 3,
            };
            ensure!(
                seen[k] == 0 || near(radii[k], r),
                "radius varies along axis"
            );
            radii[k] = r;
            seen[k] += 1;
        }
        let sharp = a.0["faces"].len() == 6;
        ensure!(
            seen == if sharp { [0; 4] } else { [2; 4] },
            "corner arcs disagree with wall count"
        );
        let [x, y, z] = lo;
        let [u, v, _] = hi;
        let [sw, se, ne, nw] = radii;
        ensure!(
            u - x > sw + se + 4. * EPS
                && u - x > nw + ne + 4. * EPS
                && v - y > sw + nw + 4. * EPS
                && v - y > se + ne + 4. * EPS,
            "tangent segments overlap"
        );
        let outline = if sharp {
            vec![[x, y, z], [u, y, z], [u, v, z], [x, v, z]]
        } else {
            vec![
                [x + sw, y, z],
                [u - se, y, z],
                [u, y + se, z],
                [u, v - ne, z],
                [u - ne, v, z],
                [x + nw, v, z],
                [x, v - nw, z],
                [x, y + sw, z],
            ]
        };
        let centers = [
            [x + sw, y + sw, z],
            [u - se, y + se, z],
            [u - ne, v - ne, z],
            [x + nw, v - nw, z],
        ];
        Ok(Self {
            profile: Profile::Rectangle,
            bounds: [lo, hi],
            radii,
            outline,
            centers,
        })
    }
    fn vertex(&self, i: usize) -> Pt {
        let n = self.outline.len();
        let mut p = self.outline[i % n];
        p[2] = self.bounds[i / n][2];
        p
    }
    fn slot(&self, p: Pt) -> Result<usize> {
        (0..2 * self.outline.len())
            .find(|&i| same(p, self.vertex(i)))
            .context("non-tangent vertex")
    }
    fn arc(&self, i: usize) -> bool {
        match self.profile {
            Profile::Cap => i % 4 == 1,
            Profile::Angle => i % 4 == 2,
            Profile::Rectangle => self.outline.len() == 8 && i % 2 == 1,
        }
    }
    fn curvature(&self, i: usize) -> f64 {
        if self.profile == Profile::Angle && i % 8 == 2 {
            -1.
        } else {
            1.
        }
    }
    fn angle(&self) -> f64 {
        if self.profile == Profile::Cap {
            PI
        } else {
            FRAC_PI_2
        }
    }

    // Every carrier must agree with its two vertices and native parameter
    // interval. In particular a major circular arc has the same endpoints.
    fn edge(&self, a: &Arena<'_>, e: &Value) -> Result<()> {
        let cap = &e["carrier"];
        let g = a.geometry("curves", &cap["curve"])?;
        // Preserve the signed parameter interval. A cut may trim a line
        // entirely before the carrier origin, or across it.
        let [start, end] = items(&cap["param_range"])? else {
            anyhow::bail!("expected a single edge interval")
        };
        let t0 = start.as_f64().context("missing trim start")?;
        let t1 = end.as_f64().context("missing trim end")?;
        let (p, q) = (a.point(&e["ends"]["start"])?, a.point(&e["ends"]["end"])?);
        ensure!(t1 > t0, "invalid edge trim");
        let (i, j) = (self.slot(p)?, self.slot(q)?);
        let n = self.outline.len();
        let adjacent = |u: usize, v: usize| u / n == v / n && (u + 1) % n == v % n;
        let forward = adjacent(i, j) && self.arc(i);
        let reverse = self.profile != Profile::Rectangle && adjacent(j, i) && self.arc(j);
        if forward || reverse {
            // A later cut can reverse a circular carrier and its endpoints.
            // Its parameter interval still increases. Require the axis to
            // reverse too, so this remains the same side of the circle.
            let axis = if forward {
                self.curvature(i)
            } else {
                -self.curvature(j)
            };
            let last = if forward { j } else { i };
            let k = (last % n) / 2;
            let mut center = self.centers[k];
            center[2] = p[2];
            let r = self.radii[k];
            ensure!(
                g["kind"] == "circle"
                    && same(a.vector(&g["center"])?, center)
                    && same(a.vector(&g["axis"])?, [0., 0., axis])
                    && g["radius"].as_f64().is_some_and(|x| near(x, r))
                    && (t1 - t0 - self.angle()).abs() * r.max(1.) <= EPS,
                "invalid circular arc"
            );
            let v = a.vector(&g["ref_direction"])?;
            let on = |t: f64| {
                let (s, c) = libm::sincos(t);
                let s = axis * s;
                [
                    center[0] + r * (v[0] * c - v[1] * s),
                    center[1] + r * (v[1] * c + v[0] * s),
                    center[2],
                ]
            };
            ensure!(
                near(v[2], 0.) && same(on(t0), p) && same(on(t1), q),
                "arc trim mismatch"
            );
            if self.profile == Profile::Cap {
                // Diametrically opposite endpoints alone admit either half.
                let tip = [center[0] + r, center[1], center[2]];
                ensure!(
                    near(libm::hypot(v[0], v[1]), 1.) && same(on(t0 + (t1 - t0) * 0.5), tip),
                    "trimmed semicircle misses the outer extremum"
                );
            }
        } else {
            let straight = (adjacent(i, j) && !self.arc(i)) || (adjacent(j, i) && !self.arc(j));
            ensure!(
                g["kind"] == "line" && (straight || i.abs_diff(j) == n),
                "unexpected edge type"
            );
            let (o, d) = (a.vector(&g["origin"])?, a.vector(&g["direction"])?);
            let on = |t: f64| std::array::from_fn(|k| o[k] + t * d[k]);
            ensure!(same(on(t0), p) && same(on(t1), q), "line trim mismatch");
        }
        Ok(())
    }
}

fn check_shell(a: &Arena<'_>, s: &Section, shell: &Value) -> Result<([String; 2], f64, f64)> {
    let n = s.outline.len();
    let mut used = BTreeSet::new();
    for v in a.0["vertices"].values() {
        ensure!(
            used.insert(s.slot(a.point(&v["id"])?)?),
            "duplicate tangent vertex"
        );
    }
    let mut curves = BTreeSet::new();
    let mut pairs = BTreeSet::new();
    for e in a.0["edges"].values() {
        s.edge(a, e)?;
        let (p, q) = (id(&e["ends"]["start"])?, id(&e["ends"]["end"])?);
        ensure!(
            curves.insert(id(&e["carrier"]["curve"])?) && pairs.insert((p.min(q), p.max(q))),
            "reused edge"
        );
    }
    let mut halves = BTreeSet::new();
    let mut edges = BTreeSet::new();
    let mut faces = BTreeSet::new();
    let mut end_ids = [String::new(), String::new()];
    let (mut areas, mut lengths) = ([0.; 2], [0.; 2]);
    for f in a.0["faces"].values() {
        ensure!(
            f["shell"] == *shell && f["loops"]["kind"] == "unspecified",
            "partial face"
        );
        let [lid] = items(&f["loops"]["loops"])? else {
            anyhow::bail!("expected single face ring")
        };
        let l = a.get("loops", lid)?;
        let boundary = &l["boundary"];
        ensure!(
            l["face"] == f["id"]
                && boundary["kind"] == "ring"
                && items(&boundary["vertex_uses"])?.is_empty(),
            "invalid boundary"
        );
        let mut ring = vec![];
        let mut first = None;
        let mut prior = None;
        for cid in items(&boundary["coedges"])? {
            let c = a.get("coedges", cid)?;
            let twin = a.get("coedges", &c["radial_next"])?;
            ensure!(
                halves.insert(id(cid)?)
                    && c["owner_loop"] == *lid
                    && c["use_curve"].is_null()
                    && items(&c["pcurves"])?.is_empty()
                    && twin["radial_next"] == *cid
                    && twin["edge"] == c["edge"]
                    && sense(c)? == -sense(twin)?,
                "invalid radial pair"
            );
            edges.insert(id(&c["edge"])?);
            let ends = &a.get("edges", &c["edge"])?["ends"];
            let (mut p, mut q) = (&ends["start"], &ends["end"]);
            if sense(c)? < 0. {
                std::mem::swap(&mut p, &mut q);
            }
            ensure!(prior.is_none_or(|x| x == p), "discontinuous ring");
            first.get_or_insert(p);
            prior = Some(q);
            ring.push(s.slot(a.point(p)?)?);
        }
        ensure!(first == prior, "open ring");
        let surf = a.geometry("surfaces", &f["surface"])?;
        let origin = a.vector(&surf["origin"])?;
        let normal = || -> Result<Pt> {
            ensure!(surf["kind"] == "plane", "expected plane");
            let sign = sense(f)?;
            Ok(a.vector(&surf["normal"])?.map(|v| v * sign))
        };
        // On the four-sided stock every face has four edges. Distinguish
        // caps from walls using layer membership, including orientation.
        if ring.len() == n && ring.iter().all(|i| *i / n == ring[0] / n) {
            let end = ring[0] / n;
            let sign = if end == 0 { -1. } else { 1. };
            ensure!(
                faces.insert(n + end)
                    && same(normal()?, [0., 0., sign])
                    && near(origin[2], s.bounds[end][2]),
                "wrong end face"
            );
            end_ids[end] = id(&f["id"])?.to_owned();
            for k in 0..n {
                let i = ring[k];
                let j = ring[(k + 1) % n];
                let offset = if end == 0 { n - 1 } else { 1 };
                ensure!((i + offset) % n == j % n, "misoriented cap");
                let (p, q) = (s.vertex(i), s.vertex(j));
                // Signed XY area of the chord, plus the exact circular
                // segment for a quarter or half-turn. The SW datum avoids
                // the large-coordinate cancellation of a global shoelace.
                let [x, y, _] = s.bounds[0];
                areas[end] += sign * ((p[0] - x) * (q[1] - y) - (q[0] - x) * (p[1] - y)) * 0.5;
                let start = if end == 0 { j } else { i };
                if s.arc(start) {
                    let r = s.radii[((start + 1) % n) / 2];
                    // Segment area = r² (angle − sin(angle)) / 2.
                    let sine = if s.profile == Profile::Cap { 0. } else { 1. };
                    areas[end] += s.curvature(start) * 0.5 * r * r * (s.angle() - sine);
                    lengths[end] += r * s.angle();
                } else {
                    lengths[end] += libm::hypot(p[0] - q[0], p[1] - q[1]);
                }
            }
        } else {
            ensure!(ring.len() == 4, "unexpected wall boundary");
            let k = (0..4)
                .find(|&k| ring[k] < n && ring[(k + 1) % 4] < n)
                .context("missing lower boundary")?;
            let i = ring[k];
            let j = (i + 1) % n;
            ensure!(
                faces.insert(i) && (0..4).all(|t| ring[(k + t) % 4] == [i, j, j + n, i + n][t]),
                "incorrect side connections"
            );
            if !s.arc(i) {
                // CCW lower boundary puts the outward normal on the right.
                // Use the two actual neighboring vertices so re-entrant
                // walls receive their correct sense too.
                let dx = s.outline[j][0] - s.outline[i][0];
                let dy = s.outline[j][1] - s.outline[i][1];
                let (axis, expected) = match (near(dx, 0.), near(dy, 0.)) {
                    (true, false) => (0, [dy.signum(), 0., 0.]),
                    (false, true) => (1, [0., -dx.signum(), 0.]),
                    _ => anyhow::bail!("expected a nondegenerate axial wall"),
                };
                ensure!(
                    same(normal()?, expected) && near(origin[axis], s.outline[i][axis]),
                    "wrong wall plane"
                );
            } else {
                let c = j / 2;
                ensure!(
                    surf["kind"] == "cylinder"
                        && sense(f)? == s.curvature(i)
                        && a.wall_axis(surf, s.profile == Profile::Cap)?
                        && near(origin[0], s.centers[c][0])
                        && near(origin[1], s.centers[c][1])
                        && surf["radius"].as_f64().is_some_and(|r| near(r, s.radii[c])),
                    "wrong corner cylinder"
                );
            }
        }
    }
    ensure!(
        faces.len() == n + 2 && halves.len() == 6 * n && edges.len() == 3 * n,
        "incomplete prism shell"
    );
    let h = s.bounds[1][2] - s.bounds[0][2];
    let area = areas[1];
    let perimeter = lengths[1];
    ensure!(
        area > 0.
            && perimeter > 0.
            && (area - areas[0]).abs() <= EPS * perimeter
            && near(perimeter, lengths[0]),
        "cap properties disagree"
    );
    Ok((end_ids, area * h, area * 2. + perimeter * h))
}

/// Compare only the requested feature's nominal after-state. Historical
/// face labels identify that state and never authorize later sketch picks.
pub(super) fn validate(
    ir: &CadIr,
    feature: &str,
    bounds_mm: [[f64; 3]; 2],
    radii_mm: [f64; 4],
    basis: Basis,
) -> Result<Proof> {
    ensure!(
        radii_mm == [0.; 4] || radii_mm.iter().all(|r| *r > 4. * EPS),
        "expected sharp or uniformly rounded corner types"
    );
    validate_section(ir, feature, bounds_mm, radii_mm, basis, Profile::Rectangle)
}

pub(super) fn validate_cap(
    ir: &CadIr,
    feature: &str,
    bounds_mm: Bounds,
    radius_mm: f64,
    basis: Basis,
) -> Result<Proof> {
    ensure!(radius_mm > 4. * EPS, "missing semicircle radius");
    validate_section(
        ir,
        feature,
        bounds_mm,
        [0., radius_mm, radius_mm, 0.],
        basis,
        Profile::Cap,
    )
}

pub(super) fn validate_angle(
    ir: &CadIr,
    feature: &str,
    bounds: Bounds,
    inner: f64,
    outer: f64,
    basis: Basis,
) -> Result<Proof> {
    validate_section(
        ir,
        feature,
        bounds,
        [0., inner, 0., outer],
        basis,
        Profile::Angle,
    )
}

fn validate_section(
    ir: &CadIr,
    feature: &str,
    bounds_mm: Bounds,
    radii_mm: [f64; 4],
    basis: Basis,
    profile: Profile,
) -> Result<Proof> {
    let [scope] = ir.design.scopes.as_slice() else {
        anyhow::bail!("expected one design scope")
    };
    ensure!(
        !ir.fragment
            && scope.active_configuration.is_none()
            && scope.occurrences.is_empty()
            && scope.active_arrangements.is_empty(),
        "unsupported assembly or configuration"
    );
    let mut fs = ir
        .design
        .features
        .iter()
        .filter(|f| f.id.as_str() == feature);
    let source = fs.next().context("unknown native feature")?;
    let component = source.component.as_ref().unwrap_or(&scope.definition);
    let row = serde_json::to_value(source)?;
    let op = &row["definition"]["operation"];
    let e = &op["value"];
    ensure!(
        fs.next().is_none()
            && row["suppressed"] == json!({"kind":"literal","value":false})
            && row["placement"].is_null()
            && row["unstated"].is_null()
            && op["kind"] == "extrude"
            && e["output"]["body"]["kind"] == "solid"
            && e["output"]["boolean"]["kind"] == "new_body"
            && e["origin"]["kind"] == "profile_plane"
            && e["direction"]["kind"] == "profile_normal"
            && e["direction"]["reversed"] == json!({"kind":"literal","value":false})
            && e["span"]["kind"] == "between"
            && e["span"]["start"]["kind"] == "at_origin"
            && e["span"]["end"]["kind"] == "amount"
            && e["span"]["end"]["value"]["kind"] == "parameter",
        "unsupported native extrusion"
    );
    let depth_key = id(&e["span"]["end"]["value"]["value"])?;
    let mut parameters = ir
        .design
        .parameters
        .iter()
        .filter(|p| p.id.as_str() == depth_key);
    let depth = serde_json::to_value(parameters.next().context("missing depth")?)?;
    ensure!(
        parameters.next().is_none()
            && depth["scope"] == scope.definition.as_str()
            && depth["owner"]["kind"] == "feature"
            && depth["owner"]["value"] == feature
            && depth["unit"] == json!([{"power":1,"symbol":"mm"}])
            && depth["value"]["kind"] == "number",
        "wrong depth owner or unit"
    );
    let height = depth["value"]["value"]
        .as_f64()
        .context("unresolved native depth")?;
    let mut candidates=ir.design.evaluations.iter().filter(|ev| {
        matches!(&ev.of,Evaluated::State(Position::After(Member::Feature(key))) if key==&source.id)
    });
    let ev = candidates
        .next()
        .context("after-feature evaluation unavailable")?;
    ensure!(
        candidates.next().is_none()
            && ev.scope == scope.definition
            && ev.configuration.is_none()
            && ev.status == EvaluationStatus::Current
            && ev.content.is_some(),
        "ambiguous or stale evaluation"
    );
    let mut resolver = ir.evaluation_resolver().with_max_cached_states(1);
    let state = resolver.resolve(&ev.id, &DecodePolicy::service().limits)?;
    let t = state.records();
    let [body] = t.bodies.as_slice() else {
        anyhow::bail!("expected one historical body")
    };
    ensure!(
        state.owners().len() == 1
            && state.owners().get(&body.id) == Some(component)
            && state.poses().is_empty()
            && state.instance_bodies().is_empty()
            && matches!((t.faces.len(), t.coedges.len()), (6, 24) | (10, 48)),
        "unsupported body or placement"
    );
    // A sketch and its feature can have different owners. Accept only one
    // unmodified, identity-mapped child definition in both the solved state
    // and product graph. In particular the filename and ID suffix cannot
    // establish this relationship. Leave unrelated occurrences outside it.
    let owner_occurrence = if component == &scope.definition {
        None
    } else {
        let mut defs = ir
            .model
            .product_definitions
            .iter()
            .filter(|d| d.id == *component);
        let def = defs.next().context("missing owner prototype")?;
        let mut occs = ir
            .model
            .occurrences
            .iter()
            .filter(|o| o.prototype == *component);
        let occ = occs.next().context("missing owner occurrence")?;
        ensure!(
            defs.next().is_none()
                && occs.next().is_none()
                && matches!(def.storage, cadmpeg_ir::products::Storage::Embedded)
                && def.occurrences.is_empty()
                && def.instance_bodies.is_empty()
                && occ.suppressed != Some(true)
                && occ.visible != Some(false)
                && occ.representation.is_none()
                && occ.overrides.is_empty()
                && state.members().get(&occ.id) == Some(&scope.definition)
                && occ.transform.is_some_and(|t| t.rows()
                    == [
                        [1., 0., 0., 0.],
                        [0., 1., 0., 0.],
                        [0., 0., 1., 0.],
                        [0., 0., 0., 1.]
                    ]),
            "ambiguous, modified or transformed owner occurrence"
        );
        Some(occ.id.as_str().to_owned())
    };
    let mut omitted_occurrences = Vec::new();
    if !state.members().is_empty() {
        let root = ir
            .model
            .product_definitions
            .iter()
            .find(|p| p.id == scope.definition)
            .context("missing stock component")?;
        let members: BTreeSet<_> = root.occurrences.iter().collect();
        ensure!(
            members.len() == root.occurrences.len() && members.len() == state.members().len(),
            "component membership differs from the stock evaluation"
        );
        let products: BTreeMap<_, _> = ir
            .model
            .occurrences
            .iter()
            .map(|o| (&o.id, &o.prototype))
            .collect();
        ensure!(
            products.len() == ir.model.occurrences.len(),
            "ambiguous occurrence IDs"
        );
        for (key, owner) in state.members() {
            ensure!(
                owner == &scope.definition
                    && members.contains(key)
                    && products.get(key).is_some_and(|&other| other != owner),
                "foreign or recursive instance in stock evaluation"
            );
            if owner_occurrence.as_deref() != Some(key.as_str()) {
                omitted_occurrences.push(key.as_str().to_owned());
            }
        }
        omitted_occurrences.sort();
    }
    let data = serde_json::to_value(t)?;
    let a = Arena::read(&data, basis)?;
    let section = match profile {
        Profile::Rectangle => Section::infer(&a)?,
        Profile::Cap => Section::infer_cap(&a)?,
        Profile::Angle => Section::infer_angle(&a)?,
    };
    let (end_face_ids, volume_mm3, area_mm2) = check_shell(&a, &section, &data["shells"][0]["id"])?;
    ensure!(
        near(section.bounds[1][2] - section.bounds[0][2], height)
            && section
                .bounds
                .into_iter()
                .zip(bounds_mm)
                .all(|(p, q)| same(p, q))
            && section
                .radii
                .into_iter()
                .zip(radii_mm)
                .all(|(r, d)| near(r, d)),
        "native footprint differs from sketch"
    );
    Ok(Proof {
        evaluation_id: ev.id.as_str().to_owned(),
        body_id: body.id.as_str().to_owned(),
        bounds_mm: basis.bounds(section.bounds),
        radii_mm: section.radii,
        volume_mm3,
        area_mm2,
        end_face_ids,
        tolerance_mm: EPS,
        omitted_occurrences,
        owner_occurrence,
    })
}

#[path = "native/boss.rs"]
pub(super) mod boss;
