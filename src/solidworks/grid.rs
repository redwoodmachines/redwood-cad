//! Match one orthogonal native solid to the exposed boundary of disjoint
//! rectangular extrusions. The grid is an arrangement of actual plane cuts.
//! No sampling, meshing or solid operations on the native file are involved.
use anyhow::{Context, Result, bail, ensure};
use serde::Serialize;
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

type Point = [f64; 3];
type Node = [usize; 3];
type Index<'a> = BTreeMap<&'a str, &'a Value>;
type Tile = (usize, i8, Node);
const EPS: f64 = 1e-8;
const UNIT: f64 = 1e-10;
const LIMIT: usize = 32_768;
const CELL_LIMIT: usize = 262_144;
const ARENAS: [&str; 15] = [
    "bodies",
    "regions",
    "shells",
    "faces",
    "loops",
    "coedges",
    "edges",
    "vertices",
    "curves",
    "surfaces",
    "points",
    "pcurves",
    "procedural_curves",
    "procedural_surfaces",
    "subds",
];

#[derive(Clone, Debug, Serialize)]
pub struct Face {
    pub axis: usize,
    pub sign: i8,
    pub coordinate_mm: f64,
    pub loops: usize,
    pub tiles: usize,
    pub area_mm2: f64,
}
#[derive(Clone, Debug, Serialize)]
pub struct Witness {
    pub vertices: usize,
    pub edges: usize,
    pub loops: usize,
    pub faces: usize,
    pub coedges: usize,
    pub tiles: usize,
    pub occupied_cells: usize,
    pub cuts_mm: [Vec<f64>; 3],
    pub max_snap_mm: f64,
    pub area_mm2: f64,
    pub volume_mm3: f64,
    pub by_face: BTreeMap<String, Face>,
}

fn rows(x: &Value) -> Result<&[Value]> {
    Ok(x.as_array().context("expected geometry array")?)
}
fn text(x: &Value) -> Result<&str> {
    x.as_str()
        .filter(|s| !s.is_empty() && s.len() <= 1024)
        .context("invalid topology identifier")
}
// A body transform, edge interval, use curve or non-default tolerance would
// alter the contract even if the display points happened to coincide.
fn fields(r: &Value, keys: &[&str]) -> Result<()> {
    let obj = r.as_object().context("missing topology record")?;
    for k in obj.keys() {
        ensure!(keys.contains(&k.as_str()), "unhandled geometry field {k}");
    }
    Ok(())
}
fn index<'a>(g: &'a Value, k: &str) -> Result<Index<'a>> {
    let items = rows(&g[k])?;
    ensure!(items.len() <= LIMIT, "{k} exceeds geometry budget");
    let mut m = BTreeMap::new();
    for r in items {
        let keys: &[&str] = match k {
            "points" => &["id", "position"],
            "vertices" => &["id", "point"],
            "surfaces" | "curves" => &["id", "geometry"],
            "edges" => &["id", "carrier", "ends"],
            "coedges" => &[
                "id",
                "owner_loop",
                "edge",
                "pcurves",
                "radial_next",
                "sense",
            ],
            "pcurves" => &["id", "geometry", "metadata"],
            "faces" => &["id", "shell", "surface", "sense", "loops", "name", "color"],
            "loops" => &["id", "face", "boundary"],
            "bodies" | "regions" | "shells" => &[],
            _ => bail!("unsupported native arena {k}"),
        };
        if !keys.is_empty() {
            fields(r, keys)?;
        }
        ensure!(
            m.insert(text(&r["id"])?, r).is_none(),
            "duplicate {k} identity"
        );
    }
    Ok(m)
}
fn arenas(g: &Value) -> Result<()> {
    let keys = g.as_object().context("expected native geometry")?;
    ensure!(
        keys.len() == ARENAS.len() && ARENAS.iter().all(|k| keys.contains_key(*k)),
        "unexpected geometry arena"
    );
    Ok(())
}
fn take<'a>(map: &mut Index<'a>, id: &Value) -> Result<&'a Value> {
    let key = text(id)?;
    map.remove(key)
        .with_context(|| format!("unresolved or reused {key}"))
}
fn one(a: &Value) -> Result<&Value> {
    let [r] = rows(a)? else {
        bail!("expected exactly one record")
    };
    Ok(r)
}
fn anchor(g: &Value) -> Result<&str> {
    arenas(g)?;
    let b = one(&g["bodies"])?;
    let r = one(&g["regions"])?;
    let s = one(&g["shells"])?;
    fields(b, &["id", "kind", "name", "color", "visible"])?;
    fields(r, &["id", "body", "shells"])?;
    fields(s, &["id", "region", "members"])?;
    ensure!(
        b.get("visible").is_none_or(|v| v == true),
        "hidden source body"
    );
    let id = text(&s["id"])?;
    ensure!(
        b["kind"] == "solid"
            && text(&r["body"])? == text(&b["id"])?
            && text(one(&r["shells"])?)? == id
            && text(&s["region"])? == text(&r["id"])?
            && rows(&s["members"])?.is_empty(),
        "expected one solid shell"
    );
    for k in ["procedural_curves", "procedural_surfaces", "subds"] {
        ensure!(rows(&g[k])?.is_empty(), "unsupported geometry in {k}");
    }
    Ok(id)
}
fn number(x: &Value) -> Result<f64> {
    x.as_f64()
        .filter(|n| n.is_finite() && n.abs() < 1e6)
        .context("unsafe geometry coordinate")
}
fn xyz(x: &Value) -> Result<Point> {
    Ok([number(&x["x"])?, number(&x["y"])?, number(&x["z"])?])
}
fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: Point, b: Point) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
fn cross(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}
fn length(a: Point) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: Point) -> Result<Point> {
    ensure!((length(a) - 1.).abs() < UNIT, "non-unit direction");
    Ok(a)
}
fn sense(x: &Value) -> Result<i8> {
    match x.as_str() {
        Some("forward") => Ok(1),
        Some("reversed") => Ok(-1),
        _ => bail!("unknown orientation"),
    }
}
fn carrier<'a>(r: &'a Value, kind: &str) -> Result<&'a Value> {
    let g = &r["geometry"];
    fields(g, &["kind", "value"])?;
    if kind == "line" {
        fields(&g["value"], &["kind", "origin", "direction"])?;
    } else {
        fields(&g["value"], &["kind", "origin", "normal", "u_axis"])?;
    }
    ensure!(
        g["kind"] == "solved" && g["value"]["kind"] == kind,
        "unsupported carrier, expected {kind}"
    );
    Ok(&g["value"])
}
fn relative(a: f64, b: f64) -> bool {
    (a - b).abs() <= EPS * a.abs().max(b.abs()).max(1.)
}

/// Reconstruct the geometric arenas only. Names and native feature ownership
/// are evaluated separately by the caller.
pub fn rolled_back(g: &Value, delta: &Value) -> Result<Value> {
    arenas(g)?;
    let mut stock = delta["records"].clone();
    arenas(&stock)?;
    ensure!(
        delta["owners"].as_object().is_some_and(|o| o.is_empty())
            && delta["members"].as_object().is_some_and(|o| o.is_empty())
            && rows(&delta["instance_bodies"])?.is_empty()
            && rows(&delta["poses"])?.is_empty(),
        "unsupported ownership or pose change"
    );
    let mut removed = BTreeSet::new();
    for r in rows(&delta["removed"])? {
        ensure!(
            removed.insert((text(&r["kind"])?, text(&r["value"])?)),
            "duplicate removal"
        );
    }
    for k in ARENAS {
        let kind = match k {
            "vertices" => "vertex",
            "bodies" => "body",
            _ => k.strip_suffix('s').context("invalid arena")?,
        };
        let edits = index(&stock, k)?;
        let mut entries = Vec::new();
        for (id, r) in index(g, k)? {
            if removed.remove(&(kind, id)) {
                ensure!(!edits.contains_key(id), "removed and replaced {id}");
            } else if !edits.contains_key(id) {
                entries.push(r.clone());
            }
        }
        entries.extend(edits.values().copied().cloned());
        ensure!(entries.len() <= LIMIT, "rollback exceeds budget");
        stock[k] = Value::Array(entries);
    }
    ensure!(removed.is_empty(), "unknown delta removal");
    Ok(stock)
}

struct Grid {
    cuts: [Vec<f64>; 3],
    exposed: BTreeSet<Tile>,
    cells: usize,
    volume: f64,
    area: f64,
    max_snap: f64,
    euler: i64,
}
/// Intersect the boundary near a lattice vertex with a tiny sphere. An
/// exposed quadrant adds one arc between two signed coordinate directions.
/// A manifold neighborhood gives one cycle, including at a reentrant corner.
fn check_link(n: Node, cells: &BTreeSet<Node>) -> Result<()> {
    let mut mask = [0u8; 6];
    let filled: [bool; 8] = std::array::from_fn(|octant| {
        let xyz = std::array::from_fn(|a| n[a].wrapping_sub((octant >> a) & 1));
        cells.contains(&xyz)
    });
    for axis in 0..3 {
        let bit = 1 << axis;
        for k in 0..8 {
            if k & bit != 0 || filled[k] == filled[k | bit] {
                continue;
            }
            let pole = |a: usize| 2 * a + ((k >> a) & 1);
            let p = pole((axis + 1) % 3);
            let q = pole((axis + 2) % 3);
            mask[p] |= 1 << q;
            mask[q] |= 1 << p;
        }
    }
    let mut active = 0u8;
    for (i, m) in mask.iter().enumerate() {
        if *m != 0 {
            ensure!(
                m.count_ones() == 2,
                "nonmanifold edge on the proposed solid"
            );
            active |= 1 << i;
        }
    }
    ensure!(active != 0, "isolated boundary point");
    let mut reachable = 1 << active.trailing_zeros();
    loop {
        let before = reachable;
        for (i, m) in mask.iter().enumerate() {
            if before & (1 << i) != 0 {
                reachable |= *m;
            }
        }
        if before == reachable {
            break;
        }
    }
    ensure!(reachable == active, "point contact on the proposed solid");
    Ok(())
}
impl Grid {
    fn map(&self, p: Point) -> Result<Node> {
        let mut out = [0; 3];
        for (a, x) in p.into_iter().enumerate() {
            let k = self.cuts[a].partition_point(|u| *u < x - EPS);
            ensure!(
                self.cuts[a].get(k).is_some_and(|u| (*u - x).abs() <= EPS),
                "off-grid coordinate"
            );
            out[a] = k;
        }
        Ok(out)
    }
    fn point(&self, x: Node) -> Point {
        std::array::from_fn(|a| self.cuts[a][x[a]])
    }
    fn width(&self, x: Node, a: usize) -> f64 {
        self.cuts[a][x[a] + 1] - self.cuts[a][x[a]]
    }
    fn tile_area(&self, n: Node, axis: usize) -> f64 {
        self.width(n, (axis + 1) % 3) * self.width(n, (axis + 2) % 3)
    }
    fn new(boxes: &[[Point; 2]], vertices: &BTreeMap<&str, Point>) -> Result<Self> {
        ensure!(
            !boxes.is_empty() && boxes.len() <= 1024,
            "unsupported box count"
        );
        let mut cuts = [vec![], vec![], vec![]];
        for (axis, cut) in cuts.iter_mut().enumerate() {
            for [lo, hi] in boxes {
                let (x, y) = (lo[axis], hi[axis]);
                ensure!(
                    x.is_finite()
                        && y.is_finite()
                        && x.abs() < 1e6
                        && y.abs() < 1e6
                        && y - x > 4. * EPS,
                    "invalid solid box"
                );
                cut.extend([x, y]);
            }
            cut.sort_by(f64::total_cmp);
            cut.dedup_by(|x, y| (*x - *y).abs() <= EPS);
            ensure!(
                cut.windows(2).all(|w| w[1] - w[0] > 4. * EPS),
                "indistinguishable plane cuts"
            );
        }
        let mut grid = Self {
            cuts,
            exposed: BTreeSet::new(),
            cells: 0,
            volume: 0.,
            area: 0.,
            max_snap: 0.,
            euler: 0,
        };
        let mut size = 1usize;
        for cut in &grid.cuts {
            size = size.checked_mul(cut.len() - 1).context("grid overflow")?;
            ensure!(size <= CELL_LIMIT, "dense orthogonal subdivision");
        }
        let mut points = BTreeSet::new();
        for &p in vertices.values() {
            let n = grid.map(p)?;
            ensure!(points.insert(n), "duplicate or collapsed native vertex");
            grid.max_snap = grid.max_snap.max(length(sub(p, grid.point(n))));
        }
        ensure!(grid.max_snap <= EPS, "unsafe grid displacement");
        let mut cells = BTreeSet::new();
        for &[lo, hi] in boxes {
            let a = grid.map(lo)?;
            let b = grid.map(hi)?;
            for i in a[0]..b[0] {
                for j in a[1]..b[1] {
                    for k in a[2]..b[2] {
                        let p = [i, j, k];
                        ensure!(cells.insert(p), "intersecting box interiors");
                    }
                }
            }
        }
        grid.cells = cells.len();
        // Keep the witness independent of feature, box or JSON arena order.
        for &p in &cells {
            grid.volume += grid.width(p, 0) * grid.width(p, 1) * grid.width(p, 2);
        }
        let mut reached = BTreeSet::new();
        let mut todo = vec![*cells.first().context("empty occupied grid")?];
        while let Some(p) = todo.pop() {
            if !reached.insert(p) {
                continue;
            }
            for a in 0..3 {
                for sign in [-1i8, 1] {
                    let mut neighbor = p;
                    neighbor[a] = neighbor[a].wrapping_add_signed(isize::from(sign));
                    if cells.contains(&neighbor) {
                        todo.push(neighbor);
                        continue;
                    }
                    let mut tile = p;
                    if sign > 0 {
                        tile[a] += 1;
                    }
                    grid.exposed.insert((a, sign, tile));
                    grid.area += grid.tile_area(tile, a);
                }
            }
        }
        ensure!(reached.len() == grid.cells, "disconnected proposed solid");
        let mut corners = BTreeSet::new();
        for &(axis, _, n) in &grid.exposed {
            for i in 0..4 {
                let mut p = n;
                p[(axis + 1) % 3] += i & 1;
                p[(axis + 2) % 3] += i >> 1;
                if corners.insert(p) {
                    check_link(p, &cells)?;
                }
            }
        }
        // Every tile has four sides and every side belongs to two tiles.
        grid.euler = corners.len() as i64 - grid.exposed.len() as i64;
        Ok(grid)
    }
}
#[derive(Clone, Copy)]
struct Edge<'a> {
    ends: [&'a str; 2],
    vertex: [Point; 2],
    nodes: [Node; 2],
    origin: Point,
    direction: Point,
}
fn vertex_map(g: &Value) -> Result<BTreeMap<&str, Point>> {
    let mut points = index(g, "points")?;
    let mut vertices = BTreeMap::new();
    for (v, r) in index(g, "vertices")? {
        vertices.insert(v, xyz(&take(&mut points, &r["point"])?["position"])?);
    }
    ensure!(points.is_empty(), "unused native point");
    Ok(vertices)
}
fn edge_map<'a>(
    g: &'a Value,
    grid: &Grid,
    vertices: &BTreeMap<&str, Point>,
) -> Result<BTreeMap<&'a str, Edge<'a>>> {
    let mut edges = BTreeMap::new();
    let mut curves = index(g, "curves")?;
    let mut used = BTreeSet::new();
    let mut segments = BTreeSet::new();
    let mut interior = BTreeSet::new();
    let corners = vertices
        .values()
        .map(|&p| grid.map(p))
        .collect::<Result<BTreeSet<_>>>()?;
    for (id, e) in index(g, "edges")? {
        fields(&e["carrier"], &["curve"])?;
        fields(&e["ends"], &["start", "end"])?;
        let ends = [text(&e["ends"]["start"])?, text(&e["ends"]["end"])?];
        used.extend(ends);
        let [a, b] = ends;
        let (p, q) = (
            *vertices.get(a).context("start vertex")?,
            *vertices.get(b).context("end vertex")?,
        );
        let nodes = [grid.map(p)?, grid.map(q)?];
        let [i, j] = nodes;
        let axis = (0..3).find(|&k| i[k] != j[k]).context("empty edge")?;
        ensure!(
            (0..3).all(|k| k == axis || i[k] == j[k]),
            "nonorthogonal edge"
        );
        for k in i[axis].min(j[axis])..i[axis].max(j[axis]) {
            let mut n = i;
            n[axis] = k;
            ensure!(
                segments.insert((axis, n)),
                "coincident or overlapping native edges"
            );
            if k > i[axis].min(j[axis]) {
                ensure!(
                    !corners.contains(&n) && interior.insert(n),
                    "native edges meet outside their endpoints"
                );
            }
        }
        let c = carrier(take(&mut curves, &e["carrier"]["curve"])?, "line")?;
        let origin = xyz(&c["origin"])?;
        let direction = unit(xyz(&c["direction"])?)?;
        let span = sub(q, p);
        ensure!(
            dot(span, direction) > 0.
                && length(cross(sub(p, origin), direction)) <= EPS
                && length(cross(sub(q, origin), direction)) <= EPS
                && direction
                    .iter()
                    .enumerate()
                    .all(|(k, d)| k == axis || d.abs() < UNIT),
            "inconsistent directed edge {id}"
        );
        edges.insert(
            id,
            Edge {
                ends,
                vertex: [p, q],
                nodes,
                origin,
                direction,
            },
        );
    }
    ensure!(
        used.len() == vertices.len() && curves.is_empty(),
        "unbound native vertex or linear carrier"
    );
    Ok(edges)
}

struct Plane {
    origin: Point,
    normal: Point,
    u: Point,
    v: Point,
    axis: usize,
    sign: i8,
}
impl Plane {
    fn read(s: &Value, face: &Value) -> Result<Self> {
        let p = carrier(s, "plane")?;
        let origin = xyz(&p["origin"])?;
        let normal = unit(xyz(&p["normal"])?)?;
        let u = unit(xyz(&p["u_axis"])?)?;
        let axis = normal
            .iter()
            .position(|d| d.abs() > 1. - UNIT)
            .context("nonorthogonal face")?;
        ensure!(
            normal
                .iter()
                .enumerate()
                .all(|(k, d)| k == axis || d.abs() < UNIT)
                && dot(u, normal).abs() <= UNIT,
            "invalid plane frame"
        );
        let sign = sense(&face["sense"])? * if normal[axis] > 0. { 1 } else { -1 };
        Ok(Self {
            origin,
            normal,
            u,
            v: cross(normal, u),
            axis,
            sign,
        })
    }
    fn uv(&self, q: &Value) -> Result<Point> {
        let u = number(&q["u"])?;
        let v = number(&q["v"])?;
        Ok(std::array::from_fn(|i| u * self.u[i] + v * self.v[i]))
    }
    fn check_trim(&self, t: &Value, e: &Edge<'_>) -> Result<()> {
        let p = &t["geometry"];
        fields(p, &["kind", "origin", "direction"])?;
        fields(&t["metadata"], &["form", "kind"])?;
        ensure!(
            t["metadata"]["kind"] == "general"
                && t["metadata"]["form"]
                    .as_object()
                    .is_some_and(|m| m.is_empty()),
            "unsupported trim metadata"
        );
        ensure!(p["kind"] == "line", "expected straight trim");
        let o = self.uv(&p["origin"])?;
        let d = unit(self.uv(&p["direction"])?)?;
        ensure!(
            length(sub(d, e.direction)) <= UNIT
                && length(sub(o, sub(e.origin, self.origin))) <= EPS,
            "inconsistent UV and spatial carriers"
        );
        ensure!(
            e.vertex
                .iter()
                .all(|p| dot(sub(*p, self.origin), self.normal).abs() < EPS),
            "edge outside face plane"
        );
        Ok(())
    }
}

#[derive(Default)]
struct Sweep {
    nodes: BTreeSet<Node>,
    events: BTreeMap<usize, BTreeMap<usize, i8>>,
    cut: Option<usize>,
    outer: usize,
    area: f64,
}
impl Sweep {
    fn ring(&mut self, plane: &Plane, track: &[(&Edge<'_>, usize)]) -> Result<()> {
        ensure!(track.len() >= 4, "short face loop");
        let a = plane.axis;
        let (u, v) = ((a + 1) % 3, (a + 2) % 3);
        let mut twice = 0.;
        let origin = track[0].0.vertex[track[0].1];
        for (i, &(e, j)) in track.iter().enumerate() {
            let (next, k) = track[(i + 1) % track.len()];
            ensure!(e.ends[1 - j] == next.ends[k], "open or unordered face loop");
            let p = e.nodes[j];
            let q = e.nodes[1 - j];
            ensure!(
                p[a] == q[a] && *self.cut.get_or_insert(p[a]) == p[a],
                "loop outside plane"
            );
            let b = if p[u] != q[u] { u } else { v };
            let step = if q[b] > p[b] { 1i8 } else { -1 };
            let mut s = p;
            while s != q {
                ensure!(
                    self.nodes.insert(s),
                    "touching or intersecting loop segments"
                );
                if b == v {
                    let row = if step > 0 { s[v] } else { s[v] - 1 };
                    ensure!(
                        self.events
                            .entry(row)
                            .or_default()
                            .insert(s[u], step)
                            .is_none(),
                        "coincident crossings"
                    );
                }
                s[b] = s[b].wrapping_add_signed(isize::from(step));
            }
            twice += cross(sub(e.vertex[j], origin), sub(e.vertex[1 - j], origin))[a];
        }
        let signed = twice * f64::from(plane.sign) / 2.;
        ensure!(signed.abs() > EPS * EPS, "empty planar loop");
        self.area += signed;
        self.outer += usize::from(signed > 0.);
        Ok(())
    }
    fn cover(self, grid: &mut Grid, plane: &Plane, loops: usize) -> Result<Face> {
        ensure!(
            self.outer == 1 && self.area > 0.,
            "expected one outward perimeter and disjoint inward holes"
        );
        let axis = plane.axis;
        let sign = plane.sign;
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let cut = self.cut.context("empty face")?;
        let mut n = [0; 3];
        n[axis] = cut;
        let mut area = 0.;
        let mut tiles = 0;
        for (y, events) in self.events {
            n[v] = y;
            let mut winding = 0i8;
            let mut last = 0;
            for (x, step) in events {
                if winding != 0 {
                    ensure!(winding == sign, "wrong planar orientation or nested loop");
                    for i in last..x {
                        n[u] = i;
                        ensure!(
                            grid.exposed.remove(&(axis, sign, n)),
                            "extra, hidden or repeated surface tile"
                        );
                        tiles += 1;
                        area += grid.tile_area(n, axis);
                    }
                }
                winding -= step;
                last = x;
            }
            ensure!(winding == 0, "open planar coverage");
        }
        ensure!(
            tiles > 0 && relative(self.area, area),
            "grid and native face area disagree"
        );
        Ok(Face {
            axis,
            sign,
            coordinate_mm: grid.cuts[axis][cut],
            loops,
            tiles,
            area_mm2: self.area,
        })
    }
}
struct Use<'a> {
    face: &'a str,
    edge: &'a str,
    twin: &'a str,
    sense: i8,
}
fn manifold(
    uses: &BTreeMap<&str, Use<'_>>,
    edges: &BTreeMap<&str, Edge<'_>>,
    faces: &BTreeMap<String, Face>,
) -> Result<()> {
    let mut twins = BTreeMap::new();
    let mut graph: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    let mut stars: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for (&id, c) in uses {
        let other = uses.get(c.twin).context("missing radial twin")?;
        ensure!(
            other.edge == c.edge
                && other.twin == id
                && other.sense == -c.sense
                && other.face != c.face,
            "inconsistent coedge pair"
        );
        let entry = twins.entry(c.edge).or_insert(0usize);
        *entry += 1;
        graph.entry(c.face).or_default().push(other.face);
        for node in edges[c.edge].ends {
            stars.entry(node).or_default().push(c.face);
        }
    }
    ensure!(
        twins.len() == edges.len() && twins.values().all(|n| *n == 2),
        "edge outside one radial pair"
    );
    for f in stars.values() {
        let unique: BTreeSet<_> = f.iter().copied().collect();
        ensure!(
            unique.len() >= 3 && unique.len() * 2 == f.len(),
            "invalid vertex incidence"
        );
    }
    let mut todo = vec![*graph.keys().next().context("empty face graph")?];
    let mut seen = BTreeSet::new();
    while let Some(f) = todo.pop() {
        if seen.insert(f) {
            todo.extend(&graph[f]);
        }
    }
    ensure!(seen.len() == faces.len(), "disconnected boundary shell");
    Ok(())
}

/// Check a single solid against the complete rectangular expression. Coordinates
/// must lie on the predicted cuts. The native values still drive the independent
/// oriented area and volume integrals, before any numerical snapping.
pub fn verify(g: &Value, boxes: &[[Point; 2]]) -> Result<Witness> {
    let shell = anchor(g)?;
    let vertices = vertex_map(g)?;
    let mut grid = Grid::new(boxes, &vertices)?;
    let edges = edge_map(g, &grid, &vertices)?;
    let mut loops = index(g, "loops")?;
    let mut coedges = index(g, "coedges")?;
    let mut surfaces = index(g, "surfaces")?;
    let mut trims = index(g, "pcurves")?;
    let loop_count = loops.len();
    let tile_count = grid.exposed.len();
    let mut by_face = BTreeMap::new();
    let mut uses = BTreeMap::new();
    let mut total = 0.;
    let mut divergence = [0.; 3];
    for (id, face) in index(g, "faces")? {
        fields(&face["loops"], &["kind", "loops"])?;
        ensure!(
            face["shell"] == shell && face["loops"]["kind"] == "unspecified",
            "invalid planar face"
        );
        let plane = Plane::read(take(&mut surfaces, &face["surface"])?, face)?;
        let rings = rows(&face["loops"]["loops"])?;
        let mut sweep = Sweep::default();
        for r in rings {
            let boundary = take(&mut loops, r)?;
            fields(&boundary["boundary"], &["kind", "vertex_uses", "coedges"])?;
            ensure!(
                boundary["face"] == id
                    && boundary["boundary"]["kind"] == "ring"
                    && rows(&boundary["boundary"]["vertex_uses"])?.is_empty(),
                "bad loop reference"
            );
            let mut track = Vec::new();
            for i in rows(&boundary["boundary"]["coedges"])? {
                let c = take(&mut coedges, i)?;
                ensure!(c["owner_loop"] == *r, "wrong coedge parent");
                let edge = text(&c["edge"])?;
                let dir = sense(&c["sense"])?;
                let e = edges.get(edge).context("unresolved edge")?;
                let reference = one(&c["pcurves"])?;
                fields(reference, &["pcurve"])?;
                let trim = take(&mut trims, &reference["pcurve"])?;
                plane
                    .check_trim(trim, e)
                    .with_context(|| format!("bad trim at {id} / {edge}"))?;
                track.push((e, usize::from(dir < 0)));
                uses.insert(
                    text(i)?,
                    Use {
                        face: id,
                        edge,
                        twin: text(&c["radial_next"])?,
                        sense: dir,
                    },
                );
            }
            sweep
                .ring(&plane, &track)
                .with_context(|| format!("invalid loop at {id}"))?;
        }
        let result = sweep
            .cover(&mut grid, &plane, rings.len())
            .with_context(|| format!("invalid face {id}"))?;
        total += result.area_mm2;
        divergence[plane.axis] += result.area_mm2
            * f64::from(plane.sign)
            * (plane.origin[plane.axis] - grid.cuts[plane.axis][0]);
        by_face.insert(id.to_owned(), result);
    }
    ensure!(
        surfaces.is_empty() && loops.is_empty() && coedges.is_empty() && trims.is_empty(),
        "orphan native geometry"
    );
    ensure!(grid.exposed.is_empty(), "uncovered exterior tiles");
    manifold(&uses, &edges, &by_face)?;
    let euler =
        vertices.len() as i64 - edges.len() as i64 + 2 * by_face.len() as i64 - loop_count as i64;
    ensure!(
        grid.euler == euler && euler <= 2 && euler % 2 == 0,
        "native shell topology differs from the proposed solid"
    );
    ensure!(
        relative(total, grid.area) && divergence.iter().all(|v| relative(*v, grid.volume)),
        "native surface and analytic volume disagree"
    );
    Ok(Witness {
        vertices: vertices.len(),
        edges: edges.len(),
        loops: loop_count,
        faces: by_face.len(),
        coedges: uses.len(),
        tiles: tile_count,
        occupied_cells: grid.cells,
        cuts_mm: grid.cuts,
        max_snap_mm: grid.max_snap,
        area_mm2: grid.area,
        volume_mm3: grid.volume,
        by_face,
    })
}
