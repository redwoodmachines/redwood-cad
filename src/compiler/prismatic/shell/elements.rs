//! Placed subelements of a closed, orthogonal, planar OCCT text V1 solid.
//! Preserve first incidence in the solid's own child order. Shape identity
//! uses the original TShape and the reduced location word, never a nearest
//! vertex or a bounding box. The returned vectors use index N-1 for label N.
use anyhow::{Context, Result, bail, ensure};
use std::{
    collections::{BTreeMap, BTreeSet},
    str::SplitAsciiWhitespace,
};

type P = [f64; 3];
const EPS: f64 = 1e-7;
const DIR: f64 = 1e-10;
const ZERO: P = [0.; 3];
const AXES: [P; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

#[derive(Debug)]
pub struct Face {
    pub normal: P,
    pub bounds: [P; 2],
    pub vertex_ids: Vec<usize>,
    pub edge_ids: Vec<usize>,
}
#[derive(Debug, Default)]
pub struct Elements {
    pub vertices: Vec<P>,
    /// Ordered by increasing parameter of the 3D line.
    pub edges: Vec<[P; 2]>,
    pub faces: Vec<Face>,
}
fn add(a: P, b: P) -> P {
    std::array::from_fn(|i| a[i] + b[i])
}
fn mul(a: P, k: f64) -> P {
    a.map(|v| v * k)
}
fn sub(a: P, b: P) -> P {
    add(a, mul(b, -1.))
}
fn dot(a: P, b: P) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
fn cross(a: P, b: P) -> P {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}
fn near(a: P, b: P) -> bool {
    let d = sub(a, b);
    dot(d, d) <= EPS * EPS
}
fn unit(v: P) -> bool {
    (dot(v, v) - 1.).abs() <= DIR
}
fn aligned(v: P) -> bool {
    unit(v) && v.iter().filter(|x| x.abs() > DIR).count() == 1
}

#[derive(Default, Clone)]
struct Location {
    shift: P,
    word: Vec<i32>,
}
impl Location {
    fn push(&mut self, i: i32) -> Result<()> {
        if self.word.last() == Some(&-i) {
            self.word.pop();
        } else {
            ensure!(self.word.len() < 256, "long OCCT location");
            self.word.push(i);
        }
        Ok(())
    }
    // In the file the innermost datum is listed first. Distinct identity
    // datums can have the same numeric matrix and must retain their IDs.
    fn append(&mut self, rhs: &Self, forward: bool) -> Result<()> {
        if forward {
            self.shift = add(self.shift, rhs.shift);
            for &i in &rhs.word {
                self.push(i)?
            }
        } else {
            self.shift = sub(self.shift, rhs.shift);
            for &i in rhs.word.iter().rev() {
                self.push(-i)?
            }
        }
        ensure!(
            self.shift.iter().all(|x| x.abs() <= 1e8),
            "translation out of range"
        );
        Ok(())
    }
}
#[derive(Clone, Copy)]
struct Line {
    origin: P,
    axis: P,
    range: Option<[f64; 2]>,
}
impl Line {
    fn at(self, t: f64) -> Result<P> {
        if let Some([lo, hi]) = self.range {
            ensure!(
                t >= lo - EPS && t <= hi + EPS,
                "parameter outside trimmed line"
            )
        }
        Ok(add(self.origin, mul(self.axis, t)))
    }
}
#[derive(Clone, Copy)]
struct Plane {
    origin: P,
    normal: P,
    u: P,
    v: P,
}
impl Plane {
    fn at(self, [a, b, _]: P) -> P {
        add(self.origin, add(mul(self.u, a), mul(self.v, b)))
    }
}
struct Tables {
    loc: Vec<Location>,
    uv: Vec<Line>,
    lines: Vec<Line>,
    planes: Vec<Plane>,
}
#[derive(Clone, Copy)]
struct Link {
    id: usize,
    loc: usize,
    positive: bool,
}
enum Shape {
    Vertex(P),
    Edge([P; 2]),
    Face(P, P),
    Wire,
    Shell,
    Solid,
}
struct Node {
    shape: Shape,
    children: Vec<Link>,
}

struct Input<'a>(SplitAsciiWhitespace<'a>);
impl<'a> Input<'a> {
    fn word(&mut self) -> Result<&'a str> {
        self.0.next().context("truncated OCCT record")
    }
    fn expect(&mut self, s: &str) -> Result<()> {
        let got = self.word()?;
        ensure!(got == s, "expected {s}, found {got}");
        Ok(())
    }
    fn n(&mut self) -> Result<usize> {
        Ok(self.word()?.parse()?)
    }
    fn count(&mut self, name: &str) -> Result<usize> {
        self.expect(name)?;
        let n = self.n()?;
        ensure!(n <= 2048, "large {name} table");
        Ok(n)
    }
    fn f(&mut self) -> Result<f64> {
        let v: f64 = self.word()?.parse()?;
        ensure!(v.is_finite() && v.abs() <= 1e8, "invalid OCCT number");
        Ok(v)
    }
    fn p(&mut self) -> Result<P> {
        Ok([self.f()?, self.f()?, self.f()?])
    }
    fn tol(&mut self) -> Result<()> {
        let t = self.f()?;
        ensure!((0. ..=1e-6).contains(&t), "unsupported tolerance");
        Ok(())
    }
    fn interval(&mut self) -> Result<[f64; 2]> {
        let a = self.f()?;
        let b = self.f()?;
        ensure!(a < b, "empty interval");
        Ok([a, b])
    }
    fn item<T: Copy>(&mut self, table: &[T]) -> Result<T> {
        table
            .get(self.n()?.checked_sub(1).context("zero OCCT index")?)
            .copied()
            .context("invalid OCCT index")
    }
    fn shift(&mut self, t: &Tables) -> Result<P> {
        Ok(t.loc.get(self.n()?).context("missing location")?.shift)
    }
    fn locations(&mut self) -> Result<Vec<Location>> {
        let mut table = vec![Location::default()];
        for i in 1..=self.count("Locations")? {
            let mut l = Location::default();
            match self.n()? {
                1 => {
                    for (row, axis) in AXES.into_iter().enumerate() {
                        ensure!(self.p()? == axis, "rotated intermediate solid");
                        l.shift[row] = self.f()?;
                    }
                    l.push(i as i32)?;
                }
                2 => {
                    let mut terms = 0;
                    loop {
                        let j = self.n()?;
                        if j == 0 {
                            break;
                        }
                        terms += 1;
                        ensure!(terms <= 128, "long location product");
                        let forward = match self.word()? {
                            "1" => true,
                            "-1" => false,
                            _ => bail!("unsupported placement exponent"),
                        };
                        l.append(table.get(j).context("forward location")?, forward)?;
                    }
                    ensure!(terms > 0, "empty location product");
                }
                _ => bail!("unsupported location representation"),
            }
            table.push(l)
        }
        Ok(table)
    }
    fn lines(&mut self, uv: bool) -> Result<Vec<Line>> {
        let n = self.count(if uv { "Curve2ds" } else { "Curves" })?;
        (0..n)
            .map(|_| {
                let mut kind = self.n()?;
                let range = if kind == 8 {
                    let r = self.interval()?;
                    kind = self.n()?;
                    Some(r)
                } else {
                    None
                };
                ensure!(kind == 1, "nonlinear profile edge");
                let mut point = || -> Result<P> {
                    if uv {
                        Ok([self.f()?, self.f()?, 0.])
                    } else {
                        self.p()
                    }
                };
                let origin = point()?;
                let axis = point()?;
                ensure!(
                    unit(axis) && (uv || aligned(axis)),
                    "unsupported line direction"
                );
                Ok(Line {
                    origin,
                    axis,
                    range,
                })
            })
            .collect()
    }
    fn tables(&mut self) -> Result<Tables> {
        for s in ["CASCADE", "Topology", "V1,", "(c)", "Matra-Datavision"] {
            self.expect(s)?
        }
        let loc = self.locations()?;
        let uv = self.lines(true)?;
        let lines = self.lines(false)?;
        self.expect("Polygon3D")?;
        self.expect("0")?;
        self.expect("PolygonOnTriangulations")?;
        self.expect("0")?;
        let planes = (0..self.count("Surfaces")?)
            .map(|_| {
                self.expect("1")?;
                let origin = self.p()?;
                let normal = self.p()?;
                let u = self.p()?;
                let v = self.p()?;
                ensure!(
                    aligned(normal)
                        && unit(u)
                        && unit(v)
                        && dot(u, v).abs() <= DIR
                        && near(cross(u, v), normal),
                    "unsupported plane frame"
                );
                Ok(Plane {
                    origin,
                    normal,
                    u,
                    v,
                })
            })
            .collect::<Result<Vec<_>>>()?;
        self.expect("Triangulations")?;
        self.expect("0")?;
        Ok(Tables {
            loc,
            uv,
            lines,
            planes,
        })
    }
    fn vertex(&mut self, t: &Tables) -> Result<Shape> {
        self.tol()?;
        let point = self.p()?;
        for _ in 0..128 {
            let u = self.f()?;
            let q = match self.n()? {
                0 => {
                    ensure!(u == 0., "bad terminator");
                    return Ok(Shape::Vertex(point));
                }
                1 => self.item(&t.lines)?.at(u)?,
                2 => {
                    let uv = self.item(&t.uv)?.at(u)?;
                    self.item(&t.planes)?.at(uv)
                }
                _ => bail!("unsupported vertex reference"),
            };
            ensure!(near(point, add(q, self.shift(t)?)), "vertex/curve mismatch");
        }
        bail!("vertex reference budget")
    }
    fn edge(&mut self, t: &Tables) -> Result<Shape> {
        self.tol()?;
        for k in ["1", "1", "0", "1"] {
            self.expect(k)?
        }
        let line = self.item(&t.lines)?;
        let loc = self.shift(t)?;
        let [lo, hi] = self.interval()?;
        let ends = [add(line.at(lo)?, loc), add(line.at(hi)?, loc)];
        ensure!(!near(ends[0], ends[1]), "collapsed edge");
        for _ in 0..32 {
            match self.n()? {
                0 => return Ok(Shape::Edge(ends)),
                2 => {
                    let uv = self.item(&t.uv)?;
                    let plane = self.item(&t.planes)?;
                    let shift = self.shift(t)?;
                    let [a, b] = self.interval()?;
                    ensure!(
                        (lo - a).abs() <= EPS && (hi - b).abs() <= EPS,
                        "mismatched edge range"
                    );
                    for (u, p) in [lo, hi].into_iter().zip(ends) {
                        ensure!(
                            near(p, add(plane.at(uv.at(u)?), shift)),
                            "edge/plane mismatch"
                        );
                    }
                }
                _ => bail!("unsupported line representation"),
            }
        }
        bail!("edge reference budget")
    }
    fn reference(&mut self, sign: &str, t: &Tables, count: usize) -> Result<Link> {
        let positive = match sign.as_bytes().first() {
            Some(b'+') => true,
            Some(b'-') => false,
            _ => bail!("bad orientation"),
        };
        let id: usize = sign[1..].parse()?;
        let loc = self.n()?;
        ensure!(
            (1..=count).contains(&id) && loc < t.loc.len(),
            "missing occurrence"
        );
        Ok(Link { id, loc, positive })
    }
    fn nodes(&mut self, t: &Tables) -> Result<(Vec<Node>, Link)> {
        let n = self.count("TShapes")?;
        let mut nodes = Vec::with_capacity(n);
        for id in (1..=n).rev() {
            let shape = match self.word()? {
                "Ve" => self.vertex(t)?,
                "Ed" => self.edge(t)?,
                "Wi" => Shape::Wire,
                "Fa" => {
                    self.expect("0")?;
                    self.tol()?;
                    let s = self.item(&t.planes)?;
                    Shape::Face(add(s.origin, self.shift(t)?), s.normal)
                }
                "Sh" => Shape::Shell,
                "So" => Shape::Solid,
                _ => bail!("unsupported topology"),
            };
            let bits = self.word()?;
            ensure!(
                bits.len() == 7 && bits.bytes().all(|c| matches!(c, b'0' | b'1')),
                "invalid shape flags"
            );
            let mut children = Vec::new();
            loop {
                let tok = self.word()?;
                if tok == "*" {
                    break;
                }
                let child = self.reference(tok, t, n)?;
                ensure!(
                    child.id > id && children.len() < 1024,
                    "cyclic or oversize shape"
                );
                children.push(child);
            }
            nodes.push(Node { shape, children })
        }
        nodes.reverse();
        let tok = self.word()?;
        let root = self.reference(tok, t, n)?;
        ensure!(
            root.id == 1 && root.positive && self.0.next().is_none(),
            "unexpected root"
        );
        Ok((nodes, root))
    }
}
#[derive(Default)]
struct Placed {
    id: usize,
    loc: Location,
    reversed: bool,
}
impl Placed {
    fn child(&self, r: Link, t: &Tables) -> Result<Self> {
        let mut loc = t.loc[r.loc].clone();
        loc.append(&self.loc, true)?;
        Ok(Self {
            id: r.id,
            loc,
            reversed: self.reversed ^ !r.positive,
        })
    }
    fn key(&self) -> (usize, Vec<i32>) {
        (self.id, self.loc.word.clone())
    }
}
struct Walk<'a> {
    nodes: &'a [Node],
    tables: &'a Tables,
    seen: BTreeSet<usize>,
    indices: BTreeMap<(usize, Vec<i32>), usize>,
    result: Elements,
    edge_uses: Vec<[usize; 2]>,
    budget: usize,
}
impl<'a> Walk<'a> {
    fn lookup(&mut self, p: &Placed) -> Result<&'a Node> {
        self.budget = self.budget.checked_sub(1).context("incidence limit")?;
        self.seen.insert(p.id);
        Ok(&self.nodes[p.id - 1])
    }
    fn vertex(&mut self, p: Placed, expected: P) -> Result<usize> {
        let n = self.lookup(&p)?;
        let Shape::Vertex(v) = n.shape else {
            bail!("non-vertex endpoint")
        };
        let point = add(v, p.loc.shift);
        ensure!(
            n.children.is_empty() && near(point, expected),
            "stale line endpoint"
        );
        if let Some(&i) = self.indices.get(&p.key()) {
            ensure!(
                near(self.result.vertices[i - 1], point),
                "inconsistent vertex"
            );
            return Ok(i);
        }
        let vertices = &mut self.result.vertices;
        ensure!(
            vertices.len() < 1024 && !vertices.iter().any(|&q| near(q, point)),
            "ambiguous coincident vertex"
        );
        vertices.push(point);
        self.indices.insert(p.key(), vertices.len());
        Ok(vertices.len())
    }
    fn edge(&mut self, p: Placed) -> Result<(usize, [usize; 2])> {
        let node = self.lookup(&p)?;
        let Shape::Edge(raw) = node.shape else {
            bail!("non-edge member")
        };
        let ends = raw.map(|q| add(q, p.loc.shift));
        let [a, b] = node.children[..] else {
            bail!("edge endpoint count")
        };
        ensure!(a.positive && !b.positive, "edge endpoint orientation");
        // Visit children in stored order even on a reversed occurrence.
        let va = self.vertex(p.child(a, self.tables)?, ends[0])?;
        let vb = self.vertex(p.child(b, self.tables)?, ends[1])?;
        let index = if let Some(&i) = self.indices.get(&p.key()) {
            let old = self.result.edges[i - 1];
            ensure!(
                near(old[0], ends[0]) && near(old[1], ends[1]),
                "inconsistent edge placement"
            );
            i
        } else {
            let edges = &mut self.result.edges;
            ensure!(edges.len() < 2048, "edge limit");
            ensure!(
                !edges
                    .iter()
                    .any(|&[a, b]| (near(a, ends[0]) && near(b, ends[1]))
                        || (near(a, ends[1]) && near(b, ends[0]))),
                "ambiguous coincident edge"
            );
            edges.push(ends);
            self.edge_uses.push([0, 0]);
            self.indices.insert(p.key(), edges.len());
            edges.len()
        };
        self.edge_uses[index - 1][usize::from(p.reversed)] += 1;
        Ok((index, if p.reversed { [vb, va] } else { [va, vb] }))
    }
    fn face(&mut self, p: Placed) -> Result<()> {
        let node = self.lookup(&p)?;
        let Shape::Face(origin, axis) = node.shape else {
            bail!("non-face shell member")
        };
        let normal = mul(axis, if p.reversed { -1. } else { 1. });
        let center = add(origin, p.loc.shift);
        ensure!(
            !node.children.is_empty()
                && self
                    .indices
                    .insert(p.key(), self.result.faces.len() + 1)
                    .is_none(),
            "duplicate or empty face"
        );
        let mut vertices = BTreeSet::new();
        let mut edges = BTreeSet::new();
        let mut bounds = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
        let mut area = 0.;
        let mut outer = 0;
        for &wire in &node.children {
            let w = p.child(wire, self.tables)?;
            let loop_node = self.lookup(&w)?;
            ensure!(
                matches!(loop_node.shape, Shape::Wire) && loop_node.children.len() >= 4,
                "unsupported planar wire"
            );
            let mut next = BTreeMap::new();
            let mut vector = ZERO;
            for &child in &loop_node.children {
                let (index, [u, v]) = self.edge(w.child(child, self.tables)?)?;
                ensure!(
                    edges.insert(index) && vertices.insert(u) && next.insert(u, v).is_none(),
                    "repeated planar incidence"
                );
                let a = self.result.vertices[u - 1];
                let b = self.result.vertices[v - 1];
                ensure!(dot(sub(a, center), normal).abs() <= EPS, "edge off support");
                for (i, c) in a.into_iter().enumerate() {
                    bounds[0][i] = bounds[0][i].min(c);
                    bounds[1][i] = bounds[1][i].max(c)
                }
                vector = add(vector, cross(sub(a, center), sub(b, center)));
            }
            let start = *next.keys().next().context("empty contour")?;
            let mut v = start;
            while let Some(to) = next.remove(&v) {
                v = to
            }
            ensure!(v == start && next.is_empty(), "open or disconnected wire");
            let signed = dot(vector, normal);
            ensure!(signed.abs() > EPS, "degenerate contour");
            outer += usize::from(signed > 0.);
            area += signed;
        }
        ensure!(outer == 1 && area > EPS, "unexpected face winding");
        self.result.faces.push(Face {
            normal,
            bounds,
            vertex_ids: vertices.into_iter().collect(),
            edge_ids: edges.into_iter().collect(),
        });
        Ok(())
    }
}

/// The returned vectors are 1-based native subelement order, stored at N-1.
/// Supports one solid, a single closed shell and translation-only placements.
pub fn elements(bytes: &[u8]) -> Result<Elements> {
    ensure!(
        bytes.len() <= 4 << 20 && bytes.is_ascii(),
        "oversized or non-ASCII BREP"
    );
    let mut src = Input(std::str::from_utf8(bytes)?.split_ascii_whitespace());
    let t = src.tables()?;
    let (nodes, root) = src.nodes(&t)?;
    let mut w = Walk {
        nodes: &nodes,
        tables: &t,
        seen: BTreeSet::new(),
        indices: BTreeMap::new(),
        result: Elements::default(),
        edge_uses: vec![],
        budget: 16384,
    };
    let solid = Placed::default().child(root, &t)?;
    let n = w.lookup(&solid)?;
    ensure!(
        matches!(n.shape, Shape::Solid) && n.children.len() == 1,
        "expected one solid"
    );
    let shell = solid.child(n.children[0], &t)?;
    let s = w.lookup(&shell)?;
    ensure!(
        matches!(s.shape, Shape::Shell) && (4..=512).contains(&s.children.len()),
        "expected a single shell"
    );
    for &child in &s.children {
        w.face(shell.child(child, &t)?)
            .with_context(|| format!("face {}", w.result.faces.len() + 1))?;
    }
    ensure!(
        w.seen.len() == nodes.len() && w.edge_uses.iter().all(|&uses| uses == [1, 1]),
        "orphaned shape or unpaired coedge"
    );
    Ok(w.result)
}
