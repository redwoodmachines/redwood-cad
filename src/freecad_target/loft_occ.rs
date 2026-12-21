//! Strict, read-only subset of OCCT's ASCII V1 shape archive. This path is
//! restricted to rigid placements and linear trims on planar faces. A ruled
//! loft side may use a non-rational bilinear patch with a convex, planar net.
use anyhow::{Context, Result, bail, ensure};
use std::{collections::BTreeMap, str::SplitAsciiWhitespace};

// Each edge of the native ruled solid records a C0 pair. Bounded patch
// surfaces additionally carry a UV trim. Keep the archive's own surface
// index and placement until the enclosing wires and faces are decoded.
type Supports = BTreeMap<(usize, usize), usize>;

pub type Point = [f64; 3];
pub fn add(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] + b[i])
}
pub fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}
pub fn scale(a: Point, s: f64) -> Point {
    a.map(|x| x * s)
}
pub fn dot(a: Point, b: Point) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}
pub fn cross(a: Point, b: Point) -> Point {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub fn norm(a: Point) -> f64 {
    dot(a, a).sqrt()
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    r: [Point; 3],
    t: Point,
}
impl Pose {
    pub const ID: Self = Self {
        r: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        t: [0.; 3],
    };
    pub fn vector(self, v: Point) -> Point {
        self.r.map(|row| dot(row, v))
    }
    pub fn position(self, p: Point) -> Point {
        add(self.vector(p), self.t)
    }
    pub fn compose(self, local: Self) -> Self {
        let r = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                self.r[i][0] * local.r[0][j]
                    + self.r[i][1] * local.r[1][j]
                    + self.r[i][2] * local.r[2][j]
            })
        });
        Self {
            r,
            t: self.position(local.t),
        }
    }
    fn inverse(self) -> Self {
        let mut p = Self {
            r: std::array::from_fn(|i| std::array::from_fn(|j| self.r[j][i])),
            t: [0.; 3],
        };
        p.t = scale(p.vector(self.t), -1.);
        p
    }
    fn checked(self) -> Result<Self> {
        ensure!(
            self.t.iter().all(|x| x.abs() < 1e8),
            "placement translation out of range"
        );
        ensure!(
            self.r.iter().all(|v| (norm(*v) - 1.).abs() < 1e-9)
                && dot(self.r[0], self.r[1]).abs() < 1e-9
                && norm(sub(cross(self.r[0], self.r[1]), self.r[2])) < 1e-9,
            "unsupported non-rigid or reflected placement"
        );
        Ok(self)
    }
}

struct Words<'a>(SplitAsciiWhitespace<'a>);
impl<'a> Words<'a> {
    fn next(&mut self) -> Result<&'a str> {
        self.0.next().context("truncated BREP")
    }
    fn tag(&mut self, s: &str) -> Result<()> {
        let token = self.next()?;
        ensure!(token == s, "expected {s}, received {token}");
        Ok(())
    }
    fn index(&mut self) -> Result<usize> {
        Ok(self.next()?.parse()?)
    }
    fn n(&mut self) -> Result<f64> {
        let x = self.next()?.parse::<f64>()?;
        ensure!(x.is_finite() && x.abs() < 1e10, "invalid coordinate");
        Ok(x)
    }
    fn coords<const N: usize>(&mut self) -> Result<[f64; N]> {
        let mut p = [0.; N];
        for x in &mut p {
            *x = self.n()?;
        }
        Ok(p)
    }
    fn p(&mut self) -> Result<Point> {
        self.coords()
    }
    fn tol(&mut self) -> Result<f64> {
        let x = self.n()?;
        ensure!(
            (0.0..=0.01).contains(&x),
            "tolerance {x} mm is out of range"
        );
        Ok(x)
    }
    fn count(&mut self, label: &str) -> Result<usize> {
        self.tag(label)?;
        let n = self.index()?;
        ensure!(n <= 1_000_000, "too many {label}");
        Ok(n)
    }
    fn get<'b, T>(&mut self, table: &'b [T]) -> Result<&'b T> {
        let i = self.index()?.checked_sub(1).context("zero index")?;
        table.get(i).context("missing BREP dependency")
    }
    fn loc(&mut self, locs: &[Pose]) -> Result<Pose> {
        locs.get(self.index()?)
            .copied()
            .context("missing transform")
    }
    fn support(&mut self, surfaces: &[Plane], locs: &[Pose]) -> Result<(usize, usize)> {
        let surface = self.index()?.checked_sub(1).context("null edge support")?;
        let location = self.index()?;
        ensure!(
            surface < surfaces.len() && location < locs.len(),
            "missing support or placement"
        );
        Ok((surface, location))
    }
    fn placements(&mut self) -> Result<Vec<Pose>> {
        let n = self.count("Locations")?;
        let mut locs = vec![Pose::ID];
        for _ in 0..n {
            let mut pose = Pose::ID;
            match self.next()? {
                "1" => {
                    for i in 0..3 {
                        pose.r[i] = self.p()?;
                        pose.t[i] = self.n()?;
                    }
                }
                "2" => loop {
                    let id = self.index()?;
                    if id == 0 {
                        break;
                    }
                    let a = *locs.get(id).context("location forward reference")?;
                    let a = match self.next()? {
                        "1" => a,
                        "-1" => a.inverse(),
                        k => bail!("unsupported location power {k}"),
                    };
                    // A location chain lists the innermost placement first.
                    pose = a.compose(pose);
                },
                _ => bail!("unsupported location record"),
            }
            locs.push(pose.checked()?);
        }
        Ok(locs)
    }
    fn range(&mut self) -> Result<[f64; 2]> {
        let span = [self.n()?, self.n()?];
        ensure!(span[1] > span[0], "empty trim interval");
        Ok(span)
    }
    fn knots(&mut self) -> Result<[f64; 2]> {
        let lo = self.n()?;
        self.tag("2")?;
        let hi = self.n()?;
        self.tag("2")?;
        ensure!(hi > lo, "empty or reversed knot domain");
        Ok([lo, hi])
    }
    fn reference(&mut self, word: &str, locs: &[Pose], total: usize, limit: usize) -> Result<Use> {
        let side = match word.as_bytes().first() {
            Some(b'+') => Side::Forward,
            Some(b'-') => Side::Reverse,
            Some(b'i') => Side::Internal,
            _ => bail!("unsupported shape orientation"),
        };
        let index = total
            .checked_sub(word[1..].parse()?)
            .context("shape index too large")?;
        ensure!(index < limit, "forward reference in topology");
        let location = self.index()?;
        ensure!(location < locs.len(), "missing occurrence placement");
        Ok(Use {
            index,
            side,
            location,
        })
    }
}
// Allow roundoff in ASCII trim parameters without allowing extrapolation
// across a material fraction of a small patch.
fn in_domain(domain: [f64; 2], t: f64) -> bool {
    let eps = (1e-9 * (domain[1] - domain[0])).min(1e-9);
    t >= domain[0] - eps && t <= domain[1] + eps
}

fn normalized([lo, hi]: [f64; 2], t: f64) -> f64 {
    (t - lo) / (hi - lo)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bilinear {
    /// OCCT serializes the two V poles at U0, then the two at U1.
    pub poles: [[Point; 2]; 2],
    pub u: [f64; 2],
    pub v: [f64; 2],
}

impl Bilinear {
    fn read(w: &mut Words<'_>) -> Result<Plane> {
        // Non-rational and non-periodic in both directions. Both degrees
        // are one and each knot vector consists of two double endpoints.
        for tag in ["0", "0", "0", "0", "1", "1", "2", "2", "2", "2"] {
            w.tag(tag)?;
        }
        let poles = [[w.p()?, w.p()?], [w.p()?, w.p()?]];
        let u = w.knots()?;
        let v = w.knots()?;
        let [[a, b], [c, d]] = poles;
        let du = [sub(c, a), sub(d, b)];
        let dv = [sub(b, a), sub(d, c)];
        let n = cross(du[0], dv[0]);
        ensure!(norm(n) > 1e-18, "degenerate bilinear patch");
        let normal = scale(n, 1. / norm(n));
        ensure!(
            dot(sub(d, a), normal).abs() <= 1e-9,
            "non-coplanar bilinear patch"
        );
        // The signed Jacobian is affine over the parameter rectangle.
        // Positivity at the four corners excludes folds and collapsed edges.
        for x in du {
            for y in dv {
                ensure!(
                    norm(x) > 1e-12
                        && norm(y) > 1e-12
                        && dot(normal, cross(x, y)) > 1e-10 * norm(x) * norm(y),
                    "inverted or degenerate bilinear patch"
                );
            }
        }
        let x = scale(du[0], 1. / norm(du[0]));
        Ok(Plane {
            origin: a,
            normal,
            x,
            y: cross(normal, x),
            patch: Some(Self { poles, u, v }),
        })
    }
    fn point(self, uv: [f64; 2]) -> Point {
        let s = normalized(self.u, uv[0]);
        let t = normalized(self.v, uv[1]);
        let [left, right] = self.poles.map(|[a, b]| add(a, scale(sub(b, a), t)));
        add(left, scale(sub(right, left), s))
    }
    fn contains(self, p: Point, normal: Point, tol: f64) -> bool {
        let [[a, b], [c, d]] = self.poles;
        [(a, c), (c, d), (d, b), (b, a)].into_iter().all(|(x, y)| {
            let edge = sub(y, x);
            dot(cross(edge, sub(p, x)), normal) >= -tol * norm(edge)
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Plane {
    pub origin: Point,
    pub normal: Point,
    pub x: Point,
    pub y: Point,
    pub patch: Option<Bilinear>,
}
impl Plane {
    pub fn point(self, uv: [f64; 2]) -> Point {
        if let Some(patch) = self.patch {
            return patch.point(uv);
        }
        add(self.origin, add(scale(self.x, uv[0]), scale(self.y, uv[1])))
    }
}
#[derive(Clone, Copy, PartialEq)]
struct Line<const N: usize> {
    p: [f64; N],
    d: [f64; N],
    knots: Option<[f64; 2]>,
    limits: Option<[f64; 2]>,
}
impl<const N: usize> Line<N> {
    fn read(w: &mut Words<'_>, mode: Mode) -> Result<Self> {
        let mut tag = w.next()?;
        ensure!(
            mode == Mode::Loft || (mode == Mode::Wire && N == 2) || tag == "1",
            "extrusion or wire requires an analytic 3D line"
        );
        let mut limits = None;
        if N == 2 && tag == "8" {
            limits = Some(w.range()?);
            tag = w.next()?;
        }
        match tag {
            "1" => {
                let p = w.coords()?;
                let d = w.coords()?;
                let len = d.iter().map(|x| x * x).sum::<f64>().sqrt();
                ensure!((len - 1.).abs() < 1e-9, "non-unit line in {N}D");
                Ok(Self {
                    p,
                    d,
                    knots: None,
                    limits,
                })
            }
            "6" | "7" => {
                if tag == "6" {
                    ensure!(N == 3, "unsupported UV Bezier");
                    w.tag("0")?;
                    w.tag("1")?;
                } else {
                    for header in ["0", "0", "1", "2", "2"] {
                        w.tag(header)?;
                    }
                }
                let p = w.coords::<N>()?;
                let q = w.coords::<N>()?;
                let d = std::array::from_fn(|i| q[i] - p[i]);
                ensure!(
                    d.iter().map(|x| x * x).sum::<f64>() > 1e-24,
                    "degenerate spline chord in {N}D"
                );
                let knots = if tag == "6" { [0., 1.] } else { w.knots()? };
                if let Some(span) = limits {
                    ensure!(
                        span.into_iter().all(|t| in_domain(knots, t)),
                        "trim outside spline knots"
                    );
                }
                Ok(Self {
                    p,
                    d,
                    knots: Some(knots),
                    limits: limits.or(Some(knots)),
                })
            }
            _ => bail!("unsupported curve type {tag} in {N}D"),
        }
    }
    fn check(self, span: [f64; 2]) -> Result<()> {
        if let Some(bounds) = self.limits {
            ensure!(
                span.into_iter().all(|t| in_domain(bounds, t)),
                "curve trim out of range"
            );
        }
        Ok(())
    }
    fn point(self, t: f64) -> [f64; N] {
        let s = self.knots.map_or(t, |knots| normalized(knots, t));
        std::array::from_fn(|i| self.p[i] + s * self.d[i])
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Forward,
    Reverse,
    Internal,
}
#[derive(Clone, Copy, Debug)]
pub struct Use {
    pub index: usize,
    pub side: Side,
    pub location: usize,
}
#[derive(Debug)]
pub enum Kind {
    Compound,
    Solid,
    Shell,
    Face {
        tol: f64,
        plane: usize,
        location: usize,
    },
    Wire,
    Edge {
        tol: f64,
        points: [Point; 2],
    },
    Vertex {
        tol: f64,
        p: Point,
    },
}
#[derive(Debug)]
pub struct Node {
    pub kind: Kind,
    pub uses: Vec<Use>,
}
pub struct Model {
    pub nodes: Vec<Node>,
    pub root: Use,
    pub locations: Vec<Pose>,
    pub planes: Vec<Plane>,
}

type Trim = (Line<2>, [f64; 2]);

struct Support {
    surface: usize,
    location: usize,
    trim: Option<Trim>,
}

#[derive(Default)]
struct Aliases {
    to_active: BTreeMap<usize, usize>,
    to_prior: BTreeMap<usize, usize>,
}

impl Aliases {
    // Recomputing a loft can retain the previous pair of supports on an
    // unchanged station edge. Accept one prior pair only if each reference
    // is a distinct, unused alias of its *actual* incident surface.
    fn record(
        &mut self,
        prior: &Support,
        active: &Support,
        planes: &[Plane],
        locations: &[Pose],
    ) -> Result<()> {
        ensure!(
            prior.surface != active.surface
                && prior.location != active.location
                && locations[prior.location] == locations[active.location]
                && prior.trim == active.trim,
            "conflicting or repeated loft support placement or trim"
        );
        let a = planes[prior.surface];
        let b = planes[active.surface];
        ensure!(
            a.normal == b.normal && a.x == b.x && a.y == b.y && a.patch == b.patch,
            "conflicting prior loft surface geometry"
        );
        // A plane without a UV trim may slide its origin within that plane.
        // For a bounded patch every pole and both knot vectors match above.
        if a.patch.is_none() {
            ensure!(
                dot(sub(a.origin, b.origin), b.normal).abs() <= 1e-9,
                "prior support lies on a different plane"
            );
        }
        ensure!(
            self.to_active
                .insert(prior.surface, active.surface)
                .is_none_or(|p| p == active.surface)
                && self
                    .to_prior
                    .insert(active.surface, prior.surface)
                    .is_none_or(|p| p == prior.surface),
            "non-bijective loft support aliases"
        );
        Ok(())
    }
}

impl Model {
    fn check_incidence(&self, mut c0: Supports, aliases: Aliases) -> Result<()> {
        for face in &self.nodes {
            let Kind::Face {
                plane, location, ..
            } = face.kind
            else {
                continue;
            };
            ensure!(
                !aliases.to_active.contains_key(&plane),
                "prior support is in active use"
            );
            let target = self.locations[location];
            for wire in &face.uses {
                let node = &self.nodes[wire.index];
                ensure!(matches!(node.kind, Kind::Wire), "expected face wire");
                for edge in &node.uses {
                    let to_face =
                        self.locations[wire.location].compose(self.locations[edge.location]);
                    let loc = c0
                        .remove(&(edge.index, plane))
                        .context("missing or reused edge support for incident face")?;
                    let actual = to_face.compose(self.locations[loc]);
                    ensure!(
                        norm(sub(actual.t, target.t)) <= 1e-7
                            && actual
                                .r
                                .into_iter()
                                .zip(target.r)
                                .all(|(a, b)| norm(sub(a, b)) <= 1e-9),
                        "edge support placement disagrees with incident face"
                    );
                }
            }
        }
        ensure!(c0.is_empty(), "unattached or extra loft edge support");
        Ok(())
    }
}

fn check_pcurve(
    line: Line<2>,
    params: [f64; 2],
    plane: Plane,
    placement: Pose,
    points: [Point; 2],
    tolerance: f64,
) -> Result<()> {
    line.check(params)?;
    let project = |t| -> Result<Point> {
        let uv = line.point(t);
        if let Some(patch) = plane.patch {
            ensure!(
                in_domain(patch.u, uv[0]) && in_domain(patch.v, uv[1]),
                "pcurve outside bilinear knot domain"
            );
        }
        Ok(placement.position(plane.point(uv)))
    };
    let [lo, hi] = params;
    let a = project(lo)?;
    let b = project(hi)?;
    let mid = project(lo + 0.5 * (hi - lo))?;
    let sag = sub(mid, scale(add(a, b), 0.5));
    ensure!(norm(sag) <= 1e-9, "curved UV trim on bilinear patch");
    // An affine UV line composed with a bilinear patch has degree <= 2.
    // The endpoint and midpoint residuals determine all three Bernstein
    // controls. Their largest norm bounds the error on the entire edge.
    let e0 = sub(a, points[0]);
    let e2 = sub(b, points[1]);
    let e1 = add(scale(add(e0, e2), 0.5), scale(sag, 2.));
    let gap = norm(e0).max(norm(e1)).max(norm(e2));
    ensure!(
        gap <= tolerance,
        "pcurve and 3D trim differ by up to {gap} mm"
    );
    Ok(())
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Loft,
    Extrusion,
    Wire,
}

/// Ruled loft with a recorded C0 pair for each edge and a UV trim on each
/// incident bounded patch.
pub fn read(input: &[u8]) -> Result<Model> {
    read_impl(input, Mode::Loft)
}

/// Planar Part::Extrusion cache with straight analytic lines. The caller
/// checks the actual placed wires, edges and faces against its stations.
pub fn read_extrusion(input: &[u8]) -> Result<Model> {
    read_impl(input, Mode::Extrusion)
}

/// Isolated polygon wire. Plain sketches store only 3D lines. A section
/// already used by a loft may also carry its incident surface annotations.
pub fn read_wire(input: &[u8]) -> Result<Model> {
    read_impl(input, Mode::Wire)
}

impl Model {
    fn check_wire(&self, supports: Supports, lines: usize, uv_count: usize) -> Result<()> {
        let wire = &self.nodes[self.root.index];
        let n = wire.uses.len();
        ensure!(
            matches!(wire.kind, Kind::Wire)
                && n >= 3
                && n == lines
                && self.nodes.len() == 2 * n + 1,
            "expected a single closed polygon wire"
        );
        let mut edges = vec![false; self.nodes.len()];
        let mut incidence = vec![0; self.nodes.len()];
        let mut references = vec![None; self.planes.len()];
        let mut trims = 0;
        for edge in &wire.uses {
            let node = &self.nodes[edge.index];
            ensure!(
                matches!(node.kind, Kind::Edge { .. })
                    && !edges[edge.index]
                    && node.uses.len() == 2,
                "missing or repeated polygon edge"
            );
            edges[edge.index] = true;
            for endpoint in &node.uses {
                let vertex = &self.nodes[endpoint.index];
                ensure!(
                    matches!(vertex.kind, Kind::Vertex { .. }) && vertex.uses.is_empty(),
                    "expected terminal wire vertex"
                );
                incidence[endpoint.index] += 1;
            }
            for (&(_, surface), &location) in
                supports.range((edge.index, 0)..=(edge.index, usize::MAX))
            {
                let pose = self.locations[edge.location].compose(self.locations[location]);
                let previous = references[surface].replace(pose);
                ensure!(
                    previous.is_none_or(|p| p == pose),
                    "inconsistent wire support placement"
                );
                if self.planes[surface].patch.is_some() {
                    ensure!(
                        previous.is_none(),
                        "bilinear support repeated across wire edges"
                    );
                    trims += 1;
                }
            }
        }
        ensure!(
            incidence.into_iter().filter(|&k| k == 2).count() == n,
            "wire vertex incidence is not two"
        );
        ensure!(
            references.iter().all(Option::is_some) && trims == uv_count,
            "unused or inconsistent wire support geometry"
        );
        Ok(())
    }
}

fn read_impl(input: &[u8], mode: Mode) -> Result<Model> {
    let text = std::str::from_utf8(input)?.trim_start();
    let (version, raw) = text.split_once('\n').context("missing BREP prologue")?;
    ensure!(
        version.starts_with("CASCADE Topology V1,"),
        "expected OCCT ASCII V1"
    );
    let mut w = Words(raw.split_ascii_whitespace());
    let locs = w.placements()?;
    let mut curves2 = Vec::new();
    let uv_count = w.count("Curve2ds")?;
    ensure!(
        mode != Mode::Extrusion || uv_count == 0,
        "unexpected UV curves on extrusion"
    );
    for _ in 0..uv_count {
        curves2.push(Line::<2>::read(&mut w, mode)?);
    }
    let mut curves = Vec::new();
    for _ in 0..w.count("Curves")? {
        curves.push(Line::<3>::read(&mut w, mode)?);
    }
    ensure!(
        w.count("Polygon3D")? == 0 && w.count("PolygonOnTriangulations")? == 0,
        "mesh trims unsupported"
    );
    let mut planes = Vec::new();
    for _ in 0..w.count("Surfaces")? {
        let plane = match w.next()? {
            "1" => Plane {
                origin: w.p()?,
                normal: w.p()?,
                x: w.p()?,
                y: w.p()?,
                patch: None,
            },
            "9" if mode != Mode::Extrusion => Bilinear::read(&mut w)?,
            tag => bail!("unsupported surface type {tag}"),
        };
        ensure!(
            [plane.normal, plane.x, plane.y]
                .iter()
                .all(|v| (norm(*v) - 1.).abs() < 1e-9)
                && dot(plane.x, plane.y).abs() < 1e-9
                && norm(sub(cross(plane.x, plane.y), plane.normal)) < 1e-9,
            "invalid plane axes"
        );
        planes.push(plane);
    }
    ensure!(
        w.count("Triangulations")? == 0,
        "triangulation cache unsupported"
    );
    let total = w.count("TShapes")?;
    ensure!(total > 0 && total <= raw.len() / 12, "invalid shape count");
    let mut nodes = Vec::with_capacity(total);
    let mut c0 = Supports::new();
    let mut aliases = Aliases::default();
    let annotated = mode == Mode::Loft || (mode == Mode::Wire && !planes.is_empty());
    for k in 0..total {
        let id = total - k;
        let kind = match w.next()? {
            "Co" => Kind::Compound,
            "So" => Kind::Solid,
            "Sh" => Kind::Shell,
            "Wi" => Kind::Wire,
            "Fa" => {
                w.tag("0")?;
                let tol = w.tol()?;
                let plane = w.index()?.checked_sub(1).context("null face plane")?;
                let location = w.index()?;
                ensure!(
                    plane < planes.len() && location < locs.len(),
                    "missing plane or location"
                );
                Kind::Face {
                    tol,
                    plane,
                    location,
                }
            }
            "Ed" => {
                let tol = w.tol()?;
                let tolerance = (tol + 1e-9).min(1e-7);
                for tag in ["1", "1", "0", "1"] {
                    w.tag(tag)?;
                }
                let line = *w.get(&curves)?;
                let pose = w.loc(&locs)?;
                let span = w.range()?;
                line.check(span)
                    .with_context(|| format!("invalid 3D trim on edge {id}"))?;
                let points = span.map(|t| pose.position(line.point(t)));
                let mut supports = Vec::new();
                let mut pending = Vec::new();
                loop {
                    let tag = w.next()?;
                    if tag == "0" {
                        break;
                    }
                    ensure!(annotated, "extra representation on analytic edge {id}");
                    if tag == "4" {
                        // C0 records join two surface placements along one
                        // straight edge. Both planes must contain the trim.
                        w.tag("C0")?;
                        ensure!(supports.len() < 4, "more than two C0 pairs on edge {id}");
                        for _ in 0..2 {
                            let key = w.support(&planes, &locs)?;
                            let (surface, location) = key;
                            let plane = planes[surface];
                            let at = locs[location];
                            let trim = pending
                                .iter()
                                .position(|&(k, _)| k == key)
                                .map(|i| pending.swap_remove(i).1);
                            ensure!(
                                trim.is_some() == plane.patch.is_some(),
                                "missing or extra UV trim on edge {id}"
                            );
                            supports.push(Support {
                                surface,
                                location,
                                trim,
                            });
                            let origin = at.position(plane.origin);
                            let normal = at.vector(plane.normal);
                            for p in points {
                                let gap = dot(normal, sub(p, origin)).abs();
                                ensure!(
                                    gap <= tolerance,
                                    "C0 support disagrees on edge {id} by {gap} mm"
                                );
                                if let Some(patch) = plane.patch {
                                    ensure!(
                                        patch.contains(
                                            at.inverse().position(p),
                                            plane.normal,
                                            tolerance
                                        ),
                                        "C0 edge {id} leaves its patch"
                                    );
                                }
                            }
                        }
                        ensure!(pending.is_empty(), "unmatched UV trim on edge {id}");
                        continue;
                    }
                    ensure!(
                        tag == "2",
                        "unexpected edge representation {tag}, edge {id}"
                    );
                    let uv = *w.get(&curves2)?;
                    let key = w.support(&planes, &locs)?;
                    let plane = planes[key.0];
                    let placement = locs[key.1];
                    let params = w.range()?;
                    ensure!(pending.len() < 2, "too many UV records on edge {id}");
                    pending.push((key, (uv, params)));
                    ensure!(
                        params
                            .into_iter()
                            .zip(span)
                            .all(|(p, q)| (p - q).abs() <= 1e-9),
                        "inconsistent SameRange on edge {id}"
                    );
                    check_pcurve(uv, params, plane, placement, points, tolerance)
                        .with_context(|| format!("invalid pcurve on edge {id}"))?;
                }
                ensure!(pending.is_empty(), "unterminated UV trims on edge {id}");
                if annotated {
                    let live = match supports.as_slice() {
                        [a, b] => [a, b],
                        [old_a, old_b, a, b] if matches!(mode, Mode::Loft | Mode::Wire) => {
                            aliases.record(old_a, a, &planes, &locs)?;
                            aliases.record(old_b, b, &planes, &locs)?;
                            if mode == Mode::Wire {
                                for prior in [old_a, old_b] {
                                    ensure!(
                                        c0.insert((k, prior.surface), prior.location).is_none(),
                                        "duplicate old wire support"
                                    );
                                }
                            }
                            [a, b]
                        }
                        _ => bail!("missing C0 pair on loft edge {id}"),
                    };
                    for side in live {
                        ensure!(
                            c0.insert((k, side.surface), side.location).is_none(),
                            "repeated C0 support on edge {id}"
                        );
                    }
                }
                Kind::Edge { tol, points }
            }
            "Ve" => {
                let tol = w.tol()?;
                let p = w.p()?;
                w.tag("0")?;
                w.tag("0")?;
                Kind::Vertex { tol, p }
            }
            tag => bail!("unknown shape kind {tag}, index {id}"),
        };
        let flags = w.next()?;
        if mode == Mode::Wire {
            ensure!(
                match kind {
                    Kind::Wire => matches!(flags, "0101100" | "1101100"),
                    Kind::Edge { .. } => flags == "0101000",
                    Kind::Vertex { .. } => flags == "0101101",
                    _ => false,
                },
                "unsupported polygon record or flags on shape {id}"
            );
        }
        ensure!(
            flags.len() == 7 && flags.bytes().all(|c| matches!(c, b'0' | b'1')),
            "invalid flags {flags} in {id}"
        );
        let mut uses = vec![];
        loop {
            let token = w.next()?;
            if token == "*" {
                break;
            }
            uses.push(w.reference(token, &locs, total, k)?);
        }
        nodes.push(Node { kind, uses });
    }
    let key = w.next()?;
    let root = w.reference(key, &locs, total, total)?;
    ensure!(
        root.index == total - 1 && w.0.next().is_none(),
        "unexpected BREP root or trailing data"
    );
    let model = Model {
        nodes,
        root,
        locations: locs,
        planes,
    };
    if mode == Mode::Loft {
        model.check_incidence(c0, aliases)?;
    } else if mode == Mode::Wire {
        if !aliases.to_active.is_empty() {
            ensure!(
                c0.len() == 4 * curves.len()
                    && model.planes.len() == 2 * aliases.to_active.len()
                    && aliases
                        .to_active
                        .keys()
                        .all(|k| !aliases.to_prior.contains_key(k)),
                "partial, cyclical or unmatched wire supports"
            );
        }
        model.check_wire(c0, curves.len(), uv_count)?;
    }
    Ok(model)
}
