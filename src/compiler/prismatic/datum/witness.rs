//! Supplemental selector proof on already measured FreeCAD Shape caches.
//! The neutral decoder may reorder reversed wires. Enumerate native edge
//! uses before that normalization. Signed axis placements only. Select
//! circles on planes and cylinders. Unrelated lines and ellipses cannot
//! match a circle. Native recomputation independently checks pcurves.
pub(super) mod side;
use anyhow::{Context, Result, bail, ensure};
use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::TAU,
    str::Lines,
};

type Point = [f64; 3];
#[derive(Clone, Copy, Debug)]
struct Pose {
    rotation: [Point; 3],
    center: Point,
}
impl Pose {
    const ID: Self = Self {
        rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        center: [0.; 3],
    };
    fn check(&self) -> Result<()> {
        let [x, y, z] = self.rotation;
        ensure!(
            self.rotation
                .iter()
                .all(|row| row.iter().all(|a| matches!(*a, -1. | 0. | 1.))
                    && row.iter().map(|a| a.abs()).sum::<f64>() == 1.)
                && z == [
                    x[1] * y[2] - x[2] * y[1],
                    x[2] * y[0] - x[0] * y[2],
                    x[0] * y[1] - x[1] * y[0]
                ]
                && self.center.iter().all(|x| x.is_finite() && x.abs() < 1e9),
            "non-axis-aligned rotation"
        );
        Ok(())
    }
    fn rotate(self, v: Point) -> Point {
        std::array::from_fn(|i| (0..3).map(|j| self.rotation[i][j] * v[j]).sum())
    }
    fn apply(self, v: Point) -> Point {
        add(self.rotate(v), self.center)
    }
    fn inverse(self) -> Self {
        let mut t = Self {
            rotation: std::array::from_fn(|i| std::array::from_fn(|j| self.rotation[j][i])),
            center: [0.; 3],
        };
        t.center = t.rotate(self.center.map(|x| -x));
        t
    }
    fn compose(self, rhs: Self) -> Self {
        let mut result = Self {
            rotation: [[0.; 3]; 3],
            center: self.apply(rhs.center),
        };
        for i in 0..3 {
            for j in 0..3 {
                result.rotation[i][j] = (0..3)
                    .map(|k| self.rotation[i][k] * rhs.rotation[k][j])
                    .sum();
            }
        }
        result
    }
    fn signature(self) -> [u64; 12] {
        std::array::from_fn(|i| {
            let x = if i < 3 {
                self.center[i]
            } else {
                self.rotation[i / 3 - 1][i % 3]
            };
            if x == 0. { 0 } else { x.to_bits() }
        })
    }
    fn place(self, values: &mut [f64]) {
        let pos = self.apply([values[1], values[2], values[3]]);
        values[1..4].copy_from_slice(&pos);
        let axes = if values.len() >= 13 {
            3
        } else if values.len() >= 7 {
            1
        } else {
            0
        };
        for i in 0..axes {
            let j = 4 + i * 3;
            let next = self.rotate([values[j], values[j + 1], values[j + 2]]);
            values[j..j + 3].copy_from_slice(&next);
        }
    }
}
const MAX: usize = 4096;
fn same(x: f64, y: f64) -> bool {
    (x - y).abs() <= 1e-10
}
fn add(p: Point, q: Point) -> Point {
    std::array::from_fn(|i| p[i] + q[i])
}
fn number(s: &str) -> Result<f64> {
    let n = s.parse::<f64>()?;
    ensure!(n.is_finite() && n.abs() <= 1e9, "invalid coordinate");
    Ok(n)
}
fn index(s: &str) -> Result<usize> {
    let n = s.parse()?;
    ensure!(n <= MAX, "excessive topology size");
    Ok(n)
}
fn line<'a>(lines: &mut Lines<'a>) -> Result<&'a str> {
    let s = lines.next().context("truncated topology")?.trim();
    ensure!(s.len() < 2048, "oversized BREP record");
    Ok(s)
}
fn count(lines: &mut Lines<'_>, key: &str) -> Result<usize> {
    let (name, n) = line(lines)?
        .split_once(' ')
        .context("missing BREP section")?;
    ensure!(name == key, "expected {key}");
    index(n.trim())
}
fn numbers(s: &str) -> Result<Vec<f64>> {
    s.split_whitespace().map(number).collect()
}

#[derive(Clone, Copy)]
struct Use {
    id: usize,
    offset: Pose,
    rev: bool,
}
impl Use {
    fn at(self, parent: Self) -> Self {
        Self {
            offset: parent.offset.compose(self.offset),
            rev: self.rev ^ parent.rev,
            ..self
        }
    }
    fn key(self) -> (usize, [u64; 12]) {
        (self.id, self.offset.signature())
    }
}
struct Record<'a> {
    kind: &'a str,
    data: Vec<f64>,
    children: Vec<Use>,
}
impl Record<'_> {
    fn placed(&self, at: Use) -> Vec<f64> {
        let mut v = self.data.clone();
        at.offset.place(&mut v);
        v
    }
}
fn locations(src: &mut Lines<'_>) -> Result<Vec<Pose>> {
    let mut table = vec![Pose::ID];
    let mut powers = 0;
    for _ in 0..count(src, "Locations")? {
        let mut p = Pose::ID;
        let header = line(src)?;
        if header == "1" {
            for i in 0..3 {
                let v = numbers(line(src)?)?;
                ensure!(v.len() == 4, "invalid axis location");
                p.rotation[i].copy_from_slice(&v[..3]);
                p.center[i] = v[3];
            }
        } else {
            let words = header.split_whitespace().collect::<Vec<_>>();
            let ["2", terms @ .., "0"] = words.as_slice() else {
                bail!("unknown location")
            };
            ensure!(terms.len().is_multiple_of(2), "broken location");
            for pair in terms.chunks_exact(2) {
                let k = index(pair[0])?;
                let exp = pair[1].parse::<i32>()?;
                ensure!(
                    k > 0 && k < table.len() && (1..=16).contains(&exp.unsigned_abs()),
                    "bad location power"
                );
                powers += exp.unsigned_abs();
                ensure!(powers <= 16384, "excessive placement composition");
                let factor = if exp < 0 {
                    table[k].inverse()
                } else {
                    table[k]
                };
                for _ in 0..exp.unsigned_abs() {
                    p = factor.compose(p);
                }
            }
        }
        p.check()?;
        table.push(p);
    }
    Ok(table)
}
fn table(src: &mut Lines<'_>, key: &str, linear: usize, circular: usize) -> Result<Vec<Vec<f64>>> {
    let mut rows = vec![vec![]];
    for _ in 0..count(src, key)? {
        let mut v = numbers(line(src)?)?;
        if key == "Curve2ds" && v.len() == 3 && v[0] == 8. {
            v = numbers(line(src)?)?;
        }
        // A non-rational single-span Bezier pcurve has just two clamped
        // knots. It cannot be selected as a 3D edge.
        if key == "Curve2ds" && v.starts_with(&[7., 0., 0.]) {
            let k = numbers(line(src)?)?;
            ensure!(
                v.len() >= 10
                    && v[3].fract() == 0.
                    && (1.0..=25.0).contains(&v[3])
                    && v[4] == v[3] + 1.
                    && v[5] == 2.
                    && v.len() as f64 == 6. + 2. * v[4]
                    && k.len() == 4
                    && k[0] < k[2]
                    && k[1] == v[4]
                    && k[3] == v[4],
                "invalid polynomial pcurve"
            );
            rows.push(v);
            continue;
        }
        let ellipse = key != "Surfaces"
            && v.len() == circular + 1
            && v[0] == 3.
            && v[circular - 1] > v[circular] + 1e-10
            && v[circular] > 0.;
        ensure!(
            ellipse || (v.len() == linear && v[0] == 1.) || (v.len() == circular && v[0] == 2.),
            "unknown {key} carrier"
        );
        rows.push(v);
    }
    Ok(rows)
}
fn parse(text: &str) -> Result<(Vec<Record<'_>>, Use)> {
    let mut src = text.trim().lines();
    ensure!(
        line(&mut src)? == "CASCADE Topology V1, (c) Matra-Datavision",
        "unsupported topology encoding"
    );
    let loc = locations(&mut src)?;
    let place = |id: &str| loc.get(index(id)?).copied().context("unknown location");
    table(&mut src, "Curve2ds", 5, 8)?;
    let curves = table(&mut src, "Curves", 7, 14)?;
    for k in ["Polygon3D", "PolygonOnTriangulations"] {
        ensure!(count(&mut src, k)? == 0, "polygonal support");
    }
    let surfaces = table(&mut src, "Surfaces", 13, 14)?;
    ensure!(
        count(&mut src, "Triangulations")? == 0,
        "triangulated support"
    );
    let carrier = |rows: &[Vec<f64>], id: &str, p: &str| -> Result<Vec<f64>> {
        let mut v = rows.get(index(id)?).context("missing carrier")?.clone();
        ensure!(v.len() > 3, "null carrier");
        let offset = place(p)?;
        offset.place(&mut v);
        Ok(v)
    };
    ensure!(line(&mut src)?.is_empty(), "expected topology delimiter");
    let n = count(&mut src, "TShapes")?;
    let usage = |tag: &str, p: &str| -> Result<Use> {
        let (sign, num) = tag.split_at_checked(1).context("unsigned reference")?;
        let id = index(num)?;
        ensure!(
            matches!(sign, "+" | "-") && (1..=n).contains(&id),
            "invalid TShape reference"
        );
        Ok(Use {
            id: id - 1,
            offset: place(p)?,
            rev: sign == "-",
        })
    };
    let mut nodes = Vec::with_capacity(n);
    for _ in 0..n {
        let kind = line(&mut src)?;
        let mut fields = vec![];
        loop {
            let s = line(&mut src)?;
            if s.is_empty() {
                break;
            }
            ensure!(fields.len() < 64, "excessive shape metadata");
            fields.push(s);
        }
        let flags = line(&mut src)?;
        ensure!(
            flags.len() == 7 && flags.bytes().all(|b| matches!(b, b'0' | b'1')),
            "invalid shape flags"
        );
        let mut children = vec![];
        loop {
            let raw = line(&mut src)?;
            let mut tokens = raw.strip_suffix('*').unwrap_or(raw).split_whitespace();
            while let Some(tag) = tokens.next() {
                ensure!(children.len() < MAX, "too many uses");
                children.push(usage(tag, tokens.next().context("missing placement")?)?);
            }
            if raw.ends_with('*') {
                break;
            }
        }
        let data = match (kind, fields.as_slice()) {
            ("Ve", [_, xyz, "0 0"]) if children.is_empty() => {
                let mut v = numbers(xyz)?;
                ensure!(v.len() == 3, "invalid vertex");
                v.insert(0, 0.);
                v
            }
            ("Ed", [header, rows @ .., "0"]) if children.len() == 2 => {
                let flags = header.split_whitespace().collect::<Vec<_>>();
                let [tol, "1", "1", "0"] = flags.as_slice() else {
                    bail!("degenerate or unsynchronized edge")
                };
                ensure!(number(tol)? > 0., "invalid edge tolerance");
                let mut entries = rows
                    .iter()
                    .filter(|s| s.split_whitespace().next() == Some("1"));
                let words = entries
                    .next()
                    .context("missing native edge")?
                    .split_whitespace()
                    .collect::<Vec<_>>();
                let ["1", id, p, a, b] = words.as_slice() else {
                    bail!("unknown edge")
                };
                ensure!(entries.next().is_none(), "multiple carriers");
                let mut v = carrier(&curves, id, p)?;
                v.extend([number(a)?, number(b)?]);
                v
            }
            ("Fa", [row]) => {
                let words = row.split_whitespace().collect::<Vec<_>>();
                let ["0", _, id, p] = words.as_slice() else {
                    bail!("invalid face")
                };
                carrier(&surfaces, id, p)?
            }
            ("Co" | "So" | "Sh" | "Wi", []) if !children.is_empty() => vec![],
            _ => bail!("unknown shape record"),
        };
        nodes.push(Record {
            kind,
            data,
            children,
        });
    }
    let root = src.flat_map(str::split_whitespace).collect::<Vec<_>>();
    let [tag, p] = root.as_slice() else {
        bail!("ambiguous root")
    };
    nodes.reverse();
    Ok((nodes, usage(tag, p)?))
}

struct Face {
    data: Vec<f64>,
    reversed: bool,
    side: bool,
}
struct Edge {
    v: Vec<f64>,
    ends: [Point; 2],
    ordered: bool,
    closed: bool,
    faces: Vec<Face>,
}

fn decode(bytes: &[u8]) -> Result<(Vec<Record<'_>>, Use)> {
    ensure!(bytes.len() <= 1 << 20, "oversized native cache");
    let text = std::str::from_utf8(bytes)?;
    parse(
        text.strip_prefix("DBRep_DrawableShape\r\n\r\n")
            .or_else(|| text.strip_prefix("DBRep_DrawableShape\n\n"))
            .unwrap_or(text),
    )
}

fn traverse(nodes: &[Record<'_>], mut root: Use) -> Result<(Vec<Edge>, Vec<Use>)> {
    let mut seen = BTreeSet::new();
    let mut count = 0;
    let mut get = |u: Use, kind: &str| -> Result<&Record<'_>> {
        count += 1;
        let rec = &nodes[u.id];
        ensure!(
            rec.kind == kind && count <= MAX * 8,
            "non-solid or oversized incidence"
        );
        seen.insert(u.id);
        Ok(rec)
    };
    let one = |children: &[Use]| -> Result<Use> {
        let [u] = children else {
            bail!("expected one solid and shell")
        };
        Ok(*u)
    };
    if nodes[root.id].kind == "Co" {
        root = one(&get(root, "Co")?.children)?.at(root);
    }
    let shell = one(&get(root, "So")?.children)?.at(root);
    ensure!(!root.rev, "reversed solid");
    let mut ids = BTreeMap::new();
    let mut out = Vec::<Edge>::new();
    let mut faces = vec![];
    for f in &get(shell, "Sh")?.children {
        let f = f.at(shell);
        faces.push(f);
        let face = get(f, "Fa")?;
        for w in &face.children {
            let w = w.at(f);
            for u in &get(w, "Wi")?.children {
                let u = u.at(w);
                let edge = get(u, "Ed")?;
                let id = *ids.entry(u.key()).or_insert(out.len());
                if id == out.len() {
                    let [a, b] = [edge.children[0].at(u), edge.children[1].at(u)];
                    let mut point = |p: Use| -> Result<Point> {
                        let v = get(p, "Ve")?.placed(p);
                        Ok([v[1], v[2], v[3]])
                    };
                    out.push(Edge {
                        v: edge.placed(u),
                        ends: [point(a)?, point(b)?],
                        closed: a.key() == b.key(),
                        ordered: !edge.children[0].rev && edge.children[1].rev,
                        faces: vec![],
                    });
                }
                let faces = &mut out[id].faces;
                ensure!(faces.len() < 2, "non-manifold edge");
                faces.push(Face {
                    data: face.placed(f),
                    reversed: f.rev,
                    side: u.rev,
                });
            }
        }
    }
    ensure!(
        seen.len() == nodes.len() && out.iter().all(|e| e.faces.len() == 2),
        "incomplete incidence"
    );
    Ok((out, faces))
}

fn edges(bytes: &[u8]) -> Result<Vec<Edge>> {
    let (nodes, root) = decode(bytes)?;
    Ok(traverse(&nodes, root)?.0)
}

fn parallel_z(v: &[f64]) -> bool {
    same(v[4], 0.) && same(v[5], 0.) && same(v[6].abs(), 1.)
}
fn equal(x: &[f64], y: &[f64]) -> bool {
    x.len() == y.len() && x.iter().zip(y).all(|(&a, &b)| same(a, b))
}

impl Edge {
    // A unique projected circle must be a physical rim, with its own
    // ordered endpoints on a plane and the matching cylindrical wall.
    fn rim(&self, full: bool) -> Result<(bool, bool, f64, &[f64])> {
        let v = &self.v;
        ensure!(
            v.len() == 16 && parallel_z(v) && self.ordered && v[13] > 0.,
            "unsupported circular edge"
        );
        let sweep = v[15] - v[14];
        ensure!(
            sweep > 0.
                && sweep <= TAU + 1e-10
                && self.closed == same(sweep, TAU)
                && (!full || self.closed),
            "unexpected circular trim"
        );
        let (x, y) = (&v[7..10], &v[10..13]);
        ensure!(
            same(x[2], 0.)
                && same(y[2], 0.)
                && same(libm::hypot(x[0], x[1]), 1.)
                && same(libm::hypot(y[0], y[1]), 1.)
                && same(x[0] * y[0] + x[1] * y[1], 0.)
                && same(x[0] * y[1] - x[1] * y[0], v[6]),
            "invalid circular frame"
        );
        for (p, t) in self.ends.iter().zip(&v[14..]) {
            let (s, c) = libm::sincos(*t);
            ensure!(
                (0..3).all(|i| same(p[i], v[i + 1] + v[13] * (x[i] * c + y[i] * s))),
                "endpoint off trim"
            );
        }
        let (a, b) = (&self.faces[0], &self.faces[1]);
        let (plane, wall) = if a.data[0] == 1. { (a, b) } else { (b, a) };
        let p = &plane.data;
        let w = &wall.data;
        ensure!(
            plane.side != wall.side
                && p[0] == 1.
                && w[0] == 2.
                && parallel_z(p)
                && parallel_z(w)
                && same(p[3], v[3])
                && equal(&w[1..3], &v[1..3])
                && same(w[13], v[13]),
            "edge does not bound its cap and wall"
        );
        let normal = if plane.reversed { -p[6] } else { p[6] };
        Ok((plane.side, wall.reversed, normal, &w[4..13]))
    }
}

pub(super) fn validate_depth(
    old: &[u8],
    new: &[u8],
    pairs: &[(usize, usize)],
    delta_z: f64,
    radius: Option<(f64, f64)>,
) -> Result<()> {
    ensure!(
        (1..=256).contains(&pairs.len())
            && delta_z.is_finite()
            && delta_z.abs() < 1e6
            && (delta_z == 0. || !same(delta_z, 0.)),
        "invalid reference proof"
    );
    if let Some((x, y)) = radius {
        ensure!(
            delta_z == 0.
                && x > 0.
                && x < 1e6
                && y > 0.
                && y < 1e6
                && !same(x, y)
                && pairs.iter().all(|(a, b)| a == b),
            "unsupported radius change"
        );
    }
    let a = edges(old)?;
    let b = edges(new)?;
    ensure!(a.len() == b.len(), "edge inventory changed");
    let matches = |e: &Edge, f: &Edge| {
        let (x, y) = (&e.v, &f.v);
        x.len() == 16
            && y.len() == 16
            && equal(&x[1..3], &y[1..3])
            && equal(&x[4..13], &y[4..13])
            && equal(&x[14..], &y[14..])
            && same(x[3] + delta_z, y[3])
            && (same(x[13], y[13]) || radius.is_some_and(|(r, s)| same(x[13], r) && same(y[13], s)))
    };
    let mut resized = false;
    let mut selected = false;
    let mut src = BTreeSet::new();
    let mut dst = BTreeSet::new();
    for &(i, j) in pairs {
        ensure!(
            i > 0 && j > 0 && src.insert(i) && dst.insert(j),
            "duplicate or null edge selection"
        );
        let e = a.get(i - 1).context("unknown source edge")?;
        let f = b.get(j - 1).context("unknown target edge")?;
        ensure!(
            matches(e, f)
                && b.iter().filter(|q| matches(e, q)).count() == 1
                && a.iter().filter(|q| matches(q, f)).count() == 1,
            "ambiguous or stale Edge{i} to Edge{j}"
        );
        let x = e.rim(i != j)?;
        let y = f.rim(i != j)?;
        let dr = if same(e.v[13], f.v[13]) {
            0.
        } else {
            f.v[13] - e.v[13]
        };
        for ((before, after), angle) in e.ends.iter().zip(&f.ends).zip(&e.v[14..]) {
            let (s, c) = libm::sincos(*angle);
            let dz = [0., 0., delta_z];
            ensure!(
                (0..3).all(|k| same(
                    after[k],
                    before[k] + dr * (c * e.v[k + 7] + s * e.v[k + 10]) + dz[k]
                )),
                "changed ordered endpoint"
            );
        }
        ensure!(
            x.0 == y.0 && x.1 == y.1 && same(x.2, y.2) && equal(x.3, y.3),
            "changed rim incidence"
        );
        resized |= !same(e.v[13], f.v[13]);
        selected |= radius.is_some_and(|(r, _)| same(e.v[13], r));
    }
    ensure!(!selected || resized, "stale edited rim");
    Ok(())
}
