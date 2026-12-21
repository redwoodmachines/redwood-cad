//! A read-only check for STEP and STL exports sharing the SAME coordinate frame.
//! A coincident vertex never proves a closed body or identifies a feature.
//! The ordinary STEP reader remains authoritative for topology and measurements.
use crate::{mesh::stl_triangles, model::Point};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet, HashSet};

type Cell = [i64; 3];
fn grid(p: Point) -> Option<Cell> {
    p.iter()
        .all(|x| x.is_finite() && x.abs() <= 1e9)
        .then(|| p.map(|x| (x * 1000.).round() as i64))
}

pub struct MeshVertices {
    points: HashSet<Cell>,
    lo: Cell,
    hi: Cell,
    triangles: Vec<[Point; 3]>,
}
impl MeshVertices {
    /// Requires the same explicit millimeter convention as the STL reader.
    pub fn read(bytes: &[u8], surface: bool) -> Option<Self> {
        let mut set = Self {
            points: HashSet::new(),
            lo: [i64::MAX; 3],
            hi: [i64::MIN; 3],
            triangles: vec![],
        };
        for tri in stl_triangles(bytes).ok()? {
            if surface {
                set.triangles.push(tri);
            }
            for v in tri {
                let p = grid(v)?;
                if set.points.insert(p) {
                    for (i, x) in p.into_iter().enumerate() {
                        set.lo[i] = set.lo[i].min(x);
                        set.hi[i] = set.hi[i].max(x);
                    }
                }
            }
        }
        (!set.points.is_empty()).then_some(set)
    }
    fn close(&self, point: Cell) -> bool {
        if self.points.contains(&point) {
            return true;
        }
        let [x, y, z] = point;
        for i in x - 1..=x + 1 {
            for j in y - 1..=y + 1 {
                for k in z - 1..=z + 1 {
                    if self.points.contains(&[i, j, k]) {
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Support {
    pub coincident: usize,
    pub vertices: usize,
    pub on_surface: usize,
}

pub struct StepVertices(Vec<Cell>);
pub struct Placed {
    pub bounds: [Point; 2],
    pub to_root: Vec<crate::model::Placement>,
}
impl StepVertices {
    pub fn len(&self) -> usize {
        self.0.len()
    }
    /// Read a strict subset of Part 21 syntax. Reject multiple solids, unknown
    /// scales and dangling vertex references. A single root body accompanied by
    /// auxiliary placements must reproduce the decoder's placed vertex box.
    pub fn read(bytes: &[u8], placed: Option<&Placed>, surface: bool) -> Option<Self> {
        if bytes.len() > 32 * 1024 * 1024 {
            return None;
        }
        let mut data = false;
        let mut complete = false;
        let mut points = BTreeMap::new();
        let mut vertices = BTreeSet::new();
        let mut lengths = BTreeMap::new();
        let mut units = vec![];
        let mut solids = 0;
        let mut transformed = false;
        let mut seen = BTreeSet::new();
        let mut buf = Vec::new();
        let mut i = 0;
        while i < bytes.len() {
            let c = bytes[i];
            i += 1;
            match c {
                b'\'' => {
                    // Discard presentation names entirely. Delimiters, references
                    // and doubled quotes inside a label are never records.
                    loop {
                        i += bytes[i..].iter().position(|&b| b == b'\'')? + 1;
                        if bytes.get(i) != Some(&b'\'') {
                            break;
                        }
                        i += 1;
                    }
                    buf.push(b'@');
                }
                b'/' if bytes.get(i) == Some(&b'*') => {
                    i += 1;
                    i += bytes[i..].windows(2).position(|p| p == b"*/")? + 2;
                }
                b';' => {
                    let record = std::str::from_utf8(&buf).ok()?;
                    if record == "DATA" {
                        if data || complete {
                            return None;
                        }
                        data = true;
                    } else if data && record == "ENDSEC" {
                        data = false;
                        complete = true;
                    } else if data {
                        let (id, body) = record.split_once('=')?;
                        let id = reference(id)?;
                        if !seen.insert(id) {
                            return None;
                        }
                        if body.contains("MAPPED_ITEM(") {
                            return None;
                        }
                        if [
                            "NEXT_ASSEMBLY_USAGE_OCCURRENCE(",
                            "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(",
                            "ITEM_DEFINED_TRANSFORMATION(",
                        ]
                        .iter()
                        .any(|t| body.contains(t))
                        {
                            transformed = true;
                        }
                        if body.starts_with("MANIFOLD_SOLID_BREP(")
                            || (surface && body.starts_with("BREP_WITH_VOIDS("))
                        {
                            solids += 1;
                        }
                        if let Some(rest) = body.strip_prefix("VERTEX_POINT(") {
                            let (_, point) = rest.strip_suffix(')')?.split_once(',')?;
                            vertices.insert(reference(point)?);
                        }
                        if let Some(rest) = body.strip_prefix("CARTESIAN_POINT(")
                            && let Some((_, args)) = rest.strip_suffix("))")?.split_once(",(")
                        {
                            let mut xyz = args.split(',');
                            if let (Some(x), Some(y), Some(z), None) =
                                (xyz.next(), xyz.next(), xyz.next(), xyz.next())
                            {
                                points.insert(
                                    id,
                                    [x.parse::<f64>().ok()?, y.parse().ok()?, z.parse().ok()?],
                                );
                            }
                        }
                        if body.contains("LENGTH_UNIT()") {
                            let scale = if body.contains("SI_UNIT(.MILLI.,.METRE.)") {
                                1
                            } else if body.contains("SI_UNIT($,.METRE.)") {
                                1000
                            } else {
                                return None;
                            };
                            lengths.insert(id, scale);
                        }
                        if let Some((_, context)) =
                            body.split_once("GLOBAL_UNIT_ASSIGNED_CONTEXT((")
                        {
                            let (list, _) = context.split_once("))")?;
                            units.push(
                                list.split(',')
                                    .map(reference)
                                    .collect::<Option<Vec<u32>>>()?,
                            );
                        }
                    }
                    buf.clear();
                }
                _ if c.is_ascii_whitespace() => {}
                _ => buf.push(c.to_ascii_uppercase()),
            }
        }
        if !complete
            || data
            || solids != 1
            || units.is_empty()
            || (transformed && (!surface || placed.is_none()))
        {
            return None;
        }
        let mut scales = BTreeSet::new();
        for group in units {
            let mut defined = group.iter().filter_map(|id| lengths.get(id));
            scales.insert(*defined.next()?);
            if defined.next().is_some() {
                return None;
            }
        }
        if scales.len() != 1 {
            return None;
        }
        let scale = f64::from(*scales.first()?);
        let coords = vertices
            .iter()
            .map(|v| {
                let mut p = points.get(v)?.map(|x| x * scale);
                if transformed {
                    for m in &placed?.to_root {
                        p = m.map(|[x, y, z, t]| x * p[0] + y * p[1] + z * p[2] + t);
                    }
                }
                grid(p)
            })
            .collect::<Option<BTreeSet<_>>>()?;
        if transformed {
            let [min, max] = placed?.bounds;
            let (min, max) = (grid(min)?, grid(max)?);
            for axis in 0..3 {
                let dim = coords.iter().map(|p| p[axis]);
                if (dim.clone().min()? - min[axis]).abs() > 1 || (dim.max()? - max[axis]).abs() > 1
                {
                    return None;
                }
            }
        }
        (coords.len() >= 4).then(|| Self(coords.into_iter().collect()))
    }
    pub fn compare(&self, mesh: &MeshVertices) -> Option<Support> {
        // A vertex on a curve can be slightly beyond the tessellated extents.
        // A large displacement means there is no common frame for this check.
        if self
            .0
            .iter()
            .any(|p| (0..3).any(|i| p[i] < mesh.lo[i] - 200 || p[i] > mesh.hi[i] + 200))
        {
            return None;
        }
        let mut missing = Vec::new();
        for p in &self.0 {
            if !mesh.close(*p) {
                missing.push(p.map(|x| x as f64 / 1000.));
                if mesh.triangles.is_empty()
                    || self.0.len() < 24
                    || missing.len() > 128
                    || missing.len() * 2 > self.0.len()
                {
                    return None;
                }
            }
        }
        // In tessellated exports a seam can fall inside a triangle. Only use
        // this fallback after at least half of the actual vertices matched.
        if missing.len().saturating_mul(mesh.triangles.len()) > 8_000_000 {
            return None;
        }
        if !missing
            .iter()
            .all(|p| mesh.triangles.iter().any(|tri| near_triangle(*p, *tri)))
        {
            return None;
        }
        Some(Support {
            vertices: self.0.len(),
            coincident: self.0.len() - missing.len(),
            on_surface: missing.len(),
        })
    }
}
fn reference(raw: &str) -> Option<u32> {
    raw.strip_prefix('#')?.parse().ok()
}

impl StepVertices {
    /// A mesh can contain every vertex of a simpler part as well as the vertices
    /// of its drilled variant. A strict superset supplies additional witnesses.
    pub fn strict_subset_of(&self, other: &Self) -> bool {
        self.0.len() < other.0.len() && self.0.iter().all(|p| other.0.binary_search(p).is_ok())
    }
}

// Every remaining vertex must lie within 50 micrometers of a triangle. This
// directed containment check is only evidence for a pair of published files.
pub(crate) const SURFACE_TOLERANCE: f64 = 0.05;
pub(crate) fn near_triangle(p: Point, [a, b, c]: [Point; 3]) -> bool {
    const T: f64 = SURFACE_TOLERANCE;
    if (0..3).any(|i| p[i] < a[i].min(b[i]).min(c[i]) - T || p[i] > a[i].max(b[i]).max(c[i]) + T) {
        return false;
    }
    let sub = |u: Point, v: Point| -> Point { std::array::from_fn(|i| u[i] - v[i]) };
    let cross = |u: Point, v: Point| -> Point {
        std::array::from_fn(|i| u[(i + 1) % 3] * v[(i + 2) % 3] - u[(i + 2) % 3] * v[(i + 1) % 3])
    };
    let dot = |u: Point, v: Point| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let normal = cross(sub(b, a), sub(c, a));
    let norm2 = dot(normal, normal);
    let height = dot(normal, sub(p, a));
    if height * height > T * T * norm2 {
        return false;
    }
    let mut inside = norm2 > 0.;
    for (start, end) in [(a, b), (b, c), (c, a)] {
        let edge = sub(end, start);
        let delta = sub(p, start);
        if dot(normal, cross(edge, delta)) < 0. {
            inside = false;
        }
        let l2 = dot(edge, edge);
        let t = if l2 > 0. {
            (dot(edge, delta) / l2).clamp(0., 1.)
        } else {
            0.
        };
        let d = sub(delta, edge.map(|v| t * v));
        if dot(d, d) <= T * T {
            return true;
        }
    }
    inside
}
