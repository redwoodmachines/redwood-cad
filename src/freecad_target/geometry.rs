use super::Driver;
#[path = "nodes.rs"]
pub(super) mod nodes;
#[path = "profile.rs"]
mod profile;
#[path = "profile_fields.rs"]
pub(super) mod profile_fields;
#[path = "sweep_backend.rs"]
mod sweep_backend;
use crate::{
    digest, json,
    scad_source::{BoundCsg, Csg, Dim, Node},
};
use anyhow::{Context, Result, ensure};
pub(super) use profile_fields::Wire;
use std::collections::BTreeMap;
pub(crate) use sweep_backend::station_rings;

const MIN: f64 = 1.0e-7;

// Bound the sequential fuse chain for a single wide group. This choice
// depends only on the authored tree, never on current overlap or dimensions.
const MULTI_FUSE_MIN: usize = 16;

// FreeCAD placements carry a unit quaternion (x,y,z,w). OpenSCAD applies X,
// then Y, then Z. A child transform is expressed in its parent's frame.
pub type Rotation = [f64; 4];
const ID: Rotation = [0., 0., 0., 1.];
fn product([a, b, c, d]: Rotation, [e, f, g, h]: Rotation) -> Rotation {
    let mut q = [
        d * e + a * h + b * g - c * f,
        d * f + b * h + c * e - a * g,
        d * g + c * h + a * f - b * e,
        d * h - a * e - b * f - c * g,
    ];
    let norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    for v in &mut q {
        *v /= norm;
    }
    q
}
fn euler(degrees: &[Dim; 3]) -> Rotation {
    let mut q = ID;
    for (i, a) in degrees.iter().enumerate() {
        // These components enter both the saved placement and its driver
        // coefficients. A host-specific last bit changes the recipient bytes.
        let (s, c) = libm::sincos(a.value.to_radians() * 0.5);
        let mut axis = [0., 0., 0., c];
        axis[i] = s;
        q = product(axis, q);
    }
    q
}
pub(super) fn matrix([x, y, z, w]: Rotation) -> [[f64; 3]; 3] {
    [
        [
            1. - 2. * (y * y + z * z),
            2. * (x * y - w * z),
            2. * (x * z + w * y),
        ],
        [
            2. * (x * y + w * z),
            1. - 2. * (x * x + z * z),
            2. * (y * z - w * x),
        ],
        [
            2. * (x * z - w * y),
            2. * (y * z + w * x),
            1. - 2. * (x * x + y * y),
        ],
    ]
}

/// Linear terms preserve offsets of centered and rotated features when a
/// sheet driver changes. Angles remain fixed at the compiled revision.
#[derive(Clone, Default, PartialEq)]
pub struct Length {
    pub nominal: f64,
    pub constant: f64,
    pub terms: BTreeMap<String, f64>,
}
impl Length {
    fn add(&mut self, count: f64, length: &Self) {
        if count.abs() < 1e-14 {
            return;
        }
        self.nominal += length.nominal * count;
        self.constant += length.constant * count;
        for (key, coeff) in &length.terms {
            *self.terms.entry(key.clone()).or_default() += count * coeff;
        }
        self.terms.retain(|_, v| v.abs() >= 1e-14);
    }
    pub fn evaluate(&self, values: &BTreeMap<String, f64>) -> Result<f64> {
        let mut n = self.constant;
        for (key, scale) in &self.terms {
            n += values.get(key).context("missing sheet dimension")? * scale;
        }
        ensure!(
            n.is_finite() && n.abs() < 1e9,
            "non-finite or excessive length"
        );
        Ok(n)
    }
}
#[derive(Clone)]
pub struct Pose {
    pub translation: [Length; 3],
    pub rotation: Rotation,
}
impl Default for Pose {
    fn default() -> Self {
        Self {
            translation: Default::default(),
            rotation: ID,
        }
    }
}
impl Pose {
    fn advance(&mut self, axis: usize, distance: &Length, scale: f64) {
        for (p, row) in self.translation.iter_mut().zip(matrix(self.rotation)) {
            p.add(row[axis] * scale, distance);
        }
    }
}

#[derive(PartialEq)]
pub enum Field {
    Length(Length),
    Direction([f64; 3]),
    Wire(Box<Wire>),
    Polygon(usize),
    Bool(bool),
    Link(String),
    Links(Vec<String>),
}

pub struct Feature {
    pub kind: &'static str,
    pub name: String,
    pub pose: Pose,
    pub fields: Vec<(&'static str, Field)>,
}
impl Feature {
    pub fn lengths(&self) -> impl Iterator<Item = (&'static str, &Length)> {
        ["Placement.Base.x", "Placement.Base.y", "Placement.Base.z"]
            .into_iter()
            .zip(&self.pose.translation)
            .chain(self.fields.iter().filter_map(|(k, v)| {
                if let Field::Length(x) = v {
                    Some((*k, x))
                } else {
                    None
                }
            }))
    }
}

pub struct Plan<'a> {
    pub csg_sha256: String,
    pub uid: String,
    pub root: String,
    pub features: Vec<Feature>,
    pub drivers: BTreeMap<String, Driver>,
    bindings: Option<&'a BoundCsg>,
}
impl<'a> Plan<'a> {
    pub fn lower(csg: &Csg) -> Result<Self> {
        Self::build(csg, None)
    }
    pub fn lower_bound(bindings: &'a BoundCsg) -> Result<Self> {
        Self::build(&bindings.csg, Some(bindings))
    }
    fn build(csg: &Csg, bindings: Option<&'a BoundCsg>) -> Result<Self> {
        ensure!(
            csg.source_sha256.len() == 64
                && csg.source_sha256.bytes().all(|x| x.is_ascii_hexdigit()),
            "missing source revision"
        );
        let mut out = Self {
            csg_sha256: String::new(),
            uid: String::new(),
            root: String::new(),
            features: vec![],
            drivers: BTreeMap::new(),
            bindings,
        };
        out.root = out.node(&csg.root, Pose::default(), 0)?;
        for f in &out.features {
            for (_, field) in &f.fields {
                if let Field::Wire(w) = field {
                    for k in w.names() {
                        out.drivers
                            .get_mut(k)
                            .context("missing profile dimension")?
                            .consumers
                            .push(format!("{}.Nodes", f.name));
                    }
                }
            }
            for (field, v) in f.lengths() {
                ensure!(
                    v.nominal.is_finite() && v.nominal.abs() < 1e9,
                    "invalid native coordinate"
                );
                for term in v.terms.keys() {
                    out.drivers
                        .get_mut(term)
                        .context("missing dimension row")?
                        .consumers
                        .push(format!("{}.{field}", f.name));
                }
            }
        }
        out.drivers.retain(|_, v| !v.consumers.is_empty());
        for (i, driver) in out.drivers.values_mut().enumerate() {
            driver.alias = format!("rw_dim_{:04}", i + 1);
            driver.address = format!("B{}", i + 1);
        }
        out.csg_sha256 = match bindings {
            Some(bound) if !bound.formulas.is_empty() => digest(&json(bound)?),
            _ => digest(&json(csg)?),
        };
        out.uid = Self::document_uid(&out.csg_sha256);
        Ok(out)
    }
    fn document_uid(s: &str) -> String {
        format!(
            "{}-{}-8{}-a{}-{}",
            &s[..8],
            &s[8..12],
            &s[13..16],
            &s[17..20],
            &s[20..32]
        )
    }
    /// Bind one native document to one publication. The same geometry digest
    /// remains usable for comparisons across independent projects.
    pub fn scoped(mut self, revision: &str) -> Result<Self> {
        ensure!(
            revision.len() == 64 && revision.bytes().all(|c| c.is_ascii_hexdigit()),
            "expected a SHA-256 publication revision"
        );
        let identity = format!(
            "redwood/freecad-publication/v1\0{}\0{}",
            revision.to_ascii_lowercase(),
            self.csg_sha256
        );
        self.uid = Self::document_uid(&digest(identity.as_bytes()));
        Ok(self)
    }

    fn register(&mut self, k: &str, value_mm: f64) -> Result<()> {
        ensure!(
            !k.trim().is_empty() && k.len() <= 512 && !k.chars().any(char::is_control),
            "invalid binding name"
        );
        ensure!(
            value_mm.is_finite() && value_mm.abs() < 1e8,
            "invalid driver {k}"
        );
        if let Some(bindings) = self.bindings {
            ensure!(
                bindings.inputs.get(k) == Some(&value_mm),
                "mismatched input {k}"
            );
        }
        let row = self.drivers.entry(k.to_owned()).or_insert_with(|| Driver {
            alias: String::new(),
            address: String::new(),
            value_mm,
            consumers: vec![],
        });
        ensure!(
            row.value_mm == value_mm,
            "source binding has inconsistent values for {k}"
        );
        ensure!(self.drivers.len() <= 8192, "too many native drivers");
        Ok(())
    }
    fn length(&mut self, v: &Dim) -> Result<Length> {
        self.dimension(v, false)
    }
    fn radius(&mut self, v: &Dim) -> Result<Length> {
        self.dimension(v, true)
    }
    fn dimension(&mut self, v: &Dim, radius: bool) -> Result<Length> {
        ensure!(
            v.value.is_finite() && v.value.abs() < 1e8,
            "invalid source dimension"
        );
        let mut dim = Length {
            nominal: v.value,
            constant: v.value,
            terms: BTreeMap::new(),
        };
        if let Some(raw) = &v.binding {
            if let Some(key) = raw.strip_prefix("expr:") {
                let graph = self
                    .bindings
                    .context("a derived input requires its formula table")?;
                let formula = graph
                    .formulas
                    .get(key)
                    .context("missing affine expression")?;
                ensure!(
                    !formula.terms.is_empty()
                        && formula.terms.len() <= 128
                        && formula.constant.is_finite(),
                    "invalid affine expression"
                );
                dim.constant = formula.constant;
                for (name, &coeff) in &formula.terms {
                    ensure!(
                        coeff.is_finite() && coeff != 0.,
                        "invalid affine coefficient"
                    );
                    let input = *graph.inputs.get(name).context("missing affine input")?;
                    self.register(name, input)?;
                    dim.terms.insert(name.clone(), coeff);
                }
                let evaluated = dim.evaluate(&graph.inputs)?;
                ensure!(
                    (evaluated - v.value).abs() <= 1e-10 * v.value.abs().max(1.),
                    "stale affine expression for {key}"
                );
                return Ok(dim);
            }
            let (k, scale) = match raw.strip_prefix("diameter:") {
                Some(key) => {
                    ensure!(radius, "diameter only drives a radius");
                    (key, 0.5)
                }
                None => (raw.as_str(), 1.),
            };
            self.register(k, v.value / scale)?;
            dim.terms.insert(k.to_owned(), scale);
            dim.constant = 0.;
        }
        Ok(dim)
    }

    fn feature(
        &mut self,
        kind: &'static str,
        pose: Pose,
        fields: Vec<(&'static str, Field)>,
    ) -> Result<String> {
        ensure!(self.features.len() < 4096, "too many native features");
        let name = format!(
            "Rw{}{:04}",
            kind.strip_prefix("Part::")
                .context("expected Part feature")?,
            self.features.len() + 1
        );
        self.features.push(Feature {
            kind,
            name: name.clone(),
            pose,
            fields,
        });
        Ok(name)
    }
    fn boolean(&mut self, kind: &'static str, left: String, right: String) -> Result<String> {
        self.feature(
            kind,
            Pose::default(),
            vec![
                ("Base", Field::Link(left)),
                ("Tool", Field::Link(right)),
                ("Refine", Field::Bool(false)),
            ],
        )
    }
    fn section(&mut self, r: &Dim, facets: usize, pose: Pose) -> Result<String> {
        if r.value == 0. {
            return self.feature("Part::Vertex", pose, vec![]);
        }
        ensure!(r.value > MIN, "degenerate loft section");
        let radius = self.radius(r)?;
        self.feature(
            "Part::RegularPolygon",
            pose,
            vec![
                ("Polygon", Field::Polygon(facets)),
                ("Circumradius", Field::Length(radius)),
            ],
        )
    }

    fn node(&mut self, n: &Node, mut pose: Pose, depth: usize) -> Result<String> {
        ensure!(depth < 96, "CSG nesting exceeds target budget");
        match n {
            Node::Sweep(s) => self.sweep_feature(s, pose),
            Node::Translate { offset, child } => {
                for (axis, v) in offset.iter().enumerate() {
                    pose.advance(axis, &self.length(v)?, 1.);
                }
                self.node(child, pose, depth + 1)
            }
            Node::Rotate { degrees, child } => {
                ensure!(
                    degrees
                        .iter()
                        .all(|a| a.value.is_finite() && a.value.abs() < 1e9),
                    "invalid rotation"
                );
                pose.rotation = product(pose.rotation, euler(degrees));
                self.node(child, pose, depth + 1)
            }
            Node::Cube { size, center } => {
                let mut fields = vec![];
                for (axis, (v, name)) in size.iter().zip(["Length", "Width", "Height"]).enumerate()
                {
                    ensure!(v.value > MIN, "nonpositive box length");
                    let amount = self.length(v)?;
                    if *center {
                        pose.advance(axis, &amount, -0.5);
                    }
                    fields.push((name, Field::Length(amount)));
                }
                self.feature("Part::Box", pose, fields)
            }
            Node::AnalyticCylinder {
                height,
                radius,
                center,
            } => {
                ensure!(
                    height.value > MIN && radius.value > MIN,
                    "invalid analytic cylinder"
                );
                let h = self.length(height)?;
                let r = self.radius(radius)?;
                if *center {
                    pose.advance(2, &h, -0.5);
                }
                self.feature(
                    "Part::Cylinder",
                    pose,
                    vec![("Radius", Field::Length(r)), ("Height", Field::Length(h))],
                )
            }
            Node::AnalyticFrustum {
                height,
                bottom_radius,
                top_radius,
                center,
            } => {
                Node::check_frustum(height, bottom_radius, top_radius)?;
                let h = self.length(height)?;
                let r1 = self.radius(bottom_radius)?;
                let r2 = self.radius(top_radius)?;
                if *center {
                    pose.advance(2, &h, -0.5);
                }
                self.feature(
                    "Part::Cone",
                    pose,
                    vec![
                        ("Radius1", Field::Length(r1)),
                        ("Radius2", Field::Length(r2)),
                        ("Height", Field::Length(h)),
                    ],
                )
            }
            Node::Cylinder {
                height,
                bottom_radius,
                top_radius,
                center,
                facets,
            } => {
                ensure!(
                    (3..=4096).contains(facets),
                    "unsupported cylinder facet count"
                );
                ensure!(
                    height.value > MIN && (bottom_radius.value > MIN || top_radius.value > MIN),
                    "invalid polygonal cylinder"
                );
                let h = self.length(height)?;
                if *center {
                    pose.advance(2, &h, -0.5);
                }
                // Equal radii with independent source drivers must stay independent.
                if bottom_radius == top_radius {
                    let radius = self.radius(bottom_radius)?;
                    self.feature(
                        "Part::Prism",
                        pose,
                        vec![
                            ("Polygon", Field::Polygon(*facets)),
                            ("Circumradius", Field::Length(radius)),
                            ("Height", Field::Length(h)),
                        ],
                    )
                } else {
                    let base = self.section(bottom_radius, *facets, pose.clone())?;
                    pose.advance(2, &h, 1.);
                    let top = self.section(top_radius, *facets, pose)?;
                    self.feature(
                        "Part::Loft",
                        Pose::default(),
                        vec![
                            ("Sections", Field::Links(vec![base, top])),
                            ("Solid", Field::Bool(true)),
                            ("Ruled", Field::Bool(true)),
                            ("Closed", Field::Bool(false)),
                        ],
                    )
                }
            }
            Node::Union(parts) if parts.len() >= MULTI_FUSE_MIN => {
                // MultiFuse keeps the ordered operand links and performs a real
                // union on recompute, even if a later edit joins separated parts.
                let shapes = parts
                    .iter()
                    .map(|p| self.node(p, pose.clone(), depth + 1))
                    .collect::<Result<Vec<_>>>()?;
                self.feature(
                    "Part::MultiFuse",
                    Pose::default(),
                    vec![
                        ("Shapes", Field::Links(shapes)),
                        ("Refine", Field::Bool(false)),
                    ],
                )
            }
            Node::Union(parts) | Node::Intersection(parts) => {
                let op = if matches!(n, Node::Union(_)) {
                    "Part::Fuse"
                } else {
                    "Part::Common"
                };
                let (first, rest) = parts.split_first().context("empty boolean")?;
                let mut shape = self.node(first, pose.clone(), depth + 1)?;
                for p in rest {
                    let next = self.node(p, pose.clone(), depth + 1)?;
                    shape = self.boolean(op, shape, next)?;
                }
                Ok(shape)
            }
            Node::Difference { base, tools } => {
                let mut result = self.node(base, pose.clone(), depth + 1)?;
                for tool in tools {
                    let right = self.node(tool, pose.clone(), depth + 1)?;
                    result = self.boolean("Part::Cut", result, right)?;
                }
                Ok(result)
            }
        }
    }
}
