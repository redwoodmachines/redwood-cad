//! Analytic XY profiles preserve curves in millimetres and radians. The only
//! live driver of a frozen profile is the extrusion length. Native constraints
//! remain in the source document. Only the OpenSCAD projection uses chords.
pub(super) mod cache;
mod layer;
mod linked;
mod topology;
pub(crate) use layer::{compile_layer, edit_layer, layer_program};
pub(crate) use linked::{validate, verify_sheet};

use super::{
    ir::{Pad, Program, Quantity, Rule},
    pad::{attr, only, value},
};
use crate::model::Shape;
use anyhow::{Context, Result, bail, ensure};
use roxmltree::Node;
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    f64::consts::{FRAC_PI_2, PI, TAU},
    fmt::Write,
};

pub type Point = [f64; 2];
const JOIN: f64 = 1e-7;
const MIN: f64 = 1e-6;
const MAX: f64 = 1e6;

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Curve {
    Line {
        start: Point,
        end: Point,
    },
    Arc {
        center: Point,
        radius: f64,
        start_rad: f64,
        sweep_rad: f64,
    },
    Circle {
        center: Point,
        radius: f64,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    pub outer: Vec<Curve>,
    pub holes: Vec<Vec<Curve>>,
}

#[derive(Clone, Copy, Debug)]
pub struct Metrics {
    pub area_mm2: f64,
    pub perimeter_mm: f64,
    pub bounds_mm: [Point; 2],
    pub centroid_mm: Point,
    pub segments: usize,
}

fn distance(a: Point, b: Point) -> f64 {
    libm::hypot(a[0] - b[0], a[1] - b[1])
}
fn polar([x, y]: Point, r: f64, t: f64) -> Point {
    [x + r * libm::cos(t), y + r * libm::sin(t)]
}
fn check_point(p: Point) -> Result<()> {
    ensure!(
        p.iter().all(|v| v.abs() < MAX),
        "invalid sketch coordinates"
    );
    Ok(())
}
impl Curve {
    pub fn start(&self) -> Point {
        match *self {
            Self::Line { start, .. } => start,
            Self::Arc {
                center,
                radius,
                start_rad,
                ..
            } => polar(center, radius, start_rad),
            Self::Circle { center, radius } => polar(center, radius, 0.),
        }
    }
    pub fn end(&self) -> Point {
        match *self {
            Self::Line { end, .. } => end,
            Self::Arc {
                center,
                radius,
                start_rad,
                sweep_rad,
            } => polar(center, radius, start_rad + sweep_rad),
            Self::Circle { .. } => self.start(),
        }
    }
    fn reversed(self) -> Self {
        match self {
            Self::Line { start, end } => Self::Line {
                start: end,
                end: start,
            },
            Self::Arc {
                center,
                radius,
                start_rad,
                sweep_rad,
            } => Self::Arc {
                center,
                radius,
                start_rad: start_rad + sweep_rad,
                sweep_rad: -sweep_rad,
            },
            Self::Circle { .. } => self,
        }
    }
    fn validate(self) -> Result<()> {
        check_point(self.start())?;
        check_point(self.end())?;
        if let Self::Arc { center, radius, .. } | Self::Circle { center, radius } = self {
            check_point(center)?;
            ensure!((MIN..MAX).contains(&radius), "invalid sketch radius");
        }
        if let Self::Arc {
            start_rad,
            sweep_rad,
            ..
        } = self
        {
            ensure!(
                start_rad.abs() <= 16. * TAU && sweep_rad.abs() > 0. && sweep_rad.abs() < TAU,
                "invalid arc angles"
            );
        }
        ensure!(
            matches!(self, Self::Circle { .. }) || distance(self.start(), self.end()) >= MIN,
            "degenerate sketch segment"
        );
        Ok(())
    }
    /// Counterclockwise positive. First moments integrate x² dy / 2 and
    /// -y² dx / 2, hence curved regions need no tessellation for measurement.
    fn integral(self) -> (f64, Point, f64) {
        match self {
            Self::Circle {
                center: [x, y],
                radius: r,
            } => {
                let area = PI * r * r;
                (area, [area * x, area * y], TAU * r)
            }
            Self::Line {
                start: [x, y],
                end: [u, v],
            } => (
                (x * v - y * u) / 2.,
                [
                    (v - y) * (x * x + x * u + u * u) / 6.,
                    (x - u) * (y * y + y * v + v * v) / 6.,
                ],
                libm::hypot(x - u, y - v),
            ),
            Self::Arc {
                center: [x, y],
                radius: r,
                start_rad: t,
                sweep_rad: d,
            } => {
                let (s, c) = libm::sincos(t);
                let (v, u) = libm::sincos(t + d);
                let q = v * u - s * c;
                let area = (r * x * (v - s) + r * y * (c - u) + r * r * d) / 2.;
                let mx = r
                    * (x * x * (v - s)
                        + x * r * (d + q)
                        + r * r * (v - s - (v.powi(3) - s.powi(3)) / 3.))
                    / 2.;
                let my = r
                    * (y * y * (c - u)
                        + y * r * (d - q)
                        + r * r * (c - u - (c.powi(3) - u.powi(3)) / 3.))
                    / 2.;
                (area, [mx, my], d.abs() * r)
            }
        }
    }
    fn extend(self, bounds: &mut [Point; 2]) {
        let mut add = |p: Point| {
            for (i, x) in p.iter().enumerate() {
                bounds[0][i] = bounds[0][i].min(*x);
                bounds[1][i] = bounds[1][i].max(*x);
            }
        };
        add(self.start());
        add(self.end());
        for i in 0..4 {
            let angle = i as f64 * FRAC_PI_2;
            match self {
                Self::Circle { center, radius } => add(polar(center, radius, angle)),
                Self::Arc {
                    center,
                    radius,
                    start_rad,
                    sweep_rad,
                } if ((angle - start_rad) * sweep_rad.signum()).rem_euclid(TAU)
                    <= sweep_rad.abs() =>
                {
                    add(polar(center, radius, angle))
                }
                _ => {}
            }
        }
    }
    /// Sample a closed path by concatenating segments without each final point.
    pub fn points(&self) -> Vec<Point> {
        let (origin, r, t, d) = match *self {
            Self::Line { start, .. } => return vec![start],
            Self::Circle { center, radius } => (center, radius, 0., TAU),
            Self::Arc {
                center,
                radius,
                start_rad,
                sweep_rad,
            } => (center, radius, start_rad, sweep_rad),
        };
        let count = divisions(r, d);
        (0..count)
            .map(|i| polar(origin, r, t + d * i as f64 / count as f64))
            .collect()
    }
}
fn divisions(radius: f64, sweep: f64) -> usize {
    // Sagitta below 0.0005 mm for supported radii subject to a size cap.
    let delta = (2. * libm::acos(1. - (0.0005 / radius).min(0.5))).min(TAU / 256.);
    ((sweep.abs() / delta).ceil() as usize).clamp(2, 4096)
}
fn integral(ring: &[Curve]) -> (f64, Point, f64) {
    let (mut a, mut m, mut l) = (0., [0.; 2], 0.);
    for edge in ring {
        let (area, moment, length) = edge.integral();
        a += area;
        for i in 0..2 {
            m[i] += moment[i];
        }
        l += length;
    }
    (a.abs(), m.map(|v| v * a.signum()), l)
}

impl Profile {
    pub fn check(&self) -> Result<Metrics> {
        let mut rings = std::iter::once(&self.outer).chain(&self.holes);
        let segments = rings.clone().map(Vec::len).sum::<usize>();
        ensure!(
            (1..=512).contains(&segments) && self.holes.len() < 512,
            "invalid profile size"
        );
        for ring in rings.by_ref() {
            ensure!(
                !ring.is_empty() && integral(ring).0 > MIN * MIN,
                "empty profile boundary"
            );
            for c in ring {
                c.validate()?;
            }
        }
        topology::validate(self)?;
        let (mut area, mut m, mut perimeter) = integral(&self.outer);
        for hole in &self.holes {
            let (a, hm, p) = integral(hole);
            area -= a;
            m[0] -= hm[0];
            m[1] -= hm[1];
            perimeter += p;
        }
        ensure!(
            area > MIN * MIN && area.is_finite() && perimeter.is_finite(),
            "empty section"
        );
        let mut bounds = [[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]];
        for &c in &self.outer {
            c.extend(&mut bounds);
        }
        let centroid = m.map(|v| v / area);
        check_point(centroid)?;
        Ok(Metrics {
            area_mm2: area,
            perimeter_mm: perimeter,
            bounds_mm: bounds,
            centroid_mm: centroid,
            segments,
        })
    }
    /// Stitch by endpoint connectivity, independent of XML order or direction.
    pub(super) fn assemble(mut edges: Vec<Curve>) -> Result<Self> {
        ensure!(
            (1..=512).contains(&edges.len()),
            "no supported closed section"
        );
        let mut rings = vec![];
        while let Some(first) = edges.pop() {
            let start = first.start();
            let mut end = first.end();
            let mut chain = vec![first];
            while distance(end, start) > JOIN {
                let mut neighbors = edges.iter().enumerate().filter(|(_, e)| {
                    !matches!(e, Curve::Circle { .. })
                        && (distance(end, e.start()) <= JOIN || distance(end, e.end()) <= JOIN)
                });
                let (i, _) = neighbors.next().context("sketch is not closed")?;
                ensure!(neighbors.next().is_none(), "branching sketch boundary");
                let e = edges.remove(i);
                let oriented = if distance(end, e.start()) <= JOIN {
                    e
                } else {
                    e.reversed()
                };
                end = oriented.end();
                chain.push(oriented);
            }
            rings.push(chain);
        }
        let outer = rings
            .iter()
            .enumerate()
            .max_by(|a, b| integral(a.1).0.total_cmp(&integral(b.1).0))
            .unwrap()
            .0;
        Ok(Self {
            outer: rings.remove(outer),
            holes: rings,
        })
    }
    /// The exact analytic model remains in program.json. Only the emission of
    /// circular arcs to OpenSCAD polygons introduces chordal approximation.
    pub(crate) fn openscad(&self, key: &str) -> String {
        let mut out = format!(
            "module rw_part() {{\n  linear_extrude(height = rw_{key})\n    difference() {{\n"
        );
        for ring in std::iter::once(&self.outer).chain(&self.holes) {
            if let [
                Curve::Circle {
                    center: [x, y],
                    radius: r,
                },
            ] = ring.as_slice()
            {
                writeln!(
                    out,
                    "      translate([{x},{y}]) circle(r = {r}, $fn = {});",
                    divisions(*r, TAU)
                )
                .unwrap();
            } else {
                out.push_str("      polygon(points = [");
                for (i, [x, y]) in ring.iter().flat_map(Curve::points).enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    // Host math libraries can disagree in the final bits of sin
                    // and cos. Keep protected text stable well below JOIN, even
                    // when a computed coordinate straddles signed zero.
                    let normalize = |v: f64| if v.abs() < 0.5e-9 { 0. } else { v };
                    write!(out, "[{:.9},{:.9}]", normalize(x), normalize(y)).unwrap();
                }
                out.push_str("]);\n");
            }
        }
        out.push_str("    }\n}\n");
        out
    }
}

fn active(g: Node<'_, '_>) -> Result<bool> {
    let construction_tags = g
        .children()
        .filter(|n| n.has_tag_name("Construction"))
        .count();
    let extensions = g
        .children()
        .filter(|n| n.has_tag_name("GeoExtensions"))
        .count();
    ensure!(
        construction_tags <= 1 && extensions <= 1 && construction_tags + extensions > 0,
        "unrecognized construction flags"
    );
    let original = if construction_tags == 1 {
        match attr(only(g, "Construction")?, "value")? {
            "0" => Some(true),
            "1" => Some(false),
            _ => bail!("unexpected construction flag"),
        }
    } else {
        None
    };
    if extensions == 0 {
        return original.context("missing construction flag");
    }
    let ext = only(g, "GeoExtension")?;
    ensure!(
        attr(ext, "type")? == "Sketcher::SketchGeometryExtension"
            && attr(ext, "internalGeometryType")? == "0"
            && attr(only(g, "GeoExtensions")?, "count")? == "1"
            && g.attribute("id") == ext.attribute("id"),
        "unexpected geometry extension"
    );
    let flags = u32::from_str_radix(attr(ext, "geometryModeFlags")?, 2)?;
    ensure!(flags == 0 || flags == 2, "unsupported sketch flags");
    // Newer FreeCAD versions save both encodings after migration.
    ensure!(
        original.is_none_or(|active| active == (flags == 0)),
        "contradictory construction flags"
    );
    Ok(flags == 0)
}

/// Modern sketches store their internal X and Y construction axes in a
/// second geometry list. Reject actual external references, including ones
/// disguised by a construction flag.
fn axes(list: Node<'_, '_>) -> Result<()> {
    let axes: Vec<_> = list.children().filter(Node::is_element).collect();
    ensure!(
        attr(list, "count")? == "2" && axes.len() == 2,
        "unsupported external geometry"
    );
    for (g, (id, x, y)) in axes.into_iter().zip([("-1", 1., 0.), ("-2", 0., 1.)]) {
        let extensions = only(g, "GeoExtensions")?;
        let entries: Vec<_> = extensions.children().filter(Node::is_element).collect();
        ensure!(
            g.has_tag_name("Geometry")
                && attr(g, "type")? == "Part::GeomLineSegment"
                && attr(g, "id")? == id
                && attr(only(g, "Construction")?, "value")? == "1"
                && attr(extensions, "count")? == "2"
                && entries.len() == 2
                && entries.iter().all(|n| n.has_tag_name("GeoExtension"))
                && attr(entries[0], "type")? == "Sketcher::SketchGeometryExtension"
                && attr(entries[0], "id")? == id
                && attr(entries[0], "internalGeometryType")? == "0"
                && u32::from_str_radix(attr(entries[0], "geometryModeFlags")?, 2)? == 2
                && attr(entries[1], "type")? == "Sketcher::ExternalGeometryExtension"
                && attr(entries[1], "Ref")?.is_empty()
                && attr(entries[1], "Flags")? == "0",
            "unsupported external geometry"
        );
        let line = only(g, "LineSegment")?;
        for (key, expected) in [
            ("StartX", 0.),
            ("StartY", 0.),
            ("StartZ", 0.),
            ("EndX", x),
            ("EndY", y),
            ("EndZ", 0.),
        ] {
            ensure!(value(line, key)? == expected, "unexpected sketch axis");
        }
    }
    Ok(())
}

fn boundary<'a, 'b>(s: Node<'a, 'b>) -> Result<Node<'a, 'b>> {
    let mut profile = None;
    let mut external = false;
    for list in s.descendants().filter(|n| n.has_tag_name("GeometryList")) {
        let prop = list.parent().context("orphaned sketch geometry")?;
        ensure!(
            prop.has_tag_name("Property") && attr(prop, "type")? == "Part::PropertyGeometryList",
            "unknown geometry owner"
        );
        match attr(prop, "name")? {
            "Geometry" if profile.is_none() => profile = Some(list),
            "ExternalGeo" if !external => {
                axes(list)?;
                external = true;
            }
            _ => bail!("unexpected or duplicate sketch geometry"),
        }
    }
    profile.context("missing sketch geometry")
}
pub(super) fn geometry(g: Node<'_, '_>) -> Result<Option<Curve>> {
    if !active(g)? {
        return Ok(None);
    }
    curve(g)
}

/// In a sketch program construction geometry participates in constraints
/// even when it contributes no material to a closed cross-section.
pub(super) fn sketch_curve(g: Node<'_, '_>) -> Result<(bool, Curve)> {
    Ok((
        !active(g)?,
        curve(g)?.context("unsupported point in a prismatic sketch")?,
    ))
}

fn curve(g: Node<'_, '_>) -> Result<Option<Curve>> {
    let kind = attr(g, "type")?;
    let curve = match kind {
        "Part::GeomPoint" => return Ok(None),
        "Part::GeomLineSegment" => {
            let line = only(g, "LineSegment")?;
            ensure!(
                value(line, "StartZ")? == 0. && value(line, "EndZ")? == 0.,
                "non-planar segment"
            );
            Curve::Line {
                start: [value(line, "StartX")?, value(line, "StartY")?],
                end: [value(line, "EndX")?, value(line, "EndY")?],
            }
        }
        "Part::GeomCircle" | "Part::GeomArcOfCircle" => {
            let circle = kind == "Part::GeomCircle";
            let c = only(g, if circle { "Circle" } else { "ArcOfCircle" })?;
            ensure!(
                value(c, "CenterZ")? == 0.
                    && value(c, "NormalX")? == 0.
                    && value(c, "NormalY")? == 0.
                    && value(c, "NormalZ")? == 1.
                    && c.attribute("AngleXU").unwrap_or("0").parse::<f64>()? == 0.,
                "unsupported sketch plane"
            );
            let center = [value(c, "CenterX")?, value(c, "CenterY")?];
            let radius = value(c, "Radius")?;
            if circle {
                Curve::Circle { center, radius }
            } else {
                let start_rad = value(c, "StartAngle")?;
                let sweep_rad = value(c, "EndAngle")? - start_rad;
                ensure!(sweep_rad > 0., "unsupported native arc direction");
                Curve::Arc {
                    center,
                    radius,
                    start_rad,
                    sweep_rad,
                }
            }
        }
        _ => bail!("unsupported sketch geometry {kind}"),
    };
    curve.validate()?;
    Ok(Some(curve))
}

pub(crate) fn lift(
    id: &str,
    s: Node<'_, '_>,
    pad: &str,
    key: &str,
    length: f64,
) -> Result<Program> {
    let sketch = attr(s, "name")?;
    let list = boundary(s)?;
    let total = attr(list, "count")?.parse::<usize>()?;
    ensure!(
        total <= 4096 && total == list.children().filter(Node::is_element).count(),
        "invalid sketch size"
    );
    let mut curves = vec![];
    for g in list.children().filter(Node::is_element) {
        ensure!(g.has_tag_name("Geometry"), "unexpected geometry tag");
        if let Some(c) = geometry(g)? {
            curves.push(c);
        }
    }
    let program = Program {
        id: id.into(),
        rules: BTreeMap::from([(key.into(), Rule::Input(Quantity::Mm(length)))]),
        solid: Some(Pad {
            sketch: sketch.into(),
            pad: pad.into(),
            length: key.into(),
            inner: String::new(),
            outer: String::new(),
            profile: Some(Profile::assemble(curves)?),
        }),
    };
    program.check()?;
    Ok(program)
}

pub(crate) fn verify_shape(m: Metrics, height: f64, shape: &Shape) -> Result<()> {
    let expected_volume = m.area_mm2 * height;
    let expected_area = 2. * m.area_mm2 + m.perimeter_mm * height;
    let near = |x: f64, y: f64| (x - y).abs() <= 1e-6f64.max(y.abs() * 1e-8);
    ensure!(
        shape.volume_issue.is_none()
            && shape.faces == Some(m.segments + 2)
            && near(
                shape.area_mm2.context("missing profile area")?,
                expected_area
            )
            && near(
                shape.volume_mm3.context("missing profile volume")?,
                expected_volume
            ),
        "profile and stored area, volume or faces disagree"
    );
    let [[x0, y0], [x1, y1]] = m.bounds_mm;
    let expected = [[x0, y0, 0.], [x1, y1, height]];
    let bounds = shape.bounds_mm.context("missing profile bounds")?;
    ensure!(
        bounds
            .iter()
            .flatten()
            .zip(expected.iter().flatten())
            .all(|(a, b)| (*a - *b).abs() <= 1e-6),
        "profile bounds disagree"
    );
    let [x, y] = m.centroid_mm;
    let center = shape.centroid_mm.context("missing profile centroid")?;
    ensure!(
        center
            .into_iter()
            .zip([x, y, height / 2.])
            .all(|(a, b)| (a - b).abs() <= 1e-6),
        "profile centroid mismatch"
    );
    Ok(())
}
