//! Regenerate one checked OpenSCAD program from the common solid tree.
//! Emitted variables are the only edit surface. All other text is derived
//! from the bound model. No native source or user program is executed.
use crate::{
    digest,
    scad_source::{self, BoundCsg, Csg, Dim, Node, Sweep},
};
use anyhow::{Context, Result, ensure};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};

/// The maximum radial deficit is r * (1 - cos(pi / 256)). Native polygon
/// cylinders instead retain the exact facet count, including tapered ends.
pub const CIRCLE_CHORDS: usize = 256;
/// Increase resolution for bevels. A single chord count for the entire
/// analytic tree prevents gaps where a cone and cylinder meet.
pub const FRUSTUM_CHORDS: usize = 960;
const MAX_BYTES: usize = 8 * 1024 * 1024;

fn has_frustum(node: &Node, depth: usize, budget: &mut usize) -> bool {
    // Oversized trees are rejected by Writer::node.
    if *budget == 0 || depth > 48 {
        return false;
    }
    *budget -= 1;
    let mut find = |child: &Node| has_frustum(child, depth + 1, budget);
    match node {
        Node::AnalyticFrustum { .. } => true,
        Node::Translate { child, .. } | Node::Rotate { child, .. } => find(child),
        Node::Union(parts) | Node::Intersection(parts) => parts.iter().any(find),
        Node::Difference { base, tools } => find(base) || tools.iter().any(find),
        _ => false,
    }
}

pub fn openscad(csg: &Csg) -> Result<String> {
    Ok(Template::lower(csg, None)?.text)
}

pub fn openscad_bound(bound: &BoundCsg) -> Result<String> {
    Ok(Template::lower(&bound.csg, Some(bound))?.text)
}

/// Recover changed values in the original input units, including diameters.
/// This checks a generated file against its original revision, never a
/// caller-supplied program against a list of loosely matched variable names.
pub fn edits(csg: &Csg, text: &str) -> Result<BTreeMap<String, f64>> {
    Template::lower(csg, None)?.read(text)
}

pub fn edits_bound(bound: &BoundCsg, text: &str) -> Result<BTreeMap<String, f64>> {
    Template::lower(&bound.csg, Some(bound))?.read(text)
}

struct Template {
    text: String,
    variables: BTreeMap<String, (String, f64)>,
    header_bytes: usize,
    body_start: usize,
}

impl Template {
    fn lower(csg: &Csg, graph: Option<&BoundCsg>) -> Result<Self> {
        ensure!(
            csg.source_sha256.len() == 64
                && csg.source_sha256.bytes().all(|b| b.is_ascii_hexdigit()),
            "missing source digest"
        );
        let chords = if has_frustum(&csg.root, 0, &mut 12_000) {
            FRUSTUM_CHORDS
        } else {
            CIRCLE_CHORDS
        };
        let mut writer = Writer {
            graph,
            chords,
            ..Default::default()
        };
        writer.node(&csg.root, 0)?;
        let fingerprint = if let Some(bound) = graph {
            ensure!(
                writer.variables.len() == bound.inputs.len()
                    && writer.used.len() == bound.formulas.len(),
                "unreferenced inputs or formulas"
            );
            digest(&serde_json::to_vec(bound)?)
        } else {
            digest(&serde_json::to_vec(csg)?)
        };
        let mut text = format!("// Redwood CSG {fingerprint} | lengths in mm, angles in degrees\n");
        if writer.analytic {
            writeln!(
                text,
                "// Circles use {chords} inscribed chords. Maximum radial error is r * (1 - cos(pi / {chords}))."
            )?;
        }
        let header_bytes = text.len();
        for (alias, nominal) in writer.variables.values() {
            writeln!(text, "{alias} = {};", number(*nominal))?;
        }
        let body_start = text.len();
        text.push('\n');
        text.push_str(&writer.body);
        ensure!(text.len() <= MAX_BYTES, "generated source exceeds budget");
        // Static reparse enforces primitive domains, parser budgets and
        // through-bore checks before exposing the generated projection.
        scad_source::compile(text.as_bytes()).context("generated OpenSCAD did not recompile")?;
        Ok(Self {
            text,
            variables: writer.variables,
            header_bytes,
            body_start,
        })
    }

    fn read(&self, edited: &str) -> Result<BTreeMap<String, f64>> {
        ensure!(edited.len() <= MAX_BYTES, "oversized edited program");
        let mut rest = edited
            .strip_prefix(&self.text[..self.header_bytes])
            .context("stale construction or modified header")?;
        let mut changes = BTreeMap::new();
        let mut aliases = BTreeMap::new();
        for (key, (alias, nominal)) in &self.variables {
            let (literal, tail) = rest
                .strip_prefix(alias)
                .and_then(|s| s.strip_prefix(" = "))
                .and_then(|s| s.split_once(";\n"))
                .context("modified or missing construction driver")?;
            ensure!(
                literal.len() <= 64
                    && literal.bytes().all(
                        |b| b.is_ascii_digit() || matches!(b, b'+' | b'-' | b'.' | b'e' | b'E')
                    ),
                "expected one numeric literal"
            );
            let value: f64 = literal.parse()?;
            ensure!(value.abs() < 1e9, "invalid construction driver");
            if value != *nominal {
                changes.insert(key.clone(), value);
                aliases.insert(alias.clone(), value);
            }
            rest = tail;
        }
        ensure!(
            rest == &self.text[self.body_start..],
            "protected geometry changed"
        );
        if !changes.is_empty() {
            // Validate every affected dimension, including shared drivers
            // and dependent formulas, using the same checks as source edits.
            let original = self.text.as_bytes();
            scad_source::patch(original, &digest(original), &aliases)?;
        }
        Ok(changes)
    }
}

fn number(value: f64) -> String {
    let literal = value.to_string();
    if literal.len() > 48 {
        format!("{value:e}")
    } else {
        literal
    }
}

#[derive(Default)]
struct Writer<'a> {
    body: String,
    variables: BTreeMap<String, (String, f64)>,
    graph: Option<&'a BoundCsg>,
    used: BTreeSet<String>,
    analytic: bool,
    chords: usize,
    nodes: usize,
}

/// Keep arbitrary native identifiers out of generated program text.
pub(crate) fn input_alias(key: &str) -> String {
    if key.len() <= 96
        && !key.starts_with("slot_")
        && key.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
    {
        format!("rw_{key}")
    } else {
        format!("rw_slot_{}", digest(key.as_bytes()))
    }
}

impl Writer<'_> {
    fn input(&mut self, key: &str, value: f64) -> Result<String> {
        ensure!(
            value.abs() < 1e9
                && !key.trim().is_empty()
                && key.len() <= 512
                && !key.chars().any(char::is_control)
                && !["expr:", "derived:", "diameter:"]
                    .iter()
                    .any(|p| key.starts_with(p)),
            "invalid construction binding"
        );
        if let Some(bound) = self.graph {
            ensure!(bound.inputs.get(key) == Some(&value), "stale input {key}");
        }
        if let Some((alias, old)) = self.variables.get(key) {
            ensure!(value == *old, "inconsistent values for shared driver {key}");
            return Ok(alias.clone());
        }
        ensure!(self.variables.len() < 8192, "excessive construction inputs");
        let alias = input_alias(key);
        self.variables
            .insert(key.to_owned(), (alias.clone(), value));
        Ok(alias)
    }

    fn dimension(&mut self, dim: &Dim) -> Result<String> {
        ensure!(dim.value.abs() < 1e9, "invalid dimension");
        let Some(binding) = &dim.binding else {
            return Ok(number(dim.value));
        };
        let Some(key) = binding.strip_prefix("expr:") else {
            return self.input(binding, dim.value);
        };
        let table = self
            .graph
            .context("an affine binding requires its formula table")?;
        ensure!(
            !key.is_empty() && key.len() <= 512,
            "invalid expression identifier"
        );
        let expr = table.formulas.get(key).context("missing affine formula")?;
        ensure!(
            expr.constant.is_finite() && (1..=128).contains(&expr.terms.len()),
            "invalid formula"
        );
        let mut value = expr.constant;
        let mut text = format!("({}", number(value));
        for (name, &factor) in &expr.terms {
            ensure!(factor.is_finite() && factor != 0., "invalid coefficient");
            let v = *table.inputs.get(name).context("missing affine input")?;
            let alias = self.input(name, v)?;
            value += factor * v;
            write!(text, " + ({} * {alias})", number(factor))?;
        }
        text.push(')');
        ensure!(
            (value - dim.value).abs() <= 1e-10 * dim.value.abs().max(1.),
            "stale affine value"
        );
        self.used.insert(key.to_owned());
        Ok(text)
    }

    fn vector(&mut self, v: &[Dim; 3]) -> Result<String> {
        Ok(format!(
            "[{}, {}, {}]",
            self.dimension(&v[0])?,
            self.dimension(&v[1])?,
            self.dimension(&v[2])?
        ))
    }

    fn radius(&mut self, dim: &Dim, end: &str) -> Result<String> {
        if let Some(key) = dim
            .binding
            .as_deref()
            .and_then(|s| s.strip_prefix("diameter:"))
        {
            Ok(format!("d{end} = {}", self.input(key, dim.value * 2.)?))
        } else {
            Ok(format!("r{end} = {}", self.dimension(dim)?))
        }
    }

    fn sweep(&mut self, profile: &Sweep, indent: &str) -> Result<()> {
        match profile {
            Sweep::Polygon { vertices, height } => {
                scad_source::validate_polygon(vertices)?;
                let h = self.dimension(height)?;
                write!(self.body, "linear_extrude(height = {h}) polygon([")?;
                for (i, &[x, y]) in vertices.iter().enumerate() {
                    if i > 0 {
                        self.body.push_str(", ");
                    }
                    write!(self.body, "[{}, {}]", number(x), number(y))?;
                }
                writeln!(self.body, "]);")?;
            }
            Sweep::Radial {
                facets,
                centers,
                stations,
            } => {
                scad_source::validate_convex_stations(stations)?;
                ensure!(
                    (3..=4096).contains(facets)
                        && (1..=256).contains(&centers.len())
                        && (2..=4094).contains(&stations.len()),
                    "invalid radial profile size"
                );
                let first = self.dimension(&stations[0][0])?;
                let last = self.dimension(&stations.last().unwrap()[0])?;
                let mut meridian = format!("[[0, {first}]");
                for [z, r] in stations {
                    ensure!(
                        r.value > 0. && meridian.len() < MAX_BYTES,
                        "invalid radial station"
                    );
                    write!(
                        meridian,
                        ", [{}, {}]",
                        self.dimension(r)?,
                        self.dimension(z)?
                    )?;
                }
                write!(meridian, ", [0, {last}]]")?;
                writeln!(self.body, "hull() {{")?;
                for [x, y] in centers {
                    ensure!(
                        self.body.len() + meridian.len() < MAX_BYTES,
                        "oversized radial sweep"
                    );
                    let (x, y) = (self.dimension(x)?, self.dimension(y)?);
                    writeln!(
                        self.body,
                        "{indent}  translate([{x}, {y}, 0]) rotate_extrude($fn = {facets}) polygon({meridian});"
                    )?;
                }
                writeln!(self.body, "{indent}}}")?;
            }
        }
        Ok(())
    }

    fn node(&mut self, node: &Node, depth: usize) -> Result<()> {
        ensure!(
            depth <= 48 && self.nodes < 12_000 && self.body.len() <= MAX_BYTES,
            "construction exceeds program budget"
        );
        self.nodes += 1;
        let indent = "  ".repeat(depth);
        self.body.push_str(&indent);
        match node {
            Node::Sweep(profile) => self.sweep(profile, &indent)?,
            Node::Cube { size, center } => {
                let v = self.vector(size)?;
                writeln!(self.body, "cube({v}, center = {center});")?;
            }
            Node::AnalyticCylinder {
                height,
                radius,
                center,
            } => {
                self.analytic = true;
                let h = self.dimension(height)?;
                let r = self.radius(radius, "")?;
                writeln!(
                    self.body,
                    "cylinder(h = {h}, {r}, center = {center}, $fn = {});",
                    self.chords
                )?;
            }
            Node::AnalyticFrustum {
                height,
                bottom_radius,
                top_radius,
                center,
            } => {
                Node::check_frustum(height, bottom_radius, top_radius)?;
                self.analytic = true;
                let h = self.dimension(height)?;
                let r1 = self.radius(bottom_radius, "1")?;
                let r2 = self.radius(top_radius, "2")?;
                writeln!(
                    self.body,
                    "cylinder(h = {h}, {r1}, {r2}, center = {center}, $fn = {});",
                    self.chords
                )?;
            }
            Node::Cylinder {
                height,
                bottom_radius,
                top_radius,
                center,
                facets,
            } => {
                ensure!((3..=4096).contains(facets), "invalid cylinder facets");
                let h = self.dimension(height)?;
                let r = if bottom_radius == top_radius {
                    self.radius(bottom_radius, "")?
                } else {
                    format!(
                        "{}, {}",
                        self.radius(bottom_radius, "1")?,
                        self.radius(top_radius, "2")?
                    )
                };
                writeln!(
                    self.body,
                    "cylinder(h = {h}, {r}, center = {center}, $fn = {facets});"
                )?;
            }
            Node::Translate { offset, child }
            | Node::Rotate {
                degrees: offset,
                child,
            } => {
                let op = if matches!(node, Node::Translate { .. }) {
                    "translate"
                } else {
                    "rotate"
                };
                let v = self.vector(offset)?;
                // OpenSCAD may round a completed Boolean to the kernel grid
                // before placing it. Distribute this translation so all
                // operands reach their common plane before the union.
                if op == "translate"
                    && let Node::Union(parts) = child.as_ref()
                {
                    ensure!(!parts.is_empty(), "empty translated union");
                    writeln!(self.body, "union() {{")?;
                    for part in parts {
                        writeln!(self.body, "{indent}  translate({v}) {{")?;
                        self.node(part, depth + 2)?;
                        writeln!(self.body, "{indent}  }}")?;
                    }
                    writeln!(self.body, "{indent}}}")?;
                    return Ok(());
                }
                writeln!(self.body, "{op}({v}) {{")?;
                self.node(child, depth + 1)?;
                writeln!(self.body, "{indent}}}")?;
            }
            Node::Union(children)
            | Node::Intersection(children)
            | Node::Difference {
                tools: children, ..
            } => {
                ensure!(!children.is_empty(), "empty Boolean operation");
                let op = match node {
                    Node::Union(_) => "union",
                    Node::Intersection(_) => "intersection",
                    _ => "difference",
                };
                writeln!(self.body, "{op}() {{")?;
                if let Node::Difference { base, .. } = node {
                    self.node(base, depth + 1)?;
                }
                for child in children {
                    self.node(child, depth + 1)?;
                }
                writeln!(self.body, "{indent}}}")?;
            }
        }
        Ok(())
    }
}
