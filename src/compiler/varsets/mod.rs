//! A scoped FreeCAD projection for linked, coaxial cylindrical cuts.
//! Carrier geometry and nonparticipating bodies remain frozen in the recipient.
//! Native transactions always go through the explicitly selected offline verifier.
pub mod drill;
mod graph;
mod patterns;
mod surface;
mod transition;

pub use graph::{Feature, Formula, Graph, Quantity, Sketch};
pub use patterns::{Guide, Owner, Pattern};
pub use surface::Mesh;
pub use transition::{Report, Transfer, accept_native, update};

use super::ir::identifier;
use crate::digest;
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fmt::Write as _};

const SIDES: usize = 512;
const MARGIN: f64 = 0.002;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Program {
    pub schema: String,
    pub id: String,
    pub source_sha256: String,
    pub terminal: String,
    pub frozen_bodies: Vec<String>,
    pub graph: Graph,
    pub pattern: Pattern,
    /// Recipient identifier to native quantity path, including owner.
    pub bindings: BTreeMap<String, String>,
    pub drivers_mm: BTreeMap<String, f64>,
    pub stock: Vec<Mesh>,
    pub limitations: Vec<String>,
}

fn key(path: &str) -> Result<String> {
    let (owner, property) = path.split_once('.').context("unbound input")?;
    let name = format!("{owner}_{property}");
    ensure!(
        identifier(&name) && identifier(owner) && identifier(property),
        "unsafe or oversized recipient name"
    );
    Ok(name)
}

impl Pattern {
    fn dimensions(&self) -> [(&str, f64); 3] {
        [
            (&self.through, self.through_mm),
            (&self.counterbore, self.counterbore_mm),
            (&self.depth, self.depth_mm),
        ]
    }

    fn domain(&self) -> Result<()> {
        ensure!(
            self.axis[0].abs() < 1e-10
                && self.axis[1].abs() < 1e-10
                && (self.axis[2].abs() - 1.).abs() < 1e-10
                && self.through_mm > MARGIN
                && self.through_mm + MARGIN < self.counterbore_mm
                && self.counterbore_mm + MARGIN < 2. * self.safe_radius_mm
                && self.depth_mm > MARGIN
                && self.depth_mm + MARGIN < self.thickness
                && self.thickness < 1e6
                && self.safe_radius_mm < 1e6
                && !self.centers.is_empty()
                && self.centers.iter().flatten().all(|v| v.is_finite()),
            "cut outside verified material, axis, or separation limits"
        );
        Ok(())
    }
}

pub fn lift(id: &str, bytes: &[u8]) -> Result<Program> {
    ensure!(
        !id.trim().is_empty() && id.len() <= 256 && !id.chars().any(char::is_control),
        "invalid design identifier"
    );
    let graph = graph::read(bytes)?;
    let mut patterns = patterns::recover(bytes)?;
    ensure!(
        patterns.len() == 1,
        "expected one independently owned linked counterbore pattern"
    );
    let pattern = patterns.pop().context("missing cut")?;
    pattern.domain()?;
    let mut drivers_mm = BTreeMap::new();
    let mut bindings = BTreeMap::new();
    for (path, value) in pattern.dimensions() {
        let name = key(path)?;
        let v = graph.variables.get(path).context("unbound driver")?;
        ensure!(
            v.unit == "mm"
                && v.value == value
                && !graph.formulas.contains_key(path)
                && path
                    .split_once('.')
                    .is_some_and(|(owner, _)| owner == graph.owner)
                && bindings.insert(name.clone(), path.into()).is_none(),
            "ambiguous or stale native binding"
        );
        drivers_mm.insert(name, value);
    }
    let stock = surface::stock(bytes, &pattern)?;
    let frozen_bodies: Vec<_> = stock
        .iter()
        .filter(|m| m.body != pattern.body)
        .map(|m| m.body.clone())
        .collect();
    let mut limitations=vec![
        "Only through diameter, counterbore diameter and depth are editable. Centers, stock and all other features are frozen in OpenSCAD.".into(),
        "The recipient uses triangulated stock and faceted cylinders. Native constraints, history, topology names and appearance remain source-side only.".into(),
        "A headless native save can omit GUI state and previews. Only the edited body's native cache is required to pass the edit audit.".into(),
    ];
    if !frozen_bodies.is_empty() {
        limitations.push("Other visible bodies are frozen meshes without native cache certification. Touching parts can merge during rendering.".into());
    }
    if pattern.guides.iter().any(|g| !g.linked) {
        limitations.push(
            "A construction guide has saved geometry but no live upstream edge binding.".into(),
        );
    }
    Ok(Program {
        schema: "mcad.varset-cuts/1".into(),
        id: id.into(),
        source_sha256: digest(bytes),
        terminal: pattern.body.clone(),
        frozen_bodies,
        graph,
        pattern,
        bindings,
        drivers_mm,
        stock,
        limitations,
    })
}

impl Program {
    pub fn openscad(&self) -> Result<String> {
        let p = &self.pattern;
        p.domain()?;
        ensure!(
            self.source_sha256.len() == 64
                && self.source_sha256.bytes().all(|b| b.is_ascii_hexdigit())
                && self.bindings.len() == 3
                && self.drivers_mm.len() == 3
                && p.body == self.terminal
                && self
                    .stock
                    .iter()
                    .filter(|m| m.body == self.terminal)
                    .count()
                    == 1,
            "invalid cut projection"
        );
        for (path, v) in p.dimensions() {
            let id = key(path)?;
            ensure!(
                self.bindings.get(&id).map(String::as_str) == Some(path)
                    && self.drivers_mm.get(&id) == Some(&v),
                "stale recipient binding"
            );
        }
        let mut out = format!(
            "// MCAD linked counterbores {} | lengths in mm\n",
            self.source_sha256
        );
        for (k, v) in &self.drivers_mm {
            writeln!(out, "rw_{k} = {v};")?;
        }
        let t = format!("rw_{}", key(&p.through)?);
        let c = format!("rw_{}", key(&p.counterbore)?);
        let d = format!("rw_{}", key(&p.depth)?);
        writeln!(
            out,
            "// Retained features are tessellated. Only the three lengths above can be returned."
        )?;
        writeln!(
            out,
            "assert({t} > {MARGIN} && {t} + {MARGIN} < {c} && {c} + {MARGIN} < {});",
            2. * p.safe_radius_mm
        )?;
        writeln!(
            out,
            "assert({d} > {MARGIN} && {d} + {MARGIN} < {});",
            p.thickness
        )?;
        for (index, m) in self.stock.iter().enumerate() {
            ensure!(
                m.points.iter().flatten().all(|v| v.is_finite())
                    && m.faces.iter().flatten().all(|&i| i < m.points.len()),
                "invalid stock mesh"
            );
            // Our triangle normals use the right-hand rule. OpenSCAD expects
            // clockwise winding on faces viewed from outside the polyhedron.
            let points = serde_json::to_string(&m.points)?;
            let reversed: Vec<_> = m.faces.iter().map(|&[a, b, c]| [a, c, b]).collect();
            let faces = serde_json::to_string(&reversed)?;
            writeln!(out, "module mcad_part_{index}() {{")?;
            if m.body == p.body {
                writeln!(out, "  difference() {{")?;
                writeln!(
                    out,
                    "    polyhedron(points={points}, faces={faces}, convexity=20);"
                )?;
                writeln!(
                    out,
                    "    for (center = {}) translate(center) scale([1,1,{}]) {{",
                    serde_json::to_string(&p.centers)?,
                    p.axis[2]
                )?;
                writeln!(
                    out,
                    "      translate([0,0,-{MARGIN}]) cylinder(d={t},h={},$fn={SIDES});",
                    p.thickness + 2. * MARGIN
                )?;
                writeln!(
                    out,
                    "      translate([0,0,-{MARGIN}]) cylinder(d={c},h={d}+{MARGIN},$fn={SIDES});"
                )?;
                writeln!(out, "    }}\n  }}")?;
            } else {
                writeln!(
                    out,
                    "  polyhedron(points={points}, faces={faces}, convexity=20);"
                )?;
            }
            writeln!(out, "}}\nmcad_part_{index}();")?;
        }
        Ok(out)
    }
}
