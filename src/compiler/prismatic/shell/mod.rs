//! Axis-aligned open shells grown from a planar pad, with one full-width
//! raised rim and transverse through-holes. The native feature chain and
//! the projected solid share the solved sketch dimensions.
mod elements;
mod mapping;
mod material;
mod read;
mod solve;
mod topology;
mod transition;
use super::super::pad::{attr, value};
use super::{Constraint, Item, Link, Metrics, geometry::Evidence, graph, identifier, screen};
use crate::digest;
use anyhow::{Context, Result, bail, ensure};
use serde::{Deserialize, Serialize};
use solve::{Affine, Cached, Primitive, Xy};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};
pub use transition::{Report, Transfer, accept, update};
type Edits = BTreeMap<String, f64>;
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-7
}
const MARGIN: f64 = 0.001;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Program {
    pub schema: String,
    pub id: String,
    pub source_sha256: String,
    pub uid: String,
    pub body: String,
    pub terminal: String,
    /// Stable native object names, types, labels and numeric identifiers.
    pub objects: BTreeMap<String, Native>,
    pub order: Vec<String>,
    pub opening: Link,
    pub sketches: BTreeMap<String, Sketch>,
    pub drivers_mm: Edits,
    pub bindings: BTreeMap<String, Binding>,
    pub model: Model,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Native {
    pub kind: String,
    pub id: u32,
    pub label: String,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sketch {
    pub support: Link,
    pub external: Vec<Link>,
    pub projections: Vec<Primitive>,
    pub constraints: Vec<Constraint>,
    pub geometry: Vec<Element>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Element {
    pub id: u64,
    pub construction: bool,
    pub primitive: Primitive,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Binding {
    Length { object: String },
    Thickness { object: String },
    Dimension { sketch: String, index: usize },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bore {
    pub center_xz: Xy,
    pub radius: Affine,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model {
    /// The original box is centered at the XY origin and starts at z=0.
    pub inner_half: Xy,
    pub height: Affine,
    pub thickness: Affine,
    pub rim_height: Affine,
    pub bores: Vec<Bore>,
}

impl Program {
    fn bind(&mut self, name: String, slot: Binding, v: f64) -> Result<Affine> {
        ensure!(
            v.is_finite()
                && v > MARGIN
                && v < 1e5
                && identifier(&name)
                && self.bindings.insert(name.clone(), slot).is_none(),
            "invalid or ambiguous shell dimension {name}"
        );
        self.drivers_mm.insert(name.clone(), v);
        Ok(Affine::input(&name))
    }
    pub fn openscad(&self) -> Result<String> {
        self.model.measured(&self.drivers_mm)?;
        ensure!(
            self.bindings.keys().eq(self.drivers_mm.keys())
                && self.drivers_mm.keys().all(|k| identifier(k))
                && self.source_sha256.len() == 64
                && self.source_sha256.bytes().all(|b| b.is_ascii_hexdigit()),
            "invalid shell program"
        );
        let mut out = format!(
            "// MCAD rectangular shell {} | lengths in mm\n",
            self.source_sha256
        );
        for (k, v) in &self.drivers_mm {
            writeln!(out, "rw_{k} = {v};")?;
        }
        let model = &self.model;
        for (name, v) in [
            ("x", &model.inner_half[0]),
            ("y", &model.inner_half[1]),
            ("z", &model.height),
            ("t", &model.thickness),
            ("rim", &model.rim_height),
        ] {
            writeln!(out, "{name} = {};", v.scad())?;
        }
        writeln!(out, "assert(min(x,y,z,t,rim) > 0);")?;
        writeln!(out, "bores = [")?;
        for bore in &model.bores {
            writeln!(
                out,
                "  [{},{},{}],",
                bore.center_xz[0].scad(),
                bore.center_xz[1].scad(),
                bore.radius.scad()
            )?;
        }
        out.push_str(
            r#"];
for (a=bores) {
  assert(a[2] > 0 && abs(a[0])+a[2] < x+t && a[1]-a[2] > z && a[1]+a[2] < z+rim);
}
for (i=[0:len(bores)-1]) for (j=[0:len(bores)-1]) if (i<j)
  assert(norm([bores[i][0]-bores[j][0],bores[i][1]-bores[j][1]]) > bores[i][2]+bores[j][2]);
difference() {
  union() {
    translate([-x-t,-y-t,-t]) cube([2*(x+t),2*(y+t),z+t]);
    translate([-x-t,y,0]) cube([2*(x+t),t,z+rim]);
  }
  translate([-x,-y,0]) cube([2*x,2*y,z+rim+1]);
  for (a=bores) translate([a[0],y-1,a[1]]) rotate([-90,0,0])
    cylinder(h=t+2,r=a[2],$fn=2048);
}
"#,
        );
        Ok(out)
    }
}

pub fn lift(id: &str, bytes: &[u8]) -> Result<Program> {
    Ok(inspect(id, bytes)?.0)
}
pub fn inspect(id: &str, bytes: &[u8]) -> Result<(Program, BTreeMap<String, Metrics>)> {
    ensure!(
        !id.trim().is_empty() && id.len() <= 256 && !id.chars().any(char::is_control),
        "invalid document id"
    );
    let xml = screen::read(bytes)?;
    let doc = roxmltree::Document::parse(&xml)?;
    read::recover(id, doc.root_element(), bytes)
}
#[cfg(test)]
mod tests;
