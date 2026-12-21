//! Project native Fusion tool solids and supported single-body sequences.
//!
//! Isolated operations keep fixed profiles and one editable magnitude.
//! Sequences retain selected references and validate the affected contacts.
//! Source observations are immutable and never written back into an F3D file.

mod cap;
mod csg;
mod lift;
mod output;
mod pcb_holes;
mod prefix;
mod profile;
mod rounded;
mod sequence;

pub use cap::CapProof;
pub use lift::lift;
pub use output::openscad;
pub use prefix::{Prefix, TimelineProof, csg_prefix};
pub use rounded::{
    Angle, AngleProof, Rounded, RoundedProof, Shoulder, ShoulderProof, angle, rounded, shoulder,
};
pub use sequence::{FaceStep, Sequence, SequenceProof, sequence};

use crate::scad_source::Csg;
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

const SCHEMA: &str = "redwood.fusion-history/1";
const OUTCOME: &str = "Isolated sweep of a solved profile in its design frame. Sketch constraints, upstream references, target booleans and downstream features are frozen or absent. The Fusion document stays unchanged.";

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct History {
    pub schema: String,
    pub source_sha256: String,
    pub projection_scope: String,
    pub profile_tolerance_mm: f64,
    pub timelines: Vec<Vec<String>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prefix_evidence: Option<TimelineProof>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sequence_evidence: Option<SequenceProof>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rounded_evidence: Option<RoundedProof>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_evidence: Option<AngleProof>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shoulder_evidence: Option<ShoulderProof>,
    pub features: Vec<Feature>,
    pub parameters: BTreeMap<String, Parameter>,
    pub sketches: usize,
    pub sketch_entities: usize,
    pub sketch_constraints: usize,
    pub pcb_holes: Vec<PcbHole>,
    pub decoder_diagnostics: BTreeMap<String, usize>,
}

/// Board-local hole. The mounting location is admitted only when two linked
/// Fusion-native records agree. The CAM comparison uses XY and diameter only.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PcbHole {
    pub feature_id: String,
    pub feature_name: String,
    pub center_mm: [f64; 2],
    pub diameter_mm: f64,
    pub depth_mm: f64,
    pub diameter_key: String,
    pub depth_key: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    pub id: String,
    pub name: Option<String>,
    pub native_ref: Option<String>,
    pub operation: String,
    pub suppressed: Option<bool>,
    pub parameter_keys: Vec<String>,
    pub extrusion: Option<Extrusion>,
    pub unavailable: Option<String>,
}

/// An observed source quantity in canonical units. An absent numeric value
/// (e.g. source text) never enters the portable driver map.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Parameter {
    pub id: String,
    pub name: Option<String>,
    pub owner_id: Option<String>,
    pub role: Option<String>,
    pub expression: Option<String>,
    pub value: Option<f64>,
    pub unit: Option<String>,
    pub text: Option<String>,
    pub native_ref: Option<String>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Intent {
    NewBody,
    JoinTool,
    CutTool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Extrusion {
    pub source_intent: Intent,
    pub sketch_id: String,
    pub parameter_key: String,
    pub frame: Frame,
    pub regions: Vec<Region>,
    /// Current target-side magnitude. The source parameter keeps its sign.
    pub depth_mm: f64,
    pub reversed: bool,
    pub driver: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Frame {
    pub origin_mm: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub normal: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Region {
    pub outer: Contour,
    pub holes: Vec<Contour>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Contour {
    Polygon { vertices_mm: Vec<[f64; 2]> },
    Circle { center_mm: [f64; 2], radius_mm: f64 },
}

fn safe_key(name: &str) -> bool {
    name.len() <= 96
        && name
            .as_bytes()
            .first()
            .is_some_and(|b| b.is_ascii_alphabetic())
        && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
}

impl Frame {
    fn check(&self) -> Result<()> {
        let dot = |u: [f64; 3], v: [f64; 3]| (0..3).map(|i| u[i] * v[i]).sum::<f64>();
        let (x, y, z) = (self.x_axis, self.y_axis, self.normal);
        let cross = std::array::from_fn(|i| {
            x[(i + 1) % 3] * y[(i + 2) % 3] - x[(i + 2) % 3] * y[(i + 1) % 3]
        });
        ensure!(
            self.origin_mm.iter().all(|v| v.abs() <= 1e9)
                && [x, y, z].into_iter().all(|v| (dot(v, v) - 1.).abs() < 1e-9)
                && [dot(x, y), dot(x, z), dot(y, z)]
                    .iter()
                    .all(|v| v.abs() < 1e-9)
                && (dot(cross, z) - 1.).abs() < 1e-9,
            "non-rigid sketch coordinate frame"
        );
        Ok(())
    }
}
impl Extrusion {
    pub fn area_mm2(&self) -> Result<f64> {
        profile::area_mm2(&self.regions)
    }

    pub fn volume_mm3(&self) -> Result<f64> {
        self.frame.check()?;
        ensure!(safe_key(&self.driver), "invalid depth driver");
        ensure!(
            (1e-6..=1e7).contains(&self.depth_mm),
            "depth must be a finite positive magnitude in mm"
        );
        let volume = self.depth_mm * self.area_mm2()?;
        ensure!(volume.is_finite() && volume > 0., "invalid feature volume");
        Ok(volume)
    }
}

impl History {
    /// Read-only native observations. These values do not change when editing
    /// the portable sweep, even when a source length was originally negative.
    pub fn drivers(&self) -> BTreeMap<String, (f64, String)> {
        self.parameters
            .iter()
            .filter_map(|(k, p)| Some((k.clone(), (p.value?, p.unit.clone()?))))
            .collect()
    }

    /// Prefer original names, falling back to a document-scoped identity
    /// where different components give a feature the same display name.
    pub fn available_features(&self) -> Vec<String> {
        let mut choices = BTreeMap::new();
        for f in &self.features {
            if let Some(name) = &f.name {
                *choices.entry(name).or_insert(0usize) += 1;
            }
        }
        self.features
            .iter()
            .filter(|f| f.extrusion.is_some())
            .map(|f| {
                f.name
                    .as_ref()
                    .filter(|n| choices.get(n) == Some(&1))
                    .unwrap_or(&f.id)
                    .clone()
            })
            .collect()
    }

    pub fn csg_features(&self) -> Vec<String> {
        self.available_features()
            .into_iter()
            .filter(|f| csg(self, f).is_ok())
            .collect()
    }

    fn index(&self, feature: &str) -> Result<usize> {
        ensure!(
            self.schema == SCHEMA
                && self.source_sha256.len() == 64
                && self.source_sha256.bytes().all(|b| b.is_ascii_hexdigit()),
            "expected a bound Fusion history"
        );
        let mut indices = self
            .features
            .iter()
            .enumerate()
            .filter(|(_, f)| f.id == feature || f.name.as_deref() == Some(feature));
        let (i, f) = indices.next().context("unknown Fusion feature")?;
        ensure!(
            indices.next().is_none(),
            "ambiguous feature name; specify its id"
        );
        if let Some(reason) = &f.unavailable {
            anyhow::bail!("{reason}");
        }
        Ok(i)
    }

    pub fn extrusion(&self, feature: &str) -> Result<&Extrusion> {
        let f = &self.features[self.index(feature)?];
        let e = f
            .extrusion
            .as_ref()
            .context("feature has no editable sweep")?;
        let source = self
            .parameters
            .get(&e.parameter_key)
            .context("missing source depth")?;
        ensure!(
            f.suppressed == Some(false)
                && f.operation == "extrude"
                && source.owner_id.as_deref() == Some(&f.id)
                && source.unit.as_deref() == Some("mm")
                && e.driver
                    == depth_key(
                        &e.parameter_key,
                        source.value.context("missing source depth")?
                    ),
            "unbound or mismatched source driver"
        );
        e.volume_mm3()?;
        Ok(e)
    }

    pub fn depth_driver(&self, feature: &str) -> Result<(String, f64)> {
        let e = self.extrusion(feature)?;
        Ok((e.driver.clone(), e.depth_mm))
    }

    pub fn set_depth(&mut self, feature: &str, depth_mm: f64) -> Result<()> {
        let mut edited = self.extrusion(feature)?.clone();
        edited.depth_mm = depth_mm;
        edited.volume_mm3()?;
        let i = self.index(feature)?;
        self.features[i].extrusion = Some(edited);
        Ok(())
    }
}

fn depth_key(name: &str, signed: f64) -> String {
    if signed < 0. {
        format!("depth_{name}")
    } else {
        name.to_owned()
    }
}

/// FreeCAD's algebraic target accepts exact constructive solids only.
pub fn csg(history: &History, feature: &str) -> Result<Csg> {
    csg::project(&history.source_sha256, history.extrusion(feature)?)
}
