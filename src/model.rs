//! Immutable observations scoped to one source. No observations confer edit authority.
use crate::digest;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub type Point = [f64; 3];
pub type Placement = [[f64; 4]; 3];

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Document {
    pub schema: String,
    pub format: String,
    pub source_sha256: String,
    pub units: Option<String>,
    pub definitions: Vec<Definition>,
    pub occurrences: Vec<Occurrence>,
    pub bodies: Vec<Body>,
    pub features: Vec<Feature>,
    pub parameters: Vec<Parameter>,
    pub bindings: Vec<Binding>,
    pub external_files: Vec<String>,
    pub diagnostics: BTreeMap<String, Diagnostic>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Diagnostic {
    pub count: u64,
    pub example: String,
}

impl Document {
    pub(crate) fn new(ext: &str, bytes: &[u8]) -> Self {
        Self {
            schema: "redwood.observations/1".into(),
            format: ext.into(),
            source_sha256: digest(bytes),
            units: None,
            definitions: Vec::new(),
            occurrences: Vec::new(),
            bodies: Vec::new(),
            features: Vec::new(),
            parameters: Vec::new(),
            bindings: Vec::new(),
            external_files: Vec::new(),
            diagnostics: BTreeMap::new(),
        }
    }
    pub(crate) fn note(&mut self, code: &str, message: &str) {
        self.diagnostics
            .entry(code.into())
            .or_insert_with(|| Diagnostic {
                count: 0,
                example: message.chars().take(500).collect(),
            })
            .count += 1;
    }
    /// A CAD object is allowed to have many hidden construction states.
    pub fn single_part(&self) -> Option<&Body> {
        let mut active = self
            .bodies
            .iter()
            .filter(|b| b.visible != Some(false) && matches!(b.kind.as_str(), "solid" | "mesh"));
        let body = active.next()?;
        active.next().is_none().then_some(body)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Definition {
    pub id: String,
    pub name: Option<String>,
    pub bodies: Vec<String>,
    pub children: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Occurrence {
    pub id: String,
    pub name: Option<String>,
    pub prototype: String,
    pub local_to_parent: Option<Placement>,
    pub suppressed: Option<bool>,
    pub visible: Option<bool>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Body {
    pub id: String,
    pub chain: Vec<String>,
    pub kind: String,
    pub visible: Option<bool>,
    pub shape: Shape,
    /// Alternate integration from 3D edges, only if the original 2D trims disagreed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge_estimate: Option<Shape>,
}

#[derive(Clone, Debug, Serialize, Deserialize, Default)]
pub struct Shape {
    pub method: String,
    pub bounds_mm: Option<[Point; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounds_kind: Option<String>,
    /// Box of the discrete BREP vertices. Curved extrema may lie outside it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertex_bounds_mm: Option<[Point; 2]>,
    pub area_mm2: Option<f64>,
    pub volume_mm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub numeric_error_mm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_uncertainty_mm3: Option<f64>,
    pub centroid_mm: Option<Point>,
    /// Volume-normalized central second moments, ordered xx, yy, zz, xy, yz, zx.
    pub covariance_mm2: Option<[f64; 6]>,
    pub faces: Option<usize>,
    pub triangles: Option<usize>,
    pub volume_issue: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Feature {
    pub id: String,
    pub name: Option<String>,
    pub operation: String,
    pub native_ref: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Parameter {
    pub id: String,
    pub name: Option<String>,
    pub expression: Option<String>,
    pub scalar: Option<f64>,
    pub dimension: String,
}

/// A native field and its authored expression, even if parsing the expression is unsupported.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Binding {
    pub object: String,
    pub field: String,
    pub expression: String,
    pub alias: Option<String>,
}
