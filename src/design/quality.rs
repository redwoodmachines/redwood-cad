//! Calculated quantities belong to an evaluation, not the design revision.
//! Keep native parameters and the exact input to the evaluator in the package.
use super::Metadata;
use crate::model::{Document, Shape};

/// Integration error, mass properties, tessellated bounds and even the
/// centroid of an axisymmetric part can differ across host math libraries.
/// Preserve every authored number at its original precision. Carry stable
/// topology evidence here and compute full measurements on explicit export.
pub(super) fn structural(mut document: Document) -> Document {
    if !document.bodies.is_empty() {
        document.note(
            "measure.on_export",
            "Topology only. Export observations to recompute all available measurements for this source.",
        );
    }
    for body in &mut document.bodies {
        body.shape = Shape {
            method: "topology".into(),
            faces: body.shape.faces,
            triangles: body.shape.triangles,
            ..Shape::default()
        };
        body.edge_estimate = None;
    }
    document
}

// A signed integral over closed shells can count overlapping material more
// than once, even with paired edges. Keep these warnings in the design.
pub(super) fn assess(m: &mut Metadata, document: &Document) {
    let mut uncertain = 0;
    for body in &document.bodies {
        for shape in std::iter::once(&body.shape).chain(body.edge_estimate.iter()) {
            let Some(volume) = shape.volume_mm3 else {
                continue;
            };
            let error = shape.numeric_error_mm3.unwrap_or(0.).abs()
                + shape.model_uncertainty_mm3.unwrap_or(0.).abs();
            if volume <= error {
                uncertain += 1;
            }
            let Some([lo, hi]) = shape.bounds_mm else {
                continue;
            };
            let box_volume = (0..3).map(|i| hi[i] - lo[i]).product::<f64>();
            // Match the snapshot audit's relative volume and 1 μm position slack.
            if volume - error - volume.abs() * 1e-6 > box_volume + 1e-9 {
                m.limitations.entry("volume_bounds".into()).or_insert_with(|| {
                    format!(
                        "{} reports a volume greater than its bounding box. \
                         Overlapping shells can double-count material. Do not infer mass from this value.",
                        body.id
                    )
                });
            }
            if let Some(c) = shape.centroid_mm
                && (0..3).any(|i| c[i] < lo[i] - 1e-3 || c[i] > hi[i] + 1e-3)
            {
                m.limitations
                    .entry("centroid_bounds".into())
                    .or_insert_with(|| {
                        format!(
                            "The reported centroid of {} falls outside its bounding box. \
                         Do not use this estimate for mass properties.",
                            body.id
                        )
                    });
            }
        }
    }
    if uncertain > 0 {
        let count = if uncertain == 1 {
            "one estimate".into()
        } else {
            format!("{uncertain} estimates")
        };
        m.limitations.insert(
            "volume_uncertainty".into(),
            format!("Combined uncertainty reaches or exceeds the reported volume for {count}."),
        );
    }
}
