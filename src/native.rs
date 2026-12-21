//! Boundary for STEP, Fusion, SolidWorks, SolidCraft and FreeCAD decoders.
//! Keep private decoder IDs document-scoped. Measurements live in instance space.
use crate::model::*;
use anyhow::{Result, anyhow, ensure};
use cadmpeg_codec_freecad::{FcstdDocumentBuilder, FcstdPropertyValue};
use cadmpeg_core::decode::{DecodeArena, DecodeContext, DecodePolicy};
use cadmpeg_ir::{Codec, DecodeOptions, units::FinitePoint3};
use cadmpeg_measure::{MeasureInput, MeasureOptions, Measurer, Selection, report::RowPlacement};
use serde_json::Value;
use std::io::Cursor;

pub(crate) fn read(doc: &mut Document, bytes: &[u8]) -> Result<()> {
    if matches!(doc.format.as_str(), "brep" | "brp") {
        let mut wrap = FcstdDocumentBuilder::new("BREP");
        wrap.add_object("Body", "Part::Feature")?
            .add_property(
                "Body",
                "Shape",
                "Part::PropertyPartShape",
                vec![FcstdPropertyValue::attribute(
                    "Part",
                    "file",
                    "Body.Shape.brp",
                )],
            )?
            .add_side_entry("Body.Shape.brp", bytes.to_owned())?;
        let ir = wrap.build()?;
        ensure!(!ir.geometry.bodies.is_empty(), "no readable BREP bodies");
        doc.units = Some("mm (caller)".into());
        doc.note(
            "brep.wrapper",
            "container references are synthetic. No authored feature tree",
        );
        return measure(
            doc,
            MeasureInput {
                ir: &ir,
                fidelity: None,
                geometry_transferred: true,
            },
        );
    }
    let codec: Box<dyn Codec> = match doc.format.as_str() {
        "step" | "stp" => Box::new(cadmpeg_codec_step::StepCodec::default()),
        "f3d" => Box::new(cadmpeg_codec_f3d::F3dCodec),
        "sldprt" | "sldasm" => Box::new(cadmpeg_codec_sldprt::SldprtCodec),
        "sc" | "solidcraft" => Box::new(cadmpeg_codec_solidcraft::SolidcraftCodec),
        "fcstd" => Box::new(cadmpeg_codec_freecad::FcstdCodec),
        _ => unreachable!(),
    };
    let options = DecodeOptions {
        policy: DecodePolicy::service(),
        ..Default::default()
    };
    let decoded = codec
        .decode(&mut Cursor::new(bytes), &options)
        .map_err(|err| anyhow!("{err}"))?;
    let ir = decoded.ir();
    doc.units = Some("mm (decoder)".into());
    for loss in &decoded.report().losses {
        doc.note(&format!("{:?}.{}", loss.severity, loss.code), &loss.message);
    }
    for d in &ir.model.product_definitions {
        if let cadmpeg_ir::products::Storage::External(link) = &d.storage {
            if let Some(file) = &link.path {
                doc.external_files.push(file.to_string());
            }
            doc.note(
                "external.requires_resolution",
                "external definition is not embedded. Resolve against an explicit revision",
            );
        }
        doc.definitions.push(Definition {
            id: d.id.to_string(),
            name: d
                .source_name
                .clone()
                .or_else(|| d.label.clone())
                .or_else(|| d.part_number.clone()),
            bodies: d.bodies.iter().map(ToString::to_string).collect(),
            children: d.occurrences.iter().map(ToString::to_string).collect(),
        });
    }
    for o in &ir.model.occurrences {
        let local_to_parent = o.transform.map(|t| {
            let r = t.rows();
            [r[0], r[1], r[2]]
        });
        doc.occurrences.push(Occurrence {
            id: o.id.to_string(),
            name: o.name.clone(),
            prototype: o.prototype.to_string(),
            local_to_parent,
            suppressed: o.suppressed,
            visible: o.visible,
        });
    }
    // Narrow projection of versioned decoder records. Retain an explicit unknown
    // for native operations and units that do not have a normalized equivalent.
    for f in &ir.design.features {
        let data = serde_json::to_value(f)?;
        doc.features.push(Feature {
            id: f.id.to_string(),
            name: f.name.clone(),
            operation: data
                .pointer("/definition/operation/kind")
                .and_then(Value::as_str)
                .unwrap_or("unknown")
                .to_owned(),
            native_ref: data["native_ref"].as_str().map(str::to_owned),
        });
    }
    for p in &ir.design.parameters {
        let data = serde_json::to_value(p)?;
        let kind = &data["kind"];
        let dimension = if kind["kind"] == "quantity" {
            let v = &kind["value"];
            if v["length"] == 1 && v["angle"] == 0 && v["mass"] == 0 && v["time"] == 0 {
                "length_mm".into()
            } else if v["length"] == 0 && v["angle"] == 1 && v["mass"] == 0 && v["time"] == 0 {
                "angle_rad".into()
            } else {
                format!("quantity {v}")
            }
        } else {
            kind["kind"].as_str().unwrap_or("unknown").to_owned()
        };
        doc.parameters.push(Parameter {
            id: p.id.to_string(),
            name: p.name.as_ref().map(ToString::to_string),
            expression: data
                .pointer("/definition/value/value/text")
                .and_then(Value::as_str)
                .map(str::to_owned),
            scalar: data.pointer("/value/value").and_then(Value::as_f64),
            dimension,
        });
    }
    if decoded.report().geometry_transferred() {
        if let Err(err) = measure(
            doc,
            MeasureInput {
                ir,
                fidelity: Some(decoded.source_fidelity()),
                geometry_transferred: true,
            },
        ) {
            doc.note("measure.failed", &err.to_string());
        }
    } else {
        doc.note("geometry.absent", "no transferred geometry");
    }
    if matches!(doc.format.as_str(), "stp" | "step" | "fcstd")
        && doc.bodies.iter().any(conflicting_trim)
    {
        // A disagreement is evidence. Preserve it and make an independent estimate
        // from the spatial curves on a disposable IR. Never write this IR back.
        let mut spatial = decoded.into_parts().0;
        for edge in &mut spatial.geometry.coedges {
            edge.pcurves.clear();
        }
        let mut alternative = Document::new("estimate", &[]);
        let result = measure(
            &mut alternative,
            MeasureInput {
                ir: &spatial,
                fidelity: None,
                geometry_transferred: true,
            },
        );
        if let Err(e) = result {
            doc.note("estimate.failed", &e.to_string());
        } else {
            let mut estimates: std::collections::BTreeMap<_, _> = alternative
                .bodies
                .into_iter()
                .map(|b| ((b.id, b.chain), b.shape))
                .collect();
            for b in &mut doc.bodies {
                if conflicting_trim(b)
                    && let Some(mut estimate) = estimates.remove(&(b.id.clone(), b.chain.clone()))
                    && estimate.volume_mm3.is_some()
                {
                    estimate.method = "estimate_from_3d_edges".into();
                    b.edge_estimate = Some(estimate);
                }
            }
        }
    }
    Ok(())
}

fn conflicting_trim(b: &Body) -> bool {
    b.shape
        .volume_issue
        .as_deref()
        .is_some_and(|reason| reason.contains("boundary.pcurve-curve-mismatch"))
}

fn xyz(p: FinitePoint3) -> Point {
    let v = p.get();
    [v.x, v.y, v.z]
}

pub(crate) fn measure(doc: &mut Document, input: MeasureInput<'_>) -> Result<()> {
    let arena = DecodeArena::new();
    let policy = DecodePolicy::service();
    let ctx = DecodeContext::for_loaded_input(&arena, &policy, 0)?;
    let instances = !input.ir.model.occurrences.is_empty();
    let result = Measurer::new(input, MeasureOptions::default()).measure(
        &ctx,
        &Selection {
            instances,
            ..Default::default()
        },
    )?;
    ctx.finish_session()?;
    for b in result.bodies() {
        let chain = match b.placement() {
            RowPlacement::Model {} | RowPlacement::Stored {} => vec![],
            RowPlacement::Occurrence { occurrence } => vec![occurrence.clone()],
            RowPlacement::Instance { chain } => chain.clone(),
        };
        let volume = b.volume().as_ref().and_then(|q| q.measured());
        let volume_mm3 = volume.map(|v| v.value().value.get());
        let volume_issue = b
            .volume()
            .as_ref()
            .and_then(|q| q.unavailable())
            .map(|q| q.message().to_owned());
        if let Some(issue) = &volume_issue {
            doc.note("measure.volume_unavailable", issue);
        }
        let covariance_mm2 = volume_mm3.filter(|&v| v > 0.).and_then(|v| {
            let t = b.second_moments().as_ref()?.measured()?.value().value;
            Some([t.xx, t.yy, t.zz, t.xy, t.yz, t.zx].map(|x| x.get() / v))
        });
        let shape = Shape {
            volume_mm3,
            volume_issue,
            covariance_mm2,
            method: volume.map_or_else(|| "brep".into(), |m| format!("brep.{:?}", m.method())),
            numeric_error_mm3: volume.map(|q| q.numeric_error().get()),
            model_uncertainty_mm3: volume.map(|q| q.model_uncertainty().get()),
            bounds_mm: b
                .bbox()
                .measured()
                .map(|x| [xyz(x.value().min), xyz(x.value().max)]),
            bounds_kind: b.bbox().measured().map(|x| format!("{:?}", x.value().kind)),
            vertex_bounds_mm: b
                .vertex_box()
                .as_ref()
                .and_then(|v| v.measured())
                .map(|x| [xyz(x.value().min), xyz(x.value().max)]),
            area_mm2: b
                .area()
                .as_ref()
                .and_then(|q| q.measured())
                .map(|x| x.value().value.get()),
            centroid_mm: b
                .centroid()
                .as_ref()
                .and_then(|q| q.measured())
                .map(|x| xyz(x.value().value)),
            faces: Some(*b.faces()),
            triangles: None,
        };
        doc.bodies.push(Body {
            id: b.body().clone(),
            chain,
            kind: format!("{:?}", b.kind()).to_ascii_lowercase(),
            visible: *b.visible(),
            shape,
            edge_estimate: None,
        });
    }
    Ok(())
}
