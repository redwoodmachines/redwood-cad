//! One blind, normal extrusion from an immutable line ring, optionally
//! pierced by one circular through bore. No native solver or write-back.
#[path = "walls.rs"]
mod walls;
use super::{
    ANGLE, MM, check_frame, close, cross, dot, find, minus, one,
    rings::{self, ClosedRing, SketchCircle},
    rows, text, timeline, value, xyz,
};
use crate::scad_source::{Affine, BoundCsg, Csg, Dim, Node, Sweep, validate_polygon};
use anyhow::{Context, Result, bail, ensure};
use cadmpeg_ir::{CadIr, report::Severity, validate_neutral};
use serde::Serialize;
use serde_json::{Value, json, to_value};
use std::collections::{BTreeMap, BTreeSet};

type Xyz = [f64; 3];
pub(in crate::solidworks) const INPUT: &str = "extrude_length";

#[derive(Debug, Clone, Serialize)]
pub struct Bore {
    pub sketch_circle: SketchCircle,
    pub face_id: String,
    /// If populated, the saved face names only an index. The sole
    /// circular opening agrees geometrically, without a generator link.
    pub indexed_side: Option<u64>,
    pub center_mm: [f64; 2],
    pub radius_mm: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct Linear {
    pub configuration: String,
    pub sketch: String,
    pub extrude: String,
    pub length_id: String,
    pub length_name: String,
    /// The codec can identify an owned parameter without a scalar record.
    pub length_native_ref: Option<String>,
    pub length_mm: f64,
    pub axis: Xyz,
    pub x_axis: Xyz,
    pub boundary: ClosedRing,
    pub cap_faces: [String; 2],
    /// One explicitly named face per directed edge of the CCW ring.
    pub side_faces: Vec<String>,
    pub bore: Option<Bore>,
    pub construction_ids: Vec<String>,
    pub frozen_parameters: Vec<String>,
    pub frozen_relations: Vec<String>,
    pub max_sketch_delta_mm: f64,
}

fn literal(q: &Value, scope: &Value, owner: &str) -> Result<f64> {
    let token = owner
        .strip_prefix("sldprt:model:feature#")
        .context("invalid feature reference")?;
    let i = q["position"].as_u64().context("missing parameter slot")?;
    let neutral = &q["definition"]["value"];
    let scalar = value(&q["value"]["value"])?;
    let printed = text(&neutral["value"]["text"])?
        .strip_suffix("[mm]")
        .context("unsupported unit")?
        .parse::<f64>()?;
    ensure!(
        q["id"] == format!("sldprt:model:parameter#{token}:{i}")
            && q["scope"] == *scope
            && q["owner"] == json!({"kind":"feature","value":owner})
            && !text(&q["name"])?.contains('@')
            && q["kind"]
                == json!({"kind":"quantity","value":{"length":1,"mass":0,"angle":0,"time":0}})
            && q["value"]["kind"] == "number"
            && q["definition"]["kind"] == "expression"
            && neutral["kind"] == "neutral"
            && neutral["value"]["refs"] == json!([])
            && neutral["value"]["measures"] == json!([])
            && q["native_options"] == json!({})
            && q["source_settings"] == json!({})
            && (scalar - printed).abs() < 1e-10,
        "unsupported or inconsistent dimensional literal"
    );
    Ok(scalar)
}

fn constraints(d: &Value, key: &str, lane: &str, frozen: &BTreeSet<&str>) -> Result<Vec<String>> {
    let mut ids = BTreeSet::new();
    for q in rows(&d["sketch_constraints"])? {
        let id = text(&q["id"])?;
        let src = id
            .strip_prefix("sldprt:model:sketch-constraint#relation:")
            .context("unsupported constraint")?;
        let body = &q["relation"]["value"];
        let k = text(&body["kind"])?;
        let measure = one(&body["values"])?;
        let param = text(&measure["value"]["value"])?;
        let operands = rows(&body["operands"])?;
        let options = &q["native_options"];
        ensure!(
            q["sketch"] == key
                && ids.insert(id.to_owned())
                && src.starts_with(&format!("{lane}:"))
                && q["native_ref"] == format!("sldprt:feature-input:relation-instance#{src}")
                && q["source_settings"] == json!({})
                && q["relation"]["kind"] == "native"
                && matches!(
                    k,
                    "sldprt:sgPntPntDist" | "sldprt:sgPntLineDist" | "sldprt:sgLLDist"
                )
                && measure["kind"] == "length"
                && measure["value"]["kind"] == "parameter"
                && frozen.contains(param)
                && operands.len() == 2
                && options.as_object().is_some_and(|x| x.len() == 4),
            "unexpected sketch dependency"
        );
        // Preserve opaque indices exactly. Their relation to entity slots
        // is unknown, so no sketch dimension is exposed as a driver.
        for (i, op) in operands.iter().enumerate() {
            let k = &options[format!("sldprt:operand.{i}.kind")];
            let slot = &options[format!("sldprt:operand.{i}.index")];
            let tag = text(&k["value"]["value"])?;
            let n = slot["value"]["value"]
                .as_u64()
                .context("unresolved operand slot")?;
            ensure!(
                u16::from_str_radix(tag, 16).is_ok()
                    && *k == json!({"kind":"text","value":{"kind":"literal","value":tag}})
                    && *slot == json!({"kind":"integer","value":{"kind":"literal","value":n}})
                    && *op
                        == json!({"kind":"model","value":{"at":{"kind":"input"},"picks":{"kind":"named",
                "value":[{"native":{"codec":"sldprt","value":{"kind":"integers","value":[n]}},"target":{"kind":"native","value":{}}}]}}}),
                "unverified native operand"
            );
        }
    }
    Ok(ids.into_iter().collect())
}

pub(super) fn decode(d: &Value, g: &Value, product: &Value) -> Result<Linear> {
    let history = timeline(d, product, &one(&g["bodies"])?["id"], super::History::Prism)?;
    let sketch = one(&d["sketches"])?;
    let key = text(&sketch["id"])?;
    let owner = text(&sketch["owner"])?;
    let lane = text(&sketch["native_ref"])?
        .strip_prefix("sldprt:feature-input:resolved-features#")
        .context("missing sketch block")?;
    ensure!(
        history[4]["id"] == owner
            && history[4]["definition"]["operation"] == json!({"kind":"sketch","value":key})
            && key.starts_with(&format!("sldprt:model:sketch#markers:{lane}:"))
            && sketch["solve"] == json!({"status":"current"})
            && sketch["loops"] == json!([])
            && sketch["native_options"] == json!({})
            && sketch["source_settings"] == json!({}),
        "unsupported or stale sketch"
    );
    let (x_axis, axis) = check_frame(&history[..4], sketch)?;
    let op = &history[5]["definition"]["operation"];
    let extrude = text(&history[5]["id"])?;
    let id = text(&op["value"]["span"]["end"]["value"]["value"])?;
    ensure!(
        *op == json!({"kind":"extrude","value":{
            "direction":{"kind":"profile_normal"},"origin":{"kind":"profile_plane"},
            "output":{"body":{"kind":"solid"},"boolean":{"kind":"new_body"}},
            "profile":{"at":{"kind":"input"},"picks":{"kind":"named","value":[{"target":{"kind":"sketch","value":key}}]}},
            "span":{"kind":"between","start":{"kind":"at_origin"},"end":{"kind":"amount","value":{"kind":"parameter","value":id}}},
            "native_options":{},"source_settings":{}
        }}),
        "expected a normal, blind, full-sketch boss"
    );
    let driver = find(&d["parameters"], id)?;
    let length_mm = literal(driver, &product["id"], extrude)?;
    ensure!(
        driver["position"] == 0 && length_mm > 1e-6 && length_mm < 1e8,
        "invalid extrusion depth"
    );
    let mut frozen = BTreeSet::new();
    let mut names = BTreeSet::new();
    let mut scalar_refs = BTreeSet::new();
    for q in rows(&d["parameters"])? {
        if let Some(r) = q.get("native_ref") {
            let r = text(r)?;
            ensure!(
                r.starts_with(&format!("sldprt:feature-input:scalar#{lane}:"))
                    && scalar_refs.insert(r),
                "wrong native scalar"
            );
        }
        if q["id"] != id {
            literal(q, &product["id"], owner)?;
            ensure!(
                frozen.insert(text(&q["id"])?) && names.insert(text(&q["name"])?),
                "duplicate sketch dimension"
            );
        }
    }
    let frozen_relations = constraints(d, key, lane, &frozen)?;
    let entities = rows(&d["sketch_entities"])?;
    let entity_prefix = key.replacen(":sketch#", ":sketch-entity#", 1) + ":";
    let marker_prefix = format!("sldprt:feature-input:sketch-entity#{lane}:");
    ensure!(
        entities.iter().all(|q| q["sketch"] == key
            && q["id"]
                .as_str()
                .is_some_and(|s| s.starts_with(&entity_prefix))
            && q["native_ref"]
                .as_str()
                .is_some_and(|s| s.starts_with(&marker_prefix))),
        "wrong sketch entity source"
    );
    let primitives = rings::segments(key, entities)?;
    let boundary = rings::closed_ring(&primitives.lines)?;
    ensure!(
        primitives.circles.len() <= 1,
        "multiple unbound circular profiles"
    );
    let bore = primitives.circles.into_iter().next().map(|c| Bore {
        center_mm: c.center_mm,
        radius_mm: c.radius_mm,
        sketch_circle: c,
        face_id: String::new(),
        indexed_side: None,
    });
    let mut section = Linear {
        configuration: text(&d["configurations"][0]["name"])?.into(),
        sketch: key.into(),
        extrude: extrude.into(),
        length_id: id.into(),
        length_name: format!("{}@{}", text(&driver["name"])?, text(&history[5]["name"])?),
        length_native_ref: driver["native_ref"].as_str().map(str::to_owned),
        length_mm,
        axis,
        x_axis,
        boundary,
        cap_faces: Default::default(),
        side_faces: vec![],
        bore,
        construction_ids: primitives.construction_ids,
        frozen_parameters: frozen.into_iter().map(str::to_owned).collect(),
        frozen_relations,
        max_sketch_delta_mm: 0.,
    };
    walls::verify(&mut section, &d["names"], g)?;
    validate_polygon(&section.boundary.vertices_mm)?;
    if let Some(h) = &section.bore {
        ensure!(
            h.radius_mm > 1e-6
                && section
                    .boundary
                    .contains_disk(h.center_mm, h.radius_mm + 1e-6),
            "bore crosses boundary"
        );
    }
    Ok(section)
}

pub fn lift(ir: &CadIr) -> Result<Linear> {
    let d = &ir.design;
    ensure!(
        !ir.fragment
            && ir.model.product_definitions.len() == 1
            && ir.model.occurrences.is_empty()
            && ir.geometry.bodies.len() == 1
            && (5..=4099).contains(&ir.geometry.faces.len())
            && d.features.len() == 6
            && (1..=4096).contains(&d.parameters.len())
            && d.sketches.len() == 1
            && d.sketch_entities.len() <= 16384
            && d.sketch_constraints.len() <= 4096
            && d.configurations.len() == 1
            && d.evaluations.is_empty()
            && d.arrangements.is_empty()
            && d.programs.is_empty()
            && d.publications.is_empty()
            && d.spreadsheets.is_empty()
            && d.sheet_metal_rules.is_empty()
            && d.spatial_sketches.is_empty()
            && d.spatial_sketch_entities.is_empty()
            && d.spatial_sketch_constraints.is_empty(),
        "unsupported prismatic part"
    );
    let source = to_value(&ir.source)?;
    let primary = &source["identity"]["dialects"]["primary"];
    ensure!(
        text(&primary["dialect"])?.starts_with("sldprt:")
            && primary["admission"]["kind"] == "admitted",
        "unsupported source"
    );
    for f in validate_neutral(ir)?.findings {
        ensure!(f.severity < Severity::Error, "invalid shape: {}", f.message);
    }
    decode(
        &to_value(d)?,
        &to_value(&ir.geometry)?,
        &to_value(&ir.model.product_definitions[0])?,
    )
}

fn fixed(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}

impl Linear {
    fn world(&self, [u, v]: [f64; 2], end: bool) -> Xyz {
        let y = cross(self.axis, self.x_axis);
        let w = if end { self.length_mm } else { 0. };
        std::array::from_fn(|i| self.x_axis[i] * u + y[i] * v + self.axis[i] * w)
    }
    pub fn project(&self, source_hash: &str, length_mm: f64) -> Result<BoundCsg> {
        ensure!(
            length_mm > 1e-6 && length_mm < 1e8,
            "invalid prismatic length"
        );
        let [x, y, z] = self.x_axis;
        let (degrees, [c, s], axial) = match self.axis {
            [1., 0., 0.] => ([0., 90., 0.], [-z, y], x),
            [-1., 0., 0.] => ([0., -90., 0.], [z, y], x),
            [0., 1., 0.] => ([-90., 0., 0.], [x, -z], y),
            [0., -1., 0.] => ([90., 0., 0.], [x, z], y),
            [0., 0., 1.] => ([0.; 3], [x, y], z),
            [0., 0., -1.] => ([180., 0., 0.], [x, -y], z),
            _ => bail!("unsupported extrusion orientation"),
        };
        ensure!(
            axial == 0. && matches!([c, s], [0., 1.] | [0., -1.] | [1., 0.] | [-1., 0.]),
            "invalid sketch X"
        );
        let local = |[u, v]: [f64; 2]| [c * u - s * v, s * u + c * v];
        let vertices = self
            .boundary
            .vertices_mm
            .iter()
            .copied()
            .map(local)
            .collect::<Vec<_>>();
        validate_polygon(&vertices)?;
        let stock = Node::Sweep(Sweep::Polygon {
            vertices,
            height: Dim {
                value: length_mm,
                binding: Some(INPUT.into()),
            },
        });
        let mut formulas = BTreeMap::new();
        let shape = if let Some(q) = &self.bore {
            ensure!(
                q.radius_mm > 1e-6 && self.boundary.contains_disk(q.center_mm, q.radius_mm + 1e-6),
                "invalid hole"
            );
            const OVER: f64 = 1e-4;
            let [u, v] = local(q.center_mm);
            formulas.insert(
                "through_length".into(),
                Affine {
                    constant: 2. * OVER,
                    terms: BTreeMap::from([(INPUT.into(), 1.)]),
                },
            );
            let cut = Node::AnalyticCylinder {
                height: Dim {
                    value: length_mm + 2. * OVER,
                    binding: Some("expr:through_length".into()),
                },
                radius: fixed(q.radius_mm),
                center: false,
            };
            Node::Difference {
                base: Box::new(stock),
                tools: vec![Node::Translate {
                    offset: [fixed(u), fixed(v), fixed(-OVER)],
                    child: Box::new(cut),
                }],
            }
        } else {
            stock
        };
        Ok(BoundCsg {
            csg: Csg {
                source_sha256: source_hash.into(),
                root: Node::Rotate {
                    degrees: degrees.map(fixed),
                    child: Box::new(shape),
                },
            },
            formulas,
            inputs: BTreeMap::from([(INPUT.into(), length_mm)]),
        })
    }
}
