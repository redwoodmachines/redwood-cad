//! Two explicit, opposed sketch extrusions with one supported joined body.
//! The two extents are exposed only after comparing the pre-join state and
//! the entire final boundary against the distinct decoded sketch regions.
use super::{
    rings::{ClosedRing, closed_rings, segments},
    *,
};
use crate::scad_source::{Affine, BoundCsg, Csg, Dim, Node};
use std::collections::BTreeMap;
#[path = "grid.rs"]
mod grid;

pub(in crate::solidworks) const BASE: &str = "base_depth";
pub(in crate::solidworks) const BOSS: &str = "join_depth";
// Smaller than a micron in millimetres, but comfortably above the accepted
// alignment and kernel tolerances. Do not assume tangencies are intentional.
const MIN: f64 = 1.0e-6;
const MAX: f64 = 1.0e6;
type Box3 = [[f64; 3]; 2];

#[derive(Debug, Clone, Serialize)]
pub struct Layer {
    pub feature_id: String,
    pub depth_id: String,
    pub depth_mm: f64,
    pub scalar_ref: Option<String>,
    pub sketch_id: String,
    pub sketch_feature_id: String,
    pub x_axis: [f64; 3],
    pub normal: [f64; 3],
    pub support_pick_unread: bool,
    pub contours: Vec<ClosedRing>,
    pub construction_ids: Vec<String>,
    pub frozen_parameters: Vec<String>,
    pub frozen_constraints: Vec<String>,
}
#[derive(Debug, Clone, Serialize)]
pub struct Stack {
    pub configuration: String,
    pub base: Layer,
    pub bosses: Layer,
    pub stock_boundary: grid::Witness,
    pub joined_boundary: grid::Witness,
}

fn axis(x: [f64; 3]) -> Result<usize> {
    let i = x
        .iter()
        .position(|n| n.abs() == 1.)
        .context("nonprincipal direction")?;
    ensure!(
        x.iter().filter(|&&n| n == 0.).count() == 2,
        "nonprincipal direction"
    );
    Ok(i)
}
fn plane(datums: &[&Value], s: &Value, join: bool) -> Result<([f64; 3], [f64; 3], bool)> {
    let p = &s["plane"];
    let allowed = json!([{"reference":{"kind":"picks","value":{"at":{"kind":"input"},"picks":{"kind":"unread"}}}}]);
    if join && p["inputs"] == allowed {
        let f = &p["resolved"];
        let x = xyz(&f["x_axis"])?;
        let y = xyz(&f["y_axis"])?;
        let n = xyz(&f["z_axis"])?;
        ensure!(
            p["kind"] == "placed"
                && p["resolved_in"] == json!({})
                && p["after"] == json!([])
                && xyz(&f["origin"])? == [0.; 3]
                && axis(x)? != axis(y)?
                && cross(x, y) == n,
            "stale or oblique common plane"
        );
        Ok((x, n, true))
    } else {
        let (x, n) = check_frame(datums, s)?;
        Ok((x, n, false))
    }
}
fn layer(d: &Value, history: &[&Value], join: bool) -> Result<Layer> {
    let index = if join { 6 } else { 4 };
    let (sketch, feature) = (history[index], history[index + 1]);
    let name = text(&feature["id"])?;
    let sop = &sketch["definition"]["operation"];
    let id = text(&sop["value"])?;
    let s = find(&d["sketches"], id)?;
    ensure!(
        sop == &json!({"kind":"sketch","value":id})
            && s["owner"] == sketch["id"]
            && s["solve"] == json!({"status":"current"})
            && s["loops"] == json!([])
            && s["native_options"] == json!({})
            && s["source_settings"] == json!({}),
        "unsupported sketch state"
    );
    let (x_axis, normal, unread) = plane(&history[..4], s, join)?;
    let op = &feature["definition"]["operation"];
    let operand = text(&op["value"]["span"]["end"]["value"]["value"])?;
    let boolean = if join {
        json!({"kind":"apply","op":{"kind":"join"},"targets":{"at":{"kind":"input"},"kind":"selected","picks":{"kind":"unread"}}})
    } else {
        json!({"kind":"new_body"})
    };
    let expected = json!({"kind":"extrude","value":{
        "direction":{"kind":"profile_normal"},"origin":{"kind":"profile_plane"},
        "native_options":{},"source_settings":{},"output":{"body":{"kind":"solid"},"boolean":boolean},
        "profile":{"at":{"kind":"input"},"picks":{"kind":"named","value":[{"target":{"kind":"sketch","value":id}}]}},
        "span":{"end":{"kind":"amount","value":{"kind":"parameter","value":operand}},"kind":"between","start":{"kind":"at_origin"}}
    }});
    ensure!(op == &expected, "unresolved, reversed or offset extrusion");
    ensure!(
        rows(&d["parameters"])?
            .iter()
            .filter(|p| p["owner"]["value"] == name)
            .count()
            == 1,
        "additional extrusion controls"
    );
    let depth_mm = literal_dimension(d, operand, name, 0, false, false, false)?;
    ensure!(depth_mm > MIN && depth_mm < MAX, "invalid extent");
    let entry = find(&d["parameters"], operand)?;
    let entity = segments(id, rows(&d["sketch_entities"])?)?;
    ensure!(
        entity.circles.is_empty() && entity.lines.len() <= 1024,
        "unsupported closed contour"
    );
    let contours = closed_rings(&entity.lines)?;
    ensure!(
        !contours.is_empty() && (join || contours.len() == 1),
        "expected one base profile"
    );
    let frozen_constraints = rows(&d["sketch_constraints"])?
        .iter()
        .filter(|c| c["sketch"] == id)
        .map(|c| Ok(text(&c["id"])?.to_owned()))
        .collect::<Result<_>>()?;
    let frozen_parameters = rows(&d["parameters"])?
        .iter()
        .filter(|q| q["owner"]["kind"] == "feature" && q["owner"]["value"] == sketch["id"])
        .map(|q| Ok(text(&q["id"])?.to_owned()))
        .collect::<Result<_>>()?;
    Ok(Layer {
        feature_id: name.into(),
        depth_id: operand.into(),
        depth_mm,
        scalar_ref: entry
            .get("native_ref")
            .map(text)
            .transpose()?
            .map(str::to_owned),
        sketch_id: id.into(),
        sketch_feature_id: text(&sketch["id"])?.into(),
        x_axis,
        normal,
        support_pick_unread: unread,
        contours,
        construction_ids: entity.construction_ids,
        frozen_parameters,
        frozen_constraints,
    })
}

impl Layer {
    fn solid(&self, ring: &ClosedRing, h: f64) -> Result<Box3> {
        ensure!(
            h > MIN && h < MAX && ring.vertices_mm.len() == 4,
            "nonrectangular or degenerate extent"
        );
        let n = axis(self.normal)?;
        let (x, y) = (self.x_axis, cross(self.normal, self.x_axis));
        let mut low = [f64::INFINITY; 3];
        let mut high = [-f64::INFINITY; 3];
        let mut corners = Vec::new();
        for &[u, v] in &ring.vertices_mm {
            let p: [f64; 3] = std::array::from_fn(|i| x[i] * u + y[i] * v);
            corners.push(p);
            for i in 0..3 {
                ensure!(p[i].abs() < MAX, "out-of-domain sketch");
                low[i] = low[i].min(p[i]);
                high[i] = high[i].max(p[i]);
            }
        }
        let [a, b] = [(n + 1) % 3, (n + 2) % 3];
        ensure!(
            high[a] - low[a] > MIN && high[b] - low[b] > MIN,
            "unresolved rectangular section"
        );
        let mut bits = Vec::new();
        for p in corners {
            let mut mask = 0usize;
            for i in [a, b] {
                if (p[i] - high[i]).abs() <= MM {
                    mask |= 1 << i
                } else {
                    ensure!((p[i] - low[i]).abs() <= MM, "oblique boundary")
                }
            }
            bits.push(mask);
        }
        ensure!(
            bits.iter().collect::<BTreeSet<_>>().len() == 4
                && bits
                    .iter()
                    .zip(bits.iter().cycle().skip(1))
                    .all(|(a, b)| (a ^ b).count_ones() == 1),
            "crossed or duplicate corner"
        );
        low[n] = 0.0f64.min(h * self.normal[n]);
        high[n] = 0.0f64.max(h * self.normal[n]);
        Ok([low, high])
    }
}

fn boxes(stock_layer: &Layer, bosses: &Layer, base: f64, join: f64) -> Result<Vec<Box3>> {
    let n = axis(stock_layer.normal)?;
    ensure!(
        stock_layer.contours.len() == 1
            && !bosses.contours.is_empty()
            && stock_layer.normal == bosses.normal.map(|x| -x),
        "extrusions must oppose"
    );
    let stock = stock_layer.solid(&stock_layer.contours[0], base)?;
    let mut out = vec![stock];
    for ring in &bosses.contours {
        let body = bosses.solid(ring, join)?;
        let axes = [(n + 1) % 3, (n + 2) % 3];
        ensure!(
            axes.iter()
                .all(|&i| body[0][i] > stock[0][i] + MIN && body[1][i] < stock[1][i] - MIN),
            "boss crosses or touches a stock edge"
        );
        for existing in &out[1..] {
            ensure!(
                axes.iter().any(
                    |&i| body[0][i] > existing[1][i] + MIN || existing[0][i] > body[1][i] + MIN
                ),
                "bosses overlap or touch"
            );
        }
        out.push(body);
    }
    Ok(out)
}
impl Stack {
    pub fn boxes(&self, base: f64, join: f64) -> Result<Vec<Box3>> {
        boxes(&self.base, &self.bosses, base, join)
    }
    pub fn project(&self, hash: &str, updates: &BTreeMap<String, f64>) -> Result<BoundCsg> {
        let mut inputs = BTreeMap::from([
            (BASE.to_owned(), self.base.depth_mm),
            (BOSS.to_owned(), self.bosses.depth_mm),
        ]);
        for (key, value) in updates {
            *inputs.get_mut(key).context("unknown or frozen control")? = *value;
        }
        let n = axis(self.base.normal)?;
        let mut terms = BTreeMap::new();
        let mut parts = Vec::new();
        let fixed = |value| Dim {
            value,
            binding: None,
        };
        for (i, [low, high]) in self
            .boxes(inputs[BASE], inputs[BOSS])?
            .into_iter()
            .enumerate()
        {
            let key = if i == 0 { BASE } else { BOSS };
            let mut size = std::array::from_fn(|i| fixed(high[i] - low[i]));
            size[n] = Dim {
                value: inputs[key],
                binding: Some(key.into()),
            };
            let mut offset = low.map(fixed);
            if low[n] < 0. {
                let id = format!("origin_{key}");
                terms.insert(
                    id.clone(),
                    Affine {
                        constant: 0.,
                        terms: BTreeMap::from([(key.into(), -1.)]),
                    },
                );
                offset[n].binding = Some(format!("expr:{id}"));
            }
            parts.push(Node::Translate {
                offset,
                child: Box::new(Node::Cube {
                    size,
                    center: false,
                }),
            });
        }
        Ok(BoundCsg {
            csg: Csg {
                source_sha256: hash.into(),
                root: Node::Union(parts),
            },
            inputs,
            formulas: terms,
        })
    }
}

pub fn candidate(ir: &CadIr) -> Result<Stack> {
    let design = &ir.design;
    ensure!(
        !ir.fragment
            && ir.model.product_definitions.len() == 1
            && ir.model.occurrences.is_empty()
            && ir.geometry.bodies.len() == 1
            && (10..=2048).contains(&ir.geometry.faces.len())
            && design.features.len() == 8
            && design.sketches.len() == 2
            && design.evaluations.len() == 1
            && design.parameters.len() <= 4096
            && design.sketch_entities.len() <= 4096
            && design.sketch_constraints.len() <= 4096
            && design.arrangements.is_empty()
            && design.programs.is_empty()
            && design.publications.is_empty()
            && design.spreadsheets.is_empty()
            && design.sheet_metal_rules.is_empty()
            && design.spatial_sketches.is_empty()
            && design.spatial_sketch_constraints.is_empty()
            && design.spatial_sketch_entities.is_empty(),
        "expected two explicit extrusions and one saved solid"
    );
    let source = to_value(&ir.source)?;
    let primary = &source["identity"]["dialects"]["primary"];
    ensure!(
        text(&primary["dialect"])?.starts_with("sldprt:")
            && primary["admission"]["kind"] == "admitted",
        "unsupported native source"
    );
    for f in validate_neutral(ir)?.findings {
        ensure!(
            f.severity < Severity::Error,
            "native validation: {}",
            f.message
        );
    }
    let d = to_value(design)?;
    let product = to_value(&ir.model.product_definitions[0])?;
    let body = to_value(&ir.geometry.bodies[0].id)?;
    let history = timeline(&d, &product, &body, History::Opposed)?;
    let base = layer(&d, &history, false)?;
    let bosses = layer(&d, &history, true)?;
    ensure!(
        base.sketch_id != bosses.sketch_id
            && base.depth_id != bosses.depth_id
            && rows(&d["parameters"])?.len()
                == base.frozen_parameters.len() + bosses.frozen_parameters.len() + 2
            && rows(&d["sketch_entities"])?
                .iter()
                .all(|v| v["sketch"] == base.sketch_id || v["sketch"] == bosses.sketch_id)
            && rows(&d["sketch_constraints"])?.len()
                == base.frozen_constraints.len() + bosses.frozen_constraints.len(),
        "overlapping or incomplete sketch identities"
    );
    let cfg = text(&d["configurations"][0]["id"])?;
    let e = one(&d["evaluations"])?;
    ensure!(
        e["scope"] == product["id"]
            && e["configuration"] == cfg
            && e["status"] == "current"
            && e["of"]
                == json!({"kind":"state","value":{"kind":"after","value":{"kind":"feature","value":base.feature_id}}})
            && e["content"]["base"]
                == json!({"kind":"current","value":d["scopes"][0]["current"][0]["at"]}),
        "stale or unrelated pre-join evaluation"
    );
    let boxes = boxes(&base, &bosses, base.depth_mm, bosses.depth_mm)?;
    let geometry = to_value(&ir.geometry)?;
    let stock = grid::rolled_back(&geometry, &e["content"]["delta"])?;
    let stock_boundary = grid::verify(&stock, &boxes[..1]).context("pre-join boundary")?;
    let joined_boundary = grid::verify(&geometry, &boxes).context("joined boundary")?;
    Ok(Stack {
        configuration: cfg.into(),
        base,
        bosses,
        stock_boundary,
        joined_boundary,
    })
}
