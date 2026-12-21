//! Diagnostic only. A mismatch can expose the wrong mesh even when summary
//! properties or a full set of vertices coincide. A pass says nothing about
//! interiors of faces, unmeasured edges, topology or design intent.
use crate::{
    digest,
    landmarks::{SURFACE_TOLERANCE, near_triangle},
    mesh::stl_triangles,
    model::Point,
};
use anyhow::{Result, anyhow, ensure};
use cadmpeg_ir::{
    Codec, DecodeOptions,
    eval::{admission::EvaluationAdmission, model_curve_point_by_id},
    index::ModelIndex,
    topology::EdgeCarrier,
};
use serde::Serialize;
use std::io::Cursor;

type Triangle = [Point; 3];

// Bounding volume hierarchy. Each leaf indexes a contiguous chunk of the
// original triangle array. Bounds rule out distant triangles before testing.
struct Node {
    lo: Point,
    hi: Point,
    split: Option<Box<[Node; 2]>>,
}
impl Node {
    fn build(tris: &mut [Triangle]) -> Self {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in tris.iter().flatten() {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        let split = if tris.len() > 16 {
            let width = |i: usize| hi[i] - lo[i];
            let mut axis = 0;
            for i in [1, 2] {
                if width(i) > width(axis) {
                    axis = i;
                }
            }
            let middle = tris.len() / 2;
            let center = |t: &Triangle| t[0][axis] + t[1][axis] + t[2][axis];
            tris.select_nth_unstable_by(middle, |a, b| center(a).total_cmp(&center(b)));
            let (left, right) = tris.split_at_mut(middle);
            Some(Box::new([Self::build(left), Self::build(right)]))
        } else {
            None
        };
        Self { lo, hi, split }
    }
    fn covers(&self, tris: &[Triangle], point: Point) -> bool {
        if (0..3).any(|i| {
            point[i] < self.lo[i] - SURFACE_TOLERANCE || point[i] > self.hi[i] + SURFACE_TOLERANCE
        }) {
            return false;
        }
        if let Some(split) = &self.split {
            let (left, right) = tris.split_at(tris.len() / 2);
            split[0].covers(left, point) || split[1].covers(right, point)
        } else {
            tris.iter().any(|tri| near_triangle(point, *tri))
        }
    }
}

#[derive(Serialize)]
pub struct Miss {
    pub edge: String,
    pub parameter_fraction: f64,
    pub point_mm: Point,
}
#[derive(Serialize)]
pub struct Assessment {
    pub step_sha256: String,
    pub stl_sha256: String,
    pub tolerance_mm: f64,
    pub triangles: usize,
    pub total_edges: usize,
    pub sampled_edges: usize,
    pub sampled_points: usize,
    pub missed_points: usize,
    pub examples: Vec<Miss>,
    pub outcome: &'static str,
}

pub fn check(step: &[u8], mesh: &[u8]) -> Result<Assessment> {
    let decoded = cadmpeg_codec_step::StepCodec::default()
        .decode(
            &mut Cursor::new(step),
            &DecodeOptions {
                policy: cadmpeg_core::decode::DecodePolicy::service(),
                ..Default::default()
            },
        )
        .map_err(|e| anyhow!("{e}"))?;
    let ir = decoded.ir();
    ensure!(
        ir.geometry.bodies.len() == 1 && ir.model.occurrences.is_empty(),
        "expected a single body without assembly placements"
    );
    let mut tris = stl_triangles(mesh)?.collect::<Vec<_>>();
    ensure!(
        !tris.is_empty()
            && tris
                .iter()
                .flatten()
                .flatten()
                .all(|x| x.is_finite() && x.abs() <= 1e9),
        "invalid triangle coordinates"
    );
    let tree = Node::build(&mut tris);
    let idx = ModelIndex::new_model_only(ir);
    let mut result = Assessment {
        step_sha256: digest(step),
        stl_sha256: digest(mesh),
        tolerance_mm: SURFACE_TOLERANCE,
        triangles: tris.len(),
        total_edges: ir.geometry.edges.len(),
        sampled_edges: 0,
        sampled_points: 0,
        missed_points: 0,
        examples: vec![],
        outcome: "insufficient_evidence",
    };
    for edge in ir.geometry.edges.iter().take(4096) {
        let EdgeCarrier::Bounded(curve, range) = &edge.carrier else {
            continue;
        };
        let [a, b] = range.endpoints();
        if a == b {
            continue;
        }
        let mut checked = false;
        for fraction in [0.25, 0.50, 0.75] {
            let parameter = a * (1. - fraction) + b * fraction;
            let Ok(p) =
                model_curve_point_by_id(EvaluationAdmission::Standard, &idx, curve, parameter)
            else {
                continue;
            };
            let p = p.get();
            let point = [p.x, p.y, p.z];
            checked = true;
            result.sampled_points += 1;
            if !tree.covers(&tris, point) {
                result.missed_points += 1;
                if result.examples.len() < 12 {
                    result.examples.push(Miss {
                        edge: edge.id.to_string(),
                        parameter_fraction: fraction,
                        point_mm: point,
                    });
                }
            }
        }
        result.sampled_edges += usize::from(checked);
    }
    if result.missed_points > 0 {
        result.outcome = "edge_sample_disagreement";
    } else if result.sampled_points > 0 {
        result.outcome = "within_sample_tolerance";
    }
    Ok(result)
}
