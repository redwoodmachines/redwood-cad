//! Geometry-only candidate retrieval. Never assigns identity or authorizes writes.
//! Assumes a common scale and axis alignment up to proper signed axis permutations.
use crate::model::{Body, Point, Shape};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum Cue {
    SpatialEdges,
    Extents,
    CentreOffset,
    Area,
    Covariance,
}
const ROTATIONS: [(f64, [usize; 3]); 6] = [
    (1., [0, 1, 2]),
    (1., [1, 2, 0]),
    (1., [2, 0, 1]),
    (-1., [1, 0, 2]),
    (-1., [0, 2, 1]),
    (-1., [2, 1, 0]),
];
pub const CHOICES: [Cue; 5] = [
    Cue::SpatialEdges,
    Cue::Extents,
    Cue::CentreOffset,
    Cue::Area,
    Cue::Covariance,
];
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Policy {
    pub cues: Vec<Cue>,
    pub centre_floor_mm: f64,
}
impl Default for Policy {
    fn default() -> Self {
        Self {
            cues: vec![],
            centre_floor_mm: 0.10,
        }
    }
}

fn close(a: f64, b: f64, abs: f64, rel: f64) -> bool {
    (a - b).abs() <= abs + rel * a.abs().max(b.abs())
}
fn size(s: &Shape) -> Option<Point> {
    let [l, h] = s.bounds_mm?;
    Some(std::array::from_fn(|i| h[i] - l[i]))
}
fn offset(s: &Shape) -> Option<Point> {
    let [l, h] = s.bounds_mm?;
    let c = s.centroid_mm?;
    Some(std::array::from_fn(|i| c[i] - (l[i] + h[i]) * 0.5))
}

fn tensor([x, y, z, xy, yz, zx]: [f64; 6]) -> [Point; 3] {
    [[x, xy, zx], [xy, y, yz], [zx, yz, z]]
}

impl Policy {
    /// Explore one change at a time. Evaluate scores outside the matcher.
    pub fn neighbors(&self) -> Vec<Self> {
        let mut out = vec![];
        for cue in CHOICES {
            if !self.cues.contains(&cue) {
                let mut proposed = self.clone();
                proposed.cues.push(cue);
                out.push(proposed);
            }
        }
        if self.cues.contains(&Cue::CentreOffset) {
            for floor in [0.05, 0.025, 0.0125, 0.00625] {
                if floor < self.centre_floor_mm {
                    out.push(Self {
                        centre_floor_mm: floor,
                        ..self.clone()
                    });
                }
            }
        }
        out
    }
    pub fn shape<'a>(&self, b: &'a Body) -> &'a Shape {
        if self.cues.contains(&Cue::SpatialEdges)
            && let Some(estimate) = b.edge_estimate.as_ref()
        {
            return estimate;
        }
        &b.shape
    }
    pub fn matches(&self, a: &Body, b: &Body) -> bool {
        let (a, b) = (self.shape(a), self.shape(b));
        if !a
            .volume_mm3
            .zip(b.volume_mm3)
            .is_some_and(|(x, y)| close(x, y, 0.01, 0.02))
        {
            return false;
        }
        if self.cues.contains(&Cue::Area)
            && !a
                .area_mm2
                .zip(b.area_mm2)
                .is_some_and(|(x, y)| close(x, y, 0.01, 0.01))
        {
            return false;
        }
        if !self
            .cues
            .iter()
            .any(|c| matches!(c, Cue::Extents | Cue::CentreOffset | Cue::Covariance))
        {
            return true;
        }
        let (Some(sa), Some(sb)) = (size(a), size(b)) else {
            return false;
        };
        // All enabled cues must agree under the SAME rotation. A reflection
        // is a distinct part unless some proper rotation gives the same evidence.
        for (parity, p) in ROTATIONS {
            if self.cues.contains(&Cue::Extents)
                && !(0..3).all(|i| close(sa[i], sb[p[i]], 0.12, 0.002))
            {
                continue;
            }
            for u in [-1., 1.] {
                for v in [-1., 1.] {
                    let sign = [u, v, parity * u * v];
                    if self.cues.contains(&Cue::CentreOffset) {
                        let Some((x, y)) = offset(a).zip(offset(b)) else {
                            return false;
                        };
                        if !(0..3)
                            .all(|i| close(x[i], sign[i] * y[p[i]], self.centre_floor_mm, 0.005))
                        {
                            continue;
                        }
                    }
                    if self.cues.contains(&Cue::Covariance) {
                        let Some((x, y)) = a.covariance_mm2.zip(b.covariance_mm2) else {
                            return false;
                        };
                        let (x, y) = (tensor(x), tensor(y));
                        if !(0..3).all(|i| {
                            (0..3).all(|j| {
                                let tolerance = 0.01 + 0.0075 * (x[i][i] * x[j][j]).abs().sqrt();
                                close(x[i][j], sign[i] * sign[j] * y[p[i]][p[j]], tolerance, 0.)
                            })
                        }) {
                            continue;
                        }
                    }
                    return true;
                }
            }
        }
        false
    }
}

use crate::model::Document;
use std::collections::BTreeMap;

/// An alternative to a hard centre threshold. A file may be a single object,
/// a set of objects or a supplier assembly containing the requested component.
#[derive(Debug, Clone)]
pub struct Evidence(Vec<(Shape, Site)>);

#[derive(Debug, Clone, Serialize)]
pub struct Site {
    pub sha256: String,
    pub method: String,
    /// A missing body denotes a sum across the visible parts.
    pub body: Option<String>,
    pub occurrence: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Candidate {
    pub key: String,
    pub discrepancy: f64,
    pub evidence: [Site; 2],
    pub missing_volume: bool,
}

fn aggregate(parts: &[Shape]) -> Option<Shape> {
    let mut volume = 0.;
    let mut first = [0.; 3];
    let mut second = [0.; 6];
    let mut bounds = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
    let mut area = 0.;
    let cells = [(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (2, 0)];
    for shape in parts {
        let v = shape.volume_mm3?;
        let c = shape.centroid_mm?;
        let cov = shape.covariance_mm2?;
        let [min, max] = shape.bounds_mm?;
        area += shape.area_mm2?;
        volume += v;
        for i in 0..3 {
            first[i] += v * c[i];
            bounds[0][i] = bounds[0][i].min(min[i]);
            bounds[1][i] = bounds[1][i].max(max[i]);
        }
        for (k, &(i, j)) in cells.iter().enumerate() {
            second[k] += v * (cov[k] + c[i] * c[j]);
        }
    }
    if volume <= 0. {
        return None;
    }
    let c = first.map(|s| s / volume);
    let cov = std::array::from_fn(|k| {
        let (i, j) = cells[k];
        second[k] / volume - c[i] * c[j]
    });
    Some(Shape {
        method: "body_sum_assuming_no_overlap".into(),
        volume_mm3: Some(volume),
        area_mm2: Some(area),
        centroid_mm: Some(c),
        covariance_mm2: Some(cov),
        bounds_mm: Some(bounds),
        ..Default::default()
    })
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / a.abs().max(b.abs()).max(1e-9)
}
fn extent_intervals(s: &Shape) -> Option<[(f64, f64); 3]> {
    let mut high = size(s)?;
    let mut low = if s.bounds_kind.as_deref() == Some("Conservative") {
        let [l, h] = s.vertex_bounds_mm?;
        std::array::from_fn(|i| h[i] - l[i])
    } else {
        high
    };
    high.sort_by(f64::total_cmp);
    low.sort_by(f64::total_cmp);
    Some(std::array::from_fn(|i| (low[i], high[i])))
}
fn extent_compatible(a: &Shape, b: &Shape) -> Option<bool> {
    let x = extent_intervals(a)?;
    let y = extent_intervals(b)?;
    Some((0..3).all(|i| {
        let low = x[i].0.max(y[i].0);
        let high = x[i].1.min(y[i].1);
        low <= high || close(low, high, 0.10, 0.005)
    }))
}
fn discrepancy(a: &Shape, b: &Shape) -> Option<f64> {
    let area = rel(a.area_mm2?, b.area_mm2?);
    if area > 0.015 {
        return None;
    }
    let (Some(v), Some(w)) = (a.volume_mm3, b.volume_mm3) else {
        // A shell with unclear winding can still give useful area and extent evidence.
        if area > 0.005 || !extent_compatible(a, b)? {
            return None;
        }
        return Some(0.01 + area);
    };
    let volume = rel(v, w);
    if volume > 0.02 {
        return None;
    }
    let x = tensor(a.covariance_mm2?);
    let y = tensor(b.covariance_mm2?);
    let (sa, sb, ca, cb) = (size(a)?, size(b)?, offset(a)?, offset(b)?);
    let mut best = f64::INFINITY;
    for (parity, p) in ROTATIONS {
        for u in [-1., 1.] {
            for s in [-1., 1.] {
                let sign = [u, s, parity * u * s];
                let mut error: f64 = 0.;
                for i in 0..3 {
                    // Signed offsets discriminate mirror images. When the two
                    // enclosing boxes differ, discount the discrepancy they explain.
                    let shifted = (ca[i] - sign[i] * cb[p[i]]).abs();
                    let slack = (sa[i] - sb[p[i]]).abs() / 2.;
                    error = error.max((shifted - slack).max(0.) / sa[i].max(sb[p[i]]).max(1e-6));
                    for j in 0..=i {
                        let scale = (x[i][i].max(y[p[i]][p[i]]) * x[j][j].max(y[p[j]][p[j]]))
                            .abs()
                            .sqrt()
                            .max(1e-6);
                        error =
                            error.max((x[i][j] - sign[i] * sign[j] * y[p[i]][p[j]]).abs() / scale);
                    }
                }
                best = best.min(error);
            }
        }
    }
    (best <= 0.025).then_some(best.max(volume).max(area))
}

impl Evidence {
    pub fn of(doc: &Document) -> Self {
        let site = |shape: &Shape, body: Option<&Body>| Site {
            sha256: doc.source_sha256.clone(),
            method: shape.method.clone(),
            body: body.map(|b| b.id.clone()),
            occurrence: body.map(|b| b.chain.clone()).unwrap_or_default(),
        };
        let mut list: Vec<_> = doc
            .bodies
            .iter()
            .filter(|b| b.visible != Some(false) && matches!(b.kind.as_str(), "solid" | "mesh"))
            .map(|b| {
                let shape = b.edge_estimate.as_ref().unwrap_or(&b.shape);
                (shape.clone(), site(shape, Some(b)))
            })
            .collect();
        if list.len() > 1
            && let Some(group) = aggregate(&list.iter().map(|(s, _)| s.clone()).collect::<Vec<_>>())
        {
            let record = site(&group, None);
            list.push((group, record));
        }
        Self(list)
    }
    pub fn has_measurements(&self) -> bool {
        self.0
            .iter()
            .any(|(s, _)| s.area_mm2.is_some() && s.bounds_mm.is_some())
    }
    pub fn suggest(&self, others: &BTreeMap<String, Self>) -> Vec<Candidate> {
        self.suggest_except(others, None)
    }
    pub fn suggest_except(
        &self,
        others: &BTreeMap<String, Self>,
        excluded: Option<&str>,
    ) -> Vec<Candidate> {
        let mut suggestions = vec![];
        for (key, other) in others {
            if Some(key.as_str()) == excluded {
                continue;
            }
            let mut best = None;
            for (a, src) in &self.0 {
                for (b, dest) in &other.0 {
                    if let Some(discrepancy) = discrepancy(a, b)
                        && best
                            .as_ref()
                            .is_none_or(|c: &Candidate| c.discrepancy > discrepancy)
                    {
                        best = Some(Candidate {
                            key: key.clone(),
                            discrepancy,
                            evidence: [src.clone(), dest.clone()],
                            missing_volume: a.volume_mm3.is_none() || b.volume_mm3.is_none(),
                        });
                    }
                }
            }
            if let Some(c) = best {
                suggestions.push(c);
            }
        }
        suggestions.sort_by(|x, y| x.discrepancy.total_cmp(&y.discrepancy));
        if let Some(first) = suggestions.first() {
            let limit = (2. * first.discrepancy).max(0.0005);
            suggestions.retain(|c| c.discrepancy <= limit);
        }
        suggestions
    }
}

/// A unique one-way result can be an accidental substitute for a missing file.
/// Test each destination against the whole source pool before suggesting a pair.
pub struct ReverseIndex(BTreeMap<String, Vec<Candidate>>);
impl ReverseIndex {
    pub fn new(queries: &BTreeMap<String, Evidence>, options: &BTreeMap<String, Evidence>) -> Self {
        Self(
            options
                .iter()
                .map(|(key, item)| (key.clone(), item.suggest(queries)))
                .collect(),
        )
    }
    pub fn reciprocal(&self, source: &str, candidates: &[Candidate]) -> bool {
        let [only] = candidates else { return false };
        self.0
            .get(&only.key)
            .is_some_and(|back| back.len() == 1 && back[0].key == source)
    }
    pub fn alternatives(&self, key: &str) -> Vec<&str> {
        self.0
            .get(key)
            .into_iter()
            .flatten()
            .map(|c| c.key.as_str())
            .collect()
    }
}
