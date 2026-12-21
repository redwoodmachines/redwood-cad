//! Compile exact indexed convex sections to native FreeCAD ruled solids.
use super::{
    Feature, Field, Length, MIN, Plan, Pose, Wire, matrix, profile, profile_fields::Guard,
};
use crate::scad_source::{Sweep, support};
use anyhow::{Context, Result, ensure};
use std::collections::BTreeMap;
impl Plan<'_> {
    pub(super) fn sweep_feature(&mut self, s: &Sweep, pose: Pose) -> Result<String> {
        match s {
            Sweep::Radial {
                facets,
                centers,
                stations,
            } => {
                ensure!(
                    (3..=4096).contains(facets) && (2..=512).contains(&stations.len()),
                    "invalid radial sweep dimensions"
                );
                let signature = support(*facets, centers)?;
                ensure!(
                    signature.len().saturating_mul(stations.len()) <= 65_536,
                    "excessive sweep complexity"
                );
                ensure!(
                    stations
                        .iter()
                        .all(|[z, r]| z.value.is_finite() && r.value > MIN && r.value.is_finite()),
                    "invalid station"
                );
                ensure!(
                    stations
                        .windows(2)
                        .all(|a| a[1][0].value - a[0][0].value > MIN),
                    "stations must increase strictly"
                );
                let mut axes = Vec::new();
                for [x, y] in centers {
                    axes.push([self.length(x)?, self.length(y)?]);
                }
                let active = signature
                    .iter()
                    .map(|(i, _)| *i)
                    .collect::<std::collections::BTreeSet<_>>();
                ensure!(
                    active.len() == centers.len(),
                    "ambiguous or inactive sweep center"
                );
                let mut sequence = Vec::new();
                for &(i, _) in &signature {
                    if sequence.last() != Some(&i) {
                        sequence.push(i);
                    }
                }
                if sequence.len() > 1 && sequence.last() == sequence.first() {
                    sequence.pop();
                }
                ensure!(sequence.len() == centers.len(), "interleaved hull supports");
                for (&a, &b) in sequence.iter().zip(sequence.iter().cycle().skip(1)) {
                    if a != b {
                        fixed_direction(&axes[a], &axes[b])?;
                    }
                }
                let mut sections = Vec::new();
                for [z, r] in stations {
                    let mut at = pose.clone();
                    at.advance(2, &self.length(z)?, 1.);
                    if centers.len() == 1 {
                        for (i, d) in axes[0].iter().enumerate() {
                            at.advance(i, d, 1.);
                        }
                        sections.push(self.section(r, *facets, at)?);
                    } else {
                        let radius = self.radius(r)?;
                        let mut points = Vec::with_capacity(signature.len());
                        for &(id, d) in &signature {
                            let mut point = at.clone();
                            for i in 0..2 {
                                point.advance(i, &axes[id][i], 1.);
                                point.advance(i, &radius, d[i]);
                            }
                            points.push(point.translation);
                        }
                        let guard = Guard {
                            centers: axes.clone(),
                            radius,
                            facets: *facets,
                            signature: signature.clone(),
                        };
                        let wire = Wire {
                            points,
                            normal: normal(&pose),
                            guard: Some(guard),
                        };
                        sections.push(self.make_wire(wire)?);
                    }
                }
                self.feature(
                    "Part::Loft",
                    Pose::default(),
                    vec![
                        ("Sections", Field::Links(sections)),
                        ("Solid", Field::Bool(true)),
                        ("Ruled", Field::Bool(true)),
                        ("Closed", Field::Bool(false)),
                    ],
                )
            }
            Sweep::Polygon { vertices, height } => {
                profile::check(vertices)?;
                ensure!(height.value > MIN, "nonpositive extrusion height");
                let h = self.length(height)?;
                let dir = normal(&pose);
                let points = vertices
                    .iter()
                    .map(|v| {
                        let mut p = pose.clone();
                        for (i, &x) in v.iter().enumerate() {
                            p.advance(
                                i,
                                &Length {
                                    nominal: x,
                                    constant: x,
                                    terms: BTreeMap::new(),
                                },
                                1.,
                            );
                        }
                        p.translation
                    })
                    .collect();
                let outline = self.make_wire(Wire {
                    points,
                    normal: dir,
                    guard: None,
                })?;
                self.feature(
                    "Part::Extrusion",
                    Pose::default(),
                    vec![
                        ("Base", Field::Link(outline)),
                        ("Dir", Field::Direction(dir)),
                        ("LengthFwd", Field::Length(h)),
                        ("Solid", Field::Bool(true)),
                    ],
                )
            }
        }
    }
    fn make_wire(&mut self, wire: Wire) -> Result<String> {
        ensure!(
            (3..=4096).contains(&wire.points.len()),
            "unsupported station size"
        );
        self.feature(
            "Part::Polygon",
            Pose::default(),
            vec![
                ("Close", Field::Bool(true)),
                ("Nodes", Field::Wire(Box::new(wire))),
            ],
        )
    }
}
fn normal(p: &Pose) -> [f64; 3] {
    matrix(p.rotation).map(|row| row[2])
}
fn fixed_direction(a: &[Length; 2], b: &[Length; 2]) -> Result<()> {
    let [x, y] = std::array::from_fn(|i| {
        let mut v = b[i].clone();
        v.constant -= a[i].constant;
        for (k, &scale) in &a[i].terms {
            *v.terms.entry(k.clone()).or_default() -= scale;
        }
        v.terms.retain(|_, q| *q != 0.);
        v
    });
    let zero = |l: &Length| l.constant == 0. && l.terms.is_empty();
    let fixed = x.terms.is_empty() && y.terms.is_empty();
    let common_scale = x.constant == 0.
        && y.constant == 0.
        && x.terms.len() == 1
        && x.terms.keys().eq(y.terms.keys());
    ensure!(
        fixed || zero(&x) || zero(&y) || common_scale,
        "an editable variable can rotate a hull edge"
    );
    Ok(())
}
fn property<'a>(f: &'a Feature, key: &str) -> Result<&'a Field> {
    f.fields
        .iter()
        .find(|(k, _)| *k == key)
        .map(|(_, v)| v)
        .with_context(|| format!("missing {key}"))
}
pub(crate) fn station_rings(
    plan: &Plan,
    f: &Feature,
    values: &BTreeMap<String, f64>,
) -> Result<Option<Vec<Vec<[f64; 3]>>>> {
    if f.kind != "Part::Loft" {
        return Ok(None);
    }
    let Field::Links(names) = property(f, "Sections")? else {
        anyhow::bail!("missing section list")
    };
    let refs: BTreeMap<_, _> = plan.features.iter().map(|s| (s.name.as_str(), s)).collect();
    let mut rings = Vec::new();
    let mut n = None;
    let mut last = None;
    for name in names {
        let g = refs[name.as_str()];
        if g.kind == "Part::Vertex" {
            return Ok(None);
        }
        if g.kind == "Part::Polygon" {
            let Field::Wire(w) = property(g, "Nodes")? else {
                anyhow::bail!("missing ordered wire")
            };
            let layer = w.evaluated(values)?;
            ensure!(
                *n.get_or_insert(layer.len()) == layer.len(),
                "station cardinality mismatch"
            );
            let height = (0..3).map(|j| layer[0][j] * w.normal[j]).sum::<f64>();
            if let Some(prev) = last {
                ensure!(height - prev > MIN, "collapsed indexed stations")
            }
            last = Some(height);
            rings.push(layer);
            continue;
        }
        ensure!(g.kind == "Part::RegularPolygon");
        let Field::Polygon(k) = property(g, "Polygon")? else {
            anyhow::bail!("missing facets")
        };
        let Field::Length(r) = property(g, "Circumradius")? else {
            anyhow::bail!("missing radius")
        };
        let r = r.evaluate(values)?;
        ensure!(r > MIN && 2. * r * libm::sin(std::f64::consts::PI / (*k as f64)) > MIN);
        ensure!(
            *n.get_or_insert(*k) == *k,
            "incompatible station cardinalities"
        );
        let rotation = matrix(g.pose.rotation);
        let [x, y, z] = g
            .pose
            .translation
            .each_ref()
            .map(|w: &Length| w.evaluate(values));
        let origin = [x?, y?, z?];
        let height = (0..3).map(|i| origin[i] * rotation[i][2]).sum::<f64>();
        if let Some(previous) = last {
            ensure!(
                height - previous > MIN,
                "collapsed or reordered loft stations"
            )
        }
        last = Some(height);
        let mut layer = Vec::new();
        for j in 0..*k {
            let (s, c) = libm::sincos(std::f64::consts::TAU * j as f64 / *k as f64);
            layer.push(std::array::from_fn(|i| {
                origin[i] + r * (c * rotation[i][0] + s * rotation[i][1])
            }));
        }
        rings.push(layer);
    }
    // Paired edges must be parallel and codirected. The fixed support proof
    // above carries this invariant over edits. Check the actual coordinates
    // too, including precision loss after a distant placement.
    for pair in rings.windows(2) {
        for j in 0..pair[0].len() {
            let next = (j + 1) % pair[0].len();
            let side = |layer: &Vec<[f64; 3]>| -> [f64; 3] {
                std::array::from_fn(|k| layer[next][k] - layer[j][k])
            };
            let a = side(&pair[0]);
            let b = side(&pair[1]);
            let norm = |v: [f64; 3]| libm::hypot(libm::hypot(v[0], v[1]), v[2]);
            let cross = std::array::from_fn(|k| {
                a[(k + 1) % 3] * b[(k + 2) % 3] - a[(k + 2) % 3] * b[(k + 1) % 3]
            });
            let dot = a.into_iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
            ensure!(
                dot > 0. && norm(cross) <= 1e-8 * norm(a).min(norm(b)),
                "nonplanar or twisted ruled side"
            );
        }
    }
    Ok(Some(rings))
}
