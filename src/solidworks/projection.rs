//! A portable two-input view. The sketch and its native relations stay fixed.
//! All picked bevels share one length, including their radial setbacks.
use super::{Profile, Program};
use crate::scad_source::{Affine, BoundCsg, Csg, Dim, Node};
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::{collections::BTreeMap, f64::consts::PI};

const LENGTH: &str = "extrude_length";
const BEVEL: &str = "chamfer_length";
const SIDES: usize = crate::construction::FRUSTUM_CHORDS;
const CLEARANCE: f64 = 1e-6;
// Extend cutters beyond both caps to avoid coincident end faces.
const EXTRA: f64 = 1e-4;

#[derive(Debug, Serialize)]
pub struct Projection {
    pub schema: &'static str,
    pub source_sha256: String,
    pub original: Profile,
    pub edited: Profile,
    /// Each key is a portable input. Its value names one original parameter.
    pub bindings: BTreeMap<String, String>,
    pub drivers: BTreeMap<String, f64>,
    pub model: BoundCsg,
    pub radial_deficit_bound_mm: f64,
    pub limitations: Vec<String>,
}

fn fixed(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}
fn taper(height: Dim, bottom_radius: Dim, top_radius: Dim) -> Node {
    Node::AnalyticFrustum {
        height,
        bottom_radius,
        top_radius,
        center: false,
    }
}

fn cylinder(height: Dim, radius: f64) -> Node {
    Node::AnalyticCylinder {
        height,
        radius: fixed(radius),
        center: false,
    }
}

fn raised(position: Dim, child: Node) -> Node {
    Node::Translate {
        offset: [fixed(0.), fixed(0.), position],
        child: Box::new(child),
    }
}

fn model(hash: &str, p: &Profile, drivers: &BTreeMap<String, f64>) -> Result<BoundCsg> {
    let radius = p.diameter_mm / 2.;
    ensure!(p.length_mm < 1e8 && radius < 1e8, "oversized projection");
    // 1 - cos(theta) <= theta² / 2. Guard the polygonal stock at any facet phase.
    let ratio = 1. - (PI / SIDES as f64).powi(2) * 0.5;
    p.check_clearance(CLEARANCE, ratio)
        .context("insufficient clearance at export precision")?;
    // Map local +Z to the extrusion axis. The inverse rotation applied
    // to sketch X is a quarter turn [cos, sin] in the resulting plane.
    let [x, y, z] = p.x_axis;
    let (angles, [cos, sin], axial) = match p.axis {
        [1., 0., 0.] => ([0., 90., 0.], [-z, y], x),
        [-1., 0., 0.] => ([0., -90., 0.], [z, y], x),
        [0., 1., 0.] => ([-90., 0., 0.], [x, -z], y),
        [0., -1., 0.] => ([90., 0., 0.], [x, z], y),
        [0., 0., 1.] => ([0., 0., 0.], [x, y], z),
        [0., 0., -1.] => ([180., 0., 0.], [x, -y], z),
        _ => anyhow::bail!("unsupported extrusion axis"),
    };
    ensure!(
        axial == 0. && matches!([cos, sin], [0., 1.] | [0., -1.] | [1., 0.] | [-1., 0.]),
        "unsupported sketch X axis"
    );
    let mut formulas = BTreeMap::new();
    let mut term = |name: &str, constant: f64, length: f64, bevel: f64| {
        let terms: BTreeMap<String, f64> = [(LENGTH, length), (BEVEL, bevel)]
            .into_iter()
            .filter(|(_, v)| *v != 0.)
            .map(|(key, v)| (key.into(), v))
            .collect();
        let value = terms
            .iter()
            .fold(constant, |current, (k, m)| current + drivers[k] * m);
        formulas.insert(name.into(), Affine { constant, terms });
        Dim {
            value,
            binding: Some(format!("expr:{name}")),
        }
    };
    let cap = term("cap_radius", radius, 0., -1.);
    let wall = term("wall_length", 0., 1., -2.);
    let b = Dim {
        value: p.bevel_mm,
        binding: Some(BEVEL.into()),
    };
    let r = fixed(radius);
    // Use the same additions as the cylinder's upper rim. Computing the
    // algebraically equal L - b separately can leave an ulp-wide open joint
    // after a native edit in OpenSCAD.
    let last = |cone| raised(b.clone(), raised(wall.clone(), cone));
    let stock = Node::Union(vec![
        taper(b.clone(), cap.clone(), r.clone()),
        raised(b.clone(), cylinder(wall.clone(), radius)),
        last(taper(b.clone(), r, cap)),
    ]);
    let mut tools = Vec::new();
    if let Some(bore) = &p.bore {
        let inner = bore.diameter_mm * 0.5;
        // Extend the bore tapers along their 45 degree slopes. Their
        // intersections with the caps remain exactly at inner + bevel.
        let mouth = term("bore_cutter_radius", inner + EXTRA, 0., 1.);
        let depth = term("bore_cutter_depth", EXTRA, 0., 1.);
        // Overlap the straight cutter with the inside of both tapers.
        // A nominal butt joint can leave an ulp-wide diaphragm when
        // (b + EXTRA) - EXTRA rounds below b.
        let bore_start = term("bore_wall_start", 0., 0., 0.5);
        let bore_length = term("bore_wall_length", 0., 1., -1.);
        tools.push(Node::Union(vec![
            raised(
                fixed(-EXTRA),
                taper(depth.clone(), mouth.clone(), fixed(inner)),
            ),
            raised(bore_start, cylinder(bore_length, inner)),
            last(taper(depth, fixed(inner), mouth)),
        ]));
    }
    if !p.through_holes.is_empty() {
        let through = term("hole_cutter_length", EXTRA * 2., 1., 0.);
        for h in &p.through_holes {
            let [u, v] = h.center_mm;
            tools.push(Node::Translate {
                offset: [
                    fixed(cos * u - sin * v),
                    fixed(sin * u + cos * v),
                    fixed(-EXTRA),
                ],
                child: Box::new(cylinder(through.clone(), h.diameter_mm * 0.5)),
            });
        }
    }
    let solid = if tools.is_empty() {
        stock
    } else {
        Node::Difference {
            base: Box::new(stock),
            tools,
        }
    };
    let placed = Node::Rotate {
        degrees: angles.map(fixed),
        child: Box::new(solid),
    };
    Ok(BoundCsg {
        csg: Csg {
            source_sha256: hash.into(),
            root: Node::Translate {
                offset: p.start_mm.map(fixed),
                child: Box::new(placed),
            },
        },
        formulas,
        inputs: drivers.clone(),
    })
}

/// Select the recovered profile explicitly. An edited projection is stored
/// alongside the original file. It is never a new native SOLIDWORKS save.
pub fn project(program: &Program, edits: &BTreeMap<String, f64>) -> Result<Projection> {
    let original = program.profile.as_ref().context("no supported profile")?;
    let mut drivers = BTreeMap::from([
        (LENGTH.into(), original.length_mm),
        (BEVEL.into(), original.bevel_mm),
    ]);
    for (key, value) in edits {
        *drivers
            .get_mut(key)
            .context("unknown or protected profile input")? = *value;
    }
    let edited = original.with_edits(drivers[LENGTH], drivers[BEVEL])?;
    let model = model(&program.source_sha256, &edited, &drivers)?;
    // 1 - cos(a) <= a^2/2, with a the half-angle of one facet.
    let half_angle = PI / SIDES as f64;
    let radial_deficit_bound_mm = edited.diameter_mm * half_angle * half_angle / 4.;
    let mut limitations = vec![
        "Only the extrusion and shared chamfer lengths are editable. Sketch dimensions, hole positions and native relations stay fixed. No native SOLIDWORKS write-back.".into(),
        "Chamfer edge decoding assumes native selection records. Reference face and flip are unread. Equal 45 degree setbacks were checked against the saved cones.".into(),
        format!("FreeCAD uses analytic cylinders and cones. OpenSCAD uses {SIDES} inscribed chords per circle. Saved relations cannot certify the original solver behavior."),
    ];
    if edited.guide.is_some() {
        limitations.push("The pitch circle and hole count are frozen observations. Several centers can satisfy a point-on-circle relation. No pattern seed, spacing rule or regeneration is inferred.".into());
    }
    Ok(Projection {
        schema: "mcad.solidworks-profile/1",
        source_sha256: program.source_sha256.clone(),
        bindings: BTreeMap::from([
            (LENGTH.into(), original.length_id.clone()),
            (BEVEL.into(), original.bevel_id.clone()),
        ]),
        original: original.clone(),
        edited,
        model,
        drivers,
        radial_deficit_bound_mm,
        limitations,
    })
}
