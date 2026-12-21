//! Small constructive solid geometry language. Distances use the explicit
//! millimetre convention chosen by the caller. Angles are in degrees.
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Csg {
    pub source_sha256: String,
    pub root: Node,
}

/// A bare key binds the exact source value. On a cylinder radius only,
/// `diameter:<key>` binds a source diameter of twice this radius.
/// Other derived values and protected literals have no reverse binding.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Dim {
    pub value: f64,
    pub binding: Option<String>,
}

/// Closed rings use counter-clockwise vertices, without repeating the start.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Sweep {
    /// One immutable simple ring in the XY plane, extruded by height along +Z.
    Polygon {
        vertices: Vec<[f64; 2]>,
        height: Dim,
    },
    /// Each [z, radius] station has section H + radius * P, the Minkowski
    /// sum of the convex center hull H and a regular N-gon P of unit radius
    /// with a vertex on +X. Z increases strictly between stations and
    /// radius interpolates linearly. Centers are a point, segment or convex
    /// CCW polygon. Their relative edge directions are fixed across edits.
    Radial {
        facets: usize,
        centers: Vec<[Dim; 2]>,
        stations: Vec<[Dim; 2]>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Node {
    Sweep(Sweep),
    Cube {
        size: [Dim; 3],
        center: bool,
    },
    /// Exact circular section from a native analytic kernel.
    AnalyticCylinder {
        height: Dim,
        radius: Dim,
        center: bool,
    },
    /// A right circular truncated cone, with distinct positive end radii.
    AnalyticFrustum {
        height: Dim,
        bottom_radius: Dim,
        top_radius: Dim,
        center: bool,
    },
    /// A regular polygon or polygonal frustum, preserving OpenSCAD facets.
    Cylinder {
        height: Dim,
        bottom_radius: Dim,
        top_radius: Dim,
        center: bool,
        facets: usize,
    },
    Translate {
        offset: [Dim; 3],
        child: Box<Node>,
    },
    /// OpenSCAD Euler angles apply rotations around X, then Y, then Z.
    Rotate {
        degrees: [Dim; 3],
        child: Box<Node>,
    },
    Union(Vec<Node>),
    Intersection(Vec<Node>),
    Difference {
        base: Box<Node>,
        tools: Vec<Node>,
    },
}

impl Node {
    /// Keep both ends and the taper outside the kernel's degeneracy tolerance.
    pub(crate) fn check_frustum(height: &Dim, bottom: &Dim, top: &Dim) -> anyhow::Result<()> {
        const MIN: f64 = 1.0e-7;
        anyhow::ensure!(
            [height, bottom, top]
                .iter()
                .all(|d| d.value.is_finite() && d.value > MIN)
                && (bottom.value - top.value).abs() > MIN,
            "invalid analytic frustum"
        );
        Ok(())
    }
}
