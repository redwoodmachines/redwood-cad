//! Lower a solved, +Z rounded rectangle with independently assigned corners.
//! Only lengths whose native identities were established by the caller have a
//! binding. A constant and an editable length can have the same nominal value.
use crate::scad_source::{Affine, BoundCsg, Csg, Dim, Node};
use anyhow::{Result, ensure};
use std::collections::BTreeMap;

const MIN_MM: f64 = 1e-6;

fn fixed(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}

#[derive(Default)]
struct Graph {
    inputs: BTreeMap<String, f64>,
    formulas: BTreeMap<String, Affine>,
}

impl Graph {
    fn register(&mut self, d: &Dim) -> Result<()> {
        ensure!(
            d.value > MIN_MM && d.value < 1e8,
            "invalid rounded rectangle dimension"
        );
        if let Some(key) = &d.binding {
            ensure!(
                !key.trim().is_empty()
                    && key.len() <= 512
                    && !key.chars().any(char::is_control)
                    && !["diameter:", "expr:", "derived:"]
                        .iter()
                        .any(|prefix| key.starts_with(prefix)),
                "expected a direct source length"
            );
            ensure!(
                self.inputs.insert(key.clone(), d.value).is_none(),
                "rounded rectangle dimensions must have independent bindings"
            );
        }
        Ok(())
    }

    // Each formula names source parameters directly, never another formula.
    // Fold unbound terms into the constant so locked observations stay locked.
    fn length(&mut self, name: &str, offset: f64, terms: &[(&Dim, f64)]) -> Result<Dim> {
        let mut f = Affine {
            constant: offset,
            terms: BTreeMap::new(),
        };
        for &(d, scale) in terms {
            if let Some(k) = &d.binding {
                ensure!(
                    self.inputs.get(k) == Some(&d.value)
                        && f.terms.insert(k.clone(), scale).is_none(),
                    "unexpected expression input"
                );
            } else {
                f.constant += scale * d.value;
            }
        }
        if f.terms.is_empty() {
            return Ok(fixed(f.constant));
        }
        let value = f
            .terms
            .iter()
            .fold(f.constant, |v, (k, a)| v + a * self.inputs[k]);
        ensure!(
            self.formulas.insert(name.to_owned(), f).is_none(),
            "duplicate formula"
        );
        Ok(Dim {
            value,
            binding: Some(format!("expr:{name}")),
        })
    }
}

fn place(x: &Dim, y: &Dim, node: Node) -> Node {
    Node::Translate {
        offset: [x.clone(), y.clone(), fixed(0.)],
        child: Box::new(node),
    }
}

fn block(x: &Dim, y: &Dim, depth: &Dim) -> Node {
    Node::Cube {
        size: [x.clone(), y.clone(), depth.clone()],
        center: false,
    }
}

/// Two trimmed straight flanges terminate at the bends' tangency points.
/// Keep the bends analytic. Both the near and far cap of each extrusion use
/// the same depth variable, including the inner cylindrical subtraction.
pub(super) fn angle(
    source: &str,
    center: [f64; 3],
    legs: [Dim; 2],
    radii: [f64; 2],
    depth: Dim,
) -> Result<BoundCsg> {
    let [x, y] = legs;
    let [ri, ro] = radii;
    let mut g = Graph::default();
    for d in [&x, &y, &depth] {
        g.register(d)?;
    }
    let dx = g.length("straight_x", -ri, &[(&x, 1.)])?;
    let dy = g.length("straight_y", -ri, &[(&y, 1.)])?;
    let south = g.length("south", ri, &[(&y, -1.)])?;
    ensure!(
        dx.value > MIN_MM
            && dy.value > MIN_MM
            && ri > MIN_MM
            && ro - ri > MIN_MM
            && center.iter().all(|v| v.abs() < 1e9),
        "degenerate bend, flange or placement"
    );
    let t = fixed(ro - ri);
    let horizontal = place(&fixed(0.), &fixed(ri), block(&dx, &t, &depth));
    let vertical = place(&fixed(-ro), &south, block(&t, &dy, &depth));
    let cylinder = |r| Node::AnalyticCylinder {
        radius: fixed(r),
        height: depth.clone(),
        center: false,
    };
    let quadrant = place(
        &fixed(-ro),
        &fixed(0.),
        block(&fixed(ro), &fixed(ro), &depth),
    );
    let bend = Node::Difference {
        base: Box::new(Node::Intersection(vec![quadrant, cylinder(ro)])),
        tools: vec![cylinder(ri)],
    };
    Ok(BoundCsg {
        inputs: g.inputs,
        formulas: g.formulas,
        csg: Csg {
            source_sha256: source.into(),
            root: Node::Translate {
                offset: center.map(fixed),
                child: Box::new(Node::Union(vec![horizontal, vertical, bend])),
            },
        },
    })
}

/// `fixed_corner` indexes the unfilleted [SW, SE, NE, NW] vertices, in the
/// same order as `radii`. The origin of the extrusion is at point_mm[2].
pub(super) fn project(
    source_sha256: &str,
    fixed_corner: usize,
    point_mm: [f64; 3],
    width: Dim,
    height: Dim,
    depth: Dim,
    radii: [Dim; 4],
) -> Result<BoundCsg> {
    ensure!(
        source_sha256.len() == 64 && source_sha256.bytes().all(|b| b.is_ascii_hexdigit()),
        "missing rounded rectangle source digest"
    );
    ensure!(
        fixed_corner < 4 && depth.binding.is_some(),
        "missing anchor or sweep binding"
    );
    let mut g = Graph::default();
    for d in [&width, &height, &depth] {
        g.register(d)?;
    }
    let [x, y, z] = point_mm;
    let left = if matches!(fixed_corner, 1 | 2) {
        g.length("rounded_left", x, &[(&width, -1.)])?
    } else {
        fixed(x)
    };
    let bottom = if fixed_corner >= 2 {
        g.length("rounded_bottom", y, &[(&height, -1.)])?
    } else {
        fixed(y)
    };
    ensure!(
        [
            left.value,
            left.value + width.value,
            bottom.value,
            bottom.value + height.value,
            z,
            z + depth.value
        ]
        .into_iter()
        .all(|v| v.abs() < 1e9),
        "invalid rounded rectangle placement"
    );

    let offset = [left, bottom, fixed(z)];
    if radii.iter().all(|r| r.value == 0. && r.binding.is_none()) {
        return Ok(BoundCsg {
            inputs: g.inputs,
            formulas: g.formulas,
            csg: Csg {
                source_sha256: source_sha256.into(),
                root: Node::Translate {
                    offset,
                    child: Box::new(block(&width, &height, &depth)),
                },
            },
        });
    }
    for r in &radii {
        g.register(r)?;
    }
    let half_w = g.length("rounded_half_width", 0., &[(&width, 0.5)])?;
    let half_h = g.length("rounded_half_height", 0., &[(&height, 0.5)])?;
    let zero = fixed(0.);
    let mut quarters = Vec::with_capacity(4);
    for (i, r) in radii.iter().enumerate() {
        let east = matches!(i, 1 | 2);
        let north = i >= 2;
        let dx = g.length(&format!("rounded_{i}_dx"), 0., &[(&width, 0.5), (r, -1.)])?;
        let dy = g.length(&format!("rounded_{i}_dy"), 0., &[(&height, 0.5), (r, -1.)])?;
        ensure!(
            dx.value > MIN_MM && dy.value > MIN_MM,
            "corner {i} needs positive clearance from both rectangle midlines"
        );
        let cx = if east {
            g.length(&format!("rounded_{i}_cx"), 0., &[(&width, 1.), (r, -1.)])?
        } else {
            r.clone()
        };
        let cy = if north {
            g.length(&format!("rounded_{i}_cy"), 0., &[(&height, 1.), (r, -1.)])?
        } else {
            r.clone()
        };

        // Two overlapping boxes cover the quadrant except its outer r×r
        // square. The disk fills the inner quarter of that square. Because
        // every radius fits both half-spans, its remaining sectors can only
        // enter material already inside the other rounded corners.
        let a = place(
            if east { &half_w } else { r },
            if north { &half_h } else { &zero },
            block(&dx, &half_h, &depth),
        );
        let b = place(
            if east { &half_w } else { &zero },
            if north { &half_h } else { r },
            block(&half_w, &dy, &depth),
        );
        let disk = place(
            &cx,
            &cy,
            Node::AnalyticCylinder {
                radius: r.clone(),
                height: depth.clone(),
                center: false,
            },
        );
        quarters.push(Node::Union(vec![a, b, disk]));
    }
    Ok(BoundCsg {
        inputs: g.inputs,
        formulas: g.formulas,
        csg: Csg {
            source_sha256: source_sha256.to_owned(),
            root: Node::Translate {
                offset,
                child: Box::new(Node::Union(quarters)),
            },
        },
    })
}

/// The 24 orientation-preserving axis permutations. Each serialized entry
/// identifies the signed world axis of sketch U, V or the sweep normal.
/// Reconstruct Euler angles from that one representation on deserialization.
#[derive(Debug, Clone, Copy, Eq, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(try_from = "[i8; 3]", into = "[i8; 3]")]
pub(super) struct Basis {
    columns: [i8; 3],
    turns: [i8; 3],
}

impl Default for Basis {
    fn default() -> Self {
        Self {
            columns: [1, 2, 3],
            turns: [0; 3],
        }
    }
}

impl From<Basis> for [i8; 3] {
    fn from(b: Basis) -> Self {
        b.columns
    }
}

impl TryFrom<[i8; 3]> for Basis {
    type Error = anyhow::Error;
    fn try_from(wanted: [i8; 3]) -> Result<Self> {
        // OpenSCAD/FreeCAD apply X, then Y, then Z. Form Rz·Ry·Rx
        // by right-multiplying columns with exact quarter-turns.
        for y in [0_i8, 1, -1] {
            for x in [0_i8, 1, -1, 2] {
                for z in [0_i8, 1, -1, 2] {
                    let turns = [x, y, z];
                    let mut columns = [1_i8, 2, 3];
                    for k in (0..3).rev() {
                        let (a, b) = ((k + 1) % 3, (k + 2) % 3);
                        for _ in 0..turns[k].rem_euclid(4) {
                            [columns[a], columns[b]] = [columns[b], -columns[a]];
                        }
                    }
                    if columns == wanted {
                        return Ok(Self { columns, turns });
                    }
                }
            }
        }
        anyhow::bail!("expected a proper signed axis permutation")
    }
}

impl Basis {
    pub(super) fn new(axes: [[f64; 3]; 3]) -> Result<Self> {
        let mut columns = [0; 3];
        for (i, axis) in axes.into_iter().enumerate() {
            for (j, v) in axis.into_iter().enumerate() {
                if v != 0. {
                    ensure!(v.abs() == 1. && columns[i] == 0, "non-cardinal sketch axis");
                    columns[i] = (j as i8 + 1) * if v > 0. { 1 } else { -1 };
                }
            }
        }
        Self::try_from(columns)
    }

    pub(super) fn is_identity(&self) -> bool {
        *self == Self::default()
    }

    /// Bᵀ·p. The translation of the sketch plane is itself a world point.
    pub(super) fn local(self, p: [f64; 3]) -> [f64; 3] {
        self.columns
            .map(|axis| p[usize::from(axis.unsigned_abs() - 1)] * f64::from(axis.signum()))
    }

    /// B·p, including reversed extents under negative coordinate directions.
    pub(super) fn bounds(self, local: [[f64; 3]; 2]) -> [[f64; 3]; 2] {
        let mut world = [[0.; 3]; 2];
        for (k, axis) in self.columns.into_iter().enumerate() {
            let j = usize::from(axis.unsigned_abs() - 1);
            for (i, corner) in world.iter_mut().enumerate() {
                corner[j] = if axis > 0 {
                    local[i][k]
                } else {
                    -local[1 - i][k]
                };
            }
        }
        world
    }

    /// Keep all source dimensions and affine offsets in their original
    /// sketch coordinates. The single fixed rotation also moves the anchor.
    pub(super) fn place(self, mut stock: BoundCsg) -> BoundCsg {
        if !self.is_identity() {
            stock.csg.root = Node::Rotate {
                degrees: self.turns.map(|n| fixed(90. * f64::from(n))),
                child: Box::new(stock.csg.root),
            };
        }
        stock
    }
}

#[cfg(test)]
mod basis_tests {
    use super::Basis;

    #[test]
    fn cardinal_frames_keep_handedness_and_euler_order() -> anyhow::Result<()> {
        let mut accepted = 0;
        for u in -3_i8..=3 {
            for v in -3_i8..=3 {
                for n in -3_i8..=3 {
                    let axes: [[f64; 3]; 3] = [u, v, n].map(|axis| {
                        std::array::from_fn(|j| {
                            if usize::from(axis.unsigned_abs()) == j + 1 {
                                f64::from(axis.signum())
                            } else {
                                0.
                            }
                        })
                    });
                    let [a, b, c] = axes;
                    let det: f64 = (0..3)
                        .map(|i| {
                            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
                            a[i] * (b[j] * c[k] - b[k] * c[j])
                        })
                        .sum();
                    let frame = Basis::new(axes);
                    let read = serde_json::from_value::<Basis>(serde_json::json!([u, v, n]));
                    assert_eq!(frame.is_ok(), det == 1.);
                    assert_eq!(read.is_ok(), frame.is_ok());
                    let Ok(frame) = frame else { continue };
                    accepted += 1;
                    assert_eq!(frame, read?);
                    assert_eq!(serde_json::to_value(frame)?, serde_json::json!([u, v, n]));
                    for (i, world) in axes.into_iter().enumerate() {
                        let mut unit = [0.; 3];
                        unit[i] = 1.;
                        let mut rotated = unit;
                        for (k, t) in frame.turns.into_iter().enumerate() {
                            let (j, l) = ((k + 1) % 3, (k + 2) % 3);
                            for _ in 0..t.rem_euclid(4) {
                                [rotated[j], rotated[l]] = [-rotated[l], rotated[j]];
                            }
                        }
                        assert_eq!(rotated, world);
                        assert_eq!(frame.local(world), unit);
                        assert_eq!(frame.bounds([unit; 2]), [world; 2]);
                        let b = frame.bounds([[0.; 3], unit]);
                        assert_eq!(b, [world.map(|v| v.min(0.)), world.map(|v| v.max(0.))]);
                    }
                }
            }
        }
        assert_eq!(accepted, 24);
        assert!(Basis::new([[1., 1e-15, 0.], [0., 1., 0.], [0., 0., 1.]]).is_err());
        Ok(())
    }
}
