//! Compile diagonal transforms to the existing editable primitives.
//! Nonsingular scaling distributes over Boolean operations. A reflected
//! primitive needs its own origin correction when it is not centered.
use super::{Dim, Node, Sweep, syntax::Domain};
use anyhow::{Context, Result, bail, ensure};
use std::f64::consts::PI;

type Factors = [f64; 3];

fn literal(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}

fn moved(offset: [Dim; 3], child: Node) -> Node {
    Node::Translate {
        offset,
        child: Box::new(child),
    }
}

fn rotated(yaw: f64, child: Node) -> Node {
    Node::Rotate {
        degrees: [literal(0.), literal(0.), literal(yaw)],
        child: Box::new(child),
    }
}

pub(super) fn apply(
    root: Node,
    factors: Factors,
    remaining: &mut usize,
    mix: impl FnMut(f64, &Dim) -> Result<Dim>,
) -> Result<Node> {
    ensure!(
        factors
            .iter()
            .all(|&x| Domain::Number.permits(x) && x != 0.),
        "singular or invalid scale"
    );
    Transform { remaining, mix }.visit(root, factors, 0)
}

struct Transform<'a, F> {
    remaining: &'a mut usize,
    mix: F,
}

impl<F: FnMut(f64, &Dim) -> Result<Dim>> Transform<'_, F> {
    fn spend(&mut self, n: usize) -> Result<()> {
        *self.remaining = self
            .remaining
            .checked_sub(n)
            .context("scaled CSG budget exceeded")?;
        Ok(())
    }

    fn dimension(&mut self, k: f64, d: &Dim) -> Result<Dim> {
        ensure!(
            Domain::Number.permits(k * d.value),
            "scaled dimension outside domain"
        );
        if k == 1. {
            return Ok(d.clone());
        }
        (self.mix)(k, d)
    }

    fn length(&mut self, k: f64, d: &Dim) -> Result<Dim> {
        ensure!(
            Domain::Positive.permits(k * d.value),
            "invalid scaled extent"
        );
        self.dimension(k, d)
    }

    fn visit(&mut self, node: Node, mut s: Factors, depth: usize) -> Result<Node> {
        ensure!(depth < 96, "nested scale depth exceeded");
        self.spend(1)?;
        Ok(match node {
            Node::Union(children) => Node::Union(
                children
                    .into_iter()
                    .map(|c| self.visit(c, s, depth + 1))
                    .collect::<Result<_>>()?,
            ),
            Node::Intersection(children) => Node::Intersection(
                children
                    .into_iter()
                    .map(|c| self.visit(c, s, depth + 1))
                    .collect::<Result<_>>()?,
            ),
            Node::Difference { base, tools } => Node::Difference {
                base: Box::new(self.visit(*base, s, depth + 1)?),
                tools: tools
                    .into_iter()
                    .map(|c| self.visit(c, s, depth + 1))
                    .collect::<Result<_>>()?,
            },
            Node::Translate { mut offset, child } => {
                for (d, k) in offset.iter_mut().zip(s) {
                    *d = self.dimension(k, d)?;
                }
                moved(offset, self.visit(*child, s, depth + 1)?)
            }
            Node::Rotate { mut degrees, child } => {
                // Move S through Rz Ry Rx. Equal magnitudes commute with
                // arbitrary rotations. Quarter turns permute unequal scales.
                for i in (0..3).rev() {
                    let (j, k) = ((i + 1) % 3, (i + 2) % 3);
                    let (u, v) = (s[j], s[k]);
                    let angle = degrees[i].value;
                    if u.abs() != v.abs() {
                        ensure!(
                            angle % 90. == 0.,
                            "scale of a rotated solid would shear its axes"
                        );
                        if angle % 180. != 0. {
                            s[j] = v.abs().copysign(u);
                            s[k] = u.abs().copysign(v);
                        }
                    }
                    degrees[i] = literal(angle * u.signum() * v.signum());
                }
                Node::Rotate {
                    degrees,
                    child: Box::new(self.visit(*child, s, depth + 1)?),
                }
            }
            Node::Cube { mut size, center } => {
                let mut correction = [literal(0.), literal(0.), literal(0.)];
                for i in 0..3 {
                    size[i] = self.length(s[i].abs(), &size[i])?;
                    if !center && s[i] < 0. {
                        correction[i] = self.dimension(-1., &size[i])?;
                    }
                }
                let block = Node::Cube { size, center };
                if !center && s.iter().any(|&x| x < 0.) {
                    moved(correction, block)
                } else {
                    block
                }
            }
            Node::Cylinder {
                height,
                bottom_radius,
                top_radius,
                center,
                facets,
            } => {
                let [x, y, z] = s;
                let height = self.length(z.abs(), &height)?;
                if x.abs() != y.abs() {
                    ensure!(
                        bottom_radius == top_radius,
                        "anisotropic scale of a tapered solid"
                    );
                    let prism = self.stretched(&height, &bottom_radius, s, facets)?;
                    if center {
                        prism
                    } else {
                        let mid = self.dimension(z.signum() * 0.5, &height)?;
                        moved([literal(0.), literal(0.), mid], prism)
                    }
                } else {
                    let mut bottom_radius = self.dimension(x.abs(), &bottom_radius)?;
                    let mut top_radius = self.dimension(x.abs(), &top_radius)?;
                    if z < 0. {
                        std::mem::swap(&mut bottom_radius, &mut top_radius);
                    }
                    let down = if !center && z < 0. {
                        Some(self.dimension(-1., &height)?)
                    } else {
                        None
                    };
                    let mut result = Node::Cylinder {
                        height,
                        bottom_radius,
                        top_radius,
                        center,
                        facets,
                    };
                    // The polygon starts on +X and is symmetric about the X axis.
                    if x < 0. && !facets.is_multiple_of(2) {
                        result = rotated(180., result);
                    }
                    if let Some(d) = down {
                        result = moved([literal(0.), literal(0.), d], result);
                    }
                    result
                }
            }
            Node::Sweep(Sweep::Radial {
                facets,
                mut centers,
                mut stations,
            }) => {
                let [x, y, z] = s;
                ensure!(
                    x.abs() == y.abs() && (x > 0. || facets.is_multiple_of(2)),
                    "unsupported radial scaling"
                );
                for [u, v] in &mut centers {
                    *u = self.dimension(x, u)?;
                    *v = self.dimension(y, v)?;
                }
                if x.signum() != y.signum() && centers.len() > 2 {
                    centers.reverse();
                }
                for [w, r] in &mut stations {
                    *w = self.dimension(z, w)?;
                    *r = self.length(x.abs(), r)?;
                }
                if z < 0. {
                    stations.reverse();
                }
                Node::Sweep(Sweep::Radial {
                    facets,
                    centers,
                    stations,
                })
            }
            Node::Sweep(Sweep::Polygon {
                mut vertices,
                height,
            }) => {
                let [x, y, z] = s;
                for p in &mut vertices {
                    p[0] *= x;
                    p[1] *= y;
                }
                if x.signum() != y.signum() {
                    vertices.reverse();
                }
                super::validate_polygon(&vertices)?;
                let h = self.length(z.abs(), &height)?;
                let body = Node::Sweep(Sweep::Polygon {
                    vertices,
                    height: h,
                });
                if z < 0. {
                    moved(
                        [literal(0.), literal(0.), self.dimension(z, &height)?],
                        body,
                    )
                } else {
                    body
                }
            }
            Node::AnalyticCylinder { .. } | Node::AnalyticFrustum { .. } => {
                bail!("unsupported scaling of an analytic solid")
            }
        })
    }

    /// A regular polygon of circumradius r has one support inequality per
    /// side, n·p <= r cos(pi/N). A diagonal map D sends its normal to
    /// D^-T n. Each pair of opposite sides therefore defines one exact
    /// rectangular strip. For odd N each strip supplies only a single side.
    /// All artificial ends lie outside the scaled circumdisk. Only the
    /// first strip supplies the top and bottom faces to avoid coincident cuts.
    fn stretched(&mut self, h: &Dim, r: &Dim, [x, y, _]: Factors, n: usize) -> Result<Node> {
        let paired = n.is_multiple_of(2);
        let strips = if paired { n / 2 } else { n };
        self.spend(3 * strips)?;
        let theta = PI / n as f64;
        let apothem = libm::cos(theta);
        let bound = 2. * x.abs().max(y.abs());
        let mut parts = Vec::with_capacity(strips);
        for i in 0..strips {
            let (ny, nx) = libm::sincos((2 * i + 1) as f64 * theta);
            let (u, v) = (nx / x, ny / y);
            let reach = apothem / libm::hypot(u, v);
            let yaw = libm::atan2(v, u).to_degrees();
            let back = if paired { reach } else { bound };
            ensure!(
                Domain::Positive.permits(reach * r.value)
                    && yaw.is_finite()
                    && Domain::Positive.permits((reach + back) * r.value)
                    && Domain::Positive.permits(2. * bound * r.value),
                "invalid scaled support"
            );
            let mut strip = Node::Cube {
                size: [
                    (self.mix)(reach + back, r)?,
                    (self.mix)(2. * bound, r)?,
                    self.length(if i == 0 { 1. } else { 2. }, h)?,
                ],
                center: true,
            };
            if !paired {
                strip = moved(
                    [
                        (self.mix)((reach - back) * 0.5, r)?,
                        literal(0.),
                        literal(0.),
                    ],
                    strip,
                );
            }
            parts.push(rotated(yaw, strip));
        }
        Ok(Node::Intersection(parts))
    }
}
