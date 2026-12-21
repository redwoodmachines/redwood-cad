//! Bounded planar contours, revolutions and convex hulls of translated copies.
//! The contour of a linear extrusion stays fixed in a native view. A loft
//! instead propagates the actual cross section at every authored station.
use super::{Call, Compiler, Dim, Domain, Node, Statement, literal};
use crate::scad_source::{Sweep, expr, offset, points, support, validate_polygon};
use anyhow::{Context, Result, bail, ensure};

type Pair = [Dim; 2];

fn at(p: &Pair) -> [f64; 2] {
    [p[0].value, p[1].value]
}
fn origin() -> Pair {
    [literal(0.), literal(0.)]
}

fn child(body: &[Statement]) -> Result<&Call> {
    let [Statement::Call(op)] = body else {
        bail!("expected one planar operand")
    };
    Ok(op)
}

impl<'a> Compiler<'a> {
    fn reserve_profile(&mut self, n: usize) -> Result<()> {
        self.profile_points = self
            .profile_points
            .checked_sub(n)
            .context("profile expansion budget exceeded")?;
        Ok(())
    }

    fn profile_value(&mut self, op: &Call, key: &str) -> Result<Dim> {
        let id = op
            .slots
            .get(key)
            .with_context(|| format!("missing {}.{key}", op.kind))?;
        let mut d = self.dimension(id)?;
        if self.capture_derived {
            self.links
                .capture_dimension(self.analysis, &self.local_forms, &mut d)?;
        }
        Ok(d)
    }

    fn profile_facets(&mut self, op: &Call) -> Result<usize> {
        let id = op
            .slots
            .get("fn")
            .or_else(|| self.analysis.file.lookup(&op.scope, "$fn"))
            .context("profile needs an explicit facet count")?;
        let n = self.dimension(id)?.value;
        ensure!(
            Domain::Facets.permits(n) && n >= 3.,
            "invalid profile facet count"
        );
        if self.capture_derived {
            self.links.fixed.insert(id.clone());
        }
        Ok(n as usize)
    }

    fn mix(&mut self, terms: &[(f64, &Dim)]) -> Result<Dim> {
        let d = self.links.mix(self.analysis, terms, self.capture_derived)?;
        ensure!(
            Domain::Number.permits(d.value),
            "out of range profile coordinate"
        );
        Ok(d)
    }
    fn freeze(&mut self, d: &Dim) {
        if self.capture_derived {
            self.links.freeze(self.analysis, d);
        }
    }

    fn outline(&mut self, op: &Call) -> Result<Vec<[f64; 2]>> {
        match op.kind.as_str() {
            "polygon" => {
                ensure!(op.children.is_empty(), "polygon cannot have children");
                let [span] = op.arguments.as_slice() else {
                    bail!("polygon requires a single ring")
                };
                let a = self.analysis;
                if self.capture_derived {
                    for name in expr::dependencies(&span.words(&a.tokens)) {
                        if let Some(ids) = a.file.referents(&op.scope, &name) {
                            self.links.fixed.extend(ids.iter().cloned());
                        }
                    }
                }
                let mut ring = points::coordinates(a, &op.scope, *span, &self.locals)?;
                self.reserve_profile(ring.len())?;
                let twice_area = ring
                    .iter()
                    .zip(ring.iter().cycle().skip(1))
                    .map(|([x, y], [u, v])| x * v - y * u)
                    .sum::<f64>();
                if twice_area < 0. {
                    ring.reverse();
                }
                validate_polygon(&ring)?;
                Ok(ring)
            }
            "offset" => {
                self.offsets = self
                    .offsets
                    .checked_sub(1)
                    .context("offset operation budget exceeded")?;
                let n = self.profile_facets(op)?;
                let radius = self.profile_value(op, "r")?;
                self.freeze(&radius);
                let input = self.outline(child(&op.children)?)?;
                let ring =
                    offset::round_offset(&input, radius.value, n).map_err(anyhow::Error::msg)?;
                self.reserve_profile(ring.len())?;
                validate_polygon(&ring)?;
                Ok(ring)
            }
            _ => bail!("unsupported extruded profile {}", op.kind),
        }
    }

    pub(super) fn extrude(&mut self, op: &Call) -> Result<Node> {
        let vertices = self.outline(child(&op.children)?)?;
        let height = self.profile_value(op, "height")?;
        let z = self.mix(&[(-0.5, &height)])?;
        let body = Node::Sweep(Sweep::Polygon { vertices, height });
        Ok(if op.center {
            Node::Translate {
                offset: [literal(0.), literal(0.), z],
                child: Box::new(body),
            }
        } else {
            body
        })
    }

    fn planar(&mut self, op: &Call) -> Result<Vec<Pair>> {
        match op.kind.as_str() {
            "polygon" => Ok(self
                .outline(op)?
                .into_iter()
                .map(|xy| xy.map(literal))
                .collect()),
            "square" => {
                ensure!(op.children.is_empty(), "square cannot have children");
                let [x, y] = if op.slots.contains_key("size") {
                    let w = self.profile_value(op, "size")?;
                    [w.clone(), w]
                } else {
                    [self.profile_value(op, "x")?, self.profile_value(op, "y")?]
                };
                let lower = if op.center { -0.5 } else { 0. };
                let left = self.mix(&[(lower, &x)])?;
                let right = self.mix(&[(lower + 1., &x)])?;
                let bottom = self.mix(&[(lower, &y)])?;
                let top = self.mix(&[(lower + 1., &y)])?;
                self.reserve_profile(4)?;
                Ok(vec![
                    [left.clone(), bottom.clone()],
                    [right.clone(), bottom],
                    [right, top.clone()],
                    [left, top],
                ])
            }
            "circle" => {
                ensure!(
                    op.children.is_empty()
                        && !(op.slots.contains_key("d") && op.slots.contains_key("r")),
                    "ambiguous circle"
                );
                let r = if op.slots.contains_key("d") {
                    let d = self.profile_value(op, "d")?;
                    self.mix(&[(0.5, &d)])?
                } else {
                    self.profile_value(op, "r")?
                };
                let n = self.profile_facets(op)?;
                self.reserve_profile(n)?;
                support(n, &[origin()])?
                    .into_iter()
                    .map(|(_, [c, s])| Ok([self.mix(&[(c, &r)])?, self.mix(&[(s, &r)])?]))
                    .collect()
            }
            "translate" => {
                let x = self.profile_value(op, "x")?;
                let y = self.profile_value(op, "y")?;
                if op.slots.contains_key("z") {
                    let z = self.profile_value(op, "z")?;
                    ensure!(z.value == 0., "nonplanar translation");
                    self.freeze(&z);
                }
                self.planar(child(&op.children)?)?
                    .into_iter()
                    .map(|[u, v]| {
                        Ok([
                            self.mix(&[(1., &u), (1., &x)])?,
                            self.mix(&[(1., &v), (1., &y)])?,
                        ])
                    })
                    .collect()
            }
            "hull" => {
                let mut cloud = vec![];
                for stmt in &op.children {
                    let Statement::Call(profile) = stmt else {
                        bail!("non-planar hull operand")
                    };
                    cloud.extend(self.planar(profile)?);
                }
                self.convex(cloud, 4096)
            }
            _ => bail!("unsupported revolution profile {}", op.kind),
        }
    }

    pub(super) fn revolve(&mut self, op: &Call) -> Result<Node> {
        let facets = self.profile_facets(op)?;
        let planar = self.planar(child(&op.children)?)?;
        // The supported section is filled from its axis to a single
        // nonnegative outer radius. No implicit closing of an annulus.
        let mut axis = vec![];
        let mut stations = vec![];
        for [r, z] in planar {
            ensure!(r.value >= 0., "profile crosses revolution axis");
            if r.value == 0. {
                self.freeze(&r);
                axis.push(z);
            } else {
                stations.push([z, r]);
            }
        }
        axis.sort_by(|a, b| a.value.total_cmp(&b.value));
        stations.sort_by(|a, b| a[0].value.total_cmp(&b[0].value));
        ensure!(
            axis.len() == 2 && stations.len() >= 2,
            "revolution requires a full axis edge"
        );
        let ends = [&stations[0], stations.last().unwrap()];
        for (z, station) in axis.iter().zip(ends) {
            self.coincident(z, &station[0])?;
        }
        validate_convex_stations(&stations)?;
        self.reserve_profile(stations.len())?;
        Ok(Node::Sweep(Sweep::Radial {
            facets,
            centers: vec![origin()],
            stations,
        }))
    }

    fn coincident(&mut self, p: &Dim, q: &Dim) -> Result<()> {
        ensure!(p.value == q.value, "incompatible section coordinates");
        if p != q {
            let delta = self.mix(&[(1., p), (-1., q)])?;
            self.freeze(&delta);
        }
        Ok(())
    }

    /// Remove duplicates and interior points, retaining source formulae on
    /// exposed points. Coincident independent controls must remain locked.
    fn convex(&mut self, mut p: Vec<Pair>, limit: usize) -> Result<Vec<Pair>> {
        ensure!(!p.is_empty() && p.len() <= limit, "invalid hull input size");
        p.sort_by(|a, b| at(a).partial_cmp(&at(b)).unwrap());
        for pair in p.windows(2) {
            if at(&pair[0]) == at(&pair[1]) {
                for (a, b) in pair[0].iter().zip(&pair[1]) {
                    self.coincident(a, b)?;
                }
            }
        }
        p.dedup_by(|a, b| at(a) == at(b));
        if p.len() < 3 {
            return Ok(p);
        }
        let mut shape = Vec::<Pair>::new();
        for _ in 0..2 {
            let base = shape.len();
            for next in &p {
                while shape.len() >= base + 2 {
                    let [x, y] = at(&shape[shape.len() - 2]);
                    let [u, v] = at(shape.last().unwrap());
                    let [a, b] = at(next);
                    if (u - x) * (b - y) > (v - y) * (a - x) {
                        break;
                    }
                    shape.pop();
                }
                shape.push(next.clone());
            }
            shape.pop();
            p.reverse();
        }
        ensure!(shape.len() >= 2, "degenerate hull");
        Ok(shape)
    }
}

/// A hull of copies of a revolution equals their pointwise section hull
/// only when the generating solid is convex. Check again before emission
/// on programs that can originate outside the OpenSCAD frontend.
pub(crate) fn validate_convex_stations(stations: &[Pair]) -> Result<()> {
    ensure!(
        (2..=4096).contains(&stations.len())
            && stations.iter().all(|p| Domain::Number.permits(p[0].value)
                    && Domain::Positive.permits(p[1].value)),
        "invalid station profile"
    );
    ensure!(
        stations.windows(2).all(|w| w[0][0].value < w[1][0].value),
        "coincident profile rings"
    );
    for w in stations.windows(3) {
        let ([x, r], [y, s], [z, t]) = (at(&w[0]), at(&w[1]), at(&w[2]));
        ensure!(
            (s - r) * (z - y) >= (t - s) * (y - x),
            "non-convex revolution profile"
        );
    }
    Ok(())
}

struct Round {
    facets: usize,
    centers: Vec<Pair>,
    stations: Vec<Pair>,
}

impl Compiler<'_> {
    pub(super) fn join_rounds(&mut self, nodes: Vec<Node>) -> Result<Node> {
        let Round {
            facets,
            centers,
            stations,
        } = self.collect_rounds(nodes)?;
        Ok(Node::Sweep(Sweep::Radial {
            facets,
            centers,
            stations,
        }))
    }

    fn collect_rounds(&mut self, nodes: Vec<Node>) -> Result<Round> {
        let mut pieces = nodes.into_iter();
        let mut group = self.round(pieces.next().context("empty hull")?)?;
        for item in pieces {
            let other = self.round(item)?;
            ensure!(
                group.facets == other.facets && group.stations.len() == other.stations.len(),
                "hull requires copies of one faceted profile"
            );
            for (p, q) in group
                .stations
                .iter()
                .flatten()
                .zip(other.stations.iter().flatten())
            {
                self.coincident(p, q)?;
            }
            group.centers.extend(other.centers);
        }
        group.centers = self.convex(group.centers, 256)?;
        // The native ruled loft connects corresponding vertices across Z.
        // An edit which rotates a hull edge relative to P could reorder
        // those vertices. Admit only motions parallel to each old edge.
        if group.centers.len() > 1 {
            for (a, b) in group
                .centers
                .iter()
                .zip(group.centers.iter().cycle().skip(1))
            {
                let [x, y] = at(a);
                let [u, v] = at(b);
                let delta = self.mix(&[
                    (v - y, &b[0]),
                    (y - v, &a[0]),
                    (x - u, &b[1]),
                    (u - x, &a[1]),
                ])?;
                self.freeze(&delta);
            }
        }
        let n = support(group.facets, &group.centers)?.len();
        self.reserve_profile(n * group.stations.len())?;
        Ok(group)
    }

    fn round(&mut self, node: Node) -> Result<Round> {
        Ok(match node {
            Node::Sweep(Sweep::Radial {
                facets,
                centers,
                stations,
            }) => Round {
                facets,
                centers,
                stations,
            },
            Node::Cylinder {
                height,
                bottom_radius: r,
                top_radius,
                facets,
                center,
            } => {
                ensure!(r == top_radius, "hull requires untapered cylinders");
                let low = if center { -0.5 } else { 0. };
                let bottom = self.mix(&[(low, &height)])?;
                let top = self.mix(&[(low + 1., &height)])?;
                // Convert a diameter binding before storing it as a length.
                let radius = self.mix(&[(1., &r)])?;
                Round {
                    facets,
                    centers: vec![origin()],
                    stations: vec![[bottom, radius.clone()], [top, radius]],
                }
            }
            Node::Translate {
                offset: [x, y, z],
                child,
            } => {
                let mut shape = self.round(*child)?;
                for [u, v] in &mut shape.centers {
                    *u = self.mix(&[(1., u), (1., &x)])?;
                    *v = self.mix(&[(1., v), (1., &y)])?;
                }
                for [w, _] in &mut shape.stations {
                    *w = self.mix(&[(1., w), (1., &z)])?;
                }
                shape
            }
            Node::Rotate {
                degrees: [x, y, z],
                child,
            } => {
                let mut shape = self.round(*child)?;
                ensure!(
                    x.value == 0. && y.value == 0. && (z.value * shape.facets as f64) % 360. == 0.,
                    "rotated hull does not preserve its polygon directions"
                );
                let (s, c) = expr::sin_cos(z.value);
                for p in &mut shape.centers {
                    *p = [
                        self.mix(&[(c, &p[0]), (-s, &p[1])])?,
                        self.mix(&[(s, &p[0]), (c, &p[1])])?,
                    ];
                }
                shape
            }
            Node::Union(group) => self.collect_rounds(group)?,
            _ => bail!("hull requires translated copies of a convex radial profile"),
        })
    }
}
