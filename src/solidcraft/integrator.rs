//! Numerical volume of an ordered CSG prefix. At fixed (y,z) every primitive
//! occupies one closed X interval. Clip these in timeline order, then integrate
//! their total remaining length. Volume convergence is an estimate. Bounds are
//! returned only if a surviving support point witnesses every extremum.
use anyhow::{Result, ensure};

type Point = [f64; 3];
type Bounds = [Point; 2];

#[derive(Clone, Copy)]
pub(super) struct Stock {
    /// Bottom-plane midpoint of a stadium along X, with a rounded upper rim.
    pub center: Point,
    pub span: f64,
    pub radius: f64,
    pub height: f64,
    pub round: f64,
}

#[derive(Clone, Copy)]
pub(super) enum Tool {
    Cylinder {
        base: Point,
        axis: Point,
        radius: f64,
        height: f64,
    },
    Box {
        center: Point,
        size: Point,
    },
}

const CAP: usize = 17;
const BUDGET: usize = 150_000;
pub(super) const RELATIVE_THRESHOLD: f64 = 1e-4;

impl Tool {
    /// Axis-aligned envelope of this tool before any Boolean operations.
    pub(super) fn bounds(mut self) -> Result<Bounds> {
        self.validate()?;
        Ok([-1., 1.].map(|side| std::array::from_fn(|i| self.support(i, side)[i])))
    }

    fn validate(&mut self) -> Result<()> {
        let positive = |n: f64| (1e-6..1e9).contains(&n);
        let valid = |p: &Point| p.iter().all(|x| x.abs() < 1e9);
        match self {
            Self::Box { center, size } => ensure!(
                valid(center) && size.iter().all(|&s| positive(s)),
                "invalid box dimensions"
            ),
            Self::Cylinder {
                base,
                axis,
                radius,
                height,
            } => {
                let norm = (axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
                ensure!(
                    valid(base)
                        && positive(*radius)
                        && positive(*height)
                        && axis[0] == 0.
                        && (norm - 1.).abs() <= 1e-10,
                    "expected a finite cylinder with unit axis in the YZ plane"
                );
                axis[1] /= norm;
                axis[2] /= norm;
            }
        }
        Ok(())
    }

    /// Conservative point exclusion with a small margin at tool boundaries.
    fn touches(self, p: Point) -> bool {
        let eps = 1e-7 + 128. * f64::EPSILON * p.iter().map(|a| a.abs()).fold(1., f64::max);
        match self {
            Self::Box { center, size } => {
                (0..3).all(|i| (p[i] - center[i]).abs() <= size[i] / 2. + eps)
            }
            Self::Cylinder {
                base,
                axis: [_, uy, uz],
                radius,
                height,
            } => {
                let (x, y, z) = (p[0] - base[0], p[1] - base[1], p[2] - base[2]);
                let axial = y * uy + z * uz;
                let radial = y * uz - z * uy;
                axial >= -eps
                    && axial <= height + eps
                    && x * x + radial * radial <= (radius + eps) * (radius + eps)
            }
        }
    }

    fn support(self, i: usize, sign: f64) -> Point {
        match self {
            Self::Box { mut center, size } => {
                center[i] += sign * size[i] / 2.;
                center
            }
            Self::Cylinder {
                base,
                axis,
                radius,
                height,
            } => {
                let t = if axis[i] == 0. {
                    height / 2.
                } else if sign * axis[i] > 0. {
                    height
                } else {
                    0.
                };
                let a = axis[1];
                let b = axis[2];
                let radial = match i {
                    0 => [1., 0., 0.],
                    1 if b != 0. => [0., b.abs(), -a * b.signum()],
                    2 if a != 0. => [0., -b * a.signum(), a.abs()],
                    _ => [0.; 3],
                };
                std::array::from_fn(|j| base[j] + t * axis[j] + sign * radius * radial[j])
            }
        }
    }
}

fn bounds(stock: Stock, tools: &[(bool, Tool)]) -> Result<Bounds> {
    let mut limits = [[0.; 3]; 2];
    let [x, y, z] = stock.center;
    for (side, sign) in [-1., 1.].into_iter().enumerate() {
        for i in 0..3 {
            let mid = z + (stock.height - stock.round) / 2.;
            let p = match i {
                0 => [x + sign * (stock.span / 2. + stock.radius), y, mid],
                1 => [x, y + sign * stock.radius, mid],
                _ => [x, y, z + side as f64 * stock.height],
            };
            let mut best = sign * p[i];
            let mut surviving = !tools.iter().any(|&(add, t)| !add && t.touches(p));
            for (k, &(add, t)) in tools.iter().enumerate() {
                if !add {
                    continue;
                }
                let witness = t.support(i, sign);
                let value = sign * witness[i];
                if value >= best {
                    let clear = !tools[k + 1..]
                        .iter()
                        .any(|&(join, cut)| !join && cut.touches(witness));
                    surviving = clear || (value == best && surviving);
                    best = value;
                }
            }
            ensure!(surviving, "CSG extent removed or unverified");
            limits[side][i] = best * sign;
        }
    }
    Ok(limits)
}

/// A tool section at one Z. For y in range the occupied half-width in X is
/// flat + sqrt(r² - (a*y+b)²). A box has just the constant term.
#[derive(Clone, Copy)]
struct Band {
    add: bool,
    range: [f64; 2],
    x: f64,
    flat: f64,
    r2: f64,
    a: f64,
    b: f64,
}
impl Band {
    fn at(self, y: f64) -> [f64; 2] {
        let d = self.a * y + self.b;
        let half = self.flat + (self.r2 - d * d).max(0.).sqrt();
        [self.x - half, self.x + half]
    }

    fn clip(&mut self, a: f64, b: f64, lo: f64, hi: f64) {
        if a == 0. {
            if b < lo || b > hi {
                self.range = [0.; 2];
            }
        } else {
            let p = (lo - b) / a;
            let q = (hi - b) / a;
            self.range[0] = self.range[0].max(p.min(q));
            self.range[1] = self.range[1].min(p.max(q));
        }
    }
}

fn sections(z: f64, stock: Stock, tools: &[(bool, Tool)], bands: &mut Vec<Band>) {
    bands.clear();
    let [x, y, bottom] = stock.center;
    let top = bottom + stock.height;
    if z >= bottom && z <= top {
        let q = stock.round;
        let h = (z - top + q).max(0.);
        let r = stock.radius - q + (q * q - h * h).max(0.).sqrt();
        bands.push(Band {
            add: true,
            range: [y - r, y + r],
            x,
            flat: stock.span / 2.,
            r2: r * r,
            a: 1.,
            b: -y,
        });
    }
    for &(add, t) in tools {
        match t {
            Tool::Box {
                center: [x, y, cz],
                size: [w, d, h],
            } if (z - cz).abs() <= h / 2. => {
                bands.push(Band {
                    add,
                    range: [y - d / 2., y + d / 2.],
                    x,
                    flat: w / 2.,
                    r2: 0.,
                    a: 0.,
                    b: 0.,
                });
            }
            Tool::Cylinder {
                base: [x, y, bottom],
                axis: [_, a, b],
                radius: r,
                height: h,
            } => {
                let dz = z - bottom;
                let mut band = Band {
                    add,
                    range: [f64::NEG_INFINITY, f64::INFINITY],
                    x,
                    flat: 0.,
                    r2: r * r,
                    a: b,
                    b: -y * b - dz * a,
                };
                band.clip(a, -a * y + b * dz, 0., h);
                band.clip(b, band.b, -r, r);
                if band.range[0] < band.range[1] {
                    bands.push(band);
                }
            }
            _ => {}
        }
    }
}

/// Keep disjoint intervals in arbitrary order. Each operation can increase
/// the count by at most one, so CAP includes the stock and every tool.
fn length(y: f64, bands: &[Band]) -> f64 {
    let [p, q] = bands[0].at(y);
    if bands.len() == 1 {
        return q - p;
    }
    if bands.len() == 2 {
        let [r, s] = bands[1].at(y);
        let overlap = (q.min(s) - p.max(r)).max(0.);
        return (q - p) - overlap + if bands[1].add { s - r } else { 0. };
    }
    let mut xs = [[0.; 2]; CAP];
    xs[0] = [p, q];
    let mut n = 1;
    for band in &bands[1..] {
        let [mut lo, mut hi] = band.at(y);
        let mut i = 0;
        while i < n {
            let [p, q] = xs[i];
            if lo >= q || hi <= p {
                i += 1;
            } else if band.add {
                lo = lo.min(p);
                hi = hi.max(q);
                n -= 1;
                xs[i] = xs[n];
            } else if p < lo && hi < q {
                xs[i][1] = lo;
                xs[n] = [hi, q];
                n += 1;
                break;
            } else if p < lo {
                xs[i][1] = lo;
                i += 1;
            } else if hi < q {
                xs[i][0] = hi;
                i += 1;
            } else {
                n -= 1;
                xs[i] = xs[n];
            }
        }
        if band.add {
            xs[n] = [lo, hi];
            n += 1;
        }
    }
    let mut length = 0.;
    for &[p, q] in &xs[..n] {
        length += q - p;
    }
    length
}

fn sort(events: &mut Vec<f64>) {
    events.sort_unstable_by(f64::total_cmp);
    events.dedup();
}

fn z_events(stock: Stock, tools: &[(bool, Tool)]) -> Vec<f64> {
    let [_, y, z] = stock.center;
    let top = z + stock.height;
    let mut events = vec![z, top - stock.round, top];
    // The projection of a finite cylinder with axis in YZ is a rectangle.
    // Include every vertex and crossing of these projected edges so thin
    // tools do not disappear between quadrature nodes.
    let mut lines = vec![];
    for sy in [-1., 1.] {
        lines.push(([y + sy * stock.radius, z], [0., stock.height - stock.round]));
    }
    for &(_, tool) in tools {
        let vertices = [(-1., -1.), (-1., 1.), (1., 1.), (1., -1.)].map(|(s, t)| match tool {
            Tool::Box {
                center: [_, y, z],
                size: [_, d, h],
            } => [y + s * d / 2., z + t * h / 2.],
            Tool::Cylinder {
                base: [_, y, z],
                axis: [_, a, b],
                radius: r,
                height: h,
            } => {
                let u = (1. + s) * h / 2.;
                [y + a * u + t * b * r, z + b * u - t * a * r]
            }
        });
        for i in 0..4 {
            let p = vertices[i];
            let q = vertices[(i + 1) % 4];
            events.push(p[1]);
            lines.push((p, [q[0] - p[0], q[1] - p[1]]));
        }
    }
    for (i, &([y1, z1], [a, b])) in lines.iter().enumerate() {
        // Also split where a projected edge crosses a quarter-circle of
        // the rolled rim. Use the distance to the line, not subtraction
        // of large quadratic roots, to retain short intersections.
        let norm2 = a * a + b * b;
        if norm2 > 0. {
            let q = stock.round;
            for sign in [-1., 1.] {
                let dy = y + sign * (stock.radius - q) - y1;
                let dz = top - q - z1;
                let cross = a * dz - b * dy;
                let r2 = q * q - cross * cross / norm2;
                if r2 >= 0. {
                    let tc = (dy * a + dz * b) / norm2;
                    let dt = (r2 / norm2).sqrt();
                    for t in [tc - dt, tc + dt] {
                        if t > 0. && t < 1. && sign * (a * t - dy) >= 0. && b * t >= dz {
                            events.push(z1 + t * b);
                        }
                    }
                }
            }
        }
        for &([y2, z2], [c, d]) in &lines[..i] {
            let det = a * d - b * c;
            if det == 0. {
                continue;
            }
            let t = ((y2 - y1) * d - (z2 - z1) * c) / det;
            let u = ((y2 - y1) * b - (z2 - z1) * a) / det;
            if t > 0. && t < 1. && u > 0. && u < 1. {
                events.push(z1 + t * b);
            }
        }
    }
    sort(&mut events);
    events
}

fn y_events(bands: &[Band], events: &mut Vec<f64>) {
    events.clear();
    for band in bands {
        events.extend(band.range);
        // Crossings of constant side walls with cylinder/profile arcs.
        if band.a == 0. {
            continue;
        }
        for other in bands.iter().filter(|v| v.a == 0.) {
            for edge in other.at(0.) {
                let gap = (edge - band.x).abs() - band.flat;
                if gap >= 0. && gap * gap < band.r2 {
                    let rem = (band.r2 - gap * gap).sqrt();
                    for y in [(-rem - band.b) / band.a, (rem - band.b) / band.a] {
                        if y > band.range[0].max(other.range[0])
                            && y < band.range[1].min(other.range[1])
                        {
                            events.push(y);
                        }
                    }
                }
            }
        }
    }
    sort(events);
}

// Positive abscissae and weights of Gauss–Legendre rules on [-1,1].
const FOUR: &[(f64, f64)] = &[
    (0.3399810435848563, 0.6521451548625461),
    (0.8611363115940526, 0.34785484513745385),
];
const SIX: &[(f64, f64)] = &[
    (0.2386191860831969, 0.46791393457269104),
    (0.6612093864662645, 0.3607615730481386),
    (0.932469514203152, 0.17132449237917036),
];
const EIGHT: &[(f64, f64)] = &[
    (0.1834346424956498, 0.362683783378362),
    (0.525532409916329, 0.31370664587788727),
    (0.7966664774136267, 0.22238103445337448),
    (0.9602898564975363, 0.10122853629037626),
];

fn integrate(
    stock: Stock,
    tools: &[(bool, Tool)],
    zcuts: &[f64],
    rule: &[(f64, f64)],
    budget: &mut usize,
) -> Result<Vec<f64>> {
    // Cubic remapping gives zero endpoint velocity and regularises the
    // square-root singularity where a cylinder reaches its silhouette.
    let mut nodes = Vec::new();
    for &(x, w) in rule {
        for t in [(1. - x) / 2., (1. + x) / 2.] {
            nodes.push((t * t * (3. - 2. * t), 3. * w * t * (1. - t)));
        }
    }
    let mut bands = Vec::with_capacity(CAP);
    let mut active = Vec::with_capacity(CAP);
    let mut ycuts = Vec::new();
    let mut result = Vec::with_capacity(zcuts.len());
    for pair in zcuts.windows(2) {
        let mut volume = 0.;
        let dz = pair[1] - pair[0];
        for &(u, wz) in &nodes {
            sections(pair[0] + dz * u, stock, tools, &mut bands);
            y_events(&bands, &mut ycuts);
            for seg in ycuts.windows(2) {
                let dy = seg[1] - seg[0];
                active.clear();
                for band in &bands {
                    if (band.add || !active.is_empty())
                        && band.range[0] <= seg[0]
                        && band.range[1] >= seg[1]
                    {
                        active.push(*band);
                    }
                }
                if active.is_empty() {
                    continue;
                }
                ensure!(*budget >= nodes.len(), "CSG integration budget exceeded");
                *budget -= nodes.len();
                let mut sum = 0.;
                for &(v, wy) in &nodes {
                    sum += wy * length(seg[0] + dy * v, &active);
                }
                volume += sum * dy * wz * dz;
            }
        }
        result.push(volume);
    }
    Ok(result)
}

/// True joins material, false cuts it from the current body.
pub(super) fn measure(stock: Stock, tools: &[(bool, Tool)]) -> Result<(f64, Bounds)> {
    ensure!(tools.len() < CAP, "too many CSG tools to measure");
    ensure!(
        stock.center.iter().all(|x| x.abs() < 1e9)
            && [stock.span, stock.radius, stock.height, stock.round]
                .into_iter()
                .all(|x| (1e-6..1e9).contains(&x))
            && stock.round < stock.radius.min(stock.height),
        "invalid rounded stadium dimensions"
    );
    let mut tools = tools.to_vec();
    for (_, t) in &mut tools {
        t.validate()?;
    }
    let limits = bounds(stock, &tools)?;
    let zcuts = z_events(stock, &tools);
    let mut budget = BUDGET;
    let mut prev = integrate(stock, &tools, &zcuts, FOUR, &mut budget)?;
    for rule in [SIX, EIGHT] {
        let next = integrate(stock, &tools, &zcuts, rule, &mut budget)?;
        let v = next.iter().sum::<f64>();
        // Compare each slab independently. Opposite changes in disjoint
        // regions cannot cancel to give a false global convergence signal.
        let delta = next
            .iter()
            .zip(&prev)
            .map(|(x, y)| (x - y).abs())
            .sum::<f64>();
        if v.is_finite() && v > 0. && delta <= v * RELATIVE_THRESHOLD {
            return Ok((v, limits));
        }
        prev = next;
    }
    anyhow::bail!("CSG volume estimate did not converge")
}
