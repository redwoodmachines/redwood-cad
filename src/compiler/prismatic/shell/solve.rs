//! Linear sketch solve over symbolic dimensions. Solved coordinates are exact
//! half-integer combinations of native length inputs. Equations outside this
//! subset or without a unique solution must stay with the native application.
use super::*;
use std::ops::{Add, Neg, Sub};
type Term = BTreeMap<String, i32>;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(transparent)]
pub struct Affine(pub(super) Term);

impl Affine {
    pub(super) fn input(k: &str) -> Self {
        Self(Term::from([(k.into(), 2)]))
    }
    pub(super) fn scaled(mut self, n: i32) -> Self {
        for v in self.0.values_mut() {
            *v *= n;
        }
        self.0.retain(|_, v| *v != 0);
        self
    }
    pub(super) fn get(&self, d: &Edits) -> Result<f64> {
        let mut value = 0.;
        for (k, v) in &self.0 {
            value += f64::from(*v) * d.get(k).context("dangling dimension")? / 2.;
        }
        ensure!(value.is_finite(), "non-finite solved dimension");
        Ok(value)
    }
    pub(super) fn scad(&self) -> String {
        if self.0.is_empty() {
            return "0".into();
        }
        let terms = self
            .0
            .iter()
            .map(|(k, v)| format!("({v}*rw_{k})"))
            .collect::<Vec<_>>();
        format!("(({})/2)", terms.join("+"))
    }
}
impl Add for Affine {
    type Output = Self;
    fn add(mut self, b: Self) -> Self {
        for (k, v) in b.0 {
            *self.0.entry(k).or_default() += v;
        }
        self.0.retain(|_, v| *v != 0);
        self
    }
}
impl Neg for Affine {
    type Output = Self;
    fn neg(self) -> Self {
        self.scaled(-1)
    }
}
impl Sub for Affine {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        self + (-b)
    }
}
pub(super) type Xy = [Affine; 2];
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Primitive {
    Point { p: Xy },
    Line { a: Xy, b: Xy },
    Circle { center: Xy, radius: Affine },
}
#[derive(Debug)]
pub(super) enum Cached {
    Point([f64; 2]),
    Line([f64; 2], [f64; 2]),
    Circle([f64; 2], f64),
}
pub(super) type Ref = [i32; 2];
type Key = (Ref, usize);
struct System<'a> {
    slots: BTreeMap<Key, usize>,
    cached: Vec<f64>,
    external: &'a [Primitive],
    dims: Vec<String>,
    rows: Vec<Vec<f64>>,
}
impl System<'_> {
    fn put(&mut self, index: usize, position: i32, vals: &[f64]) {
        for (axis, v) in vals.iter().enumerate() {
            self.slots
                .insert(([index as i32, position], axis), self.cached.len());
            self.cached.push(*v);
        }
    }
    fn external(&self, [i, p]: Ref, axis: usize) -> Result<Affine> {
        if (i == -1 || i == -2) && p == 1 && axis < 2 {
            return Ok(Affine::default());
        }
        ensure!(i <= -3 && axis < 2, "unexpected external point");
        match (self.external.get((-3 - i) as usize), p) {
            (Some(Primitive::Point { p }), 1) => Ok(p[axis].clone()),
            (Some(Primitive::Line { a, .. }), 1) => Ok(a[axis].clone()),
            (Some(Primitive::Line { b, .. }), 2) => Ok(b[axis].clone()),
            _ => bail!("unknown external coordinate"),
        }
    }
    fn equation(&mut self, terms: &[(Ref, i32)], axis: usize, mut rhs: Affine) -> Result<()> {
        let mut row = vec![0.; self.cached.len()];
        for &(point, mult) in terms {
            if point[0] < 0 {
                rhs = rhs - self.external(point, axis)?.scaled(mult);
            } else {
                let &slot = self
                    .slots
                    .get(&(point, axis))
                    .context("unsupported coordinate reference")?;
                row[slot] += f64::from(mult);
            }
        }
        for key in &self.dims {
            row.push(f64::from(rhs.0.get(key).copied().unwrap_or(0)) / 2.);
        }
        self.rows.push(row);
        Ok(())
    }
    fn solve(mut self, values: &Edits) -> Result<BTreeMap<Key, Affine>> {
        let n = self.cached.len();
        ensure!(
            self.rows.len() == n,
            "unresolved or redundant linear sketch"
        );
        for j in 0..n {
            let p = (j..n)
                .find(|&i| self.rows[i][j] != 0.)
                .context("singular sketch")?;
            self.rows.swap(p, j);
            let pivot = self.rows[j][j];
            ensure!(matches!(pivot.abs(), 0.5 | 1.0 | 2.0), "unsupported pivot");
            for x in &mut self.rows[j] {
                *x /= pivot;
            }
            let pivot = self.rows[j].clone();
            for (i, r) in self.rows.iter_mut().enumerate() {
                let m = r[j];
                if i != j && m != 0. {
                    for (x, &p) in r.iter_mut().zip(&pivot) {
                        *x -= m * p;
                    }
                }
            }
        }
        let mut solved = BTreeMap::new();
        for (key, i) in self.slots {
            let mut expr = Affine::default();
            for (driver, &coefficient) in self.dims.iter().zip(&self.rows[i][n..]) {
                let twice = 2. * coefficient;
                ensure!(
                    twice.fract() == 0. && twice.abs() <= 8.,
                    "unsupported linear scale"
                );
                if twice != 0. {
                    expr.0.insert(driver.clone(), twice as i32);
                }
            }
            ensure!(
                near(expr.get(values)?, self.cached[i]),
                "unsolved or stale sketch coordinate {key:?}"
            );
            solved.insert(key, expr);
        }
        Ok(solved)
    }
}

/// Resolve one sketch using its actual indexed constraints. Geometry order,
/// dimension names and local identifiers need not follow any naming template.
pub(super) fn derive(
    raw: &[Cached],
    constraints: &[Constraint],
    inputs: &BTreeMap<usize, String>,
    external: &[Primitive],
    dims: &Edits,
) -> Result<Vec<Primitive>> {
    ensure!(
        !raw.is_empty() && raw.len() <= 32 && constraints.len() <= 96 && dims.len() <= 64,
        "out-of-scope sketch size"
    );
    let mut s = System {
        slots: BTreeMap::new(),
        cached: vec![],
        external,
        dims: dims.keys().cloned().collect(),
        rows: vec![],
    };
    for (i, g) in raw.iter().enumerate() {
        match g {
            Cached::Point(p) => s.put(i, 1, p),
            Cached::Line(a, b) => {
                s.put(i, 1, a);
                s.put(i, 2, b);
            }
            Cached::Circle(c, r) => {
                s.put(i, 3, c);
                s.put(i, 0, &[*r]);
            }
        }
    }
    let mut axial = Vec::new();
    for (i, c) in constraints.iter().enumerate() {
        ensure!(c.active && c.driving, "inactive or reference constraint");
        let [a, b, p] = c.elements;
        let unused = [-2000, 0];
        ensure!(p == unused || c.kind == 14, "unexpected third argument");
        let zero = Affine::default;
        let input = || -> Result<Affine> {
            Ok(Affine::input(
                inputs.get(&i).context("missing dimension binding")?,
            ))
        };
        match c.kind {
            1 => {
                for k in 0..2 {
                    s.equation(&[(a, 1), (b, -1)], k, zero())?;
                }
            }
            2 | 3 => {
                let (u, v) = if b == unused {
                    ensure!(
                        a[0] >= 0
                            && a[1] == 0
                            && matches!(raw.get(a[0] as usize), Some(Cached::Line(..))),
                        "invalid axis constraint"
                    );
                    ([a[0], 1], [a[0], 2])
                } else {
                    (a, b)
                };
                s.equation(&[(u, 1), (v, -1)], usize::from(c.kind == 2), zero())?;
            }
            6 => {
                let mut diff = [0.; 2];
                for (k, v) in diff.iter_mut().enumerate() {
                    let read = |p| -> Result<f64> {
                        Ok(s.cached[*s.slots.get(&(p, k)).context("distance to non-point")?])
                    };
                    *v = read(b)? - read(a)?;
                }
                let k = usize::from(near(diff[0], 0.));
                ensure!(
                    near(diff[1 - k], 0.) && near(diff[k].abs(), c.value),
                    "oblique length"
                );
                let sign = if diff[k] > 0. { 1 } else { -1 };
                s.equation(&[(b, sign), (a, -sign)], k, input()?)?;
                axial.push((a, b, 1 - k));
            }
            7 | 8 => s.equation(&[(b, 1), (a, -1)], (c.kind - 7) as usize, input()?)?,
            13 => {
                ensure!(b[0] <= -3 && b[1] == 0, "unsupported point-on-object");
                let Some(Primitive::Line { a: start, b: end }) = external.get((-3 - b[0]) as usize)
                else {
                    bail!("expected external edge")
                };
                ensure!(
                    (start[0] == end[0]) ^ (start[1] == end[1]),
                    "expected axis-aligned external edge"
                );
                let axis = usize::from(start[1] == end[1]);
                s.equation(&[(a, 1)], axis, start[axis].clone())?;
            }
            14 => {
                if p == [-2, 0] || p == [-1, 0] {
                    let k = usize::from(p[0] == -1);
                    s.equation(&[(a, 1), (b, 1)], k, zero())?;
                    s.equation(&[(a, 1), (b, -1)], 1 - k, zero())?;
                } else {
                    for k in 0..2 {
                        s.equation(&[(a, 1), (b, 1), (p, -2)], k, zero())?;
                    }
                }
            }
            18 => {
                ensure!(
                    a[0] >= 0
                        && a[1] == 0
                        && b == unused
                        && matches!(raw.get(a[0] as usize), Some(Cached::Circle(..))),
                    "diameter on non-circle"
                );
                s.equation(&[(a, 2)], 0, input()?)?;
            }
            _ => bail!("unsupported sketch constraint {}", c.kind),
        }
    }
    let solved = s.solve(dims)?;
    for (a, b, k) in axial {
        ensure!(
            solved[&(a, k)] == solved[&(b, k)],
            "distance loses axis alignment under edits"
        );
    }
    let mut result = Vec::new();
    for (i, g) in raw.iter().enumerate() {
        let point = |pos| [0, 1].map(|k| solved[&([i as i32, pos], k)].clone());
        result.push(match g {
            Cached::Point(_) => Primitive::Point { p: point(1) },
            Cached::Line(..) => Primitive::Line {
                a: point(1),
                b: point(2),
            },
            Cached::Circle(..) => Primitive::Circle {
                center: point(3),
                radius: solved[&([i as i32, 0], 0)].clone(),
            },
        });
    }
    Ok(result)
}
