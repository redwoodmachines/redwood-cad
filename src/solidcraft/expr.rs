//! A small, dimension-checked language shared by the driver DAG and feature
//! arguments. Only validated names and numeric literals can reach the emitter.
use super::{Design, DimExpr, Parameter};
use crate::scad_source::{Affine, BoundCsg, Csg, Dim, Node};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

const LIMIT: f64 = 1e9;
pub(super) fn valid_value(value: f64) -> bool {
    value.is_finite() && value.abs() < LIMIT
}
pub(super) fn identifier(name: &str) -> bool {
    name.len() <= 128
        && name
            .as_bytes()
            .first()
            .is_some_and(|v| v.is_ascii_alphabetic() || *v == b'_')
        && name.bytes().all(|v| v.is_ascii_alphanumeric() || v == b'_')
}
fn unit(s: &str) -> Result<&'static str> {
    match s {
        "mm" => Ok("mm"),
        "deg" => Ok("deg"),
        "" => Ok(""),
        _ => bail!("unsupported unit {s:?}"),
    }
}
enum Expr {
    Literal(f64, &'static str),
    Ref(String),
    Neg(Box<Self>),
    Trig(Trig, Box<Self>),
    Binary(char, Box<Self>, Box<Self>),
}

enum Trig {
    Sin,
    Cos,
}

struct Parser<'a> {
    rest: &'a str,
    remaining: usize,
}
impl Parser<'_> {
    fn eat(&mut self, c: char) -> bool {
        self.rest = self.rest.trim_start();
        if let Some(tail) = self.rest.strip_prefix(c) {
            self.rest = tail;
            true
        } else {
            false
        }
    }
    fn atom(&mut self) -> Result<Expr> {
        ensure!(self.remaining > 0, "expression is too complex");
        self.remaining -= 1;
        if self.eat('(') {
            let e = self.expr(0)?;
            ensure!(self.eat(')'), "unclosed parenthesis");
            Ok(e)
        } else if self.eat('-') {
            Ok(Expr::Neg(Box::new(self.atom()?)))
        } else if self.eat('+') {
            self.atom()
        } else if self
            .rest
            .as_bytes()
            .first()
            .is_some_and(|v| v.is_ascii_alphabetic() || *v == b'_')
        {
            let n = self
                .rest
                .bytes()
                .take_while(|v| v.is_ascii_alphanumeric() || *v == b'_')
                .count();
            let (name, tail) = self.rest.split_at(n);
            self.rest = tail;
            ensure!(identifier(name), "invalid parameter reference");
            if self.eat('(') {
                let op = match name {
                    "sin" => Trig::Sin,
                    "cos" => Trig::Cos,
                    _ => bail!("unsupported function {name:?}"),
                };
                let arg = self.expr(0)?;
                ensure!(self.eat(')'), "unclosed function argument");
                return Ok(Expr::Trig(op, Box::new(arg)));
            }
            Ok(Expr::Ref(name.to_owned()))
        } else {
            let n = self
                .rest
                .bytes()
                .take_while(|v| v.is_ascii_digit() || *v == b'.')
                .count();
            ensure!(n > 0, "expected numeric literal or named dimension");
            let mut end = n;
            let tail = &self.rest[n..];
            if tail.starts_with(['e', 'E']) {
                end += 1;
                if tail[1..].starts_with(['-', '+']) {
                    end += 1;
                }
                end += self.rest[end..]
                    .bytes()
                    .take_while(u8::is_ascii_digit)
                    .count();
            }
            let value = self.rest[..end].parse::<f64>()?;
            ensure!(valid_value(value), "non-finite or excessive literal");
            self.rest = self.rest[end..].trim_start();
            let n = self
                .rest
                .bytes()
                .take_while(u8::is_ascii_alphabetic)
                .count();
            let suffix = unit(&self.rest[..n])?;
            self.rest = &self.rest[n..];
            Ok(Expr::Literal(value, suffix))
        }
    }
    fn expr(&mut self, min: u8) -> Result<Expr> {
        let mut left = self.atom()?;
        loop {
            self.rest = self.rest.trim_start();
            let Some(op) = self.rest.chars().next() else {
                break;
            };
            let precedence = match op {
                '+' | '-' => 1,
                '*' | '/' => 2,
                _ => break,
            };
            if precedence < min {
                break;
            }
            self.rest = &self.rest[1..];
            left = Expr::Binary(op, Box::new(left), Box::new(self.expr(precedence + 1)?));
        }
        Ok(left)
    }
}

impl Expr {
    fn parse(text: &str) -> Result<Expr> {
        ensure!(text.len() <= 4096, "expression too long");
        let mut parser = Parser {
            rest: text,
            remaining: 96,
        };
        let expr = parser.expr(0)?;
        ensure!(parser.rest.is_empty(), "unsupported expression suffix");
        Ok(expr)
    }
    fn literal(&self) -> bool {
        match self {
            Self::Literal(..) => true,
            Self::Neg(x) => x.literal(),
            _ => false,
        }
    }
    fn refs(&self, out: &mut BTreeSet<String>) {
        match self {
            Self::Ref(k) => {
                out.insert(k.clone());
            }
            Self::Neg(x) | Self::Trig(_, x) => x.refs(out),
            Self::Binary(_, a, b) => {
                a.refs(out);
                b.refs(out);
            }
            _ => {}
        }
    }
    fn eval(
        &self,
        params: &BTreeMap<String, Parameter>,
        implicit_mm: bool,
    ) -> Result<(f64, &'static str, String)> {
        let (v, u, scad) = match self {
            Self::Literal(x, u) => (*x, *u, x.to_string()),
            Self::Ref(name) => {
                let p = params
                    .get(name)
                    .with_context(|| format!("unknown parameter {name}"))?;
                (p.value, unit(&p.unit)?, format!("rw_{name}"))
            }
            Self::Neg(x) => {
                let (v, u, s) = x.eval(params, implicit_mm)?;
                (-v, u, format!("(-{s})"))
            }
            Self::Trig(op, arg) => {
                let (angle, u, s) = arg.eval(params, false)?;
                ensure!(u == "deg", "expected angle in degrees");
                let radians = angle.to_radians();
                let (v, name) = match op {
                    Trig::Sin => (libm::sin(radians), "sin"),
                    Trig::Cos => (libm::cos(radians), "cos"),
                };
                // OpenSCAD's trigonometric functions also consume degrees.
                (v, "", format!("{name}({s})"))
            }
            Self::Binary(op, a, b) => {
                let (x, ux, sx) = a.eval(params, implicit_mm)?;
                let (y, uy, sy) = b.eval(params, implicit_mm)?;
                let (value, unit) = match op {
                    '+' | '-' if ux == uy => (if *op == '+' { x + y } else { x - y }, ux),
                    '+' | '-'
                        if implicit_mm
                            && ((ux == "mm" && uy.is_empty() && b.literal())
                                || (uy == "mm" && ux.is_empty() && a.literal())) =>
                    {
                        (if *op == '+' { x + y } else { x - y }, "mm")
                    }
                    '*' if ux.is_empty() => (x * y, uy),
                    '*' if uy.is_empty() => (x * y, ux),
                    '/' if y == 0. => bail!("division by zero"),
                    '/' if uy.is_empty() => (x / y, ux),
                    '/' if ux == uy => (x / y, ""),
                    _ => bail!("incompatible units {ux:?} {op} {uy:?}"),
                };
                (value, unit, format!("({sx} {op} {sy})"))
            }
        };
        ensure!(valid_value(v), "invalid derived quantity");
        Ok((v, u, scad))
    }
    fn checked(
        &self,
        params: &BTreeMap<String, Parameter>,
        expected: &str,
        implicit_mm: bool,
    ) -> Result<DimExpr> {
        let (value, u, scad) = self.eval(params, implicit_mm)?;
        ensure!(
            unit(expected)? == u || (u.is_empty() && self.literal()),
            "expected {expected:?}, got {u:?}"
        );
        Ok(DimExpr { value, scad })
    }
}

/// Derive all bindings afresh on both input and projection. Names from the file
/// can be forward references. Cycles and absent names never turn into zeros.
pub(super) fn resolve(params: &mut BTreeMap<String, Parameter>) -> Result<Vec<(String, String)>> {
    let mut incoming = BTreeMap::new();
    let mut waiting = BTreeMap::<String, Vec<String>>::new();
    let mut ready = BTreeSet::new();
    let mut expressions = BTreeMap::new();
    for (key, p) in params.iter_mut() {
        ensure!(identifier(key), "invalid binding {key:?}");
        let expr = Expr::parse(&p.expr).with_context(|| format!("parameter {key}"))?;
        let mut refs = BTreeSet::new();
        expr.refs(&mut refs);
        p.depends_on = refs.into_iter().collect();
        p.writable = !p.model && expr.literal();
        if p.depends_on.is_empty() {
            ready.insert(key.clone());
        }
        for parent in &p.depends_on {
            waiting.entry(parent.clone()).or_default().push(key.clone());
        }
        incoming.insert(key.clone(), p.depends_on.len());
        expressions.insert(key.clone(), expr);
    }
    let mut lines = Vec::new();
    while let Some(key) = ready.pop_first() {
        let v = expressions[&key]
            .checked(params, &params[&key].unit, false)
            .with_context(|| format!("parameter {key}"))?;
        let output = params.get_mut(&key).unwrap();
        output.value = v.value;
        lines.push((
            key.clone(),
            if output.writable {
                v.value.to_string()
            } else {
                v.scad
            },
        ));
        for child in waiting.get(&key).into_iter().flatten() {
            let n = incoming.get_mut(child).unwrap();
            *n -= 1;
            if *n == 0 {
                ready.insert(child.clone());
            }
        }
    }
    ensure!(
        lines.len() == params.len(),
        "missing or cyclic SolidCraft parameter reference"
    );
    Ok(lines)
}

/// Versions 63 and 66 and their version 96 resaves support bare offsets (H - 18).
/// Only the literal inherits millimetres. Named scalars remain unitless and
/// parameter declarations still use the stricter expression grammar.
pub(super) fn dim(raw: &Value, design: &Design) -> Result<DimExpr> {
    let expr = if let Some(v) = raw.as_f64() {
        Expr::Literal(v, "mm")
    } else {
        Expr::parse(raw.as_str().context("expected length expression")?)?
    };
    expr.checked(
        &design.parameters,
        "mm",
        matches!(
            design.format.as_str(),
            "solidcraft/63" | "solidcraft/66" | "solidcraft/96"
        ),
    )
}

/// Direction cosines are dimensionless. A length or angle used directly as an
/// axis component must fail even when its numeric value is zero or one.
pub(super) fn feature_scalar(raw: &Value, design: &Design) -> Result<DimExpr> {
    let expr = if let Some(v) = raw.as_f64() {
        Expr::Literal(v, "")
    } else {
        Expr::parse(raw.as_str().context("expected scalar expression")?)?
    };
    expr.checked(&design.parameters, "", false)
}

impl Expr {
    fn affine(&self, known: &BTreeMap<String, Affine>) -> Option<Affine> {
        match self {
            Self::Literal(value, _) => Some(Affine {
                constant: *value,
                terms: BTreeMap::new(),
            }),
            Self::Ref(name) => known.get(name).cloned(),
            Self::Neg(x) => x.affine(known)?.scale(-1.),
            Self::Trig(..) => None,
            Self::Binary(op, a, b) => a.affine(known)?.combine(&op.to_string(), b.affine(known)?),
        }
    }
}

/// The normalized arithmetic in DimExpr uses rw_<key> identifiers. Only the
/// source graph's writable millimetre literals may drive native dimensions.
/// A non-affine formula anywhere on a used path prevents this projection.
pub(super) struct Dimensions<'a> {
    design: &'a Design,
    known: BTreeMap<String, Affine>,
    inputs: BTreeMap<String, f64>,
    formulas: BTreeMap<String, Affine>,
}

impl<'a> Dimensions<'a> {
    pub(super) fn new(design: &'a Design, assignments: Vec<(String, String)>) -> Self {
        let mut known = BTreeMap::new();
        for (key, expression) in assignments {
            let p = &design.parameters[&key];
            let form = if p.writable {
                (p.unit == "mm").then(|| Affine {
                    constant: 0.,
                    terms: BTreeMap::from([(key.clone(), 1.)]),
                })
            } else {
                Expr::parse(&expression).ok().and_then(|x| x.affine(&known))
            };
            if let Some(mut f) = form {
                f.terms.retain(|_, c| *c != 0.);
                known.insert(format!("rw_{key}"), f);
            }
        }
        Self {
            design,
            known,
            inputs: BTreeMap::new(),
            formulas: BTreeMap::new(),
        }
    }

    pub(super) fn dimension(&mut self, d: &DimExpr) -> Result<Dim> {
        let mut form = Expr::parse(&d.scad)?
            .affine(&self.known)
            .with_context(|| format!("cannot express {} in affine length inputs", d.scad))?;
        form.terms.retain(|_, c| *c != 0.);
        let mut nominal = form.constant;
        for (key, coefficient) in &form.terms {
            let value = self.design.parameters[key].value;
            nominal += value * coefficient;
            self.inputs.insert(key.clone(), value);
        }
        ensure!(
            (nominal - d.value).abs() <= 1e-10 * d.value.abs().max(1.),
            "affine length disagrees with the source value"
        );
        let binding = if form.terms.is_empty() {
            None
        } else {
            let key = format!("dimension_{}", self.formulas.len());
            self.formulas.insert(key.clone(), form);
            Some(format!("expr:{key}"))
        };
        Ok(Dim {
            value: d.value,
            binding,
        })
    }

    pub(super) fn finish(self, root: Node) -> BoundCsg {
        BoundCsg {
            csg: Csg {
                source_sha256: self.design.source_sha256.clone(),
                root,
            },
            inputs: self.inputs,
            formulas: self.formulas,
        }
    }
}

pub(super) fn validate_counts(design: &Design) -> Result<()> {
    for f in design
        .features
        .iter()
        .filter(|f| f.kind == "pattern" && !f.suppressed)
    {
        for field in ["count1", "count2"] {
            let Some(value) = f.source["pattern"].get(field) else {
                continue;
            };
            let s = value.as_str().context("invalid pattern count")?;
            let raw = s
                .strip_prefix("round(")
                .and_then(|v| v.strip_suffix(')'))
                .unwrap_or(s);
            let count = Expr::parse(raw)?
                .checked(&design.parameters, "", false)?
                .value;
            ensure!(
                (1.0..=10000.).contains(&count) && count.fract() == 0.,
                "invalid pattern count"
            );
        }
    }
    Ok(())
}
