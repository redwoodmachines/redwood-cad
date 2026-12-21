//! Normalize the exact affine arithmetic subset to a constant plus input terms.
//! No regression or finite differencing. Products of inputs, variable divisors,
//! or other non-affine terms never become editable linear relationships.
use super::{Analysis, Csg, Dim, Node, Span, Sweep, Unit, analyze, geometry};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct BoundCsg {
    pub csg: Csg,
    pub formulas: BTreeMap<String, Affine>,
    pub inputs: BTreeMap<String, f64>,
}

#[derive(Debug, Default, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Affine {
    pub constant: f64,
    pub terms: BTreeMap<String, f64>,
}
impl Affine {
    fn checked(self) -> Option<Self> {
        (self.terms.len() <= 128
            && self.constant.is_finite()
            && self.terms.values().all(|v| v.is_finite()))
        .then_some(self)
    }
    pub(crate) fn scale(mut self, k: f64) -> Option<Self> {
        self.constant *= k;
        for v in self.terms.values_mut() {
            *v *= k;
        }
        self.checked()
    }
    pub(crate) fn combine(mut self, op: &str, other: Self) -> Option<Self> {
        match op {
            "+" | "-" => {
                let sign = if op == "+" { 1. } else { -1. };
                self.constant += sign * other.constant;
                for (name, value) in other.terms {
                    *self.terms.entry(name).or_default() += sign * value;
                }
                self.checked()
            }
            "*" if other.terms.is_empty() => self.scale(other.constant),
            "*" if self.terms.is_empty() => other.scale(self.constant),
            "/" if other.terms.is_empty() && other.constant != 0. => {
                self.scale(1. / other.constant)
            }
            _ => None,
        }
    }
}

struct Linearizer<'a> {
    a: &'a Analysis<'a>,
    cache: BTreeMap<String, Option<Affine>>,
    remaining: usize,
    specialized: bool,
}

impl Linearizer<'_> {
    fn parse(&mut self, scope: &str, words: &mut &[&str], min: u8, depth: u8) -> Option<Affine> {
        if depth >= 48 {
            return None;
        }
        self.remaining = self.remaining.checked_sub(1)?;
        let (&head, rest) = words.split_first()?;
        *words = rest;
        let mut result = match head {
            "(" => {
                let x = self.parse(scope, words, 0, depth + 1)?;
                *words = words.strip_prefix(&[")"])?;
                x
            }
            "-" | "+" => self
                .parse(scope, words, 5, depth + 1)?
                .scale(if head == "-" { -1. } else { 1. })?,
            "cos" | "sin" if words.first() == Some(&"(") => {
                if self.a.file.shadowed.contains(head) {
                    return None;
                }
                *words = &words[1..];
                let angle = self.parse(scope, words, 0, depth + 1)?;
                *words = words.strip_prefix(&[")"])?;
                if !angle.terms.is_empty() {
                    return None;
                }
                let (sin, cos) = super::expr::sin_cos(angle.constant);
                Affine {
                    constant: if head == "cos" { cos } else { sin },
                    ..Default::default()
                }
            }
            value if super::lex::reference(value) => {
                let target = self.a.file.lookup(scope, value)?;
                self.field(target, depth + 1)?
            }
            n => Affine {
                constant: n.parse().ok()?,
                terms: BTreeMap::new(),
            }
            .checked()?,
        };
        while let Some((&op, rest)) = words.split_first() {
            let rank = match op {
                "+" | "-" => 1,
                "*" | "/" => 3,
                _ => break,
            };
            if rank < min {
                break;
            }
            *words = rest;
            let rhs = self.parse(scope, words, rank + 1, depth + 1)?;
            result = result.combine(op, rhs)?;
        }
        Some(result)
    }
    fn field(&mut self, key: &str, depth: u8) -> Option<Affine> {
        if depth >= 48 {
            return None;
        }
        if let Some(cached) = self.cache.get(key) {
            return cached.clone();
        }
        self.cache.insert(key.to_owned(), None);
        let raw = self.a.file.fields.get(key)?;
        let binding = self.a.source.bindings.get(key)?;
        // Rotations are fixed in a length-only target. Their literal values
        // can therefore enter an exact projection as constant coefficients.
        if binding.writable && (binding.unit == Unit::Degrees || !binding.unit_conflicts.is_empty())
        {
            let fixed = Affine {
                constant: binding.value?,
                ..Default::default()
            };
            self.cache.insert(key.to_owned(), Some(fixed.clone()));
            return Some(fixed);
        }
        if binding.value.is_none() && !self.specialized {
            return None;
        }
        if !matches!(binding.unit, Unit::Length | Unit::Unitless) {
            return None;
        }
        let mut form = if binding.writable {
            Affine {
                constant: 0.,
                terms: BTreeMap::from([(key.to_owned(), 1.)]),
            }
        } else {
            let selected = self.a.file.selected(&raw.scope, raw.body, &self.a.tokens)?;
            let tokens = selected.words(&self.a.tokens);
            let mut words = tokens.as_slice();
            let expr = self.parse(&raw.scope, &mut words, 0, depth + 1)?;
            if !words.is_empty() {
                return None;
            }
            expr
        };
        form.terms.retain(|_, c| *c != 0.);
        if let Some(expected) = binding.value {
            verify(self.a, &form, expected)?;
        }
        self.cache.insert(key.to_owned(), Some(form.clone()));
        Some(form)
    }
}

fn verify(a: &Analysis<'_>, form: &Affine, expected: f64) -> Option<()> {
    let mut value = form.constant;
    for (k, w) in &form.terms {
        value += a.source.bindings.get(k)?.value? * w;
    }
    (value.is_finite() && (value - expected).abs() <= 1e-10 * expected.abs().max(1.)).then_some(())
}

pub(super) type Forms = BTreeMap<String, Option<Affine>>;

/// Substitute parameters of the current invocation before normalizing.
/// Validate the result against the independent scalar interpreter.
pub(super) fn substitute(
    a: &Analysis<'_>,
    scope: &str,
    span: Span,
    locals: &Forms,
    expected: f64,
) -> Option<Affine> {
    let mut evaluator = Linearizer {
        a,
        cache: locals.clone(),
        remaining: 65_536,
        specialized: true,
    };
    let words = a.file.selected(scope, span, &a.tokens)?.words(&a.tokens);
    let mut rest = words.as_slice();
    let mut form = evaluator.parse(scope, &mut rest, 0, 0)?;
    if !rest.is_empty() {
        return None;
    }
    form.terms.retain(|_, c| *c != 0.);
    verify(a, &form, expected)?;
    Some(form)
}

pub(super) fn dimensions(
    node: &mut Node,
    f: &mut impl FnMut(&mut Dim) -> Result<()>,
) -> Result<()> {
    match node {
        Node::Sweep(Sweep::Polygon { height, .. }) => f(height)?,
        Node::Sweep(Sweep::Radial {
            centers, stations, ..
        }) => {
            centers
                .iter_mut()
                .chain(stations)
                .flatten()
                .try_for_each(f)?;
        }
        Node::Cube { size, .. } => size.iter_mut().try_for_each(f)?,
        Node::Cylinder {
            height,
            bottom_radius,
            top_radius,
            ..
        }
        | Node::AnalyticFrustum {
            height,
            bottom_radius,
            top_radius,
            ..
        } => {
            f(height)?;
            f(bottom_radius)?;
            f(top_radius)?;
        }
        Node::AnalyticCylinder { height, radius, .. } => {
            f(height)?;
            f(radius)?;
        }
        Node::Translate { offset, .. }
        | Node::Rotate {
            degrees: offset, ..
        } => {
            offset.iter_mut().try_for_each(&mut *f)?;
        }
        _ => {}
    }
    Ok(())
}

fn visit(node: &mut Node, f: &mut impl FnMut(&mut Dim) -> Result<()>) -> Result<()> {
    dimensions(node, f)?;
    match node {
        Node::Translate { child, .. } | Node::Rotate { child, .. } => {
            visit(child, f)?;
        }
        Node::Union(nodes) | Node::Intersection(nodes) => {
            for n in nodes {
                visit(n, f)?
            }
        }
        Node::Difference { base, tools } => {
            visit(base, f)?;
            for n in tools {
                visit(n, f)?
            }
        }
        _ => {}
    }
    Ok(())
}

/// Keep direct length references, including diameter inputs. On a derived length,
/// "expr:<id>" references formulas[id] in millimetres. Coefficients already
/// account for diameter-to-radius conversion. A source input that also drives a
/// fixed rotation, tessellation setting or non-affine term stays fixed throughout.
pub fn affine(bytes: &[u8]) -> Result<BoundCsg> {
    let a = analyze(bytes)?;
    let (mut csg, links) = geometry::lower(&a, true)?;
    let mut fixed = links.fixed;
    fixed.extend(
        a.source
            .bindings
            .iter()
            .filter(|(_, slot)| {
                slot.writable && (slot.unit == Unit::Degrees || !slot.unit_conflicts.is_empty())
            })
            .map(|(key, _)| key.clone()),
    );
    let mut normalizer = Linearizer {
        a: &a,
        cache: links.generated,
        remaining: 1_000_000,
        specialized: false,
    };
    // Resolve the complete dependency graph before offering editable fields.
    // A literal can occur both directly and through an unsupported calculation.
    visit(&mut csg.root, &mut |d| {
        if let Some(link) = &d.binding
            && let Some(field) = link
                .strip_prefix("diameter:")
                .unwrap_or(link)
                .strip_prefix("derived:")
            && normalizer.field(field, 0).is_none()
        {
            fixed.insert(field.to_owned());
        }
        Ok(())
    })?;
    let mut pending = fixed.iter().cloned().collect::<Vec<_>>();
    while let Some(id) = pending.pop() {
        if let Some(refs) = links.arguments.get(&id) {
            for dep in refs {
                if fixed.insert(dep.clone()) {
                    pending.push(dep.clone());
                }
            }
        }
        if let Some(b) = a.source.bindings.get(&id) {
            for dep in &b.dependencies {
                if fixed.insert(dep.clone()) {
                    pending.push(dep.clone());
                }
            }
        }
    }
    let mut used = BTreeSet::<String>::new();
    let mut formulas = BTreeMap::new();
    visit(&mut csg.root, &mut |d| {
        let Some(binding) = &d.binding else {
            return Ok(());
        };
        let (key, scale) = binding
            .strip_prefix("diameter:")
            .map_or((binding.as_str(), 1.), |k| (k, 0.5));
        if let Some(field) = key.strip_prefix("derived:") {
            let Some(mut form) = normalizer.field(field, 0).and_then(|f| f.scale(scale)) else {
                d.binding = None;
                return Ok(());
            };
            for (name, coeff) in &form.terms {
                if fixed.contains(name) {
                    form.constant +=
                        coeff * a.source.bindings[name].value.context("missing constant")?;
                }
            }
            form.terms.retain(|name, _| !fixed.contains(name));
            if form.terms.is_empty() {
                d.binding = None;
                return Ok(());
            }
            ensure!(form.constant.is_finite(), "invalid fixed term in {field}");
            verify(&a, &form, d.value).context("specialized formula disagrees with geometry")?;
            used.extend(form.terms.keys().cloned());
            formulas.insert(field.to_owned(), form);
            d.binding = Some(format!("expr:{field}"));
        } else if fixed.contains(key) {
            d.binding = None;
        } else {
            let source = a.source.bindings[key]
                .value
                .context("unresolved dimension")?;
            ensure!(source * scale == d.value, "stale source binding {key}");
            used.insert(key.to_owned());
        }
        Ok(())
    })?;
    let mut inputs = BTreeMap::new();
    for key in used {
        let binding = &a.source.bindings[&key];
        ensure!(binding.writable, "protected input {key}");
        inputs.insert(key, binding.value.context("missing input")?);
    }
    Ok(BoundCsg {
        csg,
        formulas,
        inputs,
    })
}
