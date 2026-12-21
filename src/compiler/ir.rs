//! Only explicitly constrained operations enter the writable language.
use super::profile::{Metrics, Profile};
use anyhow::{Context, Result, bail, ensure};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Quantity {
    Mm(f64),
    Scalar(f64),
}

impl Quantity {
    pub fn value(self) -> f64 {
        match self {
            Self::Mm(v) | Self::Scalar(v) => v,
        }
    }
    pub fn with_value(self, v: f64) -> Self {
        match self {
            Self::Mm(_) => Self::Mm(v),
            Self::Scalar(_) => Self::Scalar(v),
        }
    }
    fn mm(self) -> Result<f64> {
        match self {
            Self::Mm(v) => Ok(v),
            _ => bail!("expected a length"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Rule {
    Input(Quantity),
    Reference(String),
    SubtractMm { from: String, mm: f64 },
}

/// A shared profile on the XY plane, followed by a positive normal extrusion.
/// An annular sketch exposes its two driving radii. Other sections retain
/// their closed curves. All pads share an extrusion length.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pad {
    pub sketch: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub inner: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub outer: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile: Option<Profile>,
    pub pad: String,
    pub length: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Program {
    pub id: String,
    pub rules: BTreeMap<String, Rule>,
    pub solid: Option<Pad>,
}

#[derive(Debug, Clone, Copy)]
pub struct Extrusion {
    pub inner: f64,
    pub outer: f64,
    pub length: f64,
    pub profile: Option<Metrics>,
}
impl Extrusion {
    pub fn volume(self) -> f64 {
        if let Some(profile) = self.profile {
            return profile.area_mm2 * self.length;
        }
        std::f64::consts::PI * (self.outer.powi(2) - self.inner.powi(2)) * self.length
    }
}

#[derive(Debug)]
pub struct Checked<'a> {
    pub source: &'a Program,
    pub ordered: Vec<String>,
    pub values: BTreeMap<String, Quantity>,
    pub extrusion: Option<Extrusion>,
}
pub fn identifier(s: &str) -> bool {
    s.len() <= 128
        && s.as_bytes()
            .first()
            .is_some_and(|b| b.is_ascii_alphabetic() || *b == b'_')
        && s.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
}
impl Program {
    pub fn check(&self) -> Result<Checked<'_>> {
        ensure!(
            !self.id.trim().is_empty() && self.id.len() <= 256,
            "supply a stable design ID"
        );
        ensure!(
            !self.rules.is_empty() && self.rules.len() <= 1024,
            "expected 1 to 1024 bindings"
        );
        let mut checked = Checked {
            source: self,
            ordered: vec![],
            values: BTreeMap::new(),
            extrusion: None,
        };
        let mut pending: BTreeSet<_> = self.rules.keys().cloned().collect();
        // Topological order. A missing or cyclic driver never gets a default value.
        while !pending.is_empty() {
            let before = pending.len();
            for name in pending.clone() {
                ensure!(identifier(&name), "unsupported binding name {name}");
                let q = match &self.rules[&name] {
                    Rule::Input(q) => *q,
                    Rule::Reference(key) => {
                        let Some(v) = checked.values.get(key) else {
                            continue;
                        };
                        *v
                    }
                    Rule::SubtractMm { from, mm } => {
                        ensure!(mm.is_finite() && *mm >= 0., "invalid length operand");
                        let Some(v) = checked.values.get(from) else {
                            continue;
                        };
                        Quantity::Mm(v.mm()? - mm)
                    }
                };
                ensure!(
                    q.value().is_finite() && q.value().abs() < 1e9,
                    "invalid dimension for {name}"
                );
                checked.values.insert(name.clone(), q);
                pending.remove(&name);
                checked.ordered.push(name);
            }
            ensure!(
                pending.len() < before,
                "missing or cyclic dependencies {pending:?}"
            );
        }
        if let Some(p) = &self.solid {
            let mm = |s: &str| {
                checked
                    .values
                    .get(s)
                    .context("missing sketch or pad binding")?
                    .mm()
            };
            let length = mm(&p.length)?;
            ensure!(length > 0., "invalid pad height");
            let part = if let Some(profile) = &p.profile {
                ensure!(
                    p.inner.is_empty() && p.outer.is_empty(),
                    "ambiguous profile"
                );
                Extrusion {
                    inner: 0.,
                    outer: 0.,
                    length,
                    profile: Some(profile.check()?),
                }
            } else {
                let (inner, outer) = (mm(&p.inner)?, mm(&p.outer)?);
                ensure!(
                    inner > 1e-6 && outer - inner > 1e-6 && length > 1e-6,
                    "invalid annular pad dimensions"
                );
                Extrusion {
                    inner,
                    outer,
                    length,
                    profile: None,
                }
            };
            checked.extrusion = Some(part);
        }
        Ok(checked)
    }
    pub fn set(&mut self, name: &str, value: f64) -> Result<()> {
        let Some(Rule::Input(q)) = self.rules.get_mut(name) else {
            bail!("{name} is not a shared input")
        };
        *q = q.with_value(value);
        Ok(())
    }
    pub fn merge(&self, left: &Self, right: &Self) -> Result<Self> {
        self.check()?;
        left.check()?;
        right.check()?;
        let mut out = self.clone();
        for branch in [left, right] {
            ensure!(
                self.id == branch.id
                    && self.solid == branch.solid
                    && self.rules.keys().eq(branch.rules.keys()),
                "program identity or structure changed. Republish it"
            );
        }
        for (name, base) in &self.rules {
            let (l, r) = (&left.rules[name], &right.rules[name]);
            if l == base && r == base {
                continue;
            }
            let (Rule::Input(orig), Rule::Input(a), Rule::Input(b)) = (base, l, r) else {
                bail!("protected rule changed at {name}")
            };
            ensure!(
                orig.with_value(a.value()) == *a && orig.with_value(b.value()) == *b,
                "unit change at {name}"
            );
            ensure!(
                l == base || r == base || l == r,
                "conflicting values for {name}: {a:?} and {b:?}"
            );
            out.set(name, if l == base { b.value() } else { a.value() })?;
        }
        out.check()?;
        Ok(out)
    }
}
