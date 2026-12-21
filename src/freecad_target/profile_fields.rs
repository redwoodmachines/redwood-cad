//! Declarative vector-list support. Dynamic ordered stations are expressions,
//! immutable outlines are binary coordinates, and neither requires sketches.
use super::{Length, Plan};
use crate::scad_source::{Dim, support};
use anyhow::{Context, Result, ensure};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write as _,
};

#[derive(Clone, PartialEq)]
pub struct Guard {
    pub centers: Vec<[Length; 2]>,
    pub facets: usize,
    pub signature: Vec<(usize, [f64; 2])>,
    pub radius: Length,
}
#[derive(PartialEq)]
pub struct Wire {
    pub points: Vec<[Length; 3]>,
    pub normal: [f64; 3],
    pub guard: Option<Guard>,
}
fn same_affine(a: &Length, b: &Length) -> bool {
    a.constant == b.constant && a.terms == b.terms
}
impl Wire {
    pub fn compatible(&self, next: &Self, values: &BTreeMap<String, f64>) -> Result<()> {
        ensure!(self.points.len() == next.points.len() && self.normal == next.normal);
        for (a, b) in self
            .points
            .iter()
            .flatten()
            .zip(next.points.iter().flatten())
        {
            ensure!(
                same_affine(a, b) && (a.evaluate(values)? - b.nominal).abs() < 1e-8,
                "changed indexed profile expression"
            );
        }
        match (&self.guard, &next.guard) {
            (Some(a), Some(b)) => {
                ensure!(
                    a.signature == b.signature
                        && a.facets == b.facets
                        && a.centers.len() == b.centers.len()
                        && same_affine(&a.radius, &b.radius)
                );
                ensure!(
                    a.centers
                        .iter()
                        .flatten()
                        .zip(b.centers.iter().flatten())
                        .all(|(u, v)| same_affine(u, v))
                );
            }
            (None, None) => (),
            _ => anyhow::bail!("profile guard changed"),
        }
        Ok(())
    }
    pub fn dynamic(&self) -> bool {
        self.points.iter().flatten().any(|l| !l.terms.is_empty())
    }
    pub fn names(&self) -> BTreeSet<&str> {
        self.points
            .iter()
            .flatten()
            .flat_map(|v| v.terms.keys().map(String::as_str))
            .collect()
    }
    pub fn nominal(&self) -> Vec<[f64; 3]> {
        self.points
            .iter()
            .map(|p| p.each_ref().map(|l| l.nominal))
            .collect()
    }
    pub fn evaluated(&self, v: &BTreeMap<String, f64>) -> Result<Vec<[f64; 3]>> {
        if let Some(g) = &self.guard {
            ensure!(g.radius.evaluate(v)? > 1e-7, "radial profile collapsed");
            let mut centers = Vec::new();
            for xy in &g.centers {
                let [x, y] = xy.each_ref().map(|l| {
                    l.evaluate(v).map(|value| Dim {
                        value,
                        binding: None,
                    })
                });
                centers.push([x?, y?]);
            }
            let signature = support(g.facets, &centers)?;
            ensure!(
                signature == g.signature,
                "edited center hull changed radial topology"
            );
        }
        let mut points = Vec::with_capacity(self.points.len());
        for xyz in &self.points {
            let [x, y, z] = xyz.each_ref().map(|l| l.evaluate(v));
            points.push([x?, y?, z?]);
        }
        for (a, b) in points.iter().zip(points.iter().cycle().skip(1)) {
            ensure!(
                libm::hypot(libm::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]) > 1e-7,
                "collapsed polygon edge"
            );
        }
        Ok(points)
    }
    pub fn expression(&self, p: &Plan) -> Result<String> {
        fn coord(l: &Length, p: &Plan) -> Result<String> {
            let mut out = String::new();
            if l.constant != 0. {
                write!(out, "{}", l.constant)?
            }
            for (key, &k) in &l.terms {
                if k < 0. {
                    out += if out.is_empty() { "-" } else { " - " }
                } else if !out.is_empty() {
                    out += " + ";
                }
                write!(out, "Spreadsheet.{} / (1 mm)", p.drivers[key].alias)?;
                if k.abs() != 1. {
                    write!(out, " * {}", k.abs())?
                }
            }
            if out.is_empty() {
                out.push('0');
            }
            Ok(out)
        }
        let mut out = String::from("list(");
        for (i, [x, y, z]) in self.points.iter().enumerate() {
            if i > 0 {
                out += "; ";
            }
            write!(
                out,
                "vector({}; {}; {})",
                coord(x, p)?,
                coord(y, p)?,
                coord(z, p)?
            )?;
            ensure!(out.len() <= 1 << 20, "oversized profile expression");
        }
        out.push(')');
        Ok(out)
    }
}
/// Never execute a native expression. Compare only to the generated program.
/// FreeCAD preserves operators but can omit grouping around a unit literal.
pub fn same_nodes(native: &str, expected: &str) -> Result<()> {
    fn tokens(s: &str) -> Result<Vec<String>> {
        ensure!(s.is_ascii() && s.len() <= 1 << 20);
        let s = s.replace(" / (1 mm)", " / 1 mm");
        let mut left = s.as_str();
        let mut out = Vec::new();
        while !left.is_empty() {
            left = left.trim_start();
            if left.is_empty() {
                break;
            }
            let b = left.as_bytes()[0];
            let n = if b.is_ascii_alphabetic() {
                left.bytes()
                    .take_while(|b| b.is_ascii_alphanumeric() || matches!(*b, b'_' | b'.'))
                    .count()
            } else if b.is_ascii_digit() {
                let n = left
                    .bytes()
                    .take_while(|b| b.is_ascii_digit() || *b == b'.')
                    .count();
                if matches!(left.as_bytes().get(n), Some(b'e' | b'E')) {
                    let m = n
                        + 1
                        + usize::from(matches!(left.as_bytes().get(n + 1), Some(b'+' | b'-')));
                    m + left[m..].bytes().take_while(|b| b.is_ascii_digit()).count()
                } else {
                    n
                }
            } else {
                ensure!(b"();+-*/".contains(&b), "invalid vector expression token");
                1
            };
            out.push(left[..n].to_owned());
            left = &left[n..];
        }
        Ok(out)
    }
    let got = tokens(native)?;
    let want = tokens(expected)?;
    ensure!(got.len() == want.len(), "changed vector arity");
    for (a, b) in got.iter().zip(want) {
        if a != &b {
            let x = a.parse::<f64>().context("altered profile formula token")?;
            let y = b.parse::<f64>()?;
            ensure!(
                x.is_finite() && (x - y).abs() <= 8. * f64::EPSILON * y.abs(),
                "changed profile coefficient"
            );
        }
    }
    Ok(())
}
