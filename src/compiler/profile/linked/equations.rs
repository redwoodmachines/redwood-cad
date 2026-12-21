//! A closed arithmetic subset of FreeCAD expressions. No calls, imports or
//! fallback resolution. Only lengths from the identified sheet can bind.
use anyhow::{Context, Result, ensure};
use std::collections::BTreeMap;

use super::INPUT;
const TOLERANCE_MM: f64 = 1e-8;

struct Parser<'a> {
    tail: &'a str,
    lengths: &'a BTreeMap<String, f64>,
}

impl Parser<'_> {
    fn take(&mut self, prefix: &str) -> bool {
        self.tail = self.tail.trim_start();
        if let Some(tail) = self.tail.strip_prefix(prefix) {
            self.tail = tail;
            return true;
        }
        false
    }

    // The second component is the power of mm. Only scalars and lengths
    // are admitted, including intermediate values.
    fn parse(&mut self, min: u8, depth: u8) -> Result<(f64, i8)> {
        ensure!(depth < 48, "constraint is nested too deeply");
        let sign = if self.take("-") {
            -1.
        } else {
            self.take("+");
            1.
        };
        let (x, mut power) = if self.take("(") {
            let value = self.parse(0, depth + 1)?;
            ensure!(self.take(")"), "missing closing parenthesis");
            value
        } else if self.take(INPUT) {
            let n = self
                .tail
                .bytes()
                .take_while(|b| b.is_ascii_alphanumeric() || *b == b'_')
                .count();
            let (alias, rest) = self.tail.split_at(n);
            ensure!(
                (1..=128).contains(&n) && !alias.as_bytes()[0].is_ascii_digit(),
                "invalid dimension alias"
            );
            self.tail = rest;
            (
                *self
                    .lengths
                    .get(alias)
                    .with_context(|| format!("unknown length {alias}"))?,
                1,
            )
        } else {
            let n = self
                .tail
                .bytes()
                .take_while(|b| b.is_ascii_digit() || *b == b'.')
                .count();
            ensure!(
                (1..=64).contains(&n),
                "expected decimal or bound master length"
            );
            let (number, rest) = self.tail.split_at(n);
            self.tail = rest;
            (number.parse::<f64>()?, i8::from(self.take("mm")))
        };
        let mut value = sign * x;
        loop {
            ensure!(
                value.is_finite() && value.abs() < 1e9,
                "invalid constraint value"
            );
            self.tail = self.tail.trim_start();
            let op = self.tail.as_bytes().first();
            let precedence = match op {
                Some(b'+' | b'-') => 1,
                Some(b'*' | b'/') => 2,
                _ => break,
            };
            if precedence < min {
                break;
            }
            self.tail = &self.tail[1..];
            let (rhs, rhs_power) = self.parse(precedence + 1, depth + 1)?;
            match op {
                Some(b'*') => {
                    value *= rhs;
                    power += rhs_power;
                }
                Some(b'/') => {
                    ensure!(rhs != 0., "division by zero");
                    value /= rhs;
                    power -= rhs_power;
                }
                _ => {
                    ensure!(power == rhs_power, "mixed scalar and length arithmetic");
                    value += if op == Some(&b'+') { rhs } else { -rhs };
                }
            }
            ensure!((0..=1).contains(&power), "unsupported constraint units");
        }
        Ok((value, power))
    }
}

fn evaluate(text: &str, mm: &BTreeMap<String, f64>) -> Result<f64> {
    ensure!(
        text.len() <= 4096 && text.is_ascii(),
        "unsupported constraint text"
    );
    let mut parser = Parser {
        tail: text,
        lengths: mm,
    };
    let (value, power) = parser.parse(0, 0)?;
    ensure!(parser.tail.is_empty(), "unexpected constraint token");
    ensure!(
        power == 1 || text.trim() == "0",
        "constraint requires a length"
    );
    Ok(value)
}

pub(crate) fn validate(text: &str, expected: f64, mm: &BTreeMap<String, f64>) -> Result<()> {
    let value = evaluate(text, mm)?;
    let delta = (value - expected).abs();
    ensure!(
        expected.is_finite() && delta <= TOLERANCE_MM,
        "stale sketch constraint: evaluated {value} mm, cached {expected} mm, error {delta} mm exceeds {TOLERANCE_MM} mm"
    );
    Ok(())
}
