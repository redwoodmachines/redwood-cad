//! Bounded scalar subset of OpenSCAD expressions. Scope resolution is the
//! caller's job. This evaluator never executes user-defined functions.
use std::collections::BTreeSet;

fn variable(s: &str) -> bool {
    !matches!(
        s,
        "true" | "false" | "undef" | "if" | "else" | "let" | "for" | "each" | "function"
    ) && super::lex::reference(s)
        && s != "$"
}

/// Preserve first-use order, even for opaque expressions. These are lexical
/// references. A function name, argument label or member isn't a variable.
pub(super) fn dependencies(tokens: &[&str]) -> Vec<String> {
    let mut seen = BTreeSet::new();
    let mut names = Vec::new();
    for (i, &s) in tokens.iter().enumerate() {
        let label = tokens.get(i + 1) == Some(&"=") && tokens.get(i + 2) != Some(&"=");
        if variable(s)
            && !label
            && tokens.get(i + 1) != Some(&"(")
            && (i == 0 || tokens[i - 1] != ".")
            && seen.insert(s)
        {
            names.push(s.to_owned());
        }
    }
    names
}

pub(super) fn evaluate(tokens: &[&str], lookup: impl Fn(&str) -> Option<f64>) -> Option<f64> {
    if tokens.len() > 4096 {
        return None;
    }
    let mut reader = Reader { tokens, lookup };
    let value = reader.expr(0, 0)?;
    reader.tokens.is_empty().then_some(value)
}

struct Reader<'a, F> {
    tokens: &'a [&'a str],
    lookup: F,
}

impl<'a, F: Fn(&str) -> Option<f64>> Reader<'a, F> {
    fn next(&mut self) -> Option<&'a str> {
        let (&head, rest) = self.tokens.split_first()?;
        self.tokens = rest;
        Some(head)
    }

    // The grammar in openscad/src/core/parser.y puts unary signs below ^
    // and above multiplication. Equal binding powers on ^ associate right.
    fn expr(&mut self, min: u8, depth: u8) -> Option<f64> {
        if depth >= 48 {
            return None;
        }
        let sub = depth + 1;
        let mut value = match self.next()? {
            "+" => self.expr(5, sub)?,
            "-" => -self.expr(5, sub)?,
            "(" => {
                let value = self.expr(0, sub)?;
                (self.next()? == ")").then_some(value)?
            }
            name if variable(name) && self.tokens.first() == Some(&"(") => {
                self.next()?;
                let mut args = Vec::new();
                loop {
                    args.push(self.expr(0, sub)?);
                    match self.next()? {
                        ")" => break,
                        "," => (),
                        _ => return None,
                    }
                }
                builtin(name, &args)?
            }
            name if variable(name) => (self.lookup)(name)?,
            n if matches!(n.as_bytes().first(), Some(b'0'..=b'9' | b'.')) => {
                n.parse::<f64>().ok()?
            }
            _ => return None,
        };
        if !value.is_finite() {
            return None;
        }
        while let Some(&op) = self.tokens.first() {
            let (left, right) = match op {
                "+" | "-" => (1, 2),
                "*" | "/" | "%" => (3, 4),
                "^" => (5, 5),
                _ => break,
            };
            if left < min {
                break;
            }
            self.next()?;
            let rhs = self.expr(right, sub)?;
            value = match op {
                "+" => value + rhs,
                "-" => value - rhs,
                "*" => value * rhs,
                "/" => value / rhs,
                "%" => value % rhs,
                "^" => value.powf(rhs),
                _ => return None,
            };
            if !value.is_finite() {
                return None;
            }
        }
        Some(value)
    }
}

// Keep common drafting angles accurate when a value drives a facet count.
// A tiny error at a quarter turn can also mask division by zero.
pub(super) fn sin_cos(degrees: f64) -> (f64, f64) {
    let a = degrees.abs() % 360.;
    let b = if a > 180. { 360. - a } else { a };
    let acute = if b > 90. { 180. - b } else { b };
    let (s, c) = match acute {
        0.0 => (0., 1.),
        30.0 => (0.5, 3f64.sqrt() / 2.),
        45.0 => (
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ),
        60.0 => (3f64.sqrt() / 2., 0.5),
        90.0 => (1., 0.),
        _ => libm::sincos(acute.to_radians()),
    };
    let s = if (a > 180.) != degrees.is_sign_negative() {
        -s
    } else {
        s
    };
    (s, if b > 90. { -c } else { c })
}

fn builtin(name: &str, args: &[f64]) -> Option<f64> {
    Some(match (name, args) {
        ("min", [_, _, ..]) => args.iter().copied().reduce(f64::min)?,
        ("max", [_, _, ..]) => args.iter().copied().reduce(f64::max)?,
        ("abs", [x]) => x.abs(),
        ("sign", [x]) => {
            if *x == 0. {
                0.
            } else {
                x.signum()
            }
        }
        ("floor", [x]) => x.floor(),
        ("ceil", [x]) => x.ceil(),
        ("round", [x]) => x.round(),
        ("sqrt", [x]) => x.sqrt(),
        ("pow", [x, y]) => x.powf(*y),
        ("exp", [x]) => x.exp(),
        ("ln", [x]) => x.ln(),
        ("log", [x]) => x.log(10.),
        ("log", [base, x]) if *base > 0. && *base != 1. => x.log(*base),
        ("sin", [x]) => sin_cos(*x).0,
        ("cos", [x]) => sin_cos(*x).1,
        ("tan", [x]) => {
            let (s, c) = sin_cos(*x);
            s / c
        }
        ("asin", [x]) => x.asin().to_degrees(),
        ("acos", [x]) => x.acos().to_degrees(),
        ("atan", [x]) => x.atan().to_degrees(),
        ("atan2", [y, x]) => y.atan2(*x).to_degrees(),
        _ => return None,
    })
}
