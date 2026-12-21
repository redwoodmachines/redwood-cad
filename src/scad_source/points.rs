//! Bounded evaluation of planar point lists. A comprehension has its own
//! lexical binders. References in outer declarations retain their original
//! scope even when the loop reuses one of their names.
use super::{Analysis, Span, Token, expr, lex::ident, resolve, syntax::Domain};
use anyhow::{Context, Result, bail, ensure};
use std::collections::BTreeMap;

const MAX_POINTS: usize = 4096;

pub(super) fn coordinates(
    a: &Analysis<'_>,
    scope: &str,
    span: Span,
    locals: &BTreeMap<String, Option<f64>>,
) -> Result<Vec<[f64; 2]>> {
    ensure!(a.file.unknown.is_empty(), "ambiguous point source");
    ensure!(
        span.0 < span.1 && span.1 <= a.tokens.len(),
        "missing polygon points"
    );
    let mut reader = Reader {
        a,
        values: locals.clone(),
        indices: BTreeMap::new(),
        remaining: 1_000_000,
        points: Vec::new(),
    };
    reader.list(scope, span, 0)?;
    ensure!(reader.points.len() >= 3, "too few polygon points");
    Ok(reader.points)
}

struct Reader<'a> {
    a: &'a Analysis<'a>,
    values: BTreeMap<String, Option<f64>>,
    indices: BTreeMap<String, f64>,
    remaining: usize,
    points: Vec<[f64; 2]>,
}

fn top<'a>(tokens: &'a [Token<'_>], span: Span) -> impl Iterator<Item = usize> + 'a {
    let mut i = span.0;
    std::iter::from_fn(move || {
        if i >= span.1 {
            return None;
        }
        let at = i;
        i = tokens[at].pair.max(at) + 1;
        Some(at)
    })
}

fn wrapped(t: &[Token<'_>], span: Span, open: &str) -> bool {
    span.0 < span.1 && t[span.0].text == open && t[span.0].pair + 1 == span.1
}

impl Reader<'_> {
    fn list(&mut self, scope: &str, span: Span, depth: usize) -> Result<()> {
        ensure!(depth < 48, "cyclic or deeply nested point reference");
        let a = self.a;
        let t = &a.tokens;
        if span.1 == span.0 + 1 {
            let name = t[span.0].text;
            // The scalar reader indexes three-entry arrays by component.
            // A triangle also has three entries, each a complete pair.
            if let Some(ids) = a.file.vector(scope, name) {
                for id in ids {
                    let raw = a.file.fields.get(id).context("unresolved triangle")?;
                    self.point(&raw.scope, raw.body)?;
                }
                return Ok(());
            }
            let raw = a
                .file
                .lookup(scope, name)
                .and_then(|id| a.file.fields.get(id))
                .context("unknown polygon point list")?;
            return self.list(&raw.scope, raw.body, depth + 1);
        }
        ensure!(wrapped(t, span, "["), "expected polygon point list");
        let body = Span(span.0 + 1, span.1 - 1);
        if t[body.0].text == "for" {
            let open = body.0 + 1;
            ensure!(t[open].text == "(", "invalid point comprehension");
            let end = t[open].pair;
            let bindings = Span(open + 1, end).parts(t)?;
            ensure!(
                (1..=8).contains(&bindings.len()),
                "invalid point binder count"
            );
            self.expand(scope, &bindings, Span(end + 1, body.1))
        } else {
            let pairs = body.parts(t)?;
            ensure!(pairs.len() <= MAX_POINTS, "too many polygon points");
            for pair in pairs {
                self.point(scope, pair)?;
            }
            Ok(())
        }
    }

    fn point(&mut self, scope: &str, pair: Span) -> Result<()> {
        let t = &self.a.tokens;
        ensure!(self.points.len() < MAX_POINTS, "too many polygon points");
        ensure!(wrapped(t, pair, "["), "expected planar point");
        let [x, y] = Span(pair.0 + 1, pair.1 - 1).parts(t)?[..] else {
            bail!("expected two coordinates");
        };
        let p = [self.scalar(scope, x)?, self.scalar(scope, y)?];
        self.points.push(p);
        Ok(())
    }

    fn expand(&mut self, scope: &str, bindings: &[Span], pair: Span) -> Result<()> {
        let Some((&first, rest)) = bindings.split_first() else {
            return self.point(scope, pair);
        };
        let t = &self.a.tokens;
        let name = t[first.0].text;
        ensure!(
            first.0 + 2 < first.1
                && t[first.0 + 1].text == "="
                && ident(name)
                && !name.starts_with('$')
                && name.len() <= 128
                && !matches!(
                    name,
                    "true"
                        | "false"
                        | "undef"
                        | "for"
                        | "if"
                        | "else"
                        | "let"
                        | "each"
                        | "function"
                )
                && !self.indices.contains_key(name),
            "invalid or repeated point binder"
        );
        let rhs = Span(first.0 + 2, first.1);
        let values = if wrapped(t, rhs, "[") {
            self.range(scope, Span(rhs.0 + 1, rhs.1 - 1))?
        } else {
            vec![self.scalar(scope, rhs)?]
        };
        ensure!(
            values.len() <= MAX_POINTS - self.points.len(),
            "point expansion exceeds limit"
        );
        for value in values {
            self.indices.insert(name.to_owned(), value);
            self.expand(scope, rest, pair)?;
        }
        self.indices.remove(name);
        Ok(())
    }

    // As in geometry::repeat, use exact ticks instead of accumulating
    // floating point error. Reject an ambiguous direction or inexact pitch.
    fn range(&mut self, scope: &str, span: Span) -> Result<Vec<f64>> {
        const TICKS: f64 = 1024.;
        let t = &self.a.tokens;
        let mut separators = top(t, span).filter(|&i| t[i].text == ":");
        let i = separators.next().context("expected bounded point range")?;
        let j = separators.next();
        ensure!(separators.next().is_none(), "invalid point range");
        let mut ticks = |part| -> Result<i64> {
            let value = self.scalar(scope, part)? * TICKS;
            ensure!(value.fract() == 0., "inexact point range");
            Ok(value as i64)
        };
        let first = ticks(Span(span.0, i))?;
        let step = if let Some(j) = j {
            ticks(Span(i + 1, j))?
        } else {
            TICKS as i64
        };
        let last = ticks(Span(j.unwrap_or(i) + 1, span.1))?;
        let delta = last - first;
        ensure!(
            step != 0 && (delta == 0 || delta.signum() == step.signum()),
            "invalid point range direction"
        );
        let count = delta / step + 1;
        ensure!(count <= MAX_POINTS as i64, "point range exceeds limit");
        Ok((0..count)
            .map(|n| (first + n * step) as f64 / TICKS)
            .collect())
    }

    fn scalar(&mut self, scope: &str, mut span: Span) -> Result<f64> {
        let t = &self.a.tokens;
        ensure!(
            span.0 < span.1 && span.1 - span.0 <= 4096,
            "invalid point expression"
        );
        self.remaining = self
            .remaining
            .checked_sub(span.1 - span.0)
            .context("point evaluation budget exceeded")?;
        while wrapped(t, span, "(") {
            span = Span(span.0 + 1, span.1 - 1);
        }
        let mut split = top(t, span).filter(|&i| matches!(t[i].text, "?" | ":"));
        if let Some(q) = split.next() {
            let c = split.next().context("incomplete point conditional")?;
            ensure!(
                t[q].text == "?"
                    && t[c].text == ":"
                    && q + 1 < c
                    && c + 1 < span.1
                    && split.next().is_none(),
                "unsupported point conditional"
            );
            span = if self.condition(scope, Span(span.0, q))? {
                Span(q + 1, c)
            } else {
                Span(c + 1, span.1)
            };
        }
        self.number(scope, span)
    }

    fn condition(&mut self, scope: &str, mut span: Span) -> Result<bool> {
        let a = self.a;
        let t = &a.tokens;
        while wrapped(t, span, "(") {
            span = Span(span.0 + 1, span.1 - 1);
        }
        let op = top(t, span).find(|&i| matches!(t[i].text, "=" | "!" | "<" | ">"));
        if let Some(i) = op
            && i != span.0
        {
            let eq = i + 1 < span.1 && t[i + 1].text == "=" && t[i + 1].start == t[i].end;
            let l = self.number(scope, Span(span.0, i))?;
            let r = self.number(scope, Span(i + 1 + usize::from(eq), span.1))?;
            return Ok(match (t[i].text, eq) {
                ("=", true) => l == r,
                ("!", true) => l != r,
                ("<", true) => l <= r,
                ("<", false) => l < r,
                (">", true) => l >= r,
                (">", false) => l > r,
                _ => bail!("invalid point comparison"),
            });
        }
        ensure!(
            !expr::dependencies(&span.words(t)).iter().any(|name| self
                .indices
                .contains_key(name.split_once('.').map_or(name.as_str(), |v| v.0))),
            "numeric iterator is not a boolean"
        );
        a.file
            .boolean(scope, span, t, &BTreeMap::new())
            .context("unknown point condition")
    }

    fn number(&mut self, scope: &str, span: Span) -> Result<f64> {
        let a = self.a;
        let words = span.words(&a.tokens);
        ensure!(
            !words
                .windows(2)
                .any(|w| w[1] == "(" && a.file.shadowed.contains(w[0])),
            "shadowed point function"
        );
        let mut values = BTreeMap::new();
        for name in expr::dependencies(&words) {
            if let Some((base, _)) = name.split_once('.') {
                ensure!(
                    !self.indices.contains_key(base),
                    "numeric iterator has no components"
                );
            }
            let value = if let Some(&n) = self.indices.get(&name) {
                n
            } else if let Some(id) = a.file.lookup(scope, &name) {
                resolve(id, &a.file, &a.tokens, &mut self.values, 0)
                    .with_context(|| format!("unresolved point reference {name}"))?
            } else if name == "PI" && a.file.vector(scope, &name).is_none() {
                std::f64::consts::PI
            } else {
                bail!("unknown point reference {name}");
            };
            values.insert(name, value);
        }
        expr::evaluate(&words, |name| values.get(name).copied())
            .filter(|v| Domain::Number.permits(*v))
            .context("invalid or unsupported point expression")
    }
}
