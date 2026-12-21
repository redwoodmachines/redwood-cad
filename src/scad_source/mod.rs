//! Source-preserving OpenSCAD reader and bounded constructive-geometry frontend.
//! Never runs includes, user scripts, or a CAD application.
mod channel;
mod expr;
mod geometry;
mod lex;
mod linear;
mod minkowski;
mod offset;
mod points;
#[cfg(test)]
mod points_tests;
mod scale;
mod specialize;
mod support;
mod syntax;
mod tree;
mod units;
mod witness;
use crate::digest;
use anyhow::{Context, Result, ensure};
pub(crate) use geometry::validate_convex_stations;
use lex::{Span, Token, tokenize};
pub use linear::{Affine, BoundCsg, affine};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
pub use support::support;
use syntax::{Program, parse};
pub use tree::{Csg, Dim, Node, Sweep};
pub use witness::{BoundaryReport, check_mesh, check_mesh_at, material_at, validate_polygon};

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Unit {
    Unitless,
    /// OpenSCAD coordinates require a caller-supplied scale.
    Length,
    Degrees,
    Count,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Binding {
    pub value: Option<f64>,
    pub unit: Unit,
    /// Distinct incompatible uses of this same source literal. Such a value
    /// stays editable at source and cannot be exposed as a length driver.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unit_conflicts: Vec<Unit>,
    pub writable: bool,
    pub expression: String,
    pub dependencies: Vec<String>,
    pub owner: String,
    pub line: usize,
    pub named: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Source {
    pub source_sha256: String,
    pub bindings: BTreeMap<String, Binding>,
}

fn resolve(
    id: &str,
    code: &Program,
    words: &[Token<'_>],
    values: &mut BTreeMap<String, Option<f64>>,
    depth: usize,
) -> Option<f64> {
    if let Some(old) = values.get(id) {
        return *old;
    }
    if depth > 48 || code.unknown.contains(id) {
        return None;
    }
    values.insert(id.to_owned(), None);
    let slot = code.fields.get(id)?;
    let value = evaluate_span(&slot.scope, slot.body, code, words, values, depth)?;
    values.insert(id.to_owned(), Some(value));
    Some(value)
}
fn evaluate_span(
    scope: &str,
    span: Span,
    code: &Program,
    words: &[Token<'_>],
    values: &mut BTreeMap<String, Option<f64>>,
    depth: usize,
) -> Option<f64> {
    let body = code.selected(scope, span, words)?.words(words);
    if body
        .windows(2)
        .any(|pair| pair[1] == "(" && code.shadowed.contains(pair[0]))
    {
        return None;
    }
    let mut locals = BTreeMap::new();
    for name in expr::dependencies(&body) {
        let value = if let Some(ref_id) = code.lookup(scope, &name) {
            resolve(ref_id, code, words, values, depth + 1)?
        } else if name == "PI" {
            std::f64::consts::PI
        } else {
            return None;
        };
        locals.insert(name, value);
    }
    expr::evaluate(&body, |name| locals.get(name).copied())
}

struct Analysis<'a> {
    tokens: Vec<Token<'a>>,
    file: Program,
    source: Source,
}
fn analyze(bytes: &[u8]) -> Result<Analysis<'_>> {
    ensure!(
        bytes.len() <= 8 * 1024 * 1024,
        "OpenSCAD source exceeds 8 MiB"
    );
    let text = std::str::from_utf8(bytes)?;
    let tokens = tokenize(text)?;
    let file = parse(&tokens)?;
    let mut values = BTreeMap::new();
    let mut bindings = BTreeMap::new();
    let declarations: BTreeSet<_> = file
        .variables
        .values()
        .chain(file.vectors.values().flatten())
        .collect();
    let mut roles = units::infer(&file, &tokens, &declarations);
    for (id, slot) in &file.fields {
        let parts = slot.body.words(&tokens);
        let initial = &tokens[slot.body.0];
        let last = &tokens[slot.body.1 - 1];
        let expression = &text[initial.start..last.end];
        let value = resolve(id, &file, &tokens, &mut values, 0);
        let writable = !file.includes
            && !file.unknown.contains(id)
            && value.is_some_and(|v| slot.domain.permits(v))
            && expression.parse::<f64>().is_ok_and(f64::is_finite)
            && (parts.len() == 1 || matches!(parts.as_slice(), ["+" | "-", _]));
        let dependencies = expr::dependencies(&parts)
            .into_iter()
            .flat_map(|name| {
                file.referents(&slot.scope, &name)
                    .map_or_else(|| vec![name], |ids| ids.to_vec())
            })
            .collect();
        let (unit, unit_conflicts) = roles.remove(id.as_str()).unwrap_or((slot.unit, vec![]));
        bindings.insert(
            id.clone(),
            Binding {
                value,
                unit,
                unit_conflicts,
                writable,
                expression: expression.to_owned(),
                dependencies,
                owner: slot.owner.clone(),
                line: initial.line,
                named: declarations.contains(id),
            },
        );
    }
    let source = Source {
        source_sha256: digest(bytes),
        bindings,
    };
    Ok(Analysis {
        tokens,
        file,
        source,
    })
}

pub fn read(bytes: &[u8]) -> Result<Source> {
    Ok(analyze(bytes)?.source)
}

/// Replace literal tokens against the exact parent bytes. All other text,
/// including comments and original line endings, is carried forward.
pub fn patch(
    bytes: &[u8],
    expected_sha256: &str,
    edits: &BTreeMap<String, f64>,
) -> Result<Vec<u8>> {
    ensure!(digest(bytes) == expected_sha256, "stale OpenSCAD source");
    let old = analyze(bytes)?;
    let mut replacements = vec![];
    for (id, &value) in edits {
        let binding = old
            .source
            .bindings
            .get(id)
            .with_context(|| format!("missing binding {id}"))?;
        let slot = &old.file.fields[id];
        ensure!(binding.writable, "protected expression at {id}");
        ensure!(slot.domain.permits(value), "invalid value at {id}");
        // OpenSCAD is authored text. A requested change from 0 to -0 is
        // two different source literals even though the numbers compare equal.
        if binding.value.map(f64::to_bits) == Some(value.to_bits()) {
            continue;
        }
        let start = old.tokens[slot.body.0].start;
        let end = old.tokens[slot.body.1 - 1].end;
        let mut replacement = value.to_string();
        // Preserve an integer literal's explicit fractional zeros. This
        // matters for reversible edits such as 5.0 -> 6.0 -> 5.0.
        if value.fract() == 0.
            && let Some((_, zeros)) = binding.expression.split_once('.')
            && !zeros.is_empty()
            && zeros.bytes().all(|b| b == b'0')
        {
            replacement.push('.');
            replacement.push_str(zeros);
        }
        replacements.push((start, end, replacement));
    }
    if replacements.is_empty() {
        return Ok(bytes.to_vec());
    }
    replacements.sort_by_key(|r| r.0);
    let mut out = Vec::with_capacity(bytes.len());
    let mut cursor = 0;
    for (start, end, replacement) in replacements {
        ensure!(start >= cursor, "overlapping source bindings");
        out.extend_from_slice(&bytes[cursor..start]);
        out.extend_from_slice(replacement.as_bytes());
        cursor = end;
    }
    out.extend_from_slice(&bytes[cursor..]);
    let new = analyze(&out)?;
    validate_edit(&old, &new, edits)?;
    Ok(out)
}

/// Validate a submitted native document against the exact source exported by
/// the caller. Each entry describes a literal whose bytes changed, including
/// equivalent numeric spellings. Retain the submitted bytes after validation.
/// The caller remains responsible for the export receipt and revision.
pub fn accept(source: &[u8], proposed: &[u8]) -> Result<BTreeMap<String, f64>> {
    let old = analyze(source)?;
    let mut edits = BTreeMap::new();
    if source == proposed {
        return Ok(edits);
    }
    let new = analyze(proposed)?;
    let mut spans = Vec::new();
    for (id, before) in &old.source.bindings {
        if !before.writable {
            continue;
        }
        let after = new
            .source
            .bindings
            .get(id)
            .with_context(|| format!("missing input {id}"))?;
        ensure!(after.writable, "input must remain a finite literal at {id}");
        if before.expression != after.expression {
            let span = |a: &Analysis<'_>| {
                let Span(first, end) = a.file.fields[id].body;
                (a.tokens[first].start, a.tokens[end - 1].end)
            };
            spans.push((span(&old), span(&new)));
            edits.insert(id.clone(), after.value.context("missing numeric input")?);
        }
    }
    // Compare all intervening bytes, even those the syntax reader skips.
    // Identically named slots can otherwise mask a changed Boolean, import,
    // comment, control-flow expression or line ending.
    spans.sort_unstable();
    let (mut a, mut b) = (0, 0);
    for ((left, right), (start, end)) in spans {
        ensure!(
            a <= left && b <= start,
            "overlapping or reordered input sites"
        );
        ensure!(
            source[a..left] == proposed[b..start],
            "changes outside editable OpenSCAD literals"
        );
        (a, b) = (right, end);
    }
    ensure!(
        source[a..] == proposed[b..],
        "changes outside editable OpenSCAD literals"
    );
    validate_edit(&old, &new, &edits)?;
    Ok(edits)
}

fn validate_edit(
    old: &Analysis<'_>,
    new: &Analysis<'_>,
    edits: &BTreeMap<String, f64>,
) -> Result<()> {
    ensure!(
        old.source.bindings.keys().eq(new.source.bindings.keys()),
        "bindings changed after update"
    );
    for (id, after) in &new.source.bindings {
        let before = &old.source.bindings[id];
        ensure!(
            before.owner == after.owner
                && before.unit == after.unit
                && before.unit_conflicts == after.unit_conflicts
                && before.named == after.named
                && before.dependencies == after.dependencies,
            "binding structure changed at {id}"
        );
        if let Some(value) = edits.get(id) {
            ensure!(
                before.writable
                    && after.value.map(f64::to_bits) == Some(value.to_bits())
                    && after.writable,
                "read-back mismatch at {id}"
            );
        } else {
            ensure!(
                before.expression == after.expression,
                "unrelated change at {id}"
            );
            if before
                .value
                .is_some_and(|v| old.file.fields[id].domain.permits(v))
            {
                ensure!(
                    after
                        .value
                        .is_some_and(|v| new.file.fields[id].domain.permits(v)),
                    "dependent expression became invalid at {id}"
                );
            }
        }
    }
    // Prevent a supported geometric program from becoming uncompilable.
    if let Ok(before) = geometry::compile(old) {
        let after = geometry::compile(new)?;
        channel::check(&after.root, Some(&before.root))?;
    }
    Ok(())
}

/// Compile the whole supported source in the caller's millimetre convention.
/// Unsupported or ambiguous operations reject the entire geometry projection.
pub fn compile(bytes: &[u8]) -> Result<Csg> {
    geometry::compile(&analyze(bytes)?)
}
