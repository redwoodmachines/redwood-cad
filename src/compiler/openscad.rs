//! One generated region and one recipient-owned tail. Only input literals are
//! writable in the region. No OpenSCAD source is executed.
use super::ir::*;
use anyhow::{Context, Result, ensure};
use std::fmt::Write;
const END: &str = "// End Redwood\n";

fn assignment(name: &str, rule: &Rule) -> String {
    let rhs = match rule {
        Rule::Input(q) => q.value().to_string(),
        Rule::Reference(source) => format!("rw_{source}"),
        Rule::SubtractMm { from, mm } => format!("rw_{from} - {mm}"),
    };
    format!("rw_{name} = {rhs};")
}
fn operations(checked: &Checked<'_>) -> String {
    if let Some(p) = &checked.source.solid {
        if let Some(profile) = &p.profile {
            return profile.openscad(&p.length);
        }
        format!(
            concat!(
                "module rw_part() {{\n",
                "  linear_extrude(height = rw_{})\n",
                "    difference() {{\n",
                "      circle(r = rw_{}, $fn = 256);\n",
                "      circle(r = rw_{}, $fn = 256);\n",
                "    }}\n",
                "}}\n"
            ),
            p.length, p.outer, p.inner
        )
    } else {
        String::new()
    }
}
fn header(revision: &str) -> String {
    format!("// Redwood {revision} | lengths in mm\n")
}
pub fn default_tail(program: &Program) -> &'static str {
    if program.solid.is_some() {
        "rw_part();\n"
    } else {
        "// Local geometry can read the rw_ dimensions above.\n"
    }
}
pub fn emit(checked: &Checked<'_>, revision: &str, tail: &str) -> String {
    let mut out = header(revision);
    for key in &checked.ordered {
        writeln!(out, "{}", assignment(key, &checked.source.rules[key])).unwrap();
    }
    out.push_str(&operations(checked));
    out.push_str(END);
    out.push_str(tail);
    out
}

pub(crate) fn checked_view(program: &Program, binding: &str, tail: &str) -> Result<String> {
    let checked = program.check()?;
    let emitted = emit(&checked, binding, tail);
    let (decoded, local) = read(&checked, binding, &emitted)?;
    ensure!(
        &decoded == program && local == tail,
        "failed program readback"
    );
    Ok(emitted)
}

pub(crate) fn local(view: &str) -> Result<&str> {
    let (_, tail) = view
        .split_once(END)
        .context("missing OpenSCAD region boundary")?;
    check_local(tail)?;
    Ok(tail)
}

fn check_local(tail: &str) -> Result<()> {
    ensure!(!tail.contains(END), "duplicate region");
    let words = crate::scad::tokens(tail)?;
    for (i, w) in words.iter().enumerate() {
        ensure!(
            !matches!(*w, "include" | "use"),
            "cannot verify external includes in a local edit"
        );
        if w.starts_with("rw_") {
            let prev = i.checked_sub(1).and_then(|k| words.get(k));
            ensure!(
                words.get(i + 1) != Some(&"=") && !matches!(prev, Some(&"module" | &"function")),
                "local code redefines {w}"
            );
        }
    }
    Ok(())
}

pub fn read<'a>(base: &Checked<'_>, revision: &str, text: &'a str) -> Result<(Program, &'a str)> {
    let mut region = text
        .strip_prefix(&header(revision))
        .context("wrong or stale OpenSCAD base")?;
    let mut edited = base.source.clone();
    for key in &base.ordered {
        let (line, rest) = region.split_once('\n').context("incomplete bindings")?;
        region = rest;
        let rule = &base.source.rules[key];
        if line == assignment(key, rule) {
            continue;
        }
        ensure!(
            matches!(rule, Rule::Input(_)),
            "protected formula or sketch changed at {key}"
        );
        let literal = line
            .strip_prefix(&format!("rw_{key} = "))
            .and_then(|s| s.strip_suffix(';'))
            .with_context(|| format!("missing or reordered binding {key}"))?;
        ensure!(
            literal
                .bytes()
                .all(|c| c.is_ascii_digit() || matches!(c, b'.' | b'e' | b'E' | b'-' | b'+')),
            "expected a literal for {key}"
        );
        edited.set(key, literal.parse()?)?;
    }
    let tail = region
        .strip_prefix(&operations(base))
        .and_then(|v| v.strip_prefix(END))
        .context("protected operations changed")?;
    check_local(tail)?;
    edited.check()?;
    Ok((edited, tail))
}
