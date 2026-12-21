//! Static OpenSCAD inventory. Do not expand includes, run code or evaluate expressions.
use crate::model::{Document, Feature, Parameter};
use anyhow::{Context, Result, ensure};

fn identifier(s: &str) -> bool {
    s.as_bytes()
        .first()
        .is_some_and(|b| b.is_ascii_alphabetic() || matches!(b, b'_' | b'$'))
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'$'))
}
pub(crate) fn tokens(text: &str) -> Result<Vec<&str>> {
    let mut tokens = vec![];
    let mut s = text;
    while !s.is_empty() {
        ensure!(tokens.len() < 1_000_000, "too many OpenSCAD tokens");
        s = s.trim_start();
        if s.is_empty() {
            break;
        }
        if s.starts_with("//") {
            s = s.split_once('\n').map_or("", |(_, t)| t);
            continue;
        }
        if s.starts_with("/*") {
            s = s.split_once("*/").context("unclosed comment")?.1;
            continue;
        }
        let n = if s.starts_with('"') {
            let mut esc = false;
            s.char_indices()
                .skip(1)
                .find_map(|(i, c)| {
                    if esc {
                        esc = false;
                        return None;
                    }
                    if c == '\\' {
                        esc = true;
                        return None;
                    }
                    (c == '"').then_some(i + 1)
                })
                .context("unterminated string")?
        } else if s.starts_with('<') && matches!(tokens.last(), Some(&"use" | &"include")) {
            s.find('>').context("incomplete OpenSCAD path")? + 1
        } else {
            s.bytes()
                .take_while(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'$' | b'.'))
                .count()
                .max(s.chars().next().unwrap().len_utf8())
        };
        tokens.push(&s[..n]);
        s = &s[n..];
    }
    Ok(tokens)
}

pub(crate) fn inventory(doc: &mut Document, bytes: &[u8]) -> Result<()> {
    doc.note(
        "scad.static",
        "top-level declarations and include paths only. Expressions and geometry not evaluated",
    );
    let input = std::str::from_utf8(bytes)?.trim_start_matches('\u{feff}');
    let words = tokens(input)?;
    let mut statement = 0;
    let mut depth = 0usize;
    for (i, &w) in words.iter().enumerate() {
        let prev = depth;
        match w {
            "(" | "[" | "{" => depth += 1,
            ")" | "]" | "}" => {
                depth = depth
                    .checked_sub(1)
                    .context("unexpected closing delimiter")?
            }
            _ => {}
        }
        if depth == 0 && w == "}" {
            statement = i + 1;
        }
        if prev != 0 {
            continue;
        }
        if matches!(w, "include" | "use")
            && let Some(file) = words
                .get(i + 1)
                .and_then(|k| k.strip_prefix('<'))
                .and_then(|k| k.strip_suffix('>'))
        {
            doc.external_files.push(file.into());
            statement = i + 2;
        }
        if matches!(w, "module" | "function")
            && let Some(&name) = words.get(i + 1).filter(|n| identifier(n))
        {
            doc.features.push(Feature {
                id: format!("{w}:{name}:{}", doc.features.len()),
                name: Some(name.into()),
                operation: w.into(),
                native_ref: None,
            });
        }
        if w == ";" && statement <= i {
            if let [name, "=", rest @ ..] = &words[statement..i]
                && identifier(name)
                && !rest.is_empty()
            {
                let expression = rest.join(" ");
                doc.parameters.push(Parameter {
                    id: format!("scad:{name}:{}", doc.parameters.len()),
                    name: Some(name.to_string()),
                    scalar: expression.parse::<f64>().ok().filter(|n| n.is_finite()),
                    expression: Some(expression),
                    dimension: "unspecified".into(),
                });
            }
            statement = i + 1;
        }
    }
    ensure!(depth == 0, "incomplete OpenSCAD nesting");
    Ok(())
}
