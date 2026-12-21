//! Byte spans are retained so changes never need a source pretty-printer.
use anyhow::{Context, Result, ensure};

#[derive(Clone)]
pub(super) struct Token<'a> {
    pub text: &'a str,
    pub start: usize,
    pub end: usize,
    pub pair: usize,
    pub line: usize,
}
pub(super) fn ident(s: &str) -> bool {
    let mut bytes = s.bytes();
    matches!(bytes.next(), Some(b'a'..=b'z' | b'A'..=b'Z' | b'_' | b'$'))
        && bytes.all(|c| c.is_ascii_alphanumeric() || c == b'_')
}

pub(super) fn reference(s: &str) -> bool {
    match s.split_once('.') {
        Some((name, "x" | "y" | "z")) => ident(name),
        _ => ident(s),
    }
}

pub(super) fn tokenize(text: &str) -> Result<Vec<Token<'_>>> {
    let mut tokens: Vec<Token<'_>> = vec![];
    let mut stack = vec![];
    let mut tail = text.trim_start_matches('\u{feff}');
    let mut line = 1;
    while !tail.is_empty() {
        let before = tail;
        tail = tail.trim_start();
        if tail.starts_with("//") {
            tail = tail.split_once('\n').map_or("", |(_, rest)| rest);
        } else if tail.starts_with("/*") {
            tail = tail.split_once("*/").context("unterminated comment")?.1;
        }
        if before.len() != tail.len() {
            line += before.as_bytes()[..before.len() - tail.len()]
                .iter()
                .filter(|&&c| c == b'\n')
                .count();
            continue;
        }
        ensure!(tokens.len() < 250_000, "too many OpenSCAD tokens");
        let b = tail.as_bytes();
        let length = match b[0] {
            b'"' => {
                let mut escaped = false;
                let span = b
                    .iter()
                    .copied()
                    .enumerate()
                    .skip(1)
                    .find(|(_, c)| {
                        if escaped {
                            escaped = false;
                            return false;
                        }
                        if *c == b'\\' {
                            escaped = true
                        }
                        *c == b'"'
                    })
                    .context("unterminated quoted text")?;
                span.0 + 1
            }
            b'<' if tokens
                .last()
                .is_some_and(|t| matches!(t.text, "include" | "use")) =>
            {
                tail.find('>').context("unterminated include path")? + 1
            }
            b'a'..=b'z' | b'A'..=b'Z' | b'_' | b'$' => {
                let end = 1 + b[1..]
                    .iter()
                    .take_while(|c| c.is_ascii_alphanumeric() || **c == b'_')
                    .count();
                if b.get(end) == Some(&b'.')
                    && matches!(b.get(end + 1), Some(b'x' | b'y' | b'z'))
                    && !b
                        .get(end + 2)
                        .is_some_and(|c| c.is_ascii_alphanumeric() || *c == b'_')
                {
                    end + 2
                } else {
                    end
                }
            }
            b'0'..=b'9' | b'.' => {
                let mut n = b.iter().take_while(|c| c.is_ascii_digit()).count();
                if b.get(n) == Some(&b'.') {
                    n += 1;
                    n += b[n..].iter().take_while(|c| c.is_ascii_digit()).count();
                }
                if matches!(b.get(n), Some(b'e' | b'E')) {
                    let mut k = n + 1;
                    if matches!(b.get(k), Some(b'+' | b'-')) {
                        k += 1
                    }
                    let count = b[k..].iter().take_while(|c| c.is_ascii_digit()).count();
                    if count > 0 {
                        n = k + count
                    }
                }
                n
            }
            _ => tail.chars().next().unwrap().len_utf8(),
        };
        let token = &tail[..length];
        let start = text.len() - tail.len();
        let index = tokens.len();
        let mut pair = index;
        match token {
            "(" | "[" | "{" => {
                ensure!(stack.len() < 64, "OpenSCAD nesting too deep");
                stack.push(index);
            }
            ")" | "]" | "}" => {
                pair = stack.pop().context("unmatched delimiter")?;
                ensure!(
                    matches!(
                        (tokens[pair].text, token),
                        ("(", ")") | ("[", "]") | ("{", "}")
                    ),
                    "mismatched delimiters"
                );
                tokens[pair].pair = index;
            }
            _ => {}
        }
        tokens.push(Token {
            text: token,
            start,
            end: start + length,
            pair,
            line,
        });
        line += token.bytes().filter(|&c| c == b'\n').count();
        tail = &tail[length..];
    }
    ensure!(stack.is_empty(), "unterminated delimiter");
    Ok(tokens)
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Span(pub usize, pub usize);
impl Span {
    pub fn words<'a>(self, tokens: &[Token<'a>]) -> Vec<&'a str> {
        tokens[self.0..self.1].iter().map(|t| t.text).collect()
    }
    pub fn parts(self, tokens: &[Token<'_>]) -> Result<Vec<Self>> {
        let mut result = vec![];
        let mut n = self.0;
        let mut start = n;
        while n < self.1 {
            if tokens[n].text == "," {
                ensure!(n > start, "empty argument at line {}", tokens[n].line);
                result.push(Span(start, n));
                start = n + 1;
            }
            n = n.max(tokens[n].pair) + 1;
        }
        if self.1 > start {
            result.push(Span(start, self.1));
        }
        Ok(result)
    }
}
