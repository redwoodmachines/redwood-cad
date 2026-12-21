//! Check the persistent names that will travel with a FreeCAD shape.
//! A valid map may be sparse, inherit names, or assign several names to the
//! same element. Keep its original bytes and check references in place.
use anyhow::{Context, Result, ensure};
use std::collections::BTreeSet;

pub(super) fn validate(member: &str, map: &[u8], table: &[u8], faces: Option<usize>) -> Result<()> {
    let ids = string_ids(table).with_context(|| format!("invalid string table for {member}"))?;
    element_map(map, &ids, faces).with_context(|| format!("invalid topology map for {member}"))
}

struct Input<'a>(&'a str);
impl<'a> Input<'a> {
    fn next(&mut self) -> Result<&'a str> {
        let rest = self.0.trim_start();
        let end = rest.find(char::is_whitespace).unwrap_or(rest.len());
        ensure!(end != 0, "truncated topology records");
        self.0 = &rest[end..];
        Ok(&rest[..end])
    }
    fn expect(&mut self, token: &str) -> Result<()> {
        ensure!(self.next()? == token, "expected {token}");
        Ok(())
    }
    fn integer(&mut self) -> Result<usize> {
        Ok(self.next()?.parse()?)
    }
    fn count(&mut self, label: &str) -> Result<usize> {
        self.expect(label)?;
        let count = self.integer()?;
        ensure!(count <= self.0.len(), "impossible {label}");
        Ok(count)
    }
    fn finish(self) -> Result<()> {
        ensure!(self.0.trim().is_empty(), "extra topology records");
        Ok(())
    }
}

fn hex(word: &str) -> Result<i64> {
    Ok(i64::from_str_radix(word, 16)?)
}

// Table IDs can have large gaps. A leading minus encodes the distance from
// the last ID. Each component is then relative to the preceding component
// at the same position, or a backwards distance from the new ID.
fn string_ids(table: &[u8]) -> Result<BTreeSet<i64>> {
    let mut r = Input(std::str::from_utf8(table)?);
    r.expect("StringTableStart")?;
    let count = r.count("v1")?;
    let mut ids = BTreeSet::new();
    let mut previous = 0i64;
    let mut components = Vec::<i64>::new();
    for _ in 0..count {
        let mut fields = r.next()?.split('.');
        let raw = fields.next().context("missing string id")?;
        let relative = raw.starts_with('-');
        let id = if relative {
            previous
                .checked_sub(hex(raw)?)
                .context("string id overflow")?
        } else {
            hex(raw)?
        };
        let flags = u64::from_str_radix(fields.next().context("missing string flags")?, 16)?;
        let mut next = Vec::new();
        for (index, part) in fields.enumerate() {
            let value = hex(part)?;
            let reference = if !relative {
                value
            } else if let Some(base) = components.get(index) {
                base.checked_add(value)
                    .context("string reference overflow")?
            } else {
                id.checked_sub(value).context("string reference overflow")?
            };
            ensure!(
                ids.contains(&reference),
                "unresolved component {reference:x} of string {id:x}"
            );
            next.push(reference);
        }
        ensure!(id > 0 && ids.insert(id), "invalid or duplicate string id");
        previous = id;
        components = next;
        if flags & 8 == 0 {
            // Literal payloads are prefixed by the number of embedded newlines.
            let (prefix, payload) =
                r.0.trim_start()
                    .split_once(':')
                    .context("missing text prefix")?;
            r.0 = payload;
            for _ in 0..=prefix.parse::<usize>()? {
                r.0 = r.0.split_once('\n').context("truncated literal string")?.1;
            }
        } else {
            // Derived prefixes and encoded postfixes omit their literal field.
            if flags & 0x70 == 0 {
                r.next()?;
            }
            if flags & 4 == 0 {
                r.next()?;
            }
        }
    }
    r.finish()?;
    Ok(ids)
}

fn mapped(token: &str, postfixes: usize, ids: &BTreeSet<i64>) -> Result<()> {
    let mut parts = token.split('.');
    let base = parts.next().context("missing mapped name")?;
    if let Some(key) = base.strip_prefix(':') {
        ensure!(
            (1..=postfixes).contains(&key.parse::<usize>()?),
            "missing dictionary prefix"
        );
        ensure!(
            hex(parts.next().context("missing element index")?)? >= 0,
            "negative element index"
        );
    } else if let Some(key) = base.strip_prefix("$#") {
        let mut fields = key.split(':');
        let id = hex(fields.next().context("missing hash id")?)?;
        ensure!(ids.contains(&id), "missing string {id:x}");
        for field in fields {
            hex(field)?;
        }
    } else {
        ensure!(base.starts_with([';', '$']), "invalid mapped name");
    }
    let suffix = hex(parts.next().context("missing name postfix")?)?;
    ensure!(
        usize::try_from(suffix)? <= postfixes,
        "missing dictionary postfix"
    );
    for part in parts {
        ensure!(ids.contains(&hex(part)?), "missing name reference {part}");
    }
    Ok(())
}

fn element_map(bytes: &[u8], ids: &BTreeSet<i64>, faces: Option<usize>) -> Result<()> {
    let mut r = Input(std::str::from_utf8(bytes)?);
    r.expect("BeginElementMap")?;
    r.expect("v1")?;
    let root = r.integer()?;
    let postfixes = r.count("PostfixCount")?;
    for _ in 0..postfixes {
        // Generated topology can carry a string reference in the postfix
        // itself, e.g. ;:G2#14a;FUS;:H-880:c,V. The owner tag is separate.
        for field in r.next()?.split(';') {
            if let Some((generation, key)) =
                field.strip_prefix(":G").and_then(|s| s.split_once('#'))
                && generation.bytes().all(|b| b.is_ascii_digit())
            {
                ensure!(
                    ids.contains(&hex(key)?),
                    "missing generation reference {key}"
                );
            }
        }
    }
    let maps = r.count("MapCount")?;
    ensure!(maps > 0, "missing root map");
    for node in 1..=maps {
        r.expect("ElementMap")?;
        ensure!(r.integer()? == node, "incorrect map index");
        let id = r.integer()?;
        ensure!(
            id > 0 && (node != maps || id == root),
            "incorrect map owner"
        );
        let groups = r.integer()?;
        let mut classes = BTreeSet::new();
        for _ in 0..groups {
            let class = r.next()?;
            ensure!(classes.insert(class), "duplicate topology class");
            let limit = if node == maps && class == "Face" {
                faces
            } else {
                None
            };
            for _ in 0..r.count("ChildCount")? {
                let start = r.integer()?;
                let offset = r.integer()?;
                let count = r.integer()?;
                let _owner = r.next()?.parse::<i64>()?;
                let child = r.integer()?;
                ensure!(
                    child < node
                        && [start, offset, count, child]
                            .iter()
                            .all(|&v| i32::try_from(v).is_ok()),
                    "invalid child map range or index"
                );
                let _suffix = r.next()?;
                let mut refs = r.next()?.split('.');
                ensure!(refs.next() == Some("0"), "missing child reference sentinel");
                for part in refs {
                    ensure!(
                        ids.contains(&part.parse::<i64>()?),
                        "missing child reference"
                    );
                }
                let end = offset.checked_add(count).context("child range overflow")?;
                ensure!(
                    limit.is_none_or(|n| end <= n),
                    "child face range exceeds shape"
                );
            }
            for index in 0..r.count("NameCount")? {
                loop {
                    let name = r.next()?;
                    if name == "0" {
                        break;
                    }
                    ensure!(
                        limit.is_none_or(|n| (1..=n).contains(&index)),
                        "face name outside shape"
                    );
                    mapped(name, postfixes, ids)?;
                }
            }
        }
        r.expect("EndMap")?;
    }
    r.finish()
}
