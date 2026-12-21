//! Recover aliases for flat v1 FreeCAD maps. Call after checking the
//! document's string table and the map's references. The suffix dictionary
//! is one-based, with hexadecimal indices and a vacant element zero.
use anyhow::{Context, Result, ensure};
use std::collections::{BTreeMap, BTreeSet};

/// Counts are [vertices, edges, faces] of the placed solid. Values are the
/// persistent portion of the shadow preceding the final ".ElementN" label.
/// Reject sparse, inherited or multiple-name maps in this editing profile.
pub fn aliases(bytes: &[u8], counts: [usize; 3]) -> Result<BTreeMap<String, String>> {
    ensure!(
        bytes.is_ascii() && bytes.len() <= 2 << 20,
        "unsupported element map"
    );
    let mut words = std::str::from_utf8(bytes)?.split_ascii_whitespace();
    let mut next = || words.next().context("truncated element map");
    ensure!(
        next()? == "BeginElementMap" && next()? == "v1",
        "unsupported map encoding"
    );
    let owner = next()?.parse::<usize>()?;
    ensure!(
        owner > 0 && next()? == "PostfixCount",
        "missing root or dictionary"
    );
    let count = next()?.parse::<usize>()?;
    ensure!(count <= 4096, "oversized suffix dictionary");
    let suffixes = (0..count).map(|_| next()).collect::<Result<Vec<_>>>()?;
    ensure!(
        next()? == "MapCount"
            && next()? == "1"
            && next()? == "ElementMap"
            && next()? == "1"
            && next()?.parse::<usize>()? == owner
            && next()? == "3",
        "expected one map with three subelement classes"
    );
    let mut classes = BTreeMap::from([
        ("Vertex", counts[0]),
        ("Edge", counts[1]),
        ("Face", counts[2]),
    ]);
    let mut labels = BTreeMap::new();
    let mut seen = BTreeSet::new();
    for _ in 0..3 {
        let class = next()?;
        let len = classes
            .remove(class)
            .context("duplicate or unsupported class")?;
        ensure!(
            (1..=4096).contains(&len)
                && next()? == "ChildCount"
                && next()? == "0"
                && next()? == "NameCount"
                && next()?.parse::<usize>()? == len + 1
                && next()? == "0",
            "inherited, sparse or mis-sized {class} map"
        );
        for i in 1..=len {
            let mut fields = next()?.split('.');
            let raw = fields.next().context("missing name")?;
            let base = if let Some(hashed) = raw.strip_prefix("$#") {
                ensure!(
                    hashed
                        .split(':')
                        .all(|s| !s.is_empty() && s.bytes().all(|c| c.is_ascii_hexdigit())),
                    "invalid hash or occurrence index"
                );
                format!(";#{hashed}")
            } else {
                ensure!(raw.starts_with(';') && raw.len() > 1, "unsupported alias");
                raw.to_owned()
            };
            let suffix = usize::from_str_radix(fields.next().context("missing postfix")?, 16)?;
            let tail = *suffixes
                .get(suffix.checked_sub(1).context("empty postfix")?)
                .context("bad postfix")?;
            ensure!(
                tail.starts_with(';') && tail.ends_with(&format!(",{}", &class[..1])),
                "wrong postfix class"
            );
            for id in fields {
                ensure!(u64::from_str_radix(id, 16)? > 0, "invalid reference")
            }
            ensure!(next()? == "0", "ambiguous subelement");
            let alias = base + tail;
            ensure!(seen.insert(alias.clone()), "duplicate persistent name");
            labels.insert(format!("{class}{i}"), alias);
        }
    }
    ensure!(
        next()? == "EndMap" && words.next().is_none(),
        "trailing element map"
    );
    Ok(labels)
}
