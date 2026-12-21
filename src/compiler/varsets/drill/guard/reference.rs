//! Offline consistency of subelement references with the saved element maps.
//! This establishes what was named. The live host checks the selected geometry.
use super::{Context, Result, Value, ensure, motor_guard};
use serde_json::json;

pub(super) fn inspect(data: &[u8], identity: &Value) -> Result<Value> {
    let entries = motor_guard::archive(data)?;
    let tree = motor_guard::model(&entries)?;
    let mut records = Vec::new();
    let mut axes = 0usize;
    let mut shadows = 0usize;
    let mut cost = 0usize;
    for n in tree
        .descendants()
        .filter(|n| n.has_tag_name("Link") || n.has_tag_name("Sub"))
    {
        let key = if n.has_tag_name("Sub") {
            "value"
        } else {
            "sub"
        };
        let Some(selector) = n.attribute(key).filter(|s| !s.is_empty()) else {
            continue;
        };
        let target = n
            .attribute("obj")
            .or_else(|| n.parent_element().and_then(|p| p.attribute("value")))
            .context("missing subshape owner")?;
        let owner = n
            .ancestors()
            .find(|x| x.has_tag_name("Object"))
            .and_then(|x| x.attribute("name"))
            .context("missing consumer")?;
        let role = n
            .ancestors()
            .find(|x| x.has_tag_name("Property"))
            .and_then(|x| x.attribute("name"))
            .context("missing binding property")?;
        let shadow = n.attribute("shadow").filter(|s| !s.is_empty());
        let kind = selector.trim_end_matches(|c: char| c.is_ascii_digit());
        let matched = if matches!(selector, "N_Axis" | "V_Axis" | "H_Axis") {
            ensure!(
                identity[target]["class"] == "Sketcher::SketchObject",
                "unverified sketch axis owner"
            );
            axes += 1;
            format!(";{selector}.{selector}")
        } else {
            ensure!(
                shadow.is_some() && matches!(kind, "Face" | "Edge" | "Vertex"),
                "unverified selector {selector}"
            );
            let index = selector[kind.len()..].parse::<usize>()?;
            ensure!(
                selector == format!("{kind}{index}"),
                "ambiguous subelement address"
            );
            let map = entries
                .get(&format!("{target}.Shape.Map.txt"))
                .context("missing element map")?;
            cost = cost
                .checked_add(map.len())
                .context("excessive element maps")?;
            ensure!(cost <= 64 << 20, "element reference budget exceeded");
            let binding = element(map, kind, index)
                .with_context(|| format!("unresolved element {target}.{selector}"))?;
            format!("{binding}.{selector}")
        };
        if let Some(saved) = shadow {
            ensure!(
                matched == saved,
                "element map disagrees with {owner}.{role} at {target}.{selector}"
            );
            shadows += 1;
        }
        ensure!(records.len() < 4096, "oversized selector inventory");
        records.push(json!({"owner":owner,"property":role,"target":target,"selector":selector,"shadow":shadow}));
    }
    Ok(
        json!({"axes":axes,"subshapes":records.len()-axes,"verified_shadows":shadows,"bindings":records}),
    )
}

/// Resolve a direct v1 subshape or a full-width child with one enclosing
/// transformation. Do not infer partial partitions, reordered children or
/// competing names. Geometry comparisons remain a separate operation.
pub(super) fn element(bytes: &[u8], kind: &str, index: usize) -> Result<String> {
    ensure!(
        index > 0 && matches!(kind, "Edge" | "Face" | "Vertex"),
        "invalid subshape"
    );
    let mut lines = std::str::from_utf8(bytes)?
        .lines()
        .map(str::trim)
        .filter(|s| !s.is_empty());
    let mut row = || lines.next().context("truncated topology map");
    ensure!(
        row()? == "BeginElementMap v1",
        "invalid topology map version"
    );
    let (root, size) = row()?
        .split_once(" PostfixCount ")
        .context("missing postfix table")?;
    let size = size.parse::<usize>()?;
    ensure!((3..=65536).contains(&size), "invalid postfix table length");
    let table = (0..size).map(|_| row()).collect::<Result<Vec<_>>>()?;
    ensure!(
        table[..3] == ["Edge", "Face", "Vertex"],
        "unverified map roles"
    );
    let count = |line: &str, prefix: &str| -> Result<usize> {
        let n = line
            .strip_prefix(prefix)
            .context("missing map count")?
            .parse::<usize>()?;
        ensure!(n <= 1_000_000, "oversized map");
        Ok(n)
    };
    let layers = count(row()?, "MapCount ")?;
    ensure!((1..=2).contains(&layers), "unsupported element layers");
    let mut result = String::new();
    let mut bound = 0;
    for layer in 1..=layers {
        let top = row()?.split_ascii_whitespace().collect::<Vec<_>>();
        ensure!(
            top.len() == 4
                && top[0] == "ElementMap"
                && top[1].parse::<usize>()? == layer
                && (top[2] == root) == (layer == layers)
                && top[3] == "3",
            "ambiguous element map cascade"
        );
        for role in &table[..3] {
            ensure!(row()? == *role, "unexpected map role");
            let n = count(row()?, "ChildCount ")?;
            let binding = if n == 1 {
                Some(row()?)
            } else {
                ensure!(n == 0, "unsupported child map");
                None
            };
            let m = count(row()?, "NameCount ")?;
            for i in 0..m {
                let item = row()?;
                if i == 0 && role == &kind {
                    ensure!(item == "0", "invalid empty element slot");
                }
                if role != &kind || i != index {
                    continue;
                }
                ensure!(
                    layer == 1 && binding.is_none(),
                    "competing subshape map entries"
                );
                let (code, rest) = item.split_once(' ').context("missing reference tail")?;
                ensure!(rest == "0", "multiple subshape aliases");
                let mut terms = code.split('.');
                let first = terms.next().context("missing prefix")?;
                let mut hex = || -> Result<usize> {
                    Ok(usize::from_str_radix(
                        terms.next().context("missing element index")?,
                        16,
                    )?)
                };
                let label = if let Some(role_index) = first.strip_prefix(':') {
                    let ordinal = usize::from_str_radix(role_index, 16)?;
                    ensure!(
                        ordinal > 0 && table.get(ordinal - 1) == Some(&kind),
                        "mismatched child role"
                    );
                    format!(";{kind}{}", hex()?)
                } else {
                    ensure!(
                        first.starts_with("$#") || first.starts_with(";#"),
                        "unreviewed subshape reference"
                    );
                    first.replacen('$', ";", 1)
                };
                let postfix = hex()?;
                result = label;
                if postfix != 0 {
                    result.push_str(
                        table
                            .get(postfix - 1)
                            .context("unknown reference postfix")?,
                    );
                }
                ensure!(
                    terms.all(|t| usize::from_str_radix(t, 16).is_ok()),
                    "invalid reference suffix"
                );
            }
            if role != &kind {
                continue;
            }
            if layer == 1 {
                ensure!(binding.is_none() && m > index, "no direct subshape index");
                bound = m - 1;
            } else {
                let frames = binding
                    .context("missing child")?
                    .split_ascii_whitespace()
                    .collect::<Vec<_>>();
                ensure!(
                    m == 0
                        && frames.len() == 7
                        && frames[0] == "1"
                        && frames[1] == "0"
                        && frames[2].parse::<usize>()? == bound
                        && frames[4] == "1"
                        && frames[6] == "0",
                    "unverified child mapping"
                );
                let token = frames[3].parse::<i64>()?;
                let letter = kind.chars().next().context("invalid subshape")?;
                let sign = if token < 0 { "-" } else { "" };
                ensure!(
                    format!(";:H{sign}{:x},{letter}", token.unsigned_abs()) == frames[5],
                    "inconsistent child lineage"
                );
                result.push_str(frames[5]);
            }
        }
        ensure!(row()? == "EndMap", "incorrect map boundary");
    }
    ensure!(
        lines.next().is_none() && !result.is_empty(),
        "ambiguous element map"
    );
    Ok(result)
}
