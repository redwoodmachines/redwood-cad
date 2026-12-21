//! Resolve a direct FreeCAD element-map entry in its owning feature's side file.
//! Only the single flat map with one name per index is supported. A shadow alone
//! is not evidence that a saved face or edge number still means the same thing.
use super::*;

pub(super) struct ElementMap {
    names: BTreeMap<String, String>,
}

impl ElementMap {
    pub(super) fn read(graph: &Graph<'_>, zip: &mut Zip<'_>, name: &str) -> Result<Self> {
        let source = *graph.data.get(name).context("missing attachment owner")?;
        let file = attr(node(source, "Shape", "ElementMap2")?, "file")?;
        ensure!(file == format!("{name}.Shape.Map.txt"), "unowned shape map");
        let raw = read(zip, file)?;
        ensure!(raw.len() <= 4 << 20, "oversized shape map");
        let mut rows = std::str::from_utf8(&raw)?.lines().filter(|s| !s.is_empty());
        let mut next = || rows.next().context("truncated shape map");
        ensure!(next()? == "BeginElementMap v1", "unknown shape map");
        let (id, n) = next()?
            .split_once(" PostfixCount ")
            .context("missing shape postfix count")?;
        let n = n.parse::<usize>()?;
        ensure!(
            (3..=65536).contains(&n) && id.parse::<usize>()? > 0,
            "invalid postfix table"
        );
        let suffix = (0..n).map(|_| next()).collect::<Result<Vec<_>>>()?;
        ensure!(
            next()? == "MapCount 1" && next()? == format!("ElementMap 1 {id} 3"),
            "unsupported nested element map"
        );
        let mut names = BTreeMap::new();
        for kind in ["Edge", "Face", "Vertex"] {
            ensure!(
                next()? == kind && next()? == "ChildCount 0",
                "unsupported element map children"
            );
            let count = next()?
                .strip_prefix("NameCount ")
                .context("missing index count")?
                .parse::<usize>()?;
            ensure!(
                (1..=65536).contains(&count) && next()? == "0",
                "invalid index table"
            );
            for ordinal in 1..count {
                let line = next()?;
                if line == "0" {
                    continue;
                }
                let row = line
                    .strip_suffix(" 0")
                    .context("ambiguous element aliases")?;
                // Unrelated features may carry multiple names per index. Do
                // not permit such a row to satisfy an attachment.
                if row.contains(char::is_whitespace) {
                    continue;
                }
                let mut parts = row.split('.');
                let base = parts
                    .next()
                    .and_then(|s| s.strip_prefix("$#"))
                    .context("unknown shape name")?;
                let idx =
                    usize::from_str_radix(parts.next().context("missing shape postfix")?, 16)?;
                let tail = suffix
                    .get(idx.checked_sub(1).context("bad shape index")?)
                    .context("shape postfix out of range")?;
                // Trailing compact hash references belong to the string table.
                // The prefix and expanded postfix are what the shadow stores.
                ensure!(
                    parts.all(|p| u64::from_str_radix(p, 16).is_ok()),
                    "invalid shape map hash"
                );
                names.insert(format!("{kind}{ordinal}"), format!(";#{base}{tail}"));
            }
        }
        ensure!(
            next()? == "EndMap" && rows.next().is_none(),
            "missing map terminator"
        );
        Ok(Self { names })
    }
    pub(super) fn check(&self, link: N<'_>, kind: &str) -> Result<usize> {
        let sub = attr(link, "sub")?;
        let index = sub
            .strip_prefix(kind)
            .context("unexpected subelement type")?
            .parse::<usize>()?;
        let mapped = self.names.get(sub).context("missing attached subelement")?;
        ensure!(
            index > 0 && attr(link, "shadow")? == format!("{mapped}.{sub}"),
            "stale {sub} attachment"
        );
        Ok(index - 1)
    }
}
