//! Native source as the complement. Preserve the original JSON bytes outside
//! the edited literals and drop every derived cache after an actual change.
use crate::FILE_LIMIT;
use anyhow::{Context, Result, ensure};
use serde::Deserialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Read, Write},
    ops::Range,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

const DOCUMENT: &str = "document.json";
const MARKER: &str = "container.json";
const JSON_LIMIT: u64 = 16 * 1024 * 1024;

pub(super) struct Package {
    pub document: Vec<u8>,
    pub caches: Vec<String>,
}
impl Package {
    pub fn read(source: &[u8]) -> Result<Self> {
        ensure!(source.len() as u64 <= FILE_LIMIT, "source too large");
        if !source.starts_with(b"PK") {
            ensure!(source.len() as u64 <= JSON_LIMIT, "document too large");
            return Ok(Self {
                document: source.to_vec(),
                caches: Vec::new(),
            });
        }
        let mut zip = ZipArchive::new(Cursor::new(source))?;
        ensure!(
            !zip.has_duplicate_names(),
            "duplicate SolidCraft archive member"
        );
        ensure!(zip.len() <= 8192, "too many archive members");
        let mut caches = Vec::new();
        let mut names = BTreeSet::new();
        for name in zip.file_names() {
            let name = name?;
            ensure!(
                names.insert(name.to_ascii_lowercase())
                    && !name.contains(['\\', ':'])
                    && name.split('/').all(|part| !matches!(part, "" | "." | "..")),
                "unsafe or repeated archive member {name:?}"
            );
            if name.starts_with("cache/") {
                caches.push(name.into_owned());
            }
        }
        #[derive(Deserialize)]
        struct Marker {
            format: String,
        }
        let marker: Marker = serde_json::from_reader(zip.by_name(MARKER)?.take(4096))?;
        ensure!(
            marker.format == "solidcraft-container/1",
            "unsupported SolidCraft container"
        );
        let mut raw = Vec::new();
        zip.by_name(DOCUMENT)?
            .take(JSON_LIMIT + 1)
            .read_to_end(&mut raw)?;
        ensure!(raw.len() as u64 <= JSON_LIMIT, "document too large");
        Ok(Self {
            document: raw,
            caches,
        })
    }
}

/// Compare all non-document payloads except disposable caches. Both archives
/// must already have passed Package::read, including unique name checks.
pub(super) fn check_companions(a: &[u8], b: &[u8]) -> Result<()> {
    ensure!(
        a.starts_with(b"PK") == b.starts_with(b"PK"),
        "container changed"
    );
    if !a.starts_with(b"PK") {
        return Ok(());
    }
    let mut left = ZipArchive::new(Cursor::new(a))?;
    let mut right = ZipArchive::new(Cursor::new(b))?;
    ensure!(left.comment() == right.comment(), "archive comment changed");
    let names = |zip: &mut ZipArchive<Cursor<&[u8]>>| -> Result<BTreeSet<String>> {
        let mut names = BTreeSet::new();
        let mut remaining = FILE_LIMIT;
        for index in 0..zip.len() {
            let file = zip.by_index(index)?;
            let name = file.name()?;
            ensure!(
                file.is_file() && !file.encrypted() && name.as_bytes() == file.name_raw(),
                "unsupported SolidCraft member {name}"
            );
            remaining = remaining
                .checked_sub(file.size())
                .context("oversized native save")?;
            if name.starts_with("cache/") {
                ensure!(
                    matches!(
                        name.as_ref(),
                        "cache/bodies.bin"
                            | "cache/model.json"
                            | "cache/preview.bin"
                            | "cache/preview.json"
                            | "cache/thumbnail.json"
                            | "cache/thumbnail.png"
                    ) && file.comment_raw().is_empty(),
                    "unexpected member in cache at {name}"
                );
            } else {
                names.insert(name.into_owned());
            }
        }
        Ok(names)
    };
    let expected = names(&mut left)?;
    ensure!(expected == names(&mut right)?, "archive membership changed");
    let mut remaining = FILE_LIMIT;
    let mut x = [0u8; 8192];
    let mut y = [0u8; 8192];
    for name in expected {
        let mut old = left.by_name(&name)?;
        let mut new = right.by_name(&name)?;
        ensure!(
            old.comment_raw() == new.comment_raw() && old.extra_data() == new.extra_data(),
            "member metadata changed at {name}"
        );
        if name == DOCUMENT {
            continue;
        }
        ensure!(old.size() == new.size(), "member size changed at {name}");
        loop {
            let n = old.read(&mut x)?;
            if n == 0 {
                ensure!(new.read(&mut y)? == 0, "trailing bytes at {name}");
                break;
            }
            remaining = remaining
                .checked_sub(n as u64)
                .context("oversized attachments")?;
            new.read_exact(&mut y[..n])?;
            ensure!(x[..n] == y[..n], "member bytes changed at {name}");
        }
    }
    Ok(())
}

#[derive(Deserialize)]
struct Spans<'a> {
    #[serde(borrow)]
    params: Vec<Record<'a>>,
}
#[derive(Deserialize)]
struct Record<'a> {
    name: String,
    // Borrow the bytes of the original JSON string. An escaped expression
    // would require decoding, so the writer declines such documents.
    #[serde(borrow)]
    expr: &'a str,
}

fn offset(source: &[u8], borrowed: &str) -> Result<Range<usize>> {
    let start = (borrowed.as_ptr() as usize)
        .checked_sub(source.as_ptr() as usize)
        .context("expression outside original source")?;
    let end = start
        .checked_add(borrowed.len())
        .context("expression offset overflow")?;
    ensure!(
        source.get(start..end) == Some(borrowed.as_bytes()),
        "expression does not match source"
    );
    Ok(start..end)
}

pub(super) fn edit(
    source: &[u8],
    mut document: Vec<u8>,
    changes: &BTreeMap<String, String>,
) -> Result<Vec<u8>> {
    let records: Spans<'_> = serde_json::from_slice(&document)?;
    let mut edits = Vec::new();
    for item in records.params {
        if let Some(replacement) = changes.get(&item.name) {
            // Replacements are rendered finite numbers with one checked unit.
            ensure!(
                replacement
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || matches!(c, b' ' | b'.' | b'-' | b'+')),
                "invalid replacement"
            );
            edits.push((offset(&document, item.expr)?, replacement));
        }
    }
    ensure!(edits.len() == changes.len(), "missing or repeated edit");
    for (span, text) in edits.into_iter().rev() {
        document.splice(span, text.bytes());
    }
    if !source.starts_with(b"PK") {
        return Ok(document);
    }
    let mut zip = ZipArchive::new(Cursor::new(source))?;
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    writer.set_raw_comment(zip.comment().to_vec().into_boxed_slice())?;
    for i in 0..zip.len() {
        let member = zip.by_index(i)?;
        let name = member.name()?.into_owned();
        if name.starts_with("cache/") {
            continue;
        }
        if name == DOCUMENT {
            writer.start_file(
                DOCUMENT,
                SimpleFileOptions::default()
                    .last_modified_time(zip::DateTime::default())
                    .compression_method(zip::CompressionMethod::Deflated),
            )?;
            writer.write_all(&document)?;
        } else {
            ensure!(
                name == MARKER || name.starts_with("blobs/"),
                "cannot verify an edit with ancillary member {name}"
            );
            writer.raw_copy_file(member)?;
        }
    }
    Ok(writer.finish()?.into_inner())
}
