//! Read immutable Git blobs without a checkout. Git paths are inventory keys,
//! never an assumption that a model kept its identity across a rename.
use crate::{
    FILE_LIMIT, load,
    model::Document,
    review::{self, ExportAudit, Review},
    snapshot::{self, Snapshot},
};
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{BufRead, BufReader, Read, Write},
    path::Path,
    process::{Command, Stdio},
};
use tempfile::TempDir;

fn git(repo: &Path) -> Command {
    let mut cmd = Command::new("git");
    cmd.current_dir(repo)
        .args([
            "--no-replace-objects",
            "-c",
            "core.hooksPath=/dev/null",
            "-c",
            "core.fsmonitor=false",
        ])
        .env("GIT_TERMINAL_PROMPT", "0")
        .env("GIT_NO_LAZY_FETCH", "1")
        .env("GIT_OPTIONAL_LOCKS", "0");
    cmd
}
fn run(repo: &Path, args: &[&str]) -> Result<Vec<u8>> {
    let out = git(repo).args(args).output()?;
    ensure!(
        out.status.success(),
        "git {} failed. {}",
        args[0],
        String::from_utf8_lossy(&out.stderr)
    );
    Ok(out.stdout)
}
fn object(s: &str) -> bool {
    matches!(s.len(), 40 | 64) && s.bytes().all(|b| b.is_ascii_hexdigit())
}

struct Revision {
    commit: String,
    files: TempDir,
    snapshot: Snapshot,
}
impl Revision {
    fn read(repo: &Path, rev: &str) -> Result<Self> {
        let resolved = run(
            repo,
            &[
                "rev-parse",
                "--verify",
                "--end-of-options",
                &format!("{rev}^{{commit}}"),
            ],
        )?;
        let commit = std::str::from_utf8(&resolved)?.trim().to_owned();
        ensure!(object(&commit), "expected a commit");
        let tree = run(
            repo,
            &[
                "ls-tree",
                "-r",
                "-z",
                "--full-tree",
                &commit,
                "--",
                ".gitattributes",
                "redwood.json",
                "sources",
                "views",
            ],
        )?;
        let files = tempfile::tempdir()?;
        let mut reader = git(repo)
            .args(["cat-file", "--batch"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        let result = (|| -> Result<()> {
            let mut input = reader.stdin.take().context("missing Git input")?;
            let mut output = BufReader::new(reader.stdout.take().context("missing Git output")?);
            for item in std::str::from_utf8(&tree)?.split_terminator('\0') {
                let (meta, key) = item.split_once('\t').context("malformed Git tree")?;
                let id = meta
                    .strip_prefix("100644 blob ")
                    .context("expected ordinary non-executable files in snapshot")?;
                ensure!(object(id), "malformed Git object ID");
                let (root, relative) = match key.split_once('/') {
                    Some((prefix, path)) if matches!(prefix, "sources" | "views") => {
                        (files.path().join(prefix), path)
                    }
                    None if matches!(key, "redwood.json" | ".gitattributes") => {
                        (files.path().to_path_buf(), key)
                    }
                    _ => anyhow::bail!("unexpected entry {key}"),
                };
                if key != ".gitattributes" {
                    snapshot::validate(relative)?;
                }
                writeln!(input, "{id}")?;
                input.flush()?;
                let mut header = String::new();
                output.read_line(&mut header)?;
                let len = header
                    .trim_end()
                    .strip_prefix(&format!("{id} blob "))
                    .context("unavailable Git blob")?
                    .parse::<usize>()?;
                ensure!(len as u64 <= FILE_LIMIT, "oversize blob at {key}");
                let mut bytes = vec![0; len + 1];
                output.read_exact(&mut bytes)?;
                ensure!(bytes.pop() == Some(b'\n'), "truncated blob at {key}");
                if key == ".gitattributes" {
                    std::fs::File::create_new(root.join(key))?.write_all(&bytes)?;
                } else {
                    snapshot::write(&root, relative, &bytes)?;
                }
            }
            Ok(())
        })();
        let status = reader.wait()?;
        result?;
        ensure!(status.success(), "reading Git objects failed");
        let snapshot = snapshot::verify(files.path(), false)?;
        Ok(Self {
            commit,
            files,
            snapshot,
        })
    }
    fn doc(&self, key: &str) -> Result<Document> {
        Ok(serde_json::from_slice(&load(
            &self.files.path().join(format!("views/{key}.json")),
        )?)?)
    }
}

#[derive(Serialize)]
pub struct Comparison {
    pub commits: [String; 2],
    pub added: Vec<String>,
    pub removed: Vec<String>,
    pub unchanged: usize,
    /// Exporter labels can change independently of dimensions and topology.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub definition_labels_only: BTreeMap<String, Vec<review::Change<String>>>,
    /// Other changed fields outside the summary comparisons, such as uncertainty.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub other_observations: BTreeMap<String, Vec<String>>,
    pub no_observed_difference: Vec<String>,
    pub insufficient_evidence: Vec<String>,
    pub differences: BTreeMap<String, Review>,
    pub exports_before: Vec<ExportAudit>,
    pub exports_after: Vec<ExportAudit>,
}

/// Interpret changes only when the readers and scale agree. Preserve a list
/// of every byte change, including files without comparable observations.
pub fn compare(repo: &Path, before: &str, after: &str) -> Result<Comparison> {
    let a = Revision::read(repo, before)?;
    let b = Revision::read(repo, after)?;
    ensure!(
        a.snapshot.assume_mm == b.snapshot.assume_mm && a.snapshot.decoder == b.snapshot.decoder,
        "decoder or unit convention changed. Re-read both with identical settings"
    );
    let mut result = Comparison {
        commits: [a.commit.clone(), b.commit.clone()],
        added: vec![],
        removed: vec![],
        unchanged: 0,
        definition_labels_only: BTreeMap::new(),
        other_observations: BTreeMap::new(),
        no_observed_difference: vec![],
        insufficient_evidence: vec![],
        differences: BTreeMap::new(),
        exports_before: review::audit(a.files.path())?,
        exports_after: review::audit(b.files.path())?,
    };
    let keys: BTreeSet<_> = a
        .snapshot
        .files
        .keys()
        .chain(b.snapshot.files.keys())
        .collect();
    for key in keys {
        match (a.snapshot.files.get(key), b.snapshot.files.get(key)) {
            (None, Some(_)) => result.added.push(key.clone()),
            (Some(_), None) => result.removed.push(key.clone()),
            (Some(x), Some(y)) if x.sha256 == y.sha256 => {
                ensure!(
                    x.view_sha256 == y.view_sha256 && x.status == y.status,
                    "inconsistent readings for identical input {key}"
                );
                result.unchanged += 1;
            }
            (Some(x), Some(y)) => {
                let mut left = a.doc(key)?;
                let mut right = b.doc(key)?;
                let diff = review::diff(&left, &right);
                if x.status != y.status
                    || !diff.changed_measurements.is_empty()
                    || !diff.placements_by_label.is_empty()
                    || !diff.expressions.is_empty()
                    || !diff.relocated_aliases.is_empty()
                    || !diff.parameters.is_empty()
                    || !diff.features.is_empty()
                    || !diff.external_references.is_empty()
                    || diff.notes[0] != diff.notes[1]
                    || diff.visible_freecad_objects[0] != diff.visible_freecad_objects[1]
                {
                    result.differences.insert(key.clone(), diff);
                } else if !matches!(x.status.as_str(), "observed" | "partial")
                    || diff.bodies_observed[0] == 0
                {
                    result.insufficient_evidence.push(key.clone());
                } else {
                    // Only call a change label-only if all other decoded facts
                    // agree. Never infer unchanged geometry from equal summaries.
                    for doc in [&mut left, &mut right] {
                        doc.source_sha256.clear();
                        for def in &mut doc.definitions {
                            def.name = None;
                        }
                    }
                    let x = serde_json::to_value(left)?;
                    let y = serde_json::to_value(right)?;
                    let mut changed = x
                        .as_object()
                        .context("expected an observation record")?
                        .keys()
                        .filter(|k| x[*k] != y[*k])
                        .cloned()
                        .collect::<Vec<_>>();
                    if !changed.is_empty() {
                        if !diff.definition_labels.is_empty()
                            && !changed.iter().any(|v| v == "definitions")
                        {
                            changed.push("definitions".into());
                            changed.sort();
                        }
                        result.other_observations.insert(key.clone(), changed);
                    } else if !diff.definition_labels.is_empty() {
                        result
                            .definition_labels_only
                            .insert(key.clone(), diff.definition_labels);
                    } else {
                        result.no_observed_difference.push(key.clone());
                    }
                }
            }
            _ => unreachable!(),
        }
    }
    Ok(result)
}
