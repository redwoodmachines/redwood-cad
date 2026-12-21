//! Provider-independent Git working trees. Original bytes remain authoritative.
//! Edges are assertions by the caller, never inferred from a name or a measurement.
use crate::{digest, interpret, json, load, model::Document};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Write,
    path::{Path, PathBuf},
};
const SCHEMA: &str = "redwood.snapshot/1";
const ATTR: &str = "sources/** -text -filter -ident -diff -merge -working-tree-encoding\nviews/** text eol=lf -filter -ident -working-tree-encoding\n/redwood.json text eol=lf -filter -ident -working-tree-encoding\n";

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Snapshot {
    pub schema: String,
    pub decoder: String,
    pub assume_mm: bool,
    pub files: BTreeMap<String, Record>,
    pub exports: Vec<Export>,
    /// Native dependents and published derivatives that need a rebuild.
    /// Absence means no invalidation is recorded, never proof of freshness.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub pending_rebuild: BTreeSet<String>,
    /// Persistent native owner names that still need recomputation within
    /// a partially edited file. This inventory is required even when empty.
    pub pending_owners: BTreeMap<String, BTreeSet<String>>,
}
#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Record {
    pub sha256: String,
    pub bytes: usize,
    pub view_sha256: String,
    pub status: String,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Export {
    pub from: String,
    pub from_sha256: String,
    pub to: String,
    pub to_sha256: String,
}

fn pin() -> String {
    format!(
        "{}/{}",
        env!("CARGO_PKG_VERSION"),
        digest(include_bytes!("../Cargo.lock"))
    )
}

pub fn create_dir<T>(out: &Path, write: impl FnOnce(&Path) -> Result<T>) -> Result<T> {
    ensure!(
        !out.try_exists()?,
        "destination already exists at {}",
        out.display()
    );
    let parent = out
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let stage = tempfile::tempdir_in(parent)?;
    let value = write(stage.path())?;
    ensure!(!out.try_exists()?, "destination already exists");
    fs::rename(stage.path(), out)?;
    Ok(value)
}
pub(crate) fn validate(path: &str) -> Result<()> {
    ensure!(
        !path.contains([':', '\\'])
            && !path.chars().any(char::is_control)
            && path.split('/').all(|p| !matches!(p, "" | "." | "..")
                && !p.ends_with(['.', ' '])
                && !matches!(
                    p.to_ascii_lowercase().as_str(),
                    ".git" | ".gitattributes" | ".gitmodules" | ".gitignore"
                )),
        "unsafe or reserved path {path:?}"
    );
    Ok(())
}
fn walk(root: &Path, dir: &Path, files: &mut BTreeSet<String>) -> Result<()> {
    ensure!(
        fs::symlink_metadata(dir)?.is_dir(),
        "expected a real directory {}",
        dir.display()
    );
    for item in fs::read_dir(dir)? {
        let item = item?;
        let path = item.path();
        let rel = path
            .strip_prefix(root)?
            .to_str()
            .context("requires UTF-8 names")?;
        validate(rel)?;
        let kind = item.file_type()?;
        if kind.is_dir() {
            walk(root, &path, files)?;
        } else {
            ensure!(
                kind.is_file(),
                "no symlinks or special files allowed at {rel}"
            );
            files.insert(rel.into());
        }
    }
    Ok(())
}
fn contents(root: &Path) -> Result<BTreeSet<String>> {
    let mut names = BTreeSet::new();
    walk(root, root, &mut names)?;
    let mut folded = BTreeSet::new();
    for name in &names {
        ensure!(
            folded.insert(name.to_lowercase()),
            "case collision at {name}"
        );
    }
    Ok(names)
}
pub(crate) fn write(root: &Path, path: &str, bytes: &[u8]) -> Result<()> {
    validate(path)?;
    let dest = root.join(path);
    fs::create_dir_all(dest.parent().unwrap())?;
    fs::File::create_new(dest)?.write_all(bytes)?;
    Ok(())
}

fn observe(path: &str, bytes: &[u8], assume_mm: bool) -> Result<(Vec<u8>, String)> {
    let source = Path::new(path);
    let doc = match interpret(source, bytes, assume_mm) {
        Ok(doc) => doc,
        Err(error) => {
            let mut doc = Document::new(
                source
                    .extension()
                    .and_then(|v| v.to_str())
                    .unwrap_or_default(),
                bytes,
            );
            doc.note("read.failed", &format!("{error:#}"));
            doc
        }
    };
    Ok((json(&doc)?, status(&doc).into()))
}
fn status(doc: &Document) -> &'static str {
    if doc.diagnostics.contains_key("read.failed") {
        "failed"
    } else if doc.diagnostics.contains_key("format.opaque") {
        "opaque"
    } else if doc.diagnostics.contains_key("source.only")
        || doc.diagnostics.contains_key("units.unset")
    {
        "source_only"
    } else if doc.bodies.is_empty() {
        "structure_only"
    } else if doc.bodies.iter().any(|b| b.shape.volume_issue.is_some()) {
        "partial"
    } else {
        "observed"
    }
}

impl Snapshot {
    fn bind(&self, from: &str, to: &str) -> Result<Export> {
        ensure!(from != to, "cannot derive a source from itself");
        let hash = |path: &str| {
            self.files
                .get(path)
                .map(|r| r.sha256.clone())
                .with_context(|| format!("absent endpoint {path}"))
        };
        Ok(Export {
            from: from.into(),
            from_sha256: hash(from)?,
            to: to.into(),
            to_sha256: hash(to)?,
        })
    }
    fn check_exports(&self) -> Result<()> {
        ensure!(
            self.pending_rebuild
                .iter()
                .all(|name| self.files.contains_key(name)),
            "missing file marked for rebuild"
        );
        for (path, owners) in &self.pending_owners {
            ensure!(
                self.files.contains_key(path)
                    && !owners.is_empty()
                    && owners
                        .iter()
                        .all(|owner| { !owner.is_empty() && !owner.chars().any(char::is_control) }),
                "invalid pending owner inventory for {path}"
            );
        }
        let mut parents = BTreeMap::<&str, Vec<&str>>::new();
        let mut degree = BTreeMap::<&str, usize>::new();
        let mut seen = BTreeSet::new();
        for e in &self.exports {
            ensure!(
                [&e.from, &e.to].into_iter().all(|path| {
                    !self.pending_rebuild.contains(path) && !self.pending_owners.contains_key(path)
                }),
                "pending output cannot certify an export"
            );
            let current = self.bind(&e.from, &e.to)?;
            ensure!(
                current.from_sha256 == e.from_sha256 && current.to_sha256 == e.to_sha256,
                "stale export"
            );
            ensure!(seen.insert((&e.from, &e.to)), "duplicate export");
            parents.entry(&e.from).or_default().push(&e.to);
            degree.entry(&e.from).or_default();
            *degree.entry(&e.to).or_default() += 1;
        }
        let mut queue: Vec<_> = degree
            .iter()
            .filter_map(|(&k, &n)| (n == 0).then_some(k))
            .collect();
        while let Some(key) = queue.pop() {
            for dest in parents.get(key).into_iter().flatten() {
                let n = degree.get_mut(dest).unwrap();
                *n -= 1;
                if *n == 0 {
                    queue.push(dest);
                }
            }
        }
        ensure!(
            degree.values().all(|&v| v == 0),
            "cyclic export relationship"
        );
        Ok(())
    }
    pub fn summary(&self) -> BTreeMap<String, usize> {
        let mut out = BTreeMap::new();
        for f in self.files.values() {
            *out.entry(f.status.clone()).or_default() += 1;
        }
        if !self.pending_rebuild.is_empty() {
            out.insert("pending_rebuild".into(), self.pending_rebuild.len());
        }
        if !self.pending_owners.is_empty() {
            out.insert(
                "pending_owners".into(),
                self.pending_owners.values().map(BTreeSet::len).sum(),
            );
        }
        out
    }
}

pub fn capture(source: &Path, out: &Path, assume_mm: bool, exports: &[String]) -> Result<Snapshot> {
    capture_incremental(source, out, assume_mm, exports, None)
}

/// Reuse a verified view only under the same decoder, interpretive options,
/// extension and exact bytes. All path-dependent relationships get rebuilt.
pub fn capture_incremental(
    source: &Path,
    out: &Path,
    assume_mm: bool,
    exports: &[String],
    previous: Option<&Path>,
) -> Result<Snapshot> {
    let files = contents(source)?;
    ensure!(!files.is_empty(), "empty source tree");
    let cache_key = |name: &str, sha: &str| {
        (
            sha.to_owned(),
            Path::new(name).extension().unwrap_or_default().to_owned(),
        )
    };
    let mut cache = BTreeMap::<_, (PathBuf, String, String)>::new();
    let mut pending_rebuild = BTreeSet::new();
    let mut rebuild_hashes = BTreeSet::new();
    let mut pending_owners = BTreeMap::new();
    let mut owners_by_hash = BTreeMap::<String, BTreeSet<String>>::new();
    if let Some(root) = previous {
        let prior = verify(root, false)?;
        ensure!(
            prior.decoder == pin() && prior.assume_mm == assume_mm,
            "reuse requires identical decoder and unit settings"
        );
        pending_rebuild = prior
            .pending_rebuild
            .intersection(&files)
            .cloned()
            .collect();
        rebuild_hashes.extend(
            prior
                .pending_rebuild
                .iter()
                .map(|path| prior.files[path].sha256.clone()),
        );
        for (name, owners) in prior.pending_owners {
            owners_by_hash
                .entry(prior.files[&name].sha256.clone())
                .or_default()
                .extend(owners.iter().cloned());
            if files.contains(&name) {
                pending_owners.insert(name, owners);
            }
        }
        for (name, r) in prior.files {
            cache.insert(
                cache_key(&name, &r.sha256),
                (
                    root.join(format!("views/{name}.json")),
                    r.view_sha256,
                    r.status,
                ),
            );
        }
    }
    create_dir(out, |root| {
        let mut manifest = Snapshot {
            schema: SCHEMA.into(),
            decoder: pin(),
            assume_mm,
            files: BTreeMap::new(),
            exports: Vec::new(),
            pending_rebuild,
            pending_owners,
        };
        for name in files {
            let bytes = load(&source.join(&name))?;
            let sha = digest(&bytes);
            // Preserve obligations on exact copies and moves as well as
            // ordinary in-place saves. A new capture is not a solver run.
            if rebuild_hashes.contains(&sha) {
                manifest.pending_rebuild.insert(name.clone());
            }
            if let Some(owners) = owners_by_hash.get(&sha) {
                manifest
                    .pending_owners
                    .entry(name.clone())
                    .or_default()
                    .extend(owners.iter().cloned());
            }
            let key = cache_key(&name, &sha);
            let (view, status) = if let Some((prior, expected, status)) = cache.get(&key) {
                let bytes = load(prior)?;
                ensure!(
                    &digest(&bytes) == expected,
                    "cached view changed during capture"
                );
                (bytes, status.clone())
            } else {
                let (view, status) = observe(&name, &bytes, assume_mm)?;
                cache.insert(
                    key,
                    (
                        root.join(format!("views/{name}.json")),
                        digest(&view),
                        status.clone(),
                    ),
                );
                (view, status)
            };
            if status == "failed" {
                eprintln!("preserved unreadable original {name}");
            }
            write(&root.join("sources"), &name, &bytes)?;
            write(&root.join("views"), &format!("{name}.json"), &view)?;
            manifest.files.insert(
                name,
                Record {
                    sha256: sha,
                    bytes: bytes.len(),
                    view_sha256: digest(&view),
                    status,
                },
            );
        }
        for pair in exports {
            let (from, to) = pair
                .split_once('=')
                .context("pass --export original=derivative")?;
            manifest.exports.push(manifest.bind(from, to)?);
        }
        manifest
            .exports
            .sort_by(|a, b| (&a.from, &a.to).cmp(&(&b.from, &b.to)));
        manifest.check_exports()?;
        fs::write(root.join("redwood.json"), json(&manifest)?)?;
        fs::write(root.join(".gitattributes"), ATTR)?;
        Ok(manifest)
    })
}
pub fn verify(root: &Path, replay: bool) -> Result<Snapshot> {
    ensure!(
        fs::symlink_metadata(root)?.is_dir(),
        "expected a real snapshot directory"
    );
    let manifest: Snapshot = serde_json::from_slice(&load(&root.join("redwood.json"))?)?;
    ensure!(
        manifest.schema == SCHEMA && !manifest.files.is_empty(),
        "invalid manifest"
    );
    ensure!(
        !replay || manifest.decoder == pin(),
        "replay requires the recorded decoder"
    );
    ensure!(
        load(&root.join(".gitattributes"))? == ATTR.as_bytes(),
        "changed Git attributes"
    );
    manifest.check_exports()?;
    ensure!(
        contents(&root.join("sources"))? == manifest.files.keys().cloned().collect(),
        "source inventory mismatch"
    );
    ensure!(
        contents(&root.join("views"))?
            == manifest.files.keys().map(|k| format!("{k}.json")).collect(),
        "view inventory mismatch"
    );
    let mut replayed = BTreeSet::new();
    for (name, entry) in &manifest.files {
        let bytes = load(&root.join("sources").join(name))?;
        ensure!(
            bytes.len() == entry.bytes && digest(&bytes) == entry.sha256,
            "source mismatch {name}"
        );
        let view = load(&root.join("views").join(format!("{name}.json")))?;
        ensure!(digest(&view) == entry.view_sha256, "view mismatch {name}");
        let parsed: Document = serde_json::from_slice(&view)?;
        ensure!(
            parsed.source_sha256 == entry.sha256
                && parsed.schema == "redwood.observations/1"
                && status(&parsed) == entry.status
                && parsed.format.eq_ignore_ascii_case(
                    Path::new(name)
                        .extension()
                        .and_then(|x| x.to_str())
                        .unwrap_or("")
                ),
            "view binding mismatch {name}"
        );
        if replay
            && replayed.insert((
                &entry.sha256,
                Path::new(name).extension(),
                &entry.view_sha256,
                &entry.status,
            ))
        {
            let (fresh, status) = observe(name, &bytes, manifest.assume_mm)?;
            ensure!(
                fresh == view && status == entry.status,
                "replay mismatch {name}"
            );
        }
    }
    Ok(manifest)
}

/// Write a checked successor from a verified base, preserving untouched files
/// and views. The caller supplies the transitive set of invalidated outputs.
pub(crate) fn amend(
    root: &Path,
    mut manifest: Snapshot,
    replacements: &BTreeMap<String, &[u8]>,
    affected: &BTreeSet<String>,
    out: &Path,
) -> Result<()> {
    ensure!(
        manifest.decoder == pin(),
        "check-in requires the recorded decoder"
    );
    ensure!(
        replacements
            .keys()
            .all(|name| manifest.files.contains_key(name)),
        "missing check-in source"
    );
    manifest.pending_rebuild.extend(
        affected
            .iter()
            .filter(|p| !replacements.contains_key(*p))
            .cloned(),
    );
    manifest
        .exports
        .retain(|edge| !affected.contains(&edge.from) && !affected.contains(&edge.to));
    manifest.check_exports()?;
    create_dir(out, |dir| {
        for (name, record) in &mut manifest.files {
            let view_path = format!("views/{name}.json");
            let source_path = format!("sources/{name}");
            if let Some(bytes) = replacements.get(name) {
                let (view, status) = observe(name, bytes, manifest.assume_mm)?;
                ensure!(
                    status != "failed",
                    "replacement no longer readable at {name}"
                );
                *record = Record {
                    sha256: digest(bytes),
                    bytes: bytes.len(),
                    view_sha256: digest(&view),
                    status,
                };
                write(dir, &source_path, bytes)?;
                write(dir, &view_path, &view)?;
            } else {
                for (path, sha) in [
                    (source_path, &record.sha256),
                    (view_path, &record.view_sha256),
                ] {
                    let data = load(&root.join(&path))?;
                    ensure!(
                        digest(&data) == *sha,
                        "base changed during check-in at {path}"
                    );
                    write(dir, &path, &data)?;
                }
            }
        }
        write(dir, "redwood.json", &json(&manifest)?)?;
        fs::write(dir.join(".gitattributes"), ATTR)?;
        verify(dir, false)?;
        Ok(())
    })
}

pub fn restore(root: &Path, out: &Path) -> Result<Snapshot> {
    let snapshot = verify(root, false)?;
    create_dir(out, |dir| {
        for (name, entry) in &snapshot.files {
            let bytes = load(&root.join("sources").join(name))?;
            ensure!(
                digest(&bytes) == entry.sha256,
                "source changed during restore"
            );
            write(dir, name, &bytes)?;
        }
        Ok(snapshot)
    })
}
