//! Bridge one reviewed edit to a multi-file Git snapshot. Resolve by the
//! manifest, retain path identity, and account for every affected output.
use super::*;
use crate::{dependencies, interpret, snapshot};
use std::collections::BTreeSet;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Origin {
    pub snapshot_sha256: String,
    pub project: Option<String>,
    pub source: String,
    pub master: Option<String>,
    /// Exact project-relative spellings to immutable content digests.
    pub attachments: BTreeMap<String, String>,
    /// Unexecuted scripted objects whose input or parent has changed.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub unresolved_followers: BTreeSet<String>,
}

#[derive(Debug, Serialize)]
pub struct CheckIn {
    pub schema: &'static str,
    pub snapshot_sha256: String,
    pub base_revision: String,
    pub revision: String,
    pub replacements: BTreeMap<String, Member>,
    pub pending_rebuild: BTreeSet<String>,
    pub withdrawn_exports: Vec<snapshot::Export>,
}

fn sha(key: &str) -> bool {
    key.len() == 64
        && key
            .bytes()
            .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase())
}
pub(super) fn is_blob(key: &str) -> bool {
    key.strip_prefix("blob-")
        .and_then(|s| s.strip_suffix(".bin"))
        .is_some_and(sha)
}

pub(super) fn blob(key: &str) -> String {
    format!("blob-{key}.bin")
}

impl Origin {
    pub(super) fn companions(&self) -> BTreeMap<String, String> {
        let mut map: BTreeMap<_, _> = self
            .attachments
            .iter()
            .map(|(name, sha)| (format!("source/{name}"), blob(sha)))
            .collect();
        if let Some(master) = &self.master {
            map.insert(format!("source/{master}"), MASTER.into());
        }
        map
    }
}

pub(super) fn validate(m: &Metadata, files: &Files) -> Result<()> {
    let mut expected = BTreeSet::new();
    if let Some(origin) = &m.origin {
        ensure!(
            sha(&origin.snapshot_sha256),
            "invalid source snapshot digest"
        );
        let prefix = if let Some(project) = &origin.project {
            snapshot::validate(project)?;
            format!("{project}/")
        } else {
            String::new()
        };
        let mut paths = BTreeSet::new();
        for name in std::iter::once(&origin.source)
            .chain(origin.master.iter())
            .chain(origin.attachments.keys())
        {
            snapshot::validate(name)?;
            ensure!(
                name.starts_with(&prefix) && paths.insert(name.to_lowercase()),
                "duplicate or out-of-project path {name}"
            );
        }
        ensure!(
            Path::new(&origin.source)
                .file_name()
                .and_then(|s| s.to_str())
                == Some(&m.name),
            "source path mismatch"
        );
        ensure!(
            origin.master.is_some() == files.contains_key(MASTER),
            "master binding mismatch"
        );
        if let Some(master) = &origin.master {
            let floor = origin.project.as_ref().map_or(0, |p| p.split('/').count());
            ensure!(
                dependencies::normalize(&origin.source, "../master.FCStd", floor).as_ref()
                    == Ok(master),
                "wrong linked master"
            );
        }
        for hash in origin.attachments.values() {
            ensure!(sha(hash), "invalid attachment digest");
            let name = blob(hash);
            if expected.insert(name.clone()) {
                ensure!(
                    files.get(&name).is_some_and(|b| digest(b) == *hash),
                    "missing or altered attachment {name}"
                );
            }
        }
    }
    ensure!(
        files
            .keys()
            .filter(|k| is_blob(k))
            .all(|n| expected.contains(n)),
        "unbound package attachment"
    );
    Ok(())
}

impl Design {
    pub(super) fn attach(mut self, origin: Origin, attachments: Files) -> Result<Self> {
        self.files.remove(container::MANIFEST);
        self.files.extend(attachments);
        let mut meta = self.header.design;
        let count = origin.attachments.len() + usize::from(origin.master.is_some());
        assembly::bind(&mut meta, &mut self.files, &origin)?;
        meta.origin = Some(origin);
        meta.limitations.remove("external_dependencies");
        route(
            &mut meta,
            Target::Original,
            format!(
                "Exact source and {count} linked files under their recorded snapshot paths. Only observed references are included."
            ),
        );
        Self::seal(meta, self.files)
    }

    pub(super) fn inherit(self, previous: &Self) -> Result<Self> {
        let Some(origin) = &previous.meta().origin else {
            return Ok(self);
        };
        let files = previous
            .files
            .iter()
            .filter(|(name, _)| is_blob(name))
            .map(|(name, bytes)| (name.clone(), bytes.clone()))
            .collect();
        self.attach(origin.clone(), files)
    }

    /// Re-extract links without following a single reference on disk. A
    /// hand-edited manifest cannot assert that an unrelated file is required.
    pub(super) fn replay_links(&self) -> Result<()> {
        let Some(origin) = &self.meta().origin else {
            return Ok(());
        };
        if self.is_assembly() {
            // The assembly decoder verifies the complete XLink graph from
            // the enclosed files, including reachability and exact spelling.
            self.assembly_program()?;
            return Ok(());
        }
        let mut available = origin.companions();
        available.insert(format!("source/{}", origin.source), NATIVE.into());
        let mut seen = BTreeSet::new();
        let mut pending = vec![origin.source.clone()];
        let floor = origin.project.as_ref().map_or(0, |p| p.split('/').count());
        while let Some(path) = pending.pop() {
            if !seen.insert(path.clone()) {
                continue;
            }
            let key = available
                .get(&format!("source/{path}"))
                .with_context(|| format!("missing dependency {path}"))?;
            let doc = interpret(
                Path::new(&path),
                self.get(key)?,
                self.meta().options.assume_mm,
            )?;
            for raw in doc.external_files {
                let resolved = dependencies::normalize(&path, &raw, floor)
                    .map_err(|e| anyhow::anyhow!("{e:?} external reference {raw:?} in {path}"))?;
                pending.push(resolved);
            }
        }
        ensure!(seen.len() == available.len(), "unreachable attachment");
        Ok(())
    }

    /// Select one source and all recorded transitive dependencies from one
    /// snapshot. The explicit master opts in to a linked editing contract.
    pub fn checkout(
        root: &Path,
        source: &str,
        master: Option<&str>,
        id: &str,
        project: Option<&str>,
        feature: Option<String>,
    ) -> Result<Self> {
        let tree = snapshot::verify(root, false)?;
        let report = dependencies::analyze(root, &tree, project)?;
        let paths = report.closure(source)?;
        ensure!(
            paths.is_disjoint(&tree.pending_rebuild),
            "this source or a dependency needs rebuilding"
        );
        ensure!(
            !tree
                .pending_owners
                .keys()
                .any(|path| path != source && paths.contains(path)),
            "a linked assembly has unresolved placements"
        );
        if let Some(master) = master {
            ensure!(
                report.has_exact(source, master),
                "master is not an exact direct reference"
            );
        }
        let read = |name: &str| -> Result<Vec<u8>> {
            let record = tree.files.get(name).context("unknown source path")?;
            let bytes = load(&root.join("sources").join(name))?;
            ensure!(digest(&bytes) == record.sha256, "source changed at {name}");
            Ok(bytes)
        };
        let options = Options {
            assume_mm: tree.assume_mm,
            feature,
            ..Default::default()
        };
        let name = Path::new(source)
            .file_name()
            .and_then(|v| v.to_str())
            .context("invalid source path")?;
        let primary = Self::build(
            name,
            read(source)?,
            master.map(read).transpose()?,
            id,
            options,
            None,
        )?;
        let mut files = Files::new();
        let mut origin = Origin {
            snapshot_sha256: report.manifest_sha256,
            project: report.project,
            source: source.into(),
            master: master.map(str::to_string),
            attachments: BTreeMap::new(),
            unresolved_followers: tree.pending_owners.get(source).cloned().unwrap_or_default(),
        };
        let mut total = primary.files.values().map(Vec::len).sum::<usize>();
        for name in paths {
            if name == source || Some(name.as_str()) == master {
                continue;
            }
            let record = &tree.files[&name];
            let key = blob(&record.sha256);
            if let std::collections::btree_map::Entry::Vacant(entry) = files.entry(key) {
                total = total
                    .checked_add(record.bytes)
                    .context("attachment size overflow")?;
                ensure!(total <= 1 << 30, "linked files exceed package budget");
                entry.insert(read(&name)?);
            }
            origin.attachments.insert(name, record.sha256.clone());
        }
        let design = primary.attach(origin, files)?;
        design.replay_links()?;
        Ok(design)
    }

    /// Preview by omitting out. A write carries affected dependents forward,
    /// visibly marked and with their invalid export assertions withdrawn.
    pub fn check_in(&self, root: &Path, out: Option<&Path>, allow_stale: bool) -> Result<CheckIn> {
        self.check_in_with(root, out, allow_stale, None)
    }

    pub fn check_in_with(
        &self,
        root: &Path,
        out: Option<&Path>,
        allow_stale: bool,
        host: Option<&mut NativeHost<'_>>,
    ) -> Result<CheckIn> {
        let origin = self
            .meta()
            .origin
            .as_ref()
            .context("check-in requires a snapshot checkout")?;
        let mut tree = snapshot::verify(root, false)?;
        let report = dependencies::analyze(root, &tree, None)?;
        ensure!(
            report.manifest_sha256 == origin.snapshot_sha256,
            "stale or different source snapshot"
        );
        let base = Self::checkout(
            root,
            &origin.source,
            origin.master.as_deref(),
            &self.meta().id,
            origin.project.as_deref(),
            self.meta().options.feature.clone(),
        )?;
        ensure!(base.revision() != self.revision(), "no changes to check in");
        base.verify_successor(self, host)
            .context("expected one verified edit or merge of this checkout")?;
        let mut files = BTreeMap::new();
        for (path, key) in std::iter::once((&origin.source, NATIVE))
            .chain(origin.master.iter().map(|m| (m, MASTER)))
        {
            if base.get(key)? != self.get(key)? {
                files.insert(path.clone(), self.get(key)?);
            }
        }
        let old = base
            .meta()
            .origin
            .as_ref()
            .context("missing checkout origin")?;
        ensure!(
            old.attachments.keys().eq(origin.attachments.keys()),
            "assembly dependency set changed"
        );
        for (path, hash) in &origin.attachments {
            if old.attachments[path] != *hash {
                files.insert(path.clone(), self.get(&blob(hash))?);
            }
        }
        ensure!(
            !files.is_empty(),
            "this edit only changes a projection; store its .mcad revision directly in Git"
        );
        let mut affected: BTreeSet<_> = files.keys().cloned().collect();
        let mut pending: Vec<_> = affected.iter().cloned().collect();
        while let Some(path) = pending.pop() {
            let outputs = tree
                .exports
                .iter()
                .filter(|e| e.from == path)
                .map(|e| e.to.clone());
            for n in report.dependents(&path).into_iter().chain(outputs) {
                if affected.insert(n.clone()) {
                    pending.push(n);
                }
            }
        }
        let withdrawn_exports = tree
            .exports
            .iter()
            .filter(|e| affected.contains(&e.from) || affected.contains(&e.to))
            .cloned()
            .collect();
        let mut pending_rebuild: BTreeSet<_> = affected
            .iter()
            .filter(|name| !files.contains_key(*name))
            .cloned()
            .collect();
        if !origin.unresolved_followers.is_empty() {
            pending_rebuild.insert(origin.source.clone());
            tree.pending_rebuild.insert(origin.source.clone());
            tree.pending_owners
                .insert(origin.source.clone(), origin.unresolved_followers.clone());
        }
        let result = CheckIn {
            schema: "mcad.check-in/1",
            snapshot_sha256: origin.snapshot_sha256.clone(),
            base_revision: base.revision().into(),
            revision: self.revision().into(),
            replacements: files
                .iter()
                .map(|(k, b)| {
                    (
                        k.clone(),
                        Member {
                            bytes: b.len(),
                            sha256: digest(b),
                        },
                    )
                })
                .collect(),
            pending_rebuild,
            withdrawn_exports,
        };
        if let Some(out) = out {
            ensure!(
                allow_stale
                    || (result.pending_rebuild.is_empty() && result.withdrawn_exports.is_empty()),
                "some dependents or exports would be invalidated. Preview without --out and use --allow-stale to retain them marked for review"
            );
            snapshot::amend(root, tree, &files, &affected, out)?;
        }
        Ok(result)
    }
}
