//! Resolve observed native links against exact Git manifest names. Reference
//! strings never become host filesystem requests. Every returned name is
//! relative to the snapshot root, including when a project boundary is set.
//!
//! A complete set covers the links recorded by the readers. It does not prove
//! that an application can rebuild an assembly or that a cache is current.
use crate::{
    digest, json, load,
    snapshot::{self, Snapshot},
};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Exact,
    CaseOnly,
    Ambiguous,
    Missing,
    Absolute,
    Escaping,
    Invalid,
}

#[derive(Debug, Serialize)]
pub struct Reference {
    pub owner: String,
    pub raw: String,
    pub status: Status,
    /// Lexical destination inside the project, even for a missing file.
    pub normalized: Option<String>,
    /// Only exact matches bind a file and its digest.
    pub resolved: Option<String>,
    pub target_sha256: Option<String>,
    /// Case-folded names are review candidates. They confer no binding.
    pub candidates: Vec<String>,
}

type Graph = BTreeMap<String, BTreeSet<String>>;

#[derive(Debug, Serialize)]
pub struct Report {
    pub schema: &'static str,
    /// Digest of the canonical snapshot manifest, independent of location.
    pub manifest_sha256: String,
    pub project: Option<String>,
    pub files: usize,
    pub referencing_files: usize,
    pub directly_resolved_files: usize,
    pub fully_resolved_files: usize,
    pub counts: BTreeMap<Status, usize>,
    pub references: Vec<Reference>,
    /// Opaque, failed or source-only views cannot establish link completeness.
    pub unavailable: BTreeSet<String>,
    /// Referencing files with unresolved links or unavailable views anywhere
    /// in the observed chain. This includes a parent of a broken assembly.
    pub incomplete: BTreeSet<String>,
    #[serde(skip)]
    members: BTreeSet<String>,
    #[serde(skip)]
    exact: Graph,
    #[serde(skip)]
    incoming: Graph,
}

/// Iterative traversal handles cycles without following links recursively.
fn reachable(edges: &Graph, mut seen: BTreeSet<String>) -> BTreeSet<String> {
    let mut pending: Vec<_> = seen.iter().cloned().collect();
    while let Some(item) = pending.pop() {
        for name in edges.get(&item).into_iter().flatten() {
            if seen.insert(name.clone()) {
                pending.push(name.clone());
            }
        }
    }
    seen
}

impl Report {
    /// A direct, case-sensitive reference from owner to target.
    pub fn has_exact(&self, owner: &str, target: &str) -> bool {
        self.exact
            .get(owner)
            .is_some_and(|names| names.contains(target))
    }

    /// Every observed link reachable from this file is exact and all those
    /// files, including the starting file, have readable views in this project.
    pub fn closed(&self, file: &str) -> bool {
        self.members.contains(file)
            && !self.unavailable.contains(file)
            && !self.incomplete.contains(file)
    }

    /// Exact transitive file inventory including the selected file. Refuse to
    /// assemble a partial tree or silently repair a dependency's spelling.
    pub fn closure(&self, file: &str) -> Result<BTreeSet<String>> {
        ensure!(
            self.closed(file),
            "missing or incomplete dependency chain at {file}"
        );
        Ok(reachable(&self.exact, BTreeSet::from([file.to_owned()])))
    }

    /// All possible consumers of an existing file, excluding itself. Include
    /// case-only and ambiguous candidates for conservative impact analysis.
    pub fn dependents(&self, file: &str) -> BTreeSet<String> {
        let mut result = reachable(&self.incoming, BTreeSet::from([file.to_owned()]));
        result.remove(file);
        result
    }
}

pub(crate) fn normalize(owner: &str, raw: &str, floor: usize) -> Result<String, Status> {
    let bytes = raw.as_bytes();
    if raw.starts_with(['/', '\\'])
        || (bytes.len() >= 3
            && bytes[0].is_ascii_alphabetic()
            && bytes[1] == b':'
            && matches!(bytes[2], b'/' | b'\\'))
        || raw.contains("://")
    {
        return Err(Status::Absolute);
    }
    if raw.trim().is_empty() || raw.contains(':') || raw.chars().any(char::is_control) {
        return Err(Status::Invalid);
    }
    // Split explicitly so the same link cannot change meaning on another OS.
    // Report Windows traversal past the project boundary as escaping as well.
    let mut parts: Vec<_> = owner.split('/').collect();
    parts.pop();
    for token in raw.split(['/', '\\']) {
        match token {
            "." => {}
            ".." if parts.len() > floor => {
                parts.pop();
            }
            ".." => return Err(Status::Escaping),
            "" => return Err(Status::Invalid),
            part => parts.push(part),
        }
    }
    if raw.contains('\\')
        || matches!(raw.rsplit('/').next(), Some("." | ".."))
        || parts.len() <= floor
    {
        return Err(Status::Invalid);
    }
    let name = parts.join("/");
    snapshot::validate(&name).map_err(|_| Status::Invalid)?;
    Ok(name)
}

/// Check the snapshot's recorded hashes before inspecting its references.
/// Use a directory such as "lmn-before" to bound resolution to that project.
pub fn inspect(root: &Path, project: Option<&str>) -> Result<Report> {
    analyze(root, &snapshot::verify(root, false)?, project)
}

/// Inspect a previously verified snapshot. Only recorded view paths are read.
/// The optional prefix must select a directory by whole path components.
pub fn analyze(root: &Path, snapshot: &Snapshot, project: Option<&str>) -> Result<Report> {
    let project = project.map(|p| p.strip_suffix('/').unwrap_or(p));
    if let Some(name) = project {
        snapshot::validate(name)?;
    }
    let prefix = project.map(|p| format!("{p}/")).unwrap_or_default();
    let floor = project.map_or(0, |p| p.split('/').count());
    let members: BTreeSet<_> = snapshot
        .files
        .keys()
        .filter(|p| p.starts_with(&prefix))
        .cloned()
        .collect();
    ensure!(!members.is_empty(), "no files in the selected project");
    let mut folded = BTreeMap::<String, Vec<String>>::new();
    for name in &members {
        snapshot::validate(name)?;
        folded
            .entry(name.to_lowercase())
            .or_default()
            .push(name.clone());
    }

    let mut exact = Graph::new();
    let mut incoming = Graph::new();
    let mut owners = BTreeSet::new();
    let mut unresolved = BTreeSet::new();
    let mut unavailable = BTreeSet::new();
    let mut references = Vec::new();
    let mut counts = BTreeMap::new();
    for owner in &members {
        // Body measurements and native metadata are irrelevant to a path lookup.
        #[derive(Deserialize)]
        struct View {
            source_sha256: String,
            external_files: Vec<String>,
        }
        let record = &snapshot.files[owner];
        let bytes = load(&root.join("views").join(format!("{owner}.json")))?;
        ensure!(
            digest(&bytes) == record.view_sha256,
            "view changed at {owner}"
        );
        let mut view: View =
            serde_json::from_slice(&bytes).with_context(|| format!("reading {owner}"))?;
        ensure!(
            view.source_sha256 == record.sha256,
            "view source mismatch at {owner}"
        );
        if matches!(record.status.as_str(), "opaque" | "failed" | "source_only") {
            unavailable.insert(owner.clone());
        }
        view.external_files.sort();
        for raw in view.external_files {
            owners.insert(owner.clone());
            let mut link = Reference {
                owner: owner.clone(),
                raw,
                status: Status::Missing,
                normalized: None,
                resolved: None,
                target_sha256: None,
                candidates: vec![],
            };
            match normalize(owner, &link.raw, floor) {
                Err(status) => link.status = status,
                Ok(name) => {
                    if members.contains(&name) {
                        link.status = Status::Exact;
                        link.resolved = Some(name.clone());
                        link.target_sha256 = Some(snapshot.files[&name].sha256.clone());
                        exact.entry(owner.clone()).or_default().insert(name.clone());
                    } else if let Some(matches) = folded.get(&name.to_lowercase()) {
                        link.status = if matches.len() == 1 {
                            Status::CaseOnly
                        } else {
                            Status::Ambiguous
                        };
                        link.candidates.clone_from(matches);
                    }
                    link.normalized = Some(name);
                }
            }
            if link.status != Status::Exact {
                unresolved.insert(owner.clone());
            }
            for target in link.resolved.iter().chain(&link.candidates) {
                incoming
                    .entry(target.clone())
                    .or_default()
                    .insert(owner.clone());
            }
            *counts.entry(link.status).or_default() += 1;
            references.push(link);
        }
    }
    let directly_resolved_files = owners.len() - unresolved.len();
    unresolved.extend(unavailable.iter().cloned());
    let mut incomplete = reachable(&incoming, unresolved);
    incomplete.retain(|file| owners.contains(file));
    Ok(Report {
        schema: "redwood.dependencies/1",
        manifest_sha256: digest(&json(snapshot)?),
        project: project.map(str::to_owned),
        files: members.len(),
        referencing_files: owners.len(),
        directly_resolved_files,
        fully_resolved_files: owners.len() - incomplete.len(),
        counts,
        references,
        unavailable,
        incomplete,
        members,
        exact,
        incoming,
    })
}
