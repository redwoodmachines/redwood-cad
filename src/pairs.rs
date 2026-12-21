//! Cross-check the entire pool in both directions. The keys in the two pools
//! are independent. Neither path similarity nor row order enters the decision.
use crate::{
    digest,
    landmarks::{MeshVertices, Placed, StepVertices, Support},
    load,
    model::Document,
    recognition::{Candidate, Evidence, ReverseIndex},
    snapshot::verify,
};
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

type Pool = BTreeMap<String, Evidence>;

#[derive(Debug, Serialize, Clone)]
pub struct Anchor {
    pub target: String,
    #[serde(flatten)]
    pub support: Support,
    pub strongest_sources: Vec<String>,
}

#[derive(Default)]
pub struct FrameIndex {
    counts: BTreeMap<String, usize>,
    forward: BTreeMap<String, Vec<Anchor>>,
    reverse: BTreeMap<String, Vec<String>>,
}

pub struct SourceFile {
    path: PathBuf,
    sha256: String,
    placed: Option<Placed>,
}
impl SourceFile {
    pub fn new(path: PathBuf, doc: &Document) -> Self {
        let placed = (|| {
            let [body] = doc.bodies.as_slice() else {
                return None;
            };
            if body.kind != "solid" || body.visible == Some(false) {
                return None;
            }
            let mut to_root = Vec::new();
            for key in body.chain.iter().rev() {
                let link = doc.occurrences.iter().find(|o| &o.id == key)?;
                if link.suppressed == Some(true) {
                    return None;
                }
                to_root.push(link.local_to_parent?);
            }
            Some(Placed {
                bounds: body.shape.vertex_bounds_mm?,
                to_root,
            })
        })();
        Self {
            path,
            sha256: doc.source_sha256.clone(),
            placed,
        }
    }
}
pub type Paths = BTreeMap<String, SourceFile>;

impl FrameIndex {
    /// Evaluate one mesh at a time and retain only the votes. The caller has
    /// declared millimeters for STL. STEP scale comes from its unit context.
    pub fn build(sources: &Paths, targets: &Paths, surface: bool) -> Result<Self> {
        let raw = |file: &SourceFile| -> Result<Vec<u8>> {
            let bytes = load(&file.path)?;
            ensure!(
                digest(&bytes) == file.sha256,
                "source changed during comparison"
            );
            Ok(bytes)
        };
        let mut index = Self::default();
        let mut steps = BTreeMap::new();
        for (name, path) in sources {
            if let Some(step) = StepVertices::read(&raw(path)?, path.placed.as_ref(), surface) {
                index.counts.insert(name.clone(), step.len());
                steps.insert(name, step);
            }
        }
        for (target, path) in targets {
            let Some(mesh) = MeshVertices::read(&raw(path)?, surface) else {
                continue;
            };
            let mut hits = vec![];
            for (source, step) in &steps {
                if let Some(support) = step.compare(&mesh) {
                    hits.push((*source, step, support));
                }
            }
            // The extra vertices of a drilled design may project onto an
            // undrilled face. Prefer direct vertex evidence whenever present.
            let direct = hits.iter().any(|(_, _, s)| s.on_surface == 0);
            let strongest: Vec<String> = hits
                .iter()
                .filter(|(_, s, v)| {
                    (!direct || v.on_surface == 0)
                        && !hits.iter().any(|(_, other, w)| {
                            (!direct || w.on_surface == 0) && s.strict_subset_of(other)
                        })
                })
                .map(|(name, _, _)| (*name).clone())
                .collect();
            if !strongest.is_empty() {
                index.reverse.insert(target.clone(), strongest.clone());
                for (name, _, support) in hits {
                    index.forward.entry(name.clone()).or_default().push(Anchor {
                        target: target.clone(),
                        support,
                        strongest_sources: strongest.clone(),
                    });
                }
            }
        }
        Ok(index)
    }
}

/// A pair remains a proposal, even if both independent tests agree.
#[derive(Serialize)]
pub struct Decision {
    pub state: &'static str,
    pub proposal: Option<String>,
    pub mutually_unique_measurements: Option<String>,
    pub vertex_count: Option<usize>,
    pub coincident_sets: Vec<Anchor>,
    pub measured_candidates: Vec<Candidate>,
    pub reverse_candidates: BTreeMap<String, Vec<String>>,
}

pub struct Index {
    sources: Pool,
    targets: Pool,
    reverse: ReverseIndex,
    frame: FrameIndex,
}

impl Index {
    pub fn new(sources: Pool, targets: Pool, frame: FrameIndex) -> Self {
        let reverse = ReverseIndex::new(&sources, &targets);
        Self {
            sources,
            targets,
            reverse,
            frame,
        }
    }
    /// Removing a target does not affect any other target's reverse query.
    pub fn decide(&self, key: &str, exclude: Option<&str>) -> Result<Decision> {
        let source = self.sources.get(key).context("unknown source")?;
        let measured = source.suggest_except(&self.targets, exclude);
        let mutual = self
            .reverse
            .reciprocal(key, &measured)
            .then(|| measured[0].key.clone());
        let complete: Vec<_> = self
            .frame
            .forward
            .get(key)
            .into_iter()
            .flatten()
            .filter(|a| Some(a.target.as_str()) != exclude)
            .cloned()
            .collect();
        let mut choices: Vec<_> = complete
            .iter()
            .filter(|a| a.strongest_sources.iter().any(|s| s == key))
            .collect();
        if choices.iter().any(|a| a.support.on_surface == 0) {
            choices.retain(|a| a.support.on_surface == 0);
        }
        // A clearance smaller than the allowed mesh deviation can disappear.
        // Projected points must not break a tie between measured variants.
        let coordinate = match choices.as_slice() {
            [one]
                if one.support.on_surface > 0
                    && (measured.len() > 1
                        || self
                            .reverse
                            .alternatives(&one.target)
                            .iter()
                            .any(|&s| s != key)) =>
            {
                None
            }
            [one] if one.strongest_sources.len() == 1 => Some(one.target.clone()),
            _ => None,
        };
        let veto = mutual.as_ref().is_some_and(|target| {
            let source_conflict =
                !choices.is_empty() && !choices.iter().any(|a| a.target == *target);
            let target_conflict = self
                .frame
                .reverse
                .get(target)
                .is_some_and(|q| !q.iter().any(|s| s == key));
            source_conflict || target_conflict
        });
        let (state, proposal) = if veto {
            ("conflicting_evidence", None)
        } else if let Some(ref name) = coordinate {
            if mutual.is_some() {
                ("review_both", coordinate)
            } else if !measured.is_empty() && !measured.iter().any(|c| c.key == *name) {
                ("conflicting_evidence", None)
            } else {
                ("review_vertices", coordinate)
            }
        } else if mutual.is_some() {
            ("review_measures", mutual.clone())
        } else if !measured.is_empty() || !choices.is_empty() {
            ("ambiguous_or_one_way", None)
        } else if !source.has_measurements() && !self.frame.counts.contains_key(key) {
            ("insufficient_evidence", None)
        } else {
            ("no_candidate", None)
        };
        let reverse_candidates = measured
            .iter()
            .map(|m| {
                (
                    m.key.clone(),
                    self.reverse
                        .alternatives(&m.key)
                        .into_iter()
                        .map(str::to_owned)
                        .collect(),
                )
            })
            .collect();
        Ok(Decision {
            state,
            proposal,
            mutually_unique_measurements: mutual,
            vertex_count: self.frame.counts.get(key).copied(),
            coincident_sets: complete,
            measured_candidates: measured,
            reverse_candidates,
        })
    }
}

#[derive(Serialize)]
pub struct Report {
    pub source_format: String,
    pub destination_format: String,
    pub same_frame: bool,
    pub sources: usize,
    pub destinations: usize,
    pub proposals: usize,
    /// Identical bytes can play different roles at distinct paths.
    pub identical_content: BTreeMap<String, Vec<String>>,
    pub decisions: BTreeMap<String, Decision>,
}

pub fn compare(
    tree: &Path,
    prefix: Option<&str>,
    from: &str,
    to: &str,
    same_frame: bool,
) -> Result<Report> {
    let snapshot = verify(tree, false)?;
    let standard = |s: &str| match s.to_ascii_lowercase().as_str() {
        "stp" => "step".to_owned(),
        s => s.to_owned(),
    };
    let (from, to) = (standard(from), standard(to));
    ensure!(from != to, "choose two distinct formats");
    ensure!(
        !(from == "stl" || to == "stl") || snapshot.assume_mm,
        "STL comparisons require a snapshot made with --assume-mm"
    );
    ensure!(
        !same_frame || (from == "step" && to == "stl"),
        "--same-frame covers STEP to STL"
    );
    let read = |format: &str| -> Result<(Pool, Paths)> {
        let mut pool = Pool::new();
        let mut paths = Paths::new();
        for (key, file) in &snapshot.files {
            if prefix.is_some_and(|dir| !Path::new(key).starts_with(dir)) {
                continue;
            }
            let ext = Path::new(key)
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("");
            if standard(ext) != format
                || matches!(file.status.as_str(), "failed" | "opaque" | "source_only")
            {
                continue;
            }
            let doc: Document =
                serde_json::from_slice(&load(&tree.join(format!("views/{key}.json")))?)?;
            pool.insert(key.clone(), Evidence::of(&doc));
            paths.insert(
                key.clone(),
                SourceFile::new(tree.join("sources").join(key), &doc),
            );
        }
        ensure!(!pool.is_empty(), "no readable {format} files in selection");
        Ok((pool, paths))
    };
    let (source_pool, queries) = read(&from)?;
    let (target_pool, candidates) = read(&to)?;
    let frame = if same_frame {
        FrameIndex::build(&queries, &candidates, true)?
    } else {
        FrameIndex::default()
    };
    let index = Index::new(source_pool, target_pool, frame);
    let mut decisions = BTreeMap::new();
    for key in queries.keys() {
        decisions.insert(key.clone(), index.decide(key, None)?);
    }
    let mut identical_content = BTreeMap::<String, Vec<String>>::new();
    for (name, file) in queries.iter().chain(&candidates) {
        identical_content
            .entry(file.sha256.clone())
            .or_default()
            .push(name.clone());
    }
    identical_content.retain(|_, paths| paths.len() > 1);
    Ok(Report {
        identical_content,
        source_format: from,
        destination_format: to,
        same_frame,
        sources: queries.len(),
        destinations: candidates.len(),
        proposals: decisions.values().filter(|d| d.proposal.is_some()).count(),
        decisions,
    })
}
