//! Preserve saved occurrence poses and mate selectors separately. A saved
//! pose is never a proof of an attachment, a joint axis or a degree of freedom.
use super::Program;
use anyhow::{Context, Result, ensure};
use cadmpeg_ir::{
    CadIr,
    attributes::{AttributeTarget, AttributeValue},
    design::{
        feature::FeatureOperation,
        ops::shared::JointConnector,
        selection::{PickContext, Picks, StepRef},
    },
    products::{ExternalDocument, Occurrence, ProductDefinition, Storage},
};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Serialize)]
pub struct FileIdentity {
    pub folder: Option<String>,
    pub file_name: Option<String>,
    pub file_title: Option<String>,
    pub configuration: Option<String>,
    pub bom_part_number: Option<String>,
}

impl FileIdentity {
    pub(super) fn read(ir: &CadIr) -> Self {
        // Alternate spellings may be present together. Never pick the
        // first of inconsistent cached properties.
        let property = |key: &str| -> Option<String> {
            let alias = format!("{key}({})", key.strip_prefix("SW-")?);
            let mut values = BTreeSet::new();
            for a in &ir.model.attributes {
                if a.target.path.is_some()
                    || a.target.state.is_some()
                    || a.target.entity != AttributeTarget::Document
                    || (a.name != key && a.name != alias)
                {
                    continue;
                }
                let [Some(AttributeValue::String(value))] = a.values.as_slice() else {
                    return None;
                };
                if value.trim().is_empty() || value.chars().any(char::is_control) {
                    return None;
                }
                values.insert(value);
            }
            (values.len() == 1).then(|| values.into_iter().next().unwrap().to_owned())
        };
        Self {
            folder: property("SW-Folder Name"),
            file_name: property("SW-File Name"),
            file_title: property("SW-File Title"),
            configuration: property("SW-Configuration Name"),
            bom_part_number: property("SW-BOM Part Number"),
        }
    }
}

#[derive(Debug, Serialize)]
pub struct Assembly {
    pub definitions: Vec<ProductDefinition>,
    pub occurrences: Vec<Occurrence>,
    pub mates: Vec<Mate>,
}

#[derive(Debug, Serialize)]
pub struct Mate {
    pub feature: String,
    pub name: Option<String>,
    pub kind: String,
    pub connectors: [Connector; 2],
}

/// Occurrence keys and B-rep entities have different evidence. The selection
/// itself, including any opaque names, remains in the native feature record.
#[derive(Debug, Serialize)]
pub struct Connector {
    pub occurrence_paths: Vec<Vec<String>>,
    pub named_picks: usize,
    pub picks_with_resolved_entities: usize,
}

fn connector(c: &JointConnector, known: &BTreeSet<String>) -> Result<Connector> {
    let mut result = Connector {
        occurrence_paths: Vec::new(),
        named_picks: 0,
        picks_with_resolved_entities: 0,
    };
    let JointConnector::Entity(selection) = c else {
        return Ok(result);
    };
    let Picks::Named(picks) = &selection.picks else {
        return Ok(result);
    };
    for pick in picks.as_slice() {
        result.named_picks += 1;
        if pick
            .resolved
            .as_ref()
            .is_some_and(|entities| !entities.is_empty())
        {
            result.picks_with_resolved_entities += 1;
        }
        let Some(PickContext::Occurrence(path)) = &pick.context else {
            continue;
        };
        let mut ids = Vec::new();
        for step in &path.0 {
            let StepRef::Occurrence(id) = &step.occurrence else {
                ids.clear();
                break;
            };
            let key = id.to_string();
            ensure!(known.contains(&key), "mate addresses an unknown occurrence");
            ids.push(key);
        }
        if !ids.is_empty() {
            result.occurrence_paths.push(ids);
        }
    }
    Ok(result)
}

pub(super) fn read(ir: &CadIr) -> Result<Option<Assembly>> {
    let mut owners = BTreeMap::new();
    let mut definitions = BTreeSet::new();
    for definition in &ir.model.product_definitions {
        ensure!(
            definitions.insert(&definition.id),
            "duplicate product definition"
        );
        for occ in &definition.occurrences {
            ensure!(
                owners.insert(occ, &definition.id).is_none(),
                "occurrence has multiple parents"
            );
        }
    }
    let mut known = BTreeSet::new();
    for o in &ir.model.occurrences {
        ensure!(
            owners.contains_key(&o.id)
                && definitions.contains(&o.prototype)
                && known.insert(o.id.to_string()),
            "unbound or duplicate occurrence"
        );
    }
    ensure!(
        known.len() == owners.len(),
        "product lists an unknown occurrence"
    );
    let mut mates = Vec::new();
    for f in &ir.design.features {
        let FeatureOperation::Joint(j) = &f.definition.operation else {
            continue;
        };
        let summary = serde_json::to_value(&j.kind)?;
        mates.push(Mate {
            feature: f.id.to_string(),
            name: f.name.clone(),
            kind: summary["kind"]
                .as_str()
                .context("missing joint kind")?
                .into(),
            connectors: [
                connector(&j.connectors[0], &known)?,
                connector(&j.connectors[1], &known)?,
            ],
        });
    }
    if known.is_empty() && mates.is_empty() {
        return Ok(None);
    }
    Ok(Some(Assembly {
        definitions: ir.model.product_definitions.to_vec(),
        occurrences: ir.model.occurrences.to_vec(),
        mates,
    }))
}

#[derive(Debug, Serialize)]
pub struct CandidateReview {
    pub assembly_sha256: String,
    pub parts: Vec<String>,
    pub external: Vec<ExternalReview>,
    pub unreferenced_input_indices: Vec<usize>,
    pub limitation: &'static str,
}

#[derive(Debug, Serialize)]
pub struct ExternalReview {
    pub definition: String,
    pub occurrences: Vec<String>,
    /// Indices into the caller-supplied list. An empty list records that
    /// identity was unavailable or did not match. Keep all alternatives.
    pub matching_input_indices: Vec<usize>,
}

// Compare the stored strings only. No basename fallback, case folding of
// native names, path canonicalization or filesystem access.
fn matches(link: &ExternalDocument, part: &Program) -> Option<()> {
    if link.document_id.is_some() || link.version.is_some() || link.stamp.is_some() {
        return None;
    }
    let path = link.path.as_ref()?.to_string();
    let config = link.object.as_ref()?.to_string();
    let (base, ext) = path.rsplit_once('.')?;
    let identity = &part.identity;
    let name = identity.file_name.as_deref()?;
    let folder = identity.folder.as_deref()?;
    if !ext.eq_ignore_ascii_case("sldprt")
        || name.contains(['/', '\\'])
        || !folder.ends_with(['/', '\\'])
        || base.strip_prefix(folder) != Some(name)
        || identity.configuration.as_ref() != Some(&config)
    {
        return None;
    }
    let [scope] = part.scopes.as_slice() else {
        return None;
    };
    let active = scope.active_configuration.as_ref()?;
    let mut configs = part
        .configurations
        .iter()
        .filter(|c| c.id == *active && c.scope == scope.definition);
    let label = configs.next()?.name.as_ref()?;
    (configs.next().is_none() && label.to_string() == config).then_some(())
}

/// Compare explicit inputs against stored file metadata only. Results are
/// proposals for review. This never promotes a match to a resolved dependency.
pub fn candidates(root: &Program, parts: &[Program]) -> Result<CandidateReview> {
    let graph = root.assembly.as_ref().context("expected an assembly")?;
    ensure!(
        parts.iter().all(|p| p.assembly.is_none()),
        "only individual parts are candidates"
    );
    ensure!(
        parts.len().saturating_mul(graph.definitions.len()) <= 100_000,
        "candidate budget exceeded"
    );
    let mut used = BTreeSet::new();
    let mut external = Vec::new();
    for d in &graph.definitions {
        let Storage::External(link) = &d.storage else {
            continue;
        };
        let matching_input_indices: Vec<usize> = parts
            .iter()
            .enumerate()
            .filter_map(|(i, p)| matches(link, p).map(|()| i))
            .collect();
        used.extend(matching_input_indices.iter().copied());
        external.push(ExternalReview {
            definition: d.id.to_string(),
            occurrences: graph
                .occurrences
                .iter()
                .filter(|o| o.prototype == d.id)
                .map(|o| o.id.to_string())
                .collect(),
            matching_input_indices,
        });
    }
    Ok(CandidateReview {
        assembly_sha256: root.source_sha256.clone(),
        parts: parts.iter().map(|p| p.source_sha256.clone()).collect(),
        external,
        unreferenced_input_indices: (0..parts.len())
            .filter(|index| !used.contains(index))
            .collect(),
        limitation: "A match compares saved folder, name and active configuration only. It does not prove the referenced revision, fit or mate geometry.",
    })
}
