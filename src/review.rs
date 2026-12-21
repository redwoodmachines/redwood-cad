//! Evidence for review. Equality of summary measurements is weaker than shape equality.
use crate::{
    load,
    model::*,
    snapshot::{self, Snapshot},
};
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Component, Path},
};

#[derive(Serialize)]
pub struct Change<T> {
    pub key: String,
    pub before: Option<T>,
    pub after: Option<T>,
}
fn changes<T: PartialEq + Clone>(a: BTreeMap<String, T>, b: BTreeMap<String, T>) -> Vec<Change<T>> {
    let keys: BTreeSet<_> = a.keys().chain(b.keys()).collect();
    keys.into_iter()
        .filter(|&k| a.get(k) != b.get(k))
        .map(|k| Change {
            key: k.clone(),
            before: a.get(k).cloned(),
            after: b.get(k).cloned(),
        })
        .collect()
}

fn bindings(d: &Document) -> BTreeMap<String, String> {
    d.bindings
        .iter()
        .map(|b| {
            (
                format!("{}.{}", b.object, b.alias.as_ref().unwrap_or(&b.field)),
                b.expression.clone(),
            )
        })
        .collect()
}

/// An alias can survive a row insertion while its physical cell changes.
/// Keep the address delta separate from the expression delta. A duplicate
/// alias carries every reported address rather than an inferred pairing.
fn alias_fields(d: &Document) -> BTreeMap<String, Vec<String>> {
    let mut fields = BTreeMap::<_, Vec<_>>::new();
    for binding in &d.bindings {
        if let Some(alias) = binding.alias.as_deref().filter(|s| !s.is_empty()) {
            fields
                .entry(format!("{}.{alias}", binding.object))
                .or_default()
                .push(binding.field.clone());
        }
    }
    for addresses in fields.values_mut() {
        addresses.sort();
    }
    fields
}
#[derive(Serialize, Clone, Debug, PartialEq)]
pub struct ParameterFact {
    pub name: Option<String>,
    pub dimension: String,
    pub scalar: Option<f64>,
    pub expression: Option<String>,
}
fn parameters(d: &Document) -> BTreeMap<String, ParameterFact> {
    d.parameters
        .iter()
        .map(|p| {
            (
                p.id.clone(),
                ParameterFact {
                    name: p.name.clone(),
                    dimension: p.dimension.clone(),
                    scalar: p.scalar,
                    expression: p.expression.clone(),
                },
            )
        })
        .collect()
}

#[derive(Serialize, Clone, Debug, PartialEq)]
pub struct PlacementFact {
    pub definition: Option<String>,
    pub matrix: Option<Placement>,
    pub suppressed: Option<bool>,
    pub visible: Option<bool>,
}
fn placements(d: &Document) -> BTreeMap<String, Vec<PlacementFact>> {
    let mut all = BTreeMap::<_, Vec<_>>::new();
    let defs: BTreeMap<_, _> = d
        .definitions
        .iter()
        .map(|def| (&def.id, def.name.as_ref()))
        .collect();
    for o in &d.occurrences {
        let name = defs.get(&o.prototype).copied().flatten().cloned();
        let key = o
            .name
            .clone()
            .or_else(|| name.clone())
            .unwrap_or_else(|| o.id.clone());
        all.entry(key).or_default().push(PlacementFact {
            definition: name,
            matrix: o.local_to_parent,
            suppressed: o.suppressed,
            visible: o.visible,
        });
    }
    for group in all.values_mut() {
        group.sort_by_cached_key(|x| serde_json::to_string(x).unwrap());
    }
    all
}

#[derive(Serialize, Clone, Debug, PartialEq)]
pub struct Measures {
    pub volume_mm3: Option<f64>,
    pub area_mm2: Option<f64>,
    pub bounds_mm: Option<[Point; 2]>,
    pub centroid_mm: Option<Point>,
    pub estimate_mm3: Option<f64>,
}
fn measures(d: &Document) -> BTreeMap<String, Vec<Measures>> {
    let mut all = BTreeMap::<_, Vec<_>>::new();
    let occ: BTreeMap<_, _> = d.occurrences.iter().map(|o| (&o.id, o)).collect();
    for b in d
        .bodies
        .iter()
        .filter(|b| b.visible != Some(false) && matches!(b.kind.as_str(), "solid" | "mesh"))
    {
        let name = b
            .chain
            .iter()
            .map(|id| {
                let Some(o) = occ.get(id) else {
                    return id.clone();
                };
                o.name
                    .clone()
                    .or_else(|| {
                        d.definitions
                            .iter()
                            .find(|p| p.id == o.prototype)?
                            .name
                            .clone()
                    })
                    .unwrap_or_else(|| id.clone())
            })
            .collect::<Vec<_>>()
            .join("/");
        let key = if name.is_empty() {
            "document".to_owned()
        } else {
            name
        };
        let s = &b.shape;
        all.entry(key).or_default().push(Measures {
            volume_mm3: s.volume_mm3,
            area_mm2: s.area_mm2,
            bounds_mm: s.bounds_mm,
            centroid_mm: s.centroid_mm,
            estimate_mm3: b.edge_estimate.as_ref().and_then(|e| e.volume_mm3),
        });
    }
    for records in all.values_mut() {
        records.sort_by_cached_key(|x| serde_json::to_string(x).unwrap());
    }
    all
}
#[derive(Serialize)]
pub struct Review {
    pub before_sha256: String,
    pub after_sha256: String,
    pub bodies_observed: [usize; 2],
    pub visible_freecad_objects: [BTreeSet<String>; 2],
    pub changed_measurements: Vec<Change<Vec<Measures>>>,
    /// File-local labels, including the strings generated by STEP exporters.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub definition_labels: Vec<Change<String>>,
    pub placements_by_label: Vec<Change<Vec<PlacementFact>>>,
    pub expressions: Vec<Change<String>>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub relocated_aliases: Vec<Change<Vec<String>>>,
    pub parameters: Vec<Change<ParameterFact>>,
    pub features: Vec<Change<(String, Option<String>)>>,
    pub external_references: Vec<Change<bool>>,
    pub notes: [Vec<String>; 2],
}

pub fn diff(a: &Document, b: &Document) -> Review {
    let features = |d: &Document| {
        d.features
            .iter()
            .map(|f| (f.id.clone(), (f.operation.clone(), f.name.clone())))
            .collect()
    };
    let deps = |d: &Document| d.external_files.iter().map(|f| (f.clone(), true)).collect();
    let labels = |d: &Document| {
        d.definitions
            .iter()
            .filter_map(|p| p.name.as_ref().map(|name| (p.id.clone(), name.clone())))
            .collect()
    };
    let (x, y) = (measures(a), measures(b));
    let notes = |d: &Document| d.diagnostics.keys().cloned().collect();
    let visible = |d: &Document| {
        d.bodies
            .iter()
            .filter(|b| b.visible == Some(true))
            .filter_map(|b| {
                b.id.strip_prefix("fcstd:model:body#")?
                    .split_once(':')
                    .map(|(k, _)| k.to_owned())
            })
            .collect()
    };
    Review {
        before_sha256: a.source_sha256.clone(),
        after_sha256: b.source_sha256.clone(),
        bodies_observed: [
            x.values().map(Vec::len).sum(),
            y.values().map(Vec::len).sum(),
        ],
        visible_freecad_objects: [visible(a), visible(b)],
        changed_measurements: changes(x, y),
        definition_labels: changes(labels(a), labels(b)),
        placements_by_label: changes(placements(a), placements(b)),
        expressions: changes(bindings(a), bindings(b)),
        relocated_aliases: changes(alias_fields(a), alias_fields(b))
            .into_iter()
            .filter(|change| change.before.is_some() && change.after.is_some())
            .collect(),
        parameters: changes(parameters(a), parameters(b)),
        features: changes(features(a), features(b)),
        external_references: changes(deps(a), deps(b)),
        notes: [notes(a), notes(b)],
    }
}

/// Resolve only declared project-relative references within the captured tree.
/// Never follow absolute paths, fetch resources or search by basename.
fn resolve(owner: &str, raw: &str) -> Option<String> {
    if raw.is_empty() || raw.contains([':', '\\']) {
        return None;
    }
    let mut path = Path::new(owner).parent()?.to_owned();
    for part in Path::new(raw).components() {
        match part {
            Component::Normal(name) => path.push(name),
            Component::CurDir => {}
            Component::ParentDir if path.pop() => {}
            _ => return None,
        }
    }
    Some(path.to_str()?.to_string())
}
#[derive(Serialize)]
pub struct Impact {
    pub source: String,
    pub sha256: String,
    pub direct: BTreeSet<String>,
    pub downstream: BTreeSet<String>,
    pub unresolved_in_project: BTreeMap<String, Vec<String>>,
    pub formula_sites: BTreeMap<String, Vec<Binding>>,
}
fn view(root: &Path, name: &str) -> Result<Document> {
    Ok(serde_json::from_slice(&load(
        &root.join(format!("views/{name}.json")),
    )?)?)
}

/// Search exact alias tokens, including aliases of other cells. This is a
/// conservative reference inventory, not expression evaluation in another CAD host.
fn mentions(expression: &str, symbols: &BTreeSet<String>) -> bool {
    expression
        .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
        .any(|t| symbols.contains(t))
}
pub fn impact(root: &Path, source: &str, alias: Option<&str>) -> Result<Impact> {
    let tree = snapshot::verify(root, false)?;
    inspect_impact(root, &tree, source, alias)
}
fn inspect_impact(
    root: &Path,
    tree: &Snapshot,
    source: &str,
    alias: Option<&str>,
) -> Result<Impact> {
    let sha = tree
        .files
        .get(source)
        .context("source missing in revision")?
        .sha256
        .clone();
    let mut symbols = BTreeSet::new();
    if let Some(name) = alias {
        let sheet = view(root, source)?;
        ensure!(
            sheet
                .bindings
                .iter()
                .filter(|b| b.alias.as_deref() == Some(name))
                .count()
                == 1,
            "unknown or ambiguous alias"
        );
        symbols.insert(name.to_owned());
        loop {
            let count = symbols.len();
            for b in &sheet.bindings {
                if let Some(k) = &b.alias
                    && mentions(&b.expression, &symbols)
                {
                    symbols.insert(k.clone());
                }
            }
            if symbols.len() == count {
                break;
            }
        }
    }
    let mut incoming = BTreeMap::<String, BTreeSet<String>>::new();
    let mut unresolved = BTreeMap::<String, Vec<String>>::new();
    let mut sites = BTreeMap::new();
    for file in tree.files.keys() {
        let doc = view(root, file)?;
        for f in &doc.external_files {
            if let Some(dep) = resolve(file, f).filter(|k| tree.files.contains_key(k)) {
                if dep == source && alias.is_some() {
                    let uses: Vec<_> = doc
                        .bindings
                        .iter()
                        .filter(|b| mentions(&b.expression, &symbols))
                        .cloned()
                        .collect();
                    if !uses.is_empty() {
                        sites.insert(file.clone(), uses);
                    }
                }
                incoming.entry(dep).or_default().insert(file.clone());
            } else {
                unresolved.entry(file.clone()).or_default().push(f.clone());
            }
        }
    }
    let direct = incoming.get(source).cloned().unwrap_or_default();
    let mut downstream = direct.clone();
    let mut pending: Vec<_> = direct.iter().cloned().collect();
    while let Some(current) = pending.pop() {
        for user in incoming.get(&current).into_iter().flatten() {
            if user != source && downstream.insert(user.clone()) {
                pending.push(user.clone());
            }
        }
    }
    Ok(Impact {
        source: source.into(),
        sha256: sha,
        direct,
        downstream,
        unresolved_in_project: unresolved,
        formula_sites: sites,
    })
}

#[derive(Serialize)]
pub struct ExportAudit {
    pub from: String,
    pub to: String,
    pub volumes_mm3: [Option<f64>; 2],
    pub delta_mm3: Option<f64>,
    pub tolerance_mm3: Option<f64>,
    pub decision: &'static str,
}

/// A screening test on an explicitly declared pair. Passing proves only that
/// the recorded volumes agree to the stated tolerance.
pub fn audit(root: &Path) -> Result<Vec<ExportAudit>> {
    let s = snapshot::verify(root, false)?;
    s.exports
        .iter()
        .map(|e| {
            let a = view(root, &e.from)?;
            let b = view(root, &e.to)?;
            let evidence = |d: &Document| {
                let body = d.single_part()?;
                let shape = body.edge_estimate.as_ref().unwrap_or(&body.shape);
                Some((
                    shape.volume_mm3?,
                    body.kind == "mesh",
                    body.edge_estimate.is_some(),
                ))
            };
            let x = evidence(&a);
            let y = evidence(&b);
            let mut record = ExportAudit {
                from: e.from.clone(),
                to: e.to.clone(),
                volumes_mm3: [x.map(|m| m.0), y.map(|m| m.0)],
                delta_mm3: None,
                tolerance_mm3: None,
                decision: "insufficient_evidence",
            };
            if let Some(((l, mesh_a, alt_a), (r, mesh_b, alt_b))) = x.zip(y) {
                let tolerance = 0.01_f64
                    .max(l.abs().max(r.abs()) * if mesh_a || mesh_b { 0.02 } else { 0.00001 });
                record.delta_mm3 = Some(r - l);
                record.tolerance_mm3 = Some(tolerance);
                record.decision = if (r - l).abs() > tolerance {
                    "volume_disagreement"
                } else if alt_a || alt_b {
                    "review_edge_estimate"
                } else {
                    "within_volume_tolerance"
                };
            }
            Ok(record)
        })
        .collect()
}
