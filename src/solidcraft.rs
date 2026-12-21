//! SolidCraft dimension graph, source-preserving updates and checked OpenSCAD
//! projections. The final model cache is disposable and cannot certify an edit.
mod blend;
mod channel;
mod display;
mod enclosures;
mod expr;
mod impact;
mod integrator;
mod native;
mod package;
mod program;
mod rebuild;
mod solids;
mod stadium;
mod tools;

use crate::digest;
use anyhow::{Context, Result, ensure};
use expr::dim;
pub use native::native_edits;
use package::Package;
pub use rebuild::{RebuildReport, RebuildWarning, RebuiltBody, check_rebuild, prepare_rebuild};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Parameter {
    pub expr: String,
    pub unit: String,
    pub value: f64,
    pub writable: bool,
    pub model: bool,
    pub depends_on: Vec<String>,
    pub comment: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    pub id: u64,
    pub name: String,
    pub kind: String,
    pub suppressed: bool,
    pub parameters: Vec<String>,
    pub depends_on: Vec<u64>,
    /// Full source record for evaluating a supported operation and inspecting
    /// the residual of unsupported operations. No source code is executed.
    pub source: Value,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct BodyInfo {
    pub name: String,
    pub volume_mm3: f64,
    pub bounds_mm: [[f64; 3]; 2],
    /// Present only for bodies measured by numerical integration.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub volume_estimate: Option<VolumeEstimate>,
}

/// The convergence threshold compares two section quadratures. It does not
/// bound the geometric approximation or the error from a native measurement.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum VolumeEstimate {
    SectionQuadrature { relative_threshold: f64 },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Design {
    pub source_sha256: String,
    pub format: String,
    pub name: String,
    pub units: String,
    pub parameters: BTreeMap<String, Parameter>,
    pub features: Vec<Feature>,
    pub cache_members: Vec<String>,
    pub projected_features: usize,
    pub projected_bodies: Vec<BodyInfo>,
    pub omitted_features: Vec<u64>,
    /// Native visibility is distinct from suppression. Hidden bodies can still
    /// be active inputs to subsequent operations.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hidden_bodies: Vec<String>,
}

impl Design {
    pub fn drivers(&self) -> BTreeMap<String, (f64, String)> {
        self.parameters
            .iter()
            .filter(|(_, v)| v.writable)
            .map(|(k, v)| (k.clone(), (v.value, v.unit.clone())))
            .collect()
    }

    /// Transitive syntactic uses through parameter formulas, sketch references,
    /// topology names and feature links. This is not full kernel dependency data.
    pub fn affected(&self, key: &str) -> Result<Vec<u64>> {
        ensure!(self.parameters.contains_key(key), "unknown parameter {key}");
        let mut quantities = BTreeSet::from([key]);
        loop {
            let n = quantities.len();
            for (k, p) in &self.parameters {
                if p.depends_on
                    .iter()
                    .any(|name| quantities.contains(name.as_str()))
                {
                    quantities.insert(k.as_str());
                }
            }
            if n == quantities.len() {
                break;
            }
        }
        let mut reached = BTreeSet::new();
        let mut result = Vec::new();
        for f in &self.features {
            if f.parameters.iter().any(|p| quantities.contains(p.as_str()))
                || f.depends_on.iter().any(|v| reached.contains(v))
            {
                reached.insert(f.id);
                result.push(f.id);
            }
        }
        Ok(result)
    }
}

#[derive(Clone)]
struct DimExpr {
    value: f64,
    scad: String,
}
struct Body {
    name: String,
    scad: String,
    volume_mm3: f64,
    bounds_mm: [[f64; 3]; 2],
}
struct Geometry {
    consumed: usize,
    bodies: Vec<Body>,
}

fn geometry(design: &Design) -> Result<Geometry> {
    let mut result = unfiltered_geometry(design)?;
    // Hidden bodies must still pass the same dimensional checks. Visibility
    // filters only the final view, after each active operation has run.
    for body in &result.bodies {
        ensure!(
            body.volume_mm3.is_finite()
                && body.volume_mm3 > 0.
                && body
                    .bounds_mm
                    .iter()
                    .flatten()
                    .all(|v| expr::valid_value(*v))
                && (0..3).all(|i| body.bounds_mm[0][i] < body.bounds_mm[1][i]),
            "invalid projected body"
        );
    }
    if !design.hidden_bodies.is_empty() {
        let hidden = design.hidden_bodies.iter().collect::<BTreeSet<_>>();
        if result.consumed == design.features.len() {
            let found = result
                .bodies
                .iter()
                .filter(|b| hidden.contains(&b.name))
                .count();
            ensure!(found == hidden.len(), "unresolved hidden body");
        }
        result.bodies.retain(|b| !hidden.contains(&b.name));
    }
    Ok(result)
}

fn unfiltered_geometry(design: &Design) -> Result<Geometry> {
    if program::eligible(design) {
        return tools::lower(design);
    }
    if let Some(projection) = display::lower(design)? {
        return Ok(projection);
    }
    if let Some(projection) = solids::lower(design)? {
        return Ok(projection);
    }
    if let Some(projection) = enclosures::lower(design)? {
        return Ok(projection);
    }
    Ok(Geometry {
        consumed: 0,
        bodies: vec![],
    })
}

#[derive(Deserialize)]
struct Raw {
    format: String,
    units: String,
    name: String,
    params: Vec<RawParam>,
    features: Vec<Value>,
    visibility: Option<Visibility>,
    #[serde(default)]
    first_box_picks: Vec<u64>,
}
#[derive(Deserialize)]
struct Visibility {
    #[serde(default)]
    hidden_bodies: Vec<String>,
    #[serde(default)]
    hidden_occurrences: Vec<Value>,
}
#[derive(Deserialize)]
struct RawParam {
    name: String,
    unit: String,
    expr: String,
    model: bool,
    comment: Option<String>,
}

pub fn lift(bytes: &[u8]) -> Result<Design> {
    let package = Package::read(bytes)?;
    let raw: Raw = serde_json::from_slice(&package.document)?;
    ensure!(
        matches!(
            raw.format.as_str(),
            "solidcraft/28"
                | "solidcraft/54"
                | "solidcraft/63"
                | "solidcraft/66"
                | "solidcraft/77"
                | "solidcraft/96"
        ) && raw.units == "mm",
        "expected a supported SolidCraft design in millimetres"
    );
    ensure!(
        raw.params.len() <= 4096 && raw.features.len() <= 8192,
        "oversized SolidCraft design"
    );
    let mut parameters = BTreeMap::new();
    for p in raw.params {
        let name = p.name;
        let record = Parameter {
            expr: p.expr,
            unit: p.unit,
            model: p.model,
            comment: p.comment,
            value: 0.,
            writable: false,
            depends_on: vec![],
        };
        ensure!(
            parameters.insert(name.clone(), record).is_none(),
            "duplicate parameter {name}"
        );
    }
    expr::resolve(&mut parameters)?;
    let names = parameters.keys().cloned().collect();
    let mut ids = BTreeSet::new();
    let mut features = Vec::new();
    for feature in raw.features {
        let id = feature["id"].as_u64().context("missing feature ID")?;
        let (refs, depends_on) = impact::references(&feature, &names);
        ensure!(
            depends_on.iter().all(|v| ids.contains(v)),
            "missing or out-of-order feature reference in {id}"
        );
        ensure!(ids.insert(id), "duplicate feature ID {id}");
        features.push(Feature {
            id,
            kind: feature["type"]
                .as_str()
                .context("missing feature type")?
                .to_string(),
            name: feature["name"].as_str().unwrap_or_default().to_string(),
            suppressed: feature["suppressed"]
                .as_bool()
                .context("missing feature suppression state")?,
            parameters: refs,
            depends_on,
            source: feature,
        });
    }
    let mut hidden_bodies = Vec::new();
    if let Some(visibility) = raw.visibility {
        ensure!(
            visibility.hidden_occurrences.is_empty(),
            "unsupported occurrence visibility"
        );
        hidden_bodies = visibility.hidden_bodies;
        ensure!(
            hidden_bodies.len() <= 8192
                && hidden_bodies.iter().all(|name| !name.is_empty())
                && hidden_bodies.iter().collect::<BTreeSet<_>>().len() == hidden_bodies.len(),
            "ambiguous body visibility"
        );
    }
    let mut design = Design {
        source_sha256: digest(bytes),
        format: raw.format,
        name: raw.name,
        units: raw.units,
        parameters,
        features,
        cache_members: package.caches,
        projected_features: 0,
        projected_bodies: vec![],
        omitted_features: vec![],
        hidden_bodies,
    };
    expr::validate_counts(&design)?;
    if design.format == "solidcraft/66" || program::eligible(&design) {
        program::check_document(&package.document)?;
        program::check(&mut design)?;
        // The modern writer freezes how legacy face references select
        // fillets. Every fillet must be listed once, in timeline order.
        ensure!(
            design
                .features
                .iter()
                .filter(|f| design.format == "solidcraft/96" && f.kind == "fillet")
                .map(|f| f.id)
                .eq(raw.first_box_picks),
            "unexpected primitive selection settings"
        );
    } else if design.format == "solidcraft/96" {
        if display::eligible(&design) {
            ensure!(
                raw.first_box_picks.is_empty(),
                "unexpected display selections"
            );
        } else {
            solids::check_saved_history(&design, &raw.first_box_picks)?;
        }
    }
    let result = geometry(&design)?;
    if result.consumed == design.features.len() && solids::eligible(&design) {
        solids::link_operations(&mut design.features);
    }
    design.projected_features = result.consumed;
    design.omitted_features = design
        .features
        .iter()
        .skip(result.consumed)
        .map(|f| f.id)
        .collect();
    let volume_estimate = (program::eligible(&design) && result.consumed > 4).then_some(
        VolumeEstimate::SectionQuadrature {
            relative_threshold: integrator::RELATIVE_THRESHOLD,
        },
    );
    for body in result.bodies {
        design.projected_bodies.push(BodyInfo {
            name: body.name,
            volume_mm3: body.volume_mm3,
            bounds_mm: body.bounds_mm,
            volume_estimate: volume_estimate.clone(),
        });
    }
    Ok(design)
}

/// Values are expressed in the source parameter's declared units. A changed
/// native document requires SolidCraft to recompute the model and previews.
pub fn patch(source: &[u8], changes: &BTreeMap<String, f64>) -> Result<Vec<u8>> {
    let mut base = lift(source)?;
    let mut replacements = BTreeMap::new();
    for (name, &desired) in changes {
        let old = base
            .parameters
            .get_mut(name)
            .with_context(|| format!("unknown binding {name}"))?;
        ensure!(old.writable, "protected SolidCraft binding {name}");
        ensure!(expr::valid_value(desired), "invalid input for {name}");
        if old.value == desired {
            continue;
        }
        let text = if old.unit.is_empty() {
            desired.to_string()
        } else {
            format!("{desired} {}", old.unit)
        };
        old.expr = text.clone();
        replacements.insert(name.clone(), text);
    }
    if replacements.is_empty() {
        return Ok(source.to_owned());
    }
    expr::resolve(&mut base.parameters)?;
    expr::validate_counts(&base)?;
    let output = package::edit(source, Package::read(source)?.document, &replacements)?;
    let restored = lift(&output)?;
    ensure!(
        restored.parameters == base.parameters
            && restored.features == base.features
            && restored.hidden_bodies == base.hidden_bodies
            && restored.cache_members.is_empty()
            && restored.projected_features == base.projected_features,
        "SolidCraft read-back mismatch or stale geometry"
    );
    Ok(output)
}

/// All supported bodies are emitted as separate OpenSCAD modules. Rendering
/// them together can fuse touching boundaries. Use body_openscad for comparison.
pub fn openscad(design: &Design) -> Result<String> {
    emit(design, None)
}
pub fn body_openscad(design: &Design, index: usize) -> Result<String> {
    emit(design, Some(index))
}

/// Lower only the checked stock and pocket prefix of an enclosure. Callers
/// must surface projected_features and omitted_features with this preview.
/// The full display requires profiles outside this constructive geometry set.
pub fn enclosure_prefix(design: &Design) -> Result<Option<crate::scad_source::BoundCsg>> {
    if solids::eligible(design) || program::eligible(design) || !design.hidden_bodies.is_empty() {
        return Ok(None);
    }
    let assignments = checked_assignments(design)?;
    enclosures::csg(design, assignments)
}

fn checked_assignments(design: &Design) -> Result<Vec<(String, String)>> {
    ensure!(
        design.source_sha256.len() == 64
            && design.source_sha256.bytes().all(|v| v.is_ascii_hexdigit()),
        "invalid source digest"
    );
    let mut checked = design.parameters.clone();
    let assignments = expr::resolve(&mut checked)?;
    ensure!(
        checked == design.parameters,
        "stale SolidCraft parameter graph"
    );
    expr::validate_counts(design)?;
    if design.format == "solidcraft/66" || program::eligible(design) {
        let mut checked = design.clone();
        program::check(&mut checked)?;
        ensure!(
            checked.features == design.features,
            "stale primitive dependencies"
        );
    }
    Ok(assignments)
}

fn emit(design: &Design, selected: Option<usize>) -> Result<String> {
    let assignments = checked_assignments(design)?;
    let projection = geometry(design)?;
    ensure!(
        !projection.bodies.is_empty(),
        "no supported SolidCraft geometry, driver graph only"
    );
    ensure!(
        selected.is_none_or(|i| i < projection.bodies.len()),
        "body index out of range"
    );
    let mut out = format!(
        "// Redwood SolidCraft {} | millimetres and degrees\n",
        design.source_sha256
    );
    if !design.hidden_bodies.is_empty() {
        writeln!(
            out,
            "// {} hidden bodies excluded from view.",
            design.hidden_bodies.len()
        )?;
    }
    if projection.consumed < design.features.len() {
        writeln!(
            out,
            "// PARTIAL GEOMETRY | {} of {} operations. Later operations are omitted.",
            projection.consumed,
            design.features.len()
        )?;
    } else {
        writeln!(
            out,
            "// {} operations projected. Circular surfaces are tessellated.",
            projection.consumed
        )?;
    }
    for (name, expr) in assignments {
        writeln!(out, "rw_{name} = {expr};")?;
    }
    for (i, body) in projection.bodies.iter().enumerate() {
        if selected.is_none_or(|id| id == i) {
            writeln!(
                out,
                "module rw_body_{i}() {{\n{}\n}}\nrw_body_{i}();",
                body.scad
            )?;
        }
    }
    Ok(out)
}

/// Accept only literal assignments to authored input names in an otherwise
/// unchanged generated view. The original digest is part of the header, so
/// edits made against a different revision are refused before native output.
pub fn edits(design: &Design, scad: &str) -> Result<BTreeMap<String, f64>> {
    let expected = openscad(design)?;
    let mut rows = scad.split_inclusive('\n');
    let mut changes = BTreeMap::new();
    for before in expected.split_inclusive('\n') {
        let after = rows.next().context("truncated SolidCraft projection")?;
        if before == after {
            continue;
        }
        let (key, _) = before
            .strip_prefix("rw_")
            .and_then(|line| line.split_once(" = "))
            .context("stale source or protected operation changed")?;
        let input = design
            .parameters
            .get(key)
            .filter(|p| p.writable)
            .with_context(|| format!("protected formula {key}"))?;
        let literal = after
            .strip_prefix(&format!("rw_{key} = "))
            .and_then(|s| s.strip_suffix(";\n"))
            .context("reordered or replaced input")?;
        ensure!(
            literal.len() <= 64
                && literal
                    .bytes()
                    .all(|b| b.is_ascii_digit() || matches!(b, b'e' | b'E' | b'.' | b'+' | b'-')),
            "expected a numeric literal for {key}"
        );
        let v = literal.parse::<f64>()?;
        ensure!(expr::valid_value(v), "invalid driver {key}");
        if v != input.value {
            changes.insert(key.to_owned(), v);
        }
    }
    ensure!(
        rows.next().is_none(),
        "unexpected text after SolidCraft projection"
    );
    Ok(changes)
}

/// Return a proposed native copy. Never writes the source path or executes SCAD.
pub fn reconcile(source: &[u8], edited_scad: &str) -> Result<Vec<u8>> {
    patch(source, &edits(&lift(source)?, edited_scad)?)
}
