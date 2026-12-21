//! SOLIDWORKS file-scoped design intent. IDs refer to this source revision.
//! Read declared order and dependencies from the codec's history index. A
//! cached value or a named selection alone never makes an input writable.
mod assembly;
mod extrusion;
mod profile;
mod projection;

use crate::digest;
use anyhow::{Context, Result, anyhow, ensure};
pub use assembly::{Assembly, CandidateReview, FileIdentity, candidates};
use cadmpeg_codec_sldprt::SldprtCodec;
use cadmpeg_core::decode::DecodePolicy;
use cadmpeg_ir::{
    CadIr, Codec, DecodeOptions,
    design::{
        configuration::DesignConfiguration,
        container::Container,
        edit::{DependencyEdgeKind, DependencyNode},
        feature::Feature,
        names::NameTable,
        ops::sketch::{Planar, Sketch, SketchConstraint, SketchEntity},
        parameter::DesignParameter,
        scope::DesignScope,
    },
};
pub use extrusion::{Extrusion, ExtrusionView, project_extrusion};
pub use profile::Profile;
pub use projection::{Projection, project};
use serde::Serialize;
use std::{collections::BTreeSet, io::Cursor};

#[derive(Debug, Serialize)]
pub struct Program {
    pub schema: &'static str,
    pub source_sha256: String,
    pub identity: FileIdentity,
    pub scopes: Vec<DesignScope>,
    pub configurations: Vec<DesignConfiguration>,
    pub timeline: Vec<Step>,
    pub containers: Vec<Container>,
    pub entity_names: NameTable,
    pub features: Vec<Feature>,
    pub parameters: Vec<DesignParameter>,
    pub sketches: Vec<Sketch>,
    pub sketch_entities: Vec<SketchEntity<Planar>>,
    pub sketch_constraints: Vec<SketchConstraint<Planar>>,
    pub dependencies: Vec<Read>,
    pub assembly: Option<Assembly>,
    pub profile: Option<Profile>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub extrusion: Option<Extrusion>,
    pub limitations: Vec<String>,
}

/// Chronological position in one design scope. The native feature arena
/// itself is indexed by identity, which can be unrelated to feature order.
#[derive(Debug, Serialize)]
pub struct Step {
    pub scope: String,
    pub container: String,
    pub position: usize,
    pub feature: String,
    pub rolled_back: bool,
}

#[derive(Debug, Serialize, PartialEq, Eq)]
pub struct Read {
    pub reader: String,
    pub reads: String,
    pub via: Via,
}

#[derive(Debug, Copy, Clone, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Via {
    Feature,
    Expression,
    Override,
    Program,
    /// Read of a state that contains this feature. No explicit pick implied.
    PriorState,
}

fn id(node: &DependencyNode) -> String {
    match node {
        DependencyNode::Parameter(p) => p.to_string(),
        DependencyNode::Feature(f) => f.to_string(),
    }
}

fn history(ir: &CadIr) -> Result<(Vec<Step>, Vec<Read>)> {
    let graph = ir
        .design_dependencies()
        .context("cannot index native design relationships")?;
    let mut steps = Vec::new();
    for scope in &ir.design.scopes {
        for item in graph.scope_timeline(&scope.definition) {
            steps.push(Step {
                scope: scope.definition.to_string(),
                container: item.container.to_string(),
                position: item.ordinal,
                feature: item.feature.to_string(),
                rolled_back: item.rolled_back,
            });
        }
    }
    let nodes = ir
        .design
        .features
        .iter()
        .map(|f| DependencyNode::Feature(f.id.clone()))
        .chain(
            ir.design
                .parameters
                .iter()
                .map(|p| DependencyNode::Parameter(p.id.clone())),
        )
        .collect::<BTreeSet<_>>();
    let mut edges = Vec::new();
    for node in &nodes {
        for edge in graph.direct_edges(node) {
            ensure!(edges.len() < 100_000, "excessive native dependencies");
            ensure!(nodes.contains(&edge.to), "missing native dependency");
            edges.push(Read {
                reader: id(node),
                reads: id(&edge.to),
                via: match edge.kind {
                    DependencyEdgeKind::FeatureRef => Via::Feature,
                    DependencyEdgeKind::ExpressionRef => Via::Expression,
                    DependencyEdgeKind::StateRead => Via::PriorState,
                    DependencyEdgeKind::OverrideRef => Via::Override,
                    DependencyEdgeKind::ProgramRef => Via::Program,
                    _ => anyhow::bail!("unrecognized design dependency"),
                },
            });
        }
    }
    Ok((steps, edges))
}

/// Decode in memory. The assembly may contain absolute paths, but this
/// routine never opens or searches for the referenced documents.
pub fn lift(bytes: &[u8]) -> Result<Program> {
    let decoded = SldprtCodec
        .decode(
            &mut Cursor::new(bytes),
            &DecodeOptions {
                policy: DecodePolicy::service(),
                ..Default::default()
            },
        )
        .map_err(|e| anyhow!("{e}"))?;
    let ir = decoded.ir();
    let d = &ir.design;
    ensure!(
        d.features.len() <= 4096
            && d.parameters.len() <= 16384
            && d.sketch_entities.len() <= 100_000
            && d.sketch_constraints.len() <= 100_000
            && ir.model.occurrences.len() <= 100_000,
        "native program exceeds inspection budget"
    );
    let assembly = assembly::read(ir)?;
    ensure!(
        !d.features.is_empty() || !d.parameters.is_empty() || assembly.is_some(),
        "no authored SOLIDWORKS history or assembly structure decoded"
    );
    let (timeline, dependencies) = history(ir)?;
    let mut limitations = vec![
        "Source-scoped IDs, saved states and recovered relationships are read-only. No native rebuild, solver result or writeback was performed.".into(),
    ];
    if !d.spatial_sketches.is_empty() || !d.spreadsheets.is_empty() || !d.programs.is_empty() {
        limitations.push(
            "Spatial sketches, spreadsheets and parameter programs remain in the native file."
                .into(),
        );
    }
    if !decoded.report().losses.is_empty() {
        limitations.push(format!(
            "Decoder reported {} diagnostics. See observations for assumptions and omissions.",
            decoded.report().losses.len()
        ));
    }
    let profile = if assembly.is_some() {
        limitations.push("External paths remain unresolved. Saved poses and mate picks cannot certify movement, joint axes, limits or attachment geometry.".into());
        None
    } else {
        match profile::lift(ir) {
            Ok(p) => Some(p),
            Err(e) => {
                limitations.push(format!("No editable profile. {e:#}"));
                None
            }
        }
    };
    let extrusion = if assembly.is_none() && profile.is_none() && matches!(d.features.len(), 6 | 8)
    {
        match extrusion::lift(ir, &dependencies) {
            Ok(v) => Some(v),
            Err(e) => {
                limitations.push(format!("No editable extrusion. {e:#}"));
                None
            }
        }
    } else {
        None
    };
    let identity = FileIdentity::read(ir);
    let d = decoded.into_parts().0.design;
    Ok(Program {
        schema: "mcad.solidworks/1",
        source_sha256: digest(bytes),
        identity,
        containers: d.containers,
        entity_names: d.names,
        scopes: d.scopes,
        configurations: d.configurations,
        timeline,
        features: d.features,
        parameters: d.parameters,
        sketches: d.sketches,
        sketch_entities: d.sketch_entities,
        sketch_constraints: d.sketch_constraints,
        dependencies,
        assembly,
        profile,
        extrusion,
        limitations,
    })
}
