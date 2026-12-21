//! FreeCAD archives may carry BREP caches from every construction stage.
//! Select the displayed solid state before writing a manufacturing view.
//! STEP visibility alone leaves the other shape records in the receiving tool.

use anyhow::{Context, Result, ensure};
use cadmpeg_ir::{
    CadIr, Storage,
    report::{
        Severity,
        check::{Check, Finding, RuleName},
    },
    repro::{CutOptions, selection},
    topology::BodyKind,
};
use std::collections::{BTreeMap, BTreeSet};

/// Project a geometry-depth FreeCAD decode. Keep nested instance transforms.
/// A linked assembly with missing external solids must be resolved first.
pub(super) fn project(mut ir: CadIr) -> Result<(CadIr, usize)> {
    ensure!(
        ir.source.as_ref().is_some_and(|m| m.format() == "fcstd"),
        "expected FreeCAD geometry"
    );
    let normalized = expose_analytic_bounds(&mut ir);
    let mut bodies = BTreeSet::new();
    let mut definitions = BTreeSet::new();
    let mut instances = BTreeSet::new();
    let by_id: BTreeMap<_, _> = ir
        .model
        .product_definitions
        .iter()
        .map(|p| (&p.id, p))
        .collect();
    let edges: BTreeMap<_, _> = ir.model.occurrences.iter().map(|o| (&o.id, o)).collect();
    // Identify roots *before* pruning. The prototype of an invisible link
    // must not become a new unplaced root after we remove that link.
    let children: BTreeSet<_> = edges.values().map(|o| &o.prototype).collect();
    let mut stack: Vec<_> = by_id
        .keys()
        .copied()
        .filter(|id| !children.contains(id))
        .collect();
    while let Some(id) = stack.pop() {
        let p = by_id.get(id).context("unknown definition")?;
        if p.active == Some(false) || !definitions.insert(id) {
            continue;
        }
        ensure!(
            !matches!(p.storage, Storage::External(_)),
            "unresolved external FreeCAD definition {id}"
        );
        ensure!(
            p.unstated.is_none()
                && p.instance_bodies.is_empty()
                && p.default_representation.is_none()
                && p.representations.as_ref().is_none_or(Vec::is_empty),
            "incomplete or alternate representation at {id}"
        );
        for oid in &p.occurrences {
            let o = edges.get(oid).context("unbound occurrence")?;
            if o.suppressed == Some(true) || o.visible == Some(false) {
                continue;
            }
            ensure!(
                o.overrides.is_empty() && o.representation.is_none(),
                "instance-specific state at {oid}"
            );
            if by_id.get(&o.prototype).context("unbound prototype")?.active != Some(false) {
                instances.insert(oid);
                stack.push(&o.prototype);
            }
        }
        bodies.extend(p.bodies.iter());
    }
    let mut visible = BTreeSet::new();
    for body in &ir.geometry.bodies {
        if body.kind != BodyKind::Solid
            || body.visible == Some(false)
            || (!by_id.is_empty() && !bodies.contains(&body.id))
        {
            continue;
        }
        ensure!(
            body.visible == Some(true),
            "FreeCAD solid visibility is unknown at {}",
            body.id
        );
        ensure!(body.unstated.is_none(), "incomplete solid at {}", body.id);
        visible.insert(&body.id);
    }
    ensure!(!visible.is_empty(), "no visible FreeCAD solid");
    // The pinned codec's selector follows both explicit geometry references
    // and implicit inverse ownership edges (body to regions, shell to faces).
    // Its query type is a Finding. No validation result is fabricated here.
    let mut ids = visible.iter().map(ToString::to_string);
    let filter = Finding {
        check: Check::ReferentialIntegrity,
        rule: RuleName::from_static("geometry.visible-solid"),
        severity: Severity::Info,
        entity: ids.next(),
        related: ids.collect(),
        message: "FreeCAD visible-solid projection".into(),
    };
    let selected = selection::select(&ir, &filter, &CutOptions::default())?
        .context("visible model exceeds projection budget")?;
    let mut out = CadIr::empty();
    out.set_scope(ir.scope());
    *out.omitted_mut() = ir.omitted().clone();
    out.tolerances = ir.tolerances;
    out.up_axis = ir.up_axis;
    out.source = ir.source.clone();
    out.geometry = selected.geometry;
    ensure!(
        out.geometry.bodies.len() == visible.len()
            && out
                .geometry
                .bodies
                .iter()
                .all(|body| visible.contains(&body.id)),
        "body closure differs from visible solids"
    );
    // Native links and presentation bindings can name the removed history.
    // Keep placement and names in this view. Full provenance stays upstream.
    for p in &ir.model.product_definitions {
        if !definitions.contains(&p.id) {
            continue;
        }
        let mut p = p.clone();
        p.native_ref = None;
        p.bodies.retain(|id| visible.contains(id));
        p.occurrences.retain(|id| instances.contains(id));
        out.model.product_definitions.push(p);
    }
    for o in &ir.model.occurrences {
        if instances.contains(&o.id) {
            let mut o = o.clone();
            o.native_ref = None;
            out.model.occurrences.push(o);
        }
    }
    out.finalize();
    let retained = out
        .geometry
        .edges
        .iter()
        .filter(|edge| normalized.contains(&edge.id))
        .count();
    Ok((out, retained))
}

/// In cadmpeg a forward Subset on [a,b] evaluates C(a+t) over [0,b-a].
/// Move that exact interval to the edge, leaving each UV curve and interval
/// unchanged. A second STEP TRIMMED_CURVE bound can otherwise reject the
/// endpoint of a matching pcurve due to roundoff in model-space inversion.
/// Run before closure selection so no detached subset becomes a free wire.
fn expose_analytic_bounds(ir: &mut CadIr) -> BTreeSet<cadmpeg_ir::ids::EdgeId> {
    use cadmpeg_ir::geometry::{
        CurveGeometry as Curve, SolvedCurveGeometry as Solved,
        procedural_curves::ProceduralCurveDefinition as Definition,
    };
    let mut normalized = BTreeSet::new();
    if ir.geometry.procedural_curves.is_empty() {
        return normalized;
    }
    let procedural: BTreeMap<_, _> = ir
        .geometry
        .procedural_curves
        .iter()
        .map(|p| (&p.id, p.definition()))
        .collect();
    let curves: BTreeMap<_, _> = ir
        .geometry
        .curves
        .iter()
        .map(|c| (&c.id, &c.geometry))
        .collect();
    for edge in &mut ir.geometry.edges {
        let (Some(id), Some(range), Some(ends)) =
            (edge.curve(), edge.param_range(), edge.ends.as_ref())
        else {
            continue;
        };
        let Some(Curve::Procedural { construction, .. }) = curves.get(id) else {
            continue;
        };
        let Some(Definition::Subset(sub)) = procedural.get(construction) else {
            continue;
        };
        let [a, b] = sub.parameter_range().endpoints();
        if ends.start == ends.end || !*sub.sense() || b <= a || range.get() != [0.0, b - a] {
            continue;
        }
        // Lines and hyperbolas are nonperiodic. On a circle or ellipse the
        // forward endpoints must delimit less than one revolution.
        match curves.get(sub.source()) {
            Some(Curve::Solved(Solved::Line(_) | Solved::Hyperbola(_))) => (),
            Some(Curve::Solved(Solved::Circle(_) | Solved::Ellipse(_)))
                if b - a < std::f64::consts::TAU => {}
            _ => continue,
        }
        edge.map_curve(|_| sub.source().clone());
        edge.set_param_range(Some(*sub.parameter_range()));
        normalized.insert(edge.id.clone());
    }
    normalized
}
