use super::*;
use crate::{exchange, fusion, interpret, mesh::portable, scad_source as scad, solidcraft};

impl Design {
    pub(super) fn build(
        name: &str,
        native: Vec<u8>,
        master: Option<Vec<u8>>,
        id: &str,
        options: Options,
        parent: Option<String>,
    ) -> Result<Self> {
        Self::assemble(
            name,
            native,
            master,
            id,
            options,
            parent,
            Complements::default(),
        )
    }

    pub(super) fn assemble(
        name: &str,
        native: Vec<u8>,
        master: Option<Vec<u8>>,
        id: &str,
        options: Options,
        parent: Option<String>,
        complements: Complements<'_>,
    ) -> Result<Self> {
        ensure!(
            !id.trim().is_empty() && id.len() <= 256 && !id.chars().any(char::is_control),
            "expected a stable design ID"
        );
        let format = container::normalize(name)?;
        ensure!(
            complements.working.is_none()
                || (master.is_none() && complements.local.is_none() && parent.is_some()),
            "an isolated working document requires a standalone parent"
        );
        ensure!(
            (master.is_none() && complements.working.is_none() && complements.local.is_none())
                || format == "fcstd",
            "unexpected application data for {format}"
        );
        ensure!(
            options.feature.is_none() || matches!(format.as_str(), "f3d" | "sldprt"),
            "feature selection requires a Fusion design or SOLIDWORKS part"
        );
        ensure!(
            options.edits_mm.is_empty() || options.feature.is_some(),
            "edited dimensions require a selected feature"
        );
        let mut m = Metadata {
            schema: SCHEMA.into(),
            id: id.into(),
            parent,
            name: name.into(),
            format: format.clone(),
            source_sha256: digest(&native),
            origin: None,
            options,
            drivers: BTreeMap::new(),
            features: Vec::new(),
            targets: BTreeMap::new(),
            limitations: BTreeMap::new(),
            members: BTreeMap::new(),
        };
        let mut f = Files::new();
        let path = Path::new(name);
        let obs = match interpret(path, &native, m.options.assume_mm) {
            Ok(v) => v,
            Err(error) => {
                limit(&mut m, "observations", error);
                let mut v = crate::model::Document::new(&format, &native);
                v.note("read.failed", &m.limitations["observations"]);
                v
            }
        };
        quality::assess(&mut m, &obs);
        if master.is_none() && !obs.external_files.is_empty() {
            m.limitations.insert(
                "external_dependencies".into(),
                format!(
                    "{} external references listed in observations.json. Only this file is attached. Cached geometry may be stale. Restore the project snapshot to recover linked files.",
                    obs.external_files.len()
                )
            );
        }
        insert(&mut f, OBSERVATIONS, &quality::structural(obs))?;
        route(
            &mut m,
            Target::Observations,
            "Source facts and reader diagnostics",
        );
        route(
            &mut m,
            Target::Original,
            "Exact native source for this revision, including any explicitly attached master",
        );
        match format.as_str() {
            "stl" | "3mf" => match portable::encode(path, &native, m.options.assume_mm) {
                Ok((payload, report)) => {
                    f.insert(MESH.into(), payload);
                    insert(&mut f, "mesh-report.json", &report)?;
                    route(
                        &mut m,
                        Target::ThreeMf,
                        "Millimetre mesh scene with checked placements",
                    );
                    if report.build_items > 1 && report.nonprintable_items == 0 {
                        route(
                            &mut m,
                            Target::ThreeMfAssembly,
                            "Group separate items into one 3MF assembly, preserving relative positions. Requires --allow-lossy.",
                        );
                    }
                    route(
                        &mut m,
                        Target::Stl,
                        "Placed triangles, subject to the mesh loss policy",
                    );
                }
                Err(e) => limit(&mut m, "mesh", e),
            },
            "sc" | "solidcraft" if m.parent.is_some() => {
                m.limitations.insert("solid".into(),
                    "Edited SolidCraft source. Treat observations as unverified cache data. STEP is withheld until an independent native rebuild.".into());
            }
            "step" | "stp" | "fcstd" | "f3d" | "sldasm" | "sldprt" | "sc" | "solidcraft"
                if m.options.feature.is_none() =>
            {
                match exchange::encode(path, &native) {
                    Ok((payload, report)) => {
                        f.insert(SOLID.into(), payload);
                        insert(&mut f, "geometry-report.json", &report)?;
                        route(
                            &mut m,
                            Target::Step,
                            "Visible solid geometry only. Export requires a successful STEP readback",
                        );
                    }
                    Err(e) => limit(&mut m, "solid", e),
                }
            }
            _ => {}
        }
        // The meaning of an explicit master or feature is mandatory. Readers
        // may otherwise preserve a file with less authoring coverage.
        let explicit = master.is_some()
            || m.options.feature.is_some()
            || complements.local.is_some()
            || complements.working.is_some();
        let mut typed = Files::new();
        let mut proposed = m.clone();
        let authored = match format.as_str() {
            "fcstd" => freecad(
                &mut proposed,
                &mut typed,
                &native,
                master.as_deref(),
                complements,
            ),
            "scad" => openscad(&mut proposed, &mut typed, &native),
            "f3d" => fusion_source(&mut proposed, &mut typed, &native),
            "sldprt" | "sldasm" => solidworks_source(&mut proposed, &mut typed, &native),
            "sc" | "solidcraft" => craft(&mut proposed, &mut typed, &native),
            _ => Ok(()),
        };
        match authored {
            Ok(()) => {
                m = proposed;
                f.extend(typed);
            }
            Err(e) if !explicit => {
                limit(&mut m, "authoring", e);
                if format == "fcstd"
                    && let Ok(variables) = compiler::variables::inspect(&native)
                {
                    m.limitations.insert("saved_variables".into(), format!(
                        "{} variables and {} expressions from the stored model. Read-only. Rebuilding this feature graph requires the native solver.",
                        variables.variables.len(), variables.expressions.len()));
                    insert(&mut f, PROGRAM, &variables)?;
                }
            }
            Err(e) => return Err(e.context("unsupported explicitly requested authoring scope")),
        }
        if !m.drivers.is_empty() && m.drivers.len() <= 4096 {
            route(
                &mut m,
                Target::Sheet,
                "FreeCAD input spreadsheet, with units and revision binding. No geometry",
            );
        }
        if f.contains_key(PROGRAM) {
            let scope = if m.limitations.contains_key("saved_variables") {
                "Read-only variables, expressions and downstream dependencies"
            } else {
                "The typed program for the selected authoring scope"
            };
            route(&mut m, Target::Program, scope);
        }
        if let Some(master) = master {
            f.insert(MASTER.into(), master);
        }
        f.insert(NATIVE.into(), native);
        Self::seal(m, f)
    }
}

pub(super) fn slot(
    m: &mut Metadata,
    key: &str,
    value: f64,
    unit: &str,
    scope: Authority,
) -> Result<()> {
    ensure!(value.is_finite() && !key.is_empty(), "invalid input {key}");
    let driver = Driver {
        value,
        unit: if unit.is_empty() { "scalar" } else { unit }.to_owned(),
        scope,
    };
    ensure!(
        m.drivers.insert(key.into(), driver).is_none(),
        "ambiguous driver {key}"
    );
    Ok(())
}

fn freecad(
    m: &mut Metadata,
    f: &mut Files,
    bytes: &[u8],
    master: Option<&[u8]>,
    extra: Complements<'_>,
) -> Result<()> {
    if extra.working.is_some() {
        return host::drill(m, f, bytes, extra.working);
    }
    let kind = if let Some(sheet) = master {
        let layer = compiler::profile::compile_layer(&m.name, bytes, sheet, &m.id, extra.local)?;
        f.insert(PROGRAM.into(), layer.program);
        f.insert(VIEW.into(), layer.view.into_bytes());
        slot(m, &layer.alias, layer.thickness_mm, "mm", Authority::Native)?;
        m.limitations.insert(
            "assembly".into(),
            "One master and one dependent pad only. Recompute other dependents separately.".into(),
        );
        "Master-linked pad, exposing thickness only"
    } else {
        let (rev, view) = match compiler::compile_bytes(bytes, &m.id, &m.name, extra.local) {
            Ok(output) => output,
            Err(e) if extra.local.is_some() => return Err(e),
            Err(basic) => return host::discover(m, f, bytes).with_context(|| format!("{basic:#}")),
        };
        insert(f, PROGRAM, &rev)?;
        f.insert(VIEW.into(), view.into_bytes());
        for (name, rule) in &rev.program.rules {
            if let compiler::Rule::Input(q) = rule {
                slot(
                    m,
                    name,
                    q.value(),
                    match q {
                        compiler::Quantity::Mm(_) => "mm",
                        compiler::Quantity::Scalar(_) => "scalar",
                    },
                    Authority::Native,
                )?;
            }
        }
        if rev
            .program
            .solid
            .as_ref()
            .is_some_and(|pad| pad.profile.is_some())
        {
            m.limitations.insert("native_solver".into(),
                "The stored profile and extrusion are checked. FreeCAD's sketch solver may still report redundant constraints on rebuild.".into());
        }
        if let Some(ring) = &rev.bindings.annular {
            if ring.has_thumbnail {
                m.limitations.insert("thumbnail".into(),
                    "The embedded preview is a saved snapshot. Rebuild it in FreeCAD after editing.".into());
            }
            "Two concentric sketch circles with editable radius constraints and pad length. OpenSCAD tessellates circular surfaces"
        } else if rev.program.solid.is_some() {
            "Fixed sketch, editable extrusion distance"
        } else {
            "Spreadsheet aliases and checked formulas. No geometry"
        }
    };
    if let Some(local) = extra.local {
        let program = serde_json::from_slice::<Managed>(&f[PROGRAM])?.program;
        if local != compiler::openscad::default_tail(&program) {
            m.limitations.insert("recipient_code".into(), "Local OpenSCAD source is preserved verbatim. Only the managed region is evaluated by the compiler.".into());
        }
    }
    route(m, Target::Openscad, kind);
    Ok(())
}

fn openscad(m: &mut Metadata, f: &mut Files, bytes: &[u8]) -> Result<()> {
    let source = scad::read(bytes)?;
    for (key, b) in &source.bindings {
        if b.writable
            && let Some(value) = b.value
        {
            let unit = match b.unit {
                scad::Unit::Length if m.options.assume_mm => "mm",
                scad::Unit::Length | scad::Unit::Unitless => "unitless",
                scad::Unit::Degrees => "deg",
                scad::Unit::Count => "count",
            };
            slot(m, key, value, unit, Authority::Native)?;
        }
    }
    insert(f, PROGRAM, &source)?;
    if !m.options.assume_mm {
        m.limitations.insert(
            "scale".into(),
            "Pass --assume-mm to compile unitless OpenSCAD geometry.".into(),
        );
        return Ok(());
    }
    match scad::affine(bytes) {
        Ok(bound) => {
            // Active affine inputs feed lengths; rotation aliases are excluded.
            for key in bound.inputs.keys() {
                let input = m.drivers.get_mut(key).context("unbound affine input")?;
                ensure!(
                    matches!(input.unit.as_str(), "mm" | "unitless"),
                    "conflicting unit for {key}"
                );
                input.unit = "mm".into();
            }
            insert(f, BOUND, &bound)?;
            route(
                m,
                Target::Freecad,
                "Constructive solid tree and supported affine driver expressions. Native recompute required",
            );
        }
        Err(e) => limit(m, "constructive_solid", e),
    }
    Ok(())
}

fn craft(m: &mut Metadata, f: &mut Files, bytes: &[u8]) -> Result<()> {
    let design = solidcraft::lift(bytes)?;
    for (key, (value, unit)) in design.drivers() {
        slot(m, &key, value, &unit, Authority::Native)?;
    }
    insert(f, PROGRAM, &design)?;
    match solidcraft::enclosure_prefix(&design) {
        Ok(Some(prefix)) => {
            let scope = format!(
                "Partial enclosure, first {} of {} features, {} editable lengths",
                design.projected_features,
                design.features.len(),
                prefix.inputs.len()
            );
            m.limitations
                .insert("partial_projection".into(), scope.clone());
            insert(f, BOUND, &prefix)?;
            route(m, Target::Freecad, scope);
        }
        Ok(None) => (),
        Err(e) => limit(m, "enclosure_prefix", e),
    }
    match solidcraft::openscad(&design) {
        Ok(view) => {
            let mut scope = format!(
                "{} of {} authored features, {} projected bodies",
                design.projected_features,
                design.features.len(),
                design.projected_bodies.len()
            );
            if design
                .projected_bodies
                .iter()
                .any(|body| body.volume_estimate.is_some())
            {
                let note = "Projected volumes are numerical estimates. Review blend surfaces and edge selection in SolidCraft after rebuilding.";
                m.limitations.insert("numerical_volume".into(), note.into());
                scope.push_str(". ");
                scope.push_str(note);
            }
            if !design.omitted_features.is_empty() {
                m.limitations.insert(
                    "partial_projection".into(),
                    format!("{scope}. Later native operations remain outside this view."),
                );
            }
            f.insert(VIEW.into(), view.into_bytes());
            route(m, Target::Openscad, scope);
        }
        Err(e) => limit(m, "openscad", e),
    }
    Ok(())
}

fn adjust_sweep(history: &mut fusion::History, feature: &str, edits: &Edits) -> Result<()> {
    if !edits.is_empty() {
        let (key, _) = history.depth_driver(feature)?;
        ensure!(
            edits.len() == 1 && edits.contains_key(&key),
            "expected one supported extrusion depth"
        );
        history.set_depth(feature, edits[&key])?;
    }
    Ok(())
}

fn expose_sequence(
    m: &mut Metadata,
    f: &mut Files,
    model: &scad::Csg,
    scope: String,
) -> Result<()> {
    insert(f, CSG, model)?;
    match crate::construction::openscad(model) {
        Ok(text) => {
            f.insert(VIEW.into(), text.into_bytes());
            route(
                m,
                Target::Openscad,
                format!("{scope} Curves use inscribed chords."),
            );
        }
        Err(e) => limit(m, "openscad", e),
    }
    route(m, Target::Freecad, scope);
    Ok(())
}

fn expose_bound(
    m: &mut Metadata,
    f: &mut Files,
    model: &scad::BoundCsg,
    drivers: &Edits,
    scope: String,
    limits: String,
) -> Result<()> {
    ensure!(
        !drivers.is_empty() && &model.inputs == drivers,
        "unbound projected dimensions"
    );
    for (name, &value) in drivers {
        slot(m, name, value, "mm", Authority::Projection)?;
    }
    m.limitations.insert("feature_only".into(), limits);
    insert(f, BOUND, model)?;
    let text = crate::construction::openscad_bound(model)?;
    f.insert(VIEW.into(), text.into_bytes());
    route(
        m,
        Target::Openscad,
        format!("{scope} Curves use inscribed chords."),
    );
    route(m, Target::Freecad, scope);
    Ok(())
}

fn solidworks_source(m: &mut Metadata, f: &mut Files, bytes: &[u8]) -> Result<()> {
    let program = crate::solidworks::lift(bytes)?;
    if m.format == "sldprt" && program.profile.is_some() {
        m.features.push("profile".into());
    }
    if m.format == "sldprt" && program.extrusion.is_some() {
        m.features.push("extrusion".into());
    }
    if let Some(selected) = &m.options.feature {
        ensure!(
            m.features.contains(selected),
            "no such editable SOLIDWORKS feature"
        );
        if selected == "extrusion" {
            let view = crate::solidworks::project_extrusion(&program, &m.options.edits_mm)?;
            insert(f, PROGRAM, &view)?;
            return expose_bound(
                m,
                f,
                &view.model,
                &view.drivers,
                view.scope,
                view.limitations.join(" "),
            );
        }
        let view = crate::solidworks::project(&program, &m.options.edits_mm)?;
        insert(f, PROGRAM, &view)?;
        return expose_bound(
            m,
            f,
            &view.model,
            &view.drivers,
            format!(
                "Extrusion and chamfer lengths only. OpenSCAD radial deficit at most {} mm. FreeCAD uses analytic sections. Original SLDPRT unchanged.",
                view.radial_deficit_bound_mm
            ),
            view.limitations.join(" "),
        );
    }
    m.limitations.insert(
        "native_edit".into(),
        "SOLIDWORKS history is read-only. A selected feature is a separate editable projection."
            .into(),
    );
    if !program.limitations.is_empty() {
        m.limitations
            .insert("native_features".into(), program.limitations.join(" "));
    }
    insert(f, PROGRAM, &program)
}

fn fusion_source(m: &mut Metadata, f: &mut Files, bytes: &[u8]) -> Result<()> {
    let mut history = fusion::lift(bytes)?;
    m.features = history.available_features();
    let prefix = fusion::csg_prefix(&history);
    if prefix.is_ok() {
        m.features.push("prefix".into());
    }
    if history.sequence_evidence.is_some() {
        m.features.push("sequence".into());
    }
    if history.rounded_evidence.is_some() || history.angle_evidence.is_some() {
        m.features.push("stock".into());
    }
    if history.shoulder_evidence.is_some() {
        m.features.push("shoulder".into());
    }
    if m.options.feature.as_deref() == Some("shoulder") {
        let cut = fusion::shoulder(&history, &m.options.edits_mm)?;
        insert(f, PROGRAM, &cut)?;
        return expose_bound(
            m,
            f,
            &cut.model,
            &cut.drivers,
            format!(
                "{} only, {} stock and cut inputs. Original F3D unchanged.",
                cut.feature,
                cut.drivers.len()
            ),
            format!(
                "{} only. {} {}",
                cut.feature, cut.stop_reason, cut.limitations
            ),
        );
    }
    if m.options.feature.as_deref() == Some("stock") {
        if history.angle_evidence.is_some() {
            let stock = fusion::angle(&history, &m.options.edits_mm)?;
            insert(f, PROGRAM, &stock)?;
            return expose_bound(
                m,
                f,
                &stock.model,
                &stock.drivers,
                format!(
                    "{} only, two independent leg spans and depth. Original F3D unchanged.",
                    stock.feature
                ),
                format!(
                    "{} only. {} {}",
                    stock.feature, stock.stop_reason, stock.limitations
                ),
            );
        }
        let stock = fusion::rounded(&history, &m.options.edits_mm)?;
        insert(f, PROGRAM, &stock)?;
        return expose_bound(
            m,
            f,
            &stock.model,
            &stock.drivers,
            format!(
                "{} only, {} sketch and extrusion inputs. Original F3D unchanged.",
                stock.feature,
                stock.drivers.len()
            ),
            format!(
                "{} only. {} {}",
                stock.feature, stock.stop_reason, stock.limitations
            ),
        );
    }
    if m.options.feature.as_deref() == Some("sequence") {
        let s = fusion::sequence(&history, &m.options.edits_mm)?;
        for (name, &value) in &s.drivers {
            slot(m, name, value, "mm", Authority::Projection)?;
        }
        m.limitations.insert(
            "feature_only".into(),
            format!(
                "{} operations only. {} {}",
                s.sweeps.len(),
                s.stop_reason,
                s.limitations
            ),
        );
        insert(f, PROGRAM, &s)?;
        return expose_sequence(
            m,
            f,
            &s.model,
            format!(
                "{} sweeps with {} traced support faces and {} editable lengths. Original F3D unchanged.",
                s.sweeps.len(),
                s.steps.len(),
                s.drivers.len()
            ),
        );
    }
    if m.options.feature.as_deref() == Some("prefix") {
        let prefix = prefix?;
        let end = prefix.sweeps.last().context("empty Fusion prefix")?;
        adjust_sweep(&mut history, end, &m.options.edits_mm)?;
        let (_, depth) = history.depth_driver(end)?;
        let view = fusion::csg_prefix(&history)?;
        slot(m, &view.editable_driver, depth, "mm", Authority::Projection)?;
        m.limitations.insert(
            "feature_only".into(),
            format!(
                "{} operations only. {} {}",
                view.sweeps.len(),
                view.stop_reason,
                view.limitations
            ),
        );
        insert(f, PROGRAM, &view)?;
        return expose_sequence(
            m,
            f,
            &view.model,
            format!(
                "{} initial joined sweeps, last depth editable. Original F3D unchanged.",
                view.sweeps.len()
            ),
        );
    }
    if let Some(feature) = m.options.feature.clone() {
        adjust_sweep(&mut history, &feature, &m.options.edits_mm)?;
        let (key, depth) = history.depth_driver(&feature)?;
        slot(m, &key, depth, "mm", Authority::Projection)?;
        let note = format!(
            "Selected Fusion operation {feature}, solved profile and frame, editable positive depth. The F3D and the rest of its history stay unchanged."
        );
        m.limitations.insert("feature_only".into(), note.clone());
        f.insert(
            VIEW.into(),
            fusion::openscad(&history, &feature)?.into_bytes(),
        );
        route(m, Target::Openscad, note.clone());
        match fusion::csg(&history, &feature) {
            Ok(csg) => {
                insert(f, CSG, &csg)?;
                route(m, Target::Freecad, note);
            }
            Err(e) => limit(m, "constructive_solid", e),
        }
    } else {
        m.limitations.insert("native_edit".into(),
            "Fusion history is read-only. Use --feature NAME to edit a listed projection separately.".into());
    }
    insert(f, PROGRAM, &history)?;
    Ok(())
}
