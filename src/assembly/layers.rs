//! A shared panel definition is lifted once, irrespective of occurrence count.
//! The profile compiler owns the feature program, caches and sketch validation.
use super::*;
use crate::compiler::{
    Program, Quantity, Rule,
    profile::{edit_layer, layer_program},
    read_program_bytes,
};

#[derive(Debug, Serialize)]
pub struct Panel {
    pub file: String,
    pub sketch: String,
    pub pad: String,
    pub thickness_mm: f64,
    pub volume_mm3: f64,
    pub occurrences: BTreeSet<String>,
    #[serde(skip)]
    pub(super) program: Program,
}

pub(super) fn linked_to(path: &str, master: &str) -> bool {
    // layer_program accepts only ../master.FCStd. Resolve relative to the
    // native component, not to the top-level assembly or the process.
    dependencies::normalize(path, "../master.FCStd", 0).is_ok_and(|s| s == master)
}

pub(super) fn master_delta(original: &[u8], edited: &[u8], report: &Report) -> Result<Edits> {
    let lift = |bytes: &[u8]| {
        unaffected::check_sheet(bytes, &Edits::new())?;
        read_program_bytes(bytes, "master", "master.FCStd")
    };
    let base = lift(original)?;
    let next = lift(edited)?;
    ensure!(
        base.bindings.uid.as_ref().is_some_and(|s| !s.is_empty()) && base.bindings == next.bindings,
        "native sheet identity or cell bindings changed"
    );
    let mut expected = base.program;
    let mut edits = Edits::new();
    for (alias, panel) in &report.linked_pads {
        let Some(Rule::Input(Quantity::Mm(value))) = next.program.rules.get(alias) else {
            bail!("protected master rule changed at {alias}");
        };
        if *value != panel.thickness_mm {
            expected.set(alias, *value)?;
            edits.insert(format!("master.{alias}"), *value);
        }
    }
    ensure!(
        expected == next.program,
        "unsupported master rule or input changed"
    );
    ensure!(
        edits.len() == 1,
        "expected one native panel thickness change"
    );
    Ok(edits)
}

pub(super) fn discover(
    docs: &Docs,
    master: &str,
    nodes: &BTreeMap<String, Occurrence>,
    warnings: &mut BTreeSet<String>,
) -> Result<BTreeMap<String, Panel>> {
    let mut panels = BTreeMap::new();
    let aliases: BTreeSet<_> = nodes
        .values()
        .filter_map(|n| n.driven_z.as_ref().map(|d| d.alias.as_str()))
        .collect();
    for alias in aliases {
        let instances: Vec<_> = nodes
            .values()
            .filter(|n| n.driven_z.as_ref().is_some_and(|d| d.alias == alias))
            .collect();
        let file = &instances[0].to.file;
        let discover = || -> Result<Panel> {
            ensure!(
                instances.iter().all(|n| n.to.file == *file) && linked_to(file, master),
                "ambiguous or unsupported document link"
            );
            let program = layer_program(&docs[file], &docs[master], file)?;
            let solid = program.solid.as_ref().context("expected a linked pad")?;
            ensure!(
                solid.length == alias && solid.profile.is_some(),
                "mismatched feature driver"
            );
            let part = program.check()?.extrusion.context("missing extrusion")?;
            let mut occurrences = BTreeSet::new();
            for n in nodes.values().filter(|n| n.to.file == *file) {
                ensure!(
                    n.driven_z
                        .as_ref()
                        .is_some_and(|d| d.alias == alias && d.mm == part.length),
                    "inconsistent panel instance"
                );
                ensure!(
                    n.to.placement.agrees(Pose {
                        mm: [0., 0., part.length],
                        ..Pose::IDENTITY
                    }),
                    "unsupported panel frame"
                );
                occurrences.insert(n.name.clone());
            }
            Ok(Panel {
                file: file.clone(),
                sketch: solid.sketch.clone(),
                pad: solid.pad.clone(),
                thickness_mm: part.length,
                volume_mm3: part.volume(),
                occurrences,
                program,
            })
        };
        match discover() {
            Ok(panel) => {
                panels.insert(alias.to_owned(), panel);
            }
            Err(e) => {
                warnings.insert(format!("{alias} stays read-only. {e}"));
            }
        }
    }
    Ok(panels)
}

/// Stage the complete change set until the last native re-lift succeeds.
pub(super) fn change(
    docs: &mut Docs,
    master: &str,
    panels: &BTreeMap<String, Panel>,
    edits: &Edits,
) -> Result<Edits> {
    let mut sheet = docs.get(master).context("missing layer master")?.clone();
    let mut expected = read_program_bytes(&sheet, "master", "master.FCStd")?;
    let before = expected.program.check()?.values;
    let mut updates = Docs::new();
    for (key, height) in edits {
        ensure!(
            height.is_finite() && *height > 0.0 && *height < 1e9,
            "invalid thickness for {key}"
        );
        let file = &panels.get(key).context("unknown panel")?.file;
        ensure!(
            linked_to(file, master) && !updates.contains_key(file),
            "invalid or repeated layer {file}"
        );
        expected.program.set(key, *height)?;
        let (native, next) = edit_layer(&docs[file], &sheet, file, key, *height)?;
        sheet = next;
        updates.insert(file.clone(), native);
    }
    let actual = read_program_bytes(&sheet, "master", "master.FCStd")?;
    ensure!(
        actual.program == expected.program && actual.bindings == expected.bindings,
        "master rules or alias positions changed"
    );
    let checked = actual.program.check()?;
    let after = checked.values;
    ensure!(
        before
            .iter()
            .all(|(name, value)| edits.contains_key(name) || after.get(name) == Some(value)),
        "an unrequested master value changed"
    );
    // A later change must not implicitly invalidate an earlier sketch, an
    // untouched panel, an expression or its cache.
    for (key, panel) in panels {
        let native = updates.get(&panel.file).unwrap_or(&docs[&panel.file]);
        let mut desired = panel.program.clone();
        if let Some(height) = edits.get(key) {
            desired.set(key, *height)?;
        }
        ensure!(
            layer_program(native, &sheet, &panel.file)? == desired,
            "combined panel check failed at {key}"
        );
    }
    let mut untouched = Edits::new();
    for key in checked.ordered {
        if edits.contains_key(&key) {
            continue;
        }
        if let Rule::Reference(from) | Rule::SubtractMm { from, .. } = &actual.program.rules[&key]
            && !untouched.contains_key(from)
        {
            continue;
        }
        if let Quantity::Mm(value) = after[&key] {
            untouched.insert(key, value);
        }
    }
    updates.insert(master.into(), sheet);
    docs.append(&mut updates);
    Ok(untouched)
}
