//! A saved Assembly4 link graph. The compiler solves explicitly named rigid
//! placements, without loading a plug-in or evaluating arbitrary expressions.
//! Local coordinate systems are inputs; no inference from physical proximity.
mod files;
mod layers;
mod pose;
mod projection;
mod unaffected;
mod xml;

use crate::{dependencies, digest, freecad, json, load, sheet, snapshot};
use anyhow::{Context, Result, bail, ensure};
pub use files::{candidate, edit_files, inspect_files, read_master_files};
pub use layers::Panel;
pub use pose::{Pose, Vector};
use serde::Serialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Write},
    path::Path,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

pub type Files = BTreeMap<String, Vec<u8>>;
type Docs = Files;
type Edits = BTreeMap<String, f64>;
type Drivers = BTreeMap<String, (f64, String)>;

#[derive(Debug, Clone, Serialize)]
pub struct Frame {
    pub file: String,
    pub name: String,
    pub label: String,
    pub placement: Pose,
    /// Original native object name and subelement. A change to the supporting
    /// topology requires a native rebuild of this saved coordinate system.
    pub support: Vec<(String, String)>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Driven {
    pub file: String,
    pub object: String,
    pub alias: String,
    pub address: String,
    pub mm: f64,
    pub expression: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct Occurrence {
    pub name: String,
    pub label: String,
    pub component: String,
    pub parent: Option<String>,
    pub expression: String,
    pub from: Frame,
    pub to: Frame,
    pub offset: Pose,
    pub axis: Vector,
    pub angle_deg: f64,
    pub driven_z: Option<Driven>,
    pub saved: Pose,
    pub evaluated: Pose,
    pub residual_mm: f64,
    pub residual_rad: f64,
}

#[derive(Debug, Serialize)]
pub struct OpaqueReference {
    pub owner: String,
    pub property: String,
    pub target_file: String,
    pub target_object: String,
    pub subelement: String,
}

#[derive(Debug, Serialize)]
pub struct Report {
    pub schema: &'static str,
    pub source: String,
    pub source_sha256: String,
    pub revision: String,
    pub occurrences: BTreeMap<String, Occurrence>,
    pub drivers: Drivers,
    pub linked_pads: BTreeMap<String, Panel>,
    pub scripted_objects: BTreeMap<String, BTreeSet<String>>,
    /// Owners retained by a prior snapshot edit. A self-contained package
    /// stores the corresponding obligations in its origin metadata.
    #[serde(skip_serializing_if = "BTreeSet::is_empty")]
    pub unresolved_followers: BTreeSet<String>,
    /// External attachment data on opaque objects in the root document.
    pub opaque_references: Vec<OpaqueReference>,
    pub incomplete_dependencies: BTreeSet<String>,
    pub limitations: BTreeSet<String>,
}

impl Report {
    /// The worksheet carries typed controls only. Native assembly geometry
    /// stays in the project. Its revision also commits to the entire snapshot.
    pub fn sheet(&self) -> Result<Vec<u8>> {
        sheet::emit(&self.revision, &self.drivers)
    }
    pub fn read_sheet(&self, bytes: &[u8]) -> Result<Edits> {
        sheet::edits(&self.revision, &self.drivers, bytes)
    }
    pub fn panels(&self) -> Result<String> {
        projection::emit(self)
    }
    pub fn read_panels(&self, text: &str) -> Result<Edits> {
        projection::read(self, text)
    }
}

#[derive(Debug, Serialize)]
pub struct EditReport {
    pub base: String,
    pub changed_files: BTreeMap<String, String>,
    pub moved: BTreeSet<String>,
    /// Direct master consumers proved to use only untouched quantities.
    pub unaffected_consumers: BTreeSet<String>,
    /// Scripted owners of references to a modified or moved definition.
    /// Repeated part files make this intentionally conservative.
    pub unresolved_followers: BTreeSet<String>,
    pub pending_rebuild: BTreeSet<String>,
    pub withdrawn_exports: Vec<snapshot::Export>,
    pub assembly: Report,
}

struct Project {
    manifest: snapshot::Snapshot,
    links: dependencies::Report,
    docs: Docs,
    incomplete: BTreeSet<String>,
}

impl Project {
    fn load(root: &Path, source: &str) -> Result<Self> {
        let manifest = snapshot::verify(root, false)?;
        let links = dependencies::analyze(root, &manifest, None)?;
        let mut names = BTreeSet::from([source.to_owned()]);
        for r in links.references.iter().filter(|r| r.owner == source) {
            names.insert(r.resolved.clone().with_context(|| {
                format!(
                    "{:?} direct link {:?} in {source}; explicit reference repair required",
                    r.status, r.raw
                )
            })?);
        }
        ensure!(names.len() <= 1024, "assembly input inventory too large");
        let mut total = 0usize;
        let mut docs = BTreeMap::new();
        let mut incomplete = BTreeSet::new();
        for name in names {
            let record = manifest
                .files
                .get(&name)
                .context("source absent from snapshot")?;
            ensure!(
                !manifest.pending_rebuild.contains(&name),
                "{name} is already pending a rebuild"
            );
            ensure!(
                name == source || !manifest.pending_owners.contains_key(&name),
                "unresolved scripted owners in linked component {name}"
            );
            ensure!(
                name.to_ascii_lowercase().ends_with(".fcstd"),
                "expected a FreeCAD reference, got {name}"
            );
            if !links.closed(&name) {
                incomplete.insert(name.clone());
            }
            total = total
                .checked_add(record.bytes)
                .context("input byte count overflow")?;
            ensure!(total <= 1 << 30, "assembly input budget exceeded");
            let data = load(&root.join("sources").join(&name))?;
            ensure!(
                digest(&data) == record.sha256,
                "source changed during analysis"
            );
            docs.insert(name, data);
        }
        Ok(Self {
            manifest,
            links,
            docs,
            incomplete,
        })
    }
}

type Spans = BTreeMap<String, xml::Spans>;
struct Parsed {
    nodes: BTreeMap<String, Occurrence>,
    spans: Spans,
    warnings: BTreeSet<String>,
    scripted: BTreeMap<String, BTreeSet<String>>,
    opaque: Vec<OpaqueReference>,
}

fn parse(source: &str, docs: &Docs) -> Result<Parsed> {
    let mut files = BTreeMap::new();
    let mut scripted = BTreeMap::new();
    let mut warnings = BTreeSet::new();
    for (name, bytes) in docs {
        let xml = freecad::xml(bytes)?;
        let file = xml::file(name, &xml).with_context(|| format!("reading frames from {name}"))?;
        if file.touched > 0 {
            warnings.insert(format!(
                "{} native objects in {name} were marked for recomputation on save.",
                file.touched
            ));
        }
        if !file.scripted.is_empty() {
            scripted.insert(name.clone(), file.scripted.clone());
        }
        files.insert(name.clone(), file);
    }
    if !scripted.is_empty() {
        warnings.insert("Scripted objects are preserved as inert bytes. Their placements and caches, including any fasteners, can be stale after an edit. Rebuild separately in a trusted installation.".into());
    }
    let (nodes, spans) = xml::graph(source, &freecad::xml(&docs[source])?, &files, &mut warnings)?;
    let opaque = std::mem::take(
        &mut files
            .get_mut(source)
            .context("missing native assembly")?
            .opaque,
    );
    Ok(Parsed {
        nodes,
        spans,
        warnings,
        scripted,
        opaque,
    })
}

fn order(nodes: &BTreeMap<String, Occurrence>) -> Result<Vec<String>> {
    // Process a directed forest. No iteration through a closed kinematic loop.
    let mut queue = Vec::new();
    let mut children = BTreeMap::<String, Vec<String>>::new();
    for (key, node) in nodes.iter() {
        if let Some(parent) = &node.parent {
            children
                .entry(parent.clone())
                .or_default()
                .push(key.clone());
        } else {
            queue.push(key.clone());
        }
    }
    let mut sorted = Vec::new();
    while let Some(key) = queue.pop() {
        if let Some(links) = children.remove(&key) {
            queue.extend(links);
        }
        sorted.push(key);
    }
    ensure!(sorted.len() == nodes.len(), "cyclic placement dependency");
    Ok(sorted)
}

fn solve(nodes: &mut BTreeMap<String, Occurrence>, changes: &Edits, verify: bool) -> Result<()> {
    for key in order(nodes)? {
        let parent = nodes[&key]
            .parent
            .as_ref()
            .map_or(Pose::IDENTITY, |p| nodes[p].evaluated);
        let node = nodes.get_mut(&key).unwrap();
        for (i, label) in ["x", "y", "z"].iter().enumerate() {
            if let Some(v) = changes.get(&format!("{key}.{label}")) {
                ensure!(v.is_finite() && v.abs() < 1e7, "invalid offset on {key}");
                node.offset.mm[i] = *v;
            }
        }
        if let Some(deg) = changes.get(&format!("{key}.angle")) {
            ensure!((0.0..360.0).contains(deg), "expected [0, 360) degrees");
            node.angle_deg = *deg;
            node.offset.xyzw = Pose::axis(node.axis, deg.to_radians())?;
        }
        if let Some(sheet) = &node.driven_z {
            ensure!(
                !verify || (sheet.mm - node.offset.mm[2]).abs() <= pose::LENGTH,
                "stale attachment offset on {key}"
            );
            node.offset.mm[2] = sheet.mm;
        }
        let support = parent.then(node.from.placement).then(node.offset);
        node.evaluated = support.then(node.to.placement.inverse());
        ensure!(
            node.evaluated.then(node.to.placement).agrees(support),
            "frame closure failed on {key}"
        );
        (node.residual_mm, node.residual_rad) = node.saved.error(node.evaluated);
        ensure!(
            !verify || node.saved.agrees(node.evaluated),
            "saved {key} differs by {} mm and {} rad",
            node.residual_mm,
            node.residual_rad
        );
    }
    Ok(())
}

fn master(nodes: &BTreeMap<String, Occurrence>) -> Result<Option<String>> {
    let sheets = nodes
        .values()
        .filter_map(|node| node.driven_z.as_ref().map(|s| s.file.clone()))
        .collect::<BTreeSet<_>>();
    ensure!(sheets.len() <= 1, "multiple master spreadsheets");
    Ok(sheets.into_iter().next())
}

fn view(project: &Project, source: &str) -> Result<Report> {
    let mut report = observe(
        source,
        &project.docs,
        &project.links.manifest_sha256,
        project.incomplete.clone(),
    )?;
    if let Some(owners) = project.manifest.pending_owners.get(source) {
        ensure!(
            report
                .scripted_objects
                .get(source)
                .is_some_and(|s| owners.is_subset(s)),
            "pending owners no longer match the assembly"
        );
        report.unresolved_followers.clone_from(owners);
    }
    Ok(report)
}
fn observe(
    source: &str,
    docs: &Docs,
    inventory_sha256: &str,
    incomplete: BTreeSet<String>,
) -> Result<Report> {
    let Parsed {
        mut nodes,
        mut warnings,
        scripted,
        opaque,
        ..
    } = parse(source, docs)?;
    solve(&mut nodes, &Edits::new(), true)?;
    let mut drivers = Drivers::new();
    for (name, node) in &nodes {
        ensure!(name != "master", "reserved assembly driver namespace");
        for (i, axis) in ["x", "y", "z"].iter().enumerate() {
            if i != 2 || node.driven_z.is_none() {
                drivers.insert(format!("{name}.{axis}"), (node.offset.mm[i], "mm".into()));
            }
        }
        drivers.insert(format!("{name}.angle"), (node.angle_deg, "deg".into()));
    }
    let mut linked_pads = BTreeMap::new();
    if let Some(master) = master(&nodes)? {
        linked_pads = layers::discover(docs, &master, &nodes, &mut warnings)?;
        for (alias, panel) in &linked_pads {
            drivers.insert(format!("master.{alias}"), (panel.thickness_mm, "mm".into()));
        }
    }
    warnings.insert("Evaluates the recorded root-level link placements only. External coordinate systems and their native topology supports require independent recomputation.".into());
    warnings.insert("No native scripting, collision detection, joint-limit or physical fit checks are performed.".into());
    if !incomplete.is_empty() {
        warnings.insert("The full transitive assembly cannot be resolved. Root placements use only exact direct references to saved coordinate systems.".into());
    }
    let schema = "mcad.assembly/1";
    let revision = digest(&json(&(schema, inventory_sha256, source, &drivers))?);
    Ok(Report {
        schema,
        revision,
        source: source.into(),
        source_sha256: digest(&docs[source]),
        drivers,
        occurrences: nodes,
        linked_pads,
        scripted_objects: scripted,
        unresolved_followers: BTreeSet::new(),
        opaque_references: opaque,
        incomplete_dependencies: incomplete,
        limitations: warnings,
    })
}

/// Analyze a root assembly against verified native project files. Does not
/// load, launch or execute any content from the input files.
pub fn inspect(root: &Path, source: &str) -> Result<Report> {
    view(&Project::load(root, source)?, source)
}

/// An editable OpenSCAD projection of verified panels and their actual parent
/// transforms. Other components remain in the project and are named in the view.
pub fn panels(root: &Path, source: &str) -> Result<String> {
    projection::emit(&inspect(root, source)?)
}

fn archive(old: &[u8], mut patches: xml::Patches) -> Result<Vec<u8>> {
    if patches.is_empty() {
        return Ok(old.to_vec());
    }
    let mut text = freecad::xml(old)?;
    patches.sort_by_key(|p| std::cmp::Reverse(p.0.start));
    let mut start = text.len();
    for (range, value) in patches {
        ensure!(range.end <= start, "overlapping patch targets");
        start = range.start;
        text.replace_range(range, &value);
    }
    let mut input = ZipArchive::new(Cursor::new(old))?;
    let mut output = ZipWriter::new(Cursor::new(Vec::new()));
    output.set_raw_comment(input.comment().to_vec().into_boxed_slice())?;
    for i in 0..input.len() {
        let item = input.by_index(i)?;
        if item.name()? == "Document.xml" {
            output.start_file(
                "Document.xml",
                SimpleFileOptions::default()
                    .compression_method(item.compression())
                    .last_modified_time(zip::DateTime::default()),
            )?;
            output.write_all(text.as_bytes())?;
        } else {
            output.raw_copy_file(item)?;
        }
    }
    Ok(output.finish()?.into_inner())
}

/// Change numeric attachment offsets or explicitly supported thicknesses.
/// The caller receives a new snapshot. Unchecked cached dependents remain
/// marked for separate review, and the original project stays untouched.
pub fn edit(root: &Path, source: &str, edits: &Edits, out: &Path) -> Result<EditReport> {
    let project = Project::load(root, source)?;
    let before = view(&project, source)?;
    apply(root, source, project, before, edits, out)
}

/// Revision-bound readback and update use the same verified source bytes.
pub fn edit_sheet(root: &Path, source: &str, edited: &[u8], out: &Path) -> Result<EditReport> {
    let project = Project::load(root, source)?;
    let before = view(&project, source)?;
    let edits = before.read_sheet(edited)?;
    apply(root, source, project, before, &edits, out)
}

/// Accept numeric literals only. Never execute arbitrary OpenSCAD.
pub fn edit_panels(root: &Path, source: &str, text: &str, out: &Path) -> Result<EditReport> {
    let project = Project::load(root, source)?;
    let before = view(&project, source)?;
    let edits = projection::read(&before, text)?;
    apply(root, source, project, before, &edits, out)
}

/// Import one dimension from a native FreeCAD save against an explicitly
/// selected revision. The native master has a persistent Uid but carries no
/// revision token. Other document metadata stays in the original project.
pub fn edit_master(
    root: &Path,
    source: &str,
    expected_revision: &str,
    edited: &[u8],
    out: &Path,
) -> Result<EditReport> {
    let project = Project::load(root, source)?;
    let before = view(&project, source)?;
    ensure!(
        before.revision == expected_revision,
        "wrong or stale assembly revision"
    );
    let key = master(&before.occurrences)?.context("no shared sheet")?;
    let edits = layers::master_delta(&project.docs[&key], edited, &before)?;
    apply(root, source, project, before, &edits, out)
}

struct Mutation {
    changes: Edits,
    moved: BTreeSet<String>,
    unaffected_consumers: BTreeSet<String>,
}

fn mutate(source: &str, docs: &mut Docs, before: &Report, edits: &Edits) -> Result<Mutation> {
    let mut changes = Edits::new();
    let mut panels = BTreeMap::new();
    for (key, value) in edits {
        let original = before
            .drivers
            .get(key)
            .with_context(|| format!("unknown or protected driver {key}"))?;
        ensure!(value.is_finite(), "non-finite driver {key}");
        if *value == original.0 {
            continue;
        }
        if let Some(alias) = key.strip_prefix("master.") {
            panels.insert(alias.to_owned(), *value);
        }
        changes.insert(key.clone(), *value);
    }
    let mut unaffected_consumers = BTreeSet::new();
    if !panels.is_empty() {
        let key = master(&before.occurrences)?.context("missing sheet")?;
        let safe = layers::change(docs, &key, &before.linked_pads, &panels)?;
        for (file, bytes) in docs.iter() {
            if file != source && unaffected::unaffected(file, bytes, &key, &docs[&key], &safe) {
                unaffected_consumers.insert(file.clone());
            }
        }
    }
    let Parsed {
        mut nodes, spans, ..
    } = parse(source, docs)?;
    solve(&mut nodes, &changes, false)?;
    let mut patches = Vec::new();
    let mut moved = BTreeSet::new();
    for (id, after) in &nodes {
        let old = &before.occurrences[id];
        if !changes.is_empty() {
            spans[id].apply(old, after, &mut patches);
        }
        if !old.saved.agrees(after.evaluated) {
            moved.insert(id.clone());
        }
    }
    let native = archive(&docs[source], patches)?;
    docs.insert(source.into(), native);
    Ok(Mutation {
        changes,
        moved,
        unaffected_consumers,
    })
}

fn verify_change(
    before: Report,
    assembly: Report,
    mutation: Mutation,
    changed_files: BTreeMap<String, String>,
) -> Result<EditReport> {
    let Mutation {
        changes,
        moved,
        unaffected_consumers,
    } = mutation;
    ensure!(
        assembly.drivers.keys().eq(before.drivers.keys()),
        "control inventory changed"
    );
    for (key, (old, _)) in &before.drivers {
        let expected = changes.get(key).unwrap_or(old);
        ensure!(
            !changes.contains_key(key) || assembly.drivers[key].0 != *old,
            "requested change at {key} is below the native write precision"
        );
        ensure!(
            (assembly.drivers[key].0 - expected).abs() <= 1e-9,
            "unexpected readback for {key}"
        );
    }
    ensure!(
        changes.is_empty() == changed_files.is_empty(),
        "unmaterialized numeric edit"
    );
    let touched: BTreeSet<_> = moved
        .iter()
        .map(|id| &assembly.occurrences[id].to.file)
        .chain(changed_files.keys())
        .collect();
    let unresolved_followers = assembly
        .opaque_references
        .iter()
        .filter(|r| touched.contains(&r.target_file))
        .map(|r| r.owner.clone())
        .chain(before.unresolved_followers)
        .collect();
    Ok(EditReport {
        base: before.revision,
        assembly,
        changed_files,
        moved,
        unaffected_consumers,
        unresolved_followers,
        pending_rebuild: BTreeSet::new(),
        withdrawn_exports: Vec::new(),
    })
}

fn apply(
    root: &Path,
    source: &str,
    mut project: Project,
    before: Report,
    edits: &Edits,
    out: &Path,
) -> Result<EditReport> {
    let mutation = mutate(source, &mut project.docs, &before, edits)?;
    let assembly = view(&project, source)?;
    let mut replacements = BTreeMap::new();
    let mut changed_files = BTreeMap::new();
    for (name, bytes) in &project.docs {
        let sha = digest(bytes);
        if sha != project.manifest.files[name].sha256 {
            replacements.insert(name.clone(), bytes.as_slice());
            changed_files.insert(name.clone(), sha);
        }
    }
    let mut report = verify_change(before, assembly, mutation, changed_files)?;
    if !report.unresolved_followers.is_empty() {
        report
            .assembly
            .unresolved_followers
            .clone_from(&report.unresolved_followers);
        project
            .manifest
            .pending_owners
            .insert(source.to_owned(), report.unresolved_followers.clone());
    }
    // Traverse edges independently. A master edge proved unaffected does
    // not protect another edge from an actually modified component.
    let sheet = master(&report.assembly.occurrences)?;
    let mut incoming = BTreeMap::<&str, BTreeSet<&str>>::new();
    for link in &project.links.references {
        for dep in link.resolved.iter().chain(&link.candidates) {
            if Some(dep) == sheet.as_ref()
                && link.resolved.as_ref() == Some(dep)
                && report.unaffected_consumers.contains(&link.owner)
            {
                continue;
            }
            incoming.entry(dep).or_default().insert(&link.owner);
        }
    }
    let mut affected: BTreeSet<_> = report.changed_files.keys().cloned().collect();
    let mut pending: Vec<_> = affected.iter().cloned().collect();
    while let Some(item) = pending.pop() {
        let exported = project
            .manifest
            .exports
            .iter()
            .filter(|e| e.from == item)
            .map(|e| e.to.as_str());
        for n in incoming
            .get(item.as_str())
            .into_iter()
            .flatten()
            .copied()
            .chain(exported)
        {
            if affected.insert(n.into()) {
                pending.push(n.into());
            }
        }
    }
    ensure!(
        affected
            .iter()
            .all(|file| !project.docs.contains_key(file) || report.changed_files.contains_key(file)),
        "an unverified direct dependency would be invalidated"
    );
    report.withdrawn_exports = project
        .manifest
        .exports
        .iter()
        .filter(|e| affected.contains(&e.from) || affected.contains(&e.to))
        .cloned()
        .collect();
    snapshot::amend(root, project.manifest, &replacements, &affected, out)?;
    let manifest = snapshot::verify(out, false)?;
    let hash = digest(&json(&manifest)?);
    report.assembly.revision = digest(&json(&(
        report.assembly.schema,
        hash,
        source,
        &report.assembly.drivers,
    ))?);
    report.pending_rebuild = manifest.pending_rebuild;
    Ok(report)
}
