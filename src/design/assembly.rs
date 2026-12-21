//! Keep placements and dimensions attached to the exact native documents
//! that own them. Shared definitions are rewritten once per part file.
use super::*;
use crate::assembly as mates;
use std::collections::BTreeSet;

fn documents(files: &Files, origin: &Origin) -> Result<mates::Files> {
    ensure!(
        origin.master.is_none(),
        "unexpected layer master in an assembly"
    );
    let mut docs = mates::Files::new();
    for (path, hash) in &origin.attachments {
        let bytes = files
            .get(&project::blob(hash))
            .context("missing assembly attachment")?;
        docs.insert(path.clone(), bytes.clone());
    }
    docs.insert(
        origin.source.clone(),
        files.get(NATIVE).context("missing assembly root")?.clone(),
    );
    Ok(docs)
}

pub(super) fn bind(m: &mut Metadata, files: &mut Files, origin: &Origin) -> Result<()> {
    if m.format != "fcstd" || origin.master.is_some() || !mates::candidate(&files[NATIVE]) {
        ensure!(
            origin.unresolved_followers.is_empty(),
            "script dependency without a bound assembly"
        );
        return Ok(());
    }
    let docs = documents(files, origin)?;
    let report = match mates::inspect_files(&origin.source, &docs) {
        Ok(report) => report,
        Err(error) if origin.unresolved_followers.is_empty() => {
            limit(m, "assembly", error);
            return Ok(());
        }
        Err(error) => return Err(error.context("cannot reattach scripted dependencies")),
    };
    ensure!(
        m.drivers.is_empty(),
        "assembly overlaps another editing contract"
    );
    if !origin.unresolved_followers.is_empty() {
        let scripted = report
            .scripted_objects
            .get(&origin.source)
            .context("missing scripted owners")?;
        ensure!(
            origin.unresolved_followers.is_subset(scripted),
            "unknown scripted owner"
        );
        m.limitations.insert(
            "pending_rebuild".into(),
            format!(
                "{} scripted attachments require native review. See origin.unresolved_followers.",
                origin.unresolved_followers.len()
            ),
        );
    }
    m.limitations.remove("authoring");
    m.limitations.remove("saved_variables");
    m.limitations.insert("assembly".into(), format!(
        "{} rigid occurrences. {} saved references on scripted objects. Scripts were not executed. Saved support frames require a separate check after topology changes.",
        report.occurrences.len(), report.opaque_references.len()));
    // Cached whole-assembly solids would include any unchanged scripted parts.
    m.targets.remove(&Target::Step);
    files.remove(SOLID);
    files.remove("geometry-report.json");
    for (key, (value, unit)) in &report.drivers {
        lift::slot(m, key, *value, unit, Authority::Assembly)?;
    }
    insert(files, PROGRAM, &report)?;
    route(
        m,
        Target::Program,
        "Root placements, support references, dependent panels and unresolved scripted relationships",
    );
    if !m.drivers.is_empty() && m.drivers.len() <= 4096 {
        route(
            m,
            Target::Sheet,
            "Assembly offsets and validated master dimensions. No geometry",
        );
    }
    match report.panels() {
        Ok(view) => {
            let panels: BTreeSet<_> = report
                .linked_pads
                .values()
                .flat_map(|d| d.occurrences.iter())
                .collect();
            let note = format!(
                "{} of {} panel and component occurrences. Only the represented master thicknesses are writable. Scripted hardware stays in the source files.",
                panels.len(),
                report.occurrences.len()
            );
            m.limitations
                .insert("partial_projection".into(), note.clone());
            files.insert(VIEW.into(), view.into_bytes());
            route(m, Target::Openscad, note);
        }
        Err(e) => limit(m, "panels", e),
    }
    Ok(())
}

impl Design {
    pub(super) fn is_assembly(&self) -> bool {
        self.meta()
            .drivers
            .values()
            .any(|d| d.scope == Authority::Assembly)
    }

    pub(super) fn assembly_program(&self) -> Result<mates::Report> {
        let origin = self
            .meta()
            .origin
            .as_ref()
            .context("missing bound assembly")?;
        let report = mates::inspect_files(&origin.source, &documents(&self.files, origin)?)?;
        ensure!(
            json(&report)? == self.get(PROGRAM)?,
            "assembly evidence changed"
        );
        Ok(report)
    }

    pub(super) fn changed_master(&self, name: &str, incoming: &[u8]) -> Result<Edits> {
        let origin = self
            .meta()
            .origin
            .as_ref()
            .context("missing bound assembly")?;
        let path = name
            .strip_prefix("source/")
            .context("expected an assembly source")?;
        mates::read_master_files(
            &origin.source,
            &documents(&self.files, origin)?,
            path,
            incoming,
        )
    }

    pub(super) fn edit_assembly(&self, changes: &Edits) -> Result<Self> {
        let meta = self.meta();
        let mut origin = meta.origin.clone().context("assembly needs a checkout")?;
        let mut docs = documents(&self.files, &origin)?;
        let result = mates::edit_files(&origin.source, &mut docs, changes)?;
        ensure!(
            result
                .pending_rebuild
                .iter()
                .all(|name| name == &origin.source),
            "unsupported pending component"
        );
        origin
            .unresolved_followers
            .extend(result.unresolved_followers);
        let native = docs
            .remove(&origin.source)
            .context("edited assembly missing")?;
        ensure!(
            docs.keys().eq(origin.attachments.keys()),
            "changed assembly paths"
        );
        let mut attachments = Files::new();
        for (name, bytes) in docs {
            let sha = digest(&bytes);
            attachments.entry(project::blob(&sha)).or_insert(bytes);
            origin.attachments.insert(name, sha);
        }
        let next = Self::build(
            &meta.name,
            native,
            None,
            &meta.id,
            meta.options.clone(),
            Some(self.revision().into()),
        )?
        .attach(origin, attachments)?;
        ensure!(
            next.get(PROGRAM)? == json(&result.assembly)?,
            "assembly did not rebind identically"
        );
        Ok(next)
    }
}
