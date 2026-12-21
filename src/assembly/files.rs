//! Pure in-memory binding for a .mcad package. Paths are original Git keys,
//! never local file lookups. The caller retains the package's own provenance.
use super::*;
use roxmltree::Document;

/// A cheap dispatch hint. Only inspect_files can validate a candidate.
pub fn candidate(bytes: &[u8]) -> bool {
    bytes.starts_with(b"PK")
        && freecad::xml(bytes).is_ok_and(|x| {
            x.contains("App::Link") && x.contains("AssemblyType") && x.contains("AttachmentOffset")
        })
}

struct Inventory {
    hashes: BTreeMap<String, String>,
    references: BTreeMap<String, BTreeSet<String>>,
}

impl Inventory {
    fn read(source: &str, docs: &Files) -> Result<Self> {
        ensure!(
            docs.contains_key(source) && docs.len() <= 1024,
            "missing assembly or inventory too large"
        );
        let mut total = 0usize;
        let mut hashes = BTreeMap::new();
        let mut references = BTreeMap::new();
        let mut folded = BTreeSet::new();
        for (name, bytes) in docs {
            snapshot::validate(name)?;
            ensure!(
                folded.insert(name.to_ascii_lowercase()),
                "case-ambiguous package path {name}"
            );
            ensure!(
                name.to_ascii_lowercase().ends_with(".fcstd"),
                "unsupported component {name}"
            );
            total = total
                .checked_add(bytes.len())
                .context("file size overflow")?;
            ensure!(total <= 1 << 30, "assembly input budget exceeded");
            hashes.insert(name.clone(), digest(bytes));
            let xml = freecad::xml(bytes)?;
            let doc = Document::parse(&xml)?;
            let mut links = BTreeSet::new();
            for raw in doc
                .descendants()
                .filter(|n| n.has_tag_name("XLink"))
                .filter_map(|n| n.attribute("file"))
                .filter(|v| !v.is_empty())
            {
                let path = dependencies::normalize(name, raw, 0).map_err(|status| {
                    anyhow::anyhow!("{status:?} attachment {raw:?} from {name}")
                })?;
                ensure!(
                    docs.contains_key(&path),
                    "missing exact attachment {path} from {name}"
                );
                links.insert(path);
            }
            references.insert(name.clone(), links);
        }
        let mut pending = vec![source];
        let mut reached = BTreeSet::new();
        while let Some(file) = pending.pop() {
            if reached.insert(file) {
                pending.extend(references[file].iter().map(String::as_str));
            }
        }
        ensure!(
            reached.len() == docs.len(),
            "unreachable assembly attachment"
        );
        Ok(Self { hashes, references })
    }
    fn report(&self, source: &str, docs: &Files) -> Result<Report> {
        let key = digest(&json(&("mcad.assembly.files/1", source, &self.hashes))?);
        observe(source, docs, &key, BTreeSet::new())
    }
}

/// Decode the exact transitive set, including the root. Scripts stay inert.
pub fn inspect_files(source: &str, docs: &Files) -> Result<Report> {
    Inventory::read(source, docs)?.report(source, docs)
}

/// Decode the one changed master of a verified original export. The caller
/// checks the package receipt and requires every other member to be unchanged.
pub fn read_master_files(
    source: &str,
    docs: &Files,
    changed_path: &str,
    edited: &[u8],
) -> Result<Edits> {
    let report = inspect_files(source, docs)?;
    let name = master(&report.occurrences)?.context("missing assembly master")?;
    ensure!(
        name == changed_path,
        "only the verified native master can supply this edit"
    );
    layers::master_delta(&docs[&name], edited, &report)
}

/// Preserve every attachment and native path. Stage changes privately until
/// all binding, shape, placement and readback checks have succeeded. Opaque
/// scripted followers are explicitly reported for a trusted native rebuild.
pub fn edit_files(source: &str, docs: &mut Files, edits: &Edits) -> Result<EditReport> {
    let original = Inventory::read(source, docs)?;
    let before = original.report(source, docs)?;
    let mut staged = docs.clone();
    let mutation = mutate(source, &mut staged, &before, edits)?;
    let next = Inventory::read(source, &staged)?;
    ensure!(
        original.references == next.references,
        "attachment graph changed"
    );
    let changed = next
        .hashes
        .iter()
        .filter(|(path, sha)| original.hashes[*path] != **sha)
        .map(|(path, sha)| (path.clone(), sha.clone()))
        .collect();
    let mut result = verify_change(before, next.report(source, &staged)?, mutation, changed)?;
    let sheet = master(&result.assembly.occurrences)?;
    for (owner, dependencies) in next.references {
        if result.changed_files.contains_key(&owner) {
            continue;
        }
        for path in dependencies {
            if result.changed_files.contains_key(&path) {
                ensure!(
                    sheet.as_ref() == Some(&path) && result.unaffected_consumers.contains(&owner),
                    "unverified dependent {owner} of changed attachment {path}"
                );
            }
        }
    }
    if !result.unresolved_followers.is_empty() {
        result.pending_rebuild.insert(source.to_owned());
    }
    *docs = staged;
    Ok(result)
}
