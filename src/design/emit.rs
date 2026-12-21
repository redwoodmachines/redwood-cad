//! Projections are delivered with a revision-bound receipt. A preflight failure
//! leaves no output. Writers never overwrite the originating CAD document.
use super::*;
use crate::{exchange, freecad_target, mesh::portable, sheet, snapshot};
use serde_json::Value;

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Export {
    pub schema: String,
    pub id: String,
    pub revision: String,
    pub target: Target,
    pub file: String,
    pub sha256: String,
    pub scope: String,
    pub validation: Value,
}
const RECEIPT: &str = "export.json";

pub(super) enum ExportUse {
    Verify,
    Edit,
}

pub(super) enum Change {
    Unchanged,
    File(Vec<u8>),
    Linked(String, Vec<u8>),
}

// Names come from the regenerated projection or its validated project map.
// Check parent directories from the root down before reading any linked file.
fn read_member(root: &Path, name: &str) -> Result<Vec<u8>> {
    snapshot::validate(name)?;
    let mut path = root.to_path_buf();
    for component in name.split('/') {
        ensure!(
            fs::symlink_metadata(&path)?.is_dir(),
            "expected an ordinary directory at {}",
            path.display()
        );
        path.push(component);
    }
    load(&path)
}

impl Design {
    pub(super) fn project(
        &self,
        target: Target,
        allow_unmeasured: bool,
        allow_lossy: bool,
    ) -> Result<(Vec<u8>, Export)> {
        let meta = self.meta();
        let scope = meta.targets.get(&target).with_context(|| {
            format!("no {target:?} route for this revision; inspect its targets and limitations")
        })?;
        ensure!(
            !allow_unmeasured || target == Target::Step,
            "--allow-unmeasured applies to STEP only"
        );
        ensure!(
            !allow_lossy
                || matches!(
                    target,
                    Target::Stl
                        | Target::ThreeMf
                        | Target::ThreeMfAssembly
                        | Target::Openscad
                        | Target::Freecad
                        | Target::Working
                ),
            "invalid loss opt-in for this target"
        );
        let mut report = Value::Null;
        let (filename, bytes) = match target {
            Target::Working => {
                ensure!(
                    allow_lossy && self.is_derivative(),
                    "working copy excludes original external references, requires --allow-lossy"
                );
                self.replay()?;
                report = serde_json::json!({"immutable_source_sha256":meta.source_sha256,
                    "working_sha256":meta.members[WORKING].sha256,"native_writeback":false});
                (WORKING.into(), self.get(WORKING)?.to_vec())
            }
            Target::Original if meta.origin.is_some() => {
                let origin = meta.origin.as_ref().context("missing checkout")?;
                let companions: std::collections::BTreeMap<_, _> = origin
                    .companions()
                    .into_iter()
                    .map(|(path, name)| (path, &meta.members[&name]))
                    .collect();
                report = serde_json::json!({"snapshot_sha256":origin.snapshot_sha256,"companions":companions});
                (
                    format!("source/{}", origin.source),
                    self.get(NATIVE)?.to_vec(),
                )
            }
            Target::Original => {
                if let Some(master) = meta.members.get(MASTER) {
                    report = serde_json::json!({"companion":{"file": MASTER, "bytes":master.bytes, "sha256":master.sha256}});
                }
                (
                    format!(
                        "{}/{}",
                        if self.files.contains_key(MASTER) {
                            "layer"
                        } else {
                            "source"
                        },
                        meta.name
                    ),
                    self.get(NATIVE)?.to_vec(),
                )
            }
            Target::Observations => {
                // The digest of this measurement is specific to the run.
                // Never use it to determine the identity of an authored edit.
                let bytes = if meta.limitations.contains_key("observations") {
                    self.get(OBSERVATIONS)?.to_vec()
                } else {
                    let evaluated = crate::interpret(
                        Path::new(&meta.name),
                        self.get(NATIVE)?,
                        meta.options.assume_mm,
                    )?;
                    let raw = json(&evaluated)?;
                    ensure!(
                        json(&quality::structural(evaluated))? == self.get(OBSERVATIONS)?,
                        "observed structure changed since import"
                    );
                    raw
                };
                report = serde_json::json!({"source_sha256":meta.source_sha256,
                    "decoder":env!("CARGO_PKG_VERSION"),"arch":std::env::consts::ARCH,
                    "os":std::env::consts::OS,"authoritative_for_edits":false});
                (OBSERVATIONS.into(), bytes)
            }
            Target::Program => (PROGRAM.into(), self.get(PROGRAM)?.to_vec()),
            Target::Sheet => (
                "drivers.FCStd".into(),
                sheet::emit(self.revision(), &self.slots())?,
            ),
            Target::Openscad => {
                ensure!(
                    allow_lossy || !meta.limitations.contains_key("partial_projection"),
                    "only a subset of the native operations can be projected; see limitations and pass --allow-lossy to request that subset"
                );
                let mut bytes = format!("// Redwood recipient {}\n", self.revision()).into_bytes();
                bytes.extend_from_slice(self.get(VIEW)?);
                (VIEW.into(), bytes)
            }
            Target::Freecad => {
                ensure!(
                    allow_lossy || !meta.limitations.contains_key("partial_projection"),
                    "only a subset of native operations can be projected; review limitations and pass --allow-lossy"
                );
                let (bytes, check) = if self.files.contains_key(BOUND) {
                    freecad_target::emit_bound_scoped(&self.decode(BOUND)?, self.revision())?
                } else {
                    freecad_target::emit_scoped(&self.decode(CSG)?, self.revision())?
                };
                report = serde_json::to_value(check)?;
                ("design.FCStd".into(), bytes)
            }
            Target::Step => {
                let (bytes, check) = exchange::step(self.get(SOLID)?, allow_unmeasured)?;
                report = serde_json::to_value(check)?;
                ("model.step".into(), bytes)
            }
            Target::Stl | Target::ThreeMf | Target::ThreeMfAssembly => {
                let mode = match target {
                    Target::Stl => "stl",
                    Target::ThreeMfAssembly => "3mf-assembly",
                    _ => "3mf",
                };
                let (bytes, check) = portable::emit(self.get(MESH)?, mode, allow_lossy)?;
                let ext = &check.format;
                report = serde_json::to_value(&check)?;
                (format!("model.{ext}"), bytes)
            }
        };
        // Check the actual numeric cells before issuing an editable view.
        // A writer that drops a signed zero cannot represent the source token.
        if meta.format == "scad" && meta.drivers.values().any(|driver| driver.value == 0.) {
            let inputs = match target {
                Target::Sheet => Some(sheet::inputs(self.revision(), &self.slots(), &bytes)?),
                Target::Freecad => Some(freecad_target::bound_inputs(
                    &self.decode(BOUND)?,
                    self.revision(),
                    &bytes,
                )?),
                _ => None,
            };
            if let Some(inputs) = inputs {
                ensure!(
                    self.recipient_changes(inputs)?.is_empty(),
                    "generated view alters OpenSCAD inputs"
                );
            }
        }
        let receipt = Export {
            schema: "mcad.export/1".into(),
            id: meta.id.clone(),
            revision: self.revision().into(),
            target,
            file: filename,
            sha256: digest(&bytes),
            scope: scope.clone(),
            validation: report,
        };
        Ok((bytes, receipt))
    }
    pub fn export(
        &self,
        target: Target,
        out: &Path,
        allow_unmeasured: bool,
        allow_lossy: bool,
    ) -> Result<Export> {
        let (bytes, receipt) = self.project(target, allow_unmeasured, allow_lossy)?;
        snapshot::create_dir(out, |dir| {
            snapshot::write(dir, &receipt.file, &bytes)?;
            if target == Target::Original {
                if let Some(origin) = &self.meta().origin {
                    for (name, key) in origin.companions() {
                        snapshot::write(dir, &name, self.get(&key)?)?;
                    }
                } else if let Some(master) = self.files.get(MASTER) {
                    snapshot::write(dir, MASTER, master)?;
                }
            }
            snapshot::write(dir, RECEIPT, &json(&receipt)?)
        })?;
        Ok(receipt)
    }

    /// Reproduce the exported bytes and receipt for this exact revision,
    /// including linked sources. Unmanaged application sidecars are ignored.
    /// A verified projection can still have the losses listed in its receipt.
    pub fn verify_export(&self, dir: &Path) -> Result<Export> {
        self.replay()?;
        let (receipt, change) = self.read_export(dir, ExportUse::Verify)?;
        match change {
            Change::Unchanged => Ok(receipt),
            Change::File(_) => bail!("exported file changed: {}", receipt.file),
            Change::Linked(name, _) => bail!("changed linked file {name}"),
        }
    }

    /// Validate the exact issued receipt before inspecting the return. Never
    /// take a path or an editable field from the supplied receipt.
    pub(super) fn read_export(&self, dir: &Path, usage: ExportUse) -> Result<(Export, Change)> {
        let raw = read_member(dir, RECEIPT)?;
        let issued: Export = serde_json::from_slice(&raw)?;
        ensure!(
            issued.id == self.meta().id && issued.revision == self.revision(),
            "stale or foreign export"
        );
        let target = issued.target;
        if matches!(usage, ExportUse::Edit) {
            ensure!(
                matches!(
                    target,
                    Target::Sheet | Target::Freecad | Target::Openscad | Target::Original
                ),
                "only native source, driver sheets and managed programs can supply edits"
            );
        }
        // A receipt can request a replay of an explicitly limited view.
        // Its regenerated record must still declare exactly the same losses.
        let unmeasured = target == Target::Step && issued.validation["fully_measured"] == false;
        let lossy = match target {
            Target::Stl | Target::ThreeMf | Target::ThreeMfAssembly => issued.validation["losses"]
                .as_array()
                .is_some_and(|losses| !losses.is_empty()),
            Target::Freecad | Target::Openscad => {
                self.meta().limitations.contains_key("partial_projection")
            }
            Target::Working => self.is_derivative(),
            _ => false,
        };
        let (original, expected) = self.project(target, unmeasured, lossy)?;
        ensure!(
            raw == json(&expected)?,
            "export cannot be reproduced from this revision"
        );
        let bytes = read_member(dir, &expected.file)?;
        let mut change = if bytes == original {
            Change::Unchanged
        } else {
            Change::File(bytes)
        };
        if target == Target::Original {
            if let Some(origin) = &self.meta().origin {
                for (name, key) in origin.companions() {
                    let data = read_member(dir, &name)?;
                    if data != self.get(&key)? {
                        ensure!(
                            self.is_assembly() && matches!(change, Change::Unchanged),
                            "unexpected change to linked file {name}"
                        );
                        change = Change::Linked(name, data);
                    }
                }
            } else if let Some(master) = self.files.get(MASTER) {
                ensure!(
                    read_member(dir, MASTER)? == *master,
                    "changed linked master"
                );
            }
        }
        Ok((expected, change))
    }
}
