//! Merge edits to exposed literals only. The recipient is never trusted to
//! supply object identity, a filename, or an editable set of its own choosing.
use super::*;
use crate::{freecad_target, fusion, scad_source, sheet, solidcraft};

impl Metadata {
    /// OpenSCAD inputs represent literal source tokens. A change of zero
    /// sign changes those bytes. Other adapters compare numerical quantities.
    pub(super) fn same_input(&self, a: f64, b: f64) -> bool {
        if self.format == "scad" {
            a.to_bits() == b.to_bits()
        } else {
            a == b
        }
    }
}

fn freecad_inputs(input: &str, edited: &str, m: &Metadata) -> Result<Edits> {
    let mut values = Edits::new();
    let mut lines = edited.split_inclusive('\n');
    for before in input.split_inclusive('\n') {
        let after = lines.next().context("truncated program")?;
        if before == after {
            continue;
        }
        let (name, _) = before
            .strip_prefix("rw_")
            .and_then(|s| s.split_once(" = "))
            .context("only generated driver inputs are writable in this view")?;
        ensure!(m.drivers.contains_key(name), "protected field {name}");
        let raw = after
            .strip_prefix(&format!("rw_{name} = "))
            .and_then(|s| s.strip_suffix(";\n"))
            .context("expected a single numeric literal preserving the assignment")?;
        ensure!(raw.len() <= 64, "literal too long");
        let value = raw.parse::<f64>()?;
        ensure!(
            value.is_finite() && values.insert(name.into(), value).is_none(),
            "invalid assignment"
        );
    }
    ensure!(
        lines.next().is_none(),
        "this native-solver projection only permits edits to the declared inputs"
    );
    Ok(values)
}

impl Design {
    fn updated_fc(&self, updates: &Edits) -> Result<(Vec<u8>, Option<Vec<u8>>)> {
        let source = self.get(NATIVE)?;
        let id = &self.meta().id;
        if let Some(sheet) = self.files.get(MASTER) {
            ensure!(updates.len() == 1, "expected one linked layer input");
            let (key, &height) = updates.first_key_value().context("missing layer input")?;
            let (layer, master) = compiler::profile::edit_layer(source, sheet, id, key, height)?;
            Ok((layer, Some(master)))
        } else {
            Ok((compiler::update_bytes(source, id, updates)?, None))
        }
    }

    pub fn revise(self, changes: Edits) -> Result<Self> {
        self.revise_with(changes, None)
    }

    pub fn revise_with(self, changes: Edits, host: Option<&mut NativeHost<'_>>) -> Result<Self> {
        self.apply(changes, host, None)
    }

    pub(super) fn apply(
        self,
        mut changes: Edits,
        host: Option<&mut NativeHost<'_>>,
        local: Option<&str>,
    ) -> Result<Self> {
        ensure!(
            host.is_none() || self.requires_solver(),
            "no native solver route for this design"
        );
        for (key, &value) in &changes {
            ensure!(
                self.meta().drivers.contains_key(key),
                "unknown or protected input {key}"
            );
            ensure!(value.is_finite(), "invalid value for {key}");
        }
        let meta = self.meta();
        changes.retain(|key, v| !meta.same_input(*v, meta.drivers[key].value));
        let previous = self.local_scad()?;
        ensure!(
            local.is_none() || previous.is_some(),
            "this model does not accept recipient code"
        );
        let local = local.or(previous);
        if changes.is_empty() && local == previous {
            return Ok(self);
        }
        if self.is_assembly() {
            let next = self.edit_assembly(&changes)?;
            self.check_readback(&next, &changes)?;
            return Ok(next);
        }
        let m = self.meta();
        let input = self.get(NATIVE)?;
        let mut options = m.options.clone();
        let mut working = None;
        let (native, master) = match m.format.as_str() {
            "fcstd" if changes.is_empty() => (input.to_vec(), self.master()),
            "fcstd" if self.is_derivative() => {
                working = Some(self.solve(&changes, host)?);
                (input.to_vec(), None)
            }
            "fcstd" if self.requires_solver() => (self.solve(&changes, host)?, None),
            "fcstd" => self.updated_fc(&changes)?,
            "scad" => (scad_source::patch(input, &m.source_sha256, &changes)?, None),
            "sc" | "solidcraft" => (solidcraft::patch(input, &changes)?, None),
            "f3d" | "sldprt" if options.feature.is_some() => {
                options.edits_mm.extend(changes.clone());
                (input.to_vec(), None)
            }
            _ => bail!("no writable contract"),
        };
        let next = Self::assemble(
            &m.name,
            native,
            master,
            &m.id,
            options,
            Some(self.revision().into()),
            Complements {
                local,
                working: working.as_deref(),
            },
        )?
        .inherit(&self)?;
        self.check_readback(&next, &changes)?;
        Ok(next)
    }

    pub(super) fn check_readback(&self, next: &Self, changes: &Edits) -> Result<()> {
        let m = self.meta();
        ensure!(
            next.meta().drivers.keys().eq(m.drivers.keys()),
            "edit changed available inputs"
        );
        for (key, slot) in &m.drivers {
            let after = &next.meta().drivers[key];
            ensure!(
                slot.unit == after.unit
                    && slot.scope == after.scope
                    && m.same_input(after.value, changes.get(key).copied().unwrap_or(slot.value)),
                "unexpected readback at {key}"
            );
        }
        for key in [VIEW, CSG, BOUND, PROGRAM] {
            ensure!(
                !self.files.contains_key(key) || next.files.contains_key(key),
                "edit invalidated {key}"
            );
        }
        Ok(())
    }

    /// Re-lift what the host actually saved. Preserve its bytes, including
    /// regenerated caches and stable native identifiers, in the successor.
    pub(super) fn accept_native(&self, bytes: Vec<u8>) -> Result<Self> {
        let m = self.meta();
        ensure!(
            !m.drivers.is_empty() && m.drivers.values().all(|d| d.scope == Authority::Native),
            "this design has no supported native edit contract"
        );
        ensure!(
            !self.files.contains_key(MASTER),
            "edit linked masters through their bound views"
        );
        let next = Self::assemble(
            &m.name,
            bytes,
            None,
            &m.id,
            m.options.clone(),
            Some(self.revision().into()),
            self.complements()?,
        )?
        .inherit(self)?;
        let changes = match m.format.as_str() {
            "fcstd" => {
                let prior: compiler::Revision = self.decode(PROGRAM)?;
                prior.verify_native_edit(&next.decode(PROGRAM)?)?;
                next.meta()
                    .drivers
                    .iter()
                    .map(|(k, d)| (k.clone(), d.value))
                    .collect()
            }
            "scad" => scad_source::accept(self.get(NATIVE)?, next.get(NATIVE)?)?,
            "sc" | "solidcraft" => solidcraft::native_edits(self.get(NATIVE)?, next.get(NATIVE)?)?,
            _ => bail!("no verified native edit route for this document"),
        };
        self.check_readback(&next, &changes)?;
        Ok(next)
    }

    fn scad_body<'a>(&self, bytes: &'a [u8]) -> Result<&'a str> {
        std::str::from_utf8(bytes)?
            .strip_prefix(&format!("// Redwood recipient {}\n", self.revision()))
            .context("stale or foreign OpenSCAD recipient")
    }

    fn managed_edits<'a>(&self, bytes: &'a [u8]) -> Result<(Edits, &'a str)> {
        let text = self.scad_body(bytes)?;
        let raw = self.get(PROGRAM)?;
        let program = self.managed_program()?;
        let (edited, local) = compiler::openscad::read(&program.check()?, &digest(raw), text)?;
        let mut changes = Edits::new();
        for (key, rule) in edited.rules {
            if let compiler::Rule::Input(quantity) = rule {
                ensure!(
                    self.meta().drivers.contains_key(&key),
                    "undeclared driver {key}"
                );
                changes.insert(key, quantity.value());
            }
        }
        Ok((changes, local))
    }

    pub(super) fn scad_changes(&self, bytes: &[u8]) -> Result<Edits> {
        let text = self.scad_body(bytes)?;
        let m = self.meta();
        match m.format.as_str() {
            "fcstd" if self.is_assembly() => self.assembly_program()?.read_panels(text),
            "fcstd" if !self.requires_solver() => Ok(self.managed_edits(bytes)?.0),
            "fcstd" => freecad_inputs(std::str::from_utf8(self.get(VIEW)?)?, text, m),
            "sc" | "solidcraft" => solidcraft::edits(&self.decode(PROGRAM)?, text),
            "sldprt" | "f3d" if self.files.contains_key(BOUND) => {
                crate::construction::edits_bound(&self.decode(BOUND)?, text)
            }
            "f3d" => {
                let feature = m
                    .options
                    .feature
                    .as_deref()
                    .context("unselected Fusion feature")?;
                if matches!(feature, "prefix" | "sequence") {
                    return crate::construction::edits(&self.decode(CSG)?, text);
                }
                let history: fusion::History = self.decode(PROGRAM)?;
                let edited = history.read_edit(feature, text)?;
                let (key, depth) = edited.depth_driver(feature)?;
                Ok(Edits::from([(key, depth)]))
            }
            _ => bail!("no editable OpenSCAD projection"),
        }
    }
    /// A native spreadsheet may normalize the sign of zero when it saves.
    /// Only the source and an explicit assignment can resolve that ambiguity.
    pub(super) fn recipient_changes(&self, mut inputs: Edits) -> Result<Edits> {
        let meta = self.meta();
        for (key, &amount) in &inputs {
            let old = meta
                .drivers
                .get(key)
                .context("unexpected recipient input")?
                .value;
            ensure!(
                amount != old || meta.same_input(amount, old),
                "ambiguous zero sign at {key}. Edit the OpenSCAD source or use --set"
            );
        }
        inputs.retain(|key, amount| *amount != meta.drivers[key].value);
        Ok(inputs)
    }

    /// Only take back an exported view when the current package reproduces
    /// its original receipt. Native CAD applications may have added sidecars.
    pub fn accept(self, dir: &Path) -> Result<Self> {
        self.accept_with(dir, None)
    }

    pub fn accept_with(self, dir: &Path, host: Option<&mut NativeHost<'_>>) -> Result<Self> {
        ensure!(
            host.is_none() || self.requires_solver(),
            "no native solver route for this design"
        );
        let (old, change) = self.read_export(dir, emit::ExportUse::Edit)?;
        let bytes = match change {
            emit::Change::Unchanged => return Ok(self),
            emit::Change::Linked(name, data) => {
                let changes = self.changed_master(&name, &data)?;
                return self.revise(changes);
            }
            emit::Change::File(bytes) => bytes,
        };
        match old.target {
            Target::Original if self.requires_solver() => self.accept_solved(bytes, host),
            Target::Original => self.accept_native(bytes),
            Target::Sheet => {
                let inputs = sheet::inputs(self.revision(), &self.slots(), &bytes)?;
                let changes = self.recipient_changes(inputs)?;
                self.revise_with(changes, host)
            }
            Target::Openscad if self.local_scad()?.is_some() => {
                let (changes, local) = self.managed_edits(&bytes)?;
                self.apply(changes, host, Some(local))
            }
            Target::Openscad => {
                let changes = self.scad_changes(&bytes)?;
                self.revise_with(changes, host)
            }
            Target::Freecad if self.files.contains_key(BOUND) => {
                let model = self.decode(BOUND)?;
                let inputs = freecad_target::bound_inputs(&model, self.revision(), &bytes)?;
                let changes = self.recipient_changes(inputs)?;
                let next = self.revise(changes.clone())?;
                freecad_target::check_bound_projection(&model, &changes, &next.decode(BOUND)?)?;
                Ok(next)
            }
            Target::Freecad => {
                let model = self.decode(CSG)?;
                let changes = freecad_target::edits_scoped(&model, self.revision(), &bytes)?;
                let next = self.revise(changes.clone())?;
                freecad_target::check_projection(&model, &changes, &next.decode(CSG)?)?;
                Ok(next)
            }
            _ => bail!("unsupported input view"),
        }
    }
}
