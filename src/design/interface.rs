//! A receiver only controls some source inputs. Derive this map from the
//! actual lowered document, including its revision and the protected fields.
//! This pass never executes a source, launches a CAD application or writes files.
use super::*;
use crate::{construction, freecad_target, sheet};
use std::collections::BTreeSet;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ViewKind {
    Parameters,
    Geometry,
    FeatureSubset,
}

#[derive(Debug, Serialize)]
pub struct Binding {
    pub driver: Driver,
    /// The recipient's numeric cell or variable name.
    pub field: String,
    pub alias: Option<String>,
    /// Directly driven feature properties wherever the target exposes them.
    pub consumers: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct Interface {
    pub schema: &'static str,
    pub id: String,
    pub revision: String,
    pub target: Target,
    pub kind: ViewKind,
    pub scope: String,
    pub recipient_sha256: String,
    pub requires_loss_opt_in: bool,
    pub requires_solver_on_return: bool,
    pub inputs: BTreeMap<String, Binding>,
    pub omitted_inputs: BTreeMap<String, Driver>,
    pub limits: BTreeMap<String, String>,
}

impl Interface {
    fn bind(
        &mut self,
        key: &str,
        field: String,
        alias: Option<String>,
        consumers: Vec<String>,
        value: f64,
    ) -> Result<()> {
        let driver = self
            .omitted_inputs
            .remove(key)
            .with_context(|| format!("unknown or repeated input {key}"))?;
        ensure!(value == driver.value, "incorrect published value for {key}");
        self.inputs.insert(
            key.into(),
            Binding {
                driver,
                field,
                alias,
                consumers,
            },
        );
        Ok(())
    }
}

impl Design {
    /// The report is an edit contract for this exact output. A listed input
    /// can still fail a model-specific constraint or a native recompute.
    pub fn interface(&self, target: Target) -> Result<Interface> {
        ensure!(
            matches!(target, Target::Freecad | Target::Openscad | Target::Sheet),
            "choose a managed FreeCAD, OpenSCAD or sheet recipient"
        );
        self.replay()
            .context("cannot reproduce the source contract")?;
        let m = self.meta();
        let (bytes, receipt) = self.project(target, false, target != Target::Sheet)?;
        let requires_loss_opt_in =
            target != Target::Sheet && m.limitations.contains_key("partial_projection");
        let sheet_only = target == Target::Sheet
            || (target == Target::Openscad
                && m.format == "fcstd"
                && !self.is_assembly()
                && !self.requires_solver()
                && !self.files.contains_key(MASTER)
                && self
                    .decode::<compiler::Revision>(PROGRAM)?
                    .program
                    .solid
                    .is_none());
        let kind = if sheet_only {
            ViewKind::Parameters
        } else if requires_loss_opt_in || m.options.feature.is_some() {
            ViewKind::FeatureSubset
        } else {
            ViewKind::Geometry
        };
        let mut view = Interface {
            schema: "mcad.interface/1",
            id: m.id.clone(),
            revision: self.revision().into(),
            target,
            kind,
            scope: receipt.scope,
            recipient_sha256: receipt.sha256,
            requires_loss_opt_in,
            requires_solver_on_return: self.requires_solver(),
            inputs: BTreeMap::new(),
            omitted_inputs: m.drivers.clone(),
            limits: m.limitations.clone(),
        };
        match target {
            Target::Freecad => {
                let mapped: BTreeMap<String, freecad_target::Driver> =
                    serde_json::from_value(receipt.validation["drivers"].clone())
                        .context("no editable feature properties on this document")?;
                let mut aliases = BTreeSet::new();
                for (name, d) in mapped {
                    ensure!(
                        m.drivers.get(&name).is_some_and(|v| v.unit == "mm"),
                        "expected a millimetre input at {name}"
                    );
                    ensure!(
                        !d.consumers.is_empty() && aliases.insert(d.alias.clone()),
                        "disconnected or ambiguous cell at {name}"
                    );
                    view.bind(
                        &name,
                        format!("Spreadsheet.{}", d.address),
                        Some(d.alias),
                        d.consumers,
                        d.value_mm,
                    )?;
                }
            }
            Target::Sheet => {
                ensure!(
                    sheet::edits(self.revision(), &self.slots(), &bytes)?.is_empty(),
                    "generated sheet would change source inputs"
                );
                for (index, (key, driver)) in m.drivers.iter().enumerate() {
                    view.bind(
                        key,
                        format!("Spreadsheet.B{}", sheet::input_row(index)),
                        Some(sheet::alias(key)),
                        Vec::new(),
                        driver.value,
                    )?;
                }
            }
            Target::Openscad => {
                ensure!(
                    self.scad_changes(&bytes)?
                        .iter()
                        .all(|(key, value)| m.drivers.get(key).is_some_and(|d| d.value == *value)),
                    "generated OpenSCAD would change source inputs"
                );
                // Only inspect assignments issued by the trusted compiler after
                // replay. Never infer writable authority from arbitrary source text.
                let mut assignments = BTreeMap::new();
                for line in std::str::from_utf8(&bytes)?.lines() {
                    let Some((field, literal)) =
                        line.strip_suffix(';').and_then(|s| s.split_once(" = "))
                    else {
                        continue;
                    };
                    if field.starts_with("rw_")
                        && let Ok(value) = literal.parse::<f64>()
                    {
                        ensure!(
                            assignments.insert(field, value).is_none(),
                            "duplicate input {field}"
                        );
                    }
                }
                let assembly = self.is_assembly();
                let mapped = matches!(m.format.as_str(), "sldprt" | "f3d")
                    && (self.files.contains_key(BOUND) || self.files.contains_key(CSG));
                for key in m.drivers.keys() {
                    let field = if assembly {
                        let Some(alias) = key.strip_prefix("master.") else {
                            continue;
                        };
                        format!("rw_{alias}")
                    } else if mapped {
                        construction::input_alias(key)
                    } else {
                        format!("rw_{key}")
                    };
                    if let Some(value) = assignments.remove(field.as_str()) {
                        view.bind(key, field, None, Vec::new(), value)?;
                    }
                }
            }
            _ => unreachable!(),
        }
        let unique = view
            .inputs
            .values()
            .map(|b| &b.field)
            .collect::<BTreeSet<_>>();
        ensure!(
            unique.len() == view.inputs.len(),
            "repeated recipient field"
        );
        Ok(view)
    }
}
