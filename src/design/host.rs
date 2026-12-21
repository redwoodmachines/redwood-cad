//! Native execution is an operator capability. A source, receipt or package
//! cannot opt in to launching a program or select the verifier path.
use super::*;
use serde_json::Value;

pub struct NativeHost<'a> {
    runner: &'a Path,
    evidence: Option<Value>,
}

impl<'a> NativeHost<'a> {
    pub fn new(runner: &'a Path) -> Result<Self> {
        ensure!(
            runner.is_absolute(),
            "provide the absolute path to a trusted native verifier"
        );
        Ok(Self {
            runner,
            evidence: None,
        })
    }

    /// Execution-specific measurements are kept outside the revision hash.
    pub fn evidence(&self) -> Option<&Value> {
        self.evidence.as_ref()
    }
}

/// The basic sketch and spreadsheet contracts take priority. More complex
/// graphs need explicit host support, even when an offline view is available.
pub(super) fn discover(m: &mut Metadata, files: &mut Files, bytes: &[u8]) -> Result<()> {
    let basic = match compiler::prismatic::lift(&m.id, bytes) {
        Ok(program) => {
            return publish(
                m,
                files,
                &program,
                &program.drivers_mm,
                &program.terminal,
                program.openscad(),
            );
        }
        Err(reason) => reason,
    };
    let shell = match compiler::prismatic::shell::lift(&m.id, bytes) {
        Ok(program) => {
            m.limitations.insert("shell_projection".into(), "OpenSCAD receives affine dimensions and polygonal bores. FreeCAD retains the feature history, sketch constraints and topology references. A headless rebuild may migrate subelement names or omit appearance and preview data.".into());
            return publish(
                m,
                files,
                &program,
                &program.drivers_mm,
                &program.terminal,
                program.openscad(),
            );
        }
        Err(reason) => reason,
    };
    let program =
        match compiler::varsets::lift(&m.id, bytes) {
            Ok(program) => program,
            Err(cuts) => return drill(m, files, bytes, None).with_context(|| {
                format!(
                    "prismatic ({basic:#}), shell ({shell:#}) and linked cuts ({cuts:#}) declined"
                )
            }),
        };
    m.limitations
        .insert("partial_projection".into(), program.limitations.join(" "));
    if !program.frozen_bodies.is_empty() {
        m.limitations
            .insert("frozen_bodies".into(), program.frozen_bodies.join(", "));
    }
    publish(
        m,
        files,
        &program,
        &program.drivers_mm,
        &program.terminal,
        program.openscad(),
    )
}

/// The unmodified project file may have external references or interactive
/// objects. Only the validated, isolated derivative may reach the solver.
pub(super) fn drill(
    m: &mut Metadata,
    files: &mut Files,
    source: &[u8],
    working: Option<&[u8]>,
) -> Result<()> {
    let program = compiler::varsets::drill::lift(&m.id, source, working)?;
    ensure!(
        program.source_sha256 == m.source_sha256 && !program.drivers.is_empty(),
        "unbound drill program"
    );
    for (name, driver) in &program.drivers {
        lift::slot(
            m,
            name,
            driver.value,
            &driver.unit,
            Authority::FreecadDerivative,
        )?;
    }
    let scope = program.limitations.join(" ");
    m.limitations
        .insert("partial_projection".into(), scope.clone());
    m.limitations.insert("native_solver".into(), "A FreeCAD rebuild affects only an isolated document. The source, its external dependencies and its original observations stay frozen. No check-in to the originating project.".into());
    m.targets.remove(&Target::Step);
    if let Some(data) = working {
        ensure!(
            program.working_sha256 == digest(data),
            "working document mismatch"
        );
        files.insert(WORKING.into(), data.to_vec());
        route(
            m,
            Target::Working,
            "Isolated FreeCAD derivative. External references and interactive objects are excluded. The native source is unchanged.",
        );
    }
    let view = program.openscad()?;
    insert(files, PROGRAM, &program)?;
    files.insert(VIEW.into(), view.into_bytes());
    route(m, Target::Openscad, scope);
    Ok(())
}

fn publish(
    meta: &mut Metadata,
    files: &mut Files,
    program: &impl Serialize,
    drivers: &Edits,
    terminal: &str,
    projection: Result<String>,
) -> Result<()> {
    ensure!(!drivers.is_empty(), "no independent native inputs");
    for (key, &value) in drivers {
        lift::slot(meta, key, value, "mm", Authority::FreecadSolver)?;
    }
    insert(files, PROGRAM, program)?;
    meta.limitations.insert("native_solver".into(), format!(
        "Candidate inputs for {terminal}. A saved shape can hide a broken sketch. Changes require --freecad-runner, the native solver, verified shape caches and a successful save and reopen."));
    match projection {
        Ok(view) => {
            files.insert(VIEW.into(), view.into_bytes());
            let scope = meta.limitations.get("partial_projection").cloned().unwrap_or_else(||
                format!("Editable geometry for {terminal}. Derived contours use inscribed segments. FreeCAD must validate any returned edit."));
            route(meta, Target::Openscad, scope);
        }
        Err(e) => limit(meta, "openscad", e),
    }
    Ok(())
}

impl Design {
    // Dispatch only after replaying the program from the archived native source.
    // The caller supplies the host. An archive cannot name an executable.
    fn solver_contract(&self) -> Result<Solver> {
        self.replay()?;
        let program = self.decode::<Value>(PROGRAM)?;
        match program["schema"].as_str() {
            Some("mcad.prismatic/1") => Ok(Solver::Prismatic),
            Some("mcad.shell/1") => Ok(Solver::Shell),
            Some("mcad.drill-array/1") => Ok(Solver::Drill),
            Some("mcad.varset-cuts/1") => Ok(Solver::LinkedCuts),
            _ => bail!("no native solver contract for this program"),
        }
    }

    pub fn requires_solver(&self) -> bool {
        self.meta().drivers.values().any(|d| {
            matches!(
                d.scope,
                Authority::FreecadSolver | Authority::FreecadDerivative
            )
        })
    }

    pub(super) fn is_derivative(&self) -> bool {
        self.meta()
            .drivers
            .values()
            .any(|d| d.scope == Authority::FreecadDerivative)
    }

    pub(super) fn solve(
        &self,
        changes: &Edits,
        host: Option<&mut NativeHost<'_>>,
    ) -> Result<Vec<u8>> {
        let host =
            host.context("these inputs require --freecad-runner and a trusted FreeCAD runtime")?;
        let m = self.meta();
        let source = self.get(NATIVE)?;
        let (updated, report) = match self.solver_contract()? {
            Solver::Drill => {
                let (data, audit) = compiler::varsets::drill::update(
                    &m.id,
                    source,
                    self.complements()?.working,
                    changes,
                    host.runner,
                )?;
                (data, serde_json::to_value(audit)?)
            }
            Solver::Prismatic => {
                let (data, audit) =
                    compiler::prismatic::update(&m.id, source, changes, host.runner)?;
                (data, serde_json::to_value(audit)?)
            }
            Solver::Shell => {
                let (data, audit) =
                    compiler::prismatic::shell::update(&m.id, source, changes, host.runner)?;
                (data, serde_json::to_value(audit)?)
            }
            Solver::LinkedCuts => {
                let (data, audit) = compiler::varsets::update(&m.id, source, changes, host.runner)?;
                (data, serde_json::to_value(audit)?)
            }
        };
        host.evidence = Some(report);
        Ok(updated)
    }

    pub(super) fn accept_solved(
        &self,
        bytes: Vec<u8>,
        host: Option<&mut NativeHost<'_>>,
    ) -> Result<Self> {
        let host = host.context("supply --freecad-runner to verify the native save")?;
        let m = self.meta();
        ensure!(!self.files.contains_key(MASTER), "unexpected linked master");
        let source = self.get(NATIVE)?;
        let (changes, report) = match self.solver_contract()? {
            Solver::Drill => {
                bail!("this isolated working copy cannot overwrite the native project")
            }
            Solver::Prismatic => {
                let (edits, audit) =
                    compiler::prismatic::accept(&m.id, source, &bytes, host.runner)?;
                (edits, serde_json::to_value(audit)?)
            }
            Solver::Shell => {
                let (edits, audit) =
                    compiler::prismatic::shell::accept(&m.id, source, &bytes, host.runner)?;
                (edits, serde_json::to_value(audit)?)
            }
            Solver::LinkedCuts => {
                let audit = compiler::varsets::accept_native(&m.id, source, &bytes, host.runner)?;
                let program = compiler::varsets::lift(&m.id, &bytes)?;
                (program.drivers_mm, serde_json::to_value(audit)?)
            }
        };
        let next = Self::build(
            &m.name,
            bytes,
            None,
            &m.id,
            m.options.clone(),
            Some(self.revision().into()),
        )?
        .inherit(self)?;
        self.check_readback(&next, &changes)?;
        host.evidence = Some(report);
        Ok(next)
    }
}

enum Solver {
    Drill,
    Prismatic,
    Shell,
    LinkedCuts,
}
