use anyhow::{Context, Result, ensure};
use clap::{Parser, Subcommand};
use redwood_cad::{
    assembly, dependencies,
    design::{Design, NativeHost, Options, Target},
    interpret, json, load,
    model::Document,
    recognition::Evidence,
    review, snapshot,
};
use std::{
    collections::BTreeMap,
    io::{Write, stdout},
    path::{Path, PathBuf},
};

#[derive(Parser)]
#[command(version, about)]
struct Cli {
    #[command(subcommand)]
    command: Task,
}

#[derive(Subcommand)]
enum Task {
    /// Package one CAD source and its supported views in a .mcad design.
    Import {
        source: PathBuf,
        #[arg(long)]
        id: String,
        #[arg(long)]
        out: PathBuf,
        /// Explicitly supply a FreeCAD layer's master spreadsheet.
        #[arg(long)]
        master: Option<PathBuf>,
        /// Select a listed feature, such as Fusion "stock" or a SOLIDWORKS part "profile".
        #[arg(long)]
        feature: Option<String>,
        /// Interpret unitless STL, BREP or OpenSCAD coordinates in millimetres.
        #[arg(long)]
        assume_mm: bool,
    },
    /// Show a design's exposed inputs, available routes, checksums and limits.
    Describe { design: PathBuf },
    /// Verify an unedited export and all managed companion files against its design.
    VerifyExport { design: PathBuf, directory: PathBuf },
    /// Rebuild a SolidCraft source in the trusted native CLI and check every evaluated body.
    Rebuild {
        design: PathBuf,
        /// Absolute path to the trusted SolidCraft CLI on macOS.
        #[arg(long)]
        solidcraft_runner: PathBuf,
    },
    /// Trace writable inputs to recipient cells or literals, including omitted controls.
    Interface {
        design: PathBuf,
        #[arg(long, value_enum)]
        to: Target,
    },
    /// Check direct and transitive CAD references against the exact Git paths.
    Dependencies {
        tree: PathBuf,
        #[arg(long)]
        project: Option<String>,
    },
    /// Inspect or change a snapshot's supported Assembly4 attachments and linked panels.
    Mates {
        tree: PathBuf,
        /// Exact assembly path relative to the snapshot's sources directory.
        source: String,
        /// Change one or more exposed placement or thickness inputs.
        #[arg(long, group = "action", requires = "out", value_name = "KEY=NUMBER")]
        set: Vec<String>,
        /// Write a FreeCAD spreadsheet bound to this snapshot.
        #[arg(
            long,
            group = "action",
            value_name = "FILE.FCStd",
            conflicts_with = "out"
        )]
        sheet: Option<PathBuf>,
        /// Write an OpenSCAD view of the supported linked panels.
        #[arg(
            long,
            group = "action",
            value_name = "FILE.scad",
            conflicts_with = "out"
        )]
        panels: Option<PathBuf>,
        /// Read back an edited spreadsheet or panel projection.
        #[arg(long, group = "action", requires = "out", value_name = "FILE")]
        from: Option<PathBuf>,
        /// Take a verified dimension edit from a native FreeCAD master.
        #[arg(long, group = "action", requires_all = ["out", "base"], value_name = "FILE.FCStd")]
        master_edit: Option<PathBuf>,
        /// Bind a native master edit to the inspected assembly revision.
        #[arg(long, requires = "master_edit", value_name = "REVISION")]
        base: Option<String>,
        /// Create a new snapshot for edited native files.
        #[arg(long, requires = "action", value_name = "TREE")]
        out: Option<PathBuf>,
    },
    /// Package a source and all its recorded dependencies from a snapshot.
    Checkout {
        tree: PathBuf,
        source: String,
        #[arg(long)]
        id: String,
        #[arg(long)]
        master: Option<String>,
        #[arg(long)]
        project: Option<String>,
        #[arg(long)]
        feature: Option<String>,
        #[arg(long)]
        out: PathBuf,
    },
    /// Preview a snapshot update from a single checked-out edit or merge.
    CheckIn {
        tree: PathBuf,
        design: PathBuf,
        /// Write a new snapshot after validation. Omit for preview.
        #[arg(long)]
        out: Option<PathBuf>,
        /// Keep invalidated derivatives marked for rebuild and withdraw affected export links.
        #[arg(long, requires = "out")]
        allow_stale: bool,
        /// Verify a solver-backed FreeCAD child using an operator-selected absolute path.
        #[arg(long)]
        freecad_runner: Option<PathBuf>,
    },
    /// Compare two .mcad revisions of one design, including driver and route changes.
    Delta { before: PathBuf, after: PathBuf },
    /// Merge compatible edits from two direct children of a common .mcad revision.
    Reconcile {
        base: PathBuf,
        left: PathBuf,
        right: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Write the members of a .mcad file to a new Git-ready directory.
    Unpack {
        design: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Pack a verified, unchanged Git representation into a new .mcad file.
    Pack {
        tree: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Emit a view with a receipt in a new directory.
    Export {
        design: PathBuf,
        #[arg(long, value_enum)]
        to: Target,
        #[arg(long)]
        out: PathBuf,
        /// Permit missing STEP measures only, never observed disagreement.
        #[arg(long)]
        allow_unmeasured: bool,
        /// Accept a disclosed partial projection or lossy mesh conversion.
        #[arg(long)]
        allow_lossy: bool,
    },
    /// Apply explicit KEY=NUMBER inputs or accept a previously exported directory.
    Revise {
        design: PathBuf,
        #[arg(
            long,
            value_name = "KEY=NUMBER",
            required_unless_present = "from",
            conflicts_with = "from"
        )]
        set: Vec<String>,
        #[arg(long, value_name = "EDITED_EXPORT")]
        from: Option<PathBuf>,
        /// Run this trusted native verifier for reviewed FreeCAD solver inputs.
        #[arg(long, value_name = "ABSOLUTE_PATH")]
        freecad_runner: Option<PathBuf>,
        #[arg(long)]
        out: PathBuf,
    },
    /// Check a single unplaced STEP solid's edge samples against an STL in the same frame.
    CheckMesh {
        step: PathBuf,
        stl: PathBuf,
        #[arg(long)]
        assume_mm: bool,
    },
    /// Compare two committed Redwood snapshots without changing the checkout.
    History {
        repository: PathBuf,
        before: String,
        after: String,
    },
    /// Compare entire sets of files inside a verified snapshot, in both directions.
    Pairs {
        tree: PathBuf,
        /// Project-relative directory to consider.
        #[arg(long)]
        under: Option<String>,
        #[arg(long, default_value = "step")]
        from: String,
        #[arg(long, default_value = "stl")]
        to: String,
        /// Also check STEP coordinates against STL vertices when the frames coincide.
        #[arg(long)]
        same_frame: bool,
    },
    /// Screen declared exports for volume disagreements without modifying either file.
    Audit { tree: PathBuf },
    /// Read a file without running its design code.
    Inspect {
        source: PathBuf,
        #[arg(long)]
        assume_mm: bool,
    },
    /// Compare bindings, measured bodies, external references and placements.
    Diff {
        before: PathBuf,
        after: PathBuf,
        #[arg(long)]
        assume_mm: bool,
    },
    /// List geometry candidates for human review. Never assigns identity.
    Suggest {
        query: PathBuf,
        #[arg(required = true)]
        candidates: Vec<PathBuf>,
        #[arg(long)]
        assume_mm: bool,
    },
    /// Capture a directory into a new Git working tree. Declare export pairs with --export source=derivative.
    Capture {
        source: PathBuf,
        #[arg(long)]
        out: PathBuf,
        #[arg(long)]
        assume_mm: bool,
        #[arg(long)]
        export: Vec<String>,
        /// Reuse unchanged views from an earlier, trusted Redwood snapshot.
        #[arg(long)]
        reuse: Option<PathBuf>,
    },
    /// Verify hashes and links. Use --replay to re-run readers.
    Verify {
        tree: PathBuf,
        #[arg(long)]
        replay: bool,
    },
    /// Restore original bytes into a new directory.
    Restore {
        tree: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Trace captured file references and optional spreadsheet alias uses.
    Impact {
        tree: PathBuf,
        source: String,
        #[arg(long)]
        alias: Option<String>,
    },
    /// Preview an upstream dimension-sheet revision. Apply an accepted plan to a new .mcad file.
    Refresh {
        base: PathBuf,
        #[arg(long)]
        native: PathBuf,
        /// Digest of the exact plan returned by the preview.
        #[arg(long, requires = "out")]
        accept: Option<String>,
        #[arg(long, requires = "accept")]
        out: Option<PathBuf>,
    },
}
fn read(source: &Path, mm: bool) -> Result<Document> {
    interpret(source, &load(source)?, mm).with_context(|| source.display().to_string())
}
fn show<T: serde::Serialize>(t: T) -> Result<()> {
    stdout().lock().write_all(&json(&t)?)?;
    Ok(())
}
fn assignments(set: Vec<String>) -> Result<BTreeMap<String, f64>> {
    let mut changes = BTreeMap::new();
    for pair in set {
        let (name, raw) = pair.split_once('=').context("expected input name=value")?;
        let value = raw.parse::<f64>()?;
        ensure!(
            !name.is_empty() && value.is_finite(),
            "invalid input {pair}"
        );
        ensure!(
            changes.insert(name.to_owned(), value).is_none(),
            "duplicate input {name}"
        );
    }
    Ok(changes)
}
fn write_view(path: &Path, extension: &str, bytes: &[u8]) -> Result<()> {
    ensure!(
        path.extension()
            .is_some_and(|e| e.eq_ignore_ascii_case(extension)),
        "expected .{extension} output"
    );
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut file = tempfile::NamedTempFile::new_in(parent)?;
    file.write_all(bytes)?;
    file.persist_noclobber(path)?;
    Ok(())
}
fn main() -> Result<()> {
    match Cli::parse().command {
        Task::Import {
            source,
            id,
            out,
            master,
            feature,
            assume_mm,
        } => {
            let design = Design::import(
                &source,
                master.as_deref(),
                &id,
                Options {
                    assume_mm,
                    feature,
                    ..Default::default()
                },
            )?;
            design.write(&out)?;
            show(design.header())
        }
        Task::Describe { design } => show(Design::open(&design)?.header()),
        Task::VerifyExport { design, directory } => {
            show(Design::open(&design)?.verify_export(&directory)?)
        }
        Task::Rebuild {
            design,
            solidcraft_runner,
        } => show(Design::open(&design)?.audit_solidcraft(&solidcraft_runner)?),
        Task::Interface { design, to } => show(Design::open(&design)?.interface(to)?),
        Task::Dependencies { tree, project } => {
            show(dependencies::inspect(&tree, project.as_deref())?)
        }
        Task::Mates {
            tree,
            source,
            set,
            sheet,
            panels,
            from,
            master_edit,
            base,
            out,
        } => {
            if let Some(out) = out {
                let changed = if let Some(master) = master_edit {
                    assembly::edit_master(
                        &tree,
                        &source,
                        &base.context("missing assembly revision")?,
                        &load(&master)?,
                        &out,
                    )?
                } else if let Some(path) = from {
                    let bytes = load(&path)?;
                    match path
                        .extension()
                        .and_then(|e| e.to_str())
                        .map(str::to_ascii_lowercase)
                        .as_deref()
                    {
                        Some("fcstd") => assembly::edit_sheet(&tree, &source, &bytes, &out)?,
                        Some("scad") => assembly::edit_panels(
                            &tree,
                            &source,
                            std::str::from_utf8(&bytes)?,
                            &out,
                        )?,
                        _ => anyhow::bail!("expected a .scad panel or .FCStd sheet"),
                    }
                } else {
                    assembly::edit(&tree, &source, &assignments(set)?, &out)?
                };
                show(changed)
            } else {
                let report = assembly::inspect(&tree, &source)?;
                if let Some(path) = sheet {
                    write_view(&path, "FCStd", &report.sheet()?)?;
                } else if let Some(path) = panels {
                    write_view(&path, "scad", assembly::panels(&tree, &source)?.as_bytes())?;
                }
                show(report)
            }
        }
        Task::Checkout {
            tree,
            source,
            id,
            master,
            project,
            feature,
            out,
        } => {
            let design = Design::checkout(
                &tree,
                &source,
                master.as_deref(),
                &id,
                project.as_deref(),
                feature,
            )?;
            design.write(&out)?;
            show(design.header())
        }
        Task::CheckIn {
            tree,
            design,
            out,
            allow_stale,
            freecad_runner,
        } => {
            let mut host = freecad_runner.as_deref().map(NativeHost::new).transpose()?;
            let result = Design::open(&design)?.check_in_with(
                &tree,
                out.as_deref(),
                allow_stale,
                host.as_mut(),
            )?;
            if let Some(evidence) = host.as_ref().and_then(NativeHost::evidence) {
                show(serde_json::json!({"check_in":result,"native_validation":evidence}))
            } else {
                show(result)
            }
        }
        Task::Delta { before, after } => {
            show(Design::open(&before)?.delta(&Design::open(&after)?)?)
        }
        Task::Reconcile {
            base,
            left,
            right,
            out,
        } => {
            let base = Design::open(&base)?;
            let merged = base.reconcile(&Design::open(&left)?, &Design::open(&right)?)?;
            merged.write(&out)?;
            show(merged.header())
        }
        Task::Unpack { design, out } => {
            let design = Design::open(&design)?;
            design.unpack(&out)?;
            show(design.header())
        }
        Task::Pack { tree, out } => {
            ensure!(tree.is_dir(), "expected an unpacked design directory");
            let design = Design::open(&tree)?;
            design.write(&out)?;
            show(design.header())
        }
        Task::Export {
            design,
            to,
            out,
            allow_unmeasured,
            allow_lossy,
        } => show(Design::open(&design)?.export(to, &out, allow_unmeasured, allow_lossy)?),
        Task::Revise {
            design,
            set,
            from,
            freecad_runner,
            out,
        } => {
            let base = Design::open(&design)?;
            // Before mutating a view, verify the current decoder can reproduce
            // the complete publication. A digest alone is not evidence of this.
            base.replay()?;
            let mut host = freecad_runner.as_deref().map(NativeHost::new).transpose()?;
            let next = if let Some(dir) = from {
                base.accept_with(&dir, host.as_mut())?
            } else {
                base.revise_with(assignments(set)?, host.as_mut())?
            };
            next.write(&out)?;
            if let Some(evidence) = host.as_ref().and_then(NativeHost::evidence) {
                show(
                    serde_json::json!({"design":next.meta(),"revision":next.revision(),"native_validation":evidence}),
                )
            } else {
                show(next.header())
            }
        }
        Task::CheckMesh {
            step,
            stl,
            assume_mm,
        } => {
            ensure!(assume_mm, "declare the STL scale with --assume-mm");
            show(redwood_cad::witness::check(&load(&step)?, &load(&stl)?)?)
        }
        Task::History {
            repository,
            before,
            after,
        } => show(redwood_cad::history::compare(&repository, &before, &after)?),
        Task::Pairs {
            tree,
            under,
            from,
            to,
            same_frame,
        } => show(redwood_cad::pairs::compare(
            &tree,
            under.as_deref(),
            &from,
            &to,
            same_frame,
        )?),
        Task::Audit { tree } => show(review::audit(&tree)?),
        Task::Refresh {
            base,
            native,
            accept,
            out,
        } => {
            let previous = Design::open(&base)?;
            if let (Some(digest), Some(file)) = (accept, out) {
                let next = previous.refresh(&native, &digest)?;
                next.write(&file)?;
                show(next.header())
            } else {
                show(previous.preview_refresh(&native)?)
            }
        }
        Task::Capture {
            source,
            out,
            assume_mm,
            export,
            reuse,
        } => show(
            snapshot::capture_incremental(&source, &out, assume_mm, &export, reuse.as_deref())?
                .summary(),
        ),
        Task::Verify { tree, replay } => {
            if tree.is_file() || tree.join("design.json").is_file() {
                let design = Design::open(&tree)?;
                if replay {
                    design.replay()?;
                }
                show(
                    serde_json::json!({"revision":design.revision(),"members":design.header().design.members.len(),"replayed":replay}),
                )
            } else {
                show(snapshot::verify(&tree, replay)?.summary())
            }
        }
        Task::Restore { tree, out } => show(snapshot::restore(&tree, &out)?.summary()),
        Task::Inspect { source, assume_mm } => show(read(&source, assume_mm)?),
        Task::Diff {
            before,
            after,
            assume_mm,
        } => show(review::diff(
            &read(&before, assume_mm)?,
            &read(&after, assume_mm)?,
        )),
        Task::Impact {
            tree,
            source,
            alias,
        } => show(review::impact(&tree, &source, alias.as_deref())?),
        Task::Suggest {
            query,
            candidates,
            assume_mm,
        } => {
            let source = Evidence::of(&read(&query, assume_mm)?);
            let mut options = BTreeMap::new();
            for path in candidates {
                let name = path.to_str().context("non-UTF-8 filename")?;
                ensure!(
                    options
                        .insert(name.into(), Evidence::of(&read(&path, assume_mm)?))
                        .is_none(),
                    "duplicate input"
                );
            }
            let matches = source.suggest(&options);
            let usable = options.values().filter(|s| s.has_measurements()).count();
            let state = match matches.len() {
                0 if !source.has_measurements() || usable == 0 => "insufficient_evidence",
                0 => "no_candidate",
                1 => "review",
                _ => "ambiguous",
            };
            show(
                serde_json::json!({"state":state,"available":usable,"supplied":options.len(),"candidates":matches}),
            )
        }
    }
}
