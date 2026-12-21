//! Explicit, offline FreeCAD pass. The caller preflights a trusted source
//! and supplies the verifier path independently from the design. Isolation
//! limits writes and network access. Only run_restricted also limits reads.
//! Never use this for untrusted inputs or executable paths.
use crate::digest;
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::{
    env, fs,
    io::Read,
    path::Path,
    process::{Command, ExitStatus, Stdio},
    time::{Duration, Instant},
};

pub(super) const NATIVE_LIMIT: u64 = 256 << 20;
const REPORT_LIMIT: u64 = 16 << 20;
const TIME_LIMIT: Duration = Duration::from_secs(120);

pub(super) fn object_name(name: &str) -> Result<()> {
    ensure!(
        name.len() <= 128
            && name.starts_with(|c: char| c.is_ascii_alphabetic())
            && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_'),
        "expected a native internal object name"
    );
    Ok(())
}

// Hard-fail when no isolation backend is available. No shell or PATH lookup.
// On macOS the protected sandbox launcher strips DYLD_ variables. Reintroduce
// the selected library directory with the system env executable after launch.
#[cfg(target_os = "macos")]
fn sandbox(work: &Path) -> Result<Command> {
    let mut c = Command::new("/usr/bin/sandbox-exec");
    let mut param = std::ffi::OsString::from("ROOT=");
    param.push(work);
    c.arg("-D").arg(param).args([
        "-p",
        r#"
(version 1)
(allow default)
(deny network*)
(deny file-write*)
(allow file-write* (subpath (param "ROOT")) (literal "/dev/null"))
"#,
        "/usr/bin/env",
    ]);
    Ok(c)
}

#[cfg(target_os = "linux")]
fn sandbox(work: &Path) -> Result<Command> {
    use std::os::unix::fs::MetadataExt;
    let launcher = ["/usr/bin/bwrap", "/usr/local/bin/bwrap"]
        .into_iter()
        .find(|p| {
            fs::metadata(p).is_ok_and(|m| m.is_file() && m.uid() == 0 && m.mode() & 0o022 == 0)
        })
        .context("a root-owned bwrap is required for the offline FreeCAD pass")?;
    let mut c = Command::new(launcher);
    c.args([
        "--unshare-net",
        "--unshare-pid",
        "--die-with-parent",
        "--new-session",
        "--ro-bind",
        "/",
        "/",
        "--proc",
        "/proc",
        "--dev",
        "/dev",
        "--bind",
    ])
    .arg(work)
    .arg(work)
    .arg("--chdir")
    .arg(work);
    Ok(c)
}

#[cfg(not(any(target_os = "macos", target_os = "linux")))]
fn sandbox(_: &Path) -> Result<Command> {
    bail!("no supported network-isolated FreeCAD runner on this platform");
}

// Scoped derivatives require a separate read boundary. Use literal arguments
// and profile parameters so no caller-supplied text becomes a sandbox rule.
// The loader and canonical path checks require the root directory entry.
// The literal rule allows no descendant paths.
#[cfg(target_os = "macos")]
fn restricted_sandbox(work: &Path, runner: &Path, resources: Option<&Path>) -> Result<Command> {
    let app = resources.context("restricted verification requires MCAD_FREECAD_RESOURCES")?;
    ensure!(
        app.ends_with("Contents/Resources")
            && app
                .parent()
                .and_then(Path::parent)
                .and_then(Path::extension)
                .is_some_and(|e| e == "app")
            && app.join("lib").is_dir()
            && app.join("Ext").is_dir()
            && app.join("Mod").is_dir()
            && !work.starts_with(app)
            && !app.starts_with(work)
            && !runner.starts_with(work),
        "expected separate FreeCAD app resources, verifier and work directory"
    );
    let mut command = Command::new("/usr/bin/sandbox-exec");
    for (name, path) in [("ROOT=", work), ("APP=", app), ("RUNNER=", runner)] {
        let mut param = std::ffi::OsString::from(name);
        param.push(path);
        command.arg("-D").arg(param);
    }
    // Qt canonicalizes trusted paths from the root. Permit stat only on
    // these directory inodes. No listing, siblings or arbitrary metadata.
    let mut literals = String::new();
    let parents = [work, app, runner]
        .into_iter()
        .flat_map(|p| p.ancestors().skip(1))
        .filter(|p| p.parent().is_some())
        .collect::<std::collections::BTreeSet<_>>();
    ensure!(parents.len() < 80, "unusually deep runtime paths");
    for (ix, path) in parents.into_iter().enumerate() {
        use std::fmt::Write as _;
        let mut param = std::ffi::OsString::from(format!("ANCESTOR{ix}="));
        param.push(path);
        command.arg("-D").arg(param);
        write!(literals, " (literal (param \"ANCESTOR{ix}\"))")?;
    }
    let args = [
        "-p",
        r#"
(version 1)
(allow default)
(deny network*)
(deny process-fork)
(deny process-exec)
(deny file-read*)
(deny file-write*)
(deny file-map-executable)
(allow file-read-data file-read-metadata (literal "/"))
(allow process-exec (literal "/usr/bin/env") (literal (param "RUNNER")))
(allow file-read* file-map-executable
    (literal "/usr/bin/env")
    (literal (param "RUNNER"))
    (subpath (param "APP"))
    (subpath "/System/Library")
    (subpath "/System/Cryptexes/OS/System/Library/dyld")
    (subpath "/System/Volumes/Preboot/Cryptexes/OS/System/Library/dyld")
    (subpath "/usr/lib"))
(allow file-read* (literal "/dev/random") (literal "/dev/urandom"))
(allow file-read* file-write* (literal "/dev/null") (subpath (param "ROOT")))
"#,
        "/usr/bin/env",
    ];
    command
        .arg(args[0])
        .arg(format!(
            "{}\n(allow file-read-metadata {literals})",
            args[1]
        ))
        .arg(args[2]);
    Ok(command)
}

#[cfg(not(target_os = "macos"))]
fn restricted_sandbox(_: &Path, _: &Path, _: Option<&Path>) -> Result<Command> {
    bail!("read-isolated FreeCAD verification is unavailable on this platform");
}

fn isolated_command(runner: &Path, root: &Path, restricted: bool) -> Result<Command> {
    ensure!(
        runner.is_absolute() && runner.is_file(),
        "supply an absolute trusted --freecad-runner path"
    );
    let runner = runner.canonicalize()?;
    let app = env::var_os("MCAD_FREECAD_RESOURCES")
        .map(|value| -> Result<_> {
            let app = Path::new(&value);
            ensure!(
                app.is_absolute() && app.join("lib").is_dir(),
                "invalid MCAD_FREECAD_RESOURCES"
            );
            Ok(app.canonicalize()?)
        })
        .transpose()?;
    let mut cmd = if restricted {
        restricted_sandbox(root, &runner, app.as_deref())?
    } else {
        sandbox(root)?
    };
    cmd.env_clear()
        .current_dir(root)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .env("LC_ALL", "C")
        .env("PATH", "/usr/bin:/bin")
        .env("HOME", root)
        .env("FREECAD_USER_HOME", root)
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .env("PYTHONNOUSERSITE", "1")
        .env("PYTHONSAFEPATH", "1")
        .env("OMP_NUM_THREADS", "2")
        .env("TBB_NUM_THREADS", "2")
        .env("OPENBLAS_NUM_THREADS", "1")
        .env("MALLOC_ARENA_MAX", "2")
        .env("QT_QPA_PLATFORM", "offscreen");
    #[cfg(target_os = "macos")]
    if restricted {
        // NSHomeDirectory normally consults the logged-in account, even
        // with HOME set. Keep the app support lookup inside this profile.
        cmd.env("CFFIXED_USER_HOME", root);
    }
    for (name, vars) in [
        ("tmp", &["TMPDIR", "TMP", "TEMP", "FREECAD_USER_TEMP"][..]),
        ("config", &["XDG_CONFIG_HOME"]),
        ("cache", &["XDG_CACHE_HOME"]),
        ("data", &["XDG_DATA_HOME", "FREECAD_USER_DATA"]),
    ] {
        let dir = root.join(name);
        fs::create_dir(&dir)?;
        for key in vars {
            cmd.env(key, &dir);
        }
    }
    // An app-bundled ABI may live outside the verifier's installation. Only
    // the operator can supply this directory, never the source or .mcad.
    if let Some(app) = app {
        let lib = app.join("lib");
        #[cfg(target_os = "macos")]
        {
            let mut path = std::ffi::OsString::from("DYLD_LIBRARY_PATH=");
            path.push(&lib);
            cmd.arg(path);
        }
        #[cfg(target_os = "linux")]
        cmd.args(["--setenv", "LD_LIBRARY_PATH"])
            .arg(env::join_paths([lib.clone(), app.join("lib64")])?);
        cmd.env("PYTHONHOME", &app).env(
            "PYTHONPATH",
            // FreeCAD resolves the bundled PartDesign package through Mod.
            // No document or scratch directory belongs on this search path.
            env::join_paths(
                [lib.clone(), app.join("Ext")]
                    .into_iter()
                    .chain(restricted.then(|| app.join("Mod")))
                    .chain([lib.join("python3.13/site-packages")]),
            )?,
        );
    }
    #[cfg(target_os = "linux")]
    cmd.arg("--");
    cmd.arg(runner);
    Ok(cmd)
}

fn wait(cmd: &mut Command, output: &Path) -> Result<ExitStatus> {
    let now = Instant::now();
    let mut child = cmd
        .spawn()
        .context("launching the native FreeCAD verifier")?;
    let result = (|| loop {
        if let Some(status) = child.try_wait()? {
            break Ok(status);
        }
        ensure!(now.elapsed() < TIME_LIMIT, "FreeCAD verifier timed out");
        for (key, limit) in [
            ("report.json", REPORT_LIMIT),
            ("native.FCStd", NATIVE_LIMIT),
            ("native.step", NATIVE_LIMIT),
            ("native.stl", NATIVE_LIMIT * 2),
        ] {
            if let Ok(m) = fs::symlink_metadata(output.join(key)) {
                ensure!(
                    m.is_file() && m.len() <= limit,
                    "invalid verifier output {key}"
                );
            }
        }
        std::thread::sleep(Duration::from_millis(50));
    })();
    if result.is_err() {
        let _ = child.kill();
        let _ = child.wait();
    }
    result
}

fn bounded(path: &Path, limit: u64) -> Result<Vec<u8>> {
    let metadata = fs::symlink_metadata(path)
        .with_context(|| format!("missing verifier output {}", path.display()))?;
    ensure!(
        metadata.is_file() && metadata.len() <= limit,
        "invalid verifier file"
    );
    let mut data = Vec::new();
    fs::File::open(path)?
        .take(limit + 1)
        .read_to_end(&mut data)?;
    ensure!(
        data.len() as u64 == metadata.len() && !data.is_empty(),
        "unstable verifier output"
    );
    Ok(data)
}

pub(crate) fn run(
    runner: &Path,
    bytes: &[u8],
    terminal: &str,
    args: &[&str],
) -> Result<(Vec<u8>, Value)> {
    run_with(runner, bytes, terminal, args, false)
}

pub(crate) fn run_restricted(
    runner: &Path,
    bytes: &[u8],
    terminal: &str,
    args: &[&str],
) -> Result<(Vec<u8>, Value)> {
    run_with(runner, bytes, terminal, args, true)
}

fn run_with(
    runner: &Path,
    bytes: &[u8],
    terminal: &str,
    args: &[&str],
    restricted: bool,
) -> Result<(Vec<u8>, Value)> {
    object_name(terminal)?;
    ensure!(
        !bytes.is_empty() && bytes.len() as u64 <= NATIVE_LIMIT,
        "invalid host input size"
    );
    let mut builder = tempfile::Builder::new();
    builder.prefix("mcad-");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        builder.permissions(fs::Permissions::from_mode(0o700));
    }
    let work = builder.tempdir()?;
    let root = work.path().canonicalize()?;
    let input = root.join("source.FCStd");
    let out = root.join("verified");
    let mut cmd = isolated_command(runner, &root, restricted)?;
    if restricted {
        cmd.arg("source.FCStd").arg("verified");
    } else {
        cmd.arg(&input).arg(&out);
    }
    cmd.args([
        "--verify-cache",
        "--touch-all",
        "--audit",
        "--export",
        terminal,
    ]);
    let accepted = if restricted {
        matches!(
            args,
            ["--drill-profile"] | ["--drill-profile", "--cell" | "--angle-cell", _, _, _]
        )
    } else {
        matches!(
            args,
            [] | ["--varset"]
                | ["--pad-length", _, _]
                | ["--cell" | "--variable", _, _, _]
                | ["--thickness-profile"]
                | ["--thickness-profile", "--pad-length" | "--thickness", _, _]
                | ["--thickness-profile", "--constraint", _, _, _]
        )
    };
    let prefix = if restricted || args.first() == Some(&"--thickness-profile") {
        2
    } else {
        1
    };
    ensure!(
        accepted
            && args.iter().skip(prefix).all(|s| !s.is_empty()
                && s.len() <= 128
                && !s.starts_with('-')
                && s.is_ascii()
                && !s.chars().any(char::is_control)),
        "invalid native verifier arguments"
    );
    cmd.args(args);
    fs::write(input, bytes)?;
    let status = wait(&mut cmd, &out)?;
    ensure!(
        fs::symlink_metadata(&out).is_ok_and(|m| m.is_dir()),
        "FreeCAD verifier produced no report ({status})"
    );
    let report: Value = serde_json::from_slice(&bounded(&out.join("report.json"), REPORT_LIMIT)?)?;
    if !status.success() || report["ok"] != true {
        let detail: String = report["error"]
            .as_str()
            .unwrap_or("no diagnostic")
            .chars()
            .filter(|c| !c.is_control())
            .take(512)
            .collect();
        bail!("FreeCAD verification failed ({status}): {detail}");
    }
    let saved = bounded(&out.join("native.FCStd"), NATIVE_LIMIT)?;
    for (file, limit) in [
        ("native.step", NATIVE_LIMIT),
        ("native.stl", NATIVE_LIMIT * 2),
    ] {
        ensure!(
            fs::symlink_metadata(out.join(file))
                .is_ok_and(|m| m.is_file() && (1..=limit).contains(&m.len())),
            "missing or invalid verifier output {file}"
        );
    }
    ensure!(
        report["forced_touch"] == true
            && report["sha256"] == digest(bytes)
            && report["saved_sha256"] == digest(&saved)
            && report["exported_object"] == terminal
            && report.get("error").is_none(),
        "native verifier input or output mismatch"
    );
    Ok((saved, report))
}
