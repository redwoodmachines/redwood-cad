//! A CAD archive supplies data only. A local operator supplies a trusted host
//! explicitly. Rebuilds produce evidence about one revision, outside its bytes.
use super::*;
use crate::solidcraft;

#[derive(Debug, Serialize)]
pub struct NativeAudit {
    pub schema: &'static str,
    pub revision: String,
    pub runner_sha256: String,
    pub rebuild: solidcraft::RebuildReport,
}

impl Design {
    /// Evaluate a marked copy of the sealed native file. Never use a cached
    /// report or let an external report substitute for a successful host exit.
    pub fn audit_solidcraft(&self, runner: &Path) -> Result<NativeAudit> {
        ensure!(
            runner.is_absolute(),
            "supply an absolute path to a trusted SolidCraft CLI"
        );
        ensure!(
            matches!(self.meta().format.as_str(), "sc" | "solidcraft"),
            "expected a SolidCraft design"
        );
        self.replay()?;
        let source = self.get(NATIVE)?;
        let input = solidcraft::prepare_rebuild(source)?;
        let (runner_sha256, report) = evaluate(runner, &input)?;
        Ok(NativeAudit {
            schema: "mcad.solidcraft-audit/1",
            revision: self.revision().into(),
            runner_sha256,
            rebuild: solidcraft::check_rebuild(source, &digest(&input), &report)?,
        })
    }
}

#[cfg(not(target_os = "macos"))]
fn evaluate(_: &Path, _: &[u8]) -> Result<(String, Vec<u8>)> {
    bail!("native SolidCraft evaluation requires the macOS sandbox")
}

#[cfg(target_os = "macos")]
fn evaluate(runner: &Path, bytes: &[u8]) -> Result<(String, Vec<u8>)> {
    use sha2::{Digest, Sha256};
    use std::{
        io::Read,
        process::{Command, Stdio},
        time::{Duration, Instant},
    };
    const TIMEOUT: Duration = Duration::from_secs(180);
    const REPORT_LIMIT: u64 = 32 << 20;
    const LOG_LIMIT: u64 = 2 << 20;

    let runner = runner
        .canonicalize()
        .context("resolve trusted SolidCraft CLI")?;
    let stamp = fs::metadata(&runner)?;
    ensure!(
        stamp.is_file() && stamp.len() <= FILE_LIMIT,
        "invalid CLI executable"
    );
    let mut file = fs::File::open(&runner)?;
    let mut hash = Sha256::new();
    let mut buffer = vec![0_u8; 1 << 20];
    loop {
        let len = file.read(&mut buffer)?;
        if len == 0 {
            break;
        }
        hash.update(&buffer[..len]);
    }
    let runner_sha256 = crate::hex_digest(hash.finalize().into());
    let temp = tempfile::Builder::new()
        .prefix("mcad-solidcraft-")
        .tempdir()?;
    let root = temp.path().canonicalize()?;
    let home = root.join("home");
    let tmp = root.join("tmp");
    fs::create_dir(&home)?;
    fs::create_dir(&tmp)?;
    let input = root.join("model.sc");
    fs::write(&input, bytes)?;
    let report = root.join("evaluation.json");
    let log = root.join("host.log");
    let mut command = Command::new("/usr/bin/sandbox-exec");
    for (key, path) in [
        ("CLI", &runner),
        ("MODEL", &input),
        ("HOME", &home),
        ("TMP", &tmp),
    ] {
        let mut argument = std::ffi::OsString::from(key);
        argument.push("=");
        argument.push(path);
        command.arg("-D").arg(argument);
    }
    command
        .arg("-p")
        .arg(
            r#"
(version 1)
(deny default)
(allow process-exec (literal (param "CLI")))
(allow sysctl-read)
(allow file-read* (literal (param "CLI")) (literal (param "MODEL"))
    (subpath "/System") (subpath "/usr/lib") (subpath "/Library/Apple")
    (literal "/dev/null") (literal "/dev/random") (literal "/dev/urandom")
    (literal "/dev/zero") (literal "/"))
(allow file-read* file-write* (subpath (param "HOME")) (subpath (param "TMP")))
(allow file-write* (literal "/dev/null"))
"#,
        )
        .arg(&runner)
        .args(["eval", "--profile", "--validation", "each_step"])
        .arg(&input)
        .current_dir(&root)
        .env_clear()
        .env("PATH", "/usr/bin:/bin")
        .env("LC_ALL", "C")
        .env("HOME", &home)
        .env("TMPDIR", &tmp)
        .env("RAYON_NUM_THREADS", "1")
        .env("SOLIDCRAFT_NO_MODEL_CACHE", "1")
        .stdin(Stdio::null())
        .stdout(fs::File::create_new(&report)?)
        .stderr(fs::File::create_new(&log)?);

    let mut child = command.spawn().context("launching isolated SolidCraft")?;
    let start = Instant::now();
    let result = (|| loop {
        let status = child.try_wait()?;
        for (path, limit) in [(&report, REPORT_LIMIT), (&log, LOG_LIMIT)] {
            let meta = fs::symlink_metadata(path)?;
            ensure!(
                meta.is_file() && meta.len() <= limit,
                "SolidCraft output limit exceeded"
            );
        }
        if let Some(status) = status {
            break Ok(status);
        }
        ensure!(start.elapsed() < TIMEOUT, "SolidCraft timed out");
        std::thread::sleep(Duration::from_millis(50));
    })();
    if result.is_err() {
        let _ = child.kill();
        let _ = child.wait();
    }
    let status = result?;
    if !status.success() {
        let log = String::from_utf8_lossy(&fs::read(&log)?).into_owned();
        let error = log
            .rfind("error:")
            .map(|start| &log[start..])
            .unwrap_or(&log);
        let message: String = error
            .chars()
            .filter(|c| !c.is_control() || *c == '\n')
            .take(1500)
            .collect();
        bail!(
            "SolidCraft rebuild failed ({status}) for {} with host {runner_sha256}\n{message}",
            digest(bytes)
        );
    }
    ensure!(
        fs::read(&input)? == bytes,
        "instrumented source changed while evaluating"
    );
    let now = fs::metadata(&runner)?;
    use std::os::unix::fs::MetadataExt;
    ensure!(
        stamp.dev() == now.dev()
            && stamp.ino() == now.ino()
            && stamp.len() == now.len()
            && stamp.modified()? == now.modified()?,
        "trusted host changed during evaluation"
    );
    Ok((runner_sha256, fs::read(report)?))
}
