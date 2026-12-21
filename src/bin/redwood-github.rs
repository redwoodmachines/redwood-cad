//! Fetch a pinned GitHub CAD tree or one of the reproducible evaluation sets.
//! No checkout, filters, build tools, submodules, macros or repository scripts.
use anyhow::{Context, Result, ensure};
use clap::Parser;
use redwood_cad::digest;
use std::{
    collections::BTreeSet,
    fs,
    io::Write,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

struct Snapshot<'a> {
    name: &'a str,
    repo: &'a str,
    rev: &'a str,
    include: fn(&str) -> bool,
}

const REPRAP: &str = "jand1122/RepRap-XY";
const LMN: &str = "FundamentalFrequency/LMN-3-MCAD";
const PRUSA: &str = "prusa3d/Original-Prusa-i3";
const P4: &str = "odudex/P4Enclosures";
const VORON: &str = "VoronDesign/Voron-0";
const ROBOTICS: &[Snapshot] = &[
    Snapshot {
        name: "thor",
        repo: "AngelLM/Thor",
        rev: "286b081fe6f056d87c379b884781ef77ff6a0159",
        include: |_| true,
    },
    Snapshot {
        name: "hand",
        repo: "pollen-robotics/AmazingHand",
        rev: "3e8241074df3436a3044ced4881e3bb2133aa725",
        include: |s| s.starts_with("cad/"),
    },
];
const CONFIRM: &[Snapshot] = &[
    Snapshot {
        name: "botbrain",
        repo: "botbotrobotics/BotBrain",
        rev: "644302bf670f19b95271d334f028242e1e964511",
        include: |s| s.starts_with("hardware/") && (s.ends_with(".step") || s.ends_with(".stl")),
    },
    Snapshot {
        name: "so101",
        repo: "TheRobotStudio/SO-ARM100",
        rev: "141aea7bcac2744d92998e30268c413202a56f96",
        include: |s| {
            (s.starts_with("step/so101/") || s.starts_with("stl/so101/individual/"))
                && (s.ends_with(".step") || s.ends_with(".stl"))
        },
    },
];

const COMPONENTS: &[Snapshot] = &[
    Snapshot {
        name: "klp",
        repo: "braindefender/KLP-Lame-Keycaps",
        rev: "3caf62e1c61e7dacdc04fd7d99e9c9c829dc0945",
        include: |s| s.starts_with("step/") || s.starts_with("stl/"),
    },
    Snapshot {
        name: "sparkfun",
        repo: "sparkfun/3D_Models",
        rev: "53d298c3b8202cf8fce9ab61885855720c84c012",
        include: |s| {
            s.starts_with("production_parts/")
                && matches!(
                    s.rsplit('.').next(),
                    Some("stl" | "step" | "stp" | "sldprt")
                )
        },
    },
];
fn reprap(s: &str) -> bool {
    s.starts_with("step/") || s.starts_with("stl/") || s.starts_with("src/")
}
fn lmn(s: &str) -> bool {
    s.ends_with(".fcstd")
}
fn prusa(s: &str) -> bool {
    s.starts_with("printed-parts/")
}
fn panels(s: &str) -> bool {
    s.starts_with("crowpanel_")
}
fn bowden(s: &str) -> bool {
    s.starts_with("cad/bowden toolhead/") || s.starts_with("stls/toolheads/bowden/")
}

const DATA: &[Snapshot] = &[
    Snapshot {
        name: "reprap-before",
        repo: REPRAP,
        rev: "91012316f08a4663a4e615e8ffb59c8475e4f98d",
        include: reprap,
    },
    Snapshot {
        name: "reprap",
        repo: REPRAP,
        rev: "86a1a9d976e2e778c398bcc414f9cafa0e3d2637",
        include: reprap,
    },
    Snapshot {
        name: "reprap-fixed",
        repo: REPRAP,
        rev: "baabda94ac1f2820492f42fef9f4692ab6840d2f",
        include: reprap,
    },
    Snapshot {
        name: "lmn-before",
        repo: LMN,
        rev: "81372136d2ec9622ec3ecd6c105bf510e136b8aa",
        include: lmn,
    },
    Snapshot {
        name: "lmn-linked",
        repo: LMN,
        rev: "44e415385f95ba6644fdd952b6e80f41335ec6b2",
        include: lmn,
    },
    Snapshot {
        name: "lmn-before-touch",
        repo: LMN,
        rev: "a6008ce9fd3d651718829d4b17be65409766b67d",
        include: lmn,
    },
    Snapshot {
        name: "lmn-touch",
        repo: LMN,
        rev: "0c40c8fa11733863884031b6c6d113bf6dd04646",
        include: lmn,
    },
    Snapshot {
        name: "lmn",
        repo: LMN,
        rev: "b3ad559baf7ac316240163e4588c63ca77922cd2",
        include: lmn,
    },
    Snapshot {
        name: "picotty",
        repo: "morpheuslord/PICOTTY",
        rev: "1c486c75eefac09f2ddbc28b63decb8bf2241678",
        include: |s| s.starts_with("enclosure cad/"),
    },
    Snapshot {
        name: "p4-before",
        repo: P4,
        rev: "8e370e108963471eeba714911f015195d789b030",
        include: panels,
    },
    Snapshot {
        name: "p4",
        repo: P4,
        rev: "45ccab4e7281f92415e3bc53975cab7f1146ea9d",
        include: |_| true,
    },
    Snapshot {
        name: "umbilical",
        repo: "VoronDesign/Voron-Hardware",
        rev: "5e5fca5761380576a8bb77f7301cdee90afa0e6e",
        include: |s| {
            s.starts_with("v0-umbilical/")
                || s.starts_with("v0_pcb_mod/pcbs/") && s.ends_with(".f3d")
        },
    },
    Snapshot {
        name: "prusa-before",
        repo: PRUSA,
        rev: "d7f81f2ef2f313728b81def8b9385fcf47e366fe",
        include: prusa,
    },
    Snapshot {
        name: "prusa",
        repo: PRUSA,
        rev: "bc7818d10d57f30d17bde0574f4be1c39c957a27",
        include: prusa,
    },
    Snapshot {
        name: "voron-before",
        repo: VORON,
        rev: "c9729e497450a1ea2624d754249a5ac0e445f190",
        include: bowden,
    },
    Snapshot {
        name: "voron",
        repo: VORON,
        rev: "8ad76d63c748e13f1cccdbbbc37f331b326a71bf",
        include: |s| {
            bowden(s)
                || s.starts_with("cad/hotend mounts/")
                || s.starts_with("stls/toolheads/hotend_mounts/")
        },
    },
];

fn git(dir: &Path, args: &[&str], input: &[u8]) -> Result<Vec<u8>> {
    let mut p = Command::new("git")
        .current_dir(dir)
        .args([
            "-c",
            "core.hooksPath=/dev/null",
            "-c",
            "fetch.negotiationAlgorithm=noop",
        ])
        .args(args)
        .env("GIT_TERMINAL_PROMPT", "0")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()?;
    p.stdin.take().unwrap().write_all(input)?;
    let out = p.wait_with_output()?;
    ensure!(out.status.success(), "git {args:?} failed");
    Ok(out.stdout)
}

fn fetch(
    s: &Snapshot<'_>,
    folder: &Path,
    index: &mut String,
    reuse: Option<&Path>,
    under: Option<&str>,
) -> Result<()> {
    let cache = tempfile::tempdir()?;
    let run = |args: &[&str]| git(cache.path(), args, &[]);
    run(&["init", "-q", "--bare", "--object-format=sha1"])?;
    run(&[
        "remote",
        "add",
        "origin",
        &format!("https://github.com/{}.git", s.repo),
    ])?;
    run(&[
        "fetch",
        "-q",
        "--filter=blob:none",
        "--no-tags",
        "--depth=1",
        "origin",
        s.rev,
    ])?;
    ensure!(
        run(&["cat-file", "-t", s.rev])?.trim_ascii() == b"commit",
        "expected a commit object"
    );
    let tree = String::from_utf8(run(&["ls-tree", "-rz", s.rev])?)?;
    let mut items = Vec::new();
    let mut designs = 0;
    let mut ids = BTreeSet::new();
    for line in tree.split_terminator('\0') {
        let (meta, path) = line.split_once('\t').context("malformed Git tree")?;
        let Some(id) = meta
            .strip_prefix("100644 blob ")
            .or_else(|| meta.strip_prefix("100755 blob "))
        else {
            continue;
        };
        let lower = path.to_ascii_lowercase();
        let ext = lower.rsplit('.').next().unwrap();
        let cad = matches!(
            ext,
            "step" | "stp" | "fcstd" | "stl" | "3mf" | "f3d" | "sldprt" | "sldasm" | "scad" | "sc"
        );
        if cad && (s.include)(&lower) && under.is_none_or(|prefix| path.starts_with(prefix)) {
            designs += 1;
        } else if !matches!(lower.as_str(), "license" | "license.md" | "readme.md") {
            continue;
        }
        ensure!(
            !path.contains(['\t', '\n', '\r', '\\', ':'])
                && lower
                    .split('/')
                    .all(|p| !matches!(p, "" | "." | ".." | ".git")),
            "invalid upstream path"
        );
        items.push((id, path));
        // A cached file is usable only if Git computes the same blob ID as the
        // pinned upstream tree. Do not run checkout filters on either side.
        if let Some(previous) = reuse {
            let file = previous.join(s.name).join(path);
            if file.try_exists()? {
                let bytes = redwood_cad::load(&file)?;
                if git(
                    cache.path(),
                    &["hash-object", "--stdin", "--no-filters"],
                    &bytes,
                )?
                .trim_ascii()
                    == id.as_bytes()
                {
                    let dest = folder.join(s.name).join(path);
                    fs::create_dir_all(dest.parent().unwrap())?;
                    fs::File::create_new(dest)?.write_all(&bytes)?;
                    continue;
                }
            }
        }
        ids.insert(id);
    }
    ensure!(designs > 0, "no matching CAD files at {}", s.rev);
    let wants = ids
        .into_iter()
        .map(|id| format!("{id}\n"))
        .collect::<String>();
    if !wants.is_empty() {
        git(
            cache.path(),
            &[
                "fetch",
                "-q",
                "--no-tags",
                "--no-write-fetch-head",
                "--filter=blob:none",
                "--stdin",
                "origin",
            ],
            wants.as_bytes(),
        )?;
    }
    for &(id, path) in &items {
        let dest = folder.join(s.name).join(path);
        if !dest.try_exists()? {
            let bytes = run(&["cat-file", "blob", id])?;
            fs::create_dir_all(dest.parent().unwrap())?;
            fs::File::create_new(&dest)?.write_all(&bytes)?;
        }
        let bytes = redwood_cad::load(&dest)?;
        ensure!(
            git(
                cache.path(),
                &["hash-object", "--stdin", "--no-filters"],
                &bytes
            )?
            .trim_ascii()
                == id.as_bytes(),
            "blob mismatch or case collision at {path}"
        );
        index.push_str(&format!(
            "{}\t{}\t{}\t{}\t{id}\t{}\t{}\n",
            s.name,
            s.repo,
            s.rev,
            path,
            digest(&bytes),
            bytes.len()
        ));
    }
    eprintln!("{}  {} files", s.name, items.len());
    Ok(())
}

#[derive(Parser)]
#[command(
    version,
    about = "Fetch pinned GitHub CAD files and write a provenance index. Defaults to the main evaluation set."
)]
struct Args {
    /// New directory for the original files and index.tsv.
    destination: PathBuf,
    /// Collect a separate GitHub project at an exact commit. Use OWNER/REPO.
    #[arg(long, requires="commit", conflicts_with_all=["robotics","confirm","components"])]
    repo: Option<String>,
    /// Full 40-character Git commit ID.
    #[arg(long, requires = "repo")]
    commit: Option<String>,
    /// Restrict a custom collection to one case-sensitive directory in the tree.
    #[arg(long, requires = "repo")]
    under: Option<String>,
    /// Fetch Thor and AmazingHand.
    #[arg(long, conflicts_with = "confirm")]
    robotics: bool,
    /// Fetch BotBrain and SO-101.
    #[arg(long)]
    confirm: bool,
    /// Fetch KLP-Lame-Keycaps and SparkFun production parts.
    #[arg(long,conflicts_with_all=["robotics","confirm"])]
    components: bool,
    /// Reuse previously downloaded files only after checking the pinned Git blob ID.
    #[arg(long)]
    reuse: Option<PathBuf>,
}
fn main() -> Result<()> {
    let args = Args::parse();
    let root = &args.destination;
    ensure!(!root.exists(), "use a new directory");
    let parent = root
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let stage = tempfile::tempdir_in(parent)?;
    let mut index = String::from("snapshot\trepository\tcommit\tpath\tgit_blob\tsha256\tbytes\n");
    let custom;
    let under = args
        .under
        .as_deref()
        .map(|p| format!("{}/", p.trim_end_matches('/')));
    let set: &[Snapshot<'_>] = if let (Some(repo), Some(rev)) = (&args.repo, &args.commit) {
        let (owner, name) = repo.split_once('/').context("expected OWNER/REPO")?;
        for part in [owner, name] {
            ensure!(
                !part.is_empty()
                    && !part.starts_with('.')
                    && !part.ends_with('.')
                    && !part.eq_ignore_ascii_case("index.tsv")
                    && part
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b)),
                "invalid GitHub project name"
            );
        }
        ensure!(
            rev.len() == 40 && rev.bytes().all(|b| b.is_ascii_hexdigit()),
            "use a full Git commit ID"
        );
        if let Some(dir) = &under {
            ensure!(
                dir.trim_end_matches('/')
                    .split('/')
                    .all(|p| !matches!(p, "" | "." | "..")),
                "invalid project directory"
            );
        }
        custom = [Snapshot {
            name,
            repo,
            rev,
            include: |_| true,
        }];
        &custom
    } else if args.robotics {
        ROBOTICS
    } else if args.confirm {
        CONFIRM
    } else if args.components {
        COMPONENTS
    } else {
        DATA
    };
    for s in set {
        fetch(
            s,
            stage.path(),
            &mut index,
            args.reuse.as_deref(),
            under.as_deref(),
        )
        .with_context(|| s.name.to_owned())?;
    }
    fs::write(stage.path().join("index.tsv"), index)?;
    fs::rename(stage.path(), root)?;
    Ok(())
}
