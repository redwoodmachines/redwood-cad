//! Two encodings of the very same member map. A ZIP is the transfer envelope.
//! A directory is the Git representation. Only known, flat member names exist.
use super::*;
use std::io::{Cursor, Read, Write};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

pub(super) const MANIFEST: &str = "design.json";
const ATTRS: &[u8] = b"* -text -filter -ident -diff -merge -working-tree-encoding\n*.json text eol=lf diff\n*.scad text eol=lf diff\n";
const MAX_UNCOMPRESSED: u64 = 1024 * 1024 * 1024;
const MAX_MEMBERS: usize = 4096;
const ALLOWED: &[&str] = &[
    ".gitattributes",
    ".gitignore",
    MANIFEST,
    NATIVE,
    MASTER,
    OBSERVATIONS,
    PROGRAM,
    SOLID,
    MESH,
    CSG,
    BOUND,
    VIEW,
    "geometry-report.json",
    "mesh-report.json",
];

fn inventory(files: &Files) -> Vec<u8> {
    ALLOWED
        .iter()
        .copied()
        .chain(
            files
                .keys()
                .map(String::as_str)
                .filter(|key| *key == WORKING || project::is_blob(key)),
        )
        .map(|key| format!("!/{key}\n"))
        .collect::<String>()
        .into_bytes()
}

fn permitted(key: &str) -> Result<()> {
    ensure!(
        ALLOWED.contains(&key) || key == WORKING || project::is_blob(key),
        "unknown package member {key:?}"
    );
    Ok(())
}
fn read_tree(dir: &Path) -> Result<Files> {
    let mut files = Files::new();
    let mut total = 0;
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let name = entry
            .file_name()
            .into_string()
            .map_err(|_| anyhow::anyhow!("non-UTF-8 member"))?;
        // Linked worktrees and submodules use a regular pointer file.
        // Neither form is data and we never follow the pointer.
        if name == ".git" && (entry.file_type()?.is_dir() || entry.file_type()?.is_file()) {
            continue;
        }
        permitted(&name)?;
        ensure!(entry.file_type()?.is_file(), "expected regular file {name}");
        total += entry.metadata()?.len();
        ensure!(total <= MAX_UNCOMPRESSED, "package is too large");
        files.insert(name, load(&entry.path())?);
        ensure!(files.len() <= MAX_MEMBERS, "too many package members");
    }
    Ok(files)
}
fn read_archive(bytes: &[u8]) -> Result<Files> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(zip.len() <= MAX_MEMBERS, "too many package members");
    zip.validate_header_consistency()?;
    let mut files = Files::new();
    let mut total = 0;
    for i in 0..zip.len() {
        let item = zip.by_index(i)?;
        let key = item.name()?.into_owned();
        permitted(&key)?;
        ensure!(
            item.is_file() && !item.is_symlink() && !files.contains_key(&key),
            "duplicate or unsupported package member {key}"
        );
        let size = item.size();
        ensure!(
            size <= FILE_LIMIT && size + total <= MAX_UNCOMPRESSED,
            "package is too large"
        );
        let mut contents = Vec::new();
        item.take(size + 1).read_to_end(&mut contents)?;
        ensure!(contents.len() as u64 == size, "invalid package member size");
        files.insert(key, contents);
        total += size;
    }
    Ok(files)
}

pub(super) fn normalize(name: &str) -> Result<String> {
    crate::snapshot::validate(name)?;
    ensure!(
        !name.contains('/') && name.len() <= 255 && !name.starts_with('.'),
        "expected a source filename"
    );
    let ext = Path::new(name)
        .extension()
        .and_then(|s| s.to_str())
        .context("source needs a file extension")?
        .to_ascii_lowercase();
    ensure!(
        matches!(
            ext.as_str(),
            "fcstd"
                | "scad"
                | "sldprt"
                | "sldasm"
                | "f3d"
                | "sc"
                | "solidcraft"
                | "brep"
                | "brp"
                | "step"
                | "stp"
                | "stl"
                | "3mf"
        ),
        "no mechanical CAD reader for {name}. Store other files in Git in their native form"
    );
    Ok(ext)
}

impl Design {
    pub(super) fn seal(mut meta: Metadata, mut files: Files) -> Result<Self> {
        if let Some(parent) = &meta.parent {
            ensure!(
                parent.len() == 64
                    && parent
                        .bytes()
                        .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c)),
                "invalid parent digest"
            );
        }
        files.insert(".gitattributes".into(), ATTRS.to_vec());
        files.insert(".gitignore".into(), inventory(&files));
        ensure!(files.len() < MAX_MEMBERS, "too many package members");
        project::validate(&meta, &files)?;
        ensure!(
            files.contains_key(NATIVE) && files.contains_key(OBSERVATIONS),
            "incomplete package"
        );
        ensure!(
            meta.source_sha256 == digest(&files[NATIVE]),
            "native digest mismatch"
        );
        ensure!(
            normalize(&meta.name)? == meta.format,
            "source format mismatch"
        );
        let mut total = 0_u64;
        meta.members.clear();
        for (key, bytes) in &files {
            permitted(key)?;
            total += bytes.len() as u64;
            ensure!(
                key != MANIFEST && bytes.len() as u64 <= FILE_LIMIT && total <= MAX_UNCOMPRESSED,
                "invalid or oversized member {key}"
            );
            meta.members.insert(
                key.clone(),
                Member {
                    bytes: bytes.len(),
                    sha256: digest(bytes),
                },
            );
        }
        let doc: crate::model::Document = serde_json::from_slice(&files[OBSERVATIONS])?;
        ensure!(
            doc.schema == "redwood.observations/1"
                && doc.source_sha256 == meta.source_sha256
                && doc.format == meta.format,
            "observations belong to a different source"
        );
        let revision = digest(&json(&meta)?);
        let header = Header {
            revision,
            design: meta,
        };
        let data = json(&header)?;
        ensure!(
            total + data.len() as u64 <= MAX_UNCOMPRESSED,
            "package is too large"
        );
        files.insert(MANIFEST.into(), data);
        Ok(Self { header, files })
    }
    pub fn open(path: &Path) -> Result<Self> {
        let mut files = if fs::symlink_metadata(path)?.is_dir() {
            read_tree(path)?
        } else {
            ensure!(
                path.extension().is_some_and(|ext| ext == "mcad"),
                "expected a .mcad package"
            );
            read_archive(&load(path)?)?
        };
        let bytes = files.remove(MANIFEST).context("missing design.json")?;
        let header: Header = serde_json::from_slice(&bytes)?;
        ensure!(
            header.design.schema == SCHEMA,
            "unsupported package version"
        );
        ensure!(
            files.get(".gitattributes").map(Vec::as_slice) == Some(ATTRS),
            "missing or changed Git attributes"
        );
        ensure!(
            files.get(".gitignore") == Some(&inventory(&files)),
            "missing or changed Git inventory rules"
        );
        let this = Self::seal(header.design, files)?;
        ensure!(
            bytes == this.files[MANIFEST],
            "package digest, member inventory or revision mismatch"
        );
        Ok(this)
    }

    pub fn unpack(&self, dir: &Path) -> Result<()> {
        crate::snapshot::create_dir(dir, |root| {
            for (name, bytes) in &self.files {
                permitted(name)?;
                fs::File::create_new(root.join(name))?.write_all(bytes)?;
            }
            Ok(())
        })
    }
    pub fn write(&self, path: &Path) -> Result<()> {
        ensure!(
            path.extension().is_some_and(|s| s == "mcad"),
            "use a new .mcad file"
        );
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new("."));
        let mut tmp = tempfile::NamedTempFile::new_in(parent)?;
        {
            let mut zip = ZipWriter::new(tmp.as_file_mut());
            let opts = SimpleFileOptions::default()
                .compression_method(zip::CompressionMethod::Deflated)
                .compression_level(Some(1))
                .last_modified_time(zip::DateTime::default())
                .unix_permissions(0o644);
            for (name, bytes) in &self.files {
                zip.start_file(name, opts)?;
                zip.write_all(bytes)?;
            }
            zip.finish()?.sync_all()?;
        }
        ensure!(
            tmp.as_file().metadata()?.len() <= FILE_LIMIT,
            "packed design exceeds 512 MiB"
        );
        tmp.persist_noclobber(path).map_err(|e| e.error)?;
        Ok(())
    }
}
