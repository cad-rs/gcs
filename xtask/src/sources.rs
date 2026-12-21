//! What `sources.toml` says of each corpus, and where its files are kept.

use std::env;
use std::path::{Path, PathBuf};

use serde::Deserialize;

/// The sources, as `sources.toml` has them.
#[derive(Deserialize)]
pub struct Manifest {
    #[serde(rename = "source")]
    pub sources: Vec<Source>,
}

/// One corpus.
#[derive(Deserialize)]
pub struct Source {
    /// What it is called on the command line and in the cache.
    pub name: String,
    pub title: String,
    pub homepage: String,
    /// The terms it is under, as its publisher states them.
    pub licence: String,
    /// Whether its cases may be put in this repository (`sample`).
    pub redistribute: bool,
    /// Whether it may be used other than for non-commercial research. A
    /// source that may not is fetched and converted only with
    /// `--non-commercial-research`.
    pub commercial: bool,
    /// Who to credit, and how.
    pub attribution: String,
    /// How to ask where the source is now (`update`).
    pub upstream: Upstream,
    /// Which converter reads it.
    pub format: Format,
    /// Its files, each pinned; none for a source in a git repository, whose
    /// commit pins them (`Upstream::Github`).
    #[serde(rename = "file", default)]
    pub files: Vec<File>,
}

/// How to ask where a source is now.
#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum Upstream {
    /// A Zenodo record: its latest version, and the files of that.
    Zenodo { record: u64 },
    /// Files at fixed addresses: whether each is still there, as large.
    Http,
    /// The files of a GitHub repository at a commit, which pins them: those
    /// whose path ends with `take` (in any case) under `under`. Each is
    /// checked against the commit's tree (its size, and its git object id, a
    /// SHA-1 of what it holds); the tree is kept with them (`tree.json`).
    /// `update` says how far the default branch is past the commit, and
    /// which of the files taken it has changed.
    Github {
        repo: String,
        commit: String,
        take: String,
        #[serde(default)]
        under: String,
    },
}

/// Which converter reads a source.
#[derive(Deserialize, Clone, Copy, PartialEq, Eq, Debug)]
#[serde(rename_all = "lowercase")]
pub enum Format {
    /// AutoMate's assemblies, mates and poses (`assemblies.zip`).
    Automate,
    /// SketchGraphs' raw Onshape sketches (`shard_*.tar.zst`).
    Sketchgraphs,
    /// FreeCAD documents (`.FCStd`), their sketches.
    Freecad,
    /// SolveSpace models (`.slvs`), each sketch group of them.
    Solvespace,
}

/// One file of a source, pinned.
#[derive(Deserialize)]
pub struct File {
    pub name: String,
    pub url: String,
    pub size: u64,
    /// Lower-case hex; empty for a file not pinned yet (`fetch` then says
    /// what it is).
    pub sha256: String,
}

pub fn manifest_path() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("sources.toml")
}

pub fn load() -> Result<Manifest, String> {
    let path = manifest_path();
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    toml::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
}

/// Where the corpora are kept: `GCS_CORPUS_DIR`, or a `gcs-corpus` folder in
/// the user's cache (`%LOCALAPPDATA%`, `~/Library/Caches`,
/// `$XDG_CACHE_HOME` or `~/.cache`). Never in the repository.
pub fn cache_dir() -> PathBuf {
    if let Some(dir) = env::var_os("GCS_CORPUS_DIR") {
        return PathBuf::from(dir);
    }
    let home = env::var_os("HOME").map(PathBuf::from);
    let base = if cfg!(windows) {
        env::var_os("LOCALAPPDATA").map(PathBuf::from)
    } else if cfg!(target_os = "macos") {
        home.map(|h| h.join("Library/Caches"))
    } else {
        (env::var_os("XDG_CACHE_HOME").map(PathBuf::from))
            .or_else(|| home.map(|h| h.join(".cache")))
    };
    base.unwrap_or_else(|| PathBuf::from("."))
        .join("gcs-corpus")
}

impl Source {
    /// Where its files are downloaded to.
    pub fn downloads(&self) -> PathBuf {
        cache_dir().join("downloads").join(&self.name)
    }

    /// Where its cases are written, as gcs documents.
    pub fn converted(&self) -> PathBuf {
        cache_dir().join("converted").join(&self.name)
    }
}
