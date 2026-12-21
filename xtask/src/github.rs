//! A source in a GitHub repository, pinned by a commit (`Upstream::Github`):
//! the commit's tree says which files there are, how large, and their git
//! object ids (a SHA-1 of `blob <size>\0` and what the file holds), which is
//! what each is checked against. The files taken are kept by their object id
//! (`blobs/<id><take>`: some of their paths are not names a file system
//! takes), with the tree (`tree.json`: path, id and size of each).

use std::fs;
use std::io::Read;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Duration;

use serde::{Deserialize, Serialize};
use sha1::Digest as _;

use crate::fetch::agent;
use crate::sources::{Source, Upstream};

/// A file the commit has, of those the source takes.
#[derive(Serialize, Deserialize, Clone)]
pub struct Blob {
    pub path: String,
    /// Its git object id.
    pub sha: String,
    pub size: u64,
}

/// What the source's upstream says, where it is a repository.
pub struct Pin<'a> {
    pub repo: &'a str,
    pub commit: &'a str,
    pub take: &'a str,
    pub under: &'a str,
}

pub fn pin(source: &Source) -> Option<Pin<'_>> {
    match &source.upstream {
        Upstream::Github {
            repo,
            commit,
            take,
            under,
        } => Some(Pin {
            repo,
            commit,
            take,
            under,
        }),
        _ => None,
    }
}

impl Pin<'_> {
    fn takes(&self, path: &str) -> bool {
        path.starts_with(self.under) && path.to_lowercase().ends_with(&self.take.to_lowercase())
    }
}

fn tree_path(source: &Source) -> PathBuf {
    source.downloads().join("tree.json")
}

/// Where a file of the source is kept.
pub fn blob_path(source: &Source, blob: &Blob) -> PathBuf {
    let take = pin(source).map_or("", |p| p.take);
    (source.downloads().join("blobs")).join(format!("{}{take}", blob.sha))
}

/// The files the source takes, as its commit's tree has them (fetched).
pub fn tree(source: &Source) -> Result<Vec<Blob>, String> {
    let path = tree_path(source);
    let text = fs::read_to_string(&path).map_err(|_| {
        format!(
            "{}: nothing fetched (cargo xtask corpus fetch {})",
            source.name, source.name
        )
    })?;
    serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
}

/// How many files the source takes, and how many of them are here; none
/// where its tree is not fetched.
pub fn here(source: &Source) -> Option<(usize, usize)> {
    let blobs = tree(source).ok()?;
    let present = blobs
        .iter()
        .filter(|b| blob_path(source, b).exists())
        .count();
    Some((blobs.len(), present))
}

fn api(url: &str) -> Result<serde_json::Value, String> {
    let text = agent()
        .get(url)
        .header("Accept", "application/vnd.github+json")
        .header("User-Agent", "gcs-xtask")
        .call()
        .and_then(|r| r.into_body().read_to_string())
        .map_err(|e| format!("{url}: {e}"))?;
    serde_json::from_str(&text).map_err(|e| format!("{url}: {e}"))
}

/// A path as a URL has it: every byte but the unreserved ones and `/`
/// escaped.
fn escaped(path: &str) -> String {
    let mut out = String::new();
    for b in path.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'.' | b'_' | b'~' | b'/') {
            out.push(b as char);
        } else {
            out += &format!("%{b:02X}");
        }
    }
    out
}

/// The git object id of what a file holds.
fn object_id(bytes: &[u8]) -> String {
    let mut hash = sha1::Sha1::new();
    hash.update(format!("blob {}\0", bytes.len()).as_bytes());
    hash.update(bytes);
    hash.finalize().iter().map(|b| format!("{b:02x}")).collect()
}

fn download(pin: &Pin, blob: &Blob) -> Result<Vec<u8>, String> {
    let url = format!(
        "https://raw.githubusercontent.com/{}/{}/{}",
        pin.repo,
        pin.commit,
        escaped(&blob.path)
    );
    let mut last = String::new();
    for attempt in 0..5u32 {
        if attempt > 0 {
            std::thread::sleep(Duration::from_secs(2u64 << attempt));
        }
        let response = match agent().get(&url).header("User-Agent", "gcs-xtask").call() {
            Ok(r) => r,
            Err(e) => {
                last = format!("{url}: {e}");
                continue;
            }
        };
        let mut bytes = Vec::with_capacity(blob.size as usize);
        match (response.into_body().into_reader()).read_to_end(&mut bytes) {
            Ok(_) => return Ok(bytes),
            Err(e) => last = format!("{url}: {e}"),
        }
    }
    Err(last)
}

fn check(blob: &Blob, bytes: &[u8]) -> Result<(), String> {
    if bytes.len() as u64 != blob.size {
        return Err(format!(
            "{}: {} bytes, the commit has {}",
            blob.path,
            bytes.len(),
            blob.size
        ));
    }
    let id = object_id(bytes);
    if id != blob.sha {
        return Err(format!(
            "{}: object {id}, the commit has {}",
            blob.path, blob.sha
        ));
    }
    Ok(())
}

/// Fetches the commit's tree (once: it never changes), then each file taken
/// that is not here, several at a time, each checked before it is kept.
pub fn fetch(source: &Source) -> Result<(), String> {
    let pin = pin(source).expect("a repository");
    let dir = source.downloads().join("blobs");
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let path = tree_path(source);
    if !path.exists() {
        let url = format!(
            "https://api.github.com/repos/{}/git/trees/{}?recursive=1",
            pin.repo, pin.commit
        );
        let tree = api(&url)?;
        if tree["truncated"].as_bool() != Some(false) {
            return Err(format!("{url}: the tree is cut short"));
        }
        let mut blobs: Vec<Blob> = (tree["tree"].as_array().into_iter().flatten())
            .filter(|e| e["type"] == "blob")
            .filter_map(|e| {
                Some(Blob {
                    path: e["path"].as_str()?.to_string(),
                    sha: e["sha"].as_str()?.to_string(),
                    size: e["size"].as_u64()?,
                })
            })
            .filter(|b| pin.takes(&b.path))
            .collect();
        blobs.sort_by(|a, b| a.path.cmp(&b.path));
        let text = serde_json::to_string_pretty(&blobs).map_err(|e| e.to_string())? + "\n";
        fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        println!(
            "  the tree of {} at {}: {} files taken",
            pin.repo,
            pin.commit,
            blobs.len()
        );
    }
    let blobs = tree(source)?;
    let wanted: Vec<&Blob> = (blobs.iter())
        .filter(|b| !blob_path(source, b).exists())
        .collect();
    let bytes: u64 = wanted.iter().map(|b| b.size).sum();
    println!(
        "  {} files here, {} to download ({} MB)",
        blobs.len() - wanted.len(),
        wanted.len(),
        bytes >> 20
    );
    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    let failed = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(blob) = wanted.get(i) else { break };
                let kept = download(&pin, blob).and_then(|bytes| {
                    check(blob, &bytes)?;
                    let to = blob_path(source, blob);
                    let part = to.with_extension("part");
                    fs::write(&part, &bytes).map_err(|e| format!("{}: {e}", part.display()))?;
                    fs::rename(&part, &to).map_err(|e| format!("{}: {e}", to.display()))
                });
                if let Err(why) = kept {
                    failed.lock().expect("not poisoned").push(why);
                }
                let n = done.fetch_add(1, Ordering::Relaxed) + 1;
                if n.is_multiple_of(250) {
                    println!("  {n} of {}", wanted.len());
                }
            });
        }
    });
    let failed = failed.into_inner().expect("not poisoned");
    for why in failed.iter().take(10) {
        eprintln!("  {why}");
    }
    if !failed.is_empty() {
        return Err(format!(
            "{}: {} files not fetched (fetch again for the rest)",
            source.name,
            failed.len()
        ));
    }
    println!("  all {} checked", blobs.len());
    Ok(())
}

/// Checks again the files that are here against the commit's tree.
pub fn verify(source: &Source) -> Result<(), String> {
    let blobs = tree(source)?;
    let (mut checked, mut missing) = (0usize, 0usize);
    for blob in &blobs {
        let path = blob_path(source, blob);
        let Ok(bytes) = fs::read(&path) else {
            missing += 1;
            continue;
        };
        check(blob, &bytes)?;
        checked += 1;
    }
    println!("  {checked} files as the commit has them, {missing} not here");
    Ok(())
}

/// How far the default branch is past the pinned commit, and which of the
/// files taken it has changed since.
pub fn update(source: &Source) -> Result<(), String> {
    let pin = pin(source).expect("a repository");
    let repo = api(&format!("https://api.github.com/repos/{}", pin.repo))?;
    let branch = repo["default_branch"].as_str().unwrap_or("HEAD");
    let licence = repo["license"]["spdx_id"].as_str().unwrap_or("?");
    let url = format!(
        "https://api.github.com/repos/{}/compare/{}...{branch}",
        pin.repo, pin.commit
    );
    let compare = api(&url)?;
    let ahead = compare["ahead_by"].as_u64().unwrap_or(0);
    let head = compare["commits"]
        .as_array()
        .and_then(|c| c.last())
        .map_or(pin.commit, |c| c["sha"].as_str().unwrap_or("?"));
    if ahead == 0 {
        println!(
            "  {branch} is at the commit pinned ({}; licence as GitHub reads it: {licence})",
            pin.commit
        );
        return Ok(());
    }
    println!("  {branch} is {ahead} commits past the pin, at {head} (licence as GitHub reads it: {licence})");
    let files = compare["files"].as_array().cloned().unwrap_or_default();
    let taken: Vec<_> = (files.iter())
        .filter(|f| pin.takes(f["filename"].as_str().unwrap_or("")))
        .collect();
    println!(
        "  of the {} files changed (GitHub lists at most 300), {} are taken:",
        files.len(),
        taken.len()
    );
    for f in taken.iter().take(20) {
        println!(
            "    {:<9} {}",
            f["status"].as_str().unwrap_or("?"),
            f["filename"].as_str().unwrap_or("?")
        );
    }
    Ok(())
}
