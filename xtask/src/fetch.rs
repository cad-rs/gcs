//! Downloading the pinned files, checking them, and asking upstream whether
//! the pins are still where each source is.

use std::fs;
use std::io::{Read, Write};
use std::path::Path;

use sha2::{Digest, Sha256};

use crate::github;
use crate::sources::{File, Source, Upstream};

/// What every request goes through: the proxy of the environment as curl
/// picks it, the one for HTTPS before `ALL_PROXY` (ureq's own order is the
/// other way round).
pub fn agent() -> ureq::Agent {
    const ORDER: [&str; 6] = [
        "HTTPS_PROXY",
        "https_proxy",
        "ALL_PROXY",
        "all_proxy",
        "HTTP_PROXY",
        "http_proxy",
    ];
    let proxy = (ORDER.iter())
        .filter_map(|name| std::env::var(name).ok())
        .find_map(|value| ureq::Proxy::new(&value).ok());
    ureq::Agent::config_builder().proxy(proxy).build().into()
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// The SHA-256 of what `reader` gives, and how many bytes, copied to `out`
/// as it goes when there is one.
fn digest(mut reader: impl Read, mut out: Option<&mut fs::File>) -> std::io::Result<(String, u64)> {
    let mut hash = Sha256::new();
    let mut buffer = vec![0u8; 1 << 20];
    let mut total = 0u64;
    loop {
        let n = reader.read(&mut buffer)?;
        if n == 0 {
            break;
        }
        hash.update(&buffer[..n]);
        if let Some(out) = out.as_deref_mut() {
            out.write_all(&buffer[..n])?;
        }
        total += n as u64;
    }
    Ok((hex(&hash.finalize()), total))
}

/// Whether `found` is the file pinned: the same size, and the same SHA-256
/// where one is pinned.
fn check(file: &File, sha256: &str, size: u64) -> Result<(), String> {
    if size != file.size {
        return Err(format!("{}: {size} bytes, pinned {}", file.name, file.size));
    }
    if file.sha256.is_empty() {
        println!("  {}: not pinned; its sha256 is {sha256}", file.name);
    } else if sha256 != file.sha256 {
        return Err(format!(
            "{}: sha256 {sha256}, pinned {}",
            file.name, file.sha256
        ));
    }
    Ok(())
}

/// Downloads the files of `source` that are not there yet, each through a
/// `.part` file that becomes it once it is checked.
pub fn fetch(source: &Source) -> Result<(), String> {
    if github::pin(source).is_some() {
        return github::fetch(source);
    }
    let dir = source.downloads();
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    for file in &source.files {
        let path = dir.join(&file.name);
        if path.exists() {
            println!("  {}: here", file.name);
            continue;
        }
        println!(
            "  {}: downloading {} MB from {}",
            file.name,
            file.size >> 20,
            file.url
        );
        let part = dir.join(format!("{}.part", file.name));
        let mut out = fs::File::create(&part).map_err(|e| format!("{}: {e}", part.display()))?;
        let response = agent()
            .get(&file.url)
            .call()
            .map_err(|e| format!("{}: {e}", file.url))?;
        let reader = response.into_body().into_reader();
        let (sha256, size) =
            digest(reader, Some(&mut out)).map_err(|e| format!("{}: {e}", file.url))?;
        drop(out);
        if let Err(why) = check(file, &sha256, size) {
            let _ = fs::remove_file(&part);
            return Err(why);
        }
        fs::rename(&part, &path).map_err(|e| format!("{}: {e}", path.display()))?;
        println!("  {}: checked", file.name);
    }
    Ok(())
}

/// Checks again the files of `source` that are there.
pub fn verify(source: &Source) -> Result<(), String> {
    if github::pin(source).is_some() {
        return github::verify(source);
    }
    for file in &source.files {
        let path = source.downloads().join(&file.name);
        if !path.exists() {
            println!("  {}: not here", file.name);
            continue;
        }
        let reader = fs::File::open(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let (sha256, size) =
            digest(reader, None).map_err(|e| format!("{}: {e}", path.display()))?;
        check(file, &sha256, size)?;
        println!("  {}: as pinned", file.name);
    }
    Ok(())
}

/// Asks where `source` is now and says what of its pins is not; changes
/// nothing (a new pin is written into `sources.toml` by hand, with what it
/// changes in the measurements, and fetched).
pub fn update(source: &Source) -> Result<(), String> {
    match source.upstream {
        Upstream::Zenodo { record } => zenodo(source, record),
        Upstream::Http => http(source),
        Upstream::Github { .. } => github::update(source),
    }
}

fn zenodo(source: &Source, record: u64) -> Result<(), String> {
    let url = format!("https://zenodo.org/api/records/{record}/versions/latest");
    let text = agent()
        .get(&url)
        .call()
        .and_then(|r| r.into_body().read_to_string())
        .map_err(|e| format!("{url}: {e}"))?;
    let latest: serde_json::Value =
        serde_json::from_str(&text).map_err(|e| format!("{url}: {e}"))?;
    let id = latest["id"].as_u64().unwrap_or(0);
    let published = latest["metadata"]["publication_date"]
        .as_str()
        .unwrap_or("?");
    let licence = latest["metadata"]["license"]["id"].as_str().unwrap_or("?");
    if id == record {
        println!("  record {record} is the latest (published {published}, licence {licence})");
    } else {
        println!("  record {record} is not the latest: {id} is (published {published}, licence {licence})");
    }
    for file in latest["files"].as_array().into_iter().flatten() {
        let key = file["key"].as_str().unwrap_or("?");
        let size = file["size"].as_u64().unwrap_or(0);
        let checksum = file["checksum"].as_str().unwrap_or("?");
        match source.files.iter().find(|f| f.name == key) {
            Some(pinned) if pinned.size == size && id == record => println!("  {key}: as pinned"),
            Some(pinned) => println!(
                "  {key}: now {size} bytes ({checksum}), pinned {}",
                pinned.size
            ),
            None => println!("  {key}: not used ({size} bytes)"),
        }
    }
    Ok(())
}

fn http(source: &Source) -> Result<(), String> {
    for file in &source.files {
        match agent().head(&file.url).call() {
            Ok(response) => {
                let header = |name: &str| {
                    (response.headers().get(name))
                        .and_then(|v| v.to_str().ok())
                        .unwrap_or("?")
                        .to_string()
                };
                let length = header("content-length");
                let modified = header("last-modified");
                let same = length.parse::<u64>().is_ok_and(|n| n == file.size);
                let word = if same { "as pinned" } else { "CHANGED" };
                println!(
                    "  {}: {word} ({length} bytes, last modified {modified})",
                    file.name
                );
            }
            Err(e) => println!("  {}: {e}", file.name),
        }
    }
    Ok(())
}

/// Where a downloaded file is, or that it is not there.
pub fn path_of(source: &Source, name: &str) -> Result<std::path::PathBuf, String> {
    let path = source.downloads().join(name);
    if !Path::new(&path).exists() {
        return Err(format!(
            "{}: not downloaded (cargo xtask corpus fetch {})",
            path.display(),
            source.name
        ));
    }
    Ok(path)
}
