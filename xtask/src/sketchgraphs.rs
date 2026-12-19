//! SketchGraphs' raw sketches: Onshape's own JSON of each sketch feature, in
//! `shard_*.tar.zst` (a tar of JSON files, each a list of the sketches of one
//! part studio, compressed with zstd).

use std::collections::BTreeMap;
use std::fs;
use std::io::{self, BufRead, BufReader, Read};

use ruzstd::decoding::{FrameDecoder, StreamingDecoder};
use serde_json::{json, Value};

use crate::cases;
use crate::fetch;
use crate::onshape;
use crate::sources::Source;

/// A zstd stream of any number of frames.
struct Zstd {
    decoder: Option<StreamingDecoder<BufReader<fs::File>, FrameDecoder>>,
}

impl Zstd {
    fn open(file: fs::File) -> io::Result<Self> {
        let decoder = StreamingDecoder::new(BufReader::with_capacity(1 << 20, file))
            .map_err(|e| io::Error::other(e.to_string()))?;
        Ok(Self {
            decoder: Some(decoder),
        })
    }
}

impl Read for Zstd {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        loop {
            let Some(decoder) = self.decoder.as_mut() else {
                return Ok(0);
            };
            let n = decoder.read(buf)?;
            if n > 0 || buf.is_empty() {
                return Ok(n);
            }
            // That frame is over; another may follow.
            let mut source = self.decoder.take().expect("there").into_inner();
            if source.fill_buf()?.is_empty() {
                return Ok(0);
            }
            let next =
                StreamingDecoder::new(source).map_err(|e| io::Error::other(e.to_string()))?;
            self.decoder = Some(next);
        }
    }
}

/// Every JSON file of every shard of `source` that is here, as
/// `each(name, value)`, until `limit` files (where there is one).
pub fn each_file(
    source: &Source,
    limit: Option<usize>,
    mut each: impl FnMut(&str, Value),
) -> Result<usize, String> {
    each_text(source, limit, |name, text| {
        // Some are empty, or not JSON: counted, as none.
        each(name, serde_json::from_str(text).unwrap_or(Value::Null));
        true
    })
}

/// [`each_file`] with the text of each file, unread, for as long as `each`
/// says to go on.
fn each_text(
    source: &Source,
    limit: Option<usize>,
    mut each: impl FnMut(&str, &str) -> bool,
) -> Result<usize, String> {
    let mut done = 0;
    let here: Vec<_> = (source.files.iter())
        .filter(|f| source.downloads().join(&f.name).exists())
        .collect();
    if here.is_empty() {
        return Err(format!(
            "{}: nothing downloaded (cargo xtask corpus fetch {})",
            source.name, source.name
        ));
    }
    for file in &source.files {
        if !here.iter().any(|h| h.name == file.name) {
            eprintln!("  {}: not here, left out", file.name);
        }
    }
    for file in here {
        let path = fetch::path_of(source, &file.name)?;
        let opened = fs::File::open(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let stream = Zstd::open(opened).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut archive = tar::Archive::new(stream);
        let entries = archive
            .entries()
            .map_err(|e| format!("{}: {e}", path.display()))?;
        for entry in entries {
            if limit.is_some_and(|n| done >= n) {
                return Ok(done);
            }
            let mut entry = entry.map_err(|e| format!("{}: {e}", path.display()))?;
            let name = entry
                .path()
                .map_err(|e| e.to_string())?
                .display()
                .to_string();
            if !name.ends_with(".json") {
                continue;
            }
            let mut text = String::new();
            entry
                .read_to_string(&mut text)
                .map_err(|e| format!("{name}: {e}"))?;
            done += 1;
            if !each(&name, &text) {
                return Ok(done);
            }
        }
    }
    Ok(done)
}

/// The sketch a case was converted from (`<file>_<k>`, as `convert` names
/// it), as SketchGraphs has it, written out.
pub fn show(source: &Source, id: &str) -> Result<(), String> {
    let usage = || format!("{id}: an id is <file>_<k>");
    let (stem, k) = id.rsplit_once('_').ok_or_else(usage)?;
    let k: usize = k.parse().map_err(|_| usage())?;
    let mut found = None;
    each_text(source, None, |name, text| {
        let s = name.rsplit(['/', '\\']).next().unwrap_or(name);
        if s.trim_end_matches(".json") != stem {
            return true;
        }
        found = Some(serde_json::from_str::<Value>(text).unwrap_or(Value::Null));
        false
    })?;
    let file = found.ok_or_else(|| format!("{id}: no such file here"))?;
    let sketch = file
        .get(k)
        .ok_or_else(|| format!("{id}: the file has no sketch {k}"))?;
    println!(
        "{}",
        serde_json::to_string_pretty(sketch).map_err(|e| e.to_string())?
    );
    Ok(())
}

fn bump(map: &mut BTreeMap<String, usize>, key: impl Into<String>) {
    *map.entry(key.into()).or_default() += 1;
}

/// What the sketches of `source` are made of: entities and constraints by
/// type, references outside the sketch, dimensions and their expressions.
pub fn census(source: &Source, limit: Option<usize>) -> Result<(), String> {
    let mut entities = BTreeMap::new();
    let mut constraints = BTreeMap::new();
    let mut external = BTreeMap::new();
    let mut expressions = BTreeMap::new();
    let mut units = BTreeMap::new();
    let mut parameters = BTreeMap::new();
    let mut sizes = Vec::new();
    let (mut sketches, mut with_external, mut driven) = (0usize, 0usize, 0usize);
    let mut unread = 0usize;
    let files = each_file(source, limit, |_, value| {
        unread += usize::from(!value.is_array());
        for sketch in value.as_array().into_iter().flatten() {
            sketches += 1;
            let es = sketch["entities"].as_array().cloned().unwrap_or_default();
            let cs = sketch["constraints"]
                .as_array()
                .cloned()
                .unwrap_or_default();
            sizes.push(es.len());
            for e in &es {
                let t = e["typeName"].as_str().unwrap_or("?");
                let g = e["message"]["geometry"]["typeName"].as_str().unwrap_or("");
                bump(&mut entities, format!("{t} {g}").trim().to_string());
            }
            let mut any_external = false;
            for c in &cs {
                let m = &c["message"];
                let kind = m["constraintType"].as_str().unwrap_or("?").to_string();
                bump(&mut constraints, kind.clone());
                for p in m["parameters"].as_array().into_iter().flatten() {
                    let id = p["message"]["parameterId"].as_str().unwrap_or("?");
                    bump(&mut parameters, format!("{kind} {id}"));
                    if id.starts_with("external") {
                        any_external = true;
                        bump(&mut external, kind.clone());
                    }
                    if id == "driven" && p["message"]["value"].as_bool() == Some(true) {
                        driven += 1;
                    }
                    if let Some(x) = p["message"]["expression"].as_str() {
                        let words: Vec<&str> = x.split_whitespace().collect();
                        let plain = words.len() <= 2
                            && words.first().is_some_and(|w| w.parse::<f64>().is_ok());
                        bump(
                            &mut expressions,
                            if plain {
                                "a number and a unit"
                            } else {
                                "something else"
                            },
                        );
                        if plain {
                            bump(&mut units, words.get(1).copied().unwrap_or("(none)"));
                        }
                    }
                }
            }
            with_external += usize::from(any_external);
        }
    })?;
    sizes.sort_unstable();
    let at = |q: f64| {
        sizes
            .get(((sizes.len().max(1) - 1) as f64 * q) as usize)
            .copied()
            .unwrap_or(0)
    };
    println!(
        "  {files} files ({unread} empty or no list), {sketches} sketches; entities a sketch: median {}, 90% {}, 99% {}, most {}",
        at(0.5),
        at(0.9),
        at(0.99),
        at(1.0)
    );
    println!("  {with_external} sketches refer outside themselves; {driven} dimensions are driven (for reference)");
    for (title, map) in [
        ("entities", &entities),
        ("constraints", &constraints),
        ("constraints referring outside the sketch", &external),
        ("expressions", &expressions),
        ("units", &units),
    ] {
        println!("  {title}:");
        let mut rows: Vec<_> = map.iter().collect();
        rows.sort_by(|a, b| b.1.cmp(a.1));
        for (k, n) in rows {
            println!("    {n:>9}  {k}");
        }
    }
    if std::env::var_os("XTASK_PARAMETERS").is_some() {
        println!("  parameters:");
        for (k, n) in &parameters {
            println!("    {n:>9}  {k}");
        }
    }
    Ok(())
}

/// Converts the sketches of the shards that are here: each one all of which
/// is converted, as a case (`cases.rs`), and a manifest of how many
/// constraints of each kind were converted, and why the rest were not.
pub fn convert(source: &Source, limit: Option<usize>, files: bool) -> Result<(), String> {
    let dir = source.converted();
    let mut writer = cases::Writer::create(&dir, files)?;
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut left: BTreeMap<String, usize> = BTreeMap::new();
    let (mut sketches, mut empty) = (0usize, 0usize);
    let mut failed = None;
    let read = each_file(source, limit, |name, value| {
        let stem = name
            .rsplit(['/', '\\'])
            .next()
            .unwrap_or(name)
            .trim_end_matches(".json")
            .to_string();
        for (k, feature) in value.as_array().into_iter().flatten().enumerate() {
            sketches += 1;
            let c = onshape::convert(feature);
            for (what, n) in &c.counts {
                *counts.entry(what.clone()).or_default() += n;
            }
            if let Some(why) = &c.left {
                bump(&mut left, why.clone());
                continue;
            }
            if c.constraints == 0 {
                empty += 1;
                continue;
            }
            let Some(sketch) = c.sketch else { continue };
            let id = format!("{stem}_{k}");
            let model = gcs::interchange::Model::Sketch {
                sketch: Box::new(sketch),
            };
            let more =
                json!({"entities": c.entities, "constraints": c.constraints, "size": c.size});
            if let Err(why) = writer.case(&id, "sketchgraphs", &model, more) {
                failed.get_or_insert(why);
            }
        }
    })?;
    if let Some(why) = failed {
        return Err(why);
    }
    let written = writer.count;
    let generator = format!("cargo xtask corpus convert {}", source.name);
    writer.finish(&generator)?;
    let manifest = json!({
        "generator": generator,
        "source": source.title,
        "licence": source.licence,
        "attribution": source.attribution,
        "files": read,
        "sketches": sketches,
        "written": written,
        "without_constraints": empty,
        "counts": counts,
        "left_out": left,
    });
    let text = serde_json::to_string_pretty(&manifest).map_err(|e| e.to_string())? + "\n";
    fs::write(dir.join("manifest.json"), text).map_err(|e| format!("{}: {e}", dir.display()))?;
    let total = counts.get("constraints").copied().unwrap_or(0);
    let not = (counts.iter())
        .filter(|(k, _)| k.starts_with("not converted"))
        .map(|(_, n)| n)
        .sum::<usize>();
    println!(
        "  {read} files, {sketches} sketches, {written} written to {} ({} left out, {empty} without constraints)",
        dir.display(),
        left.values().sum::<usize>()
    );
    println!(
        "  constraints: {total}, converted {} ({:.4}), not {not}",
        total - not,
        (total - not) as f64 / total.max(1) as f64
    );
    for (what, n) in &counts {
        println!("    {n:>9}  {what}");
    }
    Ok(())
}
