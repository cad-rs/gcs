//! The converted cases of a source: one line of JSON each, gzipped
//! (`converted/<source>/cases.jsonl.gz`), and a manifest of what became of
//! the source (`manifest.json`). A line is
//! `{"id": …, "family": …, "expect": …, "document": <a gcs document>}` and
//! whatever else the converter says of the case.
//!
//! `--files` writes them as well the way the corpora's `export_benchmark`
//! does (`converted/<source>/files/`: a `manifest.json` and `<id>.json` for
//! each), which the tools in `tools/` read.

use std::fs;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};

use flate2::read::GzDecoder;
use flate2::write::GzEncoder;
use flate2::Compression;
use gcs::interchange::Model;
use serde_json::{json, Value};

/// Writes cases as they come.
pub struct Writer {
    lines: GzEncoder<BufWriter<fs::File>>,
    files: Option<(PathBuf, Vec<Value>)>,
    pub count: usize,
}

impl Writer {
    pub fn create(dir: &Path, files: bool) -> Result<Self, String> {
        fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let path = dir.join("cases.jsonl.gz");
        let file = fs::File::create(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let files = if files {
            let to = dir.join("files");
            fs::create_dir_all(&to).map_err(|e| format!("{}: {e}", to.display()))?;
            Some((to, Vec::new()))
        } else {
            None
        };
        Ok(Self {
            lines: GzEncoder::new(BufWriter::new(file), Compression::default()),
            files,
            count: 0,
        })
    }

    /// One case; `more` is put in its line beside the rest.
    pub fn case(
        &mut self,
        id: &str,
        family: &str,
        model: &Model,
        more: Value,
    ) -> Result<(), String> {
        let text = model.to_json().map_err(|e| format!("{id}: {e}"))?;
        let document: Value = serde_json::from_str(&text).map_err(|e| format!("{id}: {e}"))?;
        let mut line = json!({"id": id, "family": family, "expect": "real"});
        if let Value::Object(more) = more {
            line.as_object_mut().expect("an object").extend(more);
        }
        if let Some((dir, entries)) = &mut self.files {
            fs::write(dir.join(format!("{id}.json")), &text).map_err(|e| format!("{id}: {e}"))?;
            entries.push(line.clone());
        }
        line["document"] = document;
        serde_json::to_writer(&mut self.lines, &line).map_err(|e| format!("{id}: {e}"))?;
        self.lines
            .write_all(b"\n")
            .map_err(|e| format!("{id}: {e}"))?;
        self.count += 1;
        Ok(())
    }

    /// Finishes the file, and the manifest of `--files`.
    pub fn finish(self, generator: &str) -> Result<(), String> {
        let mut inner = self.lines.finish().map_err(|e| e.to_string())?;
        inner.flush().map_err(|e| e.to_string())?;
        if let Some((dir, entries)) = self.files {
            let manifest =
                json!({"generator": generator, "count": entries.len(), "cases": entries});
            let text = serde_json::to_string_pretty(&manifest).map_err(|e| e.to_string())? + "\n";
            fs::write(dir.join("manifest.json"), text)
                .map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        Ok(())
    }
}

/// Every case of `dir`, as `each(line, model)`, until `limit` (where there
/// is one).
pub fn each(
    dir: &Path,
    limit: Option<usize>,
    mut each: impl FnMut(&Value, Model) -> Result<(), String>,
) -> Result<usize, String> {
    let path = dir.join("cases.jsonl.gz");
    let file = fs::File::open(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let reader = BufReader::new(GzDecoder::new(BufReader::new(file)));
    let mut done = 0;
    for line in reader.lines() {
        if limit.is_some_and(|n| done >= n) {
            break;
        }
        let line = line.map_err(|e| format!("{}: {e}", path.display()))?;
        let mut value: Value =
            serde_json::from_str(&line).map_err(|e| format!("{}: {e}", path.display()))?;
        let document = value["document"].take();
        let model = Model::from_json(&document.to_string())
            .map_err(|e| format!("{}: {e:?}", value["id"]))?;
        each(&value, model)?;
        done += 1;
    }
    Ok(done)
}
