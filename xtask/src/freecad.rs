//! FreeCAD documents (`.FCStd`, a zip with the document as
//! `Document.xml`): their sketches (`Sketcher::SketchObject`), each as a
//! case (`<the first 12 digits of the file's object id>_<the sketch's name>`).
//! The converter is `fcsketch.rs`.

use std::collections::BTreeMap;
use std::fs;
use std::io::Read;

use roxmltree::{Document, Node};
use serde_json::json;

use crate::cases;
use crate::fcsketch;
use crate::github::{self, Blob};
use crate::sources::Source;

/// Every document of `source` that is here, as `each(file, text of its
/// Document.xml or why there is none)`, until `limit` documents (where
/// there is one) or `each` says to stop.
pub fn each_document(
    source: &Source,
    limit: Option<usize>,
    mut each: impl FnMut(&Blob, Result<String, String>) -> bool,
) -> Result<usize, String> {
    let blobs = github::tree(source)?;
    let mut done = 0;
    let mut missing = 0;
    for blob in &blobs {
        if limit.is_some_and(|n| done >= n) {
            break;
        }
        let path = github::blob_path(source, blob);
        let Ok(file) = fs::File::open(&path) else {
            missing += 1;
            continue;
        };
        let text = (zip::ZipArchive::new(file).map_err(|e| e.to_string())).and_then(|mut z| {
            let mut entry = z.by_name("Document.xml").map_err(|e| e.to_string())?;
            let mut text = String::new();
            entry.read_to_string(&mut text).map_err(|e| e.to_string())?;
            Ok(text)
        });
        done += 1;
        if !each(blob, text) {
            break;
        }
    }
    if missing > 0 {
        eprintln!(
            "  {missing} files not here, left out (cargo xtask corpus fetch {})",
            source.name
        );
    }
    Ok(done)
}

/// The child of `node` with the tag.
pub fn child<'a, 'i>(node: Node<'a, 'i>, tag: &str) -> Option<Node<'a, 'i>> {
    node.children().find(|n| n.has_tag_name(tag))
}

/// The properties of an object (or of the document), by name.
pub fn properties<'a, 'i>(node: Node<'a, 'i>) -> BTreeMap<String, Node<'a, 'i>> {
    (child(node, "Properties").into_iter())
        .flat_map(|p| p.children())
        .filter(|n| n.has_tag_name("Property"))
        .filter_map(|n| Some((n.attribute("name")?.to_string(), n)))
        .collect()
}

/// A string property's value.
pub fn string(props: &BTreeMap<String, Node>, name: &str) -> Option<String> {
    let p = props.get(name)?;
    Some(child(*p, "String")?.attribute("value")?.to_string())
}

/// The sketches of a document: each one's name and its object data.
pub fn sketches<'a, 'i>(doc: &'a Document<'i>) -> Vec<(String, Node<'a, 'i>)> {
    let root = doc.root_element();
    let names: Vec<&str> = (child(root, "Objects").into_iter())
        .flat_map(|o| o.children())
        .filter(|n| n.has_tag_name("Object"))
        .filter(|n| n.attribute("type") == Some("Sketcher::SketchObject"))
        .filter_map(|n| n.attribute("name"))
        .collect();
    (child(root, "ObjectData").into_iter())
        .flat_map(|o| o.children())
        .filter(|n| n.has_tag_name("Object"))
        .filter_map(|n| {
            let name = n.attribute("name")?;
            names.contains(&name).then(|| (name.to_string(), n))
        })
        .collect()
}

/// A case's id: the file's and the sketch's.
pub fn case_id(blob: &Blob, sketch: &str) -> String {
    format!("{}_{sketch}", &blob.sha[..12])
}

fn bump(map: &mut BTreeMap<String, usize>, key: impl Into<String>) {
    *map.entry(key.into()).or_default() += 1;
}

/// The version of FreeCAD that wrote a document, to its minor number.
fn version(doc: &Document) -> String {
    let v = doc
        .root_element()
        .attribute("ProgramVersion")
        .unwrap_or("?");
    let digits: String = v
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    let mut parts = digits.split('.');
    match (parts.next(), parts.next()) {
        (Some(a), Some(b)) => format!("{a}.{b}"),
        _ => v.to_string(),
    }
}

/// What the documents of `source` hold: versions, objects, sketches, and
/// their geometry and constraints by kind.
pub fn census(source: &Source, limit: Option<usize>) -> Result<(), String> {
    let mut versions = BTreeMap::new();
    let mut objects = BTreeMap::new();
    let mut licences = BTreeMap::new();
    let mut geometry = BTreeMap::new();
    let mut constraints = BTreeMap::new();
    let mut attributes = BTreeMap::new();
    let mut other = BTreeMap::new();
    let mut sizes = Vec::new();
    let (mut sketches_n, mut unread, mut authored, mut with_sketches) = (0usize, 0, 0, 0);
    let documents = each_document(source, limit, |_, text| {
        let Ok(text) = text else {
            unread += 1;
            return true;
        };
        let Ok(doc) = Document::parse(&text) else {
            unread += 1;
            return true;
        };
        bump(&mut versions, version(&doc));
        let props = properties(doc.root_element());
        bump(
            &mut licences,
            string(&props, "License").unwrap_or_else(|| "(none)".into()),
        );
        authored += usize::from(string(&props, "CreatedBy").is_some_and(|s| !s.trim().is_empty()));
        for o in (child(doc.root_element(), "Objects").into_iter()).flat_map(|o| o.children()) {
            if let Some(t) = o.attribute("type") {
                bump(&mut objects, t);
            }
        }
        let list = sketches(&doc);
        with_sketches += usize::from(!list.is_empty());
        for (_, sketch) in list {
            sketches_n += 1;
            let census = fcsketch::census(sketch);
            sizes.push(census.geometry.len());
            for g in &census.geometry {
                bump(&mut geometry, g.clone());
            }
            for c in &census.constraints {
                bump(&mut constraints, c.clone());
            }
            for (k, n) in census.attributes {
                *attributes.entry(k).or_default() += n;
            }
            for (k, n) in census.other {
                *other.entry(k).or_default() += n;
            }
        }
        true
    })?;
    sizes.sort_unstable();
    let at = |q: f64| {
        (sizes.get(((sizes.len().max(1) - 1) as f64 * q) as usize))
            .copied()
            .unwrap_or(0)
    };
    println!(
        "  {documents} documents ({unread} not read), {with_sketches} with sketches, {sketches_n} sketches; geometry a sketch: median {}, 90% {}, 99% {}, most {}",
        at(0.5),
        at(0.9),
        at(0.99),
        at(1.0)
    );
    println!("  {authored} documents name who made them (CreatedBy)");
    for (title, map, most) in [
        ("versions of FreeCAD", &versions, usize::MAX),
        ("licences the documents state", &licences, 20),
        ("objects", &objects, 40),
        ("geometry", &geometry, usize::MAX),
        ("constraints, by what they are on", &constraints, usize::MAX),
        ("attributes of constraints", &attributes, usize::MAX),
        ("other", &other, usize::MAX),
    ] {
        println!("  {title}:");
        let mut rows: Vec<_> = map.iter().collect();
        rows.sort_by(|a, b| b.1.cmp(a.1));
        for (k, n) in rows.into_iter().take(most) {
            println!("    {n:>9}  {k}");
        }
    }
    Ok(())
}

/// The sketch a case was converted from, as the document has it.
pub fn show(source: &Source, id: &str) -> Result<(), String> {
    let (file, name) = id
        .split_once('_')
        .ok_or_else(|| format!("{id}: an id is <file>_<sketch>"))?;
    let blobs = github::tree(source)?;
    let blob = (blobs.iter())
        .find(|b| b.sha.starts_with(file))
        .ok_or_else(|| format!("{id}: no such file"))?;
    let mut found = None;
    each_document(source, None, |b, text| {
        if b.sha != blob.sha {
            return true;
        }
        found = Some(text);
        false
    })?;
    let text = found.ok_or_else(|| format!("{id}: not here"))??;
    let doc = Document::parse(&text).map_err(|e| format!("{id}: {e}"))?;
    println!("{} ({})", blob.path, version(&doc));
    let (_, node) = (sketches(&doc).into_iter())
        .find(|(n, _)| n == name)
        .ok_or_else(|| format!("{id}: no sketch {name}"))?;
    println!("{}", &text[node.range()]);
    Ok(())
}

/// Converts the sketches of the documents that are here: each one all of
/// which is converted, as a case, and a manifest of what was converted and
/// why the rest was not.
pub fn convert(source: &Source, limit: Option<usize>, files: bool) -> Result<(), String> {
    let dir = source.converted();
    let mut writer = cases::Writer::create(&dir, files)?;
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut left: BTreeMap<String, usize> = BTreeMap::new();
    let (mut sketches_n, mut empty, mut unread) = (0usize, 0usize, 0usize);
    let mut failed = None;
    let read = each_document(source, limit, |blob, text| {
        let Ok(text) = text else {
            unread += 1;
            return true;
        };
        let Ok(doc) = Document::parse(&text) else {
            unread += 1;
            return true;
        };
        let props = properties(doc.root_element());
        let author = string(&props, "CreatedBy").unwrap_or_default();
        let licence = string(&props, "License").unwrap_or_default();
        for (name, node) in sketches(&doc) {
            sketches_n += 1;
            let c = fcsketch::convert(node);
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
            let id = case_id(blob, &name);
            let model = gcs::interchange::Model::Sketch {
                sketch: Box::new(sketch),
            };
            let more = json!({
                "entities": c.entities,
                "constraints": c.constraints,
                "size": c.size,
                "path": blob.path,
                "sketch": name,
                "version": version(&doc),
                "author": author,
                "licence_stated": licence,
            });
            if let Err(why) = writer.case(&id, "freecad", &model, more) {
                failed.get_or_insert(why);
            }
        }
        true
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
        "documents": read,
        "not_read": unread,
        "sketches": sketches_n,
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
        "  {read} documents ({unread} not read), {sketches_n} sketches, {written} written to {} ({} left out, {empty} without constraints)",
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
    println!("  left out:");
    for (why, n) in &left {
        println!("    {n:>9}  {why}");
    }
    Ok(())
}
