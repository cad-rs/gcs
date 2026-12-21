//! `sample <source> <n>`: n converted cases of a source that may be put in
//! the repository, written into `tests/real_<kind>/manifest.json` with what
//! gcs makes of them now, for `tests/real_<kind>.rs` to hold it to.
//!
//! Which: the assemblies whose poses as stored meet their constraints (to
//! 1e-9 of their size), with no conflict, of 2 to 60 bodies and at least one
//! constraint, taken in turn from each mix of constraint kinds there is, the
//! commonest mix first (the order within a mix is that of a hash of the id,
//! so the same archive gives the same sample), until there are n.
//!
//! The sketches (`sketches`) likewise, of 3 to 80 entities and at least 3
//! constraints, one a document, from documents that name who made them and
//! state a licence that lets them be copied with credit (Creative Commons
//! Attribution, without NonCommercial, ShareAlike or NoDerivatives; CC0;
//! the public domain: the library's licence is CC-BY 3.0, but a document may
//! say less, and FreeCAD's default says "All rights reserved"); and that,
//! drawn off by a hundredth of their size (`drift_free_params`, seeded with
//! a hash of the id), solve again: whether they came back too (to where a
//! solve from the geometry as stored goes) is written with them. The credit is written beside the manifest (`README.md`).

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use gcs::interchange::Model;
use gcs::rigid3d::{
    diagnose_assembly, ConstraintKind, ConstraintSolver, ConstraintSystem, PoseSolveOptions,
};
use glam::{DQuat, DVec3};
use serde_json::{json, Value};

use crate::cases;
use crate::sources::{Format, Source};

fn size(positions: &[DVec3]) -> f64 {
    let n = positions.len().max(1) as f64;
    let middle = positions.iter().copied().sum::<DVec3>() / n;
    positions
        .iter()
        .map(|p| (*p - middle).length())
        .fold(1e-3, f64::max)
}

fn residual(system: &ConstraintSystem, positions: &[DVec3], rotations: &[DQuat]) -> f64 {
    let options = PoseSolveOptions {
        max_iterations: 0,
        ..PoseSolveOptions::default()
    };
    (ConstraintSolver::with_options(options))
        .solve_from(system, positions.to_vec(), rotations.to_vec())
        .residual
}

/// The kinds of constraint in a system, a joint by its kind.
fn mix(system: &ConstraintSystem) -> String {
    let mut kinds: Vec<String> = (system.active_constraints())
        .map(|(_, c)| match &c.kind {
            ConstraintKind::Joint { joint, .. } => format!("{joint:?}")
                .split([' ', '{'])
                .next()
                .unwrap_or("?")
                .to_string(),
            other => format!("{other:?}")
                .split([' ', '{', '('])
                .next()
                .unwrap_or("?")
                .to_string(),
        })
        .collect();
    kinds.sort();
    kinds.dedup();
    kinds.join("+")
}

fn hash(text: &str) -> u64 {
    // FNV-1a.
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

pub fn sample(source: &Source, n: usize) -> Result<(), String> {
    if !source.redistribute {
        return Err(format!(
            "{}: its cases may not be put in the repository ({})",
            source.name, source.licence
        ));
    }
    match source.format {
        Format::Automate => {}
        Format::Freecad => return sketches(source, n),
        _ => return Err(format!("{}: no sample of its kind yet", source.name)),
    }
    // mix -> (hash, line with its document and what gcs makes of it)
    let mut by_mix: BTreeMap<String, Vec<(u64, Value)>> = BTreeMap::new();
    cases::each(&source.converted(), None, |line, model| {
        let id = line["id"].as_str().unwrap_or("?").to_string();
        let document: Value =
            serde_json::from_str(&model.to_json().map_err(|e| format!("{id}: {e}"))?)
                .map_err(|e| format!("{id}: {e}"))?;
        let Model::Assembly {
            system,
            positions,
            rotations,
        } = model
        else {
            return Ok(());
        };
        if !(2..=60).contains(&positions.len()) || system.active_constraints().next().is_none() {
            return Ok(());
        }
        let s = size(&positions);
        if residual(&system, &positions, &rotations) > 1e-9 * s {
            return Ok(());
        }
        let d = diagnose_assembly(&system, &positions, &rotations);
        if !d.conflicting.is_empty() {
            return Ok(());
        }
        let entry = json!({
            "id": id,
            "bodies": positions.len(),
            "constraints": system.active_constraints().count(),
            "dof": d.dof,
            "redundant": d.redundant.len() + d.partially_redundant.len(),
            "document": document,
        });
        by_mix
            .entry(mix(&system))
            .or_default()
            .push((hash(&id), entry));
        Ok(())
    })?;
    for list in by_mix.values_mut() {
        list.sort_by_key(|(h, _)| *h);
    }
    // The commonest mix first.
    let mut mixes: Vec<&Vec<(u64, Value)>> = by_mix.values().collect();
    mixes.sort_by_key(|l| std::cmp::Reverse(l.len()));
    let mut chosen = Vec::new();
    let mut round = 0;
    while chosen.len() < n && mixes.iter().any(|l| l.len() > round) {
        for list in &mixes {
            if chosen.len() < n {
                if let Some((_, entry)) = list.get(round) {
                    chosen.push(entry.clone());
                }
            }
        }
        round += 1;
    }
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../tests/real_assemblies");
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    // A line a case, so that a change to one is a change to a line.
    let head = json!({
        "generator": format!("cargo xtask corpus sample {} {n}", source.name),
        "source": source.title,
        "homepage": source.homepage,
        "licence": source.licence,
        "attribution": source.attribution,
        "count": chosen.len(),
        "mixes": by_mix.len(),
    });
    let mut text = serde_json::to_string_pretty(&head).map_err(|e| e.to_string())?;
    text.truncate(text.len() - 2);
    text += ",\n  \"cases\": [\n";
    let lines: Vec<String> = chosen.iter().map(|c| format!("    {c}")).collect();
    text += &lines.join(",\n");
    text += "\n  ]\n}\n";
    let path = dir.join("manifest.json");
    fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
    println!(
        "  {} assemblies of {} mixes of constraint kinds written to {}",
        chosen.len(),
        by_mix.len(),
        path.display()
    );
    Ok(())
}

/// Whether a licence a document states lets it be copied with credit.
fn copyable(licence: &str) -> bool {
    let l = licence.to_lowercase().replace(['-', '_'], " ");
    let restricted = [
        "noncommercial",
        "non commercial",
        "sharealike",
        "share alike",
        "noderiv",
    ]
    .iter()
    .any(|w| l.replace(' ', "").contains(&w.replace(' ', "")))
        || l.split_whitespace()
            .any(|w| matches!(w, "nc" | "sa" | "nd"));
    let free = l.contains("cc0") || l.contains("public domain");
    let attribution = l.contains("attribution") || l.contains("cc by") || l.starts_with("by ");
    free || (attribution && !restricted)
}

/// The kinds of constraint in a sketch.
fn sketch_mix(sketch: &gcs::Sketch) -> String {
    let mut kinds: Vec<String> = (sketch.constraints().iter())
        .map(|c| {
            format!("{c:?}")
                .split([' ', '{', '('])
                .next()
                .unwrap_or("?")
                .to_string()
        })
        .collect();
    kinds.sort();
    kinds.dedup();
    kinds.join("+")
}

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

fn sketches(source: &Source, n: usize) -> Result<(), String> {
    let Some(pin) = crate::github::pin(source) else {
        return Err(format!("{}: not pinned to a commit", source.name));
    };
    let (repo, commit) = (pin.repo.to_string(), pin.commit.to_string());
    let mut by_mix: BTreeMap<String, Vec<(u64, String, Value)>> = BTreeMap::new();
    let mut considered = 0usize;
    cases::each(&source.converted(), None, |line, model| {
        let id = line["id"].as_str().unwrap_or("?").to_string();
        let author = line["author"].as_str().unwrap_or("").trim().to_string();
        let licence = line["licence_stated"]
            .as_str()
            .unwrap_or("")
            .trim()
            .to_string();
        if author.is_empty() || !copyable(&licence) {
            return Ok(());
        }
        let Model::Sketch { sketch } = model else {
            return Ok(());
        };
        let entities = line["entities"].as_u64().unwrap_or(0);
        let constraints = sketch.constraints().len();
        if !(3..=80).contains(&entities) || constraints < 3 {
            return Ok(());
        }
        considered += 1;
        let s = line["size"].as_f64().unwrap_or(1.0);
        if crate::report::at_rest(&sketch) > 1e-9 * s {
            return Ok(());
        }
        let d = sketch.diagnose();
        if !d.conflicting.is_empty() {
            return Ok(());
        }
        let mut home = (*sketch).clone();
        home.solve();
        let mut again = (*sketch).clone();
        again.drift_free_params(0.01 * s, hash(&id));
        let solved = again.solve();
        if solved.residual > (1e-9 * s).max(gcs::numerics::RESIDUAL_TOL) {
            return Ok(());
        }
        let back = crate::report::same_place(
            &sketch,
            &again.params_snapshot(),
            &home.params_snapshot(),
            1e-6 * s.max(1.0),
        );
        let document: Value = serde_json::from_str(
            &Model::Sketch {
                sketch: sketch.clone(),
            }
            .to_json()
            .map_err(|e| format!("{id}: {e}"))?,
        )
        .map_err(|e| format!("{id}: {e}"))?;
        let path = line["path"].as_str().unwrap_or("?").to_string();
        let entry = json!({
            "id": id,
            "path": path,
            "sketch": line["sketch"],
            "author": author,
            "licence_stated": licence,
            "freecad": line["version"],
            "url": format!("https://github.com/{repo}/blob/{commit}/{}", escaped(&path)),
            "entities": entities,
            "constraints": constraints,
            "size": s,
            "dof": d.dof,
            "redundant": d.redundant.len() + d.partially_redundant.len(),
            "back": back,
            "document": document,
        });
        by_mix
            .entry(sketch_mix(&sketch))
            .or_default()
            .push((hash(&id), path, entry));
        Ok(())
    })?;
    for list in by_mix.values_mut() {
        list.sort_by_key(|(h, _, _)| *h);
    }
    let mut mixes: Vec<&Vec<(u64, String, Value)>> = by_mix.values().collect();
    mixes.sort_by_key(|l| std::cmp::Reverse(l.len()));
    let mut chosen: Vec<Value> = Vec::new();
    let mut documents = std::collections::BTreeSet::new();
    let mut round = 0;
    while chosen.len() < n && mixes.iter().any(|l| l.len() > round) {
        for list in &mixes {
            if chosen.len() < n {
                if let Some((_, path, entry)) = list.get(round) {
                    if documents.insert(path.clone()) {
                        chosen.push(entry.clone());
                    }
                }
            }
        }
        round += 1;
    }
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../tests/real_sketches");
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let head = json!({
        "generator": format!("cargo xtask corpus sample {} {n}", source.name),
        "source": source.title,
        "homepage": source.homepage,
        "commit": commit,
        "licence": source.licence,
        "attribution": source.attribution,
        "changes": "Each case is one sketch of a FreeCAD document, its geometry and constraints as gcs reads them (xtask/src/fcsketch.rs), not the document.",
        "count": chosen.len(),
        "mixes": by_mix.len(),
    });
    let mut text = serde_json::to_string_pretty(&head).map_err(|e| e.to_string())?;
    text.truncate(text.len() - 2);
    text += ",\n  \"cases\": [\n";
    let lines: Vec<String> = chosen.iter().map(|c| format!("    {c}")).collect();
    text += &lines.join(",\n");
    text += "\n  ]\n}\n";
    let path = dir.join("manifest.json");
    fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
    // The credit CC-BY asks for: who made each, what it is, where, under
    // what, and that it was changed.
    let mut credit = format!(
        "# Sketches people drew in FreeCAD\n\n\
         The sketches in `manifest.json` are from the [FreeCAD parts library]({}) \
         at commit `{commit}`, licensed under the \
         [Creative Commons Attribution 3.0 Unported licence](https://creativecommons.org/licenses/by/3.0/) \
         (each document named below states a licence of its own, which lets it be copied with credit as well). \
         Each part is by its author, named below as the document names them.\n\n\
         Changed: each case is one sketch of the document, its geometry and constraints as gcs reads them \
         (`xtask/src/fcsketch.rs`), not the document itself. Written by `cargo xtask corpus sample {} {n}`; \
         held by `tests/real_sketches.rs`.\n\n\
         | Sketch | Part | Author | Licence the document states |\n|---|---|---|---|\n",
        source.homepage, source.name
    );
    for c in &chosen {
        let cell = |v: &Value| v.as_str().unwrap_or("?").replace('|', "\\|");
        credit += &format!(
            "| {} | [{}]({}) | {} | {} |\n",
            cell(&c["sketch"]),
            cell(&c["path"]),
            cell(&c["url"]),
            cell(&c["author"]),
            cell(&c["licence_stated"]),
        );
    }
    let path = dir.join("README.md");
    fs::write(&path, credit).map_err(|e| format!("{}: {e}", path.display()))?;
    println!(
        "  {} sketches of {} mixes of constraint kinds ({considered} considered) written to {}",
        chosen.len(),
        by_mix.len(),
        dir.display()
    );
    Ok(())
}
