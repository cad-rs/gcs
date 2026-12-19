//! `sample <source> <n>`: n converted cases of a source that may be put in
//! the repository, written into `tests/real_<kind>/manifest.json` with what
//! gcs makes of them now, for `tests/real_<kind>.rs` to hold it to.
//!
//! Which: the assemblies whose poses as stored meet their constraints (to
//! 1e-9 of their size), with no conflict, of 2 to 60 bodies and at least one
//! constraint, taken in turn from each mix of constraint kinds there is, the
//! commonest mix first (the order within a mix is that of a hash of the id,
//! so the same archive gives the same sample), until there are n.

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
    if source.format != Format::Automate {
        return Err(format!("{}: no sample of its kind yet", source.name));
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
