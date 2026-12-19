//! Assemblies people made, not this crate (tracking item C-47): a sample of
//! AutoMate's, from public Onshape documents (CC0; who made the dataset and
//! where it is are in the manifest), written into
//! `tests/real_assemblies/manifest.json` by `cargo xtask corpus sample
//! automate <n>` with what gcs made of each then.
//!
//! Each is at the poses Onshape solved it to, its mates read as gcs
//! constraints (`xtask/src/automate.rs`). Held here:
//!
//! - the poses meet the constraints (to 1e-9 of the assembly's size): the
//!   mates are read as Onshape meant them;
//! - the diagnosis there finds the freedoms left and the redundancy it found
//!   when the sample was taken, and no conflict;
//! - solved from those poses drawn off (each body that is not fixed moved by
//!   up to a hundredth of the size and turned by up to a hundredth of a
//!   radian), it solves (to 1e-9 of the size, or the solver's tolerance
//!   where that is more); where nothing is left free, back at those poses.
//!
//! The whole archive (255 211 assemblies) is measured by `cargo xtask corpus
//! report automate`, outside the tests.

#![cfg(feature = "serde")]

use gcs::interchange::Model;
use gcs::rigid3d::{
    diagnose_assembly, ConstraintKind, ConstraintSolver, ConstraintSystem, PoseSolveOptions,
};
use glam::{DQuat, DVec3};
use serde_json::Value;

fn manifest() -> Value {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/real_assemblies/manifest.json");
    let text = std::fs::read_to_string(&path).expect("the sample");
    serde_json::from_str(&text).expect("JSON")
}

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

struct Case {
    id: String,
    entry: Value,
    system: ConstraintSystem,
    positions: Vec<DVec3>,
    rotations: Vec<DQuat>,
}

fn cases() -> Vec<Case> {
    let manifest = manifest();
    assert_eq!(manifest["licence"], "CC0-1.0");
    let cases = manifest["cases"].as_array().expect("cases");
    assert!(cases.len() >= 20, "{} cases", cases.len());
    cases
        .iter()
        .map(|entry| {
            let id = entry["id"].as_str().expect("an id").to_string();
            let Ok(Model::Assembly {
                system,
                positions,
                rotations,
            }) = Model::from_json(&entry["document"].to_string())
            else {
                panic!("{id}: no assembly");
            };
            Case {
                id,
                entry: entry.clone(),
                system: *system,
                positions,
                rotations,
            }
        })
        .collect()
}

#[test]
fn the_poses_onshape_solved_to_meet_the_mates_as_read() {
    for c in cases() {
        let r = residual(&c.system, &c.positions, &c.rotations);
        assert!(r <= 1e-9 * size(&c.positions), "{}: residual {r:e}", c.id);
    }
}

#[test]
fn the_diagnosis_there_is_what_it_was() {
    for c in cases() {
        let d = diagnose_assembly(&c.system, &c.positions, &c.rotations);
        assert!(
            d.conflicting.is_empty(),
            "{}: a conflict {:?}",
            c.id,
            d.conflicting
        );
        assert_eq!(
            d.dof,
            c.entry["dof"].as_i64().expect("dof"),
            "{}: freedoms",
            c.id
        );
        let redundant = d.redundant.len() + d.partially_redundant.len();
        assert_eq!(
            redundant as u64,
            c.entry["redundant"].as_u64().expect("redundant"),
            "{}: redundant",
            c.id
        );
    }
}

#[test]
fn solved_from_near_it_comes_back() {
    let mut state = 0x7265_616c_5f61_7373u64;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    let (mut solved, mut back) = (0, 0);
    for c in cases() {
        let s = size(&c.positions);
        let mut held = vec![false; c.positions.len()];
        for (_, k) in c.system.active_constraints() {
            if let ConstraintKind::Fixed {
                body,
                orientation: Some(_),
                ..
            } = k.kind
            {
                held[body] = true;
            }
        }
        let mut p = c.positions.clone();
        let mut q = c.rotations.clone();
        for b in 0..p.len() {
            if !held[b] {
                p[b] += DVec3::new(next(), next(), next()) * 0.01 * s;
                q[b] = (q[b] * DQuat::from_scaled_axis(DVec3::new(next(), next(), next()) * 0.01))
                    .normalize();
            }
        }
        let r = ConstraintSolver::new().solve_from(&c.system, p, q);
        // To 1e-9 of the size, or the solver's tolerance where that is more.
        let to = (1e-9 * s).max(gcs::numerics::RESIDUAL_TOL);
        assert!(
            r.residual <= to,
            "{}: residual {:e} after the solve",
            c.id,
            r.residual
        );
        solved += 1;
        if c.entry["dof"].as_i64() == Some(0) {
            let near =
                (r.positions.iter().zip(&c.positions)).all(|(a, b)| (*a - *b).length() <= 1e-6 * s);
            let turned = (r.rotations.iter().zip(&c.rotations))
                .all(|(a, b)| 2.0 * a.dot(*b).abs().min(1.0).acos() <= 1e-6);
            assert!(near && turned, "{}: not back where Onshape had it", c.id);
            back += 1;
        }
    }
    assert!(solved > 0 && back > 0, "solved {solved}, back {back}");
}
