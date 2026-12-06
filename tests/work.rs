//! The work the benchmarks' fixtures take, against the record of it
//! (`benches/work.json`): a gate on the performance of the solver.
//!
//! Time is not gated: what a machine takes changes from one run to the next
//! and from one machine to another, and a shared CI runner is the noisiest
//! of them. The Newton iterations a fixture takes do not: the arithmetic is
//! the same on every machine, so they are counted, and a change that makes a
//! fixture take more of them than it did — a step that converges less well,
//! a drag that walks more substeps, a decomposition that stopped helping —
//! fails here, whether or not anyone runs the benchmarks. What it does not
//! catch is a slower iteration (a factorisation that got dearer): for that,
//! `cargo bench` and `benches/BASELINE.md`.
//!
//! A count may grow by a tenth of itself, and always by one (the
//! transcendental functions of the platforms may differ in the last bit,
//! which can tip a convergence test). One that falls is reported, not
//! failed: write the record again with
//! `cargo test --release --test work -- --ignored write_work_record` after a
//! change that is meant to change the counts, and say so in the commit.

#[path = "../benches/common/mod.rs"]
mod common;

use common::*;
use gcs::rigid3d::{ConstraintSolver, Cursor, Grip, Motion};
use glam::{DQuat, DVec3};
use std::collections::BTreeMap;

fn record_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("benches/work.json")
}

/// The Newton iterations of each benchmark fixture, by the benchmark's name.
fn work() -> BTreeMap<String, usize> {
    let mut out = BTreeMap::new();
    let mut put = |name: String, iterations: usize| {
        out.insert(name, iterations);
    };
    for count in [3usize, 11, 44] {
        let mut sk = drifted(rectangle_chain(count), 0.05);
        let n = parameter_count(&sk);
        let cold = sk.solve();
        assert!(cold.converged, "chain {count}");
        put(format!("sketch/solve_chain/{n}"), cold.iterations);
        let mut warm = drifted(sk, 1.0e-4);
        put(format!("sketch/resolve_chain/{n}"), warm.solve().iterations);
    }
    for count in [20usize, 200] {
        let mut sk = drifted(rectangle_field(count), 0.05);
        let n = parameter_count(&sk);
        let r = sk.solve();
        assert!(r.converged, "field {count}");
        put(format!("sketch/solve_field/{n}"), r.iterations);
    }
    for braced in [false, true] {
        let (mut sk, handle) = drag_chain(40, braced);
        assert!(sk.solve().converged);
        let label = if braced { "braced" } else { "free" };
        let n = parameter_count(&sk);
        let at = sk.point_coords(handle);
        let drag = sk.begin_drag(&[handle]);
        let first = sk.drag_to(&drag, &[(at.x + 0.05, at.y + 0.05)]);
        let second = sk.drag_to(&drag, &[(at.x + 0.1, at.y + 0.1)]);
        put(
            format!("sketch/drag_frame/{label}/{n}"),
            first.iterations + second.iterations,
        );
    }
    for points in [20usize, 80, 260] {
        let mut sk = truss(points);
        sk.drift_free_params(0.05, 7);
        let n = sk.params_snapshot().len();
        let r = sk.solve();
        assert!(r.converged, "truss {points}");
        put(format!("space/solve_truss/{n}"), r.iterations);
    }
    let solver = ConstraintSolver::new();
    for (name, build) in [
        ("chain", assembly_chain as fn(usize) -> _),
        ("star", assembly_star),
    ] {
        for bodies in [5usize, 20, 40] {
            let r = solver.solve(&build(bodies));
            assert!(r.converged, "{name} {bodies}");
            put(format!("assembly/solve_{name}/{bodies}"), r.iterations);
        }
    }
    let angles = [0.40, 0.42];
    for storeys in [1usize, 13] {
        let (system, positions, rotations, drive) = assembly_tower(storeys, angles[0]);
        let mut motion = Motion::new(&system, positions.clone(), rotations.clone());
        let there = motion.drive_to(&[(drive, angles[1])]);
        let back = motion.drive_to(&[(drive, angles[0])]);
        assert!(there.reached && back.reached);
        let bodies = 3 * storeys;
        put(
            format!("assembly/drive_frame/{bodies}"),
            there.iterations + back.iterations,
        );
        let mut system = system;
        system.set_constraint_enabled(drive, false);
        let grip = Grip {
            body: bodies,
            point: DVec3::ZERO,
        };
        let top = |angle: f64| DQuat::from_rotation_z(angle) * DVec3::X * storeys as f64;
        let mut motion = Motion::new(&system, positions, rotations);
        let there = motion.drag_to(&[(grip, Cursor::At(top(angles[1])))]);
        let back = motion.drag_to(&[(grip, Cursor::At(top(angles[0])))]);
        assert!(there.reached && back.reached);
        put(
            format!("assembly/drag_frame/{bodies}"),
            there.iterations + back.iterations,
        );
    }
    out
}

#[test]
fn the_fixtures_take_no_more_work_than_they_did() {
    let text = std::fs::read_to_string(record_path()).expect("benches/work.json");
    let record: BTreeMap<String, usize> = serde_json::from_str(&text).expect("a record");
    let now = work();
    let (mut more, mut less) = (Vec::new(), Vec::new());
    for (name, &is) in &now {
        let Some(&was) = record.get(name) else {
            more.push(format!("{name}: {is}, not in the record"));
            continue;
        };
        let allowed = was + (was / 10).max(1);
        if is > allowed {
            more.push(format!("{name}: {was} -> {is} (at most {allowed})"));
        } else if is < was {
            less.push(format!("{name}: {was} -> {is}"));
        }
    }
    let gone: Vec<&String> = record.keys().filter(|k| !now.contains_key(*k)).collect();
    println!(
        "work: {} fixtures, {} took fewer iterations than recorded {less:?}",
        now.len(),
        less.len()
    );
    assert!(
        gone.is_empty(),
        "fixtures in the record and not here: {gone:?}"
    );
    assert!(more.is_empty(), "more work than recorded: {more:?}");
}

/// Writes the record from what the fixtures take now.
#[test]
#[ignore]
fn write_work_record() {
    let text = serde_json::to_string_pretty(&work()).expect("written");
    std::fs::write(record_path(), text + "\n").expect("benches/work.json");
}
