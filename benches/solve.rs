//! Solver benchmarks. Run with `cargo bench`; see `benches/BASELINE.md` for
//! recorded numbers.
//!
//! The 2D fixtures are rectangles (an origin point plus four lines, closed
//! corner to corner, with horizontal/vertical sides and driven width and
//! height: 18 parameters and 18 equations each):
//!
//! - **chain** — every rectangle hangs off the previous one's corner, so the
//!   whole sketch is ONE connected component. This is the scaling test of
//!   the linear algebra.
//! - **field** — independent, individually anchored rectangles. This is the
//!   scaling test of the per-component decomposition.
//!
//! The drag fixtures are a chain of rectangles with no dimensions (every
//! width and height free), or **braced** (each diagonal held at its
//! length: one freedom per rectangle, and constraints the corrector has to
//! iterate on), dragged by the far corner.
//!
//! The 3D-geometric fixture is a **truss** of points tied together by
//! distances, again one connected component.
//!
//! The assembly fixtures are a ground body plus rigid bodies: a **chain**
//! (each body mated to the previous one) and a **star** (each body pinned
//! to the ground), both a single connected cluster. The one that moves is a
//! **tower** of parallelograms, each on top of the last and parallel to it: one
//! freedom, and loops that say more than it takes.

use std::hint::black_box;

use criterion::{criterion_group, criterion_main, BatchSize, BenchmarkId, Criterion};
use gcs::entity::PointRef;
use gcs::rigid3d::{diagnose_assembly, ConstraintSolver, ConstraintSystem, Cursor, Grip, Motion};
use gcs::Sketch;
use glam::{DQuat, DVec3};

mod common;
use common::*;

fn bench_sketch(c: &mut Criterion) {
    // Cold solve of one connected component: every iteration factors the
    // whole system.
    let mut group = c.benchmark_group("sketch/solve_chain");
    group.sample_size(10);
    for count in [3usize, 11, 44] {
        let start = drifted(rectangle_chain(count), 0.05);
        assert!(start.clone().solve().converged, "chain {count} must solve");
        group.bench_with_input(
            BenchmarkId::from_parameter(parameter_count(&start)),
            &start,
            |b, start| {
                b.iter_batched(
                    || start.clone(),
                    |mut sk| black_box(sk.solve()),
                    BatchSize::LargeInput,
                )
            },
        );
    }
    group.finish();

    // Warm re-solve: the same component a small step away from its solution
    // (what a dimension edit or a drag frame looks like).
    let mut group = c.benchmark_group("sketch/resolve_chain");
    group.sample_size(10);
    for count in [3usize, 11, 44] {
        let mut solved = drifted(rectangle_chain(count), 0.05);
        assert!(solved.solve().converged);
        let start = drifted(solved, 1.0e-4);
        group.bench_with_input(
            BenchmarkId::from_parameter(parameter_count(&start)),
            &start,
            |b, start| {
                b.iter_batched(
                    || start.clone(),
                    |mut sk| black_box(sk.solve()),
                    BatchSize::LargeInput,
                )
            },
        );
    }
    group.finish();

    // Many small components: the decomposition carries the scaling.
    let mut group = c.benchmark_group("sketch/solve_field");
    group.sample_size(10);
    for count in [20usize, 200] {
        let start = drifted(rectangle_field(count), 0.05);
        assert!(start.clone().solve().converged, "field {count} must solve");
        group.bench_with_input(
            BenchmarkId::from_parameter(parameter_count(&start)),
            &start,
            |b, start| {
                b.iter_batched(
                    || start.clone(),
                    |mut sk| black_box(sk.solve()),
                    BatchSize::LargeInput,
                )
            },
        );
    }
    group.finish();

    // A drag of forty rectangles in one component by the far corner (P5.6).
    // `drag_frame`: one frame in the middle of the drag, the cursor a
    // twentieth of a unit on from the last, with what the frame before
    // left kept (the handle map, the analysis of the factorisation). The
    // free chain's constraints are all linear, so its corrector has nothing
    // to do; the braced chain's corrector iterates. `drag_begin`: the start
    // of the drag, which takes the first handle map.
    let fixtures: Vec<(&str, Sketch, PointRef)> = [false, true]
        .into_iter()
        .map(|braced| {
            let label = if braced { "braced" } else { "free" };
            let (mut sk, handle) = drag_chain(40, braced);
            assert!(sk.solve().converged, "{label} drag fixture");
            (label, sk, handle)
        })
        .collect();
    let mut group = c.benchmark_group("sketch/drag_frame");
    group.sample_size(10);
    for (label, fixture, handle) in &fixtures {
        let mut sk = fixture.clone();
        let at = sk.point_coords(*handle);
        let drag = sk.begin_drag(&[*handle]);
        let cursors = [[(at.x + 0.05, at.y + 0.05)], [(at.x + 0.1, at.y + 0.1)]];
        assert!(sk.drag_to(&drag, &cursors[0]).residual <= 1e-9);
        // The cursor goes back and forth between two places, the drag
        // carrying on from where it is: a clone per frame would time the
        // frame on memory that is cold, about half again as long.
        let mut turn = 0;
        group.bench_function(BenchmarkId::new(*label, parameter_count(&sk)), |b| {
            b.iter(|| {
                turn = 1 - turn;
                black_box(sk.drag_to(&drag, &cursors[turn]))
            })
        });
    }
    group.finish();
    let mut group = c.benchmark_group("sketch/drag_begin");
    group.sample_size(10);
    for (label, fixture, handle) in &fixtures {
        group.bench_with_input(
            BenchmarkId::new(*label, parameter_count(fixture)),
            fixture,
            |b, fixture| {
                b.iter_batched(
                    || fixture.clone(),
                    |mut sk| black_box(sk.begin_drag(&[*handle])),
                    BatchSize::LargeInput,
                )
            },
        );
    }
    group.finish();

    // Rank-revealing diagnosis of one connected component.
    let mut group = c.benchmark_group("sketch/diagnose_chain");
    group.sample_size(10);
    for count in [3usize, 11, 44] {
        let sk = rectangle_chain(count);
        assert_eq!(sk.diagnose().dof, 0);
        group.bench_with_input(
            BenchmarkId::from_parameter(parameter_count(&sk)),
            &sk,
            |b, sk| b.iter(|| black_box(sk.diagnose())),
        );
    }
    group.finish();
}

fn bench_space(c: &mut Criterion) {
    // Cold solve of one connected 3D component.
    let mut group = c.benchmark_group("space/solve_truss");
    group.sample_size(10);
    for points in [20usize, 80, 260] {
        let mut start = truss(points);
        start.drift_free_params(0.05, 7);
        assert!(start.clone().solve().converged, "truss {points} must solve");
        let parameters = start.params_snapshot().len();
        group.bench_with_input(
            BenchmarkId::from_parameter(parameters),
            &start,
            |b, start| {
                b.iter_batched(
                    || start.clone(),
                    |mut sk| black_box(sk.solve()),
                    BatchSize::LargeInput,
                )
            },
        );
    }
    group.finish();

    // Rank-revealing diagnosis of the same component. Every brace is a
    // redundant row, so this is the diagnosis with dependencies to resolve
    // (the sketch chains above have none).
    let mut group = c.benchmark_group("space/diagnose_truss");
    group.sample_size(10);
    for points in [20usize, 80, 260] {
        let sk = truss(points);
        assert_eq!(sk.diagnose().dof, 0);
        let parameters = sk.params_snapshot().len();
        group.bench_with_input(BenchmarkId::from_parameter(parameters), &sk, |b, sk| {
            b.iter(|| black_box(sk.diagnose()))
        });
    }
    group.finish();
}

/// A named assembly builder, parameterised by the number of bodies.
type AssemblyFixture = (&'static str, fn(usize) -> ConstraintSystem);

fn bench_assembly(c: &mut Criterion) {
    let solver = ConstraintSolver::new();
    let fixtures: [AssemblyFixture; 2] = [("chain", assembly_chain), ("star", assembly_star)];

    // Cold solve from the seed pose (every free body at the origin).
    for (name, build) in fixtures {
        let mut group = c.benchmark_group(format!("assembly/solve_{name}"));
        group.sample_size(10);
        for bodies in [5usize, 20, 40] {
            let system = build(bodies);
            assert!(
                solver.solve(&system).converged,
                "{name} {bodies} must solve"
            );
            group.bench_with_input(BenchmarkId::from_parameter(bodies), &system, |b, system| {
                b.iter(|| black_box(solver.solve(system)))
            });
        }
        group.finish();
    }

    // A frame of a motion, back and forth between two places (see the drag frames of
    // the sketches): driven by its first arm, and dragged by what is on top.
    let angles = [0.40, 0.42];
    let mut group = c.benchmark_group("assembly/drive_frame");
    group.sample_size(10);
    for storeys in [1usize, 13] {
        let (system, positions, rotations, drive) = assembly_tower(storeys, angles[0]);
        let mut motion = Motion::new(&system, positions, rotations);
        assert!(motion.drive_to(&[(drive, angles[1])]).reached);
        let mut turn = 1;
        group.bench_function(BenchmarkId::from_parameter(3 * storeys), |b| {
            b.iter(|| {
                turn = 1 - turn;
                black_box(motion.drive_to(&[(drive, angles[turn])]))
            })
        });
    }
    group.finish();
    let mut group = c.benchmark_group("assembly/drag_frame");
    group.sample_size(10);
    for storeys in [1usize, 13] {
        let (mut system, positions, rotations, drive) = assembly_tower(storeys, angles[0]);
        system.set_constraint_enabled(drive, false);
        let grip = Grip {
            body: 3 * storeys,
            point: DVec3::ZERO,
        };
        let top = |angle| DQuat::from_rotation_z(angle) * DVec3::X * storeys as f64;
        let cursors = angles.map(|angle| [(grip, Cursor::At(top(angle)))]);
        let mut motion = Motion::new(&system, positions, rotations);
        assert!(motion.drag_to(&cursors[1]).reached);
        let mut turn = 1;
        group.bench_function(BenchmarkId::from_parameter(3 * storeys), |b| {
            b.iter(|| {
                turn = 1 - turn;
                black_box(motion.drag_to(&cursors[turn]))
            })
        });
    }
    group.finish();

    // Rank-revealing diagnosis at the solved pose.
    let mut group = c.benchmark_group("assembly/diagnose_star");
    group.sample_size(10);
    for bodies in [5usize, 20, 40] {
        let system = assembly_star(bodies);
        let solved = solver.solve(&system);
        group.bench_with_input(BenchmarkId::from_parameter(bodies), &system, |b, system| {
            b.iter(|| {
                black_box(diagnose_assembly(
                    system,
                    &solved.positions,
                    &solved.rotations,
                ))
            })
        });
    }
    group.finish();
}

criterion_group!(benches, bench_sketch, bench_space, bench_assembly);
criterion_main!(benches);
