//! Hard cases for the step control: systems that are well posed but badly
//! conditioned, where a plain damped Gauss–Newton step struggles.
//!
//! `report_serial_truss` and `report_needle_triangle` are measurements,
//! not gates: they print how the solver does on each case and are ignored
//! by default. Run it optimised:
//!
//! ```text
//! cargo test --release --test hard_cases -- --ignored --nocapture
//! ```

use glam::DVec3;
use rcad_gcs::space3d::constraint::SpaceConstraint;
use rcad_gcs::space3d::SpaceSketch;
use rcad_gcs::SolveOptions;

/// A serial 3D truss: every point is tied by distances to the `ties.len()`
/// points before it (three make it rigid), the first few points are fixed.
/// Errors made early amplify along the chain, which is what makes it hard.
/// Authored at the solution.
fn truss(points: usize, ties: &[usize]) -> SpaceSketch {
    // A helix keeps consecutive points well apart and never coplanar.
    let position = |i: usize| {
        let t = i as f64 * 0.9;
        DVec3::new(2.0 * t.cos(), 2.0 * t.sin(), 0.7 * i as f64)
    };
    let mut sk = SpaceSketch::new();
    let ids: Vec<usize> = (0..points)
        .map(|i| {
            let p = position(i);
            sk.add_point(p.x, p.y, p.z)
        })
        .collect();
    let anchored = ties.iter().copied().max().unwrap_or(0);
    for &id in &ids[..anchored] {
        sk.fix_entity(id);
    }
    for i in anchored..points {
        for &back in ties {
            let distance = (position(i) - position(i - back)).length();
            sk.add_constraint(SpaceConstraint::point_distance(
                ids[i],
                ids[i - back],
                distance,
            ));
        }
    }
    sk
}

/// Largest distance between a point of the solved truss and where it was
/// authored: zero when the solve came back to the same configuration.
fn displacement(solved: &SpaceSketch, authored: &SpaceSketch) -> f64 {
    solved
        .params_snapshot()
        .iter()
        .zip(authored.params_snapshot())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max)
}

struct Outcome {
    converged: bool,
    iterations: usize,
    residual: f64,
    displacement: f64,
    millis: f64,
}

fn run(points: usize, ties: &[usize], amplitude: f64, max_iterations: usize) -> Outcome {
    let authored = truss(points, ties);
    let mut sk = authored.clone();
    sk.drift_free_params(amplitude, 7);
    let options = SolveOptions {
        max_iterations,
        ..SolveOptions::default()
    };
    let started = std::time::Instant::now();
    let result = sk.solve_with(&options);
    Outcome {
        converged: result.converged,
        iterations: result.iterations,
        residual: result.residual,
        displacement: displacement(&sk, &authored),
        millis: started.elapsed().as_secs_f64() * 1e3,
    }
}

#[test]
#[ignore]
fn report_serial_truss() {
    println!("serial truss (ties 1,2,3), default options, iteration limit 100");
    println!("points  amp   converged  iterations  residual    moved       ms");
    for amplitude in [0.05, 0.2] {
        for points in [20usize, 80, 120, 160, 200, 260] {
            let o = run(points, &[1, 2, 3], amplitude, 100);
            println!(
                "{points:>6}  {amplitude:<4}  {:<9}  {:>10}  {:<10.3e}  {:<10.3e}  {:.0}",
                o.converged, o.iterations, o.residual, o.displacement, o.millis
            );
        }
    }
    println!("braced truss (ties 1,2,3,5), for comparison");
    for points in [20usize, 80, 260] {
        let o = run(points, &[1, 2, 3, 5], 0.05, 100);
        println!(
            "{points:>6}  0.05  {:<9}  {:>10}  {:<10.3e}  {:<10.3e}  {:.0}",
            o.converged, o.iterations, o.residual, o.displacement, o.millis
        );
    }
}

/// From a small perturbation the serial truss comes back to where it was
/// authored, at every length tried here. Before the step control became a
/// trust region the 160-point truss did not converge within 100 iterations
/// (and neither did the 260-point one, which the report above covers; it is
/// too slow for an unoptimised test run).
#[test]
fn serial_trusses_converge_back() {
    for points in [20usize, 80, 160] {
        let o = run(points, &[1, 2, 3], 0.05, 100);
        assert!(o.converged, "{points} points: residual {:.3e}", o.residual);
        assert!(
            o.displacement < 1e-6,
            "{points} points moved {:.3e}",
            o.displacement
        );
    }
}

/// From a large perturbation too. The serial truss falls into blocks of
/// three unknowns, one per point, solved in order (P3.2); solved as one
/// least-squares system it landed on other configurations tens of units
/// away from 20 points on, and did not converge at 200.
#[test]
fn serial_trusses_come_back_from_a_large_perturbation() {
    for points in [20usize, 80, 160, 260] {
        let o = run(points, &[1, 2, 3], 0.2, 100);
        assert!(o.converged, "{points} points: residual {:.3e}", o.residual);
        assert!(
            o.displacement < 1e-6,
            "{points} points moved {:.3e}",
            o.displacement
        );
    }
}

/// A needle triangle: `A` and `B` held 1 apart, `C` 2 from `A` and `1 + δ`
/// from `B`. `C` then sits `≈ 2√δ` off the line `AB`, the two distance
/// rows are nearly parallel (`κ(J) ≈ 1/(2√δ)`, squared in `JᵀJ`), and at
/// `δ = 0` the circles touch: a near-double root. Prints, per `δ`, start
/// and tolerance, what the solve does and how far `C` lands from the exact
/// point, relative to its height off the line.
///
/// Measured (P2.2, see `docs/CATCHUP_PLAN.md` §10): at `δ ≥ 1e-8` all is
/// well. At the default tolerance every `δ ≤ 1e-10` reports `Converged`
/// with the height wrong by up to its own size or more (the residual does
/// not bound the position near tangency). With a tight tolerance `δ = 1e-12`
/// and `1e-14` end as `MaxIterations`, while Newton with an exact 2 × 2
/// solve converges in 12–21 iterations; with the regularisation `λ`
/// lowered from 1e-10 to 1e-20 the solver does too at `1e-12`, and at
/// `1e-14` one start still stalls.
#[test]
#[ignore]
fn report_needle_triangle() {
    use rcad_gcs::constraint::Constraint;
    use rcad_gcs::entity::PointRef;
    use rcad_gcs::Sketch;

    for delta in [1e-6, 1e-8, 1e-10, 1e-12, 1e-14] {
        let d: f64 = delta;
        let x = 2.0 - d - 0.5 * d * d;
        let y = (4.0 - x * x).sqrt();
        for (off, tolerance) in [(1e-3, 1e-10), (1e-3, 1e-16), (0.1, 1e-16)] {
            let mut sk = Sketch::new();
            let a = sk.add_point(0.0, 0.0);
            let b = sk.add_point(1.0, 0.0);
            sk.fix_entity(a);
            sk.fix_entity(b);
            let c = sk.add_point(x + off, y + off);
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(a),
                PointRef::Point(c),
                2.0,
            ));
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(b),
                PointRef::Point(c),
                1.0 + d,
            ));
            let r = sk.solve_with(&SolveOptions {
                tolerance,
                ..Default::default()
            });
            let p = sk.point_coords(PointRef::Point(c));
            println!(
                "δ {d:e} start {off:e} tolerance {tolerance:e}: {:?} it {} residual {:.1e} | C off by {:.1e} of its height",
                r.status,
                r.iterations,
                r.residual,
                ((p.y - y) / y).abs().max(((p.x - x) / y).abs())
            );
        }
    }
}

/// A line tangent to a circle at a point the other constraints put on the
/// circle — its start pinned there by distances along x and y, as the 2D
/// corpus's tangent family has it — and its length given. At the solution
/// the tangency is a double root: turning the line about its start moves
/// the tangency's residual at second order only, so the position is
/// determined to about the square root of the tolerance (2e-5 at the
/// default). A host that wants it closer asks for a tighter tolerance, and
/// gets it: at 1e-12 and 1e-14 the solve used to run out of iterations,
/// the Newton step's Tikhonov term of 1e-10 shortening every step along the
/// direction the double root leaves weakly determined.
#[test]
fn a_tangency_at_a_pinned_point_solves_at_a_tight_tolerance() {
    use rcad_gcs::constraint::Constraint::*;
    use rcad_gcs::entity::PointRef;
    use rcad_gcs::Sketch;

    for (tolerance, allowed) in [(1e-10, 5e-5), (1e-12, 5e-6), (1e-14, 1e-6)] {
        for (r, len, jx, jy) in [
            (1.0, 2.0, 0.1, -0.05),
            (2.0, 6.0, -0.1, 0.05),
            (5.0, 10.0, 0.3, 0.2),
        ] {
            let mut sk = Sketch::new();
            let circle = sk.add_circle(0.0, 0.0, r);
            sk.fix_entity(circle);
            let line = sk.add_line(r + jx, jy, r + jx + 0.3, jy - len);
            sk.add_constraint(DistanceX {
                p1: PointRef::LineStart(line),
                p2: PointRef::Center(circle),
                distance: r,
            });
            sk.add_constraint(DistanceY {
                p1: PointRef::LineStart(line),
                p2: PointRef::Center(circle),
                distance: 0.0,
            });
            sk.add_constraint(Tangent { circle, line });
            sk.add_constraint(LineLength { line, length: len });
            let result = sk.solve_with(&SolveOptions {
                tolerance,
                ..Default::default()
            });
            assert!(
                result.converged,
                "r {r}, tolerance {tolerance:e}: {result:?}"
            );
            let end = sk.point_coords(PointRef::LineEnd(line));
            let error = (end.x - r).hypot(end.y + len);
            assert!(
                error <= allowed,
                "r {r}, tolerance {tolerance:e}: the end is {error:e} off"
            );
        }
    }
}

/// The needle triangle of `report_needle_triangle` at a tolerance tight
/// enough to ask for its shape: it converges, and `C` lands as close to the
/// exact point as the rounding of its coordinates allows (`C` is pinned to
/// about `ε / (2√δ)` along the needle's height, a few parts in 1e5 of the
/// height at `δ = 1e-12` and a few in 1e3 at `1e-14`). The step used to
/// come from the regularised normal equations, whose `λ = 1e-10` swamped
/// the direction off the line: 100 iterations, no convergence.
#[test]
fn a_needle_triangle_solves_at_a_tight_tolerance() {
    use rcad_gcs::constraint::Constraint;
    use rcad_gcs::entity::PointRef;
    use rcad_gcs::Sketch;

    for (delta, allowed) in [(1e-12, 1e-3), (1e-14, 5e-2)] {
        let d: f64 = delta;
        let x = 2.0 - d - 0.5 * d * d;
        let y = (4.0 - x * x).sqrt();
        for off in [1e-3, 0.1] {
            let mut sk = Sketch::new();
            let a = sk.add_point(0.0, 0.0);
            let b = sk.add_point(1.0, 0.0);
            sk.fix_entity(a);
            sk.fix_entity(b);
            let c = sk.add_point(x + off, y + off);
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(a),
                PointRef::Point(c),
                2.0,
            ));
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(b),
                PointRef::Point(c),
                1.0 + d,
            ));
            let r = sk.solve_with(&SolveOptions {
                tolerance: 1e-16,
                ..Default::default()
            });
            assert!(r.converged, "δ {d:e} from {off:e}: {r:?}");
            let p = sk.point_coords(PointRef::Point(c));
            let error = ((p.y - y) / y).abs().max(((p.x - x) / y).abs());
            assert!(
                error <= allowed,
                "δ {d:e} from {off:e}: C off by {error:e} of its height"
            );
        }
    }
}
