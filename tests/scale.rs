//! The same shape at different sizes and places.
//!
//! A rectangle with a circle on one corner, fully dimensioned, built at a
//! size `s` and an offset `o` from the origin. Geometrically it is one
//! model; only the numbers differ. Whether it solves should not depend on
//! them.
//!
//! `report_scale` prints what the solver does on each; it is a measurement
//! and ignored by default:
//!
//! ```text
//! cargo test --release --test scale -- --ignored --nocapture
//! ```

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Sketch, SolveResult, SolveStatus};

/// A fully constrained `4s × 3s` rectangle whose lower-left corner is pinned
/// at `(o, o)`, with a circle of radius `s` centred on its upper-right
/// corner and a point held on that circle on the diagonal. Every entity
/// starts a relative `off` away from where the constraints want it.
fn model(s: f64, o: f64, off: f64) -> Sketch {
    let (w, h) = (4.0 * s, 3.0 * s);
    let d = off * s;
    let mut sk = Sketch::new();
    let bottom = sk.add_line(o + d, o - d, o + w - d, o + d);
    let right = sk.add_line(o + w + d, o + d, o + w - d, o + h + d);
    let top = sk.add_line(o + w + d, o + h - d, o - d, o + h + d);
    let left = sk.add_line(o + d, o + h + d, o - d, o + d);
    let circle = sk.add_circle(o + w - d, o + h + d, s * (1.0 + off));
    let point = sk.add_point(o + w + 0.8 * s + d, o + h + 0.6 * s - d);

    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(bottom), o, o));
    for (end, start) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
        sk.add_constraint(Constraint::coincident(
            PointRef::LineEnd(end),
            PointRef::LineStart(start),
        ));
    }
    sk.add_constraint(Constraint::Horizontal(bottom));
    sk.add_constraint(Constraint::Vertical(right));
    sk.add_constraint(Constraint::Horizontal(top));
    sk.add_constraint(Constraint::Vertical(left));
    sk.add_constraint(Constraint::LineLength {
        line: bottom,
        length: w,
    });
    sk.add_constraint(Constraint::LineLength {
        line: right,
        length: h,
    });
    sk.add_constraint(Constraint::coincident(
        PointRef::Center(circle),
        PointRef::LineEnd(right),
    ));
    sk.add_constraint(Constraint::Radius { circle, radius: s });
    sk.add_constraint(Constraint::PointOnCircle {
        point: PointRef::Point(point),
        circle,
    });
    // The point sits on the 3-4-5 diagonal through the centre.
    sk.add_constraint(Constraint::distance_x(
        PointRef::Point(point),
        PointRef::Center(circle),
        0.8 * s,
    ));
    sk
}

/// The largest error, relative to the size of the model, of the solved
/// corner positions against where they belong.
fn worst_relative_error(sk: &Sketch, s: f64, o: f64) -> f64 {
    let expect = [
        (o, o),
        (o + 4.0 * s, o),
        (o + 4.0 * s, o + 3.0 * s),
        (o, o + 3.0 * s),
    ];
    (0..4)
        .map(|line| {
            let p = sk.point_coords(PointRef::LineStart(line));
            let (x, y) = expect[line];
            (p.x - x).abs().max((p.y - y).abs()) / s
        })
        .fold(0.0_f64, f64::max)
}

fn solve(s: f64, o: f64) -> (SolveResult, f64, i64) {
    let mut sk = model(s, o, 0.02);
    let dof = sk.dof();
    let result = sk.solve();
    (result, worst_relative_error(&sk, s, o), dof)
}

#[test]
#[ignore]
fn report_scale() {
    println!("size      offset    converged  status         iters  residual    rel.residual   dof");
    for s in [1.0e-6, 1.0e-3, 1.0, 1.0e3, 1.0e6] {
        for o in [0.0, 1.0e3 * s, 1.0e6 * s] {
            let (r, error, dof) = solve(s, o);
            println!(
                "{s:<8.0e}  {o:<8.0e}  {:<9}  {:<13}  {:>5}  {:<10.3e}  {:<10.3e}  {dof}",
                r.converged,
                format!("{:?}", r.status),
                r.iterations,
                r.residual,
                error
            );
        }
    }
}

/// A 3-4-5 triangle turned by an angle that is no round number, hung on a
/// corner at `(o, 0.7·o)`: nothing in it lands on values a binary float
/// holds exactly. `ab` is its first side, held at 0.3 rad to a fixed
/// reference line; the third corner is placed by its two distances.
fn triangle(s: f64, o: f64, off: f64) -> (Sketch, [f64; 2]) {
    let (ax, ay) = (o, 0.7 * o);
    let turn: f64 = 0.3;
    let b = (ax + 3.0 * s * turn.cos(), ay + 3.0 * s * turn.sin());
    // C is at right angles to AB from B, 4s away.
    let c = (b.0 - 4.0 * s * turn.sin(), b.1 + 4.0 * s * turn.cos());
    let d = off * s;

    let mut sk = Sketch::new();
    let reference = sk.add_line(ax, ay, ax + s, ay);
    sk.fix_entity(reference);
    let ab = sk.add_line(ax + d, ay - d, b.0 - d, b.1 + d);
    let corner = sk.add_point(c.0 + d, c.1 + d);
    sk.add_constraint(Constraint::coincident(
        PointRef::LineStart(ab),
        PointRef::LineStart(reference),
    ));
    sk.add_constraint(Constraint::LineLength {
        line: ab,
        length: 3.0 * s,
    });
    sk.add_constraint(Constraint::Angle {
        l1: reference,
        l2: ab,
        angle_rad: turn,
    });
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(corner),
        PointRef::LineEnd(ab),
        4.0 * s,
    ));
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(corner),
        PointRef::LineStart(ab),
        5.0 * s,
    ));
    (sk, [c.0, c.1])
}

#[test]
#[ignore]
fn report_scale_triangle() {
    println!("size      offset    converged  status         iters  residual    rel.residual   dof");
    for s in [1.0e-3, 1.0, 1.0e3] {
        for factor in [0.0, 1.0e3, 1.0e6, 1.0e9, 1.0e12] {
            let o = factor * s * std::f64::consts::FRAC_PI_3;
            let (mut sk, c) = triangle(s, o, 0.02);
            let dof = sk.dof();
            let r = sk.solve();
            let p = sk.point_coords(PointRef::Point(2));
            let error = (p.x - c[0]).abs().max((p.y - c[1]).abs()) / s;
            println!(
                "{s:<8.0e}  {o:<8.1e}  {:<9}  {:<13}  {:>5}  {:<10.3e}  {:<10.3e}  {dof}",
                r.converged,
                format!("{:?}", r.status),
                r.iterations,
                r.residual,
                error
            );
        }
    }
}

// ── gates ───────────────────────────────────────────────────────────────────

/// What the absolute tolerance leaves at ordinary sizes, plus what the
/// coordinates themselves resolve at magnitude `x`.
fn error_allowed(x: f64) -> f64 {
    1.0e-9 + 64.0 * f64::EPSILON * x
}

/// The same two models, from a thousandth of a unit to a million units
/// across and from the origin to a billion times their own size away:
/// every one solves, to the accuracy its coordinates can hold. (Smaller
/// and larger at the origin: `the_triangle_solves_exactly_at_any_size`.)
#[test]
fn the_same_model_solves_at_any_size_and_place() {
    for s in [1.0e-3, 1.0, 1.0e3, 1.0e6] {
        for factor in [0.0, 1.0e3, 1.0e6, 1.0e9] {
            // The rectangle: round numbers.
            let o = factor * s;
            let (r, relative, dof) = solve(s, o);
            assert_eq!(dof, 0);
            assert!(r.converged, "rectangle {s:e} at {o:e}: {r:?}");
            assert!(
                relative * s <= error_allowed(o + 5.0 * s),
                "rectangle {s:e} at {o:e}: off by {:e}",
                relative * s
            );

            // The triangle: nothing representable exactly.
            let o = factor * s * std::f64::consts::FRAC_PI_3;
            let (mut sk, c) = triangle(s, o, 0.02);
            let r = sk.solve();
            assert!(r.converged, "triangle {s:e} at {o:e}: {r:?}");
            let p = sk.point_coords(PointRef::Point(2));
            let error = (p.x - c[0]).abs().max((p.y - c[1]).abs());
            assert!(
                error <= error_allowed(2.0 * o + 5.0 * s),
                "triangle {s:e} at {o:e}: off by {error:e}"
            );
            // Near the origin the tolerance is met outright; the precision
            // exit is for where it cannot be.
            if factor <= 1.0e3 && s <= 1.0 {
                assert_eq!(r.status, SolveStatus::Converged, "{s:e} at {o:e}");
            }
            // A billion units out, a float is spaced 1e-7 apart: the
            // tolerance cannot be met there, and the solve says so.
            if o >= 1.0e9 {
                assert_eq!(
                    r.status,
                    SolveStatus::ConvergedToPrecision,
                    "{s:e} at {o:e}"
                );
                assert!(r.residual > gcs::numerics::RESIDUAL_TOL);
            }
        }
    }
}

/// Being far from the origin excuses rounding, not a contradiction: a
/// second, different length for the same side is still a failed solve, and
/// the geometry is left where it was. (Up to a point: at 1e12 a float is
/// spaced 1e-4 apart, and a contradiction of 0.01 is a few dozen of those.
/// There it reads as rounding, and no arithmetic in doubles could tell.)
#[test]
fn a_conflict_far_from_the_origin_is_still_a_conflict() {
    for factor in [0.0, 1.0e6, 1.0e9] {
        let o = factor * std::f64::consts::FRAC_PI_3;
        let (mut sk, _) = triangle(1.0, o, 0.02);
        // The corner is already 5 from the first end of `ab`.
        sk.add_constraint(Constraint::point_distance(
            PointRef::Point(2),
            PointRef::LineStart(1),
            5.01,
        ));
        let before = sk.params_snapshot();
        let r = sk.solve();
        assert!(!r.converged, "at {o:e}: {r:?}");
        assert_eq!(r.status, SolveStatus::Stalled, "at {o:e}");
        assert_eq!(sk.params_snapshot(), before);
        assert!(!sk.diagnose().conflicting.is_empty(), "at {o:e}");
    }
}

/// Asking for more than double precision holds is not a failure either: a
/// tolerance of 1e-18 at unit scale ends at the resolution of the numbers.
#[test]
fn an_unreachable_tolerance_ends_at_the_precision_of_the_numbers() {
    let (mut sk, c) = triangle(1.0, 10.0, 0.02);
    let r = sk.solve_with(&gcs::SolveOptions {
        tolerance: 1.0e-18,
        ..Default::default()
    });
    assert!(r.converged, "{r:?}");
    assert_eq!(r.status, SolveStatus::ConvergedToPrecision);
    let p = sk.point_coords(PointRef::Point(2));
    assert!((p.x - c[0]).abs().max((p.y - c[1]).abs()) < 1e-13);
}

/// The 3D-geometric family: a tetrahedron of distances on a fixed corner,
/// far from the origin.
#[test]
fn a_3d_sketch_solves_far_from_the_origin() {
    use gcs::space3d::constraint::SpaceConstraint;
    use gcs::space3d::SpaceSketch;

    for o in [0.0, 1.0e6, 1.0e9, 1.0e12] {
        let o = o * std::f64::consts::FRAC_PI_3;
        let corners = [
            (o, 0.5 * o, -0.3 * o),
            (o + 3.0, 0.5 * o, -0.3 * o),
            (o, 0.5 * o + 4.0, -0.3 * o),
            (o, 0.5 * o, -0.3 * o + 2.0),
        ];
        let mut sk = SpaceSketch::new();
        let ids: Vec<usize> = corners
            .iter()
            .enumerate()
            .map(|(i, c)| {
                // Start a little off, except the corner that is pinned.
                let d = if i == 0 { 0.0 } else { 0.03 };
                sk.add_point(c.0 + d, c.1 - d, c.2 + d)
            })
            .collect();
        sk.fix_entity(ids[0]);
        // Hold the frame: the second corner along X, the third in the XY
        // plane, so that the six distances leave nothing free.
        sk.fix_param(sk.entities[ids[1]].param_start + 1);
        sk.fix_param(sk.entities[ids[1]].param_start + 2);
        sk.fix_param(sk.entities[ids[2]].param_start + 2);
        let mut params = sk.params_snapshot();
        params[sk.entities[ids[1]].param_start + 1] = corners[1].1;
        params[sk.entities[ids[1]].param_start + 2] = corners[1].2;
        params[sk.entities[ids[2]].param_start + 2] = corners[2].2;
        sk.set_params(params);
        for a in 0..4 {
            for b in a + 1..4 {
                let (p, q) = (corners[a], corners[b]);
                let distance =
                    ((p.0 - q.0).powi(2) + (p.1 - q.1).powi(2) + (p.2 - q.2).powi(2)).sqrt();
                sk.add_constraint(SpaceConstraint::point_distance(ids[a], ids[b], distance));
            }
        }
        assert_eq!(sk.dof(), 0, "at {o:e}");
        let r = sk.solve();
        assert!(r.converged, "at {o:e}: {r:?}");
        for (id, c) in ids.iter().zip(corners) {
            let p = sk.point_coords(*id).unwrap();
            let error = (p.0 - c.0)
                .abs()
                .max((p.1 - c.1).abs())
                .max((p.2 - c.2).abs());
            assert!(
                error <= error_allowed(2.0 * o + 10.0),
                "at {o:e}: off by {error:e}"
            );
        }
    }
}

/// The rigid-pose family: a part locked to a ground that stands far from
/// the origin, asked for with a tolerance the translation cannot resolve
/// there.
#[test]
fn an_assembly_solves_far_from_the_origin() {
    use gcs::rigid3d::{Constraint as Mate, ConstraintSolver, ConstraintSystem, PoseSolveOptions};
    use glam::{DQuat, DVec3};

    let solver = ConstraintSolver::with_options(PoseSolveOptions {
        tolerance: 1.0e-12,
        ..PoseSolveOptions::default()
    });
    let turn = DQuat::from_euler(glam::EulerRot::XYZ, 0.4, -0.3, 0.7);
    let relative = DVec3::new(1.5, -2.0, 0.5);
    for o in [0.0, 1.0e6, 1.0e9, 1.0e12] {
        let ground = DVec3::new(o, -0.6 * o, 0.25 * o) * std::f64::consts::FRAC_PI_3;
        let ground_turn = DQuat::from_rotation_z(0.3);
        let mut system = ConstraintSystem::with_components(3);
        system.add_constraint(Mate::fixed_with_orientation(0, ground, ground_turn));
        system.add_constraint(Mate::lock(0, 1, relative, turn));
        // A second part hung on the first by three points.
        for local in [DVec3::ZERO, DVec3::X * 2.0, DVec3::new(0.0, 3.0, 1.0)] {
            system.add_constraint(Mate::coincident(
                1,
                local + DVec3::new(0.0, 0.0, 4.0),
                2,
                local,
            ));
        }
        // Start the parts near the ground, not at the origin.
        let start = vec![
            ground,
            ground + DVec3::splat(0.3),
            ground - DVec3::splat(0.2),
        ];
        let result = solver.solve_from(
            &system,
            start,
            vec![ground_turn, DQuat::IDENTITY, DQuat::from_rotation_x(0.2)],
        );
        assert!(
            result.converged,
            "at {o:e}: {:?} error {:e}",
            result.status, result.residual
        );
        let expected = ground + ground_turn * relative;
        let error = (result.positions[1] - expected).length();
        assert!(
            error <= error_allowed(4.0 * ground.length() + 10.0),
            "at {o:e}: off by {error:e}"
        );
        let hung = result.positions[1] + result.rotations[1] * DVec3::new(0.0, 0.0, 4.0);
        assert!(
            (result.positions[2] - hung).length() <= error_allowed(4.0 * ground.length() + 10.0),
            "at {o:e}"
        );
    }
}

/// The triangle at the origin, from a millionth of a unit to a million
/// units across, at the default tolerance and at a tighter one: its third
/// corner lands within a rounding-level fraction of its size every time.
///
/// Every 2D equation is a length, the angle included (it is the sine of the
/// angle error times the lengths of its lines). Before that, the angle was
/// stated as a product of two lengths: at 1e-5 across it fell under the
/// tolerance with the corner 0.12% of the size out of place, and at 1e-6
/// with a tolerance of 1e-16 the solve never converged.
#[test]
fn the_triangle_solves_exactly_at_any_size() {
    for tolerance in [1.0e-10, 1.0e-16] {
        for s in [1.0e-6, 1.0e-5, 1.0e-4, 1.0e-3, 1.0, 1.0e3, 1.0e6] {
            let (mut sk, c) = triangle(s, 0.0, 0.02);
            let r = sk.solve_with(&gcs::SolveOptions {
                tolerance,
                ..Default::default()
            });
            assert!(r.converged, "size {s:e}, tolerance {tolerance:e}: {r:?}");
            let p = sk.point_coords(PointRef::Point(2));
            let error = (p.x - c[0]).abs().max((p.y - c[1]).abs()) / s;
            assert!(
                error <= 1.0e-12,
                "size {s:e}, tolerance {tolerance:e}: off by {error:e} of the size"
            );
        }
    }
}

/// The triangle at the origin, small and large, at the default tolerance
/// and at tighter ones (the measurement behind the gate above).
#[test]
#[ignore]
fn report_small_geometry() {
    for tolerance in [1.0e-10, 1.0e-16, 1.0e-22] {
        for s in [1.0e6, 1.0e3, 1.0, 1.0e-2, 1.0e-3, 1.0e-4, 1.0e-5, 1.0e-6] {
            let (mut sk, c) = triangle(s, 0.0, 0.02);
            let r = sk.solve_with(&gcs::SolveOptions {
                tolerance,
                ..Default::default()
            });
            let p = sk.point_coords(PointRef::Point(2));
            let error = (p.x - c[0]).abs().max((p.y - c[1]).abs()) / s;
            println!(
                "tol {tolerance:e} size {s:e}: {:?} it {} residual {:e} relative error {error:e}",
                r.status, r.iterations, r.residual
            );
        }
    }
}

/// The 3D-geometric family's equal length, on small lines: a held line of
/// length `3s` and a second one that may only stretch along X. Its residual
/// was the difference of the squared lengths, an area: at 1e-8 across it
/// starts under the default tolerance, and the solve reported converged
/// with the line still 10% short.
#[test]
fn a_3d_equal_length_holds_on_small_lines() {
    use gcs::space3d::constraint::SpaceConstraint;
    use gcs::space3d::SpaceSketch;

    for (s, tolerance) in [1.0e-8, 1.0e-7, 1.0e-6, 1.0e-3, 1.0, 1.0e3]
        .into_iter()
        .flat_map(|s| [(s, 1.0e-10), (s, 1.0e-16)])
    {
        let mut sk = SpaceSketch::new();
        let held = sk.add_line(0.0, 0.0, 0.0, 0.0, 3.0 * s, 0.0);
        sk.fix_entity(held);
        let line = sk.add_line(0.0, 0.0, s, 2.7 * s, 0.0, s);
        let start = sk.entities[line].param_start;
        for k in [0, 1, 2, 4, 5] {
            sk.fix_param(start + k);
        }
        sk.add_constraint(SpaceConstraint::EqualLineLength(held, line));
        let r = sk.solve_with(&gcs::SolveOptions {
            tolerance,
            ..Default::default()
        });
        assert!(r.converged, "size {s:e}, tolerance {tolerance:e}: {r:?}");
        let x = sk.params_snapshot()[start + 3];
        assert!(
            (x - 3.0 * s).abs() <= 1.0e-12 * s,
            "size {s:e}, tolerance {tolerance:e}: the end is at {x:e}, not {:e}",
            3.0 * s
        );
    }
}

/// The triangle without its angle, so free to turn about its pinned corner:
/// how far its three lengths are from holding after a solve, relative to
/// its size. A component with freedom left gets no convergence polish, so
/// this is what the tolerance alone buys.
#[test]
#[ignore]
fn report_small_geometry_free() {
    for s in [1.0e3, 1.0, 1.0e-2, 1.0e-4, 1.0e-6, 1.0e-8] {
        let (r, worst) = free_triangle_error(s, 0.0);
        println!(
            "size {s:e}: {:?} it {} residual {:e} worst relative error {worst:e}",
            r.status, r.iterations, r.residual
        );
    }
}

/// The worst error of the free triangle's three lengths after a solve,
/// relative to its size `s`.
fn free_triangle_error(s: f64, o: f64) -> (SolveResult, f64) {
    let (mut sk, _) = triangle(s, o, 0.02);
    assert!(sk.remove_constraint(2));
    let r = sk.solve();
    let a = sk.point_coords(PointRef::LineStart(1));
    let b = sk.point_coords(PointRef::LineEnd(1));
    let c = sk.point_coords(PointRef::Point(2));
    let d = |p: glam::DVec2, q: glam::DVec2| (p - q).length();
    let worst = [(d(a, b), 3.0), (d(b, c), 4.0), (d(a, c), 5.0)]
        .iter()
        .map(|(l, k)| (l - k * s).abs() / s)
        .fold(0.0_f64, f64::max);
    (r, worst)
}

/// A small model with freedom left is held to the tolerance in proportion
/// to its size. Such a component gets no convergence polish, so the
/// tolerance is all there is: with an absolute 1e-10 the free triangle
/// stopped with its lengths 2.7e-8 of its size out at 1e-4 and at 1e-6
/// across, against 7e-16 at unit size. Far from the origin the rounding of
/// the coordinates sets the bound instead.
#[test]
fn a_small_model_with_freedom_left_is_held_to_its_own_size() {
    for s in [1.0, 1.0e-2, 1.0e-4, 1.0e-6, 1.0e-8] {
        for factor in [0.0, 1.0e3] {
            let o = factor * s;
            let (r, error) = free_triangle_error(s, o);
            assert!(r.converged, "size {s:e} at {o:e}: {r:?}");
            assert!(
                error <= 1.0e-12 + 64.0 * f64::EPSILON * factor,
                "size {s:e} at {o:e}: lengths off by {error:e} of the size"
            );
        }
    }
}

/// Diagnosis at any size: on the solved triangle, a second copy of one of
/// its distances is redundant, and a copy that asks for 0.2% more is a
/// conflict, whether the triangle is a millionth of a unit across or a
/// thousand units, at the origin or a thousand or a billion times its size
/// away. (With an absolute floor under the thresholds, the 0.2% on the
/// triangle 1e-6 across read as partially redundant.)
#[test]
fn diagnosis_tells_redundant_from_conflicting_at_any_size() {
    for s in [1.0e-6, 1.0e-4, 1.0e-2, 1.0, 1.0e3] {
        for (o, (length, expect_conflict)) in [0.0, 1.0e3 * s, 1.0e9 * s]
            .into_iter()
            .flat_map(|o| [(o, (5.0, false)), (o, (5.01, true))])
        {
            let (mut sk, _) = triangle(s, o, 0.02);
            assert!(sk.solve().converged, "size {s:e} at {o:e}");
            let extra = sk.add_constraint(Constraint::point_distance(
                PointRef::Point(2),
                PointRef::LineStart(1),
                length * s,
            ));
            let d = sk.diagnose();
            if expect_conflict {
                assert!(
                    d.conflicting.contains(&extra),
                    "size {s:e} at {o:e}: a conflict of 0.2% not reported: {d:?}"
                );
            } else {
                assert!(
                    d.conflicting.is_empty() && d.redundant.contains(&extra),
                    "size {s:e} at {o:e}: a redundant copy not reported as such: {d:?}"
                );
            }
        }
    }
}

/// The 3D-geometric family with freedom left: two lines from one held point,
/// of lengths `3s` and `4s`, at an angle of 0.9 rad (`with_angle`) or with
/// their ends `5s`-ish apart (lengths only), free to turn about the point; at
/// `o` from the origin, started 2% of the size off. How far its relations
/// are from holding after a solve, lengths relative to `s`, the angle in
/// radians.
fn free_3d_error(s: f64, o: f64, with_angle: bool) -> (SolveResult, f64) {
    free_3d_error_with(s, o, with_angle, false)
}

/// [`free_3d_error`], with a workplane besides (`with_plane`), so that the
/// sketch is solved as one with workplanes is.
fn free_3d_error_with(s: f64, o: f64, with_angle: bool, with_plane: bool) -> (SolveResult, f64) {
    use gcs::space3d::constraint::SpaceConstraint;
    use gcs::space3d::{SpacePointRef, SpaceSketch};
    let a = glam::DVec3::new(o, 0.7 * o, -0.2 * o);
    let (c, k) = (0.9_f64.cos(), 0.9_f64.sin());
    let off = |v: glam::DVec3| a + s * v;
    let mut sk = SpaceSketch::new();
    let b = off(glam::DVec3::new(3.06, 0.05, 0.02));
    let e = off(glam::DVec3::new(4.0 * c * 1.02, 4.0 * k * 0.98, 0.03));
    let a2 = off(glam::DVec3::new(0.02, -0.01, 0.01));
    let l1 = sk.add_line(a.x, a.y, a.z, b.x, b.y, b.z);
    let l2 = sk.add_line(a2.x, a2.y, a2.z, e.x, e.y, e.z);
    sk.add_constraint(SpaceConstraint::Fixed {
        point: SpacePointRef::LineStart(l1),
        x: a.x,
        y: a.y,
        z: a.z,
    });
    sk.add_constraint(SpaceConstraint::Coincident(
        SpacePointRef::LineStart(l1),
        SpacePointRef::LineStart(l2),
    ));
    sk.add_constraint(SpaceConstraint::LineLength {
        line: l1,
        length: 3.0 * s,
    });
    sk.add_constraint(SpaceConstraint::LineLength {
        line: l2,
        length: 4.0 * s,
    });
    let apart = (25.0 - 24.0 * c).sqrt();
    if with_angle {
        sk.add_constraint(SpaceConstraint::AngleLineLine {
            l1,
            l2,
            angle_rad: 0.9,
        });
    } else {
        sk.add_constraint(SpaceConstraint::PointDistance {
            p1: SpacePointRef::LineEnd(l1),
            p2: SpacePointRef::LineEnd(l2),
            distance: apart * s,
        });
    }
    if with_plane {
        sk.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    }
    let r = sk.solve();
    let p = sk.params_snapshot();
    let at = |line: usize, k: usize| {
        let i = sk.entities[line].param_start + 3 * k;
        glam::DVec3::new(p[i], p[i + 1], p[i + 2])
    };
    let (u, v) = (at(l1, 1) - at(l1, 0), at(l2, 1) - at(l2, 0));
    let mut worst = ((u.length() - 3.0 * s).abs() / s).max((v.length() - 4.0 * s).abs() / s);
    worst = worst.max((at(l1, 0) - at(l2, 0)).length() / s);
    worst = worst.max(if with_angle {
        (u.angle_between(v) - 0.9).abs()
    } else {
        ((at(l1, 1) - at(l2, 1)).length() - apart * s).abs() / s
    });
    (r, worst)
}

/// The 3D-geometric family with freedom left, small and large: how far its
/// relations are from holding after a solve, relative to its size.
#[test]
#[ignore]
fn report_small_geometry_3d() {
    for with_angle in [false, true] {
        for s in [1.0e3, 1.0, 1.0e-2, 1.0e-4, 1.0e-6, 1.0e-8] {
            let (r, worst) = free_3d_error(s, 0.0, with_angle);
            println!(
                "3d angle {with_angle} size {s:e}: {:?} it {} residual {:e} worst relative error {worst:e}",
                r.status, r.iterations, r.residual
            );
        }
    }
}

/// The rigid-pose family with freedom left: a body hung on a held one by a
/// point `s` out, its X axis at 0.5 rad to the held one's, and a second point
/// `2s`-ish from one of the held body's (lengths and an angle), free to turn
/// within that; started 2% of the size off. How far the relations are from
/// holding after a solve, lengths relative to `s`, the angle in radians.
fn free_assembly_error(s: f64, o: f64) -> (gcs::rigid3d::PoseSolveResult, f64, f64) {
    use glam::DVec3;
    let (system, start, turns) = small_assembly(s, o);
    let (far0, far1) = (DVec3::new(0.0, 2.0, 0.0) * s, DVec3::new(1.0, 1.0, 0.5) * s);
    let result = gcs::rigid3d::ConstraintSolver::new().solve_from(&system, start, turns);
    let (p, q) = (&result.positions, &result.rotations);
    let point = |body: usize, local: DVec3| p[body] + q[body] * local;
    let lengths = ((point(0, DVec3::X * s) - point(1, DVec3::ZERO)).length() / s)
        .max(((point(0, far0) - point(1, far1)).length() - 2.2 * s).abs() / s);
    let angle = ((q[0] * DVec3::X).angle_between(q[1] * DVec3::X) - 0.5).abs();
    (result, lengths, angle)
}

/// The assembly of [`free_assembly_error`] at size `s` and `o` from the
/// origin: its system (the held body, the point, the angle, the distance, in
/// that order), and where its bodies start.
fn small_assembly(
    s: f64,
    o: f64,
) -> (
    gcs::rigid3d::ConstraintSystem,
    Vec<glam::DVec3>,
    Vec<glam::DQuat>,
) {
    use gcs::rigid3d::{Constraint as Mate, ConstraintSystem};
    use glam::{DQuat, DVec3};
    let ground = DVec3::new(o, -0.6 * o, 0.25 * o);
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Mate::fixed_with_orientation(0, ground, DQuat::IDENTITY));
    system.add_constraint(Mate::coincident(0, DVec3::X * s, 1, DVec3::ZERO));
    system.add_constraint(Mate::angle(0, DVec3::X, 1, DVec3::X, 0.5));
    let (far0, far1) = (DVec3::new(0.0, 2.0, 0.0) * s, DVec3::new(1.0, 1.0, 0.5) * s);
    system.add_constraint(Mate::distance(0, far0, 1, far1, 2.2 * s));
    let start = vec![ground, ground + s * DVec3::new(1.02, 0.02, -0.01)];
    let turns = vec![
        DQuat::IDENTITY,
        DQuat::from_euler(glam::EulerRot::XYZ, 0.1, 0.2, 0.45),
    ];
    (system, start, turns)
}

/// The rigid-pose family with freedom left, small and large.
#[test]
#[ignore]
fn report_small_geometry_assembly() {
    for s in [1.0e3, 1.0, 1.0e-2, 1.0e-4, 1.0e-6, 1.0e-8] {
        let (r, lengths, angle) = free_assembly_error(s, 0.0);
        println!(
            "assembly size {s:e}: {:?} it {} residual {:e} lengths off by {lengths:e} of the size, the angle by {angle:e}",
            r.status, r.iterations, r.residual
        );
    }
}

/// A small 3D model with freedom left is held to the tolerance in proportion
/// to its size, as a 2D one is: with an absolute 1e-10 its lengths stopped
/// 4.2e-8 of its size out at 1e-4 and at 1e-6 across, and 7.8e-4 at 1e-8
/// (the variant with an angle, a pure number, did not show it).
#[test]
fn a_small_3d_model_with_freedom_left_is_held_to_its_own_size() {
    for with_angle in [false, true] {
        for s in [1.0, 1.0e-2, 1.0e-4, 1.0e-6, 1.0e-8] {
            for factor in [0.0, 1.0e3] {
                let o = factor * s;
                let (r, error) = free_3d_error(s, o, with_angle);
                let (on_plane, error_on_plane) = free_3d_error_with(s, o, with_angle, true);
                assert!(
                    on_plane.converged,
                    "with a workplane: angle {with_angle} size {s:e} at {o:e}: {on_plane:?}"
                );
                assert!(
                    error_on_plane <= 1.0e-12 + 64.0 * f64::EPSILON * factor,
                    "with a workplane: angle {with_angle} size {s:e} at {o:e}: off by {error_on_plane:e}"
                );
                assert!(r.converged, "angle {with_angle} size {s:e} at {o:e}: {r:?}");
                assert!(
                    error <= 1.0e-12 + 64.0 * f64::EPSILON * factor,
                    "angle {with_angle} size {s:e} at {o:e}: off by {error:e} of the size"
                );
            }
        }
    }
}

/// The 3D diagnosis at any size, as the 2D one: on the solved two lines, a
/// second copy of the distance of their ends is redundant, and one that asks
/// for 0.2% more is a conflict, whether they are a millionth of a unit
/// across or a thousand units, at the origin or a thousand times their size
/// away.
#[test]
fn a_3d_diagnosis_tells_redundant_from_conflicting_at_any_size() {
    use gcs::space3d::constraint::SpaceConstraint;
    use gcs::space3d::{SpacePointRef, SpaceSketch};
    for s in [1.0e-6, 1.0e-4, 1.0e-2, 1.0, 1.0e3] {
        for o in [0.0, 1.0e3 * s] {
            for (stretch, expect_conflict) in [(1.0, false), (1.002, true)] {
                let mut sk = SpaceSketch::new();
                let a = glam::DVec3::new(o, 0.7 * o, -0.2 * o);
                let (b, e) = (
                    a + s * glam::DVec3::new(3.0, 0.1, 0.0),
                    a + s * glam::DVec3::new(2.4, 3.3, 0.5),
                );
                let l1 = sk.add_line(a.x, a.y, a.z, b.x, b.y, b.z);
                let l2 = sk.add_line(a.x, a.y, a.z, e.x, e.y, e.z);
                let (start1, start2) = (SpacePointRef::LineStart(l1), SpacePointRef::LineStart(l2));
                let (end1, end2) = (SpacePointRef::LineEnd(l1), SpacePointRef::LineEnd(l2));
                sk.add_constraint(SpaceConstraint::Fixed {
                    point: start1,
                    x: a.x,
                    y: a.y,
                    z: a.z,
                });
                sk.add_constraint(SpaceConstraint::Coincident(start1, start2));
                sk.add_constraint(SpaceConstraint::LineLength {
                    line: l1,
                    length: 3.0 * s,
                });
                sk.add_constraint(SpaceConstraint::LineLength {
                    line: l2,
                    length: 4.0 * s,
                });
                sk.add_constraint(SpaceConstraint::PointDistance {
                    p1: end1,
                    p2: end2,
                    distance: 5.0 * s,
                });
                assert!(sk.solve().converged, "size {s:e} at {o:e}");
                let extra = sk.add_constraint(SpaceConstraint::PointDistance {
                    p1: end1,
                    p2: end2,
                    distance: 5.0 * s * stretch,
                });
                let d = sk.diagnose();
                if expect_conflict {
                    assert!(
                        d.conflicting.contains(&extra),
                        "size {s:e} at {o:e}: a conflict of 0.2% not reported: {d:?}"
                    );
                } else {
                    assert!(
                        d.conflicting.is_empty() && d.redundant.contains(&extra),
                        "size {s:e} at {o:e}: a redundant copy not reported as such: {d:?}"
                    );
                }
            }
        }
    }
}

/// A small assembly with freedom left converges, its lengths held to the
/// tolerance in proportion to its size and its angle as it is, from a
/// thousand units across to a hundred-millionth, at the origin or a thousand
/// times its size away; and its status then has every constraint met. Its
/// equations are lengths beside pure numbers: with the tolerance and the
/// merit in absolute units it took 21 iterations at 1e-4 across and did not
/// converge at 1e-6 or 1e-8, its first step throwing the body ten times its
/// size away to gain a little on the angle.
#[test]
fn a_small_assembly_with_freedom_left_is_held_to_its_own_size() {
    use gcs::rigid3d::assembly_status;
    use gcs::ConstraintStatus;
    for s in [1.0e3, 1.0, 1.0e-2, 1.0e-4, 1.0e-6, 1.0e-8] {
        for factor in [0.0, 1.0e3] {
            let o = factor * s;
            let (r, lengths, angle) = free_assembly_error(s, o);
            assert!(r.converged, "size {s:e} at {o:e}: {:?}", r.status);
            assert!(
                r.iterations <= 8,
                "size {s:e} at {o:e}: {} iterations",
                r.iterations
            );
            assert!(
                lengths <= 1.0e-10 + 64.0 * f64::EPSILON * factor,
                "size {s:e} at {o:e}: lengths off by {lengths:e} of the size"
            );
            assert!(
                angle <= 1.0e-9,
                "size {s:e} at {o:e}: the angle off by {angle:e}"
            );
            let (system, _, _) = small_assembly(s, o);
            let status = assembly_status(&system, &r.positions, &r.rotations);
            assert!(
                status
                    .constraints
                    .iter()
                    .all(|c| *c != ConstraintStatus::Unmet),
                "size {s:e} at {o:e}: {:?}",
                status.constraints
            );
        }
    }
}

/// The assembly diagnosis at any size: on the solved assembly above, a
/// second copy of its distance or of its angle is redundant, and one that
/// asks for 0.2% more is a conflict, from a hundred-millionth of a unit
/// across to a thousand units. So is the angle stated the other way round
/// (from the held body's −X, π − 0.5), whose residual does not cancel the
/// first's exactly: with the thresholds of every row in the size of the
/// assembly that rounding read as a contradiction at 1e-8 across.
#[test]
fn an_assembly_diagnosis_tells_redundant_from_conflicting_at_any_size() {
    use gcs::rigid3d::{diagnose_assembly, Constraint as Mate, ConstraintSolver};
    use glam::DVec3;
    for s in [1.0e-8, 1.0e-6, 1.0e-4, 1.0e-2, 1.0, 1.0e3] {
        let (system, start, turns) = small_assembly(s, 0.0);
        let solved = ConstraintSolver::new().solve_from(&system, start, turns);
        assert!(solved.converged, "size {s:e}");
        let (far0, far1) = (DVec3::new(0.0, 2.0, 0.0) * s, DVec3::new(1.0, 1.0, 0.5) * s);
        for (what, stretch, expect_conflict) in [
            ("distance", 1.0, false),
            ("distance", 1.002, true),
            ("angle", 1.0, false),
            ("angle", 1.002, true),
            ("angle the other way round", 1.0, false),
        ] {
            let mut system = system.clone();
            let extra = system.add_constraint(match what {
                "distance" => Mate::distance(0, far0, 1, far1, 2.2 * s * stretch),
                "angle" => Mate::angle(0, DVec3::X, 1, DVec3::X, 0.5 * stretch),
                _ => Mate::angle(0, -DVec3::X, 1, DVec3::X, std::f64::consts::PI - 0.5),
            });
            let d = diagnose_assembly(&system, &solved.positions, &solved.rotations);
            if expect_conflict {
                assert!(
                    d.conflicting.contains(&extra),
                    "size {s:e}: a conflict of 0.2% in the {what} not reported: {d:?}"
                );
            } else {
                assert!(
                    d.conflicting.is_empty() && d.redundant.contains(&extra),
                    "size {s:e}: a redundant copy of the {what} not reported as such: {d:?}"
                );
            }
        }
    }
}

/// The small assembly dragged by the far end of its body, out of its reach, is
/// dragged alike at every size from 1 to 1e-8: it gets as far, relative to its
/// size, in as many iterations, its relations held. (A drag steps in lengths,
/// a turn times the radius of its body: what the solve needed units per
/// equation for, it has by its columns.)
#[test]
fn a_small_assembly_is_dragged_alike_at_any_size() {
    let mut seen: Option<(f64, usize)> = None;
    use gcs::rigid3d::{ConstraintSolver, Cursor, Grip, Motion};
    use glam::DVec3;
    for s in [1.0, 1.0e-2, 1.0e-4, 1.0e-6, 1.0e-8] {
        let (system, start, turns) = small_assembly(s, 0.0);
        let solved = ConstraintSolver::new().solve_from(&system, start, turns);
        let mut motion = Motion::new(&system, solved.positions.clone(), solved.rotations.clone());
        let grip = Grip {
            body: 1,
            point: DVec3::new(1.0, 1.0, 0.5) * s,
        };
        let (p, q) = motion.poses();
        let from = p[1] + q[1] * grip.point;
        let mut worst = (0.0_f64, 0.0_f64);
        let mut last = None;
        for k in 1..=10 {
            let to = from + s * 0.03 * f64::from(k) * DVec3::new(0.0, 0.0, 1.0);
            let frame = motion.drag_to(&[(grip, Cursor::At(to))]);
            let (p, q) = motion.poses();
            let point = |b: usize, l: DVec3| p[b] + q[b] * l;
            let (far0, far1) = (DVec3::new(0.0, 2.0, 0.0) * s, DVec3::new(1.0, 1.0, 0.5) * s);
            let lengths = ((point(0, DVec3::X * s) - point(1, DVec3::ZERO)).length() / s)
                .max(((point(0, far0) - point(1, far1)).length() - 2.2 * s).abs() / s);
            let angle = ((q[0] * DVec3::X).angle_between(q[1] * DVec3::X) - 0.5).abs();
            worst = (worst.0.max(lengths), worst.1.max(angle));
            last = Some((
                frame.status,
                frame.reached,
                frame.tracking_error / s,
                frame.iterations,
            ));
        }
        let (status, _, tracking, iterations) = last.unwrap();
        assert!(
            status <= gcs::SolveStatus::ConvergedToPrecision,
            "size {s:e}: {status:?}"
        );
        assert!(
            worst.0 <= 1e-12 && worst.1 <= 1e-12,
            "size {s:e}: {worst:?}"
        );
        let (was, its) = *seen.get_or_insert((tracking, iterations));
        assert!(
            (tracking - was).abs() <= 1e-6 * was,
            "size {s:e}: {tracking} of the size, at 1: {was}"
        );
        assert_eq!(iterations, its, "size {s:e}");
    }
}

/// A D `k` across, as tests/redundant_rest.rs draws one, with nothing held: a
/// half arc and two lines from its ends, parallel, as far apart as the arc is
/// across, which its ends meet only where the arc stands upright. Then every
/// length drawn off by `k` times, and every angle by, the numbers `next`
/// gives.
fn d_drawn_off(k: f64, next: &mut impl FnMut() -> f64) -> Sketch {
    use gcs::constraint::Constraint::*;
    use std::f64::consts::FRAC_PI_2;
    let (r, x) = (7.5 * k, -37.5 * k);
    let mut sk = Sketch::new();
    let arc = sk.add_arc(x, r, r, FRAC_PI_2, 3.0 * FRAC_PI_2);
    let low = sk.add_line(x, 0.0, 0.0, 0.0);
    let high = sk.add_line(x, 2.0 * r, 0.0, 2.0 * r);
    sk.add_constraint(Diameter {
        circle: arc,
        diameter: 2.0 * r,
    });
    sk.add_constraint(Parallel(low, high));
    sk.add_constraint(PointLineDistance {
        point: PointRef::LineStart(high),
        line: low,
        distance: 2.0 * r,
    });
    sk.add_constraint(Coincident(
        PointRef::ArcStart(arc),
        PointRef::LineStart(high),
    ));
    sk.add_constraint(Coincident(PointRef::ArcEnd(arc), PointRef::LineStart(low)));
    let angles = [3, 4].map(|k| sk.entities[arc].param_start + k);
    let mut params = sk.params_snapshot();
    for (p, v) in params.iter_mut().enumerate() {
        let off = 0.4 * next() - 0.2;
        *v += if angles.contains(&p) { off } else { k * off };
    }
    sk.set_params(params);
    sk
}

/// A drawing smaller than a unit is solved as it is when drawn a unit
/// across: a turn of an arc's end is weighed as a length, not as a number of
/// radians (C-71), the length of arc it sweeps (C-74). Before, a D 0.0375
/// across that one ten times as large solves ran out of iterations from
/// more than half the starts a hundredth of it off.
#[test]
fn a_drawing_smaller_than_a_unit_is_solved_as_one_a_unit_across() {
    for seed in 0..40u64 {
        let draw = |k: f64| {
            let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
            let mut next = || {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                (state >> 11) as f64 / (1u64 << 53) as f64
            };
            d_drawn_off(k, &mut next)
        };
        // 0.0375 and 0.375 across: both below a unit, the same solve.
        let (mut small, mut larger) = (draw(0.001), draw(0.01));
        let (a, b) = (small.solve(), larger.solve());
        assert_eq!(a.status, SolveStatus::Converged, "seed {seed}: {a:?}");
        assert_eq!(b.status, SolveStatus::Converged, "seed {seed}: {b:?}");
        assert_eq!(a.iterations, b.iterations, "seed {seed}");
        let (pa, pb) = (small.params_snapshot(), larger.params_snapshot());
        let arc = &small.entities[0];
        let angles = [3, 4].map(|k| arc.param_start + k);
        for (p, (x, y)) in pa.iter().zip(&pb).enumerate() {
            let (x, y) = if angles.contains(&p) {
                (*x, *y)
            } else {
                (*x / 0.001, *y / 0.01)
            };
            assert!((x - y).abs() < 1e-9, "seed {seed}, parameter {p}: {x} {y}");
        }
    }
}

/// A drawing drawn off by an amount of its size is drawn off alike whatever
/// its unit (C-73): every length by the same share of the size, and an end of
/// an arc slid along it by that much, so turned by the same angle at any size.
/// It used to be turned by the amount in radians: an arc of a drawing in
/// millimetres by a thousand times what the same arc in metres was turned by.
#[test]
fn a_drawing_is_drawn_off_alike_in_any_unit() {
    let draw = |k: f64| {
        let mut sk = Sketch::new();
        let line = sk.add_line(0.0, 0.0, 30.0 * k, 0.0);
        let arc = sk.add_arc(
            30.0 * k,
            10.0 * k,
            10.0 * k,
            -0.5 * std::f64::consts::PI,
            0.4,
        );
        let ellipse = sk.add_ellipse_arc((0.0, 20.0 * k), (12.0 * k, 20.0 * k), 6.0 * k, 0.3, 2.0);
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(line),
            PointRef::ArcStart(arc),
        ));
        let before = sk.params_snapshot();
        sk.drift_free_params(0.01 * 40.0 * k, 7);
        let after = sk.params_snapshot();
        let angles: Vec<usize> = [(arc, [3, 4]), (ellipse, [5, 6])]
            .iter()
            .flat_map(|&(e, ks)| ks.map(|j| sk.entities[e].param_start + j))
            .collect();
        (before, after, angles)
    };
    let (mm_before, mm, angles) = draw(1.0);
    let (m_before, m, _) = draw(0.001);
    for p in 0..mm.len() {
        let (a, b) = (mm[p] - mm_before[p], m[p] - m_before[p]);
        if angles.contains(&p) {
            // The same turn, and a share of a turn: a slide of 0.4 along an
            // arc of radius 10, not 0.4 radians.
            assert!((a - b).abs() < 1e-12, "parameter {p}: {a} {b}");
            assert!(a.abs() < 0.1, "parameter {p}: {a}");
        } else {
            assert!((a - b / 0.001).abs() < 1e-9, "parameter {p}: {a} {b}");
        }
    }
}
