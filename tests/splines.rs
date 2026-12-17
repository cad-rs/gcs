//! B-splines.
//!
//! What is asked of them: the control points are points of the sketch; the
//! curve is one like the others, so that a point on it, a line or a curve
//! tangent to it and the length of it are by way of a contact or an end and
//! the relations every curve has; two of them can be joined without a jump
//! in curvature; and the rest of the crate knows what a spline is.

use std::f64::consts::{FRAC_PI_2, PI};

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, EntityKind, PointRef};
use gcs::{
    Constraint, ConstraintStatus, EntityStatus, Motion2, Sketch, SketchError, SolveStatus, Spline,
};
use glam::DVec2;

const WAVE: [(f64, f64); 8] = [
    (0.0, 0.0),
    (1.5, 3.0),
    (3.0, -2.0),
    (4.5, 3.0),
    (6.0, -2.0),
    (7.5, 3.0),
    (9.0, -1.0),
    (10.0, 1.0),
];

fn control(spline: EntityId, index: usize) -> PointRef {
    PointRef::Control { spline, index }
}

fn near(a: DVec2, b: DVec2, tol: f64, what: &str) {
    assert!((a - b).length() <= tol, "{what}: {a} not {b}");
}

/// The points of spline `s` at any parameter, read through a contact put
/// there.
fn curve(sk: &Sketch, s: EntityId) -> impl Fn(f64) -> DVec2 {
    let mut sk = sk.clone();
    let c = sk.add_contact(s, (0.0, 0.0));
    let entities = sk.entities.clone();
    let params = sk.params_snapshot();
    move |t| {
        let mut params = params.clone();
        params[entities[c].param(0)] = t;
        PointRef::OnCurve(c).point_coords(&params, &entities).into()
    }
}

fn point_at(sk: &Sketch, s: EntityId, t: f64) -> DVec2 {
    curve(sk, s)(t)
}

/// Tangent direction and signed curvature of `s` at `t`, by differences.
fn shape_at(sk: &Sketch, s: EntityId, t: f64, h: f64) -> (DVec2, f64) {
    let at = |t| point_at(sk, s, t);
    let (a, b, c) = (at(t), at(t + h), at(t + 2.0 * h));
    let d1 = (b * 4.0 - a * 3.0 - c) / (2.0 * h);
    let d = at(t + 3.0 * h);
    let d2 = (a * 2.0 - b * 5.0 + c * 4.0 - d) / (h * h);
    (d1.normalize(), d1.perp_dot(d2) / d1.length().powi(3))
}

#[test]
fn a_spline_starts_and_ends_at_its_control_points() {
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &WAVE);
    assert_eq!(sk.entities[s].kind, EntityKind::Spline);
    assert_eq!(sk.entity_params(s).len(), 16);
    let e = &sk.entities[s];
    assert_eq!(
        e.spline.as_deref(),
        Some(&Spline::clamped(3, 8)),
        "{:?}",
        e.spline
    );
    for (point, index) in [(PointRef::SplineStart(s), 0), (PointRef::SplineEnd(s), 7)] {
        assert_eq!(sk.point_coords(point), DVec2::from(WAVE[index]));
        assert_eq!(sk.point_coords(control(s, index)), DVec2::from(WAVE[index]));
    }
    near(point_at(&sk, s, 0.0), WAVE[0].into(), 1e-14, "start");
    near(point_at(&sk, s, 1.0), WAVE[7].into(), 1e-13, "end");
    // With knots that hold neither end it starts in between.
    let knots = (0..8).map(f64::from).collect();
    let loose = sk.add_nurbs(
        Spline {
            degree: 3,
            knots,
            weights: Vec::new(),
        },
        &WAVE[..4],
    );
    let [a, b, c] = [0, 1, 2].map(|i| DVec2::from(WAVE[i]));
    near(
        sk.point_coords(PointRef::SplineStart(loose)),
        (a + b * 4.0 + c) / 6.0,
        1e-14,
        "start of the loose one",
    );
    assert!(sk.validate().is_ok());
}

#[test]
fn a_contact_starts_at_the_nearest_point_of_a_spline() {
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &WAVE);
    let at = curve(&sk, s);
    let samples: Vec<DVec2> = (0..=4000).map(|k| at(k as f64 / 4000.0)).collect();
    for k in 0..150 {
        let at = DVec2::new((k * 37 % 150) as f64 / 10.0 - 2.0, (k % 13) as f64 - 5.0);
        let c = sk.add_contact(s, at);
        assert!(sk.is_contact_between_ends(c), "{at}");
        let away = (sk.point_coords(PointRef::OnCurve(c)) - at).length();
        let best = samples
            .iter()
            .map(|p| (*p - at).length())
            .fold(f64::INFINITY, f64::min);
        assert!(away <= best + 1e-9, "{at}: {away} against {best}");
    }
}

#[test]
fn a_contact_slides_from_one_end_to_the_other() {
    // From piece to piece, each with control points of its own.
    let mut sk = Sketch::new();
    let s = sk.add_spline(
        3,
        &[(0., 0.), (1., 2.), (3., 3.), (5., 1.), (7., 2.), (9., 0.)],
    );
    sk.fix_entity(s);
    let c = sk.add_contact(s, (0.5, 1.0));
    let p = PointRef::OnCurve(c);
    let x = sk.add_constraint(Constraint::distance_x(p, PointRef::SplineStart(s), 0.5));
    for value in [0.5, 2.0, 4.5, 8.9, 3.0, 0.1] {
        sk.set_constraint_value(x, value);
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{value}");
        assert!((sk.point_coords(p).x - value).abs() < 1e-9, "{value}");
        assert!(sk.is_contact_between_ends(c), "{value}");
    }
}

#[test]
fn a_spline_is_bent_through_the_points_it_is_given() {
    // Contacts with their parameters held: as many as there are control
    // points make the spline the one that is at those points then, and the
    // equations are linear.
    let through = [
        DVec2::new(0.0, 0.0),
        DVec2::new(2.0, 1.5),
        DVec2::new(4.0, 1.0),
        DVec2::new(5.0, -1.0),
        DVec2::new(8.0, 0.5),
    ];
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &through);
    for (k, at) in through.iter().enumerate() {
        let c = sk.add_contact(s, (0.0, 0.0));
        let t = k as f64 / 4.0;
        let mut params = sk.params_snapshot();
        params[sk.entities[c].param(0)] = t;
        sk.set_params(params);
        sk.fix_entity(c);
        sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), at.x, at.y));
    }
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 2, "{}", r.iterations);
    assert_eq!(sk.diagnose().dof, 0);
    assert_eq!(sk.status().entities[s], Some(EntityStatus::WellDefined));
    for (k, at) in through.iter().enumerate() {
        near(point_at(&sk, s, k as f64 / 4.0), *at, 1e-10, "through");
    }
}

#[test]
fn a_line_runs_smoothly_into_a_spline() {
    let mut sk = Sketch::new();
    let line = sk.add_line(-4.0, -1.0, 0.1, 0.2);
    let s = sk.add_spline(3, &[(0.0, 0.0), (1.0, 1.0), (3.0, 1.0), (4.0, -1.0)]);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), -4.0, -1.0));
    sk.add_constraint(LineAngle {
        line,
        angle_rad: 0.4,
    });
    sk.add_constraint(LineLength { line, length: 4.0 });
    for index in [2, 3] {
        let at = sk.point_coords(control(s, index));
        sk.add_constraint(Constraint::fix_point(control(s, index), at.x, at.y));
    }
    let (a, b) = (PointRef::LineEnd(line), PointRef::SplineStart(s));
    sk.add_constraint(Coincident(a, b));
    sk.add_constraint(TangentAt { a, b });
    sk.add_constraint(Constraint::point_distance(
        control(s, 0),
        control(s, 1),
        1.5,
    ));
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 6, "{}", r.iterations);
    assert_eq!(sk.diagnose().dof, 0);
    // The second control point is on the line run on.
    let end = DVec2::new(-4.0, -1.0) + DVec2::from_angle(0.4) * 5.5;
    near(sk.point_coords(control(s, 1)), end, 1e-9, "second");
}

#[test]
fn two_splines_join_without_a_jump_in_curvature() {
    // End to start, and start to start, where they run opposite ways and the
    // curvature of one is the other's turned round.
    for opposite in [false, true] {
        let mut sk = Sketch::new();
        let one = sk.add_spline(3, &[(0., 0.), (1., 2.), (3., 3.), (5., 2.)]);
        sk.fix_entity(one);
        let other = if opposite {
            sk.add_spline(3, &[(0.1, 0.1), (-1., -1.5), (-2., -4.), (-4., -4.)])
        } else {
            sk.add_spline(3, &[(5.1, 1.9), (6., 1.), (7., -1.), (9., -1.)])
        };
        let a = if opposite {
            PointRef::SplineStart(one)
        } else {
            PointRef::SplineEnd(one)
        };
        let b = PointRef::SplineStart(other);
        let at = sk.point_coords(control(other, 3));
        sk.add_constraint(Constraint::fix_point(control(other, 3), at.x, at.y));
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
        sk.add_constraint(EqualCurvatureAt { a, b });
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "opposite {opposite}");
        assert!(r.iterations <= 10, "opposite {opposite}: {}", r.iterations);
        assert_eq!(sk.diagnose().dof, 2, "opposite {opposite}");
        let (t, h) = if opposite { (0.0, 1e-4) } else { (1.0, -1e-4) };
        let (way, curvature) = shape_at(&sk, one, t, h);
        let (other_way, other_curvature) = shape_at(&sk, other, 0.0, 1e-4);
        assert!(
            way.dot(other_way) * if opposite { -1.0 } else { 1.0 } > 1.0 - 1e-8,
            "opposite {opposite}: {way} {other_way}"
        );
        let want = if opposite { -curvature } else { curvature };
        assert!(want.abs() > 0.05, "{want}");
        assert!(
            (other_curvature - want).abs() < 1e-4,
            "opposite {opposite}: {other_curvature} not {want}"
        );
    }
}

#[test]
fn a_spline_takes_over_the_curvature_of_an_arc_and_of_a_line() {
    let mut sk = Sketch::new();
    let arc = sk.add_arc(0.0, 0.0, 2.0, 0.0, FRAC_PI_2);
    sk.fix_entity(arc);
    let line = sk.add_line(-8.0, 5.0, -12.0, 5.0);
    sk.fix_entity(line);
    let s = sk.add_spline(
        3,
        &[
            (0., 2.),
            (-1., 2.2),
            (-2., 3.),
            (-5., 4.5),
            (-7., 5.),
            (-8., 5.),
        ],
    );
    for (a, b) in [
        (PointRef::ArcEnd(arc), PointRef::SplineStart(s)),
        (PointRef::SplineEnd(s), PointRef::LineStart(line)),
    ] {
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
        sk.add_constraint(EqualCurvatureAt { a, b });
    }
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 10, "{}", r.iterations);
    let (way, curvature) = shape_at(&sk, s, 0.0, 1e-4);
    near(way, -DVec2::X, 1e-6, "leaves the arc");
    assert!((curvature - 0.5).abs() < 1e-4, "{curvature}");
    let (way, curvature) = shape_at(&sk, s, 1.0, -1e-4);
    near(way, -DVec2::X, 1e-6, "runs into the line");
    assert!(curvature.abs() < 1e-4, "{curvature}");
}

#[test]
fn a_spline_drawn_with_the_wrong_bend_is_turned_to_the_right_one() {
    // Where it meets the arc it has to bend to the arc's side, and it is
    // drawn bending away. What it must not do is shrink its first leg until
    // neither the tangent nor the bend means anything.
    for (rise, up) in [(1.0, false), (0.3, false), (-1.0, true), (-2.0, true)] {
        let mut sk = Sketch::new();
        let (arc, joint) = if up {
            let arc = sk.add_arc(0.0, 2.0, 2.0, -2.5, -FRAC_PI_2);
            (arc, PointRef::ArcEnd(arc))
        } else {
            let arc = sk.add_arc(0.0, -2.0, 2.0, FRAC_PI_2, 2.5);
            (arc, PointRef::ArcStart(arc))
        };
        sk.fix_entity(arc);
        let drawn = [
            (0.0, 0.0),
            (1.0, 0.2 * rise),
            (2.0, rise),
            (5.0, 2.5 * rise),
            (7.0, 3.0 * rise),
        ];
        let s = sk.add_spline(3, &drawn);
        for reversed in [false, true] {
            let mut sk = sk.clone();
            let start = PointRef::SplineStart(s);
            let (a, b) = if reversed {
                (start, joint)
            } else {
                (joint, start)
            };
            sk.add_constraint(Coincident(a, b));
            sk.add_constraint(TangentAt { a, b });
            sk.add_constraint(EqualCurvatureAt { a, b });
            let what = format!("rise {rise}, reversed {reversed}");
            let r = sk.solve();
            assert_eq!(r.status, SolveStatus::Converged, "{what}");
            assert!(r.iterations <= 12, "{what}: {}", r.iterations);
            let leg = sk.point_coords(control(s, 1)) - sk.point_coords(control(s, 0));
            assert!(leg.length() > 0.3, "{what}: {leg}");
            let (way, curvature) = shape_at(&sk, s, 0.0, 1e-4);
            near(way, DVec2::X, 1e-6, &what);
            let want = if up { 0.5 } else { -0.5 };
            assert!((curvature - want).abs() < 1e-4, "{what}: {curvature}");
        }
    }
}

#[test]
fn the_length_of_a_spline_is_a_dimension() {
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &WAVE);
    let (from, to) = (PointRef::SplineStart(s), PointRef::SplineEnd(s));
    let at = curve(&sk, s);
    let by_chords = |n: usize| -> f64 {
        let at = |i: usize| at(i as f64 / n as f64);
        (0..n).map(|i| (at(i + 1) - at(i)).length()).sum()
    };
    let by_chords = (4.0 * by_chords(4000) - by_chords(2000)) / 3.0;
    let of = |from, to| CurveLength {
        from,
        to,
        length: 0.0,
    };
    let whole = sk.measure_constraint(&of(from, to)).unwrap();
    assert!((whole - by_chords).abs() < 1e-6, "{whole} {by_chords}");
    // Backwards it is negative; a point on it divides it.
    assert!((sk.measure_constraint(&of(to, from)).unwrap() + whole).abs() < 1e-12);
    let c = PointRef::OnCurve(sk.add_contact(s, (4.5, 1.0)));
    let parts = [of(from, c), of(c, to)].map(|c| sk.measure_constraint(&c).unwrap());
    assert!(parts[0] > 1.0 && parts[1] > 1.0, "{parts:?}");
    assert!((parts[0] + parts[1] - whole).abs() < 1e-12, "{parts:?}");
    // Longer and shorter between held ends.
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &[(0.0, 0.0), (1.0, 2.0), (3.0, 2.0), (4.0, 0.0)]);
    for end in [PointRef::SplineStart(s), PointRef::SplineEnd(s)] {
        let at = sk.point_coords(end);
        sk.add_constraint(Constraint::fix_point(end, at.x, at.y));
    }
    let length = sk.add_constraint(CurveLength {
        from: PointRef::SplineStart(s),
        to: PointRef::SplineEnd(s),
        length: 5.0,
    });
    for value in [5.0, 8.0, 4.5] {
        sk.set_constraint_value(length, value);
        assert_eq!(sk.solve().status, SolveStatus::Converged, "{value}");
        let of = |sk: &Sketch| sk.measure(length).unwrap();
        assert!((of(&sk) - value).abs() < 1e-9, "{value}");
    }
}

#[test]
fn weights_make_it_an_arc_and_a_solve_leaves_them_alone() {
    // A quarter of a circle of radius two, its first and last control points
    // held: the curvature there is that of a circle beside it.
    let weights = vec![1.0, 0.5f64.sqrt(), 1.0];
    let spline = Spline {
        weights: weights.clone(),
        ..Spline::clamped(2, 3)
    };
    let mut sk = Sketch::new();
    let s = sk.add_nurbs(spline, &[(2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]);
    for k in 0..=8 {
        assert!((point_at(&sk, s, k as f64 / 8.0).length() - 2.0).abs() < 1e-14);
    }
    let circle = sk.add_circle(0.0, 0.0, 2.0);
    let on_s = PointRef::OnCurve(sk.add_contact(s, (1.0, 1.0)));
    let on_circle = PointRef::OnCurve(sk.add_contact(circle, (1.0, 1.0)));
    for c in [
        Coincident(on_s, on_circle),
        TangentAt {
            a: on_s,
            b: on_circle,
        },
        EqualCurvatureAt {
            a: on_s,
            b: on_circle,
        },
    ] {
        sk.add_constraint(c);
    }
    let r = sk.solve();
    assert!(r.converged && r.iterations == 0, "{r:?}");
    // Moved, its control points move and its weights do not.
    sk.add_constraint(Constraint::fix_point(control(s, 1), 3.0, 3.0));
    assert!(sk.solve().converged);
    assert_eq!(sk.entities[s].spline.as_ref().unwrap().weights, weights);
}

#[test]
fn a_closed_spline_is_an_open_one_with_its_ends_held_together() {
    // Six control points round and round: nine, of which the last three are
    // the first three.
    let round = |i: usize| DVec2::from_angle(i as f64 * PI / 3.0) * 3.0;
    let controls: Vec<DVec2> = (0..9)
        .map(|i| round(i) + DVec2::splat(0.01) * i as f64)
        .collect();
    let knots = (0..13).map(f64::from).collect();
    let mut sk = Sketch::new();
    let s = sk.add_nurbs(
        Spline {
            degree: 3,
            knots,
            weights: Vec::new(),
        },
        &controls,
    );
    for i in 0..3 {
        sk.add_constraint(Coincident(control(s, i), control(s, i + 6)));
    }
    let r = sk.solve();
    assert!(r.converged && r.iterations <= 1, "{r:?}");
    assert_eq!(sk.diagnose().dof, 12);
    let (a, b) = (
        sk.point_coords(PointRef::SplineStart(s)),
        sk.point_coords(PointRef::SplineEnd(s)),
    );
    near(a, b, 1e-12, "closed");
    let (way, curvature) = shape_at(&sk, s, 3.0, 1e-3);
    let (there, as_curved) = shape_at(&sk, s, 9.0, -1e-3);
    assert!(way.dot(there) > 1.0 - 1e-9 && (curvature - as_curved).abs() < 1e-4);
}

#[test]
fn a_control_point_is_dragged_like_any_point() {
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &WAVE);
    let before = sk.entity_params(s).to_vec();
    // The curve starts on a held point, and there is one held on it.
    sk.add_constraint(Constraint::fix_point(PointRef::SplineStart(s), 0.0, 0.0));
    let drag = sk.begin_drag(&[control(s, 6)]);
    for k in 1..=10 {
        let cursor = DVec2::from(WAVE[6]) + DVec2::new(0.1, 0.2) * k as f64;
        let frame = sk.drag_to(&drag, &[cursor.into()]);
        assert!(frame.reached, "frame {k}: {frame:?}");
    }
    assert!(sk.end_drag(drag).converged);
    let after = sk.entity_params(s);
    near(
        sk.point_coords(control(s, 6)),
        DVec2::from(WAVE[6]) + DVec2::new(1.0, 2.0),
        1e-9,
        "dragged",
    );
    // And nothing else has moved.
    assert_eq!(after[..12], before[..12]);
}

#[test]
fn what_is_held_of_a_spline_is_known_control_point_by_control_point() {
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &WAVE);
    // Free: it slides and turns, and has 13 ways to bend.
    let motions = |sk: &Sketch| sk.freedoms()[s].clone().unwrap().motions;
    let found = motions(&sk);
    assert_eq!(found.len(), 16);
    assert!(matches!(found[0], Motion2::Translate { .. }));
    assert!(matches!(found[1], Motion2::Translate { .. }));
    assert!(matches!(found[2], Motion2::Rotate { .. }));
    let other = |m: &Motion2| matches!(m, Motion2::Other { .. });
    assert!(found[3..].iter().all(other), "{found:?}");
    // Dimensions for it: x and y of each control point, and they define it.
    let suggested = sk.auto_dimensions(None);
    for c in &suggested {
        sk.add_constraint(c.clone());
    }
    let equations: usize = suggested
        .iter()
        .map(|c| c.equation_count(&sk.entities))
        .sum();
    assert_eq!((equations, sk.diagnose().dof), (16, 0));
    let status = sk.status();
    assert!(status
        .constraints
        .iter()
        .all(|state| *state == ConstraintStatus::Met));
    assert_eq!(status.entities[s], Some(EntityStatus::WellDefined));
    assert!(motions(&sk).is_empty());
}

#[test]
fn a_spline_that_stands_still_has_no_length_and_takes_no_time() {
    let measured = |controls: &[(f64, f64)]| {
        let mut sk = Sketch::new();
        let s = sk.add_spline(3, controls);
        let (from, to) = (PointRef::SplineStart(s), PointRef::SplineEnd(s));
        let length = 0.0;
        sk.measure_constraint(&CurveLength { from, to, length })
            .unwrap()
    };
    // Rounding of a thousand is all the speed it has.
    let still = measured(&[(1000.3, 777.7); 6]);
    assert!(still.abs() < 1e-9, "{still}");
    // One of its pieces in one place: the rest is what it is.
    let (a, b) = ((0.0, 0.0), (3.3, 3.1));
    let there = measured(&[a, a, a, a, b, b, b, b]);
    assert!((there - 3.3f64.hypot(3.1)).abs() < 1e-9, "{there}");
    // There and back again, with a corner in its speed.
    let back = measured(&[(0.0, 0.0), (4.0, 0.0), (4.0, 0.0), (0.0, 0.0)]);
    assert!((back - 6.0).abs() < 1e-11, "{back}");
}

#[test]
fn a_spline_in_one_place_is_no_solution() {
    let mut sk = Sketch::new();
    let s = sk.add_spline(2, &[(0.0, 0.0), (1.0, 2.0), (3.0, 1.0)]);
    for index in 1..3 {
        sk.add_constraint(Coincident(control(s, 0), control(s, index)));
    }
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1, "{conflicts:?}");
    assert_eq!(conflicts[0].constraints, [1, 0]);
}

#[test]
fn a_tiny_spline_is_held_to_its_own_size() {
    let s = 1e-11;
    let mut sk = Sketch::new();
    let spline = sk.add_spline(2, &[(0.0, 0.0), (3.0 * s, 4.0 * s), (9.0 * s, 0.0)]);
    let c = sk.add_constraint(Constraint::point_distance(
        control(spline, 0),
        control(spline, 1),
        4.0 * s,
    ));
    assert!(sk.solve().converged);
    let got = sk.measure(c).unwrap() / s;
    assert!((got - 4.0).abs() < 1e-9, "{got}");
}

#[test]
fn the_model_check_knows_what_is_a_spline() {
    let mut sk = Sketch::new();
    let s = sk.add_spline(3, &WAVE);
    let line = sk.add_line(0.0, 0.0, 1.0, 1.0);
    let p = sk.add_point(0.0, 0.0);
    let missing = sk.constraints_len();
    assert_eq!(
        sk.try_add_constraint(Constraint::coincident(control(s, 8), p))
            .unwrap_err(),
        vec![SketchError::ControlPointOutOfRange {
            constraint: missing,
            entity: s,
            index: 8,
            count: 8,
        }]
    );
    sk.remove_constraint(missing);
    // A control point is on no curve, the first and the last included.
    let wrong = [
        (
            TangentAt {
                a: control(s, 0),
                b: PointRef::LineEnd(line),
            },
            s,
        ),
        (Constraint::coincident(control(line, 0), p), line),
        (Constraint::coincident(PointRef::SplineStart(line), p), line),
        (
            PointOnLine {
                point: PointRef::Point(p),
                line: s,
            },
            s,
        ),
    ];
    for (c, named) in wrong {
        let at = sk.constraints_len();
        let errors = sk.try_add_constraint(c.clone()).unwrap_err();
        assert!(
            matches!(errors[..], [SketchError::WrongEntityKind { constraint, entity, .. }]
                if constraint == at && entity == named),
            "{c:?}: {errors:?}"
        );
        sk.remove_constraint(at);
    }
    // The entity list is public: what is put there is looked at too.
    let good = sk.entities[s].spline.clone();
    sk.entities[s].spline.as_mut().unwrap().knots[5] = -1.0;
    let errors = sk.validate().unwrap_err();
    assert!(
        matches!(errors[..], [SketchError::SplineDefect { spline, .. }] if spline == s),
        "{errors:?}"
    );
    assert!(errors[0].to_string().contains("ascending"), "{}", errors[0]);
    sk.entities[s].spline = good;
    assert!(sk.validate().is_ok());
    // Its contacts go with it.
    let c = sk.add_contact(s, (1.0, 1.0));
    sk.remove_entity(s);
    assert!(sk.is_entity_removed(c));
}

#[test]
#[should_panic(expected = "needs one knot more")]
fn what_is_no_spline_is_not_added() {
    let spline = Spline::clamped(3, 5);
    Sketch::new().add_nurbs(spline, &WAVE);
}

#[cfg(feature = "serde")]
#[test]
fn a_spline_is_stored_and_read_back() {
    let mut sk = Sketch::new();
    let spline = Spline {
        weights: vec![1.0, 2.0, 1.0, 1.0],
        ..Spline::clamped(3, 4)
    };
    let s = sk.add_nurbs(spline, &WAVE[..4]);
    sk.add_constraint(Constraint::fix_point(control(s, 1), 1.0, 1.0));
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&text).unwrap();
    assert_eq!(back.entities[s].spline, sk.entities[s].spline);
    assert!(sk.solve().converged && back.solve().converged);
    assert_eq!(sk.params_snapshot(), back.params_snapshot());
    // A sketch stored before there were splines has nothing to say of them.
    let mut sk = Sketch::new();
    sk.add_point(1.0, 2.0);
    let text = serde_json::to_string(&sk).unwrap();
    let old = text.replace(",\"spline\":null", "");
    assert!(old.len() < text.len());
    assert!(serde_json::from_str::<Sketch>(&old).is_ok());
}

const FIT: [(f64, f64); 6] = [
    (0.0, 0.0),
    (2.0, 1.5),
    (4.0, 1.0),
    (5.0, -1.0),
    (8.0, 0.5),
    (10.0, 2.0),
];

/// A sketch with a cubic through [`FIT`], its fit points held where they
/// are; the spline, the fit points and the constraints holding them.
fn held_fit(derivatives: &[Option<DVec2>]) -> (Sketch, EntityId, Vec<EntityId>, Vec<usize>) {
    let mut sk = Sketch::new();
    let (s, fits) = sk.add_spline_through(3, &FIT, derivatives);
    let held = fits
        .iter()
        .zip(FIT)
        .map(|(&c, (x, y))| sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), x, y)))
        .collect();
    (sk, s, fits, held)
}

#[test]
fn a_spline_through_fit_points_is_defined_by_them() {
    let (mut sk, s, fits, held) = held_fit(&[]);
    assert_eq!(
        sk.entity_params(s).len(),
        2 * FIT.len(),
        "a control point a fit point"
    );
    for (&c, at) in fits.iter().zip(FIT) {
        near(
            sk.point_coords(PointRef::OnCurve(c)),
            at.into(),
            1e-12,
            "drawn through",
        );
        assert!(sk.is_contact_between_ends(c));
    }
    // The fit points are as far apart along the curve as the chords between
    // them are.
    let chords: Vec<f64> = FIT
        .windows(2)
        .map(|w| DVec2::from(w[0]).distance(w[1].into()))
        .collect();
    let all: f64 = chords.iter().sum();
    let mut along = 0.0;
    for (k, &c) in fits.iter().enumerate() {
        assert!(
            (sk.entity_params(c)[0] - along / all).abs() < 1e-12,
            "fit point {k}"
        );
        along += chords.get(k).copied().unwrap_or(0.0);
    }
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert_eq!(r.iterations, 0, "drawn as it is to be");
    let d = sk.diagnose();
    assert_eq!((d.dof, d.redundant.len(), d.conflicting.len()), (0, 0, 0));
    assert_eq!(sk.status().entities[s], Some(EntityStatus::WellDefined));

    // One moved: the curve goes through it there and through the others
    // where they were.
    let moved = PointRef::OnCurve(fits[3]);
    sk.replace_constraint(held[3], Constraint::fix_point(moved, 5.0, -3.0));
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    near(sk.point_coords(moved), DVec2::new(5.0, -3.0), 1e-9, "moved");
    for (k, (&c, at)) in fits.iter().zip(FIT).enumerate().filter(|(k, _)| *k != 3) {
        near(
            sk.point_coords(PointRef::OnCurve(c)),
            at.into(),
            1e-9,
            &format!("fit point {k}"),
        );
    }
}

#[test]
fn a_tangent_at_a_fit_point_takes_a_derivative_given_there() {
    // A derivative at the third fit point: a control point more, and a
    // handle that holds the direction of the curve there leaves one
    // freedom, how fast it goes there.
    let mut derivatives = vec![None; FIT.len()];
    derivatives[2] = Some(DVec2::new(12.0, 0.0));
    let (mut sk, s, fits, _) = held_fit(&derivatives);
    assert_eq!(sk.entity_params(s).len(), 2 * (FIT.len() + 1));
    // As fast there as it was told to be.
    let t = sk.entity_params(fits[2])[0];
    let on = curve(&sk, s);
    near(
        (on(t + 1e-6) - on(t - 1e-6)) / 2e-6,
        DVec2::new(12.0, 0.0),
        1e-5,
        "derivative",
    );
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    assert_eq!(sk.diagnose().dof, 2);
    let handle = sk.add_line(4.0, 1.0, 5.0, 2.0);
    sk.fix_entity(handle);
    sk.add_constraint(TangentAt {
        a: PointRef::OnCurve(fits[2]),
        b: PointRef::LineStart(handle),
    });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert_eq!(sk.diagnose().dof, 1);
    let on = curve(&sk, s);
    let along = (on(t + 1e-6) - on(t - 1e-6)).normalize();
    assert!(
        along.perp_dot(DVec2::new(1.0, 1.0).normalize()).abs() < 1e-6,
        "{along}"
    );
    for (k, (&c, at)) in fits.iter().zip(FIT).enumerate() {
        near(
            sk.point_coords(PointRef::OnCurve(c)),
            at.into(),
            1e-9,
            &format!("fit point {k}"),
        );
    }
}

#[test]
fn a_traced_contour_of_five_hundred_points_is_passed_through() {
    // The most fit points a host is known to want, with a derivative at
    // every tenth: worked out at once, the system solved as a band. (A
    // sketch of it solves in milliseconds, a band too; not here, where a
    // debug build checks every Jacobian against differences, densely.)
    let fit: Vec<DVec2> = (0..500)
        .map(|i| {
            let a = i as f64 * 0.05;
            DVec2::new(
                a * 4.0 + a.sin(),
                3.0 * (0.7 * a).cos() + 0.2 * (3.1 * a).sin(),
            )
        })
        .collect();
    let derivatives: Vec<Option<DVec2>> = (0..500)
        .map(|i| (i % 10 == 5).then(|| DVec2::new(100.0, 0.0)))
        .collect();
    let mut sk = Sketch::new();
    let (s, fits) = sk.add_spline_through(3, &fit, &derivatives);
    assert_eq!(sk.entity_params(s).len(), 2 * 550);
    for (k, (&c, at)) in fits.iter().zip(&fit).enumerate() {
        near(
            sk.point_coords(PointRef::OnCurve(c)),
            *at,
            1e-9,
            &format!("fit point {k}"),
        );
    }
    let on = curve(&sk, s);
    for k in (5..500).step_by(10) {
        let t = sk.entity_params(fits[k])[0];
        let d = (on(t + 1e-7) - on(t - 1e-7)) / 2e-7;
        near(d, DVec2::new(100.0, 0.0), 1e-4, &format!("derivative {k}"));
    }
}

#[test]
fn a_fit_point_moved_along_the_curve_from_outside_is_solved_for_there() {
    // A held place lists the control points that have a share there; one
    // put elsewhere along the curve by `set_params`, without a change to
    // what is held, has others, and the next solve lays them out.
    let (mut sk, s, fits, held) = held_fit(&[]);
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    let t = sk.entity_params(fits[4])[0];
    let to = sk.entity_params(fits[1])[0] + 0.02;
    assert!(to < t);
    let mut params = sk.params_snapshot();
    params[sk.entities[fits[4]].param(0)] = to;
    sk.set_params(params);
    // Held there, at a place to the side of where the curve is: the curve
    // is bent through it.
    let target = point_at(&sk, s, to) + DVec2::new(0.0, 0.5);
    sk.replace_constraint(
        held[4],
        Constraint::fix_point(PointRef::OnCurve(fits[4]), target.x, target.y),
    );
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 2, "{} iterations", r.iterations);
    near(
        sk.point_coords(PointRef::OnCurve(fits[4])),
        target,
        1e-9,
        "moved",
    );
    for k in [0, 1, 2, 3, 5] {
        near(
            sk.point_coords(PointRef::OnCurve(fits[k])),
            FIT[k].into(),
            1e-9,
            &format!("fit point {k}"),
        );
    }
}

#[test]
fn a_fit_point_let_go_slides_along_the_whole_curve() {
    // Its place no longer held, a fit point is a contact like any other,
    // whose equations list every control point: held at a place of the
    // curve past the next knot, it slides there (a new fit point where it was
    // keeps the curve as it is).
    let (mut sk, s, fits, held) = held_fit(&[]);
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    let instead = sk.add_contact(s, FIT[1]);
    sk.fix_entity(instead);
    sk.add_constraint(Constraint::fix_point(
        PointRef::OnCurve(instead),
        FIT[1].0,
        FIT[1].1,
    ));
    assert!(sk.unfix_entity(fits[1]));
    let far = point_at(&sk, s, 0.45);
    sk.replace_constraint(
        held[1],
        Constraint::fix_point(PointRef::OnCurve(fits[1]), far.x, far.y),
    );
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    near(
        sk.point_coords(PointRef::OnCurve(fits[1])),
        far,
        1e-9,
        "slid",
    );
    assert_eq!(sk.diagnose().dof, 0);
    assert!(
        (sk.entity_params(fits[1])[0] - 0.45).abs() < 1e-9,
        "{}",
        sk.entity_params(fits[1])[0]
    );
}

#[cfg(feature = "serde")]
#[test]
fn a_spline_through_fit_points_read_back_solves_as_it_did() {
    let (sk, _, fits, held) = held_fit(&[]);
    let mut back: Sketch = serde_json::from_str(&serde_json::to_string(&sk).unwrap()).unwrap();
    let moved = PointRef::OnCurve(fits[3]);
    back.replace_constraint(held[3], Constraint::fix_point(moved, 5.0, -3.0));
    let r = back.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    near(
        back.point_coords(moved),
        DVec2::new(5.0, -3.0),
        1e-9,
        "moved",
    );
    assert_eq!(back.diagnose().dof, 0);
}
