//! The length of a curve between two of its points (`CurveLength`).
//!
//! What is asked of it: it is the length of the piece that is drawn, of
//! every kind of curve, to rounding; it is a dimension like any other; and
//! changing it keeps the piece on its side.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, PointRef};
#[cfg(feature = "serde")]
use gcs::SketchError;
use gcs::{Constraint, Motion2, Sketch, SolveStatus};
use glam::DVec2;

#[cfg(feature = "serde")]
#[path = "support/unchecked.rs"]
mod unchecked;
#[cfg(feature = "serde")]
use unchecked::*;

fn length_of(arc: EntityId, length: f64) -> Constraint {
    CurveLength {
        from: PointRef::ArcStart(arc),
        to: PointRef::ArcEnd(arc),
        length,
    }
}

/// The length of an ellipse of radii `a` and `b` from `lo` to `hi`, the
/// slow way: chords, with the error they leave taken out (it goes by the
/// square of how many there are).
fn by_chords(a: f64, b: f64, lo: f64, hi: f64) -> f64 {
    let with = |n: usize| -> f64 {
        let at = |i: usize| {
            let t = lo + (hi - lo) * i as f64 / n as f64;
            DVec2::new(a * t.cos(), b * t.sin())
        };
        (0..n).map(|i| (at(i + 1) - at(i)).length()).sum()
    };
    (4.0 * with(20_000) - with(10_000)) / 3.0
}

#[test]
fn every_curve_is_measured_the_way_its_parameter_grows() {
    let mut sk = Sketch::new();
    let line = sk.add_line(1.0, 1.0, 4.0, 5.0);
    let circle = sk.add_circle(0.0, 0.0, 2.0);
    let arc = sk.add_arc(0.0, 0.0, 2.0, 1.5 * PI, 0.5 * PI);
    let ellipse = sk.add_ellipse((1.0, 0.0), (1.0, 5.0), 3.0);
    let piece = sk.add_ellipse_arc((1.0, 0.0), (1.0, 5.0), 3.0, 2.0, 1.0);
    let third = PointRef::OnCurve(sk.add_contact(line, DVec2::new(2.0, 7.0 / 3.0)));
    let right = PointRef::OnCurve(sk.add_contact(circle, (9.0, 0.0)));
    let down = PointRef::OnCurve(sk.add_contact(circle, (0.0, -9.0)));
    let (start, end) = (PointRef::LineStart(line), PointRef::LineEnd(line));
    let around = by_chords(5.0, 3.0, 0.0, TAU);
    for (from, to, want) in [
        (start, end, 5.0),
        (start, third, 5.0 / 3.0),
        (end, third, -10.0 / 3.0),
        (right, down, 3.0 * PI),
        (down, right, PI),
        (right, right, 0.0),
        // Stored from the larger number to the smaller.
        (PointRef::ArcStart(arc), PointRef::ArcEnd(arc), TAU),
        (
            PointRef::MajorEnd(ellipse),
            PointRef::MinorEnd(ellipse),
            0.25 * around,
        ),
        (
            PointRef::MinorEnd(ellipse),
            PointRef::MajorEnd(ellipse),
            0.75 * around,
        ),
        (
            PointRef::ArcStart(piece),
            PointRef::ArcEnd(piece),
            by_chords(5.0, 3.0, 2.0, 1.0 + TAU),
        ),
    ] {
        let length = 1.0;
        let got = sk
            .measure_constraint(&CurveLength { from, to, length })
            .unwrap();
        assert!(
            (got - want).abs() < 1e-9,
            "{from:?} to {to:?}: {got} not {want}"
        );
    }
}

#[test]
fn an_arc_between_two_held_points_takes_the_length_it_is_given() {
    // From a tenth over the chord to most of a circle, and back.
    let mut sk = Sketch::new();
    let arc = sk.add_arc(0.0, 0.0, 1.0, 0.1, PI - 0.1);
    sk.add_constraint(Constraint::fix_point(PointRef::ArcStart(arc), 1.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::ArcEnd(arc), -1.0, 0.0));
    let length = sk.add_constraint(length_of(arc, PI));
    for half in [FRAC_PI_2, 0.5, 2.0, 2.6, 1.0, FRAC_PI_2] {
        let want = 2.0 * half / half.sin();
        sk.set_constraint_value(length, want);
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{want}");
        let p = sk.entity_params(arc).to_vec();
        assert!((p[2] - 1.0 / half.sin()).abs() < 1e-9, "{want}: {p:?}");
        assert!((p[4] - p[3] - 2.0 * half).abs() < 1e-9, "{want}: {p:?}");
        assert!((sk.measure(length).unwrap() - want).abs() < 1e-9);
        assert_eq!(sk.diagnose().dof, 0);
    }
}

#[test]
fn an_arc_made_longer_or_shorter_stays_where_it_is() {
    // Its circle held and both ends free, they share the change: the middle
    // of the arc does not move, however much there is to take off.
    for (sweep, want) in [(200.0, 10.0), (350.0, 20.0), (10.0, 340.0), (90.0, 91.0)] {
        let mut sk = Sketch::new();
        let (sweep, want) = (f64::to_radians(sweep), f64::to_radians(want));
        let arc = sk.add_arc(1.0, 2.0, 3.0, 0.3, 0.3 + sweep);
        for k in 0..3 {
            sk.fix_param(sk.entities[arc].param(k));
        }
        sk.add_constraint(length_of(arc, 3.0 * want));
        assert!(sk.solve().converged);
        let p = sk.entity_params(arc);
        assert!((p[4] - p[3] - want).abs() < 1e-12, "{want}: {p:?}");
        let middle = 0.5 * (p[3] + p[4]);
        assert!((middle - 0.3 - 0.5 * sweep).abs() < 1e-12, "{want}: {p:?}");
    }
}

#[test]
fn a_contact_is_put_at_a_distance_along_its_curve() {
    let mut sk = Sketch::new();
    let e = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 2.0);
    sk.fix_entity(e);
    // Four points a fifth of the way round from each other.
    let around = by_chords(5.0, 2.0, 0.0, TAU);
    let mut last = PointRef::MajorEnd(e);
    let mut t = Vec::new();
    for k in 1..5 {
        let at = DVec2::from_angle(k as f64 * TAU / 5.0) * 3.0;
        let c = sk.add_contact(e, at);
        let to = PointRef::OnCurve(c);
        sk.add_constraint(CurveLength {
            from: last,
            to,
            length: 0.2 * around,
        });
        last = to;
        t.push(c);
    }
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 20, "{}", r.iterations);
    assert_eq!(sk.diagnose().dof, 0);
    let mut from = 0.0;
    for c in t {
        let to = sk.entity_params(c)[0].rem_euclid(TAU);
        let got = by_chords(5.0, 2.0, from, to);
        assert!((got - 0.2 * around).abs() < 1e-8, "{from} to {to}: {got}");
        from = to;
    }
}

#[test]
fn no_length_puts_two_points_together_the_shorter_way() {
    // From either side: the rest of the way round is not what is wanted.
    for off in [0.3, -0.3, 2.0, -2.0] {
        let mut sk = Sketch::new();
        let circle = sk.add_circle(0.0, 0.0, 2.0);
        sk.fix_entity(circle);
        let a = sk.add_contact(circle, DVec2::X);
        sk.fix_entity(a);
        let b = sk.add_contact(circle, DVec2::from_angle(off));
        sk.add_constraint(CurveLength {
            from: PointRef::OnCurve(a),
            to: PointRef::OnCurve(b),
            length: 0.0,
        });
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{off}");
        assert!(sk.entity_params(b)[0].abs() < 1e-12, "{off}");
    }
}

#[test]
fn a_length_can_give_an_ellipse_its_shape() {
    let mut sk = Sketch::new();
    let arc = sk.add_ellipse_arc((0.0, 0.0), (5.0, 0.0), 2.0, 0.0, FRAC_PI_2);
    for k in [0, 1, 2, 3, 5, 6] {
        sk.fix_param(sk.entities[arc].param(k));
    }
    for b in [3.0, 5.0, 0.5, 8.0] {
        let want = by_chords(5.0, b, 0.0, FRAC_PI_2);
        let c = sk.add_constraint(length_of(arc, want));
        assert_eq!(sk.solve().status, SolveStatus::Converged, "{b}");
        let got = sk.entity_params(arc)[4];
        assert!((got - b).abs() < 1e-7, "{got} not {b}");
        sk.remove_constraint(c);
    }
}

#[test]
fn a_fillet_is_given_by_its_length() {
    // A quarter turn between two held lines: its length is its radius.
    let mut sk = Sketch::new();
    let bottom = sk.add_line(0.0, 0.0, 5.0, 0.0);
    let side = sk.add_line(8.0, 3.0, 8.0, 9.0);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(bottom), 0.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::LineEnd(side), 8.0, 9.0));
    sk.add_constraint(Horizontal(bottom));
    sk.add_constraint(Vertical(side));
    let arc = sk.add_arc(5.0, 3.0, 3.0, -FRAC_PI_2, 0.0);
    for (a, b) in [
        (PointRef::LineEnd(bottom), PointRef::ArcStart(arc)),
        (PointRef::ArcEnd(arc), PointRef::LineStart(side)),
    ] {
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
    }
    let length = sk.add_constraint(length_of(arc, PI));
    for want in [PI, 1.0, 9.0] {
        sk.set_constraint_value(length, want);
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{want}");
        let radius = sk.entity_params(arc)[2];
        assert!((radius - want / FRAC_PI_2).abs() < 1e-9, "{want}: {radius}");
        assert_eq!(sk.diagnose().dof, 0);
    }
}

#[test]
fn an_arc_of_given_length_turns_about_its_centre() {
    let mut sk = Sketch::new();
    let arc = sk.add_arc(1.0, 2.0, 3.0, 0.3, 1.9);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(arc), 1.0, 2.0));
    sk.add_constraint(Radius {
        circle: arc,
        radius: 3.0,
    });
    sk.add_constraint(length_of(arc, 4.8));
    assert!(sk.solve().converged);
    let found = sk.freedoms()[arc].clone().unwrap().motions;
    let [Motion2::Rotate { center }] = found[..] else {
        panic!("{found:?}");
    };
    assert!((center - DVec2::new(1.0, 2.0)).length() < 1e-9);
}

#[test]
fn a_length_there_is_not_room_for_is_a_conflict() {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 1.0);
    let radius = sk.add_constraint(Radius {
        circle,
        radius: 1.0,
    });
    let a = PointRef::OnCurve(sk.add_contact(circle, (1.0, 0.0)));
    let b = PointRef::OnCurve(sk.add_contact(circle, (0.0, 1.0)));
    let long = sk.add_constraint(CurveLength {
        from: a,
        to: b,
        length: 7.0,
    });
    let before = sk.params_snapshot();
    assert!(!sk.solve().converged);
    assert_eq!(sk.params_snapshot(), before);
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1);
    assert_eq!(conflicts[0].constraints, [long, radius]);
}

#[cfg(feature = "serde")]
#[test]
fn the_two_points_are_on_one_curve() {
    let mut sk = Sketch::new();
    let one = sk.add_circle(0.0, 0.0, 1.0);
    let other = sk.add_circle(5.0, 0.0, 1.0);
    let a = PointRef::OnCurve(sk.add_contact(one, (1.0, 0.0)));
    let b = PointRef::OnCurve(sk.add_contact(other, (5.0, 1.0)));
    let p = sk.add_point(0.0, 0.0);
    assert!(sk
        .check_constraint(&CurveLength {
            from: a,
            to: b,
            length: 1.0
        })
        .is_err());
    // (What `add_constraint` refuses, a file can hold.)
    let apart = unchecked(
        &mut sk,
        CurveLength {
            from: a,
            to: b,
            length: 1.0,
        },
    );
    let errors = sk.validate().unwrap_err();
    assert_eq!(
        errors,
        vec![SketchError::DifferentCurves {
            constraint: apart,
            curves: [one, other],
        }]
    );
    assert!(errors[0].to_string().contains("two points of one curve"));
    // It is not quietly met either.
    assert!(!sk.solve().converged);
    sk.remove_constraint(apart);
    let nowhere = unchecked(
        &mut sk,
        CurveLength {
            from: a,
            to: PointRef::Point(p),
            length: 1.0,
        },
    );
    let errors = sk.validate().unwrap_err();
    assert!(
        matches!(errors[..], [SketchError::WrongEntityKind { constraint, entity, .. }]
            if constraint == nowhere && entity == p),
        "{errors:?}"
    );
    // Nor does naming what is not there fall over.
    sk.remove_constraint(nowhere);
    unchecked(
        &mut sk,
        CurveLength {
            from: PointRef::ArcStart(99),
            to: a,
            length: 1.0,
        },
    );
    assert!(matches!(
        sk.validate().unwrap_err()[..],
        [SketchError::EntityOutOfRange { entity: 99, .. }]
    ));
}
