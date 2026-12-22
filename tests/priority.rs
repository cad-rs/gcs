//! Constraint priorities (P5.2): a soft constraint gives way.
//!
//! Level 0 is a constraint that has to hold; a higher level holds only if
//! it can, and gives way to every lower level. A solve takes the levels in
//! turn and stops at the first it cannot meet, leaving the geometry where
//! the level below put it and reporting that level.

use gcs::constraint::Constraint;
use gcs::constraint::Constraint::*;
use gcs::entity::PointRef;
use gcs::{FailurePolicy, Sketch, SolveOptions};

/// `a` pinned at the origin and `b` free on the x axis: one hard
/// constraint each, and room for a soft distance to decide where `b` is.
/// Returns the sketch and the two points.
fn axis() -> (Sketch, usize, usize) {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(3.0, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 0.0, 0.0));
    sk.add_constraint(Constraint::distance_y(
        PointRef::Point(a),
        PointRef::Point(b),
        0.0,
    ));
    (sk, a, b)
}

/// A soft constraint that can be met is met, and the level says so.
#[test]
fn a_soft_constraint_that_can_be_met_is() {
    let (mut sk, a, b) = axis();
    let span = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    assert!(sk.set_constraint_priority(span, 1));
    assert_eq!(sk.constraint_priority(span), 1);
    let result = sk.solve();
    assert!(result.converged, "residual {:.3e}", result.residual);
    assert_eq!(result.satisfied_level, 1, "the soft level was within reach");
    assert!(
        (sk.point_coords(sk.point(b)).x.abs() - 5.0).abs() < 1e-9,
        "b is at {:?}",
        sk.point_coords(sk.point(b))
    );
}

/// A soft constraint that cannot be met is left out, the solve converges
/// all the same, and the geometry is the one the hard constraints give.
#[test]
fn a_soft_constraint_that_cannot_be_met_gives_way() {
    let (mut sk, a, b) = axis();
    // b is pinned by a hard constraint, so the soft distance is hopeless.
    // `distance_x` is signed (`x1 − x2`), so b is three to the right of a.
    sk.add_constraint(Constraint::distance_x(
        PointRef::Point(b),
        PointRef::Point(a),
        3.0,
    ));
    let span = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    assert!(sk.set_constraint_priority(span, 1));
    let result = sk.solve();
    assert!(
        result.converged,
        "a hopeless wish must not fail the solve: {:?} {:.3e}",
        result.status, result.residual
    );
    assert_eq!(result.satisfied_level, 0, "only the hard level holds");
    let at = sk.point_coords(sk.point(b));
    assert!(
        (at.x - 3.0).abs() < 1e-9 && at.y.abs() < 1e-9,
        "b should be where the hard constraints put it, not {at:?}"
    );
}

/// A level that cannot be met leaves the geometry where the level below
/// put it, whatever a failed solve is told to leave behind: not meeting a
/// wish is not a failure, so `FailurePolicy::KeepLast` has no say in it.
#[test]
fn a_level_that_cannot_be_met_keeps_the_level_below() {
    let (mut sk, a, b) = axis();
    let five = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    let eight = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        8.0,
    ));
    assert!(sk.set_constraint_priority(five, 1));
    assert!(sk.set_constraint_priority(eight, 2));
    let options = SolveOptions {
        on_failure: FailurePolicy::KeepLast,
        ..SolveOptions::default()
    };
    let result = sk.solve_with(&options);
    assert!(result.converged, "residual {:.3e}", result.residual);
    assert_eq!(result.satisfied_level, 1);
    assert!(
        (sk.point_coords(sk.point(b)).x.abs() - 5.0).abs() < 1e-9,
        "the level-2 iterate was kept: b is at {:?}",
        sk.point_coords(sk.point(b))
    );
}

/// The levels are taken in turn and the walk stops at the first one that
/// cannot be met: the level below is what the geometry is left at.
#[test]
fn the_levels_are_taken_in_turn() {
    let (mut sk, a, b) = axis();
    let five = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    let eight = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        8.0,
    ));
    // Levels need not be consecutive; only their order matters.
    assert!(sk.set_constraint_priority(five, 1));
    assert!(sk.set_constraint_priority(eight, 7));
    let result = sk.solve();
    assert!(result.converged, "residual {:.3e}", result.residual);
    assert_eq!(result.satisfied_level, 1, "level 7 contradicts level 1");
    assert!(
        (sk.point_coords(sk.point(b)).x.abs() - 5.0).abs() < 1e-9,
        "b is at {:?}",
        sk.point_coords(sk.point(b))
    );
    // The other way round: the weaker wish is the one that can be met.
    assert!(sk.set_constraint_priority(five, 7));
    assert!(sk.set_constraint_priority(eight, 1));
    let result = sk.solve();
    assert!(result.converged, "residual {:.3e}", result.residual);
    assert_eq!(result.satisfied_level, 1);
    assert!(
        (sk.point_coords(sk.point(b)).x.abs() - 8.0).abs() < 1e-9,
        "b is at {:?}",
        sk.point_coords(sk.point(b))
    );
}

/// A suppressed soft constraint takes no part, in either direction.
#[test]
fn a_suppressed_soft_constraint_takes_no_part() {
    let (mut sk, a, b) = axis();
    let span = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    assert!(sk.set_constraint_priority(span, 1));
    assert!(sk.set_constraint_enabled(span, false));
    let result = sk.solve();
    assert!(result.converged);
    assert_eq!(
        result.satisfied_level, 0,
        "a suppressed level is not a level"
    );
    assert!(
        (sk.point_coords(sk.point(b)).x - 3.0).abs() < 1e-9,
        "b should not have moved: {:?}",
        sk.point_coords(sk.point(b))
    );
    // It still remembers its level, and counts again when enabled.
    assert_eq!(sk.constraint_priority(span), 1);
    assert!(sk.set_constraint_enabled(span, true));
    assert_eq!(sk.solve().satisfied_level, 1);
}

/// A sketch with no priorities solves exactly as it did, and says level 0.
#[test]
fn a_sketch_without_priorities_is_unchanged() {
    let (mut sk, a, b) = axis();
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    let mut same = sk.clone();
    let plain = sk.solve();
    assert_eq!(plain.satisfied_level, 0);
    // Setting level 0 explicitly is no priority at all.
    for index in 0..same.constraints_len() {
        assert!(same.set_constraint_priority(index, 0));
    }
    let explicit = same.solve();
    assert_eq!(explicit.satisfied_level, 0);
    assert_eq!(
        sk.params_snapshot(),
        same.params_snapshot(),
        "level 0 everywhere changed the solution"
    );
    assert_eq!(plain.iterations, explicit.iterations);
}

/// An index that is not a slot is refused.
#[test]
fn an_index_that_is_not_a_slot_is_refused() {
    let (mut sk, _, _) = axis();
    let slots = sk.constraints_len();
    assert!(!sk.set_constraint_priority(slots, 1));
    assert_eq!(sk.constraint_priority(slots), 0);
    assert!(sk.set_constraint_priority(slots - 1, 3));
    assert_eq!(sk.constraint_priority(slots - 1), 3);
}

/// A level that holds only because a lower one was met: the soft levels
/// are added to the levels below, not solved on their own.
#[test]
fn a_level_is_added_to_the_ones_below() {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(4.0, 0.0);
    let c = sk.add_point(4.0, 3.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 0.0, 0.0));
    // Hard: the three points make a right angle at b.
    sk.add_constraint(Constraint::distance_y(
        PointRef::Point(a),
        PointRef::Point(b),
        0.0,
    ));
    sk.add_constraint(Constraint::distance_x(
        PointRef::Point(b),
        PointRef::Point(c),
        0.0,
    ));
    // Level 1 fixes the leg a–b, level 2 asks for b–c to match it.
    let leg = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    let other = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(b),
        PointRef::Point(c),
        5.0,
    ));
    assert!(sk.set_constraint_priority(leg, 1));
    assert!(sk.set_constraint_priority(other, 2));
    let result = sk.solve();
    assert!(result.converged, "residual {:.3e}", result.residual);
    assert_eq!(result.satisfied_level, 2, "both wishes fit");
    let (at_b, at_c) = (sk.point_coords(sk.point(b)), sk.point_coords(sk.point(c)));
    assert!((at_b.x.abs() - 5.0).abs() < 1e-9, "b is at {at_b:?}");
    assert!(
        ((at_c.y - at_b.y).abs() - 5.0).abs() < 1e-9,
        "c is at {at_c:?}"
    );
    // Both are still what they were as hard constraints would have them.
    assert!(sk.diagnose().conflicting.is_empty());
    let _ = Horizontal(a);
}

/// A rectangle 4 by 3 from a held corner, its width a dimension of priority
/// `level`, its height held; returns the sketch, the dragged corner and the
/// width.
fn weak_width(level: u16) -> (Sketch, PointRef, usize) {
    let mut sk = Sketch::new();
    let c = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)];
    let sides: Vec<usize> = (0..4)
        .map(|k| sk.add_line(c[k].0, c[k].1, c[(k + 1) % 4].0, c[(k + 1) % 4].1))
        .collect();
    for k in 0..4 {
        sk.add_constraint(Coincident(
            PointRef::LineEnd(sides[k]),
            PointRef::LineStart(sides[(k + 1) % 4]),
        ));
    }
    sk.add_constraint(Horizontal(sides[0]));
    sk.add_constraint(Horizontal(sides[2]));
    sk.add_constraint(Vertical(sides[1]));
    sk.add_constraint(Vertical(sides[3]));
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(sides[0]),
        0.0,
        0.0,
    ));
    sk.add_constraint(LineLength {
        line: sides[1],
        length: 3.0,
    });
    let width = sk.add_constraint(LineLength {
        line: sides[0],
        length: 4.0,
    });
    assert!(sk.set_constraint_priority(width, level));
    assert!(sk.solve().converged);
    (sk, PointRef::LineEnd(sides[0]), width)
}

/// A dimension of a level above zero gives way to a drag, as an unlocked one
/// does in a sketcher, and takes what the drag made of it; one of level zero
/// holds the drag.
#[test]
fn a_weak_dimension_gives_way_to_a_drag() {
    for (level, reach) in [(0u16, 4.0), (1, 6.0)] {
        let (mut sk, corner, width) = weak_width(level);
        let drag = sk.begin_drag(&[corner]);
        let mut frame = None;
        for k in 1..=10 {
            frame = Some(sk.drag_to(&drag, &[(4.0 + 0.2 * k as f64, 0.0)]));
        }
        assert_eq!(frame.unwrap().reached, level > 0, "{level}");
        let end = sk.end_drag(drag);
        assert!(end.converged, "{level}: {end:?}");
        assert!((sk.point_coords(corner).x - reach).abs() < 1e-6, "{level}");
        let value = sk.constraints()[width].value().unwrap();
        assert!((value - reach).abs() < 1e-6, "{level}: width {value}");
        assert_eq!(end.satisfied_level, level, "the width holds after");
    }
}

/// A soft relation, which has no value to take, is kept while a drag runs.
#[test]
fn a_soft_relation_is_kept_by_a_drag() {
    let (mut sk, corner, width) = weak_width(0);
    sk.set_constraint_enabled(width, false);
    let side = match sk.constraints()[4] {
        Horizontal(line) => line,
        _ => unreachable!("the bottom is horizontal"),
    };
    assert!(sk.set_constraint_priority(4, 1));
    let drag = sk.begin_drag(&[corner]);
    sk.drag_to(&drag, &[(6.0, 1.0)]);
    let (a, b) = (
        sk.point_coords(PointRef::LineStart(side)),
        sk.point_coords(PointRef::LineEnd(side)),
    );
    assert!((a.y - b.y).abs() < 1e-9, "the soft horizontal held");
    sk.end_drag(drag);
}

/// A soft value of a variable that is not met gives a dimension whose
/// expression is of it nothing: the dimension is what the variable is where
/// the solve left it, as the geometry measures it.
#[test]
fn a_soft_value_not_met_is_not_the_value_of_an_expression() {
    let mut sk = Sketch::new();
    let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(0.3, 0.0));
    let v = sk.add_variable(0.0);
    let apart = sk.add_constraint(Constraint::point_distance(a, b, 0.5));
    // A distance can be no less than nothing, so this cannot be met.
    let wish = sk.add_constraint(VariableValue {
        variable: v,
        value: -4.0,
    });
    assert!(sk.set_constraint_priority(wish, 1));
    assert!(sk.set_constraint_expression(apart, Some(0.25 * gcs::Expr::var(v))));
    let result = sk.solve();
    assert!(result.converged);
    assert_eq!(result.satisfied_level, 0);
    let (value, measured) = (
        sk.constraint_value(apart).unwrap(),
        sk.measure(apart).unwrap(),
    );
    assert!(
        value >= 0.0 && (value - measured).abs() < 1e-9,
        "{value} {measured}"
    );
    // Met, it is: the same wish made possible (a constraint put in a slot
    // takes the level of none).
    sk.replace_constraint(
        wish,
        VariableValue {
            variable: v,
            value: 4.0,
        },
    );
    assert!(sk.set_constraint_priority(wish, 1));
    let result = sk.solve();
    assert_eq!(result.satisfied_level, 1);
    assert!((sk.constraint_value(apart).unwrap() - 1.0).abs() < 1e-12);
    assert!((sk.measure(apart).unwrap() - 1.0).abs() < 1e-9);
}
