//! The distance between two lines (C-23): `Constraint::line_distance`, an
//! offset of a line with neither end across. The second line is kept
//! parallel to the first and that far to its left (negative: to its right),
//! its ends free; it is a dimension like any other, measured, set, flipped by
//! its sign, soft, and read by name with no ends said.

use gcs::{Constraint, PointRef, Sketch};

/// A held line along x from the origin, and a line drawn near it on the side
/// `side` (1: left, -1: right), the distance between them `distance`.
fn two_lines(side: f64, distance: f64) -> (Sketch, usize, usize, usize) {
    let mut sk = Sketch::new();
    let a = sk.add_line(0.0, 0.0, 4.0, 0.0);
    sk.fix_entity(a);
    let b = sk.add_line(0.5, side * 2.2, 3.5, side * 1.9);
    let c = sk.add_constraint(Constraint::line_distance(a, b, distance));
    (sk, a, b, c)
}

/// How far the start and the end of line `b` are to the left of the x axis.
fn heights(sk: &Sketch, b: usize) -> (f64, f64) {
    let p = sk.entity_params(b);
    (p[1], p[3])
}

#[test]
fn the_second_line_is_kept_parallel_on_the_side_its_sign_says() {
    let (mut sk, _, b, c) = two_lines(1.0, 2.0);
    assert!(sk.solve().converged);
    assert_eq!(heights(&sk, b), (2.0, 2.0));
    assert_eq!(sk.measure(c), Some(2.0));
    // It slides along, and its length is its own.
    assert_eq!(sk.dof(), 2);
    let p = sk.entity_params(b);
    assert!(
        (p[0] - 0.5).abs() < 1e-12 && (p[2] - 3.5).abs() < 1e-12,
        "{p:?}"
    );

    // Drawn on the right and asked for the right, it stays there.
    let (mut sk, _, b, c) = two_lines(-1.0, -2.0);
    assert!(sk.solve().converged);
    assert_eq!(heights(&sk, b), (-2.0, -2.0));
    assert_eq!(sk.measure(c), Some(-2.0));

    // Its sign is its side: what flips it is its value.
    assert!(sk.set_constraint_value(c, 3.0));
    assert!(sk.solve().converged);
    assert_eq!(heights(&sk, b), (3.0, 3.0));
    assert_eq!(sk.flip(c).map(|r| r.converged), None);
}

#[test]
fn a_distance_between_lines_is_a_dimension_like_any_other() {
    let (mut sk, a, b, c) = two_lines(1.0, 2.0);
    sk.solve();
    // Parallel again is redundant; another distance of the same line conflicts.
    let parallel = sk.what_if().would_add(&Constraint::Parallel(a, b));
    assert_eq!(format!("{:?}", parallel.verdict), "Redundant");
    let other = Constraint::PointLineDistance {
        point: PointRef::LineEnd(b),
        line: a,
        distance: 2.5,
    };
    let conflicting = sk.what_if().would_add(&other);
    assert_eq!(format!("{:?}", conflicting.verdict), "Conflicting");
    // Made soft, it gives way to the hard one, which tilts nothing: both
    // ends are held to the other.
    sk.set_constraint_priority(c, 1);
    let start = Constraint::PointLineDistance {
        point: PointRef::LineStart(b),
        line: a,
        distance: 2.5,
    };
    sk.add_constraint(other);
    sk.add_constraint(start);
    assert!(sk.solve().converged);
    assert_eq!(heights(&sk, b), (2.5, 2.5));
    // Two equations: not a limit.
    assert!(!sk.set_constraint_limits(c, Some((1.0, 3.0))));
}

#[cfg(feature = "serde")]
#[test]
fn read_with_no_ends_said_neither_is_across() {
    let read: Constraint =
        serde_json::from_str(r#"{"Offset": {"of": 0, "is": 1, "distance": 3}}"#).unwrap();
    let written = serde_json::to_value(&read).unwrap();
    let expected = serde_json::to_value(Constraint::line_distance(0, 1, 3.0)).unwrap();
    assert_eq!(written, expected);
    assert_eq!(
        written["Offset"]["opposite"],
        serde_json::json!([false, false])
    );
}

/// Two equations, one value: what mends a conflict is a value of the
/// distance, the lines kept parallel (without it, the second line can tilt,
/// and what it measures then mends nothing).
#[test]
fn a_conflict_is_mended_by_a_value_of_the_distance_too() {
    use gcs::advice::{Fix, Problem};
    let mut sk = Sketch::new();
    let a = sk.add_line(0.0, 0.0, 5.0, 0.5);
    let b = sk.add_line(0.5, 2.0, 4.0, 2.6);
    let gap = sk.add_constraint(Constraint::line_distance(a, b, 2.0));
    let end = sk.add_constraint(Constraint::PointLineDistance {
        point: PointRef::LineEnd(b),
        line: a,
        distance: 2.5,
    });
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(a), 0.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::LineEnd(a), 5.0, 0.5));
    sk.add_constraint(Constraint::LineLength {
        line: b,
        length: 3.5,
    });
    let advice = sk.advise();
    let conflict = advice
        .iter()
        .find(|a| matches!(a.problem, Problem::Conflict { .. }))
        .expect("a conflict");
    let value_of = |c: usize| {
        conflict.fixes.iter().find_map(|f| match f {
            Fix::SetValue {
                constraint, value, ..
            } if *constraint == c => Some(*value),
            _ => None,
        })
    };
    let gap_value = value_of(gap).expect("a value of the distance");
    assert!((gap_value - 2.5).abs() < 1e-9, "{gap_value}");
    assert!((value_of(end).expect("a value of the other") - 2.0).abs() < 1e-9);
    sk.set_constraint_value(gap, gap_value);
    assert!(sk.solve().converged);
    assert!(sk.conflicts().is_empty());
}
