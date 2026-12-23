//! Points put in place by construction (C-10, C-12): a point two circles,
//! or a circle and a line, put in place takes the one of the points where
//! they meet that is nearest where it stands, also from where Newton's steps
//! have no direction to go (on the line through the two centres); and a
//! sketch says how it is built, point by point, where it is.

use gcs::constraint::Constraint::{Fixed, LineAngle, LineLength, PointDistance};
use gcs::{ConstructionStep, PointRef, Sketch};
use glam::DVec2;

/// A triangle on a held base from (0, 0) to (4, 0), its apex by its
/// distances to the ends (3 and 2.5), the apex drawn at `at`.
fn triangle(at: (f64, f64)) -> (Sketch, PointRef, [usize; 2]) {
    let mut sk = Sketch::new();
    let (a, b, c) = (
        sk.add_point(0.0, 0.0),
        sk.add_point(4.0, 0.0),
        sk.add_point(at.0, at.1),
    );
    sk.add_constraint(Fixed {
        point: PointRef::Point(a),
        x: 0.0,
        y: 0.0,
    });
    sk.add_constraint(Fixed {
        point: PointRef::Point(b),
        x: 4.0,
        y: 0.0,
    });
    let apex = PointRef::Point(c);
    let to_a = sk.add_constraint(PointDistance {
        p1: apex,
        p2: PointRef::Point(a),
        distance: 3.0,
    });
    let to_b = sk.add_constraint(PointDistance {
        p1: apex,
        p2: PointRef::Point(b),
        distance: 2.5,
    });
    (sk, apex, [to_a, to_b])
}

/// Where the two circles meet: x = (9 − 6.25 + 16) / 8, y = ±√(9 − x²).
fn roots() -> [DVec2; 2] {
    let x = (9.0 - 6.25 + 16.0) / 8.0;
    let y = (9.0f64 - x * x).sqrt();
    [DVec2::new(x, y), DVec2::new(x, -y)]
}

#[test]
fn a_point_on_two_circles_takes_the_root_nearest_where_it_stands() {
    let [up, down] = roots();
    for (at, want) in [
        ((1.5, 2.0), up),
        ((3.0, -0.5), down),
        ((-2.0, 0.1), up),
        ((5.0, -0.01), down),
    ] {
        let (mut sk, apex, _) = triangle(at);
        assert!(sk.solve().converged, "from {at:?}");
        let got = sk.point_coords(apex);
        assert!((got - want).length() < 1e-12, "from {at:?}: {got}");
    }
    // On the line through the centres the two roots are as near, and a step
    // there has no direction across: it is put on one of them all the same,
    // the same one every time.
    for at in [(1.0, 0.0), (2.0, 0.0), (6.0, 0.0)] {
        let (mut sk, apex, _) = triangle(at);
        assert!(sk.solve().converged, "from {at:?}");
        let got = sk.point_coords(apex);
        assert!(
            (got - up).length() < 1e-12 || (got - down).length() < 1e-12,
            "from {at:?}: {got}"
        );
        let (mut again, apex, _) = triangle(at);
        again.solve();
        assert_eq!(again.point_coords(apex), got);
    }
}

#[test]
fn a_sketch_says_how_it_is_built() {
    let (sk, apex, [to_a, to_b]) = triangle((1.5, 2.0));
    let built = sk.construction();
    assert!(built.complete);
    assert_eq!(
        built.steps,
        vec![ConstructionStep::Point {
            point: apex,
            constraints: vec![to_a, to_b],
            roots: 2
        }]
    );
    // Circles that do not meet: no point to put it at.
    let (mut far, _, [to_a, _]) = triangle((1.5, 2.0));
    far.set_constraint_value(to_a, 0.5);
    let built = far.construction();
    assert!(
        matches!(built.steps[0], ConstructionStep::Point { roots: 0, .. }),
        "{built:?}"
    );
    assert!(!far.solve().converged);
    // A line from a held point, its length and its angle given: its end is
    // put where a circle and a line through the start meet, the nearer of
    // the two (the line runs out either way).
    let mut sk = Sketch::new();
    let line = sk.add_line(1.0, 1.0, 1.5, 3.5);
    sk.add_constraint(Fixed {
        point: PointRef::LineStart(line),
        x: 1.0,
        y: 1.0,
    });
    let long = sk.add_constraint(LineLength { line, length: 2.0 });
    let turned = sk.add_constraint(LineAngle {
        line,
        angle_rad: 1.2,
    });
    let built = sk.construction();
    assert!(built.complete, "{built:?}");
    assert!(built.steps.contains(&ConstructionStep::Point {
        point: PointRef::LineEnd(line),
        constraints: vec![long, turned],
        roots: 2
    }));
    assert!(sk.solve().converged);
    let end = sk.point_coords(PointRef::LineEnd(line));
    assert!(
        (end - (DVec2::new(1.0, 1.0) + DVec2::from_angle(1.2) * 2.0)).length() < 1e-12,
        "{end}"
    );
}

/// A part that is no construction (a circle tangent to two lines, which
/// moves its centre and its radius together) is said to be solved
/// otherwise, and the sketch is no construction.
#[test]
fn a_part_solved_otherwise_is_named() {
    use gcs::constraint::Constraint::{Radius, Tangent};
    let mut sk = Sketch::new();
    let (l1, l2) = (
        sk.add_line(0.0, 0.0, 5.0, 0.0),
        sk.add_line(0.0, 0.0, 0.0, 5.0),
    );
    sk.fix_entity(l1);
    sk.fix_entity(l2);
    let circle = sk.add_circle(1.2, 0.9, 1.1);
    sk.add_constraint(Tangent { circle, line: l1 });
    sk.add_constraint(Tangent { circle, line: l2 });
    sk.add_constraint(Radius {
        circle,
        radius: 1.0,
    });
    let built = sk.construction();
    assert!(!built.complete, "{built:?}");
    assert!(built
        .steps
        .iter()
        .any(|s| matches!(s, ConstructionStep::Numeric { .. })));
    assert!(sk.solve().converged);
}
