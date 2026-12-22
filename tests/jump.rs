//! Dimension jumps (P5.4): a value a solve cannot go straight to is
//! walked there a step at a time.
//!
//! The walk only happens after a solve that did not arrive, so a sketch
//! that solves is solved exactly as it was: `a_jump_a_solve_makes_is_left
//! _alone` is the guard for that. What changes is what a host gets when
//! the jump is too big — a value reached continuously instead of a
//! mirrored sketch, or an honest "this is how far it got".

use gcs::constraint::Constraint;
use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, PointRef};
use gcs::space3d::constraint::SpaceConstraint;
use gcs::space3d::entity::SpacePointRef;
use gcs::space3d::SpaceSketch;
use gcs::{Sketch, SolveStatus};

/// A rectangle with horizontal and vertical sides, its width driven by a
/// signed x distance and its height by a signed y distance, so that
/// asking for the other sign asks for the rectangle inside out. Returns
/// the sketch, the bottom line, and the width and height dimensions.
fn driven_rectangle(width: f64, height: f64) -> (Sketch, EntityId, usize, usize) {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    let bottom = sk.add_line(0.0, 0.0, width, 0.0);
    let right = sk.add_line(width, 0.0, width, height);
    let top = sk.add_line(width, height, 0.0, height);
    let left = sk.add_line(0.0, height, 0.0, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(origin), 0.0, 0.0));
    sk.add_constraint(Coincident(
        PointRef::LineStart(bottom),
        PointRef::Point(origin),
    ));
    for (end, start) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
        sk.add_constraint(Coincident(
            PointRef::LineEnd(end),
            PointRef::LineStart(start),
        ));
    }
    for line in [bottom, top] {
        sk.add_constraint(Horizontal(line));
    }
    for line in [right, left] {
        sk.add_constraint(Vertical(line));
    }
    let height_dim = sk.add_constraint(Constraint::distance_y(
        PointRef::LineEnd(right),
        PointRef::LineStart(right),
        height,
    ));
    let width_dim = sk.add_constraint(Constraint::distance_x(
        PointRef::LineEnd(bottom),
        PointRef::Point(origin),
        width,
    ));
    (sk, bottom, width_dim, height_dim)
}

/// A four-bar linkage: `a` and `d` pinned, three driven link lengths.
/// Returns the sketch and the three dimension slots.
fn four_bar(span: f64, crank: f64, coupler: f64, rocker: f64) -> (Sketch, [usize; 3]) {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(0.0, crank);
    let c = sk.add_point(span - 1.0, rocker * 0.9);
    let d = sk.add_point(span, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 0.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::Point(d), span, 0.0));
    let mut dims = [0usize; 3];
    for (i, (p, q, length)) in [(a, b, crank), (b, c, coupler), (c, d, rocker)]
        .into_iter()
        .enumerate()
    {
        dims[i] = sk.add_constraint(Constraint::point_distance(
            PointRef::Point(p),
            PointRef::Point(q),
            length,
        ));
    }
    (sk, dims)
}

/// Two spheres tangent on the inside, the smaller inside the larger, on
/// a line through the larger one's centre. Returns the sketch and the
/// big sphere's radius dimension.
fn nested_spheres() -> (SpaceSketch, usize) {
    let mut sk = SpaceSketch::new();
    let big = sk.add_sphere(0.0, 0.0, 0.0, 5.0);
    let small = sk.add_sphere(3.0, 0.0, 0.0, 2.0);
    sk.add_constraint(SpaceConstraint::Fixed {
        point: SpacePointRef::SphereCenter(big),
        x: 0.0,
        y: 0.0,
        z: 0.0,
    });
    for (dy, dz) in [(1.0, 0.0), (0.0, 1.0)] {
        sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
            p1: SpacePointRef::SphereCenter(big),
            p2: SpacePointRef::SphereCenter(small),
            dx: 0.0,
            dy,
            dz,
            distance: 0.0,
        });
    }
    sk.add_constraint(SpaceConstraint::SphereTangent {
        s1: big,
        s2: small,
        external: false,
    });
    let big_radius = sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: big,
        radius: 5.0,
    });
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: small,
        radius: 2.0,
    });
    (sk, big_radius)
}

/// A width driven to the other side of zero is walked through zero —
/// where a rectangle has no side to be on — and arrives, instead of
/// jumping straight to the mirror image and reporting the flip.
#[test]
fn a_jump_through_zero_is_walked_there() {
    let (mut sk, bottom, width, _) = driven_rectangle(4.0, 3.0);
    assert_eq!(sk.solve().status, SolveStatus::Converged, "the fixture");

    assert!(sk.set_constraint_value(width, -4.0));
    let result = sk.solve();
    assert_eq!(
        result.status,
        SolveStatus::Converged,
        "the walk went through zero width, so nothing turned over"
    );
    assert!(result.converged);
    assert!(
        (sk.point_coords(PointRef::LineEnd(bottom)).x + 4.0).abs() < 1e-9,
        "the width the host asked for is the one it is at: {}",
        sk.point_coords(PointRef::LineEnd(bottom)).x
    );
}

/// The same jump without the walk — a localized solve — still reports
/// the flip: the walk is what [`Sketch::solve`] adds, not a change to
/// what a branch is.
#[test]
fn a_localized_solve_does_not_walk() {
    let (mut sk, bottom, width, _) = driven_rectangle(4.0, 3.0);
    assert!(sk.solve().converged, "the fixture");
    assert!(sk.set_constraint_value(width, -4.0));
    let result = sk.solve_selected(None);
    assert_eq!(result.status, SolveStatus::BranchFlip);
    assert!(sk.point_coords(PointRef::LineEnd(bottom)).x < 0.0);
}

/// Two dimensions changed at once are walked together, on one fraction
/// of the whole jump: both values are the host's at the end.
#[test]
fn two_dimensions_walk_together() {
    let (mut sk, bottom, width, height) = driven_rectangle(4.0, 3.0);
    assert!(sk.solve().converged, "the fixture");

    assert!(sk.set_constraint_value(width, -4.0));
    assert!(sk.set_constraint_value(height, 11.0));
    let result = sk.solve();
    assert!(result.converged, "{:?}", result.status);
    assert_eq!(result.status, SolveStatus::Converged);
    let end = sk.point_coords(PointRef::LineEnd(bottom));
    assert!((end.x + 4.0).abs() < 1e-9, "width: {}", end.x);
    assert_eq!(sk.constraint_value(height), Some(11.0));
    assert!(
        (sk.measure(height).unwrap() - 11.0).abs() < 1e-9,
        "height: {:?}",
        sk.measure(height)
    );
}

/// A jump a solve makes in one go is solved exactly as it was before
/// there was any walking: the same geometry, bit for bit, and the same
/// number of iterations as the same change made by replacing the
/// constraint (which no jump is remembered for).
#[test]
fn a_jump_a_solve_makes_is_left_alone() {
    let (mut sk, _, width, _) = driven_rectangle(4.0, 3.0);
    assert!(sk.solve().converged, "the fixture");

    let mut walked = sk.clone();
    assert!(walked.set_constraint_value(width, 6.0));
    let a = walked.solve();

    let mut replaced = sk.clone();
    let mut swapped = replaced.constraints()[width].clone();
    assert!(swapped.set_value(6.0));
    replaced.replace_constraint(width, swapped);
    let b = replaced.solve();

    assert_eq!(a.iterations, b.iterations, "the solve took another path");
    assert_eq!(a.status, b.status);
    assert_eq!(
        walked.params_snapshot(),
        replaced.params_snapshot(),
        "a value set and a value replaced solve to the same geometry"
    );
}

/// A value the host takes back before solving is no jump: the solve is
/// the ordinary one.
#[test]
fn a_value_taken_back_is_no_jump() {
    let (mut sk, _, width, _) = driven_rectangle(4.0, 3.0);
    assert!(sk.solve().converged, "the fixture");
    let before = sk.params_snapshot();

    assert!(sk.set_constraint_value(width, -40.0));
    assert!(sk.set_constraint_value(width, 4.0));
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::Converged);
    assert_eq!(sk.params_snapshot(), before, "nothing had to move");
}

/// A value nothing can reach: the dimension stays the one the host
/// asked for, the geometry stays at the furthest the walk got to, and
/// the status is the one the direct solve ended with.
#[test]
fn a_jump_out_of_reach_says_how_far_it_got() {
    let (mut sk, dims) = four_bar(6.0, 3.0, 5.0, 3.0);
    assert!(sk.solve().converged, "the fixture");
    let coupler = dims[1];
    let reach = 6.0 + 3.0 + 3.0;

    assert!(sk.set_constraint_value(coupler, 40.0));
    let result = sk.solve();
    assert!(
        !result.converged,
        "40 is past the reach of {reach}: {:?}",
        result.status
    );
    assert_eq!(
        sk.constraint_value(coupler),
        Some(40.0),
        "the library does not put a dimension back"
    );
    let got = sk.measure(coupler).unwrap();
    assert!(
        got > 5.0 + 1e-6 && got < reach + 1e-6,
        "the walk should have got partway: {got}"
    );
    assert!(
        result.residual > 1e-3,
        "the residual is the one of the state left behind, which does not meet 40: {:.3e} at {got}",
        result.residual
    );
}

/// A later solve of a jump that was given up on starts from where the
/// walk stopped, and a value back within reach is met.
#[test]
fn a_jump_given_up_on_can_be_asked_for_again() {
    let (mut sk, dims) = four_bar(6.0, 3.0, 5.0, 3.0);
    assert!(sk.solve().converged, "the fixture");
    let coupler = dims[1];

    assert!(sk.set_constraint_value(coupler, 40.0));
    assert!(!sk.solve().converged);

    assert!(sk.set_constraint_value(coupler, 7.0));
    let result = sk.solve();
    assert!(result.converged, "{:?}", result.status);
    assert!((sk.measure(coupler).unwrap() - 7.0).abs() < 1e-6);
}

/// In 3D: the bigger sphere driven smaller than the one tangent inside
/// it cannot be walked there. The radii can only pass each other through
/// the configuration where the centres coincide, and Newton has nowhere
/// to step from there — so the walk gives up, and what the host gets is
/// the solution the direct solve had found, flip and all, rather than a
/// geometry stuck halfway.
#[test]
fn a_three_d_jump_that_cannot_be_walked_keeps_the_solution_it_found() {
    let (mut sk, big_radius) = nested_spheres();
    assert_eq!(sk.solve().status, SolveStatus::Converged, "the fixture");

    assert!(sk.set_constraint_value(big_radius, 1.0));
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::BranchFlip);
    assert!(
        result.converged,
        "a flip is still a solution: {:.3e}",
        result.residual
    );
    assert!(
        result.residual < 1e-9,
        "the geometry meets the values: {:.3e}",
        result.residual
    );
    assert_eq!(sk.constraint_value(big_radius), Some(1.0));
    assert!(
        (sk.measure(big_radius).unwrap() - 1.0).abs() < 1e-9,
        "the radius asked for is the one it is at: {:?}",
        sk.measure(big_radius)
    );
}

/// In 3D, a localized solve does not walk either.
#[test]
fn a_three_d_localized_solve_does_not_walk() {
    let (mut sk, big_radius) = nested_spheres();
    assert!(sk.solve().converged, "the fixture");
    assert!(sk.set_constraint_value(big_radius, 1.0));
    assert_eq!(sk.solve_selected(None).status, SolveStatus::BranchFlip);
}

/// A 4 by 3 rectangle turned by 0.6 rad, its first corner held at the
/// origin and solved; the sketch, the bottom line, the hold and the width.
fn turned_rectangle() -> (Sketch, EntityId, usize, usize) {
    let mut sk = Sketch::new();
    let l0 = sk.add_line(0.0, 0.0, 4.0, 0.0);
    let l1 = sk.add_line(4.0, 0.0, 4.0, 3.0);
    let l2 = sk.add_line(4.0, 3.0, 0.0, 3.0);
    let l3 = sk.add_line(0.0, 3.0, 0.0, 0.0);
    for (a, b) in [(l0, l1), (l1, l2), (l2, l3), (l3, l0)] {
        sk.add_constraint(Coincident(PointRef::LineEnd(a), PointRef::LineStart(b)));
    }
    sk.add_constraint(LineAngle {
        line: l0,
        angle_rad: 0.6,
    });
    for (a, b) in [(l0, l1), (l1, l2), (l2, l3)] {
        sk.add_constraint(Perpendicular(a, b));
    }
    let width = sk.add_constraint(LineLength {
        line: l0,
        length: 4.0,
    });
    sk.add_constraint(LineLength {
        line: l1,
        length: 3.0,
    });
    let held = sk.add_constraint(Constraint::fix_point(PointRef::LineStart(l0), 0.0, 0.0));
    assert!(sk.solve().converged);
    (sk, l0, held, width)
}

/// Every point of `sk` against those of `was` moved by `by`.
fn moved_by(sk: &Sketch, was: &Sketch, by: (f64, f64)) -> f64 {
    let (a, b) = (sk.params_snapshot(), was.params_snapshot());
    (a.iter().zip(&b).enumerate())
        .map(|(i, (a, b))| (a - b - if i % 2 == 0 { by.0 } else { by.1 }).abs())
        .fold(0.0, f64::max)
}

#[test]
fn a_drawing_is_moved_with_what_holds_it() {
    // A held point moved much further than the drawing is large: from where
    // it was drawn, a solve stalls or comes out mirrored; the drawing moved
    // with it is the solution, as it was, there.
    for to in [(10.0, 5.0), (-100.0, 7.0), (1000.0, -500.0)] {
        let (mut sk, bottom, held, _) = turned_rectangle();
        let was = sk.clone();
        let start = PointRef::LineStart(bottom);
        sk.replace_constraint(held, Constraint::fix_point(start, to.0, to.1));
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{to:?}: {r:?}");
        assert_eq!(r.iterations, 0, "a solution as it is moved");
        assert!(moved_by(&sk, &was, to) < 1e-9, "{to:?}");
    }
}

#[test]
fn a_rough_drawing_moved_far_by_its_hold_is_solved_from_there() {
    // Drawn square where it is to be turned, and held far from where it is
    // drawn: from there a solve stalls, from the drawing moved with its hold
    // it arrives.
    for to in [(-100.0, 7.0), (1000.0, -500.0)] {
        let (mut sk, bottom, held, _) = turned_rectangle();
        let rough: Vec<f64> = (sk.params_snapshot().iter().enumerate())
            .map(|(i, v)| v + 0.05 * ((i * 7 % 5) as f64 - 2.0))
            .collect();
        sk.set_params(rough);
        let start = PointRef::LineStart(bottom);
        sk.replace_constraint(held, Constraint::fix_point(start, to.0, to.1));
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{to:?}: {r:?}");
        let (s, e) = (
            sk.point_coords(start),
            sk.point_coords(PointRef::LineEnd(bottom)),
        );
        assert!((s.x - to.0).abs() < 1e-9 && (s.y - to.1).abs() < 1e-9);
        assert!(((e - s).to_angle() - 0.6).abs() < 1e-9);
    }
}

#[test]
fn a_drawing_held_twice_is_moved_when_both_holds_are() {
    // A triangle held at two corners, its third where two lengths put it,
    // above them: both holds moved by the same, so is the triangle; the third
    // corner stays above.
    let mut sk = Sketch::new();
    let (a, b, c) = (
        sk.add_point(0.0, 0.0),
        sk.add_point(4.0, 0.0),
        sk.add_point(1.0, 2.0),
    );
    let holds = [
        sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 0.0, 0.0)),
        sk.add_constraint(Constraint::fix_point(PointRef::Point(b), 4.0, 0.0)),
    ];
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(c),
        3.0,
    ));
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(b),
        PointRef::Point(c),
        3.0,
    ));
    assert!(sk.solve().converged);
    let was = sk.clone();
    let by = (-700.0, 350.0);
    for (&hold, (x, y)) in holds.iter().zip([(0.0, 0.0), (4.0, 0.0)]) {
        let point = PointRef::Point([a, b][usize::from(x > 0.0)]);
        sk.replace_constraint(hold, Constraint::fix_point(point, x + by.0, y + by.1));
    }
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
    assert!(moved_by(&sk, &was, by) < 1e-9);
}

#[test]
fn a_drawing_moved_by_its_hold_walks_a_dimension_changed_with_it() {
    // Moved far and made ten times as wide in one go: moved with its hold,
    // the width is walked there.
    let (mut sk, bottom, held, width) = turned_rectangle();
    let start = PointRef::LineStart(bottom);
    sk.replace_constraint(held, Constraint::fix_point(start, 1000.0, -500.0));
    assert!(sk.set_constraint_value(width, 40.0));
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
    let (s, e) = (
        sk.point_coords(start),
        sk.point_coords(PointRef::LineEnd(bottom)),
    );
    assert!((s.x - 1000.0).abs() < 1e-9 && (s.y + 500.0).abs() < 1e-9);
    assert!(((e - s).length() - 40.0).abs() < 1e-9);
    assert!(((e - s).to_angle() - 0.6).abs() < 1e-9);
}

#[test]
fn a_space_drawing_is_moved_with_what_holds_it() {
    // A point held, one 3 and 4 off it along x and y and 13 from it (12 up,
    // or 12 down), a third 3 from the first and as far from the second as a
    // turn about their line leaves it: moved far by its hold, a solve from
    // where it was came out with the second point below, and the third
    // turned; the drawing moved with it is the solution as it was.
    for to in [
        (10.0, 5.0, 0.0),
        (-100.0, 7.0, 3.0),
        (1000.0, -500.0, 300.0),
    ] {
        let mut sk = SpaceSketch::new();
        let p1 = sk.add_point(0.0, 0.0, 0.0);
        let p2 = sk.add_point(3.0, 4.0, 12.0);
        let p3 = sk.add_point(3.0, 0.0, 0.0);
        let held = sk.add_constraint(SpaceConstraint::fix_point(p1, 0.0, 0.0, 0.0));
        sk.add_constraint(SpaceConstraint::point_distance(p1, p2, 13.0));
        sk.add_constraint(SpaceConstraint::point_distance(p1, p3, 3.0));
        sk.add_constraint(SpaceConstraint::point_distance(p2, p3, 160f64.sqrt()));
        for (dx, dy, distance) in [(1.0, 0.0, 3.0), (0.0, 1.0, 4.0)] {
            sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
                p1: p2.into(),
                p2: p1.into(),
                dx,
                dy,
                dz: 0.0,
                distance,
            });
        }
        assert!(sk.solve().converged);
        let was = sk.params.clone();
        sk.replace_constraint(held, SpaceConstraint::fix_point(p1, to.0, to.1, to.2));
        let r = sk.solve();
        assert_eq!(
            (r.status, r.iterations),
            (SolveStatus::Converged, 0),
            "{to:?}"
        );
        let by = [to.0, to.1, to.2];
        for (k, (a, b)) in sk.params.iter().zip(&was).enumerate() {
            assert!((a - b - by[k % 3]).abs() < 1e-9, "{to:?}: parameter {k}");
        }
    }
}

#[test]
fn a_failed_solve_of_a_drawing_moved_by_its_holds_puts_it_back() {
    // Moved by its hold beside a contradiction elsewhere: the solve fails,
    // and the geometry is as the host had it, the drawing not moved.
    let (mut sk, bottom, held, _) = turned_rectangle();
    let (a, b) = (sk.add_point(20.0, 0.0), sk.add_point(25.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 20.0, 0.0));
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        5.0,
    ));
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        6.0,
    ));
    let start = PointRef::LineStart(bottom);
    sk.replace_constraint(held, Constraint::fix_point(start, 100.0, 50.0));
    let was = sk.params_snapshot();
    assert!(!sk.solve().converged);
    assert_eq!(sk.params_snapshot(), was);

    let mut sk = SpaceSketch::new();
    let (p, q) = (sk.add_point(0.0, 0.0, 0.0), sk.add_point(2.0, 0.0, 0.0));
    let held = sk.add_constraint(SpaceConstraint::fix_point(p, 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::point_distance(p, q, 2.0));
    let (a, b) = (sk.add_point(20.0, 0.0, 0.0), sk.add_point(25.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::fix_point(a, 20.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::point_distance(a, b, 5.0));
    sk.add_constraint(SpaceConstraint::point_distance(a, b, 6.0));
    sk.replace_constraint(held, SpaceConstraint::fix_point(p, 100.0, 50.0, 7.0));
    let was = sk.params.clone();
    assert!(!sk.solve().converged);
    assert_eq!(sk.params, was);
}

#[test]
fn a_rough_drawing_moved_far_keeps_the_sides_it_was_drawn_with() {
    // Drawn roughly, a point placed by two distances above a base whose end
    // two axis distances place: held much further off than the drawing is
    // rough, it is moved with its hold and solved there, the point above, as
    // where it was drawn. From where it was it came out below.
    for to in [(10.0, 5.0), (-100.0, 7.0), (1000.0, -500.0)] {
        let mut sk = Sketch::new();
        let (a, b, c) = (
            sk.add_point(0.0, 0.0),
            sk.add_point(4.05, 0.05),
            sk.add_point(1.95, 2.25),
        );
        let (a, b, c) = (PointRef::Point(a), PointRef::Point(b), PointRef::Point(c));
        let held = sk.add_constraint(Constraint::fix_point(a, 0.0, 0.0));
        sk.add_constraint(Constraint::DistanceX {
            p1: b,
            p2: a,
            distance: 4.0,
        });
        sk.add_constraint(Constraint::DistanceY {
            p1: b,
            p2: a,
            distance: 0.0,
        });
        sk.add_constraint(Constraint::point_distance(a, c, 3.0));
        sk.add_constraint(Constraint::point_distance(b, c, 3.0));
        sk.replace_constraint(held, Constraint::fix_point(a, to.0, to.1));
        assert!(sk.solve().converged, "{to:?}");
        let above = sk.point_coords(c).y - sk.point_coords(a).y;
        assert!((above - 5f64.sqrt()).abs() < 1e-9, "{to:?}: {above}");
    }

    // The same in 3D: a point 12 above another by a distance and two axis
    // distances, a third turned about their line, both as drawn.
    for to in [(10.0, 5.0, 0.0), (1000.0, -500.0, 300.0)] {
        let mut sk = SpaceSketch::new();
        let p1 = sk.add_point(0.0, 0.0, 0.0);
        let p2 = sk.add_point(3.05, 3.95, 12.05);
        let p3 = sk.add_point(2.95, 0.05, 0.05);
        let held = sk.add_constraint(SpaceConstraint::fix_point(p1, 0.0, 0.0, 0.0));
        sk.add_constraint(SpaceConstraint::point_distance(p1, p2, 13.0));
        sk.add_constraint(SpaceConstraint::point_distance(p1, p3, 3.0));
        sk.add_constraint(SpaceConstraint::point_distance(p2, p3, 160f64.sqrt()));
        for (dx, dy, distance) in [(1.0, 0.0, 3.0), (0.0, 1.0, 4.0)] {
            sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
                p1: p2.into(),
                p2: p1.into(),
                dx,
                dy,
                dz: 0.0,
                distance,
            });
        }
        let mut here = sk.clone();
        assert!(here.solve().converged);
        sk.replace_constraint(held, SpaceConstraint::fix_point(p1, to.0, to.1, to.2));
        assert!(sk.solve().converged, "{to:?}");
        let by = [to.0, to.1, to.2];
        for (k, (a, b)) in sk.params.iter().zip(&here.params).enumerate() {
            assert!((a - b - by[k % 3]).abs() < 1e-6, "{to:?}: parameter {k}");
        }
    }
}

/// A jump that arrives turned over without any one constraint changing side
/// is walked (C-77): a row of circles held level and tangent, the first
/// radius made ten times as large, keeps the next circle on its far side, as
/// it would be pushed along — the solve straight there finds it on the near
/// side, as near from where it stood — and comes back where it was.
#[test]
fn a_row_of_circles_keeps_its_order_through_a_large_jump() {
    let mut sk = Sketch::new();
    let mut prev = sk.add_circle(0.0, 0.0, 1.0);
    sk.fix_entity(prev);
    let mut circles = vec![prev];
    for i in 1..4 {
        let r = 0.5 + f64::from(i) * 0.25;
        let c = sk.add_circle(f64::from(i) * 1.75, 0.0, r);
        sk.add_constraint(CircleCircleTangent {
            c1: prev,
            c2: c,
            external: true,
        });
        sk.add_constraint(DistanceY {
            p1: PointRef::Center(c),
            p2: PointRef::Center(prev),
            distance: 0.0,
        });
        sk.add_constraint(Radius {
            circle: c,
            radius: r,
        });
        circles.push(c);
        prev = c;
    }
    assert!(sk.solve().converged);
    let start = sk.params_snapshot();
    let x = |sk: &Sketch, c: EntityId| sk.point_coords(PointRef::Center(c)).x;
    assert!(sk.set_constraint_value(2, 7.5));
    let r = sk.solve();
    assert!(r.converged, "{r:?}");
    for pair in circles.windows(2) {
        assert!(
            x(&sk, pair[0]) < x(&sk, pair[1]),
            "{:?}",
            sk.params_snapshot()
        );
    }
    assert!((x(&sk, circles[2]) - 17.0).abs() < 1e-9);
    assert!(sk.set_constraint_value(2, 0.75));
    assert!(sk.solve().converged);
    let off = (sk.params_snapshot().iter().zip(&start))
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    assert!(off < 1e-9, "{off:e}");
}
