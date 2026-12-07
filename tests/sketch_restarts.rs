//! A sketch's solve that does not converge, started again from elsewhere
//! (`SolveOptions::restarts`): what is left when none converges, what a solve
//! that converges or a part that converged keeps, and the solves that do not
//! restart. (That a far start is solved by them: the 2D corpus,
//! `a_far_start_that_fails_is_solved_by_restarts`.)

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
use gcs::{Sketch, SolveOptions};

fn restarts(n: usize) -> SolveOptions {
    SolveOptions {
        restarts: n,
        ..SolveOptions::default()
    }
}

/// A line held at its start and given two lengths, which no restart can meet;
/// and beside it a rectangle drawn off, which the first solve meets.
fn conflict_beside_a_rectangle() -> (Sketch, std::ops::Range<usize>) {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 1.0, 0.2);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), 0.0, 0.0));
    sk.add_constraint(Constraint::LineLength { line, length: 1.0 });
    sk.add_constraint(Constraint::LineLength { line, length: 2.0 });
    let first = sk.params_snapshot().len();
    let sides = [
        sk.add_line(10.0, 0.0, 14.2, 0.3),
        sk.add_line(14.2, 0.3, 14.0, 3.1),
        sk.add_line(14.0, 3.1, 9.8, 2.9),
        sk.add_line(9.8, 2.9, 10.0, 0.0),
    ];
    for k in 0..4 {
        let (a, b) = (sides[k], sides[(k + 1) % 4]);
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(a),
            PointRef::LineStart(b),
        ));
    }
    sk.add_constraint(Constraint::Horizontal(sides[0]));
    sk.add_constraint(Constraint::Vertical(sides[1]));
    sk.add_constraint(Constraint::Horizontal(sides[2]));
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(sides[0]),
        10.0,
        0.0,
    ));
    sk.add_constraint(Constraint::LineLength {
        line: sides[0],
        length: 4.0,
    });
    sk.add_constraint(Constraint::LineLength {
        line: sides[1],
        length: 3.0,
    });
    let end = sk.params_snapshot().len();
    (sk, first..end)
}

/// When no restart converges the sketch is where the first solve left it,
/// and so is the result but for the iterations, which are all of them; the
/// part the first solve met is not moved.
#[test]
fn what_no_restart_meets_is_left_as_the_first_solve_left_it() {
    let (mut once, rectangle) = conflict_beside_a_rectangle();
    let (mut thrice, _) = conflict_beside_a_rectangle();
    let first = once.solve_with(&restarts(0));
    let again = thrice.solve_with(&restarts(3));
    assert!(!first.converged && !again.converged);
    assert_eq!(once.params_snapshot(), thrice.params_snapshot());
    assert_eq!(
        (first.status, first.residual.to_bits()),
        (again.status, again.residual.to_bits())
    );
    assert!(again.iterations > first.iterations, "{first:?} {again:?}");
    // The rectangle was met by the first, and is as it met it.
    let solved = &once.params_snapshot()[rectangle.clone()];
    // (The bottom's end at x 14, the right side's end at y 3.)
    assert!(
        (solved[2] - 14.0).abs() < 1e-9 && (solved[7] - 3.0).abs() < 1e-9,
        "{solved:?}"
    );
    // Selected, the same.
    let (mut selected, _) = conflict_beside_a_rectangle();
    let (mut selected_again, _) = conflict_beside_a_rectangle();
    let one = selected.solve_selected_with(None, &restarts(0));
    let other = selected_again.solve_selected_with(None, &restarts(3));
    assert_eq!(selected.params_snapshot(), selected_again.params_snapshot());
    assert!(!other.converged && other.iterations > one.iterations);
}

/// A solve that converges is what it is without restarts, to the last bit.
#[test]
fn a_solve_that_converges_does_not_restart() {
    let (mut sk, _) = conflict_beside_a_rectangle();
    // Without the second length the line is met.
    sk.remove_constraint(2);
    let mut other = sk.clone();
    let plain = sk.solve_with(&restarts(0));
    let restarted = other.solve_with(&restarts(5));
    assert!(plain.converged);
    assert_eq!(sk.params_snapshot(), other.params_snapshot());
    assert_eq!(plain.iterations, restarted.iterations);
}

/// A help point asks for the solution nearest to it, not any: a solve from
/// one exactly as far from two crossings as it stalls, and does with
/// restarts asked for, where the solve with them finds one.
#[test]
fn a_help_point_does_not_restart() {
    let build = || {
        let mut sk = Sketch::new();
        let line = sk.add_line(-5.0, 0.0, 5.0, 0.0);
        let circle = sk.add_circle(0.0, 0.0, 3.0);
        sk.fix_entity(line);
        sk.fix_entity(circle);
        let p = sk.add_point(0.0, 1.0);
        sk.add_constraint(Constraint::PointOnLine {
            point: PointRef::Point(p),
            line,
        });
        sk.add_constraint(Constraint::PointOnCircle {
            point: PointRef::Point(p),
            circle,
        });
        (sk, p)
    };
    let (mut sk, p) = build();
    let near = sk
        .solve_near(PointRef::Point(p), glam::DVec2::new(0.0, 1.0))
        .unwrap();
    let (mut other, _) = build();
    let near_restarted = other
        .solve_near_with(PointRef::Point(p), glam::DVec2::new(0.0, 1.0), &restarts(5))
        .unwrap();
    assert!(!near.converged, "{near:?}");
    assert_eq!(near.converged, near_restarted.converged);
    assert_eq!(sk.params_snapshot(), other.params_snapshot());
    // The solve itself, with restarts, finds one of the two.
    let found = other.solve_with(&restarts(5));
    assert!(found.converged, "{found:?}");
    let at = other.point_coords(PointRef::Point(p));
    assert!(
        (at.x.abs() - 3.0).abs() < 1e-9 && at.y.abs() < 1e-9,
        "{at:?}"
    );
}

/// A 3D sketch restarts as a 2D one does: one that no restart meets is left
/// as the first solve left it.
#[test]
fn a_space_sketch_restarts_too() {
    let build = || {
        let mut sk = SpaceSketch::new();
        let a = sk.add_point(0.0, 0.0, 0.0);
        let b = sk.add_point(1.0, 0.5, 0.2);
        sk.fix_entity(a);
        let (pa, pb) = (SpacePointRef::Point(a), SpacePointRef::Point(b));
        sk.add_constraint(SpaceConstraint::PointDistance {
            p1: pa,
            p2: pb,
            distance: 1.0,
        });
        sk.add_constraint(SpaceConstraint::PointDistance {
            p1: pa,
            p2: pb,
            distance: 2.0,
        });
        sk
    };
    let (mut once, mut thrice) = (build(), build());
    let first = once.solve_with(&restarts(0));
    let again = thrice.solve_with(&restarts(3));
    assert!(!first.converged && !again.converged);
    assert_eq!(once.params_snapshot(), thrice.params_snapshot());
    assert!(again.iterations > first.iterations, "{first:?} {again:?}");
}

/// A 3D sketch with workplanes restarts too, in its solve and its selected
/// solve: a conflict in what is joined to a plane is restarted and left as
/// the first solve left it, and a plane solved on its own is not moved by the
/// restarts of the rest.
#[test]
fn a_space_sketch_with_workplanes_restarts_too() {
    let build = || {
        let mut sk = SpaceSketch::new();
        let a = sk.add_point(0.0, 0.0, 0.0);
        let b = sk.add_point(1.0, 0.5, 0.2);
        sk.fix_entity(a);
        let (pa, pb) = (SpacePointRef::Point(a), SpacePointRef::Point(b));
        for distance in [1.0, 2.0] {
            sk.add_constraint(SpaceConstraint::PointDistance {
                p1: pa,
                p2: pb,
                distance,
            });
        }
        let joined = sk.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let p = sk.workplane_mut(joined).add_point(0.3, 0.2);
        sk.add_constraint(SpaceConstraint::Coincident(
            pb,
            SpacePointRef::on(joined, PointRef::Point(p)),
        ));
        let alone = sk.add_workplane([0.0, 0.0, 5.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let plane = sk.workplane_mut(alone);
        let (q, r) = (plane.add_point(0.0, 0.0), plane.add_point(1.5, 0.3));
        plane.fix_entity(q);
        plane.add_constraint(Constraint::point_distance(
            PointRef::Point(q),
            PointRef::Point(r),
            2.0,
        ));
        (sk, alone)
    };
    let everything = |sk: &SpaceSketch| {
        let mut all = sk.params_snapshot();
        all.extend(sk.workplane(0).params_snapshot());
        all.extend(sk.workplane(1).params_snapshot());
        all
    };
    for selected in [false, true] {
        let solve = |sk: &mut SpaceSketch, n: usize| match selected {
            true => sk.solve_selected_with(None, &restarts(n)),
            false => sk.solve_with(&restarts(n)),
        };
        let ((mut once, alone), (mut thrice, _)) = (build(), build());
        let first = solve(&mut once, 0);
        let again = solve(&mut thrice, 3);
        assert!(!first.converged && !again.converged, "selected {selected}");
        assert_eq!(
            everything(&once),
            everything(&thrice),
            "selected {selected}"
        );
        assert!(
            again.iterations > first.iterations,
            "selected {selected}: {first:?} {again:?}"
        );
        // The plane on its own is solved.
        let r = once.workplane(alone).point_coords(PointRef::Point(1));
        assert!((r.length() - 2.0).abs() < 1e-9, "selected {selected}: {r}");
    }
}
