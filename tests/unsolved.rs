//! The diagnosis and the status of geometry that has not been solved yet.
//!
//! A dependency that only holds on the solution — a distance of 5 with a
//! horizontal 3 and a vertical 4 — disagrees to first order wherever else
//! the geometry is drawn, just as a real contradiction does. A component
//! that reads so is solved first, on a copy, and read where that solve
//! leaves it (see `gcs::diagnosis`): one that solves reads redundant, one
//! that does not still reads conflicting, and the host's geometry is not
//! moved. The corpora check every case drawn off its solution
//! (`off_the_solution_only_the_conflicts_conflict`); these are the cases of
//! the gap analysis, in each family, and two components side by side.

use gcs::rigid3d::{self, ConstraintSolver, ConstraintSystem};
use gcs::space3d::{SpaceConstraint, SpaceSketch};
use gcs::{Constraint, ConstraintStatus, Sketch};
use glam::{DQuat, DVec3};

/// One point fixed at the origin and one drawn at (1, 1), held at
/// `distance` from it and at 3 across and 4 up.
fn three_four(distance: f64) -> Sketch {
    let mut sk = Sketch::new();
    let p1 = sk.add_point(0.0, 0.0);
    let p2 = sk.add_point(1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(p1, 0.0, 0.0));
    sk.add_constraint(Constraint::point_distance(p1, p2, distance));
    sk.add_constraint(Constraint::distance_x(p2, p1, 3.0));
    sk.add_constraint(Constraint::distance_y(p2, p1, 4.0));
    sk
}

#[test]
fn a_redundant_dimension_drawn_off_its_solution_is_no_conflict() {
    let sk = three_four(5.0);
    let before = sk.params_snapshot();
    let d = sk.diagnose();
    assert_eq!(
        (d.redundant.clone(), d.conflicting.clone()),
        (vec![3], vec![]),
        "{d:?}"
    );
    assert_eq!(d.dependency_groups, [vec![1, 2, 3]]);
    // Not met where it stands: unsolved, not conflicting.
    let status = sk.status();
    assert_eq!(status.constraints_in(ConstraintStatus::Unmet), [1, 2, 3]);
    assert_eq!(
        status.constraints_in(ConstraintStatus::Conflicting),
        [0usize; 0]
    );
    assert_eq!(
        sk.params_snapshot(),
        before,
        "the diagnosis moved the sketch"
    );
    assert!(sk.conflicts().is_empty());
}

#[test]
fn a_contradiction_drawn_off_its_solution_is_still_a_conflict() {
    let mut sk = three_four(10.0);
    let before = sk.params_snapshot();
    let d = sk.diagnose();
    assert_eq!(
        (d.redundant.clone(), d.conflicting.clone()),
        (vec![], vec![3]),
        "{d:?}"
    );
    assert_eq!(
        sk.status().constraints_in(ConstraintStatus::Conflicting),
        [1, 2, 3]
    );
    assert_eq!(
        sk.params_snapshot(),
        before,
        "the diagnosis moved the sketch"
    );
    // And where the failed solve leaves it.
    assert!(!sk.solve().converged);
    assert_eq!(sk.diagnose().conflicting, [3]);
}

#[test]
fn a_line_held_by_length_angle_and_run_reads_redundant_before_a_solve() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(sk.line_start(line), 0.0, 0.0));
    sk.add_constraint(Constraint::LineLength { line, length: 5.0 });
    sk.add_constraint(Constraint::LineAngle {
        line,
        angle_rad: (4.0f64 / 3.0).atan(),
    });
    sk.add_constraint(Constraint::distance_x(
        sk.line_end(line),
        sk.line_start(line),
        3.0,
    ));
    let d = sk.diagnose();
    assert!(d.conflicting.is_empty(), "{d:?}");
    assert_eq!(d.redundant.len(), 1, "{d:?}");
}

/// Two components: the first only looks conflicting, the second is.
#[test]
fn each_component_is_read_where_a_solve_of_it_leaves_it() {
    let mut sk = three_four(5.0);
    let q1 = sk.add_point(10.0, 0.0);
    let q2 = sk.add_point(11.0, 1.0);
    sk.add_constraint(Constraint::fix_point(q1, 10.0, 0.0));
    sk.add_constraint(Constraint::point_distance(q1, q2, 10.0));
    sk.add_constraint(Constraint::distance_x(q2, q1, 3.0));
    sk.add_constraint(Constraint::distance_y(q2, q1, 4.0));
    let d = sk.diagnose();
    assert_eq!(
        (d.redundant.clone(), d.conflicting.clone()),
        (vec![3], vec![7]),
        "{d:?}"
    );
    let status = sk.status();
    assert_eq!(status.constraints_in(ConstraintStatus::Unmet), [1, 2, 3]);
    assert_eq!(
        status.constraints_in(ConstraintStatus::Conflicting),
        [5, 6, 7]
    );
}

fn space_three_four_twelve(distance: f64) -> SpaceSketch {
    let mut sk = SpaceSketch::new();
    let p1 = sk.add_point(0.0, 0.0, 0.0);
    let p2 = sk.add_point(1.0, 1.0, 1.0);
    sk.add_constraint(SpaceConstraint::fix_point(p1, 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::point_distance(p1, p2, distance));
    for (dir, v) in [(DVec3::X, 3.0), (DVec3::Y, 4.0), (DVec3::Z, 12.0)] {
        sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
            p1: p2.into(),
            p2: p1.into(),
            dx: dir.x,
            dy: dir.y,
            dz: dir.z,
            distance: v,
        });
    }
    sk
}

#[test]
fn in_three_d_too() {
    let sk = space_three_four_twelve(13.0);
    let before = sk.params.clone();
    let d = sk.diagnose();
    assert_eq!(
        (d.redundant.clone(), d.conflicting.clone()),
        (vec![4], vec![]),
        "{d:?}"
    );
    let status = sk.status();
    assert_eq!(status.constraints_in(ConstraintStatus::Unmet), [1, 2, 3, 4]);
    assert_eq!(sk.params, before);

    let sk = space_three_four_twelve(20.0);
    assert_eq!(sk.diagnose().conflicting, [4]);
    assert_eq!(
        sk.status().constraints_in(ConstraintStatus::Conflicting),
        [1, 2, 3, 4]
    );
}

/// Body 1 held 3, 4 and 12 off the planes of the grounded body 0 through
/// its origin, and `distance` from body 0's origin.
fn assembly_three_four_twelve(distance: f64) -> ConstraintSystem {
    use gcs::rigid3d::Constraint;
    let mut s = ConstraintSystem::with_components(2);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    s.add_constraint(Constraint::distance(
        0,
        DVec3::ZERO,
        1,
        DVec3::ZERO,
        distance,
    ));
    for (n, v) in [(DVec3::X, 3.0), (DVec3::Y, 4.0), (DVec3::Z, 12.0)] {
        s.add_constraint(Constraint::point_on_plane(0, n * v, n, 1, DVec3::ZERO));
    }
    s
}

#[test]
fn in_an_assembly_too() {
    let pos = vec![DVec3::ZERO, DVec3::new(1.0, 1.0, 1.0)];
    let rot = vec![DQuat::IDENTITY; 2];
    let s = assembly_three_four_twelve(13.0);
    let d = rigid3d::diagnose_assembly(&s, &pos, &rot);
    assert_eq!(
        (d.redundant.clone(), d.conflicting.clone()),
        (vec![4], vec![]),
        "{d:?}"
    );
    let status = rigid3d::assembly_status(&s, &pos, &rot);
    assert_eq!(status.constraints_in(ConstraintStatus::Unmet), [1, 2, 3, 4]);

    let s = assembly_three_four_twelve(20.0);
    assert_eq!(rigid3d::diagnose_assembly(&s, &pos, &rot).conflicting, [4]);
    let status = rigid3d::assembly_status(&s, &pos, &rot);
    assert_eq!(
        status.constraints_in(ConstraintStatus::Conflicting),
        [1, 2, 3, 4]
    );
    assert!(
        !ConstraintSolver::default()
            .solve_from(&s, pos, rot)
            .converged
    );
}

/// From a start with no slope — two points drawn in one place, given a
/// distance twice, consistently — a solve does not move, and the copy read
/// conflicting where `conflicts()`, which starts a stalled test again from a
/// nudge, found none. The diagnosis's solve is started again from a nudge too
/// (of the parameters of the components it solves, nothing else): the copy
/// reads redundant, and the two agree; a real contradiction is still one; a
/// component beside it, solved, is read as it stands.
#[test]
fn a_redundancy_drawn_with_no_slope_reads_redundant_as_conflicts_has_it() {
    for second in [5.0, 6.0] {
        let real = second != 5.0;
        let mut sk = Sketch::new();
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(0.0, 0.0));
        sk.add_constraint(Constraint::fix_point(a, 0.0, 0.0));
        sk.add_constraint(Constraint::point_distance(a, b, 5.0));
        let copy = sk.add_constraint(Constraint::point_distance(a, b, second));
        let other = sk.add_line(10.0, 0.0, 12.0, 0.0);
        let level = sk.add_constraint(Constraint::Horizontal(other));
        let d = sk.diagnose();
        assert_eq!(d.conflicting.contains(&copy), real, "{second}: {d:?}");
        assert_eq!(d.redundant.contains(&copy), !real, "{second}: {d:?}");
        assert!(!d.conflicting.contains(&level) && !d.redundant.contains(&level));
        assert_eq!(sk.conflicts().is_empty(), !real);
    }
}

/// The same in an assembly, a body's origin held to the ground's at a
/// distance twice and drawn where the ground's is, reads so as it is (its
/// diagnosis needs no nudge for it); this keeps it so.
#[test]
fn an_assembly_drawn_with_no_slope_reads_as_conflicts_has_it() {
    for second in [5.0, 6.0] {
        let real = second != 5.0;
        let mut s = ConstraintSystem::with_components(2);
        let ground = rigid3d::Constraint::fixed_with_orientation(0, DVec3::ZERO, DQuat::IDENTITY);
        s.add_constraint(ground);
        let distance = |d| rigid3d::Constraint::distance(0, DVec3::ZERO, 1, DVec3::ZERO, d);
        s.add_constraint(distance(5.0));
        let copy = s.add_constraint(distance(second));
        let (p, q) = (vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
        let d = rigid3d::diagnose_assembly(&s, &p, &q);
        assert_eq!(d.conflicting.contains(&copy), real, "{second}: {d:?}");
        assert_eq!(d.redundant.contains(&copy), !real, "{second}: {d:?}");
        assert_eq!(rigid3d::assembly_conflicts(&s, &p, &q).is_empty(), !real);
    }
}

/// The same in a 3D sketch, and with workplanes: two points drawn in one
/// place, given a distance twice, in space or on a plane. The diagnosis's
/// solve of a component that stalls is started again from a nudge, as in 2D:
/// the consistent copy reads redundant, the contradiction conflicting, as
/// `conflicts()` has them; a component beside it is read as it stands.
#[test]
fn a_space_redundancy_drawn_with_no_slope_reads_as_conflicts_has_it() {
    for (on_plane, second) in [(false, 5.0), (false, 6.0), (true, 5.0), (true, 6.0)] {
        let real = second != 5.0;
        let mut sk = SpaceSketch::new();
        let mut flat = Sketch::new();
        let (copy, held) = if on_plane {
            let (a, b) = (flat.add_point(0.0, 0.0), flat.add_point(0.0, 0.0));
            flat.add_constraint(Constraint::fix_point(a, 0.0, 0.0));
            flat.add_constraint(Constraint::point_distance(a, b, 5.0));
            flat.add_constraint(Constraint::point_distance(a, b, second));
            let other = sk.add_point(10.0, 0.0, 0.0);
            let held = sk.add_constraint(SpaceConstraint::fix_point(other, 10.0, 0.0, 0.0));
            // Reported after the one constraint of the 3D sketch.
            (3, held)
        } else {
            let (a, b) = (sk.add_point(0.0, 0.0, 0.0), sk.add_point(0.0, 0.0, 0.0));
            sk.add_constraint(SpaceConstraint::fix_point(a, 0.0, 0.0, 0.0));
            sk.add_constraint(SpaceConstraint::point_distance(a, b, 5.0));
            let copy = sk.add_constraint(SpaceConstraint::point_distance(a, b, second));
            let other = sk.add_point(10.0, 0.0, 0.0);
            (
                copy,
                sk.add_constraint(SpaceConstraint::fix_point(other, 10.0, 0.0, 0.0)),
            )
        };
        let line = flat.add_line(20.0, 0.0, 22.0, 0.0);
        flat.add_constraint(Constraint::Horizontal(line));
        let plane = sk.add_workplane([0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        *sk.workplane_mut(plane) = flat;
        let what = format!("on a plane {on_plane}, {second}");
        let d = sk.diagnose();
        assert_eq!(d.conflicting.contains(&copy), real, "{what}: {d:?}");
        assert_eq!(d.redundant.contains(&copy), !real, "{what}: {d:?}");
        assert!(!d.conflicting.contains(&held) && !d.redundant.contains(&held));
        // Where it stands the copy is not met, consistent or not: a status
        // reads it unmet, and conflicting only if it is.
        let read = if real {
            ConstraintStatus::Conflicting
        } else {
            ConstraintStatus::Unmet
        };
        assert!(sk.status().constraints_in(read).contains(&copy), "{what}");
        assert_eq!(sk.conflicts().is_empty(), !real, "{what}");
    }
}
