//! One state per entity and per constraint (P4.1). The corpus gate
//! (`entity_statuses_match_the_labels` in `tests/corpus.rs`) checks every
//! entity of the 2D corpus against labels; these cover the states the
//! corpus does not reach.

use gcs::constraint::Constraint;
use gcs::constraint::Constraint::*;
use gcs::entity::PointRef;
use gcs::{ConstraintStatus, EntityStatus, Sketch};

/// A point fixed at the origin and a line hanging off it with a length.
fn anchored_line() -> (Sketch, usize, usize, usize) {
    let mut sk = Sketch::new();
    let anchor = sk.add_point(0.0, 0.0);
    let line = sk.add_line(0.2, 0.1, 3.0, 1.5);
    sk.add_constraint(Constraint::fix_point(anchor, 0.0, 0.0));
    sk.add_constraint(Coincident(
        PointRef::LineStart(line),
        PointRef::Point(anchor),
    ));
    let length = sk.add_constraint(LineLength { line, length: 4.0 });
    (sk, anchor, line, length)
}

#[test]
fn geometry_not_solved_yet_is_unsolved_and_solved_it_is_not() {
    let (mut sk, anchor, line, length) = anchored_line();
    let before = sk.status();
    // The anchor stands where it is fixed; the line's start does not meet
    // it, nor does its length hold.
    assert_eq!(before.entities[line], Some(EntityStatus::Unsolved));
    assert_eq!(before.entities[anchor], Some(EntityStatus::Unsolved));
    assert_eq!(before.constraints[0], ConstraintStatus::Met);
    assert_eq!(before.constraints[1], ConstraintStatus::Unmet);
    assert_eq!(before.constraints[length], ConstraintStatus::Unmet);

    assert!(sk.solve().converged);
    let after = sk.status();
    // The line can still turn about the anchor.
    assert_eq!(after.entities[anchor], Some(EntityStatus::WellDefined));
    assert_eq!(after.entities[line], Some(EntityStatus::UnderDefined));
    assert!(after
        .constraints
        .iter()
        .all(|&c| c == ConstraintStatus::Met));
    assert_eq!(after.dof, 1);
}

#[test]
fn a_removed_entity_has_no_state_and_a_suppressed_constraint_is_inactive() {
    let (mut sk, _, line, length) = anchored_line();
    let spare = sk.add_point(5.0, 5.0);
    sk.set_constraint_enabled(length, false);
    let removed = sk.remove_entity(spare);
    assert!(removed.is_empty());
    assert!(sk.solve().converged);
    let status = sk.status();
    assert_eq!(status.entities[spare], None);
    assert_eq!(status.constraints[length], ConstraintStatus::Inactive);
    // Without its length the line's end is free in both directions.
    assert_eq!(status.entities[line], Some(EntityStatus::UnderDefined));
}

#[test]
fn every_member_of_a_conflict_is_conflicting_and_the_rest_keeps_its_state() {
    // Two points pinned 1 apart and asked to be 3 apart: the distance and
    // both fixings conflict together. A third point elsewhere is free.
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(1.0, 0.0);
    let c = sk.add_point(4.0, 4.0);
    sk.add_constraint(Constraint::fix_point(a, 0.0, 0.0));
    sk.add_constraint(Constraint::fix_point(b, 1.0, 0.0));
    sk.add_constraint(Constraint::point_distance(a, b, 3.0));
    let status = sk.status();
    assert_eq!(status.entities_in(EntityStatus::Conflicting), vec![a, b]);
    assert_eq!(status.entities[c], Some(EntityStatus::UnderDefined));
    assert_eq!(
        status.constraints_in(ConstraintStatus::Conflicting),
        vec![0, 1, 2]
    );
}

#[test]
fn a_redundant_dimension_overdefines_only_its_own_geometry() {
    let (mut sk, anchor, line, length) = anchored_line();
    sk.add_constraint(Horizontal(line));
    // The same length again, as a horizontal distance: redundant with the
    // length once the line is horizontal.
    let again = sk.add_constraint(Constraint::distance_x(
        PointRef::LineEnd(line),
        PointRef::LineStart(line),
        4.0,
    ));
    let other = sk.add_point(9.0, 9.0);
    sk.add_constraint(Constraint::fix_point(other, 9.0, 9.0));
    assert!(sk.solve().converged);
    let status = sk.status();
    assert_eq!(status.entities[line], Some(EntityStatus::OverDefined));
    assert_eq!(status.entities[other], Some(EntityStatus::WellDefined));
    assert_eq!(status.constraints[length], ConstraintStatus::Redundant);
    assert_eq!(status.constraints[again], ConstraintStatus::Redundant);
    // The dependency is between the two dimensions of the line alone.
    assert_eq!(status.entities[anchor], Some(EntityStatus::WellDefined));
    assert_eq!(status.dependency_groups, vec![vec![length, again]]);
}

#[test]
fn the_states_are_ordered_by_seriousness() {
    use EntityStatus::*;
    assert!(WellDefined < UnderDefined);
    assert!(UnderDefined < Singular);
    assert!(Singular < OverDefined);
    assert!(OverDefined < Unsolved);
    assert!(Unsolved < Conflicting);
    assert!(ConstraintStatus::Met < ConstraintStatus::Singular);
    assert!(ConstraintStatus::Singular < ConstraintStatus::Redundant);
    assert!(ConstraintStatus::Unmet < ConstraintStatus::Conflicting);
}

// ── 3D ──────────────────────────────────────────────────────────────────────

mod space {
    use gcs::space3d::constraint::SpaceConstraint;
    use gcs::space3d::entity::SpacePointRef;
    use gcs::space3d::SpaceSketch;
    use gcs::EntityStatus;

    #[test]
    fn a_pinned_plane_is_well_defined_whatever_its_normal_length() {
        // Four stored numbers, three freedoms: the normal's length is how
        // the plane is stored, not a way it can move.
        let mut sk = SpaceSketch::new();
        let plane = sk.add_plane(0.1, -0.2, 1.3, 0.4);
        let p = sk.add_point(0.0, 0.0, 2.0);
        sk.fix_entity(p);
        sk.add_constraint(SpaceConstraint::PlaneNormal {
            plane,
            nx: 0.0,
            ny: 0.0,
            nz: 1.0,
        });
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(p),
            plane,
        });
        assert!(sk.solve().converged);
        let status = sk.status();
        assert_eq!(
            status.entities[plane],
            Some(EntityStatus::WellDefined),
            "{status:?}"
        );
        assert_eq!(status.dof, 0);

        let mut free = SpaceSketch::new();
        let plane = free.add_plane(0.3, -0.4, 0.5, 1.2);
        assert_eq!(
            free.status().entities[plane],
            Some(EntityStatus::UnderDefined)
        );
    }

    #[test]
    fn a_cylinder_through_five_points_is_well_defined_though_its_axis_point_slides() {
        // Five held points on the surface of a cylinder of radius 1 about
        // the z axis fix its five freedoms; sliding the stored axis point
        // along the axis, or rescaling the axis, moves nothing.
        let mut sk = SpaceSketch::new();
        let c = sk.add_cylinder(0.0, 0.0, 0.5, 0.0, 0.0, 2.0, 1.0);
        for (x, y, z) in [
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 1.0),
            (-1.0, 0.0, 2.0),
            (0.0, -1.0, 3.0),
            (0.6, 0.8, 4.0),
        ] {
            let p = sk.add_point(x, y, z);
            sk.fix_entity(p);
            sk.add_constraint(SpaceConstraint::PointOnCylinder {
                point: SpacePointRef::Point(p),
                cylinder: c,
            });
        }
        assert!(sk.solve().converged);
        let status = sk.status();
        assert_eq!(status.dof, 0, "{status:?}");
        assert_eq!(
            status.entities[c],
            Some(EntityStatus::WellDefined),
            "{status:?}"
        );

        // With one point fewer it has a freedom left.
        let mut fewer = SpaceSketch::new();
        let c = fewer.add_cylinder(0.0, 0.0, 0.5, 0.0, 0.0, 2.0, 1.0);
        for (x, y, z) in [
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 1.0),
            (-1.0, 0.0, 2.0),
            (0.0, -1.0, 3.0),
        ] {
            let p = fewer.add_point(x, y, z);
            fewer.fix_entity(p);
            fewer.add_constraint(SpaceConstraint::PointOnCylinder {
                point: SpacePointRef::Point(p),
                cylinder: c,
            });
        }
        assert_eq!(fewer.status().entities[c], Some(EntityStatus::UnderDefined));
    }
}

/// A held circle of radius 2 at the origin and a point on it at (2, 0),
/// with `second` added.
fn point_on_circle_and(
    second: impl Fn(usize, usize) -> Constraint,
) -> (Sketch, usize, usize, usize) {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 2.0);
    sk.fix_entity(circle);
    let p = sk.add_point(2.0, 0.0);
    let on = sk.add_constraint(PointOnCircle {
        point: PointRef::Point(p),
        circle,
    });
    let second = sk.add_constraint(second(p, circle));
    assert!(sk.solve().converged);
    (sk, p, on, second)
}

#[test]
fn a_dimension_at_a_special_value_is_singular_and_a_repeated_one_redundant() {
    // x = 2 from the centre puts the point where the circle is vertical:
    // both rows are radial there, but at any other x they are independent
    // (the point is at one of two intersections). Singular, not redundant.
    let (sk, _, on, second) = point_on_circle_and(|p, circle| DistanceX {
        p1: PointRef::Point(p),
        p2: PointRef::Center(circle),
        distance: 2.0,
    });
    let status = sk.status();
    assert_eq!(
        status.constraints[on],
        ConstraintStatus::Singular,
        "{status:?}"
    );
    assert_eq!(
        status.constraints[second],
        ConstraintStatus::Singular,
        "{status:?}"
    );
    assert_eq!(status.entities, vec![Some(EntityStatus::Singular); 2]);
    // The diagnosis itself is that of the configuration.
    assert_eq!(sk.diagnose().dof, 1);

    // The same value as a distance from the centre says what the circle
    // already says, wherever the point is: redundant.
    let (sk, p, on, again) = point_on_circle_and(|p, circle| {
        Constraint::point_distance(PointRef::Point(p), PointRef::Center(circle), 2.0)
    });
    let status = sk.status();
    assert_eq!(
        status.constraints[on],
        ConstraintStatus::Redundant,
        "{status:?}"
    );
    assert_eq!(
        status.constraints[again],
        ConstraintStatus::Redundant,
        "{status:?}"
    );
    assert_eq!(status.entities[p], Some(EntityStatus::OverDefined));
}

/// Points in a row, each the midpoint of its neighbours, the first two
/// fixed, and the last fixed again where the row puts it: one redundancy,
/// which every constraint of the row is part of.
#[test]
fn a_redundancy_across_a_long_chain_names_the_whole_chain() {
    for n in [5usize, 20, 60, 150] {
        for off in [0.1, 3.0] {
            let mut sk = Sketch::new();
            for i in 0..n {
                let t = i as f64;
                sk.add_point(t + off * (1.7 * t).sin(), off * (0.9 * t).cos());
            }
            let fixed = |i: usize| Fixed {
                point: PointRef::Point(i),
                x: i as f64,
                y: 0.0,
            };
            sk.add_constraint(fixed(0));
            sk.add_constraint(fixed(1));
            for i in 1..n - 1 {
                sk.add_constraint(SymmetricPoint {
                    p1: PointRef::Point(i - 1),
                    p2: PointRef::Point(i + 1),
                    about: PointRef::Point(i),
                });
            }
            sk.add_constraint(fixed(n - 1));
            let all: Vec<usize> = (0..sk.constraints_len()).collect();
            // As drawn, a long way off, and solved: the same answer.
            for solved in [false, true] {
                if solved {
                    assert!(sk.solve().converged);
                }
                let what = format!("{n} points drawn off by {off}, solved: {solved}");
                let d = sk.diagnose();
                assert_eq!(d.dof, 0, "{what}");
                assert!(!d.redundant.is_empty(), "{what}");
                assert!(d.partially_redundant.is_empty(), "{what}: {d:?}");
                assert!(d.conflicting.is_empty(), "{what}: {d:?}");
                assert_eq!(d.dependency_groups, vec![all.clone()], "{what}");
            }
            let status = sk.status();
            for c in &all {
                assert_eq!(status.constraints[*c], ConstraintStatus::Redundant, "{c}");
            }
        }
    }
}

/// Rectangles in a row, joined corner to corner, each with a pair of sides
/// also held equal: of every one, the equality and either of its upright
/// sides could go, and nothing else.
#[test]
fn a_redundancy_in_each_of_many_joined_rectangles_is_found_in_each() {
    for n in [1usize, 2, 8, 20] {
        let mut sk = Sketch::new();
        let mut spare = Vec::new();
        let mut last = None;
        for i in 0..n {
            let x = 3.0 * i as f64;
            let corners = [(x, 0.0), (x + 3.0, 0.0), (x + 3.0, 2.0), (x, 2.0)];
            let sides: Vec<usize> = (0..4)
                .map(|k| {
                    let ((x1, y1), (x2, y2)) = (corners[k], corners[(k + 1) % 4]);
                    sk.add_line(x1, y1, x2, y2)
                })
                .collect();
            for k in 0..4 {
                sk.add_constraint(Coincident(
                    PointRef::LineEnd(sides[k]),
                    PointRef::LineStart(sides[(k + 1) % 4]),
                ));
            }
            sk.add_constraint(Horizontal(sides[0]));
            spare.push(sk.add_constraint(Vertical(sides[1])));
            sk.add_constraint(Horizontal(sides[2]));
            spare.push(sk.add_constraint(Vertical(sides[3])));
            for (line, length) in [(sides[0], 3.0), (sides[1], 2.0)] {
                sk.add_constraint(LineLength { line, length });
            }
            spare.push(sk.add_constraint(EqualLength(sides[0], sides[2])));
            let corner = PointRef::LineStart(sides[0]);
            sk.add_constraint(match last {
                None => Constraint::fix_point(corner, 0.0, 0.0),
                Some(before) => Coincident(corner, before),
            });
            last = Some(PointRef::LineEnd(sides[0]));
        }
        assert!(sk.solve().converged, "{n}");
        assert_eq!(sk.diagnose().redundant.len(), n, "{n}");
        assert_eq!(
            sk.status().constraints_in(ConstraintStatus::Redundant),
            spare,
            "{n}"
        );
    }
}

/// Two nearly parallel rows and a third that tells them apart by five parts in
/// a million: the relation between them has too little of the third one in
/// it to say whether it could go, and the rank without it decides. All three
/// could: the two others hold the point between them.
#[test]
fn a_constraint_that_hardly_takes_part_in_a_redundancy_is_still_found() {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    sk.fix_entity(origin);
    let steep = sk.add_line(1.0, -2.0, 1.0 - 2.0e-5, 2.0);
    sk.fix_entity(steep);
    let p = sk.add_point(1.0 - 1.25e-5, 0.5);
    let (p1, p2) = (PointRef::Point(p), PointRef::Point(origin));
    let on = sk.add_constraint(PointOnLine {
        point: p1,
        line: steep,
    });
    let x = sk.add_constraint(DistanceX {
        p1,
        p2,
        distance: 1.0 - 1.25e-5,
    });
    let y = sk.add_constraint(DistanceY {
        p1,
        p2,
        distance: 0.5,
    });
    assert!(sk.solve().converged);
    let status = sk.status();
    assert_eq!(
        status.constraints_in(ConstraintStatus::Redundant),
        vec![on, x, y],
        "{status:?}"
    );
}

/// A point on a plane and on a sphere that touches the plane there: both rows
/// are along the plane's normal, but with the sphere any other size they are
/// independent (the point is on the circle they meet in). Singular, not
/// redundant, in 3D as in 2D; the same plane twice is redundant wherever the
/// point is.
#[test]
fn a_space_sketch_at_a_special_value_is_singular_and_a_repeated_one_redundant() {
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};

    let touching = |again: bool| {
        let mut sk = SpaceSketch::new();
        let floor = sk.add_plane(0.0, 0.0, 1.0, 0.0);
        sk.fix_entity(floor);
        let ball = sk.add_sphere(0.0, 0.0, 1.0, 1.0);
        sk.add_constraint(SpaceConstraint::Fixed {
            point: SpacePointRef::SphereCenter(ball),
            x: 0.0,
            y: 0.0,
            z: 1.0,
        });
        sk.add_constraint(SpaceConstraint::SphereRadius {
            sphere: ball,
            radius: 1.0,
        });
        let p = sk.add_point(0.0, 0.0, 0.0);
        let point = SpacePointRef::Point(p);
        let on_floor = sk.add_constraint(SpaceConstraint::PointOnPlane {
            point,
            plane: floor,
        });
        let other = sk.add_constraint(if again {
            SpaceConstraint::PointOnPlane {
                point,
                plane: floor,
            }
        } else {
            SpaceConstraint::PointOnSphere {
                point,
                sphere: ball,
            }
        });
        assert!(sk.solve().converged);
        (sk, on_floor, other)
    };
    let (sk, on_floor, on_ball) = touching(false);
    let status = sk.status();
    assert_eq!(
        status.constraints[on_floor],
        ConstraintStatus::Singular,
        "{status:?}"
    );
    assert_eq!(
        status.constraints[on_ball],
        ConstraintStatus::Singular,
        "{status:?}"
    );
    let (sk, on_floor, again) = touching(true);
    let status = sk.status();
    assert_eq!(
        status.constraints[on_floor],
        ConstraintStatus::Redundant,
        "{status:?}"
    );
    assert_eq!(
        status.constraints[again],
        ConstraintStatus::Redundant,
        "{status:?}"
    );
}

/// An assembly at a special pose: a body's origin on the ground's floor and 1
/// from the point 1 above the ground's origin, where that sphere touches the
/// floor. Singular there, as in a sketch; a second copy of the floor is
/// redundant at any pose.
#[test]
fn an_assembly_at_a_special_pose_is_singular_and_a_repeated_mate_redundant() {
    use gcs::rigid3d::{assembly_status, Constraint as Mate, ConstraintSolver, ConstraintSystem};
    use glam::{DQuat, DVec3};

    let touching = |again: bool| {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Mate::fixed_with_orientation(
            0,
            DVec3::ZERO,
            DQuat::IDENTITY,
        ));
        let floor = || Mate::point_on_plane(0, DVec3::ZERO, DVec3::Z, 1, DVec3::ZERO);
        let on_floor = system.add_constraint(floor());
        let other = system.add_constraint(if again {
            floor()
        } else {
            Mate::distance(0, DVec3::Z, 1, DVec3::ZERO, 1.0)
        });
        let r = ConstraintSolver::new().solve_from(
            &system,
            vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 0.0)],
            vec![DQuat::IDENTITY; 2],
        );
        assert!(r.converged, "{r:?}");
        let status = assembly_status(&system, &r.positions, &r.rotations);
        (status, on_floor, other)
    };
    let (status, on_floor, away) = touching(false);
    assert_eq!(
        status.constraints[on_floor],
        ConstraintStatus::Singular,
        "{status:?}"
    );
    assert_eq!(
        status.constraints[away],
        ConstraintStatus::Singular,
        "{status:?}"
    );
    let (status, on_floor, again) = touching(true);
    assert_eq!(
        status.constraints[on_floor],
        ConstraintStatus::Redundant,
        "{status:?}"
    );
    assert_eq!(
        status.constraints[again],
        ConstraintStatus::Redundant,
        "{status:?}"
    );
}

/// Which parameters of a 3D sketch can still move (`SpaceSketch::mobility`):
/// a point a distance from a held one can, a held one cannot, and a plane
/// through three held points cannot, though its normal and its distance
/// together scaled leave it where it is (the way it is stored, no motion).
/// Those of a workplane's sketch follow those of the 3D sketch.
#[test]
fn a_space_sketch_says_which_parameters_can_move() {
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};

    let mut sk = SpaceSketch::new();
    let held = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(held);
    let swinging = sk.add_point(3.0, 4.0, 0.0);
    sk.add_constraint(SpaceConstraint::point_distance(held, swinging, 5.0));
    let corners =
        [(1.0, 0.0, 2.0), (0.0, 1.0, 2.0), (1.0, 1.0, 2.0)].map(|(x, y, z)| sk.add_point(x, y, z));
    let plane = sk.add_plane(0.0, 0.0, 1.0, 2.0);
    for corner in corners {
        sk.fix_entity(corner);
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(corner),
            plane,
        });
    }
    assert!(sk.solve().converged);
    let movable = sk.mobility();
    assert_eq!(movable.len(), 3 * 5 + 4);
    assert_eq!(&movable[0..3], &[false; 3], "held");
    assert_eq!(
        &movable[3..6],
        &[true; 3],
        "on a sphere about the held point"
    );
    assert_eq!(&movable[15..19], &[false; 4], "the plane: {movable:?}");

    // A workplane's point, free in it: its two parameters, after the rest.
    let w = sk.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane_sketch = sk.workplane_mut(w);
    let free = plane_sketch.add_point(1.0, 1.0);
    let fixed = plane_sketch.add_point(2.0, 2.0);
    plane_sketch.fix_entity(fixed);
    let movable = sk.mobility();
    assert_eq!(movable.len(), 3 * 5 + 4 + 4, "{free} {fixed}");
    assert_eq!(&movable[19..], &[true, true, false, false]);
}
