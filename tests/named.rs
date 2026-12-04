//! Which of several constraints the diagnosis names when they repeat or
//! contradict each other: of those that stand for one another, what was added
//! last.

use glam::{DQuat, DVec3};
use rcad_gcs::constraint::Constraint::*;
use rcad_gcs::rigid3d::{
    diagnose_assembly, Constraint as Mate, ConstraintSystem, Coordinate, Frame, Joint,
};
use rcad_gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
use rcad_gcs::{Constraint, PointRef, Sketch};

/// A level rectangle of 8 by 5 with a corner held: its sides.
fn rectangle(sk: &mut Sketch) -> [usize; 4] {
    let corners = [(0.0, 0.0), (8.0, 0.0), (8.0, 5.0), (0.0, 5.0)];
    let sides = [0, 1, 2, 3].map(|i| {
        let ((ax, ay), (bx, by)) = (corners[i], corners[(i + 1) % 4]);
        sk.add_line(ax, ay, bx, by)
    });
    for i in 0..4 {
        let next = PointRef::LineStart(sides[(i + 1) % 4]);
        sk.add_constraint(Coincident(PointRef::LineEnd(sides[i]), next));
        sk.add_constraint([Horizontal(sides[i]), Vertical(sides[i])][i % 2].clone());
    }
    let corner = PointRef::LineStart(sides[0]);
    sk.add_constraint(Constraint::fix_point(corner, 0.0, 0.0));
    sides
}

fn length(line: usize, length: f64) -> Constraint {
    LineLength { line, length }
}

/// The width is given below and then above, whichever is the first; and it is
/// the second that is in the way if it is another one.
#[test]
fn the_second_of_two_dimensions_is_named() {
    for (first, second) in [(0, 2), (2, 0)] {
        for (width, conflict) in [(8.0, false), (8.5, true)] {
            let mut sk = Sketch::new();
            let sides = rectangle(&mut sk);
            sk.add_constraint(length(sides[first], 8.0));
            sk.add_constraint(length(sides[1], 5.0));
            let again = sk.add_constraint(length(sides[second], width));
            let d = sk.diagnose();
            let (named, not) = match conflict {
                true => (&d.conflicting, &d.redundant),
                false => (&d.redundant, &d.conflicting),
            };
            assert_eq!((named, not), (&vec![again], &vec![]), "{first} {width}");
        }
    }
}

/// So it is with a relation that the rest of the drawing has in it already, and
/// with one of three that any two make.
#[test]
fn what_follows_from_the_rest_is_named() {
    let mut sk = Sketch::new();
    let sides = rectangle(&mut sk);
    let parallel = sk.add_constraint(Parallel(sides[0], sides[2]));
    assert_eq!(sk.diagnose().redundant, [parallel]);
    let equal = sk.add_constraint(EqualLength(sides[1], sides[3]));
    assert_eq!(sk.diagnose().redundant, [parallel, equal]);

    let mut sk = Sketch::new();
    let p = [0.0, 3.0, 7.0].map(|x| sk.add_point(x, 1.0));
    for (a, b) in [(0, 1), (1, 2), (0, 2)] {
        let (a, b) = (PointRef::Point(p[b]), PointRef::Point(p[a]));
        let apart = (sk.point_coords(a) - sk.point_coords(b)).x;
        sk.add_constraint(Constraint::distance_x(a, b, apart));
    }
    assert_eq!(sk.diagnose().redundant, [2]);
}

#[test]
fn the_second_is_named_in_space_and_between_bodies() {
    let mut sk = SpaceSketch::new();
    let p = [0.0, 1.0].map(|x| sk.add_point(x, 2.0 * x, -x));
    let apart = |distance| SpaceConstraint::PointDistance {
        p1: SpacePointRef::Point(p[0]),
        p2: SpacePointRef::Point(p[1]),
        distance,
    };
    sk.add_constraint(apart(6f64.sqrt()));
    sk.add_constraint(apart(6f64.sqrt()));
    assert_eq!(sk.diagnose().redundant, [1]);
    sk.add_constraint(apart(3.0));
    let d = sk.diagnose();
    assert_eq!((d.redundant, d.conflicting), (vec![1], vec![2]));

    let mut s = ConstraintSystem::with_components(2);
    let (o, turned) = (DVec3::ZERO, DQuat::IDENTITY);
    s.add_constraint(Mate::fixed_with_orientation(10, 0, o, turned));
    let frame = Frame::new(o, turned);
    let hinge = s.add_constraint(Mate::joint(11, 0, frame, 1, frame, Joint::Revolute));
    s.add_constraint(Mate::drive(12, hinge, Coordinate::Angle, 0.0));
    s.add_constraint(Mate::parallel(13, 0, DVec3::X, 1, DVec3::X));
    let d = diagnose_assembly(&s, &[o; 2], &[turned; 2]);
    assert_eq!((d.redundant, d.conflicting), (vec![13], vec![]));
    s.add_constraint(Mate::drive(14, hinge, Coordinate::Angle, 0.3));
    let d = diagnose_assembly(&s, &[o; 2], &[turned; 2]);
    assert_eq!((d.redundant, d.conflicting), (vec![13], vec![14]));
}
