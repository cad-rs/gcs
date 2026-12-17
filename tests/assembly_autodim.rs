//! What would define an assembly (`assembly_auto_dimensions`): drives of the
//! coordinates of its joints, a body held where it is, distances to what is
//! held. Each takes a freedom no other does, and together they take them all
//! and hold where the assembly stands.

use gcs::rigid3d::{
    assembly_auto_dimensions, assembly_what_if, diagnose_assembly, Constraint, ConstraintKind,
    ConstraintSolver, ConstraintSystem, Coordinate, Frame, Joint,
};
use gcs::Verdict;
use glam::{DQuat, DVec3};

/// What is offered for `system` at the pose it solves to from a start off
/// it: each offer independent, all of them leaving no freedom and nothing
/// newly redundant, and met where the assembly stands.
fn offered(system: &ConstraintSystem) -> Vec<Constraint> {
    let n = system.num_components;
    let start_at: Vec<DVec3> = (0..n)
        .map(|b| DVec3::new(0.3 * b as f64, -0.2, 0.1))
        .collect();
    let start_turned: Vec<DQuat> = (0..n)
        .map(|b| DQuat::from_rotation_z(0.2 * b as f64))
        .collect();
    let solved = ConstraintSolver::default().solve_from(system, start_at, start_turned);
    assert!(solved.converged, "{solved:?}");
    let (pos, rot) = (solved.positions, solved.rotations);
    let offers = assembly_auto_dimensions(system, &pos, &rot);
    let before = diagnose_assembly(system, &pos, &rot);
    let mut with = system.clone();
    for c in &offers {
        let adding = assembly_what_if(&with, &pos, &rot).would_add(c);
        assert_eq!(adding.verdict, Verdict::Independent, "{c:?} of {offers:?}");
        with.add_constraint(*c);
    }
    let after = diagnose_assembly(&with, &pos, &rot);
    assert_eq!(after.dof, 0, "{offers:?}");
    assert_eq!(after.redundant, before.redundant, "{offers:?}");
    let again = ConstraintSolver::default().solve_from(&with, pos, rot);
    assert!(again.converged && again.residual < 1e-9, "{again:?}");
    offers
}

/// A held base and a body on a joint of kind `joint` to it.
fn on_joint(joint: Joint) -> (ConstraintSystem, usize) {
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let frame = Frame::new(DVec3::new(0.5, 0.0, 0.0), DQuat::IDENTITY);
    let at = Frame::new(DVec3::ZERO, DQuat::from_rotation_x(0.3));
    let index = system.add_constraint(Constraint::joint(0, frame, 1, at, joint));
    (system, index)
}

/// The coordinates the drives among `offers` drive, of joint `joint`.
fn driven(offers: &[Constraint], joint: usize) -> Vec<Coordinate> {
    (offers.iter())
        .filter_map(|c| match c.kind {
            ConstraintKind::Drive {
                joint: of,
                coordinate,
                ..
            } if of == joint => Some(coordinate),
            _ => None,
        })
        .collect()
}

#[test]
fn a_joint_is_defined_by_drives_of_its_coordinates() {
    use Coordinate::*;
    for (joint, coordinates) in [
        (Joint::Revolute, vec![Angle]),
        (Joint::Prismatic, vec![Z]),
        (Joint::Cylindrical, vec![Angle, Z]),
        (Joint::Planar, vec![X, Y, Angle]),
        (Joint::Universal, vec![Angle, Bend]),
        // A screw's slide goes with its turn: one is all it takes.
        (Joint::Screw { pitch: 0.4 }, vec![Angle]),
    ] {
        let (system, index) = on_joint(joint);
        let offers = offered(&system);
        assert_eq!(driven(&offers, index), coordinates, "{joint:?}: {offers:?}");
        assert_eq!(offers.len(), coordinates.len(), "{joint:?}: {offers:?}");
    }
}

#[test]
fn a_ball_joint_is_defined_by_distances_to_what_is_held() {
    let (system, _) = on_joint(Joint::Ball);
    let offers = offered(&system);
    assert_eq!(offers.len(), 3, "{offers:?}");
    for c in &offers {
        assert!(
            matches!(
                c.kind,
                ConstraintKind::Distance {
                    body1: 1,
                    body2: 0,
                    ..
                }
            ),
            "{c:?}"
        );
    }
}

#[test]
fn a_free_body_is_held_and_what_hangs_on_it_driven() {
    // A body on its own: held where it is, turned as it is.
    let system = ConstraintSystem::with_components(1);
    let offers = offered(&system);
    assert!(
        matches!(
            offers[..],
            [Constraint {
                kind: ConstraintKind::Fixed {
                    body: 0,
                    orientation: Some(_),
                    ..
                }
            }]
        ),
        "{offers:?}"
    );
    // Two hinged together and held by nothing: the hinge driven, the first
    // held.
    let mut system = ConstraintSystem::with_components(2);
    let at = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    let hinge = system.add_constraint(Constraint::joint(0, at, 1, at, Joint::Revolute));
    let offers = offered(&system);
    assert_eq!(offers.len(), 2, "{offers:?}");
    assert_eq!(driven(&offers, hinge), [Coordinate::Angle]);
    assert!(matches!(
        offers[1].kind,
        ConstraintKind::Fixed {
            body: 0,
            orientation: Some(_),
            ..
        }
    ));
}

#[test]
fn a_linkage_is_defined_by_one_drive() {
    // A crank and rocker: four hinges about z, one freedom. The first
    // hinge's turn defines it; the others' would repeat it.
    let mut system = ConstraintSystem::with_components(4);
    system.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let frame = |x: f64| Frame::new(DVec3::new(x, 0.0, 0.0), DQuat::IDENTITY);
    let shaft = system.add_constraint(Constraint::joint(
        0,
        frame(0.0),
        1,
        frame(0.0),
        Joint::Revolute,
    ));
    system.add_constraint(Constraint::joint(
        1,
        frame(1.0),
        2,
        frame(0.0),
        Joint::Revolute,
    ));
    system.add_constraint(Constraint::joint(
        2,
        frame(3.5),
        3,
        frame(3.0),
        Joint::Revolute,
    ));
    system.add_constraint(Constraint::joint(
        0,
        frame(4.0),
        3,
        frame(0.0),
        Joint::Revolute,
    ));
    let offers = offered(&system);
    assert_eq!(offers.len(), 1, "{offers:?}");
    assert_eq!(driven(&offers, shaft), [Coordinate::Angle]);
}

#[test]
fn a_defined_assembly_has_nothing_to_offer() {
    let (mut system, index) = on_joint(Joint::Revolute);
    system.add_constraint(Constraint::drive(index, Coordinate::Angle, 0.7));
    assert!(offered(&system).is_empty());
}
