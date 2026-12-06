//! A mate contributes as many equations as it removes freedoms.
//!
//! `Parallel` removes two and `Concentric` four. Written with more rows than
//! that, a mate carries a dependency among its own rows, and the diagnosis
//! reports a perfectly sound mate as redundant.

use gcs::rigid3d::{
    assembly_mobility, diagnose_assembly, AssemblyDiagnosis, Constraint, ConstraintSolver,
    ConstraintSystem, PoseSolveOptions,
};
use glam::{DQuat, DVec3};

/// Solve tightly, then diagnose at the solved pose.
fn solve_and_diagnose(system: &ConstraintSystem) -> AssemblyDiagnosis {
    let solver = ConstraintSolver::with_options(PoseSolveOptions {
        tolerance: 1.0e-12,
        ..PoseSolveOptions::default()
    });
    let solved = solver.solve(system);
    assert!(solved.converged, "error {:.3e}", solved.residual);
    diagnose_assembly(system, &solved.positions, &solved.rotations)
}

fn grounded_pair() -> ConstraintSystem {
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Constraint::fixed_with_orientation(
        0,
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    system
}

#[test]
fn a_lone_parallel_mate_is_not_redundant() {
    for local in [
        DVec3::new(0.3, 0.1, 1.0),
        DVec3::new(1.0, -0.4, 0.2),
        DVec3::new(-0.2, 1.0, 0.5),
    ] {
        let mut system = grounded_pair();
        system.add_constraint(Constraint::parallel(1, 0, DVec3::Z, 1, local));
        let d = solve_and_diagnose(&system);
        assert_eq!(d.redundant, Vec::<usize>::new(), "{local}");
        assert_eq!(d.partially_redundant, Vec::<usize>::new(), "{local}");
        assert_eq!(d.conflicting, Vec::<usize>::new(), "{local}");
        assert!(d.dependency_groups.is_empty(), "{local}");
        // Two bodies, the first pinned in full, two freedoms taken.
        assert_eq!(d.rank, 6 + 2);
        assert_eq!(d.dof, 4);
    }
}

#[test]
fn a_lone_concentric_mate_is_not_redundant() {
    for (point, axis) in [
        (DVec3::new(0.5, -0.2, 0.1), DVec3::new(0.2, 0.3, 1.0)),
        (DVec3::new(-1.0, 0.4, 2.0), DVec3::new(1.0, 0.1, -0.3)),
    ] {
        let mut system = grounded_pair();
        system.add_constraint(Constraint::concentric(
            1,
            0,
            DVec3::new(1.0, 2.0, 0.0),
            DVec3::Z,
            1,
            point,
            axis.normalize(),
        ));
        let d = solve_and_diagnose(&system);
        assert_eq!(d.redundant, Vec::<usize>::new(), "{axis}");
        assert_eq!(d.partially_redundant, Vec::<usize>::new(), "{axis}");
        assert_eq!(d.conflicting, Vec::<usize>::new(), "{axis}");
        assert!(d.dependency_groups.is_empty(), "{axis}");
        // Sliding along the axis and spinning about it remain.
        assert_eq!(d.rank, 6 + 4);
        assert_eq!(d.dof, 2);
    }
}

/// Two parallel mates on the same pair of directions are redundant with
/// each other, and that is still reported.
#[test]
fn a_repeated_parallel_mate_is_redundant() {
    let mut system = grounded_pair();
    let local = DVec3::new(0.3, 0.1, 1.0);
    system.add_constraint(Constraint::parallel(1, 0, DVec3::Z, 1, local));
    system.add_constraint(Constraint::parallel(2, 0, DVec3::Z, 1, local));
    let d = solve_and_diagnose(&system);
    assert_eq!(d.conflicting, Vec::<usize>::new());
    assert_eq!(d.rank, 6 + 2);
    assert_eq!(d.dof, 4);
    assert!(
        d.redundant == vec![1] || d.redundant == vec![2],
        "one of the pair: {:?}",
        d.redundant
    );
    assert_eq!(d.dependency_groups, vec![vec![1, 2]]);
}

/// One of every kind of mate between the ground (body 0) and a free body.
fn one_of_each() -> Vec<(&'static str, Constraint)> {
    let turn = DQuat::from_euler(glam::EulerRot::XYZ, 0.4, -0.3, 0.7);
    vec![
        ("fixed", Constraint::fixed(1, 1, DVec3::new(1.0, 2.0, 3.0))),
        (
            "fixed with orientation",
            Constraint::fixed_with_orientation(1, 1, DVec3::new(1.0, 2.0, 3.0), turn),
        ),
        (
            "coincident",
            Constraint::coincident(
                1,
                0,
                DVec3::new(1.0, 0.5, 0.0),
                1,
                DVec3::new(0.2, 0.0, 0.4),
            ),
        ),
        (
            "distance",
            Constraint::distance(
                1,
                0,
                DVec3::new(1.0, 0.5, 0.0),
                1,
                DVec3::new(0.2, 0.0, 0.4),
                2.5,
            ),
        ),
        (
            "angle",
            Constraint::angle(1, 0, DVec3::X, 1, DVec3::new(1.0, 1.0, 0.2), 1.0),
        ),
        (
            "parallel",
            Constraint::parallel(
                1,
                0,
                DVec3::new(0.2, -0.3, 1.0),
                1,
                DVec3::new(0.5, 0.1, 1.0),
            ),
        ),
        (
            "perpendicular",
            Constraint::perpendicular(1, 0, DVec3::X, 1, DVec3::new(1.0, 1.0, 0.2)),
        ),
        (
            "concentric",
            Constraint::concentric(
                1,
                0,
                DVec3::new(1.0, 2.0, 0.0),
                DVec3::new(0.2, -0.3, 1.0),
                1,
                DVec3::new(0.5, -0.2, 0.1),
                DVec3::new(0.5, 0.1, 1.0),
            ),
        ),
        (
            "point on plane",
            Constraint::point_on_plane(
                1,
                0,
                DVec3::new(0.0, 0.0, 1.5),
                DVec3::new(0.1, 0.2, 1.0),
                1,
                DVec3::new(0.3, 0.2, -0.4),
            ),
        ),
        (
            "lock",
            Constraint::lock(1, 0, 1, DVec3::new(0.5, -1.0, 2.0), turn),
        ),
    ]
}

/// Alone, every kind of mate has exactly as many independent equations as
/// it removes freedoms: nothing in it is redundant, and the freedoms left
/// over are six minus what it takes.
#[test]
fn every_mate_alone_takes_exactly_its_freedoms() {
    let mates = one_of_each();
    assert_eq!(mates.len(), 10, "one per kind, `Fixed` in both forms");
    for (name, mate) in mates {
        let mut system = grounded_pair();
        system.add_constraint(mate);
        let d = solve_and_diagnose(&system);
        let removed = mate.dof_removed();
        assert_eq!(d.rank, 6 + removed, "{name}: rank");
        assert_eq!(d.dof, 6 - removed as i64, "{name}: freedoms left");
        assert_eq!(d.redundant, Vec::<usize>::new(), "{name}");
        assert_eq!(d.partially_redundant, Vec::<usize>::new(), "{name}");
        assert_eq!(d.conflicting, Vec::<usize>::new(), "{name}");
        assert!(d.dependency_groups.is_empty(), "{name}: {d:?}");
    }
}

/// `assembly_mobility` names the coordinates of each body that some
/// remaining motion changes.
#[test]
fn mobility_names_the_coordinates_that_can_move() {
    const STILL: [bool; 6] = [false; 6];
    let solver = ConstraintSolver::with_options(PoseSolveOptions {
        tolerance: 1.0e-12,
        ..PoseSolveOptions::default()
    });

    // Body 1 is a hinge about the ground's Z axis, which runs through its
    // own origin along its own z: turning it moves nothing else. Body 2
    // keeps its orientation and slides along X. Body 3 has no mate.
    let mut system = ConstraintSystem::with_components(4);
    system.add_constraint(Constraint::fixed_with_orientation(
        0,
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    system.add_constraint(Constraint::concentric(
        1,
        0,
        DVec3::ZERO,
        DVec3::Z,
        1,
        DVec3::ZERO,
        DVec3::Z,
    ));
    system.add_constraint(Constraint::point_on_plane(
        2,
        0,
        DVec3::ZERO,
        DVec3::Z,
        1,
        DVec3::ZERO,
    ));
    system.add_constraint(Constraint::parallel(3, 0, DVec3::Z, 2, DVec3::Z));
    system.add_constraint(Constraint::parallel(4, 0, DVec3::X, 2, DVec3::X));
    system.add_constraint(Constraint::point_on_plane(
        5,
        0,
        DVec3::ZERO,
        DVec3::Y,
        2,
        DVec3::ZERO,
    ));
    system.add_constraint(Constraint::point_on_plane(
        6,
        0,
        DVec3::ZERO,
        DVec3::Z,
        2,
        DVec3::ZERO,
    ));

    let solved = solver.solve(&system);
    assert!(solved.converged, "error {:.3e}", solved.residual);
    let movable = assembly_mobility(&system, &solved.positions, &solved.rotations);
    assert_eq!(movable.len(), 4);
    assert_eq!(movable[0], STILL, "the ground");
    assert_eq!(
        movable[1],
        [false, false, false, false, false, true],
        "the hinge turns about its own z"
    );
    assert_eq!(
        movable[2],
        [true, false, false, false, false, false],
        "the slider moves along X"
    );
    assert_eq!(movable[3], [true; 6], "nothing holds the loose part");

    // Seven freedoms in all: one, one and six.
    let d = diagnose_assembly(&system, &solved.positions, &solved.rotations);
    assert_eq!(d.dof, 1 + 1 + 6);
}

/// A mate between two features of one body holds or does not, however the
/// body moves: it takes none of its freedoms.
#[test]
fn a_mate_of_a_body_to_itself_takes_no_freedom() {
    let (p, q) = (DVec3::new(0.4, -0.3, 0.2), DVec3::new(0.4, 0.5, 0.2));
    let mates = [
        ("coincident", Constraint::coincident(1, 0, p, 0, p)),
        ("distance", Constraint::distance(1, 0, p, 0, q, 0.8)),
        (
            "angle",
            Constraint::angle(1, 0, DVec3::X, 0, DVec3::Y, std::f64::consts::FRAC_PI_2),
        ),
        (
            "perpendicular",
            Constraint::perpendicular(1, 0, DVec3::X, 0, DVec3::Y),
        ),
        (
            "parallel",
            Constraint::parallel(1, 0, DVec3::X, 0, DVec3::X),
        ),
        (
            "concentric",
            Constraint::concentric(1, 0, p, DVec3::Y, 0, q, DVec3::Y),
        ),
        (
            "point on plane",
            Constraint::point_on_plane(1, 0, p, DVec3::Z, 0, q),
        ),
        (
            "lock",
            Constraint::lock(1, 0, 0, DVec3::ZERO, DQuat::IDENTITY),
        ),
    ];
    for (name, mate) in mates {
        let mut system = ConstraintSystem::with_components(1);
        system.add_constraint(mate);
        let rotation = DQuat::from_rotation_x(0.6) * DQuat::from_rotation_z(-1.1);
        let d = diagnose_assembly(&system, &[DVec3::new(1.0, 2.0, 3.0)], &[rotation]);
        assert_eq!((d.rank, d.dof), (0, 6), "{name}: {d:?}");
        assert_eq!(d.conflicting, Vec::<usize>::new(), "{name}");
    }
}

/// Two pins of a body at one place say the same thing twice; at two places
/// they cannot both hold.
#[test]
fn two_pins_of_a_body_are_redundant_where_they_agree_and_conflict_where_not() {
    let at = DVec3::new(1.0, 2.0, 3.0);
    let pinned = |second: DVec3| {
        let mut system = ConstraintSystem::with_components(1);
        system.add_constraint(Constraint::fixed(0, 0, at));
        system.add_constraint(Constraint::fixed(1, 0, second));
        diagnose_assembly(&system, &[at], &[DQuat::IDENTITY])
    };
    let d = pinned(at);
    assert_eq!((d.rank, d.dof), (3, 3), "however many times it is pinned");
    assert_eq!(d.redundant.len(), 1, "{d:?}");
    assert_eq!(d.dependency_groups, vec![vec![0, 1]]);
    assert_eq!(d.conflicting, Vec::<usize>::new());
    let d = pinned(at + DVec3::X);
    assert_eq!(d.conflicting.len(), 1, "{d:?}");
}

/// A closed loop of mates is an ordinary assembly: the mate that closes it
/// adds nothing, and that is all there is to say of it.
#[test]
fn a_closed_loop_of_mates_is_a_redundancy_at_most() {
    let mut system = ConstraintSystem::with_components(3);
    system.add_constraint(Constraint::fixed_with_orientation(
        0,
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    system.add_constraint(Constraint::lock(1, 0, 1, DVec3::X, DQuat::IDENTITY));
    system.add_constraint(Constraint::lock(2, 1, 2, DVec3::X, DQuat::IDENTITY));
    system.add_constraint(Constraint::distance(3, 2, DVec3::ZERO, 0, DVec3::ZERO, 2.0));
    let d = solve_and_diagnose(&system);
    assert_eq!((d.rank, d.dof), (18, 0));
    assert_eq!(d.conflicting, Vec::<usize>::new());
    assert_eq!(d.redundant.len(), 1, "{d:?}");
    assert!(d.dependency_groups.iter().any(|g| g.contains(&3)), "{d:?}");
}
