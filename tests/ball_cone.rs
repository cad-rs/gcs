//! Limits of joints as an assembly moves (C-20): a ball joint kept in a
//! cone (`Coordinate::Tilt`), solved, driven and dragged; a hinge dragged and
//! driven past its limit stops at it.

use gcs::rigid3d::{
    diagnose_assembly, Constraint, ConstraintKind, ConstraintSolver, ConstraintSystem, Coordinate,
    Cursor, Frame, Grip, Joint, Motion,
};
use glam::{DQuat, DVec3};

/// A base held at the origin and an arm on a joint `joint` there, both
/// frames the bodies' own: the system and the index of the joint.
fn on_a_joint(joint: Joint) -> (ConstraintSystem, usize) {
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let frame = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    let at = system.add_constraint(Constraint::joint(0, frame, 1, frame, joint));
    (system, at)
}

fn limit(joint: usize, coordinate: Coordinate, min: f64, max: f64) -> Constraint {
    Constraint::new(ConstraintKind::Limit {
        joint,
        coordinate,
        min,
        max,
    })
}

/// How far the arm's Z axis is tilted from the base's.
fn tilt(rotation: DQuat) -> f64 {
    (rotation * DVec3::Z).angle_between(DVec3::Z)
}

#[test]
fn a_ball_joint_is_kept_in_a_cone() {
    let (mut system, ball) = on_a_joint(Joint::Ball);
    let cone = system.add_constraint(limit(ball, Coordinate::Tilt, 0.0, 0.4));
    // Inside it takes no freedom away: the arm turns every way.
    let poses = (
        vec![DVec3::ZERO; 2],
        vec![DQuat::IDENTITY, DQuat::from_rotation_x(0.2)],
    );
    assert_eq!(diagnose_assembly(&system, &poses.0, &poses.1).dof, 3);
    // Put a turn of 1 about X off, a solve brings it back to the cone.
    let solver = ConstraintSolver::new();
    let start = vec![
        DQuat::IDENTITY,
        DQuat::from_rotation_x(1.0) * DQuat::from_rotation_z(0.3),
    ];
    let solved = solver.solve_from(&system, vec![DVec3::ZERO; 2], start);
    assert!(solved.converged, "{:?}", solved.status);
    assert!(
        (tilt(solved.rotations[1]) - 0.4).abs() < 1e-9,
        "{}",
        tilt(solved.rotations[1])
    );
    assert!(
        (system
            .measure(cone, &solved.positions, &solved.rotations)
            .unwrap()
            - 0.4)
            .abs()
            < 1e-9
    );

    // Dragged by the end of its Z axis round and out: it follows inside the
    // cone, and stops at its edge.
    let mut motion = Motion::new(&system, vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
    let tip = Grip {
        body: 1,
        point: DVec3::Z * 2.0,
    };
    for k in 1..=30 {
        let out = 0.9 * f64::from(k) / 30.0;
        let toward = DQuat::from_rotation_z(0.2 * f64::from(k)) * DQuat::from_rotation_x(out);
        let frame = motion.drag_to(&[(tip, Cursor::At(toward * DVec3::Z * 2.0))]);
        let (_, turned) = motion.poses();
        assert!(tilt(turned[1]) <= 0.4 + 1e-7, "{k}: {}", tilt(turned[1]));
        assert_eq!(frame.reached, out <= 0.4 + 1e-9, "{k}: {frame:?}");
    }
    let (_, turned) = motion.poses();
    assert!((tilt(turned[1]) - 0.4).abs() < 1e-7);
}

#[test]
fn a_ball_joint_is_driven_to_a_tilt() {
    let (mut system, ball) = on_a_joint(Joint::Ball);
    let drive = system.add_constraint(Constraint::drive(ball, Coordinate::Tilt, 0.3));
    let start = vec![DQuat::IDENTITY, DQuat::from_rotation_y(0.1)];
    let solved = ConstraintSolver::new().solve_from(&system, vec![DVec3::ZERO; 2], start);
    assert!(solved.converged);
    assert!((tilt(solved.rotations[1]) - 0.3).abs() < 1e-9);
    // One of its three freedoms taken.
    let d = diagnose_assembly(&system, &solved.positions, &solved.rotations);
    assert_eq!(d.dof, 2);
    // Taken on by a motion, the cone opens.
    let mut motion = Motion::new(&system, solved.positions, solved.rotations);
    let frame = motion.drive_to(&[(drive, 0.8)]);
    assert!(frame.reached, "{frame:?}");
    assert!((tilt(motion.poses().1[1]) - 0.8).abs() < 1e-7);
    // A tilt is of a ball joint only.
    let (mut hinged, hinge) = on_a_joint(Joint::Revolute);
    let wrong = Constraint::drive(hinge, Coordinate::Tilt, 0.3);
    assert!(hinged.check_constraint(&wrong).is_err());
    hinged.add_constraint(limit(hinge, Coordinate::Angle, -1.0, 1.0));
}

#[test]
fn a_hinge_dragged_or_driven_past_its_limit_stops_at_it() {
    let (mut system, hinge) = on_a_joint(Joint::Revolute);
    system.add_constraint(limit(hinge, Coordinate::Angle, -0.5, 0.5));
    let angle = |turned: &[DQuat]| {
        let x = turned[1] * DVec3::X;
        x.y.atan2(x.x)
    };
    let mut motion = Motion::new(&system, vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
    let tip = Grip {
        body: 1,
        point: DVec3::X * 2.0,
    };
    for k in 1..=20 {
        let a = 1.2 * f64::from(k) / 20.0;
        let at = DVec3::new(2.0 * a.cos(), 2.0 * a.sin(), 0.0);
        let frame = motion.drag_to(&[(tip, Cursor::At(at))]);
        let is = angle(&motion.poses().1);
        assert!(is <= 0.5 + 1e-9, "{k}: {is}");
        assert_eq!(frame.reached, a <= 0.5, "{k}: {frame:?}");
    }
    assert!((angle(&motion.poses().1) - 0.5).abs() < 1e-9);
    // Driven past it, the same.
    let drive = system.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 0.0));
    let mut motion = Motion::new(&system, vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
    let frame = motion.drive_to(&[(drive, 1.0)]);
    assert!(!frame.reached);
    assert!((frame.values[0] - 0.5).abs() < 1e-6, "{frame:?}");
    assert!((angle(&motion.poses().1) - 0.5).abs() < 1e-6);
}
