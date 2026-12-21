//! A body put in larger or smaller than it is drawn (issue #7): what the
//! constraints on it draw, its faces, its frames, its curves and its grips,
//! go with it, and what is no drawing (a dimension, a gap, a drive) does not.

use gcs::rigid3d::{
    assembly_freedoms, diagnose_assembly, Constraint, ConstraintSolver, ConstraintSystem,
    Coordinate, Cursor, Face, Frame, Grip, Joint, Motion,
};
use glam::{DQuat, DVec3};

const O: DVec3 = DVec3::ZERO;

/// The ground held where it is, and a body.
fn grounded() -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(2);
    s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
    s
}

fn solved(s: &ConstraintSystem, at: DVec3, turn: DQuat) -> (Vec<DVec3>, Vec<DQuat>) {
    let r = ConstraintSolver::new().solve_from(s, vec![O, at], vec![DQuat::IDENTITY, turn]);
    assert!(r.converged, "{r:?}");
    (r.positions, r.rotations)
}

/// A shaft drawn 0.5 across, put in twice as large, lies on the floor with its
/// axis 1 above it: as one drawn 1 across does, from the same start.
#[test]
fn a_scaled_body_is_as_one_drawn_that_large() {
    let floor = Face::Plane {
        origin: O,
        normal: DVec3::Z,
    };
    let shaft = |radius: f64, origin: DVec3| Face::Cylinder {
        origin,
        axis: DVec3::X,
        radius,
    };
    let start = (DVec3::new(0.3, -0.2, 2.5), DQuat::from_rotation_y(0.3));
    let mut scaled = grounded();
    scaled.add_constraint(Constraint::tangent(
        0,
        floor,
        1,
        shaft(0.5, DVec3::new(0.0, 0.25, 0.0)),
    ));
    assert!(scaled.set_component_scale(1, 2.0));
    let mut drawn = grounded();
    drawn.add_constraint(Constraint::tangent(
        0,
        floor,
        1,
        shaft(1.0, DVec3::new(0.0, 0.5, 0.0)),
    ));
    let (a, b) = (
        solved(&scaled, start.0, start.1),
        solved(&drawn, start.0, start.1),
    );
    assert!((a.0[1] - b.0[1]).length() < 1e-9 && a.1[1].abs_diff_eq(b.1[1], 1e-9));
    // Its axis 0.5 · 2 out of its origin, and 1 from the floor.
    let axis = a.0[1] + a.1[1] * DVec3::new(0.0, 0.5, 0.0);
    assert!((axis.z.abs() - 1.0).abs() < 1e-9, "{axis}");
    // The same freedoms, and the same dimension measured.
    let (fa, fb) = (
        assembly_freedoms(&scaled, &a.0, &a.1),
        assembly_freedoms(&drawn, &b.0, &b.1),
    );
    assert_eq!(format!("{:.6?}", fa[1]), format!("{:.6?}", fb[1]));
    let dof = diagnose_assembly(&scaled, &a.0, &a.1).dof;
    assert_eq!((dof, diagnose_assembly(&drawn, &b.0, &b.1).dof), (4, 4));
    // Not as large again: as drawn.
    assert!(scaled.set_component_scale(1, 1.0));
    assert_eq!(scaled.component_scale(1), 1.0);
}

/// A hinge at (1, 0, 0) of an arm three times as large turns it about
/// (3, 0, 0) of the arm; its angle, a drive and a distance between points
/// are as they are, the points as far out as the arm is large.
#[test]
fn frames_and_points_go_with_the_body() {
    let mut s = grounded();
    let hinge = s.add_constraint(Constraint::joint(
        0,
        Frame::new(DVec3::new(3.0, 0.0, 0.0), DQuat::IDENTITY),
        1,
        Frame::new(DVec3::new(1.0, 0.0, 0.0), DQuat::IDENTITY),
        Joint::Revolute,
    ));
    let drive = s.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 0.5));
    assert!(s.set_component_scale(1, 3.0));
    let (p, q) = solved(&s, DVec3::new(0.2, 0.1, 0.0), DQuat::IDENTITY);
    // The hinge's point of the arm, 3 out from its origin, at (3, 0, 0).
    assert!((p[1] + q[1] * DVec3::new(3.0, 0.0, 0.0) - DVec3::new(3.0, 0.0, 0.0)).length() < 1e-9);
    assert!(
        (s.joint_coordinate(hinge, Coordinate::Angle, &p, &q)
            .unwrap()
            - 0.5)
            .abs()
            < 1e-9
    );
    assert!((s.measure(drive, &p, &q).unwrap() - 0.5).abs() < 1e-9);
    // A distance from the ground's origin to (1, 0, 0) of the arm: 3 out.
    let far = Constraint::distance(0, O, 1, DVec3::new(1.0, 0.0, 0.0), 1.0);
    let index = s.add_constraint(far);
    let at = p[1] + q[1] * DVec3::new(3.0, 0.0, 0.0);
    assert!((s.measure(index, &p, &q).unwrap() - at.length()).abs() < 1e-9);
}

/// A grip on a scaled body is as far out as the body is large: dragged to the
/// cursor, the point of the body there is its own scaled.
#[test]
fn a_grip_on_a_scaled_body() {
    let mut s = grounded();
    let hinge = s.add_constraint(Constraint::joint(
        0,
        Frame::new(O, DQuat::IDENTITY),
        1,
        Frame::new(O, DQuat::IDENTITY),
        Joint::Revolute,
    ));
    let _ = hinge;
    assert!(s.set_component_scale(1, 2.0));
    let mut m = Motion::new(&s, vec![O, O], vec![DQuat::IDENTITY; 2]);
    let grip = Grip {
        body: 1,
        point: DVec3::new(1.0, 0.0, 0.0),
    };
    for k in 1..=10 {
        let angle = 0.15 * f64::from(k);
        let to = DVec3::new(angle.cos(), angle.sin(), 0.0) * 2.0;
        let frame = m.drag_to(&[(grip, Cursor::At(to))]);
        assert!(frame.reached, "{k}: {frame:?}");
        let (p, q) = m.poses();
        assert!(
            (p[1] + q[1] * DVec3::new(2.0, 0.0, 0.0) - to).length() < 1e-6,
            "{k}"
        );
    }
}

/// A cam drawn on a body twice as large is twice as large: a circle of radius
/// 1 there holds a roller of radius 0.5 on another body (as drawn) 2.5 from its
/// centre.
#[test]
fn a_cam_on_a_scaled_body() {
    let mut sk = gcs::Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 1.0);
    let mut s = ConstraintSystem::with_components(3);
    s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
    let profile = s.add_profile(sk.curve(circle).unwrap());
    s.add_constraint(Constraint::cam(
        0,
        Frame::new(O, DQuat::IDENTITY),
        profile,
        1,
        O,
        0.5,
    ));
    assert!(s.set_component_scale(0, 2.0));
    let r = ConstraintSolver::new().solve_from(
        &s,
        vec![O, DVec3::new(3.1, 0.4, 0.0), O],
        vec![DQuat::IDENTITY; 3],
    );
    assert!(r.converged, "{r:?}");
    let at = r.positions[1];
    assert!((at.truncate().length() - 2.5).abs() < 1e-9, "{at}");
    // What the roller's radius is, the curve as large as its body.
    assert!((s.measure(1, &r.positions, &r.rotations).unwrap() - 0.5).abs() < 1e-9);
}

/// Scales are kept: through a compact, in a file, into a sub-assembly; one
/// that is no number above nothing, or of no body, is refused.
#[test]
fn scales_are_kept_and_checked() {
    let mut s = grounded();
    let extra = s.add_component();
    assert!(s.set_component_scale(extra, 4.0));
    assert!(!s.set_component_scale(1, 0.0));
    assert!(!s.set_component_scale(1, f64::NAN));
    assert!(!s.set_component_scale(9, 2.0));
    s.remove_component(1);
    s.compact();
    assert_eq!(s.component_scale(1), 4.0);
    #[cfg(feature = "serde")]
    {
        let text = gcs::interchange::Model::Assembly {
            system: Box::new(s.clone()),
            positions: vec![O; 2],
            rotations: vec![DQuat::IDENTITY; 2],
        }
        .to_json()
        .unwrap();
        let Ok(gcs::interchange::Model::Assembly { system, .. }) =
            gcs::interchange::Model::from_json(&text)
        else {
            panic!("an assembly")
        };
        assert_eq!(system.component_scale(1), 4.0);
        let wrong = text.replacen("4.0", "-4.0", 1);
        assert!(gcs::interchange::Model::from_json(&wrong)
            .is_err_and(|e| e.to_string().contains("-4 times as large")));
    }
    let mut whole = ConstraintSystem::with_components(1);
    let made = whole
        .add_subassembly(
            "sub",
            &s,
            &[O, O],
            &[DQuat::IDENTITY; 2],
            Frame::new(O, DQuat::IDENTITY),
            false,
        )
        .unwrap();
    let _ = made;
    assert_eq!(whole.component_scale(2), 4.0);
    assert_eq!(whole.component_scale(1), 1.0);
}
