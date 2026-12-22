//! The 3D sketch's distances between entities, mirror images in a plane, cones
//! and tori (P7.1): how many freedoms each takes, that it is solved to, and what
//! it measures.

use gcs::space3d::constraint::SpaceConstraint;
use gcs::space3d::entity::SpacePointRef::{LineEnd, LineStart, Point};
use gcs::space3d::SpaceSketch;
use gcs::{EntityStatus, Measure, Motion3};
use glam::DVec3;

fn at(sk: &SpaceSketch, id: usize) -> DVec3 {
    let (x, y, z) = sk.point_coords(id).unwrap();
    DVec3::new(x, y, z)
}

fn solved(sk: &mut SpaceSketch) {
    let r = sk.solve();
    assert!(r.converged, "{r:?}");
    let d = sk.diagnose();
    assert!(d.conflicting.is_empty(), "{d:?}");
}

/// Each dimension takes one freedom, is met, and measures what it was given; the
/// signed ones measure with their sign.
#[test]
fn distances_between_entities() {
    // A point at a distance from a line, which is held: on a cylinder round it.
    let mut sk = SpaceSketch::new();
    let line = sk.add_line(0.0, 0.0, 0.0, 0.0, 0.0, 2.0);
    sk.fix_entity(line);
    let p = sk.add_point(1.0, 0.5, 0.3);
    assert_eq!(sk.dof(), 3);
    let c = sk.add_constraint(SpaceConstraint::PointLineDistance {
        point: Point(p),
        line,
        distance: 2.5,
    });
    assert_eq!(sk.dof(), 2);
    solved(&mut sk);
    let q = at(&sk, p);
    assert!((q.truncate().length() - 2.5).abs() < 1e-9, "{q}");
    assert!((sk.measure(c).unwrap() - 2.5).abs() < 1e-9);

    // Two lines across each other, the second free.
    let mut sk = SpaceSketch::new();
    let one = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    sk.fix_entity(one);
    let two = sk.add_line(0.3, -1.0, 0.8, 0.5, 1.0, 1.1);
    for want in [1.5, -0.7, 0.0] {
        let mut sk = sk.clone();
        let c = sk.add_constraint(SpaceConstraint::LineLineDistance {
            l1: one,
            l2: two,
            distance: want,
        });
        assert_eq!(sk.dof(), 5);
        solved(&mut sk);
        assert!((sk.measure(c).unwrap() - want).abs() < 1e-9);
        // Along the line square to both.
        let (x1, y1, z1, x2, y2, z2) = sk.line_endpoints(two).unwrap();
        let (a, b) = (DVec3::new(x1, y1, z1), DVec3::new(x2, y2, z2));
        let n = DVec3::X.cross(b - a).normalize();
        assert!((a.dot(n) - want).abs() < 1e-9);
    }

    // Two parallel planes a distance apart: the second has nothing left.
    let mut sk = SpaceSketch::new();
    let base = sk.add_plane(0.0, 0.0, 1.0, 1.0);
    sk.fix_entity(base);
    let other = sk.add_plane(0.1, -0.05, 2.0, 7.0);
    sk.add_constraint(SpaceConstraint::PlaneParallel(base, other));
    let c = sk.add_constraint(SpaceConstraint::PlanePlaneDistance {
        p1: base,
        p2: other,
        distance: -2.5,
    });
    assert_eq!(sk.dof(), 0);
    solved(&mut sk);
    assert!((sk.measure(c).unwrap() + 2.5).abs() < 1e-9);
    let n = &sk.params[sk.entities[other].param_start..][..4];
    // The plane z = −1.5, whichever way its normal is stored.
    assert!((n[3] / n[2] + 1.5).abs() < 1e-9, "{n:?}");
}

/// The second point is where the first is reflected to in the plane, and takes
/// none of its freedoms.
#[test]
fn mirror_images_in_a_plane() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(1.0, 1.0, 0.0, 2.0);
    sk.fix_entity(plane);
    let (a, b) = (sk.add_point(3.0, 1.0, 2.0), sk.add_point(0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::SymmetricPlane {
        p1: Point(a),
        p2: Point(b),
        plane,
    });
    assert_eq!(sk.dof(), 3);
    sk.add_constraint(SpaceConstraint::fix_point(a, 3.0, 1.0, 2.0));
    solved(&mut sk);
    // x + y = 2 mirrors (3, 1) to (1, −1).
    assert!((at(&sk, b) - DVec3::new(1.0, -1.0, 2.0)).length() < 1e-9);
    assert_eq!(sk.dof(), 0);
}

/// A cone has six freedoms and a torus seven; points on them are where the
/// shapes say, and a cone takes the half its axis points into.
#[test]
fn cones_and_tori() {
    let mut sk = SpaceSketch::new();
    let cone = sk.add_cone([0.0, 0.0, 1.0], [0.0, 0.0, 3.0], 0.5);
    assert_eq!(sk.dof(), 6);
    sk.fix_entity(cone);
    let points: Vec<usize> = [(1.0, 0.0, 2.0), (-0.5, 0.7, 3.0), (0.2, -0.3, 1.8)]
        .iter()
        .map(|&(x, y, z)| sk.add_point(x, y, z))
        .collect();
    for &p in &points {
        sk.add_constraint(SpaceConstraint::PointOnCone {
            point: Point(p),
            cone,
        });
    }
    // Behind the apex, the apex is all there is of the cone.
    let behind = sk.add_point(0.3, -0.2, 0.4);
    sk.add_constraint(SpaceConstraint::PointOnCone {
        point: Point(behind),
        cone,
    });
    assert_eq!(sk.dof(), 8);
    solved(&mut sk);
    for &p in &points {
        let w = at(&sk, p) - DVec3::Z;
        assert!(w.z > 0.0, "on the other half: {w}");
        assert!((w.truncate().length().atan2(w.z) - 0.5).abs() < 1e-9, "{w}");
    }
    assert!(
        (at(&sk, behind) - DVec3::Z).length() < 1e-6,
        "{}",
        at(&sk, behind)
    );

    let mut sk = SpaceSketch::new();
    let torus = sk.add_torus([1.0, 2.0, 0.0], [0.0, 1.0, 0.0], 3.0, 0.5);
    assert_eq!(sk.dof(), 7);
    let p = sk.add_point(4.2, 2.3, 0.4);
    sk.add_constraint(SpaceConstraint::PointOnTorus {
        point: Point(p),
        torus,
    });
    let held = [
        SpaceConstraint::Fixed {
            point: gcs::space3d::entity::SpacePointRef::Point(p),
            x: 4.2,
            y: 2.3,
            z: 0.4,
        },
        SpaceConstraint::TorusMajorRadius { torus, radius: 3.0 },
    ];
    for c in held {
        sk.add_constraint(c);
    }
    solved(&mut sk);
    let t = &sk.params[sk.entities[torus].param_start..][..8];
    let (centre, axis) = (
        DVec3::new(t[0], t[1], t[2]),
        DVec3::new(t[3], t[4], t[5]).normalize(),
    );
    let w = at(&sk, p) - centre;
    let along = w.dot(axis);
    let across = (w - axis * along).length();
    assert!(((across - t[6]).hypot(along) - t[7]).abs() < 1e-9);
    assert!((t[6] - 3.0).abs() < 1e-9);
}

/// The dimensions of the shapes are driven like any other, and are offered where
/// they are missing.
#[test]
fn the_shapes_are_dimensioned() {
    let mut sk = SpaceSketch::new();
    let cone = sk.add_cone([0.0; 3], [0.0, 0.0, 1.0], 0.4);
    let torus = sk.add_torus([5.0, 0.0, 0.0], [0.0, 0.0, 2.0], 2.0, 0.6);
    let angle = sk.add_constraint(SpaceConstraint::ConeAngle { cone, angle: 0.4 });
    let minor = sk.add_constraint(SpaceConstraint::TorusMinorRadius { torus, radius: 0.6 });
    assert_eq!(sk.dof(), 6 + 7 - 2);
    sk.set_constraint_value(angle, 0.7);
    sk.set_constraint_value(minor, 0.25);
    solved(&mut sk);
    assert!((sk.params[sk.entities[cone].param_start + 6] - 0.7).abs() < 1e-12);
    assert!((sk.measure(minor).unwrap() - 0.25).abs() < 1e-12);
    let offered = sk.auto_dimensions(None);
    assert!(offered
        .iter()
        .any(|c| matches!(c, SpaceConstraint::TorusMajorRadius { .. })));
    let apex = gcs::space3d::entity::SpacePointRef::ConeApex(cone);
    assert!(offered
        .iter()
        .any(|c| matches!(c, SpaceConstraint::Fixed { point, .. } if *point == apex)));
    assert!(!offered
        .iter()
        .any(|c| matches!(c, SpaceConstraint::ConeAngle { .. })));
}

/// What a cone and a torus can still do: move and turn as a whole, and change
/// the measures they have; never the length their axis is stored at.
#[test]
fn what_the_shapes_can_still_do() {
    let mut sk = SpaceSketch::new();
    let cone = sk.add_cone([0.0; 3], [0.0, 0.0, 2.0], 0.4);
    let torus = sk.add_torus([5.0, 0.0, 0.0], [0.0, 2.0, 0.0], 2.0, 0.6);
    let freedoms = sk.freedoms();
    for (id, measures) in [
        (cone, vec![Measure::Angle]),
        (torus, vec![Measure::MajorRadius, Measure::MinorRadius]),
    ] {
        let of = freedoms[id].as_ref().unwrap();
        assert_eq!(of.motions.len(), 3 + 2 + measures.len(), "{of:?}");
        for m in measures {
            assert!(of.motions.contains(&Motion3::Resize { what: m }), "{of:?}");
        }
    }
    sk.fix_entity(cone);
    let status = sk.status();
    assert_eq!(status.entities[cone], Some(EntityStatus::WellDefined));
    assert_eq!(status.entities[torus], Some(EntityStatus::UnderDefined));
}

/// A distance of a line that is the line itself is no use: a point at a distance
/// from it on it, and lines of no length, are what the solve does not end at.
#[test]
fn what_has_collapsed_is_not_a_solution() {
    let mut sk = SpaceSketch::new();
    let line = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(LineStart(line), 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::fix_point(LineEnd(line), 0.0, 0.0, 0.0));
    let p = sk.add_point(0.0, 1.0, 0.0);
    sk.add_constraint(SpaceConstraint::PointLineDistance {
        point: Point(p),
        line,
        distance: 1.0,
    });
    assert!(!sk.solve().converged);
}

/// The axis of a cylinder, a cone or a torus is turned by its angles to
/// directions (C-75): a cone held at its apex, of a given angle, is held all
/// round by the angles of its axis to two of the coordinate axes; the advice
/// for one left free offers them.
#[test]
fn the_axis_of_a_shape_is_turned_by_its_angles() {
    use gcs::space3d::entity::SpacePointRef::ConeApex;
    let want = DVec3::new(0.3, -0.5, 0.8).normalize();
    let mut sk = SpaceSketch::new();
    let cone = sk.add_cone([1.0, 2.0, 3.0], [0.4, -0.3, 1.0], 0.5);
    sk.add_constraint(SpaceConstraint::fix_point(ConeApex(cone), 1.0, 2.0, 3.0));
    sk.add_constraint(SpaceConstraint::ConeAngle { cone, angle: 0.5 });
    assert_eq!(sk.dof(), 2);
    // Free, it is offered what turns its axis, and nothing else.
    let offered = sk.auto_dimensions(None);
    assert_eq!(offered.len(), 2, "{offered:?}");
    assert!(offered
        .iter()
        .all(|c| matches!(c, SpaceConstraint::AxisAngle { shape, .. } if *shape == cone)));
    for (axis, d) in [(DVec3::X, want.x), (DVec3::Y, want.y)] {
        sk.add_constraint(SpaceConstraint::AxisAngle {
            shape: cone,
            dx: axis.x,
            dy: axis.y,
            dz: axis.z,
            angle_rad: d.acos(),
        });
    }
    assert_eq!(sk.dof(), 0);
    solved(&mut sk);
    let p = &sk.params[sk.entities[cone].param_start..][..7];
    let axis = DVec3::new(p[3], p[4], p[5]).normalize();
    // (The angles to x and y leave the axis its mirror in the xy plane; it
    // keeps the side it was drawn on.)
    assert!((axis - want).length() < 1e-9, "{axis}");
    let z = SpaceConstraint::AxisAngle {
        shape: cone,
        dx: 0.0,
        dy: 0.0,
        dz: 2.0,
        angle_rad: 0.0,
    };
    assert!((z.measure(&sk.params, &sk.entities).unwrap() - want.z.acos()).abs() < 1e-12);
    // A line is no shape with an axis.
    let line = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    let wrong = SpaceConstraint::AxisAngle {
        shape: line,
        dx: 1.0,
        dy: 0.0,
        dz: 0.0,
        angle_rad: 0.0,
    };
    assert!(sk.try_add_constraint(wrong).is_err());
}

/// A control point of a spline is a point like any other (C-75): held,
/// measured, offered to define a spline left free, and refused past the last.
#[test]
fn a_control_point_of_a_spline_is_a_point() {
    use gcs::space3d::entity::SpacePointRef::Control;
    let mut sk = SpaceSketch::new();
    let spline = sk.add_spline(&[
        (0.0, 0.0, 0.0),
        (1.0, 2.0, 0.0),
        (3.0, -1.0, 1.0),
        (4.0, 1.0, 0.0),
    ]);
    let second = Control { spline, index: 1 };
    assert_eq!(sk.point_position(second), Some((1.0, 2.0, 0.0)));
    assert_eq!(sk.point_position(Control { spline, index: 4 }), None);
    sk.add_constraint(SpaceConstraint::fix_point(second, 1.5, 2.5, 0.5));
    solved(&mut sk);
    assert_eq!(sk.point_position(second), Some((1.5, 2.5, 0.5)));
    // The rest of it, offered as distances of its control points.
    let offered = sk.auto_dimensions(None);
    assert_eq!(offered.len(), 9, "{offered:?}");
    for c in offered {
        sk.add_constraint(c);
    }
    assert_eq!(sk.dof(), 0);
    let past = SpaceConstraint::fix_point(Control { spline, index: 4 }, 0.0, 0.0, 0.0);
    let errors = sk.try_add_constraint(past).unwrap_err();
    assert!(
        errors.iter().any(|e| matches!(
            e,
            gcs::SketchError::ControlPointOutOfRange {
                index: 4,
                count: 4,
                ..
            }
        )),
        "{errors:?}"
    );
}
