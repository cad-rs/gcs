//! Surfaces of a 3D sketch (C-21): a Bézier surface patch
//! (`SpaceEntityKind::Surface`) a point is put on, and the signed distance of
//! a point from a plane, a sphere, a cylinder, a cone, a torus or a patch
//! (`PointSurfaceDistance`); their derivatives against finite differences.

use gcs::space3d::{SpaceConstraint, SpaceEntityKind, SpacePointRef, SpaceSketch};
use glam::DVec3;

/// A 3 by 3 patch over the square from (0, 0) to (4, 4), its middle control
/// point raised: a dome. Held where it is.
fn dome(sk: &mut SpaceSketch) -> usize {
    let mut points = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            let z = if (i, j) == (1, 1) { 4.0 } else { 0.0 };
            points.push((2.0 * i as f64, 2.0 * j as f64, z));
        }
    }
    let patch = sk.add_surface(3, 3, &points);
    sk.fix_entity(patch);
    patch
}

/// The dome's height over `(x, y)`: its control net is even, so `u = x / 4`,
/// `v = y / 4`, and the middle control point's share is `4 u(1−u) · 4
/// v(1−v)` of 4.
fn dome_height(x: f64, y: f64) -> f64 {
    let (u, v) = (x / 4.0, y / 4.0);
    4.0 * (2.0 * u * (1.0 - u)) * (2.0 * v * (1.0 - v))
}

#[test]
fn a_point_is_put_on_a_patch() {
    let mut sk = SpaceSketch::new();
    let patch = dome(&mut sk);
    let p = sk.add_point(1.3, 2.9, 3.0);
    let on = sk.add_constraint(SpaceConstraint::PointOnSurface {
        point: SpacePointRef::Point(p),
        surface: patch,
    });
    // Held over (1.3, 2.9), from a held origin: only its height is left.
    let origin = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(origin);
    for (axis, value) in [(DVec3::X, 1.3), (DVec3::Y, 2.9)] {
        sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
            p1: SpacePointRef::Point(p),
            p2: SpacePointRef::Point(origin),
            dx: axis.x,
            dy: axis.y,
            dz: axis.z,
            distance: value,
        });
    }
    assert_eq!(sk.entities[origin].kind, SpaceEntityKind::SpacePoint);
    assert!(sk.solve().converged);
    let z = sk.point_position(SpacePointRef::Point(p)).unwrap().2;
    assert!(
        (z - dome_height(1.3, 2.9)).abs() < 1e-9,
        "{z} against {}",
        dome_height(1.3, 2.9)
    );
    assert_eq!(sk.dof(), 0);
    let _ = on;
    // Its control points are points: the middle one is where it was put.
    let middle = SpacePointRef::Control {
        spline: patch,
        index: 4,
    };
    assert_eq!(sk.point_position(middle), Some((2.0, 2.0, 4.0)));
    // Read back as a document, it is the same patch.
    #[cfg(feature = "serde")]
    {
        let doc = gcs::interchange::Model::Space {
            sketch: Box::new(sk.clone()),
        };
        let read = gcs::interchange::Model::from_json(&doc.to_json().unwrap()).unwrap();
        let gcs::interchange::Model::Space { sketch } = read else {
            panic!()
        };
        assert_eq!(sketch.entities[patch].rows, 3);
        assert_eq!(sketch.params, sk.params);
    }
}

/// A point held on the line through `from` along `along`, `distance` from
/// `surface` (the one entity it is told of): solved, it measures that, and
/// with the opposite sign it goes over to the other side.
fn at_a_distance(mut sk: SpaceSketch, surface: usize, from: DVec3, along: DVec3, distance: f64) {
    let p = sk.add_point(from.x, from.y, from.z);
    let line = sk.add_line(
        from.x,
        from.y,
        from.z,
        from.x + along.x,
        from.y + along.y,
        from.z + along.z,
    );
    sk.fix_entity(line);
    sk.add_constraint(SpaceConstraint::PointOnLine {
        point: SpacePointRef::Point(p),
        line,
    });
    let c = sk.add_constraint(SpaceConstraint::PointSurfaceDistance {
        point: SpacePointRef::Point(p),
        surface,
        distance,
    });
    assert!(sk.solve().converged, "{:?}", sk.entities[surface].kind);
    let measured = sk.measure(c).unwrap();
    assert!(
        (measured - distance).abs() < 1e-9,
        "{:?}: {measured}",
        sk.entities[surface].kind
    );
    assert!(sk.set_constraint_value(c, -distance));
    assert!(
        sk.solve().converged,
        "{:?} the other way",
        sk.entities[surface].kind
    );
    assert!((sk.measure(c).unwrap() + distance).abs() < 1e-9);
}

#[test]
fn a_point_is_at_a_distance_from_every_kind_of_surface() {
    // Each held; the point on a line that crosses it, starting near.
    let held = |f: &dyn Fn(&mut SpaceSketch) -> usize| {
        let mut sk = SpaceSketch::new();
        let s = f(&mut sk);
        sk.fix_entity(s);
        (sk, s)
    };
    let (sk, plane) = held(&|sk| sk.add_plane(0.0, 0.0, 1.0, 1.0));
    at_a_distance(sk, plane, DVec3::new(0.3, 0.2, 1.4), DVec3::Z, 0.7);
    let (sk, sphere) = held(&|sk| sk.add_sphere(0.0, 0.0, 0.0, 2.0));
    at_a_distance(
        sk,
        sphere,
        DVec3::new(1.0, 1.0, 1.0),
        DVec3::new(1.0, 1.0, 1.0),
        0.5,
    );
    let (sk, cylinder) = held(&|sk| sk.add_cylinder(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.5));
    at_a_distance(sk, cylinder, DVec3::new(2.0, 0.0, 0.3), DVec3::X, 0.4);
    let (sk, cone) = held(&|sk| sk.add_cone([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.5));
    at_a_distance(sk, cone, DVec3::new(2.0, 0.0, 3.0), DVec3::X, 0.3);
    let (sk, torus) = held(&|sk| sk.add_torus([0.0; 3], [0.0, 0.0, 1.0], 3.0, 1.0));
    at_a_distance(sk, torus, DVec3::new(4.5, 0.0, 0.2), DVec3::X, 0.25);
    let mut sk = SpaceSketch::new();
    let patch = dome(&mut sk);
    at_a_distance(sk, patch, DVec3::new(1.5, 2.5, 3.0), DVec3::Z, 0.6);
}

/// The derivatives of both constraints by finite differences, at a point
/// off a patch whose control points are free, and off each other surface.
#[test]
fn derivatives_are_the_differences() {
    let mut sk = SpaceSketch::new();
    let patch = dome(&mut sk);
    sk.unfix_entity(patch);
    let sphere = sk.add_sphere(0.5, -0.3, 0.2, 2.0);
    let torus = sk.add_torus([0.1, 0.2, 0.0], [0.2, 0.1, 1.0], 3.0, 1.0);
    let p = sk.add_point(1.3, 2.9, 3.4);
    let point = SpacePointRef::Point(p);
    let cases = [
        SpaceConstraint::PointOnSurface {
            point,
            surface: patch,
        },
        SpaceConstraint::PointSurfaceDistance {
            point,
            surface: patch,
            distance: 0.3,
        },
        SpaceConstraint::PointSurfaceDistance {
            point,
            surface: sphere,
            distance: 0.3,
        },
        SpaceConstraint::PointSurfaceDistance {
            point,
            surface: torus,
            distance: 0.3,
        },
    ];
    for c in &cases {
        let mut rows = vec![Vec::new()];
        c.jacobian(&sk.params, &sk.entities, &mut rows);
        let mut dense = vec![0.0; sk.params.len()];
        for &(k, v) in &rows[0] {
            dense[k] += v;
        }
        for k in 0..sk.params.len() {
            let h = 1e-6;
            let (mut up, mut down) = (sk.params.clone(), sk.params.clone());
            up[k] += h;
            down[k] -= h;
            let (mut a, mut b) = ([0.0], [0.0]);
            c.residuals(&up, &sk.entities, &mut a);
            c.residuals(&down, &sk.entities, &mut b);
            let fd = (a[0] - b[0]) / (2.0 * h);
            assert!(
                (fd - dense[k]).abs() < 1e-5,
                "{c:?}, parameter {k}: {} against {fd}",
                dense[k]
            );
        }
    }
}

#[test]
fn what_is_no_patch_is_refused() {
    let mut sk = SpaceSketch::new();
    let line = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    let p = sk.add_point(0.0, 0.0, 1.0);
    let on_a_line = SpaceConstraint::PointOnSurface {
        point: SpacePointRef::Point(p),
        surface: line,
    };
    assert!(sk.check_constraint(&on_a_line).is_err());
    let from_a_line = SpaceConstraint::PointSurfaceDistance {
        point: SpacePointRef::Point(p),
        surface: line,
        distance: 1.0,
    };
    assert!(sk.check_constraint(&from_a_line).is_err());
    let patch = dome(&mut sk);
    let past = SpacePointRef::Control {
        spline: patch,
        index: 9,
    };
    assert!(sk
        .check_constraint(&SpaceConstraint::Fixed {
            point: past,
            x: 0.0,
            y: 0.0,
            z: 0.0
        })
        .is_err());
    // A document of a patch whose rows do not divide its control points is
    // no model to solve.
    #[cfg(feature = "serde")]
    {
        let doc = gcs::interchange::Model::Space {
            sketch: Box::new(sk.clone()),
        };
        let text = doc.to_json().unwrap().replace("\"rows\": 3", "\"rows\": 4");
        assert!(gcs::interchange::Model::from_json(&text).is_err());
    }
}
