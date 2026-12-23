//! B-spline and NURBS curves of a 3D sketch: `SpaceEntityKind::SpaceSpline`
//! with a `Spline` basis — many pieces, rational where it has weights. A
//! whole circle drawn exactly holds points at its radius, in its plane; a
//! Bézier curve written as a B-spline of one piece is the curve; a spline
//! that does not start at a control point starts where its knots say; the
//! derivatives of a curve of many rational pieces are those of its
//! residuals; a copy keeps the knots; a basis that does not fit is refused.

use gcs::space3d::{SpaceBy, SpaceConstraint, SpacePointRef, SpaceSketch};
use gcs::Spline;
use glam::DVec3;

const H: f64 = std::f64::consts::FRAC_1_SQRT_2;

/// The centre, the radius and the axes of the plane of the circle.
fn circle_frame() -> (DVec3, f64, DVec3, DVec3) {
    let normal = DVec3::new(0.3, -0.5, 1.0).normalize();
    let (e1, e2) = normal.any_orthonormal_pair();
    (DVec3::new(1.0, -1.0, 3.0), 2.0, e1, e2)
}

/// A whole circle as a rational quadratic of four pieces: the corners and
/// the middles of the sides of a square about it, the corners weighted
/// 1/√2.
fn circle(sk: &mut SpaceSketch) -> usize {
    let (c, r, e1, e2) = circle_frame();
    let square = [
        (1.0, 0.0),
        (1.0, 1.0),
        (0.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
    ];
    let points: Vec<(f64, f64, f64)> = (square.iter())
        .map(|&(x, y)| (c + (e1 * x + e2 * y) * r).into())
        .collect();
    let basis = Spline {
        degree: 2,
        knots: vec![
            0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
        ],
        weights: vec![1.0, H, 1.0, H, 1.0, H, 1.0, H, 1.0],
    };
    let id = sk.add_nurbs_spline(&points, basis);
    sk.fix_entity(id);
    id
}

fn at(sk: &SpaceSketch, p: usize) -> DVec3 {
    let (x, y, z) = sk.point_position(SpacePointRef::Point(p)).unwrap();
    DVec3::new(x, y, z)
}

#[test]
fn a_circle_drawn_exactly_is_a_circle() {
    let mut sk = SpaceSketch::new();
    let spline = circle(&mut sk);
    let (c, r, e1, e2) = circle_frame();
    let normal = e1.cross(e2);
    let mut points = Vec::new();
    for k in 0..12 {
        let angle = 0.4 + k as f64 * 0.53;
        let (s, co) = (angle.sin(), angle.cos());
        let start = c + (e1 * co + e2 * s) * (r + 0.3 * (k % 3) as f64 - 0.2) + normal * 0.25;
        let p = sk.add_point(start.x, start.y, start.z);
        sk.add_constraint(SpaceConstraint::PointOnSpline {
            point: SpacePointRef::Point(p),
            spline,
        });
        points.push(p);
    }
    assert!(sk.solve().converged);
    for p in points {
        let off = at(&sk, p) - c;
        let (radial, across) = ((off - normal * off.dot(normal)).length(), off.dot(normal));
        assert!(
            (radial - r).abs() < 1e-9 && across.abs() < 1e-9,
            "{radial} {across}"
        );
    }
}

/// A cubic Bézier curve, and the same as a B-spline of one piece: the same
/// residuals for points about it, and its ends where its end control points
/// are.
#[test]
fn a_bezier_curve_written_as_a_b_spline_is_the_curve() {
    let cp = [
        (0.0, 0.0, 0.0),
        (1.0, 2.0, 0.5),
        (3.0, 2.5, -0.5),
        (4.0, 0.0, 1.0),
    ];
    let (mut bezier, mut b_spline) = (SpaceSketch::new(), SpaceSketch::new());
    let a = bezier.add_spline(&cp);
    let b = b_spline.add_nurbs_spline(&cp, Spline::clamped(3, 4));
    for (x, y, z) in [
        (0.5, 1.0, 0.0),
        (2.0, 3.0, 1.0),
        (5.0, -1.0, 2.0),
        (-1.0, 0.5, 0.0),
    ] {
        let mut residuals = Vec::new();
        for (sk, spline) in [(&mut bezier, a), (&mut b_spline, b)] {
            let mut sk = sk.clone();
            let p = sk.add_point(x, y, z);
            let point = SpacePointRef::Point(p);
            let mut out = [0.0; 5];
            SpaceConstraint::PointOnSpline { point, spline }.residuals(
                &sk.params,
                &sk.entities,
                &mut out[..2],
            );
            SpaceConstraint::SplineEndpoint {
                point,
                spline,
                at_start: false,
            }
            .residuals(&sk.params, &sk.entities, &mut out[2..]);
            residuals.push(out);
        }
        for k in 0..5 {
            assert!(
                (residuals[0][k] - residuals[1][k]).abs() < 1e-12,
                "{residuals:?}"
            );
        }
    }
}

/// A uniform cubic B-spline starts not at its first control point but at a
/// sixth of it, four sixths of the second and a sixth of the third, and ends
/// alike.
#[test]
fn a_spline_that_does_not_start_at_a_control_point_starts_where_its_knots_say() {
    let cp = [
        (0.0, 0.0, 0.0),
        (1.0, 3.0, 0.0),
        (3.0, 3.0, 1.0),
        (4.0, 0.0, 2.0),
        (6.0, 1.0, 2.0),
    ];
    let basis = Spline {
        degree: 3,
        knots: (0..9).map(f64::from).collect(),
        weights: Vec::new(),
    };
    let mut sk = SpaceSketch::new();
    let spline = sk.add_nurbs_spline(&cp, basis);
    sk.fix_entity(spline);
    let (start, end) = (sk.add_point(9.0, 9.0, 9.0), sk.add_point(-9.0, 9.0, 0.0));
    for (p, at_start) in [(start, true), (end, false)] {
        sk.add_constraint(SpaceConstraint::SplineEndpoint {
            point: SpacePointRef::Point(p),
            spline,
            at_start,
        });
    }
    assert!(sk.solve().converged);
    let v = |i: usize| DVec3::from(cp[i]);
    let expected = |i: usize| (v(i) + v(i + 1) * 4.0 + v(i + 2)) / 6.0;
    assert!(
        at(&sk, start).distance(expected(0)) < 1e-12,
        "{}",
        at(&sk, start)
    );
    assert!(
        at(&sk, end).distance(expected(2)) < 1e-12,
        "{}",
        at(&sk, end)
    );
}

/// A curve of many pieces, weighted unevenly.
fn wavy(sk: &mut SpaceSketch) -> usize {
    let cp: Vec<(f64, f64, f64)> = (0..7)
        .map(|i| {
            let x = f64::from(i);
            (x, (x * 1.3).sin() * 2.0, (x * 0.7).cos())
        })
        .collect();
    let basis = Spline {
        degree: 3,
        knots: vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.45, 0.8, 1.0, 1.0, 1.0, 1.0],
        weights: vec![1.0, 2.0, 0.7, 1.5, 0.9, 1.2, 1.0],
    };
    sk.add_nurbs_spline(&cp, basis)
}

#[test]
fn derivatives_of_a_curve_of_many_rational_pieces_are_the_differences() {
    let unclamped = |sk: &mut SpaceSketch| {
        let cp: Vec<(f64, f64, f64)> = (0..6)
            .map(|i| {
                (
                    f64::from(i),
                    f64::from(i * i) * 0.2,
                    1.0 - f64::from(i) * 0.3,
                )
            })
            .collect();
        let basis = Spline {
            degree: 2,
            knots: (0..9).map(|k| f64::from(k) * 0.5).collect(),
            weights: vec![1.0, 1.4, 0.8, 1.1, 0.6, 1.3],
        };
        sk.add_nurbs_spline(&cp, basis)
    };
    for (x, y, z) in [(2.3, 1.9, 0.4), (3.6, -1.0, 0.9), (0.2, 0.1, 1.2)] {
        let mut sk = SpaceSketch::new();
        let spline = wavy(&mut sk);
        let other = unclamped(&mut sk);
        let point = SpacePointRef::Point(sk.add_point(x, y, z));
        let cases = [
            (SpaceConstraint::PointOnSpline { point, spline }, 2),
            (
                SpaceConstraint::SplineEndpoint {
                    point,
                    spline: other,
                    at_start: true,
                },
                3,
            ),
            (
                SpaceConstraint::SplineEndpoint {
                    point,
                    spline: other,
                    at_start: false,
                },
                3,
            ),
        ];
        for (c, rows) in &cases {
            let mut jacobian = vec![Vec::new(); *rows];
            c.jacobian(&sk.params, &sk.entities, &mut jacobian);
            for (row, entries) in jacobian.iter().enumerate() {
                let mut dense = vec![0.0; sk.params.len()];
                for &(k, v) in entries {
                    dense[k] += v;
                }
                for k in 0..sk.params.len() {
                    let h = 1e-6;
                    let (mut up, mut down) = (sk.params.clone(), sk.params.clone());
                    up[k] += h;
                    down[k] -= h;
                    let (mut a, mut b) = (vec![0.0; *rows], vec![0.0; *rows]);
                    c.residuals(&up, &sk.entities, &mut a);
                    c.residuals(&down, &sk.entities, &mut b);
                    let fd = (a[row] - b[row]) / (2.0 * h);
                    assert!(
                        (fd - dense[k]).abs() < 1e-5,
                        "{c:?} at ({x}, {y}, {z}), row {row}, parameter {k}: {} against {fd}",
                        dense[k]
                    );
                }
            }
        }
    }
}

/// A copy of a NURBS curve is the same curve, turned: its knots and weights
/// go with it, and a point held on the copy is at the circle's radius from
/// the turned centre.
#[test]
fn a_copy_of_a_nurbs_curve_keeps_its_knots() {
    let mut sk = SpaceSketch::new();
    let spline = circle(&mut sk);
    // The z axis, held.
    let axis = sk.add_line(0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    sk.fix_entity(axis);
    let (copy, _) = sk.add_copy(
        spline,
        SpaceBy::Turn {
            axis,
            angle_rad: 1.0,
        },
    );
    let p = sk.add_point(3.0, 3.0, 3.0);
    sk.add_constraint(SpaceConstraint::PointOnSpline {
        point: SpacePointRef::Point(p),
        spline: copy,
    });
    assert!(sk.solve().converged);
    assert_eq!(sk.entities[copy].spline, sk.entities[spline].spline);
    let (c, r, e1, e2) = circle_frame();
    let turn = glam::DQuat::from_rotation_z(1.0);
    let (c, normal) = (turn * c, turn * e1.cross(e2));
    let off = at(&sk, p) - c;
    let radial = (off - normal * off.dot(normal)).length();
    assert!(
        (radial - r).abs() < 1e-9 && off.dot(normal).abs() < 1e-9,
        "{radial}"
    );
}

#[test]
#[should_panic(expected = "knot")]
fn a_basis_that_does_not_fit_is_refused() {
    let mut sk = SpaceSketch::new();
    // Four control points, the knots of five.
    let cp = [
        (0.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
        (2.0, 0.0, 0.0),
        (3.0, 1.0, 0.0),
    ];
    sk.add_nurbs_spline(&cp, Spline::clamped(3, 5));
}

/// A document of a spline whose knots do not fit is no model to solve.
#[cfg(feature = "serde")]
#[test]
fn a_document_of_a_spline_whose_knots_do_not_fit_is_refused() {
    let mut sk = SpaceSketch::new();
    circle(&mut sk);
    let doc = gcs::interchange::Model::Space {
        sketch: Box::new(sk.clone()),
    };
    let text = doc.to_json().unwrap();
    assert!(gcs::interchange::Model::from_json(&text).is_ok());
    let broken = text.replacen("\"degree\": 2", "\"degree\": 3", 1);
    assert_ne!(broken, text);
    let refused = gcs::interchange::Model::from_json(&broken).unwrap_err();
    assert!(refused.to_string().contains("spline"), "{refused}");
}
