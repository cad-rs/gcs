//! B-spline and NURBS surfaces of a 3D sketch (C-21, the commercial gaps):
//! `SpaceEntityKind::Surface` with a `SurfaceBasis` — many pieces, rational
//! where it has weights. A quarter of a cylinder and an eighth of a sphere,
//! drawn exactly, hold points at the distances their own formulas give; a
//! Bézier patch written as a B-spline surface is the patch; the derivatives
//! of a surface of many rational pieces are those of its residuals.

use gcs::space3d::{SpaceBy, SpaceConstraint, SpacePointRef, SpaceSketch, SurfaceBasis};
use gcs::Spline;
use glam::DVec3;

const H: f64 = std::f64::consts::FRAC_1_SQRT_2;

/// A quarter of a cylinder of radius 2 about the z axis, from z = 0 to 3:
/// a quarter circle across (a rational quadratic, `u`), a line along (`v`).
/// Its normal, `S_u × S_v`, points out.
fn quarter_cylinder(sk: &mut SpaceSketch) -> usize {
    let ring = [(2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
    let points: Vec<(f64, f64, f64)> = (ring.iter())
        .flat_map(|&(x, y)| [(x, y, 0.0), (x, y, 3.0)])
        .collect();
    let basis = SurfaceBasis {
        u: Spline::clamped(2, 3),
        v: Spline::clamped(1, 2),
        weights: vec![1.0, 1.0, H, H, 1.0, 1.0],
    };
    let id = sk.add_nurbs_surface(3, 2, &points, basis);
    sk.fix_entity(id);
    id
}

/// An eighth of a sphere of radius `r` about the origin, the quarter circle
/// from the equator to the pole in the xz plane (`u`) turned a quarter turn
/// about z (`v`): each of its control points `(x, 0, z)` gives a row
/// `(x, 0, z), (x, x, z), (0, x, z)`, weighted by the product of the two
/// arcs' weights. Its normal, `S_u × S_v` (up the meridian, then round),
/// points in.
fn eighth_sphere(sk: &mut SpaceSketch, r: f64) -> usize {
    let profile = [(r, 0.0, 1.0), (r, r, H), (0.0, r, 1.0)];
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for &(x, z, wp) in &profile {
        for (point, wr) in [((x, 0.0, z), 1.0), ((x, x, z), H), ((0.0, x, z), 1.0)] {
            points.push(point);
            weights.push(wp * wr);
        }
    }
    let basis = SurfaceBasis {
        u: Spline::clamped(2, 3),
        v: Spline::clamped(2, 3),
        weights,
    };
    let id = sk.add_nurbs_surface(3, 3, &points, basis);
    sk.fix_entity(id);
    id
}

/// The signed distance of `at` from `surface`, as the sketch measures it.
fn distance(sk: &SpaceSketch, surface: usize, at: DVec3) -> f64 {
    let mut sk = sk.clone();
    let p = sk.add_point(at.x, at.y, at.z);
    let c = sk.add_constraint(SpaceConstraint::PointSurfaceDistance {
        point: SpacePointRef::Point(p),
        surface,
        distance: 0.0,
    });
    sk.measure(c).unwrap()
}

#[test]
fn a_quarter_cylinder_drawn_exactly_is_a_cylinder() {
    let mut sk = SpaceSketch::new();
    let cylinder = quarter_cylinder(&mut sk);
    for (angle, rho, z) in [
        (0.3, 2.5, 1.0),
        (0.8, 1.2, 2.2),
        (1.4, 3.7, 0.4),
        (0.05, 2.0, 2.9),
    ] {
        let at = DVec3::new(rho * f64::cos(angle), rho * f64::sin(angle), z);
        let d = distance(&sk, cylinder, at);
        assert!((d - (rho - 2.0)).abs() < 1e-9, "at {at}: {d}");
    }
    // A point put on it, or 0.5 out from it, is that far from the axis.
    for (want, along) in [(0.0, 1.0), (0.5, 1.0), (-0.5, 1.0)] {
        let mut sk = sk.clone();
        let p = sk.add_point(1.0 * along, 0.7, 1.5);
        sk.add_constraint(SpaceConstraint::PointSurfaceDistance {
            point: SpacePointRef::Point(p),
            surface: cylinder,
            distance: want,
        });
        assert!(sk.solve().converged);
        let (x, y, _) = sk.point_position(SpacePointRef::Point(p)).unwrap();
        assert!((x.hypot(y) - 2.0 - want).abs() < 1e-9, "{want}: {x} {y}");
    }
}

#[test]
fn an_eighth_of_a_sphere_drawn_exactly_is_a_sphere() {
    let mut sk = SpaceSketch::new();
    let r = 3.0;
    let sphere = eighth_sphere(&mut sk, r);
    // Away from the pole, where the surface has no `v` to speak of.
    for (lon, lat, rho) in [
        (0.3, 0.2, 3.5),
        (1.1, 0.7, 2.0),
        (0.7, 0.9, 4.2),
        (0.1, 0.05, 3.0),
    ] {
        let at = DVec3::new(
            rho * f64::cos(lat) * f64::cos(lon),
            rho * f64::cos(lat) * f64::sin(lon),
            rho * f64::sin(lat),
        );
        let d = distance(&sk, sphere, at);
        // Its normal points in: a point outside is behind it.
        assert!((d - (r - rho)).abs() < 1e-9, "at {at}: {d}");
    }
    let mut sk = sk.clone();
    let p = sk.add_point(1.0, 1.2, 0.8);
    sk.add_constraint(SpaceConstraint::PointOnSurface {
        point: SpacePointRef::Point(p),
        surface: sphere,
    });
    assert!(sk.solve().converged);
    let (x, y, z) = sk.point_position(SpacePointRef::Point(p)).unwrap();
    assert!((DVec3::new(x, y, z).length() - r).abs() < 1e-9);
}

/// A 3 by 3 Bézier patch, a dome over the square from (0, 0) to (4, 4).
fn dome() -> Vec<(f64, f64, f64)> {
    let mut points = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            let z = if (i, j) == (1, 1) { 4.0 } else { 0.0 };
            points.push((2.0 * i as f64, 2.0 * j as f64, z));
        }
    }
    points
}

#[test]
fn a_bezier_patch_written_as_a_b_spline_surface_is_the_patch() {
    let mut sk = SpaceSketch::new();
    let bezier = sk.add_surface(3, 3, &dome());
    let basis = SurfaceBasis {
        u: Spline::clamped(2, 3),
        v: Spline::clamped(2, 3),
        weights: Vec::new(),
    };
    let spline = sk.add_nurbs_surface(3, 3, &dome(), basis);
    for at in [
        DVec3::new(1.0, 1.5, 3.0),
        DVec3::new(3.1, 0.4, -1.0),
        DVec3::new(2.0, 2.0, 0.5),
        DVec3::new(5.0, 2.5, 1.0),
    ] {
        let (a, b) = (distance(&sk, bezier, at), distance(&sk, spline, at));
        assert!((a - b).abs() < 1e-12, "at {at}: {a} against {b}");
    }
}

/// A surface of six rows of five control points, cubic across and
/// quadratic along, three pieces each way, wavy, its weights uneven.
fn wavy(sk: &mut SpaceSketch, weighted: bool) -> usize {
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for i in 0..6 {
        for j in 0..5 {
            let (x, y) = (2.0 * i as f64, 1.5 * j as f64);
            points.push((x, y, (0.7 * x).sin() + 0.4 * (1.1 * y).cos()));
            weights.push(1.0 + 0.3 * ((i * 5 + j) % 4) as f64);
        }
    }
    let basis = SurfaceBasis {
        u: Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 0.4, 0.7, 1.0, 1.0, 1.0, 1.0],
            weights: Vec::new(),
        },
        v: Spline {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 0.3, 0.6, 1.0, 1.0, 1.0],
            weights: Vec::new(),
        },
        weights: if weighted { weights } else { Vec::new() },
    };
    sk.add_nurbs_surface(6, 5, &points, basis)
}

#[test]
fn a_point_is_held_on_and_off_a_surface_of_many_pieces() {
    for weighted in [false, true] {
        let mut sk = SpaceSketch::new();
        let surface = wavy(&mut sk, weighted);
        sk.fix_entity(surface);
        for (k, (want, at)) in [
            (0.0, (3.3, 2.1, 2.0)),
            (0.6, (7.2, 4.4, -1.0)),
            (-0.4, (5.0, 1.0, 0.3)),
        ]
        .into_iter()
        .enumerate()
        {
            let mut sk = sk.clone();
            let p = sk.add_point(at.0, at.1, at.2);
            let c = sk.add_constraint(SpaceConstraint::PointSurfaceDistance {
                point: SpacePointRef::Point(p),
                surface,
                distance: want,
            });
            assert!(sk.solve().converged, "{weighted} {k}");
            assert!(
                (sk.measure(c).unwrap() - want).abs() < 1e-9,
                "{weighted} {k}"
            );
        }
    }
}

#[test]
fn derivatives_of_a_surface_of_many_rational_pieces_are_the_differences() {
    let mut sk = SpaceSketch::new();
    let surface = wavy(&mut sk, true);
    let p = sk.add_point(4.3, 3.9, 2.4);
    let point = SpacePointRef::Point(p);
    let cases = [
        SpaceConstraint::PointOnSurface { point, surface },
        SpaceConstraint::PointSurfaceDistance {
            point,
            surface,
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

/// A copy of a NURBS surface is the same surface, moved: its knots and
/// weights go with it.
#[test]
fn a_copy_of_a_nurbs_surface_keeps_its_knots() {
    let mut sk = SpaceSketch::new();
    let cylinder = quarter_cylinder(&mut sk);
    let (a, b) = (sk.add_point(0.0, 0.0, 0.0), sk.add_point(5.0, 1.0, 2.0));
    sk.fix_entity(a);
    sk.fix_entity(b);
    let (copy, _) = sk.add_copy(
        cylinder,
        SpaceBy::Move {
            from: SpacePointRef::Point(a),
            to: SpacePointRef::Point(b),
            times: 1.0,
        },
    );
    assert!(sk.solve().converged);
    assert_eq!(sk.entities[copy].surface, sk.entities[cylinder].surface);
    let at = DVec3::new(2.5 * 0.6_f64.cos(), 2.5 * 0.6_f64.sin(), 1.0);
    let (d, moved) = (
        distance(&sk, cylinder, at),
        distance(&sk, copy, at + DVec3::new(5.0, 1.0, 2.0)),
    );
    assert!(
        (d - 0.5).abs() < 1e-9 && (moved - 0.5).abs() < 1e-9,
        "{d} {moved}"
    );
}

#[test]
fn a_basis_that_does_not_fit_is_refused() {
    let good = SurfaceBasis {
        u: Spline::clamped(2, 3),
        v: Spline::clamped(1, 2),
        weights: vec![1.0; 6],
    };
    assert_eq!(good.defect(3, 2), None);
    assert!(good.defect(4, 2).is_some());
    assert!(good.defect(3, 3).is_some());
    let mut few = good.clone();
    few.weights.pop();
    assert!(few.defect(3, 2).is_some());
    let mut nothing = good.clone();
    nothing.weights[2] = 0.0;
    assert!(nothing.defect(3, 2).is_some());
    let mut own = good.clone();
    own.u.weights = vec![1.0; 3];
    assert!(own.defect(3, 2).is_some());
    // A document of a surface whose knots do not fit is no model to solve.
    #[cfg(feature = "serde")]
    {
        let mut sk = SpaceSketch::new();
        quarter_cylinder(&mut sk);
        let doc = gcs::interchange::Model::Space {
            sketch: Box::new(sk.clone()),
        };
        let text = doc.to_json().unwrap();
        assert!(gcs::interchange::Model::from_json(&text).is_ok());
        let broken = text.replacen("\"degree\": 2", "\"degree\": 3", 1);
        assert!(gcs::interchange::Model::from_json(&broken).is_err());
    }
}
