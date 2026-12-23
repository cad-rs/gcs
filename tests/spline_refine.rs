//! A spline made over without its curve changing, and one fitted to samples
//! within a tolerance (C-17): a knot inserted and the degree raised leave
//! every point of the curve where it was, rational ones too; a fit keeps to
//! its samples with as few control points as do that.

use gcs::{Sketch, Spline};
use glam::DVec2;

/// The point of `spline` over `points` at `t`, as a sketch has it (as a host
/// reads it, `gcs::curves`).
fn at(spline: &Spline, points: &[DVec2], t: f64) -> DVec2 {
    let mut sk = Sketch::new();
    let id = sk.add_nurbs(spline.clone(), points);
    sk.curve(id).expect("a curve").at(t).point
}

/// A cubic over seven control points, knots uneven; and, given `weights`,
/// rational.
fn wavy(weights: bool) -> (Spline, Vec<DVec2>) {
    let points = [
        (0.0, 0.0),
        (1.0, 2.0),
        (2.5, -1.0),
        (4.0, 3.0),
        (5.0, 0.5),
        (6.5, 2.0),
        (8.0, 0.0),
    ]
    .map(DVec2::from)
    .to_vec();
    let spline = Spline {
        degree: 3,
        knots: vec![0.0, 0.0, 0.0, 0.0, 0.2, 0.45, 0.7, 1.0, 1.0, 1.0, 1.0],
        weights: if weights {
            vec![1.0, 2.0, 0.5, 1.5, 1.0, 3.0, 1.0]
        } else {
            Vec::new()
        },
    };
    (spline, points)
}

/// That `a` over `p` and `b` over `q` are one curve, to `tol`, at a hundred
/// places.
fn same_curve(a: &Spline, p: &[DVec2], b: &Spline, q: &[DVec2], tol: f64) {
    for k in 0..=100 {
        let t = k as f64 / 100.0;
        let (x, y) = (at(a, p, t), at(b, q, t));
        assert!((x - y).length() < tol, "at {t}: {x} against {y}");
    }
}

#[test]
fn a_knot_inserted_leaves_the_curve_where_it_was() {
    for weights in [false, true] {
        let (spline, points) = wavy(weights);
        let (more, at_more) = spline.with_knot(&points, 0.33).unwrap();
        assert_eq!((more.count(), at_more.len()), (8, 8));
        assert_eq!(more.weights.is_empty(), !weights);
        same_curve(&spline, &points, &more, &at_more, 1e-12);
        // Again at the same knot, and at one already there.
        let (twice, at_twice) = more.with_knot(&at_more, 0.33).unwrap();
        same_curve(&spline, &points, &twice, &at_twice, 1e-12);
        let (at_old, at_old_points) = spline.with_knot(&points, 0.45).unwrap();
        same_curve(&spline, &points, &at_old, &at_old_points, 1e-12);
    }
    let (spline, points) = wavy(false);
    assert!(spline.with_knot(&points, 0.0).is_err());
    assert!(spline.with_knot(&points, 1.5).is_err());
    let (more, p) = spline.with_knot(&points, 0.33).unwrap();
    let (more, p) = more.with_knot(&p, 0.33).unwrap();
    let (more, p) = more.with_knot(&p, 0.33).unwrap();
    // As often as the degree: no more.
    assert!(more.with_knot(&p, 0.33).is_err());
}

#[test]
fn the_degree_raised_leaves_the_curve_where_it_was() {
    for weights in [false, true] {
        let (spline, points) = wavy(weights);
        let (raised, at_raised) = spline.elevated(&points).unwrap();
        assert_eq!(raised.degree, 4);
        // Each knot once more: the ends and three inner ones.
        assert_eq!(at_raised.len(), points.len() + 4);
        same_curve(&spline, &points, &raised, &at_raised, 1e-11);
        let (again, at_again) = raised.elevated(&at_raised).unwrap();
        same_curve(&spline, &points, &again, &at_again, 1e-10);
    }
    // Not where it does not start at its first control point.
    let (mut spline, points) = wavy(false);
    spline.knots[0] = -0.1;
    assert!(spline.elevated(&points).is_err());
}

#[test]
fn a_fit_keeps_to_its_samples_with_as_few_control_points_as_do() {
    // Two turns of a spiral, a hundred and fifty samples.
    let samples: Vec<DVec2> = (0..150)
        .map(|k| {
            let a = 4.0 * std::f64::consts::PI * k as f64 / 149.0;
            DVec2::from_angle(a) * (1.0 + 0.3 * a)
        })
        .collect();
    let mut before = 0;
    for tolerance in [1e-1, 1e-2, 1e-3, 1e-4] {
        let fit = Spline::fitted(3, &samples, tolerance).unwrap();
        let n = fit.control_points.len();
        assert!(n >= before && n < samples.len(), "{tolerance}: {n}");
        before = n;
        let off = |fit: &gcs::SplineThrough| {
            (fit.parameters.iter().zip(&samples))
                .map(|(&t, q)| (at(&fit.spline, &fit.control_points, t) - *q).length())
                .fold(0.0_f64, f64::max)
        };
        assert!(off(&fit) <= tolerance, "{tolerance}: {}", off(&fit));
        assert_eq!(fit.control_points[0], samples[0]);
        assert_eq!(fit.control_points[n - 1], samples[149]);
        // One control point fewer does not keep to them.
        if n > 4 {
            let fewer = Spline::fitted(3, &samples, off(&fit) * 0.999);
            assert!(fewer.unwrap().control_points.len() >= n);
        }
    }
    // As tight as can be, it passes through them all.
    let through = Spline::fitted(3, &samples[..20], 1e-15).unwrap();
    assert_eq!(through.control_points.len(), 20);
    for bad in [
        Spline::fitted(0, &samples, 1e-3),
        Spline::fitted(3, &samples[..3], 1e-3),
        Spline::fitted(3, &samples, 0.0),
        Spline::fitted(
            3,
            &[samples[0], samples[0], samples[1], samples[2], samples[3]],
            1e-3,
        ),
    ] {
        assert!(bad.is_err());
    }
    // It goes into a sketch as it is.
    let fit = Spline::fitted(3, &samples, 1e-3).unwrap();
    let mut sk = Sketch::new();
    sk.add_nurbs(fit.spline, &fit.control_points);
    assert!(sk.validate().is_ok());
}

/// A closed spline through points: it passes through each, closes where it
/// began, and goes on there as smoothly as anywhere (the derivatives the
/// same either side, up to the degree's less one); in a sketch it is held so
/// as a fit point is moved.
#[test]
fn a_closed_spline_passes_its_points_and_closes_smoothly() {
    let points = [
        (3.0, 0.0),
        (1.5, 2.2),
        (-1.0, 2.5),
        (-3.0, 0.4),
        (-1.5, -2.0),
        (1.0, -2.6),
    ]
    .map(DVec2::from);
    for degree in [2, 3, 4, 5] {
        let closed = Spline::through_closed(degree, &points).unwrap();
        let (s, c) = (&closed.spline, &closed.control_points);
        for (&t, q) in closed.parameters.iter().zip(&points) {
            assert!((at(s, c, t) - *q).length() < 1e-10, "{degree}: at {t}");
        }
        let mut sk = Sketch::new();
        let id = sk.add_nurbs(s.clone(), c);
        let curve = sk.curve(id).unwrap();
        let (start, end) = (curve.at(0.0), curve.at(1.0));
        assert!((start.point - end.point).length() < 1e-12);
        assert!(
            (start.d1 - end.d1).length() < 1e-8 * start.d1.length(),
            "{degree}"
        );
        if degree >= 3 {
            assert!(
                (start.d2 - end.d2).length() < 1e-7 * start.d2.length().max(1.0),
                "{degree}"
            );
        }
    }
    // Held in a sketch, of every degree nothing left free; a fit point
    // moved, it stays closed and smooth.
    for degree in [2, 4, 5] {
        let mut sk = Sketch::new();
        let (_, fits) = sk.add_closed_spline_through(degree, &points);
        for (&c, q) in fits.iter().zip(points) {
            sk.add_constraint(gcs::Constraint::fix_point(
                gcs::PointRef::OnCurve(c),
                q.x,
                q.y,
            ));
        }
        assert!(sk.solve().converged, "{degree}");
        assert_eq!(sk.dof(), 0, "{degree}");
    }
    let mut sk = Sketch::new();
    let (spline, fits) = sk.add_closed_spline_through(3, &points);
    let held: Vec<usize> = (fits.iter().zip(points))
        .map(|(&c, q)| {
            sk.add_constraint(gcs::Constraint::fix_point(
                gcs::PointRef::OnCurve(c),
                q.x,
                q.y,
            ))
        })
        .collect();
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    let moved = gcs::Constraint::fix_point(gcs::PointRef::OnCurve(fits[2]), -1.5, 3.5);
    sk.replace_constraint(held[2], moved);
    assert!(sk.solve().converged);
    let curve = sk.curve(spline).unwrap();
    let (start, end) = (curve.at(0.0), curve.at(1.0));
    assert!((start.point - end.point).length() < 1e-9);
    assert!(start.d1.perp_dot(end.d1).abs() < 1e-8 * start.d1.length() * end.d1.length());
    assert!(
        (sk.point_coords(gcs::PointRef::OnCurve(fits[2])) - DVec2::new(-1.5, 3.5)).length() < 1e-9
    );
    for bad in [
        Spline::through_closed(0, &points),
        Spline::through_closed(3, &points[..2]),
        Spline::through_closed(6, &points),
        Spline::through_closed(3, &[points[0], points[1], points[1], points[2]]),
    ] {
        assert!(bad.is_err());
    }
}
