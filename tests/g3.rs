//! Joints smooth to the third order (G3): `Constraint::EqualCurvatureRateAt`
//! keeps the curvature of two curves changing as fast along either at a
//! point of each. Checked against the curvature of the curves as a host reads
//! them (`gcs::curves`), differenced along them; its derivatives against
//! differences of its residual, at points of offsets and of a host's curve.

use std::f64::consts::PI;
use std::sync::Arc;

use gcs::constraint::Constraint::{Coincident, EqualCurvatureAt, EqualCurvatureRateAt, TangentAt};
use gcs::curves::{CurveSource, Jet};
use gcs::{Constraint, EntityId, PointRef, Sketch};
use glam::DVec2;

fn curvature(j: &Jet) -> f64 {
    j.d1.perp_dot(j.d2) / j.d1.length().powi(3)
}

/// The curvature of curve `id` at `t`, and how fast it changes per length
/// along it there, from differences of the curvature on one side (`side`:
/// after `t` where positive, before it where negative; at an end, inwards).
fn rate(sk: &Sketch, id: EntityId, t: f64, side: f64) -> (f64, f64) {
    let c = sk.curve(id).unwrap();
    let h = 1.0e-4 * side;
    let k = |u: f64| curvature(&c.at(u));
    let dk = (-3.0 * k(t) + 4.0 * k(t + h) - k(t + 2.0 * h)) / (2.0 * h);
    (k(t), dk / c.at(t).d1.length())
}

/// G1, G2 and G3 at a point of each curve, as a host asks for them.
fn smooth(sk: &mut Sketch, a: PointRef, b: PointRef, third: bool) {
    sk.add_constraint(Coincident(a, b));
    sk.add_constraint(TangentAt { a, b });
    sk.add_constraint(EqualCurvatureAt { a, b });
    if third {
        sk.add_constraint(EqualCurvatureRateAt { a, b });
    }
}

/// A spline whose control points are held, and a second whose first four
/// are free and last two held: with G1 and G2 at the end of the first and
/// the start of the second, how fast their curvatures change there differs;
/// with G3 as well, not, and so it stays when a held control point moves.
#[test]
fn two_splines_joined_at_g3_change_their_curvature_alike() {
    let first = [(0.0, 0.0), (2.0, 1.5), (4.0, 0.5), (6.0, 2.0), (8.0, 1.0)];
    let second = [
        (8.0, 1.0),
        (9.5, 0.6),
        (11.0, 1.4),
        (12.5, 2.5),
        (14.0, 1.0),
        (16.0, 0.5),
    ];
    let build = |third: bool| {
        let mut sk = Sketch::new();
        let a = sk.add_spline(3, &first);
        let b = sk.add_spline(3, &second);
        sk.fix_entity(a);
        let held: Vec<usize> = [4, 5]
            .map(|index| {
                let (x, y) = second[index];
                sk.add_constraint(Constraint::fix_point(
                    PointRef::Control { spline: b, index },
                    x,
                    y,
                ))
            })
            .to_vec();
        smooth(
            &mut sk,
            PointRef::SplineEnd(a),
            PointRef::SplineStart(b),
            third,
        );
        (sk, a, b, held)
    };
    let ends = |sk: &Sketch, a: EntityId, b: EntityId| {
        let (end, start) = (
            sk.curve(a).unwrap().range().1,
            sk.curve(b).unwrap().range().0,
        );
        (rate(sk, a, end, -1.0), rate(sk, b, start, 1.0))
    };
    let (mut g2, a, b, _) = build(false);
    assert!(g2.solve().converged);
    let ((ka, ra), (kb, rb)) = ends(&g2, a, b);
    assert!((ka - kb).abs() < 1e-6 * ka.abs().max(1.0), "{ka} {kb}");
    assert!((ra - rb).abs() > 1e-2, "G2 alone: {ra} {rb}");

    let (mut g3, a, b, held) = build(true);
    assert!(g3.solve().converged);
    let ((ka, ra), (kb, rb)) = ends(&g3, a, b);
    assert!((ka - kb).abs() < 1e-6 * ka.abs().max(1.0), "{ka} {kb}");
    assert!((ra - rb).abs() < 1e-5 * ra.abs().max(1.0), "{ra} {rb}");
    // The last control point moved, and moved again: still G3.
    for (k, to) in [(16.5, -0.5), (15.0, 2.5)].into_iter().enumerate() {
        let point = PointRef::Control {
            spline: b,
            index: 5,
        };
        g3.replace_constraint(held[1], Constraint::fix_point(point, to.0, to.1));
        assert!(g3.solve().converged, "{k}");
        let ((ka, ra), (kb, rb)) = ends(&g3, a, b);
        assert!((ka - kb).abs() < 1e-6 * ka.abs().max(1.0), "{k}: {ka} {kb}");
        assert!((ra - rb).abs() < 1e-5 * ra.abs().max(1.0), "{k}: {ra} {rb}");
    }
}

/// Two splines joined end to end, the second running the other way: how
/// fast the curvature changes does not depend on which way a curve runs, so
/// at the joint it is the same read along either.
#[test]
fn a_joint_of_two_ends_is_as_one_of_an_end_and_a_start() {
    let mut sk = Sketch::new();
    let a = sk.add_spline(
        4,
        &[(0.0, 0.0), (2.0, 1.5), (4.0, 0.5), (6.0, 2.0), (8.0, 1.0)],
    );
    let b = sk.add_spline(
        4,
        &[
            (16.0, 0.5),
            (14.0, 1.0),
            (12.5, 2.5),
            (11.0, 1.4),
            (9.5, 0.6),
            (8.0, 1.0),
        ],
    );
    sk.fix_entity(a);
    for index in [0, 1] {
        let at = sk.point_coords(PointRef::Control { spline: b, index });
        sk.add_constraint(Constraint::fix_point(
            PointRef::Control { spline: b, index },
            at.x,
            at.y,
        ));
    }
    smooth(
        &mut sk,
        PointRef::SplineEnd(a),
        PointRef::SplineEnd(b),
        true,
    );
    assert!(sk.solve().converged);
    let (ea, eb) = (
        sk.curve(a).unwrap().range().1,
        sk.curve(b).unwrap().range().1,
    );
    let ((ka, ra), (kb, rb)) = (rate(&sk, a, ea, -1.0), rate(&sk, b, eb, -1.0));
    // Read the other way, the second's curvature is of the other sign.
    assert!((ka + kb).abs() < 1e-6 * ka.abs().max(1.0), "{ka} {kb}");
    assert!((ra - rb).abs() < 1e-5 * ra.abs().max(1.0), "{ra} {rb}");
    assert!(ra.abs() > 1e-3, "{ra}");
}

/// A spline joined at G3 to an arc runs into it with the arc's curvature,
/// and that curvature standing still.
#[test]
fn a_spline_joined_to_an_arc_at_g3_has_its_curvature_still_there() {
    let mut sk = Sketch::new();
    let arc = sk.add_arc(0.0, 0.0, 2.0, 0.0, 0.5 * PI);
    sk.fix_entity(arc);
    let b = sk.add_spline(
        3,
        &[
            (2.0, 0.0),
            (2.1, -1.0),
            (1.5, -2.0),
            (0.5, -3.0),
            (-1.0, -3.5),
            (-3.0, -3.5),
        ],
    );
    for index in [4, 5] {
        let at = sk.point_coords(PointRef::Control { spline: b, index });
        sk.add_constraint(Constraint::fix_point(
            PointRef::Control { spline: b, index },
            at.x,
            at.y,
        ));
    }
    smooth(
        &mut sk,
        PointRef::ArcStart(arc),
        PointRef::SplineStart(b),
        true,
    );
    assert!(sk.solve().converged);
    let (k, r) = rate(&sk, b, sk.curve(b).unwrap().range().0, 1.0);
    // Running down from the arc's start, away from the way the arc runs: the
    // arc's curvature to the other side.
    assert!((k.abs() - 0.5).abs() < 1e-6, "{k}");
    assert!(r.abs() < 1e-5, "{r}");
}

/// A spline joined at G3 to the end of an offset of another: the offset's
/// curvature changes as `κ'/(1 − dκ)³` of what it is an offset of, which is
/// what differences along the offset itself say.
#[test]
fn a_spline_joined_to_an_offset_at_g3_follows_the_offset() {
    let mut sk = Sketch::new();
    let a = sk.add_spline(
        3,
        &[(0.0, 0.0), (2.0, 1.5), (4.0, 0.5), (6.0, 2.0), (8.0, 1.0)],
    );
    sk.fix_entity(a);
    let off = sk.add_offset_curve(a, 0.4);
    sk.fix_entity(off);
    let end = sk.curve(off).unwrap().range().1;
    let there = sk.curve(off).unwrap().at(end).point;
    assert!((there - sk.point_coords(PointRef::ArcEnd(off))).length() < 1e-9);
    let b = sk.add_spline(
        3,
        &[
            (there.x, there.y),
            (9.5, 0.6),
            (11.0, 1.4),
            (12.5, 2.5),
            (14.0, 1.0),
            (16.0, 0.5),
        ],
    );
    for index in [4, 5] {
        let at = sk.point_coords(PointRef::Control { spline: b, index });
        sk.add_constraint(Constraint::fix_point(
            PointRef::Control { spline: b, index },
            at.x,
            at.y,
        ));
    }
    smooth(
        &mut sk,
        PointRef::ArcEnd(off),
        PointRef::SplineStart(b),
        true,
    );
    assert!(sk.solve().converged);
    let ((ko, ro), (kb, rb)) = (
        rate(&sk, off, end, -1.0),
        rate(&sk, b, sk.curve(b).unwrap().range().0, 1.0),
    );
    assert!((ko - kb).abs() < 1e-6 * ko.abs().max(1.0), "{ko} {kb}");
    assert!((ro - rb).abs() < 1e-5 * ro.abs().max(1.0), "{ro} {rb}");
}

/// The sine `a sin t` over `t`, its third derivative its own.
#[derive(Debug)]
struct Wave {
    amplitude: f64,
}

impl CurveSource for Wave {
    fn at(&self, t: f64) -> Jet {
        let a = self.amplitude;
        Jet {
            point: DVec2::new(t, a * t.sin()),
            d1: DVec2::new(1.0, a * t.cos()),
            d2: DVec2::new(0.0, -a * t.sin()),
        }
    }
    fn range(&self) -> (f64, f64) {
        (0.0, 2.0 * PI)
    }
    fn d3(&self, t: f64) -> DVec2 {
        DVec2::new(0.0, -self.amplitude * t.cos())
    }
}

/// The derivatives of the relation are those of its residual: at points of
/// splines, of an offset (a contact on it and its end) and of a host's curve.
#[test]
fn its_derivatives_are_those_of_its_residual() {
    let mut sk = Sketch::new();
    let a = sk.add_nurbs(
        gcs::Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 4.0, 4.0, 4.0, 4.0],
            weights: vec![1.0, 0.8, 1.5, 1.0, 2.0, 1.0],
        },
        &[
            (0.0, 0.0),
            (2.0, 1.5),
            (4.0, 0.5),
            (6.0, 2.0),
            (8.0, 1.0),
            (9.0, -1.0),
        ],
    );
    let off = sk.add_offset_curve(a, 0.3);
    let on_off = sk.add_contact(off, (3.0, 1.4));
    let on_a = sk.add_contact(a, (5.0, 1.0));
    let wave = sk.add_host_curve(Arc::new(Wave { amplitude: 0.7 }));
    let on_wave = sk.add_contact(wave, (1.3, 0.7));
    let b = sk.add_spline(
        5,
        &[
            (1.0, 2.0),
            (2.0, 3.5),
            (3.5, 3.0),
            (5.0, 4.0),
            (6.0, 3.0),
            (7.5, 3.5),
        ],
    );
    let pairs = [
        (PointRef::OnCurve(on_off), PointRef::SplineStart(b)),
        (PointRef::ArcEnd(off), PointRef::OnCurve(on_wave)),
        (PointRef::OnCurve(on_wave), PointRef::OnCurve(on_a)),
        (PointRef::ArcStart(off), PointRef::SplineEnd(b)),
    ];
    let params = sk.params_snapshot();
    for (p, q) in pairs {
        let c = EqualCurvatureRateAt { a: p, b: q };
        let residual = |at: &[f64]| {
            let mut out = [0.0];
            c.residuals(at, &sk.entities, &mut out);
            out[0]
        };
        assert!(residual(&params).abs() > 1e-6, "{p:?} {q:?}: met already");
        let mut rows = vec![Vec::new()];
        c.jacobian(&params, &sk.entities, &mut rows);
        let mut analytic = vec![0.0; params.len()];
        for (k, v) in &rows[0] {
            analytic[*k] += v;
        }
        for k in 0..params.len() {
            let h = 1.0e-6 * params[k].abs().max(1.0);
            let (mut up, mut down) = (params.clone(), params.clone());
            up[k] += h;
            down[k] -= h;
            let differenced = (residual(&up) - residual(&down)) / (2.0 * h);
            let tolerance = 1.0e-6 * analytic[k].abs().max(1.0);
            assert!(
                (differenced - analytic[k]).abs() < tolerance,
                "{p:?} {q:?}, parameter {k}: {} by differences, {} worked out",
                differenced,
                analytic[k]
            );
        }
    }
}

/// It is of points of curves: a point that is on none is refused.
#[test]
fn a_point_on_no_curve_is_refused() {
    let mut sk = Sketch::new();
    let p = sk.add_point(1.0, 1.0);
    let b = sk.add_spline(3, &[(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (3.0, 1.0)]);
    let c = EqualCurvatureRateAt {
        a: PointRef::Point(p),
        b: PointRef::SplineStart(b),
    };
    assert!(sk.check_constraint(&c).is_err());
    assert!(sk.try_add_constraint(c).is_err());
}
