//! Handles of a curve (`Constraint::DerivativeAt`, `Sketch::add_spline_handles`):
//! a point the curve's derivative at a point of it is held to, so that the
//! handle and the curve move together in a solve. As made, a spline with
//! handles is where they have it; a handle moved, given a length or an angle,
//! or a rate given anew, bends the curve there and nowhere it is held.

use gcs::constraint::Constraint;
use gcs::entity::{EntityId, PointRef};
use gcs::{Sketch, SplineHandles};
use glam::DVec2;

/// How the curve runs at the contact `fit`.
fn derivative(sk: &Sketch, spline: EntityId, fit: EntityId) -> DVec2 {
    let t = sk.entity_params(fit)[0];
    sk.curve(spline).expect("a curve").at(t).d1
}

fn at(sk: &Sketch, p: PointRef) -> DVec2 {
    sk.point_coords(p)
}

/// A spline with handles through `points`, each point held where it is.
fn held(degree: usize, points: &[(f64, f64)]) -> (Sketch, SplineHandles) {
    let mut sk = Sketch::new();
    let made = sk.add_spline_handles(degree, points);
    for (&fit, &(x, y)) in made.points.iter().zip(points) {
        sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(fit), x, y));
    }
    (sk, made)
}

const WAVE: [(f64, f64); 5] = [(0.0, 0.0), (2.0, 1.5), (4.0, 0.5), (7.0, 2.0), (9.0, 0.0)];

#[test]
fn a_spline_with_handles_is_where_they_have_it() {
    for (degree, points) in [
        (2, &WAVE[..2]),
        (3, &WAVE[..3]),
        (3, &WAVE[..]),
        (2, &WAVE[..]),
        (5, &WAVE[..]),
    ] {
        let (mut sk, made) = held(degree, points);
        let r = sk.solve();
        assert!(
            r.converged && r.iterations == 0,
            "{degree} {points:?}: {r:?}"
        );
        let points: Vec<DVec2> = points.iter().map(|&(x, y)| DVec2::new(x, y)).collect();
        let chords: Vec<f64> = points.windows(2).map(|w| w[0].distance(w[1])).collect();
        for (k, (&fit, &handle)) in made.points.iter().zip(&made.handles).enumerate() {
            let near: Vec<f64> = [k.checked_sub(1).map(|j| chords[j]), chords.get(k).copied()]
                .into_iter()
                .flatten()
                .collect();
            let unit = near.iter().sum::<f64>() / near.len() as f64 / 3.0;
            // The rate: all the chords over a third of those beside it.
            let times = sk.constraint_value(made.derivatives[k]).unwrap();
            let all: f64 = chords.iter().sum();
            assert!((times - all / unit).abs() < 1e-12 * times, "{k}");
            // The handle: the derivative over the rate, `unit` long where the
            // curve goes at its average speed.
            let way = at(&sk, PointRef::Point(handle)) - points[k];
            let d = derivative(&sk, made.spline, fit);
            assert!((d - times * way).length() < 1e-9 * d.length(), "{k}");
            assert!(
                way.length() > 0.2 * unit && way.length() < 5.0 * unit,
                "{k}: {way} for {unit}"
            );
        }
    }
}

#[test]
fn a_handle_moved_bends_the_curve_there_and_nowhere_held() {
    let (mut sk, made) = held(3, &WAVE);
    for &h in &made.handles {
        sk.fix_entity(h);
    }
    let before: Vec<DVec2> = (made.points.iter())
        .map(|&f| derivative(&sk, made.spline, f))
        .collect();
    // The third handle turned a quarter turn about its point, and twice as far.
    let k = 2;
    let fit = PointRef::OnCurve(made.points[k]);
    let way = at(&sk, PointRef::Point(made.handles[k])) - at(&sk, fit);
    let to = at(&sk, fit) + 2.0 * way.perp();
    sk.unfix_entity(made.handles[k]);
    sk.add_constraint(Constraint::fix_point(
        PointRef::Point(made.handles[k]),
        to.x,
        to.y,
    ));
    let r = sk.solve();
    assert!(r.converged, "{r:?}");
    let times = sk.constraint_value(made.derivatives[k]).unwrap();
    let now = derivative(&sk, made.spline, made.points[k]);
    assert!((now - times * 2.0 * way.perp()).length() < 1e-9 * now.length());
    for (j, (&f, was)) in made.points.iter().zip(&before).enumerate() {
        assert!((at(&sk, PointRef::OnCurve(f)) - DVec2::from(WAVE[j])).length() < 1e-9);
        if j != k {
            let d = derivative(&sk, made.spline, f);
            assert!((d - *was).length() < 1e-9 * was.length(), "{j}");
        }
    }
}

#[test]
fn a_handle_given_a_length_and_an_angle_gives_them_to_the_curve() {
    let (mut sk, made) = held(3, &WAVE);
    // The second handle on a line from its point, the line given an angle and
    // a length; the other handles held.
    let k = 1;
    for (j, &h) in made.handles.iter().enumerate() {
        if j != k {
            sk.fix_entity(h);
        }
    }
    let fit = PointRef::OnCurve(made.points[k]);
    let (p, h) = (at(&sk, fit), at(&sk, PointRef::Point(made.handles[k])));
    let arm = sk.add_line(p.x, p.y, h.x, h.y);
    sk.add_constraint(Constraint::coincident(PointRef::LineStart(arm), fit));
    sk.add_constraint(Constraint::coincident(
        PointRef::LineEnd(arm),
        PointRef::Point(made.handles[k]),
    ));
    sk.add_constraint(Constraint::LineAngle {
        line: arm,
        angle_rad: -0.4,
    });
    sk.add_constraint(Constraint::LineLength {
        line: arm,
        length: 1.25,
    });
    let r = sk.solve();
    assert!(r.converged, "{r:?}");
    let d = derivative(&sk, made.spline, made.points[k]);
    let times = sk.constraint_value(made.derivatives[k]).unwrap();
    assert!((d.to_angle() + 0.4).abs() < 1e-9, "{}", d.to_angle());
    assert!((d.length() - times * 1.25).abs() < 1e-9 * d.length());
}

#[test]
fn the_rate_of_a_handle_is_a_value_the_host_gives() {
    let (mut sk, made) = held(3, &WAVE);
    for &h in &made.handles {
        sk.fix_entity(h);
    }
    let k = 3;
    let was = derivative(&sk, made.spline, made.points[k]);
    let times = sk.constraint_value(made.derivatives[k]).unwrap();
    assert!(sk.set_constraint_value(made.derivatives[k], 1.5 * times));
    assert!(sk.solve().converged);
    let now = derivative(&sk, made.spline, made.points[k]);
    assert!((now - 1.5 * was).length() < 1e-9 * now.length());
    // And it measures what the curve does along its handle.
    let c = sk.constraints()[made.derivatives[k]].clone();
    let measured = sk.measure_constraint(&c).unwrap();
    assert!((measured - 1.5 * times).abs() < 1e-9 * times);
}

#[test]
fn its_points_and_handles_held_it_is_defined() {
    let (mut sk, made) = held(3, &WAVE);
    assert!(sk.solve().converged);
    // The handles free, the curve can still bend at each point: two
    // freedoms for each.
    assert_eq!(sk.dof(), 2 * WAVE.len() as i64);
    for &h in &made.handles {
        sk.fix_entity(h);
    }
    assert_eq!(sk.dof(), 0);
}

#[test]
#[should_panic(expected = "degree two or more")]
fn a_spline_of_degree_one_has_no_handles() {
    Sketch::new().add_spline_handles(1, &WAVE);
}

#[test]
fn a_circle_has_handles_too() {
    // A circle about a held centre, a contact held where it is on it, and a
    // handle held 3 above the contact: the derivative there, which is the
    // radius long, is the handle, so the radius is 3.
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 1.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(circle), 0.0, 0.0));
    let contact = sk.add_contact(circle, (1.0, 0.0));
    sk.fix_entity(contact);
    let handle = sk.add_point(1.0, 2.0);
    sk.add_constraint(Constraint::DerivativeAt {
        at: PointRef::OnCurve(contact),
        from: PointRef::OnCurve(contact),
        to: PointRef::Point(handle),
        times: 1.0,
    });
    let held = sk.add_constraint(Constraint::PointDistance {
        p1: PointRef::OnCurve(contact),
        p2: PointRef::Point(handle),
        distance: 3.0,
    });
    let r = sk.solve();
    assert!(r.converged, "{r:?}");
    assert!((sk.entity_params(circle)[2] - 3.0).abs() < 1e-9);
    // Longer, and the circle with it.
    assert!(sk.set_constraint_value(held, 5.0));
    assert!(sk.solve().converged);
    assert!((sk.entity_params(circle)[2] - 5.0).abs() < 1e-9);
}
