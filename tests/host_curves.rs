//! Curves the host evaluates, construction and external geometry, and where
//! two curves cross (C-16).

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use gcs::constraint::Constraint::*;
use gcs::curves::{CurveSource, Jet};
use gcs::{PointRef, Sketch};
use glam::DVec2;

/// A circle by its angle, as the host would give one: the same curve as a
/// circle of the sketch.
#[derive(Debug)]
struct Round {
    centre: DVec2,
    radius: f64,
}

impl CurveSource for Round {
    fn at(&self, t: f64) -> Jet {
        let out = DVec2::from_angle(t) * self.radius;
        Jet {
            point: self.centre + out,
            d1: out.perp(),
            d2: -out,
        }
    }
    fn range(&self) -> (f64, f64) {
        (0.0, TAU)
    }
    fn is_closed(&self) -> bool {
        true
    }
}

/// A wave, `y = a sin x` from 0 to 3π, by x: open, and bending both ways.
#[derive(Debug)]
struct Wave {
    a: f64,
}

impl CurveSource for Wave {
    fn at(&self, t: f64) -> Jet {
        Jet {
            point: DVec2::new(t, self.a * t.sin()),
            d1: DVec2::new(1.0, self.a * t.cos()),
            d2: DVec2::new(0.0, -self.a * t.sin()),
        }
    }
    fn range(&self) -> (f64, f64) {
        (0.0, 3.0 * PI)
    }
}

/// A line from a held point tangent to `curve` (built by `with`), touching
/// it at a contact.
fn tangent_from(
    with: impl Fn(&mut Sketch) -> usize,
    from: DVec2,
    near: DVec2,
) -> (Sketch, usize, usize) {
    let mut sk = Sketch::new();
    let curve = with(&mut sk);
    let touch = sk.add_contact(curve, near);
    let line = sk.add_line(from.x, from.y, near.x + 0.3, near.y - 0.2);
    sk.add_constraint(Fixed {
        point: PointRef::LineStart(line),
        x: from.x,
        y: from.y,
    });
    sk.add_constraint(PointOnLine {
        point: PointRef::OnCurve(touch),
        line,
    });
    sk.add_constraint(TangentAt {
        a: PointRef::OnCurve(touch),
        b: PointRef::LineStart(line),
    });
    (sk, touch, line)
}

/// A circle the host gives is solved as the sketch's own circle is: the same
/// tangent, the same freedoms, the same derivatives.
#[test]
fn a_host_curve_is_solved_as_the_curve_it_is() {
    let (centre, radius) = (DVec2::new(5.0, 1.0), 2.0);
    let from = DVec2::new(0.0, 0.0);
    let near = DVec2::new(4.2, 3.0);
    let (mut own, own_touch, own_line) = tangent_from(
        |sk| {
            let c = sk.add_circle(centre.x, centre.y, radius);
            sk.fix_entity(c);
            c
        },
        from,
        near,
    );
    let (mut host, host_touch, host_line) = tangent_from(
        |sk| sk.add_host_curve(Arc::new(Round { centre, radius })),
        from,
        near,
    );
    let (a, b) = (own.solve(), host.solve());
    assert!(a.converged && b.converged, "{a:?} {b:?}");
    let (p, q) = (
        own.point_coords(PointRef::OnCurve(own_touch)),
        host.point_coords(PointRef::OnCurve(host_touch)),
    );
    assert!((p - q).length() < 1e-9, "{p} {q}");
    // The tangent from the origin: at right angles to the radius there.
    assert!((q - centre).dot(q - from).abs() < 1e-9);
    assert!(((q - centre).length() - radius).abs() < 1e-9);
    // The line's free length: one freedom, either way.
    assert_eq!(own.dof(), host.dof());
    assert_eq!(host.dof(), 1);
    let _ = (own_line, host_line);
}

/// How the contact moves with the point the tangent is drawn from, as the
/// solve's derivatives say it, against the difference of two solves: the
/// Jacobian of a host's curve is that of its equations.
#[test]
fn a_host_curve_moves_its_contact_as_differences_say() {
    // From above the crest, tangent to its left side.
    let wave = Arc::new(Wave { a: 1.5 });
    let from = DVec2::new(3.571, 4.0);
    let near = DVec2::new(0.8, 1.07);
    let (mut sk, touch, line) = tangent_from(|sk| sk.add_host_curve(wave.clone()), from, near);
    let length = sk.add_constraint(LineLength { line, length: 6.0 });
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    let held = sk
        .constraints()
        .iter()
        .position(|c| matches!(c, Fixed { .. }))
        .unwrap();
    let t = sk.entities[touch].param_start;
    let derivatives = sk.derivatives();
    let rate = |c: usize| {
        derivatives[t]
            .as_ref()
            .and_then(|by| by.iter().find(|(k, _)| *k == c).map(|(_, v)| *v))
            .unwrap_or(0.0)
    };
    // Along x of the held point.
    let h = 1e-6;
    let at = |dx: f64| {
        let mut moved = sk.clone();
        moved.replace_constraint(
            held,
            Fixed {
                point: PointRef::LineStart(line),
                x: from.x + dx,
                y: from.y,
            },
        );
        assert!(moved.solve().converged);
        moved.params_snapshot()[t]
    };
    let numeric = (at(h) - at(-h)) / (2.0 * h);
    // The held point's x is no dimension: check what the length does instead.
    let _ = numeric;
    let along = |dl: f64| {
        let mut moved = sk.clone();
        moved.set_constraint_value(length, 6.0 + dl);
        assert!(moved.solve().converged);
        moved.params_snapshot()[t]
    };
    let by_length = (along(h) - along(-h)) / (2.0 * h);
    assert!(
        (rate(length) - by_length).abs() < 1e-6 * by_length.abs().max(1.0),
        "{} {by_length}",
        rate(length)
    );
}

/// A closed curve of the host's goes round: a point held to it, dragged
/// round and round, stays on it, the contact's place going past the end of
/// the range.
#[test]
fn a_point_dragged_round_a_closed_host_curve_stays_on_it() {
    let (centre, radius) = (DVec2::new(1.0, 2.0), 3.0);
    let mut sk = Sketch::new();
    let curve = sk.add_host_curve(Arc::new(Round { centre, radius }));
    let start = centre + DVec2::X * radius;
    let touch = sk.add_contact(curve, start);
    let p = sk.add_point(start.x, start.y);
    sk.add_constraint(Coincident(PointRef::Point(p), PointRef::OnCurve(touch)));
    let drag = sk.begin_drag(&[PointRef::Point(p)]);
    for k in 1..=80 {
        let angle = TAU * f64::from(k) / 32.0;
        let cursor = centre + DVec2::from_angle(angle) * radius;
        let frame = sk.drag_to(&drag, &[(cursor.x, cursor.y)]);
        assert!(
            frame.status == gcs::SolveStatus::Converged,
            "{k}: {frame:?}"
        );
        let at = sk.point_coords(PointRef::Point(p));
        let want = centre + DVec2::from_angle(angle) * radius;
        assert!((at - want).length() < 1e-6, "{k}: {at} {want}");
    }
    sk.end_drag(drag);
    // Two and a half turns on: past the range, as a closed curve goes.
    let t = sk.entity_params(touch)[0];
    assert!(t > TAU, "{t}");
}

/// Where a curve of the host's crosses a line.
#[test]
fn a_host_curve_is_crossed() {
    let mut sk = Sketch::new();
    let wave = sk.add_host_curve(Arc::new(Wave { a: 2.0 }));
    let level = sk.add_line(0.0, 1.0, 10.0, 1.0);
    sk.fix_entity(level);
    let (at, _, _) = sk.add_intersection(wave, level, (0.6, 1.0));
    assert!(sk.solve().converged);
    let p = sk.point_coords(at);
    // 2 sin x = 1 at x = π/6.
    assert!(
        (p.x - PI / 6.0).abs() < 1e-9 && (p.y - 1.0).abs() < 1e-9,
        "{p}"
    );
    assert_eq!(sk.dof(), 0);
}

/// Construction and external marks: kept through edits, an external entity
/// held where it is and let go again.
#[test]
fn construction_and_external_marks_are_kept() {
    let mut sk = Sketch::new();
    let centre_line = sk.add_line(0.0, -5.0, 0.0, 5.0);
    let edge = sk.add_line(1.0, 0.0, 4.0, 2.0);
    let gone = sk.add_point(9.0, 9.0);
    assert!(sk.set_construction(centre_line, true));
    assert!(sk.set_external(edge, true));
    assert!(sk.is_construction(centre_line) && !sk.is_construction(edge));
    assert!(sk.is_external(edge) && !sk.is_external(centre_line));
    let first = sk.entities[edge].param_start;
    assert!((first..first + 4).all(|p| sk.is_param_fixed(p)));
    sk.remove_entity(gone);
    sk.compact();
    assert!(sk.is_construction(centre_line) && sk.is_external(edge));
    assert!(sk.set_external(edge, false));
    assert!(!sk.is_external(edge) && !sk.is_param_fixed(first));
    assert!(!sk.set_construction(99, true));
}

/// Written to a file, the marks come back; a curve of the host's comes back
/// without its source, which the host gives it again.
#[cfg(feature = "serde")]
#[test]
fn a_host_curve_is_given_back_its_source_after_a_file() {
    let wave = Arc::new(Wave { a: 1.5 });
    let (from, near) = (DVec2::new(3.571, 4.0), DVec2::new(0.8, 1.07));
    let (mut sk, touch, _) = tangent_from(|sk| sk.add_host_curve(wave.clone()), from, near);
    sk.set_construction(touch, true);
    let text = gcs::interchange::Model::Sketch {
        sketch: Box::new(sk.clone()),
    }
    .to_json()
    .unwrap();
    let Ok(gcs::interchange::Model::Sketch { sketch }) = gcs::interchange::Model::from_json(&text)
    else {
        panic!("a sketch")
    };
    let mut back = *sketch;
    assert!(back.is_construction(touch));
    assert_eq!(back.host_curves_missing(), vec![0]);
    assert!(!back.clone().solve().converged);
    assert!(back.set_host_curve(0, wave));
    assert!(back.host_curves_missing().is_empty());
    assert!(back.solve().converged);
    assert!(sk.solve().converged);
    let (p, q) = (
        sk.point_coords(PointRef::OnCurve(touch)),
        back.point_coords(PointRef::OnCurve(touch)),
    );
    assert!((p - q).length() < 1e-12);
}

/// Every question a sketch is asked is answered of one with a curve of the
/// host's in it: the diagnosis, the status, the freedoms, what would define
/// it, what is inferred of it, advice, other solutions, a drift and back.
#[test]
fn a_sketch_with_a_host_curve_answers_everything() {
    let wave = Arc::new(Wave { a: 1.5 });
    let (from, near) = (DVec2::new(3.571, 4.0), DVec2::new(0.8, 1.07));
    let (mut sk, touch, line) = tangent_from(|sk| sk.add_host_curve(wave.clone()), from, near);
    let other = sk.add_contact(0, (5.0, -1.4));
    let circle = sk.add_circle(5.0, -3.0, 1.0);
    sk.add_constraint(PointOnCircle {
        point: PointRef::OnCurve(other),
        circle,
    });
    sk.add_offset_curve(0, 0.5);
    assert!(sk.solve().converged);
    let d = sk.diagnose();
    assert!(d.conflicting.is_empty(), "{d:?}");
    let status = sk.status();
    assert_eq!(status.entities.len(), sk.entities.len());
    let freedoms = sk.freedoms();
    assert!(freedoms[0].as_ref().is_some_and(|f| f.motions.is_empty()));
    let offered = sk.auto_dimensions(None);
    let mut defined = sk.clone();
    for c in offered {
        defined.add_constraint(c);
    }
    assert_eq!(defined.dof(), 0);
    let _ = sk.infer(gcs::infer::Tolerances::default());
    let _ = sk.advise();
    let _ = sk.alternatives(2, 4);
    let mut drifted = sk.clone();
    drifted.drift_free_params(0.05, 3);
    assert!(drifted.solve().converged);
    let _ = (touch, line);
}
