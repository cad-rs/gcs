//! Ellipses and arcs of them.
//!
//! What is asked of them: they are stored by points a host can hold and
//! drag; their radii are dimensions like any other, through being a circle
//! and beyond; a point on one, a line or a curve tangent to one, are the
//! contact and the relations at a point that every curve has; and the rest
//! of the crate — status, freedoms, dimensions, drags, the model check —
//! knows what an ellipse is.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::DVec2;
use rcad_gcs::constraint::Constraint::*;
use rcad_gcs::entity::{EntityId, EntityKind, PointRef};
use rcad_gcs::{
    Constraint, ConstraintStatus, EntityStatus, Measure, Motion2, Sketch, SketchError, SolveStatus,
};

/// An ellipse as a drawing has it: centre, radii, the angle of its axis.
#[derive(Clone, Copy, Debug)]
struct Shape {
    centre: DVec2,
    major: f64,
    minor: f64,
    angle: f64,
}

impl Shape {
    fn new(x: f64, y: f64, major: f64, minor: f64, angle: f64) -> Self {
        Self {
            centre: DVec2::new(x, y),
            major,
            minor,
            angle,
        }
    }

    fn major_end(&self) -> DVec2 {
        self.centre + DVec2::from_angle(self.angle) * self.major
    }

    /// The point at `t` and the tangent there.
    fn at(&self, t: f64) -> (DVec2, DVec2) {
        let u = DVec2::from_angle(self.angle);
        let (a, b) = (u * self.major, u.perp() * self.minor);
        (
            self.centre + a * t.cos() + b * t.sin(),
            b * t.cos() - a * t.sin(),
        )
    }

    /// How far the ellipse reaches from its centre in the direction `n`.
    fn reach(&self, n: DVec2) -> f64 {
        let u = DVec2::from_angle(self.angle);
        (self.major * u.dot(n)).hypot(self.minor * u.perp().dot(n))
    }

    fn add(&self, sk: &mut Sketch) -> EntityId {
        sk.add_ellipse(self.centre, self.major_end(), self.minor)
    }

    fn of(sk: &Sketch, e: EntityId) -> Self {
        let p = sk.entity_params(e);
        let axis = DVec2::new(p[2] - p[0], p[3] - p[1]);
        Self::new(p[0], p[1], axis.length(), p[4], axis.to_angle())
    }

    /// The equation of the ellipse at `p`: zero on it.
    fn equation(&self, p: DVec2) -> f64 {
        let d = DVec2::from_angle(-self.angle).rotate(p - self.centre);
        (d.x / self.major).powi(2) + (d.y / self.minor).powi(2) - 1.0
    }

    /// The two are the same curve.
    fn assert_is(&self, want: &Shape, tol: f64, what: &str) {
        for k in 0..24 {
            let (p, _) = want.at(k as f64 * TAU / 24.0);
            let off = self.equation(p).abs();
            assert!(off < tol, "{what}: {self:?} not {want:?}, off by {off}");
        }
    }
}

fn near(a: DVec2, b: DVec2, tol: f64, what: &str) {
    assert!((a - b).length() <= tol, "{what}: {a} not {b}");
}

/// Touches `line` where the ellipse is nearest to `at`.
fn touch(sk: &mut Sketch, curve: EntityId, line: EntityId, at: DVec2) -> EntityId {
    let c = sk.add_contact(curve, at);
    sk.add_constraint(PointOnLine {
        point: PointRef::OnCurve(c),
        line,
    });
    sk.add_constraint(TangentAt {
        a: PointRef::OnCurve(c),
        b: PointRef::LineStart(line),
    });
    c
}

#[test]
fn an_ellipse_is_stored_by_its_centre_its_major_end_and_its_minor_radius() {
    let shape = Shape::new(1.0, -2.0, 5.0, 3.0, 0.4);
    let mut sk = Sketch::new();
    let e = shape.add(&mut sk);
    let arc = sk.add_ellipse_arc(shape.centre, shape.major_end(), shape.minor, 0.5, 2.0);
    assert_eq!(sk.entities[e].kind, EntityKind::Ellipse);
    assert_eq!(sk.entity_params(e).len(), 5);
    assert_eq!(sk.entity_params(arc)[..5], sk.entity_params(e)[..]);
    assert_eq!(sk.entity_params(arc)[5..], [0.5, 2.0]);
    for (point, t) in [
        (PointRef::MajorEnd(e), 0.0),
        (PointRef::MinorEnd(e), FRAC_PI_2),
        (PointRef::ArcStart(arc), 0.5),
        (PointRef::ArcEnd(arc), 2.0),
    ] {
        near(
            sk.point_coords(point),
            shape.at(t).0,
            1e-14,
            &format!("{point:?}"),
        );
    }
    assert_eq!(sk.point_coords(sk.center(e)), shape.centre);
    assert!(sk.validate().is_ok());
}

#[test]
fn a_contact_starts_at_the_nearest_point_of_an_ellipse() {
    // Round, long and very long; inside, outside and on the axes.
    for minor in [3.0, 0.8, 0.02] {
        let shape = Shape::new(0.5, 1.0, 3.0, minor, 0.7);
        let mut sk = Sketch::new();
        let e = shape.add(&mut sk);
        for k in 0..200 {
            let at = shape.centre
                + DVec2::from_angle(k as f64 * 2.4) * (0.05 + 0.03 * k as f64).min(5.0);
            let c = sk.add_contact(e, at);
            let found = sk.point_coords(PointRef::OnCurve(c));
            assert!(
                shape.equation(found).abs() < 1e-9,
                "{minor} {k}: {found} off"
            );
            let best = (0..20_000)
                .map(|i| (shape.at(i as f64 * TAU / 20_000.0).0 - at).length())
                .fold(f64::INFINITY, f64::min);
            let away = (found - at).length();
            assert!(away <= best + 1e-9, "{minor} {k}: {away} against {best}");
        }
    }
}

#[test]
fn the_radii_are_dimensions_through_a_circle_and_beyond() {
    let start = Shape::new(0.0, 0.0, 5.0, 3.0, 0.3);
    let mut sk = Sketch::new();
    let e = start.add(&mut sk);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(e), 0.0, 0.0));
    let major = sk.add_constraint(MajorRadius {
        ellipse: e,
        radius: 5.0,
    });
    let minor = sk.add_constraint(MinorRadius {
        ellipse: e,
        radius: 3.0,
    });
    // The minor radius up to the major one, past it, and both back.
    for (a, b) in [(5.0, 5.0), (5.0, 8.0), (2.0, 8.0), (2.0, 2.0), (5.0, 3.0)] {
        sk.set_constraint_value(major, a);
        sk.set_constraint_value(minor, b);
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{a} {b}");
        assert!(r.iterations <= 2, "{a} {b}: {} iterations", r.iterations);
        let got = Shape::of(&sk, e);
        assert!((got.major - a).abs() < 1e-12 && got.minor == b, "{got:?}");
        // Nothing turns it, so it has not turned.
        assert!((got.angle - 0.3).abs() < 1e-12, "{a} {b}: {got:?}");
        assert_eq!(sk.measure(major), Some(got.major));
        assert_eq!(sk.measure(minor), Some(b));
    }
}

#[test]
fn five_points_make_an_ellipse() {
    for (minor, angle) in [(1.5, 0.3), (3.5, 1.2), (4.9, 2.5)] {
        let want = Shape::new(1.0, 2.0, 5.0, minor, angle);
        // Drawn a tenth off in everything.
        let drawn = Shape::new(1.3, 1.8, 5.4, minor * 0.95, angle + 0.1);
        let mut sk = Sketch::new();
        let e = drawn.add(&mut sk);
        for k in 0..5 {
            let (at, _) = want.at(0.4 + k as f64 * TAU / 5.0);
            let c = sk.add_contact(e, at);
            sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), at.x, at.y));
        }
        let what = format!("minor {minor}");
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{what}");
        assert!(r.iterations <= 10, "{what}: {} iterations", r.iterations);
        Shape::of(&sk, e).assert_is(&want, 1e-9, &what);
        assert_eq!(sk.diagnose().dof, 0, "{what}");
        for state in sk.status().entities {
            assert_eq!(state, Some(EntityStatus::WellDefined), "{what}");
        }
    }
}

#[test]
fn an_ellipse_fits_its_box() {
    // Tangent to the four sides of a box that is level: what the sides are
    // apart is what the radii and the angle make it.
    let want = Shape::new(0.0, 0.0, 5.0, 2.0, 0.6);
    let (w, h) = (want.reach(DVec2::X), want.reach(DVec2::Y));
    let mut sk = Sketch::new();
    let drawn = Shape::new(0.2, -0.3, 4.6, 2.2, 0.5);
    let e = drawn.add(&mut sk);
    for (n, at) in [(DVec2::X, w), (-DVec2::X, w), (DVec2::Y, h), (-DVec2::Y, h)] {
        let (foot, along) = (n * at, n.perp() * 6.0);
        let (a, b) = (foot - along, foot + along);
        let side = sk.add_line(a.x, a.y, b.x, b.y);
        sk.fix_entity(side);
        touch(&mut sk, e, side, drawn.centre + n * 9.0);
    }
    sk.add_constraint(MinorRadius {
        ellipse: e,
        radius: 2.0,
    });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 10, "{} iterations", r.iterations);
    Shape::of(&sk, e).assert_is(&want, 1e-9, "box");
    assert_eq!(sk.diagnose().dof, 0);
}

#[test]
fn a_line_leaves_an_elliptical_arc_smoothly() {
    // A slot's end drawn off: the arc of given radii, level, from the minor
    // end round to the other; a line of given length from either end of it.
    let mut sk = Sketch::new();
    let arc = sk.add_ellipse_arc((0.1, -0.1), (4.2, 0.2), 1.9, -1.4, 1.5);
    let top = sk.add_line(0.2, 2.1, -5.8, 2.2);
    let bottom = sk.add_line(-5.9, -2.1, 0.1, -1.8);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(arc), 0.0, 0.0));
    sk.add_constraint(MajorRadius {
        ellipse: arc,
        radius: 4.0,
    });
    sk.add_constraint(MinorRadius {
        ellipse: arc,
        radius: 2.0,
    });
    for (a, b) in [
        (PointRef::ArcEnd(arc), PointRef::LineStart(top)),
        (PointRef::ArcStart(arc), PointRef::LineEnd(bottom)),
    ] {
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
    }
    for line in [top, bottom] {
        sk.add_constraint(Horizontal(line));
        sk.add_constraint(LineLength { line, length: 6.0 });
    }
    sk.add_constraint(Constraint::distance_y(
        PointRef::MajorEnd(arc),
        PointRef::Center(arc),
        0.0,
    ));
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 8, "{} iterations", r.iterations);
    assert_eq!(sk.diagnose().dof, 0);
    let at = |p| sk.point_coords(p);
    let tol = 1e-9;
    near(
        at(PointRef::LineEnd(top)),
        DVec2::new(-6.0, 2.0),
        tol,
        "top",
    );
    near(
        at(PointRef::LineStart(bottom)),
        DVec2::new(-6.0, -2.0),
        tol,
        "bottom",
    );
    near(
        at(PointRef::MajorEnd(arc)),
        DVec2::new(4.0, 0.0),
        tol,
        "tip",
    );
}

#[test]
fn an_ellipse_and_a_circle_touch_at_a_shared_contact() {
    // The circle rolls on the outside of the held ellipse, or on the inside;
    // where it touches is given, and so where its centre is.
    let shape = Shape::new(0.0, 0.0, 5.0, 3.0, 0.2);
    for (radius, outside) in [(2.0, true), (1.0, false)] {
        let mut sk = Sketch::new();
        let e = shape.add(&mut sk);
        sk.fix_entity(e);
        let (at, along) = shape.at(1.0);
        let outward = -along.perp().normalize();
        let centre = at + outward * if outside { radius } else { -radius };
        let circle = sk.add_circle(centre.x + 0.2, centre.y - 0.1, radius + 0.1);
        let on_e = sk.add_contact(e, at + DVec2::new(0.1, 0.0));
        let on_circle = sk.add_contact(circle, at);
        let (a, b) = (PointRef::OnCurve(on_e), PointRef::OnCurve(on_circle));
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
        sk.add_constraint(Radius { circle, radius });
        sk.add_constraint(Constraint::distance_x(a, PointRef::Center(e), at.x));
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "outside {outside}");
        assert!(r.iterations <= 8, "outside {outside}: {}", r.iterations);
        assert_eq!(sk.diagnose().dof, 0);
        near(
            sk.point_coords(PointRef::Center(circle)),
            centre,
            1e-9,
            "centre",
        );
    }
}

#[test]
fn what_an_ellipse_does_is_the_same_at_every_size() {
    // Its centre held, one point of it moved a tenth of its size, and
    // nothing else said: how the change is shared between the radii and the
    // turn is the choice of the solve, and not of the unit of the drawing.
    let mut shapes = Vec::new();
    for size in [0.01, 1.0, 100.0] {
        let mut sk = Sketch::new();
        let drawn = Shape::new(0.0, 0.0, 5.0 * size, 3.0 * size, 0.0);
        let e = drawn.add(&mut sk);
        sk.add_constraint(Constraint::fix_point(PointRef::Center(e), 0.0, 0.0));
        let (at, _) = drawn.at(0.8);
        let c = sk.add_contact(e, at);
        let to = at * 1.1 + at.perp() * 0.1;
        sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), to.x, to.y));
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "size {size}");
        assert!(r.iterations <= 6, "size {size}: {}", r.iterations);
        let got = Shape::of(&sk, e);
        shapes.push((got.major / size, got.minor / size, got.angle));
    }
    for (major, minor, angle) in &shapes {
        let first = shapes[0];
        assert!((major - first.0).abs() < 0.1, "{shapes:?}");
        assert!((minor - first.1).abs() < 0.1, "{shapes:?}");
        assert!((angle - first.2).abs() < 0.02, "{shapes:?}");
        assert!(*major > 5.2 && *minor > 3.4, "{shapes:?}");
    }
}

#[test]
fn a_tiny_ellipse_is_held_to_its_own_size() {
    // The difference of the two radii is under the tolerance from the start;
    // next to the ellipses it is a fifth.
    let s = 1e-11;
    let mut sk = Sketch::new();
    let one = Shape::new(0.0, 0.0, 5.0 * s, 3.0 * s, 0.5).add(&mut sk);
    sk.fix_entity(one);
    let other = Shape::new(0.0, 0.0, 4.0 * s, 2.0 * s, 0.1).add(&mut sk);
    sk.add_constraint(EqualMajorRadius(one, other));
    assert!(sk.solve().converged);
    let got = Shape::of(&sk, other).major / s;
    assert!((got - 5.0).abs() < 1e-9, "{got}");
}

#[test]
fn an_end_taken_to_the_tip_of_its_ellipse_comes_back_the_way_it_went() {
    // As for the ends of an arc of a circle: at the tip its x does not
    // change to first order.
    for at_end in [false, true] {
        let mut sk = Sketch::new();
        let (start, end) = if at_end { (-2.0, 0.6) } else { (0.6, 3.5) };
        let arc = sk.add_ellipse_arc((1.0, -3.0), (6.0, -3.0), 2.0, start, end);
        let stored = sk.entities[arc].param(if at_end { 6 } else { 5 });
        for k in 0..7 {
            let k = sk.entities[arc].param(k);
            if k != stored {
                sk.fix_param(k);
            }
        }
        let point = if at_end {
            PointRef::ArcEnd(arc)
        } else {
            PointRef::ArcStart(arc)
        };
        let x = 5.0 * 0.6f64.cos();
        let driven = sk.add_constraint(Constraint::distance_x(point, PointRef::Center(arc), x));
        for path in [vec![5.0], vec![4.8, 5.0, 4.8], vec![5.0, -5.0]] {
            for &value in path.iter().chain([&x]) {
                sk.set_constraint_value(driven, value);
                assert!(sk.solve().converged, "{path:?} at {value}");
            }
            let t = sk.params_snapshot()[stored];
            assert!((t.abs() - 0.6).abs() < 1e-9, "{path:?}: back at {t}");
        }
    }
}

#[test]
fn equal_radii_and_a_shared_centre() {
    let mut sk = Sketch::new();
    let one = Shape::new(0.0, 0.0, 5.0, 3.0, 0.5).add(&mut sk);
    sk.fix_entity(one);
    let other = sk.add_ellipse_arc((0.4, 0.3), (0.2, 4.0), 2.0, 0.2, 2.0);
    let circle = sk.add_circle(0.5, -0.5, 1.0);
    sk.add_constraint(EqualMajorRadius(one, other));
    sk.add_constraint(EqualMinorRadius(other, one));
    sk.add_constraint(Concentric(other, one));
    sk.add_constraint(Concentric(circle, one));
    assert!(sk.validate().is_ok());
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    let got = Shape::of(&sk, other);
    assert!((got.major - 5.0).abs() < 1e-10 && got.minor == 3.0);
    assert!(got.centre.length() < 1e-12);
    assert_eq!(sk.point_coords(PointRef::Center(circle)), DVec2::ZERO);
    // The turn, the two ends of the arc, the circle's radius.
    assert_eq!(sk.diagnose().dof, 4);
}

#[test]
fn the_freedoms_of_an_ellipse_are_named() {
    let moves = |sk: &Sketch, e: EntityId| sk.freedoms()[e].clone().unwrap().motions;
    let resize = |what| Motion2::Resize { what };
    let mut sk = Sketch::new();
    let e = Shape::new(1.0, 2.0, 5.0, 3.0, 0.5).add(&mut sk);
    let arc = sk.add_ellipse_arc((-4.0, 0.0), (-6.0, 1.0), 4.0, 0.3, 1.9);
    // Nothing held: everything it has, and no motion left over without a
    // name.
    for (id, n) in [(e, 5), (arc, 7)] {
        let found = moves(&sk, id);
        assert_eq!(found.len(), n, "{found:?}");
        assert_eq!(
            found[..2],
            [
                Motion2::Translate {
                    direction: DVec2::X
                },
                Motion2::Translate {
                    direction: DVec2::Y
                }
            ]
        );
        assert!(matches!(found[2], Motion2::Rotate { .. }), "{found:?}");
        let sizes = [
            Measure::MajorRadius,
            Measure::MinorRadius,
            Measure::Start,
            Measure::End,
        ];
        let named: Vec<Motion2> = sizes[..n - 3].iter().map(|&what| resize(what)).collect();
        assert_eq!(found[3..], named);
    }
    // Centre and major radius held: it turns about its centre, and gets
    // fatter.
    sk.add_constraint(Constraint::fix_point(PointRef::Center(e), 1.0, 2.0));
    let major = sk.add_constraint(MajorRadius {
        ellipse: e,
        radius: 5.0,
    });
    let found = moves(&sk, e);
    let Motion2::Rotate { center } = found[0] else {
        panic!("{found:?}");
    };
    near(center, DVec2::new(1.0, 2.0), 1e-9, "turns about");
    assert_eq!(found[1..], [resize(Measure::MinorRadius)]);
    // The major end held instead: the minor radius alone.
    sk.remove_constraint(major);
    let m = sk.point_coords(PointRef::MajorEnd(e));
    sk.add_constraint(Constraint::fix_point(PointRef::MajorEnd(e), m.x, m.y));
    assert_eq!(moves(&sk, e), [resize(Measure::MinorRadius)]);
}

#[test]
fn an_ellipse_is_dimensioned_by_its_radii_its_centre_and_its_major_end() {
    let mut sk = Sketch::new();
    let datum = sk.add_point(0.0, 0.0);
    let e = Shape::new(1.0, 2.0, 5.0, 3.0, 0.5).add(&mut sk);
    let arc = sk.add_ellipse_arc((-4.0, 0.0), (-6.0, 1.0), 4.0, 0.3, 1.9);
    let suggested = sk.auto_dimensions(None);
    for c in &suggested {
        sk.add_constraint(c.clone());
    }
    assert_eq!(sk.diagnose().dof, 0);
    let status = sk.status();
    assert!(status
        .constraints
        .iter()
        .all(|&state| state == ConstraintStatus::Met));
    let on = |id: EntityId| {
        suggested
            .iter()
            .filter(|c| c.references()[0].0 == id)
            .collect::<Vec<_>>()
    };
    assert_eq!(on(datum).len(), 1);
    // Radii, centre in x and y, and one coordinate for the turn.
    let of_e = on(e);
    assert_eq!(of_e.len(), 5, "{of_e:?}");
    assert!(
        matches!(of_e[0], MajorRadius { radius, .. } if (radius - 5.0).abs() < 1e-12),
        "{of_e:?}"
    );
    assert!(
        matches!(of_e[1], MinorRadius { radius, .. } if *radius == 3.0),
        "{of_e:?}"
    );
    assert_eq!(on(arc).len(), 7);
}

#[test]
fn the_major_end_is_dragged_like_any_point() {
    let mut sk = Sketch::new();
    let e = Shape::new(0.0, 0.0, 5.0, 3.0, 0.0).add(&mut sk);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(e), 0.0, 0.0));
    sk.add_constraint(MajorRadius {
        ellipse: e,
        radius: 5.0,
    });
    let drag = sk.begin_drag(&[PointRef::MajorEnd(e)]);
    for k in 1..=30 {
        let cursor = DVec2::from_angle(0.1 * k as f64) * 5.0;
        let frame = sk.drag_to(&drag, &[cursor.into()]);
        assert_eq!(frame.status, SolveStatus::Converged, "frame {k}");
        assert!(frame.reached, "frame {k}: {}", frame.tracking_error);
    }
    assert!(sk.end_drag(drag).converged);
    let got = Shape::of(&sk, e);
    assert!((got.angle - 3.0).abs() < 1e-6 && (got.major - 5.0).abs() < 1e-9);
    // Turned, and nothing else: no reason to change its minor radius.
    assert!((got.minor - 3.0).abs() < 1e-12, "{got:?}");
}

#[test]
fn an_ellipse_with_no_room_is_no_solution() {
    // Both ends of the major axis in one place: the solve gets there, and
    // what holds it there is named.
    let mut sk = Sketch::new();
    let e = Shape::new(0.0, 0.0, 5.0, 3.0, 0.5).add(&mut sk);
    let p = sk.add_point(1.0, 1.0);
    sk.add_constraint(Constraint::coincident(PointRef::Center(e), p));
    sk.add_constraint(Constraint::coincident(PointRef::MajorEnd(e), p));
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1, "{conflicts:?}");
    assert_eq!(conflicts[0].constraints, [1, 0]);
    // The same of the minor axis.
    let mut sk = Sketch::new();
    let e = Shape::new(0.0, 0.0, 5.0, 3.0, 0.5).add(&mut sk);
    sk.add_constraint(Coincident(PointRef::Center(e), PointRef::MinorEnd(e)));
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1, "{conflicts:?}");
    // One whose axes have nowhere to point to stands still, and is no
    // trouble to what it does not touch.
    let mut sk = Sketch::new();
    let flat = sk.add_ellipse((1.0, 1.0), (1.0, 1.0), 2.0);
    let c = sk.add_contact(flat, (3.0, 1.0));
    let q = sk.add_point(0.0, 0.0);
    sk.add_constraint(Constraint::coincident(PointRef::OnCurve(c), q));
    assert!(sk.solve().converged);
    assert!(sk.params_snapshot().iter().all(|p| p.is_finite()));
    assert!(sk.diagnose().dof > 0);
}

#[test]
fn the_model_check_knows_what_is_an_ellipse() {
    let mut sk = Sketch::new();
    let e = Shape::new(0.0, 0.0, 5.0, 3.0, 0.5).add(&mut sk);
    let circle = sk.add_circle(0.0, 0.0, 1.0);
    let p = sk.add_point(1.0, 1.0);
    let wrong = [
        // An ellipse has no one radius, and a circle no two.
        (
            Radius {
                circle: e,
                radius: 1.0,
            },
            e,
        ),
        (
            MinorRadius {
                ellipse: circle,
                radius: 1.0,
            },
            circle,
        ),
        (EqualMajorRadius(e, circle), circle),
        // A point is on an ellipse by way of a contact.
        (
            PointOnCircle {
                point: PointRef::Point(p),
                circle: e,
            },
            e,
        ),
        (
            Constraint::coincident(PointRef::MajorEnd(circle), p),
            circle,
        ),
        // A whole ellipse has no ends.
        (Constraint::coincident(PointRef::ArcStart(e), p), e),
    ];
    for (c, named) in wrong {
        let at = sk.add_constraint(c.clone());
        let errors = sk.validate().unwrap_err();
        assert_eq!(errors.len(), 1, "{c:?}: {errors:?}");
        assert!(
            matches!(errors[0], SketchError::WrongEntityKind { constraint, entity, .. }
                if constraint == at && entity == named),
            "{c:?}: {errors:?}"
        );
        // Asked anyway, it does not fall over.
        sk.solve();
        sk.remove_constraint(at);
    }
    assert!(sk.validate().is_ok());
    // Its contacts go with it.
    let c = sk.add_contact(e, (9.0, 0.0));
    sk.remove_entity(e);
    assert!(sk.is_entity_removed(c));
}

#[test]
fn a_contact_knows_whether_it_is_on_the_arc_that_was_drawn() {
    let mut sk = Sketch::new();
    let shape = Shape::new(1.0, 1.0, 4.0, 2.0, -0.3);
    // Across the parameter where the search starts and ends.
    let arc = sk.add_ellipse_arc(shape.centre, shape.major_end(), 2.0, 2.5, 4.0);
    for (t, inside) in [
        (2.5, true),
        (PI, true),
        (4.0, true),
        (2.3, false),
        (0.0, false),
    ] {
        let c = sk.add_contact(arc, shape.at(t).0);
        assert_eq!(sk.is_contact_between_ends(c), inside, "{t}");
        if inside {
            // Stored between the numbers the arc's ends are.
            let stored = sk.entity_params(c)[0];
            assert!((stored - t).abs() < 1e-7, "{stored} for {t}");
        }
    }
}

#[cfg(feature = "serde")]
#[test]
fn an_ellipse_is_stored_and_read_back() {
    let mut sk = Sketch::new();
    let e = Shape::new(0.0, 0.0, 5.0, 3.0, 0.5).add(&mut sk);
    let arc = sk.add_ellipse_arc((-4.0, 0.0), (-6.0, 1.0), 4.0, 0.3, 1.9);
    sk.add_constraint(EqualMajorRadius(e, arc));
    sk.add_constraint(MinorRadius {
        ellipse: e,
        radius: 2.0,
    });
    sk.add_constraint(Coincident(PointRef::MinorEnd(e), PointRef::ArcStart(arc)));
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&text).unwrap();
    assert!(sk.solve().converged && back.solve().converged);
    assert_eq!(sk.params_snapshot(), back.params_snapshot());
}
