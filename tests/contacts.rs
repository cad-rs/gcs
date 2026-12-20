//! Contacts: points that live on a curve, and the relations two curves can
//! have at a point of each (`TangentAt`, `NormalAt`, `AngleAt`).
//!
//! What is asked of them: a contact is on its curve whatever moves; a
//! tangency stated at a shared point is found exactly and in a few steps
//! and leaves the sketch determined, where the same tangency stated as a
//! distance between centres is a double root; the sense the curves are
//! drawn with is kept; and the rest of the crate — status, freedoms, what-if,
//! drags, removal, the model check — knows what a contact is.

use std::f64::consts::{FRAC_PI_2, PI};

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, EntityKind, PointRef};
use gcs::whatif::Verdict;
#[cfg(feature = "serde")]
use gcs::SketchError;
use gcs::{EntityStatus, Motion2, Sketch, SolveStatus};
use glam::DVec2;

#[cfg(feature = "serde")]
#[path = "support/unchecked.rs"]
mod unchecked;
#[cfg(feature = "serde")]
use unchecked::*;

/// The solve converges within `steps` iterations, and the diagnosis calls
/// every entity defined.
fn solves_determined(sk: &mut Sketch, steps: usize, what: &str) {
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged, "{what}");
    assert!(r.iterations <= steps, "{what}: {} iterations", r.iterations);
    let status = sk.status();
    assert_eq!(sk.diagnose().dof, 0, "{what}");
    for (e, state) in status.entities.iter().enumerate() {
        assert_eq!(*state, Some(EntityStatus::WellDefined), "{what}: {e}");
    }
}

fn near(a: DVec2, b: (f64, f64), tol: f64, what: &str) {
    assert!(
        (a - DVec2::from(b)).length() <= tol,
        "{what}: {a} not {b:?}"
    );
}

/// One curve of each kind, held where it is.
fn held_curves(sk: &mut Sketch) -> [(EntityId, &'static str); 3] {
    let line = sk.add_line(-1.0, -2.0, 5.0, 1.0);
    let circle = sk.add_circle(2.0, 1.0, 3.0);
    let arc = sk.add_arc(-1.0, 1.0, 2.0, 0.5, 2.5);
    for e in [line, circle, arc] {
        sk.fix_entity(e);
    }
    [(line, "line"), (circle, "circle"), (arc, "arc")]
}

/// How far `at` is from the line or circle `curve` is cut from.
fn off_curve(sk: &Sketch, curve: EntityId, at: DVec2) -> f64 {
    let p = sk.entity_params(curve);
    match sk.entities[curve].kind {
        EntityKind::Line => {
            let (a, b) = (DVec2::new(p[0], p[1]), DVec2::new(p[2], p[3]));
            (b - a).normalize().perp_dot(at - a).abs()
        }
        _ => ((at - DVec2::new(p[0], p[1])).length() - p[2]).abs(),
    }
}

#[test]
fn a_contact_starts_at_the_nearest_point_of_its_curve() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 10.0, 0.0);
    let circle = sk.add_circle(1.0, 1.0, 2.0);
    let on_line = sk.add_contact(line, (3.0, 4.0));
    let on_circle = sk.add_contact(circle, DVec2::new(1.0, 9.0));
    near(
        sk.point_coords(PointRef::OnCurve(on_line)),
        (3.0, 0.0),
        1e-12,
        "line",
    );
    near(
        sk.point_coords(PointRef::OnCurve(on_circle)),
        (1.0, 3.0),
        1e-12,
        "circle",
    );
    assert_eq!(sk.entities[on_line].on, Some(line));
    assert_eq!(sk.entity_params(on_line), &[0.3]);
    assert!(sk.validate().is_ok());
}

#[test]
fn a_point_coincident_with_a_contact_slides_on_the_curve() {
    let mut sk = Sketch::new();
    for (curve, name) in held_curves(&mut sk) {
        let before = sk.diagnose().dof;
        let p = sk.add_point(1.5, 4.5);
        let c = sk.add_contact(curve, (1.5, 4.5));
        sk.add_constraint(Coincident(PointRef::Point(p), PointRef::OnCurve(c)));
        let r = sk.solve();
        assert!(r.converged, "{name}");
        let at = sk.point_coords(PointRef::Point(p));
        assert!(off_curve(&sk, curve, at) < 1e-10, "{name}: {at}");
        assert_eq!(sk.diagnose().dof - before, 1, "{name}");
        // Both slide along the tangent; the curve is held.
        let freedoms = sk.freedoms();
        let of = |e: EntityId| freedoms[e].clone().unwrap().motions;
        let (Motion2::Translate { direction: a }, Motion2::Translate { direction: b }) =
            (&of(p)[0], &of(c)[0])
        else {
            panic!("{name}: {:?} {:?}", of(p), of(c));
        };
        assert_eq!((of(p).len(), of(c).len()), (1, 1), "{name}");
        assert!(a.perp_dot(*b).abs() < 1e-9, "{name}: {a} {b}");
        assert!((b.length() - 1.0).abs() < 1e-12, "{name}: {b}");
        assert!(of(curve).is_empty(), "{name}");
    }
}

/// A profile corner with a fillet: a horizontal line, an arc, a vertical
/// line, smooth at both joints, drawn off by `d`.
fn fillet(d: f64) -> (Sketch, [EntityId; 3]) {
    let mut sk = Sketch::new();
    let bottom = sk.add_line(0.0, 0.0, 5.0 + d, d);
    let arc = sk.add_arc(5.0 - d, 2.0 + d, 2.0, -FRAC_PI_2 + 0.2 * d, 0.3 * d);
    let side = sk.add_line(7.0 + d, 2.0 - d, 7.0, 6.0);
    sk.add_constraint(Fixed {
        point: PointRef::LineStart(bottom),
        x: 0.0,
        y: 0.0,
    });
    sk.add_constraint(Horizontal(bottom));
    sk.add_constraint(Vertical(side));
    sk.add_constraint(LineLength {
        line: bottom,
        length: 5.0,
    });
    sk.add_constraint(LineLength {
        line: side,
        length: 4.0,
    });
    sk.add_constraint(Radius {
        circle: arc,
        radius: 2.0,
    });
    for (a, b) in [
        (PointRef::LineEnd(bottom), PointRef::ArcStart(arc)),
        (PointRef::ArcEnd(arc), PointRef::LineStart(side)),
    ] {
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
    }
    (sk, [bottom, arc, side])
}

#[test]
fn a_fillet_is_smooth_at_both_ends_without_a_contact() {
    for d in [0.0, 0.1, -0.3, 0.5] {
        let (mut sk, [_, arc, side]) = fillet(d);
        solves_determined(&mut sk, 8, &format!("drawn off by {d}"));
        near(
            sk.point_coords(PointRef::Center(arc)),
            (5.0, 2.0),
            1e-9,
            "centre",
        );
        near(
            sk.point_coords(PointRef::LineEnd(side)),
            (7.0, 6.0),
            1e-9,
            "end of the side",
        );
    }
}

/// Two arcs joined end to end, smoothly: the S and the C. The first is
/// held; the second has its radius and the x of its centre given.
fn joined_arcs(way: &str, outside: bool) -> (Sketch, EntityId) {
    let mut sk = Sketch::new();
    let first = sk.add_arc(0.0, 0.0, 2.0, 0.0, 1.0);
    sk.fix_entity(first);
    let joint = DVec2::from_angle(1.0);
    // Outside: the centres are on either side of the joint.
    let radius = if outside { 1.5 } else { 3.0 };
    let centre = joint * if outside { 2.0 + radius } else { 2.0 - radius };
    let angle = if outside { 1.0 + PI } else { 1.0 };
    let second = sk.add_arc(
        centre.x + 0.07,
        centre.y - 0.05,
        radius + 0.1,
        angle + 0.04,
        angle + 1.3,
    );
    let (a, b) = (PointRef::ArcEnd(first), PointRef::ArcStart(second));
    sk.add_constraint(Coincident(a, b));
    sk.add_constraint(match way {
        "at the point" => TangentAt { a, b },
        _ => ArcArcTangent {
            a1: first,
            a2: second,
            external: outside,
        },
    });
    sk.add_constraint(Radius {
        circle: second,
        radius,
    });
    sk.fix_param(sk.entities[second].param(4));
    (sk, second)
}

#[test]
fn two_arcs_joined_end_to_end_are_exactly_tangent() {
    for outside in [true, false] {
        let (mut sk, second) = joined_arcs("at the point", outside);
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "outside {outside}");
        assert!(r.iterations <= 6, "outside {outside}: {}", r.iterations);
        assert_eq!(sk.diagnose().dof, 0, "outside {outside}");
        let radius = sk.entity_params(second)[2];
        let want = DVec2::from_angle(1.0) * if outside { 2.0 + radius } else { 2.0 - radius };
        near(
            sk.point_coords(PointRef::Center(second)),
            want.into(),
            1e-11,
            "centre",
        );

        // The distance between the centres says the same thing at a double
        // root: more steps, and a centre that is only near.
        let (mut sk, _) = joined_arcs("between the centres", outside);
        let slow = sk.solve();
        assert!(slow.converged);
        assert!(
            slow.iterations > r.iterations,
            "outside {outside}: {} against {}",
            slow.iterations,
            r.iterations
        );
    }
}

/// An exactly-drawn tangency join — the line's end put on a curve's
/// boundary point by a bare coincidence (an arc endpoint, or a point
/// entity on a circle), the tangency holding there — is already the
/// solution: the solve converges without an iteration and nothing moves.
///
/// Found from a host whose straight-slot family is four such
/// joins at once, and where 0.2.0's signed tangency residual thrashed the
/// drawn geometry into a stall; fixed on main in 6ebf91d. This pins the
/// consumer pattern: the drawn pose solves in place.
#[test]
fn an_exactly_drawn_tangent_join_solves_in_place() {
    // One join: the line's end at the arc's start endpoint.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, -5.0, 20.0, -5.0);
    let arc = sk.add_arc(
        20.0,
        0.0,
        5.0,
        -std::f64::consts::FRAC_PI_2,
        std::f64::consts::FRAC_PI_2,
    );
    sk.add_constraint(Coincident(PointRef::LineEnd(line), PointRef::ArcStart(arc)));
    sk.add_constraint(Tangent { circle: arc, line });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert_eq!(
        r.iterations, 0,
        "the drawn pose is the solution: residual {}",
        r.residual
    );
    near(
        sk.point_coords(PointRef::LineEnd(line)),
        (20.0, -5.0),
        1e-12,
        "line end",
    );
    near(
        sk.point_coords(PointRef::Center(arc)),
        (20.0, 0.0),
        1e-12,
        "centre",
    );

    // The same through a point entity sitting on a circle.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, -5.0, 20.0, -5.0);
    let point = sk.add_point(20.0, -5.0);
    let circle = sk.add_circle(20.0, 0.0, 5.0);
    sk.add_constraint(Coincident(PointRef::LineEnd(line), PointRef::Point(point)));
    sk.add_constraint(Tangent { circle, line });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert_eq!(
        r.iterations, 0,
        "the drawn pose is the solution: residual {}",
        r.residual
    );
    near(
        sk.point_coords(PointRef::Point(point)),
        (20.0, -5.0),
        1e-12,
        "point",
    );

    // The consumer family itself: a straight slot, four joins at once,
    // plus the centre line and its midpoint.
    let h = 5.0;
    let mut sk = Sketch::new();
    let l1 = sk.add_line(0.0, -h, 20.0, -h);
    let l2 = sk.add_line(20.0, h, 0.0, h);
    let a1 = sk.add_arc(
        20.0,
        0.0,
        h,
        -std::f64::consts::FRAC_PI_2,
        std::f64::consts::FRAC_PI_2,
    );
    let a0 = sk.add_arc(
        0.0,
        0.0,
        h,
        std::f64::consts::FRAC_PI_2,
        PI + std::f64::consts::FRAC_PI_2,
    );
    let axis = sk.add_line(0.0, 0.0, 20.0, 0.0);
    let mid = sk.add_point(10.0, 0.0);
    for (p1, p2) in [
        (PointRef::LineEnd(l1), PointRef::ArcStart(a1)),
        (PointRef::LineStart(l1), PointRef::ArcEnd(a0)),
        (PointRef::LineStart(l2), PointRef::ArcEnd(a1)),
        (PointRef::LineEnd(l2), PointRef::ArcStart(a0)),
        (PointRef::LineStart(axis), PointRef::Center(a0)),
        (PointRef::LineEnd(axis), PointRef::Center(a1)),
    ] {
        sk.add_constraint(Coincident(p1, p2));
    }
    for (line, circle) in [(l1, a1), (l2, a1), (l1, a0), (l2, a0)] {
        sk.add_constraint(Tangent { circle, line });
    }
    sk.add_constraint(EqualRadius(a0, a1));
    sk.add_constraint(Midpoint {
        point: PointRef::Point(mid),
        line: axis,
    });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert_eq!(
        r.iterations, 0,
        "the drawn slot is the solution: residual {}",
        r.residual
    );
    near(
        sk.point_coords(PointRef::Center(a0)),
        (0.0, 0.0),
        1e-12,
        "cap centre",
    );
    near(
        sk.point_coords(PointRef::Center(a1)),
        (20.0, 0.0),
        1e-12,
        "cap centre",
    );
    near(
        sk.point_coords(PointRef::Point(mid)),
        (10.0, 0.0),
        1e-12,
        "midpoint",
    );
}

#[test]
fn a_line_tangent_at_a_contact_is_tangent_as_by_the_distance() {
    // From a held point outside, of given length; the contact is free to
    // be where the tangency puts it.
    let build = |by_contact: bool| {
        let mut sk = Sketch::new();
        let circle = sk.add_circle(5.0, 0.0, 2.0);
        sk.fix_entity(circle);
        let line = sk.add_line(0.0, 0.0, 8.0, 4.0);
        sk.add_constraint(Fixed {
            point: PointRef::LineStart(line),
            x: 0.0,
            y: 0.0,
        });
        sk.add_constraint(LineLength { line, length: 8.0 });
        if by_contact {
            let c = sk.add_contact(circle, (4.5, 2.2));
            sk.add_constraint(PointOnLine {
                point: PointRef::OnCurve(c),
                line,
            });
            sk.add_constraint(TangentAt {
                a: PointRef::OnCurve(c),
                b: PointRef::LineStart(line),
            });
        } else {
            sk.add_constraint(Tangent { circle, line });
        }
        (sk, line)
    };
    let (mut at_contact, line) = build(true);
    solves_determined(&mut at_contact, 6, "at a contact");
    let (mut by_distance, same) = build(false);
    assert!(by_distance.solve().converged);
    let (a, b) = (
        at_contact.point_coords(PointRef::LineEnd(line)),
        by_distance.point_coords(PointRef::LineEnd(same)),
    );
    assert!((a - b).length() < 1e-8, "{a} {b}");
    // sin of the angle to the axis is 2/5.
    assert!((a.y - 8.0 * 0.4).abs() < 1e-9, "{a}");
}

#[test]
fn circles_tangent_at_a_shared_contact_keep_the_side_they_are_drawn_on() {
    for outside in [true, false] {
        let mut sk = Sketch::new();
        let big = sk.add_circle(0.0, 0.0, 3.0);
        sk.fix_entity(big);
        let x = if outside { 4.2 } else { 1.8 };
        let small = sk.add_circle(x, 0.3, 1.0);
        let a = sk.add_contact(big, (3.0, 0.2));
        let b = sk.add_contact(small, (3.0, 0.2));
        let (a, b) = (PointRef::OnCurve(a), PointRef::OnCurve(b));
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
        let radius = sk.add_constraint(Radius {
            circle: small,
            radius: 1.0,
        });
        for r in [1.0, 2.0, 0.5] {
            sk.set_constraint_value(radius, r);
            let solved = sk.solve();
            assert_eq!(solved.status, SolveStatus::Converged, "{outside} {r}");
            let apart = sk.point_coords(PointRef::Center(small)).length();
            let want = if outside { 3.0 + r } else { 3.0 - r };
            assert!((apart - want).abs() < 1e-9, "{outside} {r}: {apart}");
        }
    }
}

#[test]
fn a_line_normal_to_a_circle_runs_through_its_centre() {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(1.0, 1.0, 2.0);
    sk.fix_entity(circle);
    let c = sk.add_contact(circle, (3.0, 2.0));
    let line = sk.add_line(2.9, 1.8, 6.0, 3.0);
    sk.add_constraint(Coincident(PointRef::LineStart(line), PointRef::OnCurve(c)));
    sk.add_constraint(NormalAt {
        a: PointRef::OnCurve(c),
        b: PointRef::LineStart(line),
    });
    sk.add_constraint(DistanceY {
        p1: PointRef::LineStart(line),
        p2: PointRef::Center(circle),
        distance: 1.0,
    });
    sk.add_constraint(LineLength { line, length: 3.0 });
    solves_determined(&mut sk, 8, "normal");
    // At the height 1 above the centre: 30 degrees round, 3 further out.
    let out = DVec2::from_angle(PI / 6.0);
    near(
        sk.point_coords(PointRef::LineEnd(line)),
        (DVec2::ONE + out * 5.0).into(),
        1e-9,
        "end",
    );
}

#[test]
fn an_angle_at_a_point_is_driven_like_one_between_lines() {
    // A line from a contact held at 40 degrees round the circle, at an
    // angle to the tangent there: from each of ten angles to every other.
    let degrees = [
        10.0, 45.0, 80.0, 100.0, 135.0, 170.0, 190.0, 225.0, 280.0, 350.0,
    ];
    for from in degrees {
        for to in degrees {
            let mut sk = Sketch::new();
            let circle = sk.add_circle(0.0, 0.0, 2.0);
            sk.fix_entity(circle);
            let place = 40f64.to_radians();
            let at = DVec2::from_angle(place) * 2.0;
            let c = sk.add_contact(circle, at);
            sk.fix_entity(c);
            let end = at + DVec2::from_angle(place + FRAC_PI_2 + f64::to_radians(from)) * 3.0;
            let line = sk.add_line(at.x, at.y, end.x, end.y);
            let (a, b) = (PointRef::OnCurve(c), PointRef::LineStart(line));
            sk.add_constraint(Coincident(b, a));
            sk.add_constraint(LineLength { line, length: 3.0 });
            let angle = sk.add_constraint(AngleAt {
                a,
                b,
                angle_rad: f64::to_radians(from),
            });
            assert!(sk.solve().converged, "{from}");
            sk.set_constraint_value(angle, f64::to_radians(to));
            let r = sk.solve();
            assert_eq!(r.status, SolveStatus::Converged, "{from} to {to}");
            let off = sk.measure(angle).unwrap() - f64::to_radians(to);
            assert!(
                (off.sin().atan2(off.cos())).abs() < 1e-9,
                "{from} to {to}: off by {off}"
            );
        }
    }
}

#[test]
fn a_line_turned_round_at_its_contact_is_another_branch() {
    // Tangent at the top of the circle, or normal at its right, and the end
    // of the line driven to the other side of its start in one solve: the
    // relation holds either way round, and the line has been turned over.
    for tangent in [true, false] {
        let mut sk = Sketch::new();
        let circle = sk.add_circle(0.0, 0.0, 2.0);
        sk.fix_entity(circle);
        let start = if tangent { (0.0, 2.0) } else { (2.0, 0.0) };
        let c = sk.add_contact(circle, start);
        sk.fix_entity(c);
        let line = sk.add_line(start.0, start.1, start.0 + 3.0, start.1 + 0.1);
        let (a, b) = (PointRef::OnCurve(c), PointRef::LineStart(line));
        sk.add_constraint(Coincident(b, a));
        sk.add_constraint(if tangent {
            TangentAt { a, b }
        } else {
            NormalAt { a, b }
        });
        let along = sk.add_constraint(DistanceX {
            p1: PointRef::LineEnd(line),
            p2: b,
            distance: 3.0,
        });
        assert_eq!(sk.solve().status, SolveStatus::Converged, "{tangent}");
        for (value, status) in [
            (5.0, SolveStatus::Converged),
            (-2.0, SolveStatus::BranchFlip),
        ] {
            sk.set_constraint_value(along, value);
            // A localized solve takes the change as it is, with no walk.
            let r = sk.solve_selected(None);
            assert_eq!(r.status, status, "{tangent}, {value}");
            assert!(r.converged);
            let end = sk.point_coords(PointRef::LineEnd(line));
            near(end, (start.0 + value, start.1), 1e-9, "end");
        }
    }
}

#[test]
fn a_contact_taken_to_the_top_of_its_circle_comes_back_the_way_it_went() {
    // Its height at most the radius: at the top the height does not change
    // to first order, and the plain Newton step back down is tens of
    // thousands of radians. The same a thousand times smaller, where a
    // step along the contact is taken in units of the drawing's size
    // (C-71), and the most it may turn by with it.
    for s in [1.0, 1e-3] {
        let mut sk = Sketch::new();
        let circle = sk.add_circle(0.0, 0.0, 2.0 * s);
        sk.fix_entity(circle);
        let c = sk.add_contact(circle, (3.0 * s, s));
        let height = sk.add_constraint(DistanceY {
            p1: PointRef::OnCurve(c),
            p2: PointRef::Center(circle),
            distance: s,
        });
        assert!(sk.solve().converged);
        let start = sk.params_snapshot();
        assert!((sk.entity_params(c)[0] - PI / 6.0).abs() < 1e-12);
        for path in [vec![2.0], vec![1.5, 1.9, 2.0, 1.9], vec![2.0, -2.0]] {
            for &value in path.iter().chain([&1.0]) {
                sk.set_constraint_value(height, value * s);
                let r = sk.solve();
                assert!(r.converged, "{s}: {path:?} at {value}");
                let t = sk.entity_params(c)[0];
                assert!(t.abs() < PI, "{s}: {path:?} at {value}: turned to {t}");
            }
            let drift = (sk.params_snapshot()[3] - start[3]).abs();
            assert!(drift < 1e-9, "{s}: {path:?}: back off by {drift}");
        }
    }
}

/// Each size (one, and a thousandth: see the test above) and each end and way
/// of an arc.
fn sizes_and_sides() -> impl Iterator<Item = (f64, bool, bool)> {
    [1.0, 1e-3].into_iter().flat_map(|s| {
        [false, true]
            .into_iter()
            .flat_map(move |at_end| [false, true].map(|upright| (s, at_end, upright)))
    })
}

/// The same of the ends of an arc, which stores their angles.
#[test]
fn an_arc_end_taken_to_the_top_of_its_circle_comes_back_the_way_it_went() {
    for (s, at_end, upright) in sizes_and_sides() {
        let mut sk = Sketch::new();
        let angles = if at_end { (-2.0, 0.6) } else { (0.6, 3.5) };
        let arc = sk.add_arc(s, -3.0 * s, 2.0 * s, angles.0, angles.1);
        for k in [0, 1, 2, if at_end { 3 } else { 4 }] {
            sk.fix_param(sk.entities[arc].param(k));
        }
        let (p1, p2, angle) = if at_end {
            (PointRef::ArcEnd(arc), PointRef::Center(arc), 4)
        } else {
            (PointRef::ArcStart(arc), PointRef::Center(arc), 3)
        };
        let (distance, driven) = if upright {
            let distance = 2.0 * s * 0.6f64.sin();
            (distance, DistanceY { p1, p2, distance })
        } else {
            let distance = 2.0 * s * 0.6f64.cos();
            (distance, DistanceX { p1, p2, distance })
        };
        let driven = sk.add_constraint(driven);
        assert!(sk.solve().converged);
        for path in [vec![2.0], vec![1.9, 2.0, 1.9], vec![2.0, -2.0]] {
            let path: Vec<f64> = path.iter().map(|v| v * s).collect();
            for &value in path.iter().chain([&distance]) {
                let what = format!("{s}: at_end {at_end}, upright {upright}, {path:?} at {value}");
                sk.set_constraint_value(driven, value);
                assert!(sk.solve().converged, "{what}");
                let t = sk.entity_params(arc)[angle];
                assert!(t.abs() < 4.0, "{what}: turned to {t}");
            }
            let t = sk.entity_params(arc)[angle];
            // Over the top the place with the same height, or x, on the
            // other side is as good; a full turn on is not.
            let mirrored = if upright { PI - 0.6 } else { -0.6 };
            assert!(
                (t - 0.6).abs() < 1e-9 || (t - mirrored).abs() < 1e-9,
                "{s}: at_end {at_end}, upright {upright}, {path:?}: back at {t}"
            );
        }
    }
}

#[test]
fn a_contact_moved_to_another_curve_is_solved_there() {
    // The entity list is public: a host may hang a contact on another
    // curve, and what a solve kept of the structure has to go with that.
    let mut sk = Sketch::new();
    let one = sk.add_circle(0.0, 0.0, 2.0);
    let other = sk.add_circle(20.0, 0.0, 3.0);
    for (circle, radius) in [(one, 2.0), (other, 3.0)] {
        sk.add_constraint(Radius { circle, radius });
    }
    let c = sk.add_contact(one, (2.0, 0.0));
    sk.add_constraint(Fixed {
        point: PointRef::OnCurve(c),
        x: 2.5,
        y: 0.5,
    });
    assert!(sk.solve().converged);
    let kept = sk.entity_params(one).to_vec();
    sk.entities[c].on = Some(other);
    assert!(sk.solve().converged);
    assert_eq!(sk.entity_params(one), kept);
    near(
        sk.point_coords(PointRef::OnCurve(c)),
        (2.5, 0.5),
        1e-9,
        "contact",
    );
    let off = sk.point_coords(PointRef::Center(other)) - DVec2::new(2.5, 0.5);
    assert!((off.length() - 3.0).abs() < 1e-9, "{off}");
}

#[test]
fn a_drift_slides_a_contact_by_a_length() {
    // Whatever the size of the curve: a fraction of a long line or an
    // angle of a large circle is a long way.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 1000.0, 0.0);
    let circle = sk.add_circle(0.0, 0.0, 500.0);
    let small = sk.add_circle(0.0, 0.0, 0.5);
    let curves = [line, circle, small];
    for e in curves {
        sk.fix_entity(e);
    }
    let contacts = curves.map(|e| sk.add_contact(e, (300.0, 1.0)));
    let before = contacts.map(|c| sk.point_coords(PointRef::OnCurve(c)));
    sk.drift_free_params(0.1, 7);
    for (c, was) in contacts.into_iter().zip(before) {
        let moved = (sk.point_coords(PointRef::OnCurve(c)) - was).length();
        assert!(moved > 1e-4 && moved <= 0.1, "{c}: {moved}");
    }
}

#[test]
fn a_tangency_sees_a_contact_put_the_line_on_the_circle() {
    // `Tangent` with the line's start held to a contact on the circle: the
    // double root it would be by its own equation (see tests/tangency.rs).
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 2.0);
    sk.fix_entity(circle);
    let line = sk.add_line(0.2, 1.9, 3.1, 2.1);
    let c = sk.add_contact(circle, (0.2, 1.9));
    sk.add_constraint(Coincident(PointRef::LineStart(line), PointRef::OnCurve(c)));
    sk.add_constraint(Tangent { circle, line });
    sk.add_constraint(Horizontal(line));
    sk.add_constraint(LineLength { line, length: 3.0 });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.iterations <= 6, "{} iterations", r.iterations);
    near(
        sk.point_coords(PointRef::LineStart(line)),
        (0.0, 2.0),
        1e-11,
        "start",
    );
    assert_eq!(sk.diagnose().dof, 0);
}

#[test]
fn the_ends_do_not_stop_a_contact_and_it_says_so() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 0.0);
    let arc = sk.add_arc(0.0, 5.0, 2.0, -PI, 0.0);
    sk.fix_entity(line);
    sk.fix_entity(arc);
    let cases = [(line, 1.0, 6.0), (arc, 0.5, -1.0)];
    for (curve, inside, value) in cases {
        let c = sk.add_contact(curve, (inside, 0.0));
        assert!(sk.is_contact_between_ends(c));
        // Drive the line's contact past its end along x, the arc's above
        // the centre of its lower half.
        let held = sk.add_point(0.0, 5.0);
        sk.fix_entity(held);
        let (p1, p2) = (PointRef::OnCurve(c), PointRef::Point(held));
        sk.add_constraint(if curve == line {
            DistanceX {
                p1,
                p2,
                distance: value,
            }
        } else {
            DistanceY {
                p1,
                p2,
                distance: -value,
            }
        });
        assert!(sk.solve().converged);
        assert!(!sk.is_contact_between_ends(c));
        let at = sk.point_coords(PointRef::OnCurve(c));
        assert!(off_curve(&sk, curve, at) < 1e-10, "{at}");
    }
    assert!(!sk.is_contact_between_ends(line));
}

#[test]
fn removing_a_curve_takes_its_contacts_and_what_holds_them() {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 2.0);
    let line = sk.add_line(0.0, 0.0, 1.0, 5.0);
    let on_circle = sk.add_contact(circle, (1.0, 2.0));
    let on_line = sk.add_contact(line, (1.0, 2.0));
    let joined = sk.add_constraint(Coincident(
        PointRef::OnCurve(on_circle),
        PointRef::OnCurve(on_line),
    ));
    let level = sk.add_constraint(Horizontal(line));
    let before = sk.diagnose().dof;
    assert_eq!(sk.remove_entity(circle), vec![joined]);
    assert!(sk.is_entity_removed(on_circle));
    assert!(!sk.is_entity_removed(on_line));
    assert!(sk.validate().is_ok());
    // The circle's three and its contact's one go, the two equations with
    // them.
    assert_eq!(sk.diagnose().dof, before - 4 + 2);
    // A contact can go by itself, and leaves its curve.
    assert_eq!(sk.remove_entity(on_line), Vec::<usize>::new());
    assert!(!sk.is_entity_removed(line));
    assert_eq!(sk.remove_entity(line), vec![level]);
}

#[cfg(feature = "serde")]
#[test]
fn the_model_check_names_a_contact_without_a_curve_and_a_point_without_a_direction() {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 2.0);
    let p = sk.add_point(1.0, 1.0);
    let c = sk.add_contact(circle, (1.0, 1.0));
    // (What `add_constraint` refuses, a file can hold.)
    let at_point = unchecked(
        &mut sk,
        TangentAt {
            a: PointRef::OnCurve(c),
            b: PointRef::Point(p),
        },
    );
    let at_centre = unchecked(
        &mut sk,
        NormalAt {
            a: PointRef::Center(circle),
            b: PointRef::OnCurve(c),
        },
    );
    // The contact, but not by the reference that says it is on its curve
    // (what `c.into()` gives): it would be met whatever the curves do.
    let by_index = unchecked(
        &mut sk,
        TangentAt {
            a: PointRef::Point(c),
            b: PointRef::OnCurve(c),
        },
    );
    let errors = sk.validate().unwrap_err();
    let wrong = |constraint, entity, found| SketchError::WrongEntityKind {
        constraint,
        entity,
        found,
        expected: &[],
    };
    assert_eq!(
        errors,
        vec![
            wrong(at_point, p, EntityKind::Point),
            wrong(at_centre, circle, EntityKind::Circle),
            wrong(by_index, c, EntityKind::Contact),
        ]
    );
    assert!(errors[0].to_string().ends_with("that is on no curve"));
    for constraint in [at_point, at_centre, by_index] {
        sk.remove_constraint(constraint);
    }
    for on in [None, Some(p), Some(c), Some(99)] {
        sk.entities[c].on = on;
        assert_eq!(
            sk.validate().unwrap_err(),
            vec![SketchError::ContactWithoutCurve { contact: c }],
            "{on:?}"
        );
    }
}

#[test]
#[should_panic(expected = "not a curve")]
fn a_contact_needs_a_curve() {
    let mut sk = Sketch::new();
    let p = sk.add_point(0.0, 0.0);
    sk.add_contact(p, (1.0, 1.0));
}

#[test]
fn a_probe_knows_a_second_contact_at_the_same_place_adds_nothing_new() {
    let (mut sk, [bottom, arc, _]) = fillet(0.1);
    assert!(sk.solve().converged);
    let probe = sk.what_if();
    let joint = TangentAt {
        a: PointRef::LineStart(bottom),
        b: PointRef::ArcStart(arc),
    };
    assert_eq!(probe.would_add(&joint).verdict, Verdict::Redundant);
    let bent = AngleAt {
        a: PointRef::LineStart(bottom),
        b: PointRef::ArcStart(arc),
        angle_rad: 0.3,
    };
    assert_eq!(probe.would_add(&bent).verdict, Verdict::Conflicting);
    drop(probe);
    // A contact is one freedom, and one dimension takes it.
    let c = sk.add_contact(arc, (6.5, 0.7));
    assert_eq!(sk.diagnose().dof, 1);
    let suggested = sk.auto_dimensions(Some(PointRef::LineStart(bottom)));
    assert_eq!(suggested.len(), 1, "{suggested:?}");
    let DistanceX { p1, .. } = suggested[0] else {
        panic!("{suggested:?}");
    };
    assert_eq!(p1, PointRef::OnCurve(c));
    let verdict = sk.what_if().would_add(&suggested[0]).verdict;
    assert_eq!(verdict, Verdict::Independent);
}

#[test]
fn the_curve_of_a_contact_answers_for_what_is_asked_of_the_contact() {
    // A point cannot be both at the origin and on a held circle that does
    // not pass through it: the circle is in the conflict with its contact.
    let mut sk = Sketch::new();
    let circle = sk.add_circle(5.0, 0.0, 1.0);
    sk.fix_entity(circle);
    let c = sk.add_contact(circle, (4.0, 0.0));
    sk.add_constraint(Fixed {
        point: PointRef::OnCurve(c),
        x: 0.0,
        y: 0.0,
    });
    assert!(!sk.solve().converged);
    let status = sk.status();
    assert_eq!(status.entities[c], status.entities[circle]);
    assert_ne!(status.entities[c], Some(EntityStatus::WellDefined));
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1);
    assert_eq!(conflicts[0].constraints, vec![0]);
}

#[test]
fn a_dragged_point_follows_a_contact_as_it_does_the_curve_itself() {
    // The same drag with the point held by `PointOnLine` / `PointOnCircle`:
    // one equation and no unknown of its own, the same motion.
    let mut by_contact = Sketch::new();
    let mut by_curve = Sketch::new();
    let curves = held_curves(&mut by_contact);
    held_curves(&mut by_curve);
    for (curve, name) in curves {
        let contact = by_contact.add_contact(curve, (1.0, 1.5));
        let at = by_contact.point_coords(PointRef::OnCurve(contact));
        let p = by_contact.add_point(at.x, at.y);
        let q = by_curve.add_point(at.x, at.y);
        by_contact.add_constraint(Coincident(PointRef::Point(p), PointRef::OnCurve(contact)));
        let point = PointRef::Point(q);
        by_curve.add_constraint(if name == "line" {
            PointOnLine { point, line: curve }
        } else {
            PointOnCircle {
                point,
                circle: curve,
            }
        });
        let one = by_contact.begin_drag(&[PointRef::Point(p)]);
        let other = by_curve.begin_drag(&[point]);
        for k in 1..=40 {
            let cursor = at + DVec2::new(0.05 * k as f64, -0.03 * k as f64);
            let frame = by_contact.drag_to(&one, &[cursor.into()]);
            by_curve.drag_to(&other, &[cursor.into()]);
            assert_eq!(frame.status, SolveStatus::Converged, "{name}, frame {k}");
            let (a, b) = (
                by_contact.point_coords(PointRef::Point(p)),
                by_curve.point_coords(point),
            );
            assert!(off_curve(&by_contact, curve, a) < 1e-9, "{name}, frame {k}");
            assert!((a - b).length() < 1e-6, "{name}, frame {k}: {a} {b}");
        }
        assert!(by_contact.end_drag(one).converged);
        by_curve.end_drag(other);
    }
}

#[cfg(feature = "serde")]
#[test]
fn a_contact_is_stored_and_read_back() {
    let (mut sk, [_, arc, _]) = fillet(0.1);
    let c = sk.add_contact(arc, (6.5, 0.7));
    sk.add_constraint(AngleAt {
        a: PointRef::OnCurve(c),
        b: PointRef::ArcStart(arc),
        angle_rad: -0.4,
    });
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&text).unwrap();
    assert_eq!(back.entities[c].on, Some(arc));
    assert!(sk.solve().converged && back.solve().converged);
    assert_eq!(sk.params_snapshot(), back.params_snapshot());
    // A sketch stored before there were contacts has no `on` to read.
    let old = text.replace("\"on\":null,", "").replace(",\"on\":null", "");
    assert!(old.len() < text.len());
    assert!(serde_json::from_str::<Sketch>(&old).is_ok());
}
