//! A three-point angle (`Constraint::PointAngle`) and an arc's central angle
//! (`Constraint::ArcAngle`): the two angle dimensions of a sketcher that need
//! no line drawn for them.

use std::f64::consts::{FRAC_PI_3, TAU};

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::Sketch;
use glam::DVec2;

/// A point held 2 from a vertex and at 60° from a ray through it, the vertex
/// and the ray's point held: placed there and defined; the angle measured,
/// changed and met; flipped, it is on the ray against the angle, and back.
#[test]
fn a_three_point_angle_places_a_point() {
    let mut sk = Sketch::new();
    let v = sk.add_point(0.0, 0.0);
    let a = sk.add_point(2.0, 0.0);
    let b = sk.add_point(1.2, 1.5);
    sk.fix_entity(v);
    sk.fix_entity(a);
    let (v, a, b) = (PointRef::Point(v), PointRef::Point(a), PointRef::Point(b));
    sk.add_constraint(Constraint::point_distance(v, b, 2.0));
    let angle = sk.add_constraint(Constraint::PointAngle {
        a,
        vertex: v,
        b,
        angle_rad: FRAC_PI_3,
    });
    assert!(sk.solve().converged);
    let at = |sk: &Sketch| sk.point_coords(b);
    assert!(
        (at(&sk) - DVec2::new(1.0, 3.0_f64.sqrt())).length() < 1e-9,
        "{}",
        at(&sk)
    );
    assert_eq!(sk.dof(), 0);
    assert!((sk.measure(angle).unwrap() - FRAC_PI_3).abs() < 1e-12);
    // Another angle, past a quarter turn.
    assert!(sk.set_constraint_value(angle, 2.5));
    assert!(sk.solve().converged);
    let on_ray = 2.0 * DVec2::from_angle(2.5);
    assert!((at(&sk) - on_ray).length() < 1e-9, "{}", at(&sk));
    // The other side: on the ray against the angle, and back.
    assert!(sk.flip(angle).expect("an angle has a side").converged);
    assert!((at(&sk) + on_ray).length() < 1e-9, "{}", at(&sk));
    assert!(sk.solve().converged, "and it stays there");
    assert!((at(&sk) + on_ray).length() < 1e-9);
    assert!(sk.flip(angle).unwrap().converged);
    assert!((at(&sk) - on_ray).length() < 1e-9);
}

/// An arc about a held centre, of a held radius and start: its central angle
/// sets where it ends, past half a turn too; an arc drawn a whole turn more
/// meets it as it is; and stated as a three-point angle at its centre, the
/// same angle is redundant.
#[test]
fn an_arc_sweeps_its_central_angle() {
    let build = |end: f64| {
        let mut sk = Sketch::new();
        let arc = sk.add_arc(0.0, 0.0, 2.0, 0.3, end);
        sk.add_constraint(Constraint::fix_point(PointRef::Center(arc), 0.0, 0.0));
        sk.add_constraint(Constraint::Radius {
            circle: arc,
            radius: 2.0,
        });
        let start = 2.0 * DVec2::from_angle(0.3);
        sk.add_constraint(Constraint::fix_point(
            PointRef::ArcStart(arc),
            start.x,
            start.y,
        ));
        let sweep = sk.add_constraint(Constraint::ArcAngle {
            arc,
            angle_rad: 2.0,
        });
        (sk, arc, sweep)
    };
    let (mut sk, arc, sweep) = build(1.2);
    assert!(sk.solve().converged);
    let ends = |sk: &Sketch| {
        let p = sk.entity_params(arc);
        (p[3], p[4])
    };
    let (start, end) = ends(&sk);
    assert!((end - start - 2.0).abs() < 1e-9, "{start} {end}");
    assert_eq!(sk.dof(), 0);
    assert!((sk.measure(sweep).unwrap() - 2.0).abs() < 1e-9);
    // Past half a turn.
    assert!(sk.set_constraint_value(sweep, 4.5));
    assert!(sk.solve().converged);
    assert!((sk.measure(sweep).unwrap() - 4.5).abs() < 1e-9);
    let end_point = sk.point_coords(PointRef::ArcEnd(arc));
    assert!((end_point - 2.0 * DVec2::from_angle(0.3 + 4.5)).length() < 1e-9);
    // Drawn a whole turn more, it is met where it stands.
    let (mut wound, _, sweep) = build(0.3 + 2.0 + TAU);
    let r = wound.solve();
    assert!(r.converged && r.iterations == 0, "{r:?}");
    assert!((wound.measure(sweep).unwrap() - 2.0).abs() < 1e-12);
    // The same as a three-point angle at the centre.
    let (mut sk, arc, _) = build(1.2);
    assert!(sk.solve().converged);
    let copy = sk.add_constraint(Constraint::PointAngle {
        a: PointRef::ArcStart(arc),
        vertex: PointRef::Center(arc),
        b: PointRef::ArcEnd(arc),
        angle_rad: 2.0,
    });
    let d = sk.diagnose();
    assert!(
        d.redundant.contains(&copy) && d.conflicting.is_empty(),
        "{d:?}"
    );
}
