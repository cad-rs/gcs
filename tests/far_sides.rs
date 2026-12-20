//! Distances to the far side of a circle (C-68): a drawing measures a
//! distance to either side of a hole (Onshape's dimensions do), and gcs's
//! distances of a point, a line and a circle to a circle take the far side
//! of each circle too.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::Sketch;
use glam::DVec2;

/// The distance between the points of two circles on the line through their
/// centres, each at `a·r` from its centre along the way from the first
/// centre to the second: what a distance between them measures.
fn between(c1: DVec2, r1: f64, a1: f64, c2: DVec2, r2: f64, a2: f64) -> f64 {
    let u = (c2 - c1).normalize();
    ((c2 + a2 * r2 * u) - (c1 + a1 * r1 * u)).length()
}

#[test]
fn a_point_and_a_line_measure_to_the_far_side_of_a_circle() {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(1.0, 2.0, 3.0);
    let point = sk.add_point(9.0, 8.0);
    let line = sk.add_line(-5.0, -4.0, 5.0, -4.0);
    let to_point = sk.add_constraint(Constraint::PointCircleDistance {
        point: PointRef::Point(point),
        circle,
        distance: 13.0,
        far: true,
    });
    let to_line = sk.add_constraint(Constraint::CircleLineDistance {
        circle,
        line,
        left: true,
        distance: 9.0,
        far: true,
    });
    // The point is 10 from the centre, so 13 from the far side; the line 6
    // below the centre, so 9 from the far side of the circle.
    assert!((sk.measure(to_point).unwrap() - 13.0).abs() < 1e-12);
    assert!((sk.measure(to_line).unwrap() - 9.0).abs() < 1e-12);
    // Asked for more, the point goes out and the line away.
    sk.set_constraint_value(to_point, 15.0);
    sk.set_constraint_value(to_line, 10.0);
    sk.fix_entity(circle);
    assert!(sk.solve().converged);
    let centre = DVec2::new(1.0, 2.0);
    let at = sk.point_coords(PointRef::Point(point));
    assert!(((at - centre).length() - 12.0).abs() < 1e-9);
    assert!((sk.measure(to_line).unwrap() - 10.0).abs() < 1e-9);
}

#[test]
fn two_circles_measure_between_the_sides_asked_for() {
    // Outside one another, and one inside the other each way round.
    for (c1, r1, c2, r2) in [
        (DVec2::new(0.0, 0.0), 2.0_f64, DVec2::new(7.0, 1.0), 1.5_f64),
        (DVec2::new(0.0, 0.0), 5.0, DVec2::new(1.0, 0.5), 1.0),
        (DVec2::new(0.3, -0.2), 1.0, DVec2::new(1.0, 0.5), 6.0),
    ] {
        let external = (c2 - c1).length() >= r1.max(r2);
        let inner_first = r1 < r2;
        for far1 in [false, true] {
            for far2 in [false, true] {
                let mut sk = Sketch::new();
                let a = sk.add_circle(c1.x, c1.y, r1);
                let b = sk.add_circle(c2.x, c2.y, r2);
                let k = sk.add_constraint(Constraint::CircleCircleDistance {
                    c1: a,
                    c2: b,
                    external,
                    distance: 1.0,
                    far1,
                    far2,
                });
                // The near sides: facing each other when apart; inside, the
                // inner circle's side away from the outer centre and the
                // outer wall beyond it. A far side is the opposite point.
                let (n1, n2) = if external {
                    (1.0, -1.0)
                } else if inner_first {
                    (-1.0, -1.0)
                } else {
                    (1.0, 1.0)
                };
                let a1 = if far1 { -n1 } else { n1 };
                let a2 = if far2 { -n2 } else { n2 };
                let want = between(c1, r1, a1, c2, r2, a2);
                let is = sk.measure(k).unwrap();
                assert!(
                    (is - want).abs() < 1e-12,
                    "{external} {far1} {far2}: {is} not {want}"
                );
                // And it is solved for: the second circle moves to it.
                sk.fix_entity(a);
                sk.set_constraint_value(k, want + 0.25);
                assert!(sk.solve().converged, "{external} {far1} {far2}");
                assert!((sk.measure(k).unwrap() - want - 0.25).abs() < 1e-9);
            }
        }
    }
}

#[cfg(feature = "serde")]
#[test]
fn a_near_side_is_written_and_read_as_before() {
    let near = Constraint::CircleCircleDistance {
        c1: 0,
        c2: 1,
        external: true,
        distance: 1.0,
        far1: false,
        far2: false,
    };
    let text = serde_json::to_string(&near).unwrap();
    assert!(!text.contains("far"), "{text}");
    let back: Constraint = serde_json::from_str(&text).unwrap();
    assert!(matches!(
        back,
        Constraint::CircleCircleDistance {
            external: true,
            far1: false,
            far2: false,
            ..
        }
    ));
    let far: Constraint = serde_json::from_str(
        r#"{"PointCircleDistance":{"point":{"Point":0},"circle":1,"distance":2.0,"far":true}}"#,
    )
    .unwrap();
    assert!(matches!(
        far,
        Constraint::PointCircleDistance { far: true, .. }
    ));
}
