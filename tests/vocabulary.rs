//! The everyday relations of a sketcher that are neither a coincidence nor a
//! plain length: distances from lines and circles, alignment of points and
//! lines, ratios and equal angles, the middle of an arc.

use std::f64::consts::{FRAC_PI_2, PI};

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, PointRef};
use gcs::{Constraint, Sketch, SketchError, SolveStatus};
use glam::DVec2;

fn near(a: DVec2, b: DVec2, what: &str) {
    assert!((a - b).length() < 1e-9, "{what}: {a} not {b}");
}

/// Solves in at most `steps`, and reads every dimension back at its value.
fn solve(sk: &mut Sketch, steps: usize, what: &str) {
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged, "{what}");
    assert!(r.iterations <= steps, "{what}: {} iterations", r.iterations);
    for c in 0..sk.constraints_len() {
        if let Some(value) = sk.constraint_value(c) {
            let measured = sk.measure(c).unwrap();
            assert!(
                (measured - value).abs() < 1e-8,
                "{what}: {c} measures {measured}, not {value}"
            );
        }
    }
}

/// A held line along a direction that is no axis, with its unit normal to
/// the left.
fn held_line(sk: &mut Sketch) -> (EntityId, DVec2) {
    let line = sk.add_line(1.0, 1.0, 9.0, 7.0);
    sk.fix_entity(line);
    (line, DVec2::new(-0.6, 0.8))
}

#[test]
fn a_point_is_a_distance_to_the_left_or_the_right_of_a_line() {
    let mut sk = Sketch::new();
    let (line, left) = held_line(&mut sk);
    // Drawn on the left, then on the line, then on the right: the sign says
    // where it goes, and nothing moves it along the line.
    for side in [2.0, 0.0, -3.0] {
        let foot = DVec2::new(5.0, 4.0);
        let at = foot + left * side;
        let p = sk.add_point(at.x, at.y);
        let c = sk.add_constraint(PointLineDistance {
            point: PointRef::Point(p),
            line,
            distance: 1.5,
        });
        for distance in [1.5, -1.5, 0.0, 4.0] {
            sk.set_constraint_value(c, distance);
            solve(&mut sk, 2, &format!("from {side} to {distance}"));
            near(
                sk.point_coords(PointRef::Point(p)),
                foot + left * distance,
                "point",
            );
        }
    }
}

#[test]
fn parallel_lines_are_a_distance_apart() {
    // The combination the documentation gives: parallel, and the start of
    // one from the other.
    let mut sk = Sketch::new();
    let (line, left) = held_line(&mut sk);
    let other = sk.add_line(0.0, 3.0, 5.0, 7.5);
    sk.add_constraint(Parallel(line, other));
    sk.add_constraint(PointLineDistance {
        point: PointRef::LineStart(other),
        line,
        distance: 2.0,
    });
    solve(&mut sk, 8, "apart");
    for end in [PointRef::LineStart(other), PointRef::LineEnd(other)] {
        let off = (sk.point_coords(end) - DVec2::ONE).dot(left);
        assert!((off - 2.0).abs() < 1e-9, "{off}");
    }
    // Two freedoms of four are left.
    assert_eq!(sk.diagnose().dof, 2);
}

#[test]
fn a_circle_keeps_its_gap_from_a_line_on_its_side() {
    for left in [true, false] {
        let mut sk = Sketch::new();
        let (line, normal) = held_line(&mut sk);
        let side = if left { normal } else { -normal };
        let at = DVec2::new(5.0, 4.0) + side * 4.0;
        let circle = sk.add_circle(at.x, at.y, 1.2);
        let radius = sk.add_constraint(Radius {
            circle,
            radius: 1.0,
        });
        let gap = sk.add_constraint(CircleLineDistance {
            circle,
            line,
            left,
            distance: 2.0,
            far: false,
        });
        // A larger circle has its centre further off; a gap of less than
        // nothing is an overlap.
        for (r, d) in [(1.0, 2.0), (3.0, 2.0), (3.0, 0.0), (1.0, -0.5)] {
            sk.set_constraint_value(radius, r);
            sk.set_constraint_value(gap, d);
            solve(&mut sk, 2, &format!("left {left}, {r} {d}"));
            let centre = sk.point_coords(PointRef::Center(circle));
            near(centre, DVec2::new(5.0, 4.0) + side * (r + d), "centre");
        }
    }
    // No gap with the circle on the right is the tangency.
    let mut sk = Sketch::new();
    let (line, _) = held_line(&mut sk);
    let circle = sk.add_circle(6.0, 0.0, 1.0);
    sk.add_constraint(CircleLineDistance {
        circle,
        line,
        left: false,
        distance: 0.0,
        far: false,
    });
    assert!(sk.solve().converged);
    let tangent = sk.what_if().would_add(&Tangent { circle, line });
    assert_eq!(tangent.verdict, gcs::Verdict::Redundant);
}

#[test]
fn a_point_is_outside_or_inside_a_circle_by_a_distance() {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(1.0, 2.0, 5.0);
    sk.fix_entity(circle);
    let u = DVec2::new(0.6, 0.8);
    let p = sk.add_point(1.6, 2.8);
    let c = sk.add_constraint(PointCircleDistance {
        point: PointRef::Point(p),
        circle,
        distance: 2.0,
        far: false,
    });
    for distance in [2.0, 0.0, -3.0, 1.0] {
        sk.set_constraint_value(c, distance);
        solve(&mut sk, 2, &format!("{distance}"));
        near(
            sk.point_coords(PointRef::Point(p)),
            DVec2::new(1.0, 2.0) + u * (5.0 + distance),
            "point",
        );
    }
}

#[test]
fn circles_keep_their_gap_outside_and_inside_one_another() {
    // Outside: the second circle on a level with the first.
    let mut sk = Sketch::new();
    let one = sk.add_circle(0.0, 0.0, 2.0);
    sk.fix_entity(one);
    let other = sk.add_circle(6.0, 0.0, 1.0);
    sk.add_constraint(Constraint::distance_y(
        PointRef::Center(other),
        PointRef::Center(one),
        0.0,
    ));
    let radius = sk.add_constraint(Radius {
        circle: other,
        radius: 1.0,
    });
    let gap = sk.add_constraint(CircleCircleDistance {
        c1: one,
        c2: other,
        external: true,
        distance: 0.5,
        far1: false,
        far2: false,
    });
    for (r, d) in [(1.0, 0.5), (3.0, 0.5), (3.0, 0.0)] {
        sk.set_constraint_value(radius, r);
        sk.set_constraint_value(gap, d);
        solve(&mut sk, 3, &format!("outside {r} {d}"));
        near(
            sk.point_coords(PointRef::Center(other)),
            DVec2::new(2.0 + r + d, 0.0),
            "outside",
        );
    }
    // Inside, about one centre: the wall of a pipe. Either may be the
    // larger as long as it is the one that is drawn.
    for (drawn, want) in [(1.2, 1.5), (3.1, 2.5)] {
        let mut sk = Sketch::new();
        let one = sk.add_circle(0.0, 0.0, 2.0);
        sk.fix_entity(one);
        let other = sk.add_circle(0.3, -0.1, drawn);
        sk.add_constraint(Concentric(one, other));
        sk.add_constraint(CircleCircleDistance {
            c1: one,
            c2: other,
            external: false,
            distance: 0.5,
            far1: false,
            far2: false,
        });
        solve(&mut sk, 5, &format!("wall from {drawn}"));
        let p = sk.entity_params(other);
        assert!((p[2] - want).abs() < 1e-9, "{p:?}");
        assert_eq!(sk.diagnose().dof, 0);
    }
}

#[test]
fn points_are_level_or_one_above_the_other() {
    let mut sk = Sketch::new();
    let a = sk.add_point(1.0, 2.0);
    sk.fix_entity(a);
    let b = sk.add_point(4.0, 2.7);
    let arc = sk.add_arc(6.0, 0.0, 2.0, 0.3, 2.0);
    sk.add_constraint(HorizontalPoints(PointRef::Point(a), PointRef::Point(b)));
    // A derived point: the end of an arc, which turns and grows for it.
    sk.add_constraint(VerticalPoints(PointRef::ArcEnd(arc), PointRef::Point(b)));
    solve(&mut sk, 6, "aligned");
    let at = |p| sk.point_coords(p);
    assert_eq!(at(PointRef::Point(b)).y, 2.0);
    assert!((at(PointRef::ArcEnd(arc)).x - at(PointRef::Point(b)).x).abs() < 1e-9);
    // Relations, with no value to set or to lose.
    assert_eq!(sk.constraint_value(0), None);
    assert_eq!(sk.diagnose().dof, 5);
}

#[test]
fn a_line_is_at_an_angle_to_the_x_axis() {
    let mut sk = Sketch::new();
    let line = sk.add_line(1.0, 1.0, 4.0, 1.5);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), 1.0, 1.0));
    sk.add_constraint(LineLength { line, length: 3.0 });
    let angle = sk.add_constraint(LineAngle {
        line,
        angle_rad: 0.2,
    });
    // All the way round, a step at a time; and a quarter turn at once.
    let steps = (0..=24).map(|k| 0.2 + k as f64 * PI / 12.0);
    for value in steps.chain([0.2 + 2.5 * PI, 0.2 + 3.0 * PI]) {
        sk.set_constraint_value(angle, value);
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{value}");
        let end = DVec2::ONE + DVec2::from_angle(value) * 3.0;
        near(sk.point_coords(PointRef::LineEnd(line)), end, "end");
    }
    // Three quarters of a turn at once lands on the line reversed, and says
    // so or is walked there: never quietly the wrong way.
    sk.set_constraint_value(angle, 0.2 + 3.75 * PI);
    let r = sk.solve();
    let end = sk.point_coords(PointRef::LineEnd(line));
    let want = DVec2::ONE + DVec2::from_angle(0.2 + 3.75 * PI) * 3.0;
    assert!(
        r.status == SolveStatus::BranchFlip || (end - want).length() < 1e-9,
        "{r:?}: {end}"
    );
}

#[test]
fn lines_are_one_line_whichever_way_they_run() {
    for reversed in [false, true] {
        let mut sk = Sketch::new();
        let (line, normal) = held_line(&mut sk);
        let (a, b) = (DVec2::new(10.0, 8.5), DVec2::new(14.0, 10.0));
        let (a, b) = if reversed { (b, a) } else { (a, b) };
        let other = sk.add_line(a.x, a.y, b.x, b.y);
        sk.add_constraint(Collinear(line, other));
        solve(&mut sk, 3, "collinear");
        for end in [PointRef::LineStart(other), PointRef::LineEnd(other)] {
            let off = (sk.point_coords(end) - DVec2::ONE).dot(normal);
            assert!(off.abs() < 1e-10, "{off}");
        }
        let p = sk.entity_params(other);
        let along = DVec2::new(p[2] - p[0], p[3] - p[1]).dot(DVec2::new(0.8, 0.6));
        assert_eq!(along < 0.0, reversed, "{along}");
        assert_eq!(sk.diagnose().dof, 2);
    }
}

#[test]
fn a_length_is_a_multiple_of_another() {
    let mut sk = Sketch::new();
    let one = sk.add_line(0.0, 0.0, 3.0, 4.0);
    let other = sk.add_line(1.0, 0.0, 5.0, 1.0);
    let length = sk.add_constraint(LineLength {
        line: other,
        length: 4.0,
    });
    let ratio = sk.add_constraint(LengthRatio {
        l1: one,
        l2: other,
        ratio: 1.5,
    });
    for (l, k) in [(4.0, 1.5), (2.0, 1.5), (2.0, 0.25), (10.0, 3.0)] {
        sk.set_constraint_value(length, l);
        sk.set_constraint_value(ratio, k);
        solve(&mut sk, 4, &format!("{k} times {l}"));
        let p = sk.entity_params(one);
        assert!(((p[2] - p[0]).hypot(p[3] - p[1]) - k * l).abs() < 1e-9);
    }
    // The line follows the length it is a multiple of.
    let driven = LineLength {
        line: one,
        length: 0.0,
    };
    let rates = sk.sensitivities(&driven).unwrap();
    assert_eq!(rates.len(), 2, "{rates:?}");
    assert!(rates[0].0 == length && (rates[0].1 - 3.0).abs() < 1e-9);
    assert!(rates[1].0 == ratio && (rates[1].1 - 10.0).abs() < 1e-9);
}

#[test]
fn a_line_bisects_the_angle_between_two_others() {
    for turn in [0.0, 1.0, 2.5] {
        let mut sk = Sketch::new();
        let ray = |sk: &mut Sketch, angle: f64, length: f64| {
            let end = DVec2::from_angle(angle) * length;
            sk.add_line(0.0, 0.0, end.x, end.y)
        };
        let a = ray(&mut sk, turn + 0.2, 5.0);
        let b = ray(&mut sk, turn + 1.6, 3.0);
        let m = ray(&mut sk, turn + 0.5, 4.0);
        sk.fix_entity(a);
        sk.fix_entity(b);
        sk.add_constraint(Constraint::fix_point(PointRef::LineStart(m), 0.0, 0.0));
        sk.add_constraint(LineLength {
            line: m,
            length: 4.0,
        });
        sk.add_constraint(EqualAngle {
            l1: a,
            l2: m,
            l3: m,
            l4: b,
        });
        solve(&mut sk, 8, &format!("turned {turn}"));
        near(
            sk.point_coords(PointRef::LineEnd(m)),
            DVec2::from_angle(turn + 0.9) * 4.0,
            "bisector",
        );
        assert_eq!(sk.diagnose().dof, 0);
    }
}

#[test]
fn an_angle_follows_another() {
    // The second pair of lines opens as the first is told to.
    let mut sk = Sketch::new();
    let a = sk.add_line(0.0, 0.0, 4.0, 0.0);
    let b = sk.add_line(0.0, 0.0, 2.0, 2.0);
    let c = sk.add_line(9.0, 1.0, 9.0, 4.0);
    let d = sk.add_line(9.0, 1.0, 7.0, 2.0);
    for line in [a, c] {
        sk.fix_entity(line);
    }
    for (line, length) in [(b, 3.0), (d, 2.0)] {
        for k in 0..2 {
            sk.fix_param(sk.entities[line].param(k));
        }
        sk.add_constraint(LineLength { line, length });
    }
    let angle = sk.add_constraint(Angle {
        l1: a,
        l2: b,
        angle_rad: 0.8,
    });
    sk.add_constraint(EqualAngle {
        l1: a,
        l2: b,
        l3: c,
        l4: d,
    });
    for value in [0.8, 1.5, 2.9, 1.6, 0.3, -0.6] {
        sk.set_constraint_value(angle, value);
        solve(&mut sk, 12, &format!("{value}"));
        near(
            sk.point_coords(PointRef::LineEnd(d)),
            DVec2::new(9.0, 1.0) + DVec2::from_angle(FRAC_PI_2 + value) * 2.0,
            "second pair",
        );
    }
}

#[test]
fn a_point_is_halfway_along_an_arc() {
    // Also where the arc's end is the smaller number: halfway along what is
    // drawn, not across from it.
    for (start, end) in [(0.3, 2.3), (1.5 * PI, 0.5 * PI), (-2.0, 3.5)] {
        let mut sk = Sketch::new();
        let arc = sk.add_arc(1.0, 2.0, 3.0, start, end);
        sk.fix_entity(arc);
        let sweep = (end - start).rem_euclid(2.0 * PI);
        let middle = DVec2::new(1.0, 2.0) + DVec2::from_angle(start + 0.5 * sweep) * 3.0;
        let p = sk.add_point(middle.x + 0.5, middle.y - 0.4);
        sk.add_constraint(Midpoint {
            point: PointRef::Point(p),
            line: arc,
        });
        solve(&mut sk, 1, &format!("{start} to {end}"));
        near(sk.point_coords(PointRef::Point(p)), middle, "middle");
    }
    // And it moves the arc, when the point is what is held.
    let mut sk = Sketch::new();
    let arc = sk.add_arc(0.0, 0.0, 2.0, 0.2, 1.9);
    sk.add_constraint(Constraint::fix_point(PointRef::ArcStart(arc), 2.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::ArcEnd(arc), -2.0, 0.0));
    let top = sk.add_point(0.0, 3.0);
    sk.fix_entity(top);
    sk.add_constraint(Midpoint {
        point: PointRef::Point(top),
        line: arc,
    });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    // Through three points: the ends 4 apart, the top 3 above them.
    let p = sk.entity_params(arc);
    assert!((p[2] - 13.0 / 6.0).abs() < 1e-9, "{p:?}");
}

/// Solved where they are, without walking there.
fn solve_at_once(sk: &mut Sketch, c: usize, value: f64) -> SolveStatus {
    sk.set_constraint_value(c, value);
    let r = sk.solve_selected(None);
    assert!(r.converged, "{c} at {value}: {r:?}");
    r.status
}

#[test]
fn what_is_turned_round_is_on_another_branch() {
    use SolveStatus::{BranchFlip, Converged};
    // A line that starts on a held one and lies along it, drawn out and then
    // through its start to the other side.
    let mut sk = Sketch::new();
    let (line, _) = held_line(&mut sk);
    let other = sk.add_line(9.0, 7.0, 13.0, 10.0);
    for k in 0..2 {
        sk.fix_param(sk.entities[other].param(k));
    }
    sk.add_constraint(Collinear(line, other));
    let (p1, p2) = (PointRef::LineEnd(other), PointRef::LineStart(other));
    let reach = sk.add_constraint(Constraint::distance_x(p1, p2, 4.0));
    assert_eq!(solve_at_once(&mut sk, reach, 2.0), Converged);
    assert_eq!(solve_at_once(&mut sk, reach, -2.0), BranchFlip);

    // The fourth line of two equal angles, likewise.
    let mut sk = Sketch::new();
    let a = sk.add_line(0.0, 0.0, 4.0, 0.0);
    let b = sk.add_line(0.0, 0.0, 3.0, 1.0);
    let c = sk.add_line(9.0, 1.0, 9.0, 4.0);
    for e in [a, b, c] {
        sk.fix_entity(e);
    }
    let d = sk.add_line(9.0, 1.0, 8.0, 4.0);
    for k in 0..2 {
        sk.fix_param(sk.entities[d].param(k));
    }
    sk.add_constraint(EqualAngle {
        l1: a,
        l2: b,
        l3: c,
        l4: d,
    });
    let (p1, p2) = (PointRef::LineEnd(d), PointRef::LineStart(d));
    let reach = sk.add_constraint(Constraint::distance_y(p1, p2, 3.0));
    assert_eq!(solve_at_once(&mut sk, reach, 2.0), Converged);
    assert_eq!(solve_at_once(&mut sk, reach, -2.0), BranchFlip);

    // The wall of a pipe, on the inside and then on the outside.
    let mut sk = Sketch::new();
    let one = sk.add_circle(0.0, 0.0, 2.0);
    let other = sk.add_circle(0.0, 0.0, 1.5);
    sk.fix_param(sk.entities[one].param(0));
    sk.fix_param(sk.entities[one].param(1));
    sk.add_constraint(Concentric(one, other));
    sk.add_constraint(CircleCircleDistance {
        c1: one,
        c2: other,
        external: false,
        distance: 0.5,
        far1: false,
        far2: false,
    });
    let bore = sk.add_constraint(Radius {
        circle: other,
        radius: 1.5,
    });
    assert_eq!(solve_at_once(&mut sk, bore, 1.0), Converged);
    assert!((sk.entity_params(one)[2] - 1.5).abs() < 1e-9);
    assert_eq!(solve_at_once(&mut sk, bore, 4.0), BranchFlip);
}

#[test]
fn the_model_check_knows_what_they_are_between() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 1.0, 0.0);
    let circle = sk.add_circle(0.0, 0.0, 1.0);
    let ellipse = sk.add_ellipse((0.0, 0.0), (2.0, 0.0), 1.0);
    let point = PointRef::LineEnd(line);
    let good = [
        PointLineDistance {
            point,
            line,
            distance: 0.0,
        },
        PointCircleDistance {
            point,
            circle,
            distance: 0.0,
            far: false,
        },
        CircleLineDistance {
            circle,
            line,
            left: true,
            distance: 0.0,
            far: false,
        },
        CircleCircleDistance {
            c1: circle,
            c2: circle,
            external: true,
            distance: 0.0,
            far1: false,
            far2: false,
        },
        HorizontalPoints(point, PointRef::Center(ellipse)),
        VerticalPoints(point, PointRef::Center(circle)),
        LineAngle {
            line,
            angle_rad: 0.0,
        },
        Collinear(line, line),
        EqualAngle {
            l1: line,
            l2: line,
            l3: line,
            l4: line,
        },
        LengthRatio {
            l1: line,
            l2: line,
            ratio: 1.0,
        },
        Midpoint { point, line },
    ];
    for c in good {
        let at = sk.add_constraint(c.clone());
        assert!(sk.validate().is_ok(), "{c:?}");
        sk.remove_constraint(at);
    }
    // A line where a circle is wanted, and the other way round.
    let wrong = [
        (
            PointLineDistance {
                point,
                line: circle,
                distance: 0.0,
            },
            circle,
        ),
        (
            PointCircleDistance {
                point,
                circle: line,
                distance: 0.0,
                far: false,
            },
            line,
        ),
        (
            CircleLineDistance {
                circle: ellipse,
                line,
                left: true,
                distance: 0.0,
                far: false,
            },
            ellipse,
        ),
        (
            LineAngle {
                line: ellipse,
                angle_rad: 0.0,
            },
            ellipse,
        ),
        (Collinear(line, circle), circle),
        (
            Midpoint {
                point,
                line: circle,
            },
            circle,
        ),
    ];
    for (c, named) in wrong {
        let at = sk.constraints_len();
        let errors = sk.try_add_constraint(c.clone()).unwrap_err();
        assert!(
            matches!(errors[..], [SketchError::WrongEntityKind { constraint, entity, .. }]
                if constraint == at && entity == named),
            "{c:?}: {errors:?}"
        );
        sk.remove_constraint(at);
    }
    let at = sk.constraints_len();
    let nan = LengthRatio {
        l1: line,
        l2: line,
        ratio: f64::NAN,
    };
    assert_eq!(
        sk.try_add_constraint(nan).unwrap_err(),
        vec![SketchError::NonFiniteValue { constraint: at }]
    );
}
