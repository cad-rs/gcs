//! How the solution follows a dimension to the second order
//! (`Sketch::second_derivatives`, C-27), against the geometry worked out by
//! hand and against central differences of solves; and the sensitivities of
//! many reference dimensions from one probe (`Sketch::sensitivity_probe`),
//! the same as asked one at a time.

use gcs::{Constraint, PointRef, Sketch};

/// The parameters solved with dimension `c` at `value`.
fn solved_at(sk: &Sketch, c: usize, value: f64) -> Vec<f64> {
    let mut at = sk.clone();
    assert!(at.set_constraint_value(c, value));
    assert!(at.solve().converged);
    at.params_snapshot()
}

/// That the second derivatives of `sk` with respect to `c` are central
/// differences of solves `step` apart, to `tolerance` of the larger.
fn like_differences(sk: &Sketch, c: usize, step: f64, tolerance: f64) {
    let value = sk.constraint_value(c).unwrap();
    let (ahead, here, behind) = (
        solved_at(sk, c, value + step),
        sk.params_snapshot(),
        solved_at(sk, c, value - step),
    );
    let second = sk.second_derivatives(c).expect("a dimension");
    for (p, d) in second.iter().enumerate() {
        let Some(d) = d else { continue };
        let difference = (ahead[p] - 2.0 * here[p] + behind[p]) / (step * step);
        assert!(
            (d - difference).abs() <= tolerance * d.abs().max(difference.abs()).max(1.0),
            "parameter {p}: {d} against {difference}"
        );
    }
}

/// An arm from a held origin, 3 long, at an angle (the dimension): its tip
/// goes round a circle, `x = 3 cos θ`, `y = 3 sin θ`.
#[test]
fn an_arm_turned_bends_its_tip_round() {
    let mut sk = Sketch::new();
    let arm = sk.add_line(0.0, 0.0, 2.0, 2.0);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(arm), 0.0, 0.0));
    sk.add_constraint(Constraint::LineLength {
        line: arm,
        length: 3.0,
    });
    let theta = 0.7_f64;
    let turn = sk.add_constraint(Constraint::LineAngle {
        line: arm,
        angle_rad: theta,
    });
    assert!(sk.solve().converged);
    let second = sk.second_derivatives(turn).unwrap();
    let (x, y) = (second[2].unwrap(), second[3].unwrap());
    assert!((x + 3.0 * theta.cos()).abs() < 1e-6, "{x}");
    assert!((y + 3.0 * theta.sin()).abs() < 1e-6, "{y}");
    // The held start does not move at all.
    assert_eq!((second[0], second[1]), (Some(0.0), Some(0.0)));
    like_differences(&sk, turn, 1e-3, 1e-4);
}

/// A triangle on a held base 4 long, its apex `a` from one end and 3 from the
/// other: `x = (a² + 7) / 8`, so `x'' = 1/4`, and `y = √(a² − x²)`.
#[test]
fn a_triangle_stretched_raises_its_apex_on_a_curve() {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(4.0, 0.0);
    sk.fix_entity(a);
    sk.fix_entity(b);
    let apex = sk.add_point(2.0, 2.5);
    let side = sk.add_constraint(Constraint::point_distance(apex, a, 3.5));
    sk.add_constraint(Constraint::point_distance(apex, b, 3.0));
    assert!(sk.solve().converged);
    let second = sk.second_derivatives(side).unwrap();
    let x = second[4].unwrap();
    assert!((x - 0.25).abs() < 1e-6, "{x}");
    let (s, x0) = (3.5_f64, (3.5_f64 * 3.5 + 7.0) / 8.0);
    // y = √(a² − x²): its second derivative by hand.
    let y = (s * s - x0 * x0).sqrt();
    let dx = s / 4.0;
    let dy = (s - x0 * dx) / y;
    let ddy = (1.0 - dx * dx - x0 * 0.25 - dy * dy) / y;
    assert!(
        (second[5].unwrap() - ddy).abs() < 1e-6,
        "{:?} against {ddy}",
        second[5]
    );
    like_differences(&sk, side, 1e-3, 1e-4);
}

/// A rectangle of driven width and height and a circle on its corner, a
/// tangent line: everything second-order checked against differences, the
/// angle and the lengths alike; and a part that can still move has none.
#[test]
fn second_derivatives_are_the_differences_of_solves() {
    let mut sk = Sketch::new();
    let base = sk.add_line(0.0, 0.0, 4.0, 0.3);
    let side = sk.add_line(4.0, 0.3, 4.4, 3.0);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(base), 0.0, 0.0));
    sk.add_constraint(Constraint::Horizontal(base));
    sk.add_constraint(Constraint::coincident(
        PointRef::LineEnd(base),
        PointRef::LineStart(side),
    ));
    let width = sk.add_constraint(Constraint::LineLength {
        line: base,
        length: 4.0,
    });
    let height = sk.add_constraint(Constraint::LineLength {
        line: side,
        length: 3.0,
    });
    let lean = sk.add_constraint(Constraint::Angle {
        l1: base,
        l2: side,
        angle_rad: 1.2,
    });
    let wheel = sk.add_circle(5.0, 3.5, 1.0);
    sk.add_constraint(Constraint::coincident(
        PointRef::Center(wheel),
        PointRef::LineEnd(side),
    ));
    sk.add_constraint(Constraint::Radius {
        circle: wheel,
        radius: 1.0,
    });
    assert!(sk.solve().converged);
    for c in [width, height, lean] {
        like_differences(&sk, c, 1e-3, 1e-4);
    }
    // A loose point of its own does not move with it; tied to the rest by a
    // distance alone, it leaves their component free, and none of it has a
    // second derivative.
    let loose = sk.add_point(9.0, 9.0);
    let with = sk.second_derivatives(lean).unwrap();
    let p = sk.entity_param_range(loose);
    assert_eq!(&with[p], &[Some(0.0), Some(0.0)]);
    let mut dragged = sk.clone();
    dragged.add_constraint(Constraint::point_distance(
        loose,
        PointRef::LineEnd(side),
        2.0,
    ));
    let second = dragged.second_derivatives(lean).unwrap();
    // The wheel's radius is held on its own, apart from the rest.
    let radius = sk.entity_param_range(wheel).end - 1;
    for (q, d) in second.iter().enumerate() {
        assert_eq!(d.is_none(), q != radius, "{q}: {second:?}");
    }
    // What is no dimension has none.
    assert!(sk.second_derivatives(0).is_none());
}

/// Every point's distance from the corner of a chain of rectangles, asked
/// one at a time and of one probe: the same, to the last bit.
#[test]
fn a_probe_answers_as_each_call_does() {
    let (sk, points) = chain(6);
    let probe = sk.sensitivity_probe();
    for &p in &points {
        let driven = Constraint::point_distance(PointRef::Point(0), p, 1.0);
        assert_eq!(
            probe.sensitivities(&driven),
            sk.sensitivities(&driven),
            "{p:?}"
        );
    }
}

/// A chain of `n` rectangles, each held by its own width and height and
/// hung off the last one's corner: the sketch, solved, and every corner.
fn chain(n: usize) -> (Sketch, Vec<PointRef>) {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    sk.fix_entity(origin);
    let mut corner = PointRef::Point(origin);
    let mut corners = Vec::new();
    for k in 0..n {
        let x = 4.0 * k as f64;
        let at = [(x, 0.0), (x + 4.0, 0.1), (x + 4.1, 3.0), (x - 0.1, 3.1)];
        let sides = [0, 1, 2, 3].map(|s| {
            let (a, b) = (at[s], at[(s + 1) % 4]);
            sk.add_line(a.0, a.1, b.0, b.1)
        });
        for s in 0..4 {
            let joint = Constraint::coincident(
                PointRef::LineEnd(sides[s]),
                PointRef::LineStart(sides[(s + 1) % 4]),
            );
            sk.add_constraint(joint);
        }
        sk.add_constraint(Constraint::coincident(
            PointRef::LineStart(sides[0]),
            corner,
        ));
        sk.add_constraint(Constraint::Horizontal(sides[0]));
        sk.add_constraint(Constraint::Horizontal(sides[2]));
        sk.add_constraint(Constraint::Vertical(sides[1]));
        sk.add_constraint(Constraint::Vertical(sides[3]));
        sk.add_constraint(Constraint::LineLength {
            line: sides[0],
            length: 4.0,
        });
        sk.add_constraint(Constraint::LineLength {
            line: sides[1],
            length: 3.0,
        });
        corner = PointRef::LineEnd(sides[0]);
        corners.extend(sides.map(PointRef::LineEnd));
    }
    assert!(sk.solve().converged);
    (sk, corners)
}

/// A hundred sensitivities of one sketch, each asked on its own and all of
/// one probe: how long each way takes (C-27; `benches/BASELINE.md`).
#[test]
#[ignore = "a timing: run with --ignored --nocapture, optimised"]
fn a_hundred_sensitivities_with_and_without_a_probe() {
    let (sk, corners) = chain(44);
    let driven: Vec<Constraint> = (0..100)
        .map(|k| {
            Constraint::point_distance(PointRef::Point(0), corners[(k * 7) % corners.len()], 1.0)
        })
        .collect();
    let mut best = [f64::INFINITY; 2];
    for _ in 0..5 {
        let t = std::time::Instant::now();
        for d in &driven {
            std::hint::black_box(sk.sensitivities(d));
        }
        best[0] = best[0].min(t.elapsed().as_secs_f64());
        let t = std::time::Instant::now();
        let probe = sk.sensitivity_probe();
        for d in &driven {
            std::hint::black_box(probe.sensitivities(d));
        }
        best[1] = best[1].min(t.elapsed().as_secs_f64());
    }
    println!(
        "a hundred sensitivities of {} parameters: {:.1} ms one at a time, {:.1} ms of one probe",
        sk.params_snapshot().len(),
        best[0] * 1e3,
        best[1] * 1e3
    );
}
