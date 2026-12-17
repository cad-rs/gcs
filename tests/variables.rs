//! Variables, and dimensions whose value is an expression of them (P6.5).
//!
//! A variable that is given a value has to be worth exactly what typing the
//! result into every dimension is; one that is not has to be found with the
//! geometry, and to leave that alone where nothing else asks for it.

use std::f64::consts::{PI, TAU};

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, EntityKind, PointRef};
use gcs::{
    Constraint, ConstraintStatus, EntityStatus, Expr, Measure, Motion2, Sketch, SketchError,
    SolveStatus, Verdict,
};
use glam::DVec2;

#[cfg(feature = "serde")]
#[path = "support/unchecked.rs"]
mod unchecked;
#[cfg(feature = "serde")]
use unchecked::*;

fn var(id: EntityId) -> Expr {
    Expr::var(id)
}

/// Gives `variable` the number `value`, or makes it follow the expression.
fn give(sk: &mut Sketch, variable: EntityId, value: impl Into<Expr>) -> usize {
    let value = value.into();
    let number = value.value(&|_| 0.0);
    let given = sk.add_constraint(VariableValue {
        variable,
        value: number,
    });
    if !matches!(value, Expr::Number(_)) {
        assert!(sk.set_constraint_expression(given, Some(value)));
    }
    given
}

/// A rectangle with its first corner at `at` and level sides: its lines, and
/// the dimensions of its width and height.
fn rectangle(sk: &mut Sketch, at: DVec2, width: f64, height: f64) -> ([EntityId; 4], [usize; 2]) {
    let corners = [(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)]
        .map(|(x, y)| at + DVec2::new(x, y));
    let lines = [0, 1, 2, 3].map(|k| {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        sk.add_line(a.x, a.y, b.x, b.y)
    });
    for k in 0..4 {
        let next = PointRef::LineStart(lines[(k + 1) % 4]);
        sk.add_constraint(Coincident(PointRef::LineEnd(lines[k]), next));
        sk.add_constraint(if k % 2 == 0 {
            Horizontal(lines[k])
        } else {
            Vertical(lines[k])
        });
    }
    let ends = |line| (PointRef::LineEnd(line), PointRef::LineStart(line));
    let ((x1, x0), (y1, y0)) = (ends(lines[0]), ends(lines[1]));
    let sizes = [
        sk.add_constraint(Constraint::distance_x(x1, x0, width)),
        sk.add_constraint(Constraint::distance_y(y1, y0, height)),
    ];
    (lines, sizes)
}

fn hold(sk: &mut Sketch, line: EntityId, at: DVec2) {
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), at.x, at.y));
}

fn worth(sk: &Sketch, variable: EntityId) -> f64 {
    sk.entity_params(variable)[0]
}

// ── Given ────────────────────────────────────────────────────────────────────

/// A width, a height that is half of it and a bore that follows both, the
/// variables added in an order that is not the one they depend on each other.
#[test]
fn what_is_given_is_as_good_as_typed() {
    let drawing = || {
        let mut sk = Sketch::new();
        let (lines, [w, h]) = rectangle(&mut sk, DVec2::ZERO, 8.0, 4.0);
        hold(&mut sk, lines[0], DVec2::ZERO);
        let bore = sk.add_circle(4.0, 2.0, 1.0);
        let d = sk.add_constraint(Diameter {
            circle: bore,
            diameter: 2.0,
        });
        (sk, [w, h, d])
    };
    let values = |width: f64| [width, width / 2.0, (width / 2.0 - 1.0) * 0.5];
    let (mut typed, sizes) = drawing();
    let (mut bound, _) = drawing();
    let [bore, height, width] = [0.0; 3].map(|v| bound.add_variable(v));
    give(&mut bound, bore, (var(height) - 1.0) * 0.5);
    give(&mut bound, height, var(width) / 2.0);
    let given = give(&mut bound, width, 8.0);
    for (c, v) in sizes.into_iter().zip([width, height, bore]) {
        assert!(bound.set_constraint_expression(c, Some(var(v))));
    }
    // The variables are three systems of their own, and tie nothing together.
    assert_eq!(bound.components().len(), typed.components().len() + 3);
    for width_is in [8.0, 10.0, 3.0, 120.0] {
        assert!(bound.set_constraint_value(given, width_is));
        for (c, v) in sizes.into_iter().zip(values(width_is)) {
            assert!(typed.set_constraint_value(c, v));
            assert_eq!(bound.constraint_value(c), Some(v));
        }
        assert_eq!(typed.solve().status, SolveStatus::Converged);
        assert_eq!(bound.solve().status, SolveStatus::Converged);
        // To the last bit.
        let shared = typed.params_snapshot();
        assert_eq!(bound.params_snapshot()[..shared.len()], shared);
        for (v, want) in [width, height, bore].into_iter().zip(values(width_is)) {
            assert_eq!(worth(&bound, v), want);
        }
    }
    assert_eq!(bound.diagnose().dof, typed.diagnose().dof);
}

/// The width of fifty rectangles: the variable does not make one system of
/// them, which the diagnosis would take half a second over.
#[test]
fn a_variable_used_all_over_ties_nothing_together() {
    let mut sk = Sketch::new();
    let width = sk.add_variable(4.0);
    let given = give(&mut sk, width, 4.0);
    let mut widths = Vec::new();
    for k in 0..50 {
        let at = DVec2::new(10.0 * k as f64, 0.0);
        let (lines, [w, h]) = rectangle(&mut sk, at, 4.0, 3.0);
        hold(&mut sk, lines[0], at);
        let mut value = var(width);
        if k % 2 == 1 {
            // Half of them with a part of their own that the geometry gives.
            let own = sk.add_variable(0.0);
            value = value + var(own);
            assert!(sk.set_constraint_expression(h, Some(var(own) * 2.0)));
            let (top, bottom) = (PointRef::LineEnd(lines[1]), PointRef::LineStart(lines[0]));
            sk.add_constraint(Constraint::distance_y(top, bottom, 3.0));
        }
        assert!(sk.set_constraint_expression(w, Some(value)));
        widths.push(w);
    }
    assert_eq!(sk.components().len(), 50 + 1);
    sk.set_constraint_value(given, 6.0);
    assert!(sk.solve().converged);
    for (k, w) in widths.into_iter().enumerate() {
        let want = if k % 2 == 1 { 7.5 } else { 6.0 };
        let is = sk.measure(w).unwrap();
        assert!((is - want).abs() < 1e-9, "{k}: {is}");
    }
    assert_eq!(sk.diagnose().dof, 0);
}

/// Changing a variable is changing every dimension it is in: a change that
/// comes out mirrored is said, and walked by a solve of everything.
#[test]
fn a_jump_of_a_variable_is_walked() {
    for walked in [false, true] {
        let mut sk = Sketch::new();
        let (lines, [w, _]) = rectangle(&mut sk, DVec2::ZERO, 4.0, 3.0);
        hold(&mut sk, lines[0], DVec2::ZERO);
        let half = sk.add_variable(2.0);
        let given = give(&mut sk, half, 2.0);
        assert!(sk.set_constraint_expression(w, Some(var(half) * 2.0)));
        assert_eq!(sk.solve().status, SolveStatus::Converged);
        sk.set_constraint_value(given, -2.0);
        let (status, want) = if walked {
            (sk.solve().status, SolveStatus::Converged)
        } else {
            (sk.solve_selected(None).status, SolveStatus::BranchFlip)
        };
        assert_eq!(status, want);
        assert!((sk.measure(w).unwrap() + 4.0).abs() < 1e-9);
    }
}

/// An angle that follows a variable keeps its line running along it, however
/// far the variable is turned.
#[test]
fn an_angle_follows_a_variable_round() {
    let mut sk = Sketch::new();
    let base = sk.add_line(0.0, 0.0, 1.0, 0.0);
    sk.fix_entity(base);
    let hand = sk.add_line(0.0, 0.0, 2.0, 0.0);
    hold(&mut sk, hand, DVec2::ZERO);
    sk.add_constraint(LineLength {
        line: hand,
        length: 2.0,
    });
    let turn = sk.add_variable(0.0);
    let given = give(&mut sk, turn, 0.0);
    let angle = sk.add_constraint(Angle {
        l1: base,
        l2: hand,
        angle_rad: 0.0,
    });
    assert!(sk.set_constraint_expression(angle, Some(2.0 * var(turn))));
    for k in 0..30 {
        let t = 0.7 * k as f64;
        sk.set_constraint_value(given, t);
        assert_eq!(sk.solve().status, SolveStatus::Converged, "{t}");
        let end = sk.point_coords(PointRef::LineEnd(hand));
        let want = DVec2::from_angle(2.0 * t) * 2.0;
        assert!((end - want).length() < 1e-9, "{t}: {end}");
    }
}

// ── Found ────────────────────────────────────────────────────────────────────

/// Numbers spread evenly about one, the same on every run.
struct Spread(u64);

impl Spread {
    fn about_one(&mut self, by: f64) -> f64 {
        let next = self.0.wrapping_mul(6364136223846793005);
        self.0 = next.wrapping_add(1442695040888963407);
        let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
        1.0 + by * ((x >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
    }
}

/// A sketch, and how far its equations are from holding, next to its size.
type Case = (Sketch, Box<dyn Fn(&Sketch) -> f64>);

/// One of a given size, drawn somewhat off.
type Build = fn(f64, &mut Spread) -> Case;

/// A circumference of 12, one side 1.2 times another.
fn circumference(s: f64, g: &mut Spread) -> Case {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (4.0, 0.0), (2.0, 3.4)]
        .map(|(x, y)| sk.add_point(s * x * g.about_one(0.3), s * y * g.about_one(0.3)));
    let (a, b) = (sk.add_variable(0.0), sk.add_variable(0.0));
    let lengths = [var(a), var(b), 12.0 * s - var(a) - var(b)];
    for (k, length) in lengths.into_iter().enumerate() {
        let side = Constraint::point_distance(corners[k], corners[(k + 1) % 3], 0.0);
        let side = sk.add_constraint(side);
        assert!(sk.set_constraint_expression(side, Some(length)));
    }
    give(&mut sk, a, var(b) * 1.2);
    let off = move |sk: &Sketch| {
        let sides = [0, 1, 2].map(|c| sk.measure(c).unwrap() / s);
        (sides.iter().sum::<f64>() - 12.0).hypot(sides[0] / sides[1] - 1.2)
    };
    (sk, Box::new(off))
}

/// An area, the width twice the height.
fn area(s: f64, g: &mut Spread) -> Case {
    let mut sk = Sketch::new();
    let (width, height) = (6.0 * s * g.about_one(0.3), 3.0 * s * g.about_one(0.3));
    let (lines, sizes) = rectangle(&mut sk, DVec2::ZERO, width, height);
    hold(&mut sk, lines[0], DVec2::ZERO);
    let [w, h, area] = [width, height, 0.0].map(|v| sk.add_variable(v));
    assert!(sk.set_constraint_expression(sizes[0], Some(var(w))));
    assert!(sk.set_constraint_expression(sizes[1], Some(var(h))));
    give(&mut sk, w, 2.0 * var(h));
    give(&mut sk, area, 18.0 * s * s);
    // It is given already: this is an equation of the other two.
    give(&mut sk, area, var(w) * var(h));
    let off = move |sk: &Sketch| {
        let [w, h] = sizes.map(|c| sk.measure(c).unwrap() / s);
        (w * h - 18.0).hypot(w - 2.0 * h)
    };
    (sk, Box::new(off))
}

/// A width by the root of what the diagonal and the height leave.
fn diagonal(s: f64, g: &mut Spread) -> Case {
    let mut sk = Sketch::new();
    let (width, height) = (4.0 * s * g.about_one(0.3), 2.0 * s * g.about_one(0.3));
    let (lines, sizes) = rectangle(&mut sk, DVec2::ZERO, width, height);
    hold(&mut sk, lines[0], DVec2::ZERO);
    let h = sk.add_variable(height);
    assert!(sk.set_constraint_expression(sizes[1], Some(var(h))));
    let rest = (25.0 * s * s - var(h).powi(2)).sqrt();
    assert!(sk.set_constraint_expression(sizes[0], Some(rest)));
    let (top, bottom) = (PointRef::LineEnd(lines[1]), PointRef::LineStart(lines[0]));
    sk.add_constraint(Constraint::distance_y(top, bottom, 3.0 * s));
    let off = move |sk: &Sketch| sk.measure(sizes[0]).unwrap() / s - 4.0;
    (sk, Box::new(off))
}

/// An angle half of another, which the geometry gives.
fn half_an_angle(s: f64, g: &mut Spread) -> Case {
    let mut sk = Sketch::new();
    let base = sk.add_line(0.0, 0.0, 5.0 * s, 0.0);
    sk.fix_entity(base);
    let t = sk.add_variable(0.0);
    let mut drawn = Vec::new();
    for (end, value) in [((3.0, 4.0), var(t)), ((4.5, 2.0), var(t) / 2.0)] {
        let line = sk.add_line(0.0, 0.0, s * end.0, s * end.1 * g.about_one(0.3));
        hold(&mut sk, line, DVec2::ZERO);
        sk.add_constraint(LineLength {
            line,
            length: 5.0 * s,
        });
        let angle = sk.add_constraint(Angle {
            l1: base,
            l2: line,
            angle_rad: 0.0,
        });
        assert!(sk.set_constraint_expression(angle, Some(value)));
        drawn.push((line, angle));
    }
    let (end, start) = (PointRef::LineEnd(drawn[0].0), PointRef::LineStart(base));
    sk.add_constraint(Constraint::distance_x(end, start, 3.0 * s));
    let off = move |sk: &Sketch| {
        let want = 0.6_f64.acos();
        let [a, b] = [0, 1].map(|k| sk.measure(drawn[k].1).unwrap());
        (a - want).hypot(b - want / 2.0)
    };
    (sk, Box::new(off))
}

/// Six holes on a circle, each a chord of `2 R sin(π / 6)` from the next.
fn holes(s: f64, g: &mut Spread) -> Case {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 5.0 * s * g.about_one(0.3));
    sk.add_constraint(Constraint::fix_point(PointRef::Center(circle), 0.0, 0.0));
    let r = sk.add_variable(0.0);
    let radius = sk.add_constraint(Radius {
        circle,
        radius: 0.0,
    });
    assert!(sk.set_constraint_expression(radius, Some(var(r))));
    let holes = [0, 1, 2, 3, 4, 5].map(|k| {
        let at = DVec2::from_angle(f64::from(k) * PI / 3.0) * 5.0 * s;
        sk.add_point(at.x * g.about_one(0.1), at.y * g.about_one(0.1))
    });
    for hole in holes {
        sk.add_constraint(PointOnCircle {
            point: PointRef::Point(hole),
            circle,
        });
    }
    for pair in holes.windows(2) {
        let chord = sk.add_constraint(Constraint::point_distance(pair[0], pair[1], 0.0));
        let length = 2.0 * var(r) * Expr::from(PI / 6.0).sin();
        assert!(sk.set_constraint_expression(chord, Some(length)));
    }
    sk.add_constraint(Constraint::fix_point(holes[0], 5.5 * s, 0.0));
    let off = move |sk: &Sketch| {
        let [first, last] = [holes[0], holes[5]].map(|h| sk.point_coords(PointRef::Point(h)));
        (first - last).length() / s - 5.5
    };
    (sk, Box::new(off))
}

/// From starts off by a third, at sizes from a millionth to a million.
#[test]
fn equations_between_dimensions_are_solved_with_the_geometry() {
    let mut g = Spread(7);
    let cases: [(&str, Build); 5] = [
        ("circumference", circumference),
        ("area", area),
        ("diagonal", diagonal),
        ("half an angle", half_an_angle),
        ("holes", holes),
    ];
    for (name, build) in cases {
        for s in [1e-6, 1e-3, 1.0, 1e3, 1e6] {
            for _ in 0..10 {
                let (mut sk, off) = build(s, &mut g);
                let r = sk.solve();
                assert!(r.converged, "{name}, size {s}: {:?}", r.status);
                assert!(r.iterations <= 40, "{name}, size {s}: {}", r.iterations);
                assert!(off(&sk).abs() < 1e-9, "{name}, size {s}: {}", off(&sk));
            }
        }
    }
}

/// Variables that depend on each other in a ring: none of them is given.
#[test]
fn a_ring_of_variables_is_solved_for() {
    let mut sk = Sketch::new();
    let [a, b, c] = [1.0; 3].map(|v| sk.add_variable(v));
    give(&mut sk, a, var(b) + 1.0);
    give(&mut sk, b, var(c) / 2.0);
    give(&mut sk, c, 10.0 - var(a));
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    // a = c / 2 + 1 and c = 10 − a.
    for (v, want) in [(a, 4.0), (b, 3.0), (c, 6.0)] {
        assert!((worth(&sk, v) - want).abs() < 1e-9, "{}", worth(&sk, v));
    }
    assert_eq!(sk.dof(), 0);
}

/// A line of size `s` from a held point, its end taken from a height of 4 to
/// 6, with its length or its `angle` measured by a variable in other units
/// that starts anywhere; where the end comes out, next to `s`.
fn edited(s: f64, angle: bool, measured: Option<(f64, f64)>) -> DVec2 {
    let mut sk = Sketch::new();
    let base = sk.add_line(0.0, 0.0, s, 0.0);
    sk.fix_entity(base);
    let line = sk.add_line(0.0, 0.0, 3.0 * s, 4.0 * s);
    hold(&mut sk, line, DVec2::ZERO);
    let end = PointRef::LineEnd(line);
    let height = Constraint::distance_y(end, PointRef::LineStart(base), 4.0 * s);
    let height = sk.add_constraint(height);
    let measuring = measured.map(|(start, unit)| {
        let v = sk.add_variable(start);
        let dimension = sk.add_constraint(if angle {
            Angle {
                l1: base,
                l2: line,
                angle_rad: 0.0,
            }
        } else {
            LineLength { line, length: 0.0 }
        });
        assert!(sk.set_constraint_expression(dimension, Some(var(v) / unit)));
        (dimension, v, unit)
    });
    // Nothing to do yet: a variable takes what there is.
    let before = sk.point_coords(end);
    assert!(sk.solve().converged);
    assert!((sk.point_coords(end) - before).length() < 1e-12 * s);
    sk.set_constraint_value(height, 6.0 * s);
    assert!(sk.solve().converged, "{s}, {angle}, {measured:?}");
    if let Some((dimension, v, unit)) = measuring {
        let mut off = worth(&sk, v) / unit - sk.measure(dimension).unwrap();
        if angle {
            // At whatever turn it was.
            off -= TAU * (off / TAU).round();
        }
        assert!(off.abs() < 1e-9 * (1.0 + s), "{s}, {unit}, {angle}: {off}");
    }
    sk.point_coords(end) / s
}

/// A variable that measures an angle stays at the turn it is at, and so does
/// what depends on it.
#[test]
fn a_variable_keeps_its_turn() {
    for turns in [-2.0, 0.0, 1.0] {
        let mut sk = Sketch::new();
        let base = sk.add_line(0.0, 0.0, 1.0, 0.0);
        let line = sk.add_line(0.0, 0.0, 3.0, 4.0);
        sk.fix_entity(base);
        sk.fix_entity(line);
        let at = 4.0_f64.atan2(3.0) + turns * TAU;
        let [turn, half] = [at + 0.4, 0.0].map(|v| sk.add_variable(v));
        let angle = sk.add_constraint(Angle {
            l1: base,
            l2: line,
            angle_rad: 0.0,
        });
        assert!(sk.set_constraint_expression(angle, Some(var(turn))));
        give(&mut sk, half, var(turn) / 2.0);
        assert!(sk.solve().converged);
        for (v, want) in [(turn, at), (half, at / 2.0)] {
            let is = worth(&sk, v);
            assert!((is - want).abs() < 1e-9, "{turns}: {is}, not {want}");
        }
    }
}

/// A dimension whose value is a variable that nothing else says anything of is
/// a reading: the geometry does with it what it does without.
#[test]
fn a_variable_that_only_measures_moves_nothing() {
    for s in [1e-3, 1.0, 1e3] {
        for angle in [false, true] {
            let without = edited(s, angle, None);
            for unit in [1e-3, 1.0, 1e3] {
                for start in [0.0, 1.0, 7.0 * s * unit] {
                    let with = edited(s, angle, Some((start, unit)));
                    let off = (with - without).length();
                    assert!(off < 2e-4, "{s}, {unit}, {angle}, from {start}: {off}");
                }
            }
        }
    }
}

#[test]
fn a_drag_takes_the_variables_along() {
    // The height of a rectangle is half its width, whatever that is.
    let mut sk = Sketch::new();
    let (lines, [w, h]) = rectangle(&mut sk, DVec2::ZERO, 8.0, 4.0);
    hold(&mut sk, lines[0], DVec2::ZERO);
    let width = sk.add_variable(0.0);
    assert!(sk.set_constraint_expression(w, Some(var(width))));
    assert!(sk.set_constraint_expression(h, Some(var(width) / 2.0)));
    assert!(sk.solve().converged);
    assert!((worth(&sk, width) - 8.0).abs() < 1e-9);
    assert_eq!(sk.dof(), 1);
    let corner = PointRef::LineEnd(lines[1]);
    let drag = sk.begin_drag(&[corner]);
    for (cursor, at) in [
        ((9.0, 4.5), (9.0, 4.5)),
        // Off the line it can move on, to the nearest point of that.
        ((12.0, 9.0), (13.2, 6.6)),
        ((3.0, 1.0), (2.8, 1.4)),
    ] {
        let frame = sk.drag_to(&drag, &[cursor]);
        assert_eq!(frame.status, SolveStatus::Converged);
        let found = sk.point_coords(corner);
        let off = (found - DVec2::from(at)).length();
        assert!(off < 1e-2, "{cursor:?}: {found}");
        assert!((worth(&sk, width) - found.x).abs() < 1e-9);
    }
    assert!(sk.end_drag(drag).converged);
}

/// The far corner of a free rectangle goes where it would if its sides were
/// not measured.
#[test]
fn a_variable_that_only_measures_is_no_weight_in_a_drag() {
    let far_corner = |measured: bool| {
        let mut sk = Sketch::new();
        let (lines, sizes) = rectangle(&mut sk, DVec2::ZERO, 8.0, 4.0);
        for c in sizes {
            if measured {
                let v = sk.add_variable(0.0);
                assert!(sk.set_constraint_expression(c, Some(var(v) / 25.4)));
            } else {
                sk.remove_constraint(c);
            }
        }
        assert!(sk.solve().converged);
        let drag = sk.begin_drag(&[PointRef::LineEnd(lines[1])]);
        for k in 1..=40 {
            let t = 0.157 * k as f64;
            let cursor = (8.0 + 3.0 * t.sin(), 6.0 - 2.0 * t.cos());
            assert!(sk.drag_to(&drag, &[cursor]).reached);
        }
        sk.point_coords(PointRef::LineStart(lines[0]))
    };
    let off = (far_corner(true) - far_corner(false)).length();
    assert!(off < 1e-3, "{off}");
}

// ── What else is asked of a sketch ───────────────────────────────────────────

/// The rectangle whose height is half its width, the width given: its lines,
/// the dimensions of its sides, the variables for them and what gives those.
struct HalfAsHigh {
    sk: Sketch,
    lines: [EntityId; 4],
    sizes: [usize; 2],
    variables: [EntityId; 2],
    given: [usize; 2],
}

fn half_as_high() -> HalfAsHigh {
    let mut sk = Sketch::new();
    let (lines, sizes) = rectangle(&mut sk, DVec2::ZERO, 8.0, 4.0);
    hold(&mut sk, lines[0], DVec2::ZERO);
    let variables = [sk.add_variable(8.0), sk.add_variable(4.0)];
    let given = [
        give(&mut sk, variables[0], 8.0),
        give(&mut sk, variables[1], var(variables[0]) / 2.0),
    ];
    for (c, v) in sizes.into_iter().zip(variables) {
        assert!(sk.set_constraint_expression(c, Some(var(v))));
    }
    assert!(sk.solve().converged);
    HalfAsHigh {
        sk,
        lines,
        sizes,
        variables,
        given,
    }
}

/// What does not go together is told with what gives the numbers, and not with
/// what has nothing to do with it.
#[test]
fn a_conflict_names_what_gives_a_variable_its_value() {
    let HalfAsHigh {
        mut sk,
        lines,
        sizes: [_, h],
        variables: [width, _],
        given,
    } = half_as_high();
    // Another rectangle of the same width, which is all right.
    let at = DVec2::new(20.0, 0.0);
    let (others, [other, _]) = rectangle(&mut sk, at, 8.0, 3.0);
    hold(&mut sk, others[0], at);
    assert!(sk.set_constraint_expression(other, Some(var(width))));
    let top = sk.add_constraint(Constraint::distance_y(
        PointRef::LineEnd(lines[1]),
        PointRef::LineStart(lines[1]),
        3.0,
    ));
    assert!(!sk.solve().converged);
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1);
    assert_eq!(conflicts[0].constraints, [top, given[1], given[0], h]);
    // Any of them can go.
    for c in [top, given[1], given[0], h] {
        let mut without = sk.clone();
        without.set_constraint_enabled(c, false);
        assert!(without.solve().converged, "{c}");
        assert!(without.conflicts().is_empty(), "{c}");
    }
    // Also what gives it at second and third hand.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 5.0, 0.0);
    let chain = [5.0, 2.5, 1.0].map(|v| sk.add_variable(v));
    let givers = [
        give(&mut sk, chain[0], var(chain[1]) * 2.0),
        give(&mut sk, chain[1], var(chain[2]) + 1.5),
        give(&mut sk, chain[2], 1.0),
    ];
    let [length, other] = [5.0, 6.0].map(|length| sk.add_constraint(LineLength { line, length }));
    assert!(sk.set_constraint_expression(length, Some(var(chain[0]))));
    assert!(!sk.solve().converged);
    let all = [other, length, givers[2], givers[1], givers[0]];
    assert_eq!(sk.conflicts()[0].constraints, all);
    // Two values for one variable.
    let mut sk = half_as_high().sk;
    let twice = give(&mut sk, width, 9.0);
    assert!(!sk.solve().converged);
    assert_eq!(sk.conflicts()[0].constraints, [twice, given[0]]);
}

#[test]
fn a_variable_is_free_until_something_gives_it() {
    let mut sk = Sketch::new();
    let v = sk.add_variable(3.0);
    assert_eq!(sk.dof(), 1);
    assert_eq!(sk.status().entities, [Some(EntityStatus::UnderDefined)]);
    let what = Measure::Value;
    let freedoms = sk.freedoms();
    assert_eq!(
        freedoms[v].as_ref().unwrap().motions,
        [Motion2::Resize { what }]
    );
    let value = |value| VariableValue { variable: v, value };
    let suggested = sk.auto_dimensions(None);
    assert_eq!(format!("{suggested:?}"), format!("{:?}", [value(3.0)]));
    let added = sk.what_if().would_add(&value(3.0));
    assert_eq!((added.verdict, added.removes), (Verdict::Independent, 1));
    sk.add_constraint(value(3.0));
    assert_eq!(sk.dof(), 0);
    assert_eq!(sk.status().entities, [Some(EntityStatus::WellDefined)]);
    let verdict = |v| sk.what_if().would_add(&value(v)).verdict;
    assert_eq!(verdict(3.0), Verdict::Redundant);
    assert_eq!(verdict(4.0), Verdict::Conflicting);
}

/// A dimension that only a variable is measured by takes no freedom away, one
/// that follows another does, and giving the variable takes the last.
#[test]
fn a_probe_knows_what_giving_a_variable_does() {
    let mut sk = Sketch::new();
    let (lines, [w, h]) = rectangle(&mut sk, DVec2::ZERO, 8.0, 4.0);
    hold(&mut sk, lines[0], DVec2::ZERO);
    let width = sk.add_variable(8.0);
    assert!(sk.set_constraint_expression(w, Some(var(width))));
    assert!(sk.set_constraint_expression(h, Some(var(width) / 2.0)));
    assert!(sk.solve().converged);
    let value = VariableValue {
        variable: width,
        value: 8.0,
    };
    let added = sk.what_if().would_add(&value);
    assert_eq!((added.verdict, added.removes), (Verdict::Independent, 1));
    let status = sk.status();
    assert_eq!(status.entities[width], Some(EntityStatus::UnderDefined));
    assert_eq!(status.entities[lines[2]], Some(EntityStatus::UnderDefined));
    sk.add_constraint(value);
    assert_eq!(sk.dof(), 0);
    let defined = |state: &Option<EntityStatus>| *state == Some(EntityStatus::WellDefined);
    assert!(sk.status().entities.iter().all(defined));
}

/// What expressions say of each other is a relation like any other: a right
/// angle between sides of 3, 4 and 5 of something goes without saying, wherever
/// they are and whatever that is.
#[test]
fn what_follows_from_expressions_is_redundant() {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (3.0, 0.0), (0.0, 4.0)];
    let lines = [0, 1, 2].map(|k| {
        let (a, b) = (corners[k], corners[(k + 1) % 3]);
        sk.add_line(a.0, a.1, b.0, b.1)
    });
    for k in 0..3 {
        let next = PointRef::LineStart(lines[(k + 1) % 3]);
        sk.add_constraint(Coincident(PointRef::LineEnd(lines[k]), next));
    }
    let unit = sk.add_variable(1.0);
    for (line, times) in lines.into_iter().zip([3.0, 5.0, 4.0]) {
        let c = sk.add_constraint(LineLength { line, length: 0.0 });
        assert!(sk.set_constraint_expression(c, Some(var(unit) * times)));
    }
    let right = sk.add_constraint(Perpendicular(lines[0], lines[2]));
    assert!(sk.solve().converged);
    // One of the four too many, whichever the diagnosis takes for it.
    assert_eq!(sk.diagnose().redundant.len(), 1);
    assert_eq!(sk.status().constraints[right], ConstraintStatus::Redundant);
}

/// What drives a dimension is what gives the variables in it, by the chain
/// rule: checked against solving for a changed one.
#[test]
fn what_drives_a_dimension_is_what_gives_its_variables() {
    let HalfAsHigh {
        mut sk,
        lines,
        variables: [width, height],
        given,
        ..
    } = half_as_high();
    // A point as far along as the root of the area, and less far up.
    let step = sk.add_variable(0.0);
    give(&mut sk, step, (var(width) * var(height)).sqrt());
    let p = sk.add_point(1.0, 1.0);
    let corner = PointRef::LineStart(lines[0]);
    for (c, value) in [
        (Constraint::distance_x(p, corner, 0.0), var(step)),
        (
            Constraint::distance_y(p, corner, 0.0),
            var(step) - var(width) / 4.0,
        ),
    ] {
        let c = sk.add_constraint(c);
        assert!(sk.set_constraint_expression(c, Some(value)));
    }
    assert!(sk.solve().converged);
    for driven in [
        Constraint::point_distance(p, PointRef::LineEnd(lines[1]), 0.0),
        Constraint::distance_y(p, corner, 0.0),
        VariableValue {
            variable: step,
            value: 0.0,
        },
    ] {
        let by = sk.sensitivities(&driven).unwrap();
        let moved = |by: f64| {
            let mut sk = sk.clone();
            sk.set_constraint_value(given[0], 8.0 + by);
            assert!(sk.solve().converged);
            sk.measure_constraint(&driven).unwrap()
        };
        let fd = (moved(1e-4) - moved(-1e-4)) / 2e-4;
        // The place of the corner, which is held, does not come into it.
        let by: Vec<(usize, f64)> = by.into_iter().filter(|&(c, _)| c == given[0]).collect();
        assert_eq!(by.len(), 1, "{driven:?}: {by:?}");
        assert!((by[0].1 - fd).abs() < 1e-6, "{driven:?}: {by:?}, {fd}");
    }
}

/// Also through a dimension that has an unknown variable in it beside one
/// that is given.
#[test]
fn what_is_given_drives_what_is_found_with_it() {
    // A line of a whole in two parts, one of them a third of the other.
    let mut sk = Sketch::new();
    let [a, b] = [0.0, 2.0].map(|x| sk.add_line(x, 0.0, x + 2.0, 0.0));
    let [whole, part] = [4.0, 0.0].map(|v| sk.add_variable(v));
    let given = give(&mut sk, whole, 4.0);
    for (line, length) in [(a, var(part)), (b, var(whole) - var(part))] {
        let c = sk.add_constraint(LineLength { line, length: 0.0 });
        assert!(sk.set_constraint_expression(c, Some(length)));
    }
    sk.add_constraint(LengthRatio {
        l1: a,
        l2: b,
        ratio: 1.0 / 3.0,
    });
    assert!(sk.solve().converged);
    let by = |line| {
        let driven = LineLength { line, length: 0.0 };
        let by = sk.sensitivities(&driven).unwrap();
        by.iter().find(|&&(c, _)| c == given).unwrap().1
    };
    assert!((by(a) - 0.25).abs() < 1e-9, "{}", by(a));
    assert!((by(b) - 0.75).abs() < 1e-9, "{}", by(b));
}

#[test]
fn a_variable_can_have_limits_and_a_priority() {
    // A height that follows the width, and a width that is to stay under 10.
    let mut sk = Sketch::new();
    let (lines, [w, h]) = rectangle(&mut sk, DVec2::ZERO, 8.0, 4.0);
    hold(&mut sk, lines[0], DVec2::ZERO);
    let width = sk.add_variable(8.0);
    let range = give(&mut sk, width, 8.0);
    assert!(sk.set_constraint_expression(w, Some(var(width))));
    assert!(sk.set_constraint_expression(h, Some(var(width) / 2.0)));
    assert!(sk.set_constraint_limits(range, Some((1.0, 10.0))));
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 1);
    let corner = PointRef::LineEnd(lines[1]);
    let drag = sk.begin_drag(&[corner]);
    sk.drag_to(&drag, &[(14.0, 7.0)]);
    let at = sk.point_coords(corner);
    assert!((at - DVec2::new(10.0, 5.0)).length() < 1e-6, "{at}");
    sk.end_drag(drag);
    // Asked for more, it does not go.
    let wide = Constraint::distance_x(corner, PointRef::LineStart(lines[0]), 12.0);
    let wide = sk.add_constraint(wide);
    assert!(!sk.solve().converged);
    // Unless what keeps the variable may give way.
    assert!(sk.set_constraint_priority(range, 1));
    let r = sk.solve();
    assert_eq!((r.converged, r.satisfied_level), (true, 0));
    assert!((worth(&sk, width) - 12.0).abs() < 1e-9);
    sk.remove_constraint(wide);
    let r = sk.solve();
    assert_eq!((r.converged, r.satisfied_level), (true, 1));
    let is = worth(&sk, width);
    assert!((is - 10.0).abs() < 1e-6, "{is}");
}

/// A range between two dimensions: what one is more than the other, a
/// variable, is not to be more than nothing.
#[test]
fn one_length_is_kept_under_another() {
    let mut sk = Sketch::new();
    let [a, b] = [0.0, 1.0].map(|y| {
        let line = sk.add_line(0.0, y, 3.0 - y, y);
        hold(&mut sk, line, DVec2::new(0.0, y));
        sk.add_constraint(Horizontal(line));
        line
    });
    let [long, short, more] = [0.0; 3].map(|v| sk.add_variable(v));
    for (line, v) in [(a, long), (b, short)] {
        let c = sk.add_constraint(LineLength { line, length: 0.0 });
        assert!(sk.set_constraint_expression(c, Some(var(v))));
    }
    give(&mut sk, more, var(short) - var(long));
    let range = give(&mut sk, more, 0.0);
    assert!(sk.set_constraint_limits(range, Some((f64::NEG_INFINITY, 0.0))));
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 2);
    let end = |line| PointRef::LineEnd(line);
    let drag = sk.begin_drag(&[end(b)]);
    for (x, want) in [(2.5, (3.0, 2.5)), (4.0, (4.0, 4.0)), (3.5, (4.0, 3.5))] {
        assert!(sk.drag_to(&drag, &[(x, 1.0)]).residual < 1e-9);
        let [a, b] = [a, b].map(|line| sk.point_coords(end(line)).x);
        assert!(b <= a + 1e-9, "{x}: {a}, {b}");
        assert!((b - want.1).abs() < 1.1, "{x}: {a}, {b}");
    }
}

/// Where an expression has no value the solve fails, and the geometry stays.
#[test]
fn an_expression_without_a_value_fails_and_moves_nothing() {
    let HalfAsHigh {
        mut sk,
        sizes: [w, _],
        variables: [width, _],
        ..
    } = half_as_high();
    let before = sk.params_snapshot();
    for e in [
        1.0 / (var(width) - var(width)),
        (var(width) - 100.0).sqrt(),
        (var(width) * 2.0).acos(),
    ] {
        assert!(sk.set_constraint_expression(w, Some(e.clone())));
        assert!(!sk.solve().converged, "{e:?}");
        assert_eq!(sk.params_snapshot(), before, "{e:?}");
    }
    assert!(sk.set_constraint_expression(w, Some(var(width))));
    assert!(sk.solve().converged);
}

/// A variable that is found with the geometry goes back with it.
#[test]
fn a_failed_solve_puts_the_variables_back() {
    let mut sk = Sketch::new();
    let held = sk.add_line(0.0, 0.0, 5.0, 0.0);
    sk.fix_entity(held);
    let free = sk.add_line(0.0, 1.0, 3.0, 1.0);
    let v = sk.add_variable(2.0);
    for (line, value) in [(held, var(v)), (free, var(v) * 2.0)] {
        let c = sk.add_constraint(LineLength { line, length: 0.0 });
        assert!(sk.set_constraint_expression(c, Some(value)));
    }
    let length = 4.0;
    sk.add_constraint(LineLength { line: free, length });
    let before = sk.params_snapshot();
    assert!(!sk.solve().converged);
    assert_eq!(sk.params_snapshot(), before);
}

#[test]
fn a_dimension_has_a_number_a_range_or_an_expression() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 5.0, 0.0);
    let level = sk.add_constraint(Horizontal(line));
    let c = sk.add_constraint(LineLength { line, length: 5.0 });
    let v = sk.add_variable(3.0);
    let twice = var(v) * 2.0;
    assert!(!sk.set_constraint_expression(level, Some(var(v))));
    assert!(!sk.set_constraint_expression(99, Some(var(v))));
    assert!(sk.set_constraint_limits(c, Some((1.0, 2.0))));
    assert!(!sk.set_constraint_expression(c, Some(var(v))));
    assert!(sk.set_constraint_limits(c, None));
    assert_eq!(sk.constraint_expression(c), None);
    let revision = sk.topology_revision();
    assert!(sk.set_constraint_expression(c, Some(twice.clone())));
    assert!(sk.topology_revision() > revision);
    assert_eq!(sk.constraint_expression(c), Some(&twice));
    assert_eq!(sk.constraint_value(c), Some(6.0));
    assert!(!sk.set_constraint_value(c, 4.0));
    assert!(!sk.set_constraint_limits(c, Some((1.0, 2.0))));
    // Switched off it is still read, by what the variable is given.
    let given = give(&mut sk, v, 3.0);
    sk.set_constraint_enabled(c, false);
    sk.set_constraint_value(given, 4.0);
    assert_eq!(sk.constraint_value(c), Some(8.0));
    sk.set_constraint_enabled(c, true);
    // A number again: the one it has come to.
    assert!(sk.set_constraint_expression(c, None));
    assert_eq!(sk.constraint_expression(c), None);
    assert_eq!(sk.constraint_value(c), Some(8.0));
    assert!(sk.set_constraint_value(c, 4.0));
    // Another constraint in its place has none.
    assert!(sk.set_constraint_expression(c, Some(twice)));
    sk.replace_constraint(c, LineLength { line, length: 5.0 });
    assert_eq!(sk.constraint_expression(c), None);
}

#[test]
fn the_model_check_reads_expressions() {
    let HalfAsHigh {
        sk,
        lines,
        sizes: [w, _],
        variables: [width, height],
        given,
    } = half_as_high();
    assert_eq!(sk.validate(), Ok(()));
    // Refused; read from a file, what the check says of it.
    let refused = |e: &Expr| !sk.clone().set_constraint_expression(w, Some(e.clone()));
    #[cfg(feature = "serde")]
    let with = |e: Expr| {
        assert!(refused(&e));
        let mut sk = sk.clone();
        unchecked_expression(&mut sk, w, e);
        sk.validate().unwrap_err()
    };
    let wrong = |constraint, entity, found, expected| SketchError::WrongEntityKind {
        constraint,
        entity,
        found,
        expected,
    };
    let variable: &[EntityKind] = &[EntityKind::Variable];
    let line = wrong(w, lines[0], EntityKind::Line, variable);
    let nowhere: SketchError = SketchError::EntityOutOfRange {
        constraint: w,
        entity: 99,
    };
    #[cfg(feature = "serde")]
    {
        assert_eq!(with(var(lines[0]) + 1.0), [line]);
        assert_eq!(with(var(width) - var(99)), [nowhere]);
    }
    #[cfg(not(feature = "serde"))]
    let _ = (line, nowhere);
    assert!(refused(&(var(width) * f64::INFINITY)));
    assert!(refused(&(var(lines[0]) + 1.0)));
    // A variable is no point.
    let mut sketch = sk.clone();
    let c = sketch.constraints_len();
    let held = Constraint::fix_point(PointRef::Point(width), 0.0, 0.0);
    let no_point = wrong(c, width, EntityKind::Variable, &[EntityKind::Point]);
    assert_eq!(sketch.try_add_constraint(held), Err(vec![no_point]));
    assert_eq!(sketch.validate(), Ok(()));
    // What depends on a variable goes with it, as with any entity.
    let mut without = sk.clone();
    assert_eq!(without.remove_entity(width), [w, given[0], given[1]]);
    assert_eq!(without.validate(), Ok(()));
    assert!(!without.is_entity_removed(height));
    assert!(without.solve().converged);
}

#[cfg(feature = "serde")]
#[test]
fn variables_are_stored_and_read_back() {
    let HalfAsHigh {
        mut sk,
        sizes: [w, _],
        variables: [width, _],
        given,
        ..
    } = half_as_high();
    let e = 2.0 * var(width).powi(2).sqrt() - 3.0 / Expr::from(0.5).cos().acos();
    assert!(sk.set_constraint_expression(w, Some(e.clone())));
    assert!(sk.solve().converged);
    let json = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&json).unwrap();
    assert_eq!(back.constraint_expression(w), Some(&e));
    for sk in [&mut sk, &mut back] {
        sk.set_constraint_value(given[0], 11.0);
        assert!(sk.solve().converged);
    }
    assert_eq!(back.params_snapshot(), sk.params_snapshot());
    // One stored before there were any.
    let mut plain = Sketch::new();
    plain.add_line(0.0, 0.0, 1.0, 0.0);
    let mut value = serde_json::to_value(&plain).unwrap();
    assert!(value
        .as_object_mut()
        .unwrap()
        .remove("expressions")
        .is_some());
    let mut read: Sketch = serde_json::from_value(value).unwrap();
    assert!(read.solve().converged);
}
