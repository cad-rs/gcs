//! Variables of a 3D sketch, and 3D dimensions whose value is an expression
//! of them, as a 2D sketch has them (see `tests/variables.rs`).
//!
//! A variable that is given a value has to be worth exactly what typing the
//! result into every dimension is; one that is not has to be found with the
//! geometry, and to leave that alone where nothing else asks for it.

use gcs::rigid3d::Cursor;
use gcs::space3d::{SpaceConstraint, SpaceEntityId, SpacePointRef, SpaceSketch};
use gcs::{ConstraintStatus, Expr};
use glam::DVec3;

fn var(id: SpaceEntityId) -> Expr {
    Expr::var(id)
}

/// Gives `variable` the value `value`; the constraint that does.
fn give(sk: &mut SpaceSketch, variable: SpaceEntityId, value: impl Into<Expr>) -> usize {
    let c = sk.add_constraint(SpaceConstraint::VariableValue {
        variable,
        value: 0.0,
    });
    match value.into() {
        Expr::Number(v) => assert!(sk.set_constraint_value(c, v)),
        e => assert!(sk.set_constraint_expression(c, Some(e))),
    }
    c
}

/// Two lines from a held corner, one along x and one up z, drawn a little
/// off; the lines, and the dimensions of their lengths (`width` and
/// `height`).
fn bracket(sk: &mut SpaceSketch, width: f64, height: f64) -> ([SpaceEntityId; 2], [usize; 2]) {
    let corner = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(corner);
    let across = sk.add_line(0.0, 0.0, 0.0, 0.9 * width, 0.1, 0.0);
    let up = sk.add_line(0.0, 0.0, 0.0, 0.1, 0.0, 1.1 * height);
    for (line, dx, dz) in [(across, 1.0, 0.0), (up, 0.0, 1.0)] {
        sk.add_constraint(SpaceConstraint::coincident(
            SpacePointRef::LineStart(line),
            corner,
        ));
        sk.add_constraint(SpaceConstraint::LineParallelToDir {
            line,
            dx,
            dy: 0.0,
            dz,
        });
    }
    let sizes = [(across, width), (up, height)]
        .map(|(line, length)| sk.add_constraint(SpaceConstraint::LineLength { line, length }));
    ([across, up], sizes)
}

fn end_of(sk: &SpaceSketch, line: SpaceEntityId) -> DVec3 {
    let (x, y, z) = sk.point_position(SpacePointRef::LineEnd(line)).unwrap();
    DVec3::new(x, y, z)
}

fn worth(sk: &SpaceSketch, variable: SpaceEntityId) -> f64 {
    sk.params[sk.entities[variable].param(0)]
}

#[test]
fn what_is_given_is_as_good_as_typed() {
    let mut typed = SpaceSketch::new();
    let (lines, _) = bracket(&mut typed, 6.0, 2.0);
    let mut given = SpaceSketch::new();
    let (_, sizes) = bracket(&mut given, 6.0, 2.0);
    let w = given.add_variable(1.0);
    let giver = give(&mut given, w, 6.0);
    assert!(given.set_constraint_expression(sizes[0], Some(var(w))));
    assert!(given.set_constraint_expression(sizes[1], Some(var(w) / 3.0)));
    assert_eq!(given.constraint_value(sizes[1]), Some(2.0));
    assert!(typed.solve().converged && given.solve().converged);
    for line in lines {
        assert_eq!(end_of(&typed, line), end_of(&given, line));
    }
    assert_eq!(worth(&given, w), 6.0);
    assert_eq!(typed.dof(), given.dof());
    // A change of what is given is followed, walked if it is far.
    assert!(given.set_constraint_value(giver, 600.0));
    assert!(given.solve().converged);
    assert!((end_of(&given, lines[1]).z - 200.0).abs() < 1e-9);
}

#[test]
fn a_variable_used_all_over_ties_nothing_together() {
    let build = |shared: bool| {
        let mut sk = SpaceSketch::new();
        let w = sk.add_variable(5.0);
        give(&mut sk, w, 5.0);
        for _ in 0..3 {
            let (_, [across, _]) = bracket(&mut sk, 5.0, 1.0);
            if shared {
                assert!(sk.set_constraint_expression(across, Some(var(w))));
            }
        }
        sk
    };
    let (typed, shared) = (build(false), build(true));
    assert_eq!(typed.components().len(), shared.components().len());
    assert_eq!(typed.diagnose(), shared.diagnose());
}

#[test]
fn equations_between_dimensions_are_solved_with_the_geometry() {
    // A triangle in space of circumference 12, one side twice another.
    let mut sk = SpaceSketch::new();
    let corners =
        [(0.0, 0.0, 0.0), (5.0, 0.0, 1.0), (3.0, 3.0, -1.0)].map(|(x, y, z)| sk.add_point(x, y, z));
    sk.fix_entity(corners[0]);
    let (a, b) = (sk.add_variable(0.0), sk.add_variable(0.0));
    let lengths = [var(a), var(b), 12.0 - var(a) - var(b)];
    let mut sides = Vec::new();
    for (k, length) in lengths.into_iter().enumerate() {
        let side = SpaceConstraint::point_distance(corners[k], corners[(k + 1) % 3], 4.0);
        let side = sk.add_constraint(side);
        assert!(sk.set_constraint_expression(side, Some(length)));
        sides.push(side);
    }
    give(&mut sk, a, 2.0 * var(b));
    assert!(sk.solve().converged);
    let measured: Vec<f64> = sides.iter().map(|&s| sk.measure(s).unwrap()).collect();
    assert!(
        (measured.iter().sum::<f64>() - 12.0).abs() < 1e-9,
        "{measured:?}"
    );
    assert!(
        (measured[0] - 2.0 * measured[1]).abs() < 1e-9,
        "{measured:?}"
    );
    assert!((worth(&sk, a) - measured[0]).abs() < 1e-9);
}

#[test]
fn a_variable_that_only_measures_moves_nothing() {
    // The bracket as it is to be, its lengths measured by variables that
    // nothing gives, which start far off what they measure.
    for start in [0.0, 1.0, 700.0] {
        let mut sk = SpaceSketch::new();
        let (lines, sizes) = bracket(&mut sk, 6.0, 2.0);
        assert!(sk.solve().converged);
        let before = lines.map(|l| end_of(&sk, l));
        let variables = sizes.map(|c| {
            let v = sk.add_variable(start);
            assert!(sk.set_constraint_expression(c, Some(var(v) / 25.4)));
            v
        });
        assert!(sk.solve().converged);
        for (line, was) in lines.iter().zip(before) {
            assert!((end_of(&sk, *line) - was).length() < 1e-9, "{start}");
        }
        assert!(
            (worth(&sk, variables[0]) - 6.0 * 25.4).abs() < 1e-6,
            "{start}"
        );
    }
}

#[test]
fn a_drag_takes_the_variables_along() {
    // The height of the bracket is half its width, whatever that is.
    let mut sk = SpaceSketch::new();
    let (lines, sizes) = bracket(&mut sk, 8.0, 4.0);
    let width = sk.add_variable(0.0);
    assert!(sk.set_constraint_expression(sizes[0], Some(var(width))));
    assert!(sk.set_constraint_expression(sizes[1], Some(var(width) / 2.0)));
    assert!(sk.solve().converged);
    // (As wide as it was drawn, more or less: nothing says how wide.)
    let wide = end_of(&sk, lines[0]).x;
    assert!((worth(&sk, width) - wide).abs() < 1e-9);
    assert!((end_of(&sk, lines[1]).z - wide / 2.0).abs() < 1e-9);
    assert_eq!(sk.dof(), 1);
    let drag = sk.begin_drag(&[SpacePointRef::LineEnd(lines[0])]);
    for k in 1..=10 {
        let cursor = DVec3::new(wide + 0.2 * k as f64, 0.0, 0.0);
        let frame = sk.drag_to(&drag, &[Cursor::At(cursor)]);
        assert!(frame.reached, "{k}: {frame:?}");
    }
    assert!(sk.end_drag(drag).converged);
    assert!((worth(&sk, width) - (wide + 2.0)).abs() < 1e-6);
    assert!((end_of(&sk, lines[1]).z - (wide + 2.0) / 2.0).abs() < 1e-6);
}

#[test]
fn a_conflict_names_what_gives_a_variable_its_value() {
    let mut sk = SpaceSketch::new();
    let (lines, sizes) = bracket(&mut sk, 6.0, 2.0);
    let w = sk.add_variable(6.0);
    let giver = give(&mut sk, w, 6.0);
    assert!(sk.set_constraint_expression(sizes[0], Some(var(w))));
    let end = sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineEnd(lines[0]),
        5.0,
        0.0,
        0.0,
    ));
    assert!(!sk.solve().converged);
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1, "{conflicts:?}");
    let named = &conflicts[0].constraints;
    for c in [sizes[0], giver, end] {
        assert!(named.contains(&c), "{c} not in {named:?}");
    }
    // What mends it: the value that gives the variable, or taking out one.
    let advice = sk.advise();
    let fixes = format!("{advice:?}");
    assert!(
        fixes.contains(&format!("SetValue {{ constraint: {giver}, value: 5.0")),
        "{fixes}"
    );
}

#[test]
fn a_variable_is_free_until_something_gives_it() {
    let mut sk = SpaceSketch::new();
    let w = sk.add_variable(3.0);
    assert_eq!(sk.dof(), 1);
    let freedoms = sk.freedoms();
    assert!(freedoms[w].as_ref().is_some_and(|f| !f.motions.is_empty()));
    // What would define it is what it is worth.
    let offered = sk.auto_dimensions(None);
    assert!(
        matches!(offered[..], [SpaceConstraint::VariableValue { variable, value }]
            if variable == w && value == 3.0),
        "{offered:?}"
    );
    give(&mut sk, w, 4.0);
    assert_eq!(sk.dof(), 0);
    assert!(sk.solve().converged);
    assert_eq!(worth(&sk, w), 4.0);
    assert_eq!(sk.status().constraints, [ConstraintStatus::Met]);
}

#[test]
fn what_drives_a_dimension_is_what_gives_its_variables() {
    let mut sk = SpaceSketch::new();
    let (lines, sizes) = bracket(&mut sk, 6.0, 3.0);
    let w = sk.add_variable(6.0);
    let giver = give(&mut sk, w, 6.0);
    assert!(sk.set_constraint_expression(sizes[0], Some(var(w))));
    assert!(sk.set_constraint_expression(sizes[1], Some(var(w) / 2.0)));
    assert!(sk.solve().converged);
    // The top of the bracket rises half as fast as the width is given.
    let top = sk.entities[lines[1]].param(5);
    let d = sk.derivatives();
    let by = d[top].as_ref().expect("determined");
    assert_eq!(by.len(), 1, "{by:?}");
    assert_eq!(by[0].0, giver);
    assert!((by[0].1 - 0.5).abs() < 1e-9, "{by:?}");
    // And what the diagonal from one end to the other measures, as fast as
    // the width over the diagonal, and a quarter of that again.
    let diagonal = SpaceConstraint::point_distance(
        SpacePointRef::LineEnd(lines[0]),
        SpacePointRef::LineEnd(lines[1]),
        0.0,
    );
    let rates = sk.sensitivities(&diagonal).unwrap();
    assert_eq!(rates.len(), 1, "{rates:?}");
    let length = 6.0f64.hypot(3.0);
    assert_eq!(rates[0].0, giver);
    assert!(
        (rates[0].1 - (6.0 + 0.5 * 3.0) / length).abs() < 1e-9,
        "{rates:?}"
    );
}

#[test]
fn a_variable_can_have_limits_and_a_priority() {
    // The width a variable, held between 4 and 5: the end put at 4.5 is
    // kept, at 7 not.
    let build = |at: f64| {
        let mut sk = SpaceSketch::new();
        let (lines, sizes) = bracket(&mut sk, 6.0, 2.0);
        let w = sk.add_variable(6.0);
        let giver = give(&mut sk, w, 6.0);
        assert!(sk.set_constraint_expression(sizes[0], Some(var(w))));
        assert!(sk.set_constraint_limits(giver, Some((4.0, 5.0))));
        let end = SpaceConstraint::fix_point(SpacePointRef::LineEnd(lines[0]), at, 0.0, 0.0);
        sk.add_constraint(end);
        (sk, w, giver)
    };
    let (mut sk, w, _) = build(4.5);
    assert!(sk.solve().converged);
    assert!((worth(&sk, w) - 4.5).abs() < 1e-9);
    let (mut sk, ..) = build(7.0);
    assert!(!sk.solve().converged);
    // A value given at a level above zero gives way.
    let (mut sk, w, giver) = build(4.5);
    assert!(sk.set_constraint_limits(giver, None));
    sk.set_constraint_priority(giver, 1);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 0, "{r:?}");
    assert!((worth(&sk, w) - 4.5).abs() < 1e-9);
}

#[test]
fn a_dimension_has_a_number_a_range_or_an_expression() {
    let mut sk = SpaceSketch::new();
    let (lines, sizes) = bracket(&mut sk, 6.0, 2.0);
    let w = sk.add_variable(6.0);
    assert!(sk.set_constraint_expression(sizes[0], Some(var(w))));
    // An expression is no number to set, nor a range.
    assert!(!sk.set_constraint_value(sizes[0], 3.0));
    assert!(!sk.set_constraint_limits(sizes[0], Some((1.0, 2.0))));
    // A range is no expression.
    assert!(sk.set_constraint_limits(sizes[1], Some((1.0, 3.0))));
    assert!(!sk.set_constraint_expression(sizes[1], Some(var(w))));
    // What is no variable, not there, or no number, is no expression; nor is
    // one of what has no value.
    let corner = 0;
    assert!(!sk.set_constraint_expression(sizes[0], Some(var(corner))));
    assert!(!sk.set_constraint_expression(sizes[0], Some(var(99))));
    assert!(!sk.set_constraint_expression(sizes[0], Some(Expr::Number(f64::NAN))));
    assert!(!sk.set_constraint_expression(1, Some(var(w))));
    assert_eq!(sk.constraint_expression(sizes[0]), Some(&var(w)));
    // Without one, a number again: the one it came to.
    assert!(sk.set_constraint_expression(sizes[0], None));
    assert_eq!(sk.constraint_value(sizes[0]), Some(6.0));
    assert!(sk.set_constraint_value(sizes[0], 7.0));
    // A constraint put in its slot is a number.
    assert!(sk.set_constraint_expression(sizes[0], Some(var(w))));
    sk.replace_constraint(
        sizes[0],
        SpaceConstraint::LineLength {
            line: lines[0],
            length: 5.0,
        },
    );
    assert_eq!(sk.constraint_expression(sizes[0]), None);
    assert!(sk.validate().is_ok());
}

#[test]
fn an_angle_is_an_expression_in_radians() {
    let mut sk = SpaceSketch::new();
    let base = sk.add_line(0.0, 0.0, 0.0, 2.0, 0.0, 0.0);
    sk.fix_entity(base);
    let rod = sk.add_line(0.0, 0.0, 0.0, 1.5, 1.0, 0.5);
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(rod),
        0.0,
        0.0,
        0.0,
    ));
    let t = sk.add_variable(0.0);
    let giver = give(&mut sk, t, 0.35);
    let angle = sk.add_constraint(SpaceConstraint::AngleLineLine {
        l1: base,
        l2: rod,
        angle_rad: 0.0,
    });
    assert!(sk.set_constraint_expression(angle, Some(2.0 * var(t))));
    assert!(sk.solve().converged);
    assert!((sk.measure(angle).unwrap() - 0.7).abs() < 1e-9);
    // How the rod's end follows what gives the angle: twice as fast as it
    // follows the angle.
    let d = sk.derivatives();
    let end_y = sk.entities[rod].param(4);
    let by = d[end_y].clone().unwrap_or_default();
    assert!(by.iter().all(|&(c, _)| c == giver), "{by:?}");
}

#[test]
fn removing_a_variable_takes_what_uses_it() {
    let mut sk = SpaceSketch::new();
    let spare = sk.add_point(9.0, 9.0, 9.0);
    let (_, sizes) = bracket(&mut sk, 6.0, 2.0);
    let w = sk.add_variable(6.0);
    let giver = give(&mut sk, w, 6.0);
    assert!(sk.set_constraint_expression(sizes[1], Some(var(w) / 3.0)));
    // Compacted after something before it goes, it is numbered anew in
    // its expressions too.
    sk.remove_entity(spare);
    let renumbering = sk.compact();
    let w = renumbering.sketch.entities[w].unwrap();
    let to = |c: usize| renumbering.sketch.constraints[c].unwrap();
    assert_eq!(
        sk.constraint_expression(to(sizes[1])),
        Some(&(var(w) / 3.0))
    );
    assert!(sk.validate().is_ok());
    assert!(sk.solve().converged);
    let mut removed = sk.remove_entity(w);
    removed.sort_unstable();
    assert_eq!(removed, [to(sizes[1]), to(giver)]);
    assert!(sk.validate().is_ok());
}

#[test]
fn a_dimension_on_a_point_of_a_workplane_can_have_one() {
    use gcs::PointRef;
    let mut sk = SpaceSketch::new();
    let origin = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(origin);
    let top = sk.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let on = sk.workplane_mut(top).add_point(0.5, 0.5);
    let at = SpacePointRef::on(top, PointRef::Point(on));
    let reach = sk.add_variable(0.0);
    give(&mut sk, reach, 1.5);
    let link = sk.add_constraint(SpaceConstraint::point_distance(origin, at, 1.0));
    assert!(sk.set_constraint_expression(link, Some(2.0 * var(reach))));
    assert!(sk.solve().converged);
    assert!((sk.measure(link).unwrap() - 3.0).abs() < 1e-9);
}

#[cfg(feature = "serde")]
#[test]
fn variables_are_stored_and_read_back() {
    let mut sk = SpaceSketch::new();
    let (_, sizes) = bracket(&mut sk, 6.0, 2.0);
    // A sketch with none stores nothing of them.
    let plain = serde_json::to_value(&sk).unwrap();
    assert!(plain.get("expressions").is_none());
    let w = sk.add_variable(6.0);
    give(&mut sk, w, 6.0);
    assert!(sk.set_constraint_expression(sizes[1], Some(var(w) / 3.0)));
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: SpaceSketch = serde_json::from_str(&text).unwrap();
    assert_eq!(back.constraint_expression(sizes[1]), Some(&(var(w) / 3.0)));
    assert!(back.validate().is_ok());
    assert!(sk.solve().converged && back.solve().converged);
    assert_eq!(sk.params, back.params);
    // One of what is no variable is caught by the check of a model read.
    let mut wrong: serde_json::Value = serde_json::from_str(&text).unwrap();
    wrong["expressions"][sizes[1]] = serde_json::to_value(var(0)).unwrap();
    let wrong: SpaceSketch = serde_json::from_value(wrong).unwrap();
    assert!(wrong.validate().is_err());
}

/// As in 2D: a soft value of a variable that is not met is not what an
/// expression of the variable comes to.
#[test]
fn a_soft_value_not_met_is_not_the_value_of_an_expression() {
    let mut s = SpaceSketch::new();
    let a = SpacePointRef::Point(s.add_point(0.0, 0.0, 0.0));
    let b = SpacePointRef::Point(s.add_point(0.3, 0.0, 0.0));
    let v = s.add_variable(0.0);
    let apart = s.add_constraint(SpaceConstraint::point_distance(a, b, 0.5));
    let wish = s.add_constraint(SpaceConstraint::VariableValue {
        variable: v,
        value: -4.0,
    });
    assert!(s.set_constraint_priority(wish, 1));
    assert!(s.set_constraint_expression(apart, Some(0.25 * var(v))));
    let result = s.solve();
    assert!(result.converged);
    assert_eq!(result.satisfied_level, 0);
    let (value, measured) = (
        s.constraint_value(apart).unwrap(),
        s.measure(apart).unwrap(),
    );
    assert!(
        value >= 0.0 && (value - measured).abs() < 1e-9,
        "{value} {measured}"
    );
}
