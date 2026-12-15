//! How a solution follows its dimensions (`Sketch::derivatives`): every
//! parameter's derivative with respect to every dimension, as central
//! differences of solves have it; none for what is not determined; and those
//! of a dimension given by an expression, of what gives its variables.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Expr, Sketch};

/// A level rectangle with its lower left corner held, `width` wide and
/// `height` high: the sketch, its sides, and the two dimensions.
fn rectangle(width: f64, height: f64) -> (Sketch, [usize; 4], usize, usize) {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)];
    let sides = [0, 1, 2, 3].map(|i| {
        let ((ax, ay), (bx, by)) = (corners[i], corners[(i + 1) % 4]);
        sk.add_line(ax, ay, bx, by)
    });
    for i in 0..4 {
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(sides[i]),
            PointRef::LineStart(sides[(i + 1) % 4]),
        ));
    }
    sk.add_constraint(Constraint::Horizontal(sides[0]));
    sk.add_constraint(Constraint::Vertical(sides[1]));
    sk.add_constraint(Constraint::Horizontal(sides[2]));
    sk.add_constraint(Constraint::Vertical(sides[3]));
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(sides[0]),
        0.0,
        0.0,
    ));
    let w = sk.add_constraint(Constraint::LineLength {
        line: sides[0],
        length: width,
    });
    let h = sk.add_constraint(Constraint::LineLength {
        line: sides[1],
        length: height,
    });
    (sk, sides, w, h)
}

/// The derivatives of `sk`'s parameters with respect to dimension `c`, by
/// central differences of solves: each parameter's change per unit change of
/// the value, with the others held.
fn differences(sk: &Sketch, c: usize) -> Vec<f64> {
    let value = sk.constraint_value(c).unwrap();
    let h = 1e-6 * value.abs().max(1.0);
    let at = |v: f64| {
        let mut moved = sk.clone();
        assert!(moved.set_constraint_value(c, v));
        assert!(moved.solve().converged);
        moved.params_snapshot()
    };
    let (up, down) = (at(value + h), at(value - h));
    up.iter()
        .zip(&down)
        .map(|(u, d)| (u - d) / (2.0 * h))
        .collect()
}

/// `derivatives()` as a dense column of dimension `c`.
fn column(d: &[Option<Vec<(usize, f64)>>], c: usize) -> Vec<f64> {
    (d.iter())
        .map(|p| {
            let by = p.as_ref().expect("determined");
            by.iter().find(|&&(k, _)| k == c).map_or(0.0, |&(_, v)| v)
        })
        .collect()
}

/// Every parameter of a fully defined rectangle follows its width and height
/// as differences of solves say: the right side's x by the width, one for
/// one, its top's y by the height; the held corner by nothing.
#[test]
fn a_rectangle_follows_its_width_and_height() {
    let (mut sk, sides, w, h) = rectangle(4.0, 3.0);
    assert!(sk.solve().converged);
    let d = sk.derivatives();
    assert_eq!(d.len(), sk.params_snapshot().len());
    for c in [w, h] {
        let exact = column(&d, c);
        let differenced = differences(&sk, c);
        for (p, (e, f)) in exact.iter().zip(&differenced).enumerate() {
            assert!(
                (e - f).abs() < 1e-6,
                "parameter {p} by {c}: {e} against {f}"
            );
        }
    }
    // The right side's end: x by the width, y by the height.
    let end = sk.entities[sides[1]].param_start + 2;
    assert_eq!(column(&d, w)[end], 1.0);
    assert_eq!(column(&d, h)[end + 1], 1.0);
}

/// What can still move is not determined, and has none; what is held has no
/// dimension it follows; a point that only the free part touches moves
/// freely.
#[test]
fn what_is_free_has_none() {
    let (mut sk, sides, w, _) = rectangle(4.0, 3.0);
    let free = sk.add_line(10.0, 0.0, 12.0, 1.0);
    let alone = sk.add_point(-5.0, -5.0);
    sk.add_constraint(Constraint::LineLength {
        line: free,
        length: 2.0,
    });
    sk.fix_entity(alone);
    assert!(sk.solve().converged);
    let d = sk.derivatives();
    let start = |e: usize| sk.entities[e].param_start;
    for p in start(free)..start(free) + 4 {
        assert!(d[p].is_none(), "the free line's parameter {p}");
    }
    for p in start(alone)..start(alone) + 2 {
        assert_eq!(d[p].as_deref(), Some(&[][..]), "held");
    }
    assert!(d[start(sides[1]) + 2].as_ref().unwrap().contains(&(w, 1.0)));
}

/// A width given by an expression of a variable drives nothing itself: the
/// constraint that gives the variable its value does, twice as much where
/// the width is twice the variable.
#[test]
fn an_expression_drives_through_its_variables() {
    let (mut sk, sides, w, _) = rectangle(4.0, 3.0);
    let x = sk.add_variable(2.0);
    let given = sk.add_constraint(Constraint::VariableValue {
        variable: x,
        value: 2.0,
    });
    sk.set_constraint_expression(w, Some(2.0 * Expr::var(x)));
    assert!(sk.solve().converged);
    let d = sk.derivatives();
    let end = sk.entities[sides[1]].param_start + 2;
    let by = d[end].as_ref().unwrap();
    assert!(by.iter().all(|&(c, _)| c != w), "{by:?}");
    let (_, slope) = by.iter().find(|&&(c, _)| c == given).unwrap();
    assert!((slope - 2.0).abs() < 1e-9, "{by:?}");
}

/// Variants solved at once are each what a copy set to them and solved comes
/// to, to the last bit; one that cannot be met says so; the sketch is not
/// touched.
#[test]
fn variants_are_solved_as_copies_are() {
    let (mut sk, _, w, h) = rectangle(4.0, 3.0);
    assert!(sk.solve().converged);
    let before = sk.params_snapshot();
    let variants: Vec<Vec<(usize, f64)>> = (1..=12)
        .map(|k| vec![(w, 4.0 + k as f64 * 0.5), (h, 3.0 - k as f64 * 0.1)])
        .chain([vec![(w, -1.0)]])
        .collect();
    let solved = sk.solve_variants(&variants, &gcs::SolveOptions::default());
    assert_eq!(solved.len(), variants.len());
    for (values, (result, params)) in variants.iter().zip(&solved) {
        let mut copy = sk.clone();
        for &(c, v) in values {
            copy.set_constraint_value(c, v);
        }
        let alone = copy.solve();
        assert_eq!(result.converged, alone.converged);
        assert_eq!(params, &copy.params_snapshot(), "{values:?}");
    }
    assert!(solved[..12].iter().all(|(r, _)| r.converged));
    assert!(!solved[12].0.converged, "a negative width");
    assert_eq!(sk.params_snapshot(), before);
}
