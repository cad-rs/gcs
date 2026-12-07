//! What is wrong with a sketch and what would mend it (`Sketch::advise`): a
//! conflict with the value each of its dimensions would mend it at and the
//! constraints to take out, a redundant constraint, the dimensions that would
//! define a sketch that can still move; and each fix, made, mends.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Advice, Fix, Problem, Sketch, Verdict};

/// A level rectangle of 4 by 3 (drawn off it) with a corner held, and its
/// diagonal given as `diagonal`: the sketch and the diagonal, width and height
/// dimensions.
fn rectangle(diagonal: f64) -> (Sketch, usize, usize, usize) {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (4.2, 0.1), (4.1, 3.1), (-0.1, 2.9)];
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
    sk.add_constraint(Constraint::Horizontal(sides[2]));
    sk.add_constraint(Constraint::Vertical(sides[1]));
    sk.add_constraint(Constraint::Vertical(sides[3]));
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(sides[0]),
        0.0,
        0.0,
    ));
    let width = sk.add_constraint(Constraint::LineLength {
        line: sides[0],
        length: 4.0,
    });
    let height = sk.add_constraint(Constraint::LineLength {
        line: sides[1],
        length: 3.0,
    });
    let diagonal = sk.add_constraint(Constraint::point_distance(
        PointRef::LineStart(sides[0]),
        PointRef::LineEnd(sides[1]),
        diagonal,
    ));
    (sk, diagonal, width, height)
}

/// `fix` made on a copy of `sk`.
fn made(sk: &Sketch, fix: &Fix) -> Sketch {
    let mut mended = sk.clone();
    match fix {
        Fix::SetValue {
            constraint, value, ..
        } => assert!(mended.set_constraint_value(*constraint, *value)),
        Fix::Remove { constraint } => assert!(mended.remove_constraint(*constraint)),
        Fix::Add { constraint } => {
            mended.add_constraint(constraint.clone());
        }
    }
    mended
}

/// A diagonal of 6 on a rectangle of 4 by 3 conflicts with its sides: set to
/// 5 it holds, and so does a width of √27 or a height of √20; taking out any
/// member of the conflict lets the sketch solve. The diagonal, newest, comes
/// first.
#[test]
fn a_conflict_is_mended_by_a_value_or_by_taking_one_out() {
    let (sk, diagonal, width, height) = rectangle(6.0);
    let advice = sk.advise();
    assert_eq!(advice.len(), 1, "{advice:?}");
    let Advice { problem, fixes } = &advice[0];
    let Problem::Conflict { constraints } = problem else {
        panic!("{problem:?}");
    };
    assert_eq!(constraints[0], diagonal);
    let value_of = |c: usize| {
        fixes.iter().find_map(|f| match f {
            Fix::SetValue {
                constraint, value, ..
            } if *constraint == c => Some(*value),
            _ => None,
        })
    };
    assert!((value_of(diagonal).unwrap() - 5.0).abs() < 1e-9);
    assert!((value_of(width).unwrap() - 27f64.sqrt()).abs() < 1e-9);
    assert!((value_of(height).unwrap() - 20f64.sqrt()).abs() < 1e-9);
    assert!(
        matches!(fixes[0], Fix::SetValue { constraint, now, .. } if constraint == diagonal && now == 6.0)
    );
    for fix in fixes {
        let mut mended = made(&sk, fix);
        assert_eq!(mended.conflicts(), Vec::new(), "{fix:?}");
        assert!(mended.solve().converged, "{fix:?}");
    }
    let removals = fixes
        .iter()
        .filter(|f| matches!(f, Fix::Remove { .. }))
        .count();
    assert_eq!(removals, constraints.len(), "each member can go");
}

/// A constraint said twice is redundant, and taking either out mends it; a
/// rectangle with nothing held can move, and the dimensions offered, each
/// taking a freedom and repeating nothing, define it; a sketch that is fully
/// defined and solves has nothing to mend.
#[test]
fn redundant_and_free_sketches_are_mended() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 0.1);
    sk.add_constraint(Constraint::Horizontal(line));
    let again = sk.add_constraint(Constraint::Horizontal(line));
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), 0.0, 0.0));
    sk.add_constraint(Constraint::LineLength { line, length: 4.0 });
    let advice = sk.advise();
    assert_eq!(advice.len(), 1, "{advice:?}");
    assert!(matches!(advice[0].problem, Problem::Redundant { constraint } if constraint == again));
    let mended = made(&sk, &advice[0].fixes[0]);
    assert!(mended.diagnose().redundant.is_empty());

    let (mut free, ..) = rectangle(5.0);
    for c in (0..free.constraints_len()).rev().take(4) {
        free.remove_constraint(c);
    }
    let dof = free.dof();
    assert!(dof > 0);
    let advice = free.advise();
    assert_eq!(advice.len(), 1, "{advice:?}");
    let Problem::UnderDefined {
        dof: left,
        entities,
    } = &advice[0].problem
    else {
        panic!("{:?}", advice[0].problem);
    };
    assert_eq!((*left, entities.len()), (dof, 4));
    let mut defined = free.clone();
    for fix in &advice[0].fixes {
        let Fix::Add { constraint } = fix else {
            panic!("{fix:?}");
        };
        let adding = defined.what_if().would_add(constraint);
        assert_eq!(adding.verdict, Verdict::Independent, "{constraint:?}");
        let before = defined.dof();
        defined.add_constraint(constraint.clone());
        assert_eq!(defined.dof(), before - adding.removes as i64);
    }
    assert_eq!(defined.dof(), 0);

    // (A diagonal of 5 on 4 by 3 holds, but repeats them: it goes.)
    let (mut good, diagonal, ..) = rectangle(5.0);
    assert!(
        matches!(good.advise()[..], [Advice { problem: Problem::Redundant { constraint }, .. }] if constraint == diagonal)
    );
    good.remove_constraint(diagonal);
    assert!(good.solve().converged);
    assert!(good.advise().is_empty(), "{:?}", good.advise());
}
