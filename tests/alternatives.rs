//! Other solutions of a sketch its dimensions define, the nearest first
//! (`Sketch::alternatives`): a triangle turned over, the other way a
//! four-bar goes together; each a solution, apart from the rest, the same
//! every time; none for a sketch that can still move.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Alternative, Sketch};

/// Whether `params` are a solution of `sk`: solved from there, it does not
/// move.
fn is_solution(sk: &Sketch, params: &[f64]) -> bool {
    let mut at = sk.clone();
    at.set_params(params.to_vec());
    let r = at.solve();
    r.converged && r.iterations == 0
}

/// Every alternative a solution, apart from where the sketch is and from
/// each other, the nearest first; the same when asked again.
fn sound(sk: &Sketch, found: &[Alternative]) {
    let here = sk.params_snapshot();
    for (k, a) in found.iter().enumerate() {
        assert!(is_solution(sk, &a.params), "alternative {k}");
        assert!(a.distance > 1e-6);
        if k > 0 {
            assert!(found[k - 1].distance <= a.distance);
        }
        let d: f64 = (a.params.iter().zip(&here))
            .map(|(x, y)| (x - y).powi(2))
            .sum();
        assert!((d.sqrt() - a.distance).abs() < 1e-9);
    }
    assert_eq!(
        found,
        sk.alternatives(found.len(), 32).as_slice(),
        "the same again"
    );
}

/// A triangle on a level base from the origin, its three sides given: turned
/// over, its apex below the base, is the nearest other solution.
#[test]
fn a_triangle_turned_over() {
    let mut sk = Sketch::new();
    let base = sk.add_line(0.0, 0.0, 5.0, 0.0);
    let right = sk.add_line(5.0, 0.0, 2.0, 3.0);
    let left = sk.add_line(2.0, 3.0, 0.0, 0.0);
    for (a, b) in [(base, right), (right, left), (left, base)] {
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(a),
            PointRef::LineStart(b),
        ));
    }
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(base), 0.0, 0.0));
    sk.add_constraint(Constraint::Horizontal(base));
    for (line, length) in [(base, 5.0), (right, 4.0), (left, 3.0)] {
        sk.add_constraint(Constraint::LineLength { line, length });
    }
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    let apex = |params: &[f64]| {
        let mut at = sk.clone();
        at.set_params(params.to_vec());
        at.point_coords(PointRef::LineEnd(right))
    };
    let here = apex(&sk.params_snapshot());
    let found = sk.alternatives(8, 32);
    assert!(!found.is_empty());
    sound(&sk, &found);
    let turned = found
        .iter()
        .map(|a| apex(&a.params))
        .find(|p| (p.x - here.x).abs() < 1e-9 && (p.y + here.y).abs() < 1e-9);
    assert!(
        turned.is_some(),
        "the apex below: {:?}",
        found.iter().map(|a| apex(&a.params)).collect::<Vec<_>>()
    );
}

/// A four-bar with its ground and crank held: the coupler and the rocker meet
/// above the ground or below it, and each finds the other.
#[test]
fn the_other_way_a_four_bar_goes_together() {
    let mut sk = Sketch::new();
    let (a, d) = (sk.add_point(0.0, 0.0), sk.add_point(4.0, 0.0));
    let (b, c) = (sk.add_point(0.6, 0.8), sk.add_point(3.0, 2.0));
    sk.fix_entity(a);
    sk.fix_entity(d);
    sk.fix_entity(b);
    sk.add_constraint(Constraint::point_distance(b, c, 3.5));
    sk.add_constraint(Constraint::point_distance(c, d, 2.5));
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    let above = sk.point_coords(PointRef::Point(c));
    assert!(above.y > 0.0);
    let found = sk.alternatives(4, 32);
    assert_eq!(found.len(), 1, "two ways in all: {found:?}");
    sound(&sk, &found);
    let mut other = sk.clone();
    other.set_params(found[0].params.clone());
    let below = other.point_coords(PointRef::Point(c));
    // The reflection of C in the line through B and D.
    let (pb, pd) = (
        sk.point_coords(PointRef::Point(b)),
        sk.point_coords(PointRef::Point(d)),
    );
    let along = (pd - pb).normalize();
    let foot = pb + along * (above - pb).dot(along);
    assert!((below - (2.0 * foot - above)).length() < 1e-9, "{below}");
}

/// A sketch that can still move has its solutions in a continuum: none.
#[test]
fn none_for_what_can_move() {
    let mut sk = Sketch::new();
    let (p, q) = (sk.add_point(0.0, 0.0), sk.add_point(3.0, 4.0));
    sk.fix_entity(p);
    sk.add_constraint(Constraint::point_distance(p, q, 5.0));
    assert!(sk.solve().converged);
    assert!(sk.alternatives(8, 32).is_empty());
}
