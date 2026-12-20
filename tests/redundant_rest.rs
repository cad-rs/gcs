//! Redundant constraints that disagree a little ([`SolveStatus::ConvergedRedundant`],
//! C-64): a model saved by another system has its numbers to that system's
//! precision, and a dimension can be typed in rounded. No geometry meets
//! all of them to the tolerance; the solve comes to rest where they are met
//! as nearly as they agree, says so, and counts as converged, as the
//! diagnosis reads them as no conflict. A disagreement the diagnosis reads
//! as a conflict still stalls.

use gcs::constraint::Constraint::*;
use gcs::entity::PointRef;
use gcs::rigid3d::{
    diagnose_assembly, Constraint as Mate, ConstraintSolver, ConstraintSystem, Frame, Joint,
};
use gcs::{Constraint, Sketch, SolveStatus};
use glam::{DQuat, DVec2, DVec3};
use std::f64::consts::FRAC_PI_2;

fn fixed(p: usize, x: f64, y: f64) -> Constraint {
    Fixed {
        point: PointRef::Point(p),
        x,
        y,
    }
}

/// A point 60 from one fixed point and 80 from another 100 away, at
/// (36, 48), and 48 plus `off` from the fixed foot of its height: the last
/// dimension is implied by the others, and disagrees with them by `off`.
fn triangle(off: f64) -> (Sketch, usize) {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(100.0, 0.0);
    let foot = sk.add_point(36.0, 0.0);
    let c = sk.add_point(30.0, 40.0);
    sk.add_constraint(fixed(a, 0.0, 0.0));
    sk.add_constraint(fixed(b, 100.0, 0.0));
    sk.add_constraint(fixed(foot, 36.0, 0.0));
    sk.add_constraint(Constraint::point_distance(a, c, 60.0));
    sk.add_constraint(Constraint::point_distance(b, c, 80.0));
    sk.add_constraint(Constraint::point_distance(foot, c, 48.0 + off));
    (sk, c)
}

#[test]
fn a_dimension_typed_in_rounded_is_met_as_nearly_as_it_agrees() {
    let (mut sk, c) = triangle(3e-8);
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::ConvergedRedundant, "{result:?}");
    assert!(result.converged && result.residual < 1e-7, "{result:?}");
    let at = sk.point_coords(PointRef::Point(c));
    assert!((at - DVec2::new(36.0, 48.0)).length() < 1e-7, "{at}");
    // The diagnosis reads it as no conflict: the dimension is partially
    // redundant.
    let d = sk.diagnose();
    assert!(d.conflicting.is_empty(), "{d:?}");
    assert!(d.partially_redundant.contains(&5), "{d:?}");
}

#[test]
fn a_dimension_that_disagrees_more_still_stalls() {
    let (mut sk, _) = triangle(1e-3);
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::Stalled, "{result:?}");
    assert!(!result.converged);
    assert!(!sk.diagnose().conflicting.is_empty());
}

/// A D in metres, its back a half arc 15 mm across and its top and bottom
/// two lines from the ends of the arc, the top one held whole (projected
/// from elsewhere) and the bottom one at its far end: the bottom line is
/// parallel to the top one, twice, and as far from it as the arc is
/// across, which the ends of the arc meet only where the arc stands
/// upright (a chord as long as the diameter).
fn d_shape() -> Sketch {
    let (r, x) = (0.0075, -0.0375);
    let mut sk = Sketch::new();
    let arc = sk.add_arc(x, r, r, FRAC_PI_2, 3.0 * FRAC_PI_2);
    let low = sk.add_line(x, 0.0, 0.0, 0.0);
    let high = sk.add_line(x, 2.0 * r, 0.0, 2.0 * r);
    sk.add_constraint(Diameter {
        circle: arc,
        diameter: 2.0 * r,
    });
    sk.add_constraint(Parallel(low, high));
    sk.add_constraint(Parallel(high, low));
    sk.add_constraint(PointLineDistance {
        point: PointRef::LineStart(high),
        line: low,
        distance: 2.0 * r,
    });
    sk.add_constraint(Coincident(
        PointRef::ArcStart(arc),
        PointRef::LineStart(high),
    ));
    sk.add_constraint(Coincident(PointRef::ArcEnd(arc), PointRef::LineStart(low)));
    assert!(sk.fix_entity(high));
    let end = sk.entities[low].param_start + 2;
    assert!(sk.fix_param(end) && sk.fix_param(end + 1));
    sk
}

#[test]
fn a_block_that_comes_to_rest_short_is_solved_whole() {
    // Solved by blocks, one of them comes to rest short of a solution from
    // about one start in four, with its equations nearly met; the D whole
    // meets them all.
    let drawn = d_shape();
    for seed in 0..300 {
        let mut sk = drawn.clone();
        sk.drift_free_params(0.01 * 0.02, seed);
        let result = sk.solve();
        assert_eq!(
            result.status,
            SolveStatus::Converged,
            "seed {seed}: {result:?}"
        );
        assert!(result.residual < 2e-11, "seed {seed}: {result:?}");
    }
}

/// Two points held where they are and a distance between them that is off
/// by `off`: nothing can move.
fn held(off: f64) -> Sketch {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(100.0, 0.0);
    assert!(sk.fix_entity(a) && sk.fix_entity(b));
    sk.add_constraint(Constraint::point_distance(a, b, 100.0 + off));
    sk
}

#[test]
fn where_nothing_can_move_it_is_held_as_the_diagnosis_holds_it() {
    // Over the tolerance, under the diagnosis's bound for a conflict.
    let mut sk = held(5e-10);
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::ConvergedRedundant, "{result:?}");
    assert!(result.converged);
    assert!(sk.diagnose().conflicting.is_empty());
    // Over that bound.
    let mut sk = held(5e-8);
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::Stalled, "{result:?}");
    assert!(!sk.diagnose().conflicting.is_empty());
}

/// A shaft (body 1) in two bores of a fixed block (body 0), 50 mm apart
/// along Z, the second bore `off` to the side of the first; the shaft
/// starts turned and moved a little.
fn shaft(off: f64) -> (ConstraintSystem, Vec<DVec3>, Vec<DQuat>) {
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Mate::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let at = |x: f64, z: f64| Frame::new(DVec3::new(x, 0.0, z), DQuat::IDENTITY);
    system.add_constraint(Mate::joint(
        0,
        at(0.0, 0.0),
        1,
        at(0.0, 0.0),
        Joint::Cylindrical,
    ));
    system.add_constraint(Mate::joint(
        0,
        at(off, 0.05),
        1,
        at(0.0, 0.05),
        Joint::Cylindrical,
    ));
    let positions = vec![DVec3::ZERO, DVec3::new(1e-3, -2e-3, 4e-3)];
    let rotations = vec![
        DQuat::IDENTITY,
        DQuat::from_scaled_axis(DVec3::new(0.01, -0.02, 0.3)),
    ];
    (system, positions, rotations)
}

#[test]
fn a_shaft_in_bores_a_billionth_of_a_metre_apart_is_assembled() {
    let (system, positions, rotations) = shaft(1e-9);
    let result = ConstraintSolver::new().solve_from(&system, positions, rotations);
    assert_eq!(result.status, SolveStatus::ConvergedRedundant, "{result:?}");
    assert!(result.converged && result.residual < 1e-8, "{result:?}");
    // The shaft stands along Z, between the two bores.
    let axis = result.rotations[1] * DVec3::Z;
    let p = result.positions[1];
    assert!(axis.cross(DVec3::Z).length() < 1e-7, "{axis}");
    assert!(p.x.abs() < 1e-8 && p.y.abs() < 1e-8, "{p}");
    let d = diagnose_assembly(&system, &result.positions, &result.rotations);
    assert!(d.conflicting.is_empty(), "{d:?}");
}

#[test]
fn a_shaft_in_bores_a_tenth_of_a_millimetre_apart_stalls() {
    let (system, positions, rotations) = shaft(1e-4);
    let result = ConstraintSolver::new().solve_from(&system, positions.clone(), rotations.clone());
    assert_eq!(result.status, SolveStatus::Stalled, "{result:?}");
    assert!(!result.converged);
    assert!(!diagnose_assembly(&system, &positions, &rotations)
        .conflicting
        .is_empty());
}
