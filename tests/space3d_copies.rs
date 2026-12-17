//! Copies in a 3D sketch (`SpaceSketch::add_copy`): an entity that is the
//! image of another, mirrored in a plane, moved, or turned about a line.
//!
//! What is asked of them: a copy takes as many freedoms as its entity has,
//! whatever it is and however it is made, and says nothing twice; it follows
//! its original, and what it is made by; the angle of a turn is a dimension,
//! with a value, an expression and a derivative; what cannot be copied is
//! refused; and a copy is stored, compacted and removed with the rest.

use std::f64::consts::{FRAC_PI_2, TAU};

use gcs::space3d::{
    SpaceBy, SpaceConstraint, SpaceEntityId, SpaceEntityKind, SpaceFrame3, SpacePointRef,
    SpaceSketch,
};
use gcs::{ConstraintStatus, Expr, SketchError};
use glam::DVec3;

/// A sketch with what copies are made by, all held: a plane, an axis, two
/// points; and their ids, in that order.
fn makers() -> (SpaceSketch, [SpaceEntityId; 4]) {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(1.0, 0.2, -0.1, 4.0);
    let axis = sk.add_line(-1.0, 0.5, 0.0, -0.8, 0.7, 1.0);
    let from = sk.add_point(0.0, 0.0, 0.0);
    let to = sk.add_point(1.5, -0.5, 2.0);
    for e in [plane, axis, from, to] {
        sk.fix_entity(e);
    }
    (sk, [plane, axis, from, to])
}

/// One entity of each kind there is to copy, drawn somewhere in `sk`.
fn originals(sk: &mut SpaceSketch) -> Vec<SpaceEntityId> {
    let frame = SpaceFrame3::sanitized(DVec3::new(0.3, 0.4, 1.0), DVec3::X, 0.2, 2.0);
    vec![
        sk.add_point(2.0, 1.0, 0.5),
        sk.add_line(1.0, 2.0, 0.0, 2.5, 3.0, 1.0),
        sk.add_plane(0.2, 0.9, 0.3, 1.5),
        sk.add_sphere(3.0, -1.0, 1.0, 0.7),
        sk.add_cylinder(1.0, 1.0, 1.0, 0.2, 0.3, 1.0, 0.4),
        sk.add_cone([2.0, 2.0, -1.0], [0.1, 1.0, 0.2], 0.5),
        sk.add_torus([0.5, -2.0, 1.0], [1.0, 0.3, 0.2], 1.5, 0.3),
        sk.add_spline(&[
            (0.0, 3.0, 0.0),
            (1.0, 4.0, 0.5),
            (2.0, 3.5, 1.0),
            (3.0, 4.0, 0.0),
        ]),
        sk.add_circle(1.0, -1.0, 2.0, 0.6, frame),
        sk.add_arc(-1.0, -1.0, 2.0, 0.6, frame),
    ]
}

fn ways([plane, axis, from, to]: [SpaceEntityId; 4]) -> [SpaceBy; 3] {
    [
        SpaceBy::Mirror(plane),
        SpaceBy::Move {
            from: SpacePointRef::Point(from),
            to: SpacePointRef::Point(to),
            times: 1.5,
        },
        SpaceBy::Turn {
            axis,
            angle_rad: 1.1,
        },
    ]
}

fn round(kind: SpaceEntityKind) -> bool {
    matches!(
        kind,
        SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc
    )
}

#[test]
fn a_copy_takes_as_many_freedoms_as_its_entity_has() {
    // Each kind by each way: the copy adds no freedom and repeats nothing,
    // and drawn where it is to be it holds already.
    let (base, by) = makers();
    let mut copies = 0;
    for (k, way) in ways(by).into_iter().enumerate() {
        let mut sk = base.clone();
        let all = originals(&mut sk);
        let before = sk.diagnose();
        for &of in &all {
            if round(sk.entities[of].kind) && k != 1 {
                continue;
            }
            let (is, c) = sk.add_copy(of, way);
            assert_eq!(sk.entities[is].kind, sk.entities[of].kind);
            let r = sk.solve();
            assert!(r.converged && r.iterations == 0, "{way:?} of {of}: {r:?}");
            assert_eq!(sk.status().constraints[c], ConstraintStatus::Met);
            copies += 1;
        }
        let after = sk.diagnose();
        assert_eq!(after.dof, before.dof, "{way:?}");
        assert!(after.redundant.is_empty(), "{way:?}: {:?}", after.redundant);
        assert!(after.conflicting.is_empty(), "{way:?}");
    }
    assert_eq!(copies, 26);
}

#[test]
fn a_copy_follows_its_original_and_what_it_is_made_by() {
    for way in ways(makers().1) {
        let (mut sk, makers) = makers();
        let line = sk.add_line(1.0, 2.0, 0.0, 2.5, 3.0, 1.0);
        let (copy, _) = sk.add_copy(line, way);
        // The original is put elsewhere, and what makes the copy moves.
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineStart(line),
            -2.0,
            1.0,
            3.0,
        ));
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineEnd(line),
            0.0,
            -1.0,
            4.0,
        ));
        for maker in makers {
            sk.unfix_entity(maker);
        }
        let held = makers.map(|m| {
            let e = &sk.entities[m];
            sk.params[e.param_start..e.param_start + e.param_count()].to_vec()
        });
        let [plane, axis, from, to] = makers;
        let shifted = |v: &[f64], by: f64| v.iter().map(|x| x + by).collect::<Vec<_>>();
        let hold = |sk: &mut SpaceSketch, e: SpaceEntityId, at: &[f64]| {
            let first = sk.entities[e].param(0);
            sk.params[first..first + at.len()].copy_from_slice(at);
            sk.fix_entity(e);
        };
        hold(&mut sk, plane, &[1.0, 0.2, -0.1, 3.0]);
        hold(&mut sk, axis, &shifted(&held[1], 0.25));
        hold(&mut sk, from, &held[2]);
        hold(&mut sk, to, &shifted(&held[3], -0.5));
        assert!(sk.solve().converged, "{way:?}");
        let SpaceConstraint::Copy { .. } = sk.constraints[0] else {
            panic!("the copy");
        };
        let mut f = vec![0.0; sk.constraints[0].equation_count(&sk.entities)];
        sk.constraints[0].residuals(&sk.params, &sk.entities, &mut f);
        assert!(f.iter().all(|r| r.abs() < 1e-9), "{way:?}: {f:?}");
        assert!(sk.validate().is_ok());
        assert_ne!(copy, line);
    }
}

#[test]
fn the_angle_of_a_turn_is_a_dimension() {
    // Posts round an upright axis, the angle between each a variable.
    let mut sk = SpaceSketch::new();
    let axis = sk.add_line(0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    sk.fix_entity(axis);
    let post = sk.add_line(3.0, 0.0, 0.0, 3.0, 0.0, 2.0);
    sk.fix_entity(post);
    let step = sk.add_variable(0.0);
    let giver = sk.add_constraint(SpaceConstraint::VariableValue {
        variable: step,
        value: TAU / 6.0,
    });
    let mut turned = Vec::new();
    for k in 1..6 {
        let by = SpaceBy::Turn {
            axis,
            angle_rad: f64::from(k) * TAU / 6.0,
        };
        let (copy, c) = sk.add_copy(post, by);
        assert!(sk.set_constraint_expression(c, Some(f64::from(k) * Expr::var(step))));
        turned.push((copy, c));
    }
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    // A quarter turn between each: the second is where the first was turned
    // half a turn.
    assert!(sk.set_constraint_value(giver, FRAC_PI_2));
    assert!(sk.solve().converged);
    let (x, y, _) = sk
        .point_position(SpacePointRef::LineStart(turned[1].0))
        .unwrap();
    assert!((x + 3.0).abs() < 1e-9 && y.abs() < 1e-9, "{x} {y}");
    // (Three quarters round measures as a quarter the other way: what a copy
    // measures is the angle at the turn nearest nothing, as in 2D.)
    assert!((sk.measure(turned[2].1).unwrap() + FRAC_PI_2).abs() < 1e-9);
    // How the third post's foot follows what gives the step: three times as
    // fast as a point three from the axis goes round.
    let foot = sk.entities[turned[2].0].param(0);
    sk.unfix_entity(post);
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(post),
        3.0,
        0.0,
        0.0,
    ));
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineEnd(post),
        3.0,
        0.0,
        2.0,
    ));
    assert!(sk.solve().converged);
    let d = sk.derivatives();
    let by = d[foot].as_ref().expect("determined");
    assert_eq!(by.len(), 1, "{by:?}");
    assert_eq!(by[0].0, giver);
    // The foot of the third is at 3 (cos 3θ, sin 3θ): dx/dθ = −9 sin 3θ.
    let expected = -9.0 * (3.0 * FRAC_PI_2).sin();
    assert!((by[0].1 - expected).abs() < 1e-6, "{by:?}");
    // A copy's angle that is a number is set as any dimension's is.
    let (_, plain) = sk.add_copy(
        post,
        SpaceBy::Turn {
            axis,
            angle_rad: 0.3,
        },
    );
    assert!(sk.set_constraint_value(plain, 0.6));
    assert!(sk.solve().converged);
    assert!((sk.measure(plain).unwrap() - 0.6).abs() < 1e-9);
}

#[test]
fn what_cannot_be_copied_is_refused() {
    let (mut sk, [plane, axis, from, to]) = makers();
    let all = originals(&mut sk);
    let (point, line, circle) = (all[0], all[1], all[8]);
    // A copy of itself, of another kind, made by its own copy, a circle
    // turned: the model check says so.
    let copy = |of, is, by| SpaceConstraint::Copy {
        of,
        is,
        by: Box::new(by),
    };
    let misfit = |sk: &SpaceSketch, c: SpaceConstraint| {
        let errors = sk.check_constraint(&c).unwrap_err();
        assert!(
            matches!(errors[..], [SketchError::Misfit { .. }]),
            "{errors:?}"
        );
    };
    let turn = SpaceBy::Turn {
        axis,
        angle_rad: 0.5,
    };
    misfit(&sk, copy(point, point, turn));
    misfit(&sk, copy(point, line, turn));
    misfit(&sk, copy(line, axis, turn));
    misfit(&sk, copy(circle, all[9], turn));
    // What it is made by has to be there, and of its kind.
    let wrong = sk.check_constraint(&copy(point, from, SpaceBy::Mirror(axis)));
    assert!(wrong.is_err());
    let far = sk.check_constraint(&copy(
        point,
        to,
        SpaceBy::Move {
            from: SpacePointRef::Point(99),
            to: SpacePointRef::Point(from),
            times: 1.0,
        },
    ));
    assert!(far.is_err());
    // A circle moved is a copy; turned, mirrored, it is none; nor is a
    // variable one.
    let (moved, _) = sk.add_copy(
        circle,
        SpaceBy::Move {
            from: SpacePointRef::Point(from),
            to: SpacePointRef::Point(to),
            times: 1.0,
        },
    );
    assert_eq!(sk.entities[moved].frame, sk.entities[circle].frame);
    let refuses = |sk: &SpaceSketch, of: SpaceEntityId, by: SpaceBy| {
        let mut t = sk.clone();
        let attempt = std::panic::AssertUnwindSafe(move || t.add_copy(of, by));
        std::panic::catch_unwind(attempt).is_err()
    };
    assert!(refuses(&sk, circle, SpaceBy::Mirror(plane)));
    assert!(refuses(&sk, circle, turn));
    let v = sk.add_variable(1.0);
    assert!(refuses(&sk, v, turn));
    assert!(refuses(&sk, axis, turn));
    assert!(sk.validate().is_ok());
}

#[test]
fn a_conflict_names_the_copy() {
    let (mut sk, makers) = makers();
    let p = sk.add_point(2.0, 1.0, 0.5);
    sk.fix_entity(p);
    let (q, c) = sk.add_copy(p, ways(makers)[2]);
    let (x, y, z) = sk.point_position(SpacePointRef::Point(q)).unwrap();
    let held = sk.add_constraint(SpaceConstraint::fix_point(q, x + 1.0, y, z));
    assert!(!sk.solve().converged);
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1, "{conflicts:?}");
    let mut named = conflicts[0].constraints.clone();
    named.sort_unstable();
    assert_eq!(named, [c, held]);
}

#[test]
fn a_copy_is_moved_by_the_points_of_a_workplane() {
    use gcs::{Constraint, PointRef};
    let mut sk = SpaceSketch::new();
    let top = sk.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let guide = sk.workplane_mut(top).add_line(0.0, 0.0, 1.0, 0.5);
    let plane = sk.workplane_mut(top);
    plane.add_constraint(Constraint::fix_point(PointRef::LineStart(guide), 0.0, 0.0));
    plane.add_constraint(Constraint::fix_point(PointRef::LineEnd(guide), 2.0, 1.0));
    let ball = sk.add_sphere(1.0, 1.0, 0.0, 0.5);
    sk.fix_entity(ball);
    let by = SpaceBy::Move {
        from: SpacePointRef::on(top, PointRef::LineStart(guide)),
        to: SpacePointRef::on(top, PointRef::LineEnd(guide)),
        times: 2.0,
    };
    let (copy, _) = sk.add_copy(ball, by);
    assert!(sk.solve().converged);
    let (x, y, z) = sk
        .point_position(SpacePointRef::SphereCenter(copy))
        .unwrap();
    assert!((x - 5.0).abs() < 1e-9 && (y - 3.0).abs() < 1e-9 && z.abs() < 1e-9);
}

#[test]
fn a_copy_is_compacted_and_removed_with_the_rest() {
    let (mut sk, [_, axis, ..]) = makers();
    let spare = sk.add_point(9.0, 9.0, 9.0);
    let post = sk.add_line(3.0, 0.0, 0.0, 3.0, 0.0, 2.0);
    let (copy, c) = sk.add_copy(
        post,
        SpaceBy::Turn {
            axis,
            angle_rad: 0.4,
        },
    );
    sk.remove_entity(spare);
    let renumbering = sk.compact();
    let to = |e: SpaceEntityId| renumbering.sketch.entities[e].unwrap();
    let c = renumbering.sketch.constraints[c].unwrap();
    let SpaceConstraint::Copy { of, is, by } = &sk.constraints[c] else {
        panic!("the copy");
    };
    assert_eq!((*of, *is), (to(post), to(copy)));
    assert!(matches!(**by, SpaceBy::Turn { axis: a, .. } if a == to(axis)));
    assert!(sk.validate().is_ok());
    assert!(sk.solve().converged);
    // Removing the axis removes the copy's constraint.
    assert_eq!(sk.remove_entity(to(axis)), [c]);
}

#[cfg(feature = "serde")]
#[test]
fn copies_are_stored_and_read_back() {
    let (mut sk, makers) = makers();
    let all = originals(&mut sk);
    for (way, of) in ways(makers).into_iter().zip(all) {
        sk.add_copy(of, way);
    }
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: SpaceSketch = serde_json::from_str(&text).unwrap();
    assert!(back.validate().is_ok());
    assert!(sk.solve().converged && back.solve().converged);
    assert_eq!(sk.params, back.params);
}
