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

/// A 3D distance between the ends of a line on a workplane says 4 where the
/// workplane's own dimension of the line says 3: the conflict is of both, one
/// of them a constraint of the workplane's sketch (in the numbering of
/// reports); each is mended at the other's value, or taken out.
#[test]
fn a_space_conflict_with_a_workplane_dimension_is_mended() {
    use gcs::space3d::{Slot, SpaceConstraint, SpacePointRef, SpaceSketch};
    let mut sk = SpaceSketch::new();
    let w = sk.add_workplane([0.0, 0.0, 5.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = sk.workplane_mut(w);
    let beam = plane.add_line(0.0, 0.0, 3.2, 0.1);
    plane.add_constraint(Constraint::fix_point(PointRef::LineStart(beam), 0.0, 0.0));
    plane.add_constraint(Constraint::Horizontal(beam));
    let span = plane.add_constraint(Constraint::LineLength {
        line: beam,
        length: 3.0,
    });
    let reach = sk.add_constraint(SpaceConstraint::point_distance(
        SpacePointRef::on(w, PointRef::LineStart(beam)),
        SpacePointRef::on(w, PointRef::LineEnd(beam)),
        4.0,
    ));
    let span = (0..10)
        .find(|&i| {
            sk.constraint_slot(i)
                == Some(Slot::Workplane {
                    workplane: w,
                    index: span,
                })
        })
        .unwrap();
    let advice = sk.advise();
    assert_eq!(advice.len(), 1, "{advice:?}");
    let Problem::Conflict { constraints } = &advice[0].problem else {
        panic!("{advice:?}");
    };
    let mut members = constraints.clone();
    members.sort();
    assert_eq!(members, [reach, span]);
    let value_of = |c: usize| {
        advice[0].fixes.iter().find_map(|f| match f {
            Fix::SetValue {
                constraint, value, ..
            } if *constraint == c => Some(*value),
            _ => None,
        })
    };
    assert!((value_of(reach).unwrap() - 3.0).abs() < 1e-9);
    assert!((value_of(span).unwrap() - 4.0).abs() < 1e-9);
    for fix in &advice[0].fixes {
        let mut mended = sk.clone();
        let (Fix::SetValue { constraint, .. } | Fix::Remove { constraint }) = fix else {
            panic!("{fix:?}");
        };
        match (mended.constraint_slot(*constraint).unwrap(), fix) {
            (Slot::Space(c), Fix::SetValue { value, .. }) => {
                assert!(mended.set_constraint_value(c, *value))
            }
            (Slot::Space(c), _) => assert!(mended.remove_constraint(c)),
            (Slot::Workplane { workplane, index }, Fix::SetValue { value, .. }) => {
                assert!(mended
                    .workplane_mut(workplane)
                    .set_constraint_value(index, *value))
            }
            (Slot::Workplane { workplane, index }, _) => {
                assert!(mended.workplane_mut(workplane).remove_constraint(index))
            }
        }
        assert_eq!(mended.conflicts(), Vec::new(), "{fix:?}");
        assert!(mended.solve().converged, "{fix:?}");
    }
}

/// A 3D line with an end held is free to turn and to stretch: the advice
/// names it, and the dimensions it offers, each taking a freedom and
/// repeating nothing, define it; a length said twice is redundant.
#[test]
fn a_free_or_repeated_space_sketch_is_mended() {
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    let mut sk = SpaceSketch::new();
    let line = sk.add_line(0.0, 0.0, 0.0, 3.0, 1.0, 0.5);
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(line),
        0.0,
        0.0,
        0.0,
    ));
    let advice = sk.advise();
    assert_eq!(advice.len(), 1, "{advice:?}");
    let Problem::UnderDefined { dof, entities } = &advice[0].problem else {
        panic!("{advice:?}");
    };
    assert_eq!((*dof, entities.as_slice()), (3, [line].as_slice()));
    let mut defined = sk.clone();
    for fix in &advice[0].fixes {
        let Fix::Add { constraint } = fix else {
            panic!("{fix:?}");
        };
        let adding = defined.what_if().would_add(constraint);
        assert_eq!(adding.verdict, Verdict::Independent, "{constraint:?}");
        defined.add_constraint(constraint.clone());
    }
    assert_eq!(defined.dof(), 0);
    assert!(defined.advise().is_empty(), "{:?}", defined.advise());

    let again = defined.add_constraint(SpaceConstraint::LineLength {
        line,
        length: defined
            .measure_constraint(&SpaceConstraint::LineLength { line, length: 0.0 })
            .unwrap(),
    });
    assert!(
        matches!(defined.advise()[..], [Advice { problem: Problem::Redundant { constraint }, .. }] if constraint == again),
        "{:?}",
        defined.advise()
    );
}

/// An arm on a hinge driven to two angles at once: the conflict is of both
/// drives and the hinge they drive; each drive is mended at the other's
/// angle, and any of the three taken out. Without a drive the arm can turn,
/// and the advice names it, with a drive of the hinge at its angle to offer.
#[test]
fn an_assembly_conflict_is_mended_and_a_free_body_named() {
    use gcs::rigid3d::{
        advise_assembly, assembly_conflicts, Constraint as Mate, ConstraintSolver,
        ConstraintSystem, Coordinate, Frame, Joint,
    };
    use glam::{DQuat, DVec3};
    let mut system = ConstraintSystem::new();
    let (base, arm) = (system.add_component(), system.add_component());
    let at = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    system.add_constraint(Mate::fixed_with_orientation(
        base,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let hinge = system.add_constraint(Mate::joint(base, at, arm, at, Joint::Revolute));
    let pos = vec![DVec3::ZERO, DVec3::new(0.1, -0.2, 0.05)];
    let rot = vec![DQuat::IDENTITY, DQuat::from_rotation_z(0.2)];
    let free = advise_assembly(&system, &pos, &rot);
    assert_eq!(free.len(), 1, "{free:?}");
    assert!(
        matches!(&free[0].problem, Problem::UnderDefined { dof: 1, entities } if entities == &[arm]),
        "{free:?}"
    );
    let offered = matches!(
        &free[0].fixes[..],
        [Fix::Add { constraint }] if matches!(
            constraint.kind,
            gcs::rigid3d::ConstraintKind::Drive { joint, coordinate: Coordinate::Angle, value }
                if joint == hinge && (value - 0.2).abs() < 1e-9
        )
    );
    assert!(offered, "{free:?}");

    let first = system.add_constraint(Mate::drive(hinge, Coordinate::Angle, 0.5));
    let second = system.add_constraint(Mate::drive(hinge, Coordinate::Angle, 0.9));
    let advice = advise_assembly(&system, &pos, &rot);
    assert_eq!(advice.len(), 1, "{advice:?}");
    assert_eq!(
        advice[0].problem,
        Problem::Conflict {
            constraints: vec![second, first, hinge]
        }
    );
    let value_of = |c: usize| {
        advice[0].fixes.iter().find_map(|f| match f {
            Fix::SetValue {
                constraint, value, ..
            } if *constraint == c => Some(*value),
            _ => None,
        })
    };
    assert!((value_of(second).unwrap() - 0.5).abs() < 1e-9);
    assert!((value_of(first).unwrap() - 0.9).abs() < 1e-9);
    assert_eq!(value_of(hinge), None, "a joint has no value");
    for fix in &advice[0].fixes {
        let mut mended = system.clone();
        match fix {
            Fix::SetValue {
                constraint, value, ..
            } => assert!(mended.set_constraint_value(*constraint, *value)),
            Fix::Remove { constraint } => assert!(mended.remove_constraint(*constraint)),
            Fix::Add { .. } => panic!("{fix:?}"),
        }
        assert_eq!(
            assembly_conflicts(&mended, &pos, &rot),
            Vec::new(),
            "{fix:?}"
        );
        let solved = ConstraintSolver::default().solve_from(&mended, pos.clone(), rot.clone());
        assert!(solved.converged, "{fix:?}");
    }
}

/// What is dependent only where the geometry stands (`Singular`) is not
/// advised out: a point on a circle at the one distance across from its centre
/// where the circle runs upright, a point on a floor and on a ball that
/// touches it, a body on a floor and 1 from the point above the ground's
/// origin. Taken out, the geometry anywhere else would lack it. What repeats
/// another still is advised out.
#[test]
fn what_is_dependent_only_where_it_stands_is_not_taken_out() {
    use gcs::rigid3d::{advise_assembly, Constraint as Mate, ConstraintSolver, ConstraintSystem};
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    use glam::{DQuat, DVec3};

    fn redundant<C>(advice: &[Advice<C>]) -> Vec<usize> {
        (advice.iter())
            .filter_map(|a| match a.problem {
                Problem::Redundant { constraint } => Some(constraint),
                _ => None,
            })
            .collect()
    }

    // 2D: a circle of 2 about a held centre, a point on it and 2 across.
    let plane = |across: &dyn Fn(usize, usize) -> Constraint| {
        let mut sk = Sketch::new();
        let circle = sk.add_circle(0.0, 0.0, 2.0);
        sk.add_constraint(Constraint::fix_point(PointRef::Center(circle), 0.0, 0.0));
        sk.add_constraint(Constraint::Radius {
            circle,
            radius: 2.0,
        });
        let p = sk.add_point(2.0, 0.0);
        sk.add_constraint(Constraint::PointOnCircle {
            point: PointRef::Point(p),
            circle,
        });
        let again = sk.add_constraint(across(p, circle));
        assert!(sk.solve().converged);
        (redundant(&sk.advise()), again)
    };
    let across = |p, circle| Constraint::DistanceX {
        p1: PointRef::Point(p),
        p2: PointRef::Center(circle),
        distance: 2.0,
    };
    assert_eq!(plane(&across).0, Vec::<usize>::new());
    let (advised, again) = plane(&|p, circle| {
        Constraint::point_distance(PointRef::Point(p), PointRef::Center(circle), 2.0)
    });
    assert!(advised.contains(&again), "{advised:?}");

    // 3D: a point on a floor and on a ball touching it there.
    let space = |twice: bool| {
        let mut sk = SpaceSketch::new();
        let floor = sk.add_plane(0.0, 0.0, 1.0, 0.0);
        sk.fix_entity(floor);
        let ball = sk.add_sphere(0.0, 0.0, 1.0, 1.0);
        sk.add_constraint(SpaceConstraint::Fixed {
            point: SpacePointRef::SphereCenter(ball),
            x: 0.0,
            y: 0.0,
            z: 1.0,
        });
        sk.add_constraint(SpaceConstraint::SphereRadius {
            sphere: ball,
            radius: 1.0,
        });
        let point = SpacePointRef::Point(sk.add_point(0.0, 0.0, 0.0));
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point,
            plane: floor,
        });
        let again = sk.add_constraint(if twice {
            SpaceConstraint::PointOnPlane {
                point,
                plane: floor,
            }
        } else {
            SpaceConstraint::PointOnSphere {
                point,
                sphere: ball,
            }
        });
        assert!(sk.solve().converged);
        (redundant(&sk.advise()), again)
    };
    assert_eq!(space(false).0, Vec::<usize>::new());
    let (advised, again) = space(true);
    assert!(advised.contains(&again), "{advised:?}");

    // An assembly: a body on the ground's floor, 1 from the point above.
    let assembly = |twice: bool| {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Mate::fixed_with_orientation(
            0,
            DVec3::ZERO,
            DQuat::IDENTITY,
        ));
        let floor = || Mate::point_on_plane(0, DVec3::ZERO, DVec3::Z, 1, DVec3::ZERO);
        system.add_constraint(floor());
        let again = system.add_constraint(if twice {
            floor()
        } else {
            Mate::distance(0, DVec3::Z, 1, DVec3::ZERO, 1.0)
        });
        let r = ConstraintSolver::new().solve_from(
            &system,
            vec![DVec3::ZERO; 2],
            vec![DQuat::IDENTITY; 2],
        );
        assert!(r.converged);
        (
            redundant(&advise_assembly(&system, &r.positions, &r.rotations)),
            again,
        )
    };
    assert_eq!(assembly(false).0, Vec::<usize>::new());
    let (advised, again) = assembly(true);
    assert!(advised.contains(&again), "{advised:?}");
}
