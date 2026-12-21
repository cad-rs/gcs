//! A benchmark's judge of sketches written by something else
//! (`interchange::evaluate`, `gcs-eval`): whether one solves, is fully
//! defined, repeats or contradicts itself; and how like a reference it is by
//! the names they share, whatever rigid motion lies between them.
#![cfg(feature = "serde")]

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::interchange::{evaluate, Model};
use gcs::{Sketch, SolveOptions, SolveStatus};

/// A rectangle `width` by 3 with its corner at the origin, its sides named,
/// drawn with its corners off by `off` and turned by `turn` radians; level
/// and upright, or, with `angle`, its base at that angle.
fn rectangle(width: f64, off: f64, turn: f64, angle: Option<f64>) -> Sketch {
    let mut sk = Sketch::new();
    let (c, s) = (turn.cos(), turn.sin());
    let at = |x: f64, y: f64| (x * c - y * s, x * s + y * c);
    let corners = [
        at(0.0, 0.0),
        at(width, off),
        at(width + off, 3.0),
        at(off, 3.0 - off),
    ];
    let names = ["bottom", "right", "top", "left"];
    // Drawn in another order than the reference, with a stray point first.
    sk.add_point(50.0, 50.0);
    let mut sides = [0; 4];
    for i in [2, 0, 3, 1] {
        let ((ax, ay), (bx, by)) = (corners[i], corners[(i + 1) % 4]);
        sides[i] = sk.add_line(ax, ay, bx, by);
        sk.set_entity_name(sides[i], names[i]).unwrap();
    }
    for i in 0..4 {
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(sides[i]),
            PointRef::LineStart(sides[(i + 1) % 4]),
        ));
    }
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(sides[0]),
        0.0,
        0.0,
    ));
    match angle {
        None => {
            sk.add_constraint(Constraint::Horizontal(sides[0]));
            sk.add_constraint(Constraint::Vertical(sides[1]));
        }
        Some(a) => {
            sk.add_constraint(Constraint::LineAngle {
                line: sides[0],
                angle_rad: a,
            });
            sk.add_constraint(Constraint::Perpendicular(sides[0], sides[1]));
        }
    }
    sk.add_constraint(Constraint::Perpendicular(sides[1], sides[2]));
    sk.add_constraint(Constraint::Perpendicular(sides[2], sides[3]));
    sk.add_constraint(Constraint::LineLength {
        line: sides[0],
        length: width,
    });
    sk.add_constraint(Constraint::LineLength {
        line: sides[1],
        length: 3.0,
    });
    sk.fix_entity(0);
    sk
}

fn model(sk: Sketch) -> Model {
    Model::Sketch {
        sketch: Box::new(sk),
    }
}

/// Drawn roughly, in another order, or turned by its own constraints, a
/// rectangle of the reference's size is fully defined and like it to the
/// rounding; one of another width is not like it.
#[test]
fn like_the_reference_whatever_the_rigid_motion() {
    let reference = model(rectangle(4.0, 0.0, 0.0, None));
    let options = SolveOptions::default();
    for (what, drawn) in [
        ("rough", rectangle(4.0, 0.1, 0.0, None)),
        ("turned", rectangle(4.0, 0.05, 0.6, Some(0.6))),
    ] {
        let e = evaluate(&model(drawn), Some(&reference), &options);
        assert!(e.converged && e.fully_defined, "{what}: {e:?}");
        let like = e.reference.expect("a 2D sketch");
        assert_eq!((like.matched, like.missing.len()), (4, 0), "{what}");
        assert!(like.worst < 1e-9, "{what}: {like:?}");
    }
    // Placed elsewhere by its own constraints (its bottom, entity 2, from
    // (10, 5)), and drawn there: alike, fitted. (Every entity is a point or a
    // line, so the parameters are x and y in turn.)
    let mut moved = rectangle(4.0, 0.0, 0.0, None);
    let shifted: Vec<f64> = (moved.params_snapshot().iter().enumerate())
        .map(|(i, v)| v + if i % 2 == 0 { 10.0 } else { 5.0 })
        .collect();
    moved.set_params(shifted);
    let held = (0..moved.constraints_len())
        .find(|&c| matches!(moved.constraints()[c], Constraint::Fixed { .. }))
        .unwrap();
    moved.replace_constraint(
        held,
        Constraint::fix_point(PointRef::LineStart(2), 10.0, 5.0),
    );
    let e = evaluate(&model(moved), Some(&reference), &options);
    assert!(e.fully_defined, "{e:?}");
    assert!(e.reference.unwrap().worst < 1e-9);
    let wider = evaluate(
        &model(rectangle(5.0, 0.0, 0.0, None)),
        Some(&reference),
        &options,
    );
    let like = wider.reference.unwrap();
    assert!(like.worst > 0.4, "{like:?}");
}

/// What is not fully defined says why: freedoms left, a constraint repeated,
/// a contradiction; a name the reference has and the sketch has not is
/// listed.
#[test]
fn what_is_not_fully_defined_says_why() {
    let options = SolveOptions::default();
    let mut free = rectangle(4.0, 0.0, 0.0, None);
    free.remove_constraint(free.constraints_len() - 1);
    let e = evaluate(&model(free), None, &options);
    assert!(e.converged && !e.fully_defined && e.dof == 1, "{e:?}");

    let mut again = rectangle(4.0, 0.0, 0.0, None);
    again.add_constraint(Constraint::Horizontal(1));
    let e = evaluate(&model(again), None, &options);
    assert!(!e.fully_defined && e.redundant == 1, "{e:?}");

    let mut contradicted = rectangle(4.0, 0.0, 0.0, None);
    contradicted.add_constraint(Constraint::LineLength {
        line: 1,
        length: 9.0,
    });
    let e = evaluate(&model(contradicted), None, &options);
    assert!(!e.converged && e.conflicting > 0, "{e:?}");
    assert_ne!(e.status, SolveStatus::Converged);

    let reference = model(rectangle(4.0, 0.0, 0.0, None));
    let mut unnamed = rectangle(4.0, 0.0, 0.0, None);
    let top = unnamed.names().entity_named("top").unwrap();
    unnamed.set_entity_name(top, "roof").unwrap();
    let like = evaluate(&model(unnamed), Some(&reference), &options)
        .reference
        .unwrap();
    assert_eq!(
        (like.matched, like.missing.as_slice()),
        (3, &["top".to_owned()][..])
    );
}

/// `gcs-eval` says the same, a line of JSON a file.
#[test]
fn the_tool_evaluates_files() {
    let dir = std::env::temp_dir().join(format!("gcs-eval-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let write = |name: &str, sk: Sketch| {
        let path = dir.join(name);
        std::fs::write(&path, model(sk).to_json().unwrap()).unwrap();
        path
    };
    let reference = write("reference.json", rectangle(4.0, 0.0, 0.0, None));
    let drawn = write("drawn.json", rectangle(4.0, 0.1, 0.0, None));
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_gcs-eval"))
        .arg("--reference")
        .arg(&reference)
        .arg(&drawn)
        .output()
        .unwrap();
    assert!(out.status.success(), "{out:?}");
    let line: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(line["fully_defined"], true, "{line}");
    assert_eq!(line["reference"]["matched"], 4);
    std::fs::remove_dir_all(&dir).ok();
}

/// Variants of a 3D sketch and of an assembly (C-32), as those of a 2D
/// sketch: each solved on a copy, the model untouched, the same with threads
/// as without, to the bit (the 2D ones: `tests/derivatives.rs`).
#[test]
fn variants_of_every_family() {
    use gcs::rigid3d::{
        assembly_solve_variants, Constraint as Rigid, ConstraintSolver, ConstraintSystem,
        Coordinate, Frame, Joint, PoseSolveOptions,
    };
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    use glam::{DQuat, DVec3};

    // A 3D line from a held point, 3 long, and a line on a workplane 2 long:
    // each variant lengthens one, by the numbering of the reports.
    let mut sk = SpaceSketch::new();
    let line = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(line),
        0.0,
        0.0,
        0.0,
    ));
    let length = sk.add_constraint(SpaceConstraint::LineLength { line, length: 3.0 });
    let top = sk.add_workplane([0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = sk.workplane_mut(top);
    let bar = plane.add_line(0.0, 0.0, 1.0, 0.0);
    plane.add_constraint(Constraint::fix_point(PointRef::LineStart(bar), 0.0, 0.0));
    plane.add_constraint(Constraint::Horizontal(bar));
    let span = plane.add_constraint(Constraint::LineLength {
        line: bar,
        length: 2.0,
    });
    let slot = sk.constraints.len() + span;
    let before = sk.clone();
    let each = sk.solve_variants(
        &[
            vec![(length, 4.0)],
            vec![(slot, 5.0)],
            vec![(length, 6.0), (slot, 7.0)],
        ],
        &SolveOptions::default(),
    );
    assert_eq!(sk.params, before.params);
    let own = sk.params.len();
    for ((result, params), (a, b)) in each.iter().zip([(4.0, 2.0), (3.0, 5.0), (6.0, 7.0)]) {
        assert!(result.converged, "{result:?}");
        let end = DVec3::new(params[3], params[4], params[5]);
        assert!((end.length() - a).abs() < 1e-9);
        assert!((params[own + 2] - b).abs() < 1e-9, "{}", params[own + 2]);
    }

    // A hinge driven to three angles.
    let mut s = ConstraintSystem::with_components(2);
    s.add_constraint(Rigid::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let frame = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    let hinge = s.add_constraint(Rigid::joint(0, frame, 1, frame, Joint::Revolute));
    let turn = s.add_constraint(Rigid::drive(hinge, Coordinate::Angle, 0.0));
    let (at, turned) = (vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
    let angles = [0.5, 1.5, 3.0];
    let variants: Vec<Vec<(usize, f64)>> = angles.iter().map(|&a| vec![(turn, a)]).collect();
    let each = assembly_solve_variants(&s, &at, &turned, &variants, &PoseSolveOptions::default());
    for (r, angle) in each.iter().zip(angles) {
        assert!(r.converged, "{r:?}");
        let x = r.rotations[1] * DVec3::X;
        assert!((x.y.atan2(x.x) - angle).abs() < 1e-9, "{x}");
        // As a solve of the system with that value.
        let mut one = s.clone();
        one.set_constraint_value(turn, angle);
        let alone = ConstraintSolver::new().solve_from(&one, at.clone(), turned.clone());
        assert_eq!(alone.rotations, r.rotations);
    }
}
