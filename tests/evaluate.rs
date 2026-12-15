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
