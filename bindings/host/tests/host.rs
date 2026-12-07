//! The sketch the bindings hold: built, solved, diagnosed and dragged a call
//! at a time; what is wrong refused with a reason and nothing changed; and no
//! call, however wrong, panics.

use gcs::interchange::Model;
use gcs::rigid3d::ConstraintSystem;
use gcs::{Constraint, PointRef, SolveStatus};
use gcs_host::Sketch;

/// A rectangle from four lines, its lower left corner held at the origin and
/// its width 4: free to grow upward. The sketch and its right side.
fn rectangle() -> (Sketch, usize) {
    let mut sk = Sketch::new();
    let bottom = sk.add_line(0.0, 0.0, 4.0, 0.0).unwrap();
    let right = sk.add_line(4.0, 0.0, 4.2, 3.0).unwrap();
    let top = sk.add_line(4.2, 3.0, 0.1, 3.1).unwrap();
    let left = sk.add_line(0.1, 3.1, 0.0, 0.0).unwrap();
    let ends = |sk: &Sketch, a, b| (sk.line_end(a).unwrap(), sk.line_start(b).unwrap());
    for (a, b) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
        let (end, start) = ends(&sk, a, b);
        sk.add_constraint(Constraint::Coincident(end, start))
            .unwrap();
    }
    for c in [
        Constraint::Horizontal(bottom),
        Constraint::Horizontal(top),
        Constraint::Vertical(right),
        Constraint::Vertical(left),
        Constraint::Fixed {
            point: PointRef::LineStart(bottom),
            x: 0.0,
            y: 0.0,
        },
        Constraint::LineLength {
            line: bottom,
            length: 4.0,
        },
    ] {
        sk.add_constraint(c).unwrap();
    }
    (sk, right)
}

#[test]
fn a_rectangle_is_built_solved_diagnosed_and_dragged() {
    let (mut sk, right) = rectangle();
    let solved = sk.solve(None).unwrap();
    assert!(solved.converged, "{solved:?}");
    assert_eq!(sk.dof().unwrap(), 1);
    assert_eq!(sk.diagnose().unwrap().dof, 1);
    let corner = sk.line_end(right).unwrap();
    let drag = sk.begin_drag(&[corner], None).unwrap();
    let mut frame = None;
    for step in 1..=10 {
        let y = 3.0 + 0.2 * f64::from(step);
        frame = Some(sk.drag_to(&drag, &[(4.0, y)]).unwrap());
    }
    let frame = frame.unwrap();
    assert!(frame.reached, "{frame:?}");
    let ended = sk.end_drag(drag).unwrap();
    assert!(ended.converged);
    let [x, y] = sk.point_coords(corner).unwrap();
    assert!((x - 4.0).abs() < 1e-9 && (y - 5.0).abs() < 1e-6, "{x} {y}");
    // Read back from its document, it is where it was left.
    let again = Sketch::from_json(&sk.to_json().unwrap()).unwrap();
    assert_eq!(again.params(), sk.params());
}

#[test]
fn what_is_wrong_is_refused_with_a_reason_and_changes_nothing() {
    let (mut sk, right) = rectangle();
    let circle = sk.add_circle(9.0, 9.0, 1.0).unwrap();
    let arc = sk.add_arc(0.0, 9.0, 1.0, 0.0, 1.0).unwrap();
    let gone = sk.add_point(5.0, 5.0).unwrap();
    sk.remove_entity(gone).unwrap();
    let (entities, constraints) = (sk.entity_count(), sk.constraint_count());
    let params = sk.params();
    let mut refused = Vec::new();
    let mut said = |what: &str, result: Result<(), gcs_host::Error>| {
        let message = result.expect_err(what).message().to_string();
        refused.push((what.to_string(), message));
    };
    said("nan point", sk.add_point(f64::NAN, 0.0).map(drop));
    said("past the end", sk.line_start(99).map(drop));
    said("wrong kind", sk.line_start(circle).map(drop));
    said("removed", sk.point(gone).map(drop));
    said(
        "contact on a point",
        sk.add_contact(gone, 0.0, 0.0).map(drop),
    );
    said(
        "constraint on nothing",
        sk.add_constraint(Constraint::Radius {
            circle: 99,
            radius: 1.0,
        })
        .map(drop),
    );
    said(
        "constraint of the wrong kind",
        sk.add_constraint(Constraint::Radius {
            circle: right,
            radius: 1.0,
        })
        .map(drop),
    );
    said(
        "infinite value",
        sk.add_constraint(Constraint::Radius {
            circle,
            radius: f64::INFINITY,
        })
        .map(drop),
    );
    said("no such constraint", sk.set_constraint_value(99, 1.0));
    said("no value", sk.set_constraint_value(0, 1.0));
    said(
        "limits upside down",
        sk.set_constraint_limits(9, Some((2.0, 1.0))),
    );
    said(
        "drag of an arc's end",
        sk.begin_drag(&[PointRef::ArcEnd(arc)], None).map(drop),
    );
    let drag = sk.begin_drag(&[PointRef::LineEnd(right)], None).unwrap();
    said(
        "two cursors for one",
        sk.drag_to(&drag, &[(0.0, 0.0), (1.0, 1.0)]).map(drop),
    );
    // (The drag is left open: ending it would solve the sketch.)
    let assembly = Model::Assembly {
        system: Box::new(ConstraintSystem::with_components(1)),
        positions: vec![Default::default()],
        rotations: vec![Default::default()],
    };
    said(
        "an assembly's document",
        Sketch::from_json(&assembly.to_json().unwrap()).map(drop),
    );
    let messages: Vec<String> = refused.iter().map(|(w, m)| format!("{w}: {m}")).collect();
    let expected = [
        "nan point: a point: NaN is not a finite number",
        "past the end: LineStart(99): there is no entity 99",
        "wrong kind: LineStart(4): entity 4 is a Circle",
        "removed: Point(6): entity 6 has been removed",
        "contact on a point: entity 6 has been removed",
        "constraint on nothing: constraint 10 refers to entity 99",
        "constraint of the wrong kind: constraint 10 refers to entity 1",
        "infinite value: constraint 10 has a value that is not finite",
        "no such constraint: there is no constraint 99: there are 10",
        "no value: constraint 0 has no value to set",
        "limits upside down: limits from 2 to 1",
        "drag of an arc's end: ArcEnd(5) is worked out from other points",
        "two cursors for one: 2 cursors for 1 handles",
        "an assembly's document: a document of the assembly family, not of a sketch",
    ];
    assert_eq!(messages.len(), expected.len(), "{messages:#?}");
    for (message, start) in messages.iter().zip(expected) {
        assert!(message.starts_with(start), "{message:?} is not {start:?}…");
    }
    assert_eq!(
        (sk.entity_count(), sk.constraint_count()),
        (entities, constraints)
    );
    assert_eq!(sk.params(), params);
}

/// A little generator of numbers, the same every run.
struct Numbers(u64);

impl Numbers {
    fn below(&mut self, n: usize) -> usize {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 33) % n as u64) as usize
    }

    fn number(&mut self) -> f64 {
        [0.0, 1.0, -2.5, 4.0, 1e-9, f64::NAN, f64::INFINITY][self.below(7)]
    }
}

/// Calls of every kind with ids and numbers drawn at random, the wrong ones
/// as often as the right: each comes back, an answer or an error.
#[test]
fn no_call_panics() {
    let mut n = Numbers(7);
    let mut answered = 0;
    let mut refused = 0;
    for _ in 0..40 {
        let mut sk = Sketch::new();
        for _ in 0..60 {
            let id = n.below(12);
            let p = match n.below(8) {
                0 => PointRef::Point(id),
                1 => PointRef::LineStart(id),
                2 => PointRef::LineEnd(id),
                3 => PointRef::Center(id),
                4 => PointRef::ArcStart(id),
                5 => PointRef::OnCurve(id),
                6 => PointRef::Control {
                    spline: id,
                    index: 2,
                },
                _ => PointRef::MajorEnd(id),
            };
            let q = PointRef::Point(n.below(12));
            let (x, y) = (n.number(), n.number());
            let name = ["a", "b", ""][n.below(3)];
            let ok = match n.below(21) {
                0 => sk.add_point(x, y).is_ok(),
                1 => sk.add_line(x, y, 1.0, 2.0).is_ok(),
                2 => sk.add_circle(x, y, 1.0).is_ok(),
                3 => sk.add_arc(x, y, 1.0, 0.0, 2.0).is_ok(),
                4 => sk.add_contact(id, x, y).is_ok(),
                5 => sk.remove_entity(id).is_ok(),
                6 => sk.add_constraint(Constraint::Coincident(p, q)).is_ok(),
                7 => sk
                    .add_constraint(Constraint::PointDistance {
                        p1: p,
                        p2: q,
                        distance: x,
                    })
                    .is_ok(),
                8 => sk.add_constraint(Constraint::Horizontal(id)).is_ok(),
                9 => sk
                    .add_constraint(Constraint::Tangent {
                        circle: id,
                        line: n.below(12),
                    })
                    .is_ok(),
                10 => sk.set_constraint_value(id, x).is_ok(),
                11 => sk.remove_constraint(id).is_ok(),
                12 => sk.solve(None).is_ok(),
                13 => sk.diagnose().is_ok(),
                14 => sk.point_coords(p).is_ok(),
                15 => sk.flip(id).is_ok(),
                16 => sk.solve_near(p, x, y).is_ok(),
                17 => sk.set_entity_name(id, name).is_ok(),
                18 => sk.set_constraint_name(id, name).is_ok(),
                19 => {
                    sk.compact();
                    true
                }
                _ => match sk.begin_drag(&[p], Some(20)) {
                    Ok(drag) => {
                        let frame = sk.drag_to(&drag, &[(x, y)]).is_ok();
                        frame && sk.end_drag(drag).is_ok()
                    }
                    Err(_) => false,
                },
            };
            if ok {
                answered += 1;
            } else {
                refused += 1;
            }
        }
    }
    // Both kinds were made often enough to mean something.
    eprintln!("{answered} calls answered, {refused} refused");
    assert!(answered > 400 && refused > 400, "{answered} {refused}");
}

/// Named, an entity and a constraint are found by name, through a removal of
/// something before them and a compaction, and in the model written out; a
/// name taken, an empty one and what is not there are refused with a reason.
#[test]
fn names_are_kept_and_refused_with_a_reason() {
    let (mut sk, right) = rectangle();
    let width = sk.constraint_count() - 1;
    sk.set_entity_name(right, "right").unwrap();
    sk.set_constraint_name(width, "width").unwrap();
    let refused = |r: gcs_host::Result<()>| r.unwrap_err().message().to_owned();
    let said = refused(sk.set_entity_name(0, "right"));
    assert!(
        said.contains("entity 0 cannot be named \"right\": the name is taken"),
        "{said}"
    );
    assert!(refused(sk.set_constraint_name(0, "")).contains("cannot be empty"));
    assert!(refused(sk.set_entity_name(9, "x")).contains("there is no entity 9"));
    assert!(refused(sk.set_constraint_name(99, "x")).contains("there is no constraint 99"));
    assert_eq!(sk.entity_name(right).as_deref(), Some("right"));
    assert_eq!(sk.constraint_named("width"), Some(width));

    sk.remove_entity(0).unwrap();
    sk.compact();
    let (right, width) = (
        sk.entity_named("right").unwrap(),
        sk.constraint_named("width"),
    );
    assert_eq!(right, 0, "numbered anew");
    assert_eq!(width, None, "gone with the side it was of");
    let back = Sketch::from_json(&sk.to_json().unwrap()).unwrap();
    assert_eq!(back.entity_named("right"), Some(right));
}

/// A solve of a sketch that cannot be met says so; it is not an error.
#[test]
fn a_conflict_is_an_answer() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 1.0, 0.0).unwrap();
    sk.add_constraint(Constraint::LineLength { line, length: 1.0 })
        .unwrap();
    sk.add_constraint(Constraint::LineLength { line, length: 2.0 })
        .unwrap();
    let result = sk.solve(None).unwrap();
    assert!(!result.converged);
    assert_ne!(result.status, SolveStatus::Converged);
    assert_eq!(sk.conflicts().unwrap().len(), 1);
}
