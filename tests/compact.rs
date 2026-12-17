//! Taking out the slots of what was removed (`Sketch::compact`): what is left
//! is numbered anew and is the same sketch, solved and diagnosed as before
//! under the new numbers.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
#[cfg(feature = "serde")]
use gcs::SolveStatus;
use gcs::{By, ConstraintState, Expr, Renumbering, Sketch};

#[cfg(feature = "serde")]
#[path = "support/unchecked.rs"]
mod unchecked;
#[cfg(feature = "serde")]
use unchecked::*;

/// A sketch with a bit of everything that refers to entities — a rectangle,
/// a circle tangent to it at a contact, a variable that gives a dimension, a
/// mirror copy, a rigid group, an offset — and in between, entities and
/// constraints that are removed, a suppressed one, a priority and a limit.
/// Drawn off its solution.
fn edited() -> Sketch {
    let mut sk = Sketch::new();
    let doomed = sk.add_point(9.0, 9.0);
    let lines = [
        sk.add_line(0.0, 0.0, 4.2, 0.1),
        sk.add_line(4.2, 0.1, 4.1, 3.1),
        sk.add_line(4.1, 3.1, -0.1, 2.9),
        sk.add_line(-0.1, 2.9, 0.0, 0.0),
    ];
    let also_doomed = sk.add_circle(20.0, 20.0, 1.0);
    for k in 0..4 {
        let (a, b) = (lines[k], lines[(k + 1) % 4]);
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(a),
            PointRef::LineStart(b),
        ));
    }
    sk.add_constraint(Constraint::Radius {
        circle: also_doomed,
        radius: 1.0,
    });
    sk.add_constraint(Constraint::Horizontal(lines[0]));
    sk.add_constraint(Constraint::Vertical(lines[1]));
    let gone = sk.add_constraint(Constraint::Horizontal(lines[2]));
    sk.add_constraint(Constraint::Horizontal(lines[2]));
    sk.add_constraint(Constraint::Vertical(lines[3]));
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(lines[0]),
        0.0,
        0.0,
    ));
    let width = sk.add_constraint(Constraint::LineLength {
        line: lines[0],
        length: 4.0,
    });
    let w = sk.add_variable(4.0);
    sk.set_constraint_expression(width, Some(Expr::var(w)));
    sk.add_constraint(Constraint::VariableValue {
        variable: w,
        value: 4.0,
    });
    let height = sk.add_constraint(Constraint::LineLength {
        line: lines[1],
        length: 3.0,
    });
    sk.set_constraint_priority(height, 1);
    // A circle on the top side, at a contact.
    let circle = sk.add_circle(2.0, 4.2, 1.1);
    let touch = sk.add_contact(circle, (2.0, 3.0));
    sk.add_constraint(Constraint::PointOnLine {
        point: PointRef::OnCurve(touch),
        line: lines[2],
    });
    sk.add_constraint(Constraint::TangentAt {
        a: PointRef::OnCurve(touch),
        b: PointRef::LineStart(lines[2]),
    });
    let r = sk.add_constraint(Constraint::Radius {
        circle,
        radius: 1.0,
    });
    sk.set_constraint_limits(r, Some((0.5, 2.0)));
    sk.set_constraint_enabled(r, true);
    let suppressed = sk.add_constraint(Constraint::Radius {
        circle,
        radius: 7.0,
    });
    sk.set_constraint_enabled(suppressed, false);
    // Its mirror image in the left side, and a rigid pair beside it.
    let (_copy, _) = sk.add_copy(circle, By::Mirror(lines[3]));
    let a = sk.add_point(-5.0, 1.0);
    let b = sk.add_point(-5.0, 2.1);
    sk.add_rigid(&[a, b]);
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::LineStart(lines[0]),
        5.1,
    ));
    // An offset of the bottom side.
    let band = sk.add_offset_curve(lines[0], 0.5);
    let _ = band;
    sk.remove_entity(doomed);
    sk.remove_entity(also_doomed);
    sk.remove_constraint(gone);
    sk
}

/// The parameters of entity `id` of `sk`.
fn of(sk: &Sketch, id: usize) -> Vec<f64> {
    sk.entity_params(id).to_vec()
}

#[test]
fn what_is_left_is_numbered_anew_and_is_the_same_sketch() {
    let before = edited();
    let mut after = before.clone();
    let n = after.compact();
    // The two removed entities and the constraints that went with them, and
    // the removed constraint, are gone; nothing else.
    assert_eq!(n.entity(0), None);
    assert_eq!(n.entity(1), Some(0));
    assert_eq!(n.entity(5), None);
    assert_eq!(n.entities.iter().flatten().count(), after.entities.len());
    assert_eq!(after.entities.len(), before.entities.len() - 2);
    let gone: Vec<usize> = (0..before.constraints_len())
        .filter(|&c| before.constraint_state(c) == ConstraintState::Removed)
        .collect();
    assert_eq!(
        gone.len(),
        2,
        "the removed one and the radius of the removed circle"
    );
    for c in 0..before.constraints_len() {
        assert_eq!(
            n.constraint(c).is_none(),
            gone.contains(&c),
            "constraint {c}"
        );
    }
    assert_eq!(after.constraints_len(), before.constraints_len() - 2);
    assert!(after.validate().is_ok(), "{:?}", after.validate());
    // Everything kept is where it was, with what it had.
    for (old, new) in n.entities.iter().enumerate() {
        let Some(new) = *new else { continue };
        assert_eq!(of(&before, old), of(&after, new), "entity {old}");
        assert_eq!(before.entities[old].kind, after.entities[new].kind);
    }
    for (old, new) in n.constraints.iter().enumerate() {
        let Some(new) = *new else { continue };
        assert_eq!(before.constraint_state(old), after.constraint_state(new));
        assert_eq!(
            before.constraint_priority(old),
            after.constraint_priority(new)
        );
        assert_eq!(before.constraint_limits(old), after.constraint_limits(new));
        assert_eq!(before.constraint_value(old), after.constraint_value(new));
        assert_eq!(before.measure(old), after.measure(new), "constraint {old}");
    }
    // Solved, the two come out the same, to the last bit.
    let (mut once, mut twice) = (before.clone(), after.clone());
    let (r1, r2) = (once.solve(), twice.solve());
    assert!(r1.converged, "{r1:?}");
    assert_eq!(
        (
            r1.converged,
            r1.status,
            r1.iterations,
            r1.residual.to_bits()
        ),
        (
            r2.converged,
            r2.status,
            r2.iterations,
            r2.residual.to_bits()
        )
    );
    for (old, new) in n.entities.iter().enumerate() {
        if let Some(new) = *new {
            assert_eq!(of(&once, old), of(&twice, new), "entity {old} solved");
        }
    }
    // And diagnosed the same, under the new numbers.
    let (d1, d2) = (once.diagnose(), twice.diagnose());
    assert_eq!(d1.dof, d2.dof);
    let renumbered =
        |cs: &[usize]| -> Vec<usize> { cs.iter().map(|&c| n.constraint(c).unwrap()).collect() };
    assert_eq!(renumbered(&d1.redundant), d2.redundant);
    assert_eq!(renumbered(&d1.conflicting), d2.conflicting);
    let compact_again = twice.compact();
    assert_eq!(
        compact_again,
        Renumbering {
            entities: (0..twice.entities.len()).map(Some).collect(),
            constraints: (0..twice.constraints_len()).map(Some).collect(),
        },
        "nothing more to take out"
    );
}

/// A dimension changed before it is compacted is walked to after it, as it
/// would have been; the topology revision moves.
#[test]
fn a_change_waiting_for_a_solve_keeps_its_place() {
    let mut before = edited();
    assert!(before.solve().converged);
    let width_old = (0..before.constraints_len())
        .find(|&c| before.constraint_expression(c).is_some())
        .unwrap();
    let variable_value = width_old + 1;
    assert!(before.set_constraint_value(variable_value, 6.5));
    let mut after = before.clone();
    let revision = after.topology_revision();
    let n = after.compact();
    assert!(after.topology_revision() > revision);
    let (r1, r2) = (before.solve(), after.solve());
    assert!(r1.converged && r2.converged);
    assert_eq!(r1.iterations, r2.iterations);
    let width = n.constraint(width_old).unwrap();
    assert!((after.measure(width).unwrap() - 6.5).abs() < 1e-9);
}

/// A constraint added on an entity after it was removed goes with it, and a
/// drag that is running is over.
#[cfg(feature = "serde")]
#[test]
fn what_refers_to_nothing_goes_and_a_drag_is_over() {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(1.0, 0.0);
    let line = sk.add_line(0.0, 1.0, 2.0, 1.0);
    sk.remove_entity(b);
    // (What `add_constraint` refuses, a file can hold.)
    let stale = unchecked(
        &mut sk,
        Constraint::point_distance(PointRef::Point(a), PointRef::Point(b), 1.0),
    );
    let kept = sk.add_constraint(Constraint::Horizontal(line));
    assert!(sk.validate().is_err());
    let drag = sk.begin_drag(&[PointRef::LineEnd(line)]);
    let n = sk.compact();
    assert_eq!(n.constraint(stale), None);
    assert_eq!(n.constraint(kept), Some(0));
    assert_eq!(n.entity(line), Some(1));
    assert!(sk.validate().is_ok());
    let frame = sk.drag_to(&drag, &[(3.0, 1.0)]);
    assert_eq!(frame.status, SolveStatus::Stalled, "the drag was over");
    // (Its handle, the end of entity 2, is no longer there.)
    assert!(frame.tracking_error.is_infinite(), "{frame:?}");
}

/// Written out and read back, a compacted sketch is the same.
#[cfg(feature = "serde")]
#[test]
fn a_compacted_sketch_reads_back() {
    let mut sk = edited();
    sk.compact();
    let model = gcs::interchange::Model::Sketch {
        sketch: Box::new(sk.clone()),
    };
    let text = model.to_json().unwrap();
    let gcs::interchange::Model::Sketch { sketch } =
        gcs::interchange::Model::from_json(&text).unwrap()
    else {
        panic!("a sketch");
    };
    assert_eq!(sketch.params_snapshot(), sk.params_snapshot());
    assert_eq!(sketch.constraints_len(), sk.constraints_len());
}
