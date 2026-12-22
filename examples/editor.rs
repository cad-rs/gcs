//! What an editor does with a sketch, one user action after another: the
//! host's own ids as names, a solve and the state to show after each edit, a
//! dimension that cannot be met and the fixes offered, a drag and its undo, a
//! deletion, and the sketch compacted with the host's map renumbered.
//! `docs/EMBEDDING.md` walks through it.
//!
//! `cargo run --example editor` (and `cargo test` runs it, checking what it
//! says)

use std::collections::HashMap;

use gcs::advice::Fix;
use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{EntityStatus, Sketch, SolveStatus};

/// The host's side: its own ids for what it drew, and the sketch.
struct Editor {
    sketch: Sketch,
    /// The host's id of each entity it drew, by the sketch's id.
    ids: HashMap<usize, String>,
    /// What undo puts back: the geometry before the last drag.
    undo: Option<Vec<f64>>,
}

impl Editor {
    fn new() -> Self {
        Self {
            sketch: Sketch::new(),
            ids: HashMap::new(),
            undo: None,
        }
    }

    /// A line the user drew, under the host's id: the sketch carries the id
    /// as the line's name, so every report can be read back in it.
    fn draw_line(&mut self, id: &str, from: (f64, f64), to: (f64, f64)) -> usize {
        let line = self.sketch.add_line(from.0, from.1, to.0, to.1);
        self.sketch.set_entity_name(line, id).expect("a new id");
        self.ids.insert(line, id.to_string());
        line
    }

    /// A constraint the user asked for: checked, never a panic, and solved
    /// at once (an editor shows the result of every edit).
    fn constrain(&mut self, name: &str, c: Constraint) -> Result<usize, String> {
        let index = self
            .sketch
            .try_add_constraint(c)
            .map_err(|e| format!("{e:?}"))?;
        self.sketch
            .set_constraint_name(index, name)
            .expect("a new name");
        self.after_edit();
        Ok(index)
    }

    /// Solve, and say what the user is to see.
    fn after_edit(&mut self) -> SolveStatus {
        let result = self.sketch.solve();
        let status = self.sketch.status();
        let under: Vec<_> = status
            .entities_in(EntityStatus::UnderDefined)
            .iter()
            .map(|&e| self.name_of(e))
            .collect();
        println!(
            "  {:?}, {} free; under-defined: {under:?}",
            result.status, status.dof
        );
        result.status
    }

    fn name_of(&self, entity: usize) -> String {
        let names = self.sketch.names();
        names.entity(entity).unwrap_or("(unnamed)").to_string()
    }
}

fn session() {
    let mut ed = Editor::new();

    println!("1. Draw: an L of two lines, roughly.");
    let base = ed.draw_line("edge-1", (0.2, -0.1), (5.8, 0.3));
    let post = ed.draw_line("edge-2", (6.1, 0.2), (6.3, 3.9));

    println!("2. Constrain it, one action at a time.");
    let corner = Constraint::Coincident(PointRef::LineEnd(base), PointRef::LineStart(post));
    ed.constrain("corner", corner).unwrap();
    ed.constrain(
        "anchor",
        Constraint::fix_point(PointRef::LineStart(base), 0.0, 0.0),
    )
    .unwrap();
    ed.constrain("level", Constraint::Horizontal(base)).unwrap();
    ed.constrain("plumb", Constraint::Vertical(post)).unwrap();
    let width = ed
        .constrain(
            "width",
            Constraint::LineLength {
                line: base,
                length: 6.0,
            },
        )
        .unwrap();
    assert_eq!(ed.sketch.dof(), 1, "the post's height is still free");

    println!("3. A constraint on what is not there is refused, not a panic.");
    let refused = ed.constrain("bad", Constraint::Horizontal(99));
    println!("  refused: {}", refused.as_ref().unwrap_err());
    assert!(refused.is_err());

    println!("4. A dimension that cannot be met: the fixes are offered, by name.");
    let diagonal = Constraint::PointDistance {
        p1: PointRef::LineStart(base),
        p2: PointRef::LineEnd(base),
        distance: 7.0,
    };
    let clash = ed.constrain("diagonal", diagonal).unwrap();
    let conflicting: Vec<_> = ed
        .sketch
        .conflicts()
        .iter()
        .flat_map(|c| c.constraints.iter())
        .map(|&k| ed.sketch.names().constraint(k).unwrap_or("?").to_string())
        .collect();
    println!("  conflicting: {conflicting:?}");
    assert!(conflicting.contains(&"diagonal".to_string()));
    for advice in ed.sketch.advise() {
        for fix in &advice.fixes {
            match fix {
                Fix::SetValue {
                    constraint,
                    value,
                    now,
                } => println!(
                    "  fix: set {} from {now} to {value}",
                    ed.sketch.names().constraint(*constraint).unwrap_or("?")
                ),
                Fix::Remove { constraint } => println!(
                    "  fix: take out {}",
                    ed.sketch.names().constraint(*constraint).unwrap_or("?")
                ),
                // What is still free, dimensioned where it stands.
                Fix::Add { constraint } => println!("  or define the rest: add {constraint:?}"),
            }
        }
    }
    // The user takes the new one out again.
    ed.sketch.remove_constraint(clash);
    assert_eq!(ed.after_edit(), SolveStatus::Converged);

    println!("5. Drag the post's top; undo puts it back.");
    ed.undo = Some(ed.sketch.params_snapshot());
    let drag = ed.sketch.begin_drag(&[PointRef::LineEnd(post)]);
    for y in [4.5, 5.0, 5.5] {
        // The cursor wanders off the vertical: the top follows as near as
        // the constraints let it.
        let frame = ed.sketch.drag_to(&drag, &[(6.4, y)]);
        let top = ed.sketch.point_coords(PointRef::LineEnd(post));
        println!(
            "  cursor (6.4, {y}) -> top ({:.3}, {:.3}), {:.3} away",
            top.x, top.y, frame.tracking_error
        );
    }
    let released = ed.sketch.end_drag(drag);
    assert!(released.converged);
    let dragged = ed.sketch.point_coords(PointRef::LineEnd(post));
    assert!((dragged.x - 6.0).abs() < 1e-9 && (dragged.y - 5.5).abs() < 1e-6);
    ed.sketch.set_params(ed.undo.take().unwrap());
    let back = ed.sketch.point_coords(PointRef::LineEnd(post));
    println!("  undone: top at ({:.3}, {:.3})", back.x, back.y);
    assert!((back.y - dragged.y).abs() > 1.0);

    println!("6. Change a dimension: the sketch walks there from where it is.");
    ed.sketch.set_constraint_value(width, 8.0);
    assert_eq!(ed.after_edit(), SolveStatus::Converged);
    assert!((ed.sketch.point_coords(PointRef::LineStart(post)).x - 8.0).abs() < 1e-9);

    println!("7. Delete the post: what was on it goes too, and the sketch is compacted.");
    let gone = ed.sketch.remove_entity(post);
    println!("  constraints taken with it: {gone:?}");
    let renumbering = ed.sketch.compact();
    ed.ids = ed
        .ids
        .drain()
        .filter_map(|(old, id)| Some((renumbering.entity(old)?, id)))
        .collect();
    let new_base = renumbering.entity(base).unwrap();
    assert_eq!(ed.ids[&new_base], "edge-1");
    assert_eq!(ed.sketch.names().entity_named("edge-1"), Some(new_base));
    assert_eq!(ed.sketch.names().entity_named("edge-2"), None);
    assert_eq!(ed.after_edit(), SolveStatus::Converged);
    println!("  left: {:?}", ed.ids);
}

fn main() {
    session();
}

#[test]
fn the_session_goes_as_it_says() {
    session();
}

#[test]
fn a_sketch_can_go_to_a_worker_thread() {
    fn send<T: Send>() {}
    send::<Sketch>();
}
