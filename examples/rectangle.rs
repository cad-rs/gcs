//! A rectangle in a 2D sketch: drawn roughly, dimensioned, solved, changed and
//! diagnosed.
//!
//! `cargo run --example rectangle`

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{ConstraintStatus, Sketch};

fn main() {
    let mut sk = Sketch::new();
    // Four lines drawn by hand: nearly a rectangle, not quite.
    let corners = [(0.1, -0.2), (9.7, 0.3), (10.2, 5.4), (-0.3, 4.8)];
    let lines: Vec<_> = (0..4)
        .map(|k| {
            let ((x1, y1), (x2, y2)) = (corners[k], corners[(k + 1) % 4]);
            sk.add_line(x1, y1, x2, y2)
        })
        .collect();
    // Closed, level and plumb, with one corner held at the origin.
    for k in 0..4 {
        let (this, next) = (lines[k], lines[(k + 1) % 4]);
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(this),
            PointRef::LineStart(next),
        ));
    }
    sk.add_constraint(Constraint::Horizontal(lines[0]));
    sk.add_constraint(Constraint::Horizontal(lines[2]));
    sk.add_constraint(Constraint::Vertical(lines[1]));
    sk.add_constraint(Constraint::Vertical(lines[3]));
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(lines[0]),
        0.0,
        0.0,
    ));
    println!("before any dimension: {} degrees of freedom", sk.dof());

    let width = sk.add_constraint(Constraint::LineLength {
        line: lines[0],
        length: 10.0,
    });
    sk.add_constraint(Constraint::LineLength {
        line: lines[1],
        length: 5.0,
    });
    let result = sk.solve();
    println!(
        "solved: {:?} in {} iterations",
        result.status, result.iterations
    );
    println!(
        "far corner at {:?}",
        sk.point_coords(PointRef::LineEnd(lines[1]))
    );
    println!("now {} degrees of freedom", sk.dof());

    // Drive the width; the sketch starts from where it stands.
    sk.set_constraint_value(width, 14.0);
    sk.solve();
    println!(
        "wider: far corner at {:?}",
        sk.point_coords(PointRef::LineEnd(lines[1]))
    );

    // A dimension that repeats one: redundant, and one that disagrees: a conflict.
    let again = sk.add_constraint(Constraint::LineLength {
        line: lines[2],
        length: 14.0,
    });
    println!(
        "the top's length again: {:?}",
        sk.status().constraints[again]
    );
    sk.replace_constraint(
        again,
        Constraint::LineLength {
            line: lines[2],
            length: 12.0,
        },
    );
    let status = sk.status();
    let conflicting = status.constraints_in(ConstraintStatus::Conflicting);
    println!("12 for the top: conflicting constraints {conflicting:?}");
    for conflict in sk.conflicts() {
        println!(
            "  cannot all hold: {:?}; take out {} to solve",
            conflict.constraints,
            conflict.suggested()
        );
    }
}
