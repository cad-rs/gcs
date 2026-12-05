//! Dragging an under-defined 2D sketch: a crank of fixed length held at one end,
//! its free end dragged round and out of reach.
//!
//! `cargo run --example drag`

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::Sketch;

fn main() {
    let mut sk = Sketch::new();
    let crank = sk.add_line(0.0, 0.0, 3.0, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(crank), 0.0, 0.0));
    sk.add_constraint(Constraint::LineLength {
        line: crank,
        length: 3.0,
    });
    assert!(sk.solve().converged);

    // The cursor goes round a circle larger than the crank can reach: the end
    // follows it as near as the constraints let it, and every frame says so.
    let drag = sk.begin_drag(&[PointRef::LineEnd(crank)]);
    for k in 0..=8 {
        let angle = k as f64 * std::f64::consts::FRAC_PI_4;
        let cursor = (4.0 * angle.cos(), 4.0 * angle.sin());
        let frame = sk.drag_to(&drag, &[cursor]);
        let end = sk.point_coords(PointRef::LineEnd(crank));
        println!(
            "cursor ({:6.3}, {:6.3}) -> end ({:6.3}, {:6.3}), {} away, reached {}",
            cursor.0, cursor.1, end.x, end.y, frame.tracking_error, frame.reached
        );
    }
    let result = sk.end_drag(drag);
    println!("released: {:?}", result.status);
}
