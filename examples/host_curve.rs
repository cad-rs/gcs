//! A curve the host evaluates, in a sketch: the involute of a gear's base
//! circle, as a gear program would give it, with the pitch circle crossing
//! it and a line from a held point tangent to it.
//!
//! ```text
//! cargo run --example host_curve
//! ```

use std::sync::Arc;

use gcs::constraint::Constraint::*;
use gcs::curves::{CurveSource, Jet};
use gcs::{PointRef, Sketch};
use glam::DVec2;

/// The involute of the circle of radius `base` about the origin, unwound
/// from (base, 0), by the angle it is unwound through.
#[derive(Debug)]
struct Involute {
    base: f64,
}

impl CurveSource for Involute {
    fn at(&self, t: f64) -> Jet {
        let (s, c) = t.sin_cos();
        let r = self.base;
        Jet {
            point: DVec2::new(c + t * s, s - t * c) * r,
            d1: DVec2::new(t * c, t * s) * r,
            d2: DVec2::new(c - t * s, s + t * c) * r,
        }
    }

    fn range(&self) -> (f64, f64) {
        (0.0, 1.2)
    }
}

fn main() {
    let (base, pitch) = (20.0, 22.0);
    let mut sk = Sketch::new();
    let flank = sk.add_host_curve(Arc::new(Involute { base }));
    let circle = sk.add_circle(0.0, 0.0, pitch);
    sk.fix_entity(circle);
    sk.set_construction(circle, true);

    // Where the flank crosses the pitch circle: a point on each, held together.
    let (on_pitch, _, _) = sk.add_intersection(flank, circle, (21.5, 4.0));

    // A line from a held point, tangent to the flank where it touches it: the
    // point 15 out along the flank's tangent where it is unwound through 0.6.
    let flank_at = Involute { base }.at(0.6);
    let from = flank_at.point + flank_at.d1.normalize() * 15.0;
    let touch = sk.add_contact(flank, (23.0, 1.5));
    let line = sk.add_line(from.x, from.y, 23.0, 1.5);
    sk.add_constraint(Fixed {
        point: PointRef::LineStart(line),
        x: from.x,
        y: from.y,
    });
    sk.add_constraint(PointOnLine {
        point: PointRef::OnCurve(touch),
        line,
    });
    sk.add_constraint(TangentAt {
        a: PointRef::OnCurve(touch),
        b: PointRef::LineStart(line),
    });

    let result = sk.solve();
    assert!(result.converged, "{result:?}");
    let crossing = sk.point_coords(on_pitch);
    let tangent_at = sk.point_coords(PointRef::OnCurve(touch));
    println!("solved in {} iterations", result.iterations);
    println!(
        "the flank crosses the pitch circle at ({:.6}, {:.6}), {:.6} from the centre",
        crossing.x,
        crossing.y,
        crossing.length()
    );
    // The involute's own formula: at the pitch radius it is unwound through
    // sqrt((pitch / base)² − 1).
    let t = ((pitch / base).powi(2) - 1.0).sqrt();
    let want = Involute { base }.at(t).point;
    println!("  the formula has ({:.6}, {:.6})", want.x, want.y);
    assert!((crossing - want).length() < 1e-9);
    println!(
        "the line from ({:.3}, {:.3}) touches the flank at ({:.6}, {:.6})",
        from.x, from.y, tangent_at.x, tangent_at.y
    );
    println!(
        "  where it is unwound through 0.6: ({:.6}, {:.6})",
        flank_at.point.x, flank_at.point.y
    );
    assert!((tangent_at - flank_at.point).length() < 1e-9);
    println!("freedoms left: {} (the line's length)", sk.dof());
}
