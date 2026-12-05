//! A line tangent to a circle at a point the sketch puts on the circle.
//!
//! The profile a sketcher draws a line leaving an arc with: the line
//! starts where the arc ends (or on the circle), and the two are tangent
//! there. The tangency's own equation — the distance from the centre to
//! the line, less the radius — changes only at second order as the line
//! turns about a point on the circle, so at the solution it is a double
//! root: Newton converged linearly (12–21 iterations), the contact point
//! landed up to 6e-6 off the exact one at the default tolerance, and the
//! diagnosis read the sketch as well defined only because of that error
//! (as singular where it was drawn exactly). With the contact point known
//! the tangency is solved as the line running along the circle's tangent
//! there, an equation that is regular at its root.

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, PointRef};
use gcs::{EntityStatus, Sketch, SolveStatus};

/// The contact point must be exact, not within the square root of the
/// tolerance.
const EXACT: f64 = 1e-12;

/// A circle of radius `r` held at the origin.
fn held_circle(sk: &mut Sketch, r: f64) -> EntityId {
    let circle = sk.add_circle(0.0, 0.0, r);
    sk.fix_entity(circle);
    circle
}

/// Solve, and check that it took Newton steps of a simple root and that
/// the sketch is reported as what it is: determined.
fn solve_determined(sk: &mut Sketch, what: &str) {
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::Converged, "{what}: {result:?}");
    assert!(
        result.iterations <= 5,
        "{what}: {} iterations",
        result.iterations
    );
    let status = sk.status();
    assert_eq!(status.dof, 0, "{what}: dof {}", status.dof);
    assert!(
        status
            .entities
            .iter()
            .flatten()
            .all(|s| *s == EntityStatus::WellDefined),
        "{what}: {:?}",
        status.entities
    );
}

/// A horizontal line starting on a circle, tangent to it, of a given
/// length: it touches the top of the circle and runs to the right (the
/// side the tangency's sign asks for).
#[test]
fn a_line_tangent_where_it_starts_on_its_circle_solves_exactly() {
    for (r, len, jx) in [(1.0, 2.0, 0.1), (2.0, 6.0, -0.2), (5.0, 10.0, 0.4)] {
        let mut sk = Sketch::new();
        let circle = held_circle(&mut sk, r);
        let line = sk.add_line(jx, r + 0.05, jx + len, r + 0.05);
        sk.add_constraint(PointOnCircle {
            point: PointRef::LineStart(line),
            circle,
        });
        sk.add_constraint(Tangent { circle, line });
        sk.add_constraint(Horizontal(line));
        sk.add_constraint(LineLength { line, length: len });
        solve_determined(&mut sk, &format!("r {r}"));
        let (start, end) = (
            sk.point_coords(PointRef::LineStart(line)),
            sk.point_coords(PointRef::LineEnd(line)),
        );
        assert!(
            start.x.abs() <= EXACT && (start.y - r).abs() <= EXACT,
            "r {r}: touches at {start:?}"
        );
        assert!((end.x - len).abs() <= EXACT, "r {r}: ends at {end:?}");
    }
}

/// The same with the line ending on the circle: it comes in from the left
/// and touches the top.
#[test]
fn a_line_tangent_where_it_ends_on_its_circle_solves_exactly() {
    for (r, len, jx) in [(1.0, 2.0, 0.1), (2.0, 6.0, -0.2), (5.0, 10.0, 0.4)] {
        let mut sk = Sketch::new();
        let circle = held_circle(&mut sk, r);
        let line = sk.add_line(jx - len, r + 0.05, jx, r + 0.05);
        sk.add_constraint(PointOnCircle {
            point: PointRef::LineEnd(line),
            circle,
        });
        sk.add_constraint(Tangent { circle, line });
        sk.add_constraint(Horizontal(line));
        sk.add_constraint(LineLength { line, length: len });
        solve_determined(&mut sk, &format!("r {r}"));
        let end = sk.point_coords(PointRef::LineEnd(line));
        assert!(
            end.x.abs() <= EXACT && (end.y - r).abs() <= EXACT,
            "r {r}: touches at {end:?}"
        );
        let start = sk.point_coords(PointRef::LineStart(line));
        assert!((start.x + len).abs() <= EXACT, "r {r}: starts at {start:?}");
    }
}

/// A line leaving an arc where the arc ends, tangent to it: the arc's
/// centre, radius and start angle given, its end angle found — the top,
/// where the horizontal line can be tangent.
#[test]
fn a_line_leaving_an_arc_tangentially_solves_exactly() {
    for (r, len, end_angle) in [(1.0, 2.0, 1.4), (2.0, 6.0, 1.7), (5.0, 10.0, 1.2)] {
        let mut sk = Sketch::new();
        let arc = sk.add_arc(0.0, 0.0, r, 0.0, end_angle);
        let start = sk.entities[arc].param_start;
        for held in [start, start + 1, start + 3] {
            sk.fix_param(held);
        }
        sk.add_constraint(Radius {
            circle: arc,
            radius: r,
        });
        let (x, y) = (r * end_angle.cos(), r * end_angle.sin());
        let line = sk.add_line(x, y, x + len, y + 0.2);
        sk.add_constraint(Coincident(PointRef::LineStart(line), PointRef::ArcEnd(arc)));
        sk.add_constraint(Tangent { circle: arc, line });
        sk.add_constraint(Horizontal(line));
        sk.add_constraint(LineLength { line, length: len });
        solve_determined(&mut sk, &format!("r {r}"));
        let touch = sk.point_coords(PointRef::LineStart(line));
        assert!(
            touch.x.abs() <= EXACT && (touch.y - r).abs() <= EXACT,
            "r {r}: touches at {touch:?}"
        );
        let angle = sk.entity_params(arc)[4];
        assert!(
            (angle - std::f64::consts::FRAC_PI_2).abs() <= EXACT,
            "r {r}: the arc ends at {angle}"
        );
    }
}

/// The equation solved at the contact point has the line along the tangent
/// either way round as a root, as the distance equation has the circle on
/// either side: a line drawn running to the left from the top of the circle,
/// the circle on its left, stays so. (It used to be turned round about the
/// contact point, to have the circle on its right.)
#[test]
fn a_tangency_at_a_point_keeps_its_side() {
    let (r, len) = (2.0, 5.0);
    let mut sk = Sketch::new();
    let circle = held_circle(&mut sk, r);
    // Starting on the top of the circle and running to the left.
    let line = sk.add_line(0.0, r, -len, r + 0.1);
    sk.add_constraint(PointOnCircle {
        point: PointRef::LineStart(line),
        circle,
    });
    sk.add_constraint(Tangent { circle, line });
    sk.add_constraint(LineLength { line, length: len });
    let result = sk.solve();
    assert!(result.converged, "{result:?}");
    let (start, end) = (
        sk.point_coords(PointRef::LineStart(line)),
        sk.point_coords(PointRef::LineEnd(line)),
    );
    assert_eq!(result.status, gcs::SolveStatus::Converged);
    // The centre on the line's left, as `(centre − start) × (end − start)
    // < 0` has it, and the line along the circle's tangent at its start.
    let (d, w) = ((end.x - start.x, end.y - start.y), (-start.x, -start.y));
    let side = w.0 * d.1 - w.1 * d.0;
    assert!(
        side < 0.0,
        "the line was turned round: {start:?} to {end:?}"
    );
    let along = (w.0 * d.0 + w.1 * d.1) / (r * len);
    assert!(along.abs() < 1e-9, "not tangent: {start:?} to {end:?}");
    assert!(end.x < start.x, "{start:?} to {end:?}");
}

/// The same with the line's start put on the circle through a point it is
/// one with: what is on the circle is what the coincidences make one with
/// it. (Found by the property tests: solved with the distance equation, the
/// contact landed 4e-6 off, and each solve after moved it again.)
#[test]
fn a_line_tangent_where_a_point_it_starts_at_is_on_its_circle_solves_exactly() {
    for (r, len, jx) in [(1.0, 2.0, 0.1), (2.0, 6.0, -0.2)] {
        let mut sk = Sketch::new();
        let circle = held_circle(&mut sk, r);
        let p = sk.add_point(jx, r + 0.05);
        let line = sk.add_line(jx, r + 0.05, jx + len, r + 0.05);
        sk.add_constraint(Coincident(PointRef::Point(p), PointRef::LineStart(line)));
        sk.add_constraint(PointOnCircle {
            point: PointRef::Point(p),
            circle,
        });
        sk.add_constraint(Tangent { circle, line });
        sk.add_constraint(Horizontal(line));
        sk.add_constraint(LineLength { line, length: len });
        solve_determined(&mut sk, &format!("r {r}"));
        let start = sk.point_coords(PointRef::LineStart(line));
        assert!(
            start.x.abs() <= EXACT && (start.y - r).abs() <= EXACT,
            "r {r}: touches at {start:?}"
        );
        let before = sk.params_snapshot();
        assert!(sk.solve().converged);
        assert_eq!(sk.params_snapshot(), before, "r {r}: a solution stays put");
    }
}

/// A line of no length on its circle, tangent to it: it has no direction, so
/// the tangency is still in every parameter, as the relations of such a line
/// are, and the debug build's check of the Jacobian holds. (Found by the
/// property tests, as a panic of that check.)
#[test]
fn a_tangency_to_a_line_of_no_length_is_still() {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 1.0e6, 0.5);
    let line = sk.add_line(1.0, -1.0, 1.0, -1.0);
    sk.add_constraint(PointOnCircle {
        point: PointRef::LineStart(line),
        circle,
    });
    sk.add_constraint(Tangent { circle, line });
    let _ = sk.solve();
    let _ = (sk.diagnose(), sk.status());
}
