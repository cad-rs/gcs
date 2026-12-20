//! Scripted drags (P5.1): the cursor as a soft target.
//!
//! Six drags over four fixtures, each a closed path so that the round trip
//! can be looked at: a free rectangle's corner (two degrees of freedom), a
//! four-bar linkage's coupler point (one), a chain of tangent circles
//! (four), and forty free rectangles in one component (200 entities). What
//! each drag must deliver:
//!
//! - the hard constraints stay satisfied on every frame;
//! - a handle with the freedom to reach its cursor reaches it, and the
//!   frame says so;
//! - a cursor outside what the constraints can reach leaves the geometry
//!   at the nearest configuration the frame found, says `reached` false,
//!   and still satisfies the constraints;
//! - a closed drag comes back to the configuration it started from (no
//!   hysteresis), and the chirality of the fixture does not flip along the
//!   way — neither where the cursor asks for the mirrored configuration
//!   (the rectangle dragged through zero width: the branch guard refuses
//!   it, P5.3) nor where it pulls a linkage past the edge of its reach
//!   (the four-bar: the drag stops short of the dead point, P5.5).
//!
//! The tests at the end pull linkages out of reach on purpose — in one
//! frame, round the outside of the reach, out and back — and hold the
//! drag to the nearest configuration it can reach on its own side.
//!
//! `report_drag_frames` (ignored by default) prints the same drags under
//! the two things a host could do before this API existed, which is where
//! the numbers in the plan's P5 baseline come from:
//!
//! ```text
//! cargo test --release --all-features --test drag -- --ignored --nocapture
//! ```

use gcs::constraint::Constraint;
use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, PointRef};
use gcs::{Sketch, SolveStatus};
use glam::DVec2;

/// A scripted drag: the sketch, the point under the cursor, the triples
/// whose orientation must not flip, and the cursor path.
struct DragCase {
    id: &'static str,
    sketch: Sketch,
    handle: PointRef,
    triples: Vec<(PointRef, PointRef, PointRef)>,
    /// Cursor positions, frame by frame; the last one is the first.
    path: Vec<(f64, f64)>,
    /// Whether every cursor on the path is reachable.
    reachable: bool,
    /// Whether the handle's own position determines the rest of the
    /// configuration: with more free motions than the cursor pins, where
    /// the interior ends up after a closed path is a property of the
    /// path, not of the solver (a chain dragged round a loop and back
    /// does not re-straighten itself), so only these cases owe the round
    /// trip.
    determines_the_rest: bool,
}

/// The sign pattern of the orientation of each watched triple: a
/// continuous drag inside the feasible region never turns one over.
fn chirality(sk: &Sketch, triples: &[(PointRef, PointRef, PointRef)]) -> Vec<i8> {
    triples
        .iter()
        .map(|(a, b, c)| {
            let (a, b, c) = (
                sk.point_coords(*a),
                sk.point_coords(*b),
                sk.point_coords(*c),
            );
            let cross = (b - a).perp_dot(c - a);
            if cross > 1e-9 {
                1
            } else if cross < -1e-9 {
                -1
            } else {
                0
            }
        })
        .collect()
}

/// A closed loop of `frames` cursor positions, starting where the handle
/// is: around a centre `radius` to its left.
fn loop_path(x: f64, y: f64, radius: f64, frames: usize) -> Vec<(f64, f64)> {
    (0..=frames)
        .map(|i| {
            let t = i as f64 / frames as f64 * std::f64::consts::TAU;
            (x + radius * t.cos() - radius, y + radius * t.sin())
        })
        .collect()
}

/// Out and back along a straight line, `frames` positions each way.
fn sweep_path(from: (f64, f64), to: (f64, f64), frames: usize) -> Vec<(f64, f64)> {
    let step = |i: usize| {
        let t = i as f64 / frames as f64;
        (from.0 + (to.0 - from.0) * t, from.1 + (to.1 - from.1) * t)
    };
    (0..=frames)
        .map(step)
        .chain((0..frames).rev().map(step))
        .collect()
}

/// A rectangle with horizontal and vertical sides and no dimensions: width
/// and height are free, so a corner can be dragged. Returns the sketch,
/// its origin point and its four lines (bottom, right, top, left).
fn free_rectangle(w: f64, h: f64) -> (Sketch, EntityId, [EntityId; 4]) {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    let bottom = sk.add_line(0.0, 0.0, w, 0.0);
    let right = sk.add_line(w, 0.0, w, h);
    let top = sk.add_line(w, h, 0.0, h);
    let left = sk.add_line(0.0, h, 0.0, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(origin), 0.0, 0.0));
    sk.add_constraint(Coincident(
        PointRef::LineStart(bottom),
        PointRef::Point(origin),
    ));
    for (end, start) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
        sk.add_constraint(Coincident(
            PointRef::LineEnd(end),
            PointRef::LineStart(start),
        ));
    }
    for line in [bottom, top] {
        sk.add_constraint(Horizontal(line));
    }
    for line in [right, left] {
        sk.add_constraint(Vertical(line));
    }
    (sk, origin, [bottom, right, top, left])
}

/// A four-bar linkage: ground pivots at `(0,0)` and `(span,0)`, a crank, a
/// coupler and a rocker of the given lengths. One degree of freedom, so a
/// cursor anywhere off its curve is unreachable — the case a hard target
/// cannot drag at all.
fn four_bar(span: f64, crank: f64, coupler: f64, rocker: f64) -> (Sketch, [EntityId; 4]) {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(0.0, crank);
    let c = sk.add_point(span - 1.0, rocker * 0.9);
    let d = sk.add_point(span, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 0.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::Point(d), span, 0.0));
    for (p, q, length) in [(a, b, crank), (b, c, coupler), (c, d, rocker)] {
        sk.add_constraint(Constraint::point_distance(
            PointRef::Point(p),
            PointRef::Point(q),
            length,
        ));
    }
    (sk, [a, b, c, d])
}

/// `count` circles of one radius in a tangent chain, the first pinned.
///
/// The chain is authored turning, a sixth of a turn at each circle, not
/// straight: a straight chain is at the end of its reach, where the fold
/// it could make is a singular motion and a cursor just outside it is
/// unreachable. Four free degrees of freedom.
fn circle_chain(count: usize, radius: f64) -> (Sketch, Vec<EntityId>) {
    let mut sk = Sketch::new();
    let mut at = (0.0, 0.0);
    let mut ids: Vec<EntityId> = Vec::new();
    for i in 0..count {
        ids.push(sk.add_circle(at.0, at.1, radius));
        let heading = i as f64 * std::f64::consts::FRAC_PI_6;
        at = (
            at.0 + 2.0 * radius * heading.cos(),
            at.1 + 2.0 * radius * heading.sin(),
        );
    }
    sk.add_constraint(Constraint::fix_point(PointRef::Center(ids[0]), 0.0, 0.0));
    for &id in &ids {
        sk.add_constraint(Radius { circle: id, radius });
    }
    for pair in ids.windows(2) {
        sk.add_constraint(CircleCircleTangent {
            c1: pair[0],
            c2: pair[1],
            external: true,
        });
    }
    (sk, ids)
}

/// `count` free rectangles, each hanging off the previous one's corner:
/// one component, five entities each, nothing dimensioned.
fn free_rectangle_chain(count: usize, w: f64, h: f64) -> (Sketch, EntityId) {
    let (mut sk, _, lines) = free_rectangle(w, h);
    let mut previous = lines[1];
    for i in 1..count {
        let x = i as f64 * w;
        let bottom = sk.add_line(x, 0.0, x + w, 0.0);
        let right = sk.add_line(x + w, 0.0, x + w, h);
        let top = sk.add_line(x + w, h, x, h);
        let left = sk.add_line(x, h, x, 0.0);
        sk.add_constraint(Coincident(
            PointRef::LineStart(bottom),
            PointRef::LineStart(previous),
        ));
        for (end, start) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
            sk.add_constraint(Coincident(
                PointRef::LineEnd(end),
                PointRef::LineStart(start),
            ));
        }
        for line in [bottom, top] {
            sk.add_constraint(Horizontal(line));
        }
        for line in [right, left] {
            sk.add_constraint(Vertical(line));
        }
        previous = right;
    }
    (sk, previous)
}

fn drag_cases() -> Vec<DragCase> {
    let mut cases = Vec::new();

    // 1. A rectangle's corner round a loop that stays well inside the
    //    feasible region.
    let (sk, origin, lines) = free_rectangle(4.0, 3.0);
    let corner_triples = vec![(
        PointRef::Point(origin),
        PointRef::LineEnd(lines[0]),
        PointRef::LineEnd(lines[1]),
    )];
    cases.push(DragCase {
        id: "rect-corner-loop",
        sketch: sk,
        handle: PointRef::LineEnd(lines[1]),
        triples: corner_triples.clone(),
        path: loop_path(4.0, 3.0, 1.5, 64),
        reachable: true,
        determines_the_rest: true,
    });

    // 2. The same corner dragged through zero width and back: the cursor
    //    asks for the mirrored configuration itself.
    let (sk, _, lines) = free_rectangle(4.0, 3.0);
    cases.push(DragCase {
        id: "rect-corner-through-zero",
        sketch: sk,
        handle: PointRef::LineEnd(lines[1]),
        triples: corner_triples,
        path: sweep_path((4.0, 3.0), (-3.0, 3.0), 48),
        // Not reachable any more: the cursor asks for the rectangle
        // inside out, and the chirality guard stops the drag at zero
        // width and says `BranchFlip` instead of crossing.
        reachable: false,
        determines_the_rest: true,
    });

    // 3. A four-bar's coupler point swung along its own curve: every
    //    cursor but the endpoints is off the curve, so the handle tracks
    //    only as far as one degree of freedom allows.
    let (mut sk, p) = four_bar(10.0, 4.0, 7.0, 5.0);
    assert!(sk.solve().converged, "four-bar fixture");
    let c = sk.point_coords(PointRef::Point(p[2]));
    let linkage_triples = vec![
        (
            PointRef::Point(p[0]),
            PointRef::Point(p[1]),
            PointRef::Point(p[2]),
        ),
        (
            PointRef::Point(p[1]),
            PointRef::Point(p[2]),
            PointRef::Point(p[3]),
        ),
    ];
    cases.push(DragCase {
        id: "four-bar-arc",
        sketch: sk,
        handle: PointRef::Point(p[2]),
        triples: linkage_triples.clone(),
        path: sweep_path((c.x, c.y), (c.x + 1.0, c.y - 3.5), 48),
        reachable: false,
        determines_the_rest: true,
    });

    // 4. The same coupler point pulled far outside the reachable region.
    let (mut sk, p) = four_bar(10.0, 4.0, 7.0, 5.0);
    assert!(sk.solve().converged, "four-bar fixture");
    let c = sk.point_coords(PointRef::Point(p[2]));
    cases.push(DragCase {
        id: "four-bar-unreachable",
        sketch: sk,
        handle: PointRef::Point(p[2]),
        triples: linkage_triples,
        path: sweep_path((c.x, c.y), (c.x + 14.0, c.y + 6.0), 48),
        reachable: false,
        determines_the_rest: true,
    });

    // 5. The last centre of a tangent circle chain round a loop. The
    //    chain has four degrees of freedom, so the loop is reachable.
    let (mut sk, ids) = circle_chain(5, 1.0);
    assert!(sk.solve().converged, "circle-chain fixture");
    let last = *ids.last().expect("a chain of five");
    let centre = sk.point_coords(PointRef::Center(last));
    // Nothing to watch for a flip here: three consecutive centres going
    // collinear is an ordinary configuration of a chain held only by
    // distances — the Jacobian is not singular there and the chain bends
    // the other way continuously — so the orientation of such a triple is
    // no branch signature. What a drag of the chain owes is the round
    // trip, which this case checks.
    cases.push(DragCase {
        id: "circle-chain-loop",
        sketch: sk,
        handle: PointRef::Center(last),
        triples: Vec::new(),
        path: loop_path(centre.x, centre.y, 1.2, 64),
        reachable: true,
        determines_the_rest: false,
    });

    // 6. The frame budget: 40 free rectangles (200 entities) in one
    //    component, the far corner round a small loop.
    let (mut sk, right) = free_rectangle_chain(40, 4.0, 3.0);
    assert!(sk.solve().converged, "200-entity fixture");
    let corner = sk.point_coords(PointRef::LineEnd(right));
    cases.push(DragCase {
        id: "chain-200-entities",
        sketch: sk,
        handle: PointRef::LineEnd(right),
        triples: Vec::new(),
        path: loop_path(corner.x, corner.y, 1.0, 32),
        reachable: true,
        determines_the_rest: false,
    });

    cases
}

/// What one scripted drag did.
struct Run {
    frames: usize,
    unconverged: usize,
    /// Frames that reported the cursor as reached.
    reached: usize,
    /// Frames the chirality guard refused: the cursor was over the edge
    /// of the branch the drag started on (`SolveStatus::BranchFlip`).
    refused: usize,
    /// Genuine +1 ↔ −1 turn-overs of a watched triple (a pass through
    /// collinear is not one unless it comes out the other side).
    flips: usize,
    /// The largest residual any frame left behind.
    worst_residual: f64,
    /// The largest tracking error of a frame whose cursor was reachable.
    worst_tracking: f64,
    /// The largest parameter difference across the closed path.
    round_trip: f64,
    /// Whether the chirality came back to what it was.
    returned: bool,
    times_ms: Vec<f64>,
}

/// Run `case` through the drag API, frame by frame.
fn run_drag(case: &DragCase) -> Run {
    let mut sk = case.sketch.clone();
    let start = sk.params_snapshot();
    let before = chirality(&sk, &case.triples);
    let mut signature = before.clone();
    let mut run = Run {
        frames: 0,
        unconverged: 0,
        reached: 0,
        refused: 0,
        flips: 0,
        worst_residual: 0.0,
        worst_tracking: 0.0,
        round_trip: 0.0,
        returned: true,
        times_ms: Vec::new(),
    };

    let drag = sk.begin_drag(&[case.handle]);
    for &cursor in &case.path {
        let t0 = std::time::Instant::now();
        let frame = sk.drag_to(&drag, &[cursor]);
        run.times_ms.push(t0.elapsed().as_secs_f64() * 1e3);
        run.frames += 1;
        if frame.status == SolveStatus::BranchFlip {
            run.refused += 1;
        } else if frame.status > SolveStatus::ConvergedToPrecision {
            run.unconverged += 1;
            println!("{}: {:?} at {cursor:?}", case.id, frame.status);
        }
        if frame.reached {
            run.reached += 1;
        }
        run.worst_residual = run.worst_residual.max(frame.residual);
        if case.reachable {
            run.worst_tracking = run.worst_tracking.max(frame.tracking_error);
        }
        let now = chirality(&sk, &case.triples);
        if signature
            .iter()
            .zip(&now)
            .any(|(was, is)| *was != 0 && *is != 0 && was != is)
        {
            run.flips += 1;
        }
        for (slot, s) in signature.iter_mut().zip(&now) {
            if *s != 0 {
                *slot = *s;
            }
        }
    }
    let end = sk.end_drag(drag);
    assert!(
        end.converged,
        "{}: the final solve left {:.3e}",
        case.id, end.residual
    );
    run.round_trip = start
        .iter()
        .zip(sk.params_snapshot().iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    run.returned = chirality(&sk, &case.triples) == before;
    run
}

fn percentile(sorted: &[f64], q: f64) -> f64 {
    let i = ((sorted.len() - 1) as f64 * q).round() as usize;
    sorted[i]
}

/// The hard constraints hold on every frame of every scripted drag, and a
/// reachable cursor is reached. A frame the chirality guard refused
/// (`BranchFlip`) keeps the constraints too — it put back the last
/// configuration on this side of the edge — and does not count as a
/// failure.
#[test]
fn every_frame_keeps_the_constraints() {
    for case in &drag_cases() {
        let run = run_drag(case);
        assert_eq!(
            run.unconverged, 0,
            "{}: {} frames of {} did not converge",
            case.id, run.unconverged, run.frames
        );
        if case.id == "rect-corner-through-zero" {
            assert!(
                run.refused > 0,
                "the cursor asked for the rectangle inside out and nothing was refused"
            );
        }
        assert!(
            run.worst_residual <= 1e-9,
            "{}: worst frame residual {:.3e}",
            case.id,
            run.worst_residual
        );
        if case.reachable {
            assert_eq!(
                run.reached, run.frames,
                "{}: {} frames of {} reached the cursor",
                case.id, run.reached, run.frames
            );
            assert!(
                run.worst_tracking <= 1e-7,
                "{}: worst tracking error {:.3e}",
                case.id,
                run.worst_tracking
            );
        }
    }
}

/// A closed drag comes back to the configuration it started from, and the
/// fixture's chirality with it — also when some cursors on the way were out
/// of reach.
///
/// The four-bar pulled right out of its reach used to fail this: its walk
/// arrived at the dead point (crank and coupler in a line) and crossed it,
/// turning the elbow over, and came back mirrored with a drift of 4.97.
/// The elbow of a linkage is a mirror image with no constraint of its own
/// to witness it, so no branch signature separates the two sides; the
/// drag keeps off it by not crossing the fold of what the cursor can move
/// (P5.5).
#[test]
fn a_closed_drag_comes_back() {
    for case in &drag_cases() {
        let run = run_drag(case);
        assert_eq!(run.flips, 0, "{}: {} chirality flips", case.id, run.flips);
        assert!(run.returned, "{}: the chirality did not come back", case.id);
        if !case.determines_the_rest {
            // The interior is free to end up elsewhere, but not anywhere:
            // a minimum-move step never takes it further than the cursor
            // itself travelled.
            let travel = case
                .path
                .iter()
                .map(|&(x, y)| (x - case.path[0].0).hypot(y - case.path[0].1))
                .fold(0.0_f64, f64::max);
            assert!(
                run.round_trip <= 2.0 * travel,
                "{}: the interior drifted {:.3e} over a cursor travel of {travel:.3}",
                case.id,
                run.round_trip
            );
            continue;
        }
        // The handle's position determines the rest, so whatever the
        // frames on the way could not reach, the path back to the start
        // is a path back to the start configuration.
        assert!(
            run.round_trip <= 1e-7,
            "{}: round-trip drift {:.3e}",
            case.id,
            run.round_trip
        );
    }
}

/// A cursor the constraints cannot reach: the frame says so, the geometry
/// stays feasible, and the handle ends up nearer the cursor than it began
/// (it walked as far as it could).
#[test]
fn an_unreachable_cursor_walks_as_far_as_it_can() {
    let cases = drag_cases();
    let case = cases
        .iter()
        .find(|c| c.id == "four-bar-unreachable")
        .expect("the unreachable four-bar");
    let mut sk = case.sketch.clone();
    let drag = sk.begin_drag(&[case.handle]);
    let far = *case.path.iter().max_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
    let was =
        (sk.point_coords(case.handle).x - far.0).hypot(sk.point_coords(case.handle).y - far.1);
    let frame = sk.drag_to(&drag, &[far]);
    assert!(
        !frame.reached,
        "a cursor off the one-degree-of-freedom curve was reported as reached"
    );
    assert!(
        frame.status <= SolveStatus::ConvergedToPrecision,
        "the frame failed: {:?}",
        frame.status
    );
    assert!(
        frame.residual <= 1e-9,
        "the constraints were left at {:.3e}",
        frame.residual
    );
    assert!(
        frame.tracking_error < was,
        "the handle did not get nearer: {:.3} from {was:.3}",
        frame.tracking_error
    );
    let result = sk.end_drag(drag);
    assert!(
        result.converged,
        "the final solve left {:.3e}",
        result.residual
    );
}

/// A point no constraint touches follows its cursor exactly; a point whose
/// parameters are held does not move at all.
#[test]
fn a_loose_point_follows_and_a_held_one_does_not() {
    let mut sk = Sketch::new();
    let loose = sk.add_point(1.0, 1.0);
    let held = sk.add_point(5.0, 5.0);
    sk.fix_entity(held);
    let drag = sk.begin_drag(&[sk.point(loose), sk.point(held)]);
    let frame = sk.drag_to(&drag, &[(3.0, -2.0), (0.0, 0.0)]);
    assert_eq!(sk.point_coords(sk.point(loose)).to_array(), [3.0, -2.0]);
    assert_eq!(sk.point_coords(sk.point(held)).to_array(), [5.0, 5.0]);
    assert!(!frame.reached, "the held point cannot reach its cursor");
    assert!(
        (frame.tracking_error - (5.0_f64).hypot(5.0)).abs() < 1e-12,
        "tracking error {:.3}",
        frame.tracking_error
    );
    sk.end_drag(drag);
}

/// A frame that jumps a long way across a strongly curved constraint set
/// still arrives: the chain of tangent circles is folded in one frame from
/// its authored arc to a cursor four radii away.
#[test]
fn a_jump_across_a_chain_arrives() {
    let (mut sk, ids) = circle_chain(5, 1.0);
    assert!(sk.solve().converged, "the fixture");
    let last = PointRef::Center(*ids.last().expect("a chain of five"));
    let from = sk.point_coords(last);
    let to = (from.x - 4.0, from.y - 1.0);
    let drag = sk.begin_drag(&[last]);
    let frame = sk.drag_to(&drag, &[to]);
    assert!(
        frame.reached,
        "the jump stopped {:.3e} short, {:?}",
        frame.tracking_error, frame.status
    );
    assert!(frame.residual <= 1e-9, "residual {:.3e}", frame.residual);
    let result = sk.end_drag(drag);
    assert!(
        result.converged,
        "the final solve left {:.3e}",
        result.residual
    );
}

/// A point the constraints hold — triangulated by two distances from two
/// fixed points — does not move, however far the cursor goes, and the
/// frame says it did not arrive. The constraints are left exactly as they
/// were.
///
/// Distances rather than a coincidence with a fixed point on purpose: a
/// coincidence is eliminated as an alias before the solve, and the alias
/// snap would absorb a bad step on its own, hiding whether the drag
/// declined to take one.
#[test]
fn a_point_the_constraints_hold_does_not_move() {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(5.0, 0.0);
    let held = sk.add_point(4.0, 3.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 0.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::Point(b), 5.0, 0.0));
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(held),
        5.0,
    ));
    sk.add_constraint(Constraint::point_distance(
        PointRef::Point(b),
        PointRef::Point(held),
        10.0_f64.sqrt(),
    ));
    assert!(sk.solve().converged, "the fixture");
    let before = sk.params_snapshot();
    let drag = sk.begin_drag(&[sk.point(held)]);
    let frame = sk.drag_to(&drag, &[(9.0, -4.0)]);
    assert!(!frame.reached, "a held point cannot reach a cursor");
    assert!(
        frame.status <= SolveStatus::ConvergedToPrecision,
        "the frame failed: {:?}",
        frame.status
    );
    assert!(frame.residual <= 1e-12, "residual {:.3e}", frame.residual);
    assert_eq!(
        sk.params_snapshot(),
        before,
        "the sketch moved although nothing could"
    );
    // And it cost no solve: a handle the constraints hold is seen for what
    // it is before anything is stepped or corrected.
    assert_eq!(
        frame.iterations, 0,
        "a held handle was stepped and then corrected back"
    );
    sk.end_drag(drag);
}

/// One frame that jumps across the drawing arrives where a frame-by-frame
/// drag along the same route arrives: the walk re-linearises instead of
/// aiming once at a tangent that has already turned.
#[test]
fn a_jump_arrives_where_the_walk_arrives() {
    let (mut sk, p) = four_bar(10.0, 4.0, 7.0, 5.0);
    assert!(sk.solve().converged, "the fixture");
    let handle = PointRef::Point(p[2]);
    let start = sk.params_snapshot();

    // Walk the coupler point along its curve in small steps, by asking for
    // a cursor a little further each time; where it ends up is on the
    // curve by construction.
    let mut walked = sk.clone();
    let drag = walked.begin_drag(&[handle]);
    let from = walked.point_coords(handle);
    for i in 1..=40 {
        let t = i as f64 / 40.0;
        walked.drag_to(&drag, &[(from.x + 2.0 * t, from.y - 4.0 * t)]);
    }
    walked.end_drag(drag);
    let target = walked.point_coords(handle);
    let reached = walked.params_snapshot();

    // The same target in one frame.
    sk.set_params(start);
    let drag = sk.begin_drag(&[handle]);
    let frame = sk.drag_to(&drag, &[(target.x, target.y)]);
    sk.end_drag(drag);
    assert!(
        frame.reached,
        "the jump stopped {:.3e} short of a reachable target",
        frame.tracking_error
    );
    let worst = reached
        .iter()
        .zip(sk.params_snapshot().iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        worst <= 1e-6,
        "the jump landed {worst:.3e} from where the walk did"
    );
}

/// Two handles dragged at once, each to its own cursor.
#[test]
fn two_handles_drag_at_once() {
    let (mut sk, _, lines) = free_rectangle(4.0, 3.0);
    assert!(sk.solve().converged, "the fixture");
    // The bottom-right corner owns the width, the top-left the height.
    let (width, height) = (PointRef::LineEnd(lines[0]), PointRef::LineEnd(lines[2]));
    let drag = sk.begin_drag(&[width, height]);
    let frame = sk.drag_to(&drag, &[(6.0, 0.0), (0.0, 5.0)]);
    assert!(frame.reached, "both cursors are reachable");
    assert!(frame.residual <= 1e-9, "residual {:.3e}", frame.residual);
    let bottom_right = sk.point_coords(width);
    let top_left = sk.point_coords(height);
    assert!(
        (bottom_right.x - 6.0).abs() < 1e-7,
        "width {bottom_right:?}"
    );
    assert!((top_left.y - 5.0).abs() < 1e-7, "height {top_left:?}");
    sk.end_drag(drag);
}

/// A token from a drag that is over moves nothing.
#[test]
fn a_stale_token_drags_nothing() {
    let (mut sk, _, lines) = free_rectangle(4.0, 3.0);
    let handle = PointRef::LineEnd(lines[1]);
    let first = sk.begin_drag(&[handle]);
    let second = sk.begin_drag(&[handle]);
    let before = sk.params_snapshot();
    let frame = sk.drag_to(&first, &[(6.0, 4.0)]);
    assert_eq!(frame.status, SolveStatus::Stalled);
    assert!(!frame.reached);
    assert_eq!(
        sk.params_snapshot(),
        before,
        "a stale token moved the sketch"
    );
    let frame = sk.drag_to(&second, &[(6.0, 4.0)]);
    assert!(frame.reached, "the live token drags");
    sk.end_drag(second);
}

/// The two things a host could do before this API existed, for comparison:
/// write the cursor into the dragged point and re-solve, or add a
/// temporary `Fixed` at the cursor.
fn run_without_the_api(case: &DragCase, temp_fixed: bool) -> Run {
    let mut sk = case.sketch.clone();
    let start = sk.params_snapshot();
    let before = chirality(&sk, &case.triples);
    let mut signature = before.clone();
    let (xi, yi) = case.handle.param_indices(&sk.entities);
    let mut run = Run {
        frames: 0,
        unconverged: 0,
        reached: 0,
        refused: 0,
        flips: 0,
        worst_residual: 0.0,
        worst_tracking: 0.0,
        round_trip: 0.0,
        returned: true,
        times_ms: Vec::new(),
    };
    for &(cx, cy) in &case.path {
        let t0 = std::time::Instant::now();
        let result = if temp_fixed {
            let slot = sk.add_constraint(Fixed {
                point: case.handle,
                x: cx,
                y: cy,
            });
            let r = sk.solve();
            sk.remove_constraint(slot);
            r
        } else {
            let mut params = sk.params_snapshot();
            params[xi] = cx;
            params[yi] = cy;
            sk.set_params(params);
            sk.solve()
        };
        run.times_ms.push(t0.elapsed().as_secs_f64() * 1e3);
        run.frames += 1;
        if !result.converged {
            run.unconverged += 1;
        }
        let at = sk.point_coords(case.handle);
        let error = (at.x - cx).hypot(at.y - cy);
        if error <= 1e-9 {
            run.reached += 1;
        }
        if case.reachable {
            run.worst_tracking = run.worst_tracking.max(error);
        }
        run.worst_residual = run.worst_residual.max(result.residual);
        let now = chirality(&sk, &case.triples);
        if signature
            .iter()
            .zip(&now)
            .any(|(was, is)| *was != 0 && *is != 0 && was != is)
        {
            run.flips += 1;
        }
        for (slot, s) in signature.iter_mut().zip(&now) {
            if *s != 0 {
                *slot = *s;
            }
        }
    }
    run.round_trip = start
        .iter()
        .zip(sk.params_snapshot().iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    run.returned = chirality(&sk, &case.triples) == before;
    run
}

#[test]
#[ignore = "measurement, not an assertion"]
fn report_drag_frames() {
    for case in &drag_cases() {
        let runs = [
            ("drag API", run_drag(case)),
            ("warm-set", run_without_the_api(case, false)),
            ("temp-Fixed", run_without_the_api(case, true)),
        ];
        for (label, run) in runs {
            let mut times = run.times_ms.clone();
            times.sort_by(f64::total_cmp);
            println!(
                "{:<24} {:<11} frames {:3}  unconverged {:3}  reached {:3}  flips {:3}  \
                 returned {:<5} round trip {:8.2e}  track {:8.2e}  residual {:8.2e}  \
                 ms p50 {:7.3} p99 {:7.3}",
                case.id,
                label,
                run.frames,
                run.unconverged,
                run.reached,
                run.flips,
                run.returned,
                run.round_trip,
                run.worst_tracking,
                run.worst_residual,
                percentile(&times, 0.5),
                percentile(&times, 0.99),
            );
        }
    }
}

/// A rigid triangle dragged by its apex: the apex follows the cursor
/// whatever happens, and what stays free is the rotation about it, which
/// trades one base point's motion against the other's. That is the choice
/// the weights make. Uniform weights translate the triangle, so both base
/// points move by exactly what the apex did; a heavier point gives less
/// and the other gives more.
#[test]
fn a_heavier_entity_gives_less() {
    let triangle = || {
        let mut sk = Sketch::new();
        let a = sk.add_point(0.0, 0.0);
        let b = sk.add_point(3.8, 0.0);
        let apex = sk.add_point(1.9, 0.6245);
        for (p, q, d) in [(a, apex, 2.0), (apex, b, 2.0), (a, b, 3.8)] {
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(p),
                PointRef::Point(q),
                d,
            ));
        }
        assert!(sk.solve().converged, "the triangle fixture");
        (sk, a, b, apex)
    };
    // How far each base point travels when the apex is lifted one unit.
    let lift = |weight_a: f64, weight_b: f64| {
        let (mut sk, a, b, apex) = triangle();
        assert!(sk.set_entity_weight(a, weight_a));
        assert!(sk.set_entity_weight(b, weight_b));
        assert_eq!(sk.entity_weight(a), weight_a);
        let before = sk.params_snapshot();
        let at = sk.point_coords(sk.point(apex));
        let drag = sk.begin_drag(&[sk.point(apex)]);
        let frame = sk.drag_to(&drag, &[(at.x, at.y + 1.0)]);
        assert!(frame.reached, "the apex can be lifted");
        assert!(frame.residual <= 1e-8, "residual {:.3e}", frame.residual);
        sk.end_drag(drag);
        let after = sk.params_snapshot();
        let moved = |id| {
            let r = sk.entity_param_range(id);
            (after[r.start] - before[r.start]).hypot(after[r.start + 1] - before[r.start + 1])
        };
        (moved(a), moved(b))
    };

    let (a_even, b_even) = lift(1.0, 1.0);
    assert!(
        (a_even - 1.0).abs() < 1e-6 && (b_even - 1.0).abs() < 1e-6,
        "uniform weights should translate the triangle: {a_even:.4} and {b_even:.4}"
    );
    let (a_heavy, b_heavy) = lift(4.0, 1.0);
    assert!(
        a_heavy < 0.6 && b_heavy > 1.7,
        "a four times heavier A should give less: {a_heavy:.4} and {b_heavy:.4}"
    );
    let (a_light, b_light) = lift(1.0, 4.0);
    assert!(
        (a_light - b_heavy).abs() < 1e-6 && (b_light - a_heavy).abs() < 1e-6,
        "the mirrored weights should give the mirrored motion: {a_light:.4} and {b_light:.4}"
    );
}

/// A weight is neither a hold nor a constraint, and `solve()` does not
/// read it: a very heavy entity still moves where the constraints say it
/// must, and the solution of a sketch is what it was.
#[test]
fn a_weight_is_not_a_hold() {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(1.0, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(a), 0.0, 0.0));
    let span = sk.add_constraint(Constraint::point_distance(
        PointRef::Point(a),
        PointRef::Point(b),
        1.0,
    ));
    assert!(sk.solve().converged, "the fixture");
    let mut heavy = sk.clone();
    assert!(heavy.set_entity_weight(b, 1.0e6));
    // The same dimension change, with and without the weight.
    for sketch in [&mut sk, &mut heavy] {
        assert!(sketch.set_constraint_value(span, 4.0));
        assert!(sketch.solve().converged);
    }
    assert_eq!(
        sk.params_snapshot(),
        heavy.params_snapshot(),
        "the weight changed what solve() does"
    );
    assert!((sk.point_coords(sk.point(b)).x - 4.0).abs() < 1e-9);
    // Dragging it is still possible, since nothing holds it.
    let drag = heavy.begin_drag(&[heavy.point(b)]);
    let frame = heavy.drag_to(&drag, &[(0.0, 4.0)]);
    heavy.end_drag(drag);
    assert!(frame.reached, "a heavy point is not a held one");
}

/// A weight has to be a positive, finite number; anything else is refused
/// and changes nothing.
#[test]
fn a_weight_has_to_be_positive_and_finite() {
    let mut sk = Sketch::new();
    let p = sk.add_point(0.0, 0.0);
    assert_eq!(sk.entity_weight(p), 1.0, "the default weight");
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(!sk.set_entity_weight(p, bad), "{bad} was accepted");
        assert_eq!(sk.entity_weight(p), 1.0, "{bad} changed the weight");
    }
    assert!(
        !sk.set_entity_weight(p + 1, 2.0),
        "an entity that is not there"
    );
    assert!(sk.set_entity_weight(p, 2.5));
    assert_eq!(sk.entity_weight(p), 2.5);
}

/// A drag stops at the edge of the branch it started on instead of
/// turning the geometry inside out: the rectangle's corner is dragged
/// past zero width, the frame says `BranchFlip` and puts back the last
/// configuration on this side, and when the cursor comes back the drag
/// follows it again.
#[test]
fn a_drag_stops_at_the_edge_of_its_branch() {
    let (mut sk, origin, lines) = free_rectangle(4.0, 3.0);
    assert!(sk.solve().converged, "the fixture");
    let corner = PointRef::LineEnd(lines[1]);
    let width = |sk: &Sketch| sk.point_coords(PointRef::LineEnd(lines[0])).x;
    let drag = sk.begin_drag(&[corner]);
    // In to zero width and out the other side.
    let mut refused = 0;
    for i in 0..=40 {
        let x = 4.0 - 6.0 * i as f64 / 40.0;
        let frame = sk.drag_to(&drag, &[(x, 3.0)]);
        assert!(
            frame.residual <= 1e-9,
            "residual {:.3e} at x = {x}",
            frame.residual
        );
        if frame.status == SolveStatus::BranchFlip {
            refused += 1;
            assert!(!frame.reached, "a refused frame did not reach its cursor");
        }
        assert!(
            width(&sk) > -1e-6,
            "the rectangle turned inside out at x = {x}: width {}",
            width(&sk)
        );
    }
    assert!(refused > 0, "nothing was refused");
    // Back out: the drag follows again, and the shape is the one it was.
    let frame = sk.drag_to(&drag, &[(4.0, 3.0)]);
    assert_eq!(frame.status, SolveStatus::Converged);
    assert!(frame.reached, "the cursor came back and was reachable");
    assert!((width(&sk) - 4.0).abs() < 1e-7, "width {}", width(&sk));
    let result = sk.end_drag(drag);
    assert!(result.converged);
    assert!(
        (sk.point_coords(PointRef::Point(origin)).x).abs() < 1e-12,
        "the origin stayed put"
    );
}

/// A tangency keeps the side of its line it was made on, even when the
/// geometry could get to the other side continuously (the circle would
/// shrink through nothing and come out below).
#[test]
fn a_tangency_keeps_its_side() {
    let mut sk = Sketch::new();
    // The circle is above the rail, on the right of the way it runs.
    let rail = sk.add_line(10.0, 0.0, 0.0, 0.0);
    let circle = sk.add_circle(5.0, 2.0, 2.0);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(rail), 10.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::LineEnd(rail), 0.0, 0.0));
    sk.add_constraint(Tangent { circle, line: rail });
    assert_eq!(sk.solve().iterations, 0, "the fixture");
    let centre = sk.center(circle);
    let drag = sk.begin_drag(&[centre]);
    let mut refused = 0;
    for i in 1..=20 {
        let y = 2.0 - 4.0 * i as f64 / 20.0;
        let frame = sk.drag_to(&drag, &[(5.0, y)]);
        assert!(frame.residual <= 1e-9, "residual {:.3e}", frame.residual);
        if frame.status == SolveStatus::BranchFlip {
            refused += 1;
        }
        assert!(
            sk.point_coords(centre).y > -1e-6,
            "the circle came out below its rail at y = {y}: {:?}",
            sk.point_coords(centre)
        );
    }
    assert!(refused > 0, "the drag crossed the rail without a word");
    sk.end_drag(drag);
}

/// Rectangles joined in a row with all their sizes given: the whole can only
/// slide, and does so as far as the cursor however much there is of it.
#[test]
fn a_drawing_that_only_slides_keeps_up() {
    for n in [1, 10, 40] {
        let mut sk = Sketch::new();
        let mut corner = None;
        let mut joint: Option<PointRef> = None;
        for k in 0..n {
            let x = 4.0 * f64::from(k);
            let lines = [
                (x, 0.0, x + 4.0, 0.0),
                (x + 4.0, 0.0, x + 4.0, 3.0),
                (x + 4.0, 3.0, x, 3.0),
                (x, 3.0, x, 0.0),
            ]
            .map(|(x1, y1, x2, y2)| sk.add_line(x1, y1, x2, y2));
            for i in 0..4 {
                let next = PointRef::LineStart(lines[(i + 1) % 4]);
                sk.add_constraint(Coincident(PointRef::LineEnd(lines[i]), next));
                sk.add_constraint(if i % 2 == 0 {
                    Horizontal(lines[i])
                } else {
                    Vertical(lines[i])
                });
            }
            for (line, length) in [(lines[0], 4.0), (lines[1], 3.0)] {
                sk.add_constraint(LineLength { line, length });
            }
            if let Some(joint) = joint {
                sk.add_constraint(Coincident(joint, PointRef::LineStart(lines[0])));
            }
            joint = Some(PointRef::LineEnd(lines[0]));
            corner = Some(PointRef::LineEnd(lines[1]));
        }
        let corner = corner.expect("there is one");
        assert!(sk.solve().converged);
        assert_eq!(sk.dof(), 2);
        let at = sk.point_coords(corner);
        let drag = sk.begin_drag(&[corner]);
        for k in 1..=5 {
            let cursor = at + DVec2::new(0.1, 0.04) * f64::from(k);
            let frame = sk.drag_to(&drag, &[cursor.into()]);
            assert!(frame.reached, "{n}, frame {k}: {frame:?}");
        }
    }
}

/// A circle of radius two by each relation that has its radius added to a
/// distance or taken from one, to something that is held: the sketch, the
/// circle, where its centre is, and the motion of it that leaves the circle
/// no radius. The drawing is turned by `turn` about the origin.
fn shrinking_circles(turn: f64) -> Vec<(&'static str, Sketch, EntityId, DVec2, DVec2)> {
    let (along, up) = (DVec2::from_angle(turn), DVec2::from_angle(turn).perp());
    let case =
        |name, height: f64, way: f64, relation: &dyn Fn(&mut Sketch, EntityId) -> Constraint| {
            let mut sk = Sketch::new();
            let circle = sk.add_circle(up.x * height, up.y * height, 2.0);
            let relation = relation(&mut sk, circle);
            sk.add_constraint(relation);
            (name, sk, circle, up * height, up * way)
        };
    let line = |sk: &mut Sketch| {
        // Up is on its left.
        let (a, b) = (along * -10.0, along * 10.0);
        let line = sk.add_line(a.x, a.y, b.x, b.y);
        sk.fix_entity(line);
        line
    };
    let disc = |sk: &mut Sketch| {
        let disc = sk.add_circle(0.0, 0.0, 3.0);
        sk.fix_entity(disc);
        disc
    };
    vec![
        case("tangent to a line", -2.0, 2.0, &|sk, circle| Tangent {
            circle,
            line: line(sk),
        }),
        case("a gap from a line", 2.5, -2.0, &|sk, circle| {
            CircleLineDistance {
                circle,
                line: line(sk),
                left: true,
                distance: 0.5,
                far: false,
            }
        }),
        case("a gap from a point", 2.5, -2.0, &|sk, circle| {
            let point = sk.add_point(0.0, 0.0);
            sk.fix_entity(point);
            PointCircleDistance {
                point: PointRef::Point(point),
                circle,
                distance: 0.5,
                far: false,
            }
        }),
        case("tangent outside", 5.0, -2.0, &|sk, c2| {
            CircleCircleTangent {
                c1: disc(sk),
                c2,
                external: true,
            }
        }),
        case("tangent inside", 1.0, 2.0, &|sk, c1| CircleCircleTangent {
            c1,
            c2: disc(sk),
            external: false,
        }),
        case("a gap outside", 5.5, -2.0, &|sk, c1| CircleCircleDistance {
            c1,
            c2: disc(sk),
            external: true,
            distance: 0.5,
            far1: false,
            far2: false,
        }),
        case("a gap inside", 0.7, 2.0, &|sk, c2| CircleCircleDistance {
            c1: disc(sk),
            c2,
            external: false,
            distance: 0.3,
            far1: false,
            far2: false,
        }),
    ]
}

/// A circle shrinks as its centre comes nearer to what it touches, and the
/// equation holds on through a radius of nothing: it would come out on the
/// other side with a negative one.
#[test]
fn a_circle_is_not_dragged_inside_out() {
    for turn in [0.0, 0.4, 2.0] {
        for steps in [5, 16] {
            for (name, mut sk, circle, at, way) in shrinking_circles(turn) {
                assert_eq!(sk.solve().iterations, 0, "{name}: the fixture");
                let radius = |sk: &Sketch| sk.entity_params(circle)[2];
                let drag = sk.begin_drag(&[sk.center(circle)]);
                let mut refused = false;
                for i in 1..=steps {
                    let cursor = at + way * (1.7 * i as f64 / steps as f64);
                    let frame = sk.drag_to(&drag, &[cursor.into()]);
                    assert!(frame.residual <= 1e-9, "{name}: {:.3e}", frame.residual);
                    assert!(radius(&sk) > -1e-7, "{name}, {turn}: {}", radius(&sk));
                    refused |= frame.status == SolveStatus::BranchFlip;
                }
                assert!(refused, "{name}, {turn}: it crossed without a word");
                assert!(radius(&sk) < 0.1, "{name}, {turn}: {}", radius(&sk));
                // Two frames' walk at most, as small as it is.
                sk.drag_to(&drag, &[at.into()]);
                let frame = sk.drag_to(&drag, &[at.into()]);
                assert!(frame.reached, "{name}, {turn}: it did not come back");
                assert!((radius(&sk) - 2.0).abs() < 1e-6, "{name}, {turn}");
            }
        }
    }
}

/// Up to a radius of nothing is as far as it goes, and it goes that far: a
/// circle that is a point is not on the wrong side by a rounding.
#[test]
fn a_circle_is_dragged_to_a_point() {
    for k in 0..40 {
        let turn = 0.17 * k as f64;
        for (name, mut sk, circle, at, way) in shrinking_circles(turn) {
            let drag = sk.begin_drag(&[sk.center(circle)]);
            for i in 1..=8 {
                let cursor = at + way * (i as f64 / 8.0);
                let frame = sk.drag_to(&drag, &[cursor.into()]);
                assert_eq!(frame.status, SolveStatus::Converged, "{name}, {turn}, {i}");
                assert!(frame.reached, "{name}, {turn}, {i}");
            }
            assert!(sk.entity_params(circle)[2].abs() < 1e-8, "{name}, {turn}");
        }
    }
}

// ── Out of reach (P5.5) ──────────────────────────────────────────────────

/// A two-link arm from a fixed shoulder at the origin, `a` then `b` long,
/// authored bent: two degrees of freedom, so its tip reaches the annulus
/// between `|a − b|` and `a + b`. The outer edge is the arm straight, which
/// is a fold of what the tip can do: the elbow can come off it on either
/// side, and nothing in the two lengths says which. Returns the sketch and
/// its shoulder, elbow and tip.
fn arm(a: f64, b: f64) -> (Sketch, [EntityId; 3]) {
    let mut sk = Sketch::new();
    let bend = 1.0_f64;
    let shoulder = sk.add_point(0.0, 0.0);
    let elbow = sk.add_point(a * bend.cos(), a * bend.sin());
    let tip = sk.add_point(a * bend.cos() + b, a * bend.sin());
    sk.add_constraint(Constraint::fix_point(PointRef::Point(shoulder), 0.0, 0.0));
    for (p, q, length) in [(shoulder, elbow, a), (elbow, tip, b)] {
        sk.add_constraint(Constraint::point_distance(
            PointRef::Point(p),
            PointRef::Point(q),
            length,
        ));
    }
    assert!(sk.solve().converged, "the arm fixture");
    (sk, [shoulder, elbow, tip])
}

/// The two watched triples of the four-bar of [`four_bar`].
fn four_bar_triples(p: &[EntityId; 4]) -> Vec<(PointRef, PointRef, PointRef)> {
    vec![
        (
            PointRef::Point(p[0]),
            PointRef::Point(p[1]),
            PointRef::Point(p[2]),
        ),
        (
            PointRef::Point(p[1]),
            PointRef::Point(p[2]),
            PointRef::Point(p[3]),
        ),
    ]
}

/// How near the coupler point of `four_bar(10, 4, 7, 5)` can come to
/// `(x, y)`: it travels the circle of radius 5 about the rocker pivot
/// `(10, 0)`, as far round as crank and coupler reach (`|C| ≤ 11`, which is
/// `cos φ ≤ −0.04` about the pivot; the inner limit `|C| ≥ 3` is never
/// met on that circle).
fn nearest_on_coupler_arc(x: f64, y: f64) -> f64 {
    let edge = (-0.04_f64).acos();
    let phi = y.atan2(x - 10.0).rem_euclid(std::f64::consts::TAU);
    if (edge..=std::f64::consts::TAU - edge).contains(&phi) {
        ((x - 10.0).hypot(y) - 5.0).abs()
    } else {
        [edge, -edge]
            .iter()
            .map(|a| (10.0 + 5.0 * a.cos() - x).hypot(5.0 * a.sin() - y))
            .fold(f64::INFINITY, f64::min)
    }
}

/// A linkage pulled out of its reach in one frame keeps its elbow: the
/// four-bar's coupler point jumps from the authored configuration to each
/// of five cursors far outside. Before P5.5 four of the five came out on
/// the far side of the dead point, the crank–coupler elbow turned over;
/// now none does, the constraints hold, and the point ends within a
/// hundredth of the nearest point it can reach.
#[test]
fn a_linkage_pulled_out_of_reach_keeps_its_elbow() {
    let (mut sk, p) = four_bar(10.0, 4.0, 7.0, 5.0);
    assert!(sk.solve().converged, "four-bar fixture");
    let handle = PointRef::Point(p[2]);
    let triples = four_bar_triples(&p);
    let side = chirality(&sk, &triples);
    let c = sk.point_coords(handle);
    for (dx, dy) in [
        (14.0, 6.0),
        (6.0, 14.0),
        (-14.0, 6.0),
        (2.0, 20.0),
        (20.0, -3.0),
    ] {
        let cursor = (c.x + dx, c.y + dy);
        let mut pulled = sk.clone();
        let drag = pulled.begin_drag(&[handle]);
        let frame = pulled.drag_to(&drag, &[cursor]);
        assert!(!frame.reached, "{cursor:?} is out of reach");
        assert!(
            frame.status <= SolveStatus::ConvergedToPrecision,
            "{cursor:?}: {:?}",
            frame.status
        );
        assert!(
            frame.residual <= 1e-9,
            "{cursor:?}: residual {:.3e}",
            frame.residual
        );
        let best = nearest_on_coupler_arc(cursor.0, cursor.1);
        assert!(
            frame.tracking_error - best <= 1e-2,
            "{cursor:?}: stopped {:.4} away where {best:.4} can be reached",
            frame.tracking_error
        );
        assert!(pulled.end_drag(drag).converged);
        assert_eq!(
            chirality(&pulled, &triples),
            side,
            "{cursor:?}: the elbow turned over"
        );
    }
}

/// Pulled out of reach a frame at a time, the four-bar's coupler point is
/// taken as far as it can go: every frame ends within a thousandth of the
/// nearest point of its arc. Before P5.5 the walk stopped gaining well
/// short of the dead point — 2e-2 to 6e-2 short, for six frames running —
/// and then crossed it.
#[test]
fn an_unreachable_cursor_is_followed_to_the_edge() {
    let cases = drag_cases();
    let case = cases
        .iter()
        .find(|c| c.id == "four-bar-unreachable")
        .expect("the unreachable four-bar");
    let mut sk = case.sketch.clone();
    let drag = sk.begin_drag(&[case.handle]);
    for &(x, y) in &case.path {
        let frame = sk.drag_to(&drag, &[(x, y)]);
        let best = nearest_on_coupler_arc(x, y);
        assert!(
            frame.tracking_error - best <= 1e-3,
            "cursor ({x:.3}, {y:.3}): {:.4} away where {best:.4} can be reached",
            frame.tracking_error
        );
    }
    sk.end_drag(drag);
}

/// Pulled out past full stretch and back, an arm bends back the way it
/// came. The tip is pulled along a line out to well beyond its reach and
/// back: outside, the arm stops just short of straight; inside again,
/// every cursor it can reach is reached, the elbow is on the side it
/// started and the arm is where it began. Before P5.5 the arm stayed
/// straight on the way back, 1.24 from a cursor it could reach.
///
/// One frame may arrive late: the first one back inside starts at the
/// edge, where the elbow has almost no first-order say in the tip's
/// radius, and its eight substeps leave it 2.7e-8 short (the tolerance is
/// 1.1e-8); the next frame arrives.
#[test]
fn an_arm_pulled_straight_bends_back_the_way_it_came() {
    let (mut sk, q) = arm(4.0, 7.0);
    let tip = PointRef::Point(q[2]);
    let triple = [(
        PointRef::Point(q[0]),
        PointRef::Point(q[1]),
        PointRef::Point(q[2]),
    )];
    let side = chirality(&sk, &triple);
    let start = sk.params_snapshot();
    let from = sk.point_coords(tip);
    let out = from.normalize() * 16.0;
    let drag = sk.begin_drag(&[tip]);
    let mut late = 0;
    for &(x, y) in &sweep_path((from.x, from.y), (out.x, out.y), 48) {
        let frame = sk.drag_to(&drag, &[(x, y)]);
        assert!(frame.residual <= 1e-9, "residual {:.3e}", frame.residual);
        let r = x.hypot(y);
        if r < 11.0 - 1e-2 {
            assert!(
                frame.tracking_error <= 1e-6,
                "cursor at radius {r:.3} is in reach, the tip is {:.3e} from it",
                frame.tracking_error
            );
            if !frame.reached {
                late += 1;
            }
        } else {
            assert!(
                frame.tracking_error - (r - 11.0).max(0.0) <= 1e-3,
                "cursor at radius {r:.3}: the tip is {:.4} from it",
                frame.tracking_error
            );
        }
        assert_eq!(
            chirality(&sk, &triple),
            side,
            "the elbow turned over at r = {r:.3}"
        );
    }
    assert!(late <= 1, "{late} frames in reach did not arrive");
    assert!(sk.end_drag(drag).converged);
    let drift = start
        .iter()
        .zip(sk.params_snapshot().iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        drift <= 1e-7,
        "the arm came back {drift:.3e} from where it began"
    );
}

/// An arm dragged round outside its reach slides round the edge of it: the
/// cursor goes once round a circle three beyond the tip's reach, and the
/// arm follows it nearly straight, without folding over. Of the motions
/// that carry the tip along the edge, the cheapest bends the elbow toward
/// straight and through it; the drag turns the arm instead. Before P5.5
/// the elbow turned over five times in the turn.
#[test]
fn an_arm_slides_round_the_edge_of_its_reach() {
    let (mut sk, q) = arm(4.0, 7.0);
    let tip = PointRef::Point(q[2]);
    let triple = [(
        PointRef::Point(q[0]),
        PointRef::Point(q[1]),
        PointRef::Point(q[2]),
    )];
    let side = chirality(&sk, &triple);
    let from = sk.point_coords(tip);
    let heading = from.y.atan2(from.x);
    let drag = sk.begin_drag(&[tip]);
    for i in 0..=64 {
        let t = heading + i as f64 / 64.0 * std::f64::consts::TAU;
        let cursor = (14.0 * t.cos(), 14.0 * t.sin());
        let frame = sk.drag_to(&drag, &[cursor]);
        assert!(frame.residual <= 1e-9, "residual {:.3e}", frame.residual);
        assert!(!frame.reached, "a cursor three beyond reach");
        // The first frame pulls the bent arm straight; from there on the
        // tip keeps up with the cursor.
        if i > 0 {
            assert!(
                frame.tracking_error - 3.0 <= 1e-2,
                "frame {i}: the tip is {:.4} from a cursor 3 beyond its reach",
                frame.tracking_error
            );
        }
        assert_eq!(
            chirality(&sk, &triple),
            side,
            "the elbow turned over at frame {i}"
        );
    }
    sk.end_drag(drag);
}

/// A chain of tangent circles pulled straight and let back comes back to
/// the cursor: pulled out along a line to beyond its length and back,
/// every cursor within reach is reached. Before P5.5 the chain stayed
/// straight on the way back, 1.31 from a cursor it could reach.
#[test]
fn a_chain_pulled_straight_comes_back() {
    let (mut sk, ids) = circle_chain(5, 1.0);
    assert!(sk.solve().converged, "circle-chain fixture");
    let last = PointRef::Center(*ids.last().expect("a chain of five"));
    let from = sk.point_coords(last);
    let out = from.normalize() * 14.0;
    // Four links of two radii from a pinned first centre.
    let reach = 8.0;
    let drag = sk.begin_drag(&[last]);
    for &(x, y) in &sweep_path((from.x, from.y), (out.x, out.y), 48) {
        let frame = sk.drag_to(&drag, &[(x, y)]);
        assert!(frame.residual <= 1e-9, "residual {:.3e}", frame.residual);
        let r = x.hypot(y);
        if r < reach - 1e-2 {
            assert!(
                frame.reached,
                "cursor at radius {r:.3} is in reach, the centre is {:.3e} from it",
                frame.tracking_error
            );
        } else {
            assert!(
                frame.tracking_error - (r - reach).max(0.0) <= 1e-2,
                "cursor at radius {r:.3}: the centre is {:.4} from it",
                frame.tracking_error
            );
        }
    }
    assert!(sk.end_drag(drag).converged);
}

/// What one frame learnt about the sketch is not carried into the next
/// once the host has changed the sketch under the drag: after the geometry
/// is moved, an entity is reweighted or a coordinate is held between two
/// frames, the next frame is exactly the frame a drag begun afresh there
/// would make — the same parameters to the bit.
///
/// The rigid triangle of `a_heavier_entity_gives_less` is the fixture: a
/// frame's motion there depends on where the triangle is and on the
/// weights, so a frame that started from the handle map the previous one
/// left would land elsewhere.
#[test]
fn a_frame_after_the_host_changed_the_sketch_starts_afresh() {
    let triangle = || {
        let mut sk = Sketch::new();
        let a = sk.add_point(0.0, 0.0);
        let b = sk.add_point(3.8, 0.0);
        let apex = sk.add_point(1.9, 0.6245);
        for (p, q, d) in [(a, apex, 2.0), (apex, b, 2.0), (a, b, 3.8)] {
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(p),
                PointRef::Point(q),
                d,
            ));
        }
        assert!(sk.solve().converged, "the triangle fixture");
        (sk, a, apex)
    };
    type Change = fn(&mut Sketch, EntityId);
    let changes: [(&str, Change); 3] = [
        // Turned about the origin: a translation would not do, since the
        // map of a figure held only by distances does not change with it.
        ("turned", |sk, _| {
            let (c, s) = (0.7_f64.cos(), 0.7_f64.sin());
            let params: Vec<f64> = sk
                .params_snapshot()
                .chunks(2)
                .flat_map(|xy| [c * xy[0] - s * xy[1], s * xy[0] + c * xy[1]])
                .collect();
            sk.set_params(params);
        }),
        ("reweighted", |sk, a| {
            assert!(sk.set_entity_weight(a, 4.0));
        }),
        ("held", |sk, a| {
            let (x, _) = sk.point(a).param_indices(&sk.entities);
            sk.fix_param(x);
        }),
    ];
    for (what, change) in changes {
        let (mut sk, a, apex) = triangle();
        let handle = sk.point(apex);
        let at = sk.point_coords(handle);
        let drag = sk.begin_drag(&[handle]);
        assert!(sk.drag_to(&drag, &[(at.x + 0.3, at.y + 0.5)]).reached);
        change(&mut sk, a);
        let mut fresh = sk.clone();
        let cursor = [(at.x - 0.4, at.y + 0.9)];
        let going_on = sk.drag_to(&drag, &cursor);
        let begun = fresh.begin_drag(&[handle]);
        let anew = fresh.drag_to(&begun, &cursor);
        assert_eq!(going_on, anew, "{what}: the frames differ");
        assert_eq!(
            sk.params_snapshot(),
            fresh.params_snapshot(),
            "{what}: the frame after the change is not a fresh one"
        );
        sk.end_drag(drag);
    }
}

/// A frame given a budget of Newton iterations stops when it has spent it,
/// on a solution of the constraints and short of its cursor; the frames
/// that follow catch up. A grid of points held by the distances along its
/// edges, its middle point dragged, needs several steps a frame.
#[test]
fn a_frame_on_a_budget_stops_on_a_solution_and_catches_up() {
    let n = 7usize;
    let mut spent = Vec::new();
    for budget in [None, Some(2usize)] {
        let mut sk = Sketch::new();
        let ids: Vec<usize> = (0..n * n)
            .map(|k| sk.add_point((k % n) as f64, (k / n) as f64))
            .collect();
        for r in 0..n {
            for c in 0..n {
                let here = ids[r * n + c];
                if c + 1 < n {
                    sk.add_constraint(Constraint::point_distance(here, ids[r * n + c + 1], 1.0));
                }
                if r + 1 < n {
                    sk.add_constraint(Constraint::point_distance(here, ids[(r + 1) * n + c], 1.0));
                }
            }
        }
        sk.add_constraint(Constraint::fix_point(ids[0], 0.0, 0.0));
        sk.add_constraint(Constraint::distance_x(ids[1], ids[0], 1.0));
        sk.add_constraint(Constraint::distance_y(ids[n], ids[0], 1.0));
        assert!(sk.solve().converged);
        let middle = PointRef::Point(ids[n * (n / 2) + n / 2]);
        let start = sk.point_coords(middle);
        let mut drag = sk.begin_drag(&[middle]);
        if let Some(most) = budget {
            drag = drag.within(most);
        }
        let mut iterations = 0;
        let to = |k: u32| (start.x + 0.08 * k as f64, start.y + 0.05 * k as f64);
        for k in 1..=10 {
            let frame = sk.drag_to(&drag, &[to(k)]);
            assert!(frame.residual < 1e-9, "{budget:?}: {frame:?}");
            iterations += frame.iterations;
        }
        // The cursor stops: the frames close in on it, each a step (or more).
        let mut lag = f64::INFINITY;
        for _ in 0..40 {
            let now = sk.drag_to(&drag, &[to(10)]).tracking_error;
            assert!(now <= lag, "{budget:?}: fell back from {lag} to {now}");
            lag = now;
            if lag < 1e-6 {
                break;
            }
        }
        assert!(lag < 1e-6, "{budget:?}: still {lag} behind");
        assert!(sk.end_drag(drag).converged);
        spent.push(iterations);
    }
    assert!(spent[1] < spent[0], "{spent:?}");
}
