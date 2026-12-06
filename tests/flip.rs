//! Putting a constraint on its other branch on request (P9.2):
//! `Sketch::flip`.
//!
//! A solve keeps the branch the geometry is drawn on, and says so when it
//! comes out on another (`tests/branch.rs`). A flip is the host asking for
//! the other one: a tangency on the other side of its line, a horizontal
//! line pointing the other way, an angle's line run against it. Every other
//! constraint keeps its branch, and a second flip undoes the first. The 2D
//! corpus flips every constraint that has a side
//! (`every_flip_is_undone_by_another` in `tests/corpus.rs`); these are the
//! kinds one by one, what cannot be flipped, and a flip that has to fail.

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, PointRef};
use gcs::{Sketch, SolveStatus};
use glam::DVec2;

const EXACT: f64 = 1e-9;

fn near(a: DVec2, b: DVec2, what: &str) {
    assert!((a - b).length() <= EXACT, "{what}: {a} against {b}");
}

/// Flips constraint `c`, which gets there (`Converged`: a `BranchFlip`, which
/// is converged too, says another constraint turned over).
fn flipped(sk: &mut Sketch, c: usize) {
    let r = sk.flip(c).expect("a side to flip");
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
}

/// Flips constraint `c` of the solved `sk`: it arrives, the geometry moves,
/// a solve after it stays, and a second flip brings the sketch back.
fn flips_and_back(sk: &mut Sketch, c: usize) {
    assert!(sk.solve().converged);
    let start = sk.params_snapshot();
    let r = sk.flip(c).expect("a side to flip");
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
    let flipped = sk.params_snapshot();
    assert_ne!(flipped, start);
    let again = sk.solve();
    assert_eq!(again.status, SolveStatus::Converged);
    assert_eq!(sk.params_snapshot(), flipped, "a solve after a flip stays");
    let back = sk.flip(c).expect("a side to flip back");
    assert_eq!(back.status, SolveStatus::Converged, "{back:?}");
    let off = (sk.params_snapshot().iter().zip(&start))
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    assert!(off <= EXACT, "flipped back {off:e} off");
}

/// A line of length 4 from a held point, horizontal.
fn horizontal() -> (Sketch, EntityId) {
    let mut sk = Sketch::new();
    let line = sk.add_line(1.0, 2.0, 5.0, 2.0);
    sk.add_constraint(gcs::Constraint::fix_point(
        PointRef::LineStart(line),
        1.0,
        2.0,
    ));
    sk.add_constraint(LineLength { line, length: 4.0 });
    sk.add_constraint(Horizontal(line));
    (sk, line)
}

#[test]
fn a_horizontal_line_points_the_other_way() {
    let (mut sk, line) = horizontal();
    assert!(sk.solve().converged);
    flipped(&mut sk, 2);
    near(
        sk.point_coords(PointRef::LineEnd(line)),
        DVec2::new(-3.0, 2.0),
        "end",
    );
    let (mut sk, _) = horizontal();
    flips_and_back(&mut sk, 2);
}

#[test]
fn a_vertical_line_points_the_other_way() {
    let mut sk = Sketch::new();
    let line = sk.add_line(1.0, 2.0, 1.0, 5.0);
    sk.add_constraint(gcs::Constraint::fix_point(
        PointRef::LineStart(line),
        1.0,
        2.0,
    ));
    sk.add_constraint(LineLength { line, length: 3.0 });
    sk.add_constraint(Vertical(line));
    assert!(sk.solve().converged);
    flipped(&mut sk, 2);
    near(
        sk.point_coords(PointRef::LineEnd(line)),
        DVec2::new(1.0, -1.0),
        "end",
    );
    flips_and_back(&mut sk, 2);
}

/// A circle of radius 1 over a held line along +x, its centre at x = 2.
fn tangency(radius_held: bool) -> (Sketch, EntityId) {
    let mut sk = Sketch::new();
    let line = sk.add_line(-5.0, 0.0, 5.0, 0.0);
    sk.fix_entity(line);
    let circle = sk.add_circle(2.0, 1.0, 1.0);
    sk.add_constraint(Tangent { circle, line });
    let o = sk.add_point(0.0, 0.0);
    sk.fix_entity(o);
    sk.add_constraint(DistanceX {
        p1: PointRef::Center(circle),
        p2: PointRef::Point(o),
        distance: 2.0,
    });
    if radius_held {
        sk.add_constraint(Radius {
            circle,
            radius: 1.0,
        });
    }
    (sk, circle)
}

#[test]
fn a_tangent_circle_goes_to_the_other_side_of_its_line() {
    let (mut sk, circle) = tangency(true);
    assert!(sk.solve().converged);
    flipped(&mut sk, 0);
    near(
        sk.point_coords(PointRef::Center(circle)),
        DVec2::new(2.0, -1.0),
        "centre",
    );
    flips_and_back(&mut sk, 0);
    // A free radius stays what it was: the circle is not shrunk through
    // the line and out the other side.
    let (mut sk, circle) = tangency(false);
    assert!(sk.solve().converged);
    flipped(&mut sk, 0);
    near(
        sk.point_coords(PointRef::Center(circle)),
        DVec2::new(2.0, -1.0),
        "centre",
    );
    assert!((sk.entity_params(circle)[2] - 1.0).abs() <= EXACT);
}

/// Two lines from a held point at `angle` (or held parallel or square),
/// the first held along +x and both of length 3.
fn pair(relation: gcs::Constraint) -> Sketch {
    let mut sk = Sketch::new();
    let a = sk.add_line(0.0, 0.0, 3.0, 0.0);
    sk.fix_entity(a);
    let b = sk.add_line(0.0, 0.0, 2.0, 2.0);
    sk.add_constraint(gcs::Constraint::fix_point(PointRef::LineStart(b), 0.0, 0.0));
    sk.add_constraint(LineLength {
        line: b,
        length: 3.0,
    });
    let _ = (a, b);
    sk.add_constraint(relation);
    sk
}

#[test]
fn an_angle_s_line_runs_against_it() {
    let mut sk = pair(Angle {
        l1: 0,
        l2: 1,
        angle_rad: 0.7,
    });
    assert!(sk.solve().converged);
    flipped(&mut sk, 2);
    let end = DVec2::from_angle(0.7 + std::f64::consts::PI) * 3.0;
    near(sk.point_coords(PointRef::LineEnd(1)), end, "end");
    // The value is the host's still: the geometry is at it plus a half turn.
    assert_eq!(sk.constraints()[2].value(), Some(0.7));
    flips_and_back(&mut sk, 2);
}

#[test]
fn a_parallel_and_a_perpendicular_turn_round() {
    let mut sk = pair(Parallel(0, 1));
    assert!(sk.solve().converged);
    flipped(&mut sk, 2);
    near(
        sk.point_coords(PointRef::LineEnd(1)),
        DVec2::new(-3.0, 0.0),
        "end",
    );
    flips_and_back(&mut sk, 2);
    let mut sk = pair(Perpendicular(0, 1));
    assert!(sk.solve().converged);
    near(
        sk.point_coords(PointRef::LineEnd(1)),
        DVec2::new(0.0, 3.0),
        "end",
    );
    flipped(&mut sk, 2);
    near(
        sk.point_coords(PointRef::LineEnd(1)),
        DVec2::new(0.0, -3.0),
        "end",
    );
    flips_and_back(&mut sk, 2);
}

#[test]
fn a_symmetric_pair_changes_sides() {
    let mut sk = Sketch::new();
    let mirror = sk.add_line(0.0, -5.0, 0.0, 5.0);
    sk.fix_entity(mirror);
    let p = sk.add_point(-2.0, 1.0);
    let q = sk.add_point(2.0, 1.0);
    sk.add_constraint(Symmetric {
        p1: PointRef::Point(p),
        p2: PointRef::Point(q),
        line: mirror,
    });
    let o = sk.add_point(0.0, 0.0);
    sk.fix_entity(o);
    sk.add_constraint(gcs::Constraint::point_distance(p, o, 5f64.sqrt()));
    sk.add_constraint(DistanceY {
        p1: PointRef::Point(p),
        p2: PointRef::Point(o),
        distance: 1.0,
    });
    assert!(sk.solve().converged);
    flipped(&mut sk, 0);
    near(
        sk.point_coords(PointRef::Point(p)),
        DVec2::new(2.0, 1.0),
        "p",
    );
    near(
        sk.point_coords(PointRef::Point(q)),
        DVec2::new(-2.0, 1.0),
        "q",
    );
    flips_and_back(&mut sk, 0);
}

/// A rectangle 4 by 3 from a held corner at the origin, its sides running
/// round anticlockwise; returns the sketch, its sides, and the constraints
/// that hold the bottom and the top horizontal.
fn rectangle() -> (Sketch, Vec<EntityId>, usize, usize) {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)];
    let sides: Vec<EntityId> = (0..4)
        .map(|k| {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            sk.add_line(a.0, a.1, b.0, b.1)
        })
        .collect();
    for k in 0..4 {
        sk.add_constraint(Coincident(
            PointRef::LineEnd(sides[k]),
            PointRef::LineStart(sides[(k + 1) % 4]),
        ));
    }
    let top = sk.add_constraint(Horizontal(sides[2]));
    let bottom = sk.add_constraint(Horizontal(sides[0]));
    sk.add_constraint(Vertical(sides[1]));
    sk.add_constraint(Vertical(sides[3]));
    let corner = PointRef::LineStart(sides[0]);
    sk.add_constraint(gcs::Constraint::fix_point(corner, 0.0, 0.0));
    sk.add_constraint(LineLength {
        line: sides[0],
        length: 4.0,
    });
    sk.add_constraint(LineLength {
        line: sides[1],
        length: 3.0,
    });
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    (sk, sides, bottom, top)
}

/// One horizontal side of a rectangle cannot point the other way without the
/// other turning over too: the flip fails, says so, and leaves the sketch as
/// it was.
#[test]
fn a_flip_that_would_turn_another_over_fails_and_moves_nothing() {
    let (mut sk, _, _, top) = rectangle();
    let before = sk.params_snapshot();
    let r = sk.flip(top).expect("a horizontal has a side");
    assert!(!r.converged || r.status == SolveStatus::BranchFlip, "{r:?}");
    assert_eq!(sk.params_snapshot(), before);
}

/// The two together can: the rectangle turned through zero width to the
/// other side of its held corner. And back.
#[test]
fn what_cannot_flip_alone_flips_together() {
    let (mut sk, sides, bottom, top) = rectangle();
    let before = sk.params_snapshot();
    let r = sk.flip_all(&[top, bottom]).expect("both have a side");
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
    near(
        sk.point_coords(PointRef::LineEnd(sides[0])),
        DVec2::new(-4.0, 0.0),
        "corner",
    );
    near(
        sk.point_coords(PointRef::LineEnd(sides[1])),
        DVec2::new(-4.0, 3.0),
        "corner",
    );
    let back = sk.flip_all(&[bottom, top]).expect("both have a side");
    assert_eq!(back.status, SolveStatus::Converged, "{back:?}");
    let off = (sk.params_snapshot().iter().zip(&before))
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    assert!(off <= EXACT, "back {off:e} off");
    // Nothing to flip, nothing done; a constraint named twice, or one with
    // no side, is no flip.
    let none = sk.flip_all(&[]).expect("nothing to flip");
    assert_eq!((none.status, none.iterations), (SolveStatus::Converged, 0));
    assert!(sk.flip_all(&[top, top]).is_none());
    assert!(sk.flip_all(&[top, 0]).is_none());
}

/// The sides a sketch is meant to have, kept and put back: geometry moved by
/// hand to the mirror image solves where it is (every constraint holds
/// there), and putting the sides back mirrors it again.
#[test]
fn a_sketch_is_put_back_to_the_sides_it_was_meant_to_have() {
    let (mut sk, sides, _, _) = rectangle();
    let meant = sk.sides();
    let drawn = sk.params_snapshot();
    // The same rectangle on the other side of its held corner.
    let mut mirrored = drawn.clone();
    for (k, p) in mirrored.iter_mut().enumerate() {
        if k % 2 == 0 {
            *p = -*p;
        }
    }
    sk.set_params(mirrored);
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    assert_ne!(sk.sides(), meant);
    let r = sk.restore_sides(&meant).expect("something to put back");
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
    assert_eq!(sk.sides(), meant);
    near(
        sk.point_coords(PointRef::LineEnd(sides[0])),
        DVec2::new(4.0, 0.0),
        "corner",
    );
    // Nothing is left to put back.
    assert!(sk.restore_sides(&meant).is_none());
}

/// The sides are kept with the document.
#[cfg(feature = "serde")]
#[test]
fn sides_go_to_a_file_and_back() {
    let (sk, _, _, _) = rectangle();
    let sides = sk.sides();
    let text = serde_json::to_string(&sides).expect("written");
    let read: gcs::Sides = serde_json::from_str(&text).expect("read back");
    assert_eq!(read, sides);
}

#[test]
fn what_has_no_side_is_not_flipped() {
    let (mut sk, line) = horizontal();
    assert!(sk.solve().converged);
    // A fixed point, a length.
    assert!(sk.flip(0).is_none());
    assert!(sk.flip(1).is_none());
    // A limit keeps a range: it has no other side.
    let mut limited = sk.clone();
    let angle = limited.add_constraint(LineAngle {
        line,
        angle_rad: 0.0,
    });
    assert!(limited.set_constraint_limits(angle, Some((-0.5, 0.5))));
    assert!(limited.flip(angle).is_none());
    // A suppressed constraint takes no part.
    sk.set_constraint_enabled(2, false);
    assert!(sk.flip(2).is_none());
    let _ = line;
}

/// A half turn one way round passes over something the sketch may not, the
/// other does not: a line turning about its held start must keep its end
/// three away from a point straight above the start, which turning
/// anticlockwise takes it right over. The flip goes clockwise.
#[test]
fn a_half_turn_blocked_one_way_goes_the_other() {
    let (mut sk, line) = horizontal();
    let above = sk.add_point(1.0, 6.0);
    sk.fix_entity(above);
    let keep = sk.add_constraint(gcs::Constraint::point_distance(
        above,
        PointRef::LineEnd(line),
        32f64.sqrt(),
    ));
    assert!(sk.set_constraint_limits(keep, Some((3.0, f64::INFINITY))));
    assert!(sk.solve().converged);
    flipped(&mut sk, 2);
    near(
        sk.point_coords(PointRef::LineEnd(line)),
        DVec2::new(-3.0, 2.0),
        "end",
    );
}

/// A four-bar: ground from (0, 0) to (4, 0), a crank of 1 at the angle
/// `crank`, a coupler of 3.2 and a rocker of 2.2; returns the sketch and
/// the crank's end, where the coupler meets the rocker, and the rocker's
/// pivot.
fn four_bar(crank: f64) -> (Sketch, [PointRef; 3]) {
    let mut sk = Sketch::new();
    let arm = sk.add_line(0.0, 0.0, 1.0, 0.0);
    let pivot = sk.add_point(4.0, 0.0);
    sk.fix_entity(pivot);
    sk.add_constraint(gcs::Constraint::fix_point(
        PointRef::LineStart(arm),
        0.0,
        0.0,
    ));
    sk.add_constraint(LineLength {
        line: arm,
        length: 1.0,
    });
    sk.add_constraint(LineAngle {
        line: arm,
        angle_rad: crank,
    });
    let joint = sk.add_point(2.5, 2.0);
    let end = PointRef::LineEnd(arm);
    sk.add_constraint(gcs::Constraint::point_distance(end, joint, 3.2));
    sk.add_constraint(gcs::Constraint::point_distance(pivot, joint, 2.2));
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    (sk, [end, PointRef::Point(joint), PointRef::Point(pivot)])
}

/// The way a linkage is put together has no constraint of its own to flip:
/// the joint of coupler and rocker goes to its mirror image across the line
/// from the crank's end to the rocker's pivot, and back.
#[test]
fn a_four_bar_is_put_together_the_other_way() {
    for crank in [0.3, 1.5, 2.8, 4.0] {
        let (mut sk, [end, joint, pivot]) = four_bar(crank);
        let start = sk.params_snapshot();
        let (b, c, d) = (
            sk.point_coords(end),
            sk.point_coords(joint),
            sk.point_coords(pivot),
        );
        let r = sk.flip_turn(end, pivot, joint).expect("not in a line");
        assert_eq!(r.status, SolveStatus::Converged, "{crank}: {r:?}");
        // The mirror image of the joint across the line from b to d.
        let u = (d - b).normalize();
        let mirrored = b + u * 2.0 * u.dot(c - b) - (c - b);
        near(sk.point_coords(joint), mirrored, "joint");
        near(sk.point_coords(end), b, "crank");
        let again = sk.solve();
        assert_eq!(again.status, SolveStatus::Converged);
        let back = sk.flip_turn(end, pivot, joint).expect("not in a line");
        assert_eq!(back.status, SolveStatus::Converged);
        let off = (sk.params_snapshot().iter().zip(&start))
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        assert!(off <= EXACT, "{crank}: back {off:e} off");
    }
}

/// Three points in a line run neither way round; a point held where it is
/// cannot go to the other side, and nothing moves.
#[test]
fn a_turn_that_has_no_other_way_is_not_flipped() {
    let mut sk = Sketch::new();
    let (a, b, c) = (
        sk.add_point(0.0, 0.0),
        sk.add_point(2.0, 0.0),
        sk.add_point(5.0, 0.0),
    );
    let (a, b, c) = (PointRef::Point(a), PointRef::Point(b), PointRef::Point(c));
    assert!(sk.flip_turn(a, b, c).is_none());
    let (mut sk, [end, joint, pivot]) = four_bar(0.3);
    sk.add_constraint(gcs::Constraint::fix_point(
        joint,
        sk.point_coords(joint).x,
        sk.point_coords(joint).y,
    ));
    assert!(sk.solve().converged);
    let before = sk.params_snapshot();
    let r = sk.flip_turn(end, pivot, joint).expect("not in a line");
    assert_ne!(r.status, SolveStatus::Converged, "{r:?}");
    assert_eq!(sk.params_snapshot(), before);
}

/// A point on a held circle (centre at the origin, radius 5) and a held line
/// y = 3, drawn at `at`: it crosses them at (-4, 3) and (4, 3).
fn crossing(at: DVec2) -> (Sketch, PointRef) {
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 5.0);
    sk.fix_entity(circle);
    let line = sk.add_line(-10.0, 3.0, 10.0, 3.0);
    sk.fix_entity(line);
    let p = PointRef::Point(sk.add_point(at.x, at.y));
    sk.add_constraint(PointOnCircle { point: p, circle });
    sk.add_constraint(PointOnLine { point: p, line });
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    (sk, p)
}

/// Where the sketch has several solutions, a help point picks one: the
/// other crossing of a line and a circle, the other tangent from a point.
#[test]
fn a_help_point_picks_the_solution_near_it() {
    let (mut sk, p) = crossing(DVec2::new(3.0, 1.0));
    near(
        sk.point_coords(p),
        DVec2::new(4.0, 3.0),
        "drawn near the right",
    );
    let r = sk
        .solve_near(p, DVec2::new(-2.0, 0.0))
        .expect("a stored point");
    assert_eq!(r.status, SolveStatus::Converged);
    near(
        sk.point_coords(p),
        DVec2::new(-4.0, 3.0),
        "asked near the left",
    );

    // A line from (0, 10) tangent to the circle, as long as the tangent: its
    // end at either touching point (or as far up the other way).
    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, 5.0);
    sk.fix_entity(circle);
    let line = sk.add_line(0.0, 10.0, -3.0, 4.0);
    sk.add_constraint(gcs::Constraint::fix_point(
        PointRef::LineStart(line),
        0.0,
        10.0,
    ));
    sk.add_constraint(Tangent { circle, line });
    sk.add_constraint(LineLength {
        line,
        length: 75f64.sqrt(),
    });
    assert!(sk.solve().converged);
    let touch = DVec2::new(75f64.sqrt() / 2.0, 2.5);
    near(
        sk.point_coords(PointRef::LineEnd(line)),
        DVec2::new(-touch.x, touch.y),
        "left",
    );
    let end = PointRef::LineEnd(line);
    let r = sk
        .solve_near(end, DVec2::new(3.0, 4.0))
        .expect("a stored point");
    assert!(r.converged, "{r:?}");
    near(sk.point_coords(end), touch, "right");
}

/// A point worked out from its curve, or held, has no help point; a help
/// point the sketch does not solve from leaves it as it was.
#[test]
fn a_help_point_is_only_where_a_solve_can_go_from() {
    let (mut sk, p) = crossing(DVec2::new(3.0, 1.0));
    let arc = sk.add_arc(0.0, 0.0, 1.0, 0.0, 1.5);
    assert!(sk.solve_near(PointRef::ArcEnd(arc), DVec2::ZERO).is_none());
    let held = sk.add_point(1.0, 1.0);
    sk.fix_entity(held);
    assert!(sk.solve_near(PointRef::Point(held), DVec2::ZERO).is_none());
    // Exactly as far from both crossings: the solve stalls there.
    let before = sk.params_snapshot();
    let r = sk
        .solve_near(p, DVec2::new(0.0, -6.0))
        .expect("a stored point");
    assert!(!r.converged, "{r:?}");
    assert_eq!(sk.params_snapshot(), before);
}

mod space {
    use gcs::space3d::entity::SpacePointRef;
    use gcs::space3d::{SpaceConstraint, SpaceSketch};
    use gcs::SolveStatus;
    use glam::DVec3;

    /// How a line is held to run along x, added to a sketch.
    type Relation = dyn Fn(&mut SpaceSketch, usize) -> SpaceConstraint;

    fn end(sk: &SpaceSketch, line: usize) -> DVec3 {
        let at = sk.entities[line].param_start + 3;
        DVec3::new(sk.params[at], sk.params[at + 1], sk.params[at + 2])
    }

    /// A line of 3 from a held point (0, 1, 0), first along +x, and how it is
    /// held to run along x: returns the sketch, the line and the relation.
    fn line_along(
        relation: impl Fn(&mut SpaceSketch, usize) -> SpaceConstraint,
    ) -> (SpaceSketch, usize, usize) {
        let mut sk = SpaceSketch::new();
        let line = sk.add_line(0.0, 1.0, 0.0, 2.5, 1.5, 0.5);
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineStart(line),
            0.0,
            1.0,
            0.0,
        ));
        sk.add_constraint(SpaceConstraint::LineLength { line, length: 3.0 });
        let c = relation(&mut sk, line);
        let index = sk.add_constraint(c);
        assert_eq!(sk.solve().status, SolveStatus::Converged);
        (sk, line, index)
    }

    /// A line held parallel to another, to a direction, or along a plane's
    /// normal runs the other way, and back.
    #[test]
    fn a_line_in_space_runs_the_other_way() {
        let relations: [&Relation; 3] = [
            &|sk, line| {
                let other = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
                sk.fix_entity(other);
                SpaceConstraint::LineParallelLine(other, line)
            },
            &|_, line| SpaceConstraint::LineParallelToDir {
                line,
                dx: 1.0,
                dy: 0.0,
                dz: 0.0,
            },
            &|sk, line| {
                let plane = sk.add_plane(1.0, 0.0, 0.0, 0.0);
                sk.fix_entity(plane);
                SpaceConstraint::LinePerpendicularPlane { line, plane }
            },
        ];
        for (k, relation) in relations.into_iter().enumerate() {
            let (mut sk, line, index) = line_along(relation);
            assert!(
                (end(&sk, line) - DVec3::new(3.0, 1.0, 0.0)).length() < 1e-9,
                "{k}"
            );
            let start = sk.params.clone();
            let r = sk.flip(index).expect("a line has a way to run");
            assert_eq!(r.status, SolveStatus::Converged, "{k}: {r:?}");
            assert!(
                (end(&sk, line) - DVec3::new(-3.0, 1.0, 0.0)).length() < 1e-9,
                "{k}"
            );
            let flipped = sk.params.clone();
            assert_eq!(sk.solve().status, SolveStatus::Converged);
            assert_eq!(sk.params, flipped, "{k}: a solve after a flip stays");
            let back = sk.flip(index).expect("a line has a way to run");
            assert_eq!(back.status, SolveStatus::Converged, "{k}: {back:?}");
            let off = (sk.params.iter().zip(&start))
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            assert!(off < 1e-9, "{k}: back {off:e} off");
        }
    }

    /// A line held parallel to two others cannot run the other way from one of
    /// them alone; what has no way to run is not flipped.
    #[test]
    fn a_line_in_space_that_cannot_flip_alone_stays() {
        let (mut sk, line, index) = line_along(|sk: &mut SpaceSketch, line| {
            let other = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
            sk.fix_entity(other);
            SpaceConstraint::LineParallelLine(other, line)
        });
        let third = sk.add_line(0.0, 0.0, 1.0, 2.0, 0.0, 1.0);
        sk.fix_entity(third);
        sk.add_constraint(SpaceConstraint::LineParallelLine(line, third));
        assert!(sk.solve().converged);
        let before = sk.params.clone();
        let r = sk.flip(index).expect("a line has a way to run");
        assert_ne!(r.status, SolveStatus::Converged, "{r:?}");
        assert_eq!(sk.params, before);
        // A length, a held point: no way to run.
        assert!(sk.flip(0).is_none());
        assert!(sk.flip(1).is_none());
    }
}
