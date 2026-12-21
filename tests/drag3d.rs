//! Dragging a 3D sketch (`SpaceSketch::begin_drag`, `drag_to`, `end_drag`):
//! the constraints kept, each handle as near its cursor (a point, or the line
//! under a pixel) as they let it, the same every time, within a budget when
//! one is given; a stale drag moves nothing.

use gcs::rigid3d::Cursor;
use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
use gcs::SolveStatus;
use glam::DVec3;

fn at(sk: &SpaceSketch, p: SpacePointRef) -> DVec3 {
    let (x, y, z) = p.point_coords(&sk.params, &sk.entities);
    DVec3::new(x, y, z)
}

/// A point on a held floor: a cursor that is the line under a pixel, looked
/// down on, takes it to where that line meets the floor.
#[test]
fn a_point_on_a_floor_goes_where_the_view_ray_meets_it() {
    let mut sk = SpaceSketch::new();
    let floor = sk.add_plane(0.0, 0.0, 1.0, 0.0);
    sk.fix_entity(floor);
    let p = sk.add_point(1.0, 1.0, 0.0);
    let point = SpacePointRef::Point(p);
    sk.add_constraint(SpaceConstraint::PointOnPlane {
        point,
        plane: floor,
    });
    let drag = sk.begin_drag(&[point]);
    for k in 1..=10 {
        let ray = Cursor::On {
            origin: DVec3::new(1.0 + 0.2 * k as f64, 1.0 - 0.1 * k as f64, 10.0),
            direction: DVec3::new(0.0, 0.0, -1.0),
        };
        let frame = sk.drag_to(&drag, &[ray]);
        assert!(frame.reached, "{k}: {frame:?}");
    }
    assert!(sk.end_drag(drag).converged);
    let there = at(&sk, point);
    assert!(
        (there - DVec3::new(3.0, 0.0, 0.0)).length() < 1e-9,
        "{there}"
    );
}

/// Two links from a held base, each of length 2: dragged far out of reach,
/// the tip goes as far as the links go and their lengths hold every frame;
/// brought back, it follows again.
#[test]
fn a_chain_keeps_its_lengths_out_of_reach() {
    let mut sk = SpaceSketch::new();
    let base = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(base);
    let elbow = sk.add_point(1.0, 1.0, 1.0);
    let tip = sk.add_point(2.0, 2.0, 0.5);
    sk.add_constraint(SpaceConstraint::point_distance(base, elbow, 2.0));
    sk.add_constraint(SpaceConstraint::point_distance(elbow, tip, 2.0));
    assert!(sk.solve().converged);
    let lengths = |sk: &SpaceSketch| {
        let (b, e, t) = (
            at(sk, SpacePointRef::Point(base)),
            at(sk, SpacePointRef::Point(elbow)),
            at(sk, SpacePointRef::Point(tip)),
        );
        (b.distance(e), e.distance(t))
    };
    let handle = SpacePointRef::Point(tip);
    let drag = sk.begin_drag(&[handle]);
    let far = DVec3::new(10.0, 0.0, 0.0);
    let start = at(&sk, handle);
    for k in 1..=30 {
        let frame = sk.drag_to(&drag, &[Cursor::At(start.lerp(far, k as f64 / 30.0))]);
        assert_eq!(frame.status, SolveStatus::Converged, "{k}: {frame:?}");
        let (a, b) = lengths(&sk);
        assert!(
            (a - 2.0).abs() < 1e-9 && (b - 2.0).abs() < 1e-9,
            "{k}: {a} {b}"
        );
    }
    let out = at(&sk, handle);
    assert!(out.length() > 3.99, "as far as it goes: {out}");
    // Back within reach, it follows.
    let near = DVec3::new(1.0, 1.0, 1.0);
    for k in 1..=30 {
        sk.drag_to(&drag, &[Cursor::At(out.lerp(near, k as f64 / 30.0))]);
    }
    let mut last = sk.drag_to(&drag, &[Cursor::At(near)]);
    for _ in 0..10 {
        last = sk.drag_to(&drag, &[Cursor::At(near)]);
    }
    assert!(last.reached, "{last:?}");
    assert!(sk.end_drag(drag).converged);
}

/// The same drag twice is the same to the last bit; a frame given a budget
/// of one iteration costs at most that and a step more, and the drag catches
/// up over the frames after.
#[test]
fn a_drag_is_the_same_every_time_and_keeps_to_its_budget() {
    let build = || {
        let mut sk = SpaceSketch::new();
        let base = sk.add_point(0.0, 0.0, 0.0);
        sk.fix_entity(base);
        let tip = sk.add_point(3.0, 4.0, 0.0);
        sk.add_constraint(SpaceConstraint::point_distance(base, tip, 5.0));
        (sk, SpacePointRef::Point(tip))
    };
    let walk = |budget: Option<usize>| {
        let (mut sk, tip) = build();
        let mut drag = sk.begin_drag(&[tip]);
        if let Some(b) = budget {
            drag = drag.within(b);
        }
        let mut most = 0;
        for k in 0..40 {
            let angle = k as f64 * 0.05;
            let to = DVec3::new(5.0 * angle.cos(), 5.0 * angle.sin(), 0.5 * angle);
            most = most.max(sk.drag_to(&drag, &[Cursor::At(to)]).iterations);
        }
        (sk.params.clone(), most)
    };
    let (first, _) = walk(None);
    let (again, _) = walk(None);
    assert_eq!(first, again, "the same to the last bit");
    let (_, most) = walk(Some(1));
    assert!(most <= 4, "a budget of one and a step more: {most}");
}

/// A drag begun after another makes the first one stale, and a drag of a
/// point that is not there moves nothing: their frames say so. With a
/// workplane, the sketch is dragged with it.
#[test]
fn a_stale_drag_moves_nothing() {
    let mut sk = SpaceSketch::new();
    let p = sk.add_point(0.0, 0.0, 0.0);
    let point = SpacePointRef::Point(p);
    let first = sk.begin_drag(&[point]);
    let _second = sk.begin_drag(&[point]);
    let before = sk.params.clone();
    let frame = sk.drag_to(&first, &[Cursor::At(DVec3::new(1.0, 2.0, 3.0))]);
    assert_eq!(frame.status, SolveStatus::Stalled);
    assert_eq!(sk.params, before);
    // No cursor for the handle, or one not finite: nothing either.
    let drag = sk.begin_drag(&[point]);
    assert_eq!(sk.drag_to(&drag, &[]).status, SolveStatus::Stalled);
    let nowhere = Cursor::At(DVec3::new(f64::NAN, 0.0, 0.0));
    assert_eq!(sk.drag_to(&drag, &[nowhere]).status, SolveStatus::Stalled);
    // A point of a workplane that is not there.
    let top = sk.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let missing = SpacePointRef::on(top, gcs::entity::PointRef::Point(4));
    let drag = sk.begin_drag(&[missing]);
    let frame = sk.drag_to(&drag, &[Cursor::At(DVec3::new(1.0, 2.0, 3.0))]);
    assert_eq!(frame.status, SolveStatus::Stalled);
    assert_eq!(sk.params, before);
    // With a workplane, the sketch is dragged with it.
    let drag = sk.begin_drag(&[point]);
    let frame = sk.drag_to(&drag, &[Cursor::At(DVec3::new(1.0, 2.0, 3.0))]);
    assert_eq!(frame.status, SolveStatus::Converged, "{frame:?}");
    assert_eq!(sk.params[..3], [1.0, 2.0, 3.0]);
}
