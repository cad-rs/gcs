//! Priorities and limits of a 3D sketch, as a 2D sketch has them (see
//! `tests/priority.rs` and `tests/limits.rs`).
//!
//! What is asked of them: a soft constraint gives way to the levels below
//! it; a limit that is kept says nothing, to the last bit; one that would be
//! passed is not, and the rest of the sketch gives what it can; when it
//! cannot, the solve fails as for any other constraint and the conflict is
//! named; nothing counts a limit as an equation; a drag lets a weak dimension
//! go and stops where a limit does; and they are stored with the sketch.

use std::f64::consts::FRAC_PI_4;

use gcs::rigid3d::Cursor;
use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
use gcs::{ConstraintStatus, SolveStatus};
use glam::DVec3;

const FREE: f64 = f64::INFINITY;

/// A held point, `n` links of two and a point at the far end that is put at
/// `(reach, 0, 0)`; the links, and what holds the far end.
fn chain(n: usize, reach: f64) -> (SpaceSketch, Vec<usize>, usize) {
    let mut sk = SpaceSketch::new();
    let points: Vec<usize> = (0..=n)
        .map(|k| {
            let y = if k % 2 == 1 { 0.6 } else { 0.0 };
            let z = if k % 3 == 2 { 0.3 } else { 0.0 };
            sk.add_point(1.8 * k as f64, y, z)
        })
        .collect();
    sk.add_constraint(SpaceConstraint::fix_point(points[0], 0.0, 0.0, 0.0));
    let links = (0..n)
        .map(|k| {
            sk.add_constraint(SpaceConstraint::point_distance(
                points[k],
                points[k + 1],
                2.0,
            ))
        })
        .collect();
    let end = sk.add_constraint(SpaceConstraint::fix_point(points[n], reach, 0.0, 0.0));
    (sk, links, end)
}

#[test]
fn a_limit_that_is_kept_says_nothing() {
    let (mut without, links, _) = chain(3, 5.0);
    for &link in &links[1..] {
        without.set_constraint_enabled(link, false);
    }
    let (mut with, ..) = chain(3, 5.0);
    for &link in &links[1..] {
        assert!(with.set_constraint_limits(link, Some((0.1, 50.0))));
    }
    let (a, b) = (without.solve(), with.solve());
    assert!(a.converged && b.converged);
    assert_eq!(a.iterations, b.iterations);
    assert_eq!(without.params_snapshot(), with.params_snapshot());
    // It takes no freedom away, and is met.
    assert_eq!(without.diagnose(), with.diagnose());
    assert_eq!(without.dof(), with.dof());
    assert_eq!(without.freedoms(), with.freedoms());
    let status = with.status();
    for &link in &links {
        assert_eq!(status.constraints[link], ConstraintStatus::Met);
    }
    assert_eq!(status.entities, without.status().entities);
    assert!(with.conflicts().is_empty());
}

#[test]
fn a_dimension_stops_at_the_end_of_its_range() {
    // Pulled out and pushed in: the links give until they may not.
    let in_range = |sk: &SpaceSketch, links: &[usize]| {
        let lengths = links.iter().map(|&l| sk.measure(l).unwrap());
        lengths
            .filter(|l| (1.5 - 1e-9..=2.5 + 1e-9).contains(l))
            .count()
    };
    for (reach, all_would) in [(5.5, true), (7.2, false), (7.4, false), (0.9, false)] {
        let (sk, links, _) = chain(3, reach);
        let (mut free, mut kept) = (sk.clone(), sk);
        for &link in &links {
            free.set_constraint_enabled(link, false);
            kept.set_constraint_limits(link, Some((1.5, 2.5)));
        }
        assert!(free.solve().converged);
        assert_eq!(in_range(&free, &links) == 3, all_would, "{reach}");
        let r = kept.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{reach}");
        assert_eq!(in_range(&kept, &links), 3, "{reach}");
        let status = kept.status();
        assert!(links
            .iter()
            .all(|&l| status.constraints[l] == ConstraintStatus::Met));
    }
    // As far as they go together.
    let (mut sk, links, end) = chain(3, 7.49);
    for &link in &links {
        sk.set_constraint_limits(link, Some((1.5, 2.5)));
    }
    assert!(sk.solve().converged);
    // And no further: it fails, puts the geometry back and names them.
    let before = sk.params_snapshot();
    sk.replace_constraint(end, SpaceConstraint::fix_point(3, 7.6, 0.0, 0.0));
    let r = sk.solve();
    assert!(!r.converged, "{r:?}");
    assert_eq!(sk.params_snapshot(), before);
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1);
    let mut all: Vec<usize> = conflicts[0].constraints.clone();
    all.sort_unstable();
    assert_eq!(all, [0, links[0], links[1], links[2], end]);
    // Where it stands, what the far end is put at is not met; the limits are.
    let status = sk.status();
    assert_eq!(status.constraints[end], ConstraintStatus::Unmet);
}

#[test]
fn a_limit_with_one_end_keeps_a_radius_from_going_below_it() {
    // Two balls held 5 apart that touch: the first wished to be 4.5 across
    // its radius, which leaves the other half a unit, and it may not be
    // less than one.
    let mut sk = SpaceSketch::new();
    let (a, b) = (
        sk.add_sphere(0.0, 0.0, 0.0, 3.0),
        sk.add_sphere(5.0, 0.0, 0.0, 2.0),
    );
    let centre = |s| SpacePointRef::SphereCenter(s);
    sk.add_constraint(SpaceConstraint::fix_point(centre(a), 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::fix_point(centre(b), 5.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::SphereTangent {
        s1: a,
        s2: b,
        external: true,
    });
    let floor = sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: b,
        radius: 2.0,
    });
    assert!(sk.set_constraint_limits(floor, Some((1.0, FREE))));
    assert_eq!(sk.constraint_limits(floor), Some((1.0, FREE)));
    let wish = sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: a,
        radius: 4.5,
    });
    assert!(!sk.clone().solve().converged);
    // Soft, it is met as far as the floor lets it: not at all.
    sk.set_constraint_priority(wish, 1);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 0, "{r:?}");
    assert!(sk.measure(floor).unwrap() >= 1.0 - 1e-9);
    // Lower, it is.
    sk.set_constraint_value(wish, 3.8);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 1, "{r:?}");
    assert!((sk.measure(floor).unwrap() - 1.2).abs() < 1e-9);
}

#[test]
fn the_range_of_an_angle_is_of_what_it_measures() {
    // A rod from a held point at an angle to a held line, kept from 0.1 to
    // a quarter turn, wished to stand straight up.
    let mut sk = SpaceSketch::new();
    let base = sk.add_line(0.0, 0.0, 0.0, 2.0, 0.0, 0.0);
    sk.fix_entity(base);
    let rod = sk.add_line(0.0, 0.0, 0.0, 2.0, 0.3, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(rod),
        0.0,
        0.0,
        0.0,
    ));
    sk.add_constraint(SpaceConstraint::LineLength {
        line: rod,
        length: 2.0,
    });
    let angle = sk.add_constraint(SpaceConstraint::AngleLineLine {
        l1: base,
        l2: rod,
        angle_rad: 0.5,
    });
    assert!(sk.set_constraint_limits(angle, Some((0.1, FRAC_PI_4))));
    let up = sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineEnd(rod),
        0.0,
        2.0,
        0.0,
    ));
    sk.set_constraint_priority(up, 1);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 0, "{r:?}");
    let measured = sk.measure(angle).unwrap();
    assert!(
        (0.1 - 1e-9..=FRAC_PI_4 + 1e-9).contains(&measured),
        "{measured}"
    );
    // Without the wish, a limit that is kept does nothing.
    sk.set_constraint_enabled(up, false);
    let before = sk.params_snapshot();
    assert!(sk.solve().converged);
    assert_eq!(sk.params_snapshot(), before);
}

#[test]
fn a_soft_constraint_gives_way_and_one_that_can_be_met_is() {
    // A rod of length 4 from a held point, wished to end at (5, 0, 0).
    let rod = |reach: f64| {
        let mut sk = SpaceSketch::new();
        let rod = sk.add_line(0.0, 0.0, 0.0, 3.0, 1.0, 1.0);
        let (start, end) = (SpacePointRef::LineStart(rod), SpacePointRef::LineEnd(rod));
        sk.add_constraint(SpaceConstraint::fix_point(start, 0.0, 0.0, 0.0));
        let length = sk.add_constraint(SpaceConstraint::LineLength {
            line: rod,
            length: 4.0,
        });
        let wish = sk.add_constraint(SpaceConstraint::fix_point(end, reach, 0.0, 0.0));
        (sk, length, wish)
    };
    let (mut sk, length, wish) = rod(5.0);
    assert!(!sk.clone().solve().converged);
    assert!(sk.set_constraint_priority(wish, 3));
    assert_eq!(sk.constraint_priority(wish), 3);
    assert_eq!(sk.constraint_priority(length), 0);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 0, "{r:?}");
    assert!((sk.measure(length).unwrap() - 4.0).abs() < 1e-9);
    // One that can be met is, at its level.
    let (mut sk, _, wish) = rod(4.0);
    sk.set_constraint_priority(wish, 3);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 3, "{r:?}");
    let end = sk.point_position(SpacePointRef::LineEnd(sk.entities.len() - 1));
    let (x, y, z) = end.unwrap();
    assert!((x - 4.0).abs() < 1e-9 && y.abs() < 1e-9 && z.abs() < 1e-9);
    // An index that is not a slot is refused.
    assert!(!sk.set_constraint_priority(99, 1));
    assert_eq!(sk.constraint_priority(99), 0);
}

#[test]
fn the_levels_are_taken_in_turn() {
    // A point held 3 from the origin, wished at level 1 onto the plane z = 0,
    // at level 2 onto x = 1, at level 3 onto y = 0 as well (which, with the
    // others, puts it 1 from the origin: it cannot be).
    let mut sk = SpaceSketch::new();
    let origin = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(origin);
    let p = sk.add_point(1.0, 2.0, 2.0);
    sk.add_constraint(SpaceConstraint::point_distance(origin, p, 3.0));
    let along = |p, (dx, dy, dz), distance| SpaceConstraint::PointDistanceAlongDir {
        p1: SpacePointRef::Point(p),
        p2: SpacePointRef::Point(origin),
        dx,
        dy,
        dz,
        distance,
    };
    let flat = sk.add_constraint(along(p, (0.0, 0.0, 1.0), 0.0));
    let x = sk.add_constraint(along(p, (1.0, 0.0, 0.0), 1.0));
    let y = sk.add_constraint(along(p, (0.0, 1.0, 0.0), 0.0));
    for (c, level) in [(flat, 1), (x, 2), (y, 3)] {
        sk.set_constraint_priority(c, level);
    }
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 2, "{r:?}");
    let (px, py, pz) = sk.point_coords(p).unwrap();
    assert!((px - 1.0).abs() < 1e-9 && pz.abs() < 1e-9, "{px} {py} {pz}");
    assert!((py.abs() - 8f64.sqrt()).abs() < 1e-9);
    // A suppressed soft constraint takes no part, and its level with it.
    sk.set_constraint_enabled(y, false);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 2, "{r:?}");
}

#[test]
fn a_limit_is_no_equation_to_what_asks_about_equations() {
    let mut sk = SpaceSketch::new();
    let line = sk.add_line(0.0, 0.0, 0.0, 4.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(line),
        0.0,
        0.0,
        0.0,
    ));
    sk.add_constraint(SpaceConstraint::LineParallelToDir {
        line,
        dx: 1.0,
        dy: 0.0,
        dz: 0.0,
    });
    let length = sk.add_constraint(SpaceConstraint::LineLength { line, length: 4.0 });
    assert_eq!(sk.diagnose().dof, 0);
    // A length that is a limit is one freedom more, and what would define
    // the sketch is asked for.
    assert!(sk.set_constraint_limits(length, Some((1.0, 5.0))));
    assert_eq!(sk.diagnose().dof, 1);
    assert_eq!(sk.structural_dof_estimate(), 1);
    assert!(!sk.auto_dimensions(None).is_empty());
    let again = SpaceConstraint::LineLength { line, length: 4.0 };
    let probe = sk.what_if().would_add(&again);
    assert_eq!(probe.removes, 1);
    // It drives nothing.
    sk.add_constraint(again);
    let driven = SpaceConstraint::PointDistanceAlongDir {
        p1: SpacePointRef::LineEnd(line),
        p2: SpacePointRef::LineStart(line),
        dx: 1.0,
        dy: 0.0,
        dz: 0.0,
        distance: 0.0,
    };
    let rates = sk.sensitivities(&driven).unwrap();
    assert_eq!(rates.len(), 1, "{rates:?}");
    assert_ne!(rates[0].0, length);
}

#[test]
fn what_is_no_range_is_not_taken() {
    let (mut sk, links, end) = chain(2, 3.0);
    let revision = sk.topology_revision();
    // Not a dimension, not a slot, nothing in it, not a number.
    assert!(!sk.set_constraint_limits(end, Some((0.0, 1.0))));
    assert!(!sk.set_constraint_limits(99, Some((0.0, 1.0))));
    assert!(!sk.set_constraint_limits(links[0], Some((2.0, 1.0))));
    assert!(!sk.set_constraint_limits(links[0], Some((f64::NAN, 1.0))));
    assert!(!sk.set_constraint_limits(links[0], Some((FREE, FREE))));
    assert_eq!(sk.topology_revision(), revision);
    assert_eq!(sk.constraint_limits(links[0]), None);
    // One that is, and back to an equation at the value it has.
    assert!(sk.set_constraint_limits(links[0], Some((1.0, 2.5))));
    assert!(sk.set_constraint_limits(links[0], None));
    assert_eq!(sk.constraint_limits(links[0]), None);
    assert_eq!(sk.constraint_value(links[0]), Some(2.0));
    // A constraint put in its slot is an equation.
    assert!(sk.set_constraint_limits(links[1], Some((1.0, 2.5))));
    sk.replace_constraint(links[1], SpaceConstraint::point_distance(1, 2, 2.0));
    assert_eq!(sk.constraint_limits(links[1]), None);
}

/// One frame after another of a drag of `handle` from where it is to `to`,
/// and a few more there.
fn dragged(sk: &mut SpaceSketch, handle: SpacePointRef, to: DVec3) -> gcs::SolveResult {
    let (x, y, z) = sk.point_position(handle).unwrap();
    let from = DVec3::new(x, y, z);
    let drag = sk.begin_drag(&[handle]);
    for k in 1..=20 {
        sk.drag_to(&drag, &[Cursor::At(from.lerp(to, k as f64 / 20.0))]);
    }
    for _ in 0..6 {
        sk.drag_to(&drag, &[Cursor::At(to)]);
    }
    sk.end_drag(drag)
}

#[test]
fn a_weak_dimension_gives_way_to_a_drag() {
    // A point 5 from a held one, dragged out to (0, 0, 9): held, the
    // distance keeps it 5 away; weak, it follows, and keeps what it measures.
    let build = |level: u16| {
        let mut sk = SpaceSketch::new();
        let held = sk.add_point(0.0, 0.0, 0.0);
        sk.fix_entity(held);
        let p = sk.add_point(3.0, 4.0, 0.0);
        let d = sk.add_constraint(SpaceConstraint::point_distance(held, p, 5.0));
        sk.set_constraint_priority(d, level);
        (sk, p, d)
    };
    let to = DVec3::new(0.0, 0.0, 9.0);
    let (mut hard, p, d) = build(0);
    assert!(dragged(&mut hard, SpacePointRef::Point(p), to).converged);
    assert!((hard.measure(d).unwrap() - 5.0).abs() < 1e-9);
    let (mut weak, p, d) = build(1);
    let r = dragged(&mut weak, SpacePointRef::Point(p), to);
    assert!(r.converged && r.satisfied_level == 1, "{r:?}");
    let (x, y, z) = weak.point_coords(p).unwrap();
    assert!((DVec3::new(x, y, z) - to).length() < 1e-6, "{x} {y} {z}");
    assert!((weak.constraint_value(d).unwrap() - 9.0).abs() < 1e-6);
}

#[test]
fn a_dragged_point_stops_where_its_range_does() {
    // A point 2 to 3 from a held one, dragged out along the x axis to 9: it
    // stops at 3.
    let mut sk = SpaceSketch::new();
    let held = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(held);
    let p = sk.add_point(2.5, 0.0, 0.0);
    let link = sk.add_constraint(SpaceConstraint::point_distance(held, p, 2.5));
    assert!(sk.set_constraint_limits(link, Some((2.0, 3.0))));
    let r = dragged(&mut sk, SpacePointRef::Point(p), DVec3::new(9.0, 0.0, 0.0));
    assert!(r.converged, "{r:?}");
    let (x, y, z) = sk.point_coords(p).unwrap();
    assert!(
        (x - 3.0).abs() < 1e-6 && y.abs() < 1e-6 && z.abs() < 1e-6,
        "{x} {y} {z}"
    );
    // And comes back in when dragged back.
    let r = dragged(&mut sk, SpacePointRef::Point(p), DVec3::new(2.2, 0.0, 0.0));
    assert!(r.converged, "{r:?}");
    assert!((sk.measure(link).unwrap() - 2.2).abs() < 1e-6);
}

#[test]
fn a_limit_on_a_point_of_a_workplane_is_kept_with_it() {
    use gcs::{Constraint, PointRef};
    // A point of the plane z = 2, 2 to 3 from the origin: drawn too near,
    // and wished (soft) to be at the foot of the origin on the plane.
    let mut sk = SpaceSketch::new();
    let origin = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(origin);
    let top = sk.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let on = sk.workplane_mut(top).add_point(0.5, 0.5);
    let at = SpacePointRef::on(top, PointRef::Point(on));
    let link = sk.add_constraint(SpaceConstraint::point_distance(origin, at, 2.5));
    assert!(sk.set_constraint_limits(link, Some((2.5, 3.0))));
    let wish = sk
        .workplane_mut(top)
        .add_constraint(Constraint::fix_point(on, 0.0, 0.0));
    sk.workplane_mut(top).set_constraint_priority(wish, 1);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 0, "{r:?}");
    // (Anywhere in its range: what is passed on the way need not be at its
    // end in the end.)
    let measured = sk.measure(link).unwrap();
    assert!((2.5 - 1e-9..=3.0 + 1e-9).contains(&measured), "{measured}");
    let status = sk.status();
    assert_eq!(status.constraints[link], ConstraintStatus::Met);
    // A 3D constraint's own level is on the same scale: the link wished, at
    // level 2, to be 2.8 as well, which it can be, below the plane's wish.
    sk.workplane_mut(top).set_constraint_priority(wish, 3);
    let exact = sk.add_constraint(SpaceConstraint::point_distance(origin, at, 2.8));
    sk.set_constraint_priority(exact, 2);
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 2, "{r:?}");
    assert!((sk.measure(link).unwrap() - 2.8).abs() < 1e-9);
    // Pulled further than it may go, the limit and what it is up against
    // are named together.
    sk.set_constraint_priority(exact, 0);
    sk.set_constraint_value(exact, 3.5);
    assert!(!sk.solve().converged);
    let conflicts = sk.conflicts();
    assert!(
        conflicts
            .iter()
            .any(|k| k.constraints.contains(&link) && k.constraints.contains(&exact)),
        "{conflicts:?}"
    );
}

#[test]
fn priorities_and_limits_are_kept_by_a_compact() {
    let (mut sk, links, end) = chain(3, 5.0);
    sk.set_constraint_limits(links[2], Some((1.5, 2.5)));
    sk.set_constraint_priority(end, 4);
    sk.remove_constraint(links[0]);
    let renumbering = sk.compact();
    let to = |c: usize| renumbering.sketch.constraints[c].unwrap();
    assert_eq!(sk.constraint_limits(to(links[2])), Some((1.5, 2.5)));
    assert_eq!(sk.constraint_priority(to(end)), 4);
    assert_eq!(sk.constraint_priority(to(links[1])), 0);
    assert_eq!(sk.constraint_limits(to(links[1])), None);
}

#[cfg(feature = "serde")]
#[test]
fn priorities_and_limits_are_stored_and_read_back() {
    let (mut sk, links, end) = chain(3, 7.2);
    // A sketch with none stores nothing of them.
    let plain = serde_json::to_value(&sk).unwrap();
    assert!(plain.get("priorities").is_none() && plain.get("ranges").is_none());
    sk.set_constraint_limits(links[0], Some((1.5, 2.2)));
    sk.set_constraint_limits(links[1], Some((0.0, FREE)));
    sk.set_constraint_priority(end, 2);
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: SpaceSketch = serde_json::from_str(&text).unwrap();
    for (&link, range) in links
        .iter()
        .zip([Some((1.5, 2.2)), Some((0.0, FREE)), None])
    {
        assert_eq!(back.constraint_limits(link), range);
    }
    assert_eq!(back.constraint_priority(end), 2);
    let (a, b) = (sk.solve(), back.solve());
    assert!(a.converged && b.converged, "{a:?} {b:?}");
    assert_eq!(a.satisfied_level, b.satisfied_level);
    assert_eq!(sk.params_snapshot(), back.params_snapshot());
    // A sketch stored before there were either has none.
    let mut old: serde_json::Value = serde_json::from_str(&text).unwrap();
    let fields = old.as_object_mut().unwrap();
    assert!(fields.remove("ranges").is_some() && fields.remove("priorities").is_some());
    let old: SpaceSketch = serde_json::from_value(old).unwrap();
    assert_eq!(old.constraint_limits(links[0]), None);
    assert_eq!(old.constraint_priority(end), 0);
}
