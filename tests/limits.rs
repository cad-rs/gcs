//! Limits: dimensions that stay in a range, contacts that stay between the
//! ends of their curve.
//!
//! What is asked of them: a limit that is kept says nothing, to the last
//! bit; one that would be passed is not, and the rest of the sketch gives
//! what it can; when it cannot, the solve fails as for any other
//! constraint and the conflict is named; and nothing counts a limit as an
//! equation.

use std::f64::consts::{FRAC_PI_2, PI};

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, PointRef};
use gcs::{Constraint, ConstraintStatus, Sketch, SketchError, SolveStatus, Verdict};
use glam::DVec2;

const FREE: f64 = f64::INFINITY;

/// Numbers spread evenly over a range, the same on every run.
struct Spread(u64);

impl Spread {
    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005) + 1442695040888963407 % (1 << 40);
        let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
        lo + (hi - lo) * ((x >> 11) as f64 / (1u64 << 53) as f64)
    }
}

/// A held point, `n` links of two and a point at the far end that is put at
/// `(reach, 0)`; the links, and what holds the far end.
fn chain(n: usize, reach: f64) -> (Sketch, Vec<usize>, usize) {
    let mut sk = Sketch::new();
    let points: Vec<EntityId> = (0..=n)
        .map(|k| sk.add_point(1.8 * k as f64, if k % 2 == 1 { 0.6 } else { 0.0 }))
        .collect();
    sk.add_constraint(Constraint::fix_point(points[0], 0.0, 0.0));
    let links = (0..n)
        .map(|k| sk.add_constraint(Constraint::point_distance(points[k], points[k + 1], 2.0)))
        .collect();
    let end = sk.add_constraint(Constraint::fix_point(points[n], reach, 0.0));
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
    let in_range = |sk: &Sketch, links: &[usize]| {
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
    }
    // As far as they go together.
    let (mut sk, links, end) = chain(3, 7.49);
    for &link in &links {
        sk.set_constraint_limits(link, Some((1.5, 2.5)));
    }
    assert!(sk.solve().converged);
    // And no further: it fails, puts the geometry back and names them.
    let before = sk.params_snapshot();
    sk.replace_constraint(end, Constraint::fix_point(PointRef::Point(3), 7.6, 0.0));
    let r = sk.solve();
    assert!(!r.converged, "{r:?}");
    assert_eq!(sk.params_snapshot(), before);
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1);
    let mut all: Vec<usize> = conflicts[0].constraints.clone();
    all.sort_unstable();
    assert_eq!(all, [0, links[0], links[1], links[2], end]);
}

#[test]
fn a_contact_stays_on_what_is_drawn_of_its_curve() {
    // The same point pulled past either end of each kind of curve. What is
    // pulled is level with a held height, or plumb above a held place, and
    // the contact has the rest of the curve to be on.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 1.0);
    let arc = sk.add_arc(0.0, 0.0, 3.0, 0.3, 2.0);
    let ellipse = sk.add_ellipse_arc((0.0, 0.0), (5.0, 0.0), 2.0, 5.0, 0.8);
    let spline = sk.add_spline(3, &[(0.0, 0.0), (1.0, 2.0), (3.0, 2.0), (4.0, 0.5)]);
    let whole = sk.add_circle(1.0, 1.0, 2.0);
    let curves = [line, arc, ellipse, spline, whole];
    for e in curves {
        sk.fix_entity(e);
    }
    let ends = [
        Some((PointRef::LineStart(line), PointRef::LineEnd(line))),
        Some((PointRef::ArcStart(arc), PointRef::ArcEnd(arc))),
        Some((PointRef::ArcStart(ellipse), PointRef::ArcEnd(ellipse))),
        Some((PointRef::SplineStart(spline), PointRef::SplineEnd(spline))),
        None,
    ];
    for (curve, ends) in curves.into_iter().zip(ends) {
        let Some((start, end)) = ends else {
            // No ends, nothing to keep it from.
            let mut sk = sk.clone();
            let c = sk.add_contact(curve, (3.0, 1.0));
            sk.add_constraint(BetweenEnds(c));
            let params = sk.entities[c].param(0);
            let mut turned = sk.params_snapshot();
            turned[params] = 40.0;
            sk.set_params(turned.clone());
            assert!(sk.solve().converged);
            assert_eq!(sk.params_snapshot(), turned);
            continue;
        };
        for (at_end, past) in [(false, 0.02), (true, 0.02), (false, 0.4), (true, 0.4)] {
            let mut sk = sk.clone();
            let (start, end) = (sk.point_coords(start), sk.point_coords(end));
            let c = sk.add_contact(curve, if at_end { end } else { start });
            // Put past the end, as a solve without the limit leaves it.
            let param = sk.entities[c].param(0);
            let mut params = sk.params_snapshot();
            params[param] += if at_end { past } else { -past };
            sk.set_params(params);
            assert!(!sk.is_contact_between_ends(c));
            let limit = sk.add_constraint(BetweenEnds(c));
            assert_eq!(sk.status().constraints[limit], ConstraintStatus::Unmet);
            let what = format!("{:?}, at_end {at_end}, {past}", sk.entities[curve].kind);
            let r = sk.solve();
            assert_eq!(r.status, SolveStatus::Converged, "{what}");
            assert!(sk.is_contact_between_ends(c), "{what}");
            // To the end it passed, and no further.
            let at = sk.point_coords(PointRef::OnCurve(c));
            let want = if at_end { end } else { start };
            assert!((at - want).length() < 1e-9, "{what}: {at} not {want}");
            assert_eq!(sk.status().constraints[limit], ConstraintStatus::Met);
            assert_eq!(sk.diagnose().dof, 1, "{what}");
        }
    }
}

#[test]
fn a_curve_comes_to_a_contact_that_may_not_leave_it() {
    // A line of free length from a held start, and a point it must reach:
    // without the limit the point is on the line run on.
    for limited in [false, true] {
        let mut sk = Sketch::new();
        let line = sk.add_line(0.0, 0.0, 3.0, 0.2);
        sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), 0.0, 0.0));
        let c = sk.add_contact(line, (3.0, 0.0));
        sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), 5.0, 1.0));
        if limited {
            sk.add_constraint(BetweenEnds(c));
        }
        assert!(sk.solve().converged);
        assert_eq!(sk.is_contact_between_ends(c), limited);
        let end = sk.point_coords(PointRef::LineEnd(line));
        let to = DVec2::new(5.0, 1.0);
        assert!(end.perp_dot(to).abs() < 1e-8, "{end}");
        assert_eq!(end.length() > to.length() - 1e-9, limited, "{end}");
    }
}

#[test]
fn a_spline_through_held_points_has_them_all_on_it() {
    // The ends of what is drawn are near the first and the last of them, and
    // without limits a contact there ends up past an end more often than not.
    let shape = [
        (0.0, 0.0),
        (1.5, 3.0),
        (3.0, -2.0),
        (4.5, 3.0),
        (6.0, -2.0),
        (7.5, 3.0),
        (9.0, -1.0),
        (10.0, 1.0),
    ];
    let mut g = Spread(11);
    let mut past = 0;
    for round in 0..40 {
        let mut sk = Sketch::new();
        let s = sk.add_spline(3, &shape);
        let mut contacts = Vec::new();
        for k in 0..5 {
            let mut on = sk.clone();
            let c = on.add_contact(s, (0.0, 0.0));
            let mut params = on.params_snapshot();
            params[on.entities[c].param(0)] = k as f64 / 4.0;
            on.set_params(params);
            let off = DVec2::new(g.between(-0.6, 0.6), g.between(-0.6, 0.6));
            let at = on.point_coords(PointRef::OnCurve(c)) + off;
            let c = sk.add_contact(s, at);
            sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), at.x, at.y));
            contacts.push(c);
        }
        let all_on = |sk: &Sketch| contacts.iter().all(|&c| sk.is_contact_between_ends(c));
        let mut without = sk.clone();
        assert!(without.solve().converged, "{round}");
        past += usize::from(!all_on(&without));
        for &c in &contacts {
            sk.add_constraint(BetweenEnds(c));
        }
        assert_eq!(sk.solve().status, SolveStatus::Converged, "{round}");
        assert!(all_on(&sk), "{round}");
    }
    assert!(past >= 20, "{past}");
}

#[test]
fn more_ranges_than_freedoms_are_kept_at_once() {
    // Distances between random points, some given and more of them in
    // ranges that the points as they were are in, drawn off.
    // (Going on from where the plain solve ended, and nothing more, solves
    // six fewer.)
    let (mut solved, rounds) = (0, 200);
    let mut g = Spread(5);
    for _ in 0..rounds {
        let (n, given, ranges) = (8, 8, 12);
        let truth: Vec<DVec2> = (0..n)
            .map(|_| DVec2::new(g.between(0.0, 6.0), g.between(0.0, 6.0)))
            .collect();
        let mut pairs: Vec<(usize, usize)> = Vec::new();
        while pairs.len() < given + ranges {
            let pick = [0, 1].map(|_| g.between(0.0, n as f64) as usize);
            let pair = (pick[0].min(pick[1]), pick[0].max(pick[1]));
            if pair.0 != pair.1 && !pairs.contains(&pair) {
                pairs.push(pair);
            }
        }
        let mut sk = Sketch::new();
        for (k, at) in truth.iter().enumerate() {
            let off = if k == 0 { 0.0 } else { 0.8 };
            let p = sk.add_point(
                at.x + g.between(-off, off),
                if k == 1 {
                    at.y
                } else {
                    at.y + g.between(-off, off)
                },
            );
            if k == 0 {
                sk.fix_entity(p);
            } else if k == 1 {
                sk.fix_param(sk.entities[p].param(1));
            }
        }
        for (k, &(i, j)) in pairs.iter().enumerate() {
            let d = (truth[i] - truth[j]).length();
            let c = sk.add_constraint(Constraint::point_distance(i, j, d));
            if k >= given {
                let a = g.between(0.0, 0.1);
                assert!(sk.set_constraint_limits(c, Some((d * (1.0 - a), d * (1.1 - a)))));
            }
        }
        let start = sk.params_snapshot();
        if !sk.solve().converged {
            assert_eq!(sk.params_snapshot(), start);
            continue;
        }
        solved += 1;
        for c in 0..pairs.len() {
            let (min, max) = sk.constraint_limits(c).unwrap_or_else(|| {
                let value = sk.constraint_value(c).unwrap();
                (value, value)
            });
            let m = sk.measure(c).unwrap();
            assert!(
                m > min - 1e-8 && m < max + 1e-8,
                "{c}: {m} not {min}..{max}"
            );
        }
    }
    assert!(solved >= 192, "{solved} of {rounds}");
}

#[test]
fn a_radius_and_a_side_are_ranges_with_one_end() {
    let mut sk = Sketch::new();
    let ground = sk.add_line(0.0, 0.0, 10.0, 0.0);
    sk.fix_entity(ground);
    let p = sk.add_point(3.0, 1.0);
    let side = sk.add_constraint(PointLineDistance {
        point: PointRef::Point(p),
        line: ground,
        distance: 1.0,
    });
    assert!(sk.set_constraint_limits(side, Some((0.0, FREE))));
    let anchor = sk.add_point(3.2, 4.0);
    sk.fix_entity(anchor);
    // Let down on a rope from above: to the ground and no further.
    let x = sk.add_constraint(Constraint::distance_x(p, anchor, -0.2));
    let rope = sk.add_constraint(Constraint::point_distance(p, anchor, 3.0));
    sk.set_constraint_value(rope, 3.5);
    assert!(sk.solve().converged);
    let height = |rope: f64| 4.0 - (rope * rope - 0.04).sqrt();
    let at = sk.point_coords(PointRef::Point(p));
    assert!((at.y - height(3.5)).abs() < 1e-9, "{at}");
    sk.set_constraint_value(rope, 4.5);
    assert!(!sk.solve().converged);
    // With the rope let go sideways there is somewhere to go.
    sk.remove_constraint(x);
    assert!(sk.solve().converged);
    let at = sk.point_coords(PointRef::Point(p));
    let length = (at - DVec2::new(3.2, 4.0)).length();
    assert!(at.y > -1e-9 && (length - 4.5).abs() < 1e-9, "{at}");

    let mut sk = Sketch::new();
    let circle = sk.add_circle(0.0, 0.2, 1.0);
    let radius = sk.add_constraint(Radius {
        circle,
        radius: 1.0,
    });
    sk.set_constraint_limits(radius, Some((0.5, FREE)));
    let q = sk.add_point(3.0, 0.0);
    sk.fix_entity(q);
    sk.fix_param(sk.entities[circle].param(0));
    let gap = sk.add_constraint(PointCircleDistance {
        point: PointRef::Point(q),
        circle,
        distance: 2.0,
        far: false,
    });
    for (distance, at_the_end) in [(1.0, false), (2.4, false), (2.9, true)] {
        sk.set_constraint_value(gap, distance);
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::Converged, "{distance}");
        let p = sk.entity_params(circle);
        // The centre, free to go up and down, gives what the radius may not.
        assert!(p[2] > 0.5 - 1e-9, "{distance}: {p:?}");
        // Where a step landed inside, not quite at it.
        assert_eq!((p[2] - 0.5).abs() < 0.01, at_the_end, "{distance}: {p:?}");
    }
}

#[test]
fn the_range_of_an_angle_holds_at_any_turn() {
    // Sixty degrees about the −X axis, where a measured angle jumps.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, -2.0, 0.1);
    for k in 0..2 {
        sk.fix_param(sk.entities[line].param(k));
    }
    sk.add_constraint(LineLength { line, length: 2.0 });
    let angle = sk.add_constraint(LineAngle {
        line,
        angle_rad: PI,
    });
    sk.set_constraint_limits(angle, Some((PI - PI / 6.0, PI + PI / 6.0)));
    let height = sk.add_constraint(Constraint::distance_y(
        PointRef::LineEnd(line),
        PointRef::LineStart(line),
        0.0,
    ));
    for (value, kept) in [(0.9, true), (-0.9, true), (1.1, false), (-1.1, false)] {
        sk.set_constraint_value(height, value);
        assert_eq!(sk.solve().converged, kept, "{value}");
        let end = sk.point_coords(PointRef::LineEnd(line));
        assert!(end.x < -1.7, "{value}: {end}");
    }
}

#[test]
fn a_limit_gives_way_when_its_priority_says_so() {
    let (mut sk, links, _) = chain(3, 9.0);
    for &link in &links {
        sk.set_constraint_limits(link, Some((1.5, 2.5)));
    }
    assert!(!sk.solve().converged);
    for &link in &links {
        sk.set_constraint_priority(link, 1);
    }
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 0, "{r:?}");
    let total: f64 = links.iter().map(|&l| sk.measure(l).unwrap()).sum();
    assert!(total > 9.0 - 1e-9, "{total}");
    // One that can be kept is, at its level.
    let (mut sk, links, _) = chain(3, 7.0);
    for &link in &links {
        sk.set_constraint_limits(link, Some((1.5, 2.5)));
        sk.set_constraint_priority(link, 1);
    }
    let r = sk.solve();
    assert!(r.converged && r.satisfied_level == 1, "{r:?}");
    assert!(links.iter().all(|&l| sk.measure(l).unwrap() < 2.5 + 1e-9));
}

#[test]
fn a_localized_solve_keeps_the_limits_of_what_it_solves() {
    // Two separate chains drawn past their limits.
    let mut sk = Sketch::new();
    let mut limits = Vec::new();
    for y in [0.0, 10.0] {
        let line = sk.add_line(0.0, y, 4.0, y);
        sk.add_constraint(Horizontal(line));
        let c = sk.add_constraint(LineLength { line, length: 4.0 });
        sk.set_constraint_limits(c, Some((1.0, 3.0)));
        limits.push(c);
    }
    let components = sk.components();
    assert_eq!(components.len(), 2);
    let first = components.iter().position(|c| c.contains(&0)).unwrap();
    assert!(sk.solve_selected(Some(&[first])).converged);
    let lengths = limits.iter().map(|&c| sk.measure(c).unwrap());
    assert_eq!(lengths.collect::<Vec<_>>(), [3.0, 4.0]);
    assert!(sk.solve().converged);
    assert_eq!(sk.measure(limits[1]), Some(3.0));
}

#[test]
fn a_limit_is_no_equation_to_what_asks_about_equations() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), 0.0, 0.0));
    sk.add_constraint(Horizontal(line));
    let length = sk.add_constraint(LineLength { line, length: 4.0 });
    let c = sk.add_contact(line, (2.0, 0.0));
    assert_eq!(sk.diagnose().dof, 1);
    let probe = sk.what_if().would_add(&BetweenEnds(c));
    assert_eq!((probe.verdict, probe.removes), (Verdict::Independent, 0));
    sk.add_constraint(BetweenEnds(c));
    assert_eq!(sk.diagnose().dof, 1);
    // A length that is a limit is one freedom more, and what would define
    // the sketch is asked for.
    sk.set_constraint_limits(length, Some((1.0, 5.0)));
    assert_eq!(sk.diagnose().dof, 2);
    assert_eq!(sk.auto_dimensions(None).len(), 2);
    let again = LineLength { line, length: 4.0 };
    let probe = sk.what_if().would_add(&again);
    assert_eq!((probe.verdict, probe.removes), (Verdict::Independent, 1));
    // It drives nothing.
    sk.add_constraint(again);
    let driven = Constraint::distance_x(PointRef::LineEnd(line), PointRef::LineStart(line), 0.0);
    let rates = sk.sensitivities(&driven).unwrap();
    assert_eq!(rates.len(), 1, "{rates:?}");
    assert_ne!(rates[0].0, length);
}

#[test]
fn a_singular_place_is_told_with_a_limit_about() {
    // A point on an arc at its highest, held to be that high: dependent here
    // and nowhere else, which `status` sees by looking a little way off. The
    // arc ends there, on one side or the other, and what it looks at is not
    // to be brought back to the one place where that cannot be seen.
    for (start, end) in [(0.3, FRAC_PI_2), (FRAC_PI_2, 2.8)] {
        let mut sk = Sketch::new();
        let arc = sk.add_arc(0.0, 0.0, 2.0, start, end);
        sk.fix_entity(arc);
        let c = sk.add_contact(arc, (0.0, 2.0));
        let p = sk.add_point(0.0, 2.0);
        sk.add_constraint(Constraint::coincident(PointRef::OnCurve(c), p));
        sk.add_constraint(Constraint::distance_y(p, PointRef::Center(arc), 2.0));
        let alone = sk.status();
        assert!(!alone.constraints_in(ConstraintStatus::Singular).is_empty());
        sk.add_constraint(BetweenEnds(c));
        let status = sk.status();
        assert_eq!(status.constraints[..2], alone.constraints[..]);
        assert_eq!(status.entities, alone.entities, "{start}");
    }
}

#[test]
fn what_is_no_range_is_not_taken() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 0.0);
    let level = sk.add_constraint(Horizontal(line));
    let length = sk.add_constraint(LineLength { line, length: 4.0 });
    assert!(!sk.set_constraint_limits(level, Some((0.0, 1.0))));
    assert!(!sk.set_constraint_limits(99, Some((0.0, 1.0))));
    for (min, max) in [(2.0, 1.0), (f64::NAN, 1.0), (1.0, f64::NAN), (FREE, FREE)] {
        assert!(!sk.set_constraint_limits(length, Some((min, max))));
        assert_eq!(sk.constraint_limits(length), None);
    }
    for range in [(1.0, 3.0), (-FREE, 3.0), (3.0, 3.0)] {
        assert!(sk.set_constraint_limits(length, Some(range)));
        assert_eq!(sk.constraint_limits(length), Some(range));
        assert!(sk.solve().converged);
        assert_eq!(sk.measure(length), Some(3.0));
    }
    // An equation again, at the value it has had all along.
    assert!(sk.set_constraint_limits(length, None));
    assert_eq!(sk.constraint_limits(length), None);
    assert!(sk.solve().converged);
    assert_eq!(sk.measure(length), Some(4.0));
    // Another constraint in the slot starts without.
    sk.set_constraint_limits(length, Some((1.0, 3.0)));
    sk.replace_constraint(length, LineLength { line, length: 5.0 });
    assert_eq!(sk.constraint_limits(length), None);
    assert!(sk.solve().converged);
    assert_eq!(sk.measure(length), Some(5.0));
    // Only a contact is between the ends of something.
    let wrong = sk.constraints_len();
    assert!(matches!(
        sk.try_add_constraint(BetweenEnds(line)).unwrap_err()[..],
        [SketchError::WrongEntityKind { constraint, .. }] if constraint == wrong
    ));
    assert!(sk.solve().converged);
}

#[test]
fn a_removed_limit_is_gone_and_one_switched_off_waits() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 0.0);
    sk.fix_entity(line);
    let c = sk.add_contact(line, (6.0, 0.0));
    let limit = sk.add_constraint(BetweenEnds(c));
    sk.set_constraint_enabled(limit, false);
    assert!(sk.solve().converged && !sk.is_contact_between_ends(c));
    assert_eq!(sk.status().constraints[limit], ConstraintStatus::Inactive);
    sk.set_constraint_enabled(limit, true);
    assert!(sk.solve().converged && sk.is_contact_between_ends(c));
}

#[test]
fn the_plain_solver_keeps_a_contact_on_its_curve_too() {
    let mut sk = Sketch::new();
    let arc = sk.add_arc(0.0, 0.0, 2.0, 0.0, FRAC_PI_2);
    sk.fix_entity(arc);
    let c = sk.add_contact(arc, (-2.0, 0.2));
    sk.add_constraint(BetweenEnds(c));
    let mut params = sk.params_snapshot();
    let mut fixed = vec![true; params.len()];
    fixed[sk.entities[c].param(0)] = false;
    let r = gcs::solver::solve(&mut params, &fixed, &sk.entities, sk.constraints());
    assert!(r.converged);
    let t = params[sk.entities[c].param(0)];
    assert!((t - FRAC_PI_2).abs() < 1e-9, "{t}");
}

/// Drags `handle` along `path` and lets go: every frame converges, `kept`
/// holds after each, the frames that have the cursor in reach get there, and
/// letting go moves nothing. How many frames did not reach theirs.
fn dragged(
    sk: &mut Sketch,
    handle: PointRef,
    path: impl Iterator<Item = DVec2>,
    in_reach: impl Fn(DVec2) -> bool,
    kept: impl Fn(&Sketch) -> bool,
) -> usize {
    let drag = sk.begin_drag(&[handle]);
    let mut stopped = 0;
    for (k, cursor) in path.enumerate() {
        let frame = sk.drag_to(&drag, &[cursor.into()]);
        assert_eq!(frame.status, SolveStatus::Converged, "frame {k}");
        assert!(kept(sk), "frame {k}");
        let at = sk.point_coords(handle);
        assert!(
            (frame.tracking_error - (at - cursor).length()).abs() < 1e-12,
            "frame {k}"
        );
        if in_reach(cursor) {
            assert!(frame.reached, "frame {k}: {at} for {cursor}");
        }
        stopped += usize::from(!frame.reached);
    }
    let before = sk.params_snapshot();
    assert!(sk.end_drag(drag).converged);
    let after = sk.params_snapshot();
    let moved = before.iter().zip(&after).map(|(a, b)| (a - b).abs());
    assert!(moved.fold(0.0, f64::max) < 1e-9);
    stopped
}

#[test]
fn a_dragged_point_stays_in_its_box_and_slides_along_the_walls() {
    // Walls on the left of which it stays: at a corner, of two at once.
    let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)].map(DVec2::from);
    let mut sk = Sketch::new();
    let p = sk.add_point(2.0, 1.0);
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        let line = sk.add_line(a.x, a.y, b.x, b.y);
        sk.fix_entity(line);
        let side = sk.add_constraint(PointLineDistance {
            point: PointRef::Point(p),
            line,
            distance: 1.0,
        });
        sk.set_constraint_limits(side, Some((0.0, FREE)));
    }
    let inside =
        |q: DVec2, by: f64| (-by..=4.0 + by).contains(&q.x) && (-by..=3.0 + by).contains(&q.y);
    let handle = PointRef::Point(p);
    // Round and round, outside but for where the walls are nearest.
    let round = (0..120).map(|k| DVec2::new(2.0, 1.5) + DVec2::from_angle(0.1 * k as f64) * 1.9);
    let stopped = dragged(
        &mut sk,
        handle,
        round,
        |q| inside(q, 0.0),
        |sk| inside(sk.point_coords(handle), 1e-9),
    );
    assert!(stopped > 20, "{stopped}");
    // Into a corner, at once and from far away.
    let far = [(9.0, 8.0), (-5.0, 9.0), (2.0, 1.0)].map(DVec2::from);
    for (cursor, corner) in far.into_iter().zip([(4.0, 3.0), (0.0, 3.0), (2.0, 1.0)]) {
        let drag = sk.begin_drag(&[handle]);
        for _ in 0..12 {
            sk.drag_to(&drag, &[cursor.into()]);
        }
        sk.end_drag(drag);
        let at = sk.point_coords(handle);
        assert!(
            (at - DVec2::from(corner)).length() < 1e-2,
            "{at} not {corner:?}"
        );
    }
}

#[test]
fn a_dragged_link_stops_where_its_range_does_and_goes_on_round() {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    sk.fix_entity(a);
    let p = sk.add_point(2.0, 0.0);
    let link = sk.add_constraint(Constraint::point_distance(a, p, 2.0));
    sk.set_constraint_limits(link, Some((1.5, 2.5)));
    let reach = |k: usize| 2.0 + 1.2 * (0.11 * k as f64).sin();
    let path = (0..200).map(|k| DVec2::from_angle(0.04 * k as f64) * reach(k));
    let handle = PointRef::Point(p);
    let mut last = DVec2::new(2.0, 0.0);
    let turned = std::cell::Cell::new(0.0);
    let stopped = dragged(
        &mut sk,
        handle,
        path,
        |q| (1.5..=2.5).contains(&q.length()),
        |sk| {
            let at = sk.point_coords(handle);
            (1.5 - 1e-9..=2.5 + 1e-9).contains(&at.length())
        },
    );
    assert!(stopped > 50, "{stopped}");
    // Stopped, it still goes round with the cursor.
    let drag = sk.begin_drag(&[handle]);
    for k in 0..60 {
        let cursor = DVec2::from_angle(7.96 + 0.05 * k as f64) * 3.0;
        sk.drag_to(&drag, &[cursor.into()]);
        let at = sk.point_coords(handle);
        assert!(at.angle_to(cursor).abs() < 0.06, "{k}: {at} for {cursor}");
        turned.set(turned.get() + last.angle_to(at));
        last = at;
    }
    sk.end_drag(drag);
    assert!(turned.get() > 2.0, "{}", turned.get());
}

#[test]
fn a_dragged_point_stops_at_the_ends_of_its_curve_and_comes_back() {
    let mut sk = Sketch::new();
    let line = sk.add_line(-2.0, 0.0, 3.0, 1.0);
    let arc = sk.add_arc(0.0, 6.0, 2.0, 0.3, 2.5);
    let ellipse = sk.add_ellipse_arc((10.0, 0.0), (14.0, 0.0), 2.0, -1.0, 2.0);
    let spline = sk.add_spline(3, &[(0.0, -9.0), (1.0, -6.0), (4.0, -5.5), (6.0, -8.0)]);
    for (curve, start, end) in [
        (line, PointRef::LineStart(line), PointRef::LineEnd(line)),
        (arc, PointRef::ArcStart(arc), PointRef::ArcEnd(arc)),
        (
            ellipse,
            PointRef::ArcStart(ellipse),
            PointRef::ArcEnd(ellipse),
        ),
        (
            spline,
            PointRef::SplineStart(spline),
            PointRef::SplineEnd(spline),
        ),
    ] {
        sk.fix_entity(curve);
        let (start, end) = (sk.point_coords(start), sk.point_coords(end));
        let mut sk = sk.clone();
        let c = sk.add_contact(curve, start);
        let at = sk.point_coords(PointRef::OnCurve(c));
        let p = sk.add_point(at.x, at.y);
        let handle = PointRef::Point(p);
        sk.add_constraint(Coincident(PointRef::OnCurve(c), handle));
        sk.add_constraint(BetweenEnds(c));
        // Past one end along the tangent there, by way of the middle past the
        // other, and back; waiting a while at either, as a drag that is out of
        // reach closes in on the nearest point over a few frames.
        let on_curve = |t: f64| {
            let mut on = sk.clone();
            let mut params = on.params_snapshot();
            params[on.entities[c].param(0)] = t;
            on.set_params(params);
            on.point_coords(PointRef::OnCurve(c))
        };
        let [lo, hi] = [start, end].map(|at| {
            let mut on = sk.clone();
            let c = on.add_contact(curve, at);
            on.entity_params(c)[0]
        });
        let h = 1e-3 * (hi - lo);
        let before = start + (start - on_curve(lo + h)).normalize();
        let beyond = end + (end - on_curve(hi - h)).normalize();
        let middle = on_curve(0.5 * (lo + hi));
        let path: Vec<DVec2> = (0..=120)
            .map(|k| {
                let along = 1.5 * (PI * k as f64 / 60.0).cos().clamp(-0.67, 0.67);
                let past = if along > 0.0 { before } else { beyond };
                middle + (past - middle) * along.abs()
            })
            .collect();
        let on = |sk: &Sketch| sk.is_contact_between_ends(c);
        let what = format!("{:?}", sk.entities[curve].kind);
        let mut seen = Vec::new();
        let drag = sk.begin_drag(&[handle]);
        for cursor in path {
            let frame = sk.drag_to(&drag, &[cursor.into()]);
            assert_eq!(frame.status, SolveStatus::Converged, "{what}");
            assert!(on(&sk), "{what}");
            seen.push(sk.point_coords(handle));
        }
        let before = sk.params_snapshot();
        assert!(sk.end_drag(drag).converged);
        let moved = sk
            .params_snapshot()
            .iter()
            .zip(&before)
            .all(|(a, b)| (a - b).abs() < 1e-9);
        assert!(moved, "{what}");
        // To each end and no further, and it was not left standing there.
        let reached = |q: DVec2| seen.iter().any(|at| (*at - q).length() < 1e-6);
        assert!(reached(start) && reached(end), "{what}");
        let last = seen.last().unwrap();
        assert!((*last - start).length() < 1e-6, "{what}: {last}");
    }
}

#[test]
fn a_dragged_linkage_stops_where_its_angle_does() {
    // Two links whose elbow bends by half a radian at least.
    let mut sk = Sketch::new();
    let a = sk.add_line(0.0, 0.0, 3.0, 0.0);
    let hand = DVec2::new(3.0, 0.0) + DVec2::from_angle(1.0) * 2.0;
    let b = sk.add_line(3.0, 0.0, hand.x, hand.y);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(a), 0.0, 0.0));
    sk.add_constraint(Coincident(PointRef::LineEnd(a), PointRef::LineStart(b)));
    sk.add_constraint(LineLength {
        line: a,
        length: 3.0,
    });
    sk.add_constraint(LineLength {
        line: b,
        length: 2.0,
    });
    let elbow = sk.add_constraint(Angle {
        l1: a,
        l2: b,
        angle_rad: 1.0,
    });
    sk.set_constraint_limits(elbow, Some((0.5, 2.6)));
    let furthest = (13.0 + 12.0 * 0.5f64.cos()).sqrt();
    let path = (0..120).map(|k| {
        let k = k as f64;
        DVec2::from_angle(0.4 + 0.03 * k) * (4.0 + 1.5 * (0.09 * k).sin())
    });
    let stopped = dragged(
        &mut sk,
        PointRef::LineEnd(b),
        path,
        |q| q.length() < furthest - 0.1,
        |sk| (0.5 - 1e-9..=2.6 + 1e-9).contains(&sk.measure(elbow).unwrap()),
    );
    assert!(stopped > 10, "{stopped}");
}

#[test]
fn a_drag_leaves_the_limits_it_does_not_touch_alone() {
    // A line drawn past its range and not solved, away from what is dragged.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 0.0);
    let length = sk.add_constraint(LineLength { line, length: 4.0 });
    sk.set_constraint_limits(length, Some((1.0, 3.0)));
    let p = sk.add_point(0.0, 9.0);
    let q = sk.add_point(1.0, 9.0);
    sk.add_constraint(Constraint::point_distance(p, q, 1.0));
    let drag = sk.begin_drag(&[PointRef::Point(p)]);
    let frames = [0; 4].map(|_| sk.drag_to(&drag, &[(3.0, 8.0)]));
    assert!(frames[3].reached, "{frames:?}");
    assert_eq!(sk.measure(length), Some(4.0));
    assert!(sk.end_drag(drag).converged);
    assert_eq!(sk.measure(length), Some(3.0));
}

#[cfg(feature = "serde")]
#[test]
fn limits_are_stored_and_read_back() {
    let (mut sk, links, _) = chain(3, 7.2);
    sk.set_constraint_limits(links[0], Some((1.5, 2.2)));
    sk.set_constraint_limits(links[1], Some((0.0, FREE)));
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&text).unwrap();
    for (&link, range) in links
        .iter()
        .zip([Some((1.5, 2.2)), Some((0.0, FREE)), None])
    {
        assert_eq!(back.constraint_limits(link), range);
    }
    assert!(sk.solve().converged && back.solve().converged);
    assert_eq!(sk.params_snapshot(), back.params_snapshot());
    // A sketch stored before there were limits has none.
    let mut old: serde_json::Value = serde_json::from_str(&text).unwrap();
    assert!(old.as_object_mut().unwrap().remove("ranges").is_some());
    let old: Sketch = serde_json::from_value(old).unwrap();
    assert_eq!(old.constraint_limits(links[0]), None);
}
