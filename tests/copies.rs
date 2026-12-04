//! Copies and rigid groups (P6.6).
//!
//! What a copy is made of is checked by its points: where the mirror, the move
//! or the turn puts those of the original, the copy has its own, wherever it
//! was drawn. What a rigid group is, by its shape: however it is held and
//! turned, every point of it is where the one turn of the shape puts it.

use std::f64::consts::TAU;

use glam::DVec2;
use rcad_gcs::constraint::Constraint::*;
use rcad_gcs::entity::{EntityId, EntityKind, PointRef};
use rcad_gcs::{
    By, Constraint, ConstraintStatus, EntityStatus, Expr, Motion2, Sketch, SketchError,
    SolveStatus, Spline, Verdict,
};

/// Numbers spread evenly over ±`by`, the same on every run.
struct Spread(u64);

impl Spread {
    fn within(&mut self, by: f64) -> f64 {
        let next = self.0.wrapping_mul(6364136223846793005);
        self.0 = next.wrapping_add(1442695040888963407);
        let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
        by * ((x >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
    }
}

const KINDS: [EntityKind; 7] = [
    EntityKind::Point,
    EntityKind::Line,
    EntityKind::Circle,
    EntityKind::Arc,
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
    EntityKind::Spline,
];

/// One of `kind`, of size `s`.
fn draw(sk: &mut Sketch, kind: EntityKind, s: f64) -> EntityId {
    let [p, q] = [(3.0, 1.0), (4.5, 1.6)].map(|(x, y)| DVec2::new(x, y) * s);
    match kind {
        EntityKind::Point => sk.add_point(p.x, p.y),
        EntityKind::Line => sk.add_line(p.x, p.y, q.x, q.y),
        EntityKind::Circle => sk.add_circle(p.x, p.y, 0.8 * s),
        EntityKind::Arc => sk.add_arc(p.x, p.y, 0.8 * s, 0.3, 2.0),
        EntityKind::Ellipse => sk.add_ellipse(p, q, 0.6 * s),
        EntityKind::EllipseArc => sk.add_ellipse_arc(p, q, 0.6 * s, 0.3, 2.0),
        _ => sk.add_spline(3, &[p, p + DVec2::Y * s, q, q - DVec2::Y * s, q * 1.3]),
    }
}

/// The points an entity is known by; its ends the other way round when it is a
/// `mirrored` arc.
fn points(sk: &Sketch, e: EntityId, mirrored: bool) -> Vec<DVec2> {
    use PointRef::*;
    let mut ends = [ArcStart(e), ArcEnd(e)];
    if mirrored {
        ends.reverse();
    }
    let refs = match sk.entities[e].kind {
        EntityKind::Point => vec![Point(e)],
        EntityKind::Line => vec![LineStart(e), LineEnd(e)],
        EntityKind::Circle => vec![Center(e)],
        EntityKind::Arc => vec![Center(e), ends[0], ends[1]],
        EntityKind::Ellipse => vec![Center(e), MajorEnd(e)],
        EntityKind::EllipseArc => vec![Center(e), MajorEnd(e), ends[0], ends[1]],
        _ => (0..5).map(|index| Control { spline: e, index }).collect(),
    };
    refs.into_iter().map(|p| sk.point_coords(p)).collect()
}

/// A copy drawn anywhere is put where the original's image is, and takes what
/// it is given with it.
#[test]
fn a_copy_is_the_image_of_its_original() {
    let mut g = Spread(3);
    for s in [1e-4, 1.0, 1e4] {
        for kind in KINDS {
            for way in 0..3 {
                for _ in 0..5 {
                    let mut sk = Sketch::new();
                    let guide = sk.add_line(0.0, -5.0 * s, 0.7 * s, 5.0 * s);
                    sk.fix_entity(guide);
                    let (from, to) = (PointRef::LineStart(guide), PointRef::LineEnd(guide));
                    let of = draw(&mut sk, kind, s);
                    let by = match way {
                        0 => By::Mirror(guide),
                        1 => By::Move {
                            from,
                            to,
                            times: 0.5,
                        },
                        _ => By::Turn {
                            about: from,
                            angle_rad: 2.0,
                        },
                    };
                    let (is, _) = sk.add_copy(of, by);
                    // Both are drawn somewhat elsewhere than they were.
                    let mut params = sk.params_snapshot();
                    for e in [of, is] {
                        let first = sk.entities[e].param(0);
                        for p in &mut params[first..first + sk.entities[e].param_count()] {
                            *p += if p.abs() > 0.1 * s {
                                g.within(0.2 * s)
                            } else {
                                0.0
                            };
                        }
                    }
                    sk.set_params(params);
                    let what = format!("{kind:?}, {by:?}, {s}");
                    let r = sk.solve();
                    assert!(r.converged, "{what}: {:?}", r.status);
                    assert!(r.iterations <= 12, "{what}: {}", r.iterations);
                    let (a, b) = (sk.point_coords(from), sk.point_coords(to));
                    let image = |p: DVec2| match way {
                        0 => {
                            let u = (b - a).normalize();
                            a * 2.0 + u * (2.0 * u.dot(p - a)) - p
                        }
                        1 => p + (b - a) * 0.5,
                        _ => a + DVec2::from_angle(2.0).rotate(p - a),
                    };
                    let pairs = points(&sk, of, false);
                    for (p, q) in pairs.into_iter().zip(points(&sk, is, way == 0)) {
                        let off = (image(p) - q).length() / s;
                        assert!(off < 1e-9, "{what}: {off}");
                    }
                    let d = sk.diagnose();
                    assert_eq!(d.dof as usize, sk.entity_params(of).len(), "{what}");
                    assert!(d.dependency_groups.is_empty(), "{what}");
                }
            }
        }
    }
}

/// `n` holes round a centre, `step` apart, the first of them on the x axis.
struct Holes {
    sk: Sketch,
    holes: Vec<EntityId>,
    copies: Vec<usize>,
    step: EntityId,
}

fn holes(n: usize) -> Holes {
    let mut sk = Sketch::new();
    let centre = sk.add_point(0.0, 0.0);
    sk.fix_entity(centre);
    let mut holes = vec![sk.add_circle(20.0, 0.0, 2.0)];
    let step = sk.add_variable(TAU / n as f64);
    let mut copies = Vec::new();
    for k in 1..n {
        let by = By::Turn {
            about: PointRef::Point(centre),
            angle_rad: TAU * k as f64 / n as f64,
        };
        let (hole, copy) = sk.add_copy(holes[0], by);
        assert!(sk.set_constraint_expression(copy, Some(Expr::var(step) * k as f64)));
        holes.push(hole);
        copies.push(copy);
    }
    Holes {
        sk,
        holes,
        copies,
        step,
    }
}

fn centre(sk: &Sketch, circle: EntityId) -> DVec2 {
    sk.point_coords(PointRef::Center(circle))
}

/// Whichever of a pattern is dimensioned, all of them go by it.
#[test]
fn a_pattern_goes_by_any_of_its_members() {
    let Holes {
        mut sk,
        holes,
        step,
        ..
    } = holes(6);
    sk.add_constraint(VariableValue {
        variable: step,
        value: TAU / 6.0,
    });
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 3);
    // The third has the size, the fifth the place.
    sk.add_constraint(Radius {
        circle: holes[2],
        radius: 1.5,
    });
    let turned = DVec2::from_angle(4.0 * TAU / 6.0);
    let at = turned * 18.0;
    let place = Constraint::fix_point(PointRef::Center(holes[4]), at.x, at.y);
    let place = sk.add_constraint(place);
    assert!(sk.solve().converged);
    for (k, &hole) in holes.iter().enumerate() {
        let want = DVec2::from_angle(k as f64 * TAU / 6.0) * 18.0;
        assert!((centre(&sk, hole) - want).length() < 1e-9, "{k}");
        assert!((sk.entity_params(hole)[2] - 1.5).abs() < 1e-9, "{k}");
    }
    assert_eq!(sk.dof(), 0);
    // One of them dragged takes the rest round and out.
    sk.remove_constraint(place);
    let drag = sk.begin_drag(&[PointRef::Center(holes[3])]);
    let cursor = DVec2::new(-19.0, 1.0);
    assert!(sk.drag_to(&drag, &[cursor.into()]).reached);
    sk.end_drag(drag);
    assert!((centre(&sk, holes[0]) + cursor).length() < 1e-6);
}

/// The angle of a pattern is a variable like any other: what one of its
/// members is held to gives it.
#[test]
fn the_step_of_a_pattern_is_found() {
    let Holes {
        mut sk,
        holes,
        copies,
        step,
    } = holes(5);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(holes[0]), 20.0, 0.0));
    sk.add_constraint(Constraint::distance_x(
        PointRef::Center(holes[2]),
        PointRef::Center(holes[0]),
        -20.0,
    ));
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Converged);
    // The third is straight up, so each is an eighth of a turn from the last.
    assert!((sk.entity_params(step)[0] - TAU / 8.0).abs() < 1e-9);
    assert!((centre(&sk, holes[4]) + DVec2::X * 20.0).length() < 1e-8);
    assert!((sk.measure(copies[3]).unwrap().abs() - TAU / 2.0).abs() < 1e-9);
    assert_eq!(sk.dof(), 1);
}

/// What a copy is made by follows from the copy, when that is what is given.
#[test]
fn a_mirror_is_found_between_two_things() {
    let mut sk = Sketch::new();
    let mirror = sk.add_line(0.2, -1.0, 0.0, 3.0);
    let arc = sk.add_arc(3.0, 1.0, 0.8, 0.3, 2.0);
    sk.fix_entity(arc);
    let (copy, _) = sk.add_copy(arc, By::Mirror(mirror));
    // The image in the line through (1, 0) and (2, 4).
    let (a, u) = (DVec2::new(1.0, 0.0), DVec2::new(1.0, 4.0).normalize());
    let image = |p: DVec2| a * 2.0 + u * (2.0 * u.dot(p - a)) - p;
    for (p, q) in [
        (PointRef::Center(arc), PointRef::Center(copy)),
        (PointRef::ArcStart(arc), PointRef::ArcEnd(copy)),
    ] {
        let at = image(sk.point_coords(p));
        sk.add_constraint(Constraint::fix_point(q, at.x, at.y));
    }
    assert!(sk.solve().converged);
    for p in [PointRef::LineStart(mirror), PointRef::LineEnd(mirror)] {
        let off = u.perp_dot(sk.point_coords(p) - a);
        assert!(off.abs() < 1e-8, "{off}");
    }
}

/// A row as far apart as a guide line is long, and one that divides it.
#[test]
fn a_row_goes_by_its_guide() {
    let mut sk = Sketch::new();
    let guide = sk.add_line(0.0, -2.0, 5.0, -2.0);
    let (from, to) = (PointRef::LineStart(guide), PointRef::LineEnd(guide));
    sk.add_constraint(Constraint::fix_point(from, 0.0, -2.0));
    let length = sk.add_constraint(LineLength {
        line: guide,
        length: 5.0,
    });
    let slope = sk.add_constraint(LineAngle {
        line: guide,
        angle_rad: 0.0,
    });
    let seed = sk.add_line(0.0, 0.0, 1.0, 2.0);
    sk.fix_entity(seed);
    let steps = [1.0, 2.0, -1.0, 0.25];
    let row = steps.map(|times| sk.add_copy(seed, By::Move { from, to, times }).0);
    sk.set_constraint_value(length, 4.0);
    sk.set_constraint_value(slope, 0.5);
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    for (times, line) in steps.into_iter().zip(row) {
        let by = DVec2::from_angle(0.5) * 4.0 * times;
        for (p, q) in points(&sk, seed, false)
            .into_iter()
            .zip(points(&sk, line, false))
        {
            assert!((p + by - q).length() < 1e-9, "{times}");
        }
    }
}

/// A group of `n` lines with an arc, an ellipse and a circle.
fn symbol(sk: &mut Sketch, n: usize) -> Vec<EntityId> {
    let mut group: Vec<EntityId> = (0..n)
        .map(|k| {
            let at = DVec2::from_angle(2.4 * k as f64) * (1.0 + (k as f64).sqrt());
            sk.add_line(at.x, at.y, at.x + 1.0, at.y - 0.5)
        })
        .collect();
    group.push(sk.add_arc(1.0, -2.0, 0.7, 0.2, 2.5));
    group.push(sk.add_ellipse_arc((2.0, 2.0), (3.0, 2.5), 0.4, 0.3, 4.0));
    group.push(sk.add_circle(-1.0, 1.0, 0.3));
    group
}

/// However far it is turned a group keeps its shape, and is not its mirror
/// image: held by a point near either end, and by a drag.
#[test]
fn a_group_moves_as_one() {
    for n in [1, 8, 60] {
        for turn in [0.2, 1.0, 2.0, 3.0, -2.5] {
            let mut sk = Sketch::new();
            let group = symbol(&mut sk, n);
            let shape: Vec<DVec2> = group.iter().flat_map(|&e| points(&sk, e, false)).collect();
            sk.add_rigid(&group);
            assert_eq!(sk.solve().iterations, 0);
            assert_eq!(sk.dof(), 3);
            let moved = |p: DVec2| DVec2::from_angle(turn).rotate(p) + DVec2::new(7.0, -4.0);
            let ends = [group[0], group[n - 1]].map(PointRef::LineEnd);
            let ends = if n == 1 {
                [PointRef::LineStart(group[0]), ends[1]]
            } else {
                ends
            };
            for p in ends {
                let at = moved(sk.point_coords(p));
                sk.add_constraint(Constraint::fix_point(p, at.x, at.y));
            }
            let r = sk.solve();
            // Two points say one number too many.
            assert!(r.converged, "{n}, {turn}: {:?}", r.status);
            let now = group.iter().flat_map(|&e| points(&sk, e, false));
            for (p, q) in shape.iter().zip(now) {
                let off = (moved(*p) - q).length();
                assert!(off < 1e-7, "{n}, {turn}: {off}");
            }
            assert!((sk.entity_params(group[n])[2] - 0.7).abs() < 1e-9);
            assert!((sk.entity_params(group[n + 2])[2] - 0.3).abs() < 1e-9);
        }
    }
}

#[test]
fn a_group_is_dragged_by_any_of_its_points() {
    // (A debug build checks the derivatives of every solve by differences.)
    let sizes: &[usize] = if cfg!(debug_assertions) {
        &[3, 40]
    } else {
        &[3, 60, 200]
    };
    for &n in sizes {
        let mut sk = Sketch::new();
        let group = symbol(&mut sk, n);
        sk.add_rigid(&group);
        let all = |sk: &Sketch| -> Vec<DVec2> {
            let points = group.iter().flat_map(|&e| points(sk, e, false));
            points.collect()
        };
        let before = all(&sk);
        for handle in [
            PointRef::LineEnd(group[n - 1]),
            PointRef::LineStart(group[0]),
        ] {
            let at = sk.point_coords(handle);
            let drag = sk.begin_drag(&[handle]);
            for k in 1..=10 {
                let cursor = at + DVec2::new(0.1, 0.04) * f64::from(k);
                let frame = sk.drag_to(&drag, &[cursor.into()]);
                assert!(frame.reached, "{n}, {k}: {frame:?}");
            }
            sk.end_drag(drag);
        }
        // It is the shape still: every distance from the first two.
        let after = all(&sk);
        for k in 2..after.len() {
            for j in 0..2 {
                let [then, now] = [&before, &after].map(|at| (at[k] - at[j]).length());
                assert!((then - now).abs() < 1e-7, "{n}, {k}: {then}, {now}");
            }
        }
    }
}

/// A group is a body to whatever asks: three freedoms, every entity of it
/// sliding and turning, dimensions inside it said already.
#[test]
fn a_group_is_a_body() {
    let mut sk = Sketch::new();
    let group = symbol(&mut sk, 4);
    let rigid = sk.add_rigid(&group);
    let status = sk.status();
    let free = |state: &Option<EntityStatus>| *state == Some(EntityStatus::UnderDefined);
    assert!(status.entities.iter().all(free));
    for (e, freedom) in sk.freedoms().into_iter().enumerate() {
        let freedom = freedom.unwrap();
        let slides = |m: &&Motion2| matches!(m, Motion2::Translate { .. });
        // A circle turned about its centre is the same.
        let turns = usize::from(sk.entities[e].kind != EntityKind::Circle);
        let count = freedom.motions.iter().filter(slides).count();
        assert_eq!((count, freedom.motions.len()), (2, 2 + turns), "{e}");
        assert!(freedom.own.is_empty(), "{e}");
    }
    let (p, q) = (PointRef::LineStart(group[0]), PointRef::LineEnd(group[3]));
    let mut apart = Constraint::point_distance(p, q, 1.0);
    let is = sk.measure_constraint(&apart).unwrap();
    apart.set_value(is);
    assert_eq!(sk.what_if().would_add(&apart).verdict, Verdict::Redundant);
    let wrong = sk.add_constraint(Constraint::point_distance(p, q, is + 1.0));
    assert!(!sk.solve().converged);
    assert_eq!(sk.conflicts()[0].constraints, [wrong, rigid]);
    sk.set_constraint_value(wrong, is);
    assert!(sk.solve().converged);
    let status = sk.status().constraints[wrong];
    assert_eq!(status, ConstraintStatus::Redundant);
    // Switched off, it is a drawing again.
    sk.remove_constraint(wrong);
    sk.set_constraint_enabled(rigid, false);
    let all: usize = group.iter().map(|&e| sk.entity_params(e).len()).sum();
    assert_eq!(sk.dof() as usize, all);
}

/// Two groups joined at a point and held at one of the first turn on it.
#[test]
fn groups_are_links() {
    let mut sk = Sketch::new();
    let [a, b] = [0.0, 5.0].map(|x| {
        let group = [
            sk.add_line(x, 0.0, x + 5.0, 0.0),
            sk.add_line(x + 5.0, 0.0, x + 2.0, 1.0),
            sk.add_circle(x + 2.0, 0.5, 0.2),
        ];
        sk.add_rigid(&group);
        group
    });
    let start = PointRef::LineStart(a[0]);
    sk.add_constraint(Constraint::fix_point(start, 0.0, 0.0));
    sk.add_constraint(Coincident(
        PointRef::LineEnd(a[0]),
        PointRef::LineStart(b[0]),
    ));
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 2);
    let tip = PointRef::LineEnd(b[0]);
    let at = DVec2::new(3.0, 7.0);
    sk.add_constraint(Constraint::fix_point(tip, at.x, at.y));
    let r = sk.solve();
    assert!(r.converged, "{:?}", r.status);
    assert!((sk.point_coords(tip) - at).length() < 1e-9);
    for link in [a, b] {
        let [p, q] = [PointRef::LineStart(link[0]), PointRef::LineEnd(link[0])];
        assert!(((sk.point_coords(p) - sk.point_coords(q)).length() - 5.0).abs() < 1e-9);
    }
}

#[test]
fn what_is_taken_out_of_a_group_leaves_the_rest_one() {
    let mut sk = Sketch::new();
    let group = symbol(&mut sk, 3);
    let rigid = sk.add_rigid(&group);
    assert!(sk.remove_entity(group[1]).is_empty());
    assert!(sk.remove_entity(group[3]).is_empty());
    assert_eq!(sk.validate(), Ok(()));
    assert_eq!(sk.solve().iterations, 0);
    assert_eq!(sk.dof(), 3);
    for &e in [&group[0], &group[2], &group[4]] {
        assert!(sk.remove_entity(e).is_empty());
    }
    // The last one, a circle, slides.
    assert_eq!(sk.dof(), 2);
    assert_eq!(sk.remove_entity(group[5]), [rigid]);
    // A copy goes with its original, or what it is made by.
    let mut sk = Sketch::new();
    let mirror = sk.add_line(0.0, 0.0, 0.0, 1.0);
    let point = sk.add_point(1.0, 0.0);
    let (copy, c) = sk.add_copy(point, By::Mirror(mirror));
    assert_eq!(sk.clone().remove_entity(point), [c]);
    assert_eq!(sk.remove_entity(mirror), [c]);
    assert!(!sk.is_entity_removed(copy));
}

#[test]
fn the_model_check_knows_what_does_not_fit() {
    let mut sk = Sketch::new();
    let [a, b] = [0.0, 3.0].map(|x| sk.add_line(x, 0.0, x + 1.0, 0.0));
    let circle = sk.add_circle(0.0, 2.0, 1.0);
    let arc = sk.add_arc(3.0, 2.0, 1.0, 0.0, 1.0);
    let [s, t] = [2, 3].map(|degree| {
        let spline = Spline::clamped(degree, 4);
        sk.add_nurbs(spline, &[(0.0, 5.0), (1.0, 6.0), (2.0, 5.0), (3.0, 6.0)])
    });
    let contact = sk.add_contact(a, (0.5, 0.0));
    let error = |c: Constraint| {
        let mut sk = sk.clone();
        sk.add_constraint(c);
        // It is no reason to panic.
        sk.solve();
        sk.validate().err()
    };
    let copy = |of, is| Copy {
        of,
        is,
        by: Box::new(By::Mirror(b)),
    };
    let misfit = |defect| {
        Some(vec![SketchError::Misfit {
            constraint: 0,
            defect,
        }])
    };
    let another = misfit("has a copy that is another curve than its original");
    assert_eq!(error(copy(circle, arc)), another);
    assert_eq!(error(copy(s, t)), another);
    let itself = misfit("makes an entity a copy of itself");
    assert_eq!(error(copy(circle, circle)), itself);
    assert_eq!(error(copy(a, b)), None);
    let rigid = |group: &[EntityId], shape: usize| Rigid {
        group: group.to_vec(),
        shape: vec![1.0; shape],
    };
    assert_eq!(error(rigid(&[a, circle], 7)), None);
    assert_eq!(
        error(rigid(&[a, circle], 6)),
        misfit("has a shape of another group")
    );
    let twice = misfit("has an entity twice in its group");
    assert_eq!(error(rigid(&[a, a], 8)), twice);
    for c in [copy(contact, contact), rigid(&[contact], 1)] {
        let found = error(c).unwrap();
        let wrong = |e: &SketchError| matches!(e, SketchError::WrongEntityKind { .. });
        assert!(found.iter().any(wrong), "{found:?}");
    }
    let mut endless = rigid(&[a], 4);
    if let Rigid { shape, .. } = &mut endless {
        shape[2] = f64::NAN;
    }
    let infinite = SketchError::NonFiniteValue { constraint: 0 };
    assert_eq!(error(endless), Some(vec![infinite]));
}

/// What a dimension of a copy depends on goes on to the angle it is turned by.
#[test]
fn the_angle_of_a_turn_is_a_dimension() {
    let Holes {
        mut sk,
        holes,
        copies,
        step,
    } = holes(4);
    let given = sk.add_constraint(VariableValue {
        variable: step,
        value: 0.7,
    });
    sk.add_constraint(Constraint::fix_point(PointRef::Center(holes[0]), 20.0, 0.0));
    assert!(sk.solve().converged);
    let (p, q) = (PointRef::Center(holes[2]), PointRef::Center(holes[0]));
    let by = sk
        .sensitivities(&Constraint::distance_y(p, q, 0.0))
        .unwrap();
    let of_step = by.iter().find(|&&(c, _)| c == given).unwrap().1;
    assert!(
        (of_step - 2.0 * 20.0 * 1.4_f64.cos()).abs() < 1e-6,
        "{of_step}"
    );
    // By itself it is driven like an angle between lines, but has no limits.
    assert!(sk.set_constraint_expression(copies[0], None));
    assert!(sk.set_constraint_value(copies[0], 3.0));
    assert!(sk.solve().converged);
    let want = DVec2::from_angle(3.0) * 20.0;
    assert!((centre(&sk, holes[1]) - want).length() < 1e-8);
    assert!((sk.measure(copies[0]).unwrap() - 3.0).abs() < 1e-9);
    assert!(!sk.set_constraint_limits(copies[0], Some((0.0, 1.0))));
}

#[cfg(feature = "serde")]
#[test]
fn copies_and_groups_are_stored_and_read_back() {
    let mut sk = Sketch::new();
    let group = symbol(&mut sk, 2);
    sk.add_rigid(&group);
    let guide = sk.add_line(0.0, -5.0, 1.0, 5.0);
    let (from, to) = (PointRef::LineStart(guide), PointRef::LineEnd(guide));
    let turn = By::Turn {
        about: from,
        angle_rad: 0.5,
    };
    let times = 2.5;
    for by in [By::Mirror(guide), By::Move { from, to, times }, turn] {
        sk.add_copy(group[2], by);
    }
    let json = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&json).unwrap();
    for sk in [&mut sk, &mut back] {
        sk.add_constraint(Constraint::fix_point(PointRef::Center(group[2]), 9.0, 9.0));
        assert!(sk.solve().converged);
    }
    // (A number comes back from this JSON within a rounding.)
    for (a, b) in back.params_snapshot().iter().zip(sk.params_snapshot()) {
        assert!((a - b).abs() < 1e-12, "{a}, {b}");
    }
}
