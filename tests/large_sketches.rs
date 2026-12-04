//! Sketches whose geometry is all in one piece, and large (P7.4): what their
//! diagnosis says is what that of a small one like them does.

use glam::DVec3;
use rcad_gcs::constraint::Constraint::*;
use rcad_gcs::space3d::entity::SpacePointRef;
use rcad_gcs::space3d::{SpaceConstraint, SpaceEntityId, SpaceSketch};
use rcad_gcs::{
    Constraint, ConstraintStatus, EntityId, EntityStatus, Expr, Measure, Motion2, Motion3,
    PointRef, Sketch, Verdict,
};

/// Rectangles in a row, each with a corner a distance from one of the last: the
/// lines of each, and the constraint that gives the width of it.
fn row_of_rectangles(sk: &mut Sketch, count: usize) -> Vec<([EntityId; 4], usize)> {
    let mut out: Vec<([EntityId; 4], usize)> = Vec::new();
    for k in 0..count {
        let (x, y) = (10.0 * k as f64, (k % 3) as f64);
        let corners = [(x, y), (x + 8.0, y), (x + 8.0, y + 5.0), (x, y + 5.0)];
        let lines = [0, 1, 2, 3].map(|i| {
            let ((ax, ay), (bx, by)) = (corners[i], corners[(i + 1) % 4]);
            sk.add_line(ax, ay, bx, by)
        });
        for i in 0..4 {
            let next = PointRef::LineStart(lines[(i + 1) % 4]);
            sk.add_constraint(Coincident(PointRef::LineEnd(lines[i]), next));
            sk.add_constraint([Horizontal(lines[i]), Vertical(lines[i])][i % 2].clone());
        }
        let width = sk.add_constraint(length(lines[0], 8.0));
        let from = PointRef::LineStart(lines[0]);
        if let Some(&(last, _)) = out.last() {
            let to = PointRef::LineEnd(last[0]);
            let apart = (sk.point_coords(from) - sk.point_coords(to)).length();
            sk.add_constraint(Constraint::point_distance(from, to, apart));
        } else {
            sk.add_constraint(Constraint::fix_point(from, x, y));
        }
        out.push((lines, width));
    }
    out
}

fn length(line: EntityId, length: f64) -> Constraint {
    let ends = (PointRef::LineStart(line), PointRef::LineEnd(line));
    Constraint::point_distance(ends.0, ends.1, length)
}

/// A row of three is worked out by the dense factorisations, one of forty by the
/// sparse elimination.
#[test]
fn a_long_row_of_rectangles_is_as_free_as_a_short_one() {
    for count in [3, 40] {
        let mut sk = Sketch::new();
        let row = row_of_rectangles(&mut sk, count);
        // Every height, and where each is about the last.
        let free = (2 * count - 1) as i64;
        assert_eq!(sk.diagnose().dof, free);
        assert!(sk.diagnose().redundant.is_empty());
        let status = sk.status();
        let freedoms = sk.freedoms();
        for (k, &(lines, _)) in row.iter().enumerate() {
            for (i, line) in lines.into_iter().enumerate() {
                let held = k == 0 && i == 0;
                let moves = status.entities[line] == Some(EntityStatus::UnderDefined);
                assert_eq!(moves, !held, "{k} {i}");
                let motions = &freedoms[line].as_ref().unwrap().motions;
                // The first only grows. The next goes round the end of it, the one
                // after that (which stands as far up from it) the same way, and the
                // rest anywhere.
                let goes = [0, 1, 1].get(k).copied().unwrap_or(2);
                let want = match i {
                    0 => goes,
                    2 => (goes + 1).min(2),
                    _ => goes + 1,
                };
                assert_eq!(motions.len(), want, "{k} {i}: {motions:?}");
            }
        }
        let up = &freedoms[row[0].0[2]].as_ref().unwrap().motions;
        assert!(matches!(up[..], [Motion2::Translate { direction }]
            if direction.x.abs() < 1e-12 && direction.y.abs() > 0.999));

        let picked = sk.auto_dimensions(None);
        assert_eq!(picked.len() as i64, free);

        // Beside a line that has nothing to do with it.
        let mut sk = Sketch::new();
        let apart = sk.add_line(-20.0, 0.0, -10.0, 3.0);
        sk.add_constraint(length(apart, 10.0));
        let row = row_of_rectangles(&mut sk, count);
        let what_if = sk.what_if();
        let last = row[count - 1].0;
        for (candidate, verdict, removes) in [
            (Vertical(last[1]), Verdict::Redundant, 0),
            (length(last[2], 8.0), Verdict::Redundant, 0),
            (length(last[2], 8.5), Verdict::Conflicting, 0),
            (length(last[1], 5.0), Verdict::Independent, 1),
        ] {
            let added = what_if.would_add(&candidate);
            assert_eq!((added.verdict, added.removes), (verdict, removes));
        }
        let found = sk.sensitivities(&length(last[2], 8.0)).unwrap();
        assert_eq!(found.len(), 1);
        assert!(found[0].0 == row[count - 1].1 && (found[0].1 - 1.0).abs() < 1e-12);
    }
}

/// That what is said twice agrees is seen where nothing is solved yet, too: the
/// width of the last is to grow, by what the two that say it say alike, though
/// one says it three times as large.
#[test]
fn what_agrees_agrees_before_it_is_solved() {
    for count in [3, 40] {
        let mut sk = Sketch::new();
        let row = row_of_rectangles(&mut sk, count);
        let (wide, narrow) = (&row[count - 1], &row[count - 2]);
        assert!(sk.set_constraint_value(wide.1, 8.3));
        assert!(sk.set_constraint_value(narrow.1, 8.1));
        let ratio = |ratio| LengthRatio {
            l1: wide.0[0],
            l2: narrow.0[0],
            ratio,
        };
        // 3 · 8.1 − 8.3 is what a third line would have to be.
        let third = sk.add_line(0.0, 50.0, 8.0, 50.0);
        sk.add_constraint(Coincident(
            PointRef::LineStart(third),
            PointRef::LineEnd(row[0].0[2]),
        ));
        sk.add_constraint(length(third, 24.3));
        let repeats = sk.add_constraint(LengthRatio {
            l1: third,
            l2: narrow.0[0],
            ratio: 3.0,
        });
        let d = sk.diagnose();
        assert_eq!(d.dependency_groups.len(), 1, "{count}");
        assert!(d.conflicting.is_empty() && d.partially_redundant.is_empty());
        assert_eq!(d.redundant.len(), 1);
        assert!(d.dependency_groups[0].contains(&repeats));
        // 8.3 / 8.1 is not 1.1.
        let wrong = sk.add_constraint(ratio(1.1));
        let d = sk.diagnose();
        assert_eq!(d.dependency_groups.len(), 2);
        assert!(!d.conflicting.is_empty());
        assert_eq!(
            sk.status().constraints[wrong],
            ConstraintStatus::Conflicting
        );
    }
}

/// An entity that an equation lists but does not ask anything of where it
/// stands can do what it likes, with the rest held.
#[test]
fn what_is_listed_but_not_held_moves_on_its_own() {
    for count in [3, 40] {
        let mut sk = Sketch::new();
        let row = row_of_rectangles(&mut sk, count);
        let v = sk.add_variable(0.0);
        let width = row[count - 1].1;
        assert!(sk.set_constraint_expression(width, Some(8.0 + Expr::var(v).powi(2))));
        let of = sk.freedoms()[v].clone().unwrap();
        let value = Motion2::Resize {
            what: Measure::Value,
        };
        assert_eq!((of.motions, of.own), (vec![value.clone()], vec![value]));
    }
}

/// Parallel planes one over the other, askew in space: each a distance from a
/// point on the one below, which can go about in that. The second is not said to
/// be any distance from the first, and that goes through `held` points.
fn stack_of_planes(
    count: usize,
    held: usize,
) -> (SpaceSketch, Vec<(SpaceEntityId, SpaceEntityId)>) {
    let mut sk = SpaceSketch::new();
    let [n, a, b] = AXES;
    let mut out: Vec<(SpaceEntityId, SpaceEntityId)> = Vec::new();
    for k in 0..count {
        let d = 1.5 * k as f64;
        // (The sign of `d` is the one of the first that goes through its point.)
        let p = n * d + a * (k as f64 * 0.7).sin() + b * (k as f64 * 1.3).cos();
        let (plane, point) = (sk.add_plane(n.x, n.y, n.z, d), sk.add_point(p.x, p.y, p.z));
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: at(point),
            plane,
        });
        if let Some(&(below, on)) = out.last() {
            sk.add_constraint(SpaceConstraint::PlaneParallel(below, plane));
            if k != 1 {
                let distance = 1.5;
                sk.add_constraint(SpaceConstraint::PointPlaneDistance {
                    point: at(on),
                    plane,
                    distance,
                });
            }
        } else {
            for p in [DVec3::ZERO, a, b].into_iter().take(held) {
                let held = sk.add_point(p.x, p.y, p.z);
                sk.add_constraint(SpaceConstraint::fix_point(held, p.x, p.y, p.z));
                sk.add_constraint(SpaceConstraint::PointOnPlane {
                    point: at(held),
                    plane,
                });
            }
        }
        out.push((plane, point));
    }
    (sk, out)
}

/// The direction the planes face, and two across.
const AXES: [DVec3; 3] = [
    DVec3::new(0.48, -0.6, 0.64),
    DVec3::new(0.8, 0.0, -0.6),
    DVec3::new(0.36, 0.8, 0.48),
];

fn at(point: SpaceEntityId) -> SpacePointRef {
    SpacePointRef::Point(point)
}

#[test]
fn a_tall_stack_of_planes_is_as_free_as_a_low_one() {
    let [n, a, _] = AXES;
    for count in [4, 40] {
        let (mut sk, planes) = stack_of_planes(count, 3);
        assert!(sk.solve().converged);
        let d = sk.diagnose();
        // Every point in its plane, and all from the second on together.
        assert_eq!(d.dof, 2 * count as i64 + 1, "{d:?}");
        assert!(d.redundant.is_empty() && d.conflicting.is_empty());
        let freedoms = sk.freedoms();
        for (k, &(plane, point)) in planes.iter().enumerate() {
            let of = &freedoms[plane].as_ref().unwrap().motions;
            if k == 0 {
                assert!(of.is_empty(), "{of:?}");
            } else {
                assert!(
                    matches!(of[..], [Motion3::Translate { direction }]
                        if direction.dot(n).abs() > 1.0 - 1e-9),
                    "{k}: {of:?}"
                );
            }
            let of = &freedoms[point].as_ref().unwrap().motions;
            assert_eq!(of.len(), if k == 0 { 2 } else { 3 }, "{k}: {of:?}");
        }

        // With two points to go through it turns about the line of them, and
        // the others with it.
        let (mut sk, planes) = stack_of_planes(count, 2);
        assert!(sk.solve().converged);
        assert_eq!(sk.diagnose().dof, 2 * count as i64 + 2);
        let freedoms = sk.freedoms();
        let of = &freedoms[planes[0].0].as_ref().unwrap().motions;
        assert!(
            matches!(of[..], [Motion3::Rotate { axis, point }]
                if axis.dot(a).abs() > 1.0 - 1e-9 && point.cross(a).length() < 1e-9),
            "{of:?}"
        );
        for &(plane, _) in &planes[1..] {
            assert_eq!(freedoms[plane].as_ref().unwrap().motions.len(), 2);
        }
    }
}
