//! Offsets (P6.2).
//!
//! An offset is checked by the original alone: how far its points are from the
//! line or the circle that is an offset of, and on which side of the outline.

use std::f64::consts::{PI, TAU};

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, EntityKind, PointRef};
use gcs::{Constraint, EntityStatus, Expr, Sketch, SketchError, SolveStatus};
use glam::DVec2;

/// An outline with an arc of an ellipse that goes on from a line smoothly and
/// a spline that goes back from there in corners.
fn mixed(sk: &mut Sketch, s: f64) -> Pieces {
    let p = |x: f64, y: f64| DVec2::new(x, y) * s;
    let line = sk.add_line(-4.0 * s, 0.0, 0.0, 0.0);
    // A quarter from its minor end at the bottom to the major end on the right.
    let bend = sk.add_ellipse_arc(p(0.0, 3.0), p(5.0, 3.0), 3.0 * s, -0.5 * PI, 0.0);
    let controls = [(5.0, 3.0), (4.0, 6.0), (0.0, 4.0), (-2.0, 8.0), (-4.0, 5.0)];
    let top = sk.add_spline(3, &controls.map(|(x, y)| p(x, y)));
    let left = sk.add_line(-4.0 * s, 0.0, -4.0 * s, 5.0 * s);
    vec![(line, true), (bend, true), (top, true), (left, false)]
}

/// A piece of an outline that runs counter-clockwise or along +X, and whether
/// it runs the way the piece does.
type Pieces = Vec<(EntityId, bool)>;

/// A regular polygon of `n` sides and circumradius 10 `s`, with corners
/// rounded by a radius of `round` `s`, and every other line drawn backwards.
fn rounded(sk: &mut Sketch, n: usize, round: f64, s: f64) -> Pieces {
    let at = |k: usize| DVec2::from_angle(TAU * k as f64 / n as f64 + 0.3) * 10.0 * s;
    let half = PI / n as f64;
    let mut pieces = Vec::new();
    for k in 0..n {
        let (a, b) = (at(k), at(k + 1));
        let u = (b - a).normalize();
        let cut = round * s * half.tan();
        let (p, q) = (a + u * cut, b - u * cut);
        pieces.push(if k % 2 == 0 {
            (sk.add_line(p.x, p.y, q.x, q.y), true)
        } else {
            (sk.add_line(q.x, q.y, p.x, p.y), false)
        });
        if round > 0.0 {
            let m = q + u.perp() * round * s;
            let start = (-u.perp()).to_angle();
            let arc = sk.add_arc(m.x, m.y, round * s, start, start + 2.0 * half);
            pieces.push((arc, true));
        }
    }
    pieces
}

/// `n` corners with a line, an arc that bulges out and one that bulges in
/// between them in turn.
fn bulging(sk: &mut Sketch, n: usize, s: f64) -> Pieces {
    let at = |k: usize| DVec2::from_angle(TAU * k as f64 / n as f64 - 0.2) * 10.0 * s;
    let mut pieces = Vec::new();
    for k in 0..n {
        let (a, b) = (at(k), at(k + 1));
        // (An arc that bulges in starts where the outline comes to it last.)
        let (from, to) = if k % 3 == 2 { (b, a) } else { (a, b) };
        if k % 3 == 0 {
            pieces.push((sk.add_line(a.x, a.y, b.x, b.y), true));
            continue;
        }
        let half = 0.4_f64;
        let d = to - from;
        let r = 0.5 * d.length() / half.sin();
        let m = (from + to) * 0.5 + d.normalize().perp() * r * half.cos();
        let start = (from - m).to_angle();
        let arc = sk.add_arc(m.x, m.y, r, start, start + 2.0 * half);
        pieces.push((arc, k % 3 == 1));
    }
    pieces
}

/// A line, an arc to the left, one to the right and a line again, smooth all
/// along and open.
fn bent(sk: &mut Sketch, s: f64) -> Pieces {
    let line = sk.add_line(-5.0 * s, 0.0, 0.0, 0.0);
    let left = sk.add_arc(0.0, 4.0 * s, 4.0 * s, -0.5 * PI, 0.2);
    let u = DVec2::from_angle(0.2);
    let p = DVec2::new(0.0, 4.0 * s) + u * 4.0 * s;
    let m = p + u * 3.0 * s;
    let right = sk.add_arc(m.x, m.y, 3.0 * s, PI - 0.8, PI + 0.2);
    let v = DVec2::from_angle(PI - 0.8);
    let q = m + v * 3.0 * s;
    let end = q - v.perp() * 2.0 * s;
    let last = sk.add_line(end.x, end.y, q.x, q.y);
    vec![(line, true), (left, true), (right, false), (last, false)]
}

fn ends(sk: &Sketch, (id, forward): (EntityId, bool)) -> [DVec2; 2] {
    let refs = match sk.entities[id].kind {
        EntityKind::Line => [PointRef::LineStart(id), PointRef::LineEnd(id)],
        EntityKind::Spline => [PointRef::SplineStart(id), PointRef::SplineEnd(id)],
        _ => [PointRef::ArcStart(id), PointRef::ArcEnd(id)],
    };
    let [start, end] = refs.map(|p| sk.point_coords(p));
    if forward {
        [start, end]
    } else {
        [end, start]
    }
}

/// How far `p` is to the left of the outline that the piece is of: straight
/// across from its point at `t`, of a curve that is not a line or a circle.
fn left_of(sk: &Sketch, (id, forward): (EntityId, bool), p: DVec2, t: f64) -> f64 {
    let own = sk.entity_params(id);
    let kind = sk.entities[id].kind;
    let left = if kind == EntityKind::Line {
        let (a, b) = (DVec2::new(own[0], own[1]), DVec2::new(own[2], own[3]));
        (b - a).normalize().perp_dot(p - a)
    } else if matches!(kind, EntityKind::Circle | EntityKind::Arc) {
        own[2] - (p - DVec2::new(own[0], own[1])).length()
    } else {
        let mut sk = sk.clone();
        let foot = sk.add_contact(id, p);
        let mut at = |t: f64| {
            let mut params = sk.params_snapshot();
            params[sk.entities[foot].param(0)] = t;
            sk.set_params(params);
            sk.point_coords(PointRef::OnCurve(foot))
        };
        let (from, way) = (at(t), (at(t + 1e-5) - at(t - 1e-5)).normalize());
        let along = way.dot(p - from);
        assert!(along.abs() < 1e-8 * p.length(), "{along}");
        way.perp_dot(p - from)
    };
    if forward {
        left
    } else {
        -left
    }
}

/// Every piece is `d` to the left of its original, and ends where the next
/// begins.
fn check(sk: &Sketch, of: &Pieces, is: &[(EntityId, usize)], d: f64, closed: bool, s: f64) {
    let n = of.len();
    for (k, (&piece, &(id, _))) in of.iter().zip(is).enumerate() {
        let own = sk.entity_params(id);
        let [start, end] = [own.len() - 2, own.len() - 1].map(|k| own[k]);
        let at = if piece.1 { [start, end] } else { [end, start] };
        for (p, t) in ends(sk, (id, piece.1)).into_iter().zip(at) {
            let off = left_of(sk, piece, p, t) - d;
            assert!(off.abs() < 1e-9 * s, "piece {k}: {off}");
        }
        if closed || k + 1 < n {
            let next = (is[(k + 1) % n].0, of[(k + 1) % n].1);
            let gap = ends(sk, (id, piece.1))[1].distance(ends(sk, next)[0]);
            assert!(gap < 1e-9 * s, "after piece {k}: {gap}");
        }
    }
}

type Draw = Box<dyn Fn(&mut Sketch) -> Pieces>;

/// The outlines at a size, whether each is closed, and distances there is
/// something left at.
fn outlines(s: f64) -> Vec<(&'static str, Draw, bool, [f64; 4])> {
    vec![
        (
            "triangle",
            Box::new(move |sk| rounded(sk, 3, 0.0, s)),
            true,
            [1.0, -6.0, 4.0, 0.0],
        ),
        (
            "rectangle",
            Box::new(move |sk| rounded(sk, 4, 0.0, s)),
            true,
            [2.0, -2.0, 5.0, 0.1],
        ),
        (
            "round",
            Box::new(move |sk| rounded(sk, 4, 2.0, s)),
            true,
            [1.0, -3.0, 1.9, -0.1],
        ),
        (
            "rounder",
            Box::new(move |sk| rounded(sk, 7, 1.0, s)),
            true,
            [0.5, 0.9, -4.0, 0.0],
        ),
        (
            "bulging",
            Box::new(move |sk| bulging(sk, 6, s)),
            true,
            [0.5, -0.5, 1.0, -1.0],
        ),
        (
            "bent",
            Box::new(move |sk| bent(sk, s)),
            false,
            [1.0, -2.0, 3.0, -2.9],
        ),
        (
            "mixed",
            Box::new(move |sk| mixed(sk, s)),
            true,
            [0.3, -0.3, 0.5, -1.0],
        ),
    ]
}

/// The offset of an outline is drawn where it belongs, adds no freedom and no
/// redundancy, and goes to any distance in an iteration or two a piece.
#[test]
fn an_outline_has_an_offset_at_any_distance() {
    for s in [1e-4, 1.0, 1e4] {
        for (name, draw, closed, distances) in outlines(s) {
            for held in [true, false] {
                let mut sk = Sketch::new();
                let of = draw(&mut sk);
                let ids: Vec<EntityId> = of.iter().map(|&(id, _)| id).collect();
                if held {
                    ids.iter().for_each(|&id| {
                        sk.fix_entity(id);
                    });
                }
                let own = sk.dof();
                let by = sk.add_variable(distances[0] * s);
                let given = sk.add_constraint(VariableValue {
                    variable: by,
                    value: distances[0] * s,
                });
                let is = sk.add_offset(&ids, Expr::var(by));
                assert_eq!(sk.solve().iterations, 0, "{name}, {s}");
                check(&sk, &of, &is, distances[0] * s, closed, s);
                let d = sk.diagnose();
                assert_eq!(d.dof, own, "{name}, {s}");
                assert!(d.dependency_groups.is_empty(), "{name}, {s}");
                for to in distances {
                    sk.set_constraint_value(given, to * s);
                    let drawn = sk.params_snapshot();
                    let r = sk.solve();
                    // A free outline could only meet an offset further in than
                    // its corners are round by shrinking them to nothing: the
                    // corners are what was drawn, so that is refused, and they
                    // are as they were.
                    if !held && r.status == SolveStatus::Stalled {
                        for &(id, _) in &of {
                            if sk.entities[id].kind == EntityKind::Arc {
                                let at = sk.entity_param_range(id).start + 2;
                                assert_eq!(
                                    sk.params_snapshot()[at],
                                    drawn[at],
                                    "{name}, {s}, {to}"
                                );
                            }
                        }
                        continue;
                    }
                    // At 1e4 the tolerance asks for about what the numbers
                    // hold: an arc of radius 1.3e5 places its ends to some
                    // 6e-11, and a solve can end a step short of 1e-10 there
                    // (the bulging one 0.5 in did once an arc's ends were
                    // weighed by the length they sweep, C-74), which is
                    // converged too.
                    let to_precision = s > 1.0 && r.status == SolveStatus::ConvergedToPrecision;
                    assert!(
                        r.status == SolveStatus::Converged || to_precision,
                        "{name}, {s}, {to}: {r:?}"
                    );
                    assert!(r.iterations <= 5 * of.len(), "{name}, {to}: {r:?}");
                    // (An outline that is free can come to meet its offset.)
                    if held {
                        check(&sk, &of, &is, to * s, closed, s);
                    }
                }
            }
        }
    }
}

/// A rounded rectangle, all of it dimensioned but for what `left` is.
struct Plate {
    sk: Sketch,
    /// Bottom, right, top, left, and the corners after each.
    sides: [EntityId; 4],
    corners: [EntityId; 4],
    width: usize,
}

fn plate() -> Plate {
    let mut sk = Sketch::new();
    let sides = [
        sk.add_line(2.0, 0.0, 18.0, 0.0),
        sk.add_line(20.0, 2.0, 20.0, 8.0),
        sk.add_line(18.0, 10.0, 2.0, 10.0),
        sk.add_line(0.0, 8.0, 0.0, 2.0),
    ];
    let corners = [(18.0, 2.0), (18.0, 8.0), (2.0, 8.0), (2.0, 2.0)];
    let mut k = -1.0;
    let corners = corners.map(|(x, y)| {
        k += 1.0;
        sk.add_arc(x, y, 2.0, (k - 1.0) * 0.5 * PI, k * 0.5 * PI)
    });
    for k in 0..4 {
        let (line, arc, next) = (sides[k], corners[k], sides[(k + 1) % 4]);
        for (p, q) in [
            (PointRef::LineEnd(line), PointRef::ArcStart(arc)),
            (PointRef::ArcEnd(arc), PointRef::LineStart(next)),
        ] {
            sk.add_constraint(Coincident(p, q));
            sk.add_constraint(TangentAt { a: p, b: q });
        }
        if k > 0 {
            sk.add_constraint(EqualRadius(corners[0], arc));
        }
    }
    sk.add_constraint(Horizontal(sides[0]));
    sk.add_constraint(Vertical(sides[1]));
    sk.add_constraint(Horizontal(sides[2]));
    sk.add_constraint(Vertical(sides[3]));
    let start = PointRef::LineStart(sides[0]);
    sk.add_constraint(Constraint::fix_point(start, 2.0, 0.0));
    let width = sk.add_constraint(PointLineDistance {
        point: PointRef::LineStart(sides[3]),
        line: sides[1],
        distance: 20.0,
    });
    sk.add_constraint(PointLineDistance {
        point: PointRef::LineStart(sides[2]),
        line: sides[0],
        distance: 10.0,
    });
    Plate {
        sk,
        sides,
        corners,
        width,
    }
}

impl Plate {
    fn outline(&self) -> Vec<EntityId> {
        (self.sides.iter().zip(&self.corners))
            .flat_map(|(&line, &arc)| [line, arc])
            .collect()
    }
}

/// The offset follows the outline, and the outline a dimension of the offset.
#[test]
fn either_gives_the_other() {
    let Plate { mut sk, .. } = plate();
    // The corners are what is not said.
    assert_eq!(sk.dof(), 1);
    let p = plate();
    let wall = sk.add_variable(1.5);
    let given = sk.add_constraint(VariableValue {
        variable: wall,
        value: 1.5,
    });
    let is = sk.add_offset(&p.outline(), Expr::var(wall));
    let d = sk.diagnose();
    assert_eq!((d.dof, d.dependency_groups.len()), (1, 0));
    // The radius is given inside.
    let inside = sk.add_constraint(Radius {
        circle: is[1].0,
        radius: 1.0,
    });
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    for corner in p.corners {
        assert!((sk.entity_params(corner)[2] - 2.5).abs() < 1e-9);
    }
    sk.set_constraint_value(p.width, 30.0);
    sk.set_constraint_value(given, 2.0);
    assert_eq!(sk.solve().status, SolveStatus::Converged);
    let right = sk.point_coords(PointRef::LineStart(is[2].0));
    let left = sk.point_coords(PointRef::LineStart(is[6].0));
    assert!((right.x - left.x - 26.0).abs() < 1e-9, "{right} {left}");
    assert!((sk.entity_params(p.corners[2])[2] - 3.0).abs() < 1e-9);
    let round = sk.status();
    let well = |id: &EntityId| round.entities[*id] == Some(EntityStatus::WellDefined);
    assert!(p.outline().iter().all(well));
    assert!(is.iter().all(|(id, _)| well(id)));
    // Both radii given, the wall is what comes between them.
    sk.set_constraint_enabled(given, false);
    let outside = sk.add_constraint(Radius {
        circle: p.corners[0],
        radius: 4.0,
    });
    assert!(sk.solve().converged);
    assert!((sk.entity_params(wall)[0] - 3.0).abs() < 1e-9);
    // And given as well, it is one too many: any of the three.
    sk.set_constraint_enabled(given, true);
    sk.set_constraint_value(given, 2.0);
    assert!(!sk.solve().converged);
    let conflict = &sk.conflicts()[0].constraints;
    for c in [given, inside, outside] {
        assert!(conflict.contains(&c), "{conflict:?}");
    }
}

#[test]
fn what_an_offset_is_by_is_a_dimension() {
    let p = plate();
    let mut sk = p.sk.clone();
    sk.add_constraint(Radius {
        circle: p.corners[0],
        radius: 2.0,
    });
    let wall = sk.add_variable(0.0);
    // Given, and not solved for yet.
    let given = sk.add_constraint(VariableValue {
        variable: wall,
        value: 1.5,
    });
    let is = sk.add_offset(&p.outline(), Expr::var(wall));
    assert!((sk.entity_params(is[1].0)[2] - 0.5).abs() < 1e-12);
    assert!(sk.solve().converged);
    // How high the inside is goes down by two of the wall.
    let high = Constraint::distance_y(
        PointRef::LineStart(is[4].0),
        PointRef::LineStart(is[0].0),
        0.0,
    );
    assert!((sk.measure_constraint(&high).unwrap() - 7.0).abs() < 1e-9);
    let by = sk.sensitivities(&high).unwrap();
    let of_wall = by.iter().find(|&&(c, _)| c == given).unwrap().1;
    assert!((of_wall + 2.0).abs() < 1e-9, "{of_wall}");
    for &(_, c) in &is {
        assert!((sk.measure(c).unwrap() - 1.5).abs() < 1e-9);
        assert_eq!(sk.constraint_value(c), Some(1.5));
        // Its own expression is what drives it, and it has no limits.
        assert!(!sk.set_constraint_value(c, 1.0));
        assert!(!sk.set_constraint_limits(c, Some((0.0, 1.0))));
    }
    // A number is one for each, and each can be another.
    let mut sk = p.sk.clone();
    sk.add_constraint(Radius {
        circle: p.corners[0],
        radius: 2.0,
    });
    let outline = [p.sides[0]];
    let [(line, c)] = sk.add_offset(&outline, 3.0)[..] else {
        panic!("one of one");
    };
    assert_eq!(sk.point_coords(PointRef::LineEnd(line)).y, 3.0);
    assert!(sk.set_constraint_value(c, -4.0));
    assert!(sk.solve().converged);
    let [a, b] = [PointRef::LineStart(line), PointRef::LineEnd(line)].map(|p| sk.point_coords(p));
    // By itself it ends opposite at both ends.
    assert!((a - DVec2::new(2.0, -4.0)).length() < 1e-9);
    assert!((b - DVec2::new(18.0, -4.0)).length() < 1e-9);
}

/// A piece that the offset goes in further than there is of it.
#[test]
fn a_piece_that_is_gone_is_told() {
    let gone = |draw: &dyn Fn(&mut Sketch) -> Pieces, from: f64, to: f64| {
        let mut sk = Sketch::new();
        let of = draw(&mut sk);
        let ids: Vec<EntityId> = of.iter().map(|&(id, _)| id).collect();
        ids.iter().for_each(|&id| {
            sk.fix_entity(id);
        });
        let by = sk.add_variable(from);
        let given = sk.add_constraint(VariableValue {
            variable: by,
            value: from,
        });
        sk.add_offset(&ids, Expr::var(by));
        assert_eq!(sk.solve().status, SolveStatus::Converged);
        sk.set_constraint_value(given, to);
        sk.solve().status
    };
    // Corners of a radius of 2, a square 5√2 from its middle.
    let round = |sk: &mut Sketch| rounded(sk, 4, 2.0, 1.0);
    assert_eq!(gone(&round, 1.0, 1.9), SolveStatus::Converged);
    assert_eq!(gone(&round, 1.0, 2.1), SolveStatus::BranchFlip);
    let square = |sk: &mut Sketch| rounded(sk, 4, 0.0, 1.0);
    assert_eq!(gone(&square, 1.0, 7.0), SolveStatus::Converged);
    assert_eq!(gone(&square, 1.0, 7.2), SolveStatus::BranchFlip);
    let circle = |sk: &mut Sketch| vec![(sk.add_circle(1.0, 2.0, 3.0), true)];
    assert_eq!(gone(&circle, -9.0, 2.9), SolveStatus::Converged);
    assert_eq!(gone(&circle, 1.0, 3.1), SolveStatus::BranchFlip);
    // An arc over two slopes, which meet below it from a distance of
    // 2 / (√2 − 1) on: there is some of its radius left, and of them.
    let roof = |sk: &mut Sketch| {
        let up = sk.add_line(-6.0, 1.0, -3.0, 4.0);
        let arc = sk.add_arc(0.0, 0.0, 5.0, 4.0_f64.atan2(3.0), 4.0_f64.atan2(-3.0));
        let down = sk.add_line(3.0, 4.0, 6.0, 1.0);
        vec![(up, true), (arc, false), (down, true)]
    };
    assert_eq!(gone(&roof, -1.0, -4.8), SolveStatus::Converged);
    assert_eq!(gone(&roof, -1.0, -4.9), SolveStatus::BranchFlip);
    // A flat spline over steeper ones.
    let tower = |sk: &mut Sketch| {
        let up = sk.add_line(-6.0, 0.0, -1.0, 10.0);
        let top = sk.add_spline(2, &[(-1.0, 10.0), (0.0, 10.2), (1.0, 10.0)]);
        let down = sk.add_line(1.0, 10.0, 6.0, 0.0);
        vec![(up, true), (top, true), (down, true)]
    };
    assert_eq!(gone(&tower, -0.1, -1.5), SolveStatus::Converged);
    assert_eq!(gone(&tower, -0.1, -2.0), SolveStatus::BranchFlip);
}

/// An end of an offset is the end it says, at the turn it is drawn at.
#[test]
fn an_end_that_is_opposite_is_that_end() {
    let mut sk = Sketch::new();
    let arc = sk.add_ellipse_arc((0.0, 0.0), (5.0, 1.0), 3.0, 0.3, 2.0);
    let controls = [(9.0, 0.0), (10.0, 2.0), (12.0, 2.0), (13.0, 0.0)];
    let spline = sk.add_spline(3, &controls);
    for (of, turn) in [(arc, TAU), (spline, 0.0)] {
        sk.fix_entity(of);
        for opposite in [[true, false], [false, true], [true, true]] {
            let is = sk.add_offset_curve(of, 0.2);
            let drawn = sk.entity_params(is).to_vec();
            let mut params = sk.params_snapshot();
            let first = sk.entities[is].param(0);
            params[first + 1] = drawn[1] + turn + 0.1;
            params[first + 2] = drawn[2] + turn - 0.1;
            sk.set_params(params);
            sk.add_constraint(Offset {
                of,
                is,
                distance: 0.5,
                opposite,
            });
            assert!(sk.solve().converged);
            let own = sk.entity_params(is);
            let off = [0.1, -0.1].map(|off| off + turn);
            for k in 0..2 {
                let want = drawn[k + 1] + if opposite[k] { turn } else { off[k] };
                assert!((own[k + 1] - want).abs() < 1e-9, "{opposite:?}: {own:?}");
            }
            assert!((own[0] - 0.5).abs() < 1e-12);
        }
    }
}

/// What holds a point on an offset holds the curve that is of.
#[test]
fn what_is_on_an_offset_is_of_its_curve() {
    let mut sk = Sketch::new();
    let ellipse = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 3.0);
    let is = sk.add_offset_curve(ellipse, -1.0);
    let touch = sk.add_contact(is, (0.0, 4.0));
    let level = sk.add_point(-9.0, 4.0);
    sk.fix_entity(level);
    let held = HorizontalPoints(PointRef::OnCurve(touch), PointRef::Point(level));
    sk.add_constraint(held.clone());
    assert_eq!(
        sk.status().entities[ellipse],
        Some(EntityStatus::UnderDefined)
    );
    sk.add_constraint(held);
    let status = sk.status().entities;
    for e in [ellipse, is, touch] {
        assert_eq!(status[e], Some(EntityStatus::OverDefined), "{e}");
    }
}

/// Drifted by so much, an offset of any size has ends that far from where they
/// were.
#[test]
fn the_ends_of_an_offset_drift_by_lengths() {
    let mut sk = Sketch::new();
    let controls = [(0.0, 0.0), (1e3, 2e3), (2e3, 2e3), (3e3, 0.0)];
    let spline = sk.add_spline(3, &controls);
    sk.fix_entity(spline);
    let is = sk.add_offset_curve(spline, 100.0);
    let ends = [PointRef::ArcStart(is), PointRef::ArcEnd(is)];
    let before = ends.map(|p| sk.point_coords(p));
    sk.drift_free_params(1.0, 3);
    for (p, was) in ends.into_iter().zip(before) {
        let off = (sk.point_coords(p) - was).length();
        assert!(off > 1e-3 && off < 1.5, "{off}");
    }
}

/// What the outline is to be, its constraints say before it is.
#[test]
fn an_outline_is_offset_before_it_is_solved() {
    let mut sk = Sketch::new();
    // Up, round to the right and down, and back along the bottom: drawn with
    // gaps, at angles, and some of it backwards.
    let up = sk.add_line(0.1, 5.2, 0.0, 0.0);
    let first = sk.add_arc(2.0, 5.0, 2.1, 0.5 * PI, PI + 0.1);
    let second = sk.add_arc(2.0, 6.0, 1.0, 0.1, 0.5 * PI - 0.1);
    let down = sk.add_line(3.0, 5.9, 3.1, 0.1);
    let bottom = sk.add_line(0.1, 0.0, 3.0, 0.1);
    let corners = [(0.0, 0.0), (3.0, 0.0)];
    let joints = [
        (PointRef::LineStart(up), PointRef::ArcEnd(first)),
        (PointRef::ArcStart(first), PointRef::ArcEnd(second)),
        (PointRef::ArcStart(second), PointRef::LineStart(down)),
        (PointRef::LineEnd(down), PointRef::LineEnd(bottom)),
        (PointRef::LineStart(bottom), PointRef::LineEnd(up)),
    ];
    for (p, q) in joints {
        sk.add_constraint(Coincident(p, q));
    }
    sk.add_constraint(TangentAt {
        a: PointRef::LineStart(up),
        b: PointRef::ArcEnd(first),
    });
    sk.add_constraint(CircleCircleTangent {
        c1: first,
        c2: second,
        external: false,
    });
    sk.add_constraint(Tangent {
        circle: second,
        line: down,
    });
    for (p, (x, y)) in [PointRef::LineEnd(up), PointRef::LineEnd(down)]
        .into_iter()
        .zip(corners)
    {
        sk.add_constraint(Constraint::fix_point(p, x, y));
    }
    let before = sk.constraints().len();
    let outline = [up, first, second, down, bottom];
    let is = sk.add_offset(&outline, -0.5);
    let ends: Vec<[bool; 2]> = (is.iter())
        .map(|&(_, c)| match sk.constraints()[c] {
            Offset { opposite, .. } => opposite,
            _ => panic!("no offset"),
        })
        .collect();
    // The two corners are at the bottom, where the lines up and down end.
    let [both, start, none] = [[true, true], [true, false], [false, false]];
    assert_eq!(ends, [start, both, both, start, none]);
    assert_eq!(sk.constraints().len() - before, 5 + 2);
}

/// Dragged by a corner of its offset the outline goes along, the wall as
/// thick as it was.
#[test]
fn an_outline_is_dragged_by_its_offset() {
    let mut sk = Sketch::new();
    let at = [(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)];
    let sides = [0, 1, 2, 3].map(|k| {
        let (p, q) = (at[k], at[(k + 1) % 4]);
        sk.add_line(p.0, p.1, q.0, q.1)
    });
    for k in 0..4 {
        let next = PointRef::LineStart(sides[(k + 1) % 4]);
        sk.add_constraint(Coincident(PointRef::LineEnd(sides[k]), next));
        sk.add_constraint([Horizontal(sides[k]), Vertical(sides[k])][k % 2].clone());
    }
    let start = PointRef::LineStart(sides[0]);
    sk.add_constraint(Constraint::fix_point(start, 0.0, 0.0));
    let is = sk.add_offset(&sides, -1.0);
    assert_eq!(sk.dof(), 2);
    let corner = PointRef::LineEnd(is[1].0);
    assert_eq!(sk.point_coords(corner), DVec2::new(11.0, 7.0));
    let drag = sk.begin_drag(&[corner]);
    for k in 1..=20 {
        let cursor = DVec2::new(11.0, 7.0) + DVec2::new(0.3, 0.1) * f64::from(k);
        assert!(sk.drag_to(&drag, &[cursor.into()]).reached, "{k}");
    }
    sk.end_drag(drag);
    let opposite = sk.point_coords(PointRef::LineEnd(sides[1]));
    let off = opposite - DVec2::new(16.0, 8.0);
    // (As near as a drag calls arrived.)
    assert!(off.length() < 1e-7, "{off}");
}

#[test]
fn what_is_no_outline_is_offset_one_by_one() {
    let mut sk = Sketch::new();
    let apart = [
        sk.add_line(0.0, 0.0, 4.0, 0.0),
        sk.add_line(4.1, 0.0, 4.0, 5.0),
        sk.add_circle(9.0, 9.0, 2.0),
        sk.add_arc(0.0, 9.0, 2.0, 1.0, 2.0),
    ];
    let before = sk.constraints().len();
    let is = sk.add_offset(&apart, 0.5);
    // No corner between any of them.
    assert_eq!(sk.constraints().len() - before, 4);
    let opposite = |c: &Constraint| matches!(c, Offset { opposite, .. } if *opposite == [true; 2]);
    assert!(sk.constraints().iter().all(opposite));
    assert_eq!(
        sk.entity_params(is[1].0)[0],
        sk.entity_params(apart[1])[0] - {
            let u = DVec2::new(-0.1, 5.0).normalize();
            0.5 * u.y
        }
    );
    assert_eq!(sk.entity_params(is[2].0)[2], 1.5);
    assert_eq!(sk.solve().iterations, 0);
    assert!(sk.add_offset(&[], 1.0).is_empty());
    // Back the way it came: there is nowhere for the two to meet.
    let mut sk = Sketch::new();
    let back = [
        sk.add_line(0.0, 0.0, 4.0, 0.0),
        sk.add_line(4.0, 0.0, 1.0, 0.0),
    ];
    sk.add_offset(&back, 0.5);
    assert_eq!(sk.constraints().len(), 2);
    assert_eq!(sk.solve().iterations, 0);
    // Two halves of a circle, and one arc with a chord drawn either way.
    for chord in [false, true] {
        let mut sk = Sketch::new();
        let half = sk.add_arc(0.0, 0.0, 5.0, 0.0, PI);
        let other = if chord {
            sk.add_line(5.0, 0.0, -5.0, 0.0)
        } else {
            sk.add_arc(0.0, 0.0, 5.0, PI, TAU)
        };
        let of = vec![(half, true), (other, !chord)];
        of.iter().for_each(|&(id, _)| {
            sk.fix_entity(id);
        });
        let is = sk.add_offset(&[half, other], 1.0);
        assert_eq!(sk.solve().iterations, 0);
        check(&sk, &of, &is, 1.0, true, 1.0);
        let corners = if chord { 2 } else { 0 };
        assert_eq!(sk.constraints().len(), 2 + corners);
    }
}

/// Any curve that has no offset of its own kind, with a contact on either of
/// them next to a point, and how far apart those are.
#[test]
fn the_offset_of_a_curve_is_a_curve() {
    let mut sk = Sketch::new();
    let controls = [(0.0, 0.0), (2.0, 3.0), (5.0, 1.0), (8.0, 3.0), (9.0, 0.0)];
    let curves = [
        sk.add_ellipse((0.0, -9.0), (5.0, -8.0), 3.0),
        sk.add_ellipse_arc((20.0, 0.0), (25.0, 1.0), 3.0, 0.3, 2.5),
        sk.add_spline(3, &controls),
    ];
    for of in curves {
        sk.fix_entity(of);
    }
    let by = sk.add_variable(0.4);
    let given = sk.add_constraint(VariableValue {
        variable: by,
        value: 0.4,
    });
    for of in curves {
        let [(is, c)] = sk.add_offset(&[of], Expr::var(by))[..] else {
            panic!("one of one");
        };
        assert_eq!(sk.entities[is].kind, EntityKind::Offset);
        assert_eq!(sk.entities[is].on, Some(of));
        // A point that slides along it, held to a height, and one on the
        // original straight below.
        let near = sk.point_coords(PointRef::ArcStart(is));
        let (p, q) = (sk.add_contact(is, near), sk.add_contact(of, near));
        sk.add_constraint(Constraint::distance_x(
            PointRef::OnCurve(p),
            PointRef::ArcStart(is),
            -0.5,
        ));
        let across = sk.add_line(near.x, near.y, near.x, near.y - 0.4);
        for (end, at) in [
            (PointRef::LineStart(across), p),
            (PointRef::LineEnd(across), q),
        ] {
            sk.add_constraint(Coincident(end, PointRef::OnCurve(at)));
        }
        sk.add_constraint(NormalAt {
            a: PointRef::OnCurve(q),
            b: PointRef::LineStart(across),
        });
        for to in [0.4, -0.7, 0.2, -1.5] {
            sk.set_constraint_value(given, to);
            let r = sk.solve();
            assert!(r.converged, "{of}, {to}: {:?}", r.status);
            assert!((sk.measure(c).unwrap() - to).abs() < 1e-12);
            let ends = [PointRef::LineStart(across), PointRef::LineEnd(across)];
            let ends = ends.map(|p| sk.point_coords(p));
            let length = (ends[0] - ends[1]).length();
            assert!((length - f64::abs(to)).abs() < 1e-9, "{of}, {to}: {length}");
        }
        sk.set_constraint_value(given, 0.4);
        assert!(sk.solve().converged);
        assert_eq!(sk.dof(), 0);
        assert!(sk.diagnose().dependency_groups.is_empty());
    }
}

/// How far an offset is can be what is found: by what it goes through, by its
/// length, by what it touches.
#[test]
fn how_far_an_offset_is_can_be_found() {
    let mut sk = Sketch::new();
    let ellipse = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 3.0);
    sk.fix_entity(ellipse);
    let is = sk.add_offset_curve(ellipse, -0.4);
    assert_eq!(sk.dof(), 3);
    let top = sk.add_contact(is, (0.0, 3.4));
    let held = sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(top), 0.0, 4.0));
    assert!(sk.solve().converged);
    assert!((sk.entity_params(is)[0] + 1.0).abs() < 1e-9);
    sk.remove_constraint(held);
    // Round half of it the offset is as much longer as half a turn is.
    let half = [(5.4, 0.0), (-5.4, 0.0)].map(|at| sk.add_contact(is, at));
    let of_half = [(5.0, 0.0), (-5.0, 0.0)].map(|at| sk.add_contact(ellipse, at));
    for (contact, t) in [(half[0], 0.0), (half[1], PI)] {
        let mut params = sk.params_snapshot();
        params[sk.entities[contact].param(0)] = t;
        sk.set_params(params);
        sk.fix_entity(contact);
    }
    let length = |ends: [EntityId; 2], length| CurveLength {
        from: PointRef::OnCurve(ends[0]),
        to: PointRef::OnCurve(ends[1]),
        length,
    };
    let own = sk.measure_constraint(&length(of_half, 0.0)).unwrap();
    // (The other way on it is the other half.)
    let back = sk
        .measure_constraint(&length([half[1], half[0]], 0.0))
        .unwrap();
    let there = sk.measure_constraint(&length(half, 0.0)).unwrap();
    assert!((back - there).abs() < 1e-9 && back > 0.0, "{back} {there}");
    sk.add_constraint(length(half, own + 2.0 * PI));
    assert!(sk.solve().converged);
    assert!((sk.entity_params(is)[0] + 2.0).abs() < 1e-9);
}

#[test]
fn an_offset_is_smooth_where_its_curve_is() {
    let mut sk = Sketch::new();
    let of = mixed(&mut sk, 1.0);
    let ids: Vec<EntityId> = of.iter().map(|&(id, _)| id).collect();
    ids.iter().for_each(|&id| {
        sk.fix_entity(id);
    });
    let is = sk.add_offset(&ids, 0.5);
    // The line goes on into the offset of the bend: the same way, and from no
    // curvature to what that has there, one over 25/3 less the distance.
    let (line, bend) = (is[0].0, is[1].0);
    let (p, q) = (PointRef::LineEnd(line), PointRef::ArcStart(bend));
    assert!((sk.point_coords(p) - sk.point_coords(q)).length() < 1e-12);
    let added = |c| sk.what_if().would_add(&c).verdict;
    assert_eq!(added(TangentAt { a: p, b: q }), gcs::Verdict::Redundant);
    let circle = sk.add_arc(
        0.0,
        0.5 + 25.0 / 3.0 - 0.5,
        25.0 / 3.0 - 0.5,
        -0.5 * PI,
        0.0,
    );
    let start = PointRef::ArcStart(circle);
    sk.fix_entity(circle);
    assert!((sk.point_coords(start) - sk.point_coords(q)).length() < 1e-12);
    for c in [
        TangentAt { a: start, b: q },
        EqualCurvatureAt { a: start, b: q },
    ] {
        let mut sk = sk.clone();
        sk.add_constraint(c);
        assert_eq!(sk.solve().iterations, 0);
    }
}

/// The offset of a spline goes with it, and it with the offset.
#[test]
fn a_curve_is_dragged_by_its_offset() {
    let mut sk = Sketch::new();
    let controls = [(0.0, 0.0), (2.0, 3.0), (5.0, 1.0), (8.0, 3.0), (9.0, 0.0)];
    let spline = sk.add_spline(3, &controls);
    let is = sk.add_offset(&[spline], 0.5)[0].0;
    let at = sk.point_coords(PointRef::ArcEnd(is));
    let held = sk.add_point(at.x, at.y);
    sk.add_constraint(Coincident(PointRef::Point(held), PointRef::ArcEnd(is)));
    assert_eq!(sk.dof(), 10);
    for handle in [
        PointRef::Point(held),
        PointRef::Control { spline, index: 2 },
    ] {
        let at = sk.point_coords(handle);
        let drag = sk.begin_drag(&[handle]);
        for k in 1..=10 {
            let cursor = at + DVec2::new(0.1, 0.15) * f64::from(k);
            let frame = sk.drag_to(&drag, &[cursor.into()]);
            assert!(frame.reached, "{handle:?}, {k}: {frame:?}");
        }
        sk.end_drag(drag);
        for (end, of) in [
            (PointRef::ArcStart(is), PointRef::SplineStart(spline)),
            (PointRef::ArcEnd(is), PointRef::SplineEnd(spline)),
        ] {
            let apart = (sk.point_coords(end) - sk.point_coords(of)).length();
            assert!((apart - 0.5).abs() < 1e-7, "{apart}");
        }
    }
}

#[test]
fn an_offset_by_itself_has_three_freedoms() {
    use gcs::{Measure, Motion2};
    let mut sk = Sketch::new();
    let arc = sk.add_ellipse_arc((0.0, 0.0), (5.0, 0.0), 3.0, 0.3, 2.0);
    sk.fix_entity(arc);
    let is = sk.add_offset_curve(arc, 0.5);
    let outer = sk.add_offset_curve(is, -1.5);
    assert_eq!(sk.entities[outer].on, Some(arc));
    assert_eq!(sk.entity_params(outer), [-1.0, 0.3, 2.0]);
    for id in [is, outer] {
        let freedom = sk.freedoms()[id].clone().unwrap();
        let what = [Measure::Distance, Measure::Start, Measure::End];
        let want = what.map(|what| Motion2::Resize { what });
        assert_eq!(freedom.motions, want);
    }
    // One held from the other, both by that.
    let between = sk.add_constraint(Offset {
        of: is,
        is: outer,
        distance: -1.5,
        opposite: [true, true],
    });
    assert_eq!((sk.dof(), sk.validate()), (3, Ok(())));
    let offered = sk.auto_dimensions(None);
    let distance = |c: &Constraint| matches!(c, Offset { .. });
    assert_eq!(offered.len(), 3, "{offered:?}");
    assert!(distance(&offered[0]), "{offered:?}");
    offered.into_iter().for_each(|c| {
        sk.add_constraint(c);
    });
    assert_eq!(sk.dof(), 0);
    sk.set_constraint_value(between, -2.0);
    assert!(sk.solve().converged);
    assert!((sk.entity_params(outer)[0] + 1.5).abs() < 1e-12);
    // A contact stays on as much of it as there is.
    let contact = sk.add_contact(is, (-1.0, 2.4));
    sk.add_constraint(BetweenEnds(contact));
    let far = PointRef::OnCurve(contact);
    let hold = sk.add_constraint(Constraint::distance_x(far, PointRef::Center(arc), -1.0));
    assert!(sk.solve().converged && sk.is_contact_between_ends(contact));
    sk.set_constraint_value(hold, -4.0);
    assert!(!sk.solve().converged);
    // What is of a curve goes with it, and what is on that.
    let mut gone = sk.clone();
    let constraints = gone.remove_entity(is);
    assert!(constraints.contains(&between) && constraints.contains(&hold));
    assert!(gone.is_entity_removed(contact) && !gone.is_entity_removed(outer));
    sk.remove_entity(arc);
    assert!([is, outer, contact]
        .iter()
        .all(|&e| sk.is_entity_removed(e)));
    assert_eq!(sk.validate(), Ok(()));
}

#[test]
fn the_model_check_knows_what_is_no_offset() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 1.0, 0.0);
    let circle = sk.add_circle(0.0, 2.0, 1.0);
    let arc = sk.add_arc(3.0, 2.0, 1.0, 0.0, 1.0);
    let ellipse = sk.add_ellipse((5.0, 5.0), (7.0, 5.0), 1.0);
    // What adding it would be refused for (what `validate` would say of it).
    let error = |of, is, distance| {
        let c = Offset {
            of,
            is,
            distance,
            opposite: [true; 2],
        };
        sk.clone().try_add_constraint(c).err()
    };
    assert_eq!(error(circle, arc, 1.0), None);
    let misfit = |defect| {
        Some(vec![SketchError::Misfit {
            constraint: 0,
            defect,
        }])
    };
    let itself = misfit("makes an entity an offset of itself");
    assert_eq!(error(line, line, 1.0), itself);
    let other = misfit("has an offset that is none of its original");
    assert_eq!(error(line, arc, 1.0), other);
    assert_eq!(error(circle, line, 1.0), other);
    let infinite = SketchError::NonFiniteValue { constraint: 0 };
    assert_eq!(error(circle, arc, f64::NAN), Some(vec![infinite]));
    assert_eq!(error(ellipse, circle, 1.0), other);
    let found = error(circle, ellipse, 1.0).unwrap();
    let wrong = |e: &SketchError| matches!(e, SketchError::WrongEntityKind { .. });
    assert!(found.iter().any(wrong), "{found:?}");
    let [a, b] = [ellipse, circle].map(|of| sk.add_offset_curve(of, 0.5));
    let further = sk.add_offset_curve(a, 0.5);
    let error = |of, is| {
        let c = Offset {
            of,
            is,
            distance: 1.0,
            opposite: [true; 2],
        };
        sk.clone().try_add_constraint(c).err()
    };
    for (of, is) in [(ellipse, a), (circle, b), (a, further), (further, a)] {
        assert_eq!(error(of, is), None);
    }
    for (of, is) in [(ellipse, b), (circle, a), (a, b), (a, circle)] {
        assert_eq!(error(of, is), other);
    }
    // An offset of nothing, of a point, and of an offset.
    let point = sk.add_point(0.0, 0.0);
    for on in [None, Some(99), Some(point), Some(a)] {
        let mut sk = sk.clone();
        sk.entities[further].on = on;
        let wrong = SketchError::OffsetWithoutCurve { offset: further };
        assert_eq!(sk.validate(), Err(vec![wrong]), "{on:?}");
    }
}

#[test]
#[should_panic(expected = "a Point has no offset")]
fn a_point_has_no_offset() {
    let mut sk = Sketch::new();
    let p = sk.add_point(0.0, 0.0);
    sk.add_offset(&[p], 1.0);
}

#[cfg(feature = "serde")]
#[test]
fn an_offset_is_stored_and_read_back() {
    let p = plate();
    let mut sk = p.sk.clone();
    let is = sk.add_offset(&p.outline(), 1.0);
    let spline = sk.add_spline(2, &[(30.0, 0.0), (32.0, 3.0), (35.0, 1.0)]);
    sk.add_offset(&[spline], 0.5);
    let json = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&json).unwrap();
    for sk in [&mut sk, &mut back] {
        sk.add_constraint(Radius {
            circle: is[3].0,
            radius: 1.5,
        });
        assert!(sk.solve().converged);
    }
    for (a, b) in back.params_snapshot().iter().zip(sk.params_snapshot()) {
        assert!((a - b).abs() < 1e-12, "{a}, {b}");
    }
}
