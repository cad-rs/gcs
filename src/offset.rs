//! Offsets: a line, a circle or an arc at a distance from another, and an
//! outline of them at a distance from an outline.
//!
//! A distance is positive to the left, the way the original runs: a line from
//! its start to its end, a circle and an arc counter-clockwise, so that those
//! get smaller.
//!
//! The offset of a piece ([`Constraint::Offset`])
//! is on the offset of the whole line or circle. Where it ends is said for
//! each end by itself. At a joint where the outline goes on smoothly the ends
//! are **opposite** those of the original, and so in one place, whatever the
//! distance. That the two pieces meet there would not say where: a line and a
//! circle that touch have a double root, which a solve closes in on by halves
//! and the diagnosis takes for a freedom and a redundancy (measured on rounded
//! rectangles and the like: one of each per joint, and 60 to 700 iterations
//! for another distance). At a corner it is the other way round: the pieces
//! get longer or shorter until they meet ([`Constraint::Coincident`]).

use glam::DVec2;

use crate::constraint::{line_distance, pair, push, Constraint};
use crate::copies::wrapped;
use crate::curve;
use crate::entity::{Entity, EntityId, EntityKind, PointRef};
use crate::solver::SOLVER_NORM_TOL;
use crate::system::{Alias, SparseRow};

/// The kinds that have an offset of their own kind.
pub(crate) const OFFSET: &[EntityKind] = &[EntityKind::Line, EntityKind::Circle, EntityKind::Arc];

/// The sine of the angle between two pieces from which on there is a corner
/// between them. The offsets of a corner this blunt meet within a rounding of
/// where they end.
const CORNER: f64 = 1.0e-6;

/// How far apart two ends are that still meet, over the size of what they are
/// the ends of.
const MEET: f64 = 1.0e-6;

/// A piece and its offset.
#[derive(Clone, Copy)]
pub(crate) struct Offset<'a> {
    of: &'a Entity,
    is: &'a Entity,
    /// Whether it starts, and ends, opposite the original.
    opposite: [bool; 2],
}

impl<'a> Offset<'a> {
    pub(crate) fn new(
        of: EntityId,
        is: EntityId,
        opposite: [bool; 2],
        entities: &'a [Entity],
    ) -> Self {
        let (of, is) = (&entities[of], &entities[is]);
        let ends = [of, is].iter().all(|e| has_ends(e));
        Self {
            of,
            is,
            opposite: opposite.map(|opposite| opposite && ends),
        }
    }

    /// Which ends are opposite: 0 for the start, 1 for the end.
    fn ends(self) -> impl Iterator<Item = usize> {
        (0..2).filter(move |&k| self.opposite[k])
    }

    fn is_line(self) -> bool {
        self.of.kind == EntityKind::Line
    }

    /// The equations that put it on the offset of the whole: for a line the
    /// distances of its two ends, for a circle the centre and the radius.
    fn on(self) -> usize {
        if self.is_line() {
            2
        } else {
            3
        }
    }

    pub(crate) fn equation_count(self) -> usize {
        self.on() + self.ends().count()
    }

    /// How far each end of the offset of a line is from where the original
    /// starts, and the way the original goes.
    fn line(self, params: &[f64]) -> ([DVec2; 2], DVec2) {
        let start = pair(params, self.of, 0);
        let ends = [0, 2].map(|k| pair(params, self.is, k) - start);
        (ends, pair(params, self.of, 2) - start)
    }

    /// What its distance is, taken over a line from its two ends.
    pub(crate) fn measure(self, params: &[f64]) -> f64 {
        if self.is_line() {
            let (ends, d) = self.line(params);
            0.5 * (line_distance(ends[0], d).0 + line_distance(ends[1], d).0)
        } else {
            params[self.of.param(2)] - params[self.is.param(2)]
        }
    }

    pub(crate) fn residuals(self, distance: f64, params: &[f64], out: &mut [f64]) {
        if self.is_line() {
            let (ends, d) = self.line(params);
            for k in 0..2 {
                out[k] = line_distance(ends[k], d).0 - distance;
            }
            let length = d.length().max(SOLVER_NORM_TOL);
            for (out, k) in out[2..].iter_mut().zip(self.ends()) {
                let past = ends[k] - d * k as f64;
                *out = past.dot(d) / length;
            }
        } else {
            (pair(params, self.is, 0) - pair(params, self.of, 0)).write_to_slice(out);
            out[2] = params[self.of.param(2)] - params[self.is.param(2)] - distance;
            for (out, k) in out[3..].iter_mut().zip(self.ends()) {
                *out = wrapped(params[self.is.param(3 + k)] - params[self.of.param(3 + k)]);
            }
        }
    }

    pub(crate) fn jacobian(self, params: &[f64], out: &mut [SparseRow]) {
        let (of, is) = (|k| self.of.param(k), |k| self.is.param(k));
        if self.is_line() {
            let (ends, d) = self.line(params);
            for k in 0..2 {
                let (_, by_point, by_start, by_end) = line_distance(ends[k], d);
                push(&mut out[k], is(2 * k), by_point);
                push(&mut out[k], of(0), by_start);
                push(&mut out[k], of(2), by_end);
            }
            let length = d.length().max(SOLVER_NORM_TOL);
            let u = d / length;
            for (out, k) in out[2..].iter_mut().zip(self.ends()) {
                let past = ends[k] - d * k as f64;
                let turning = (past - u * u.dot(past)) / length;
                push(out, is(2 * k), u);
                // The end it is opposite takes the point with it, and either
                // turns the line.
                let (own, other) = (of(2 * k), of(2 - 2 * k));
                let way = if k == 0 { -1.0 } else { 1.0 };
                push(out, own, turning * way - u);
                push(out, other, turning * -way);
            }
        } else {
            for (k, row) in out.iter_mut().enumerate().take(3) {
                // The radius is of the original less its own.
                let way = if k == 2 { -1.0 } else { 1.0 };
                row.extend([(is(k), way), (of(k), -way)]);
            }
            for (out, k) in out[3..].iter_mut().zip(self.ends()) {
                out.extend([(is(3 + k), 1.0), (of(3 + k), -1.0)]);
            }
        }
    }

    /// How equation `row` goes with the distance.
    pub(crate) fn distance_slope(self, row: usize) -> f64 {
        let says = if self.is_line() { row < 2 } else { row == 2 };
        if says {
            -1.0
        } else {
            0.0
        }
    }

    /// The equations of a circle that are one parameter less another.
    pub(crate) fn alias(self, row: usize, distance: f64) -> Option<Alias> {
        if self.is_line() || row > 2 {
            return None;
        }
        let (of, is) = (self.of.param(row), self.is.param(row));
        let (param, base, offset) = if row == 2 {
            (of, is, distance)
        } else {
            (is, of, 0.0)
        };
        Some(Alias::Offset {
            param,
            base,
            offset,
        })
    }

    /// What tells that it is there at all: a line that runs the way its
    /// original does, an arc that has a radius and is some way round. An
    /// outline that goes further in than a piece of it is long has lost the
    /// piece, and the equations hold on with one that runs backwards.
    pub(crate) fn witnesses(self, params: &[f64], out: &mut Vec<f64>) {
        if self.is_line() {
            let way = |e| (pair(params, e, 2) - pair(params, e, 0)).normalize_or_zero();
            out.push(way(self.of).dot(way(self.is)));
            return;
        }
        let [from, to] = [self.of, self.is].map(|e| params[e.param(2)]);
        let both = from.abs() + to.abs();
        out.push(if both > 0.0 { to / both } else { 0.0 });
        if self.is.kind == EntityKind::Arc {
            let round = params[self.is.param(4)] - params[self.is.param(3)];
            out.push((0.5 * round).sin());
        }
    }
}

// ── Outlines ─────────────────────────────────────────────────────────────────

fn has_ends(e: &Entity) -> bool {
    matches!(e.kind, EntityKind::Line | EntityKind::Arc)
}

/// A piece of an outline, in the order and the way the outline runs.
#[derive(Clone, Copy)]
pub(crate) struct Piece {
    /// Whether the outline runs the way the piece itself does.
    pub(crate) forward: bool,
    /// Whether it meets the next piece at a corner. Where the two go on
    /// smoothly, or do not meet, the offsets end opposite.
    pub(crate) corner: bool,
}

/// The end of the piece `id` that an outline comes to last, or first.
pub(crate) fn end(id: EntityId, e: &Entity, last: bool) -> PointRef {
    match (e.kind, last) {
        (EntityKind::Line, false) => PointRef::LineStart(id),
        (EntityKind::Line, true) => PointRef::LineEnd(id),
        (_, false) => PointRef::ArcStart(id),
        (_, true) => PointRef::ArcEnd(id),
    }
}

/// What the constraints say of the joint of two pieces, so that it is seen for
/// what it is in a drawing that has not been solved.
fn says(held: &[&Constraint], p: PointRef, q: PointRef) -> (bool, bool) {
    let (mut meet, mut tangent) = (false, false);
    let both = |a: EntityId, b: EntityId| {
        let (p, q) = (p.entity(), q.entity());
        (a, b) == (p, q) || (a, b) == (q, p)
    };
    for c in held {
        match **c {
            Constraint::Coincident(a, b) => meet |= (a, b) == (p, q) || (a, b) == (q, p),
            Constraint::TangentAt { a, b } => tangent |= (a, b) == (p, q) || (a, b) == (q, p),
            Constraint::Tangent { circle, line } => tangent |= both(circle, line),
            Constraint::CircleCircleTangent { c1: a, c2: b, .. }
            | Constraint::ArcArcTangent { a1: a, a2: b, .. } => tangent |= both(a, b),
            _ => {}
        }
    }
    (meet, tangent)
}

/// How the entities `ids`, one after the other, make an outline: from the
/// first to the second, and back to the first from the last if those meet.
/// They do where they are drawn to, and where the constraints `held` say so.
pub(crate) fn outline(
    ids: &[EntityId],
    held: &[&Constraint],
    params: &[f64],
    entities: &[Entity],
) -> Vec<Piece> {
    let at = |id: EntityId, last: bool| {
        let jet = curve::jet_at(end(id, &entities[id], last), params, entities);
        (jet.point, jet.d1.normalize_or_zero())
    };
    // How near two ends are that meet, where they are of the piece `k`.
    let near_enough = |k: usize| {
        let e = &entities[ids[k]];
        let size = if e.kind == EntityKind::Line {
            pair(params, e, 0).distance(pair(params, e, 2))
        } else {
            params[e.param(2)].abs()
        };
        MEET * size
    };
    let n = ids.len();
    let meets = |k: usize| has_ends(&entities[ids[k]]) && has_ends(&entities[ids[(k + 1) % n]]);
    // Each runs away from the one before it, the first towards the second.
    let mut forward = vec![true; n];
    for k in 0..n {
        let next = (k + 1) % n;
        if n == 1 || !meets(if k == 0 { 0 } else { k - 1 }) {
            continue;
        }
        let [start, end] = [false, true].map(|last| at(ids[k], last).0);
        let near = |p: DVec2, others: &[DVec2]| -> f64 {
            let away = others.iter().map(|q| p.distance(*q));
            away.fold(f64::INFINITY, f64::min)
        };
        forward[k] = if k == 0 {
            let others = [false, true].map(|last| at(ids[next], last).0);
            // (Of two that make a ring both ends are next to the other.)
            near(end, &others) <= near(start, &others) + near_enough(0)
        } else {
            let from = [at(ids[k - 1], forward[k - 1]).0];
            near(start, &from) <= near(end, &from)
        };
    }
    let corner = |k: usize| {
        let next = (k + 1) % n;
        if n == 1 || !meets(k) {
            return false;
        }
        let (p, u) = at(ids[k], forward[k]);
        let (q, v) = at(ids[next], !forward[next]);
        let (meet, tangent) = says(
            held,
            end(ids[k], &entities[ids[k]], forward[k]),
            end(ids[next], &entities[ids[next]], !forward[next]),
        );
        if !meet && p.distance(q) > near_enough(k).max(near_enough(next)) {
            return false;
        }
        // (Back the way it came there is nowhere to meet either.)
        !tangent && u.perp_dot(v).abs() > CORNER
    };
    (0..n)
        .map(|k| Piece {
            forward: forward[k],
            corner: corner(k),
        })
        .collect()
}

/// The parameters of the offset of the piece `e`, with its ends opposite.
pub(crate) fn offset_of(e: &Entity, params: &[f64], distance: f64) -> Vec<f64> {
    let mut own = params[e.params()].to_vec();
    if e.kind == EntityKind::Line {
        let d = DVec2::new(own[2] - own[0], own[3] - own[1]);
        let aside = d.normalize_or_zero().perp() * distance;
        for (p, by) in own.iter_mut().zip([aside.x, aside.y, aside.x, aside.y]) {
            *p += by;
        }
    } else {
        own[2] -= distance;
    }
    own
}

/// Where the line or the circle `a` is on meets that of `b`, nearest to
/// `near`.
fn crossing(a: &Entity, b: &Entity, params: &[f64], near: DVec2) -> Option<DVec2> {
    let line = |e: &Entity| {
        let start = pair(params, e, 0);
        (start, (pair(params, e, 2) - start).normalize_or_zero())
    };
    let circle = |e: &Entity| (pair(params, e, 0), params[e.param(2)]);
    // Of the two points where a line through `p` along `u` meets a circle.
    let on_circle = |(p, u): (DVec2, DVec2), (centre, r): (DVec2, f64)| {
        let foot = p + u * u.dot(centre - p);
        let half = (r * r - foot.distance_squared(centre)).sqrt();
        let points = [foot - u * half, foot + u * half];
        points.into_iter().min_by(|p, q| {
            let away = |p: &DVec2| p.distance_squared(near);
            away(p).total_cmp(&away(q))
        })
    };
    let met = match (a.kind, b.kind) {
        (EntityKind::Line, EntityKind::Line) => {
            let ((p, u), (q, v)) = (line(a), line(b));
            Some(p + u * ((q - p).perp_dot(v) / u.perp_dot(v)))
        }
        (EntityKind::Line, _) => on_circle(line(a), circle(b)),
        (_, EntityKind::Line) => on_circle(line(b), circle(a)),
        _ => {
            // Two circles meet where either meets the line of equal powers.
            let ((p, r), (q, s)) = (circle(a), circle(b));
            let apart = p.distance(q);
            let u = (q - p) / apart;
            let along = 0.5 * (apart + (r * r - s * s) / apart);
            on_circle((p + u * along, u.perp()), (p, r))
        }
    };
    met.filter(|p| p.is_finite())
}

/// Draws a corner where the pieces `a` and `b` end, `ends` saying which end of
/// each, at the point they meet in. It stays as it is where they do not.
pub(crate) fn meet(a: &Entity, b: &Entity, ends: [bool; 2], params: &mut [f64]) {
    let at = |e: &Entity, last: bool, params: &[f64]| {
        if e.kind == EntityKind::Line {
            pair(params, e, if last { 2 } else { 0 })
        } else {
            let angle = params[e.param(if last { 4 } else { 3 })];
            pair(params, e, 0) + DVec2::from_angle(angle) * params[e.param(2)]
        }
    };
    let near = (at(a, ends[0], params) + at(b, ends[1], params)) * 0.5;
    let Some(corner) = crossing(a, b, params, near) else {
        return;
    };
    for (e, last) in [(a, ends[0]), (b, ends[1])] {
        if e.kind == EntityKind::Line {
            corner.write_to_slice(&mut params[e.param(if last { 2 } else { 0 })..]);
        } else {
            let out = (corner - pair(params, e, 0)) * params[e.param(2)].signum();
            let angle = &mut params[e.param(if last { 4 } else { 3 })];
            *angle += wrapped(out.to_angle() - *angle);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::copies::tests::check;
    use crate::Sketch;

    /// An arc ends opposite another at any turn of their angles.
    #[test]
    fn an_arc_is_opposite_at_any_turn() {
        let mut sk = Sketch::new();
        let arc = sk.add_arc(1.0, 2.0, 3.0, 0.4, 2.0);
        let (is, c) = sk.add_offset(&[arc], 0.5)[0];
        let mut params = sk.params_snapshot();
        params[sk.entities[is].param(3)] += std::f64::consts::TAU;
        params[sk.entities[is].param(4)] -= 2.0 * std::f64::consts::TAU;
        let mut out = [1.0; 5];
        sk.constraints()[c].residuals(&params, &sk.entities, &mut out);
        assert!(out.iter().all(|v| v.abs() < 1e-13), "{out:?}");
    }

    #[test]
    fn an_offset_is_where_its_equations_hold() {
        let mut sk = Sketch::new();
        let lines = [(1.0, 2.0, 4.0, 3.5), (1.2, 2.9, 3.1, 4.0)]
            .map(|(x, y, u, v)| sk.add_line(x, y, u, v));
        let arcs = [(1.0, 2.0, 3.0, 0.4, 2.0), (1.3, 1.8, 2.2, 0.1, 2.3)]
            .map(|(x, y, r, start, end)| sk.add_arc(x, y, r, start, end));
        let circles = [(0.0, 1.0, 2.0), (0.2, 0.9, 1.5)].map(|(x, y, r)| sk.add_circle(x, y, r));
        let pairs = [lines, arcs, circles, [arcs[0], circles[1]]];
        for (k, [of, is]) in pairs.into_iter().enumerate() {
            for opposite in [[false, false], [true, false], [false, true], [true, true]] {
                let offset = |is, distance| Constraint::Offset {
                    of,
                    is,
                    distance,
                    opposite,
                };
                let c = offset(is, 0.7);
                let ends = opposite.into_iter().filter(|&end| end && k < 2).count();
                let on = if k == 0 { 2 } else { 3 };
                assert_eq!(c.equation_count(&sk.entities), on + ends);
                check(&c, &sk);
                // Drawn there it is there, and measures what it is by.
                for distance in [0.7, -1.2] {
                    let mut sk = sk.clone();
                    let (is, _) = sk.add_offset(&[of], distance)[0];
                    let c = offset(is, distance);
                    check(&c, &sk);
                    let (params, entities) = (sk.params_snapshot(), &sk.entities);
                    let mut out = vec![1.0; c.equation_count(entities)];
                    c.residuals(&params, entities, &mut out);
                    assert!(out.iter().all(|v| v.abs() < 1e-14), "{c:?}: {out:?}");
                    let is = c.measure(&params, entities).unwrap();
                    assert!((is - distance).abs() < 1e-14, "{c:?}: {is}");
                }
            }
        }
    }

    /// Two pieces are drawn as far as the crossing that is next to where they
    /// end, at whatever turn their angles are.
    #[test]
    fn a_corner_is_where_the_pieces_meet() {
        let mut sk = Sketch::new();
        let line = sk.add_line(-6.0, 3.0, 3.5, 3.0);
        let arc = sk.add_arc(0.0, 0.0, 5.0, 0.2 + 2.0 * std::f64::consts::TAU, 13.4);
        let other = sk.add_arc(6.0, 0.0, 5.0, 1.0, 2.0);
        let mut params = sk.params_snapshot();
        let [line, arc, other] = [line, arc, other].map(|id| &sk.entities[id]);
        meet(line, arc, [true, false], &mut params);
        assert!((pair(&params, line, 2) - DVec2::new(4.0, 3.0)).length() < 1e-14);
        let start = 0.75_f64.atan() + 2.0 * std::f64::consts::TAU;
        assert!((params[arc.param(3)] - start).abs() < 1e-13);
        meet(other, arc, [true, false], &mut params);
        let ends = [
            pair(&params, other, 0) + DVec2::from_angle(params[other.param(4)]) * 5.0,
            DVec2::from_angle(params[arc.param(3)]) * 5.0,
        ];
        for end in ends {
            assert!((end - DVec2::new(3.0, 4.0)).length() < 1e-13, "{end}");
        }
        // Where they do not meet they stay as they are.
        let before = params.clone();
        params[other.param(2)] = 0.5;
        meet(other, arc, [true, false], &mut params);
        params[other.param(2)] = 5.0;
        assert_eq!(params, before);
    }
}
