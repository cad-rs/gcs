//! Geometry that goes with other geometry: an entity that is a copy of
//! another, and a group that only moves as a whole.
//!
//! A **copy** ([`Constraint::Copy`](crate::Constraint::Copy)) is the image of
//! its original under a mirror, a move or a turn ([`By`]). Each of its
//! parameters is an equation. Mirrored, an arc still runs counter-clockwise,
//! so it starts at the image of the original's end; the parameter of an
//! ellipse or a spline keeps its place on the curve.
//!
//! A **rigid group** ([`Constraint::Rigid`](crate::Constraint::Rigid)) has the
//! shape it was given and three freedoms. It is stated by two of its points as
//! far apart as any, `a` and `b`: they keep their distance, and every other
//! point `p` is the same combination of the two as in the shape,
//!
//! ```text
//! p = a + x (b − a) + y (b − a)⊥
//! ```
//!
//! which is linear however far the group has turned, and tells the shape from
//! its mirror image. (The distances from a point to the first two do not: of
//! 200 points held by those and turned by 2.5 radians, 198 came out on the
//! other side.)
//!
//! The angles of arcs are compared as angles. Taken times the radius, as a
//! length, they would be met by an arc of no radius, and a solve finds that.

use crate::portable::Portable;
use std::f64::consts::{PI, TAU};

use glam::{DMat2, DVec2};

use crate::constraint::{pair, point_moves};
use crate::entity::{Entity, EntityId, EntityKind, PointRef};
use crate::system::SparseRow;

/// How a copy lies to its original.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum By {
    /// On the other side of this line.
    Mirror(EntityId),
    /// As far from it as `times` the way from one point to another: the ends
    /// of a guide line, say, which its own dimensions give a direction and a
    /// length.
    Move {
        /// Where the way starts.
        from: PointRef,
        /// Where it ends.
        to: PointRef,
        /// How many times the way.
        times: f64,
    },
    /// Turned about a point, counter-clockwise. The angle is the value of the
    /// constraint ([`Constraint::value`](crate::Constraint::value)).
    Turn {
        /// The point it turns about.
        about: PointRef,
        /// By how much, in radians.
        angle_rad: f64,
    },
}

impl By {
    /// It with every entity it names `f` of that (see
    /// [`crate::Sketch::compact`]).
    pub(crate) fn renumber(&mut self, f: &mut dyn FnMut(EntityId) -> EntityId) {
        match self {
            By::Mirror(line) => *line = f(*line),
            By::Move { from, to, .. } => (*from, *to) = (from.renumbered(f), to.renumbered(f)),
            By::Turn { about, .. } => *about = about.renumbered(f),
        }
    }
}

/// What the parameters of an entity are: points, then a radius, then the
/// parameters it starts and ends at.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Layout {
    points: usize,
    radius: bool,
    ends: bool,
    /// Whether the parameters of its ends are angles, the same a turn on:
    /// those of an arc of a circle or an ellipse, not of a hyperbola or a
    /// parabola.
    turns: bool,
}

impl Layout {
    pub(crate) fn of(e: &Entity) -> Self {
        let (points, radius) = match e.kind {
            EntityKind::Point => (1, false),
            EntityKind::Line => (2, false),
            EntityKind::Circle | EntityKind::Arc => (1, true),
            EntityKind::Ellipse | EntityKind::EllipseArc | EntityKind::HyperbolaArc => (2, true),
            EntityKind::ParabolaArc => (2, false),
            EntityKind::Spline => (e.param_count() / 2, false),
            EntityKind::Contact
            | EntityKind::Variable
            | EntityKind::Offset
            | EntityKind::HostCurve => (0, false),
        };
        Self {
            points,
            radius,
            ends: e.kind.ends().is_some() && e.kind != EntityKind::Offset,
            turns: matches!(e.kind, EntityKind::Arc | EntityKind::EllipseArc),
        }
    }

    /// How many points its parameters start with, an `x` and a `y` each.
    pub(crate) fn points(self) -> usize {
        self.points
    }

    /// Where the radius is, if there is one.
    fn radius(self) -> Option<usize> {
        self.radius.then_some(2 * self.points)
    }

    /// Where the parameters of the start and the end are, if there are any:
    /// after the points and the radius.
    fn ends(self) -> Option<[usize; 2]> {
        let first = 2 * self.points + usize::from(self.radius);
        self.ends.then_some([first, first + 1])
    }

    /// The difference of two parameters of its ends: at the turn nearest to
    /// nothing, where they are angles.
    fn apart(self, by: f64) -> f64 {
        if self.turns {
            wrapped(by)
        } else {
            by
        }
    }
}

/// `angle` at the turn nearest to nothing.
pub(crate) fn wrapped(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

/// Adds to two rows, one per axis, the entries of `by`: a parameter and how a
/// point moves with it.
fn push_axes(rows: &mut [SparseRow], param: usize, by: DVec2) {
    rows[0].push((param, by.x));
    rows[1].push((param, by.y));
}

// ── Copies ───────────────────────────────────────────────────────────────────

/// A line as a mirror: a point of it, its unit direction and its length.
fn mirror(line: EntityId, params: &[f64], entities: &[Entity]) -> (DVec2, DVec2, f64) {
    let (start, end) = (
        pair(params, &entities[line], 0),
        pair(params, &entities[line], 2),
    );
    let length = (end - start).length();
    (start, (end - start).normalize_or_zero(), length)
}

impl By {
    /// The image of the point `p`.
    fn image(&self, p: DVec2, params: &[f64], entities: &[Entity]) -> DVec2 {
        let at = |q: PointRef| DVec2::from(q.point_coords(params, entities));
        match *self {
            By::Mirror(line) => {
                let (start, u, _) = mirror(line, params, entities);
                let w = p - start;
                start + u * (2.0 * u.dot(w)) - w
            }
            By::Move { from, to, times } => p + (at(to) - at(from)) * times,
            By::Turn { about, angle_rad } => {
                let centre = at(about);
                centre + DVec2::from_angle(angle_rad).rotate(p - centre)
            }
        }
    }

    /// How the image of `p` moves with `p`, and with every parameter of what
    /// the copy is made by.
    fn image_moves(
        &self,
        p: DVec2,
        params: &[f64],
        entities: &[Entity],
    ) -> (DMat2, Vec<(usize, DVec2)>) {
        let moves = |q: PointRef| point_moves(&q, params, entities);
        match *self {
            By::Mirror(line) => {
                let (start, u, length) = mirror(line, params, entities);
                let image = DMat2::from_cols(u * (2.0 * u.x), u * (2.0 * u.y)) - DMat2::IDENTITY;
                let w = p - start;
                // As the line turns.
                let turning = (u.perp() * u.dot(w) + u * u.perp().dot(w)) * 2.0;
                let e = &entities[line];
                let mut by = Vec::with_capacity(4);
                for (k, axis) in DVec2::AXES.into_iter().enumerate() {
                    let turn = if length > 0.0 {
                        turning * (u.perp().dot(axis) / length)
                    } else {
                        DVec2::ZERO
                    };
                    by.push((e.param(k), axis - image * axis - turn));
                    by.push((e.param(2 + k), turn));
                }
                (image, by)
            }
            By::Move { from, to, times } => {
                let scaled = |q, times: f64| moves(q).into_iter().map(move |(q, d)| (q, d * times));
                let by = scaled(to, times).chain(scaled(from, -times)).collect();
                (DMat2::IDENTITY, by)
            }
            By::Turn { about, angle_rad } => {
                let image = DMat2::from_angle(angle_rad);
                let by = moves(about).into_iter().map(|(q, d)| (q, d - image * d));
                (image, by.collect())
            }
        }
    }

    /// What an arc of a circle that starts at an angle of nothing has for that
    /// in the image, and how that moves with what the copy is made by.
    fn turn(&self, params: &[f64], entities: &[Entity]) -> (f64, SparseRow) {
        match *self {
            By::Mirror(line) => {
                let (_, u, length) = mirror(line, params, entities);
                let e = &entities[line];
                let by = u.perp() * if length > 0.0 { 2.0 / length } else { 0.0 };
                let by = [(0, -by.x), (1, -by.y), (2, by.x), (3, by.y)];
                let by = by.map(|(k, v)| (e.param(k), v)).to_vec();
                (2.0 * u.to_angle(), by)
            }
            By::Move { .. } => (0.0, Vec::new()),
            By::Turn { angle_rad, .. } => (angle_rad, Vec::new()),
        }
    }

    /// The parameters of the image of the entity `e`.
    pub(crate) fn image_of(&self, e: &Entity, params: &[f64], entities: &[Entity]) -> Vec<f64> {
        let layout = Layout::of(e);
        let mut out: Vec<f64> = (0..layout.points)
            .flat_map(|k| {
                let p = self.image(pair(params, e, 2 * k), params, entities);
                p.to_array()
            })
            .collect();
        out.extend(layout.radius().map(|k| params[e.param(k)]));
        if let Some(ends) = layout.ends() {
            let (way, turn, _) = self.ends(e, params, entities);
            out.extend(self.from(ends).map(|k| way * params[e.param(k)] + turn));
        }
        out
    }

    /// Which of the original's two ends those of the copy are the images of.
    fn from(&self, ends: [usize; 2]) -> [usize; 2] {
        match self {
            By::Mirror(_) => [ends[1], ends[0]],
            _ => ends,
        }
    }

    /// The parameter `t` of an end of the arc `e` is `way·t + turn` in the
    /// image; with what moves the turn.
    fn ends(&self, e: &Entity, params: &[f64], entities: &[Entity]) -> (f64, f64, SparseRow) {
        let way = if matches!(self, By::Mirror(_)) {
            -1.0
        } else {
            1.0
        };
        // That of an ellipse is counted from its major end, which goes along,
        // and so are those of a hyperbola and a parabola.
        let (turn, by) = match e.kind {
            EntityKind::Arc => self.turn(params, entities),
            _ => (0.0, Vec::new()),
        };
        (way, turn, by)
    }
}

/// A copy: the original, the copy, and how the one is made from the other.
#[derive(Clone, Copy)]
pub(crate) struct Copied<'a> {
    of: &'a Entity,
    is: &'a Entity,
    by: &'a By,
    /// What the two have in common: all they have, when the model check has
    /// nothing to say of them.
    layout: Layout,
    entities: &'a [Entity],
}

impl<'a> Copied<'a> {
    pub(crate) fn new(of: EntityId, is: EntityId, by: &'a By, entities: &'a [Entity]) -> Self {
        let (of, is) = (&entities[of], &entities[is]);
        let (a, b) = (Layout::of(of), Layout::of(is));
        Self {
            of,
            is,
            by,
            layout: if a == b {
                a
            } else {
                Layout {
                    points: a.points.min(b.points),
                    radius: false,
                    ends: false,
                    turns: false,
                }
            },
            entities,
        }
    }

    pub(crate) fn equation_count(&self) -> usize {
        2 * self.layout.points + usize::from(self.layout.radius) + 2 * usize::from(self.layout.ends)
    }

    /// The points of the two that belong together.
    fn points(self, params: &'a [f64]) -> impl Iterator<Item = (DVec2, DVec2)> + 'a {
        let Copied { of, is, .. } = self;
        (0..self.layout.points).map(move |k| (pair(params, of, 2 * k), pair(params, is, 2 * k)))
    }

    pub(crate) fn residuals(&self, params: &[f64], out: &mut [f64]) {
        for (k, (p, q)) in self.points(params).enumerate() {
            let off = q - self.by.image(p, params, self.entities);
            off.write_to_slice(&mut out[2 * k..]);
        }
        if let Some(k) = self.layout.radius() {
            out[k] = params[self.is.param(k)] - params[self.of.param(k)];
        }
        if let Some(ends) = self.layout.ends() {
            let (way, turn, _) = self.by.ends(self.of, params, self.entities);
            for (k, from) in ends.into_iter().zip(self.by.from(ends)) {
                let image = way * params[self.of.param(from)] + turn;
                out[k] = self.layout.apart(params[self.is.param(k)] - image);
            }
        }
    }

    pub(crate) fn jacobian(&self, params: &[f64], out: &mut [SparseRow]) {
        for (k, (p, _)) in self.points(params).enumerate() {
            let rows = &mut out[2 * k..2 * k + 2];
            let (image, by) = self.by.image_moves(p, params, self.entities);
            for axis in 0..2 {
                rows[axis].push((self.is.param(2 * k + axis), 1.0));
                push_axes(rows, self.of.param(2 * k + axis), -image.col(axis));
            }
            by.into_iter().for_each(|(q, d)| push_axes(rows, q, -d));
        }
        if let Some(k) = self.layout.radius() {
            out[k].extend([(self.is.param(k), 1.0), (self.of.param(k), -1.0)]);
        }
        if let Some(ends) = self.layout.ends() {
            let (way, _, by) = self.by.ends(self.of, params, self.entities);
            for (k, from) in ends.into_iter().zip(self.by.from(ends)) {
                out[k].extend([(self.is.param(k), 1.0), (self.of.param(from), -way)]);
                out[k].extend(by.iter().map(|&(q, v)| (q, -v)));
            }
        }
    }

    /// The angle the copy is turned by, all its points taken together.
    pub(crate) fn turned_by(&self, about: PointRef, params: &[f64]) -> f64 {
        let centre = DVec2::from(about.point_coords(params, self.entities));
        let (mut cos, mut sin) = (0.0, 0.0);
        for (p, q) in self.points(params) {
            let (a, b) = (p - centre, q - centre);
            cos += a.dot(b);
            sin += a.perp_dot(b);
        }
        match self.layout.ends() {
            // About its own centre: that is where its points are.
            Some([start, _]) if cos == 0.0 && sin == 0.0 => {
                wrapped(params[self.is.param(start)] - params[self.of.param(start)])
            }
            _ => sin.arc_tangent2(cos),
        }
    }

    /// How equation `row` goes with the angle the copy is turned by.
    pub(crate) fn angle_slope(&self, row: usize, about: PointRef, params: &[f64]) -> f64 {
        if row < 2 * self.layout.points {
            let centre = DVec2::from(about.point_coords(params, self.entities));
            let p = pair(params, self.of, row / 2 * 2);
            let image = self.by.image(p, params, self.entities);
            return -(image - centre).perp()[row % 2];
        }
        let is_end = self.layout.ends().is_some_and(|ends| ends.contains(&row));
        if is_end && self.of.kind == EntityKind::Arc {
            -1.0
        } else {
            0.0
        }
    }
}

// ── Rigid groups ─────────────────────────────────────────────────────────────

/// A rigid group: its entities, and the parameters they have in its shape, one
/// after the other.
#[derive(Clone, Copy)]
pub(crate) struct Group<'a> {
    group: &'a [EntityId],
    shape: &'a [f64],
    entities: &'a [Entity],
}

/// What a group is stated by: the first parameter of a point of it and that
/// point of the shape, and the same of the point furthest from that. There is
/// no second where all its points are one (circles about one centre); then the
/// group has turned as its first arc has, if it has one.
struct Reference {
    a: Option<(usize, DVec2)>,
    b: Option<(usize, DVec2)>,
    /// The start of that arc: its parameter, and what that is in the shape.
    arc: Option<(usize, f64)>,
}

impl<'a> Group<'a> {
    /// With the shape of another group there is nothing to hold it to: the
    /// model check says so.
    pub(crate) fn new(group: &'a [EntityId], shape: &'a [f64], entities: &'a [Entity]) -> Self {
        let total: usize = group.iter().map(|&id| entities[id].param_count()).sum();
        let fits = total == shape.len();
        Self {
            group: if fits { group } else { &[] },
            shape,
            entities,
        }
    }

    /// Its entities, each with its parameters in the shape.
    fn members(self) -> impl Iterator<Item = (&'a Entity, Layout, &'a [f64])> {
        let Group {
            group,
            shape,
            entities,
        } = self;
        let mut rest = shape;
        group.iter().map(move |&id| {
            let e = &entities[id];
            let (own, after) = rest.split_at(e.param_count());
            rest = after;
            (e, Layout::of(e), own)
        })
    }

    /// Its points: the first parameter of each, and where it is in the shape.
    fn points(self) -> impl Iterator<Item = (usize, DVec2)> + 'a {
        self.members().flat_map(|(e, layout, own)| {
            let point = move |k: usize| DVec2::new(own[2 * k], own[2 * k + 1]);
            (0..layout.points).map(move |k| (e.param(2 * k), point(k)))
        })
    }

    fn reference(self) -> Reference {
        // The furthest of all from the first, and the furthest from that.
        let furthest = |from: DVec2| {
            let away = move |p: &(usize, DVec2)| (p.1 - from).length_squared();
            self.points()
                .max_by(|p, q| away(p).total_cmp(&away(q)))
                .filter(|p| away(p) > 0.0)
        };
        let first = self.points().next();
        let b = first.and_then(|(_, at)| furthest(at));
        let a = b.and_then(|(_, at)| furthest(at)).or(first);
        let mut arcs = self.members().filter(|(e, ..)| e.kind == EntityKind::Arc);
        let arc = arcs.next().and_then(|(e, layout, own)| {
            let [start, _] = layout.ends()?;
            Some((e.param(start), own[start]))
        });
        Reference {
            a,
            b,
            arc: arc.filter(|_| b.is_none()),
        }
    }

    pub(crate) fn equation_count(self) -> usize {
        let Reference { a, b, arc } = self.reference();
        let total: usize = self.members().map(|(_, _, own)| own.len()).sum();
        let given = match (a, b, arc) {
            (None, ..) => 0,
            (_, Some(_), _) | (_, _, Some(_)) => 3,
            _ => 2,
        };
        total - given
    }

    /// Every equation in turn: `out` is given what it comes to at `params`, and
    /// `row` what it depends on when that is asked for.
    fn equations(self, params: &[f64], rows: bool, out: &mut dyn FnMut(f64, SparseRow)) {
        let Reference { a, b, arc } = self.reference();
        let Some((pa, shape_a)) = a else { return };
        let at = |p: usize| DVec2::new(params[p], params[p + 1]);
        let origin = at(pa);
        let row = |entries: &[(usize, f64)]| if rows { entries.to_vec() } else { Vec::new() };

        // How the points follow: the way from `a` to `b` now and in the shape.
        let ways = b.map(|(pb, shape_b)| (pb, at(pb) - origin, shape_b - shape_a));
        // How far the group has turned, and what that depends on.
        let (turn, turned_by) = match (ways, arc) {
            (Some((pb, now, then)), _) => {
                let by = now.perp() / now.length_squared().max(f64::MIN_POSITIVE);
                let by = [(pb, by.x), (pb + 1, by.y), (pa, -by.x), (pa + 1, -by.y)];
                (now.to_angle() - then.to_angle(), by.to_vec())
            }
            (None, Some((start, then))) => (params[start] - then, vec![(start, 1.0)]),
            (None, None) => (0.0, Vec::new()),
        };

        if let Some((pb, now, then)) = ways {
            let u = now.normalize_or_zero();
            let by = [(pa, -u.x), (pa + 1, -u.y), (pb, u.x), (pb + 1, u.y)];
            out(now.length() - then.length(), row(&by));
        }
        for (e, layout, own) in self.members() {
            for k in 0..layout.points {
                let p = e.param(2 * k);
                if p == pa || ways.is_some_and(|(pb, ..)| p == pb) {
                    continue;
                }
                let then_at = DVec2::new(own[2 * k], own[2 * k + 1]) - shape_a;
                let off = at(p) - origin;
                match ways {
                    Some((pb, now, then)) => {
                        let z = DVec2::new(then.dot(then_at), then.perp_dot(then_at))
                            / then.length_squared();
                        let off = off - z.rotate(now);
                        let rest = 1.0 - z.x;
                        out(
                            off.x,
                            row(&[
                                (p, 1.0),
                                (pa, -rest),
                                (pa + 1, -z.y),
                                (pb, -z.x),
                                (pb + 1, z.y),
                            ]),
                        );
                        out(
                            off.y,
                            row(&[
                                (p + 1, 1.0),
                                (pa, z.y),
                                (pa + 1, -rest),
                                (pb, -z.y),
                                (pb + 1, -z.x),
                            ]),
                        );
                    }
                    None => {
                        out(off.x, row(&[(p, 1.0), (pa, -1.0)]));
                        out(off.y, row(&[(p + 1, 1.0), (pa + 1, -1.0)]));
                    }
                }
            }
            if let Some(k) = layout.radius() {
                let p = e.param(k);
                out(params[p] - own[k], row(&[(p, 1.0)]));
            }
            for k in layout.ends().into_iter().flatten() {
                let p = e.param(k);
                if arc.is_some_and(|(start, _)| p == start) {
                    continue;
                }
                // Of an ellipse it is counted from the major end.
                let turns = e.kind == EntityKind::Arc;
                let off = params[p] - own[k] - if turns { turn } else { 0.0 };
                let mut entries = row(&[(p, 1.0)]);
                if rows && turns {
                    entries.extend(turned_by.iter().map(|&(q, v)| (q, -v)));
                }
                out(layout.apart(off), entries);
            }
        }
    }

    pub(crate) fn residuals(self, params: &[f64], out: &mut [f64]) {
        let mut left = out.iter_mut();
        self.equations(params, false, &mut |off, _| {
            if let Some(out) = left.next() {
                *out = off;
            }
        });
        // Of a group with an entity in it twice, which is not a model.
        left.for_each(|out| *out = 0.0);
    }

    pub(crate) fn jacobian(self, params: &[f64], out: &mut [SparseRow]) {
        let mut out = out.iter_mut();
        self.equations(params, true, &mut |_, entries| {
            if let Some(out) = out.next() {
                out.extend(entries);
            }
        });
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::constraint::Constraint;
    use crate::numerics::uniform;
    use crate::{Sketch, Spline};

    /// Two of every kind that can be copied, the second drawn elsewhere, after
    /// a line, a point and an arc to copy by.
    fn fixture(seed: u64) -> (Sketch, Vec<[EntityId; 2]>) {
        let mut next = uniform(seed);
        let mut at = |x: f64, y: f64| DVec2::new(x + next(), y + next());
        let mut sk = Sketch::new();
        let (a, b) = (at(0.0, -3.0), at(1.0, 4.0));
        sk.add_line(a.x, a.y, b.x, b.y);
        let p = at(-1.0, 0.0);
        sk.add_point(p.x, p.y);
        sk.add_arc(p.x, p.y, 2.0, 0.3, 1.8);
        let mut pairs = Vec::new();
        for kind in 0..9 {
            pairs.push([0.0, 1.0].map(|k| {
                let (p, q) = (at(2.0 + k, 1.0), at(4.0, 2.0 - k));
                let (r, start, end) = (0.8 + 0.3 * k, 0.4 + k, 2.0 + 1.5 * k);
                // (A hyperbola or a parabola goes far quickly.)
                let (from, to) = (-0.3 - 0.5 * k, 1.2 + 0.4 * k);
                match kind {
                    0 => sk.add_point(p.x, p.y),
                    1 => sk.add_line(p.x, p.y, q.x, q.y),
                    2 => sk.add_circle(p.x, p.y, r),
                    3 => sk.add_arc(p.x, p.y, r, start, end),
                    4 => sk.add_ellipse(p, q, r),
                    5 => sk.add_ellipse_arc(p, q, r, start, end),
                    7 => sk.add_hyperbola_arc(p, q, r, from, to),
                    8 => sk.add_parabola_arc(p, p + (q - p) * 0.4, from, to),
                    _ => {
                        let controls = [p, at(2.5, 2.0), at(3.0, -k), q, at(5.0, 1.0)];
                        let mut spline = Spline::clamped(3, 5);
                        spline.weights = vec![1.0, 2.0, 0.5, 1.0, 1.5];
                        sk.add_nurbs(spline, &controls)
                    }
                }
            }));
        }
        (sk, pairs)
    }

    fn ways() -> [By; 4] {
        let turn = |about| By::Turn {
            about,
            angle_rad: 2.2,
        };
        [
            By::Mirror(0),
            By::Move {
                from: PointRef::LineStart(0),
                to: PointRef::ArcEnd(2),
                times: 1.5,
            },
            turn(PointRef::Point(1)),
            turn(PointRef::ArcStart(2)),
        ]
    }

    /// The derivatives are those of the residuals, and no equation is left
    /// without any.
    pub(crate) fn check(c: &Constraint, sk: &Sketch) {
        let (params, entities) = (sk.params_snapshot(), &sk.entities);
        let n = c.equation_count(entities);
        let at = |c: &Constraint, params: &[f64]| {
            let mut out = vec![f64::NAN; n];
            c.residuals(params, entities, &mut out);
            assert!(out.iter().all(|v| v.is_finite()), "{c:?}");
            out
        };
        let mut rows = vec![Vec::new(); n];
        c.jacobian(&params, entities, &mut rows);
        assert!(rows.iter().all(|row| !row.is_empty()), "{c:?}");
        let h = 1e-6;
        let differences = |above: Vec<f64>, below: Vec<f64>| -> Vec<f64> {
            let pairs = above.iter().zip(&below);
            pairs.map(|(a, b)| (a - b) / (2.0 * h)).collect()
        };
        for p in 0..params.len() {
            let moved = |by: f64| {
                let mut params = params.clone();
                params[p] += by;
                at(c, &params)
            };
            for (row, fd) in rows.iter().zip(differences(moved(h), moved(-h))) {
                let entries = row.iter().filter(|(q, _)| *q == p);
                let analytic: f64 = entries.map(|(_, v)| v).sum();
                assert!((analytic - fd).abs() < 1e-7, "{c:?}, {p}: {analytic}, {fd}");
            }
        }
        if let Some(value) = c.value() {
            let driven = |by: f64| {
                let mut c = c.clone();
                c.set_value(value + by);
                at(&c, &params)
            };
            for (row, fd) in differences(driven(h), driven(-h)).into_iter().enumerate() {
                let analytic = c.value_slope(row, &params, entities);
                assert!(
                    (analytic - fd).abs() < 1e-7,
                    "{c:?}, {row}: {analytic}, {fd}"
                );
            }
        }
    }

    #[test]
    fn a_copy_is_where_its_equations_hold() {
        for seed in 0..3 {
            let (sk, pairs) = fixture(seed);
            for [of, is] in pairs {
                for by in ways() {
                    let copy = |is| Constraint::Copy {
                        of,
                        is,
                        by: Box::new(by),
                    };
                    check(&copy(is), &sk);
                    let mut sk = sk.clone();
                    let (drawn, c) = sk.add_copy(of, by);
                    check(&copy(drawn), &sk);
                    let n = sk.entity_params(of).len();
                    assert_eq!(copy(drawn).equation_count(&sk.entities), n);
                    let mut out = vec![1.0; n];
                    copy(drawn).residuals(&sk.params_snapshot(), &sk.entities, &mut out);
                    assert!(out.iter().all(|v| v.abs() < 1e-14), "{by:?}: {out:?}");
                    if let Some(angle) = sk.measure(c) {
                        assert!((angle - 2.2).abs() < 1e-14, "{by:?}: {angle}");
                    }
                }
            }
        }
    }

    /// The image of an entity is that of its curve, point by point.
    #[test]
    fn the_image_of_a_curve_is_that_of_its_points() {
        let (mut sk, pairs) = fixture(5);
        for [of, _] in pairs.into_iter().skip(1) {
            for by in ways() {
                let (is, _) = sk.add_copy(of, by);
                let (params, entities) = (sk.params_snapshot(), &sk.entities);
                let drawn = |t: f64| {
                    let e = &entities[of];
                    let on = crate::curve::contains(e, &params, t);
                    on.then(|| crate::curve::jet(e, &params, t).point)
                };
                let mut on = 0;
                for p in (0..40).filter_map(|k| drawn(0.17 * f64::from(k) - 0.05)) {
                    let image = by.image(p, &params, entities);
                    let e = &entities[is];
                    let t = crate::curve::nearest(e, &params, image);
                    let off = (crate::curve::jet(e, &params, t).point - image).length();
                    assert!(off < 1e-7, "{:?} {by:?}: {off}", e.kind);
                    assert!(crate::curve::contains(e, &params, t), "{:?} {by:?}", e.kind);
                    on += 1;
                }
                assert!(on > 3, "{on}");
            }
        }
    }

    /// However close the first points of a group are, what it is stated by is
    /// as far apart as any.
    #[test]
    fn a_group_is_stated_by_points_far_apart() {
        let mut sk = Sketch::new();
        let group = [
            sk.add_line(0.0, 0.0, 1e-9, 0.0),
            sk.add_line(3.0, 0.0, 4.0, 0.0),
            sk.add_point(-6.0, 1.0),
            sk.add_point(0.5, 0.5),
        ];
        let shape: Vec<f64> = (group.iter())
            .flat_map(|&e| sk.entity_params(e).to_vec())
            .collect();
        let found = Group::new(&group, &shape, &sk.entities).reference();
        let mut ends = [found.a.unwrap().1, found.b.unwrap().1];
        ends.sort_by(|p, q| p.x.total_cmp(&q.x));
        assert_eq!(ends, [DVec2::new(-6.0, 1.0), DVec2::new(4.0, 0.0)]);
    }

    /// The ends of an arc are where they are at any turn of their angles.
    #[test]
    fn angles_are_compared_at_any_turn() {
        let mut sk = Sketch::new();
        let mirror = sk.add_line(0.0, 0.0, 1.0, 3.0);
        let arc = sk.add_arc(2.0, 1.0, 0.5, 0.4, 2.0);
        let (copy, c) = sk.add_copy(arc, By::Mirror(mirror));
        let rigid = sk.add_rigid(&[copy]);
        let mut params = sk.params_snapshot();
        params[sk.entities[copy].param(3)] += 2.0 * TAU;
        params[sk.entities[copy].param(4)] -= TAU;
        for c in [c, rigid] {
            let c = &sk.constraints()[c];
            let mut out = vec![1.0; c.equation_count(&sk.entities)];
            c.residuals(&params, &sk.entities, &mut out);
            assert!(out.iter().all(|v| v.abs() < 1e-13), "{c:?}: {out:?}");
        }
    }

    /// Those of a hyperbola or a parabola are not angles: a whole turn on is
    /// somewhere else.
    #[test]
    fn the_ends_of_a_hyperbola_or_a_parabola_are_no_angles() {
        let mut sk = Sketch::new();
        let mirror = sk.add_line(0.0, 0.0, 1.0, 3.0);
        let curves = [
            sk.add_hyperbola_arc((2.0, 1.0), (3.0, 1.5), 0.5, -0.4, 1.0),
            sk.add_parabola_arc((2.0, 1.0), (2.5, 1.8), -0.4, 1.0),
        ];
        for curve in curves {
            let (copy, c) = sk.add_copy(curve, By::Mirror(mirror));
            let rigid = sk.add_rigid(&[copy]);
            let end = sk.entities[copy].param(sk.entities[copy].kind.ends().unwrap() + 1);
            let mut params = sk.params_snapshot();
            params[end] += TAU;
            for c in [c, rigid] {
                let c = &sk.constraints()[c];
                let mut out = vec![0.0; c.equation_count(&sk.entities)];
                c.residuals(&params, &sk.entities, &mut out);
                let most = out.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
                assert!((most - TAU).abs() < 1e-12, "{c:?}: {out:?}");
            }
        }
    }

    #[test]
    fn a_group_has_the_freedoms_of_a_body() {
        let (mut sk, pairs) = fixture(2);
        let arc = sk.add_arc(1.0, 2.0, 0.5, 0.2, 2.0);
        let about = [
            sk.add_circle(1.0, 2.0, 0.7),
            sk.add_point(1.0, 2.0),
            sk.add_circle(1.0, 2.0, 0.9),
        ];
        let of_each: Vec<EntityId> = pairs.iter().map(|pair| pair[0]).collect();
        let groups = [
            (of_each, 3),
            (vec![pairs[1][0]], 3),
            (vec![pairs[3][0]], 3),
            (vec![pairs[4][0], pairs[5][1]], 3),
            (vec![about[0], arc, about[1]], 3),
            // A turn about the centre is none.
            (about.to_vec(), 2),
            (vec![pairs[0][0]], 2),
            (vec![], 0),
        ];
        for (group, freedoms) in groups {
            let mut own = sk.clone();
            let c = own.add_rigid(&group);
            let c = own.constraints()[c].clone();
            let total: usize = group.iter().map(|&e| own.entity_params(e).len()).sum();
            assert_eq!(
                c.equation_count(&own.entities),
                total - freedoms,
                "{group:?}"
            );
            check(&c, &own);
            // Moved as a body it is still the shape, and the derivatives are
            // right away from there too.
            let mut params = own.params_snapshot();
            let turn = DVec2::from_angle(2.5);
            for &e in &group {
                let e = &own.entities[e];
                let layout = Layout::of(e);
                for k in 0..layout.points {
                    let p = turn.rotate(pair(&params, e, 2 * k)) + DVec2::new(7.0, -3.0);
                    p.write_to_slice(&mut params[e.param(2 * k)..]);
                }
                if e.kind == EntityKind::Arc {
                    layout
                        .ends()
                        .into_iter()
                        .flatten()
                        .for_each(|k| params[e.param(k)] += 2.5);
                }
            }
            let mut out = vec![1.0; total - freedoms];
            c.residuals(&params, &own.entities, &mut out);
            assert!(out.iter().all(|v| v.abs() < 1e-13), "{group:?}: {out:?}");
            own.set_params(params);
            own.drift_free_params(0.3, 4);
            check(&c, &own);
        }
    }
}
