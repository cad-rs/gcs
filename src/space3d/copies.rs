//! Copies in a 3D sketch: an entity that is the image of another under a
//! mirror in a plane, a move, or a turn about a line
//! ([`SpaceConstraint::Copy`](crate::space3d::SpaceConstraint::Copy)), as a
//! 2D sketch has them ([`crate::By`]).
//!
//! What is copied is what the entity is, not how it is stored, so that a copy
//! takes as many freedoms as its entity has. A point is held where the image
//! of the original's is, three equations. A direction — the axis of a
//! cylinder, a cone or a torus, the normal of a plane — is held along the
//! image of the original's, two, since how long it is stored is no part of
//! it. The axis of a cylinder goes through the image of the point of the
//! original's, two, since where along it that point is stored is none either.
//! A radius, the angle of a cone, the radii of a torus are the original's. A
//! plane goes through the image of the original's point nearest the origin.
//!
//! A circle or an arc lies in the plane of its frame, which is no parameter:
//! it can only be moved, and keeps its original's frame.

use crate::portable::Portable;
use glam::{DMat3, DVec3};

use crate::space3d::constraint::{
    guarded_norm, on_line_gradients, plane_foot, plane_foot_gradient, sine_gradients, sines,
    two_of, vec3,
};
use crate::space3d::entity::{SpaceEntity, SpaceEntityId, SpaceEntityKind, SpacePointRef};
use crate::system::SparseRow;

/// How a copy lies to its original in space.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SpaceBy {
    /// On the other side of this plane.
    Mirror(SpaceEntityId),
    /// As far from it as `times` the way from one point to another.
    Move {
        /// Where the way starts.
        from: SpacePointRef,
        /// Where it ends.
        to: SpacePointRef,
        /// How many times the way.
        times: f64,
    },
    /// Turned about a line, the right hand's way about the direction from its
    /// start to its end. The angle is the value of the constraint
    /// ([`crate::space3d::SpaceConstraint::value`]).
    Turn {
        /// The line it turns about.
        axis: SpaceEntityId,
        /// By how much, in radians.
        angle_rad: f64,
    },
}

impl SpaceBy {
    /// The entity it is made by that is no point: the plane of a mirror, the
    /// line of a turn.
    pub(crate) fn entity(&self) -> Option<SpaceEntityId> {
        match *self {
            SpaceBy::Mirror(plane) => Some(plane),
            SpaceBy::Turn { axis, .. } => Some(axis),
            SpaceBy::Move { .. } => None,
        }
    }

    /// The same with that entity `f` of it.
    pub(crate) fn renumber_entity(&mut self, f: &mut dyn FnMut(SpaceEntityId) -> SpaceEntityId) {
        match self {
            SpaceBy::Mirror(plane) => *plane = f(*plane),
            SpaceBy::Turn { axis, .. } => *axis = f(*axis),
            SpaceBy::Move { .. } => {}
        }
    }

    /// The points it names.
    pub(crate) fn points_mut(&mut self) -> Vec<&mut SpacePointRef> {
        match self {
            SpaceBy::Move { from, to, .. } => vec![from, to],
            _ => Vec::new(),
        }
    }

    /// Whether every number it carries is finite.
    pub(crate) fn has_finite_values(&self) -> bool {
        match *self {
            SpaceBy::Mirror(_) => true,
            SpaceBy::Move { times, .. } => times.is_finite(),
            SpaceBy::Turn { angle_rad, .. } => angle_rad.is_finite(),
        }
    }
}

/// `v vᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// The matrix of `u ×`.
fn cross_matrix(u: DVec3) -> DMat3 {
    DMat3::from_cols(u.cross(DVec3::X), u.cross(DVec3::Y), u.cross(DVec3::Z))
}

/// What a copy is made by, where the geometry stands: the image of a point,
/// of a direction, and how each moves with what makes it.
struct Map {
    /// The part that turns directions, and points about where it starts.
    linear: DMat3,
    shape: Shape,
}

enum Shape {
    /// In the plane `n · x = d`, its parameters from `first` on.
    Mirror { n: DVec3, d: f64, first: usize },
    /// By `times` the way from `from` to `to`, the parameters of each.
    Move {
        way: DVec3,
        from: [usize; 3],
        to: [usize; 3],
        times: f64,
    },
    /// About the line from `a`, along `u` (the unit of `w`, `length` long),
    /// by the angle whose cosine and sine are `c` and `s`; the line's
    /// parameters from `first` on.
    Turn {
        a: DVec3,
        u: DVec3,
        length: f64,
        c: f64,
        s: f64,
        first: usize,
    },
}

impl Map {
    fn new(by: &SpaceBy, params: &[f64], entities: &[SpaceEntity]) -> Self {
        match *by {
            SpaceBy::Mirror(plane) => {
                let first = entities[plane].param_start;
                let (n, d) = (vec3(params, first), params[first + 3]);
                let m = guarded_norm(n).0.powi(2);
                Self {
                    linear: DMat3::IDENTITY - outer(n, n) * (2.0 / m),
                    shape: Shape::Mirror { n, d, first },
                }
            }
            SpaceBy::Move { from, to, times } => {
                let indices = |p: SpacePointRef| {
                    let (x, y, z) = p.param_indices(entities);
                    [x, y, z]
                };
                let (from, to) = (indices(from), indices(to));
                let at = |i: [usize; 3]| DVec3::new(params[i[0]], params[i[1]], params[i[2]]);
                Self {
                    linear: DMat3::IDENTITY,
                    shape: Shape::Move {
                        way: at(to) - at(from),
                        from,
                        to,
                        times,
                    },
                }
            }
            SpaceBy::Turn { axis, angle_rad } => {
                let first = entities[axis].param_start;
                let a = vec3(params, first);
                let w = vec3(params, first + 3) - a;
                let length = guarded_norm(w).0;
                let u = w / length;
                let (s, c) = angle_rad.sine_cosine();
                let linear = DMat3::IDENTITY * c + cross_matrix(u) * s + outer(u, u) * (1.0 - c);
                Self {
                    linear,
                    shape: Shape::Turn {
                        a,
                        u,
                        length,
                        c,
                        s,
                        first,
                    },
                }
            }
        }
    }

    /// The image of the point `p` (`point`) or of the direction `p`.
    fn image(&self, p: DVec3, point: bool) -> DVec3 {
        match self.shape {
            Shape::Mirror { n, d, .. } if point => {
                let m = guarded_norm(n).0.powi(2);
                p - n * (2.0 * (n.dot(p) - d) / m)
            }
            Shape::Move { way, times, .. } if point => p + way * times,
            Shape::Turn { a, .. } if point => a + self.linear * (p - a),
            _ => self.linear * p,
        }
    }

    /// How the image of `p` (a point if `point`, else a direction) moves with
    /// each parameter of what makes it, and with the angle of a turn.
    fn moves(&self, p: DVec3, point: bool) -> (Vec<(usize, DVec3)>, DVec3) {
        match self.shape {
            Shape::Mirror { n, d, first } => {
                let m = guarded_norm(n).0.powi(2);
                // f = p − 2 q n / m, with q = n · p − d (or n · p of a
                // direction, which no offset moves).
                let q = n.dot(p) - if point { d } else { 0.0 };
                let mut by: Vec<(usize, DVec3)> = (0..3)
                    .map(|k| {
                        let e = DVec3::AXES[k];
                        let column = (n * p[k] + e * q - n * (2.0 * q * n[k] / m)) * (-2.0 / m);
                        (first + k, column)
                    })
                    .collect();
                let by_offset = if point { n * (2.0 / m) } else { DVec3::ZERO };
                by.push((first + 3, by_offset));
                (by, DVec3::ZERO)
            }
            Shape::Move {
                from, to, times, ..
            } => {
                if !point {
                    return (Vec::new(), DVec3::ZERO);
                }
                let mut by = Vec::with_capacity(6);
                for k in 0..3 {
                    by.push((to[k], DVec3::AXES[k] * times));
                    by.push((from[k], -DVec3::AXES[k] * times));
                }
                (by, DVec3::ZERO)
            }
            Shape::Turn {
                a,
                u,
                length,
                c,
                s,
                first,
            } => {
                let x = if point { p - a } else { p };
                // How R x moves with u, and u with the way along the line.
                let by_u = DMat3::from_cols_array_2d(&[0, 1, 2].map(|k| {
                    let e = DVec3::AXES[k];
                    (e.cross(x) * s + (e * u.dot(x) + u * x[k]) * (1.0 - c)).to_array()
                }));
                let by_way = by_u * ((DMat3::IDENTITY - outer(u, u)) / length);
                let mut by = Vec::with_capacity(6);
                for j in 0..3 {
                    let e = DVec3::AXES[j];
                    let at_start = if point {
                        e - self.linear * e - by_way.col(j)
                    } else {
                        -by_way.col(j)
                    };
                    by.push((first + j, at_start));
                    by.push((first + 3 + j, by_way.col(j)));
                }
                let by_angle = -x * s + u.cross(x) * c + u * (u.dot(x) * s);
                (by, by_angle)
            }
        }
    }
}

/// What a copy holds of its entity: a piece of its parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Piece {
    /// The point from this parameter on.
    Point(usize),
    /// The axis of a cylinder: through the point from the first parameter on,
    /// along the direction from the second.
    OnAxis(usize, usize),
    /// The direction from this parameter on.
    Direction(usize),
    /// This parameter.
    Scalar(usize),
    /// A plane: its normal, then its distance from the origin.
    Plane,
}

impl Piece {
    fn rows(self) -> usize {
        match self {
            Piece::Point(_) | Piece::Plane => 3,
            Piece::OnAxis(..) | Piece::Direction(_) => 2,
            Piece::Scalar(_) => 1,
        }
    }
}

/// What a copy of an entity like `e` holds.
fn pieces(e: &SpaceEntity) -> Vec<Piece> {
    use Piece::*;
    match e.kind {
        SpaceEntityKind::SpacePoint => vec![Point(0)],
        SpaceEntityKind::SpaceLine => vec![Point(0), Point(3)],
        SpaceEntityKind::Sphere | SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc => {
            vec![Point(0), Scalar(3)]
        }
        SpaceEntityKind::Cylinder => vec![OnAxis(0, 3), Direction(3), Scalar(6)],
        SpaceEntityKind::Cone => vec![Point(0), Direction(3), Scalar(6)],
        SpaceEntityKind::Torus => vec![Point(0), Direction(3), Scalar(6), Scalar(7)],
        SpaceEntityKind::Plane => vec![Plane],
        SpaceEntityKind::SpaceSpline | SpaceEntityKind::Surface => {
            (0..e.control_point_count).map(|k| Point(3 * k)).collect()
        }
        // (A workplane's frame is not copied: see `misfit`.)
        SpaceEntityKind::Variable | SpaceEntityKind::Frame => Vec::new(),
    }
}

/// What [`misfit`] says of a copy of an entity that is that entity.
pub(crate) const OF_ITSELF: &str = "makes an entity a copy of itself";

/// What is wrong with a copy of `of` as `is` by `by`, if something is.
pub(crate) fn misfit(
    of: SpaceEntityId,
    is: SpaceEntityId,
    by: &SpaceBy,
    entities: &[SpaceEntity],
) -> Option<&'static str> {
    let (a, b) = (&entities[of], &entities[is]);
    let same = a.kind == b.kind && a.param_count() == b.param_count();
    if a.kind == SpaceEntityKind::Frame {
        return Some("is the frame of a workplane, which is not copied");
    }
    if of == is {
        return Some(OF_ITSELF);
    }
    if !same {
        return Some("has a copy that is another entity than its original");
    }
    if by.entity() == Some(is) {
        return Some("is made by its own copy");
    }
    if a.frame != b.frame {
        return Some("has a copy of a circle or an arc in another plane than its original's");
    }
    uncopyable(of, a, by)
}

/// What is wrong with copying `e`, entity `of`, by `by`, if something is:
/// what has no copies, or none made so.
pub(crate) fn uncopyable(of: SpaceEntityId, e: &SpaceEntity, by: &SpaceBy) -> Option<&'static str> {
    match e.kind {
        SpaceEntityKind::Variable => Some("copies a variable, which is no geometry"),
        _ if by.entity() == Some(of) => Some("is made by its own original"),
        SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc
            if !matches!(by, SpaceBy::Move { .. }) =>
        {
            Some("turns or mirrors a circle or an arc, whose plane is held where it is drawn")
        }
        _ => None,
    }
}

/// The parameters of `e` moved by `shift`: [`image_of`] it under a move whose
/// way is known.
pub(crate) fn image_moved(e: &SpaceEntity, shift: DVec3, params: &[f64]) -> Vec<f64> {
    let map = Map {
        linear: DMat3::IDENTITY,
        shape: Shape::Move {
            way: shift,
            from: [0; 3],
            to: [0; 3],
            times: 1.0,
        },
    };
    image_with(e, &map, params)
}

/// The parameters of the image of the entity `e` under `by`: a copy drawn
/// where it is to be. A direction is turned as it is stored, and a circle's or
/// an arc's frame is not touched.
pub(crate) fn image_of(
    e: &SpaceEntity,
    by: &SpaceBy,
    params: &[f64],
    entities: &[SpaceEntity],
) -> Vec<f64> {
    image_with(e, &Map::new(by, params, entities), params)
}

/// The parameters of the image of `e` under `map`.
fn image_with(e: &SpaceEntity, map: &Map, params: &[f64]) -> Vec<f64> {
    let mut out = params[e.params()].to_vec();
    fn put(out: &mut [f64], k: usize, v: DVec3) {
        out[k..k + 3].copy_from_slice(&v.to_array());
    }
    for piece in pieces(e) {
        let at = |k: usize| vec3(params, e.param(k));
        match piece {
            Piece::Point(k) | Piece::OnAxis(k, _) => put(&mut out, k, map.image(at(k), true)),
            Piece::Direction(k) => put(&mut out, k, map.image(at(k), false)),
            Piece::Scalar(_) => {}
            Piece::Plane => {
                let (n, d) = (at(0), params[e.param(3)]);
                let normal = map.image(n, false);
                let through = map.image(plane_foot(n, d), true);
                put(&mut out, 0, normal);
                out[3] = normal.dot(through);
            }
        }
    }
    out
}

/// A copy: the original, the copy, and how the one is made from the other.
pub(crate) struct Copied<'a> {
    of: &'a SpaceEntity,
    is: &'a SpaceEntity,
    by: &'a SpaceBy,
    entities: &'a [SpaceEntity],
    /// What it holds: nothing, when the model check has something to say of
    /// the two.
    pieces: Vec<Piece>,
}

impl<'a> Copied<'a> {
    pub(crate) fn new(
        of: SpaceEntityId,
        is: SpaceEntityId,
        by: &'a SpaceBy,
        entities: &'a [SpaceEntity],
    ) -> Self {
        let (a, b) = (&entities[of], &entities[is]);
        let fits = a.kind == b.kind && a.param_count() == b.param_count();
        Self {
            of: a,
            is: b,
            by,
            entities,
            pieces: if fits { pieces(a) } else { Vec::new() },
        }
    }

    pub(crate) fn equation_count(&self) -> usize {
        self.pieces.iter().map(|p| p.rows()).sum()
    }

    /// Every equation in turn: `out` is given what it comes to at `params`,
    /// how it changes with each parameter, and with the angle of a turn.
    fn equations(&self, params: &[f64], out: &mut dyn FnMut(f64, SparseRow, f64)) {
        let map = Map::new(self.by, params, self.entities);
        let (of, is) = (self.of, self.is);
        let at = |e: &SpaceEntity, k: usize| vec3(params, e.param(k));
        // Adds to `row` what a change `by` of the image of `x` (a point if
        // `point`) comes from, at the parameters of `x` from `first` on; and
        // gives how much the angle moves it.
        let chain = |row: &mut SparseRow, x: DVec3, point: bool, first: usize, by: DVec3| {
            let back = map.linear.transpose() * by;
            row.extend((0..3).map(|k| (first + k, back[k])));
            let (moves, by_angle) = map.moves(x, point);
            row.extend(moves.into_iter().map(|(q, d)| (q, by.dot(d))));
            by.dot(by_angle)
        };
        for &piece in &self.pieces {
            match piece {
                Piece::Point(k) => {
                    let (p, q) = (at(of, k), at(is, k));
                    let off = q - map.image(p, true);
                    for (axis, unit) in DVec3::AXES.into_iter().enumerate() {
                        let mut row = vec![(is.param(k + axis), 1.0)];
                        let angle = chain(&mut row, p, true, of.param(k), -unit);
                        out(off[axis], row, angle);
                    }
                }
                Piece::OnAxis(k, axis) => {
                    let (p, d, q) = (at(of, k), at(of, axis), at(is, k));
                    let (start, along) = (map.image(p, true), map.image(d, false));
                    let x = q - start;
                    let size = guarded_norm(along).0;
                    let values = two_of(along, x.cross(along)).map(|v| v / size);
                    for (value, (by_point, by_start, by_end)) in
                        values.into_iter().zip(on_line_gradients(x, along))
                    {
                        let mut row: SparseRow =
                            (0..3).map(|j| (is.param(k + j), by_point[j])).collect();
                        let mut angle = chain(&mut row, p, true, of.param(k), by_start + by_end);
                        angle += chain(&mut row, d, false, of.param(axis), by_end);
                        out(value, row, angle);
                    }
                }
                Piece::Direction(k) => {
                    let (d, own) = (at(of, k), at(is, k));
                    self.parallel(&map, d, own, of.param(k), is.param(k), &chain, out);
                }
                Piece::Scalar(k) => {
                    let off = params[is.param(k)] - params[of.param(k)];
                    out(off, vec![(is.param(k), 1.0), (of.param(k), -1.0)], 0.0);
                }
                Piece::Plane => {
                    let (n, d) = (at(of, 0), params[of.param(3)]);
                    let (own, own_offset) = (at(is, 0), params[is.param(3)]);
                    self.parallel(&map, n, own, of.param(0), is.param(0), &chain, out);
                    // Through the image of the original's foot: the signed
                    // distance of that from the copy.
                    let foot = plane_foot(n, d);
                    let through = map.image(foot, true);
                    let (size, d_size) = guarded_norm(own);
                    let distance = (own.dot(through) - own_offset) / size;
                    let by_normal = through / size - own * (distance * 2.0 * d_size / size);
                    let mut row: SparseRow = (0..3).map(|j| (is.param(j), by_normal[j])).collect();
                    row.push((is.param(3), -1.0 / size));
                    // The foot moves with the original's normal and offset.
                    let by_through = own / size;
                    let toward = map.linear.transpose() * by_through;
                    let (foot_by_normal, foot_by_offset) = plane_foot_gradient(n, d, toward);
                    row.extend((0..3).map(|j| (of.param(j), foot_by_normal[j])));
                    row.push((of.param(3), foot_by_offset));
                    let (moves, by_angle) = map.moves(foot, true);
                    row.extend(moves.into_iter().map(|(q, v)| (q, by_through.dot(v))));
                    out(distance, row, by_through.dot(by_angle));
                }
            }
        }
    }

    /// The two equations that hold the direction `own` (from parameter
    /// `own_first` on) along the image of `d` (from `first` on).
    #[allow(clippy::too_many_arguments)]
    fn parallel(
        &self,
        map: &Map,
        d: DVec3,
        own: DVec3,
        first: usize,
        own_first: usize,
        chain: &dyn Fn(&mut SparseRow, DVec3, bool, usize, DVec3) -> f64,
        out: &mut dyn FnMut(f64, SparseRow, f64),
    ) {
        let image = map.image(d, false);
        let values = sines(image, own, image);
        let gradients = sine_gradients(image, guarded_norm(image), own, guarded_norm(own), image);
        for (value, (by_image, by_own)) in values.into_iter().zip(gradients) {
            let mut row: SparseRow = (0..3).map(|j| (own_first + j, by_own[j])).collect();
            let angle = chain(&mut row, d, false, first, by_image);
            out(value, row, angle);
        }
    }

    pub(crate) fn residuals(&self, params: &[f64], out: &mut [f64]) {
        let mut left = out.iter_mut();
        self.equations(params, &mut |value, _, _| {
            if let Some(out) = left.next() {
                *out = value;
            }
        });
    }

    pub(crate) fn jacobian(&self, params: &[f64], out: &mut [SparseRow]) {
        let mut rows = out.iter_mut();
        self.equations(params, &mut |_, entries, _| {
            if let Some(row) = rows.next() {
                row.extend(entries);
            }
        });
    }

    /// How equation `row` goes with the angle of a turn.
    pub(crate) fn angle_slope(&self, row: usize, params: &[f64]) -> f64 {
        let mut slopes = Vec::with_capacity(self.equation_count());
        self.equations(params, &mut |_, _, angle| slopes.push(angle));
        slopes.get(row).copied().unwrap_or(0.0)
    }

    /// The angle a turn makes of the original's points, all taken together,
    /// about the line `axis` (the right hand's way about it): what a copy
    /// measures as its value.
    pub(crate) fn turned_by(&self, axis: SpaceEntityId, params: &[f64]) -> f64 {
        let line = &self.entities[axis];
        let a = vec3(params, line.param(0));
        let u = (vec3(params, line.param(3)) - a).normalize_or_zero();
        let flat = |v: DVec3| v - u * u.dot(v);
        let (mut cos, mut sin) = (0.0, 0.0);
        for &piece in &self.pieces {
            let (k, point) = match piece {
                Piece::Point(k) | Piece::OnAxis(k, _) => (k, true),
                Piece::Direction(k) => (k, false),
                Piece::Plane => (0, false),
                Piece::Scalar(_) => continue,
            };
            let from = |e: &SpaceEntity| {
                let x = vec3(params, e.param(k));
                flat(if point { x - a } else { x })
            };
            let (p, q) = (from(self.of), from(self.is));
            cos += p.dot(q);
            sin += u.dot(p.cross(q));
        }
        sin.arc_tangent2(cos)
    }
}
