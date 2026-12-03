//! Curves: how a 2D constraint sees a line, a circle, an ellipse or an arc
//! at one point of it.
//!
//! A curve is an entity with a point `C(t)` for every value of a
//! parameter `t`. What a constraint needs of it is the same for every
//! kind: where it is at `t`, which way it runs there (`C'`) and how that
//! turns along it (`C''`), and how the first two move when the curve's own
//! parameters do. A relation at a point — a point on a curve, two curves
//! tangent or at an angle where they meet — is written once against that
//! ([`crate::Constraint::TangentAt`] and its siblings), so a new kind of
//! curve is a new arm in this module and nothing in the constraints.
//!
//! | Kind   | `t`                             | `C(t)`                  |
//! |--------|---------------------------------|-------------------------|
//! | Line   | fraction of the way along it    | `start + t (end − start)` |
//! | Circle | angle from +X, counter-clockwise | `centre + r (cos t, sin t)` |
//! | Arc    | angle, as for the circle        | the same                |
//! | Ellipse | as [`crate::entity`] has it    | `centre + M cos t + N sin t`, with `M` and `N` from the centre to the major and the minor end |
//! | EllipseArc | as for the ellipse          | the same                |
//!
//! Neither a line nor an arc stops at its ends here: `t` outside them is a
//! point of the line, the circle or the ellipse it is a piece of, which is
//! how `PointOnLine` and `PointOnCircle` read them too. [`contains`] tells
//! whether a parameter is between the ends.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::DVec2;

use crate::entity::{Entity, EntityId, EntityKind, PointRef, CENTRED};

/// The kinds of entity that are curves.
pub(crate) const CURVES: &[EntityKind] = &[
    EntityKind::Line,
    EntityKind::Circle,
    EntityKind::Arc,
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
];

/// A curve at one value of its parameter.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Jet {
    /// `C(t)`.
    pub(crate) point: DVec2,
    /// `C'(t)`.
    pub(crate) d1: DVec2,
    /// `C''(t)`.
    pub(crate) d2: DVec2,
}

/// How `C(t)` and `C'(t)` move with one stored parameter.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Partial {
    /// Index into the sketch's parameter vector.
    pub(crate) param: usize,
    pub(crate) point: DVec2,
    pub(crate) d1: DVec2,
}

/// The axes of the ellipse `e`: from its centre to its major end, the unit
/// vector along its minor axis, and how fast the two turn as the major end
/// moves across them, one over the major radius. An ellipse of no major
/// radius has no axes: they read as zero, and still.
fn axes(e: &Entity, params: &[f64]) -> (DVec2, DVec2, f64) {
    let p = |k: usize| params[e.param(k)];
    let major = DVec2::new(p(2) - p(0), p(3) - p(1));
    let length = major.length();
    if length > 0.0 {
        (major, major.perp() / length, 1.0 / length)
    } else {
        (DVec2::ZERO, DVec2::ZERO, 0.0)
    }
}

/// The curve `e` at `t`. An entity that is no curve reads as a still point
/// at the origin: [`crate::Sketch::validate`] is what reports the model
/// that asks for it.
pub(crate) fn jet(e: &Entity, params: &[f64], t: f64) -> Jet {
    let p = |k: usize| params[e.param(k)];
    match e.kind {
        EntityKind::Line => {
            let start = DVec2::new(p(0), p(1));
            let along = DVec2::new(p(2), p(3)) - start;
            Jet {
                point: start + along * t,
                d1: along,
                d2: DVec2::ZERO,
            }
        }
        EntityKind::Circle | EntityKind::Arc => {
            let out = DVec2::from_angle(t) * p(2);
            Jet {
                point: DVec2::new(p(0), p(1)) + out,
                d1: out.perp(),
                d2: -out,
            }
        }
        EntityKind::Ellipse | EntityKind::EllipseArc => {
            let (major, across, _) = axes(e, params);
            let minor = across * p(4);
            let (sin, cos) = t.sin_cos();
            let out = major * cos + minor * sin;
            Jet {
                point: DVec2::new(p(0), p(1)) + out,
                d1: minor * cos - major * sin,
                d2: -out,
            }
        }
        EntityKind::Point | EntityKind::Contact => Jet::default(),
    }
}

/// The [`Partial`]s of the curve `e` at `t`, one per stored parameter that
/// `C` depends on at fixed `t` (an arc's angles are not among them: they
/// say where it ends, not where it runs).
pub(crate) fn partials(e: &Entity, params: &[f64], t: f64) -> Vec<Partial> {
    let of = |k: usize, point: DVec2, d1: DVec2| Partial {
        param: e.param(k),
        point,
        d1,
    };
    match e.kind {
        EntityKind::Line => vec![
            of(0, DVec2::X * (1.0 - t), -DVec2::X),
            of(1, DVec2::Y * (1.0 - t), -DVec2::Y),
            of(2, DVec2::X * t, DVec2::X),
            of(3, DVec2::Y * t, DVec2::Y),
        ],
        EntityKind::Circle | EntityKind::Arc => {
            let u = DVec2::from_angle(t);
            vec![
                of(0, DVec2::X, DVec2::ZERO),
                of(1, DVec2::Y, DVec2::ZERO),
                of(2, u, u.perp()),
            ]
        }
        EntityKind::Ellipse | EntityKind::EllipseArc => {
            let (_, across, inverse) = axes(e, params);
            let along = -across.perp();
            let b = params[e.param(4)];
            let (sin, cos) = t.sin_cos();
            // The major end moving by `by` carries the major axis with it and
            // turns the minor one, towards the major when it goes across.
            let major = |by: DVec2| {
                let turn = along * (-across.dot(by) * inverse * b);
                (by * cos + turn * sin, turn * cos - by * sin)
            };
            let (x, y) = (major(DVec2::X), major(DVec2::Y));
            vec![
                // The centre moving takes everything along, and the major
                // end is left behind.
                of(0, DVec2::X - x.0, -x.1),
                of(1, DVec2::Y - y.0, -y.1),
                of(2, x.0, x.1),
                of(3, y.0, y.1),
                of(4, across * sin, across * cos),
            ]
        }
        EntityKind::Point | EntityKind::Contact => Vec::new(),
    }
}

/// The parameter of the point of the curve `e` nearest to `at`. For an arc
/// it is taken from the turn that puts it between the arc's ends, when
/// there is one.
pub(crate) fn nearest(e: &Entity, params: &[f64], at: DVec2) -> f64 {
    let p = |k: usize| params[e.param(k)];
    let t = match e.kind {
        EntityKind::Line => {
            let start = DVec2::new(p(0), p(1));
            let along = DVec2::new(p(2), p(3)) - start;
            let t = (at - start).dot(along) / along.length_squared();
            // A line of no length is the same point at every parameter.
            if t.is_finite() {
                t
            } else {
                0.0
            }
        }
        EntityKind::Circle | EntityKind::Arc => {
            let out = (at - DVec2::new(p(0), p(1))) * p(2).signum();
            out.y.atan2(out.x)
        }
        EntityKind::Ellipse | EntityKind::EllipseArc => search(e, params, at, -PI, PI),
        EntityKind::Point | EntityKind::Contact => 0.0,
    };
    match e.kind.ends() {
        Some(start) if contains(e, params, t) => turn_after(p(start), t),
        _ => t,
    }
}

/// `t`, taken from the turn that comes after `start`, give or take the
/// tolerance [`contains`] has there.
fn turn_after(start: f64, t: f64) -> f64 {
    start + (t - start + ENDS).rem_euclid(TAU) - ENDS
}

/// How many places along a curve [`search`] looks at before it closes in.
const PLACES: u32 = 32;

/// The parameter of the point of the curve `e` nearest to `at`, for a curve
/// that has no formula for it: the nearest of [`PLACES`] spread evenly over
/// `lo..=hi`, and from there by halves to the bottom between its two
/// neighbours.
fn search(e: &Entity, params: &[f64], at: DVec2, lo: f64, hi: f64) -> f64 {
    let apart = (hi - lo) / f64::from(PLACES);
    let away = |t: &f64| (jet(e, params, *t).point - at).length_squared();
    let mut t = (0..=PLACES)
        .map(|k| lo + apart * f64::from(k))
        .min_by(|a, b| away(a).total_cmp(&away(b)))
        .unwrap_or(lo);
    let (mut left, mut right) = (t - apart, t + apart);
    while left < t && t < right {
        let Jet { point, d1, .. } = jet(e, params, t);
        // Which way the distance grows.
        if (point - at).dot(d1) > 0.0 {
            right = t;
        } else {
            left = t;
        }
        t = 0.5 * (left + right);
    }
    t
}

/// How far outside an end still counts as at it: a fraction of a line, an
/// angle of an arc.
const ENDS: f64 = 1.0e-9;

/// How far one step of a solve may take the parameter of a point on the
/// curve `e`: about as far as the tangent there says anything of the curve.
/// A line is its own tangent.
pub(crate) fn stride(e: &Entity) -> f64 {
    match e.kind {
        EntityKind::Circle | EntityKind::Arc | EntityKind::Ellipse | EntityKind::EllipseArc => 1.0,
        EntityKind::Line | EntityKind::Point | EntityKind::Contact => f64::INFINITY,
    }
}

/// Whether the point of the curve `e` at `t` is between its ends, the ends
/// included. A circle and an ellipse have none; an arc runs
/// counter-clockwise from its start to its end, whichever of the two is the
/// larger number.
pub(crate) fn contains(e: &Entity, params: &[f64], t: f64) -> bool {
    match e.kind {
        EntityKind::Line => (-ENDS..=1.0 + ENDS).contains(&t),
        EntityKind::Circle | EntityKind::Ellipse => t.is_finite(),
        EntityKind::Arc | EntityKind::EllipseArc => {
            let ends = e.param(e.kind.ends().unwrap_or(0));
            let (start, end) = (params[ends], params[ends + 1]);
            let sweep = if (end - start).abs() >= TAU {
                TAU
            } else {
                (end - start).rem_euclid(TAU)
            };
            t.is_finite() && (t - start + ENDS).rem_euclid(TAU) <= sweep + 2.0 * ENDS
        }
        EntityKind::Point | EntityKind::Contact => false,
    }
}

/// Where on its curve a point is.
#[derive(Debug, Clone, Copy)]
enum Place {
    /// At this `t`, whatever moves: an end of a line, an axis end of an
    /// ellipse.
    At(f64),
    /// At the `t` this parameter stores: an end of an arc, a contact.
    Stored(usize),
}

impl Place {
    fn t(self, params: &[f64]) -> f64 {
        match self {
            Place::At(t) => t,
            Place::Stored(param) => params[param],
        }
    }
}

/// The curve `point` is a point of by its own nature, and where on it.
/// `None` for a point entity and for a centre, which are on no curve, for a
/// contact that has lost its curve, and for the end of an entity that is no
/// arc.
fn place(point: PointRef, entities: &[Entity]) -> Option<(EntityId, Place)> {
    let end = |arc: usize| Some(entities[arc].param(entities[arc].kind.ends()?));
    Some(match point {
        PointRef::LineStart(line) => (line, Place::At(0.0)),
        PointRef::LineEnd(line) => (line, Place::At(1.0)),
        PointRef::MajorEnd(ellipse) => (ellipse, Place::At(0.0)),
        PointRef::MinorEnd(ellipse) => (ellipse, Place::At(FRAC_PI_2)),
        PointRef::ArcStart(arc) => (arc, Place::Stored(end(arc)?)),
        PointRef::ArcEnd(arc) => (arc, Place::Stored(end(arc)? + 1)),
        PointRef::OnCurve(contact) => {
            let stored = Place::Stored(entities[contact].param(0));
            (entities[contact].on?, stored)
        }
        PointRef::Point(_) | PointRef::Center(_) => return None,
    })
}

/// The middle of the arc `e` (of a circle), and what moves it: `None` for
/// any other entity.
pub(crate) fn arc_middle(e: &Entity, params: &[f64]) -> Option<(DVec2, Vec<(usize, DVec2)>)> {
    if e.kind != EntityKind::Arc {
        return None;
    }
    let (start, end) = (e.param(3), e.param(4));
    let t = 0.5 * (params[start] + turn_after(params[start], params[end]));
    let Jet { point, d1, .. } = jet(e, params, t);
    let mut moves: Vec<(usize, DVec2)> = partials(e, params, t)
        .into_iter()
        .map(|of| (of.param, of.point))
        .collect();
    moves.extend([(start, d1 * 0.5), (end, d1 * 0.5)]);
    Some((point, moves))
}

/// The curve `point` is a point of, if it is of one (see [`place`]).
pub(crate) fn curve_of(point: PointRef, entities: &[Entity]) -> Option<EntityId> {
    place(point, entities).map(|(curve, _)| curve)
}

/// The curve of `point` at that point. Its tangent `C'` is not a unit
/// vector: it is as long as the curve is fast, a line's length, a circle's
/// radius. All zero for a point that is on no curve.
pub(crate) fn jet_at(point: PointRef, params: &[f64], entities: &[Entity]) -> Jet {
    place(point, entities).map_or(Jet::default(), |(curve, at)| {
        jet(&entities[curve], params, at.t(params))
    })
}

/// How [`jet_at`] moves with every stored parameter it depends on: those of
/// the curve, then the one that says where on it the point is.
pub(crate) fn partials_at(point: PointRef, params: &[f64], entities: &[Entity]) -> Vec<Partial> {
    let Some((curve, at)) = place(point, entities) else {
        return Vec::new();
    };
    let (curve, t) = (&entities[curve], at.t(params));
    let mut partials = partials(curve, params, t);
    if let Place::Stored(param) = at {
        let Jet { d1, d2, .. } = jet(curve, params, t);
        partials.push(Partial {
            param,
            point: d1,
            d1: d2,
        });
    }
    partials
}

/// The nodes and weights of ten-point Gauss–Legendre quadrature over
/// `[−1, 1]`, those on one side of the middle.
const GAUSS: [(f64, f64); 5] = [
    (0.148_874_338_981_631_2, 0.295_524_224_714_752_9),
    (0.433_395_394_129_247_2, 0.269_266_719_309_996_3),
    (0.679_409_568_299_024_4, 0.219_086_362_515_982),
    (0.865_063_366_688_984_5, 0.149_451_349_150_580_6),
    (0.973_906_528_517_171_7, 0.066_671_344_308_688_1),
];

/// How closely two estimates of the length of a piece of a curve agree,
/// relative to it, when it is not halved any further.
const AGREED: f64 = 1.0e-13;

/// The places between `lo` and `hi` along the curve `e`, with their weights,
/// whose sum gives its length there to rounding. Where its speed is the same
/// all along one will do; elsewhere a piece is halved until that changes
/// nothing.
fn nodes(e: &Entity, params: &[f64], lo: f64, hi: f64) -> Vec<(f64, f64)> {
    if matches!(
        e.kind,
        EntityKind::Line | EntityKind::Circle | EntityKind::Arc
    ) {
        return vec![(0.5 * (lo + hi), hi - lo)];
    }
    let over = |lo: f64, hi: f64| {
        let (middle, half) = (0.5 * (lo + hi), 0.5 * (hi - lo));
        let nodes: Vec<(f64, f64)> = GAUSS
            .iter()
            .flat_map(|&(x, w)| [(middle - half * x, half * w), (middle + half * x, half * w)])
            .collect();
        let length = sum_speed(e, params, &nodes);
        (nodes, length)
    };
    let mut out = Vec::new();
    let mut pieces = vec![(lo, hi, over(lo, hi))];
    while let Some((lo, hi, (_, whole))) = pieces.pop() {
        let middle = 0.5 * (lo + hi);
        let (left, right) = (over(lo, middle), over(middle, hi));
        let halves = left.1 + right.1;
        let done = (halves - whole).abs() <= AGREED * halves.abs();
        if done || !(lo < middle && middle < hi) || !halves.is_finite() {
            out.extend(left.0);
            out.extend(right.0);
        } else {
            pieces.push((lo, middle, left));
            pieces.push((middle, hi, right));
        }
    }
    out
}

fn sum_speed(e: &Entity, params: &[f64], nodes: &[(f64, f64)]) -> f64 {
    nodes
        .iter()
        .map(|&(t, w)| w * jet(e, params, t).d1.length())
        .sum()
}

/// The piece of a curve from `from` to `to`: the curve, and the two places
/// with the `t` each is at, the second one after the first where the curve
/// closes on itself. `None` when they are on no curve, or not on one.
fn piece<'a>(
    from: PointRef,
    to: PointRef,
    params: &[f64],
    entities: &'a [Entity],
) -> Option<(&'a Entity, [(Place, f64); 2])> {
    let ((curve, start), (other, end)) = (place(from, entities)?, place(to, entities)?);
    if curve != other {
        return None;
    }
    let e = &entities[curve];
    let (lo, mut hi) = (start.t(params), end.t(params));
    if CENTRED.contains(&e.kind) {
        hi = turn_after(lo, hi);
    }
    Some((e, [(start, lo), (end, hi)]))
}

/// How far it is from `from` to `to` along the curve they are on, in the
/// direction in which its parameter grows: less than once round, where it
/// goes round. Zero when there is no such curve.
pub(crate) fn length(from: PointRef, to: PointRef, params: &[f64], entities: &[Entity]) -> f64 {
    piece(from, to, params, entities).map_or(0.0, |(e, [(_, lo), (_, hi)])| {
        sum_speed(e, params, &nodes(e, params, lo, hi))
    })
}

/// The derivatives of [`length`] over the stored parameters it depends on.
pub(crate) fn length_moves(
    from: PointRef,
    to: PointRef,
    params: &[f64],
    entities: &[Entity],
) -> Vec<(usize, f64)> {
    let Some((e, [start, end])) = piece(from, to, params, entities) else {
        return Vec::new();
    };
    let mut moves: Vec<(usize, f64)> = Vec::new();
    for (t, w) in nodes(e, params, start.1, end.1) {
        let along = jet(e, params, t).d1.normalize_or_zero();
        for (k, of) in partials(e, params, t).into_iter().enumerate() {
            if moves.len() == k {
                moves.push((of.param, 0.0));
            }
            moves[k].1 += w * along.dot(of.d1);
        }
    }
    for ((place, t), sign) in [(start, -1.0), (end, 1.0)] {
        if let Place::Stored(param) = place {
            moves.push((param, sign * jet(e, params, t).d1.length()));
        }
    }
    moves
}

/// An angular relation between two tangents, `√(|a|·|b|)·c`, with
/// `c = s·cos θ − k·sin θ` for the angle `θ` from `a` to `b`: the sine of
/// it (`s, k = 0, −1`), its cosine (`1, 0`) or `sin(α − θ)`
/// (`sin α, cos α`). The geometric mean of the two lengths makes it a
/// length, as in the relations between lines (which are this one at the
/// lines' own tangents). Returns the residual and its gradients over `a`
/// and `b`; a tangent of no length takes the relation with it, met and
/// still.
pub(crate) fn angular(a: DVec2, b: DVec2, s: f64, k: f64) -> (f64, DVec2, DVec2) {
    let (la, lb) = (a.length(), b.length());
    if !(la > 0.0 && lb > 0.0) {
        return (0.0, DVec2::ZERO, DVec2::ZERO);
    }
    let (ua, ub) = (a / la, b / lb);
    // Two roots rather than the root of the product: no underflow.
    let m = la.sqrt() * lb.sqrt();
    let c = s * ua.dot(ub) - k * ua.perp_dot(ub);
    // ∂(cross)/∂ua = (ub.y, −ub.x) = −ub⊥, ∂(cross)/∂ub = ua⊥.
    let by_ua = ub * s + ub.perp() * k;
    let by_ub = ua * s - ua.perp() * k;
    (
        m * c,
        (by_ua - ua * (0.5 * c)) * (m / la),
        (by_ub - ub * (0.5 * c)) * (m / lb),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A curve of each kind, with parameters that make none of them
    /// special: the ellipse is longer along its major axis, the arc of one
    /// across it.
    fn fixtures() -> (Vec<Entity>, Vec<f64>) {
        (
            vec![
                Entity::new(EntityKind::Line, 0),
                Entity::new(EntityKind::Circle, 4),
                Entity::new(EntityKind::Arc, 7),
                Entity::new(EntityKind::Ellipse, 12),
                Entity::new(EntityKind::EllipseArc, 17),
            ],
            vec![
                1.0, -2.0, 4.5, 0.5, // line
                0.3, 0.7, 2.2, // circle
                -1.0, 0.4, 1.7, 0.5, 2.9, // arc
                0.5, -0.3, 3.0, 1.1, 1.2, // ellipse
                -0.4, 0.9, -1.2, 2.0, 2.8, -0.7, 1.6, // arc of one
            ],
        )
    }

    #[test]
    fn the_derivatives_along_and_of_a_curve_are_those_of_its_points() {
        let (entities, params) = fixtures();
        let h = 1.0e-6;
        for e in &entities {
            for t in [-0.4, 0.3, 1.0, 2.1] {
                let at = jet(e, &params, t);
                let (up, down) = (jet(e, &params, t + h), jet(e, &params, t - h));
                let d1 = (up.point - down.point) / (2.0 * h);
                let d2 = (up.d1 - down.d1) / (2.0 * h);
                assert!((d1 - at.d1).length() < 1e-8, "{:?} at {t}", e.kind);
                assert!((d2 - at.d2).length() < 1e-8, "{:?} at {t}", e.kind);
                let listed = partials(e, &params, t);
                for i in 0..params.len() {
                    let moved = |by: f64| {
                        let mut p = params.clone();
                        p[i] += by;
                        jet(e, &p, t)
                    };
                    let (up, down) = (moved(h), moved(-h));
                    let of = listed.iter().find(|d| d.param == i);
                    let (point, d1) = of.map_or((DVec2::ZERO, DVec2::ZERO), |d| (d.point, d.d1));
                    let fd = (up.point - down.point) / (2.0 * h);
                    assert!((fd - point).length() < 1e-8, "{:?} param {i}", e.kind);
                    let fd = (up.d1 - down.d1) / (2.0 * h);
                    assert!((fd - d1).length() < 1e-8, "{:?} param {i}", e.kind);
                }
            }
        }
    }

    #[test]
    fn the_nearest_point_is_nearer_than_its_neighbours() {
        let (entities, params) = fixtures();
        for e in &entities {
            for at in [(3.0, 3.0), (-2.5, 0.2), (0.4, -4.0)] {
                let at = DVec2::from(at);
                let t = nearest(e, &params, at);
                let away = |t: f64| (jet(e, &params, t).point - at).length();
                for step in [-0.01, 0.01, 3.0] {
                    assert!(away(t) < away(t + step), "{:?} {at} {t}", e.kind);
                }
            }
        }
    }

    #[test]
    fn an_arc_contains_its_ends_and_what_is_between_them() {
        let of_a_circle =
            |a: f64, b: f64| (Entity::new(EntityKind::Arc, 0), vec![0.0, 0.0, 1.0, a, b]);
        let of_an_ellipse = |a: f64, b: f64| {
            let shape = vec![0.0, 0.0, 1.5, 0.5, 0.7, a, b];
            (Entity::new(EntityKind::EllipseArc, 0), shape)
        };
        arcs_contain(&of_a_circle);
        arcs_contain(&of_an_ellipse);
    }

    fn arcs_contain(arc: &dyn Fn(f64, f64) -> (Entity, Vec<f64>)) {
        // Across the angle where atan2 jumps, and a turn further round.
        for turn in [-TAU, 0.0, 2.0 * TAU] {
            let (e, p) = arc(0.75 * PI + turn, 1.25 * PI + turn);
            for (t, inside) in [
                (0.75 * PI, true),
                (PI, true),
                (-PI, true),
                (1.25 * PI, true),
                (0.7 * PI, false),
                (1.3 * PI, false),
                (0.0, false),
            ] {
                assert_eq!(contains(&e, &p, t), inside, "{t} with the arc at {turn}");
            }
            // Its points read back between the stored angles.
            for t in [0.75 * PI, PI, 1.25 * PI] {
                let found = nearest(&e, &p, jet(&e, &p, t).point);
                assert!((found - (t + turn)).abs() < 1e-12, "{found} for {t}");
            }
        }
        // Counter-clockwise from the larger angle to the smaller one.
        let (e, p) = arc(1.5 * PI, 0.5 * PI);
        assert!(contains(&e, &p, 0.0) && contains(&e, &p, 1.9 * PI));
        assert!(!contains(&e, &p, PI));
        // A whole turn contains everything.
        let (e, p) = arc(0.3, 0.3 + TAU);
        assert!((0..20).all(|i| contains(&e, &p, i as f64 * 0.37 - 3.0)));
    }

    #[test]
    fn ten_nodes_integrate_every_power_up_to_the_nineteenth() {
        for power in 0..20 {
            let sum: f64 = GAUSS
                .iter()
                .map(|&(x, w)| w * (x.powi(power) + (-x).powi(power)))
                .sum();
            let want = if power % 2 == 0 {
                2.0 / f64::from(power + 1)
            } else {
                0.0
            };
            assert!((sum - want).abs() < 1e-15, "{power}: {sum} not {want}");
        }
    }

    /// The length of a whole ellipse by the arithmetic–geometric mean, which
    /// has nothing in common with how it is measured here.
    fn perimeter(a: f64, b: f64) -> f64 {
        let (mut x, mut y) = (a, b);
        let mut c = (a * a - b * b).abs();
        let mut sum = 0.5 * c;
        let mut power = 0.5;
        while c > 1e-30 * a * a {
            let half = 0.5 * (x - y);
            (x, y) = (0.5 * (x + y), (x * y).sqrt());
            c = half * half;
            power *= 2.0;
            sum += power * c;
        }
        TAU * (a.max(b).powi(2) - sum) / x
    }

    #[test]
    fn an_ellipse_is_as_long_as_the_arithmetic_geometric_mean_has_it() {
        for b in [3.0, 2.999, 1.0, 0.1, 1e-3, 7.0] {
            let params = [1.0, 2.0, 1.0 + 3.0 * 0.6, 2.0 + 3.0 * 0.8, b];
            let e = Entity::new(EntityKind::Ellipse, 0);
            let want = perimeter(3.0, b);
            // All of it at once, and in pieces from anywhere.
            for cuts in [vec![0.0, TAU], vec![-1.3, 0.2, 0.21, 3.0, TAU - 1.3]] {
                let got: f64 = cuts
                    .windows(2)
                    .map(|w| sum_speed(&e, &params, &nodes(&e, &params, w[0], w[1])))
                    .sum();
                assert!((got - want).abs() < 1e-12 * want, "{b}: {got} not {want}");
            }
        }
        // Flat, it is there and back.
        let e = Entity::new(EntityKind::Ellipse, 0);
        let params = [0.0, 0.0, 3.0, 0.0, 0.0];
        let flat = sum_speed(&e, &params, &nodes(&e, &params, 0.3, 0.3 + TAU));
        assert!((flat - 12.0).abs() < 1e-11, "{flat}");
    }

    #[test]
    fn an_angular_relation_has_the_derivatives_of_its_residual() {
        let (a, b) = (DVec2::new(1.2, -0.7), DVec2::new(0.4, 2.1));
        for (s, k) in [(0.0, -1.0), (1.0, 0.0), (0.7f64.sin(), 0.7f64.cos())] {
            let (_, by_a, by_b) = angular(a, b, s, k);
            let h = 1.0e-6;
            for (axis, i) in [(DVec2::X, 0), (DVec2::Y, 1)] {
                let d = axis * h;
                let fd = (angular(a + d, b, s, k).0 - angular(a - d, b, s, k).0) / (2.0 * h);
                assert!((fd - by_a[i]).abs() < 1e-8);
                let fd = (angular(a, b + d, s, k).0 - angular(a, b - d, s, k).0) / (2.0 * h);
                assert!((fd - by_b[i]).abs() < 1e-8);
            }
        }
    }
}
