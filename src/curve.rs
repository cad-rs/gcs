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
//! | Spline | what its knots are in           | [`crate::spline`]       |
//!
//! Neither a line nor an arc stops at its ends here: `t` outside them is a
//! point of the line, the circle or the ellipse it is a piece of, which is
//! how `PointOnLine` and `PointOnCircle` read them too. A spline goes on as
//! the polynomials its first and last pieces are. [`contains`] tells whether
//! a parameter is between the ends.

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
    EntityKind::Spline,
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
    /// `C'''(t)`.
    pub(crate) d3: DVec2,
}

/// How `C(t)`, `C'(t)` and `C''(t)` move with one stored parameter.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Partial {
    /// Index into the sketch's parameter vector.
    pub(crate) param: usize,
    pub(crate) point: DVec2,
    pub(crate) d1: DVec2,
    pub(crate) d2: DVec2,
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
                ..Jet::default()
            }
        }
        EntityKind::Circle | EntityKind::Arc => {
            let out = DVec2::from_angle(t) * p(2);
            Jet {
                point: DVec2::new(p(0), p(1)) + out,
                d1: out.perp(),
                d2: -out,
                d3: -out.perp(),
            }
        }
        EntityKind::Ellipse | EntityKind::EllipseArc => {
            let (major, across, _) = axes(e, params);
            let minor = across * p(4);
            let (sin, cos) = t.sin_cos();
            let out = major * cos + minor * sin;
            let d1 = minor * cos - major * sin;
            Jet {
                point: DVec2::new(p(0), p(1)) + out,
                d1,
                d2: -out,
                d3: -d1,
            }
        }
        EntityKind::Spline => {
            let mut of = [DVec2::ZERO; 4];
            if let Some(spline) = &e.spline {
                let (first, shares) = spline.shares(t);
                for (i, share) in (first..).zip(shares) {
                    let control = DVec2::new(p(2 * i), p(2 * i + 1));
                    for (sum, by) in of.iter_mut().zip(share) {
                        *sum += control * by;
                    }
                }
            }
            let [point, d1, d2, d3] = of;
            Jet { point, d1, d2, d3 }
        }
        EntityKind::Point | EntityKind::Contact => Jet::default(),
    }
}

/// The [`Partial`]s of the curve `e` at `t`, one per stored parameter that
/// `C` depends on at fixed `t` (an arc's angles are not among them: they
/// say where it ends, not where it runs). Which those are, and their order,
/// is the same at every `t`: every control point of a spline is there,
/// whether or not it has a share in the point.
pub(crate) fn partials(e: &Entity, params: &[f64], t: f64) -> Vec<Partial> {
    let of = |k: usize, point: DVec2, d1: DVec2, d2: DVec2| Partial {
        param: e.param(k),
        point,
        d1,
        d2,
    };
    let still = DVec2::ZERO;
    match e.kind {
        EntityKind::Line => vec![
            of(0, DVec2::X * (1.0 - t), -DVec2::X, still),
            of(1, DVec2::Y * (1.0 - t), -DVec2::Y, still),
            of(2, DVec2::X * t, DVec2::X, still),
            of(3, DVec2::Y * t, DVec2::Y, still),
        ],
        EntityKind::Circle | EntityKind::Arc => {
            let u = DVec2::from_angle(t);
            vec![
                of(0, DVec2::X, still, still),
                of(1, DVec2::Y, still, still),
                of(2, u, u.perp(), -u),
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
                of(0, DVec2::X - x.0, -x.1, x.0),
                of(1, DVec2::Y - y.0, -y.1, y.0),
                of(2, x.0, x.1, -x.0),
                of(3, y.0, y.1, -y.0),
                of(4, across * sin, across * cos, -across * sin),
            ]
        }
        EntityKind::Spline => {
            let Some(spline) = &e.spline else {
                return Vec::new();
            };
            let (first, shares) = spline.shares(t);
            let share = |i: usize| {
                let k = i.checked_sub(first);
                k.and_then(|k| shares.get(k)).copied().unwrap_or_default()
            };
            (0..spline.count())
                .flat_map(|i| {
                    let [point, d1, d2, _] = share(i);
                    let along = |k, axis: DVec2| of(2 * i + k, axis * point, axis * d1, axis * d2);
                    [along(0, DVec2::X), along(1, DVec2::Y)]
                })
                .collect()
        }
        EntityKind::Point | EntityKind::Contact => Vec::new(),
    }
}

/// The parameter of the point of the curve `e` nearest to `at`. For an arc
/// it is taken from the turn that puts it between the arc's ends, when
/// there is one; of a spline it is between its ends.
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
        EntityKind::Spline => {
            let (start, end) = span(e);
            search(e, params, at, start, end).clamp(start, end)
        }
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

/// The parameters the spline `e` starts and ends at.
fn span(e: &Entity) -> (f64, f64) {
    e.spline.as_ref().map_or((0.0, 1.0), |spline| spline.ends())
}

/// How many pieces the curve `e` is made of: one, unless it is a spline.
fn pieces(e: &Entity) -> usize {
    e.spline.as_ref().map_or(1, |s| s.breaks().len() - 1)
}

/// How many places along a curve [`search`] looks at before it closes in,
/// in each of its pieces.
const PLACES: usize = 32;

/// The parameter of the point of the curve `e` nearest to `at`, for a curve
/// that has no formula for it: the nearest of [`PLACES`] a piece spread
/// evenly over `lo..=hi`, and from there by halves to the bottom between its
/// two neighbours.
fn search(e: &Entity, params: &[f64], at: DVec2, lo: f64, hi: f64) -> f64 {
    let places = PLACES * pieces(e);
    let apart = (hi - lo) / places as f64;
    let away = |t: &f64| (jet(e, params, *t).point - at).length_squared();
    let mut t = (0..=places)
        .map(|k| lo + apart * k as f64)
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

/// How far outside an end still counts as at it: a fraction of a line or a
/// spline, an angle of an arc.
const ENDS: f64 = 1.0e-9;

/// How far one step of a solve may take the parameter of a point on the
/// curve `e`: about as far as the tangent there says anything of the curve.
/// A line is its own tangent.
pub(crate) fn stride(e: &Entity) -> f64 {
    match e.kind {
        EntityKind::Circle | EntityKind::Arc | EntityKind::Ellipse | EntityKind::EllipseArc => 1.0,
        EntityKind::Spline => {
            let (start, end) = span(e);
            0.5 * (end - start) / pieces(e) as f64
        }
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
        EntityKind::Spline => {
            let (start, end) = span(e);
            let slack = ENDS * (end - start);
            (start - slack..=end + slack).contains(&t)
        }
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

/// Whether `t` is between the ends of the curve `e`, with no allowance for
/// rounding: what a limit asks (see [`contains`] for what a host does).
pub(crate) fn is_within(e: &Entity, params: &[f64], t: f64) -> bool {
    match (e.kind, e.kind.ends()) {
        (EntityKind::Line, _) => (0.0..=1.0).contains(&t),
        (EntityKind::Spline, _) => {
            let (start, end) = span(e);
            (start..=end).contains(&t)
        }
        (_, Some(ends)) => {
            let (start, end) = (params[e.param(ends)], params[e.param(ends + 1)]);
            (end - start).abs() >= TAU
                || (t - start).rem_euclid(TAU) <= (end - start).rem_euclid(TAU)
        }
        _ => true,
    }
}

/// Of a `t` that is not between the ends of the curve `e`, whether it is past
/// the end rather than before the start: on an arc, whichever is nearer.
pub(crate) fn is_past_the_end(e: &Entity, params: &[f64], t: f64) -> bool {
    match (e.kind, e.kind.ends()) {
        (EntityKind::Line, _) => t > 1.0,
        (EntityKind::Spline, _) => t > span(e).1,
        (_, Some(ends)) => {
            let (start, end) = (params[e.param(ends)], params[e.param(ends + 1)]);
            (t - end).rem_euclid(TAU) <= (start - t).rem_euclid(TAU)
        }
        _ => false,
    }
}

/// Where on its curve a point is.
#[derive(Debug, Clone, Copy)]
enum Place {
    /// At this `t`, whatever moves: an end of a line or a spline, an axis
    /// end of an ellipse.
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
/// `None` for a point entity, a centre and a control point, which are on no
/// curve, for a contact that has lost its curve, and for the end of an entity
/// that is no arc.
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
        PointRef::SplineStart(spline) => (spline, Place::At(span(&entities[spline]).0)),
        PointRef::SplineEnd(spline) => (spline, Place::At(span(&entities[spline]).1)),
        PointRef::Point(_) | PointRef::Center(_) | PointRef::Control { .. } => return None,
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
        let Jet { d1, d2, d3, .. } = jet(curve, params, t);
        partials.push(Partial {
            param,
            point: d1,
            d1: d2,
            d2: d3,
        });
    }
    partials
}

/// How much more one curve bends at a point than another at a point of it,
/// for two that are tangent there: the difference of the curvatures, the
/// second one's counted the other way when it runs the other way, times the
/// mean of the squares of two lengths, which makes it a length (of two
/// circles about the difference of the radii).
///
/// The lengths are how far each curve goes in one [`stride`], which for the
/// end of a spline is about the first leg of its control points, whatever its
/// knots are in. Both curves' second derivatives are measured across one
/// direction, the mean of the two tangents (the longer one counting for
/// more), rather than each across its own. Where the curves are tangent that
/// is the same; on the way there it keeps a spline that is drawn bending the
/// wrong way from having the bend it likes by shortening its first leg and
/// turning it a little. Measured over 500 such joints at a time: with each
/// across its own and the product of the two speeds, up to 113 ran out of
/// iterations; with this, none, and 18 of 4000 came out with the spline
/// leaving the other way.
#[derive(Debug, Clone, Copy)]
struct Bend {
    /// The residual.
    residual: f64,
    /// Its gradient over `C'` and `C''` of either curve.
    by: [(DVec2, DVec2); 2],
}

impl Bend {
    /// `a` and `b`: `C'` and `C''` of either curve, and its stride. A tangent
    /// of no length takes the relation with it, met and still.
    fn between(a: (DVec2, DVec2, f64), b: (DVec2, DVec2, f64)) -> Self {
        let way = if a.0.dot(b.0) < 0.0 { -1.0 } else { 1.0 };
        let (a1, a2) = (a.0 * a.2, a.1 * a.2 * a.2);
        let (b1, b2) = (b.0 * b.2 * way, b.1 * b.2 * b.2);
        let (la, lb) = (a1.length(), b1.length());
        if !(la > 0.0 && lb > 0.0) {
            return Self {
                residual: 0.0,
                by: [(DVec2::ZERO, DVec2::ZERO); 2],
            };
        }
        let (qa, qb) = (la * la, lb * lb);
        let sum = a1 * la + b1 * lb;
        let mean = sum / sum.length();
        // The curvatures, and what they are measured in.
        let (ka, kb) = (mean.perp_dot(a2) / qa, mean.perp_dot(b2) / qb);
        let square = 0.5 * (qa + qb);
        // The mean direction turns with either tangent; the length of one is
        // in its curvature and in the square.
        let turn = (b2.perp() / qb - a2.perp() / qa) * square;
        let turn = (turn - mean * mean.dot(turn)) / sum.length();
        let by_a1 = turn * la + a1 * (a1.dot(turn) / la + ka - kb - 2.0 * square * ka / qa);
        let by_b1 = turn * lb + b1 * (b1.dot(turn) / lb + ka - kb + 2.0 * square * kb / qb);
        let across = mean.perp() * square;
        Self {
            residual: (ka - kb) * square,
            by: [
                (by_a1 * a.2, across * (a.2 * a.2 / qa)),
                (by_b1 * (b.2 * way), across * (-b.2 * b.2 / qb)),
            ],
        }
    }

    fn at(a: PointRef, b: PointRef, params: &[f64], entities: &[Entity]) -> Self {
        let [a, b] = [a, b].map(|p| {
            let Jet { d1, d2, .. } = jet_at(p, params, entities);
            let stride = curve_of(p, entities).map_or(1.0, |curve| stride(&entities[curve]));
            // A line is as long as its parameter has it.
            (d1, d2, if stride.is_finite() { stride } else { 1.0 })
        });
        Self::between(a, b)
    }
}

/// How much more the curve of `a` bends there than that of `b` (see
/// [`Bend`]).
pub(crate) fn bend(a: PointRef, b: PointRef, params: &[f64], entities: &[Entity]) -> f64 {
    Bend::at(a, b, params, entities).residual
}

/// The derivatives of [`bend`] over the stored parameters it depends on.
pub(crate) fn bend_moves(
    a: PointRef,
    b: PointRef,
    params: &[f64],
    entities: &[Entity],
) -> Vec<(usize, f64)> {
    let by = Bend::at(a, b, params, entities).by;
    [a, b]
        .into_iter()
        .zip(by)
        .flat_map(|(p, (by_d1, by_d2))| {
            let partials = partials_at(p, params, entities).into_iter();
            partials.map(move |of| (of.param, by_d1.dot(of.d1) + by_d2.dot(of.d2)))
        })
        .collect()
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

/// The same next to the largest of the numbers the curve is stored in: what
/// their rounding is worth. A spline with its control points all in one place
/// has no other speed than that, and no two estimates of it ever agree.
const ROUNDING: f64 = 1.0e-15;

/// How often a smooth piece of a curve is halved at most, should that not do.
/// (The whole of an ellipse three thousand times as long as it is high takes
/// more than two hundred.)
const HALVINGS: usize = 2_000;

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
    // Piece by piece of a spline: where two meet it is not smooth.
    let mut cuts = vec![lo, hi];
    if let Some(spline) = &e.spline {
        let (low, high) = (lo.min(hi), lo.max(hi));
        let inside = |t: &f64| low < *t && *t < high;
        cuts.extend(spline.breaks().into_iter().filter(inside));
        cuts.sort_by(f64::total_cmp);
        if hi < lo {
            cuts.reverse();
        }
    }
    let rounding = ROUNDING * crate::numerics::largest(&params[e.params()]);
    let mut out = Vec::new();
    for ends in cuts.windows(2) {
        let mut halvings = 0;
        let mut pieces = vec![(ends[0], ends[1], over(ends[0], ends[1]))];
        while let Some((lo, hi, (nodes, whole))) = pieces.pop() {
            let middle = 0.5 * (lo + hi);
            let (left, right) = (over(lo, middle), over(middle, hi));
            let halves = left.1 + right.1;
            let enough = AGREED * halves.abs() + rounding;
            if (halves - whole).abs() <= enough || halvings == HALVINGS {
                out.extend(nodes);
            } else {
                halvings += 1;
                pieces.push((lo, middle, left));
                pieces.push((middle, hi, right));
            }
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
/// with the `t` each is at. Where the curve closes on itself the second is
/// after the first, less than once round; or, `nearest`, on whichever side of
/// it is nearer. `None` when they are on no curve, or not on one.
fn piece<'a>(
    from: PointRef,
    to: PointRef,
    nearest: bool,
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
        hi = if nearest {
            lo + (hi - lo + PI).rem_euclid(TAU) - PI
        } else {
            turn_after(lo, hi)
        };
    }
    Some((e, [(start, lo), (end, hi)]))
}

/// How far it is from `from` to `to` along the curve they are on, in the
/// direction in which its parameter grows: less than once round, where it
/// goes round, or back to a `to` that is nearer that way (`nearest`). Zero
/// when there is no such curve.
pub(crate) fn length(
    from: PointRef,
    to: PointRef,
    nearest: bool,
    params: &[f64],
    entities: &[Entity],
) -> f64 {
    piece(from, to, nearest, params, entities).map_or(0.0, |(e, [(_, lo), (_, hi)])| {
        sum_speed(e, params, &nodes(e, params, lo, hi))
    })
}

/// The derivatives of [`length`] over the stored parameters it depends on.
pub(crate) fn length_moves(
    from: PointRef,
    to: PointRef,
    nearest: bool,
    params: &[f64],
    entities: &[Entity],
) -> Vec<(usize, f64)> {
    let Some((e, [start, end])) = piece(from, to, nearest, params, entities) else {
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
    /// across it, the spline has three uneven pieces and weights.
    fn fixtures() -> (Vec<Entity>, Vec<f64>) {
        let mut spline = Entity::new(EntityKind::Spline, 24);
        spline.spline = Some(Box::new(crate::Spline {
            degree: 3,
            knots: vec![-1.0, -1.0, -1.0, -1.0, 0.0, 1.5, 3.0, 3.0, 3.0, 3.0],
            weights: vec![1.0, 0.8, 1.5, 1.0, 2.0, 1.0],
        }));
        (
            vec![
                spline,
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
                -3.0, 0.2, -1.9, 2.1, 0.3, 2.4, 0.9, -1.0, 2.8, -1.2, 4.0, 1.1, // spline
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
                let d3 = (up.d2 - down.d2) / (2.0 * h);
                assert!((d1 - at.d1).length() < 1e-8, "{:?} at {t}", e.kind);
                assert!((d2 - at.d2).length() < 1e-8, "{:?} at {t}", e.kind);
                assert!((d3 - at.d3).length() < 1e-7, "{:?} at {t}", e.kind);
                let listed = partials(e, &params, t);
                for i in 0..params.len() {
                    let moved = |by: f64| {
                        let mut p = params.clone();
                        p[i] += by;
                        jet(e, &p, t)
                    };
                    let (up, down) = (moved(h), moved(-h));
                    let of = listed.iter().find(|d| d.param == i);
                    let [point, d1, d2] = of.map_or([DVec2::ZERO; 3], |d| [d.point, d.d1, d.d2]);
                    let fd = (up.point - down.point) / (2.0 * h);
                    assert!((fd - point).length() < 1e-8, "{:?} param {i}", e.kind);
                    let fd = (up.d1 - down.d1) / (2.0 * h);
                    assert!((fd - d1).length() < 1e-8, "{:?} param {i}", e.kind);
                    let fd = (up.d2 - down.d2) / (2.0 * h);
                    assert!((fd - d2).length() < 1e-8, "{:?} param {i}", e.kind);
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
                    // Of a spline, what is drawn.
                    let drawn = e.spline.is_none() || contains(e, &params, t + step);
                    assert!(!drawn || away(t) < away(t + step), "{:?} {at} {t}", e.kind);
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
    fn a_bend_is_the_difference_of_two_curvatures() {
        let circle = |r: f64| (DVec2::Y * r, -DVec2::X * r, 1.0);
        let of = |a, b| Bend::between(a, b).residual;
        // Two circles that touch from inside and run the same way; from
        // outside they run opposite ways, and bend away from each other.
        let mean = |a: f64, b: f64| 0.5 * (a * a + b * b);
        let want = (1.0 / 2.0 - 1.0 / 5.0) * mean(2.0, 5.0);
        assert!((of(circle(2.0), circle(5.0)) - want).abs() < 1e-14);
        let want = (1.0 / 2.0 + 1.0 / 5.0) * mean(2.0, 5.0);
        assert!((of(circle(2.0), circle(-5.0)) - want).abs() < 1e-14);
        // The same of a curve in a parameter of its own, and of its own
        // stride: it bends as it did.
        let (d1, d2, _) = circle(5.0);
        let slow = (d1 * 0.1, d2 * 0.01, 10.0);
        assert!((of(circle(2.0), slow) - of(circle(2.0), circle(5.0))).abs() < 1e-14);
        // Of a line the curvature is none.
        let line = (DVec2::Y * 3.0, DVec2::ZERO, 1.0);
        assert_eq!(of(line, line), 0.0);
        assert!((of(circle(2.0), line) - 0.5 * mean(2.0, 3.0)).abs() < 1e-14);
        assert_eq!(of(circle(2.0), (DVec2::ZERO, DVec2::X, 1.0)), 0.0);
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
