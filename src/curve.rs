//! Curves: how a 2D constraint sees a line, a circle, an ellipse, an arc or
//! a spline at one point of it.
//!
//! A curve is an entity with a point `C(t)` for every value of a
//! parameter `t`. What a constraint needs of it is the same for every
//! kind: where it is at `t`, which way it runs there (`C'`) and how that
//! turns along it (`C''`), and how the three move when the curve's own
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
//! | HyperbolaArc | as [`crate::entity`] has it | `centre + M cosh t + N sinh t`, `N` from the centre to the minor end |
//! | ParabolaArc | as [`crate::entity`] has it | `vertex + t² d + 2t d⊥`, `d` from the vertex to the focus |
//! | Spline | what its knots are in           | [`crate::spline`]       |
//! | Offset | that of the curve it is of      | that curve's point, and the distance to its left |
//! | HostCurve | the host's                   | what the host's [`crate::curves::CurveSource`] says |
//!
//! Neither a line nor an arc stops at its ends here: `t` outside them is a
//! point of the line, the circle or the ellipse it is a piece of, which is
//! how `PointOnLine` and `PointOnCircle` read them too. A spline goes on as
//! the polynomials its first and last pieces are. [`past`] tells where a
//! parameter is beside the ends.

use crate::portable::Portable;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::DVec2;

use crate::entity::{Entity, EntityId, EntityKind, PointRef, ELLIPTICAL};

/// The kinds of entity that are curves.
pub(crate) const CURVES: &[EntityKind] = &[
    EntityKind::Line,
    EntityKind::Circle,
    EntityKind::Arc,
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
    EntityKind::HyperbolaArc,
    EntityKind::ParabolaArc,
    EntityKind::Spline,
    EntityKind::Offset,
    EntityKind::HostCurve,
];

/// The kinds of curve whose parameter is an angle.
const ROUND: &[EntityKind] = &[
    EntityKind::Circle,
    EntityKind::Arc,
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
];

/// A curve: its entity, and the one it is an offset of, when it is one.
#[derive(Clone, Copy)]
pub(crate) struct Curve<'a> {
    e: &'a Entity,
    of: Option<&'a Entity>,
}

impl<'a> Curve<'a> {
    pub(crate) fn new(id: EntityId, entities: &'a [Entity]) -> Self {
        let e = &entities[id];
        let of = e.on.filter(|_| e.kind == EntityKind::Offset);
        Self {
            e,
            of: of.map(|of| &entities[of]),
        }
    }

    /// The one its parameter is of.
    fn basis(self) -> &'a Entity {
        self.of.unwrap_or(self.e)
    }

    /// Whether its parameter is an angle, the same a turn further on.
    pub(crate) fn is_round(self) -> bool {
        ROUND.contains(&self.basis().kind)
    }

    /// Where it starts and ends, for one that does: at a parameter it stores,
    /// or the ends of what its parameter runs over.
    fn ends(self) -> Option<[Place; 2]> {
        match (self.e.kind.ends(), self.e.kind) {
            (Some(k), _) => Some([k, k + 1].map(|k| Place::Stored(self.e.param(k)))),
            (_, EntityKind::Line | EntityKind::Spline) => {
                let (start, end) = span(self.e);
                Some([start, end].map(Place::At))
            }
            (_, EntityKind::HostCurve) if !is_closed(self.e) => {
                let (start, end) = span(self.e);
                Some([start, end].map(Place::At))
            }
            _ => None,
        }
    }

    /// Where it starts and ends, one that has no ends once round from where
    /// its parameter is nothing (a closed curve of the host's: over its range).
    pub(crate) fn places(self) -> [Place; 2] {
        if self.e.kind == EntityKind::HostCurve {
            let (start, end) = span(self.e);
            return [start, end].map(Place::At);
        }
        self.ends().unwrap_or([0.0, TAU].map(Place::At))
    }

    /// The parameters it starts and ends at, the second after the first.
    pub(crate) fn range(self, params: &[f64]) -> [f64; 2] {
        let [start, end] = self.places().map(|end| end.t(params));
        match self.e.kind.ends() {
            // (A whole turn, to rounding, is one: taken from the turn after
            // its start, it would be none.)
            Some(_) if self.is_round() && (end - start).abs() < TAU - ENDS => {
                [start, turn_after(start, end)]
            }
            _ => [start, end],
        }
    }
}

/// An entity that is no offset is a curve by itself.
impl<'a> From<&'a Entity> for Curve<'a> {
    fn from(e: &'a Entity) -> Self {
        Self { e, of: None }
    }
}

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
    /// `C''''(t)`: of an offset, not a number. Only the third derivative of
    /// an offset takes the fourth of what it is of.
    d4: DVec2,
}

/// How `C(t)` and its derivatives move with one stored parameter.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Partial {
    /// Index into the sketch's parameter vector.
    pub(crate) param: usize,
    pub(crate) point: DVec2,
    pub(crate) d1: DVec2,
    pub(crate) d2: DVec2,
    /// Of an offset, not a number, as above.
    d3: DVec2,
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

/// How an offset runs along the curve it is of. With `s` the speed of that
/// and `T` the way it runs, `N` to the left of it, `T' = ω N` and `N' = −ω T`;
/// the offset `B + d N` then runs along `T` as well, at the speed `v = s − d ω`.
/// Where the curve bends to the left by more than one over the distance that is
/// negative: the offset runs backwards there, and has a cusp on either side.
struct Along {
    d: f64,
    way: DVec2,
    left: DVec2,
    /// `s` and `s'`.
    speed: [f64; 2],
    /// `ω` and its first two derivatives.
    turn: [f64; 3],
    /// `v` and its first two derivatives.
    own: [f64; 3],
    /// `B''` and `B'''` along and across.
    d2: [f64; 2],
    d3: [f64; 2],
}

impl Along {
    /// At the point `b` of the curve, `d` to its left. Where the curve has no
    /// speed there is no left either: the offset is on it there, and still.
    fn new(b: &Jet, d: f64) -> Option<Self> {
        let s = b.d1.length();
        if s == 0.0 {
            return None;
        }
        let way = b.d1 / s;
        let left = way.perp();
        let parts = |v: DVec2| [way.dot(v), left.dot(v)];
        let (d2, d3) = (parts(b.d2), parts(b.d3));
        let s1 = d2[0];
        let w = d2[1] / s;
        let s2 = d3[0] + s * w * w;
        let w1 = (d3[1] - 2.0 * s1 * w) / s;
        let w2 = (left.dot(b.d4) - 3.0 * s2 * w - 3.0 * s1 * w1 + s * w * w * w) / s;
        Some(Self {
            d,
            way,
            left,
            speed: [s, s1],
            turn: [w, w1, w2],
            own: [s - d * w, s1 - d * w1, s2 - d * w2],
            d2,
            d3,
        })
    }

    fn jet(&self, at: DVec2) -> Jet {
        let ([w, w1, _], [v, v1, v2]) = (self.turn, self.own);
        let sum = |along: f64, across: f64| self.way * along + self.left * across;
        Jet {
            point: at + self.left * self.d,
            d1: self.way * v,
            d2: sum(v1, v * w),
            d3: sum(v2 - v * w * w, 2.0 * v1 * w + v * w1),
            d4: DVec2::NAN,
        }
    }

    /// How it moves with a parameter of the curve.
    fn moved(&self, by: &Partial) -> Partial {
        let ([s, s1], [w, w1, _], [v, v1, _]) = (self.speed, self.turn, self.own);
        let parts = |v: DVec2| (self.way.dot(v), self.left.dot(v));
        let ((ds, across), (a2, b2), (_, b3)) = (parts(by.d1), parts(by.d2), parts(by.d3));
        let sum = |along: f64, across: f64| self.way * along + self.left * across;
        // How the way it runs turns, and from that everything else.
        let angle = across / s;
        let dw = (b2 - angle * self.d2[0] - w * ds) / s;
        let ds1 = a2 + angle * self.d2[1];
        let dw1 = (b3 - angle * self.d3[0] - 2.0 * (ds1 * w + s1 * dw) - w1 * ds) / s;
        let (dv, dv1) = (ds - self.d * dw, ds1 - self.d * dw1);
        Partial {
            param: by.param,
            point: by.point - self.way * (self.d * angle),
            d1: sum(dv, v * angle),
            d2: sum(dv1 - v * w * angle, v1 * angle + dv * w + v * dw),
            d3: DVec2::NAN,
        }
    }

    /// How it moves with its distance, the parameter `param`.
    fn out(&self, param: usize) -> Partial {
        let [w, w1, _] = self.turn;
        Partial {
            param,
            point: self.left,
            d1: self.way * -w,
            d2: self.way * -w1 - self.left * (w * w),
            d3: DVec2::NAN,
        }
    }
}

/// The curve `c` at `t`. An entity that is no curve reads as a still point
/// at the origin: [`crate::Sketch::validate`] is what reports the model
/// that asks for it.
pub(crate) fn jet<'a>(c: impl Into<Curve<'a>>, params: &[f64], t: f64) -> Jet {
    let Curve { e, of } = c.into();
    let Some(of) = of else {
        return jet_of(e, params, t);
    };
    let at = jet_of(of, params, t);
    let still = Jet {
        point: at.point,
        ..Jet::default()
    };
    Along::new(&at, params[e.param(0)]).map_or(still, |along| along.jet(at.point))
}

/// [`jet`] of a curve that is no offset.
fn jet_of(e: &Entity, params: &[f64], t: f64) -> Jet {
    let p = |k: usize| params[e.param(k)];
    match e.kind {
        EntityKind::HostCurve => match &e.host {
            Some(host) => {
                let at = host.0.at(t);
                Jet {
                    point: at.point,
                    d1: at.d1,
                    d2: at.d2,
                    d3: host.0.d3(t),
                    d4: DVec2::NAN,
                }
            }
            None => Jet {
                point: DVec2::NAN,
                d1: DVec2::NAN,
                d2: DVec2::NAN,
                d3: DVec2::NAN,
                d4: DVec2::NAN,
            },
        },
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
                d4: out,
            }
        }
        EntityKind::Ellipse | EntityKind::EllipseArc => {
            let (major, across, _) = axes(e, params);
            let minor = across * p(4);
            let (sin, cos) = t.sine_cosine();
            let out = major * cos + minor * sin;
            let d1 = minor * cos - major * sin;
            Jet {
                point: DVec2::new(p(0), p(1)) + out,
                d1,
                d2: -out,
                d3: -d1,
                d4: out,
            }
        }
        EntityKind::HyperbolaArc => {
            let (major, across, _) = axes(e, params);
            let minor = across * p(4);
            let (sinh, cosh) = (t.hyperbolic_sine(), t.hyperbolic_cosine());
            let out = major * cosh + minor * sinh;
            let d1 = major * sinh + minor * cosh;
            Jet {
                point: DVec2::new(p(0), p(1)) + out,
                d1,
                d2: out,
                d3: d1,
                d4: out,
            }
        }
        EntityKind::ParabolaArc => {
            let vertex = DVec2::new(p(0), p(1));
            let d = DVec2::new(p(2), p(3)) - vertex;
            Jet {
                point: vertex + d * (t * t) + d.perp() * (2.0 * t),
                d1: (d * t + d.perp()) * 2.0,
                d2: d * 2.0,
                ..Jet::default()
            }
        }
        EntityKind::Spline => {
            let mut of = [DVec2::ZERO; 5];
            if let Some(spline) = &e.spline {
                let (first, shares) = spline.shares(t);
                for (i, share) in (first..).zip(shares) {
                    let control = DVec2::new(p(2 * i), p(2 * i + 1));
                    for (sum, by) in of.iter_mut().zip(share) {
                        *sum += control * by;
                    }
                }
            }
            let [point, d1, d2, d3, d4] = of;
            Jet {
                point,
                d1,
                d2,
                d3,
                d4,
            }
        }
        EntityKind::Point | EntityKind::Contact | EntityKind::Variable | EntityKind::Offset => {
            Jet::default()
        }
    }
}

/// The [`Partial`]s of the curve `c` at `t`, one per stored parameter that
/// `C` depends on at fixed `t` (an arc's angles are not among them: they
/// say where it ends, not where it runs). Which those are, and their order,
/// is the same at every `t`: every control point of a spline is there,
/// whether or not it has a share in the point. Unless `steady`, for a place
/// that stays where it is through a solve (an end of a spline, a contact
/// whose place is held): then of a spline only the control points that have
/// a share at `t` are, and the system of a spline through many such points
/// is a band where it would be dense (see [`window`]).
pub(crate) fn partials<'a>(
    c: impl Into<Curve<'a>>,
    params: &[f64],
    t: f64,
    steady: bool,
) -> Vec<Partial> {
    let Curve { e, of } = c.into();
    let Some(of) = of else {
        return partials_of(e, params, t, steady);
    };
    let mut out = partials_of(of, params, t, steady);
    let distance = e.param(0);
    match Along::new(&jet_of(of, params, t), params[distance]) {
        Some(along) => {
            out.iter_mut().for_each(|by| *by = along.moved(by));
            out.push(along.out(distance));
        }
        None => {
            let still = DVec2::ZERO;
            for by in &mut out {
                (by.d1, by.d2) = (still, still);
            }
            out.push(Partial {
                param: distance,
                point: still,
                d1: still,
                d2: still,
                d3: still,
            });
        }
    }
    out
}

/// [`partials`] of a curve that is no offset.
fn partials_of(e: &Entity, params: &[f64], t: f64, steady: bool) -> Vec<Partial> {
    let of = |k: usize, [point, d1, d2, d3]: [DVec2; 4]| Partial {
        param: e.param(k),
        point,
        d1,
        d2,
        d3,
    };
    let still = DVec2::ZERO;
    match e.kind {
        EntityKind::Line => vec![
            of(0, [DVec2::X * (1.0 - t), -DVec2::X, still, still]),
            of(1, [DVec2::Y * (1.0 - t), -DVec2::Y, still, still]),
            of(2, [DVec2::X * t, DVec2::X, still, still]),
            of(3, [DVec2::Y * t, DVec2::Y, still, still]),
        ],
        EntityKind::Circle | EntityKind::Arc => {
            let u = DVec2::from_angle(t);
            vec![
                of(0, [DVec2::X, still, still, still]),
                of(1, [DVec2::Y, still, still, still]),
                of(2, [u, u.perp(), -u, -u.perp()]),
            ]
        }
        EntityKind::Ellipse | EntityKind::EllipseArc => {
            let (_, across, inverse) = axes(e, params);
            let along = -across.perp();
            let b = params[e.param(4)];
            let (sin, cos) = t.sine_cosine();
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
                of(0, [DVec2::X - x.0, -x.1, x.0, x.1]),
                of(1, [DVec2::Y - y.0, -y.1, y.0, y.1]),
                of(2, [x.0, x.1, -x.0, -x.1]),
                of(3, [y.0, y.1, -y.0, -y.1]),
                of(4, [sin, cos, -sin, -cos].map(|by| across * by)),
            ]
        }
        // The same with the hyperbolic sine and cosine, whose derivatives
        // are each other.
        EntityKind::HyperbolaArc => {
            let (_, across, inverse) = axes(e, params);
            let along = -across.perp();
            let b = params[e.param(4)];
            let (sinh, cosh) = (t.hyperbolic_sine(), t.hyperbolic_cosine());
            let major = |by: DVec2| {
                let turn = along * (-across.dot(by) * inverse * b);
                (by * cosh + turn * sinh, by * sinh + turn * cosh)
            };
            let (x, y) = (major(DVec2::X), major(DVec2::Y));
            vec![
                of(0, [DVec2::X - x.0, -x.1, -x.0, -x.1]),
                of(1, [DVec2::Y - y.0, -y.1, -y.0, -y.1]),
                of(2, [x.0, x.1, x.0, x.1]),
                of(3, [y.0, y.1, y.0, y.1]),
                of(4, [sinh, cosh, sinh, cosh].map(|by| across * by)),
            ]
        }
        // The vertex moving by `by` takes the curve with it and moves the
        // focus the other way relative to it.
        EntityKind::ParabolaArc => {
            let focus = |by: DVec2| {
                let d1 = (by * t + by.perp()) * 2.0;
                [by * (t * t) + by.perp() * (2.0 * t), d1, by * 2.0, still]
            };
            let (x, y) = (focus(DVec2::X), focus(DVec2::Y));
            let vertex =
                |axis: DVec2, [point, d1, d2, d3]: [DVec2; 4]| [axis - point, -d1, -d2, d3];
            vec![
                of(0, vertex(DVec2::X, x)),
                of(1, vertex(DVec2::Y, y)),
                of(2, x),
                of(3, y),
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
            let listed = if steady {
                first..first + shares.len()
            } else {
                0..spline.count()
            };
            listed
                .flat_map(|i| {
                    let [point, d1, d2, d3, _] = share(i);
                    let along =
                        |k, axis: DVec2| of(2 * i + k, [point, d1, d2, d3].map(|by| axis * by));
                    [along(0, DVec2::X), along(1, DVec2::Y)]
                })
                .collect()
        }
        // The host's curve is where the host has it.
        EntityKind::Point
        | EntityKind::Contact
        | EntityKind::Variable
        | EntityKind::Offset
        | EntityKind::HostCurve => Vec::new(),
    }
}

/// The parameter of the point of the curve `c` nearest to `at`. For an arc
/// it is taken from the turn that puts it between the arc's ends, when
/// there is one; of a spline it is between its ends.
pub(crate) fn nearest<'a>(c: impl Into<Curve<'a>>, params: &[f64], at: DVec2) -> f64 {
    let c = c.into();
    let e = c.basis();
    let p = |k: usize| params[e.param(k)];
    let distance = c.of.map_or(0.0, |_| params[c.e.param(0)]);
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
            let out = (at - DVec2::new(p(0), p(1))) * (p(2) - distance).signum();
            out.y.arc_tangent2(out.x)
        }
        EntityKind::Ellipse | EntityKind::EllipseArc => search(c, params, at, -PI, PI),
        EntityKind::HyperbolaArc | EntityKind::ParabolaArc => {
            let (lo, hi) = around(e, params);
            search(c, params, at, lo, hi)
        }
        EntityKind::Spline => {
            let [start, end] = c.range(params);
            let (start, end) = (start.min(end), start.max(end));
            search(c, params, at, start, end).clamp(start, end)
        }
        EntityKind::HostCurve => {
            let (start, end) = span(e);
            let t = search(c, params, at, start, end);
            if is_closed(e) {
                t
            } else {
                t.clamp(start, end)
            }
        }
        EntityKind::Point | EntityKind::Contact | EntityKind::Variable | EntityKind::Offset => 0.0,
    };
    match c.e.kind.ends() {
        Some(start) if c.is_round() && contains(c, params, t) => {
            turn_after(params[c.e.param(start)], t)
        }
        _ => t,
    }
}

/// Where [`nearest`] looks along a hyperbola or a parabola, whose parameter
/// runs on without end: over its piece, and as far again on either side of
/// it, and at least four on either side of its vertex (four is twenty-seven
/// times as far out along a hyperbola as its vertex, and eight times the
/// focal length across a parabola).
fn around(e: &Entity, params: &[f64]) -> (f64, f64) {
    let (start, end) = e
        .kind
        .ends()
        .map_or((0.0, 0.0), |k| (params[e.param(k)], params[e.param(k + 1)]));
    let (lo, hi) = (start.min(end), start.max(end));
    let span = hi - lo;
    if !span.is_finite() {
        return (-4.0, 4.0);
    }
    ((lo - span).min(-4.0), (hi + span).max(4.0))
}

/// `t`, taken from the turn that comes after `start`, give or take the
/// tolerance [`contains`] has there.
fn turn_after(start: f64, t: f64) -> f64 {
    start + (t - start + ENDS).rem_euclid(TAU) - ENDS
}

/// The parameters the spline `e` starts and ends at, those of the range of
/// a curve of the host's, and zero and one for any other curve.
fn span(e: &Entity) -> (f64, f64) {
    if let Some(host) = &e.host {
        let (start, end) = host.0.range();
        return (start.min(end), start.max(end));
    }
    e.spline.as_ref().map_or((0.0, 1.0), |spline| spline.ends())
}

/// How many pieces the curve `e` is made of: one, unless it is a spline, or
/// eight of a curve of the host's, which says nothing of where it bends.
fn pieces(e: &Entity) -> usize {
    if e.kind == EntityKind::HostCurve {
        return HOST_PIECES;
    }
    e.spline.as_ref().map_or(1, |s| s.breaks().len() - 1)
}

/// How many pieces a curve of the host's is looked at in.
const HOST_PIECES: usize = 8;

/// Whether `e` is a curve of the host's that closes on itself.
fn is_closed(e: &Entity) -> bool {
    e.host.as_ref().is_some_and(|host| host.0.is_closed())
}

/// How many places along a curve [`search`] looks at before it closes in,
/// in each of its pieces.
const PLACES: usize = 32;

/// The parameter of the point of the curve `c` nearest to `at`, for a curve
/// that has no formula for it: the nearest of [`PLACES`] a piece spread
/// evenly over `lo..=hi`, and from there by halves to the bottom between its
/// two neighbours.
fn search(c: Curve, params: &[f64], at: DVec2, lo: f64, hi: f64) -> f64 {
    let places = PLACES * pieces(c.basis());
    let apart = (hi - lo) / places as f64;
    let away = |t: &f64| (jet(c, params, *t).point - at).length_squared();
    let mut t = (0..=places)
        .map(|k| lo + apart * k as f64)
        .min_by(|a, b| away(a).total_cmp(&away(b)))
        .unwrap_or(lo);
    let (mut left, mut right) = (t - apart, t + apart);
    while left < t && t < right {
        let Jet { point, d1, .. } = jet(c, params, t);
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
/// curve `c`: about as far as the tangent there says anything of the curve.
/// A line is its own tangent.
pub(crate) fn stride<'a>(c: impl Into<Curve<'a>>) -> f64 {
    let e = c.into().basis();
    match e.kind {
        EntityKind::Circle
        | EntityKind::Arc
        | EntityKind::Ellipse
        | EntityKind::EllipseArc
        | EntityKind::HyperbolaArc
        | EntityKind::ParabolaArc => 1.0,
        EntityKind::Spline | EntityKind::HostCurve => {
            let (start, end) = span(e);
            0.5 * (end - start) / pieces(e) as f64
        }
        _ => f64::INFINITY,
    }
}

/// How far `t` is past the end of the curve `c`, or, negative, before its
/// start; nothing between them, the ends included. A circle and an ellipse
/// have none. An arc runs counter-clockwise from its start to its end,
/// whichever of the two is the larger number, and what is not on it is past
/// the one it is nearer to. Not a number where `t` is none, and for an entity
/// that is no curve.
pub(crate) fn past<'a>(c: impl Into<Curve<'a>>, params: &[f64], t: f64) -> f64 {
    let c = c.into();
    if is_closed(c.basis()) {
        return 0.0 * t;
    }
    let Some(ends) = c.ends() else {
        return if c.is_round() { 0.0 * t } else { f64::NAN };
    };
    let [start, end] = ends.map(|end| end.t(params));
    if !c.is_round() {
        return t - t.max(start).min(end);
    }
    let whole = (end - start).abs() >= TAU;
    if whole || (t - start).rem_euclid(TAU) <= (end - start).rem_euclid(TAU) {
        return 0.0 * t;
    }
    let (after, before) = ((t - end).rem_euclid(TAU), (start - t).rem_euclid(TAU));
    if after <= before {
        after
    } else {
        -before
    }
}

/// Whether the point of the curve `c` at `t` is between its ends (see
/// [`past`]), give or take a rounding.
pub(crate) fn contains<'a>(c: impl Into<Curve<'a>>, params: &[f64], t: f64) -> bool {
    let c = c.into();
    let (start, end) = span(c.basis());
    past(c, params, t).abs() <= ENDS * (end - start)
}

/// Where on its curve a point is.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Place {
    /// At this `t`, whatever moves: an end of a line or a spline, an axis
    /// end of an ellipse.
    At(f64),
    /// At the `t` this parameter stores: an end of an arc, a contact.
    Stored(usize),
}

impl Place {
    pub(crate) fn t(self, params: &[f64]) -> f64 {
        match self {
            Place::At(t) => t,
            Place::Stored(param) => params[param],
        }
    }
}

/// The ends of curve `id`, its start first; `None` for one that has none (a
/// circle, an ellipse) and for what is no curve.
pub(crate) fn ends_of(id: EntityId, entities: &[Entity]) -> Option<[PointRef; 2]> {
    use crate::entity::EntityKind::*;
    match entities[id].kind {
        Line => Some([PointRef::LineStart(id), PointRef::LineEnd(id)]),
        Arc | EllipseArc | HyperbolaArc | ParabolaArc | Offset => {
            Some([PointRef::ArcStart(id), PointRef::ArcEnd(id)])
        }
        Spline => Some([PointRef::SplineStart(id), PointRef::SplineEnd(id)]),
        Circle | Ellipse | Point | Contact | Variable | HostCurve => None,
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
        PointRef::MajorEnd(conic) | PointRef::Vertex(conic) => (conic, Place::At(0.0)),
        PointRef::MinorEnd(ellipse) if ELLIPTICAL.contains(&entities.get(ellipse)?.kind) => {
            (ellipse, Place::At(FRAC_PI_2))
        }
        PointRef::ArcStart(arc) => (arc, Place::Stored(end(arc)?)),
        PointRef::ArcEnd(arc) => (arc, Place::Stored(end(arc)? + 1)),
        PointRef::OnCurve(contact) => {
            let stored = Place::Stored(entities[contact].param(0));
            (entities[contact].on?, stored)
        }
        PointRef::SplineStart(spline) => (spline, Place::At(span(&entities[spline]).0)),
        PointRef::SplineEnd(spline) => (spline, Place::At(span(&entities[spline]).1)),
        PointRef::Point(_)
        | PointRef::Center(_)
        | PointRef::Control { .. }
        | PointRef::MinorEnd(_)
        | PointRef::Focus(_) => return None,
    })
}

/// A point of an ellipse or a hyperbola that is on no curve: a focus of
/// either (see [`crate::entity`]), the minor end of a hyperbola. Where it is,
/// and how it moves with each of the five parameters it is worked out from:
/// the centre, the major end, the minor radius. `None` for any other point.
///
/// Each is `c + k M + l M⊥`, with `M` from the centre `c` to the major end
/// and `k`, `l` numbers that depend on the major radius `a = |M|` and the
/// minor one `b` alone. Where a focus is at the centre (an ellipse that is a
/// circle) it moves infinitely fast as the two radii part; it is taken to
/// move as fast as where they are a hundred-millionth apart.
pub(crate) fn off_curve(
    point: PointRef,
    params: &[f64],
    entities: &[Entity],
) -> Option<(DVec2, [(usize, DVec2); 5])> {
    let (id, focus) = match point {
        PointRef::Focus(id) => (id, true),
        PointRef::MinorEnd(id) => (id, false),
        _ => return None,
    };
    let e = entities.get(id)?;
    let hyperbola = e.kind == EntityKind::HyperbolaArc;
    if !hyperbola && !(focus && ELLIPTICAL.contains(&e.kind)) {
        return None;
    }
    let p = |k: usize| params[e.param(k)];
    let c = DVec2::new(p(0), p(1));
    let major = DVec2::new(p(2), p(3)) - c;
    let b = p(4);
    let a = major.length();
    let at = |k: usize| e.param(k);
    if a.is_nan() || a <= 0.0 {
        let still = DVec2::ZERO;
        let point = [
            (at(0), DVec2::X),
            (at(1), DVec2::Y),
            (at(2), still),
            (at(3), still),
        ];
        return Some((c, [point[0], point[1], point[2], point[3], (at(4), still)]));
    }
    let r = b / a;
    let least = 1.0e-8;
    // `k`, `l` and their derivatives over `a` and `b`.
    let ((k, ka, kb), (l, la, lb)) = if !focus {
        ((0.0, 0.0, 0.0), (r, -r / a, 1.0 / a))
    } else if hyperbola {
        let k = (1.0 + r * r).sqrt();
        ((k, -r * r / (k * a), r / (k * a)), (0.0, 0.0, 0.0))
    } else if r.abs() <= 1.0 {
        let k = (1.0 - r * r).sqrt();
        let d = k.max(least) * a;
        ((k, r * r / d, -r / d), (0.0, 0.0, 0.0))
    } else {
        // On the side of the minor end, which a minor radius below nought
        // puts on the right of the major axis.
        let l = (r * r - 1.0).sqrt().copysign(r);
        let d = l.abs().max(least).copysign(l) * a;
        ((0.0, 0.0, 0.0), (l, -r * r / d, r / d))
    };
    let u = major / a;
    let across = major.perp();
    let by_a = major * ka + across * la;
    // The major end moving along one axis.
    let end = |axis: DVec2| axis * k + axis.perp() * l + by_a * u.dot(axis);
    let (x, y) = (end(DVec2::X), end(DVec2::Y));
    Some((
        c + major * k + across * l,
        [
            (at(0), DVec2::X - x),
            (at(1), DVec2::Y - y),
            (at(2), x),
            (at(3), y),
            (at(4), major * kb + across * lb),
        ],
    ))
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
    let mut moves: Vec<(usize, DVec2)> = partials(e, params, t, false)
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

/// For a contact whose place is held on a spline (or on an offset of one),
/// the first control point with a share at that place: where the window of
/// control points its equations list (see [`partials`]) starts. A layout
/// made for one window does not hold for another, so the sketch keys its
/// plans by these. `None` for anything else.
pub(crate) fn window(contact: EntityId, params: &[f64], entities: &[Entity]) -> Option<usize> {
    let e = &entities[contact];
    if !e.held {
        return None;
    }
    let curve = Curve::new(e.on?, entities);
    let spline = curve.basis().spline.as_deref()?;
    Some(spline.shares(params[e.param(0)]).0)
}

/// The curve of `point` at that point. Its tangent `C'` is not a unit
/// vector: it is as long as the curve is fast, a line's length, a circle's
/// radius. All zero for a point that is on no curve.
pub(crate) fn jet_at(point: PointRef, params: &[f64], entities: &[Entity]) -> Jet {
    place(point, entities).map_or(Jet::default(), |(curve, at)| {
        jet(Curve::new(curve, entities), params, at.t(params))
    })
}

/// How [`jet_at`] moves with every stored parameter it depends on: those of
/// the curve, then the one that says where on it the point is.
pub(crate) fn partials_at(point: PointRef, params: &[f64], entities: &[Entity]) -> Vec<Partial> {
    let Some((curve, at)) = place(point, entities) else {
        return Vec::new();
    };
    let (curve, t) = (Curve::new(curve, entities), at.t(params));
    let steady = match (at, point) {
        (Place::At(_), _) => true,
        (Place::Stored(_), PointRef::OnCurve(contact)) => entities[contact].held,
        (Place::Stored(_), _) => false,
    };
    let mut partials = partials(curve, params, t, steady);
    if let Place::Stored(param) = at {
        let Jet { d1, d2, d3, .. } = jet(curve, params, t);
        partials.push(Partial {
            param,
            point: d1,
            d1: d2,
            d2: d3,
            d3: DVec2::NAN,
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
///
/// `a` and `b` are `C'` and `C''` of either curve, and its stride. Returns
/// the residual and its gradient over each `C'` and `C''`; a tangent of no
/// length takes the relation with it, met and still.
fn bend_between(a: (DVec2, DVec2, f64), b: (DVec2, DVec2, f64)) -> (f64, [(DVec2, DVec2); 2]) {
    let way = if a.0.dot(b.0) < 0.0 { -1.0 } else { 1.0 };
    let (a1, a2) = (a.0 * a.2, a.1 * a.2 * a.2);
    let (b1, b2) = (b.0 * b.2 * way, b.1 * b.2 * b.2);
    let (la, lb) = (a1.length(), b1.length());
    if !(la > 0.0 && lb > 0.0) {
        return (0.0, [(DVec2::ZERO, DVec2::ZERO); 2]);
    }
    let (qa, qb) = (la * la, lb * lb);
    let sum = a1 * la + b1 * lb;
    let mean = sum / sum.length();
    // The curvatures, and what they are measured in.
    let (ka, kb) = (mean.perp_dot(a2) / qa, mean.perp_dot(b2) / qb);
    let square = 0.5 * (qa + qb);
    // The mean direction turns with either tangent; the length of one is in
    // its curvature and in the square.
    let turn = (b2.perp() / qb - a2.perp() / qa) * square;
    let turn = (turn - mean * mean.dot(turn)) / sum.length();
    let by_a1 = turn * la + a1 * (a1.dot(turn) / la + ka - kb - 2.0 * square * ka / qa);
    let by_b1 = turn * lb + b1 * (b1.dot(turn) / lb + ka - kb + 2.0 * square * kb / qb);
    let across = mean.perp() * square;
    (
        (ka - kb) * square,
        [
            (by_a1 * a.2, across * (a.2 * a.2 / qa)),
            (by_b1 * (b.2 * way), across * (-b.2 * b.2 / qb)),
        ],
    )
}

/// [`bend_between`] the curves of two points, there.
pub(crate) fn bend(
    a: PointRef,
    b: PointRef,
    params: &[f64],
    entities: &[Entity],
) -> (f64, [(DVec2, DVec2); 2]) {
    let [a, b] = [a, b].map(|p| {
        let Jet { d1, d2, .. } = jet_at(p, params, entities);
        let stride = curve_of(p, entities).map_or(1.0, |c| stride(Curve::new(c, entities)));
        // A line is as long as its parameter has it.
        (d1, d2, if stride.is_finite() { stride } else { 1.0 })
    });
    bend_between(a, b)
}

/// How fast the curvature of a curve changes along it, worked out from its
/// derivatives `C'`, `C''`, `C'''`.
struct Change {
    /// `dκ/ds`, the change of the curvature per length along.
    rate: f64,
    /// Its gradient over `C'`, `C''`, `C'''`, and over the distance of an
    /// offset.
    by_rate: ([DVec2; 3], f64),
    /// How fast the curve goes, `|C'|`, or the offset.
    speed: f64,
    /// Its gradient over `C'`, `C''` and the distance.
    by_speed: ([DVec2; 2], f64),
}

/// [`Change`] of the curve whose derivatives are `v`, `a`, `j`, or of the
/// offset `d` to its left: with `κ` its curvature and `m = 1 − dκ`, the
/// offset is `κ/m` curved and runs `m` times as fast, so its curvature
/// changes by `κ'/m³` per length along it. With `n = |C'|²`,
///
/// `κ = (C' × C'')/n^1.5` and `κ' = (C' × C''')/n² − 3 (C' × C'')(C' · C'')/n³`,
///
/// neither of which a curve running the other way changes (`C'` and `C'''`
/// turn, `C''` does not). `None` where the curve has no speed, and where the
/// offset has turned back (`m ≤ 0`): there is no saying it there.
fn change_from(v: DVec2, a: DVec2, j: DVec2, d: f64) -> Option<Change> {
    let n = v.length_squared();
    if !(n > 0.0 && n.is_finite()) {
        return None;
    }
    let s = n.sqrt();
    let (c1, c2, d2) = (v.perp_dot(j), v.perp_dot(a), v.dot(a));
    let (n15, n2) = (n * s, n * n);
    let (n25, n3, n4) = (n2 * s, n2 * n, n2 * n2);
    let kappa = c2 / n15;
    let k_v = -a.perp() / n15 - v * (3.0 * c2 / n25);
    let k_a = v.perp() / n15;
    let r = c1 / n2 - 3.0 * c2 * d2 / n3;
    let r_v = -j.perp() / n2 - v * (4.0 * c1 / n3)
        + (a.perp() * d2 - a * c2) * (3.0 / n3)
        + v * (18.0 * c2 * d2 / n4);
    let r_a = (v.perp() * d2 + v * c2) * (-3.0 / n3);
    let r_j = v.perp() / n2;
    let m = 1.0 - d * kappa;
    if m.is_nan() || m <= 0.0 {
        return None;
    }
    let (m3, m4) = (m * m * m, m * m * m * m);
    let off = 3.0 * r * d / m4;
    Some(Change {
        rate: r / m3,
        by_rate: (
            [r_v / m3 + k_v * off, r_a / m3 + k_a * off, r_j / m3],
            3.0 * r * kappa / m4,
        ),
        speed: s * m,
        by_speed: ([v * (m / s) - k_v * (s * d), -k_a * (s * d)], -s * kappa),
    })
}

/// `C''''` of the curve `e` that is no offset, at `t`: of the host's curve,
/// which says no more than `C'''`, the change of that over a
/// hundred-thousandth of its range either side.
fn fourth(e: &Entity, at: &Jet, t: f64) -> DVec2 {
    match (&e.host, e.kind) {
        (Some(host), EntityKind::HostCurve) => {
            let (start, end) = host.0.range();
            let h = 1.0e-5 * (end - start).abs().max(1.0e-9);
            (host.0.d3(t + h) - host.0.d3(t - h)) / (2.0 * h)
        }
        _ => at.d4,
    }
}

/// Each stored parameter something depends on, with how two numbers move
/// with it.
type Moves = Vec<(usize, f64, f64)>;

/// [`change_from`] the curve of `point`, there: how fast its curvature
/// changes, and how far it goes in one [`stride`], each with how it moves
/// with every stored parameter it depends on (those of the curve, or of the
/// curve that is offset and the offset's distance, and the one that says
/// where on it the point is). `None` where there is no saying it.
fn change_at(point: PointRef, params: &[f64], entities: &[Entity]) -> Option<(f64, f64, Moves)> {
    let (id, at) = place(point, entities)?;
    let curve = Curve::new(id, entities);
    let t = at.t(params);
    let stride = stride(curve);
    let stride = if stride.is_finite() { stride } else { 1.0 };
    let base = curve.basis();
    let distance = curve.of.map(|_| curve.e.param(0));
    let d = distance.map_or(0.0, |k| params[k]);
    let jet = jet_of(base, params, t);
    let change = change_from(jet.d1, jet.d2, jet.d3, d)?;
    let steady = match (at, point) {
        (Place::At(_), _) => true,
        (Place::Stored(_), PointRef::OnCurve(contact)) => entities[contact].held,
        (Place::Stored(_), _) => false,
    };
    let mut partials = partials_of(base, params, t, steady);
    if let Place::Stored(param) = at {
        partials.push(Partial {
            param,
            point: jet.d1,
            d1: jet.d2,
            d2: jet.d3,
            d3: fourth(base, &jet, t),
        });
    }
    let ([rv, ra, rj], rd) = change.by_rate;
    let ([sv, sa], sd) = change.by_speed;
    let mut moves: Moves = (partials.iter())
        .map(|p| {
            let rate = rv.dot(p.d1) + ra.dot(p.d2) + rj.dot(p.d3);
            (p.param, rate, stride * (sv.dot(p.d1) + sa.dot(p.d2)))
        })
        .collect();
    if let Some(k) = distance {
        moves.push((k, rd, stride * sd));
    }
    Some((change.rate, change.speed * stride, moves))
}

/// How much faster the curvature of the curve of `a` changes along it there
/// than that of the curve of `b` at `b`, times the cube of a length: the
/// square root of the mean of the squares of how far either curve goes in
/// one [`stride`] (which for the end of a spline is about the first leg of
/// its control points). A length, as [`bend`]'s residual is. Returns it and
/// its gradient over every stored parameter it depends on, a parameter as
/// often as either point depends on it; where either curve has no speed,
/// the relation is met and still.
pub(crate) fn change_between(
    a: PointRef,
    b: PointRef,
    params: &[f64],
    entities: &[Entity],
) -> (f64, Vec<(usize, f64)>) {
    let (Some((ra, la, ma)), Some((rb, lb, mb))) = (
        change_at(a, params, entities),
        change_at(b, params, entities),
    ) else {
        return (0.0, Vec::new());
    };
    let q = 0.5 * (la * la + lb * lb);
    let (root, f) = (q.sqrt(), ra - rb);
    let scale = q * root;
    let mut out = Vec::with_capacity(ma.len() + mb.len());
    for (sign, l, moves) in [(1.0, la, ma), (-1.0, lb, mb)] {
        for (param, dr, dl) in moves {
            out.push((param, sign * scale * dr + f * 1.5 * root * l * dl));
        }
    }
    (f * scale, out)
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

/// The places between `lo` and `hi` along the curve `c`, with their weights,
/// whose sum gives its length there to rounding. Where its speed is the same
/// all along one will do; elsewhere a piece is halved until that changes
/// nothing.
fn nodes(c: Curve, params: &[f64], lo: f64, hi: f64) -> Vec<(f64, f64)> {
    let e = c.basis();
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
        let length = sum_speed(c, params, &nodes);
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
    let stored = [e, c.e].map(|e| crate::numerics::largest(&params[e.params()]));
    let rounding = ROUNDING * stored[0].max(stored[1]);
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

fn sum_speed(c: Curve, params: &[f64], nodes: &[(f64, f64)]) -> f64 {
    nodes
        .iter()
        .map(|&(t, w)| w * jet(c, params, t).d1.length())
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
) -> Option<(Curve<'a>, [(Place, f64); 2])> {
    let ((curve, start), (other, end)) = (place(from, entities)?, place(to, entities)?);
    if curve != other {
        return None;
    }
    let c = Curve::new(curve, entities);
    let (lo, mut hi) = (start.t(params), end.t(params));
    if c.is_round() {
        hi = if nearest {
            lo + (hi - lo + PI).rem_euclid(TAU) - PI
        } else {
            turn_after(lo, hi)
        };
    }
    Some((c, [(start, lo), (end, hi)]))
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
        for (k, of) in partials(e, params, t, false).into_iter().enumerate() {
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
    /// across it, the spline has three uneven pieces and weights. And an
    /// offset of each, to one side or the other; then a piece of a hyperbola
    /// and one of a parabola, and an offset of each.
    fn fixtures() -> (Vec<Entity>, Vec<f64>) {
        let mut spline = Entity::new(EntityKind::Spline, 24);
        spline.spline = Some(Box::new(crate::Spline {
            degree: 3,
            knots: vec![-1.0, -1.0, -1.0, -1.0, 0.0, 1.5, 3.0, 3.0, 3.0, 3.0],
            weights: vec![1.0, 0.8, 1.5, 1.0, 2.0, 1.0],
        }));
        let offset_at = |of: usize, at: usize| {
            let mut e = Entity::new(EntityKind::Offset, at);
            e.on = Some(of);
            e
        };
        let offset = |of: usize| offset_at(of, 36 + 3 * of);
        (
            vec![
                spline,
                Entity::new(EntityKind::Line, 0),
                Entity::new(EntityKind::Circle, 4),
                Entity::new(EntityKind::Arc, 7),
                Entity::new(EntityKind::Ellipse, 12),
                Entity::new(EntityKind::EllipseArc, 17),
                offset(0),
                offset(1),
                offset(2),
                offset(3),
                offset(4),
                offset(5),
                Entity::new(EntityKind::HyperbolaArc, 54),
                Entity::new(EntityKind::ParabolaArc, 61),
                offset_at(12, 67),
                offset_at(13, 70),
            ],
            vec![
                1.0, -2.0, 4.5, 0.5, // line
                0.3, 0.7, 2.2, // circle
                -1.0, 0.4, 1.7, 0.5, 2.9, // arc
                0.5, -0.3, 3.0, 1.1, 1.2, // ellipse
                -0.4, 0.9, -1.2, 2.0, 2.8, -0.7, 1.6, // arc of one
                -3.0, 0.2, -1.9, 2.1, 0.3, 2.4, 0.9, -1.0, 2.8, -1.2, 4.0, 1.1, // spline
                0.2, -1.0, 3.0, // an offset of each
                -0.7, 0.0, 1.0, //
                0.6, 0.0, TAU, //
                -0.5, 0.5, 2.9, //
                0.1, 0.0, TAU, //
                -0.8, -0.7, 1.6, //
                0.4, -0.6, 2.2, 0.3, 1.3, -0.9, 1.4, // hyperbola
                -0.5, 0.8, -0.1, 1.9, -1.2, 1.7, // parabola
                0.3, -0.6, 1.2, // an offset of each
                -0.6, -1.0, 1.5, //
            ],
        )
    }

    fn curves(entities: &[Entity]) -> impl Iterator<Item = (&Entity, Curve<'_>)> {
        let curve = |id| (&entities[id], Curve::new(id, entities));
        (0..entities.len()).map(curve)
    }

    /// An offset is as far from its curve as it says, straight across, and on
    /// the left of it.
    #[test]
    fn an_offset_is_at_its_distance() {
        let (entities, params) = fixtures();
        for (e, c) in curves(&entities) {
            let Some(of) = e.on else { continue };
            for t in [-0.4, 0.3, 1.0, 2.1] {
                let (at, from) = (jet(c, &params, t), jet(&entities[of], &params, t));
                let (across, way) = (at.point - from.point, from.d1.normalize());
                assert!(across.dot(way).abs() < 1e-14, "of {of} at {t}");
                let left = way.perp_dot(across);
                assert!((left - params[e.param(0)]).abs() < 1e-14, "of {of} at {t}");
                assert!(at.d1.perp_dot(way).abs() < 1e-14, "of {of} at {t}");
            }
            // As long as the angle it turns through makes it, the length of the
            // curve less the distance times that.
            let [lo, hi] = [0.2, 1.3];
            let length = |c: Curve| sum_speed(c, &params, &nodes(c, &params, lo, hi));
            let (own, of) = (length(c), Curve::new(of, &entities));
            let ways = [lo, hi].map(|t| jet(of, &params, t).d1);
            // (The spline turns by less than a half turn there.)
            let turn = ways[0].perp_dot(ways[1]).arc_tangent2(ways[0].dot(ways[1]));
            let want = length(of) - params[e.param(0)] * turn;
            let forward = (0..50).all(|k| {
                let t = lo + (hi - lo) * f64::from(k) / 49.0;
                jet(c, &params, t).d1.dot(jet(of, &params, t).d1) > 0.0
            });
            assert!(!forward || (own - want).abs() < 1e-11, "{own} not {want}");
        }
    }

    #[test]
    fn the_derivatives_along_and_of_a_curve_are_those_of_its_points() {
        let (entities, params) = fixtures();
        let h = 1.0e-6;
        for (e, c) in curves(&entities) {
            for t in [-0.4, 0.3, 1.0, 2.1] {
                let at = jet(c, &params, t);
                let (up, down) = (jet(c, &params, t + h), jet(c, &params, t - h));
                let d1 = (up.point - down.point) / (2.0 * h);
                let d2 = (up.d1 - down.d1) / (2.0 * h);
                let d3 = (up.d2 - down.d2) / (2.0 * h);
                let d4 = (up.d3 - down.d3) / (2.0 * h);
                assert!((d1 - at.d1).length() < 1e-8, "{:?} at {t}", e.kind);
                assert!((d2 - at.d2).length() < 1e-8, "{:?} at {t}", e.kind);
                // (An offset of a tight bend has a third derivative of hundreds.)
                let size = 1.0 + at.d3.length();
                assert!((d3 - at.d3).length() < 1e-7 * size, "{:?} at {t}", e.kind);
                if e.kind != EntityKind::Offset {
                    assert!((d4 - at.d4).length() < 1e-7, "{:?} at {t}", e.kind);
                }
                let listed = partials(c, &params, t, false);
                // Steady, the same less what is nothing at this `t` and
                // stays so while it does not move.
                let steady = partials(c, &params, t, true);
                let left_out = listed
                    .iter()
                    .filter(|d| !steady.iter().any(|s| s.param == d.param));
                for d in left_out {
                    // (An offset's third derivative is not worked out.)
                    let all = match e.kind {
                        EntityKind::Offset => &[d.point, d.d1, d.d2][..],
                        _ => &[d.point, d.d1, d.d2, d.d3][..],
                    };
                    assert!(
                        all.iter().all(|v| *v == DVec2::ZERO),
                        "{:?} param {}",
                        e.kind,
                        d.param
                    );
                }
                for s in &steady {
                    let d = listed.iter().find(|d| d.param == s.param).expect("listed");
                    assert_eq!([d.point, d.d1, d.d2], [s.point, s.d1, s.d2], "{:?}", e.kind);
                }
                for i in 0..params.len() {
                    let moved = |by: f64| {
                        let mut p = params.clone();
                        p[i] += by;
                        jet(c, &p, t)
                    };
                    let (up, down) = (moved(h), moved(-h));
                    let of = listed.iter().find(|d| d.param == i);
                    let [point, d1, d2, d3] =
                        of.map_or([DVec2::ZERO; 4], |d| [d.point, d.d1, d.d2, d.d3]);
                    let fd = (up.point - down.point) / (2.0 * h);
                    assert!((fd - point).length() < 1e-8, "{:?} param {i}", e.kind);
                    let fd = (up.d1 - down.d1) / (2.0 * h);
                    assert!((fd - d1).length() < 1e-8, "{:?} param {i}", e.kind);
                    let fd = (up.d2 - down.d2) / (2.0 * h);
                    assert!((fd - d2).length() < 1e-7, "{:?} param {i}", e.kind);
                    let fd = (up.d3 - down.d3) / (2.0 * h);
                    if e.kind != EntityKind::Offset {
                        assert!((fd - d3).length() < 1e-7, "{:?} param {i}", e.kind);
                    }
                }
            }
        }
    }

    #[test]
    fn the_nearest_point_is_nearer_than_its_neighbours() {
        let (entities, params) = fixtures();
        for (e, c) in curves(&entities) {
            for at in [(3.0, 3.0), (-2.5, 0.2), (0.4, -4.0)] {
                let at = DVec2::from(at);
                let t = nearest(c, &params, at);
                let away = |t: f64| (jet(c, &params, t).point - at).length();
                for step in [-0.01, 0.01, 3.0] {
                    // Of a spline, what is drawn.
                    let drawn = c.basis().spline.is_none() || contains(c, &params, t + step);
                    assert!(!drawn || away(t) < away(t + step), "{:?} {at} {t}", e.kind);
                }
            }
        }
    }

    /// An offset further in than a circle has a radius is on the other side of
    /// the centre, and one of a spline is as long as it says.
    #[test]
    fn the_nearest_point_of_an_offset_is_on_the_offset() {
        let mut offset = Entity::new(EntityKind::Offset, 3);
        offset.on = Some(0);
        let circle = vec![Entity::new(EntityKind::Circle, 0), offset];
        let params = [1.0, 2.0, 1.0, 3.0, 0.0, TAU];
        let c = Curve::new(1, &circle);
        let t = nearest(c, &params, DVec2::new(6.0, 2.0));
        assert!((jet(c, &params, t).point - DVec2::new(3.0, 2.0)).length() < 1e-14);

        let mut spline = Entity::new(EntityKind::Spline, 0);
        spline.spline = Some(Box::new(crate::Spline::clamped(3, 4)));
        let mut offset = Entity::new(EntityKind::Offset, 8);
        offset.on = Some(0);
        let entities = [spline, offset];
        // Past both ends, and drawn the other way round.
        for ends in [[-0.3, 1.2], [1.2, -0.3]] {
            let mut params = vec![0.0, 0.0, 1.0, 1.5, 2.0, 1.5, 3.0, 0.0, 0.4];
            params.extend(ends);
            let c = Curve::new(1, &entities);
            for t in [-0.25, 0.4, 1.15] {
                let found = nearest(c, &params, jet(c, &params, t).point);
                assert!((found - t).abs() < 1e-9, "{found} for {t}");
            }
            assert_eq!(contains(c, &params, 1.15), ends[0] < 0.0);
            assert!(!contains(c, &params, 1.3));
        }
    }

    /// Where a curve has no speed its offset is on it, and still.
    #[test]
    fn an_offset_of_a_point_that_stands_still_is_there() {
        let mut spline = Entity::new(EntityKind::Spline, 0);
        spline.spline = Some(Box::new(crate::Spline::clamped(2, 3)));
        let mut offset = Entity::new(EntityKind::Offset, 6);
        offset.on = Some(0);
        let entities = [spline, offset];
        let params = [1.0, 2.0, 1.0, 2.0, 3.0, 5.0, 0.4, 0.0, 1.0];
        let c = Curve::new(1, &entities);
        let at = jet(c, &params, 0.0);
        assert_eq!((at.point, at.d1), (DVec2::new(1.0, 2.0), DVec2::ZERO));
        let moves = partials(c, &params, 0.0, false);
        assert_eq!(moves.len(), 7);
        assert!(moves
            .iter()
            .all(|by| by.point.is_finite() && by.d1 == DVec2::ZERO));
        assert_eq!(moves[0].point, DVec2::X);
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
            let c = Curve::from(&e);
            let want = perimeter(3.0, b);
            // All of it at once, and in pieces from anywhere.
            for cuts in [vec![0.0, TAU], vec![-1.3, 0.2, 0.21, 3.0, TAU - 1.3]] {
                let got: f64 = cuts
                    .windows(2)
                    .map(|w| sum_speed(c, &params, &nodes(c, &params, w[0], w[1])))
                    .sum();
                assert!((got - want).abs() < 1e-12 * want, "{b}: {got} not {want}");
            }
        }
        // Flat, it is there and back.
        let e = Entity::new(EntityKind::Ellipse, 0);
        let params = [0.0, 0.0, 3.0, 0.0, 0.0];
        let c = Curve::from(&e);
        let flat = sum_speed(c, &params, &nodes(c, &params, 0.3, 0.3 + TAU));
        assert!((flat - 12.0).abs() < 1e-11, "{flat}");
    }

    #[test]
    fn a_bend_is_the_difference_of_two_curvatures() {
        let circle = |r: f64| (DVec2::Y * r, -DVec2::X * r, 1.0);
        let of = |a, b| bend_between(a, b).0;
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
        for (s, k) in [(0.0, -1.0), (1.0, 0.0), (0.7f64.sine(), 0.7f64.cosine())] {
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
