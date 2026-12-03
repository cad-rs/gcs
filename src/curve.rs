//! Curves: how a 2D constraint sees a line, a circle or an arc at one
//! point of it.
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
//!
//! Neither a line nor an arc stops at its ends here: `t` outside them is a
//! point of the line or the circle it is a piece of, which is how
//! `PointOnLine` and `PointOnCircle` read them too. [`contains`] tells
//! whether a parameter is between the ends.

use std::f64::consts::TAU;

use glam::DVec2;

use crate::entity::{Entity, EntityId, EntityKind, PointRef};

/// The kinds of entity that are curves.
pub(crate) const CURVES: &[EntityKind] = &[EntityKind::Line, EntityKind::Circle, EntityKind::Arc];

/// A curve at one value of its parameter.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Jet {
    /// `C(t)`.
    pub(crate) point: DVec2,
    /// `C'(t)`.
    pub(crate) d1: DVec2,
    /// `C''(t)`.
    pub(crate) d2: DVec2,
}

/// How `C(t)` and `C'(t)` move with one stored parameter of the curve, `t`
/// held.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Partial {
    /// Index into the sketch's parameter vector.
    pub(crate) param: usize,
    pub(crate) point: DVec2,
    pub(crate) d1: DVec2,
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
        EntityKind::Point | EntityKind::Contact => Jet {
            point: DVec2::ZERO,
            d1: DVec2::ZERO,
            d2: DVec2::ZERO,
        },
    }
}

/// The [`Partial`]s of the curve `e` at `t`, one per stored parameter that
/// `C` depends on at fixed `t` (an arc's angles are not among them: they
/// say where it ends, not where it runs).
pub(crate) fn partials(e: &Entity, t: f64) -> Vec<Partial> {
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
        EntityKind::Point | EntityKind::Contact => Vec::new(),
    }
}

/// The parameter of the point of the curve `e` nearest to `at`. For an arc
/// it is taken from the turn that puts it between the arc's ends, when
/// there is one.
pub(crate) fn nearest(e: &Entity, params: &[f64], at: DVec2) -> f64 {
    let p = |k: usize| params[e.param(k)];
    match e.kind {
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
            let t = out.y.atan2(out.x);
            if e.kind == EntityKind::Arc && contains(e, params, t) {
                // The turn that comes after the arc's start, give or take
                // the tolerance `contains` has there.
                return p(3) + (t - p(3) + ENDS).rem_euclid(TAU) - ENDS;
            }
            t
        }
        EntityKind::Point | EntityKind::Contact => 0.0,
    }
}

/// How far outside an end still counts as at it: a fraction of a line, an
/// angle of an arc.
const ENDS: f64 = 1.0e-9;

/// How far one step of a solve may take the parameter of a point on the
/// curve `e`: about as far as the tangent there says anything of the curve.
/// A line is its own tangent.
pub(crate) fn stride(e: &Entity) -> f64 {
    match e.kind {
        EntityKind::Circle | EntityKind::Arc => 1.0,
        EntityKind::Line | EntityKind::Point | EntityKind::Contact => f64::INFINITY,
    }
}

/// Whether the point of the curve `e` at `t` is between its ends, the ends
/// included. A circle has none; an arc runs counter-clockwise from its
/// start to its end, whichever of the two angles is the larger number.
pub(crate) fn contains(e: &Entity, params: &[f64], t: f64) -> bool {
    match e.kind {
        EntityKind::Line => (-ENDS..=1.0 + ENDS).contains(&t),
        EntityKind::Circle => t.is_finite(),
        EntityKind::Arc => {
            let (start, end) = (params[e.param(3)], params[e.param(4)]);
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

/// Where a point reference is on the curve it belongs to.
#[derive(Debug, Clone, Copy)]
pub(crate) enum At {
    /// At a parameter value that nothing changes: a line's ends.
    Value(f64),
    /// At the value of a stored parameter: an arc's angle, a contact.
    Param(usize),
}

/// The curve `point` is a point of by its own nature, and where on it: the
/// ends of a line and of an arc, and a contact. `None` for a point entity
/// and for a centre, which are on no curve, and for a contact that has
/// lost its curve.
pub(crate) fn place(point: PointRef, entities: &[Entity]) -> Option<(EntityId, At)> {
    match point {
        PointRef::LineStart(line) => Some((line, At::Value(0.0))),
        PointRef::LineEnd(line) => Some((line, At::Value(1.0))),
        PointRef::ArcStart(arc) => Some((arc, At::Param(entities[arc].param(3)))),
        PointRef::ArcEnd(arc) => Some((arc, At::Param(entities[arc].param(4)))),
        PointRef::OnCurve(contact) => {
            let e = &entities[contact];
            Some((e.on?, At::Param(e.param(0))))
        }
        PointRef::Point(_) | PointRef::Center(_) => None,
    }
}

/// `t` at `at`, and the parameter it is stored in, if any.
fn value_of(at: At, params: &[f64]) -> (f64, Option<usize>) {
    match at {
        At::Value(t) => (t, None),
        At::Param(i) => (params[i], Some(i)),
    }
}

/// The position of `point` by way of its curve: the coordinates and, per
/// parameter they depend on, `(parameter, ∂x, ∂y)`.
pub(crate) fn position(
    point: PointRef,
    params: &[f64],
    entities: &[Entity],
) -> (DVec2, Vec<(usize, f64, f64)>) {
    let Some((curve, at)) = place(point, entities) else {
        return (DVec2::ZERO, Vec::new());
    };
    let (t, stored) = value_of(at, params);
    let e = &entities[curve];
    let here = jet(e, params, t);
    let mut deps: Vec<(usize, f64, f64)> = partials(e, t)
        .into_iter()
        .map(|d| (d.param, d.point.x, d.point.y))
        .collect();
    deps.extend(stored.map(|i| (i, here.d1.x, here.d1.y)));
    (here.point, deps)
}

/// The tangent `C'` of `point`'s curve at `point` — not a unit vector: as
/// long as the curve is fast, a line's length, a circle's radius — and
/// its derivatives as in [`position`]. Zero, with none, for a point that
/// is on no curve.
pub(crate) fn tangent(
    point: PointRef,
    params: &[f64],
    entities: &[Entity],
) -> (DVec2, Vec<(usize, f64, f64)>) {
    let Some((curve, at)) = place(point, entities) else {
        return (DVec2::ZERO, Vec::new());
    };
    let (t, stored) = value_of(at, params);
    let e = &entities[curve];
    let here = jet(e, params, t);
    let mut deps: Vec<(usize, f64, f64)> = partials(e, t)
        .into_iter()
        .map(|d| (d.param, d.d1.x, d.d1.y))
        .collect();
    deps.extend(stored.map(|i| (i, here.d2.x, here.d2.y)));
    (here.d1, deps)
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

    /// A line, a circle and an arc, with parameters that make none of
    /// them special.
    fn fixtures() -> (Vec<Entity>, Vec<f64>) {
        (
            vec![
                Entity::new(EntityKind::Line, 0),
                Entity::new(EntityKind::Circle, 4),
                Entity::new(EntityKind::Arc, 7),
            ],
            vec![1.0, -2.0, 4.5, 0.5, 0.3, 0.7, 2.2, -1.0, 0.4, 1.7, 0.5, 2.9],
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
                let listed = partials(e, t);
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
        use std::f64::consts::PI;
        let arc = |a: f64, b: f64| (Entity::new(EntityKind::Arc, 0), vec![0.0, 0.0, 1.0, a, b]);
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
