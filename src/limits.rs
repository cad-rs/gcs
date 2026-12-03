//! Limits: constraints that hold on one side and say nothing on the other.
//!
//! A dimension given a range ([`crate::Sketch::set_constraint_limits`]) and
//! a contact kept between the ends of its curve
//! ([`Constraint::BetweenEnds`]) are met by everything inside. There they are
//! no equation: they take no freedom away, and the diagnosis and its
//! relatives do not see them. What passes one is held to the side it passed
//! by the equation that says so ([`passed`]): the dimension at that end of
//! its range, the contact at that end of its curve.
//!
//! A solve leaves them out first. If the geometry comes out with every limit
//! kept, that is the solution, the one the sketch has without them. If not,
//! it goes on from there with the limits in: each is an equation while it is
//! passed and nothing while it is not, asked afresh at every step. Measured
//! on ranges of distances between random points, 12 to 18 of them over 5 to 9
//! freedoms, this solves 191 to 199 of 200 where a solution is known to
//! exist. Turning what is passed into equations to stay, one at a time, solves
//! 9 to 189 of them: what is passed on the way need not be at its end in the
//! end, and two that cannot both be are soon held at once.

use std::f64::consts::TAU;

use crate::constraint::Constraint;
use crate::curve;
use crate::entity::{Entity, EntityId, PointRef};

/// The range a dimension is to stay in: either end may be missing.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Range {
    min: Option<f64>,
    max: Option<f64>,
}

impl Range {
    /// From `min` to `max`; infinite for no end there. `None` when that is
    /// no range.
    pub(crate) fn new(min: f64, max: f64) -> Option<Self> {
        let end = |v: f64| v.is_finite().then_some(v);
        (min <= max && min < f64::INFINITY && max > f64::NEG_INFINITY).then_some(Self {
            min: end(min),
            max: end(max),
        })
    }

    pub(crate) fn ends(&self) -> (f64, f64) {
        (
            self.min.unwrap_or(f64::NEG_INFINITY),
            self.max.unwrap_or(f64::INFINITY),
        )
    }

    /// The end that `value` is past; `None` inside. An angle is inside when
    /// it is at any turn, and else past the end it is nearer to.
    fn passed(&self, value: f64, is_angle: bool) -> Option<f64> {
        let (min, max) = self.ends();
        if is_angle && min.is_finite() && max.is_finite() {
            let (beyond, wide) = ((value - min).rem_euclid(TAU), max - min);
            return (beyond > wide).then_some(if beyond - wide < TAU - beyond {
                max
            } else {
                min
            });
        }
        if value > max {
            Some(max)
        } else if value < min {
            Some(min)
        } else {
            None
        }
    }
}

/// The equation that holds constraint `c`, a limit, to the end it has passed;
/// `None` while it is kept. `range` is that of a dimension.
pub(crate) fn passed(
    c: &Constraint,
    range: Option<&Range>,
    params: &[f64],
    entities: &[Entity],
) -> Option<Constraint> {
    if let Constraint::BetweenEnds(contact) = c {
        return past_an_end(*contact, params, entities);
    }
    let is_angle = matches!(
        c,
        Constraint::Angle { .. } | Constraint::AngleAt { .. } | Constraint::LineAngle { .. }
    );
    let end = range?.passed(c.measure(params, entities)?, is_angle)?;
    let mut held = c.clone();
    held.set_value(end);
    Some(held)
}

/// What brings contact `contact` back to the end of its curve it is past: no
/// length of curve between the two.
fn past_an_end(contact: EntityId, params: &[f64], entities: &[Entity]) -> Option<Constraint> {
    let (start, end) = ends(contact, entities)?;
    let (on, t) = (
        &entities[entities[contact].on?],
        params[entities[contact].param(0)],
    );
    if curve::is_within(on, params, t) {
        return None;
    }
    let length = |from, to| Constraint::CurveLength {
        from,
        to,
        length: 0.0,
    };
    let at = PointRef::OnCurve(contact);
    Some(if curve::is_past_the_end(on, params, t) {
        length(end, at)
    } else {
        length(at, start)
    })
}

/// The ends of the curve contact `contact` is on; `None` for one that has
/// none.
fn ends(contact: EntityId, entities: &[Entity]) -> Option<(PointRef, PointRef)> {
    use crate::entity::EntityKind::*;
    let on = entities[contact].on?;
    match entities[on].kind {
        Line => Some((PointRef::LineStart(on), PointRef::LineEnd(on))),
        Arc | EllipseArc => Some((PointRef::ArcStart(on), PointRef::ArcEnd(on))),
        Spline => Some((PointRef::SplineStart(on), PointRef::SplineEnd(on))),
        Circle | Ellipse | Point | Contact => None,
    }
}

/// How far constraint `c`, a limit, is passed: nothing while it is kept.
pub(crate) fn residual(
    c: &Constraint,
    range: Option<&Range>,
    params: &[f64],
    entities: &[Entity],
) -> f64 {
    let mut out = [0.0];
    if let Some(held) = passed(c, range, params, entities) {
        held.residuals(params, entities, &mut out);
    }
    out[0]
}

/// The derivatives of [`residual`]: every parameter it could depend on is
/// listed, whether or not the limit is passed.
pub(crate) fn jacobian(
    c: &Constraint,
    range: Option<&Range>,
    params: &[f64],
    entities: &[Entity],
) -> Vec<(usize, f64)> {
    let mut rows = [Vec::new()];
    if let Constraint::BetweenEnds(contact) = c {
        let mut points = vec![PointRef::OnCurve(*contact)];
        points.extend(
            ends(*contact, entities)
                .into_iter()
                .flat_map(|(a, b)| [a, b]),
        );
        for p in points {
            rows[0].extend(
                curve::partials_at(p, params, entities)
                    .iter()
                    .map(|of| (of.param, 0.0)),
            );
        }
    } else {
        c.jacobian(params, entities, &mut rows);
    }
    let [mut row] = rows;
    row.sort_unstable_by_key(|&(param, _)| param);
    row.dedup_by_key(|&mut (param, _)| param);
    row.iter_mut().for_each(|entry| entry.1 = 0.0);
    if let Some(held) = passed(c, range, params, entities) {
        let mut rows = [Vec::new()];
        held.jacobian(params, entities, &mut rows);
        for (param, by) in &rows[0] {
            if let Ok(at) = row.binary_search_by_key(param, |&(param, _)| param) {
                row[at].1 += by;
            }
        }
    }
    row
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn a_range_is_one_with_something_in_it() {
        let infinite = f64::INFINITY;
        for (min, max) in [(1.0, 2.0), (1.0, 1.0), (-infinite, 3.0), (0.0, infinite)] {
            assert_eq!(Range::new(min, max).unwrap().ends(), (min, max));
        }
        for (min, max) in [
            (2.0, 1.0),
            (f64::NAN, 1.0),
            (1.0, f64::NAN),
            (infinite, infinite),
            (-infinite, -infinite),
        ] {
            assert_eq!(Range::new(min, max), None, "{min} {max}");
        }
    }

    #[test]
    fn what_is_past_a_range_is_past_the_nearer_end() {
        let range = Range::new(1.0, 2.0).unwrap();
        for (value, end) in [(0.5, Some(1.0)), (1.0, None), (2.0, None), (9.0, Some(2.0))] {
            assert_eq!(range.passed(value, false), end, "{value}");
        }
        // Angles go round: a sixth of a turn about the −X axis.
        let range = Range::new(PI - 0.5, PI + 0.5).unwrap();
        for (value, end) in [
            (PI, None),
            (-PI + 0.4, None),
            (-PI + 0.6, Some(PI + 0.5)),
            (PI - 0.6, Some(PI - 0.5)),
            (0.1, Some(PI - 0.5)),
            (-0.1, Some(PI + 0.5)),
            (3.0 * PI, None),
        ] {
            assert_eq!(range.passed(value, true), end, "{value}");
        }
    }
}
