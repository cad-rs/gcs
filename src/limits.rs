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
//!
//! The limits on the coordinates of a joint
//! ([`crate::rigid3d::ConstraintKind::Limit`]) go by the same rules.

use std::f64::consts::TAU;

use crate::constraint::Constraint;
use crate::curve::{self, Curve};
use crate::entity::{Entity, EntityId, PointRef};

/// The range a dimension is to stay in: either end may be missing.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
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
    pub(crate) fn passed(&self, value: f64, is_angle: bool) -> Option<f64> {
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

/// The ends of a range as they are stored: an end that is not there — an
/// infinite one — as nothing, since JSON has no infinities. (Used with
/// `#[serde(with)]` on the ends of joint limits and of mates with a range.)
#[cfg(feature = "serde")]
pub(crate) mod open_end {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    fn store<S: Serializer>(end: f64, s: S) -> Result<S::Ok, S::Error> {
        end.is_finite().then_some(end).serialize(s)
    }

    fn read<'de, D: Deserializer<'de>>(d: D, none: f64) -> Result<f64, D::Error> {
        Ok(Option::<f64>::deserialize(d)?.unwrap_or(none))
    }

    /// A lower end: none is minus infinity.
    pub(crate) mod min {
        use super::{Deserializer, Serializer};

        pub(crate) fn serialize<S: Serializer>(end: &f64, s: S) -> Result<S::Ok, S::Error> {
            super::store(*end, s)
        }

        pub(crate) fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<f64, D::Error> {
            super::read(d, f64::NEG_INFINITY)
        }
    }

    /// An upper end: none is infinity.
    pub(crate) mod max {
        use super::{Deserializer, Serializer};

        pub(crate) fn serialize<S: Serializer>(end: &f64, s: S) -> Result<S::Ok, S::Error> {
            super::store(*end, s)
        }

        pub(crate) fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<f64, D::Error> {
            super::read(d, f64::INFINITY)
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
    let end = range?.passed(c.measure(params, entities)?, c.has_angle())?;
    let mut held = c.clone();
    held.set_value(end);
    Some(held)
}

/// What brings contact `contact` back to the end of its curve it is past: no
/// length of curve between the two.
fn past_an_end(contact: EntityId, params: &[f64], entities: &[Entity]) -> Option<Constraint> {
    let [start, end] = ends(contact, entities)?;
    let curve = Curve::new(entities[contact].on?, entities);
    let past = curve::past(curve, params, params[entities[contact].param(0)]);
    let at = PointRef::OnCurve(contact);
    if past == 0.0 {
        return None;
    }
    let (from, to) = if past > 0.0 { (end, at) } else { (at, start) };
    Some(Constraint::CurveLength {
        from,
        to,
        length: 0.0,
    })
}

/// The ends of the curve contact `contact` is on; `None` for one that has
/// none.
fn ends(contact: EntityId, entities: &[Entity]) -> Option<[PointRef; 2]> {
    curve::ends_of(entities[contact].on?, entities)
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
    let held = passed(c, range, params, entities);
    let mut row = Vec::new();
    if let Constraint::BetweenEnds(contact) = c {
        let mut points = vec![PointRef::OnCurve(*contact)];
        points.extend(ends(*contact, entities).into_iter().flatten());
        for p in points {
            let partials = curve::partials_at(p, params, entities);
            row.extend(partials.iter().map(|of| (of.param, 0.0)));
        }
    } else if held.is_none() {
        c.jacobian(params, entities, std::slice::from_mut(&mut row));
        row.iter_mut().for_each(|entry| entry.1 = 0.0);
    }
    if let Some(held) = held {
        held.jacobian(params, entities, std::slice::from_mut(&mut row));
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
