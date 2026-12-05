//! Whether a step of a motion came out on the branch it was on.
//!
//! The ways an assembly can be put together are often several, and where a
//! linkage is all but folded two of them all but meet. A step over such a place
//! comes out on the other one as smoothly as can be: it is the one that goes
//! straight on. Nothing in the two configurations tells them apart, but the
//! constraints linearised at them do. Along a branch they change from the one to
//! the other bit by bit, and on the far side of a fold one combination of them
//! has turned round.
//!
//! So with `A` the constraints where the step ended, and `B` where it began, the
//! step is one to be trusted when `A⁺(B − A)` shrinks what it is applied to: then
//! all that is between them can be solved for as well, and nothing has turned
//! round ([`Linear::leads_to`]).

use crate::cholesky::{Cholesky, Symbolic};
use crate::numerics::{self, dot, uniform, SparseJacobian};
use crate::system::{self, Equations};

/// How short a step is, of the size of what moves, when a place that cannot be told
/// from one where two branches cross is passed over.
pub(crate) const LEAP: f64 = 1.0e-4;

/// How far such a step may come out from where it was going to, over how far it
/// went.
pub(crate) const STRAIGHT: f64 = 0.1;

/// How often `A⁺(B − A)` is applied at most, and what it is to make of a vector
/// by then.
const TIMES: usize = 8;
const SHRUNK: f64 = 1.0e-3;

/// What is added to the diagonal of `AᵀA`, over the largest entry there: what is
/// held more weakly than by the root of it counts as free.
const RIDGE: f64 = 1.0e-14;

/// The square of what is nothing but rounding in a column, over the longest.
const NOTHING: f64 = 1.0e-18;

/// How little of a combination is left where a step began, over what there is at its
/// end, when it had no side there that it could have turned from.
const SIDE: f64 = 1.0e-3;

/// What becomes of the constraints over a step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Change {
    /// They change little enough to be followed: by so much of themselves.
    Small(f64),
    /// They change too much to tell.
    Large,
    /// One combination of them has turned round.
    Turned,
}

/// The constraints linearised at a configuration.
pub(crate) struct Linear {
    j: SparseJacobian,
}

impl Linear {
    /// The constraints `group` at `params`, over what is not `fixed`.
    pub(crate) fn of<E: Equations + ?Sized>(
        eqs: &E,
        group: &[usize],
        params: &[f64],
        fixed: &[bool],
    ) -> Self {
        Self {
            j: system::free_jacobian(eqs, group, params, fixed).1,
        }
    }

    /// Whether what is at `there` can be come to from here without anything
    /// turning round on the way.
    pub(crate) fn leads_to(&self, there: &Linear, symbolic: &mut Option<Symbolic>) -> Change {
        there.shrinks(self, symbolic)
    }

    fn shrinks(&self, other: &Linear, symbolic: &mut Option<Symbolic>) -> Change {
        let (mut a, mut change) = (self.j.clone(), other.j.clone());
        if !a.same_pattern(&change) {
            return Change::Large;
        }
        if a.n_cols() == 0 {
            return Change::Small(0.0);
        }
        for r in 0..a.n_rows() {
            let scale = numerics::largest(a.row_values(r));
            let over = if scale > 0.0 { 1.0 / scale } else { 0.0 };
            for (v, c) in a.row_values_mut(r).iter_mut().zip(change.row_values_mut(r)) {
                *c = (*c - *v) * over;
                *v *= over;
            }
        }
        let mut squares = vec![0.0_f64; a.n_cols()];
        for row in a.rows() {
            row.for_each(|(c, v)| squares[c] += v * v);
        }
        let least = NOTHING * numerics::largest(&squares);
        let scales: Vec<f64> = squares
            .iter()
            .map(|s| if *s > least { 1.0 / s.sqrt() } else { 1.0 })
            .collect();
        numerics::scale_columns(&mut a, &scales);
        numerics::scale_columns(&mut change, &scales);
        if !symbolic.as_ref().is_some_and(|s| s.fits(&a)) {
            *symbolic = Some(Symbolic::of(&a));
        }
        let Some(factors) = symbolic
            .as_ref()
            .and_then(|s| Cholesky::factor(s, &a, RIDGE))
        else {
            return Change::Large;
        };
        let mut next = uniform(0x51DE);
        let mut z: Vec<f64> = (0..a.n_cols()).map(|_| 2.0 * next() - 1.0).collect();
        let enough = SHRUNK * dot(&z, &z).sqrt();
        let mut along = 0.0;
        for k in 1..=TIMES {
            let was = std::mem::take(&mut z);
            z = factors.solve(&a.transposed(&change.times(&was)));
            along = dot(&was, &z) / dot(&was, &was);
            let size = dot(&z, &z).sqrt();
            if size <= enough {
                return Change::Small((size / enough * SHRUNK).powf(1.0 / k as f64));
            }
            if !size.is_finite() {
                return Change::Large;
            }
        }
        if along < -1.0 - SIDE {
            Change::Turned
        } else {
            Change::Large
        }
    }
}

/// A configuration and the constraints there.
pub(crate) struct Place {
    pub(crate) params: Vec<f64>,
    pub(crate) linear: Linear,
}

/// Whether the step from `from` to `to`, over which the constraints turn round, goes
/// straight over a place where two branches cross. `part` is where a part of the step
/// leads; `apart` how far it is from one configuration to another.
///
/// The place is looked for by halves, until it is `near`. On a branch that only comes
/// near to another, what is before it and what is after are as far apart there as the
/// two are.
pub(crate) fn crosses(
    apart: &dyn Fn(&[f64], &[f64]) -> f64,
    from: &Place,
    to: &Place,
    near: f64,
    symbolic: &mut Option<Symbolic>,
    part: &mut dyn FnMut(f64) -> Option<Place>,
) -> bool {
    let mut between: [Option<Place>; 2] = [None, None];
    let (mut lo, mut hi) = (0.0, 1.0);
    let whole = apart(&from.params, &to.params);
    while (hi - lo) * whole > near {
        let mid = 0.5 * (lo + hi);
        let Some(there) = part(mid) else {
            return false;
        };
        if from.linear.leads_to(&there.linear, symbolic) == Change::Turned {
            (hi, between[1]) = (mid, Some(there));
        } else {
            (lo, between[0]) = (mid, Some(there));
        }
    }
    let [before, after] = between;
    let (before, after) = (
        before.as_ref().unwrap_or(from),
        after.as_ref().unwrap_or(to),
    );
    // (What has changed by little there has not turned there.)
    let turns = !matches!(
        before.linear.leads_to(&after.linear, symbolic),
        Change::Small(_)
    );
    turns && apart(&before.params, &after.params) <= 2.0 * (hi - lo) * whole
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::SparseRow;

    /// A linkage of two bars in the plane, its tip at (x, 0): the elbow is at (a, b), and
    /// the two are 1 and `long`. Here as equations for a, b and x, the last one held to
    /// a value. With `copies` of them.
    struct Elbows {
        long: f64,
        x: f64,
        copies: usize,
    }

    impl Equations for Elbows {
        fn constraint_count(&self) -> usize {
            self.copies
        }

        fn equation_count(&self, _index: usize) -> usize {
            3
        }

        fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]) {
            let [a, b, x] = [0, 1, 2].map(|k| params[3 * index + k]);
            out[0] = a * a + b * b - 1.0;
            out[1] = (x - a).powi(2) + b * b - self.long * self.long;
            out[2] = x - self.x;
        }

        fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]) {
            let [a, b, x] = [0, 1, 2].map(|k| params[3 * index + k]);
            let at = 3 * index;
            out[0].extend([(at, 2.0 * a), (at + 1, 2.0 * b)]);
            let d = 2.0 * (x - a);
            out[1].extend([(at, -d), (at + 1, 2.0 * b), (at + 2, d)]);
            out[2].push((at + 2, 1.0));
        }
    }

    /// Where it is with its tip at `x`, with the elbow above or below.
    fn bent(long: f64, x: f64, side: f64, copies: usize) -> Vec<f64> {
        let a = (1.0 + x * x - long * long) / (2.0 * x);
        let b = side * (1.0 - a * a).sqrt();
        [a, b, x].repeat(copies)
    }

    fn linear(long: f64, x: f64, side: f64, copies: usize) -> Linear {
        let eqs = Elbows { long, x, copies };
        let params = bent(long, x, side, copies);
        let group: Vec<usize> = (0..copies).collect();
        Linear::of(&eqs, &group, &params, &vec![false; params.len()])
    }

    /// Along a branch the constraints change little over a short step and more over a
    /// longer one; from the one elbow to the other they have turned, however near the
    /// two are, also when two linkages turn over together; and where the linkage is
    /// straight there is no side to have turned from.
    #[test]
    fn a_step_to_the_other_side_is_told_from_one_along() {
        for copies in [1, 2, 20] {
            let mut symbolic = None;
            let mut leads = |from: (f64, f64), to: (f64, f64)| {
                let at = |(x, side)| linear(1.5, x, side, copies);
                at(from).leads_to(&at(to), &mut symbolic)
            };
            let mut last = 0.0;
            for by in [1e-3, 1e-2, 0.1, 0.2] {
                let Change::Small(change) = leads((1.6, 1.0), (1.6 + by, 1.0)) else {
                    panic!("{copies}, {by}");
                };
                assert!(change > last && change < 0.43, "{copies}, {by}: {change}");
                last = change;
            }
            for x in [1.6, 2.2, 2.49, 2.4999] {
                assert_eq!(leads((x, 1.0), (x, -1.0)), Change::Turned, "{copies}, {x}");
                assert_eq!(leads((x, -1.0), (x, 1.0)), Change::Turned, "{copies}, {x}");
            }
            // Out to where it is straight is too far in one step, and back from there.
            assert_eq!(leads((1.6, 1.0), (2.4999, 1.0)), Change::Large, "{copies}");
            assert_ne!(leads((2.5, 0.0), (2.4, 1.0)), Change::Turned, "{copies}");
            assert!(!matches!(leads((2.5, 0.0), (2.4, 1.0)), Change::Small(_)));
        }
    }

    /// Two lines that cross, and two branches that only come near to each other there.
    /// The first is gone straight over, and the others where they are as near as that.
    #[test]
    fn a_crossing_is_told_from_a_near_miss() {
        // y² = x² + gap: the constraint turns from the one branch to the other.
        struct Near(f64, f64);
        impl Equations for Near {
            fn constraint_count(&self) -> usize {
                1
            }
            fn equation_count(&self, _index: usize) -> usize {
                1
            }
            fn residuals(&self, _index: usize, params: &[f64], out: &mut [f64]) {
                out[0] = params[0] * params[0] - self.0 * self.0 - self.1;
            }
            fn jacobian(&self, _index: usize, params: &[f64], out: &mut [SparseRow]) {
                out[0].push((0, 2.0 * params[0]));
            }
        }
        let place = |x: f64, gap: f64| {
            // Straight on from where x was less than nothing: below, and above after.
            let y = (x * x + gap).sqrt() * if x < 0.0 { -1.0 } else { 1.0 };
            let params = vec![y];
            let eqs = Near(x, gap);
            Place {
                linear: Linear::of(&eqs, &[0], &params, &[false]),
                params,
            }
        };
        let near = 1e-4;
        for (gap, over) in [(0.0, true), (1e-12, true), (1e-6, false), (1e-2, false)] {
            for (from, to) in [(-0.3, 0.2), (-0.01, 1.0), (-1.0, 0.07)] {
                let (a, b) = (place(from, gap), place(to, gap));
                let mut symbolic = None;
                assert_eq!(a.linear.leads_to(&b.linear, &mut symbolic), Change::Turned);
                let apart = |a: &[f64], b: &[f64]| (a[0] - b[0]).abs();
                let mut looked = 0;
                let crosses = crosses(&apart, &a, &b, near, &mut symbolic, &mut |by| {
                    looked += 1;
                    Some(place(from + by * (to - from), gap))
                });
                assert_eq!(crosses, over, "{gap}, {from} to {to}");
                assert!(looked < 20);
            }
        }
        // And one that is lost on the way is not gone over.
        let (a, b) = (place(-0.3, 0.0), place(0.2, 0.0));
        let apart = |a: &[f64], b: &[f64]| (a[0] - b[0]).abs();
        assert!(!crosses(&apart, &a, &b, near, &mut None, &mut |_| None));
    }
}
