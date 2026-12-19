//! The Gauss–Newton step of a large system, from its sparse Jacobian.
//!
//! The step is the shortest `h` that makes `‖f + J·h‖` smallest, the one that
//! [`crate::numerics`] takes of a small system by dense factorisations, whose
//! cost goes with the cube of the number of columns: 14 s each on a chain of
//! 500 bodies, which has 3000. A constraint touches a handful of columns, and
//! that is all that is made use of here.
//!
//! `JᵀJ` with a little added to its diagonal has a sparse Cholesky factor
//! ([`crate::cholesky`]). What is added changes the solution, the more so the
//! more weakly a direction is held, and where none is held at all it is what
//! makes a solution. So the factor is not solved with but is the preconditioner
//! of conjugate gradients on the least squares problem itself: those start
//! from nothing and stay among the combinations of the rows of `J`, where the
//! shortest solution is. Directions that are well held are right after one
//! step, and each that is as weak as what was added takes about one more.

use crate::cholesky::{Cholesky, Symbolic};
use crate::numerics::{dot, SparseJacobian};

/// From how many columns on a step is worth analysing a pattern for.
const MANY_COLUMNS: usize = 64;

/// What is added to the diagonal of `JᵀJ`, over the largest entry there.
const RIDGE: f64 = 1.0e-10;

/// How small the part of the residual that a step could still take is, over
/// all that it takes, when the step is done. (Much closer, and what is left of
/// equations that contradict each other is mostly in directions that are held
/// by the rounding of them, and the step goes there.)
const CLOSE: f64 = 1.0e-8;

/// The same when there are too many weak directions to get there, and the step
/// is still worth more than a dense factorisation: the next one goes on.
const ROUGH: f64 = 1.0e-5;

/// How many steps of conjugate gradients are worth taking at least, of however
/// few columns, and how many per column.
const STEPS: usize = 60;
const STEPS_PER_COLUMN: f64 = 0.33;

/// How weakly a direction is held, over the strongest, when it is not stepped
/// along any more: what there is to gain there takes a step that the linear
/// model is not good for. (The dense factorisations have a bound of the same
/// kind, [`crate::numerics::STEP_RCOND`].)
const WEAK: f64 = 1.0e-9;

/// How much of the lower triangle of `JᵀJ` its factor may fill before it is no
/// longer sparse.
const FILLED: f64 = 0.25;

/// The analysis of the pattern of `j` for [`Steps`], when it is a large one and
/// its factor is sparse.
pub(crate) fn analyse(j: &SparseJacobian) -> Option<Symbolic> {
    let n = j.n_cols();
    if n < MANY_COLUMNS {
        return None;
    }
    let symbolic = Symbolic::of(j);
    let all = 0.5 * (n * n) as f64;
    (symbolic.below_diagonal() as f64 <= FILLED * all).then_some(symbolic)
}

/// Steps from one Jacobian.
pub(crate) struct Steps<'a> {
    j: &'a SparseJacobian,
    factors: Cholesky<'a>,
    /// The largest entry on the diagonal of `JᵀJ`.
    largest: f64,
}

impl<'a> Steps<'a> {
    /// `None` where `j` has no such factor: it is nothing, or not a number.
    pub(crate) fn new(symbolic: &'a Symbolic, j: &'a SparseJacobian) -> Option<Self> {
        let largest = j.column_squares().into_iter().fold(0.0, f64::max);
        let factors = Cholesky::factor(symbolic, j, RIDGE * largest)?;
        Some(Self {
            j,
            factors,
            largest,
        })
    }

    /// The shortest `h` with the smallest `‖f + J·h‖`; `None` where it is not
    /// found, because too many directions are held weakly.
    pub(crate) fn step(&self, f: &[f64]) -> Option<Vec<f64>> {
        let j = self.j;
        let mut h = vec![0.0_f64; j.n_cols()];
        // What is left of the residual, taken the other way.
        let mut left: Vec<f64> = f.iter().map(|v| -v).collect();
        let mut r = j.transposed(&left);
        let mut z = self.factors.solve(&r);
        let mut p = z.clone();
        let mut rest = dot(&r, &z);
        let all = rest;
        if all == 0.0 {
            return Some(h);
        }
        if !all.is_finite() {
            return None;
        }
        let most = STEPS.max((STEPS_PER_COLUMN * j.n_cols() as f64) as usize);
        for _ in 0..most {
            // A thousand steps of a large system take a quarter of a second.
            if crate::numerics::interrupted() {
                return None;
            }
            let q = j.times(&p);
            let qq = dot(&q, &q);
            if qq <= WEAK * WEAK * self.largest * dot(&p, &p) {
                return Some(h);
            }
            let by = rest / qq;
            h.iter_mut().zip(&p).for_each(|(h, p)| *h += by * p);
            left.iter_mut().zip(&q).for_each(|(l, q)| *l -= by * q);
            r = j.transposed(&left);
            z = self.factors.solve(&r);
            let next = dot(&r, &z);
            if !next.is_finite() {
                return None;
            }
            if next <= CLOSE * CLOSE * all {
                return Some(h);
            }
            let keep = next / rest;
            p.iter_mut().zip(&z).for_each(|(p, z)| *p = z + keep * *p);
            rest = next;
        }
        (rest <= ROUGH * ROUGH * all).then_some(h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numerics::{min_norm_step, norm, uniform};

    /// Rows of five neighbours each among `n` columns in a ring, at random,
    /// `rows` of them from one end to the other, each mostly of its first.
    fn banded(n: usize, rows: usize, seed: u64) -> Vec<Vec<f64>> {
        let mut next = uniform(seed);
        let row = |r: usize| {
            let at = r * n / rows;
            let mut row = vec![0.0; n];
            (0..5).for_each(|k| row[(at + k) % n] += next() - 0.5);
            row[at] += 2.0;
            row
        };
        (0..rows).map(row).collect()
    }

    fn sparse(rows: &[Vec<f64>]) -> SparseJacobian {
        SparseJacobian::from_dense(rows, rows[0].len())
    }

    /// The step is the one that the dense factorisations find: of a system with
    /// one solution, with many, with none, and with equations twice over.
    #[test]
    fn a_step_is_the_shortest_with_the_smallest_residual() {
        let n = 150;
        for (name, rows, again) in [
            ("square", n, 0),
            ("free", 100, 0),
            ("too many", 190, 0),
            ("twice over", 100, 30),
        ] {
            for seed in 0..5 {
                let mut next = uniform(50 + seed);
                let mut dense = banded(n, rows, seed);
                for k in 0..again {
                    let sum = dense[k].iter().zip(&dense[k + 1]).map(|(a, b)| a + 0.5 * b);
                    dense.push(sum.collect());
                }
                let j = sparse(&dense);
                let f: Vec<f64> = dense.iter().map(|_| next() - 0.5).collect();
                let symbolic = analyse(&j).expect("a sparse factor");
                let steps = Steps::new(&symbolic, &j).expect("a factor");
                let h = steps.step(&f).expect(name);
                let want = min_norm_step(&j, &f).unwrap();
                let off: Vec<f64> = h.iter().zip(&want).map(|(a, b)| a - b).collect();
                let close = norm(&off) / norm(&want);
                assert!(close < 1e-6, "{name} {seed}: {close}");
                // What the two do to the residual is as good as the same.
                let across = norm(&j.times(&off)) / norm(&j.times(&want));
                assert!(across < 1e-8, "{name} {seed}: {across}");
            }
        }
    }

    /// Directions that are held ten thousand to a million times as weakly as
    /// the rest, each in its own way, are found too, and so is that there is
    /// nothing to do.
    #[test]
    fn weak_directions_are_found() {
        let n = 150;
        let mut dense = banded(n, n, 9);
        for k in 0..12 {
            let weak = 1e-4 * 10.0_f64.powf(-2.0 * k as f64 / 11.0);
            dense[12 * k + 3].iter_mut().for_each(|v| *v *= weak);
        }
        let j = sparse(&dense);
        let mut next = uniform(4);
        let f: Vec<f64> = (0..n).map(|_| next() - 0.5).collect();
        let symbolic = analyse(&j).unwrap();
        let steps = Steps::new(&symbolic, &j).unwrap();
        let (h, want) = (steps.step(&f).unwrap(), min_norm_step(&j, &f).unwrap());
        let off: Vec<f64> = h.iter().zip(&want).map(|(a, b)| a - b).collect();
        assert!(
            norm(&off) < 1e-5 * norm(&want),
            "{}",
            norm(&off) / norm(&want)
        );
        assert_eq!(steps.step(&vec![0.0; n]), Some(vec![0.0; n]));
        assert_eq!(steps.step(&vec![f64::NAN; n]), None);
    }

    /// Two equations that are one but for a rounding, and contradict each other:
    /// there is a solution, far out, and it is not gone to.
    #[test]
    fn a_direction_that_is_held_by_a_rounding_is_not_stepped_along() {
        let n = 150;
        let mut dense = banded(n, 100, 12);
        let mut twin = dense[40].clone();
        twin[61] += 1e-13;
        dense.push(twin);
        let j = sparse(&dense);
        let mut f = vec![0.1; 101];
        f[100] = -0.1;
        let symbolic = analyse(&j).unwrap();
        let steps = Steps::new(&symbolic, &j).unwrap();
        let (h, want) = (steps.step(&f).unwrap(), min_norm_step(&j, &f).unwrap());
        let off: Vec<f64> = h.iter().zip(&want).map(|(a, b)| a - b).collect();
        assert!(norm(&h) < 2.0, "{}", norm(&h));
        assert!(norm(&off) < 1e-5 * norm(&want), "{}", norm(&off));
    }

    /// A small system, and one whose factor is as full as a dense one, are left
    /// to the dense factorisations; and so is one that is nothing.
    #[test]
    fn what_is_not_large_and_sparse_is_left_alone() {
        assert!(analyse(&sparse(&banded(MANY_COLUMNS - 1, 100, 1))).is_none());
        assert!(analyse(&sparse(&banded(MANY_COLUMNS, 100, 1))).is_some());
        let mut full = banded(200, 200, 2);
        full.push(vec![1.0; 200]);
        assert!(analyse(&sparse(&full)).is_none());
        let mut nothing = sparse(&banded(150, 100, 3));
        let symbolic = analyse(&nothing).unwrap();
        nothing.values_mut().fill(0.0);
        assert!(Steps::new(&symbolic, &nothing).is_none());
    }

    /// Conjugate gradients give up as they go once the stop of the solve has
    /// come (C-65).
    #[test]
    fn the_steps_are_called_off() {
        let j = sparse(&banded(150, 120, 5));
        let f = vec![0.1; 120];
        let symbolic = analyse(&j).unwrap();
        let steps = Steps::new(&symbolic, &j).unwrap();
        assert!(steps.step(&f).is_some());
        let stop = crate::Stop::new();
        stop.stop();
        let _watched = stop.watched();
        assert!(steps.step(&f).is_none());
    }
}
