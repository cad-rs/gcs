//! Restarts of a sketch's solve ([`crate::SolveOptions::restarts`]): a solve
//! that did not converge, made again from elsewhere.
//!
//! What is moved is the free parameters of the connected components the
//! failed solve did not meet, from where it left them (the start, unless the
//! options keep the last iterate): by a tenth of the component's size, two
//! tenths the next time, up to the whole of it; a parameter whose step the
//! equations limit (an angle, a place on a curve: see
//! [`Equations::step_limits`]) by as much of that limit. The moves are drawn
//! from one seed, so a sketch comes out the same on every run. The first
//! solve that converges is kept; when none does, the sketch is as the first
//! left it.
//!
//! Measured on the 2D corpus (`docs/CATCHUP_PLAN.md` §17.17): of its 1437
//! solvable starts drawn off by 3, 10 and 30 (three seeds each), 0, 8, 9 and
//! 10 did not converge; five restarts solved 25 of those 27.

use std::collections::BTreeMap;

use crate::numerics::{self, SolveResult};
use crate::system::{self, Equations};

/// The seed of the moves: the same on every run.
const SEED: u64 = 0x5EA7_0FF5;

/// What a sketch solved again gives a restart: where it stands, and the
/// dimension changes it has still to meet (which a solve may walk, and which
/// each restart is given again).
pub(crate) trait Restartable {
    /// Its parameters and its pending dimension changes.
    fn state(&mut self) -> (&mut Vec<f64>, &mut Vec<(usize, f64)>);
}

/// `result`, of a solve that `again` makes again; or, when it did not
/// converge, the first of `restarts` more that does, each from where it left
/// the sketch with the parameters `reach` gives moved by more each time, with
/// the iterations of all of them. When none does, the sketch is as `result`
/// left it, and so is the result but for its iterations. `reach` is only
/// asked for when there is a restart to make (it diagnoses the components).
pub(crate) fn restarted<S: Restartable>(
    sketch: &mut S,
    mut result: SolveResult,
    restarts: usize,
    reach: impl FnOnce(&S) -> Vec<(usize, f64)>,
    mut again: impl FnMut(&mut S) -> SolveResult,
) -> SolveResult {
    if result.converged || restarts == 0 || result.status == numerics::SolveStatus::Interrupted {
        return result;
    }
    let reach = reach(sketch);
    if reach.is_empty() {
        return result;
    }
    let (from, pending) = {
        let (params, pending) = sketch.state();
        (params.clone(), pending.clone())
    };
    let mut next = numerics::uniform(SEED);
    for tried in 1..=restarts {
        let share = (0.1 * tried as f64).min(1.0);
        {
            let (params, still) = sketch.state();
            params.clone_from(&from);
            nudge(params, &reach, share, &mut next);
            still.clone_from(&pending);
        }
        let other = again(sketch);
        result.iterations += other.iterations;
        if other.converged {
            let iterations = result.iterations;
            return SolveResult {
                iterations,
                ..other
            };
        }
    }
    let (params, still) = sketch.state();
    (*params, *still) = (from, pending);
    result
}

/// Moves each parameter of `reach` by up to `share` of its reach, either
/// way, as `next` draws it.
pub(crate) fn nudge(
    params: &mut [f64],
    reach: &[(usize, f64)],
    share: f64,
    next: &mut dyn FnMut() -> f64,
) {
    for &(p, by) in reach {
        params[p] += (2.0 * next() - 1.0) * share * by;
    }
}

/// The free parameters of the components `only` (ordinals into
/// `components`; `None` is all) whose residual is above `tolerance` (in the
/// solver's units, see [`system::equation_unit`]), each with how far a
/// restart moves it at most: the size of its component (the spread of its
/// parameters, where the family has no size of its own), or the step it is
/// limited to if that is less.
pub(crate) fn unmet_reach<E: Equations + ?Sized>(
    eqs: &E,
    components: &[Vec<usize>],
    only: Option<&[usize]>,
    params: &[f64],
    fixed: &[bool],
    tolerance: f64,
) -> Vec<(usize, f64)> {
    let limits: BTreeMap<usize, f64> = eqs.step_limits().iter().copied().collect();
    let mut reach = Vec::new();
    for (ordinal, group) in components.iter().enumerate() {
        if only.is_some_and(|only| !only.contains(&ordinal)) {
            continue;
        }
        let residuals = system::eval_residuals(eqs, group, params);
        if numerics::rms(&residuals) <= tolerance * system::equation_unit(eqs, group, params) {
            continue;
        }
        let touched = system::touched_params(eqs, group, params);
        let size = eqs
            .length_scale(group, params, f64::INFINITY)
            .unwrap_or_else(|| {
                let values: Vec<f64> = touched.iter().map(|&p| params[p]).collect();
                numerics::extent(&values)
            });
        let size = if size.is_finite() && size > 0.0 {
            size
        } else {
            1.0
        };
        for p in touched {
            if !fixed[p] {
                reach.push((p, limits.get(&p).map_or(size, |&step| step.min(size))));
            }
        }
    }
    reach
}
