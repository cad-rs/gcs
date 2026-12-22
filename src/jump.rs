//! Dimension jumps: reaching a value a solve cannot go straight to.
//!
//! A host types a new number into a dimension and asks for a solve.
//! Newton starts from the geometry as it stands, and that is usually
//! enough: a width of 40 instead of 42 is two Newton steps away. A jump
//! of a different size is not. Driving the same width from 8 to 80 can
//! leave Newton in a place where it stops gaining (`Stalled`), and
//! driving it through zero takes the geometry to the mirror image of
//! itself — a solution of the constraints, but not the configuration the
//! host was looking at ([`crate::branch`]).
//!
//! What a hand would do in a sketcher is drag the dimension there, a bit
//! at a time, and that is what this module does when a solve cannot do it
//! in one go: it walks the value from where the last solve met it to
//! where the host put it, solving at each stop, halving a step that fails
//! and giving up below [`MIN_STEP`] of the whole jump. A step that lands
//! on a configuration with no side to it — a rectangle of exactly zero
//! width, a linkage exactly straight — is a legitimate place to stand:
//! the walk goes on from there, and a value the host asked for on the
//! other side of it is reached continuously rather than jumped to.
//!
//! A solve can also arrive somewhere the dimension would not have taken
//! it: a chain of circles held level and tangent, one radius made ten times
//! as large, has the next circle come out on the far side of it, as near
//! from where it stood as the near side, and no one constraint has a side
//! that changed — the two sides are those of the tangency and the level
//! together. Such a solve moves something against the way its first step
//! set off ([`turned_back`]): after a large jump that arrived and did so,
//! the jump is walked as well, and where the walk arrives somewhere else
//! its configuration is the one kept.
//!
//! The walk only ever happens after a solve that did not arrive, or after a
//! large jump that turned back; and a walk that comes to where the direct
//! solve did gives that solve back. So a sketch that solves is solved
//! exactly as it was before this module existed, down to the last bit and
//! the iteration count, unless it turned over on the way.

use crate::numerics::{SolveOptions, SolveResult, SolveStatus};

/// How many times larger or smaller a value has to be made (or to change
/// sign) for the solve that arrives there to be checked for having turned
/// back ([`turned_back`]): a jump a tenth or ten times over, not an edit or
/// a step of a sweep. (Checked from a quarter of a change on, the 2D corpus's
/// doublings and halvings of every dimension took twice as long, and turned
/// nothing over.)
const LARGE: f64 = 3.0;

/// Whether going from `was` to `asked` is a large jump ([`LARGE`]).
pub(crate) fn large(was: f64, asked: f64) -> bool {
    let ratio = asked / was;
    !(1.0 / LARGE..=LARGE).contains(&ratio)
}

/// What a parameter has to move by, as a part of the most any moves by to
/// first order, for its moving against that to count ([`turned_back`]).
const AGAINST: f64 = 0.1;

/// How far a parameter may come from where the first order takes it, as a
/// part of the most that moves any, before the way it went counts as
/// another ([`turned_back`]): a circle of a chain that stops on the near
/// side of the next one where it was to go round with it.
const ASTRAY: f64 = 0.25;

/// The smallest fraction of a jump a walk will try before it gives up.
/// A step this short that still fails says the way is blocked, not that
/// the step is too long: every jump in the 2D corpus that can be walked
/// at all is walked in halves (measured, see `docs/CATCHUP_PLAN.md`
/// §13.7).
const MIN_STEP: f64 = 1.0 / 32.0;

/// What a family offers so that its jumps can be walked. The one
/// implementor per family is its sketch type.
pub(crate) trait Jumping {
    /// The parameters a solve moves.
    fn jump_params(&mut self) -> &mut Vec<f64>;

    /// Per dimension slot a host has changed since the last solve that
    /// arrived, the value that solve met.
    fn jump_pending(&mut self) -> &mut Vec<(usize, f64)>;

    /// The value of dimension slot `slot`; `None` for a constraint that has
    /// none.
    fn jump_value(&self, slot: usize) -> Option<f64>;

    /// Put `value` in dimension slot `slot`; `false` for a constraint that
    /// has none. It does not count as a jump ([`set_value`] does).
    fn jump_set_value(&mut self, slot: usize, value: f64) -> bool;

    /// One solve of the whole sketch from the geometry as it stands, with
    /// no walking of its own. `met` is, per dimension slot of the jump,
    /// the value the geometry as it stands was solved for: what a branch
    /// witness that reads its constraint's value (a 2D angle) is taken
    /// against before the solve.
    fn jump_solve(&mut self, options: &SolveOptions, met: &[(usize, f64)]) -> SolveResult;

    /// The residual of the geometry as it stands against the values as
    /// they stand.
    fn jump_residual(&self) -> f64;

    /// How far each parameter moves to first order as the values of `jump`
    /// (`(slot, the value met, the value asked for)`) go from what they were
    /// to what they are asked to be, from `before`, where they were met: the
    /// derivatives there times the change; nothing for a parameter they do
    /// not determine.
    fn jump_first_order(&self, before: &[f64], jump: &[(usize, f64, f64)]) -> Vec<f64>;
}

/// [`Jumping::jump_first_order`] from the derivatives `by` of each parameter
/// (`(slot, ∂p/∂v)`, none where it is not determined).
pub(crate) fn first_order(
    by: &[Option<Vec<(usize, f64)>>],
    jump: &[(usize, f64, f64)],
) -> Vec<f64> {
    let change = |c: usize| {
        jump.iter()
            .find(|&&(slot, ..)| slot == c)
            .map_or(0.0, |&(_, was, asked)| asked - was)
    };
    by.iter()
        .map(|by| {
            by.as_ref()
                .map_or(0.0, |by| by.iter().map(|&(c, d)| d * change(c)).sum())
        })
        .collect()
}

/// Whether a solve arrived where it was asked to go: the constraints are
/// met, in the configuration they were met in before.
pub(crate) fn arrived(result: &SolveResult) -> bool {
    result.converged && result.status != SolveStatus::BranchFlip
}

/// Change the value of dimension `slot` as a host does, remembering the one
/// the last solve met until a solve meets the new one. `false` for a
/// constraint without a value.
pub(crate) fn set_value<T: Jumping + ?Sized>(sketch: &mut T, slot: usize, value: f64) -> bool {
    let Some(was) = sketch.jump_value(slot) else {
        return false;
    };
    let pending = sketch.jump_pending();
    if was != value && !pending.iter().any(|&(changed, _)| changed == slot) {
        pending.push((slot, was));
    }
    sketch.jump_set_value(slot, value)
}

/// One solve of the whole sketch, and when that does not arrive a [`walk`]
/// to the dimensions a host has changed since the last one that did.
pub(crate) fn solve<T: Jumping + ?Sized>(sketch: &mut T, options: &SolveOptions) -> SolveResult {
    let before = sketch.jump_params().clone();
    let met = sketch.jump_pending().clone();
    let mut result = sketch.jump_solve(options, &met);
    // A slot put back where it was is no jump at all.
    let jump: Vec<(usize, f64, f64)> = met
        .iter()
        .filter_map(|&(slot, was)| Some((slot, was, sketch.jump_value(slot)?)))
        .filter(|&(_, was, asked)| asked != was)
        .collect();
    // A solve that was told to stop is not walked on.
    if !arrived(&result) && result.status != SolveStatus::Interrupted {
        if jump.is_empty() {
            return result;
        }
        result = walk(sketch, &jump, &before, result, options, false);
    } else if arrived(&result) && jump.iter().any(|&(_, was, asked)| large(was, asked)) {
        let first = sketch.jump_first_order(&before, &jump);
        let found = sketch.jump_params().clone();
        if turned(&first, &before, &found) {
            // Walked too: the walk's configuration where it comes elsewhere,
            // and nearer the way the first order goes.
            let direct = result;
            let walked = walk(sketch, &jump, &before, direct.clone(), options, true);
            let scale = found.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
            let apart = (sketch.jump_params().iter().zip(&found))
                .map(|(a, b)| (a - b).abs())
                .fold(0.0_f64, f64::max);
            let nearer =
                astray(&first, &before, sketch.jump_params()) < astray(&first, &before, &found);
            if arrived(&walked) && apart > 1.0e-6 * scale && nearer {
                result = walked;
            } else {
                sketch.jump_params().copy_from_slice(&found);
                result = direct;
            }
        }
    }
    if arrived(&result) {
        sketch.jump_pending().clear();
    }
    result
}

/// Whether the solve that left `sketch` where it stands, from `before`,
/// moved some parameter against the way the dimensions of `jump` move it to
/// first order ([`Jumping::jump_first_order`]), or far from where that takes
/// it, by a good part of the most that moves any: as a chain of circles does
/// whose next circle comes out on the far side.
fn turned_back<T: Jumping + ?Sized>(
    sketch: &mut T,
    before: &[f64],
    jump: &[(usize, f64, f64)],
) -> bool {
    let first = sketch.jump_first_order(before, jump);
    let after = sketch.jump_params().clone();
    turned(&first, before, &after)
}

/// [`turned_back`] of the move from `before` to `after` against the first
/// order `first`.
fn turned(first: &[f64], before: &[f64], after: &[f64]) -> bool {
    let reach = first.iter().fold(0.0_f64, |m, d| m.max(d.abs()));
    let least = AGAINST * reach;
    (first.iter().zip(after.iter().zip(before))).any(|(d, (a, b))| {
        let moved = a - b;
        (d * moved < 0.0 && d.abs() > least && moved.abs() > least)
            || (moved - d).abs() > ASTRAY * reach
    })
}

/// How far the move from `before` to `after` is from the first order `first`:
/// the most any parameter is.
fn astray(first: &[f64], before: &[f64], after: &[f64]) -> f64 {
    (first.iter().zip(after.iter().zip(before)))
        .map(|(d, (a, b))| (a - b - d).abs())
        .fold(0.0_f64, f64::max)
}

/// Walk `jump` — one `(slot, the value the last solve met, the value the
/// host asked for)` per dimension the host changed — from where it was to
/// where it is asked to be.
///
/// `before` is the geometry the failed solve started from, and `direct`
/// its result. The walk starts at half the jump, since the whole of it is
/// what `direct` just tried.
///
/// Arriving returns the last step's result, with the iterations of the
/// whole walk.
///
/// Giving up leaves the values the host asked for — a library does not
/// put a dimension back — and then depends on what the direct solve had
/// in hand. A solve that did not converge had nothing: the geometry stays
/// at the furthest configuration the walk reached and the status is the
/// direct one, so what the host hears is that their value was not
/// reached and what they see is how far it got. A solve that came out on
/// another branch had a solution of the constraints, just not the one
/// that was asked for; that is worth more than a geometry which is
/// halfway and satisfies nothing, so it is given back as it was, flip and
/// all. (The internal tangency of two spheres is the case in hand: the
/// radii can only pass each other through the configuration where the
/// centres coincide, where Newton has nowhere to step, so the swap can
/// be solved for but not walked to.)
///
/// `checked`: a stop that arrives turned back ([`turned_back`]) did not
/// arrive, as on a walk after a direct solve that did.
fn walk<T: Jumping + ?Sized>(
    sketch: &mut T,
    jump: &[(usize, f64, f64)],
    before: &[f64],
    direct: SolveResult,
    options: &SolveOptions,
    checked: bool,
) -> SolveResult {
    // What the direct solve left behind, in case the walk does worse.
    let found: Vec<f64> = sketch.jump_params().clone();
    sketch.jump_params().copy_from_slice(before);
    let mut best: Vec<f64> = before.to_vec();
    let mut iterations = direct.iterations;
    let mut reached = 0.0_f64;
    let mut step = 0.5_f64;
    let mut last: Option<SolveResult> = None;
    // Whether a step was told to stop: so is the walk.
    let mut stopped = false;

    while reached < 1.0 {
        let stop = (reached + step).min(1.0);
        // The geometry stands where the last stop that arrived left it.
        let met: Vec<(usize, f64)> = jump
            .iter()
            .map(|&(slot, was, asked)| (slot, was + (asked - was) * reached))
            .collect();
        for &(slot, was, asked) in jump {
            sketch.jump_set_value(slot, was + (asked - was) * stop);
        }
        let result = sketch.jump_solve(options, &met);
        iterations += result.iterations;
        if result.status == SolveStatus::Interrupted {
            stopped = true;
            sketch.jump_params().copy_from_slice(&best);
            break;
        }
        let step_of: Vec<(usize, f64, f64)> = jump
            .iter()
            .map(|&(slot, was, asked)| {
                (
                    slot,
                    was + (asked - was) * reached,
                    was + (asked - was) * stop,
                )
            })
            .collect();
        if arrived(&result) && !(checked && turned_back(sketch, &best, &step_of)) {
            reached = stop;
            best.copy_from_slice(sketch.jump_params());
            last = Some(result);
        } else {
            // This step never happened. Try half of it.
            sketch.jump_params().copy_from_slice(&best);
            step *= 0.5;
            if step < MIN_STEP {
                break;
            }
        }
    }

    // The values are the host's either way.
    for &(slot, _, asked) in jump {
        sketch.jump_set_value(slot, asked);
    }

    match last.filter(|_| reached >= 1.0) {
        Some(mut result) => {
            result.iterations = iterations;
            result
        }
        None if direct.converged && !stopped => {
            // A branch flip is still a solution: back to the one the
            // direct solve found, said of in the same words as before.
            sketch.jump_params().copy_from_slice(&found);
            SolveResult {
                iterations,
                ..direct
            }
        }
        None => {
            sketch.jump_params().copy_from_slice(&best);
            SolveResult {
                converged: false,
                residual: sketch.jump_residual(),
                iterations,
                status: if stopped {
                    SolveStatus::Interrupted
                } else {
                    direct.status
                },
                satisfied_level: 0,
            }
        }
    }
}
