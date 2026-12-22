//! The shared Newton-Raphson least-squares core.
//!
//! All three families run the same loop: evaluate residuals, build the
//! Jacobian (analytic rows supplied by the family; central finite
//! differences for callers of [`newton_solve`] that have none), find the
//! Gauss–Newton step, and take it inside a trust radius. The residual and
//! Jacobian evaluation differ per family, so they are injected as closures;
//! the rigid-pose family also supplies how a step is applied to a pose.
//!
//! The step comes from the normal equations `JᵀJ Δx = Jᵀ(−F)` while they are
//! well conditioned, and from a rank-truncated QR of `J` otherwise: an
//! under-constrained system gets the minimum-norm step.
//!
//! Step control is Powell's dogleg. The Gauss–Newton step is taken whole
//! while it fits inside the trust radius, which starts out unbounded, so a
//! well-behaved solve is plain Gauss–Newton. A step is judged by its gain:
//! the reduction of the squared residual it achieved over the reduction the
//! linear model promised. A step with no gain is not taken; the radius
//! shrinks and the next trial bends from the Gauss–Newton direction toward
//! steepest descent, which costs a residual evaluation and no new
//! factorisation.
//!
//! A dogleg that runs out of iterations has mostly been creeping along a
//! narrow valley, going down a little at every step. The solve is then made
//! once more from where it started, with Levenberg–Marquardt steps
//! (`(JᵀJ + μI)·h = −Jᵀf`, the damping going by the gain of each trial),
//! which take another way down; of the two ends the nearer to a solution is
//! kept. A solve that converges, or stalls, never takes them, and is as it
//! was without them. A solve that ends without converging reports why
//! ([`SolveStatus`]) and, by default, puts the starting parameters back
//! ([`FailurePolicy`]).

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::OnceLock;

use crate::cholesky::{Cholesky, Symbolic};
use crate::diagnosis::{CONSIST_TOL, PARTIAL_TOL};
use crate::sparse_step::{self, Steps};
use std::cmp::Ordering;

/// Result returned by every [`solve`][`crate::solver::solve`] entry point.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub struct SolveResult {
    /// `true` if every solved component ended with its RMS constraint
    /// residual below the tolerance ([`SolveOptions::tolerance`],
    /// [`RESIDUAL_TOL`] by default), or with every equation as exact as the
    /// numbers it is computed from allow
    /// ([`SolveStatus::ConvergedToPrecision`]), or as nearly as redundant
    /// constraints that disagree a little let it be
    /// ([`SolveStatus::ConvergedRedundant`]). A component with no free
    /// parameter is judged on the residual it has.
    ///
    /// [`SolveStatus::BranchFlip`] also leaves this `true`: the geometry
    /// is a solution, it is just not the one that was asked for.
    pub converged: bool,
    /// RMS residual of the parameters the solve left behind. After a failed
    /// solve under [`FailurePolicy::Restore`] this is the residual of the
    /// restored starting state.
    pub residual: f64,
    /// Number of Newton iterations performed.
    pub iterations: usize,
    /// Why the solve ended: [`SolveStatus::Converged`],
    /// [`SolveStatus::ConvergedToPrecision`] or
    /// [`SolveStatus::ConvergedRedundant`] exactly when `converged` is
    /// `true`.
    pub status: SolveStatus,
    /// The highest priority level whose constraints the solve left
    /// satisfied, where level 0 is the constraints that have to be
    /// (see `Sketch::set_constraint_priority`).
    ///
    /// Zero for a solve with nothing but level 0 — which is every solve
    /// until a priority is set, and every solve of the 3D-geometric
    /// family, which has no priorities — and then `converged` is what
    /// says whether that level was met. A sketch with soft constraints
    /// takes the levels in turn and stops at the first one it cannot
    /// meet: the level below is what the geometry is left at, and this is
    /// its number.
    #[cfg_attr(feature = "serde", serde(default))]
    pub satisfied_level: u16,
}

impl SolveResult {
    /// Takes in the result `one` of one part more of a solve (a component, a
    /// cluster): its iterations, whether it converged and its status. The
    /// residual is for the caller to take when all are done.
    pub(crate) fn absorb(&mut self, one: &SolveResult) {
        self.iterations += one.iterations;
        self.converged &= one.converged;
        self.status = self.status.max(one.status);
    }
}

/// Why a solve ended.
///
/// When several connected components are solved, the reported status is the
/// most severe one among them (the variants are declared in increasing
/// severity).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SolveStatus {
    /// The residual is below the tolerance.
    Converged,
    /// The residual is above the tolerance, but every equation holds to
    /// within the rounding of the numbers it is computed from: at this
    /// model's coordinates the tolerance asks for more than double
    /// precision can represent. (A point a billion units from the origin is
    /// stored to about 1e-7; no equation on it can be met to 1e-10.) The
    /// solve counts as converged. To see this status less often, keep
    /// coordinates near the origin or pass a tolerance that fits the model.
    ConvergedToPrecision,
    /// The residual is above the tolerance and no step lowers it, but every
    /// equation holds to within what the diagnosis reads as no conflict:
    /// some constraints are redundant, and they disagree by that little. The
    /// geometry is where they are met as nearly as they agree. The solve
    /// counts as converged.
    ///
    /// A model saved by another system has its numbers to that system's
    /// precision: a bore mated twice to two shafts, a part locked to one
    /// that two hinges already place, agree there to a few billionths of
    /// their size, and no geometry meets all of them to 1e-10. So do
    /// dimensions typed in rounded. Where none of them can move, the
    /// equations are held to [`CONSIST_TOL`] of their unit, as the diagnosis
    /// holds them; otherwise to [`PARTIAL_TOL`], the most by which the
    /// diagnosis takes a constraint that is implied by others to be
    /// partially redundant rather than in conflict (it lists them).
    ///
    /// A solve also comes to rest so short of a constraint that the others
    /// allow only at an extreme (a distance as long as a chord can be): what
    /// is left there falls with the square of how far the geometry still
    /// is from it, so the geometry can be off by about the square root of
    /// what is left. Where a block of a component, or the component over
    /// the classes its aliases leave, comes to rest so, the component is
    /// solved again whole and the nearer rest kept.
    ConvergedRedundant,
    /// The constraints are satisfied, but the configuration is not the one
    /// that was asked for: it is on another branch of the solution set, or
    /// it stopped at the edge of the one it started on.
    ///
    /// A drag refuses to turn the geometry inside out — a rectangle
    /// through zero width, a circle through a radius of nothing to the
    /// other side of what it touches — so a frame whose cursor asks for
    /// that shortens its step and, when even the shortest step would
    /// cross, puts back the last configuration on this side of it and says
    /// so here. The geometry is then a solution of the constraints and
    /// `converged` is `true`; what this status says is that the cursor was
    /// not followed all the way.
    /// A solve reports it when a dimension change came out on another
    /// branch, and keeps the solution it found (see
    /// `Sketch::set_constraint_priority` for how levels are reported, and
    /// the `drag` module for the frame-by-frame guard).
    BranchFlip,
    /// The iteration limit was reached while the residual was still above
    /// the tolerance and still falling: by the dogleg, and then by the
    /// damped steps that start over (see [`SolveOptions::max_iterations`]).
    MaxIterations,
    /// The solve was told to stop ([`SolveOptions::stop`]): its time was up,
    /// or it was called off. What it says of the constraints is nothing.
    Interrupted,
    /// The iteration cannot move from here: no step, however short, lowers
    /// the residual (a stationary point of the residual norm that is not a
    /// solution), or the unsatisfied equations have no free parameter at
    /// all. This is how a conflicting system ends: at its least-squares
    /// compromise.
    Stalled,
    /// The equations of the step were numerically singular; no step
    /// could be computed.
    Singular,
    /// A residual or a step became NaN or infinite.
    Diverged,
}

/// What a failed solve leaves in the parameter vector.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FailurePolicy {
    /// Put back the parameters the solve started from, so a failed solve
    /// leaves the geometry untouched. Applies per connected component: a
    /// component that converged keeps its solution.
    #[default]
    Restore,
    /// Keep the last iterate (what 0.1.0 always did) — useful to inspect
    /// how far a failed solve got.
    KeepLast,
}

/// Options for the 2D-sketch and 3D-geometric solver families.
///
/// The rigid-pose family has its own [`crate::rigid3d::PoseSolveOptions`],
/// with these three under the same names, meanings and defaults, and three
/// knobs more; `PoseSolveOptions::from` one of these takes them over.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(default))]
#[derive(Debug, Clone, PartialEq)]
pub struct SolveOptions {
    /// Convergence tolerance on the RMS constraint residual.
    pub tolerance: f64,
    /// Maximum Newton iterations per connected component. One that runs out
    /// of them is solved once more from where it started, with
    /// Levenberg–Marquardt steps and as many iterations again
    /// ([`SolveResult::iterations`] counts both); a drag's correctors are
    /// not, being taken shorter instead.
    pub max_iterations: usize,
    /// What a failed solve leaves in the parameter vector.
    pub on_failure: FailurePolicy,
    /// How many times a solve that does not converge is started again from
    /// elsewhere: none, unless asked for.
    ///
    /// Each time the free parameters of the connected components that are not
    /// met are moved off where the failed solve left them, by a tenth of the
    /// component's size more each time (up to its whole size; an angle, or a
    /// place on a curve, by as much of the step it is limited to), the same
    /// way on every run, and the solve is made again from there; the first
    /// that converges is kept, with the iterations of all of them. When none
    /// does, the sketch is as the first left it, and so is the result but for
    /// the iterations. What converged in the first is moved by none of them.
    ///
    /// A start from far off is solved nearly always without: of the 2D
    /// corpus's solvable cases drawn off by 3 to 30 times the size of their
    /// parts, one in 200 did not converge, and nine in ten of those did from
    /// another start. A restart finds a solution, not the one nearest the
    /// start, so what is to find the one near a place does not restart: a
    /// flip, a help point (`solve_near`), the end of a drag, a drag's frames
    /// and the steps of a dimension's walk. A 3D sketch with workplanes restarts
    /// a plane solved on its own as a 2D sketch, and the rest together as one.
    /// A sketch with no solution takes that many times as long to
    /// say so. The assembly's [`crate::rigid3d::PoseSolveOptions::restarts`]
    /// is the same for its clusters (and taken over by
    /// `PoseSolveOptions::from` these).
    pub restarts: usize,
    /// What tells the solve to stop before it is done: a time it is to be
    /// done by, or another thread calling it off (see [`Stop`]). It never
    /// stops one by default. A solve that is stopped ends
    /// [`SolveStatus::Interrupted`], what it had not solved put back as
    /// [`SolveOptions::on_failure`] says. It is looked at between the steps
    /// and inside the long ones (a dense factorisation of a large system,
    /// conjugate gradients), so the solve ends within the step it is in. A
    /// solve stopped by the clock is not one to make again to the last bit:
    /// where it stopped is up to how fast the machine was. Not written out
    /// with the options.
    #[cfg_attr(feature = "serde", serde(skip))]
    pub stop: Stop,
}

/// What tells a solve to stop before it is done ([`SolveOptions::stop`]):
/// a time it is to be done by ([`Stop::after`]), or a call from another
/// thread ([`Stop::stop`]). Make one for each call: the time starts when it
/// is made. Clones share the call: stopping one stops them all.
///
/// The time is the standard library's, or one the host gives
/// ([`Stop::set_clock`]): on `wasm32-unknown-unknown` the standard library has
/// none, and there [`Stop::after`] needs one given, and panics without, as
/// `std::time::Instant::now` does (the WebAssembly binding gives JavaScript's
/// `performance.now()`). A stop called from elsewhere works on any platform.
#[derive(Debug, Clone, Default)]
pub struct Stop {
    called: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>,
    by: Option<Deadline>,
}

/// The clock the host gave ([`Stop::set_clock`]), if it gave one.
static CLOCK: std::sync::OnceLock<fn() -> f64> = std::sync::OnceLock::new();

/// When a solve is to be done by: on the standard library's clock, or in the
/// seconds of the one the host gave.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Deadline {
    At(std::time::Instant),
    By(f64),
}

impl Deadline {
    /// `limit` from now, on the host's clock if it gave one.
    fn after(limit: std::time::Duration) -> Self {
        match CLOCK.get() {
            Some(now) => Deadline::By(now() + limit.as_secs_f64()),
            None => Deadline::At(std::time::Instant::now() + limit),
        }
    }

    /// Whether it is past. (A time on the host's clock was taken when there
    /// was one, and a clock once given stays.)
    fn passed(self) -> bool {
        match self {
            Deadline::At(at) => std::time::Instant::now() >= at,
            Deadline::By(by) => CLOCK.get().is_some_and(|now| now() >= by),
        }
    }
}

impl Stop {
    /// One that stops when [`Stop::stop`] is called (of it or of a clone).
    pub fn new() -> Self {
        Self {
            called: Some(Default::default()),
            by: None,
        }
    }

    /// One that stops `limit` from now, or when it is called off before.
    pub fn after(limit: std::time::Duration) -> Self {
        Self {
            by: Some(Deadline::after(limit)),
            ..Self::new()
        }
    }

    /// Gives the solver a clock to keep its times by ([`Stop::after`]), in
    /// place of the standard library's: `now()` is the time in seconds from
    /// any start, never going back. For a platform whose standard library
    /// has none (`wasm32-unknown-unknown`, where the WebAssembly binding gives
    /// JavaScript's); any other may keep its own. The first clock given is
    /// the one kept, for every solve after: whether this one was.
    pub fn set_clock(now: fn() -> f64) -> bool {
        CLOCK.set(now).is_ok()
    }

    /// Calls the solve off, from any thread; nothing, for one made by
    /// `Stop::default()`, which never stops.
    pub fn stop(&self) {
        if let Some(called) = &self.called {
            called.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    }

    /// Whether the solve is to stop: called off, or its time up, or that of a
    /// call it is made in ([`Stop::during`]).
    pub fn is_stopped(&self) -> bool {
        self.of_its_own() || interrupted()
    }

    /// Called off, or its time up: this one, not the calls it is made in.
    fn of_its_own(&self) -> bool {
        let called =
            (self.called.as_ref()).is_some_and(|c| c.load(std::sync::atomic::Ordering::Relaxed));
        called || self.by.is_some_and(Deadline::passed)
    }

    /// Calls `f` with this stop over it: every solve in it stops when this
    /// does, whatever its own options say, and so does a query between its
    /// solves where it is long (the derivatives, the alternatives), on this
    /// thread. What `f` came to, or `None` when this, or a call it is made
    /// in, stopped by the end: then what it came to was not finished, and a
    /// query was not answered.
    ///
    /// ```
    /// use gcs::constraint::Constraint;
    /// use gcs::{PointRef, Sketch, Stop};
    ///
    /// let mut sk = Sketch::new();
    /// let p = sk.add_point(0.0, 0.0);
    /// let q = sk.add_point(3.0, 1.0);
    /// sk.add_constraint(Constraint::PointDistance {
    ///     p1: PointRef::Point(p),
    ///     p2: PointRef::Point(q),
    ///     distance: 5.0,
    /// });
    /// // Called off before it starts: not answered.
    /// let stop = Stop::new();
    /// stop.stop();
    /// assert!(stop.during(|| sk.alternatives(4, 8)).is_none());
    /// // Never called off: answered as without it.
    /// let found = Stop::new().during(|| sk.alternatives(4, 8));
    /// assert_eq!(found, Some(sk.alternatives(4, 8)));
    /// ```
    ///
    /// (With the feature `parallel`, a component solved on another thread
    /// goes to its own end; the call is not answered all the same.)
    pub fn during<T>(&self, f: impl FnOnce() -> T) -> Option<T> {
        /// Takes the stop off when the call is over, however it ends.
        struct Over;
        impl Drop for Over {
            fn drop(&mut self) {
                DURING.with(|d| d.borrow_mut().pop());
            }
        }
        DURING.with(|d| d.borrow_mut().push(self.clone()));
        let over = Over;
        let out = f();
        drop(over);
        // (Stopped by a call it is made in, it was not finished either.)
        (!self.is_stopped()).then_some(out)
    }
}

impl Stop {
    /// While what it gives lives, [`interrupted`] on this thread answers for
    /// this stop as well: so the long steps of a solve (a dense factorisation,
    /// conjugate gradients) see the stop of the solve's own options, as they
    /// see that of a call it is made in. `None` for one that never stops.
    pub(crate) fn watched(&self) -> Option<Watched> {
        if self.called.is_none() && self.by.is_none() {
            return None;
        }
        DURING.with(|d| d.borrow_mut().push(self.clone()));
        Some(Watched)
    }
}

/// A stop [`interrupted`] answers for while this lives ([`Stop::watched`]).
pub(crate) struct Watched;

impl Drop for Watched {
    fn drop(&mut self) {
        DURING.with(|d| d.borrow_mut().pop());
    }
}

thread_local! {
    /// The stops of the calls in progress on this thread ([`Stop::during`]),
    /// and of solves in progress ([`Stop::watched`]), the innermost last.
    static DURING: std::cell::RefCell<Vec<Stop>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Whether a call in progress on this thread is to stop ([`Stop::during`]),
/// or a solve ([`Stop::watched`]): what a long query looks at between its
/// solves, and a long step of a solve as it goes.
pub(crate) fn interrupted() -> bool {
    DURING.with(|d| d.borrow().iter().any(Stop::of_its_own))
}

impl PartialEq for Stop {
    /// The same call, and the same time.
    fn eq(&self, other: &Self) -> bool {
        let same = match (&self.called, &other.called) {
            (None, None) => true,
            (Some(a), Some(b)) => std::sync::Arc::ptr_eq(a, b),
            _ => false,
        };
        same && self.by == other.by
    }
}

impl Default for SolveOptions {
    fn default() -> Self {
        Self {
            tolerance: RESIDUAL_TOL,
            max_iterations: MAX_ITER,
            on_failure: FailurePolicy::default(),
            restarts: 0,
            stop: Stop::default(),
        }
    }
}

/// What the Newton loop is told, whichever family is calling.
///
/// The public [`SolveOptions`] belongs to the 2D and 3D-geometric families
/// and the rigid-pose family has its own option type, with the same
/// tolerance, iterations and failure policy and three knobs more (a step
/// scale, a base regularisation, restarts); both map onto this.
#[derive(Debug, Clone)]
pub(crate) struct CoreOptions {
    /// Convergence tolerance on the RMS residual.
    pub(crate) tolerance: f64,
    /// Whether a block of a few unknowns is solved first on its own, from
    /// where it stands (the 2D and 3D-geometric families; a pose is no
    /// such block).
    pub(crate) small_blocks: bool,
    /// Maximum Newton iterations.
    pub(crate) max_iterations: usize,
    /// What a failed solve leaves in the parameters.
    pub(crate) on_failure: FailurePolicy,
    /// What tells it to stop before it is done.
    pub(crate) stop: Stop,
    /// Base Tikhonov regularisation of the normal equations.
    pub(crate) lambda: f64,
    /// The factor the Gauss–Newton step is scaled by (1 is the full step).
    pub(crate) initial_step: f64,
    /// Upper bound on convergence-polish steps (see [`POLISH_STEPS`]).
    pub(crate) polish_steps: usize,
    /// Whether the convergence polish falls back to a regularised step when
    /// the unregularised one does not exist (an under-constrained
    /// component). Off for the 2D and 3D-geometric families, which leave
    /// such a component at the first iterate under the tolerance.
    pub(crate) polish_singular: bool,
    /// Whether a solve whose dogleg runs out of iterations is made once more
    /// from the start with Levenberg–Marquardt steps, with as many
    /// iterations again. Off where running out of them is how a step is
    /// found to be too long (an assembly's motion).
    pub(crate) damped_retry: bool,
    /// Whether a component is solved whole, not block by block, and by
    /// Levenberg–Marquardt steps from the first, not the dogleg's: for one
    /// that a solve took to collapsed geometry, made again from where it
    /// started (see `Sketch::again_damped`).
    pub(crate) damped_whole: bool,
    /// Whether a solve that comes to rest with redundant equations that
    /// disagree a little has converged ([`SolveStatus::ConvergedRedundant`]).
    /// Off where whether a solve converges is how a step is found to go
    /// past what the constraints allow (a drive into a limit, in an
    /// assembly's motion): there the least disagreement is a step too far.
    pub(crate) rest_converges: bool,
    /// Where it is to note what a component that failed came to before it
    /// was put back ([`FailurePolicy::Restore`]): what collapsed there is
    /// solved again (see `Sketch::again_damped`), whatever a failure leaves.
    pub(crate) left: Option<Left>,
}

/// What the components of a solve that failed came to before they were put
/// back where they started ([`CoreOptions::left`]): each parameter, and its
/// value there. A component that converges afterwards, in a later attempt
/// of the same solve, takes its own out again.
#[derive(Debug, Clone, Default)]
pub(crate) struct Left(std::sync::Arc<std::sync::Mutex<BTreeMap<usize, f64>>>);

impl Left {
    /// Note the parameters `storage` as they are in `params`.
    fn note(&self, storage: &[usize], params: &[f64]) {
        if let Ok(mut left) = self.0.lock() {
            left.extend(storage.iter().map(|&p| (p, params[p])));
        }
    }

    /// Take the parameters `storage` out: they converged.
    fn forget(&self, storage: &[usize]) {
        if let Ok(mut left) = self.0.lock() {
            if !left.is_empty() {
                storage.iter().for_each(|p| {
                    left.remove(p);
                });
            }
        }
    }

    /// What has been noted.
    pub(crate) fn take(&self) -> BTreeMap<usize, f64> {
        self.0
            .lock()
            .map(|mut left| std::mem::take(&mut *left))
            .unwrap_or_default()
    }
}

impl From<&SolveOptions> for CoreOptions {
    fn from(options: &SolveOptions) -> Self {
        Self {
            tolerance: options.tolerance,
            small_blocks: true,
            max_iterations: options.max_iterations,
            on_failure: options.on_failure,
            stop: options.stop.clone(),
            lambda: STEP_LAMBDA,
            initial_step: 1.0,
            polish_steps: POLISH_STEPS,
            polish_singular: false,
            damped_retry: true,
            damped_whole: false,
            rest_converges: true,
            left: None,
        }
    }
}

/// `a > b`, and `false` when either side is NaN. Spelled through
/// `partial_cmp` so a guard written as `!gt(a, b)` visibly takes the NaN
/// case too.
#[inline]
pub(crate) fn gt(a: f64, b: f64) -> bool {
    a.partial_cmp(&b) == Some(Ordering::Greater)
}

/// `a <= b`, and `false` when either side is NaN (see [`gt`]).
#[inline]
pub(crate) fn le(a: f64, b: f64) -> bool {
    matches!(a.partial_cmp(&b), Some(Ordering::Less | Ordering::Equal))
}

/// A stream of numbers spread evenly over `[0, 1)`, the same for the same
/// `seed` on every run and platform (a 64-bit linear congruential state,
/// mixed on the way out). The drift probes and the nudged start of a
/// conflict search draw from it.
pub(crate) fn uniform(seed: u64) -> impl FnMut() -> f64 {
    let mut state = seed ^ 0x9E3779B97F4A7C15;
    move || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let x = state ^ (state >> 29);
        let x = x.wrapping_mul(0xBF58476D1CE4E5B9);
        (x >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// Convergence tolerance on the RMS constraint residual.
pub const RESIDUAL_TOL: f64 = 1e-10;
/// Maximum Newton iterations.
pub const MAX_ITER: usize = 100;
/// Step size for numerical Jacobian (central differences).
pub const FD_H: f64 = 1e-7;
/// The Tikhonov term of the Newton step of the 2D and 3D-geometric
/// families: none.
///
/// Where the normal equations are singular or ill-conditioned (their
/// smallest pivot below [`QR_TRIGGER`] of the largest) the step comes from a
/// rank-truncated QR of the Jacobian, so a term guards nothing there. Near a
/// double root — a tangency whose contact point other constraints put on the
/// circle, where the Jacobian's smallest singular value shrinks with the
/// distance to the solution — any term shortens the step along that
/// direction once its squared singular value comes down to the size of the
/// term, and the solve crawls: with `1e-10`, a tolerance of 1e-12 runs out
/// of its hundred iterations where this takes 16–18.
const STEP_LAMBDA: f64 = 0.0;
/// Pivot threshold for Gaussian elimination.
pub const PIVOT_TOL: f64 = 1e-14;
/// Normalization guard threshold — prevents division by near-zero vectors.
pub const SOLVER_NORM_TOL: f64 = 1e-10;
/// How many rounding units of its own numbers an equation is allowed
/// before it counts as unmet, when the tolerance is finer than that: an
/// equation whose terms have magnitude `size = Σ|∂f/∂q|·|q|` is held to
/// `max(tolerance, PRECISION_ULPS · ε · size)`.
///
/// One rounding of the terms is worth `ε·size`. About two of them is what
/// can be reached at best: each parameter is stored to half a unit, and
/// evaluating the equation rounds a few more times. Four leaves a factor
/// of two over that. A larger allowance gives accuracy away where a tight
/// tolerance is still reachable (with 8, the assembly corpus, which asks
/// for 1e-12 at coordinates of some tens, came back five times less
/// exactly from its round trips; with 4, half again as loosely as with no
/// allowance at all); a smaller one risks never settling.
pub const PRECISION_ULPS: f64 = 4.0;
/// How often the equation weights are taken afresh when a solve ends
/// without converging (the geometry may have moved to larger numbers).
const REWEIGH_PASSES: usize = 2;
/// A step whose gain (achieved over promised reduction of the squared
/// residual) is above this widens the trust radius.
const TRUST_WIDEN_ABOVE: f64 = 0.75;
/// A step whose gain is at or below this narrows the trust radius.
const TRUST_NARROW_BELOW: f64 = 0.25;
/// How far a good step lets the radius grow, as a multiple of its length.
const TRUST_GROWTH: f64 = 3.0;
/// Trial steps per iteration before the iterate is declared stationary.
/// Every rejection halves the radius, so the last trial is some twelve
/// orders of magnitude shorter than the first.
const TRUST_ATTEMPTS: usize = 40;
/// Bounded strictly-improving convergence-polish steps after convergence
/// (unregularised, accepted only on strict residual improvement). Each
/// unregularised refinement lands within linear-solve rounding (~1e-16
/// relative) of the fixed point, collapsing the RESIDUAL_TOL-scale
/// terminal path-dependence by ~64 orders. 0.0-targets have a zero-width
/// absorption window and keep descending a sub-noise power-of-two ladder
/// (measured: ~1e-6.4 per rung) — the representation last mile for those
/// belongs to the persistence zero-band (a host's write-back), not
/// to more polish rungs. The strict-improvement guard terminates early
/// on stalls (finite-difference Jacobian families stall near their
/// ~1e-8 noise floor after a couple of rungs).
pub const POLISH_STEPS: usize = 4;

/// Run the damped Newton-Raphson loop over a flat parameter vector.
///
/// - `params`: full parameter vector (free entries updated in place).
/// - `fixed`: mask — `fixed[i] == true` means `params[i]` is held constant.
/// - `n_eq`: total number of constraint equations (= residual components).
/// - `eval_residuals`: writes the `n_eq` residual components for a given
///   parameter vector into the output buffer (called with the buffer sized
///   `n_eq`).
///
/// Uses the default [`SolveOptions`]; a solve that does not converge puts
/// the starting parameters back (see [`FailurePolicy`]).
pub fn newton_solve<F>(
    params: &mut [f64],
    fixed: &[bool],
    n_eq: usize,
    eval_residuals: F,
) -> SolveResult
where
    F: FnMut(&[f64], &mut [f64]),
{
    newton_solve_with(
        params,
        fixed,
        n_eq,
        eval_residuals,
        &SolveOptions::default(),
    )
}

/// [`newton_solve`] with explicit [`SolveOptions`].
pub fn newton_solve_with<F>(
    params: &mut [f64],
    fixed: &[bool],
    n_eq: usize,
    eval_residuals: F,
    options: &SolveOptions,
) -> SolveResult
where
    F: FnMut(&[f64], &mut [f64]),
{
    let free = (0..params.len()).filter(|&i| !fixed[i]).collect();
    newton_solve_in(
        params,
        &AdditiveSpace::new(free),
        n_eq,
        eval_residuals,
        Jacobian::FiniteDifference,
        None,
        &CoreOptions::from(options),
    )
}

/// Analytic Jacobian assembly callback: writes the derivatives at the given
/// parameters into the values of the [`SparseJacobian`] whose pattern it was
/// handed with (zeroed by the loop before each call).
pub(crate) type JacobianBuilder<'a> = dyn FnMut(&[f64], &mut SparseJacobian) + 'a;

/// Where the Newton loop sources its Jacobian each iteration.
pub(crate) enum Jacobian<'a> {
    /// Central finite differences over the residual closure (for callers
    /// without analytic derivatives), over a dense pattern.
    FiniteDifference,
    /// Analytic assembly (solver roadmap M2) into a fixed pattern, see
    /// [`JacobianBuilder`].
    Analytic {
        /// The entries every build may write: one row per equation, one
        /// column per free coordinate.
        pattern: SparseJacobian,
        build: &'a mut JacobianBuilder<'a>,
        /// Where the analysis of `pattern` for a sparse step is kept, if the
        /// caller keeps it from one solve to the next (see [`Analysis`]).
        analysis: Option<&'a Analysis>,
    },
}

/// The analysis of the pattern of a Jacobian for a sparse step
/// ([`sparse_step::analyse`]), made at the first step that needs one: it
/// depends on the pattern alone, so whoever keeps the pattern from one solve
/// to the next keeps this with it.
pub(crate) type Analysis = OnceLock<Option<Symbolic>>;

/// A Jacobian in compressed sparse rows: per equation, the columns it may
/// have a derivative in (ascending) and the derivatives.
///
/// A constraint touches a handful of parameters, so a row has a handful of
/// entries however large the component is, and which ones is fixed for a
/// solve. The pattern is laid out once; each Jacobian rewrites the values.
/// An entry of the pattern may hold an exact zero (a derivative that
/// vanishes at this point); every product skips those, as a dense matrix
/// skipped its zeros, so the arithmetic is the same.
#[derive(Debug, Clone)]
pub(crate) struct SparseJacobian {
    n_cols: usize,
    /// Row `r` is entries `starts[r]..starts[r + 1]`.
    starts: Vec<usize>,
    cols: Vec<usize>,
    vals: Vec<f64>,
}

impl SparseJacobian {
    /// The pattern of rows `rows` (columns ascending, each listed once), over
    /// `n_cols` columns, with every value zero.
    pub(crate) fn from_rows<R: AsRef<[usize]>>(n_cols: usize, rows: &[R]) -> Self {
        let mut starts = Vec::with_capacity(rows.len() + 1);
        let mut cols = Vec::new();
        starts.push(0);
        for row in rows {
            cols.extend_from_slice(row.as_ref());
            starts.push(cols.len());
        }
        Self::from_parts(n_cols, starts, cols)
    }

    /// The pattern whose row `r` is `cols[starts[r]..starts[r + 1]]`
    /// (columns ascending, each listed once), with every value zero.
    pub(crate) fn from_parts(n_cols: usize, starts: Vec<usize>, cols: Vec<usize>) -> Self {
        debug_assert_eq!(starts.first(), Some(&0));
        debug_assert_eq!(starts.last(), Some(&cols.len()));
        debug_assert!(starts
            .windows(2)
            .all(|span| cols[span[0]..span[1]].windows(2).all(|w| w[0] < w[1])));
        debug_assert!(cols.iter().all(|&c| c < n_cols));
        let vals = vec![0.0; cols.len()];
        Self {
            n_cols,
            starts,
            cols,
            vals,
        }
    }

    /// Every column of every row: the pattern of a Jacobian whose entries
    /// are not known in advance (finite differences).
    pub(crate) fn dense(n_rows: usize, n_cols: usize) -> Self {
        let all: Vec<usize> = (0..n_cols).collect();
        Self::from_rows(n_cols, &vec![all; n_rows])
    }

    /// The non-zero entries of a dense matrix.
    #[cfg(test)]
    pub(crate) fn from_dense(j: &[Vec<f64>], n_cols: usize) -> Self {
        let rows: Vec<Vec<usize>> = j
            .iter()
            .map(|row| (0..n_cols).filter(|&c| row[c] != 0.0).collect())
            .collect();
        let mut sparse = Self::from_rows(n_cols, &rows);
        sparse.copy_from_dense(j);
        sparse
    }

    pub(crate) fn n_rows(&self) -> usize {
        self.starts.len() - 1
    }

    pub(crate) fn n_cols(&self) -> usize {
        self.n_cols
    }

    /// Whether `other` has the same pattern: the same columns, rows and
    /// entries, whatever the values.
    pub(crate) fn same_pattern(&self, other: &Self) -> bool {
        self.n_cols == other.n_cols && self.starts == other.starts && self.cols == other.cols
    }

    /// The first entry of row `r`: the slot of the `k`-th column of the
    /// row's pattern is `row_start(r) + k`.
    pub(crate) fn row_start(&self, r: usize) -> usize {
        self.starts[r]
    }

    /// The columns of row `r`'s pattern.
    pub(crate) fn row_cols(&self, r: usize) -> &[usize] {
        &self.cols[self.starts[r]..self.starts[r + 1]]
    }

    /// The values of row `r`, one per entry of [`SparseJacobian::row_cols`].
    pub(crate) fn row_values(&self, r: usize) -> &[f64] {
        &self.vals[self.starts[r]..self.starts[r + 1]]
    }

    pub(crate) fn row_values_mut(&mut self, r: usize) -> &mut [f64] {
        &mut self.vals[self.starts[r]..self.starts[r + 1]]
    }

    /// The values, slot by slot (see [`SparseJacobian::row_start`]).
    pub(crate) fn values_mut(&mut self) -> &mut [f64] {
        &mut self.vals
    }

    /// The non-zero entries of row `r`, as `(column, value)`, columns
    /// ascending.
    fn row(&self, r: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let span = self.starts[r]..self.starts[r + 1];
        self.cols[span.clone()]
            .iter()
            .zip(&self.vals[span])
            .filter(|(_, v)| **v != 0.0)
            .map(|(c, v)| (*c, *v))
    }

    /// The non-zero entries of every row, row by row.
    pub(crate) fn rows(
        &self,
    ) -> impl Iterator<Item = impl Iterator<Item = (usize, f64)> + '_> + '_ {
        (0..self.n_rows()).map(|r| self.row(r))
    }

    /// `J·x`.
    pub(crate) fn times(&self, x: &[f64]) -> Vec<f64> {
        let along = |row| -> f64 { Iterator::map(row, |(col, v): (usize, f64)| v * x[col]).sum() };
        self.rows().map(along).collect()
    }

    /// The sum of the squares of each column: the diagonal of `JᵀJ`.
    pub(crate) fn column_squares(&self) -> Vec<f64> {
        let mut squares = vec![0.0_f64; self.n_cols];
        for row in self.rows() {
            row.for_each(|(c, v)| squares[c] += v * v);
        }
        squares
    }

    /// `Jᵀ·y`.
    pub(crate) fn transposed(&self, y: &[f64]) -> Vec<f64> {
        let mut x = vec![0.0_f64; self.n_cols];
        for (row, yi) in self.rows().zip(y) {
            row.for_each(|(col, v)| x[col] += v * yi);
        }
        x
    }

    /// `−Jᵀ·f`: the direction the squared residual falls fastest along.
    fn descent(&self, f: &[f64]) -> Vec<f64> {
        let mut b = vec![0.0_f64; self.n_cols];
        for (row, fi) in self.rows().zip(f) {
            for (col, v) in row {
                b[col] -= v * fi;
            }
        }
        b
    }

    /// Take the values of the pattern's entries from a dense matrix.
    fn copy_from_dense(&mut self, j: &[Vec<f64>]) {
        for (r, row) in j.iter().enumerate() {
            let span = self.starts[r]..self.starts[r + 1];
            for (v, &c) in self.vals[span.clone()].iter_mut().zip(&self.cols[span]) {
                *v = row[c];
            }
        }
    }

    /// The matrix with every row written out in full.
    #[cfg(debug_assertions)]
    pub(crate) fn to_dense(&self) -> Vec<Vec<f64>> {
        let mut dense = vec![vec![0.0_f64; self.n_cols]; self.n_rows()];
        for (r, row) in dense.iter_mut().enumerate() {
            let span = self.starts[r]..self.starts[r + 1];
            for (&c, &v) in self.cols[span.clone()].iter().zip(&self.vals[span]) {
                row[c] = v;
            }
        }
        dense
    }
}

/// How a step in the free coordinates is applied to the stored parameters.
///
/// The Newton loop works in free coordinates: one per Jacobian column. For
/// most parameters a coordinate *is* a stored parameter and a step is an
/// addition ([`AdditiveSpace`]). A parameter that lives on a manifold — the
/// orientation quaternion of a rigid body — has fewer coordinates than
/// stored numbers and is stepped by a retraction instead (rotate, then
/// renormalise). The loop only ever asks for "the saved state moved by this
/// step", so it does not need to know which kind it is driving.
pub(crate) trait StepSpace {
    /// Number of free coordinates (Jacobian columns).
    fn dim(&self) -> usize;

    /// The stored parameters a step may change, each listed once.
    fn storage(&self) -> &[usize];

    /// The coordinate that the stored parameter `storage()[at]` moves with,
    /// one for one, or, of an orientation, the turn that it is the component
    /// of; `None` where there is none.
    fn coordinate(&self, _at: usize) -> Option<usize> {
        None
    }

    /// How far one unit of coordinate `k` moves what it stands for (see
    /// `Equations::step_scales`): one but where the space is scaled.
    fn scale(&self, _k: usize) -> f64 {
        1.0
    }

    /// Per coordinate, the size of what it moves, into `out`: `size` gives it
    /// for a column of the family, and `columns` are those the coordinates
    /// stand for, in order.
    fn sizes(&self, columns: &[usize], size: &dyn Fn(usize) -> f64, out: &mut [f64]) {
        for (out, &column) in out.iter_mut().zip(columns) {
            *out = size(column);
        }
    }

    /// Write `saved ⊕ step` into the stored parameters: `saved` holds the
    /// values of [`StepSpace::storage`] the step starts from, `step` has
    /// [`StepSpace::dim`] entries.
    fn apply(&self, params: &mut [f64], saved: &[f64], step: &[f64]);
}

/// The step space of plain parameters: coordinate `k` is the stored
/// parameter `free[k]`, and a step adds to it.
pub(crate) struct AdditiveSpace {
    free: Vec<usize>,
}

impl AdditiveSpace {
    /// `free` lists the parameters that may move.
    pub(crate) fn new(free: Vec<usize>) -> Self {
        Self { free }
    }
}

impl StepSpace for AdditiveSpace {
    fn dim(&self) -> usize {
        self.free.len()
    }

    fn storage(&self) -> &[usize] {
        &self.free
    }

    fn coordinate(&self, at: usize) -> Option<usize> {
        Some(at)
    }

    fn apply(&self, params: &mut [f64], saved: &[f64], step: &[f64]) {
        for (k, &i) in self.free.iter().enumerate() {
            params[i] = saved[k] + step[k];
        }
    }
}

/// The values of the stored parameters `storage` in `params`.
pub(crate) fn save(params: &[f64], storage: &[usize]) -> Vec<f64> {
    storage.iter().map(|&i| params[i]).collect()
}

/// Put `saved` back into the stored parameters `storage`.
pub(crate) fn restore(params: &mut [f64], storage: &[usize], saved: &[f64]) {
    for (&i, &v) in storage.iter().zip(saved) {
        params[i] = v;
    }
}

/// How large the numbers of a system are, for judging what a rounding of
/// them is worth (see [`PRECISION_ULPS`]).
pub(crate) struct Magnitudes<'a> {
    /// Per free coordinate of the step space: the size of the quantity it
    /// moves.
    pub(crate) columns: &'a mut dyn FnMut(&[f64], &mut [f64]),
    /// Per equation: `Σ|∂f/∂q|·|q|` over everything the equation touches,
    /// held or free.
    pub(crate) rows: &'a mut dyn FnMut(&[f64], &mut [f64]),
    /// The unit the equations are measured in, at most one: the tolerance
    /// applies to `residual / unit`. A family whose equations are all
    /// lengths passes the size of a component smaller than one unit, so
    /// that the tolerance is relative to it; one passes 1 otherwise. A
    /// family whose equations are of several kinds (lengths, and pure
    /// numbers such as angles) passes one each.
    pub(crate) unit: Units<'a>,
    /// The free coordinates a single step may take only so far, as
    /// `(coordinate, distance)` (see [`within_limits`]).
    pub(crate) limits: &'a [(usize, f64)],
}

/// The unit each equation is measured in (see [`Magnitudes::unit`]).
#[derive(Debug, Clone, Copy)]
pub(crate) enum Units<'a> {
    /// The same for every equation.
    All(f64),
    /// One for each equation.
    Each(&'a [f64]),
}

impl Units<'_> {
    /// That of equation `i`.
    pub(crate) fn of(&self, i: usize) -> f64 {
        match self {
            Units::All(unit) => *unit,
            Units::Each(units) => units[i],
        }
    }
}

/// The fraction of `step` that takes no coordinate of `limits` further than
/// its distance: one when the whole step does not.
///
/// The limited coordinates are angles a point turns by. The linear model
/// has nothing to say about a turn of more than about a radian, and where
/// the point hardly moves along the only direction that is asked of it —
/// at the top of its circle, with its height given — the model asks for
/// tens of thousands of turns, which lands anywhere on the circle and
/// leaves an angle that has lost half its digits. The step is shortened as
/// a whole, which keeps its direction, one that lowers the model.
pub(crate) fn within_limits(step: &[f64], limits: &[(usize, f64)]) -> f64 {
    limits
        .iter()
        .map(|&(k, most)| most / step[k].abs())
        .fold(1.0, f64::min)
}

/// The weight of an equation whose terms have magnitude `size`: `unit`,
/// unless the tolerance is finer than those terms resolve, in which case
/// the equation is measured in units of that resolution instead. One
/// rounding of the terms is worth `ε·size`; the weight is
/// `PRECISION_ULPS·ε·size / tolerance` once that exceeds `unit`.
pub(crate) fn weight_of(size: f64, tolerance: f64, unit: f64) -> f64 {
    let weight = PRECISION_ULPS * f64::EPSILON * size / tolerance;
    // A tolerance of zero, or a size that is not a number, weighs nothing.
    if weight.is_finite() {
        weight.max(unit)
    } else {
        unit
    }
}

/// Move residuals weighted by `old` onto the weights `new`.
fn reweigh(f: &mut [f64], old: &[f64], new: &[f64]) {
    for ((fi, old), new) in f.iter_mut().zip(old).zip(new) {
        *fi = *fi * old / new;
    }
}

/// The weights from the Jacobian the loop has just built: `size` is taken
/// over the free columns only, from rows the loop needs anyway, so an
/// ordinary solve pays nothing for it. (What the held columns add is found
/// by [`fresh_weights`] if the solve turns out to need it.) Returns
/// whether any weight is not one.
fn weights_from_rows(
    weights: &mut [f64],
    j: &SparseJacobian,
    column: &[f64],
    tolerance: f64,
    units: Units<'_>,
) -> bool {
    let mut any = false;
    for (i, (weight, row)) in weights.iter_mut().zip(j.rows()).enumerate() {
        let size: f64 = row.map(|(col, v)| v.abs() * column[col]).sum();
        *weight = weight_of(size, tolerance, units.of(i));
        any |= *weight != 1.0;
    }
    any
}

/// The weights at `params`, from the full magnitudes of the `n_eq`
/// equations.
fn weights_at(
    n_eq: usize,
    params: &[f64],
    magnitudes: &mut Magnitudes<'_>,
    tolerance: f64,
) -> Vec<f64> {
    let mut size = vec![0.0_f64; n_eq];
    (magnitudes.rows)(params, &mut size);
    let units = magnitudes.unit;
    size.iter()
        .enumerate()
        .map(|(i, s)| weight_of(*s, tolerance, units.of(i)))
        .collect()
}

/// The weights at `params` ([`weights_at`]) — if they differ enough from
/// `weights` to be worth another pass: some weight at least twice what it
/// was.
fn fresh_weights(
    weights: &[f64],
    params: &[f64],
    magnitudes: &mut Option<Magnitudes<'_>>,
    tolerance: f64,
) -> Option<Vec<f64>> {
    let magnitudes = magnitudes.as_mut()?;
    let fresh = weights_at(weights.len(), params, magnitudes, tolerance);
    fresh
        .iter()
        .zip(weights)
        .any(|(new, old)| *new >= 2.0 * old)
        .then_some(fresh)
}

/// Divide each residual by the weight of its equation.
fn weigh(f: &mut [f64], weights: &[f64]) {
    for (fi, weight) in f.iter_mut().zip(weights) {
        *fi /= weight;
    }
}

/// Divide each Jacobian row by the weight of its equation and multiply each
/// column by its scale ([`column_scales`]), which is returned.
fn weigh_jacobian(j: &mut SparseJacobian, weights: &[f64]) -> Vec<f64> {
    let scales = column_scales(j, weights);
    for (r, weight) in weights.iter().enumerate() {
        if *weight != 1.0 {
            for v in j.row_values_mut(r) {
                *v /= weight;
            }
        }
    }
    scale_columns(j, &scales);
    scales
}

/// Per column, the scale the step is computed in when the equations are
/// weighted.
///
/// Dividing a row by a weight of 1e7 divides its share of `JᵀJ` by 1e14. A
/// column that only such rows touch is left with entries of that size,
/// while the pivot threshold of the elimination is a small absolute number
/// sized for entries of order one: the column would read as singular. So
/// each column is scaled back up by the smallest weight among the rows
/// that touch it ([`scale_columns`]), the step is found in those scaled
/// coordinates, and scaled back before it is applied. A column touched by
/// an unweighted row has scale one.
fn column_scales(j: &SparseJacobian, weights: &[f64]) -> Vec<f64> {
    let mut scales = vec![f64::INFINITY; j.n_cols];
    for (row, weight) in j.rows().zip(weights) {
        for (col, _) in row {
            if *weight < scales[col] {
                scales[col] = *weight;
            }
        }
    }
    // A column no row touches is left alone.
    for scale in scales.iter_mut() {
        if !scale.is_finite() {
            *scale = 1.0;
        }
    }
    scales
}

/// Multiply each column of the Jacobian by its scale: the Jacobian with
/// respect to the scaled coordinates `y`, where the step is `h = scale·y`.
pub(crate) fn scale_columns(j: &mut SparseJacobian, scales: &[f64]) {
    for (v, &col) in j.vals.iter_mut().zip(&j.cols) {
        *v *= scales[col];
    }
}

/// The step in the parameters for a step `y`, which is in coordinates scaled
/// by `scales` when there are any.
fn unscaled<'y>(y: &'y [f64], scales: &Option<Vec<f64>>) -> Cow<'y, [f64]> {
    match scales {
        None => Cow::Borrowed(y),
        Some(scales) => y.iter().zip(scales).map(|(y, scale)| y * scale).collect(),
    }
}

/// RMS of the residuals as the equations state them, from the weighted
/// ones.
fn unweighted_rms(f: &[f64], weights: &[f64]) -> f64 {
    let sum: f64 = f
        .iter()
        .zip(weights)
        .map(|(fi, weight)| (fi * weight) * (fi * weight))
        .sum();
    (sum / f.len().max(1) as f64).sqrt()
}

/// The trust-region Newton loop over the free coordinates of `space`, with
/// an explicit Jacobian source.
///
/// With `magnitudes`, every equation is weighed by what its numbers can
/// resolve (see [`weight_of`]). Near the origin every weight is one, and
/// the weighting is skipped altogether. Far from it, an equation on
/// coordinates of a billion cannot be met to 1e-10, and neither should the
/// least-squares step trade the rounding of such an equation against one
/// that is exact: the weights put both in the same units, and a solve whose
/// equations are all as exact as their numbers allow ends as
/// [`SolveStatus::ConvergedToPrecision`].
pub(crate) fn newton_solve_in<F>(
    params: &mut [f64],
    space: &dyn StepSpace,
    n_eq: usize,
    mut eval_residuals: F,
    jacobian: Jacobian<'_>,
    mut magnitudes: Option<Magnitudes<'_>>,
    options: &CoreOptions,
) -> SolveResult
where
    F: FnMut(&[f64], &mut [f64]),
{
    let n_free = space.dim();
    let storage = space.storage();
    // The long steps below look at the stop as they go (`interrupted`).
    let _watched = options.stop.watched();

    if n_eq == 0 {
        return SolveResult {
            converged: true,
            residual: 0.0,
            iterations: 0,
            status: SolveStatus::Converged,
            satisfied_level: 0,
        };
    }

    // The loop measures the RMS residual.
    let tolerance = options.tolerance;

    // One per equation; `weighted` says whether any is not one. Until the
    // first Jacobian gives the precision of each equation, every weight is
    // the unit of the equations (see `Magnitudes::unit`).
    let units = magnitudes.as_ref().map_or(Units::All(1.0), |m| m.unit);
    let limits: &[(usize, f64)] = magnitudes.as_ref().map_or(&[], |m| m.limits);
    let mut weights: Vec<f64> = (0..n_eq).map(|i| units.of(i)).collect();
    let mut weighted = weights.iter().any(|&w| w != 1.0);

    if n_free == 0 {
        // Equations but nothing that may move: the state is what it is,
        // satisfied or not. Report which (0.1.0 called both converged).
        let f = eval_vec(&mut eval_residuals, params, n_eq);
        let residual = rms(&f);
        let nearly = options.rest_converges && within_in_units(&f, None, units, CONSIST_TOL);
        // Judged in the units of the equations and as far as their numbers
        // go: met as stated, met to the precision of the numbers, or unmet.
        let mut weighed = f;
        if let Some(magnitudes) = magnitudes.as_mut() {
            weigh(
                &mut weighed,
                &weights_at(n_eq, params, magnitudes, tolerance),
            );
        }
        let judged = rms(&weighed);
        let status = if judged < tolerance {
            if residual < tolerance {
                SolveStatus::Converged
            } else {
                SolveStatus::ConvergedToPrecision
            }
        } else if !residual.is_finite() {
            SolveStatus::Diverged
        } else if nearly {
            SolveStatus::ConvergedRedundant
        } else {
            SolveStatus::Stalled
        };
        return SolveResult {
            converged: status <= SolveStatus::ConvergedRedundant,
            residual,
            iterations: 0,
            status,
            satisfied_level: 0,
        };
    }

    // The state a failed solve is rolled back to.
    let initial = save(params, storage);
    // Why the loop stopped short of convergence. Only reported when the
    // final residual is not under the tolerance.
    let mut failure = SolveStatus::MaxIterations;

    let mut residual;
    let mut iters = 0;
    // The pattern is laid out once; every Jacobian rewrites its values.
    // What the steps of a large system are taken with, once one is: the
    // analysis of the pattern, the caller's if it keeps one.
    let own = Analysis::new();
    let (mut j, mut analytic, symbolic) = match jacobian {
        Jacobian::FiniteDifference => (SparseJacobian::dense(n_eq, n_free), None, &own),
        Jacobian::Analytic {
            pattern,
            build,
            analysis,
        } => (pattern, Some(build), analysis.unwrap_or(&own)),
    };
    debug_assert_eq!(j.n_rows(), n_eq);
    debug_assert_eq!(j.n_cols, n_free);
    let mut differentiate = |params: &[f64], eval_residuals: &mut F, j: &mut SparseJacobian| {
        if let Some(build) = analytic.as_mut() {
            j.vals.fill(0.0);
            build(params, j);
        } else {
            let mut dense = vec![vec![0.0_f64; n_free]; n_eq];
            numerical_jacobian_into(params, storage, n_eq, eval_residuals, &mut dense);
            j.copy_from_dense(&dense);
        }
    };

    // The residual vector at the current iterate (weighted, once there are
    // weights). An accepted trial step hands its residuals over, so each
    // point is evaluated once.
    let mut f = eval_vec(&mut eval_residuals, params, n_eq);
    if weighted {
        weigh(&mut f, &weights);
    }

    // The weights are taken from the first Jacobian and then held while the
    // loop runs, so that the residuals it compares are in the same units.
    // If it ends without converging, the geometry may have travelled to
    // where its numbers are larger than they were at the start, or the
    // held parameters may be the large ones; the weights are then taken
    // afresh, in full, and the loop goes on from where it stands.
    let mut primed = false;
    let mut reweighs = 0;

    // How far a step may go: by Powell's dogleg, and, if that runs out of
    // iterations, by Levenberg–Marquardt damping, from the start again and
    // with as many iterations (see [`Control`]). Where the dogleg came to is
    // kept, and is the answer if the damped steps end further from a
    // solution. Asked for (`damped_whole`), by damping alone.
    let mut control = if options.damped_whole {
        Control::DAMPED
    } else {
        Control::DOGLEG
    };
    let mut pass_iterations = 0;
    let mut dogleg_end: Option<End> = None;
    loop {
        while pass_iterations < options.max_iterations {
            residual = rms(&f);
            if residual < tolerance {
                break;
            }
            if options.stop.is_stopped() {
                failure = SolveStatus::Interrupted;
                break;
            }
            if !residual.is_finite() {
                failure = SolveStatus::Diverged;
                break;
            }

            differentiate(params, &mut eval_residuals, &mut j);
            if !primed {
                primed = true;
                if let Some(magnitudes) = magnitudes.as_mut() {
                    let mut column = vec![0.0_f64; n_free];
                    (magnitudes.columns)(params, &mut column);
                    let before = weighted.then(|| weights.clone());
                    weighted = weights_from_rows(&mut weights, &j, &column, tolerance, units);
                    match &before {
                        Some(before) => reweigh(&mut f, before, &weights),
                        None if weighted => weigh(&mut f, &weights),
                        None => {}
                    }
                    if rms(&f) < tolerance {
                        break;
                    }
                }
            }
            let scales = weighted.then(|| weigh_jacobian(&mut j, &weights));

            // The linear model f + J·h at this iterate, and a step from it
            // that the control bounds. A trial that gains nothing is undone
            // and the next one is shorter: for the dogleg, closer to the
            // steepest-descent direction, and the model is not rebuilt for
            // it. (With weights, the model, its steps and their bounds are in
            // the scaled coordinates.)
            let saved = save(params, storage);
            let sparse = symbolic.get_or_init(|| sparse_step::analyse(&j));
            control.begin(&j);
            let model = LinearModel::new(&j, &f, sparse.as_ref(), options, control);
            // The residuals of the trial step that was accepted, if one was.
            let mut accepted: Option<Vec<f64>> = None;
            for _ in 0..control.attempts() {
                let Some(mut step) = model.step(control) else {
                    break;
                };
                if !limits.is_empty() {
                    let fraction = within_limits(&unscaled(&step, &scales), limits);
                    if fraction < 1.0 {
                        step.iter_mut().for_each(|h| *h *= fraction);
                    }
                }
                let length = norm(&step);
                space.apply(params, &saved, &unscaled(&step, &scales));
                let mut f_new = eval_vec(&mut eval_residuals, params, n_eq);
                if weighted {
                    weigh(&mut f_new, &weights);
                }
                let gain = model.gain(&step, &f_new);
                control.judge(gain, length);
                if gt(gain, 0.0) {
                    accepted = Some(f_new);
                    break;
                }
            }
            let stuck = model.failure();
            match accepted {
                Some(f_new) => f = f_new,
                None => {
                    // No step of any length lowered the residual: put the
                    // iterate back and stop — the next iteration would
                    // rebuild the same model. (Or the step was called off
                    // while it was being worked out.)
                    restore(params, storage, &saved);
                    failure = if options.stop.is_stopped() {
                        SolveStatus::Interrupted
                    } else {
                        stuck
                    };
                    break;
                }
            }

            iters += 1;
            pass_iterations += 1;
        }

        residual = rms(&f);
        if residual.is_finite() && residual >= tolerance && reweighs < REWEIGH_PASSES {
            if let Some(fresh) = fresh_weights(&weights, params, &mut magnitudes, tolerance) {
                reweighs += 1;
                weights = fresh;
                weighted = true;
                primed = true;
                f = eval_vec(&mut eval_residuals, params, n_eq);
                weigh(&mut f, &weights);
                control = control.afresh();
                failure = SolveStatus::MaxIterations;
                continue;
            }
        }
        if residual >= tolerance
            && failure == SolveStatus::MaxIterations
            && options.max_iterations > 0
            && options.damped_retry
            && dogleg_end.is_none()
            && matches!(control, Control::Dogleg { .. })
        {
            // The dogleg ran out of iterations, going down slowly where it
            // went. The damped steps go their own way from the start, with
            // the weights the dogleg started with.
            dogleg_end = Some(End {
                stored: save(params, storage),
                f,
                weights,
                weighted,
                failure,
            });
            restore(params, storage, &initial);
            weights = (0..n_eq).map(|i| units.of(i)).collect();
            weighted = weights.iter().any(|&w| w != 1.0);
            f = eval_vec(&mut eval_residuals, params, n_eq);
            if weighted {
                weigh(&mut f, &weights);
            }
            primed = false;
            reweighs = 0;
            pass_iterations = 0;
            control = Control::DAMPED;
            continue;
        }
        break;
    }

    // Of a dogleg and damped steps that both failed, the end nearer to a
    // solution, by the equations as stated. Damped steps that came to rest
    // where redundant equations disagree a little have converged: the dogleg
    // can still be creeping there, a part in ten thousand an iteration.
    if let Some(end) = dogleg_end {
        let stated = |f: &[f64], weights: &[f64], weighted: bool| {
            if weighted {
                unweighted_rms(f, weights)
            } else {
                rms(f)
            }
        };
        let rest = options.rest_converges
            && redundant_rest(failure, &f, weighted.then_some(&weights[..]), units);
        let converged = rms(&f) < tolerance || rest;
        let nearer = stated(&f, &weights, weighted) < stated(&end.f, &end.weights, end.weighted);
        if !converged && !nearer {
            restore(params, storage, &end.stored);
            (f, weights, weighted, failure) = (end.f, end.weights, end.weighted, end.failure);
        }
    }

    // `f` belongs to the iterate the loop left: an accepted step handed its
    // residuals over, and a rejected one was put back.
    let mut f_final = f;
    residual = rms(&f_final);

    // Convergence polish: the loop stops at the first iterate under the
    // tolerance, which is path-dependent at that scale. Strictly improving
    // steps of the unregularised normal equations nail nonzero exactly
    // representable fixed points to machine zero (half-ulp absorption),
    // which keeps serialized floats from depending on the path. A target of
    // zero has no such window and ends on a sub-noise power-of-two ladder
    // (measured: 2^-110) instead; the representation last mile for those is
    // the persistence zero band in a host's write-back. Hence the
    // bounded run.
    //
    // The Jacobian is built and the normal equations factored once (a chord
    // iteration): the iterate has already converged, so the Jacobian barely
    // moves between the steps, and each further one costs a
    // back-substitution instead of a Jacobian and a factorisation.
    if residual > 0.0 && residual < tolerance && options.polish_steps > 0 {
        differentiate(params, &mut eval_residuals, &mut j);
        let scales = weighted.then(|| weigh_jacobian(&mut j, &weights));
        // Where most rows can be taken out, the shortest step is the cheaper
        // one, and there is one whether or not the system is singular.
        let sparse = symbolic.get_or_init(|| sparse_step::analyse(&j));
        let sparse = sparse.as_ref().and_then(|sparse| Steps::new(sparse, &j));
        let own = (!options.polish_singular && sparse.is_none())
            .then(|| own_columns(&j))
            .flatten();
        // A singular system (rank-deficient or under-constrained) has no
        // such step otherwise and is not polished, unless the family asks for
        // the regularised one there (toward its minimum-norm correction).
        let factors = if own.is_some() || sparse.is_some() {
            None
        } else {
            let (normal, _) = j.normal_equations(&f_final);
            let regularised = options.polish_singular.then(|| {
                let mut normal = normal.clone();
                normal.add_diagonal(options.lambda);
                normal
            });
            LuFactors::factor(normal).or_else(|| regularised.and_then(LuFactors::factor))
        };
        let correction = |f: &[f64]| match (&sparse, &own, &factors) {
            (Some(sparse), ..) => sparse.step(f),
            (_, Some(own), _) => step_without(&j, f, own),
            (.., Some(factors)) => Some(factors.solve(&mut j.descent(f))),
            _ => None,
        };
        let mut steps = 0;
        while residual > 0.0 && steps < options.polish_steps {
            let Some(delta) = correction(&f_final).filter(|d| d.iter().all(|v| v.is_finite()))
            else {
                break;
            };
            let saved = save(params, storage);
            space.apply(params, &saved, &unscaled(&delta, &scales));
            let mut f_polish = eval_vec(&mut eval_residuals, params, n_eq);
            if weighted {
                weigh(&mut f_polish, &weights);
            }
            let residual_polish = rms(&f_polish);
            if residual_polish < residual {
                residual = residual_polish;
                f_final = f_polish;
                steps += 1;
            } else {
                // Worsened (or NaN, or no strict gain): not taken.
                restore(params, storage, &saved);
                break;
            }
        }
    }

    // What is reported is the residual of the equations as stated.
    let stated = if weighted {
        unweighted_rms(&f_final, &weights)
    } else {
        residual
    };
    let status = if residual < tolerance {
        if stated < tolerance {
            SolveStatus::Converged
        } else {
            SolveStatus::ConvergedToPrecision
        }
    } else if !residual.is_finite() {
        SolveStatus::Diverged
    } else if options.rest_converges
        && redundant_rest(failure, &f_final, weighted.then_some(&weights[..]), units)
    {
        SolveStatus::ConvergedRedundant
    } else {
        failure
    };
    let converged = status <= SolveStatus::ConvergedRedundant;
    residual = stated;
    if let Some(left) = &options.left {
        if converged {
            left.forget(storage);
        } else if options.on_failure == FailurePolicy::Restore {
            left.note(storage, params);
        }
    }
    if !converged && options.on_failure == FailurePolicy::Restore {
        restore(params, storage, &initial);
        residual = rms(&eval_vec(&mut eval_residuals, params, n_eq));
    }

    SolveResult {
        converged,
        residual,
        iterations: iters,
        status,
        satisfied_level: 0,
    }
}

/// Whether every residual of `f`, divided by `weights` where it was, is at
/// most `most` in the unit of its equation: the precision of its numbers
/// excuses none of it (see [`SolveStatus::ConvergedRedundant`]).
fn within_in_units(f: &[f64], weights: Option<&[f64]>, units: Units<'_>, most: f64) -> bool {
    f.iter().enumerate().all(|(i, v)| {
        let stated = weights.map_or(*v, |w| v * w[i]);
        (stated / units.of(i)).abs() <= most
    })
}

/// Whether a solve that ended for `failure` with the residuals `f` (divided
/// by `weights` where it was) came to rest where redundant equations
/// disagree by no more than the diagnosis takes for no conflict
/// ([`SolveStatus::ConvergedRedundant`]). Where no step lowers what is left,
/// the equations left are not independent (`Jᵀf` is nothing while `f` is
/// not): redundant ones that do not quite agree.
fn redundant_rest(
    failure: SolveStatus,
    f: &[f64],
    weights: Option<&[f64]>,
    units: Units<'_>,
) -> bool {
    failure == SolveStatus::Stalled && within_in_units(f, weights, units, PARTIAL_TOL)
}

pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

pub(crate) fn norm(v: &[f64]) -> f64 {
    dot(v, v).sqrt()
}

/// The largest magnitude in `v`; zero when it is empty.
pub(crate) fn largest(v: &[f64]) -> f64 {
    v.iter().fold(0.0_f64, |m, v| m.max(v.abs()))
}

/// Divides a row by its largest entry, when it has one that is not zero, and
/// returns that: rows in mm and rows in radians are then of a size.
pub(crate) fn equilibrate(row: &mut [f64]) -> f64 {
    let scale = largest(row);
    if scale > 0.0 {
        for v in row {
            *v /= scale;
        }
    }
    scale
}

/// Takes the component along the unit vector `u` out of `v`.
pub(crate) fn take_out(v: &mut [f64], u: &[f64]) {
    let along = dot(v, u);
    for (a, b) in v.iter_mut().zip(u) {
        *a -= along * b;
    }
}

/// `v` less its components along the orthonormal `basis`, in two passes (the
/// second takes out what rounding left of the first).
pub(crate) fn reject(mut v: Vec<f64>, basis: &[Vec<f64>]) -> Vec<f64> {
    for _ in 0..2 {
        for u in basis {
            take_out(&mut v, u);
        }
    }
    v
}

/// Columns whose remaining norm falls to this fraction of the largest
/// column norm or below end the rank of a [`min_norm_step`]: such a
/// direction is too weakly determined to step along.
pub(crate) const STEP_RCOND: f64 = 1e-12;

/// When the smallest pivot of the factored normal equations falls below
/// this fraction of the largest, the Gauss–Newton step is taken from
/// [`min_norm_step`] instead. The normal equations square the condition
/// number, so at this ratio they have lost about half the digits (rank
/// deficiency, or a direction as weakly determined as the side of a
/// needle-thin triangle).
pub(crate) const QR_TRIGGER: f64 = 1e-8;

/// Whether `j` has fewer rows with an entry than columns, so that `JᵀJ` is
/// singular.
fn has_fewer_rows_than_columns(j: &SparseJacobian) -> bool {
    (0..j.n_rows())
        .filter(|&r| !j.row_cols(r).is_empty())
        .count()
        < j.n_cols
}

/// The Gauss–Newton step `h` of `J·h ≈ −f`: from the normal equations
/// `(JᵀJ + λI)·h = −Jᵀf` while they are well conditioned (the fast path),
/// otherwise from a rank-truncated QR of `J` (see [`QR_TRIGGER`]). `λ` is
/// zero except for the rigid-pose family.
fn gauss_newton_step(j: &SparseJacobian, f: &[f64], lambda: f64) -> Option<Vec<f64>> {
    if lambda == 0.0 && has_fewer_rows_than_columns(j) {
        // The normal equations are singular, whatever the numbers are.
        return min_norm_step(j, f);
    }
    let (mut a, mut b) = j.normal_equations(f);
    a.add_diagonal(lambda);
    match LuFactors::factor(a) {
        Some(factors) if factors.pivot_ratio() >= QR_TRIGGER => Some(factors.solve(&mut b)),
        _ => min_norm_step(j, f),
    }
}

/// Apply the Householder reflector `I − 2·v·vᵀ / (vᵀv)` to `x`.
fn reflect(x: &mut [f64], v: &[f64], v_norm2: f64) {
    let beta = 2.0 * dot(x, v) / v_norm2;
    for (xi, vi) in x.iter_mut().zip(v) {
        *xi -= beta * vi;
    }
}

/// The reflector that takes `x` to `(α, 0, …, 0)`: returns `(v, vᵀv, α)`,
/// with the sign of `α` chosen against `x[0]` so that no cancellation
/// occurs. `None` for a zero `x`.
fn householder(x: &[f64]) -> Option<(Vec<f64>, f64, f64)> {
    let sigma = norm(x);
    if !gt(sigma, 0.0) {
        return None;
    }
    let alpha = if x[0] > 0.0 { -sigma } else { sigma };
    let mut v = x.to_vec();
    v[0] -= alpha;
    let v_norm2 = dot(&v, &v);
    Some((v, v_norm2, alpha))
}

/// The minimum-norm least-squares solution of `J·h = −f`, by a complete
/// orthogonal decomposition (as LAPACK's `xGELSY`): a column-pivoted
/// Householder QR of `J` decides the rank — columns are taken while the
/// remaining norm exceeds [`STEP_RCOND`] times the largest — and, when that
/// rank is short of the column count, a second QR of the leading rows of
/// `R` gives the shortest of the solutions. Nothing is squared, so the step
/// is as accurate as `κ(J)` allows rather than `κ(J)²`.
///
/// `None` when `J` has no column above the threshold. A `J` or `f` that is
/// not finite gives a step of NaN, for the caller to report.
pub(crate) fn min_norm_step(j: &SparseJacobian, f: &[f64]) -> Option<Vec<f64>> {
    let n = j.n_cols;
    if f.iter().any(|v| !v.is_finite()) || j.vals.iter().any(|v| !v.is_finite()) {
        return Some(vec![f64::NAN; n]);
    }
    if let Some(step) = own_columns(j).and_then(|own| step_without(j, f, &own)) {
        return Some(step);
    }
    // Only the rows with an entry. A row of zeros moves no solution,
    // whatever its residual, and the cost of the QR is in its rows: a 2D
    // component solved over alias classes lays out the rows its classes
    // absorb empty, and on forty braced rectangles (602 rows, 40 of them
    // with entries, 80 columns) those took a millisecond of every step.
    let rows: Vec<usize> = (0..j.n_rows())
        .filter(|&r| j.row(r).next().is_some())
        .collect();
    let m = rows.len();
    // The columns of J over those rows, so that the reflectors run over
    // contiguous memory.
    let mut cols = vec![vec![0.0_f64; m]; n];
    for (i, &r) in rows.iter().enumerate() {
        for (c, v) in j.row(r) {
            cols[c][i] += v;
        }
    }
    min_norm_dense(cols, rows.iter().map(|&r| -f[r]).collect())
}

/// [`min_norm_step`] of the dense `rows` over `n` columns.
fn min_norm_of(rows: &[Vec<f64>], n: usize, f: &[f64]) -> Option<Vec<f64>> {
    let cols = (0..n).map(|c| rows.iter().map(|row| row[c]).collect());
    min_norm_dense(cols.collect(), f.iter().map(|v| -v).collect())
}

/// The minimum-norm least-squares solution of `J·h = b`, given the columns of
/// `J`: see [`min_norm_step`].
fn min_norm_dense(mut cols: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let (m, n) = (b.len(), cols.len());
    let mut perm: Vec<usize> = (0..n).collect();
    // Remaining column norms, downdated as rows are eliminated and taken
    // afresh where the downdate has cancelled too far (as LAPACK does).
    let mut norms: Vec<f64> = cols.iter().map(|c| norm(c)).collect();
    let mut exact = norms.clone();
    let largest = norms.iter().fold(0.0_f64, |a, &b| a.max(b));
    if !gt(largest, 0.0) {
        return None;
    }
    let mut rank = 0;
    for k in 0..m.min(n) {
        // Each column costs as much as the rows below it times the columns
        // after it: on a large system the whole takes a minute (C-65).
        if interrupted() {
            return None;
        }
        let p = (k..n)
            .max_by(|&a, &c| norms[a].total_cmp(&norms[c]))
            .expect("k < n");
        cols.swap(k, p);
        perm.swap(k, p);
        norms.swap(k, p);
        exact.swap(k, p);
        let Some((v, v_norm2, alpha)) = householder(&cols[k][k..]) else {
            break;
        };
        if !gt(alpha.abs(), STEP_RCOND * largest) {
            break;
        }
        for col in cols[k + 1..].iter_mut() {
            reflect(&mut col[k..], &v, v_norm2);
        }
        reflect(&mut b[k..], &v, v_norm2);
        cols[k][k] = alpha;
        for x in cols[k][k + 1..].iter_mut() {
            *x = 0.0;
        }
        for j in k + 1..n {
            if norms[j] > 0.0 {
                let t = cols[j][k] / norms[j];
                let shrink = (1.0 - t * t).max(0.0);
                if shrink * (norms[j] / exact[j]).powi(2) <= f64::EPSILON.sqrt() {
                    norms[j] = norm(&cols[j][k + 1..]);
                    exact[j] = norms[j];
                } else {
                    norms[j] *= shrink.sqrt();
                }
            }
        }
        rank += 1;
    }
    if rank == 0 {
        return None;
    }
    // R = [R11 R12] in the first `rank` rows: R[i][j] = cols[j][i], j ≥ i.
    let c = &b[..rank];
    let mut y = vec![0.0_f64; n];
    if rank == n {
        for i in (0..n).rev() {
            let mut s = c[i];
            for j in i + 1..n {
                s -= cols[j][i] * y[j];
            }
            y[i] = s / cols[i][i];
        }
    } else {
        // Rᵀ (n × rank) = Z·[T; 0]: the columns of Rᵀ are the rows of R.
        let mut rt: Vec<Vec<f64>> = (0..rank)
            .map(|i| {
                (0..n)
                    .map(|j| if j >= i { cols[j][i] } else { 0.0 })
                    .collect()
            })
            .collect();
        let mut reflectors = Vec::with_capacity(rank);
        for i in 0..rank {
            if interrupted() {
                return None;
            }
            let (v, v_norm2, alpha) = householder(&rt[i][i..])?;
            for col in rt[i + 1..].iter_mut() {
                reflect(&mut col[i..], &v, v_norm2);
            }
            rt[i][i] = alpha;
            reflectors.push((v, v_norm2));
        }
        // R = [Tᵀ 0]·Zᵀ, so R·y = c is Tᵀ·w = c with y = Z·[w; 0]; T[j][i]
        // (j ≤ i) is rt[i][j].
        let mut w = vec![0.0_f64; rank];
        for i in 0..rank {
            let mut s = c[i];
            for j in 0..i {
                s -= rt[i][j] * w[j];
            }
            w[i] = s / rt[i][i];
        }
        y[..rank].copy_from_slice(&w);
        for (i, (v, v_norm2)) in reflectors.iter().enumerate().rev() {
            reflect(&mut y[i..], v, *v_norm2);
        }
    }
    let mut h = vec![0.0_f64; n];
    for (j, &p) in perm.iter().enumerate() {
        h[p] = y[j];
    }
    Some(h)
}

/// How many rows with a column to themselves make it worth to take them out of a
/// [`min_norm_step`], when they are also half of the columns.
const MANY_OWN: usize = 32;

/// How small the entry of a row in a column of its own may be next to its
/// largest, for the row to be met by that column.
const OWN_MIN: f64 = 0.1;

/// The rows that have a column no other row has, each with the one of those
/// its entry is largest in, as `(row, column, entry)`, in order; `None` when
/// they are too few to be worth it ([`MANY_OWN`]).
fn own_columns(j: &SparseJacobian) -> Option<Vec<(usize, usize, f64)>> {
    if j.n_rows() < MANY_OWN {
        return None;
    }
    let mut rows_of = vec![0usize; j.n_cols];
    for (&c, &v) in j.cols.iter().zip(&j.vals) {
        rows_of[c] += usize::from(v != 0.0);
    }
    let own: Vec<(usize, usize, f64)> = (0..j.n_rows())
        .filter_map(|r| {
            let largest = largest(j.row_values(r));
            let own = j.row(r).filter(|&(c, v)| v != 0.0 && rows_of[c] == 1);
            let (c, v) = own.max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))?;
            (v.abs() >= OWN_MIN * largest).then_some((r, c, v))
        })
        .collect();
    (own.len() >= MANY_OWN && 2 * own.len() >= j.n_cols).then_some(own)
}

/// [`min_norm_step`] of a system in which the rows `own` each have a column to
/// themselves ([`own_columns`]).
///
/// Such a row is met by its own column whatever the others do, so it asks
/// nothing of them: with `h` the other columns, its own is `e + D·h`. What is
/// left is to meet the other rows, `A·h = b`, by the `h` for which
/// `|h|² + |e + D·h|²` is least. That is a minimum-norm step again, in the
/// coordinates `y` of `h = h₀ + L⁻ᵀ·y`, where `L·Lᵀ = I + DᵀD` and `h₀` is
/// the least there is without the other rows. A rigid group of two hundred
/// lines has eight hundred columns, and four of them are left.
fn step_without(j: &SparseJacobian, f: &[f64], own: &[(usize, usize, f64)]) -> Option<Vec<f64>> {
    const OWN: usize = usize::MAX;
    let mut place = vec![0usize; j.n_cols];
    own.iter().for_each(|&(_, c, _)| place[c] = OWN);
    let others: Vec<usize> = (0..j.n_cols).filter(|&c| place[c] != OWN).collect();
    others.iter().enumerate().for_each(|(k, &c)| place[c] = k);
    let n = others.len();

    // The own columns as e + D·h, and I + DᵀD with −Dᵀe.
    let mut metric = vec![vec![0.0_f64; n]; n];
    (0..n).for_each(|k| metric[k][k] = 1.0);
    let mut h = vec![0.0_f64; n];
    let follow: Vec<(usize, f64, crate::system::SparseRow)> = own
        .iter()
        .map(|&(r, column, v)| {
            let e = -f[r] / v;
            let d: crate::system::SparseRow = j
                .row(r)
                .filter(|&(c, _)| place[c] != OWN)
                .map(|(c, entry)| (place[c], -entry / v))
                .collect();
            for &(a, da) in &d {
                h[a] -= da * e;
                for &(b, db) in &d {
                    metric[a][b] += da * db;
                }
            }
            (column, e, d)
        })
        .collect();
    // L, in place: the lower triangle.
    for k in 0..n {
        for i in 0..k {
            let s = dot(&metric[k][..i], &metric[i][..i]);
            metric[k][i] = (metric[k][i] - s) / metric[i][i];
        }
        let s = metric[k][k] - dot(&metric[k][..k], &metric[k][..k]);
        if !gt(s, 0.0) {
            return None;
        }
        metric[k][k] = s.sqrt();
    }
    // x = L⁻¹·x, and x = L⁻ᵀ·x.
    let forward = |x: &mut [f64]| {
        for k in 0..n {
            x[k] = (x[k] - dot(&metric[k][..k], &x[..k])) / metric[k][k];
        }
    };
    let back = |x: &mut [f64]| {
        for k in (0..n).rev() {
            x[k] /= metric[k][k];
            let xk = x[k];
            x[..k]
                .iter_mut()
                .zip(&metric[k])
                .for_each(|(v, l)| *v -= l * xk);
        }
    };
    forward(&mut h);
    back(&mut h);

    // The other rows in those coordinates.
    let mut is_own = vec![false; j.n_rows()];
    own.iter().for_each(|&(r, ..)| is_own[r] = true);
    let (mut rows, mut rest) = (Vec::new(), Vec::new());
    for r in (0..j.n_rows()).filter(|&r| !is_own[r] && j.row(r).next().is_some()) {
        let mut row = vec![0.0_f64; n];
        let entries = j.row(r).filter(|&(c, _)| place[c] != OWN);
        entries.for_each(|(c, v)| row[place[c]] += v);
        rest.push(f[r] + dot(&row, &h));
        forward(&mut row);
        rows.push(row);
    }
    if let Some(mut y) = min_norm_of(&rows, n, &rest) {
        back(&mut y);
        h.iter_mut().zip(y).for_each(|(h, y)| *h += y);
    }
    let mut step = vec![0.0_f64; j.n_cols];
    others.iter().zip(&h).for_each(|(&c, &v)| step[c] = v);
    for (column, e, d) in follow {
        step[column] = e + d.iter().map(|&(k, v)| v * h[k]).sum::<f64>();
    }
    Some(step)
}

/// How far a step may go.
#[derive(Debug, Clone, Copy)]
enum Control {
    /// Powell's dogleg inside a trust radius, which is unbounded until a step
    /// has been judged poor, so that a well-behaved solve is plain
    /// Gauss–Newton. A rejected trial costs a residual and no factorisation.
    Dogleg { radius: f64 },
    /// Levenberg–Marquardt: the step solves `(JᵀJ + μI)·h = −Jᵀf`. The damping
    /// `μ` starts at [`DAMPING_START`] of the largest entry on the diagonal
    /// of the first `JᵀJ` and then goes by Nielsen's rule: a good trial lowers
    /// it by up to three, a rejected one multiplies it by `grow`, which doubles
    /// at each rejection in a row. A rejected trial costs a factorisation.
    Damped { mu: f64, grow: f64 },
}

/// Over the largest entry on the diagonal of the first `JᵀJ`, the damping
/// the Levenberg–Marquardt steps start with (Madsen, Nielsen and Tingleff's
/// value for a start that may be far off). From 1e-6 to 10 it made no
/// difference to how many random linkages were solved (C-01, 2026-12-18).
const DAMPING_START: f64 = 1e-3;

/// Damped trials per iteration before the iterate is declared stationary.
/// The damping has grown by 2⁷⁸ after the twelfth rejection in a row.
const DAMPING_ATTEMPTS: usize = 12;

impl Control {
    const DOGLEG: Self = Self::Dogleg {
        radius: f64::INFINITY,
    };
    const DAMPED: Self = Self::Damped {
        mu: f64::NAN,
        grow: 2.0,
    };

    /// The same control as it starts out.
    fn afresh(self) -> Self {
        match self {
            Self::Dogleg { .. } => Self::DOGLEG,
            Self::Damped { .. } => Self::DAMPED,
        }
    }

    /// How many trials an iteration makes.
    fn attempts(self) -> usize {
        match self {
            Self::Dogleg { .. } => TRUST_ATTEMPTS,
            Self::Damped { .. } => DAMPING_ATTEMPTS,
        }
    }

    /// The damping set from the first Jacobian, if it is not yet.
    fn begin(&mut self, j: &SparseJacobian) {
        if let Self::Damped { mu, .. } = self {
            if mu.is_nan() {
                *mu = DAMPING_START * j.column_squares().into_iter().fold(0.0, f64::max);
            }
        }
    }

    /// Bound the next trial by how the last one did: its gain and length.
    fn judge(&mut self, gain: f64, length: f64) {
        match self {
            Self::Dogleg { radius } => {
                if gt(gain, TRUST_WIDEN_ABOVE) {
                    *radius = radius.max(TRUST_GROWTH * length);
                } else if !gt(gain, TRUST_NARROW_BELOW) {
                    *radius = 0.5 * radius.min(length);
                }
            }
            Self::Damped { mu, grow } => {
                if gt(gain, 0.0) {
                    *mu *= (1.0_f64 / 3.0).max(1.0 - (2.0 * gain - 1.0).powi(3));
                    *grow = 2.0;
                } else {
                    *mu *= *grow;
                    *grow *= 2.0;
                }
            }
        }
    }
}

/// Where a solve's dogleg ended, while the damped steps try from the start.
struct End {
    /// The stored parameters.
    stored: Vec<f64>,
    /// The residuals there, weighted if `weighted`.
    f: Vec<f64>,
    weights: Vec<f64>,
    weighted: bool,
    failure: SolveStatus,
}

/// The linear model `f + J·h` of the residuals around one iterate, with the
/// two steps a dogleg is drawn between, or what the damped steps are solved
/// from.
struct LinearModel<'a> {
    j: &'a SparseJacobian,
    f: &'a [f64],
    /// `‖f‖²`.
    cost: f64,
    /// `Jᵀf`: the squared residual falls fastest along `−g`.
    g: Vec<f64>,
    /// The Gauss–Newton step, scaled by the caller's step factor. `None` when
    /// there is none.
    newton: Option<Vec<f64>>,
    /// The Cauchy step: where the model is smallest along `−g`. `None` at a
    /// stationary point, where `g` vanishes.
    cauchy: Option<Vec<f64>>,
    /// Whether the normal equations gave something that is not a number.
    non_finite: bool,
    /// For damped steps: the analysis of a large pattern, whose sparse
    /// factor they are solved with, or else `JᵀJ`, factored whole.
    damped: Option<(Option<&'a Symbolic>, Option<Square>)>,
}

impl<'a> LinearModel<'a> {
    fn new(
        j: &'a SparseJacobian,
        f: &'a [f64],
        symbolic: Option<&'a Symbolic>,
        options: &CoreOptions,
        control: Control,
    ) -> Self {
        let g = j.transposed(f);
        if let Control::Damped { .. } = control {
            let normal = symbolic.is_none().then(|| j.normal_equations(f).0);
            return Self {
                j,
                f,
                cost: dot(f, f),
                non_finite: !g.iter().all(|v| v.is_finite()),
                g,
                newton: None,
                cauchy: None,
                damped: Some((symbolic, normal)),
            };
        }
        let jg = j.times(&g);
        let (g_sq, jg_sq) = (dot(&g, &g), dot(&jg, &jg));
        let cauchy = (gt(g_sq, 0.0) && gt(jg_sq, 0.0)).then(|| {
            let alpha = g_sq / jg_sq;
            g.iter().map(|gk| -alpha * gk).collect()
        });

        // (Not by the dense factorisations once the stop has come: on a
        // large system they take seconds to minutes, 76 s on one of 3071
        // columns, C-65. Nor ever past `DENSE_MOST` columns where there are
        // sparse steps, C-70: there what they got to is the step, and a
        // Jacobian that is not a number makes one that is not either, as the
        // dense factorisations would.)
        let steps = symbolic.and_then(|symbolic| Steps::new(symbolic, j));
        let solved = if symbolic.is_some() && j.n_cols > sparse_step::DENSE_MOST {
            steps
                .and_then(|steps| steps.toward(f))
                .map(|(h, _)| h)
                .or_else(|| {
                    let lost = j.vals.iter().any(|v| !v.is_finite());
                    lost.then(|| vec![f64::NAN; j.n_cols])
                })
        } else {
            steps
                .and_then(|steps| steps.step(f))
                .or_else(|| (!interrupted()).then(|| gauss_newton_step(j, f, options.lambda))?)
        };
        let non_finite = solved
            .as_ref()
            .is_some_and(|h| h.iter().any(|d| !d.is_finite()));
        let newton = solved
            .filter(|_| !non_finite)
            .map(|h| h.iter().map(|d| options.initial_step * d).collect());

        Self {
            j,
            f,
            cost: dot(f, f),
            g,
            newton,
            cauchy,
            non_finite,
            damped: None,
        }
    }

    /// The step the control allows. `None` when there is none to take.
    fn step(&self, control: Control) -> Option<Vec<f64>> {
        let step = match control {
            Control::Dogleg { radius } => self.dogleg(radius)?,
            Control::Damped { mu, .. } => self.damped(mu)?,
        };
        (step.iter().all(|d| d.is_finite()) && step.iter().any(|&d| d != 0.0)).then_some(step)
    }

    /// The step of `(JᵀJ + μI)·h = −Jᵀf`.
    fn damped(&self, mu: f64) -> Option<Vec<f64>> {
        let descent: Vec<f64> = self.g.iter().map(|v| -v).collect();
        match self.damped.as_ref()? {
            (Some(symbolic), _) => Some(Cholesky::factor(symbolic, self.j, mu)?.solve(&descent)),
            (None, Some(normal)) => {
                let mut a = normal.clone();
                a.add_diagonal(mu);
                Some(LuFactors::factor(a)?.solve(&mut { descent }))
            }
            (None, None) => None,
        }
    }

    /// The dogleg step of length at most `radius`: the Gauss–Newton step if
    /// it fits; otherwise the point where the path from the Cauchy step to
    /// the Gauss–Newton step leaves the radius, or, if even the Cauchy step
    /// is too long, a step of length `radius` straight down the gradient.
    fn dogleg(&self, radius: f64) -> Option<Vec<f64>> {
        Some(match (&self.newton, &self.cauchy) {
            (Some(newton), _) if norm(newton) <= radius => newton.clone(),
            (_, Some(cauchy)) if norm(cauchy) >= radius => {
                let scale = radius / norm(&self.g);
                self.g.iter().map(|gk| -scale * gk).collect()
            }
            (Some(newton), Some(cauchy)) => {
                // cauchy + β (newton − cauchy), with β such that the length
                // is the radius.
                let across: Vec<f64> = newton.iter().zip(cauchy).map(|(b, a)| b - a).collect();
                let (dd, ad, aa) = (
                    dot(&across, &across),
                    dot(cauchy, &across),
                    dot(cauchy, cauchy),
                );
                let root = (ad * ad + dd * (radius * radius - aa)).max(0.0).sqrt();
                let beta = if ad <= 0.0 {
                    (-ad + root) / dd
                } else {
                    (radius * radius - aa) / (ad + root)
                };
                cauchy
                    .iter()
                    .zip(&across)
                    .map(|(a, d)| a + beta * d)
                    .collect()
            }
            (Some(newton), None) => {
                let scale = radius / norm(newton);
                newton.iter().map(|b| scale * b).collect()
            }
            (None, Some(cauchy)) => cauchy.clone(),
            (None, None) => return None,
        })
    }

    /// The gain of a step: the reduction of the squared residual it
    /// achieved, over the reduction `‖f‖² − ‖f + J·h‖²` the model promised.
    /// Negative when the model promised nothing or a number went missing.
    fn gain(&self, step: &[f64], f_new: &[f64]) -> f64 {
        let modelled: f64 = self
            .j
            .rows()
            .zip(self.f)
            .map(|(row, fi)| {
                let jh: f64 = row.map(|(col, v)| v * step[col]).sum();
                let r = fi + jh;
                r * r
            })
            .sum();
        let promised = self.cost - modelled;
        let achieved = self.cost - dot(f_new, f_new);
        if gt(promised, 0.0) && achieved.is_finite() {
            achieved / promised
        } else {
            -1.0
        }
    }

    /// Why no step could be accepted from this iterate.
    fn failure(&self) -> SolveStatus {
        if self.non_finite {
            SolveStatus::Diverged
        } else if self.damped.is_none()
            && self.newton.is_none()
            && self.cauchy.is_none()
            && gt(dot(&self.g, &self.g), 0.0)
        {
            // A gradient, and still no step: the linear algebra failed.
            SolveStatus::Singular
        } else {
            SolveStatus::Stalled
        }
    }
}

fn eval_vec<F>(eval: &mut F, params: &[f64], n_eq: usize) -> Vec<f64>
where
    F: FnMut(&[f64], &mut [f64]),
{
    let mut f = vec![0.0_f64; n_eq];
    eval(params, &mut f);
    f
}

/// The spacing of floats near a parameter, in units of which a
/// finite-difference step is kept at least this wide.
const FD_MIN_ULPS: f64 = 4096.0;

/// The finite-difference step for a parameter of value `x`: [`FD_H`], widened
/// for a parameter so large that `FD_H` is only a few float spacings there
/// (beyond about 1e5), where a difference taken with it would be rounding
/// noise. The step is deliberately not made relative to `x`: geometry far
/// from the origin is no larger for it, and a step that grows with the
/// offset soon exceeds the features it is meant to resolve. Nor does it
/// shrink for small geometry, which it cannot know about: a caller whose
/// features are below about 1e-4 needs analytic rows.
pub(crate) fn fd_step(x: f64) -> f64 {
    FD_H.max(FD_MIN_ULPS * f64::EPSILON * x.abs())
}

/// Jacobian `j[row][col] = ∂F_row / ∂x_col` by central finite differences,
/// one parameter column at a time, written into the caller's buffer.
pub(crate) fn numerical_jacobian_into<F>(
    params: &[f64],
    free_params: &[usize],
    n_eq: usize,
    eval_residuals: &mut F,
    out: &mut [Vec<f64>],
) where
    F: FnMut(&[f64], &mut [f64]),
{
    let mut p = params.to_vec();

    for (col, &gi) in free_params.iter().enumerate() {
        let orig = p[gi];
        let h = fd_step(orig);

        p[gi] = orig + h;
        let above = p[gi];
        let f_plus = eval_vec(eval_residuals, &p, n_eq);

        p[gi] = orig - h;
        let below = p[gi];
        let f_minus = eval_vec(eval_residuals, &p, n_eq);

        p[gi] = orig;

        // Divide by the step that was actually taken.
        let taken = above - below;
        for (row, o) in out.iter_mut().enumerate() {
            o[col] = (f_plus[row] - f_minus[row]) / taken;
        }
    }
}

/// The rank of `rows`, by Householder QR of them taken as columns, the largest
/// left first (Golub & Van Loan, Alg. 5.4.1): what the tests hold
/// [`crate::elimination`] to. Nothing is what is no larger than `rel_tol` of the
/// largest of them.
#[cfg(test)]
pub(crate) fn rank_of(rows: &[Vec<f64>], rel_tol: f64) -> usize {
    let mut left = rows.to_vec();
    let largest = left.iter().map(|row| norm(row)).fold(0.0, f64::max);
    let n = rows.first().map_or(0, Vec::len);
    for k in 0..rows.len().min(n) {
        let size = |row: &Vec<f64>| norm(&row[k..]);
        let next = (k..left.len()).max_by(|&a, &b| size(&left[a]).total_cmp(&size(&left[b])));
        left.swap(k, next.expect("rows left"));
        let alpha = size(&left[k]);
        if alpha <= rel_tol * largest {
            return k;
        }
        // The reflection that leaves it in column k alone.
        let mut v = left[k][k..].to_vec();
        v[0] += alpha.copysign(v[0]);
        let vv = dot(&v, &v);
        for row in &mut left[k + 1..] {
            let by = 2.0 * dot(&row[k..], &v) / vv;
            row[k..].iter_mut().zip(&v).for_each(|(x, v)| *x -= by * v);
        }
    }
    rows.len().min(n)
}

/// The normal-equation pair `A = JᵀJ` (n×n) and `b = Jᵀ(−F)`, over dense
/// rows: what the tests hold [`SparseJacobian::normal_equations`] to.
///
/// A constraint row touches a handful of parameters, so `J` is mostly
/// zeros even in its dense storage. Only the non-zero entries of each row
/// are visited: the products that are skipped are exact zeros, so every sum
/// accumulates the same terms in the same order as the plain triple loop
/// and the result is bitwise identical — at a cost proportional to the
/// squared row density instead of `n²` per row.
#[cfg(test)]
pub(crate) fn normal_equations(j: &[Vec<f64>], f: &[f64], n: usize) -> (Vec<Vec<f64>>, Vec<f64>) {
    let mut a = vec![vec![0.0_f64; n]; n];
    let mut b = vec![0.0_f64; n];
    let mut nonzero: Vec<usize> = Vec::new();

    for (row, &fi) in j.iter().zip(f) {
        nonzero.clear();
        nonzero.extend((0..n).filter(|&col| row[col] != 0.0));
        for &col in &nonzero {
            b[col] -= row[col] * fi;
            for &k in &nonzero {
                a[col][k] += row[col] * row[k];
            }
        }
    }
    (a, b)
}

impl SparseJacobian {
    /// The normal-equation pair `A = JᵀJ` and `b = Jᵀ(−F)`: the sums of
    /// [`normal_equations`], term for term and in the same order, at a cost
    /// of the squared entries of each row and nothing per empty column.
    pub(crate) fn normal_equations(&self, f: &[f64]) -> (Square, Vec<f64>) {
        let n = self.n_cols;
        let mut a = Square::zeros(n);
        let mut b = vec![0.0_f64; n];
        let mut nonzero: Vec<(usize, f64)> = Vec::new();

        for (r, &fi) in f.iter().enumerate() {
            nonzero.clear();
            nonzero.extend(self.row(r));
            for &(col, v) in &nonzero {
                b[col] -= v * fi;
                let a_col = a.row_mut(col);
                for &(k, w) in &nonzero {
                    a_col[k] += v * w;
                }
            }
        }
        (a, b)
    }
}

/// Gaussian elimination with partial pivoting; `None` when a pivot falls
/// below [`PIVOT_TOL`] (singular system). The reference the tests hold
/// [`LuFactors`] to.
///
/// Non-finite input does not panic: a NaN entry is picked as the pivot (it
/// orders above every finite magnitude) and propagates into the result,
/// which the caller checks for finiteness.
#[cfg(test)]
pub(crate) fn gaussian_elimination(a: &mut [Vec<f64>], b: &mut [f64]) -> Option<Vec<f64>> {
    let n = b.len();
    debug_assert_eq!(a.len(), n);

    for col in 0..n {
        // Find pivot row (max absolute value in column)
        let pivot_row = (col..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        a.swap(col, pivot_row);
        b.swap(col, pivot_row);

        let pivot = a[col][col];
        if pivot.abs() < PIVOT_TOL {
            return None;
        }

        // Eliminate below
        for row in (col + 1)..n {
            let factor = a[row][col] / pivot;
            for k in col..n {
                let v = a[col][k] * factor;
                a[row][k] -= v;
            }
            let bv = b[col] * factor;
            b[row] -= bv;
        }
    }

    // Back substitution
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        x[i] = b[i];
        for j in (i + 1)..n {
            let v = a[i][j] * x[j];
            x[i] -= v;
        }
        x[i] /= a[i][i];
    }
    Some(x)
}

/// LU factorisation with partial pivoting of a square matrix, kept so that
/// several right-hand sides can be solved against it.
///
/// Solving through the factorisation performs exactly the arithmetic of
/// [`gaussian_elimination`] on the right-hand side (same pivots, same
/// multipliers, same order), so the result is bitwise the one a fresh
/// elimination would give.
pub(crate) struct LuFactors {
    /// The factors in one matrix (rows in pivoted order): the upper
    /// triangle left by the elimination on and above the diagonal, and
    /// below it the elimination factors, each moved with its row by the
    /// later exchanges (as LAPACK stores them).
    lu: Square,
    /// The row exchanged with `col` at elimination step `col`.
    swaps: Vec<usize>,
}

/// A square matrix stored row after row in one buffer: one allocation
/// however many rows, where a vector per row cost one each.
#[derive(Clone)]
pub(crate) struct Square {
    n: usize,
    a: Vec<f64>,
}

impl Square {
    pub(crate) fn zeros(n: usize) -> Self {
        Self {
            n,
            a: vec![0.0; n * n],
        }
    }

    /// The matrix with the rows `rows` (each as long as there are rows).
    #[cfg(test)]
    pub(crate) fn from_rows(rows: &[Vec<f64>]) -> Self {
        let n = rows.len();
        let mut square = Self::zeros(n);
        for (target, row) in square.a.chunks_exact_mut(n.max(1)).zip(rows) {
            target.copy_from_slice(row);
        }
        square
    }

    #[cfg(test)]
    pub(crate) fn row(&self, i: usize) -> &[f64] {
        &self.a[i * self.n..(i + 1) * self.n]
    }

    pub(crate) fn row_mut(&mut self, i: usize) -> &mut [f64] {
        &mut self.a[i * self.n..(i + 1) * self.n]
    }

    /// Add `lambda` to every diagonal entry.
    pub(crate) fn add_diagonal(&mut self, lambda: f64) {
        for i in 0..self.n {
            self.a[i * self.n + i] += lambda;
        }
    }

    /// Exchange rows `i` and `j`.
    fn swap_rows(&mut self, i: usize, j: usize) {
        if i != j {
            let (lo, hi) = (i.min(j), i.max(j));
            let (first, second) = self.a.split_at_mut(hi * self.n);
            first[lo * self.n..(lo + 1) * self.n].swap_with_slice(&mut second[..self.n]);
        }
    }
}

impl LuFactors {
    /// Factor `a`; `None` when a pivot falls below [`PIVOT_TOL`].
    pub(crate) fn factor(mut a: Square) -> Option<Self> {
        let n = a.n;
        let mut swaps = Vec::with_capacity(n);

        for col in 0..n {
            // Called off: a large one takes seconds (C-65).
            if interrupted() {
                return None;
            }
            let at = |i: usize| a.a[i * n + col].abs();
            let pivot_row = (col..n).max_by(|&i, &j| at(i).total_cmp(&at(j)))?;
            a.swap_rows(col, pivot_row);
            swaps.push(pivot_row);

            let pivot = a.a[col * n + col];
            if pivot.abs() < PIVOT_TOL {
                return None;
            }

            // The pivot row and the rows below as slices, so that the
            // inner loop runs without bounds checks: indexed, and with the
            // factors kept in a vector per column, the same arithmetic took
            // two to three times as long as `gaussian_elimination`. The
            // operations on the upper triangle and their order are those of
            // `gaussian_elimination`; the entry below the pivot, which it
            // drives to (about) zero and never reads again, keeps the
            // factor instead.
            let (above, below) = a.a.split_at_mut((col + 1) * n);
            let pivot_tail = &above[col * n + col + 1..];
            for row in below.chunks_exact_mut(n) {
                let factor = row[col] / pivot;
                for (x, p) in row[col + 1..].iter_mut().zip(pivot_tail) {
                    let v = p * factor;
                    *x -= v;
                }
                row[col] = factor;
            }
        }
        Some(Self { lu: a, swaps })
    }

    /// The smallest pivot over the largest, in magnitude: about the
    /// reciprocal of the condition number. NaN if a pivot is.
    pub(crate) fn pivot_ratio(&self) -> f64 {
        let (mut small, mut large) = (f64::INFINITY, 0.0_f64);
        for i in 0..self.lu.n {
            let p = self.lu.a[i * self.lu.n + i].abs();
            if p.is_nan() {
                return f64::NAN;
            }
            small = small.min(p);
            large = large.max(p);
        }
        small / large
    }

    /// Solve `A x = b` for the factored `A`. `b` is used as scratch space.
    pub(crate) fn solve(&self, b: &mut [f64]) -> Vec<f64> {
        let n = b.len();
        debug_assert_eq!(self.lu.n, n);
        let lu = &self.lu.a;

        // The factors moved with their rows, so the exchanges are applied
        // first; every entry then receives the updates the interleaved
        // elimination gives it, in the same order.
        for (col, &swap) in self.swaps.iter().enumerate() {
            b.swap(col, swap);
        }
        for col in 0..n {
            let pivot = b[col];
            let below = lu[(col + 1) * n..].chunks_exact(n);
            for (row, target) in below.zip(&mut b[col + 1..]) {
                let bv = pivot * row[col];
                *target -= bv;
            }
        }

        let mut x = vec![0.0_f64; n];
        for i in (0..n).rev() {
            let row = &lu[i * n..(i + 1) * n];
            x[i] = b[i];
            for j in (i + 1)..n {
                let v = row[j] * x[j];
                x[i] -= v;
            }
            x[i] /= row[i];
        }
        x
    }
}

/// The size of the drawing `params` describe: the span of its finite
/// values, or one when they span nothing.
pub(crate) fn extent(params: &[f64]) -> f64 {
    let (lo, hi) = params
        .iter()
        .filter(|v| v.is_finite())
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
            (lo.min(v), hi.max(v))
        });
    if hi > lo {
        hi - lo
    } else {
        1.0
    }
}

/// Root-mean-square of a residual vector.
pub(crate) fn rms(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::portable::Portable;

    #[test]
    fn gaussian_2x2() {
        // 2x + y = 5, x + 3y = 10  →  x=1, y=3
        let mut a = vec![vec![2.0, 1.0], vec![1.0, 3.0]];
        let mut b = vec![5.0, 10.0];
        let x = gaussian_elimination(&mut a, &mut b).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-10, "x={}", x[0]);
        assert!((x[1] - 3.0).abs() < 1e-10, "y={}", x[1]);
    }

    #[test]
    fn gaussian_3x3() {
        // x + y + z = 6, 2x + y = 5, y + 3z = 10  →  x=2, y=1, z=3
        let mut a = vec![
            vec![1.0, 1.0, 1.0],
            vec![2.0, 1.0, 0.0],
            vec![0.0, 1.0, 3.0],
        ];
        let mut b = vec![6.0, 5.0, 10.0];
        let x = gaussian_elimination(&mut a, &mut b).unwrap();
        assert!((x[0] - 2.0).abs() < 1e-9, "x={}", x[0]);
        assert!((x[1] - 1.0).abs() < 1e-9, "y={}", x[1]);
        assert!((x[2] - 3.0).abs() < 1e-9, "z={}", x[2]);
    }

    #[test]
    fn newton_core_solves_scalar_system() {
        // One parameter, one equation: x² - 4 = 0 from x = 5 → x = 2.
        let mut params = vec![5.0_f64];
        let result = newton_solve(&mut params, &[false], 1, |p, f| {
            f[0] = p[0] * p[0] - 4.0;
        });
        assert!(result.converged, "residual {}", result.residual);
        assert!((params[0] - 2.0).abs() < 1e-7, "x={}", params[0]);
    }

    #[test]
    fn newton_core_respects_fixed_mask() {
        let mut params = vec![5.0_f64, 9.0];
        let result = newton_solve(&mut params, &[true, false], 1, |p, f| {
            f[0] = p[1] - 1.0;
        });
        assert!(result.converged);
        assert_eq!(params[0], 5.0, "fixed param untouched");
        assert!((params[1] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn polish_nails_exactly_representable_fixed_point_bitwise() {
        // x² - 4 = 0 from x = 5. The loop terminates on the RMS threshold,
        // so the raw terminal iterate may sit a rounding step off the root;
        // the convergence polish must pin the exactly-representable fixed
        // point to machine zero — BITWISE 2.0, not merely within tolerance.
        let mut params = vec![5.0_f64];
        let result = newton_solve(&mut params, &[false], 1, |p, f| {
            f[0] = p[0] * p[0] - 4.0;
        });
        assert!(result.converged, "residual {}", result.residual);
        assert_eq!(
            result.residual, 0.0,
            "polished residual must be machine zero"
        );
        assert_eq!(params[0], 2.0, "polish must land on the exact root");
    }

    #[test]
    fn non_finite_residual_reports_diverged_and_restores() {
        // ln(x − 2) is NaN at the start x = 1.
        let mut params = vec![1.0_f64];
        let result = newton_solve(&mut params, &[false], 1, |p, f| {
            f[0] = (p[0] - 2.0).logarithm();
        });
        assert!(!result.converged);
        assert_eq!(result.status, SolveStatus::Diverged);
        assert_eq!(params[0], 1.0);
    }

    #[test]
    fn exact_stationary_point_without_a_root_reports_stalled() {
        // x² + 1 has no root, and at x = 0 its gradient is exactly zero:
        // every regularisation gives the zero step.
        let mut params = vec![0.0_f64];
        let result = newton_solve(&mut params, &[false], 1, |p, f| {
            f[0] = p[0] * p[0] + 1.0;
        });
        assert!(!result.converged);
        assert_eq!(result.status, SolveStatus::Stalled);
        assert_eq!(result.iterations, 0);
        assert_eq!(params[0], 0.0);
    }

    /// Where a solve of `residuals` from `start` ends after at most
    /// `iterations` iterations, kept there, with the damped retry or without.
    fn ended<F: FnMut(&[f64], &mut [f64])>(
        start: &[f64],
        n_eq: usize,
        iterations: usize,
        retry: bool,
        residuals: F,
    ) -> (SolveResult, Vec<f64>) {
        let mut params = start.to_vec();
        let options = CoreOptions {
            max_iterations: iterations,
            on_failure: FailurePolicy::KeepLast,
            damped_retry: retry,
            ..CoreOptions::from(&SolveOptions::default())
        };
        let free = AdditiveSpace::new((0..start.len()).collect());
        let result = newton_solve_in(
            &mut params,
            &free,
            n_eq,
            residuals,
            Jacobian::FiniteDifference,
            None,
            &options,
        );
        (result, params)
    }

    /// Rosenbrock's valley, `10·(y − x²)` and `1 − x`, which a few
    /// iterations from `(−1.2, 1)` do not get to the bottom of.
    fn rosenbrock(p: &[f64], f: &mut [f64]) {
        f[0] = 10.0 * (p[1] - p[0] * p[0]);
        f[1] = 1.0 - p[0];
    }

    /// A dogleg that runs out of iterations is followed by as many damped
    /// steps from the start; when those run out too, the end nearer to a
    /// solution is kept, whichever it is, and the iterations of both count.
    #[test]
    fn a_dogleg_that_runs_out_is_followed_by_damped_steps() {
        let start = [-1.2, 1.0];
        let mut damped_nearer = 0;
        for iterations in 1..=5 {
            let (dogleg, at) = ended(&start, 2, iterations, false, rosenbrock);
            let (both, there) = ended(&start, 2, iterations, true, rosenbrock);
            assert_eq!(dogleg.status, SolveStatus::MaxIterations);
            assert_eq!(both.status, SolveStatus::MaxIterations);
            assert_eq!(both.iterations, 2 * iterations);
            assert!(both.residual <= dogleg.residual, "{iterations}");
            if both.residual < dogleg.residual {
                damped_nearer += 1;
                assert_ne!(there, at);
            } else {
                assert_eq!(there, at, "{iterations}");
            }
        }
        // Once the damped end, twice the dogleg's (measured).
        assert_eq!(damped_nearer, 3);
        let (_, at) = ended(&start, 2, 3, false, rosenbrock);
        assert_eq!(ended(&start, 2, 3, true, rosenbrock).1, at);
        let (dogleg, _) = ended(&start, 2, 1, false, rosenbrock);
        assert!(ended(&start, 2, 1, true, rosenbrock).0.residual < dogleg.residual);
    }

    /// What converges is as it was without the damped retry, to the bit; and
    /// so is what stalls, which never takes it.
    #[test]
    fn a_solve_that_converges_or_stalls_takes_no_damped_steps() {
        let apex = |p: &[f64], f: &mut [f64]| {
            f[0] = (p[0] * p[0] + p[1] * p[1]).sqrt() - 3.0;
            f[1] = ((p[0] - 4.0).powi(2) + p[1] * p[1]).sqrt() - 5.0;
        };
        let (dogleg, at) = ended(&[0.8, 2.0], 2, 100, false, apex);
        let (both, there) = ended(&[0.8, 2.0], 2, 100, true, apex);
        assert!(both.converged);
        assert_eq!(both.iterations, dogleg.iterations);
        assert_eq!(there, at);
        // Two lines that do not meet: the least-squares point, and no step on.
        let apart = |p: &[f64], f: &mut [f64]| {
            f[0] = p[0] + p[1] - 1.0;
            f[1] = p[0] + p[1] - 2.0;
        };
        let (dogleg, at) = ended(&[0.0, 0.0], 2, 100, false, apart);
        let (both, there) = ended(&[0.0, 0.0], 2, 100, true, apart);
        assert_eq!(both.status, SolveStatus::Stalled);
        assert_eq!(both.iterations, dogleg.iterations);
        assert_eq!(there, at);
    }

    #[test]
    fn gaussian_elimination_survives_nan() {
        // 0.1.0 unwrapped a `partial_cmp` here and panicked.
        let mut a = vec![vec![f64::NAN, 1.0], vec![1.0, 2.0]];
        let mut b = vec![1.0, 2.0];
        if let Some(x) = gaussian_elimination(&mut a, &mut b) {
            assert!(x.iter().any(|v| !v.is_finite()), "NaN must propagate");
        }
    }

    /// A small dense, well-conditioned test matrix with a row exchange in
    /// its elimination (the largest first-column entry is not on top).
    fn sample_matrix() -> Vec<Vec<f64>> {
        vec![
            vec![0.5, 2.0, -1.0, 0.25],
            vec![4.0, 1.0, 0.5, -2.0],
            vec![-1.5, 0.75, 3.0, 1.0],
            vec![2.0, -0.5, 1.25, 5.0],
        ]
    }

    #[test]
    fn lu_factors_reproduce_gaussian_elimination_bitwise() {
        let factors =
            LuFactors::factor(Square::from_rows(&sample_matrix())).expect("regular matrix");
        for rhs in [
            vec![1.0, 2.0, 3.0, 4.0],
            vec![-0.3, 0.0, 7.5, 1.0e-3],
            vec![0.0, 0.0, 0.0, 0.0],
        ] {
            let mut a = sample_matrix();
            let mut b = rhs.clone();
            let direct = gaussian_elimination(&mut a, &mut b).expect("regular matrix");
            let through_factors = factors.solve(&mut rhs.clone());
            assert_eq!(
                direct.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                through_factors
                    .iter()
                    .map(|v| v.to_bits())
                    .collect::<Vec<_>>(),
                "rhs {rhs:?}"
            );
        }

        // A larger, unsymmetric matrix, where many later exchanges move
        // factors stored by earlier steps.
        let mut seed = 1_u64;
        let mut random = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1_u64 << 53) as f64 - 0.5
        };
        let n = 40;
        let a: Vec<Vec<f64>> = (0..n).map(|_| (0..n).map(|_| random()).collect()).collect();
        let rhs: Vec<f64> = (0..n).map(|_| random()).collect();
        let factors = LuFactors::factor(Square::from_rows(&a)).expect("regular matrix");
        let direct = gaussian_elimination(&mut a.clone(), &mut rhs.clone()).expect("regular");
        let through_factors = factors.solve(&mut rhs.clone());
        assert!(
            factors
                .swaps
                .iter()
                .enumerate()
                .filter(|(c, s)| *c != **s)
                .count()
                > n / 2
        );
        assert_eq!(
            direct.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            through_factors
                .iter()
                .map(|v| v.to_bits())
                .collect::<Vec<_>>()
        );
    }

    /// Dense rows to the sparse rows `min_norm_step` takes.
    fn sparse(j: &[Vec<f64>], n: usize) -> SparseJacobian {
        SparseJacobian::from_dense(j, n)
    }

    fn close(a: &[f64], b: &[f64], tol: f64) -> bool {
        a.iter()
            .zip(b)
            .all(|(x, y)| (x - y).abs() <= tol * (1.0 + y.abs()))
    }

    #[test]
    fn min_norm_step_solves_a_square_system() {
        let j = sample_matrix();
        let f = [1.0, -2.0, 0.5, 3.0];
        let h = min_norm_step(&sparse(&j, 4), &f).expect("regular");
        let mut b: Vec<f64> = f.iter().map(|v| -v).collect();
        let direct = gaussian_elimination(&mut j.clone(), &mut b).expect("regular");
        assert!(close(&h, &direct, 1e-13), "{h:?} vs {direct:?}");
    }

    /// Taking out the rows with a column to themselves changes nothing but
    /// the work, whatever the others are: free, determined, dependent or in
    /// contradiction.
    #[test]
    fn min_norm_step_is_the_same_without_the_rows_that_have_a_column() {
        let mut next = uniform(3);
        for case in 0..60 {
            // The last columns are shared; each of the first is of one row.
            let (own, shared, others) = (MANY_OWN + case % 3, 5, case % 7);
            let n = own + shared;
            let mut rows: Vec<Vec<f64>> = (0..own + others)
                .map(|r| {
                    let mut row = vec![0.0; n];
                    for c in 0..shared {
                        if next() < 0.7 {
                            row[own + c] = 2.0 * next() - 1.0;
                        }
                    }
                    if r < own {
                        row[r] = if next() < 0.5 { 1.0 } else { -1.5 };
                    }
                    row
                })
                .collect();
            if others > 1 && case % 2 == 0 {
                rows[own + 1] = rows[own].clone();
            }
            let f: Vec<f64> = rows.iter().map(|_| next() - 0.5).collect();
            let j = sparse(&rows, n);
            let taken = own_columns(&j).expect("they are many");
            assert!(taken.len() >= own, "{case}: {}", taken.len());
            let without = step_without(&j, &f, &taken).expect("a step");
            let whole = min_norm_of(&rows, n, &f).expect("a step");
            for (a, b) in without.iter().zip(&whole) {
                assert!((a - b).abs() < 1e-11, "{case}: {a}, {b}");
            }
        }
    }

    #[test]
    fn min_norm_step_takes_the_shortest_of_many_solutions() {
        // Two equations, three unknowns, full row rank: h = −Jᵀ(JJᵀ)⁻¹f.
        let j = vec![vec![1.0, 2.0, -1.0], vec![0.5, -1.0, 3.0]];
        let f = [1.0, -2.0];
        let h = min_norm_step(&sparse(&j, 3), &f).expect("rank 2");
        let jjt = [
            [dot(&j[0], &j[0]), dot(&j[0], &j[1])],
            [dot(&j[1], &j[0]), dot(&j[1], &j[1])],
        ];
        let det = jjt[0][0] * jjt[1][1] - jjt[0][1] * jjt[1][0];
        let y = [
            (-f[0] * jjt[1][1] + f[1] * jjt[0][1]) / det,
            (-f[1] * jjt[0][0] + f[0] * jjt[1][0]) / det,
        ];
        let expect: Vec<f64> = (0..3).map(|c| j[0][c] * y[0] + j[1][c] * y[1]).collect();
        assert!(close(&h, &expect, 1e-13), "{h:?} vs {expect:?}");
    }

    #[test]
    fn min_norm_step_handles_rank_deficiency() {
        // Two identical columns: consistent, the step splits evenly.
        let h = min_norm_step(&sparse(&[vec![1.0, 1.0]], 2), &[-2.0]).unwrap();
        assert!(close(&h, &[1.0, 1.0], 1e-14), "{h:?}");
        // Two identical rows asking for different things: the least-squares
        // compromise (their mean), and of those the shortest.
        let j = vec![vec![1.0, 1.0], vec![1.0, 1.0]];
        let h = min_norm_step(&sparse(&j, 2), &[-1.0, -3.0]).unwrap();
        assert!(close(&h, &[1.0, 1.0], 1e-14), "{h:?}");
        // A dependent column among independent ones.
        let j = vec![
            vec![1.0, 0.0, 1.0],
            vec![0.0, 1.0, 1.0],
            vec![1.0, 1.0, 2.0],
        ];
        let f = [-1.0, -2.0, -3.0];
        let h = min_norm_step(&sparse(&j, 3), &f).unwrap();
        // Solutions are h = (1, 2, 0) + t·(1, 1, −1); the shortest has t = −1.
        assert!(close(&h, &[0.0, 1.0, 1.0], 1e-13), "{h:?}");
    }

    /// A row with no entries moves no solution, whatever its residual: the
    /// step is that of the rows with entries, bit for bit. (A 2D component
    /// solved over alias classes lays out the rows its classes absorb
    /// empty, often ten for every row with entries.)
    #[test]
    fn min_norm_step_leaves_out_the_rows_with_no_entries() {
        let j = vec![vec![1.0, 2.0, -1.0], vec![0.5, -1.0, 3.0]];
        let f = [1.0, -2.0];
        let compact = min_norm_step(&sparse(&j, 3), &f).expect("rank 2");
        let none = vec![0.0; 3];
        let padded = vec![
            none.clone(),
            j[0].clone(),
            none.clone(),
            none.clone(),
            j[1].clone(),
            none,
        ];
        let f_padded = [4.0, 1.0, -7.5, 1e-3, -2.0, 0.25];
        let h = min_norm_step(&sparse(&padded, 3), &f_padded).expect("rank 2");
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&h), bits(&compact), "{h:?} vs {compact:?}");
    }

    #[test]
    fn min_norm_step_fits_an_overdetermined_system() {
        let j = vec![vec![1.0, 0.0], vec![0.0, 1.0], vec![1.0, 1.0]];
        let f = [-1.0, -1.0, -3.0];
        let h = min_norm_step(&sparse(&j, 2), &f).unwrap();
        // Normal equations: [[2, 1], [1, 2]]·h = [4, 4] → h = (4/3, 4/3).
        assert!(close(&h, &[4.0 / 3.0, 4.0 / 3.0], 1e-14), "{h:?}");
    }

    /// Two nearly parallel rows (`κ ≈ 1e7`): the step matches Cramer's rule
    /// to a few rounding units of `κ`, where the normal equations (`κ²`)
    /// would lose most of the digits.
    #[test]
    fn min_norm_step_keeps_the_digits_of_an_ill_conditioned_system() {
        let e = 1e-7;
        let j = vec![vec![1.0, e], vec![1.0, -e]];
        let f = [-1.0, -1.0 - 2e-9];
        let h = min_norm_step(&sparse(&j, 2), &f).unwrap();
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        let expect = [
            (-f[0] * j[1][1] + f[1] * j[0][1]) / det,
            (-f[1] * j[0][0] + f[0] * j[1][0]) / det,
        ];
        assert!(close(&h, &expect, 1e-8), "{h:?} vs {expect:?}");
    }

    #[test]
    fn min_norm_step_reports_no_step_and_nan() {
        assert!(min_norm_step(&sparse(&[vec![0.0, 0.0]], 2), &[1.0]).is_none());
        let h = min_norm_step(&sparse(&[vec![f64::NAN, 1.0]], 2), &[1.0]).unwrap();
        assert!(h.iter().all(|v| v.is_nan()));
    }

    #[test]
    fn lu_factors_reject_a_singular_matrix() {
        let singular = vec![vec![1.0, 2.0], vec![2.0, 4.0]];
        assert!(LuFactors::factor(Square::from_rows(&singular)).is_none());
    }

    #[test]
    fn normal_equations_match_the_dense_triple_loop_bitwise() {
        let j = vec![
            vec![1.5, 0.0, -2.0, 0.0],
            vec![0.0, 0.0, 3.0, 0.25],
            vec![0.0, 0.0, 0.0, 0.0],
            vec![-1.0, 4.0, 0.0, 0.5],
        ];
        let f = vec![0.3, -1.2, 7.0, 2.5];
        let n = 4;

        let (a, b) = normal_equations(&j, &f, n);

        let mut a_ref = vec![vec![0.0_f64; n]; n];
        let mut b_ref = vec![0.0_f64; n];
        for i in 0..j.len() {
            for col in 0..n {
                b_ref[col] -= j[i][col] * f[i];
                for k in 0..n {
                    a_ref[col][k] += j[i][col] * j[i][k];
                }
            }
        }
        let bits =
            |m: &[Vec<f64>]| -> Vec<u64> { m.iter().flatten().map(|v| v.to_bits()).collect() };
        assert_eq!(bits(&a), bits(&a_ref));
        assert_eq!(
            b.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            b_ref.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
        );

        // The sparse Jacobian gives the same sums, whether its pattern holds
        // only the non-zero entries or every entry, zeros included.
        let mut every = SparseJacobian::dense(j.len(), n);
        every.copy_from_dense(&j);
        for sparse in [SparseJacobian::from_dense(&j, n), every] {
            let (a_sparse, b_sparse) = sparse.normal_equations(&f);
            let a_sparse: Vec<Vec<f64>> = (0..n).map(|i| a_sparse.row(i).to_vec()).collect();
            assert_eq!(bits(&a_sparse), bits(&a_ref));
            assert_eq!(
                b_sparse.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                b_ref.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
            );
        }
    }

    /// A stop is looked at by `interrupted` while what `watched` gives lives,
    /// and not after; one that never stops is not put there at all.
    #[test]
    fn a_watched_stop_is_seen_while_it_is_watched() {
        let stop = Stop::new();
        stop.stop();
        assert!(!interrupted());
        {
            let _watched = stop.watched().expect("it can stop");
            assert!(interrupted());
        }
        assert!(!interrupted());
        assert!(Stop::default().watched().is_none());
        let _watched = Stop::new().watched();
        assert!(!interrupted(), "not called off");
    }

    /// Of a system of more than `DENSE_MOST` columns whose conjugate gradients
    /// run out of steps, the Gauss–Newton step is where they got to, not the
    /// dense factorisations' (C-70); and a Jacobian that is not a number makes
    /// a step that is not one either, as the dense factorisations' does.
    #[test]
    fn a_large_system_takes_no_dense_step() {
        let n = sparse_step::DENSE_MOST + 50;
        let mut next = uniform(3);
        let mut rows: Vec<Vec<f64>> = (0..n)
            .map(|r| {
                let mut row = vec![0.0; n];
                (0..5).for_each(|k| row[(r + k) % n] += next() - 0.5);
                row[r] += 2.0;
                if r % 2 == 1 {
                    let weak = 10.0_f64.power(-5.0 + 2.0 * (7.0 * r as f64).sine());
                    row.iter_mut().for_each(|v| *v *= weak);
                }
                row
            })
            .collect();
        let f: Vec<f64> = (0..n).map(|_| next() - 0.5).collect();
        let j = SparseJacobian::from_dense(&rows, n);
        let symbolic = sparse_step::analyse(&j).expect("a sparse factor");
        let (h, found) = Steps::new(&symbolic, &j).unwrap().toward(&f).unwrap();
        assert!(!found);
        let options = CoreOptions::from(&SolveOptions::default());
        let model = LinearModel::new(&j, &f, Some(&symbolic), &options, Control::DOGLEG);
        let want: Vec<f64> = h.iter().map(|d| options.initial_step * d).collect();
        assert!(
            model.newton.as_deref() == Some(&want[..]),
            "not where the steps got to"
        );
        assert!(!model.non_finite);

        rows[10][10] = f64::NAN;
        let lost = SparseJacobian::from_dense(&rows, n);
        let model = LinearModel::new(&lost, &f, Some(&symbolic), &options, Control::DOGLEG);
        assert!(model.non_finite && model.newton.is_none());
    }

    /// The dense factorisations, the long steps of a large system, give up
    /// as they go once the stop of the solve has come (C-65); not before.
    #[test]
    fn the_dense_factorisations_are_called_off() {
        let mut next = uniform(7);
        let n = 40;
        let rows: Vec<Vec<f64>> = (0..60)
            .map(|_| (0..n).map(|_| next() - 0.5).collect())
            .collect();
        let f: Vec<f64> = (0..60).map(|_| next() - 0.5).collect();
        let square = Square::from_rows(&rows[..n]);
        assert!(min_norm_of(&rows, n, &f).is_some());
        assert!(LuFactors::factor(square.clone()).is_some());
        let stop = Stop::new();
        stop.stop();
        let _watched = stop.watched();
        assert!(min_norm_of(&rows, n, &f).is_none());
        assert!(LuFactors::factor(square).is_none());
    }
}
