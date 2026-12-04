//! Drag sessions: the cursor as a soft target, the constraints kept hard.
//!
//! A drag is not a constraint. Pinning the dragged point where the cursor
//! is adds two equations, which a sketch with fewer free motions than that
//! cannot take: a one-degree-of-freedom four-bar linkage, whose coupler
//! point may only travel along one curve, is over-constrained by a cursor
//! that is anywhere else, and the solve fails on nearly every frame
//! (measured: 95 of 97). Writing the cursor into the point's parameters
//! instead and re-solving keeps the constraints satisfiable, but nothing
//! then holds the point near the cursor — the solve is free to put the
//! whole sketch back where it was, and a closed drag loop does not come
//! back to the configuration it started from.
//!
//! So the two are kept apart, in layers. Every frame:
//!
//! 1. **Predictor.** Over the motions the constraints leave free at the
//!    current configuration — the null space of the Jacobian — take the
//!    shortest motion that moves the dragged points toward their cursors
//!    as far as those motions allow. Nothing else moves any further than
//!    that asks.
//! 2. **Corrector.** Re-solve the components the drag touches, warm, from
//!    there: the linearisation of the predictor leaves a second-order
//!    residual, and the solve takes the hard constraints back to zero.
//!
//! A frame walks that pair until the cursor is reached, the walk stops
//! gaining, or the corrector declines to converge — the last configuration
//! that did converge is what the sketch keeps. A target outside what the
//! constraints can reach therefore leaves the geometry at the nearest
//! configuration the walk found, with [`DragFrame::reached`] false, rather
//! than deforming the sketch toward it.
//!
//! # The edge of reach
//!
//! What a cursor can move is the *handle map*: at each configuration, how
//! far each free motion moves the dragged points (`system::HandleMap`).
//! Taken apart into its singular directions, a direction of small singular
//! value is one the handles can hardly move in — the radial direction of
//! a two-link arm pulled almost straight, the coupler point of a four-bar
//! near a dead point. Where that value reaches zero is a *fold*: the end of
//! the handles' reach, and the seam between two mirror-image ways of being
//! there (the elbow bent one way or the other). Nothing in the constraints
//! tells the two apart — the arm's lengths hold either way — so the branch
//! guard of `crate::branch` cannot see it.
//!
//! Plain least squares is at its worst there: the shortest motion that
//! moves a handle by `d` along a direction of singular value `σ` is
//! `d / σ`, so near a fold the predictor asks for an enormous motion, the
//! corrector lands wherever it lands, and the walk either gains nothing
//! (and freezes short of the edge) or comes out on the far side with the
//! elbow turned over. Measured before this was done: a four-bar pulled out
//! of reach froze at 10.937 of a reach of 11 and then flipped; a single
//! frame pulling it far away flipped it four times in five; a two-link arm
//! dragged round outside its reach flipped five times in one turn; and an
//! arm or chain pulled straight did not bend back when the cursor
//! returned (it stayed straight, 1.24 from a cursor it could reach).
//!
//! So the predictor works direction by direction, as a trust region:
//!
//! - **Damped.** Each direction's share of the step is `bσ/(σ² + μ)`
//!   rather than `b/σ`, with `μ` the least damping that keeps the motion
//!   within the trust radius. A badly conditioned direction is cut first;
//!   the well-conditioned ones keep their full share. The first radius
//!   lets the configuration move `AMPLIFY` times what the handles are
//!   asked to; a substep that is refused halves it. A step in which nothing
//!   goes further than the handles do, as when the whole drawing slides, is
//!   taken whole however much there is of it: forty rectangles in a row, all
//!   their sizes given, otherwise stay a seventh of the way behind the
//!   cursor.
//! - **Never across a fold.** After each substep the handle map is taken
//!   again and matched direction by direction to the one before. A
//!   direction whose motion turned round — the motion that moves the
//!   handles one way now moves them the other — was carried over a fold,
//!   and the substep is refused.
//! - **Stopped short of it, and sliding along it.** A direction may not
//!   lose its mobility below `EDGE`. Close to that edge the step is
//!   corrected so that, to first order, the mobility does not fall
//!   further: the slope of each such mobility over the step's directions
//!   is taken by finite differences, and the step is moved, at least cost
//!   to what it buys, until it keeps the edge. Of the motions that carry
//!   the handle along the edge, that keeps the one that does not bend the
//!   linkage toward the fold — the arm turns as a whole instead of folding
//!   at the elbow — and when the cursor comes back inside, the margin is
//!   what lets the linkage bend back the way it came.
//!
//! # Limits
//!
//! A frame first goes where the cursors are with no regard for limits
//! (`crate::limits`). If one comes out passed, the frame starts again from
//! where it was, with that limit held at its end as an equation: the geometry
//! is brought there and the handles go on along it. What passes another is
//! held by that too, the worst first. The next frame starts with none, so a
//! cursor that turns back takes the handles with it at once.
//!
//! The handle map of the configuration a frame ends on is the one the next
//! frame starts from, so it is kept with the session while nothing it was
//! made from has changed.

use std::cell::RefCell;

use crate::branch;
use crate::cholesky::Symbolic;
use crate::entity::PointRef;
use crate::numerics::{self, dot, CoreOptions, SolveStatus};
use crate::system::{self, Equations, HandleMap, Plans};

/// How many predictor–corrector pairs one frame may walk. A cursor that
/// moves by a frame's worth of pixels is one step; the cap is for a frame
/// that jumps (a tablet, a dropped frame, a host that drags by keyboard).
const MAX_SUBSTEPS: usize = 8;

/// How far one substep may ask a dragged point to travel, as a fraction of
/// the length scale of what it is attached to. The predictor is a
/// linearisation: asked for more than this it would aim along a tangent
/// that has already turned, and the corrector would spend the gain putting
/// the constraints back. The walk covers a longer jump in several steps,
/// re-linearising at each.
const ADVANCE: f64 = 0.25;

/// When the dragged points are this near their cursors, relative to the
/// length scale, the frame has arrived: the predictor's own accuracy is
/// about the conditioning of the regularised projector, so asking for
/// more would spend substeps without moving anything.
const TRACK_TOL: f64 = 1.0e-9;

/// How many tries a substep gets, the trust radius halved after each one
/// that is refused — the geometry turned over a branch it may not, the
/// handles ended further from the cursors, or the substep crossed or
/// crowded a fold. Ten halvings is a thousandth of the first step. A
/// substep whose tries all turned the geometry over is the cursor asking
/// for the other side of the edge of this branch: the frame says
/// [`SolveStatus::BranchFlip`] and stays on this one.
const TRIES: usize = 10;

/// A substep has to cut the tracking error by this fraction of what was
/// left, or the walk stops: either the cursor is out of reach, or the
/// linearisation has nothing more to give at this configuration.
const GAIN_MIN: f64 = 1.0e-3;

/// How mobile a direction of the handle map has to be to be stepped
/// along: its singular value over the largest pull's own gradient norm,
/// one where the cursor moves it alone. Below this the constraints hold
/// it, and a step along it would buy its fraction of the cursor by
/// dividing by that size — a step a thousand times what was asked for,
/// along a motion the constraints all but forbid.
///
/// The regularised projector leaves a direction the constraints hold a
/// size of about `λ` rather than zero ([`system::HandleMap`]), far below
/// this; it is the same cut that keeps such a direction out of the step
/// (measured on a four-bar linkage before it was there: the frame moved
/// the coupler point further from the cursor than it began, 15.2 away to
/// 20.3).
const MOBILE_MIN: f64 = 1.0e-3;

/// The mobility a drag keeps from a fold of the handle map: a direction is
/// not taken below this by the predictor, and a substep that leaves one
/// below half of it (having started above) is refused.
///
/// The margin is what the walk needs to come back: at the fold itself the
/// handles have no first-order motion inward either, and a linkage held
/// there would stay straight however the cursor returned. Measured on the
/// four-bar, a two-link arm and a chain of tangent circles: at this value
/// the drag stops within `2e-4` of the nearest configuration that reaches
/// furthest (a drawing about ten across), once it has walked a few frames
/// out there. Ten times [`MOBILE_MIN`] —
/// measured with the two equal, the guarded direction falls out of the
/// step altogether and the walk freezes or flips again.
const EDGE: f64 = 1.0e-2;

/// How much further than the handles are asked to go the configuration
/// may move in one try, in the scaled coordinates and relative to the
/// largest pull gradient: a direction of mobility `1/AMPLIFY` or more
/// takes its whole least-squares share, a less mobile one is damped.
const AMPLIFY: f64 = 4.0;

/// How far a step may take any one parameter, next to what the handles are
/// asked to go, and still count as one that only carries the drawing along,
/// which [`AMPLIFY`] does not limit. A body that slides goes as far as its
/// handle at every point; one that is taken by a point off its middle turns
/// as well, and goes up to one and a half times as far at its end. (With
/// `AMPLIFY` itself taken by the furthest parameter instead of the whole
/// configuration, these keep up just as well, but an arm of thirty links
/// pulled round outside its reach falls twice as far behind.)
const CARRY: f64 = 1.6;

/// Two singular directions of the handle map, one at each end of a
/// substep, are the same direction when their handle-space vectors
/// overlap this much (cosine). Less than that and the substep turned the
/// map further than it can be matched across; such a direction is not
/// judged.
const SAME_DIRECTION: f64 = 0.7;

/// The finite-difference step, relative to the length scale, of the
/// slope of a mobility near the edge.
const PROBE: f64 = 1.0e-4;

/// Below this mobility a direction of the handle map is the
/// regularisation's, not the geometry's (a held direction is about `λ`,
/// `1e-8`): what a substep is judged against leaves those out, and keeps
/// every direction above them, however close to a fold.
const MATCH_FLOOR: f64 = 1.0e-6;

/// The token of an open drag session: what [`crate::Sketch::begin_drag`]
/// returns and the other two take.
///
/// It names the points being dragged and which session it belongs to; the
/// state of the drag (the configuration to fall back to, and what the
/// session has to keep between frames) stays in the sketch, so holding one
/// of these borrows nothing and a drag may be diagnosed while it runs.
///
/// Beginning a drag ends any drag already running, which leaves the older
/// token stale: a frame asked for with it moves nothing and says
/// [`SolveStatus::Stalled`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Drag {
    /// Which session: compared against the sketch's own.
    pub(crate) id: u64,
    /// The dragged points, in the order their cursors are given.
    pub(crate) handles: Vec<PointRef>,
}

impl Drag {
    /// The points this drag moves, in the order their cursors are given.
    pub fn handles(&self) -> &[PointRef] {
        &self.handles
    }
}

/// What one frame of a drag did.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DragFrame {
    /// How the correctors of the frame ended, the worst of them, or
    /// [`SolveStatus::Converged`] for a frame whose cursors were already
    /// reached and which therefore solved nothing.
    pub status: SolveStatus,
    /// The RMS residual of the constraints of the components the drag
    /// touches, as the frame leaves them. The rest of the sketch is not
    /// looked at: a drag does not move it.
    pub residual: f64,
    /// Newton iterations the frame's correctors took, all substeps and
    /// tries together.
    pub iterations: usize,
    /// How far the dragged points ended up from their cursors: the
    /// largest of the distances, zero when every one arrived.
    pub tracking_error: f64,
    /// Whether the cursors were reached. False means the constraints do
    /// not allow it and the geometry is at the nearest configuration the
    /// frame found — not that the solve failed; `status` says that.
    ///
    /// "Nearest" is on this side of the edge of the handles' reach: a drag
    /// does not carry the geometry through a configuration where the
    /// handles lose a direction of motion (a linkage pulled straight, a
    /// four-bar at a dead point), and stops a little short of one. Pulled
    /// on from there, it slides along the edge; let go back inside, it
    /// bends back the way it came. It is also on this side of every limit
    /// (`Sketch::set_constraint_limits`, `Constraint::BetweenEnds`): the
    /// handles stop at one and go on along it.
    pub reached: bool,
}

/// What a sketch keeps while a drag runs.
#[derive(Debug, Clone)]
pub(crate) struct Session {
    /// Which session this is; an older token does not match.
    pub(crate) id: u64,
    /// The parameters the cursors pull, as many per handle as a point has
    /// coordinates, in the order of the handles.
    pulled: Vec<usize>,
    /// The components the pulled parameters belong to, as ordinals into
    /// the plans' components, ascending.
    components: Vec<usize>,
    /// The topology revision `components` was worked out at.
    revision: u64,
    /// Which branch the drag started on (see [`crate::branch`]): the side
    /// of every watched quantity, which no frame of this drag may turn
    /// over.
    signature: Vec<i8>,
    /// The handle map of the configuration the last frame ended on, for
    /// the next frame to start from.
    kept: Option<Kept>,
    /// The analysis of the factorisation every handle map of this drag
    /// does (see [`system::handle_map`]). It depends on the pattern of the
    /// Jacobian alone, which frames do not change; a host that changes the
    /// structure between them changes the pattern, which every use checks,
    /// and the analysis is made afresh.
    symbolic: Option<Symbolic>,
}

/// A handle map and what it was made from.
///
/// What it depends on is the structure, the values of the parameters the
/// constraints touch, which of them are held and the weights. A change of
/// structure or of a hold moves the sketch's revision (`fix_param`,
/// `fix_entity`, `remove_entity` and every edit of the constraints do),
/// which [`Session::refresh`] answers by dropping this; values and weights
/// a host may change between frames without one, so they are compared.
#[derive(Debug, Clone)]
struct Kept {
    /// The parameters the components' constraints touch, and their values.
    at: Vec<(usize, f64)>,
    map: HandleMap,
}

impl Session {
    /// A session dragging `pulled`, over the components of `plans`.
    ///
    /// The handle map where the drag starts is taken here, for the first
    /// frame to start from: otherwise that frame takes one there and
    /// another where its first substep ends, twice the work of any later
    /// frame (measured on forty free rectangles in one component: a first
    /// frame of 1.16 ms against 0.26 for the median one). It is kept like
    /// the map a frame ends on, and dropped the same way if the host
    /// changes the sketch before the first frame.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new<E: Equations + ?Sized>(
        id: u64,
        pulled: Vec<usize>,
        revision: u64,
        eqs: &E,
        params: &[f64],
        fixed: &[bool],
        plans: &Plans,
        weight_of: &dyn Fn(usize) -> f64,
    ) -> Self {
        let components = components_of(eqs, params, plans, &pulled);
        let group = plans.merged(&components);
        let signature = branch::signature(eqs, &group, params);
        let touched = system::touched_params(eqs, &group, params);
        let mut symbolic = None;
        let map = system::handle_map(
            eqs,
            &group,
            params,
            fixed,
            &pulled,
            weight_of,
            &mut symbolic,
        );
        Self {
            id,
            pulled,
            components,
            revision,
            signature,
            kept: Kept::of(map, &touched, params),
            symbolic,
        }
    }

    /// How far the handle furthest from its cursor is.
    pub(crate) fn distance_to(&self, cursors: &[f64], params: &[f64]) -> f64 {
        distance(&errors(&self.pulled, cursors, params))
    }

    /// Take the components afresh if the structure has changed under the
    /// drag (a host may add or remove a constraint between frames), and
    /// the branch with them: the constraints the drag watches are the ones
    /// it can move.
    fn refresh<E: Equations + ?Sized>(
        &mut self,
        revision: u64,
        eqs: &E,
        params: &[f64],
        plans: &Plans,
    ) {
        if self.revision != revision {
            self.components = components_of(eqs, params, plans, &self.pulled);
            self.revision = revision;
            self.signature = branch::signature(eqs, &plans.merged(&self.components), params);
            self.kept = None;
        }
    }
}

impl Kept {
    /// The handle map kept from the last frame, if it is still the map of
    /// this configuration: the same values of everything the constraints
    /// touch and the same weights.
    fn take(
        kept: &mut Option<Kept>,
        touched: &[usize],
        params: &[f64],
        weight_of: &dyn Fn(usize) -> f64,
    ) -> Option<HandleMap> {
        let kept = kept.take()?;
        let same_place = kept.at.len() == touched.len()
            && kept
                .at
                .iter()
                .zip(touched)
                .all(|(&(p, v), &q)| p == q && params[p].to_bits() == v.to_bits());
        let same_weights = kept
            .map
            .free
            .iter()
            .zip(&kept.map.scales)
            .all(|(&p, &s)| system::drag_scale(weight_of(p)) == s);
        (same_place && same_weights).then_some(kept.map)
    }

    /// `map`, the handle map at `params`, to keep for the next frame.
    fn of(map: Option<HandleMap>, touched: &[usize], params: &[f64]) -> Option<Kept> {
        map.map(|map| Kept {
            at: touched.iter().map(|&p| (p, params[p])).collect(),
            map,
        })
    }
}

/// The components of `plans` that any of `pulled` belongs to, as ordinals,
/// ascending.
fn components_of<E: Equations + ?Sized>(
    eqs: &E,
    params: &[f64],
    plans: &Plans,
    pulled: &[usize],
) -> Vec<usize> {
    plans
        .components()
        .iter()
        .enumerate()
        .filter(|(_, group)| {
            let touched = system::touched_params(eqs, group, params);
            pulled.iter().any(|p| touched.contains(p))
        })
        .map(|(ordinal, _)| ordinal)
        .collect()
}

/// How far each of the parameters `pulled` is from its cursor.
fn errors(pulled: &[usize], cursors: &[f64], params: &[f64]) -> Vec<f64> {
    let pairs = pulled.iter().zip(cursors);
    pairs.map(|(&p, cursor)| cursor - params[p]).collect()
}

/// How far the handle furthest from its cursor is, from the error of each
/// handle's x and y in turn.
fn distance(errors: &[f64]) -> f64 {
    errors
        .chunks(2)
        .map(|e| e[0].hypot(e[1]))
        .fold(0.0_f64, f64::max)
}

/// How many limits one frame may be stopped by at once: in a corner by two,
/// and by more where several handles or joints each come to one. A frame
/// stopped by more than this leaves the geometry where it was.
pub(crate) const STOPS: usize = 8;

/// A frame of the drag `session` over `eqs`, which hold more than the
/// session's own do: where it starts they are brought to hold first.
#[allow(clippy::too_many_arguments)]
pub(crate) fn frame_held<E: Equations + ?Sized>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    plans: &Plans,
    session: &Session,
    cursors: &[f64],
    weight_of: &dyn Fn(usize) -> f64,
    options: &CoreOptions,
) -> DragFrame {
    let pulled = session.pulled.clone();
    let components = components_of(eqs, params, plans, &pulled);
    let solved = system::solve_planned(eqs, params, fixed, plans, Some(&components), options);
    let revision = session.revision;
    let mut held = Session::new(
        session.id, pulled, revision, eqs, params, fixed, plans, weight_of,
    );
    let mut frame = frame(
        eqs, params, fixed, plans, &mut held, revision, cursors, weight_of, options,
    );
    frame.iterations += solved.iterations;
    frame
}

/// One frame of a drag: walk the predictor–corrector pair until the
/// `cursors` (one per pulled parameter, in the order of
/// [`Session::pulled`]) are reached or the walk stops gaining.
///
/// `weight_of` says how reluctant each parameter is to move (see
/// [`system::handle_map`]).
#[allow(clippy::too_many_arguments)]
pub(crate) fn frame<E: Equations + ?Sized>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    plans: &Plans,
    session: &mut Session,
    revision: u64,
    cursors: &[f64],
    weight_of: &dyn Fn(usize) -> f64,
    options: &CoreOptions,
) -> DragFrame {
    session.refresh(revision, eqs, params, plans);
    // A pulled parameter no constraint touches is free to go where the
    // cursor is, and no solve is needed for it.
    let group = plans.merged(&session.components);
    let touched = system::touched_params(eqs, &group, params);
    for (&p, &cursor) in session.pulled.iter().zip(cursors) {
        if !fixed[p] && touched.binary_search(&p).is_err() {
            params[p] = cursor;
        }
    }

    let errors_at = |params: &[f64]| errors(&session.pulled, cursors, params);
    let symbolic = RefCell::new(session.symbolic.take());
    let pulled = &session.pulled;
    let map_at = |at: &[f64]| {
        let mut symbolic = symbolic.borrow_mut();
        system::handle_map(eqs, &group, at, fixed, pulled, weight_of, &mut symbolic)
    };
    let size = eqs.length_scale(&group, params, f64::INFINITY);
    let scale = size.unwrap_or(1.0).max(1.0);
    let (cap, track_tol) = (ADVANCE * scale, TRACK_TOL * scale);

    let mut status = SolveStatus::Converged;
    let mut iterations = 0usize;
    let mut remaining = distance(&errors_at(params));
    let mut map: Option<HandleMap> = None;
    if !group.is_empty() && remaining > track_tol {
        map = Kept::take(&mut session.kept, &touched, params, weight_of).or_else(|| map_at(params));
    }
    'walk: for _ in 0..MAX_SUBSTEPS {
        if remaining <= track_tol {
            break;
        }
        let Some(here) = map.as_ref() else {
            break;
        };
        let reach = Reach::of(here, MOBILE_MIN);
        if reach.directions.is_empty() {
            // The constraints hold every handle.
            break;
        }
        // Aim no further ahead than the linearisation carries.
        let aim = (cap / remaining).min(1.0);
        let wanted: Vec<f64> = errors_at(params).iter().map(|e| e * aim).collect();
        let pull = reach.along(&wanted);
        let edges = Edges::near(&reach, params, PROBE * scale, &map_at);
        let asked = wanted.iter().map(|e| e * e).sum::<f64>().sqrt();
        let whole = reach.damped(&pull, 0.0);
        let furthest = numerics::largest(&reach.combined(&whole)) * reach.reference;
        let mut radius = numerics::norm(&whole);
        if furthest > CARRY * asked {
            radius = radius.min(AMPLIFY * asked / reach.reference);
        }

        let mut accepted: Option<(f64, Option<HandleMap>)> = None;
        let mut turned = false;
        for _ in 0..TRIES {
            let damping = reach.damping(&pull, radius);
            let mut shares = reach.damped(&pull, damping);
            edges.hold(&reach, &mut shares, damping);
            let length = shares.iter().map(|c| c * c).sum::<f64>().sqrt();
            if length > radius {
                for c in &mut shares {
                    *c *= radius / length;
                }
            }
            let tried = length.min(radius);
            let step = reach.motion(&shares);
            if step.is_empty() {
                break;
            }
            let saved: Vec<f64> = params.to_vec();
            for (p, delta) in step {
                params[p] += delta;
            }
            let solved = system::solve_planned(
                eqs,
                params,
                fixed,
                plans,
                Some(&session.components),
                options,
            );
            iterations += solved.iterations;
            status = status.max(solved.status);
            if !solved.converged {
                // The hard constraints are what the sketch owes the host:
                // this substep did not keep them, so it never happened.
                params.copy_from_slice(&saved);
                break 'walk;
            }
            radius = tried * 0.5;
            // A step that would turn a watched quantity over is tried
            // again shorter, which is how a drag arrives at the edge of
            // its branch instead of crossing it.
            let signs = branch::signature(eqs, &group, params);
            turned = branch::turned_over(&session.signature, &signs);
            if turned {
                params.copy_from_slice(&saved);
                continue;
            }
            let moved = distance(&errors_at(params));
            if moved > remaining {
                params.copy_from_slice(&saved);
                continue;
            }
            let next = map_at(params);
            if next
                .as_ref()
                .is_some_and(|next| reach.turned_round(&Reach::of(next, MATCH_FLOOR)))
            {
                params.copy_from_slice(&saved);
                continue;
            }
            // A quantity that was flat and now has a side takes that
            // side: the drag holds what it can tell apart.
            branch::carry_forward(&mut session.signature, &signs);
            accepted = Some((moved, next));
            break;
        }
        let Some((moved, next)) = accepted else {
            if turned {
                // Even the shortest step crosses over: the cursor is on
                // the other side of the edge of this branch, and the
                // geometry stays on this one.
                status = status.max(SolveStatus::BranchFlip);
            }
            break;
        };
        map = next;
        let gained = remaining - moved;
        let before = remaining;
        remaining = moved;
        if gained < before * GAIN_MIN {
            // Out of reach, or the linearisation has stopped paying.
            break;
        }
    }
    session.kept = Kept::of(map, &touched, params);
    session.symbolic = symbolic.into_inner();

    let tracking_error = distance(&errors_at(params));
    DragFrame {
        status,
        residual: crate::numerics::rms(&system::eval_residuals(eqs, &group, params)),
        iterations,
        tracking_error,
        reached: tracking_error <= track_tol,
    }
}

/// One singular direction of a handle map.
#[derive(Debug, Clone)]
struct Direction {
    /// Its singular value: how far a unit of its motion moves the
    /// handles.
    sigma: f64,
    /// The direction the handles move in, over the pulls (unit).
    toward: Vec<f64>,
    /// The motion that moves them so, over the columns (unit, scaled
    /// coordinates).
    motion: Vec<f64>,
}

/// A handle map taken apart into its singular directions.
#[derive(Debug, Clone)]
struct Reach {
    directions: Vec<Direction>,
    free: Vec<usize>,
    scales: Vec<f64>,
    /// The largest pull's own gradient norm: what a singular value is
    /// measured against.
    reference: f64,
}

impl Reach {
    /// The directions of `map` whose mobility is above `floor`.
    fn of(map: &HandleMap, floor: f64) -> Self {
        let reference = map.norms.iter().fold(0.0_f64, |m, &v| m.max(v));
        let mut directions = Vec::new();
        let m = map.rows.len();
        if reference > 0.0 && m > 0 {
            let n = map.free.len();
            let gram: Vec<Vec<f64>> = (0..m)
                .map(|i| (0..m).map(|j| dot(&map.rows[i], &map.rows[j])).collect())
                .collect();
            let (values, vectors) = crate::freedom::symmetric_eigen(gram);
            for (k, &value) in values.iter().enumerate() {
                let sigma = value.max(0.0).sqrt();
                if sigma <= floor * reference || sigma <= 0.0 {
                    continue;
                }
                let toward: Vec<f64> = (0..m).map(|i| vectors[i][k]).collect();
                let motion: Vec<f64> = (0..n)
                    .map(|c| (0..m).map(|i| map.rows[i][c] * toward[i]).sum::<f64>() / sigma)
                    .collect();
                directions.push(Direction {
                    sigma,
                    toward,
                    motion,
                });
            }
        }
        Self {
            directions,
            free: map.free.clone(),
            scales: map.scales.clone(),
            reference,
        }
    }

    /// How mobile direction `d` is: its singular value over the reference.
    fn mobility(&self, d: &Direction) -> f64 {
        d.sigma / self.reference
    }

    /// What the handle motion `wanted` asks of each direction.
    fn along(&self, wanted: &[f64]) -> Vec<f64> {
        self.directions
            .iter()
            .map(|d| dot(&d.toward, wanted))
            .collect()
    }

    /// Each direction's share of the step for the asks `pull`, damped by
    /// `mu`: `bσ/(σ² + μ)`, which is the least-squares `b/σ` at `μ = 0`.
    fn damped(&self, pull: &[f64], mu: f64) -> Vec<f64> {
        self.directions
            .iter()
            .zip(pull)
            .map(|(d, b)| b * d.sigma / (d.sigma * d.sigma + mu))
            .collect()
    }

    /// The length of the damped step.
    fn length(&self, pull: &[f64], mu: f64) -> f64 {
        self.damped(pull, mu)
            .iter()
            .map(|c| c * c)
            .sum::<f64>()
            .sqrt()
    }

    /// The least damping that brings the step within `radius`.
    fn damping(&self, pull: &[f64], radius: f64) -> f64 {
        if self.length(pull, 0.0) <= radius {
            return 0.0;
        }
        let top = self
            .directions
            .iter()
            .fold(0.0_f64, |m, d| m.max(d.sigma * d.sigma));
        let mut high = top.max(f64::MIN_POSITIVE);
        for _ in 0..400 {
            if self.length(pull, high) <= radius {
                break;
            }
            high *= 4.0;
        }
        // The length falls monotonically with the damping: bisect it on a
        // logarithmic scale.
        let (mut lo, mut hi) = ((top * 1.0e-24).max(f64::MIN_POSITIVE).ln(), high.ln());
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if self.length(pull, mid.exp()) > radius {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        hi.exp()
    }

    /// The step of the shares `shares`, in the scaled coordinates.
    fn combined(&self, shares: &[f64]) -> Vec<f64> {
        let mut u = vec![0.0_f64; self.free.len()];
        for (d, &c) in self.directions.iter().zip(shares) {
            if c == 0.0 {
                continue;
            }
            for (x, v) in u.iter_mut().zip(&d.motion) {
                *x += c * v;
            }
        }
        u
    }

    /// The parameter step of the shares `shares`, as `(parameter, delta)`
    /// for the parameters that move.
    fn motion(&self, shares: &[f64]) -> Vec<(usize, f64)> {
        self.free
            .iter()
            .zip(&self.combined(shares))
            .zip(&self.scales)
            .filter(|((_, &delta), _)| delta != 0.0 && delta.is_finite())
            .map(|((&p, &delta), &scale)| (p, delta * scale))
            .collect()
    }

    /// The direction of `other` that is the same as `d`, and the overlap
    /// of their handle-space vectors, if they can be matched at all.
    fn matching<'a>(&'a self, d: &Direction) -> Option<(&'a Direction, f64)> {
        self.directions
            .iter()
            .map(|n| (n, dot(&d.toward, &n.toward)))
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
            .filter(|(_, overlap)| overlap.abs() >= SAME_DIRECTION)
    }

    /// Whether a substep from this map's configuration to the one `after`
    /// was taken at crossed a fold or crowded one: a direction whose
    /// motion turned round, or that came out below half the edge having
    /// started above it — or one that is not there any more at all.
    fn turned_round(&self, after: &Reach) -> bool {
        if after.directions.is_empty() {
            return !self.directions.is_empty();
        }
        self.directions.iter().any(|d| {
            let Some((n, overlap)) = after.matching(d) else {
                return false;
            };
            let (was, is) = (self.mobility(d), after.mobility(n));
            (is < 0.5 * EDGE && is < was) || dot(&d.motion, &n.motion) * overlap.signum() < 0.0
        })
    }
}

/// The directions of a handle map near the edge of their mobility, and how
/// each one's mobility moves with the step's shares.
struct Edges {
    /// Which directions, as indices into the map's directions.
    near: Vec<usize>,
    /// For each of them, the slope of its singular value along each
    /// direction's motion.
    slopes: Vec<Vec<f64>>,
    /// The singular value the edge is at.
    edge: f64,
}

impl Edges {
    /// The directions of `reach` within half again of [`EDGE`], with the
    /// slopes of their singular values taken by finite differences of
    /// `probe` along each direction (nothing is taken when none is near).
    fn near(
        reach: &Reach,
        params: &[f64],
        probe: f64,
        map_at: &dyn Fn(&[f64]) -> Option<HandleMap>,
    ) -> Self {
        let near: Vec<usize> = (0..reach.directions.len())
            .filter(|&i| reach.mobility(&reach.directions[i]) <= 1.5 * EDGE)
            .collect();
        let mut slopes = vec![vec![0.0_f64; reach.directions.len()]; near.len()];
        if !near.is_empty() {
            for (j, direction) in reach.directions.iter().enumerate() {
                let mut at = params.to_vec();
                for ((&p, &v), &scale) in
                    reach.free.iter().zip(&direction.motion).zip(&reach.scales)
                {
                    at[p] += probe * v * scale;
                }
                let Some(there) = map_at(&at).map(|map| Reach::of(&map, MATCH_FLOOR)) else {
                    continue;
                };
                for (e, &i) in near.iter().enumerate() {
                    let d = &reach.directions[i];
                    if let Some((n, _)) = there.matching(d) {
                        slopes[e][j] = (n.sigma - d.sigma) / probe;
                    }
                }
            }
        }
        Self {
            near,
            slopes,
            edge: EDGE * reach.reference,
        }
    }

    /// Correct `shares` so that, to first order, no direction near the edge
    /// loses mobility below it — and one already below it gains half the
    /// way back — moving the shares as little as their damped fit allows
    /// (in the metric `σ² + μ` of each direction).
    fn hold(&self, reach: &Reach, shares: &mut [f64], mu: f64) {
        if self.near.is_empty() {
            return;
        }
        let metric: Vec<f64> = reach
            .directions
            .iter()
            .map(|d| 1.0 / (d.sigma * d.sigma + mu))
            .collect();
        // One edge at a time, a few sweeps: there are rarely two.
        for _ in 0..3 {
            for (e, &i) in self.near.iter().enumerate() {
                let slope = &self.slopes[e];
                let short = self.edge - reach.directions[i].sigma;
                let target = if short < 0.0 { short } else { 0.5 * short };
                let now = dot(slope, shares);
                if now >= target {
                    continue;
                }
                let weight: f64 = slope.iter().zip(&metric).map(|(g, m)| g * g * m).sum();
                if weight <= 0.0 {
                    continue;
                }
                let lambda = (target - now) / weight;
                for ((c, g), m) in shares.iter_mut().zip(slope).zip(&metric) {
                    *c += lambda * m * g;
                }
            }
        }
    }
}
