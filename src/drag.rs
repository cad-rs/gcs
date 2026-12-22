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
//!
//! # Other families
//!
//! What is dragged is any set of numbers that the geometry has, each with how it
//! changes (`Pulled`): the coordinates of 2D points, which are parameters, or
//! points of the bodies of an assembly (`crate::rigid3d::Motion`). A cursor can
//! look at some combinations of them only (`Aim`): a line of sight takes the two
//! across it. A step is taken in the family's own step space.
//!
//! A family can ask that its drags follow the constraints themselves
//! (`Equations::is_followed`), as assemblies do: every substep is checked to be
//! on the branch it began on (`crate::follow`), and one over a place where two
//! branches cross is taken where it goes straight on. Its substeps start from as
//! long as the last one was rather than from the longest, a solve that does not
//! converge shortens the substep instead of ending the frame, and how far the
//! handles have to go is the way they can go: a cursor is seldom in the plane that
//! a part is in.

use crate::portable::Portable;
use std::borrow::Cow;
use std::cell::RefCell;

use crate::branch;
use crate::cholesky::Symbolic;
use crate::entity::PointRef;
use crate::follow::{self, Change, Linear, Place, LEAP};
use crate::numerics::{self, dot, CoreOptions, SolveResult, SolveStatus};
use crate::system::{self, Equations, HandleMap, Plans, SparseRow};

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

/// The same of a cursor that is out of the reach of an assembly: when the way there is
/// to go is this little of the distance that is left.
const OUT_OF_REACH: f64 = 1.0e-3;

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
    /// How many Newton iterations a frame may begin a step after (see
    /// [`Drag::within`]); none when there is no budget.
    pub(crate) budget: Option<usize>,
}

impl Drag {
    /// The points this drag moves, in the order their cursors are given.
    pub fn handles(&self) -> &[PointRef] {
        &self.handles
    }

    /// The same drag, each of its frames given a budget of `iterations`
    /// Newton iterations. A frame walks towards its cursor in steps, each
    /// solved in full; once a frame has spent its budget it takes no further
    /// step, and stops where the last one left it — on a solution of the
    /// constraints, short of the cursor (`reached` is false) — and the next
    /// frame goes on from there. So a frame costs at most its budget and one
    /// step more, and the drag catches up with the cursor over the frames
    /// that follow. The first step of a frame is always taken.
    ///
    /// The budget is in iterations rather than time so that a drag is the
    /// same on every machine and in WebAssembly, which has no clock of its
    /// own: an iteration costs about what one Newton step of the components
    /// being dragged costs (0.4 ms on a grid of 800 parameters, measured),
    /// which a host can time once and divide its frame time by.
    pub fn within(mut self, iterations: usize) -> Drag {
        self.budget = Some(iterations);
        self
    }
}

/// What one frame of a drag did.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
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

/// What a drag carries: the coordinates of its handles.
pub(crate) trait Pulled {
    /// How many coordinates a handle has.
    const EACH: usize;

    /// The coordinates, handle by handle.
    fn values(&self, params: &[f64]) -> Vec<f64>;

    /// What each of them changes by with the columns.
    fn rows(&self, params: &[f64]) -> Vec<SparseRow>;

    /// The parameter that a coordinate is, if it is one.
    fn parameter(&self, _coordinate: usize) -> Option<usize> {
        None
    }
}

/// Points whose coordinates are parameters, two each.
impl Pulled for [usize] {
    const EACH: usize = 2;

    fn values(&self, params: &[f64]) -> Vec<f64> {
        self.iter().map(|&p| params[p]).collect()
    }

    fn rows(&self, _params: &[f64]) -> Vec<SparseRow> {
        self.iter().map(|&p| vec![(p, 1.0)]).collect()
    }

    fn parameter(&self, coordinate: usize) -> Option<usize> {
        Some(self[coordinate])
    }
}

/// Points of a 3D sketch whose coordinates are parameters, three each.
pub(crate) struct Spatial<'a>(pub(crate) &'a [usize]);

impl Pulled for Spatial<'_> {
    const EACH: usize = 3;

    fn values(&self, params: &[f64]) -> Vec<f64> {
        self.0.iter().map(|&p| params[p]).collect()
    }

    fn rows(&self, _params: &[f64]) -> Vec<SparseRow> {
        self.0.iter().map(|&p| vec![(p, 1.0)]).collect()
    }

    fn parameter(&self, coordinate: usize) -> Option<usize> {
        Some(self.0[coordinate])
    }
}

/// Where the handles are to go.
pub(crate) struct Aim<'a> {
    /// Each coordinate of each handle.
    pub(crate) at: &'a [f64],
    /// What is looked at of the coordinates, when it is not each of them: some
    /// combinations of the coordinates of each handle, at right angles to each
    /// other and of length one.
    pub(crate) seen: Option<&'a [Vec<SparseRow>]>,
}

impl Aim<'_> {
    /// How far what is looked at is from where it is to go.
    fn errors(&self, values: &[f64]) -> Vec<f64> {
        let pairs = values.iter().zip(self.at);
        let each: Vec<f64> = pairs.map(|(value, at)| at - value).collect();
        let Some(seen) = self.seen else {
            return each;
        };
        let along = |row: &SparseRow| row.iter().map(|&(k, v)| v * each[k]).sum();
        seen.iter().flatten().map(along).collect()
    }

    /// How far the handle furthest from its cursor is, from the errors.
    fn distance(&self, errors: &[f64], each: usize) -> f64 {
        let furthest = |m: f64, e: &[f64]| m.max(e.iter().fold(0.0, |d: f64, e| d.hypotenuse(*e)));
        match self.seen {
            None => errors.chunks(each).fold(0.0_f64, furthest),
            Some(seen) => {
                let mut rest = errors;
                seen.iter().fold(0.0_f64, |m, rows| {
                    let (of, others) = rest.split_at(rows.len());
                    rest = others;
                    furthest(m, of)
                })
            }
        }
    }

    /// The rows of a handle map of what is looked at.
    fn rows<'m>(&self, map: &'m HandleMap) -> Cow<'m, [Vec<f64>]> {
        let Some(seen) = self.seen else {
            return Cow::Borrowed(&map.rows);
        };
        let along = |row: &SparseRow| {
            let mut out = vec![0.0_f64; map.free.len()];
            for &(k, by) in row {
                out.iter_mut()
                    .zip(&map.rows[k])
                    .for_each(|(out, v)| *out += by * v);
            }
            out
        };
        seen.iter().flatten().map(along).collect()
    }
}

/// What is kept while a drag runs.
#[derive(Debug, Clone)]
pub(crate) struct Session {
    /// Which session this is; an older token does not match.
    pub(crate) id: u64,
    /// The components the handles belong to, as ordinals into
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
    /// The parameters of what the components' constraints touch, and their
    /// values.
    at: Vec<(usize, f64)>,
    map: HandleMap,
}

impl Session {
    /// A session dragging `handles`, over the components of `plans`.
    ///
    /// The handle map where the drag starts is taken here, for the first
    /// frame to start from: otherwise that frame takes one there and
    /// another where its first substep ends, twice the work of any later
    /// frame (measured on forty free rectangles in one component: a first
    /// frame of 1.16 ms against 0.26 for the median one). It is kept like
    /// the map a frame ends on, and dropped the same way if the host
    /// changes the sketch before the first frame.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new<E: Equations + ?Sized, P: Pulled + ?Sized>(
        id: u64,
        handles: &P,
        revision: u64,
        eqs: &E,
        params: &[f64],
        fixed: &[bool],
        plans: &Plans,
        weight_of: &dyn Fn(usize) -> f64,
    ) -> Self {
        let rows = handles.rows(params);
        let components = components_of(eqs, params, plans, &rows);
        let group = plans.merged(&components);
        let signature = branch::signature(eqs, &group, params);
        let touched = system::touched_params(eqs, &group, params);
        let mut symbolic = None;
        let map = system::handle_map(eqs, &group, params, fixed, &rows, weight_of, &mut symbolic);
        Self {
            id,
            components,
            revision,
            signature,
            kept: Kept::of(eqs, map, &touched, params),
            symbolic,
        }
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
        rows: &[SparseRow],
    ) {
        if self.revision != revision {
            self.components = components_of(eqs, params, plans, rows);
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
    fn take<E: Equations + ?Sized>(
        eqs: &E,
        kept: &mut Option<Kept>,
        touched: &[usize],
        params: &[f64],
        weight_of: &dyn Fn(usize) -> f64,
    ) -> Option<HandleMap> {
        let kept = kept.take()?;
        let space = eqs.step_space(touched);
        let touched = space.storage();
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
    fn of<E: Equations + ?Sized>(
        eqs: &E,
        map: Option<HandleMap>,
        touched: &[usize],
        params: &[f64],
    ) -> Option<Kept> {
        let space = eqs.step_space(touched);
        map.map(|map| Kept {
            at: space.storage().iter().map(|&p| (p, params[p])).collect(),
            map,
        })
    }
}

/// The components of `plans` that a handle belongs to whose coordinates change
/// by `rows`, as ordinals, ascending.
fn components_of<E: Equations + ?Sized>(
    eqs: &E,
    params: &[f64],
    plans: &Plans,
    rows: &[SparseRow],
) -> Vec<usize> {
    plans
        .components()
        .iter()
        .enumerate()
        .filter(|(_, group)| {
            let touched = system::touched_params(eqs, group, params);
            rows.iter().flatten().any(|(p, _)| touched.contains(p))
        })
        .map(|(ordinal, _)| ordinal)
        .collect()
}

/// How far the handles are from their cursors, coordinate by coordinate.
pub(crate) fn errors_at<P: Pulled + ?Sized>(
    handles: &P,
    aim: &Aim,
    params: &[f64],
) -> Vec<Vec<f64>> {
    let errors = aim.errors(&handles.values(params));
    let mut each = vec![0.0_f64; aim.at.len()];
    match aim.seen {
        None => each = errors,
        Some(seen) => {
            for (row, error) in seen.iter().flatten().zip(errors) {
                row.iter().for_each(|&(k, v)| each[k] += v * error);
            }
        }
    }
    each.chunks(P::EACH).map(<[f64]>::to_vec).collect()
}

/// How far the handle furthest from its cursor is.
pub(crate) fn distance_to<P: Pulled + ?Sized>(handles: &P, aim: &Aim, params: &[f64]) -> f64 {
    aim.distance(&aim.errors(&handles.values(params)), P::EACH)
}

/// How many limits one frame may be stopped by at once: in a corner by two,
/// and by more where several handles or joints each come to one. A frame
/// stopped by more than this leaves the geometry where it was.
pub(crate) const STOPS: usize = 8;

/// A frame of the drag `session` over `eqs`, which hold more than the
/// session's own do: where it starts they are brought to hold first.
#[allow(clippy::too_many_arguments)]
pub(crate) fn frame_held<E: Equations + ?Sized, P: Pulled + ?Sized>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    plans: &Plans,
    handles: &P,
    aim: &Aim,
    weight_of: &dyn Fn(usize) -> f64,
    options: &CoreOptions,
) -> DragFrame {
    let components = components_of(eqs, params, plans, &handles.rows(params));
    let solved = system::solve_planned(eqs, params, fixed, plans, Some(&components), options);
    let mut held = Session::new(0, handles, 0, eqs, params, fixed, plans, weight_of);
    let mut frame = frame(
        eqs, params, fixed, plans, &mut held, 0, handles, aim, weight_of, options, None,
    );
    frame.iterations += solved.iterations;
    frame
}

/// One frame of a drag: walk the predictor–corrector pair until the
/// `handles` are where `aim` has them or the walk stops gaining.
///
/// `weight_of` says how reluctant each parameter is to move (see
/// [`system::handle_map`]).
#[allow(clippy::too_many_arguments)]
pub(crate) fn frame<E: Equations + ?Sized, P: Pulled + ?Sized>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    plans: &Plans,
    session: &mut Session,
    revision: u64,
    handles: &P,
    aim: &Aim,
    weight_of: &dyn Fn(usize) -> f64,
    options: &CoreOptions,
    budget: Option<usize>,
) -> DragFrame {
    // A substep whose corrector does not converge is taken shorter, not
    // solved again another way: what a frame may spend is in iterations.
    let options = &CoreOptions {
        damped_retry: false,
        ..options.clone()
    };
    session.refresh(revision, eqs, params, plans, &handles.rows(params));
    // A coordinate that is a parameter no constraint touches is free to go where
    // the cursor is, and no solve is needed for it.
    let group = plans.merged(&session.components);
    let touched = system::touched_params(eqs, &group, params);
    for (k, &cursor) in aim.at.iter().enumerate() {
        if let Some(p) = handles.parameter(k) {
            if !fixed[p] && touched.binary_search(&p).is_err() {
                params[p] = cursor;
            }
        }
    }

    let errors_at = |params: &[f64]| aim.errors(&handles.values(params));
    let distance = |errors: &[f64]| aim.distance(errors, P::EACH);
    let symbolic = RefCell::new(session.symbolic.take());
    let map_at = |at: &[f64]| {
        let mut symbolic = symbolic.borrow_mut();
        let rows = handles.rows(at);
        system::handle_map(eqs, &group, at, fixed, &rows, weight_of, &mut symbolic)
    };
    let scale = eqs.drag_scale(&group, params);
    let (cap, track_tol) = (ADVANCE * scale, TRACK_TOL * scale);
    let components = Some(&session.components[..]);
    let solve = |at: &mut [f64]| system::solve_planned(eqs, at, fixed, plans, components, options);
    let place = |at: &[f64]| Place {
        linear: Linear::of(eqs, &group, at, fixed),
        params: at.to_vec(),
    };
    let follower = Followed {
        eqs,
        place: &place,
        solve: &solve,
        near: LEAP * scale,
        here: None,
        looked: false,
        went: f64::INFINITY,
        analysis: None,
    };
    let mut followed = eqs.is_followed().then_some(follower);

    let mut status = SolveStatus::Converged;
    let mut iterations = 0usize;
    let mut remaining = distance(&errors_at(params));
    let mut map: Option<HandleMap> = None;
    // How far there was to go before a substep that gained next to nothing.
    let mut before_last = None;
    if !group.is_empty() && remaining > track_tol {
        map = Kept::take(eqs, &mut session.kept, &touched, params, weight_of)
            .or_else(|| map_at(params));
    }
    for _ in 0..MAX_SUBSTEPS {
        if remaining <= track_tol || budget.is_some_and(|most| iterations >= most) {
            break;
        }
        let Some(at_here) = map.as_ref() else {
            break;
        };
        let reach = Reach::of(at_here, aim, MOBILE_MIN);
        if reach.directions.is_empty() {
            // The constraints hold every handle.
            break;
        }
        let errors = errors_at(params);
        // How far there is to go: of an assembly, the way that it can go. (A cursor is
        // seldom in the plane that a part is on.)
        let to_go = match followed {
            Some(_) => numerics::norm(&reach.along(&errors)),
            None => remaining,
        };
        let there = to_go <= track_tol.max(OUT_OF_REACH * remaining);
        if there || before_last.is_some_and(|was| to_go > 0.5 * was) {
            break;
        }
        // Aim no further ahead than the linearisation carries.
        let ahead = (cap / to_go).min(1.0);
        let wanted: Vec<f64> = errors.iter().map(|e| e * ahead).collect();
        let pull = reach.along(&wanted);
        let edges = Edges::near(&reach, PROBE * scale, &|step| {
            let mut at = params.to_vec();
            take(eqs, &mut at, step);
            map_at(&at).map(|map| Reach::of(&map, aim, MATCH_FLOOR))
        });
        let asked = numerics::norm(&wanted);
        let whole = reach.damped(&pull, 0.0);
        let furthest = numerics::largest(&reach.combined(&whole)) * reach.reference;
        let mut radius = numerics::norm(&whole);
        if furthest > CARRY * asked {
            radius = radius.min(AMPLIFY * asked / reach.reference);
        }
        if let Some(followed) = &mut followed {
            followed.begin(params);
            // (A substep of a family whose drags are followed.)
            radius = radius.min(crate::follow::LONGER * followed.went);
        }
        let mut accepted: Option<(f64, Option<HandleMap>)> = None;
        let mut turned = false;
        let mut failed = None;
        for _ in 0..TRIES {
            let damping = reach.damping(&pull, radius);
            let mut shares = reach.damped(&pull, damping);
            edges.hold(&reach, &mut shares, damping);
            let length = numerics::norm(&shares);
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
            take(eqs, params, &step);
            let solved = solve(params);
            iterations += solved.iterations;
            radius = tried * 0.5;
            failed = (!solved.converged).then_some(solved.status);
            if failed.is_some() {
                // The hard constraints are what the sketch owes the host:
                // this substep did not keep them, so it never happened.
                params.copy_from_slice(&saved);
                if followed.is_some() {
                    continue;
                }
                break;
            }
            status = status.max(solved.status);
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
            let after = match &mut followed {
                Some(followed) => {
                    let after = followed.after(&step, params, &mut iterations);
                    turned = after.is_none();
                    after
                }
                None => None,
            };
            if turned {
                params.copy_from_slice(&saved);
                continue;
            }
            let next = map_at(params);
            if next
                .as_ref()
                .is_some_and(|next| reach.turned_round(&Reach::of(next, aim, MATCH_FLOOR)))
            {
                params.copy_from_slice(&saved);
                continue;
            }
            // A quantity that was flat and now has a side takes that
            // side: the drag holds what it can tell apart.
            branch::carry_forward(&mut session.signature, &signs);
            accepted = Some((moved, next));
            if let Some(followed) = &mut followed {
                (followed.here, followed.went) = (after, tried);
            }
            break;
        }
        let Some((moved, next)) = accepted else {
            if turned {
                // Even the shortest step crosses over: the cursor is on
                // the other side of the edge of this branch, and the
                // geometry stays on this one.
                status = status.max(SolveStatus::BranchFlip);
            }
            status = status.max(failed.unwrap_or(status));
            break;
        };
        map = next;
        let gained = remaining - moved;
        let before = remaining;
        remaining = moved;
        before_last = None;
        if gained < before * GAIN_MIN {
            // Out of reach, or the linearisation has stopped paying.
            if followed.is_none() {
                break;
            }
            before_last = Some(to_go);
        }
    }
    session.kept = Kept::of(eqs, map, &touched, params);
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

/// A drag whose steps are to stay on their branch by the constraints themselves (see
/// [`crate::follow`]).
struct Followed<'a, E: ?Sized> {
    eqs: &'a E,
    place: &'a dyn Fn(&[f64]) -> Place,
    solve: &'a dyn Fn(&mut [f64]) -> SolveResult,
    /// How near a place is looked for where branches cross.
    near: f64,
    /// Where the substep begins.
    here: Option<Place>,
    /// Whether such a place has been looked for from there.
    looked: bool,
    /// How far the last substep went.
    went: f64,
    analysis: Option<Symbolic>,
}

impl<E: Equations + ?Sized> Followed<'_, E> {
    /// A substep begins at `params`.
    fn begin(&mut self, params: &[f64]) {
        self.looked = false;
        if self.here.is_none() {
            self.here = Some((self.place)(params));
        }
    }

    /// What is at `params`, where `step` and a solve have led, if that is on the same
    /// branch or straight on over another.
    fn after(&mut self, step: &Step, params: &[f64], iterations: &mut usize) -> Option<Place> {
        let here = self.here.as_ref()?;
        let there = (self.place)(params);
        let stays = match here.linear.leads_to(&there.linear, &mut self.analysis) {
            Change::Small(_) => true,
            Change::Turned if !self.looked => {
                self.looked = true;
                let apart = |a: &[f64], b: &[f64]| self.eqs.apart(a, b);
                let mut part = |by: f64| {
                    let mut at = here.params.clone();
                    let part: Vec<_> = step.iter().map(|&(c, d)| (c, by * d)).collect();
                    take(self.eqs, &mut at, &part);
                    let solved = (self.solve)(&mut at);
                    *iterations += solved.iterations;
                    solved.converged.then(|| (self.place)(&at))
                };
                follow::crosses(
                    &apart,
                    here,
                    &there,
                    self.near,
                    &mut self.analysis,
                    &mut part,
                )
            }
            _ => false,
        };
        stays.then_some(there)
    }
}

/// So much along each of some columns, ascending.
type Step = [(usize, f64)];

/// Takes `step` from `params`.
fn take<E: Equations + ?Sized>(eqs: &E, params: &mut [f64], step: &Step) {
    let (columns, by): (Vec<usize>, Vec<f64>) = step.iter().copied().unzip();
    let space = eqs.step_space(&columns);
    let saved = numerics::save(params, space.storage());
    space.apply(params, &saved, &by);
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
    /// The directions of `map`, of what `aim` looks at, whose mobility is above
    /// `floor`.
    fn of(map: &HandleMap, aim: &Aim, floor: f64) -> Self {
        let reference = map.norms.iter().fold(0.0_f64, |m, &v| m.max(v));
        let mut directions = Vec::new();
        let rows = aim.rows(map);
        let m = rows.len();
        if reference > 0.0 && m > 0 {
            let n = map.free.len();
            let gram: Vec<Vec<f64>> = (0..m)
                .map(|i| (0..m).map(|j| dot(&rows[i], &rows[j])).collect())
                .collect();
            let (values, vectors) = crate::freedom::symmetric_eigen(gram);
            for (k, &value) in values.iter().enumerate() {
                let sigma = value.max(0.0).sqrt();
                if sigma <= floor * reference || sigma <= 0.0 {
                    continue;
                }
                let toward: Vec<f64> = (0..m).map(|i| vectors[i][k]).collect();
                let motion: Vec<f64> = (0..n)
                    .map(|c| (0..m).map(|i| rows[i][c] * toward[i]).sum::<f64>() / sigma)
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
        numerics::norm(&self.damped(pull, mu))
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
        let (mut lo, mut hi) = (
            (top * 1.0e-24).max(f64::MIN_POSITIVE).logarithm(),
            high.logarithm(),
        );
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if self.length(pull, mid.exponential()) > radius {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        hi.exponential()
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

    /// The step of the shares `shares`, as `(column, delta)` for the columns
    /// that move.
    fn motion(&self, shares: &[f64]) -> Vec<(usize, f64)> {
        self.in_columns(&self.combined(shares))
    }

    /// The same of a step in the scaled coordinates.
    fn in_columns(&self, step: &[f64]) -> Vec<(usize, f64)> {
        self.free
            .iter()
            .zip(step)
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
    /// `probe` along each direction (nothing is taken when none is near):
    /// `after` is what is reached from where a step leads.
    fn near(reach: &Reach, probe: f64, after: &dyn Fn(&Step) -> Option<Reach>) -> Self {
        let near: Vec<usize> = (0..reach.directions.len())
            .filter(|&i| reach.mobility(&reach.directions[i]) <= 1.5 * EDGE)
            .collect();
        let mut slopes = vec![vec![0.0_f64; reach.directions.len()]; near.len()];
        if !near.is_empty() {
            for (j, direction) in reach.directions.iter().enumerate() {
                let step: Vec<f64> = direction.motion.iter().map(|v| probe * v).collect();
                let Some(there) = after(&reach.in_columns(&step)) else {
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
