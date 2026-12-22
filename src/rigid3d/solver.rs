//! Rigid-pose solve: the assembly side of the shared pipeline.
//!
//! Per component: translation `(tx, ty, tz)` plus incremental orientation via
//! quaternion integration (`q ← normalize(q · dq)`). Mate offsets `point1` /
//! `point2` are in component space; world points use `t + R·local`. Direction
//! mates (`Parallel`, `Angle`, `Perpendicular`) use unit vectors
//! `normalize(R·local_dir)`. Every Jacobian row is analytic: translation
//! ±I, rotation via the `ω × r` linearization, direction rows via
//! `δd = ω × d`, and the orientation rows of `Fixed` and `Lock` via the
//! derivative of the rotation logarithm.
//!
//! This module supplies the equations (residuals and Jacobian rows per
//! constraint) and the solver front end. The iteration itself — the
//! normal-equation step, the trust region, the convergence polish — is the
//! Newton core the other families use, driven per connected cluster. A body
//! that a `Fixed` constraint pins in full is grounded: placed at its pose and
//! left out of the unknowns, so the clusters hanging off it solve
//! independently.

use crate::portable::Portable;
use glam::{DQuat, DVec3, EulerRot};

use super::constraint::{ConstraintKind, ConstraintSystem};
use super::equations::{pack, unpack, RigidEquations, STORED_PER_BODY};
use crate::conflict::NUDGE_SEED;
use crate::numerics::{
    extent, uniform, CoreOptions, FailurePolicy, SolveStatus, MAX_ITER, RESIDUAL_TOL,
};
use crate::space3d::entity::least_aligned_axis;
use crate::system::{self, Parts};

/// Finite-difference step of the test that checks the analytic Jacobian.
#[cfg(test)]
const FD_EPS: f64 = 1e-7;

/// Result of solving: what [`crate::SolveResult`] says of a sketch, under the
/// same names and in the same terms, and the poses.
#[derive(Debug, Clone)]
pub struct PoseSolveResult {
    /// Whether every cluster that was solved converged: ended with its RMS
    /// residual below the tolerance, as exact as the numbers it is computed
    /// from allow ([`SolveStatus::ConvergedToPrecision`]), or as nearly as
    /// redundant mates that disagree a little let it
    /// ([`SolveStatus::ConvergedRedundant`]).
    ///
    /// [`SolveStatus::BranchFlip`] also leaves this `true`: the poses are a
    /// solution, assembled the other way round from the side a mate was on.
    pub converged: bool,
    /// Why the solve ended: the most severe status among the clusters that
    /// were solved. `converged` exactly when it is [`SolveStatus::Converged`],
    /// [`SolveStatus::ConvergedToPrecision`], [`SolveStatus::ConvergedRedundant`]
    /// or [`SolveStatus::BranchFlip`].
    pub status: SolveStatus,
    /// RMS residual of the whole system at the returned poses, every
    /// constraint counted, the grounding ones included.
    pub residual: f64,
    /// Number of iterations, summed over the clusters.
    pub iterations: usize,
    /// Positions per component (translation). The bodies of a cluster that
    /// did not converge are where the solve started, unless the options ask
    /// for [`FailurePolicy::KeepLast`].
    pub positions: Vec<DVec3>,
    /// Orientations as normalized quaternions (same order as [`Self::positions`])
    pub rotations: Vec<DQuat>,
    /// Orientations per component (Euler XYZ in radians, from the internal quaternion)
    pub orientations: Vec<DVec3>,
}

/// Options of the rigid-pose solve.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(default))]
#[derive(Debug, Clone, PartialEq)]
pub struct PoseSolveOptions {
    /// Maximum Newton iterations per cluster, as
    /// [`crate::SolveOptions::max_iterations`] ([`MAX_ITER`] by default).
    pub max_iterations: usize,
    /// Convergence tolerance on the RMS residual, as
    /// [`crate::SolveOptions::tolerance`] ([`RESIDUAL_TOL`] by default).
    pub tolerance: f64,
    /// Scale factor applied to each Gauss–Newton step.
    pub damping: f64,
    /// Ridge added to the diagonal of `JᵀJ` for Levenberg–Marquardt-style
    /// stability. Where the normal equations are ill-conditioned or
    /// rank-deficient (smallest pivot below `1e-8` of the largest) the step
    /// comes from a rank-truncated QR of the Jacobian instead, without the
    /// ridge: in a direction the ridge would dominate, it set the step
    /// rather than the geometry.
    pub lm_lambda: f64,
    /// What a cluster that does not converge leaves behind: the poses it
    /// started from (the default, as in the other families) or the last
    /// iterate.
    pub on_failure: FailurePolicy,
    /// How many times a cluster that does not converge is started again from
    /// elsewhere: none, unless asked for.
    ///
    /// Joints that form no loop come together from any pose. A loop that is far
    /// from closed can stall on the way, in a place where every small step opens
    /// it further, and then it takes another start: first the mates that form no
    /// loop are met where the cluster started, and the rest from there; then from
    /// places further and further away, the same on every run. So an assembly
    /// whose parts lie anywhere is put together for the first time, and it can
    /// come out as another of its solutions than the nearest. One that has no
    /// solution takes that many times as long to say so.
    pub restarts: usize,
    /// What tells the solve to stop before it is done, as
    /// [`crate::SolveOptions::stop`]. Not written out with the options.
    #[cfg_attr(feature = "serde", serde(skip))]
    pub stop: crate::Stop,
}

impl Default for PoseSolveOptions {
    fn default() -> Self {
        Self {
            max_iterations: MAX_ITER,
            tolerance: RESIDUAL_TOL,
            damping: 1.0,
            lm_lambda: 1e-10,
            on_failure: FailurePolicy::default(),
            restarts: 0,
            stop: crate::Stop::default(),
        }
    }
}

impl From<&crate::SolveOptions> for PoseSolveOptions {
    /// The tolerance, the iterations, the failure policy, the restarts and the
    /// stop of a sketch's options, the rest as by default.
    fn from(options: &crate::SolveOptions) -> Self {
        Self {
            tolerance: options.tolerance,
            max_iterations: options.max_iterations,
            on_failure: options.on_failure,
            restarts: options.restarts,
            stop: options.stop.clone(),
            ..Self::default()
        }
    }
}

impl PoseSolveOptions {
    /// These options in the terms of the Newton core.
    pub(crate) fn core(&self) -> CoreOptions {
        CoreOptions {
            tolerance: self.tolerance,
            small_blocks: false,
            max_iterations: self.max_iterations,
            on_failure: self.on_failure,
            stop: self.stop.clone(),
            lambda: self.lm_lambda.max(1e-16),
            initial_step: self.damping,
            // One polish step, as this family has always done.
            polish_steps: 1,
            polish_singular: true,
            damped_retry: true,
            damped_whole: false,
            rest_converges: true,
            left: None,
        }
    }
}

/// The former name of [`PoseSolveOptions`].
#[deprecated(
    since = "0.2.0",
    note = "renamed to `PoseSolveOptions`; `gcs::SolveOptions` is the options type of the 2D and 3D-geometric families"
)]
pub type SolveOptions = PoseSolveOptions;

/// Constraint solver.
#[derive(Debug, Clone)]
pub struct ConstraintSolver {
    options: PoseSolveOptions,
}

/// How many times the largest residual of a component's other constraints its
/// holds have to have moved for it to count as moved, rather than put roughly
/// (as of a sketch).
const FAR: f64 = 10.0;

/// An assembly as a jump of its values is walked ([`crate::jump`]): its poses
/// stored as [`pack`] has them, the values a copy of its system's.
struct Walking<'a> {
    solver: &'a ConstraintSolver,
    system: ConstraintSystem,
    components: &'a [Vec<usize>],
    params: Vec<f64>,
    pending: Vec<(usize, f64)>,
    /// What the last solve came to.
    last: Option<PoseSolveResult>,
}

impl crate::jump::Jumping for Walking<'_> {
    fn jump_params(&mut self) -> &mut Vec<f64> {
        &mut self.params
    }

    fn jump_pending(&mut self) -> &mut Vec<(usize, f64)> {
        &mut self.pending
    }

    fn jump_value(&self, slot: usize) -> Option<f64> {
        self.system.constraint_value(slot)
    }

    fn jump_set_value(&mut self, slot: usize, value: f64) -> bool {
        self.system.set_constraint_value(slot, value)
    }

    fn jump_solve(
        &mut self,
        _options: &crate::SolveOptions,
        _met: &[(usize, f64)],
    ) -> crate::SolveResult {
        let (positions, rots) = unpack(&self.params);
        let r =
            self.solver
                .solve_components_from(&self.system, self.components, None, positions, rots);
        self.params = pack(&r.positions, &r.rotations);
        let result = crate::SolveResult {
            converged: r.converged,
            residual: r.residual,
            iterations: r.iterations,
            status: r.status,
            satisfied_level: 0,
        };
        self.last = Some(r);
        result
    }

    fn jump_residual(&self) -> f64 {
        let (positions, rots) = unpack(&self.params);
        let options = PoseSolveOptions {
            max_iterations: 0,
            ..self.solver.options.clone()
        };
        let judge = ConstraintSolver::with_options(options);
        (judge.solve_components_from(&self.system, self.components, None, positions, rots)).residual
    }

    /// (Each body moved and turned as its derivatives say, its turn about its
    /// own axes, and written as its pose is.)
    fn jump_first_order(&self, before: &[f64], jump: &[(usize, f64, f64)]) -> Vec<f64> {
        let (positions, rots) = unpack(before);
        let mut at = self.system.clone();
        for &(slot, was, _) in jump {
            at.set_constraint_value(slot, was);
        }
        let by =
            crate::jump::first_order(&super::diagnosis::derivatives(&at, &positions, &rots), jump);
        let moved: Vec<DVec3> = (positions.iter().enumerate())
            .map(|(b, p)| *p + DVec3::new(by[6 * b], by[6 * b + 1], by[6 * b + 2]))
            .collect();
        // (From each turn on, as a solve goes: a quaternion's sign is part of
        // what a joint's angle reads.)
        let turned: Vec<DQuat> = (rots.iter().enumerate())
            .map(|(b, q)| {
                let w = DVec3::new(by[6 * b + 3], by[6 * b + 4], by[6 * b + 5]);
                (*q * DQuat::from_scaled_axis(w)).normalize()
            })
            .collect();
        let predicted = pack(&moved, &turned);
        predicted.iter().zip(before).map(|(a, b)| a - b).collect()
    }
}

/// Moves the bodies of the component `group` of `system` with its holds, when
/// every [`ConstraintKind::Fixed`] of it has been moved from where its body is
/// by one and the same amount, none turned, and the rest of it is met (to
/// `tolerance`) or off by far less than that: as a sketch's drawing is moved
/// with its holds (`Sketch::solve`). A host moves an assembly by moving what
/// holds it; from where it was, a solve can come out a number of turns of a
/// screw off, or with crossed rods on their other side, once the move is
/// larger than the assembly. Moved with its holds, it is where it is to be:
/// a translation keeps every relation of its bodies to each other.
fn moved_with_holds(
    system: &ConstraintSystem,
    group: &[usize],
    positions: &mut [DVec3],
    rots: &[DQuat],
    tolerance: f64,
) {
    let mut by: Option<DVec3> = None;
    for &c in group {
        let ConstraintKind::Fixed {
            body,
            position,
            orientation,
        } = system.constraints[c].kind
        else {
            continue;
        };
        let turned = orientation.is_some_and(|q| {
            let apart = (q.normalize() * rots[body].inverse()).normalize();
            apart.to_scaled_axis().length() > 1.0e-12
        });
        let off = position - positions[body];
        match by {
            _ if turned => return,
            None => by = Some(off),
            Some(b) if (off - b).length() <= 1.0e-9 * (1.0 + b.length()) => {}
            Some(_) => return,
        }
    }
    let Some(by) = by.filter(|b| *b != DVec3::ZERO) else {
        return;
    };
    let mut rj = ResidualJacobian::default();
    let mut largest = 0.0_f64;
    for &c in group {
        let kind = &system.constraints[c].kind;
        if matches!(kind, ConstraintKind::Fixed { .. }) {
            continue;
        }
        ConstraintSolver::evaluate(kind, positions, rots, &mut rj);
        largest = rj.r.iter().fold(largest, |m, r| m.max(r.abs()));
    }
    if largest > tolerance && by.length() <= FAR * largest {
        return;
    }
    let mut bodies: Vec<usize> = group.iter().flat_map(|&c| system.bodies_of(c)).collect();
    bodies.sort_unstable();
    bodies.dedup();
    for b in bodies {
        positions[b] += by;
    }
}

/// Dense residual/Jacobian containers: `j[row][col]` with one column per
/// rigid-DoF (`6 · num_components` columns).
#[derive(Default)]
pub(crate) struct ResidualJacobian {
    pub(crate) r: Vec<f64>,
    pub(crate) j: Vec<Vec<f64>>,
}

impl ResidualJacobian {
    /// Makes it `rows` rows of nothing over the columns of `bodies` bodies.
    pub(crate) fn clear(&mut self, rows: usize, bodies: usize) {
        self.r.clear();
        self.r.resize(rows, 0.0);
        self.j.resize_with(rows, Vec::new);
        for row in self.j.iter_mut() {
            row.clear();
            row.resize(6 * bodies, 0.0);
        }
    }

    /// Adds to a row what it changes by with a body's translation and with its
    /// rotation.
    pub(crate) fn add(&mut self, row: usize, body: usize, translation: DVec3, rotation: [f64; 3]) {
        add_to(&mut self.j, row, body, translation, rotation);
    }
}

/// [`ResidualJacobian::add`], where the residuals are in use.
pub(crate) fn add_to(
    j: &mut [Vec<f64>],
    row: usize,
    body: usize,
    translation: DVec3,
    rotation: [f64; 3],
) {
    let columns = &mut j[row][6 * body..6 * (body + 1)];
    let entries = translation.to_array().into_iter().chain(rotation);
    for (column, v) in columns.iter_mut().zip(entries) {
        *column += v;
    }
}

/// The poses of `bodies` in `params` as they are in `from`.
fn copy_poses(params: &mut [f64], from: &[f64], bodies: &[usize]) {
    for body in bodies {
        let stored = body * STORED_PER_BODY..(body + 1) * STORED_PER_BODY;
        params[stored.clone()].copy_from_slice(&from[stored]);
    }
}

/// Moves `bodies` in `params` by up to `slide` along each axis, and turns them by
/// up to `turn` about each; `next` gives numbers between zero and one.
fn scatter(
    params: &mut [f64],
    bodies: &[usize],
    slide: f64,
    turn: f64,
    next: &mut impl FnMut() -> f64,
) {
    let mut vector = |by: f64| by * DVec3::from_array(std::array::from_fn(|_| 2.0 * next() - 1.0));
    let (mut positions, mut rotations) = unpack(params);
    for &body in bodies {
        positions[body] += vector(slide);
        let turned = rotations[body] * DQuat::from_scaled_axis(vector(turn));
        rotations[body] = turned.normalize();
    }
    copy_poses(params, &pack(&positions, &rotations), bodies);
}

impl ConstraintSolver {
    /// Create a new solver with default options.
    pub fn new() -> Self {
        Self {
            options: PoseSolveOptions::default(),
        }
    }

    /// Create solver with custom options.
    pub fn with_options(options: PoseSolveOptions) -> Self {
        Self { options }
    }

    /// Solve the constraint system using Gauss–Newton (`6 · num_components` unknowns).
    /// Fixed bodies seed the start; everything else begins at zero/identity.
    pub fn solve(&self, system: &ConstraintSystem) -> PoseSolveResult {
        let (positions, rots) = Self::seed_fixed(system);
        self.solve_from(system, positions, rots)
    }

    /// Seed fixed bodies from their constraints.
    pub fn seed_fixed(system: &ConstraintSystem) -> (Vec<DVec3>, Vec<DQuat>) {
        let n = system.num_components;
        let mut positions: Vec<DVec3> = (0..n).map(|_| DVec3::ZERO).collect();
        let mut rots: Vec<DQuat> = (0..n).map(|_| DQuat::IDENTITY).collect();
        for (_, constraint) in system.active_constraints() {
            if let ConstraintKind::Fixed {
                body,
                position,
                orientation,
            } = constraint.kind
            {
                positions[body] = position;
                if let Some(q) = orientation {
                    rots[body] = q.normalize();
                }
            }
        }
        (positions, rots)
    }

    /// Connected components over the BODY graph: constraints join the
    /// bodies they reference (solver roadmap M3, assembly edition).
    /// Groups of constraint indices, ordered by first appearance.
    /// Suppressed and removed constraints join nothing and are in no group.
    pub fn components(system: &ConstraintSystem) -> Vec<Vec<usize>> {
        // (A rigid group joins its bodies.)
        let system = &*system.solved_form();
        let mut partition = crate::system::Partition::new(system.num_components);
        for (index, _) in system.active_constraints() {
            partition.add(index, system.bodies_of(index));
        }
        partition.groups()
    }

    /// Localized assembly solve: run Newton only on the selected body
    /// components (ordinals into [`Self::components`]); untouched clusters
    /// are not iterated and their poses stay untouched (M3, assembly
    /// edition).
    pub fn solve_components(
        &self,
        system: &ConstraintSystem,
        components: &[Vec<usize>],
        only: Option<&[usize]>,
    ) -> PoseSolveResult {
        let (positions, rots) = Self::seed_fixed(system);
        self.solve_components_from(system, components, only, positions, rots)
    }

    /// [`Self::solve_components`] from an explicit warm start — the
    /// chaining form for piecewise multi-component solves.
    ///
    /// A body that a `Fixed` constraint pins in full (position and
    /// orientation) is grounded: it is placed at that pose and is not an
    /// unknown. Mates to the ground therefore couple nothing, and a
    /// selected component is solved as the independent sub-clusters it
    /// falls into once the ground is taken out — a hub with forty parts
    /// pinned to it is forty small solves, not one large one.
    ///
    /// Each sub-cluster is one Newton solve of the shared pipeline over its
    /// own bodies (six columns each): the step, the trust region and the
    /// convergence polish are the ones the 2D and
    /// 3D-geometric families use. A sub-cluster converges when the RMS of
    /// its own residuals is below the tolerance; `converged` says that every
    /// one did, and `residual` is the RMS of the whole system's residuals at
    /// the returned poses.
    ///
    /// A sub-cluster that does not converge gets the poses it started from
    /// back, so a failed solve does not scatter the parts; the ones that
    /// did converge keep their solution. One with a gear in it that fails is
    /// tried again without the gear and then with it from there, where the
    /// teeth can be next to other gaps than at the start. Grounded bodies stay
    /// at their fixed pose either way. [`PoseSolveOptions::on_failure`] can ask for
    /// the last iterate instead, and [`PoseSolveOptions::restarts`] for other
    /// starts.
    pub fn solve_components_from(
        &self,
        system: &ConstraintSystem,
        components: &[Vec<usize>],
        only: Option<&[usize]>,
        positions: Vec<DVec3>,
        rots: Vec<DQuat>,
    ) -> PoseSolveResult {
        system.assert_poses(positions.len(), rots.len());
        // A rigid group is one body (see [`crate::rigid3d::group`]).
        let host = system;
        let solved = system.solved_form();
        let system = &*solved;
        let chosen = |ordinal: &usize| only.is_none_or(|selected| selected.contains(ordinal));
        // What its holds have all been moved away from, by one and the same
        // amount, is moved with them first.
        let mut positions = positions;
        for (_, group) in components.iter().enumerate().filter(|(o, _)| chosen(o)) {
            moved_with_holds(system, group, &mut positions, &rots, self.options.tolerance);
        }
        // Grounded bodies are known, not unknowns: place them, and let the
        // clusters that hang off them come apart.
        let eqs = RigidEquations::grounded(system);
        let mut params = pack(&positions, &rots);
        let mut picked = vec![false; system.constraints.len()];
        for (_, group) in components.iter().enumerate().filter(|(o, _)| chosen(o)) {
            eqs.snap_grounded(group, &mut params);
            for &index in group {
                if let Some(picked) = picked.get_mut(index) {
                    *picked = true;
                }
            }
        }
        // The clusters of the chosen components: those of the plans the system
        // keeps, unless a grouping of the host's own cuts one of them in two.
        let plans = system.kept_plans(&eqs, &params);
        let planned: Vec<usize> = (plans.components().iter().enumerate())
            .filter(|(_, cluster)| cluster.iter().any(|&index| picked[index]))
            .map(|(ordinal, _)| ordinal)
            .collect();
        let whole = (planned.iter()).all(|&o| plans.components()[o].iter().all(|&i| picked[i]));
        let given: Vec<Vec<usize>> = if whole {
            Vec::new()
        } else {
            let groups = components.iter().enumerate().filter(|(o, _)| chosen(o));
            (groups.flat_map(|(_, group)| system::components_of(&eqs, group, &params))).collect()
        };
        let (parts, clustered) = if whole {
            (Parts::Planned(&plans), planned)
        } else {
            (Parts::Given(&given), (0..given.len()).collect())
        };
        let clusters = parts.components();

        let fixed = system.held_columns();
        let start = params.clone();
        let signature = crate::branch::of_system(&eqs, &params);
        let options = self.options.core();
        let solve_parts =
            |eqs: &RigidEquations, params: &mut [f64], parts: Parts<'_>, only: Option<&[usize]>| {
                system::solve_components(eqs, params, &fixed, parts, only, &options, |_, _| {})
            };
        let solve = |eqs: &RigidEquations, params: &mut [f64], clusters: &[Vec<usize>]| {
            solve_parts(eqs, params, Parts::Given(clusters), None)
        };
        let on_its_own = |o: &usize| self.options.restarts > 0 || eqs.is_geared(&clusters[*o]);
        let (alone, plain): (Vec<usize>, Vec<usize>) = clustered.into_iter().partition(on_its_own);
        let mut result = solve_parts(&eqs, &mut params, parts, Some(&plain));
        // One of those alone, with the teeth in the gaps they are nearest to; if
        // that cannot be, in those they are next to when all the rest is in place.
        let anew = || RigidEquations::grounded(system);
        let solve_one = |eqs: &RigidEquations, params: &mut Vec<f64>, cluster: &Vec<usize>| {
            let geared = eqs.is_geared(cluster);
            let cluster = std::slice::from_ref(cluster);
            let again = geared.then(|| params.clone());
            let mut one = solve(eqs, params, cluster);
            if let Some(mut again) = again.filter(|_| !one.converged) {
                let placed = solve(&anew().without_gears(), &mut again, cluster);
                let mut other = solve(&anew(), &mut again, cluster);
                if placed.converged && other.converged {
                    other.iterations += placed.iterations;
                    (*params, one) = (again, other);
                }
            }
            one
        };
        for cluster in alone.iter().map(|&o| &clusters[o]) {
            let mut one = solve_one(&eqs, &mut params, cluster);
            if !one.converged && self.options.restarts > 0 {
                let tree = [eqs.tree(cluster)];
                let bodies = eqs.free_bodies(cluster);
                let mut from = params.clone();
                copy_poses(&mut from, &start, &bodies);
                let mut next = uniform(NUDGE_SEED);
                // How large it is with what forms no loop met.
                let mut size = 0.0_f64;
                for tried in 0..self.options.restarts {
                    // Where it was, and then further from there each time, up to
                    // anywhere.
                    let mut there = from.clone();
                    let turn = tried.min(3) as f64;
                    if turn > 0.0 {
                        scatter(&mut there, &bodies, 0.3 * turn * size, turn, &mut next);
                    }
                    let met = solve(&anew(), &mut there, &tree);
                    one.iterations += met.iterations;
                    if !met.converged {
                        continue;
                    }
                    let at = bodies.iter().map(|&b| STORED_PER_BODY * b);
                    let at: Vec<f64> = at.flat_map(|b| there[b..b + 3].to_vec()).collect();
                    size = size.max(extent(&at));
                    let other = solve_one(&anew(), &mut there, cluster);
                    one.iterations += other.iterations;
                    if other.converged {
                        (one.converged, one.status) = (true, other.status);
                        one.residual = other.residual;
                        params = there;
                        break;
                    }
                }
            }
            result.absorb(&one);
        }
        // What is past a limit goes on from there with the limits in, and if
        // that fails once more from the start (see [`crate::limits`]).
        let limited = || RigidEquations::grounded(system).with_limits();
        let mut passed = eqs.limits(&params);
        passed.retain(|&(_, by)| by != 0.0);
        if !passed.is_empty() {
            let selected = (components.iter().enumerate())
                .filter(|(ordinal, _)| only.is_none_or(|only| only.contains(ordinal)));
            let clusters: Vec<Vec<usize>> = selected
                .flat_map(|(_, group)| system::components_of(&limited(), group, &params))
                .filter(|group| passed.iter().any(|(limit, _)| group.contains(limit)))
                .collect();
            for cluster in clusters {
                let bodies: Vec<usize> = (cluster.iter())
                    .flat_map(|&index| system.bodies_of(index))
                    .collect();
                let cluster = [cluster];
                let mut one = solve(&limited(), &mut params, &cluster);
                if !one.converged {
                    result.iterations += one.iterations;
                    copy_poses(&mut params, &start, &bodies);
                    one = solve(&limited(), &mut params, &cluster);
                }
                result.absorb(&one);
            }
        }
        // Assembled the other way round: a mate that holds either way
        // round — parallel directions, an axis in a bore — came out half a
        // turn from the side it was on (see [`crate::branch`]). The poses
        // found are kept; the status is how a host hears of it.
        crate::branch::flag_turn_over(&eqs, &params, &signature, &mut result.status);

        // The reported error counts every constraint as an equation again,
        // the grounding ones included.
        let residual = eqs.residual_of_every_constraint(&params);
        let (mut positions, mut rots) = unpack(&params);
        host.place_members(&mut positions, &mut rots);
        PoseSolveResult {
            converged: result.converged,
            status: result.status,
            residual,
            iterations: result.iterations,
            orientations: quats_to_euler_xyz(&rots),
            positions,
            rotations: rots,
        }
    }

    /// Solve from an explicit warm start (poses are NOT re-seeded) — the
    /// M4-style round-trip and drift-probe entry point.
    ///
    /// Solves every connected cluster on its own (a full solve is the
    /// composition of the per-cluster solves, as in the other families). A
    /// body no constraint references keeps its pose untouched.
    pub fn solve_from(
        &self,
        system: &ConstraintSystem,
        positions: Vec<DVec3>,
        rots: Vec<DQuat>,
    ) -> PoseSolveResult {
        let components = Self::components(system);
        let jump = self.jumped(system, &components, &positions, &rots);
        if jump.is_empty() {
            return self.solve_components_from(system, &components, None, positions, rots);
        }
        // A dimension or a drive taken far since the poses were solved: walked
        // there where the solve straight there comes out another way round
        // ([`crate::jump`]), as a sketch's is.
        let mut walking = Walking {
            solver: self,
            system: system.clone(),
            components: &components,
            params: pack(&positions, &rots),
            pending: jump,
            last: None,
        };
        let result = crate::jump::solve(&mut walking, &crate::SolveOptions::default());
        let (positions, rotations) = unpack(&walking.params);
        let mut out = walking.last.take().expect("a solve");
        out.positions = positions;
        out.rotations = rotations;
        out.converged = result.converged;
        out.status = result.status;
        out.iterations = result.iterations;
        out.residual = result.residual;
        out
    }

    /// The dimensions of geometry of `system` (distances, angles, the gaps
    /// and angles of mates) whose values the poses do not measure, each with
    /// what it measures, when one of them is a large jump from there
    /// ([`crate::jump`]) and the poses meet the rest: what a host has changed
    /// since they were solved. Empty otherwise (a start that is no solution,
    /// as a solve from a seed, is no jump).
    fn jumped(
        &self,
        system: &ConstraintSystem,
        components: &[Vec<usize>],
        positions: &[DVec3],
        rots: &[DQuat],
    ) -> Vec<(usize, f64)> {
        let mut measured = system.clone();
        let mut jump = Vec::new();
        for (c, constraint) in system.active_constraints() {
            // (Of geometry: what a joint's coordinate reads depends on how
            // many turns it has made, which the poses do not say; a drive is
            // taken by [`crate::rigid3d::Motion::drive_to`].)
            let geometric = matches!(
                constraint.kind,
                ConstraintKind::Distance { .. }
                    | ConstraintKind::Angle { .. }
                    | ConstraintKind::Mate { .. }
            );
            let (Some(value), Some(is)) = (
                system.constraint_value(c),
                system.measure(c, positions, rots),
            ) else {
                continue;
            };
            if !geometric {
                continue;
            }
            if (value - is).abs() > 1.0e-9 * (1.0 + value.abs()) {
                jump.push((c, is));
                measured.set_constraint_value(c, is);
            }
        }
        let large = |&(c, was): &(usize, f64)| {
            system
                .constraint_value(c)
                .is_some_and(|asked| crate::jump::large(was, asked))
        };
        if !jump.iter().any(large) {
            return Vec::new();
        }
        let at = self.solve_components_from(
            &measured,
            components,
            None,
            positions.to_vec(),
            rots.to_vec(),
        );
        if at.converged && at.iterations == 0 {
            jump
        } else {
            Vec::new()
        }
    }

    /// The residuals and the Jacobian of a mate at the given poses, into the
    /// buffers of `rj`, which are resized and overwritten: as many rows as
    /// the mate takes freedoms, over the six columns of every body given.
    ///
    /// The rotation columns are a body-frame rotation vector (the solver
    /// multiplies the quaternion from the right), so a vector `v` that a body
    /// carries moves with them by the body's axes, carried to world, crossed
    /// with `v` ([`turns`]).
    pub(crate) fn evaluate(
        kind: &ConstraintKind,
        positions: &[DVec3],
        rots: &[DQuat],
        rj: &mut ResidualJacobian,
    ) {
        rj.clear(kind.dof_removed(), positions.len());
        let ResidualJacobian { r, j } = rj;
        let mut add =
            |row, body, translation, rotation| add_to(j, row, body, translation, rotation);
        const STILL: [f64; 3] = [0.0; 3];
        match *kind {
            ConstraintKind::Fixed {
                body,
                position,
                orientation,
            } => {
                (positions[body] - position).write_to_slice(r);
                for (k, axis) in DVec3::AXES.into_iter().enumerate() {
                    add(k, body, axis, STILL);
                }
                if let Some(target) = orientation {
                    // r = log(q · q_tgt⁻¹). Turning the body by a small
                    // body-frame rotation δ gives q·exp(δ)·q_tgt⁻¹ =
                    // exp(r)·exp(R_tgt δ), so dr = A(r) R_tgt δ.
                    let res = fixed_orientation_residual(rots[body], target);
                    res.write_to_slice(&mut r[3..]);
                    let by = axes(target).map(|axis| log_step(res, axis));
                    for k in 0..3 {
                        add(3 + k, body, DVec3::ZERO, by.map(|v| v[k]));
                    }
                }
            }
            ConstraintKind::Coincident {
                body1: c1,
                point1,
                body2: c2,
                point2,
            } => {
                let rw1 = rots[c1].mul_vec3(point1);
                let rw2 = rots[c2].mul_vec3(point2);
                ((positions[c1] + rw1) - (positions[c2] + rw2)).write_to_slice(r);
                let (turn1, turn2) = (turns(rots[c1], rw1), turns(rots[c2], rw2));
                for (k, axis) in DVec3::AXES.into_iter().enumerate() {
                    add(k, c1, axis, turn1.map(|v| v[k]));
                    add(k, c2, -axis, turn2.map(|v| -v[k]));
                }
            }
            ConstraintKind::Distance {
                body1: c1,
                point1,
                body2: c2,
                point2,
                distance,
            } => {
                let rw1 = rots[c1].mul_vec3(point1);
                let rw2 = rots[c2].mul_vec3(point2);
                let delta = (positions[c1] + rw1) - (positions[c2] + rw2);
                let len = delta.length();
                let u = if len > 1e-14 { delta / len } else { DVec3::X };
                r[0] = len - distance;
                add(0, c1, u, turns(rots[c1], rw1).map(|v| u.dot(v)));
                add(0, c2, -u, turns(rots[c2], rw2).map(|v| -u.dot(v)));
            }
            ConstraintKind::Parallel {
                body1: c1,
                dir1,
                body2: c2,
                dir2,
            } => {
                let basis = world_tangent_basis(rots[c1], dir1);
                let d2w = world_unit_dir(rots[c2], dir2);
                for (k, e) in basis.into_iter().enumerate() {
                    let (residual, by1, by2) = across(e, rots[c1], d2w, rots[c2]);
                    r[k] = residual;
                    add(k, c1, DVec3::ZERO, by1);
                    add(k, c2, DVec3::ZERO, by2);
                }
            }
            ConstraintKind::Angle {
                body1: c1,
                dir1,
                body2: c2,
                dir2,
                ..
            }
            | ConstraintKind::Perpendicular {
                body1: c1,
                dir1,
                body2: c2,
                dir2,
            } => {
                let d1w = world_unit_dir(rots[c1], dir1);
                let d2w = world_unit_dir(rots[c2], dir2);
                let (cosine, by1, by2) = across(d1w, rots[c1], d2w, rots[c2]);
                r[0] = match *kind {
                    ConstraintKind::Angle { angle, .. } => cosine - angle.cosine(),
                    _ => cosine,
                };
                add(0, c1, DVec3::ZERO, by1);
                add(0, c2, DVec3::ZERO, by2);
            }
            ConstraintKind::Concentric {
                body1: c1,
                point1,
                dir1,
                body2: c2,
                point2,
                dir2,
            } => {
                // Four rows for four freedoms. Rows 0-1: axis 2 is parallel
                // to axis 1, as in `Parallel`. Rows 2-3: the offset between
                // the two axis points has no component across axis 1,
                // r_k = e_k · (p2w − p1w), over the same basis e_1, e_2 of
                // the plane perpendicular to axis 1.
                let basis = world_tangent_basis(rots[c1], dir1);
                let d2w = world_unit_dir(rots[c2], dir2);
                let rw1 = rots[c1].mul_vec3(point1);
                let rw2 = rots[c2].mul_vec3(point2);
                let off = (positions[c2] + rw2) - (positions[c1] + rw1);
                for (k, e) in basis.into_iter().enumerate() {
                    let (residual, by1, by2) = across(e, rots[c1], d2w, rots[c2]);
                    r[k] = residual;
                    add(k, c1, DVec3::ZERO, by1);
                    add(k, c2, DVec3::ZERO, by2);

                    // Body 1 turns the basis vector and moves p1:
                    // δr = δe·off − e·δp1. Body 2 moves p2: δr = e·δp2.
                    r[2 + k] = e.dot(off);
                    let (turn_e, turn1) = (turns(rots[c1], e), turns(rots[c1], rw1));
                    let by1 = std::array::from_fn(|jw| turn_e[jw].dot(off) - e.dot(turn1[jw]));
                    add(2 + k, c1, -e, by1);
                    add(2 + k, c2, e, turns(rots[c2], rw2).map(|v| e.dot(v)));
                }
            }
            ConstraintKind::PointOnPlane {
                body1: c1,
                plane_point,
                plane_normal,
                body2: c2,
                point,
            } => {
                // The plane rides body 1; the point is on body 2. One row:
                // the signed perpendicular distance (w2 - w1) . n1w.
                let w1 = positions[c1] + rots[c1].mul_vec3(plane_point);
                let n1w = world_unit_dir(rots[c1], plane_normal);
                let rw2 = rots[c2].mul_vec3(point);
                let w2 = positions[c2] + rw2;
                r[0] = (w2 - w1).dot(n1w);
                // Body 1 moves w1 and turns n1w: dr = -dw1.n1w + diff.dn1w
                // with dw1 = axis x rw1, dn1w = axis x n1w, which reduces to
                // axis . (n1w x off), off = w2 - t1.
                let off = w2 - positions[c1];
                let by1 = axes(rots[c1]).map(|axis| axis.dot(n1w.cross(off)));
                let by2 = axes(rots[c2]).map(|axis| axis.dot(rw2.cross(n1w)));
                add(0, c1, -n1w, by1);
                add(0, c2, n1w, by2);
            }
            ConstraintKind::Lock {
                body1: c1,
                body2: c2,
                translation: rel_t,
                rotation: rel_q,
            } => {
                // Relative-pose lock: three rows for the relative translation
                // in body 1's frame, three for the relative rotation.
                let r1i = rots[c1].inverse();
                let t_rel = r1i.mul_vec3(positions[c2] - positions[c1]);
                (t_rel - rel_t).write_to_slice(r);
                // r = log(q1⁻¹ · q2 · q_rel⁻¹) = log(E). Turning body 2 by δ2
                // gives E·exp(R_rel δ2), and turning body 1 by δ1 gives
                // exp(−δ1)·E = E·exp(−Eᵀ δ1), so dr = A(r) (R_rel δ2 − Eᵀ δ1).
                let q_err = r1i * rots[c2] * rel_q.inverse();
                let res = rotation_vector(q_err);
                res.write_to_slice(&mut r[3..]);
                let moved = axes(r1i);
                let turned = DVec3::AXES.map(|axis| t_rel.cross(axis));
                let by1 = axes(q_err.normalize().inverse()).map(|axis| log_step(res, -axis));
                let by2 = axes(rel_q).map(|axis| log_step(res, axis));
                for k in 0..3 {
                    let by_translation = DVec3::from(moved.map(|v| v[k]));
                    add(k, c1, -by_translation, turned.map(|v| v[k]));
                    add(k, c2, by_translation, STILL);
                    add(3 + k, c1, DVec3::ZERO, by1.map(|v| v[k]));
                    add(3 + k, c2, DVec3::ZERO, by2.map(|v| v[k]));
                }
            }
            ConstraintKind::Joint { joint, .. } => {
                if let Some(between) = kind.between() {
                    between.hold(joint, positions, rots, rj);
                }
            }
            ConstraintKind::Mate { .. } => {
                if let Some(mated) = kind.mated() {
                    mated.hold(positions, rots, false, |_| false, rj);
                }
            }
            ConstraintKind::Symmetric { .. } => {
                if let Some(mirrored) = kind.mirrored() {
                    mirrored.hold(positions, rots, rj);
                }
            }
            // What they say is of the joints (see `RigidEquations`).
            // (Of the joints they name, and of the curves of the system.)
            ConstraintKind::Drive { .. }
            | ConstraintKind::Gear { .. }
            | ConstraintKind::Rack { .. }
            | ConstraintKind::Coupling { .. }
            | ConstraintKind::Cam { .. }
            | ConstraintKind::Path { .. }
            | ConstraintKind::Limit { .. } => {}
        }
        // A mate of a body to itself does not change as the body moves, and
        // what its two ends add up to is rounding, which the diagnosis would
        // scale up to a row like any other. (Only the vector between two
        // points that should coincide turns with it.)
        let mut bodies = kind.bodies();
        let first = bodies.next();
        let mut rest = bodies.peekable();
        let one = rest.peek().is_some() && rest.all(|body| Some(body) == first);
        if one && !matches!(kind, ConstraintKind::Coincident { .. }) {
            rj.j.iter_mut().for_each(|row| row.fill(0.0));
        }
    }
}

/// The axes of a body, carried to world.
fn axes(rot: DQuat) -> [DVec3; 3] {
    DVec3::AXES.map(|axis| rot.mul_vec3(axis))
}

/// What a vector `v` that a body carries moves by with its three rotation
/// columns.
pub(crate) fn turns(rot: DQuat, v: DVec3) -> [DVec3; 3] {
    axes(rot).map(|axis| axis.cross(v))
}

/// The component of a direction `d2`, which turns with `rot2`, along a
/// direction `d1`, which turns with `rot1`, and what it changes by with the
/// rotation of each: δr = δd1·d2 + d1·δd2.
///
/// Over a basis of the plane across a direction (see [`world_tangent_basis`])
/// two of these say that `d2` is parallel to it: both vanish exactly when the
/// directions are parallel, either way round, and their gradients are
/// independent there, so the condition costs two equations for the two
/// freedoms it removes. (The cross product says the same in three rows of
/// rank two; the spare row then reads as a redundancy in the diagnosis.) The
/// two forms have the same sum of squares, `sin²` of the angle between the
/// directions.
pub(crate) fn across(d1: DVec3, rot1: DQuat, d2: DVec3, rot2: DQuat) -> (f64, [f64; 3], [f64; 3]) {
    (
        d1.dot(d2),
        turns(rot1, d1).map(|v| v.dot(d2)),
        turns(rot2, d2).map(|v| d1.dot(v)),
    )
}

/// The residuals and Jacobians of every active constraint of `system`, one
/// after the other.
#[cfg(test)]
fn stacked(system: &ConstraintSystem, positions: &[DVec3], rots: &[DQuat]) -> ResidualJacobian {
    let mut all = ResidualJacobian::default();
    for (_, c) in system.active_constraints() {
        let mut one = ResidualJacobian::default();
        ConstraintSolver::evaluate(&c.kind, positions, rots, &mut one);
        all.r.append(&mut one.r);
        all.j.append(&mut one.j);
    }
    all
}

#[cfg(test)]
fn l2_norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

#[cfg(test)]
pub(crate) fn apply_parameter_delta(pos: &mut [DVec3], rot: &mut [DQuat], col: usize, delta: f64) {
    let comp = col / 6;
    let dim = col % 6;
    match dim {
        0 => pos[comp].x += delta,
        1 => pos[comp].y += delta,
        2 => pos[comp].z += delta,
        3 => {
            rot[comp] = (rot[comp] * DQuat::from_scaled_axis(DVec3::X * delta)).normalize();
        }
        4 => {
            rot[comp] = (rot[comp] * DQuat::from_scaled_axis(DVec3::Y * delta)).normalize();
        }
        5 => {
            rot[comp] = (rot[comp] * DQuat::from_scaled_axis(DVec3::Z * delta)).normalize();
        }
        _ => {}
    }
}

fn quats_to_euler_xyz(quats: &[DQuat]) -> Vec<DVec3> {
    quats
        .iter()
        .map(|q| {
            let (xr, yr, zr) = q.to_euler(EulerRot::XYZ);
            DVec3::new(xr, yr, zr)
        })
        .collect()
}

fn world_unit_dir(rot: DQuat, local: DVec3) -> DVec3 {
    let v = rot.mul_vec3(local);
    let len = v.length();
    if len < 1e-14 {
        DVec3::Z
    } else {
        v / len
    }
}

/// A basis of the plane perpendicular to a body's local direction, carried
/// to world: two orthonormal vectors that turn with the body.
///
/// The basis is chosen in the body frame, from the coordinate axis the
/// direction is least aligned with. It therefore depends only on the
/// constraint's own data, not on the pose, and the world vectors vary
/// smoothly as the body moves.
fn world_tangent_basis(rot: DQuat, local: DVec3) -> [DVec3; 2] {
    let unit = local.try_normalize().unwrap_or(DVec3::Z);
    let e1 = unit.cross(least_aligned_axis(unit)).normalize();
    let e2 = unit.cross(e1);
    [rot.mul_vec3(e1), rot.mul_vec3(e2)]
}

/// The rotation vector of the rotation a quaternion stands for, taken the
/// short way round: its length is the angle, at most π.
///
/// A quaternion and its negative are the same rotation. Read off as they
/// come, one gives the angle `a` and the other `2π − a` about the opposite
/// axis, so the size of an orientation error would depend on which of the
/// two signs the poses happened to be written in.
///
/// The conversion is done here rather than through glam's
/// `to_scaled_axis`, which reports no rotation at all below about 2e-8 rad:
/// an orientation error that small would read as zero, and the residual
/// would jump at that threshold.
pub(crate) fn rotation_vector(q: DQuat) -> DVec3 {
    let q = q.normalize();
    let sign = if q.w < 0.0 { -1.0 } else { 1.0 };
    let (v, w) = (DVec3::new(q.x, q.y, q.z) * sign, q.w * sign);
    // The angle is 2·atan2(|v|, w), about v.
    let s = v.length();
    let scale = if s < 1.0e-6 {
        // atan2(s, w)/s = (1 − (s/w)²/3 + …)/w, without dividing one tiny
        // number by another.
        let x = s / w;
        2.0 * (1.0 - x * x / 3.0) / w
    } else {
        2.0 * s.arc_tangent2(w) / s
    };
    v * scale
}

/// How the rotation vector `r` of a rotation changes when the rotation is
/// followed by a small one: `log(exp(r)·exp(ε)) = r + A(r) ε + O(ε²)`, and
/// this returns `A(r) ε`.
///
/// `A` is the inverse of the right Jacobian of the rotation group,
/// `A = I + ½[r]× + c(θ)[r]×²` with `θ = |r|` and
/// `c = 1/θ² − cot(θ/2)/(2θ)`, which tends to `1/12` as `θ → 0`. It holds
/// for `θ < 2π`; the residuals keep `θ ≤ π`.
pub(crate) fn log_step(r: DVec3, epsilon: DVec3) -> DVec3 {
    let theta_sq = r.length_squared();
    let c = if theta_sq < 1.0e-6 {
        // The series, where the closed form loses its digits to
        // cancellation: c = 1/12 + θ²/720 + θ⁴/30240 + …
        1.0 / 12.0 + theta_sq / 720.0
    } else {
        let theta = theta_sq.sqrt();
        let half = 0.5 * theta;
        1.0 / theta_sq - half.cosine() / (2.0 * theta * half.sine())
    };
    let turned = r.cross(epsilon);
    epsilon + 0.5 * turned + c * r.cross(turned)
}

/// Rotation vector residual locking current orientation `q` to target `q_tgt`.
fn fixed_orientation_residual(q: DQuat, q_tgt: DQuat) -> DVec3 {
    rotation_vector(q * q_tgt.inverse())
}

impl Default for ConstraintSolver {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigid3d::constraint::Constraint;

    #[test]
    fn test_solve_fixed_constraint() {
        let mut system = ConstraintSystem::with_components(1);
        system.add_constraint(Constraint::fixed(0, DVec3::new(1.0, 2.0, 3.0)));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(result.converged);
        assert!((result.positions[0].x - 1.0).abs() < 0.01);
        assert!((result.positions[0].y - 2.0).abs() < 0.01);
        assert!((result.positions[0].z - 3.0).abs() < 0.01);
    }

    #[test]
    fn test_solve_fixed_with_orientation() {
        let tgt = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_4);
        let mut system = ConstraintSystem::with_components(1);
        system.add_constraint(Constraint::fixed_with_orientation(
            0,
            DVec3::new(0.0, 1.0, 2.0),
            tgt,
        ));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(result.converged, "error={}", result.residual);
        assert!((result.positions[0] - DVec3::new(0.0, 1.0, 2.0)).length() < 1e-5);
        let (ex, ey, ez) = tgt.to_euler(EulerRot::XYZ);
        assert!((result.orientations[0].x - ex).abs() < 1e-3);
        assert!((result.orientations[0].y - ey).abs() < 1e-3);
        assert!((result.orientations[0].z - ez).abs() < 1e-3);
    }

    #[test]
    fn test_solve_coincident_constraint() {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));
        system.add_constraint(Constraint::coincident(
            0,
            DVec3::ZERO,
            1,
            DVec3::new(1.0, 0.0, 0.0),
        ));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(result.converged);
    }

    #[test]
    fn polish_recovers_fixed_pose_bitwise_from_warm_start() {
        // The M4-style round trip: warm start slightly off the authored
        // pose. The loop converges under the tolerance, and the
        // convergence polish must pin the exactly-representable fixed
        // pose BITWISE — not merely within tolerance.
        let target = DVec3::new(1.0, 2.0, 3.0);
        let mut system = ConstraintSystem::with_components(1);
        system.add_constraint(Constraint::fixed(0, target));

        let solver = ConstraintSolver::new();
        let start = target + DVec3::new(1.0e-11, -2.0e-11, 5.0e-12);
        let raw_error = l2_norm(&stacked(&system, &[start], &[DQuat::IDENTITY]).r) / 3f64.sqrt();
        assert!(
            raw_error < solver.options.tolerance,
            "warm start must sit inside the convergence tolerance for the polish path: {raw_error:.3e}",
        );

        let result = solver.solve_from(&system, vec![start], vec![DQuat::IDENTITY]);

        assert!(result.converged, "error={}", result.residual);
        assert!(result.residual < raw_error, "polish must reduce the error");
        assert_eq!(
            result.positions[0], target,
            "polish must land bitwise on the fixed pose"
        );
    }

    #[test]
    fn test_solve_distance_constraint() {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));
        system.add_constraint(Constraint::distance(
            0,
            DVec3::ZERO,
            1,
            DVec3::new(1.0, 0.0, 0.0),
            5.0,
        ));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        let p0 = result.positions[0];
        let p1 = result.positions[1];
        let world_p0 = p0 + DVec3::ZERO;
        let world_p1 = p1 + DVec3::new(1.0, 0.0, 0.0);
        let dist = (world_p1 - world_p0).length();
        assert!(
            (dist - 5.0).abs() < 0.1,
            "Distance is {} but expected 5.0",
            dist
        );
    }

    #[test]
    fn test_three_component_chain() {
        let mut system = ConstraintSystem::with_components(3);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));
        system.add_constraint(Constraint::coincident(
            0,
            DVec3::new(1.0, 0.0, 0.0),
            1,
            DVec3::ZERO,
        ));
        system.add_constraint(Constraint::coincident(
            1,
            DVec3::new(1.0, 0.0, 0.0),
            2,
            DVec3::ZERO,
        ));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(result.converged);
    }

    #[test]
    fn test_four_component_square() {
        let mut system = ConstraintSystem::with_components(4);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));

        system.add_constraint(Constraint::distance(0, DVec3::ZERO, 1, DVec3::ZERO, 10.0));

        system.add_constraint(Constraint::distance(1, DVec3::ZERO, 2, DVec3::ZERO, 10.0));

        system.add_constraint(Constraint::distance(0, DVec3::ZERO, 3, DVec3::ZERO, 10.0));
        system.add_constraint(Constraint::distance(2, DVec3::ZERO, 3, DVec3::ZERO, 10.0));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(result.iterations > 0);
    }

    #[test]
    fn test_parallel_constraints() {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));
        system.add_constraint(Constraint::parallel(
            0,
            DVec3::new(0.0, 0.0, 1.0),
            1,
            DVec3::new(0.0, 0.0, 1.0),
        ));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(
            result.converged,
            "parallel Z mates with identity rotation should vanish"
        );
        assert!(result.residual < 1e-5);
    }

    #[test]
    fn test_perpendicular_constraint() {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));
        system.add_constraint(Constraint::perpendicular(
            0,
            DVec3::new(0.0, 0.0, 1.0),
            1,
            DVec3::new(1.0, 0.0, 0.0),
        ));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);
        assert!(result.converged);
        assert!(result.residual < 1e-5);
    }

    #[test]
    fn test_angle_constraint_aligned() {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));
        system.add_constraint(Constraint::angle(
            0,
            DVec3::new(0.0, 0.0, 1.0),
            1,
            DVec3::new(0.0, 0.0, 1.0),
            0.0,
        ));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);
        assert!(result.converged);
        assert!(result.residual < 1e-5);
    }

    #[test]
    fn test_overconstrained_system() {
        let mut system = ConstraintSystem::with_components(1);
        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));
        system.add_constraint(Constraint::fixed(0, DVec3::new(1.0, 0.0, 0.0)));

        // Two pins that disagree cannot both hold. By default the body is
        // left where the solve started: the seed, which is the last `Fixed`.
        let start = ConstraintSolver::seed_fixed(&system);
        let result = ConstraintSolver::new().solve(&system);
        assert!(!result.converged);
        assert_ne!(result.status, SolveStatus::Converged);
        assert_eq!(result.positions, start.0);
        assert_eq!(result.rotations, start.1);
        // One pin is 1 away: the RMS over the six equations of the two.
        assert!(
            (result.residual - 1.0 / 6f64.sqrt()).abs() < 1e-12,
            "{}",
            result.residual
        );

        // Asked to keep the last iterate, it reports the least-squares
        // compromise halfway between the two.
        let keep = ConstraintSolver::with_options(PoseSolveOptions {
            on_failure: FailurePolicy::KeepLast,
            ..PoseSolveOptions::default()
        });
        let result = keep.solve(&system);
        assert!(!result.converged);
        assert!((result.positions[0].x - 0.5).abs() < 0.01);
    }

    #[test]
    fn test_many_components() {
        let n = 10;
        let mut system = ConstraintSystem::with_components(n);

        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));

        for i in 1..n {
            system.add_constraint(Constraint::distance(
                i - 1,
                DVec3::ZERO,
                i,
                DVec3::ZERO,
                1.0,
            ));
        }

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(result.iterations <= 100);
    }

    #[test]
    fn test_tree_structure() {
        let mut system = ConstraintSystem::with_components(5);

        system.add_constraint(Constraint::fixed(0, DVec3::ZERO));

        system.add_constraint(Constraint::distance(0, DVec3::ZERO, 1, DVec3::ZERO, 5.0));
        system.add_constraint(Constraint::distance(1, DVec3::ZERO, 2, DVec3::ZERO, 3.0));

        system.add_constraint(Constraint::distance(0, DVec3::ZERO, 3, DVec3::ZERO, 7.0));
        system.add_constraint(Constraint::distance(3, DVec3::ZERO, 4, DVec3::ZERO, 4.0));

        let solver = ConstraintSolver::new();
        let result = solver.solve(&system);

        assert!(result.iterations > 0);
    }

    #[test]
    fn test_solver_options() {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::fixed(0, DVec3::new(5.0, 5.0, 5.0)));
        system.add_constraint(Constraint::coincident(0, DVec3::ZERO, 1, DVec3::ZERO));

        let options = PoseSolveOptions {
            max_iterations: 50,
            tolerance: 1e-8,
            damping: 0.8,
            ..PoseSolveOptions::default()
        };

        let solver = ConstraintSolver::with_options(options);
        let result = solver.solve(&system);

        assert!(result.converged);
        assert!(result.iterations <= 50);
    }
}

#[cfg(test)]
mod gate_tests {
    use super::*;
    use crate::rigid3d::constraint::Constraint;

    /// The 3D analytic-vs-FD gate (solver roadmap M6.1): at NON-identity
    /// body orientations, every analytic Jacobian column must match the
    /// central finite difference of the residual map under the solver's own
    /// body-frame quaternion parameterization.
    /// `log_step` is the derivative of the rotation vector with respect to
    /// a small rotation applied after it, from no rotation at all to almost
    /// half a turn, through the switch between its series and its closed
    /// form.
    #[test]
    fn log_step_matches_finite_differences() {
        let axes = [
            DVec3::Z,
            DVec3::new(1.0, 2.0, -1.0).normalize(),
            DVec3::new(-0.3, 0.1, 0.9).normalize(),
        ];
        // 1e-3 is where the formula changes branch (θ² = 1e-6).
        let angles = [0.0, 1.0e-9, 1.0e-4, 0.999e-3, 1.001e-3, 0.5, 2.0, 3.1];
        let h = 1.0e-6;
        for axis in axes {
            for angle in angles {
                let r = axis * angle;
                let q = DQuat::from_scaled_axis(r);
                assert!((rotation_vector(q) - r).length() < 1e-12);
                for j in 0..3 {
                    let step =
                        |s: f64| rotation_vector(q * DQuat::from_scaled_axis(DVec3::AXES[j] * s));
                    let fd = (step(h) - step(-h)) / (2.0 * h);
                    let analytic = log_step(r, DVec3::AXES[j]);
                    assert!(
                        (analytic - fd).length() < 1.0e-8,
                        "angle {angle} about {axis}, column {j}: {analytic} vs {fd}"
                    );
                }
            }
        }
    }

    /// The rotation vector is the same for a quaternion and its negative,
    /// and never longer than half a turn.
    #[test]
    fn rotation_vector_takes_the_short_way() {
        let axis = DVec3::new(1.0, 2.0, -1.0).normalize();
        for angle in [1.0e-3, 0.5, 2.0, 3.1] {
            let q = DQuat::from_axis_angle(axis, angle);
            let r = rotation_vector(q);
            assert!((r - axis * angle).length() < 1e-12, "{angle}");
            assert!((rotation_vector(-q) - r).length() < 1e-12, "{angle}");
        }
        // More than half a turn one way is less than half a turn the other.
        let r = rotation_vector(DQuat::from_axis_angle(axis, 4.0));
        let short = 2.0 * std::f64::consts::PI - 4.0;
        assert!((r + axis * short).length() < 1e-12);
        assert_eq!(rotation_vector(DQuat::IDENTITY), DVec3::ZERO);
        assert_eq!(rotation_vector(-DQuat::IDENTITY), DVec3::ZERO);

        // A rotation far too small for glam's conversion to see is still
        // measured, to its own relative precision.
        for angle in [1.0e-9, 1.0e-12, 1.0e-15] {
            let r = rotation_vector(DQuat::from_scaled_axis(axis * angle));
            assert!((r - axis * angle).length() < 1e-12 * angle, "{angle}: {r}");
            assert_eq!(
                DQuat::from_scaled_axis(axis * angle).to_scaled_axis(),
                DVec3::ZERO,
                "glam reports nothing at {angle}"
            );
        }
    }

    /// The two-row form of "parallel" and the four-row form of
    /// "concentric" measure the same misalignment as the cross products
    /// they replace: |d1 × d2| for the directions, and |(p2 − p1) × d1| for
    /// the offset between the axes.
    #[test]
    fn tangent_rows_have_the_norm_of_the_cross_products() {
        let positions = [DVec3::new(0.4, -1.0, 0.3), DVec3::new(1.2, -0.4, 0.8)];
        let rots = [
            DQuat::from_euler(EulerRot::XYZ, -0.3, 0.6, 1.1),
            DQuat::from_euler(EulerRot::XYZ, 0.5, -0.9, 0.3),
        ];
        let (point1, dir1) = (DVec3::new(0.4, -0.1, 0.2), DVec3::new(0.3, -1.2, 0.5));
        let (point2, dir2) = (DVec3::new(-0.2, 0.3, 0.1), DVec3::new(2.0, 0.1, -0.7));
        let d1w = world_unit_dir(rots[0], dir1);
        let d2w = world_unit_dir(rots[1], dir2);
        let off =
            (positions[1] + rots[1].mul_vec3(point2)) - (positions[0] + rots[0].mul_vec3(point1));

        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::parallel(0, dir1, 1, dir2));
        system.add_constraint(Constraint::concentric(0, point1, dir1, 1, point2, dir2));
        let r = stacked(&system, &positions, &rots).r;
        assert_eq!(r.len(), 2 + 4);

        let directions = d1w.cross(d2w).length();
        let offset = off.cross(d1w).length();
        assert!(directions > 0.1 && offset > 0.1, "a generic pose");
        assert!((l2_norm(&r[0..2]) - directions).abs() < 1e-14);
        assert!((l2_norm(&r[2..4]) - directions).abs() < 1e-14);
        assert!((l2_norm(&r[4..6]) - offset).abs() < 1e-14);
    }

    #[test]
    fn analytic_jacobian_matches_fd_at_rotated_pose() {
        let mut system = ConstraintSystem::with_components(3);
        system.add_constraint(Constraint::fixed_with_orientation(
            0,
            DVec3::ZERO,
            DQuat::from_rotation_y(0.7),
        ));
        system.add_constraint(Constraint::coincident(
            0,
            DVec3::new(0.5, -0.2, 0.3),
            1,
            DVec3::new(1.0, 0.5, -0.5),
        ));
        system.add_constraint(Constraint::distance(
            0,
            DVec3::new(0.2, 0.4, 0.1),
            1,
            DVec3::new(-0.3, 0.2, 0.6),
            2.5,
        ));
        // Direction-type mates: analytic Jacobians under test. The refs
        // are UNIT local directions (the analytic form omits the
        // normalization derivative by authoring contract).
        system.add_constraint(Constraint::parallel(
            1,
            DVec3::new(0.0, 1.0, 0.0),
            2,
            DVec3::new(0.6, 0.8, 0.0),
        ));
        system.add_constraint(Constraint::angle(
            0,
            DVec3::new(0.0, 0.0, 1.0),
            1,
            DVec3::new(1.0, 0.0, 0.0),
            1.1,
        ));
        system.add_constraint(Constraint::perpendicular(
            1,
            DVec3::new(0.0, 0.0, 1.0),
            2,
            DVec3::new(0.0, 1.0, 0.0),
        ));
        system.add_constraint(Constraint::concentric(
            1,
            DVec3::new(0.4, -0.1, 0.2),
            DVec3::new(0.0, 0.0, 1.0),
            2,
            DVec3::new(-0.2, 0.3, 0.1),
            DVec3::new(0.0, 1.0, 0.0),
        ));
        // Point-on-plane: the plane rides body 1, the point is on body 2.
        system.add_constraint(Constraint::point_on_plane(
            1,
            DVec3::new(0.3, 0.2, -0.1),
            DVec3::new(0.0, 0.0, 1.0),
            2,
            DVec3::new(0.1, -0.4, 0.6),
        ));
        // Relative-pose lock between bodies 1 and 2.
        system.add_constraint(Constraint::lock(
            1,
            2,
            DVec3::new(0.7, -0.2, 0.4),
            DQuat::from_euler(EulerRot::XYZ, 0.2, 0.3, -0.1),
        ));

        // The same two mates again, on directions that are neither unit
        // length nor along a coordinate axis: the rows are built on a basis
        // of the plane across the first direction, and its choice must not
        // show in the derivative.
        system.add_constraint(Constraint::parallel(
            2,
            DVec3::new(0.3, -1.2, 0.5),
            1,
            DVec3::new(2.0, 0.1, -0.7),
        ));
        system.add_constraint(Constraint::concentric(
            2,
            DVec3::new(0.6, 0.1, -0.3),
            DVec3::new(-0.4, 0.2, 1.5),
            0,
            DVec3::new(0.2, -0.5, 0.4),
            DVec3::new(1.0, 1.0, 0.2),
        ));
        // Both directions on one body: the residual cannot change. (A mate
        // of a body with itself is refused by `add_constraint`, as `validate`
        // names it; its rows are what is under test, so it is put in the
        // public list directly.)
        system.constraints.push(Constraint::parallel(
            1,
            DVec3::new(0.2, 0.9, -0.4),
            1,
            DVec3::new(1.0, 0.3, 0.5),
        ));

        // So with every other mate between a body and itself, but for the
        // vector between two of its points.
        let (p, q) = (DVec3::new(0.4, -0.3, 0.2), DVec3::new(-0.1, 0.5, 0.7));
        system.constraints.push(Constraint::coincident(1, p, 1, q));
        system
            .constraints
            .push(Constraint::distance(1, p, 1, q, 0.9));
        system.constraints.push(Constraint::angle(1, p, 1, q, 0.8));
        system
            .constraints
            .push(Constraint::perpendicular(1, p, 1, q));
        system
            .constraints
            .push(Constraint::point_on_plane(1, p, q, 1, q));
        system.constraints.push(Constraint::lock(
            1,
            1,
            DVec3::new(0.1, 0.2, 0.3),
            DQuat::from_rotation_x(0.4),
        ));

        // A full pose asked of body 2 that it is far from: the orientation
        // rows away from zero error.
        system.add_constraint(Constraint::fixed_with_orientation(
            2,
            DVec3::new(0.5, 1.5, -0.5),
            DQuat::from_euler(EulerRot::XYZ, 0.3, -0.2, 0.9),
        ));

        // Body 1 sits at a non-identity orientation — the regime where a
        // world-axis vs body-axis basis mixup in the analytic columns shows.
        let positions = vec![
            DVec3::ZERO,
            DVec3::new(1.2, -0.4, 0.8),
            DVec3::new(0.3, 2.0, -1.0),
        ];
        let rots = vec![
            DQuat::from_rotation_y(0.7),
            DQuat::from_euler(EulerRot::XYZ, 0.5, -0.9, 0.3),
            DQuat::from_rotation_z(-1.1),
        ];

        let rj = stacked(&system, &positions, &rots);

        // FD reference helper: a full rebuild per perturbed pose, residuals
        // extracted from the joint residual+Jacobian pass.
        let residuals_at = |pp: &[DVec3], rp: &[DQuat]| -> Vec<f64> { stacked(&system, pp, rp).r };

        // Full finite-difference reference over the same parameterization.
        let m = rj.r.len();
        let cols = positions.len() * 6;
        let mut jfd = vec![vec![0.0_f64; cols]; m];
        for col in 0..cols {
            let mut pp = positions.to_vec();
            let mut rp = rots.to_vec();
            apply_parameter_delta(&mut pp, &mut rp, col, FD_EPS);
            let mut pm = positions.to_vec();
            let mut rm = rots.to_vec();
            apply_parameter_delta(&mut pm, &mut rm, col, -FD_EPS);
            let fp = residuals_at(&pp, &rp);
            let fm = residuals_at(&pm, &rm);
            for row in 0..m {
                jfd[row][col] = (fp[row] - fm[row]) / (2.0 * FD_EPS);
            }
        }

        let mut bad = 0usize;
        for row in 0..m {
            for col in 0..cols {
                let (va, vf) = (rj.j[row][col], jfd[row][col]);
                if (va - vf).abs() > 1.0e-5 * (1.0 + vf.abs()) {
                    println!("DRIFT row {row} col {col}: analytic {va} vs fd {vf}");
                    bad += 1;
                }
            }
        }
        assert_eq!(bad, 0, "analytic Jacobian drifts at a rotated pose");
    }
}

#[cfg(test)]
mod assembly_acceptance {
    use super::*;
    use crate::rigid3d::constraint::Constraint;

    /// Ground + one body pinned by THREE coincident pairs (9 consistent
    /// equations over 6 DOF): a fully determined assembly whose solution
    /// is the authored pose. M6.1 acceptance: converges; pose drifts
    /// re-solve back within 1e-9; re-solve from the same start is bitwise
    /// deterministic.
    fn build() -> ConstraintSystem {
        let mut system = ConstraintSystem::with_components(2);
        system.add_constraint(Constraint::fixed_with_orientation(
            0,
            DVec3::ZERO,
            DQuat::IDENTITY,
        ));
        // Body 1 authored at t=(1,0,1), R=I: its locals (0,0,0)/(2,0,0)/
        // (0,3,1) land on the ground targets below.
        system.add_constraint(Constraint::coincident(
            0,
            DVec3::new(1.0, 0.0, 1.0),
            1,
            DVec3::new(0.0, 0.0, 0.0),
        ));
        system.add_constraint(Constraint::coincident(
            0,
            DVec3::new(3.0, 0.0, 1.0),
            1,
            DVec3::new(2.0, 0.0, 0.0),
        ));
        system.add_constraint(Constraint::coincident(
            0,
            DVec3::new(1.0, 3.0, 2.0),
            1,
            DVec3::new(0.0, 3.0, 1.0),
        ));
        system
    }

    const TOL: f64 = 1e-9;

    #[test]
    fn two_body_assembly_solves_and_round_trips() {
        let system = build();
        let solver = ConstraintSolver::new();
        let r0 = solver.solve(&system);
        assert!(r0.converged, "error {}", r0.residual);
        let t0 = r0.positions[1];
        assert!(
            (t0 - DVec3::new(1.0, 0.0, 1.0)).length() < 1e-7,
            "t0 {t0:?}"
        );

        // Pose excursion: shove the free body well off its solution,
        // re-solve — it must return within the contract tolerance.
        let mut pos = r0.positions.clone();
        let mut rot = r0.rotations.clone();
        pos[1] += DVec3::new(0.4, -0.3, 0.6);
        rot[1] = (rot[1] * DQuat::from_scaled_axis(DVec3::new(0.05, -0.08, 0.03))).normalize();
        let r1 = solver.solve_from(&system, pos, rot);
        assert!(r1.converged, "re-solve error {}", r1.residual);
        assert!(
            (r1.positions[1] - t0).length() < TOL,
            "round-trip translation drift {:?}",
            r1.positions[1] - t0
        );
        let qerr = (r1.rotations[1] * r0.rotations[1].inverse()).normalize();
        assert!(
            qerr.to_scaled_axis().length() < TOL,
            "round-trip rotation drift {:?}",
            qerr.to_scaled_axis()
        );

        // Determinism: the same excursion re-solved is bitwise identical.
        let mut pos2 = r0.positions.clone();
        let mut rot2 = r0.rotations.clone();
        pos2[1] += DVec3::new(0.4, -0.3, 0.6);
        rot2[1] = (rot2[1] * DQuat::from_scaled_axis(DVec3::new(0.05, -0.08, 0.03))).normalize();
        let r2 = solver.solve_from(&system, pos2, rot2);
        assert_eq!(
            r1.positions[1], r2.positions[1],
            "re-solve must be deterministic"
        );
    }

    /// Localized assembly solve (M3, assembly edition): a lone fixed body
    /// forms its own component; re-solving only the main cluster leaves
    /// the lone body bitwise untouched, and the piecewise solve lands on
    /// the same poses as the all-at-once solve.
    #[test]
    fn per_component_solve_matches_and_skips_untouched() {
        // build() + a lone fixed body far away.
        let mut system = build();
        system.num_components = 3;
        system.add_constraint(Constraint::fixed_with_orientation(
            2,
            DVec3::new(50.0, 0.0, 0.0),
            DQuat::from_rotation_z(0.3),
        ));

        let solver = ConstraintSolver::new();
        let comps = ConstraintSolver::components(&system);
        assert_eq!(comps.len(), 2, "main cluster + lone body: {comps:?}");

        let all = system.clone();
        let r_all = solver.solve(&all);
        assert!(r_all.converged);

        // Piecewise: solve component 0, then component 1, chaining the
        // warm start through.
        let (seed_pos, seed_rot) = ConstraintSolver::seed_fixed(&system);
        let r0 = solver.solve_components_from(
            &system,
            &comps,
            Some(&[0]),
            seed_pos.clone(),
            seed_rot.clone(),
        );
        assert!(r0.converged);
        let r1 =
            solver.solve_components_from(&system, &comps, Some(&[1]), r0.positions, r0.rotations);
        assert!(r1.converged);
        for (a, b) in r_all.positions.iter().zip(r1.positions.iter()) {
            assert!(
                (a - b).length() < 1e-9,
                "per-component divergence {a:?} vs {b:?}"
            );
        }

        // Untouched-cluster skip: excursions to the main cluster leave the
        // lone body bitwise at its seeded pose.
        let lone_before = seed_pos[2];
        let mut pos = r_all.positions.clone();
        let mut rot = r_all.rotations.clone();
        pos[1] += DVec3::new(0.7, 0.2, -0.4);
        rot[1] = (rot[1] * DQuat::from_scaled_axis(DVec3::new(0.1, 0.0, -0.05))).normalize();
        let r = solver.solve_components_from(&system, &comps, Some(&[0]), pos, rot);
        assert!(r.converged);
        assert_eq!(r.positions[2], lone_before, "untouched cluster moved");
    }
}

/// Each of `variants` — dimensions and drives of `system` and the values to
/// give them — solved on a copy of it from `positions` and `rotations`, with
/// `options`: what each came to, with its poses. The system is not touched;
/// a constraint that has no value to give is left as it is. With the `rayon`
/// feature they are solved side by side; each comes out the same either way,
/// to the last bit. (As [`crate::Sketch::solve_variants`] does a 2D
/// sketch's.)
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`]).
pub fn assembly_solve_variants(
    system: &ConstraintSystem,
    positions: &[DVec3],
    rotations: &[DQuat],
    variants: &[Vec<(usize, f64)>],
    options: &PoseSolveOptions,
) -> Vec<PoseSolveResult> {
    system.assert_poses(positions.len(), rotations.len());
    let one = |values: &Vec<(usize, f64)>| {
        let mut copy = system.clone();
        for &(c, value) in values {
            copy.set_constraint_value(c, value);
        }
        let solver = ConstraintSolver::with_options(options.clone());
        solver.solve_from(&copy, positions.to_vec(), rotations.to_vec())
    };
    #[cfg(feature = "rayon")]
    {
        use rayon::prelude::*;
        variants.par_iter().map(one).collect()
    }
    #[cfg(not(feature = "rayon"))]
    {
        variants.iter().map(one).collect()
    }
}
