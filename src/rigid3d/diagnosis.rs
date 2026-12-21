//! Rank-revealing diagnosis for assembly constraint systems (solver
//! roadmap M6.2) — the 2D [`crate::diagnosis`] machinery applied to the
//! rigid-pose Jacobian.
//!
//! The assembly Jacobian (m equations × 6·n pose columns) is analyzed by a
//! sparse elimination, per BODY-CLUSTER of the constraint graph (constraints
//! joining different bodies are trivially independent). Dependent rows are
//! classified by whether their residual is the combination of those of the
//! independent rows that they are themselves:
//!
//! - **redundant** — dependent and consistent (a duplicate or implied
//!   mate; removable without changing the assembly's solution);
//! - **conflicting** — dependent and inconsistent, in a cluster that a
//!   solve does not meet;
//! - **partially_redundant** — the gray band, informational.
//!
//! `dof` is the true assembly DOF: 6·num_components − Σ rank over
//! clusters (bodies claimed by no constraint count their 6 fully).
//!
//! **Pose discipline**: rank is pose-dependent, so the caller chooses the
//! pose deliberately: read it at a solved pose. Whether a dependent row
//! agrees is only sure on a solution: a mate that is implied by the others
//! there disagrees with them, to first order, at a pose off it. So a
//! cluster that reads as conflicting at the given pose is solved first, by
//! the default [`ConstraintSolver`] from that pose, and read where the solve
//! leaves it: at its solution when it solves, at the given pose (which a
//! failed solve gives back) when it does not. The same as the 2D diagnosis
//! (see [`crate::diagnosis`], "Geometry that has not been solved yet").

use crate::rigid3d::equations::{pack, RigidEquations, COLUMNS_PER_BODY};
use crate::rigid3d::{ConstraintSolver, ConstraintSystem, Point3};
use crate::system::{self, Equations as _, NoGauge};
use glam::{DQuat, DVec3};

pub use crate::diagnosis::{CONSIST_TOL, PARTIAL_TOL, RANK_REL_TOL};

/// Diagnose an assembly at the given pose (see the pose discipline in the
/// module docs): a cluster that reads as conflicting there is solved first,
/// from that pose, and read where the solve leaves it.
///
/// The constraints are reported by their slot in `system.constraints`, as
/// [`status`] and [`conflicts`] report them (and as the sketches do); a host
/// reads them by its own names through [`ConstraintSystem::names`].
///
/// This is the shared diagnosis of the crate-internal `system` module run
/// over the rigid-pose equations: six columns per body. Suppressed and
/// removed constraints take no part, and a removed component counts no
/// freedom.
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn diagnose(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> crate::Diagnosis {
    system.assert_poses(positions.len(), rots.len());
    // A rigid group is one body (see [`crate::rigid3d::group`]).
    let solved = system.solved_form();
    let system = &*solved;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let settle = |d: &crate::Diagnosis| settled(system, positions, rots, d);
    system::diagnose_settled(
        &RigidEquations::new(system),
        &params,
        &fixed,
        &NoGauge,
        &settle,
    )
}

/// The state of every body and every constraint of an assembly at the
/// given pose (see [`crate::status`] and [`crate::Sketch::status`]): the
/// entities are the bodies (`ComponentId`s; `None` for a removed one), the
/// constraints are indexed by their slot in `system.constraints`. A body is under-defined when
/// some coordinate of it can still move ([`mobility`]); grounded bodies are
/// held by their rows. As with [`diagnose`], read it at a solved pose: a
/// cluster that reads as conflicting at the given pose is read where a solve
/// of it leaves it, and whether a constraint is met where the pose stands.
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn status(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> crate::status::Status {
    system.assert_poses(positions.len(), rots.len());
    // A rigid group is one body, and each of its bodies is as defined as it
    // is (see [`crate::rigid3d::group`]).
    let stands = system.stands_for();
    let solved = system.solved_form();
    let system = &*solved;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let eqs = RigidEquations::new(system);
    let removed = |b: usize| system.is_component_removed(b);
    let of_constraint = |c: usize| system.bodies_of(c).collect();
    let witness = |candidates: &[usize], rank: usize| {
        let (w, at, turned) = witness(system, positions, rots)?;
        // At a generic pose no set of constraints has a lower rank than
        // here: with the same rank overall, every constraint that could go
        // here can go there too.
        let (eqs, params, fixed) = (
            RigidEquations::new(&w),
            pack(&at, &turned),
            w.held_columns(),
        );
        let (there, spares) = crate::status::diagnose(&eqs, &params, &fixed, &NoGauge);
        if there.rank == rank {
            return Some(candidates.to_vec());
        }
        Some(crate::status::removable(
            &eqs, &params, &fixed, &NoGauge, &spares, candidates,
        ))
    };
    let mut status = crate::status::status_of(
        &eqs,
        &params,
        &fixed,
        &NoGauge,
        crate::status::Entities {
            witness: Some(&witness),
            removed: &removed,
            count: system.num_components,
            params_of: &|b| b * COLUMNS_PER_BODY..(b + 1) * COLUMNS_PER_BODY,
            of_constraint: &of_constraint,
            settle: &|d| settled(system, positions, rots, d),
        },
    );
    // A limit is no equation of those. It is kept or it is not.
    for (c, by) in eqs.limits(&params) {
        status.constraints[c] = if by.abs() <= CONSIST_TOL {
            crate::ConstraintStatus::Met
        } else {
            crate::ConstraintStatus::Unmet
        };
    }
    for (body, stands) in stands.into_iter().enumerate() {
        if let Some(stands) = stands {
            status.entities[body] = status.entities[stands];
        }
    }
    status
}

/// How each body can still move, in geometric terms (see
/// [`crate::freedom`]): per body (`None` for a removed one) the motions
/// left to it while the other bodies may move along — empty exactly when
/// [`status`] does not call it under-defined — and those left with every
/// other body held: the joint its mates leave it relative to its
/// neighbours (a turn about an axis, a slide, a ball joint's three turns
/// about a point). As with [`diagnose`], read it at a solved pose.
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn freedoms(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> Vec<Option<crate::freedom::EntityFreedom<crate::freedom::Motion3>>> {
    system.assert_poses(positions.len(), rots.len());
    // Each body of a rigid group where the group has it, locked to it.
    let (positions, rots) = &placed(system, positions, rots);
    let locked = system.locked_form();
    let system = &*locked;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let spaces = crate::status::motion_spaces(
        &RigidEquations::new(system),
        &params,
        &fixed,
        &NoGauge,
        system.num_components,
        &|b| b * COLUMNS_PER_BODY..(b + 1) * COLUMNS_PER_BODY,
        true,
    );
    let frame = |b: usize| {
        (!system.is_component_removed(b)).then(|| crate::freedom::frame_body(positions[b], rots[b]))
    };
    crate::freedom::freedoms_of(&spaces, &frame, crate::freedom::to_3d)
}

/// The constraints (by slot in `system.constraints`) that conflict, as
/// minimal sets with a suggestion each (see [`crate::conflict`]): for every
/// cluster that a solve with the default [`ConstraintSolver`] options from
/// the given pose cannot satisfy, nor, when that solve stalls, one from a
/// pose nudged off it, sets of constraints that cannot all hold while any
/// one of them could go, newest first. Each test is a solve of a copy of
/// the system (two when it stalls).
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn conflicts(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> Vec<crate::conflict::Conflict> {
    system.assert_poses(positions.len(), rots.len());
    let solved = system.solved_form();
    let system = &*solved;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let eqs = RigidEquations::new(system);
    let diagnosis = system::diagnose(&eqs, &params, &fixed, &NoGauge);
    // A limit joins what it is between: it can be what does not go.
    let limited = RigidEquations::new(system).with_limits();
    let components = system::components(&limited, &params);
    let active: Vec<usize> = (0..system.constraints.len())
        .filter(|&c| system.constraint_state(c) == crate::edit::ConstraintState::Active)
        .collect();
    let solver = ConstraintSolver::default();
    let fails = |on: &[usize]| {
        let mut s = system.clone();
        for &c in &active {
            if on.binary_search(&c).is_err() {
                s.set_constraint_enabled(c, false);
            }
        }
        let r = solver.solve_from(&s, positions.to_vec(), rots.to_vec());
        if r.converged || !crate::conflict::worth_retrying(r.status) {
            return !r.converged;
        }
        let (positions, rots) = nudged(system, positions, rots);
        !solver.solve_from(&s, positions, rots).converged
    };
    let groups = crate::conflict::conflicting_groups(&diagnosis);
    crate::conflict::find_conflicts(&components, &groups, &fails)
}

/// What is wrong with an assembly at the given pose, and what would mend it,
/// as [`crate::Sketch::advise`] has it of a sketch (see [`crate::advice`]):
/// each conflict ([`conflicts`]), with the value each of its dimensions and
/// drives would mend it at (the assembly solved from the pose without it
/// measures it so, and given it the constraint is in no conflict) and each of
/// its members to take out; each redundant constraint that is in no conflict,
/// to take out; and, for an assembly that can still move, the bodies that can
/// ([`freedoms`]) and the drives and dimensions that would define it
/// ([`auto_dimensions`]).
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn advise(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> Vec<crate::advice::Advice<crate::rigid3d::Constraint>> {
    system.assert_poses(positions.len(), rots.len());
    use crate::advice::{Advice, Fix, Problem};
    let mut out = Vec::new();
    let found = conflicts(system, positions, rots);
    for conflict in &found {
        let mut fixes = Vec::new();
        for &c in &conflict.constraints {
            fixes.extend(value_that_mends(system, positions, rots, c));
            fixes.push(Fix::Remove { constraint: c });
        }
        out.push(Advice {
            problem: Problem::Conflict {
                constraints: conflict.constraints.clone(),
            },
            fixes,
        });
    }
    let in_conflict = |c: &usize| found.iter().any(|k| k.constraints.contains(c));
    let d = diagnose(system, positions, rots);
    // Not one that is dependent only at this pose (`Singular`): taken out,
    // a pose off it lacks it.
    let status = (!d.redundant.is_empty()).then(|| status(system, positions, rots));
    let singular = |c: &usize| {
        (status.as_ref()).is_some_and(|s| s.constraints[*c] == crate::ConstraintStatus::Singular)
    };
    for &c in d
        .redundant
        .iter()
        .filter(|c| !in_conflict(c) && !singular(c))
    {
        out.push(Advice {
            problem: Problem::Redundant { constraint: c },
            fixes: vec![Fix::Remove { constraint: c }],
        });
    }
    if d.dof > 0 {
        let bodies = (freedoms(system, positions, rots).iter().enumerate())
            .filter(|(_, f)| f.as_ref().is_some_and(|f| !f.motions.is_empty()))
            .map(|(body, _)| body)
            .collect();
        out.push(Advice {
            problem: Problem::UnderDefined {
                dof: d.dof,
                entities: bodies,
            },
            fixes: (auto_dimensions(system, positions, rots).into_iter())
                .map(|constraint| Fix::Add { constraint })
                .collect(),
        });
    }
    out
}

/// Drives and dimensions that would define an assembly fully at the given
/// pose, as [`crate::Sketch::auto_dimensions`] has them of a sketch: a list of
/// constraints, each set to what it measures, that together take away every
/// freedom left; empty when the assembly is fully defined. Nothing is added
/// to the system.
///
/// They are offered in this order, each taken when every one of its
/// equations takes a freedom no earlier one took (so that they hold at the
/// pose and repeat nothing): a drive ([`Drive`]) of each coordinate of each
/// joint, the turn of a hinge, the slide of a slider; a body held where it
/// is, turned as it is ([`Fixed`]), or else at its origin only; and for what
/// a body can still do, distances from points of it (its origin and a step
/// along each of its axes, of the size of the assembly) to such points of
/// the first body that can no longer move.
///
/// [`Drive`]: crate::rigid3d::ConstraintKind::Drive
/// [`Fixed`]: crate::rigid3d::ConstraintKind::Fixed
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn auto_dimensions(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> Vec<crate::rigid3d::Constraint> {
    use crate::rigid3d::{Constraint, ConstraintKind};
    system.assert_poses(positions.len(), rots.len());
    // Of a rigid group, of the body that stands for it.
    let solved = system.solved_form();
    let system = &*solved;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let mut space =
        crate::autodim::NullBasis::of(&RigidEquations::new(system), &params, &fixed, &NoGauge);
    let mut out = Vec::new();
    if space.dimension() == 0 {
        return out;
    }
    let count = system.num_components;
    // Whether `c` takes freedoms (and then they are taken): its rows, of it
    // alone after the joint it drives (which it then names as the first
    // constraint), if it drives one.
    let offer = |c: &Constraint,
                 joint: Option<&Constraint>,
                 space: &mut crate::autodim::NullBasis| {
        let mut probe = ConstraintSystem::with_components(count);
        let mut alone = *c;
        if let (Some(joint), ConstraintKind::Drive { joint: of, .. }) = (joint, &mut alone.kind) {
            probe.constraints.push(*joint);
            *of = 0;
        }
        probe.constraints.push(alone);
        let index = probe.constraints.len() - 1;
        let eqs = RigidEquations::new(&probe);
        space.take(&crate::autodim::rows_at(&eqs, index, &params, &fixed))
    };
    // The coordinates of the joints.
    for (index, c) in system.constraints.iter().enumerate() {
        if !system.is_active(index) {
            continue;
        }
        let ConstraintKind::Joint { joint, .. } = c.kind else {
            continue;
        };
        for &coordinate in joint.coordinates() {
            let Some(value) = system.joint_coordinate(index, coordinate, positions, rots) else {
                continue;
            };
            let drive = Constraint::drive(index, coordinate, value);
            if offer(&drive, Some(c), &mut space) {
                out.push(drive);
            }
        }
    }
    // Bodies held where they are.
    let live: Vec<usize> = (0..count)
        .filter(|&b| !system.is_component_removed(b) && !system.rides(b))
        .collect();
    let moves = |b: usize, space: &crate::autodim::NullBasis| {
        (b * COLUMNS_PER_BODY..(b + 1) * COLUMNS_PER_BODY).any(|c| space.moves(c))
    };
    for &b in &live {
        if !moves(b, &space) {
            continue;
        }
        let held = |orientation: Option<DQuat>| {
            Constraint::new(ConstraintKind::Fixed {
                body: b,
                position: positions[b],
                orientation,
            })
        };
        for c in [held(Some(rots[b])), held(None)] {
            if offer(&c, None, &mut space) {
                out.push(c);
                break;
            }
        }
    }
    // What is left, by distances to the first body that cannot move.
    let Some(&ground) = live.iter().find(|&&b| !moves(b, &space)) else {
        return out;
    };
    let coordinates: Vec<f64> = positions.iter().flat_map(|p| p.to_array()).collect();
    let size = crate::numerics::extent(&coordinates).max(1.0);
    let steps = [
        DVec3::ZERO,
        DVec3::X * size,
        DVec3::Y * size,
        DVec3::Z * size,
    ];
    let at = |b: usize, local: DVec3| positions[b] + rots[b] * local;
    for &b in &live {
        for &on in &steps {
            for &to in &steps {
                if b == ground || !moves(b, &space) {
                    break;
                }
                let distance = at(b, on).distance(at(ground, to));
                if distance <= 1e-9 * size {
                    continue;
                }
                let c = Constraint::distance(b, on, ground, to, distance);
                if offer(&c, None, &mut space) {
                    out.push(c);
                }
            }
        }
    }
    out
}

/// The value of dimension or drive `c`, of a conflict, that the rest of the
/// assembly make it: what it measures once the assembly is solved from the
/// pose without it; none for a constraint without a value, or one still in a
/// conflict given that value, there where the assembly solved without it (as
/// [`crate::Sketch::advise`] asks it).
fn value_that_mends(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
    c: usize,
) -> Option<crate::advice::Fix<crate::rigid3d::Constraint>> {
    let now = system.constraint_value(c)?;
    let mut without = system.clone();
    without.set_constraint_enabled(c, false);
    let solved =
        ConstraintSolver::default().solve_from(&without, positions.to_vec(), rots.to_vec());
    if !solved.converged {
        return None;
    }
    let value = without.measure(c, &solved.positions, &solved.rotations)?;
    let mut mended = system.clone();
    if !mended.set_constraint_value(c, value) {
        return None;
    }
    let there = conflicts(&mended, &solved.positions, &solved.rotations);
    let still = there.iter().any(|k| k.constraints.contains(&c));
    (!still).then_some(crate::advice::Fix::SetValue {
        constraint: c,
        value,
        now,
    })
}

/// The pose, packed, that a solve with the default [`ConstraintSolver`]
/// from `positions` and `rots` gives the clusters that hold a constraint
/// `diagnosis` names conflicting (see [`crate::diagnosis`]); `None` when
/// there are none, or the solve moved nothing.
/// The poses with each body of a rigid group where the group has it.
fn placed(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> (Vec<Point3>, Vec<DQuat>) {
    let (mut positions, mut rots) = (positions.to_vec(), rots.to_vec());
    system.place_members(&mut positions, &mut rots);
    (positions, rots)
}

fn settled(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
    diagnosis: &crate::Diagnosis,
) -> Option<Vec<f64>> {
    if diagnosis.conflicting.is_empty() {
        return None;
    }
    let components = ConstraintSolver::components(system);
    let only = crate::conflict::in_conflict(&components, diagnosis);
    let solver = ConstraintSolver::default();
    let r = solver.solve_components_from(
        system,
        &components,
        Some(&only),
        positions.to_vec(),
        rots.to_vec(),
    );
    let at = pack(&r.positions, &r.rotations);
    (at != pack(positions, rots)).then_some(at)
}

/// The assembly at a pose of the same relations away from the given one, as
/// a 2D sketch's witness is (see [`crate::Sketch::status`]): every dimension,
/// hold and limit set aside, every body moved off by up to a tenth of the span
/// of the positions and turned by up to a tenth of a radian about each axis,
/// solved, then each dimension and hold given back with what it measures
/// there (a limit stays aside). `None` when that solve does not converge.
fn witness(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> Option<(ConstraintSystem, Vec<Point3>, Vec<DQuat>)> {
    use crate::edit::ConstraintState;
    use crate::rigid3d::ConstraintKind;
    let mut w = system.clone();
    let limits: Vec<usize> = (RigidEquations::new(system).limits(&pack(positions, rots)))
        .into_iter()
        .map(|(c, _)| c)
        .collect();
    let dimensions: Vec<usize> = (0..w.constraints.len())
        .filter(|&c| w.constraint_state(c) == ConstraintState::Active && !limits.contains(&c))
        .filter(|&c| {
            let kind = &w.constraints[c].kind;
            kind.value().is_some() || matches!(kind, ConstraintKind::Fixed { .. })
        })
        .collect();
    for &c in dimensions.iter().chain(&limits) {
        w.set_constraint_enabled(c, false);
    }
    let coordinates: Vec<f64> = positions.iter().flat_map(|p| p.to_array()).collect();
    let size = crate::numerics::extent(&coordinates);
    let mut next = crate::numerics::uniform(0x5717_E55E);
    let mut offset = || DVec3::new(next() * 2.0 - 1.0, next() * 2.0 - 1.0, next() * 2.0 - 1.0);
    let (mut at, mut turned) = (positions.to_vec(), rots.to_vec());
    for b in (0..at.len()).filter(|&b| !w.is_component_removed(b)) {
        at[b] += offset() * (0.1 * size);
        turned[b] = (DQuat::from_scaled_axis(offset() * 0.1) * turned[b]).normalize();
    }
    let solved = ConstraintSolver::default().solve_from(&w, at, turned);
    if !solved.converged {
        return None;
    }
    let (at, turned) = (solved.positions, solved.rotations);
    for &c in &dimensions {
        w.set_constraint_enabled(c, true);
        if let ConstraintKind::Fixed {
            body, orientation, ..
        } = w.constraints[c].kind
        {
            w.constraints[c].kind = ConstraintKind::Fixed {
                body,
                position: at[body],
                orientation: orientation.map(|_| turned[body]),
            };
        } else {
            let measured = w.measure(c, &at, &turned)?;
            w.constraints[c].kind.set_value(measured);
        }
    }
    Some((w, at, turned))
}

/// The poses a conflict test that stalled starts again from (see
/// [`crate::conflict`]): every body that is not removed moved by up to
/// `NUDGE` of the span of the positions (one when they span nothing) along
/// each axis and turned by up to `NUDGE` radians about each, the same
/// every time.
fn nudged(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> (Vec<Point3>, Vec<DQuat>) {
    use crate::conflict::{NUDGE, NUDGE_SEED};
    let coordinates: Vec<f64> = positions.iter().flat_map(|p| p.to_array()).collect();
    let size = crate::numerics::extent(&coordinates);
    let mut next = crate::numerics::uniform(NUDGE_SEED);
    let mut offset = || DVec3::new(next() * 2.0 - 1.0, next() * 2.0 - 1.0, next() * 2.0 - 1.0);
    let mut positions = positions.to_vec();
    let mut rots = rots.to_vec();
    for b in 0..positions.len() {
        if system.is_component_removed(b) {
            continue;
        }
        positions[b] += offset() * (NUDGE * size);
        rots[b] = (DQuat::from_scaled_axis(offset() * NUDGE) * rots[b]).normalize();
    }
    (positions, rots)
}

/// How the driven dimension `driven` (a `Distance`, an `Angle`, a `Drive`, or
/// the gap or the angle of a `Mate`, not necessarily in the system) follows the driving ones at the given pose
/// (see [`crate::sensitivity`] and [`crate::Sketch::sensitivities`]): for
/// every active one of those that it depends on, its slot and `∂m/∂v`,
/// ascending. `None` when it is not determined or has no value, and
/// when it does not fit the system ([`ConstraintSystem::check_constraint`]).
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn sensitivities(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
    driven: &crate::rigid3d::Constraint,
) -> Option<Vec<(usize, f64)>> {
    system.assert_poses(positions.len(), rots.len());
    system.check_constraint(driven).ok()?;
    let driven = &system.carry_constraint(driven);
    let solved = system.solved_form();
    let system = &*solved;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    // The diagnosis's view: a full `Fixed` is six equations on its body,
    // not a body taken out of the unknowns.
    let eqs = RigidEquations::new(system);
    // Beside the others, set to what it measures.
    let mut with = system.clone();
    let slot = with.add_constraint(*driven);
    let value = with.measure(slot, positions, rots)?;
    with.set_constraint_value(slot, value);
    let mut rows: Vec<system::SparseRow> = vec![Vec::new()];
    RigidEquations::new(&with).jacobian(slot, &params, &mut rows);
    let slope = with.constraints[slot].kind.value_slope()?;
    // (The first equation of a mate has its value.)
    let slope_of = |j: usize, row: usize| {
        let slope = system.constraints[j].kind.value_slope();
        slope.filter(|_| row == 0)
    };
    crate::sensitivity::sensitivities(&eqs, &params, &fixed, &NoGauge, &rows[0], slope, &slope_of)
}

/// How each body's pose follows the dimensions and drives at the given pose
/// (see [`crate::Sketch::derivatives`]), six numbers a body: per body, the
/// rates of its move along world X, Y and Z and of its turn about its own x,
/// y and z axes (as [`mobility`] numbers its coordinates), each `(constraint,
/// rate)` for every active dimension and drive it depends on, or `None` where
/// it is not determined (the body can move so with nothing changing); nothing
/// for a body that is held. Read it at a solved pose.
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn derivatives(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> crate::Derivatives {
    system.assert_poses(positions.len(), rots.len());
    // Each body of a rigid group where the group has it, locked to it.
    let (positions, rots) = &placed(system, positions, rots);
    let locked = system.locked_form();
    let system = &*locked;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let eqs = RigidEquations::new(system);
    // (The first equation of a mate has its value.)
    let slope_of = |j: usize, row: usize| {
        let slope = system.constraints[j].kind.value_slope();
        slope.filter(|_| row == 0)
    };
    crate::sensitivity::parameter_derivatives(&eqs, &params, &fixed, &NoGauge, &slope_of)
}

/// A what-if probe of an assembly at the given pose (see
/// [`crate::whatif`]): [`AssemblyWhatIf::would_add`] tells what one more
/// mate would do without diagnosing the assembly again.
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn what_if<'a>(
    system: &'a ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> AssemblyWhatIf<'a> {
    system.assert_poses(positions.len(), rots.len());
    // A rigid group is one body (see [`crate::rigid3d::group`]).
    let solved = system.solved_form();
    let held = solved.held_columns();
    AssemblyWhatIf {
        host: system,
        positions: positions.to_vec(),
        rots: rots.to_vec(),
        probe: crate::whatif::Probe::new(
            RigidEquations::of(solved.clone()),
            pack(positions, rots),
            held,
            NoGauge,
        ),
        system: solved,
    }
}

/// A what-if probe of an assembly (see [`what_if`]).
pub struct AssemblyWhatIf<'a> {
    /// The system as given.
    host: &'a ConstraintSystem,
    /// As it is solved.
    system: std::borrow::Cow<'a, ConstraintSystem>,
    positions: Vec<Point3>,
    rots: Vec<DQuat>,
    probe: crate::whatif::Probe<RigidEquations<'a>, NoGauge>,
}

impl AssemblyWhatIf<'_> {
    /// What adding `constraint` would do, as [`diagnose`] would have it
    /// with the constraint added (see [`crate::WhatIf::would_add`]). As in
    /// the diagnosis, a full `Fixed` (with orientation) is six equations on
    /// its body: on a free body it is independent and takes six freedoms.
    ///
    /// # Panics
    ///
    /// If `constraint` does not fit the system, as
    /// [`ConstraintSystem::add_constraint`] panics: ask
    /// [`ConstraintSystem::check_constraint`] first.
    pub fn would_add(&self, constraint: &crate::rigid3d::Constraint) -> crate::whatif::Addition {
        if let Err(errors) = self.host.check_constraint(constraint) {
            panic!("{}", crate::edit::listed(&errors));
        }
        let mut with = self.system.clone().into_owned();
        let slot = with.add_constraint(self.host.carry_constraint(constraint));
        let eqs = RigidEquations::new(&with);
        let (positions, rots) = (&self.positions, &self.rots);
        let settle = |d: &crate::Diagnosis| settled(&self.system, positions, rots, d);
        let settle_with = |d: &crate::Diagnosis| settled(&with, positions, rots, d);
        let held = with.held_columns();
        self.probe
            .would_add(&eqs, &held, slot, &settle, &settle_with)
    }
}

/// Which coordinates of each body can still move at the given pose.
///
/// Entry `[body][k]` is `true` when the constraints, linearized at the
/// pose, leave some motion that changes coordinate `k` of that body:
/// `0..3` are the translations along world X, Y and Z, `3..6` the rotations
/// about the body's own x, y and z axes. A body that no constraint refers
/// to can move in all six; a grounded one in none.
///
/// This names the coordinates that take part in a remaining motion. It
/// does not count independent motions: a body left free to slide along a
/// diagonal has two movable translations and one degree of freedom (the
/// count is the `dof` of [`diagnose`]). Like the diagnosis, the answer
/// depends on the pose and is meant to be read at a solved one.
///
/// # Panics
///
/// Unless there is one position and one rotation per component slot (the
/// removed ones included: [`ConstraintSystem::num_components`](crate::rigid3d::ConstraintSystem::num_components)).
pub fn mobility(system: &ConstraintSystem, positions: &[Point3], rots: &[DQuat]) -> Vec<[bool; 6]> {
    system.assert_poses(positions.len(), rots.len());
    // Each body of a rigid group where the group has it, locked to it.
    let (positions, rots) = &placed(system, positions, rots);
    let locked = system.locked_form();
    let system = &*locked;
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let movable = crate::mobility::mobility_of(&RigidEquations::new(system), &params, &fixed);
    movable.as_chunks::<COLUMNS_PER_BODY>().0.to_vec()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigid3d::{Constraint, ConstraintSolver, ConstraintSystem};
    use glam::DVec3;

    const TIGHT_TOL: f64 = 1.0e-12;

    fn tight_solver() -> ConstraintSolver {
        ConstraintSolver::with_options(crate::rigid3d::PoseSolveOptions {
            tolerance: TIGHT_TOL,
            ..crate::rigid3d::PoseSolveOptions::default()
        })
    }

    // ── seed-fault corpus (M6.2 acceptance): 10/10/10 ────────────────────

    fn build(kind: usize, v: f64) -> ConstraintSystem {
        let mut s = ConstraintSystem::with_components(3);
        match kind {
            // ── conflicts 0..=9: linearly visible (duplicate structures
            //    disagreeing on values) ──
            // 0-3: double fixed with disagreeing positions (all offsets
            // non-zero: a zero offset would be CONSISTENT-redundant).
            0..=3 => {
                let (dx, dy, dz) = [
                    (0.5, 0.5, 0.5),
                    (1.0, 1.0, 1.0),
                    (2.0, 0.0, 0.0),
                    (0.0, 0.0, 3.0),
                ][kind % 4];
                s.add_constraint(Constraint::fixed(0, DVec3::ZERO));
                s.add_constraint(Constraint::fixed(0, DVec3::new(dx, dy, dz)));
            }
            // 4-6: duplicate distance with different values.
            4..=6 => {
                s.add_constraint(Constraint::fixed(0, DVec3::ZERO));
                s.add_constraint(Constraint::distance(
                    0,
                    DVec3::ZERO,
                    1,
                    DVec3::new(2.0, 0.0, 0.0),
                    2.0,
                ));
                s.add_constraint(Constraint::distance(
                    0,
                    DVec3::ZERO,
                    1,
                    DVec3::new(2.0, 0.0, 0.0),
                    2.0 + v * 2.0,
                ));
            }
            // 7-9: duplicate angle with different values.
            7..=9 => {
                s.add_constraint(Constraint::fixed(0, DVec3::ZERO));
                s.add_constraint(Constraint::angle(
                    0,
                    DVec3::new(1.0, 0.0, 0.0),
                    1,
                    DVec3::new(1.0, 0.0, 0.0),
                    0.5,
                ));
                s.add_constraint(Constraint::angle(
                    0,
                    DVec3::new(1.0, 0.0, 0.0),
                    1,
                    DVec3::new(1.0, 0.0, 0.0),
                    0.5 + v,
                ));
            }
            _ => unreachable!(),
        }
        s
    }

    #[test]
    fn conflict_seed_set_all_flagged() {
        for kind in 0..10usize {
            let v = match kind {
                4..=6 => (kind - 3) as f64 * 0.5,
                7..=9 => (kind - 6) as f64 * 0.3,
                _ => 0.0,
            };
            let system = build(kind, v);
            let (pos, rot) = ConstraintSolver::seed_fixed(&system);
            let d = diagnose(&system, &pos, &rot);
            assert!(
                !d.conflicting.is_empty(),
                "kind {kind} v {v}: expected a conflict, got {d:?}"
            );
        }
    }

    #[test]
    fn redundant_seed_set_all_flagged_no_false_conflicts() {
        // Ten consistent-redundant assemblies. Every case is solved TIGHT
        // first (pose discipline), then diagnosed at the solved pose.
        let build = |kind: usize| -> ConstraintSystem {
            let mut s = ConstraintSystem::with_components(2);
            s.add_constraint(Constraint::fixed_with_orientation(
                0,
                DVec3::ZERO,
                DQuat::IDENTITY,
            ));
            match kind {
                // 0-1: duplicate coincident.
                0 | 1 => {
                    s.add_constraint(Constraint::coincident(
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(1.0, 0.5, 0.0),
                    ));
                    s.add_constraint(Constraint::coincident(
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(1.0, 0.5, 0.0),
                    ));
                }
                // 2-3: duplicate distance, same value.
                2 | 3 => {
                    s.add_constraint(Constraint::distance(
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(2.0, 0.0, 0.0),
                        2.0,
                    ));
                    s.add_constraint(Constraint::distance(
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(2.0, 0.0, 0.0),
                        2.0,
                    ));
                }
                // 4-5: duplicate angle, same value. Body 1's local dir is
                // NOT parallel to body 0's — an angle between currently
                // parallel dirs has a zero first-order gradient (rotating a
                // vector does not change its dot with itself) and the tight
                // solve stalls.
                4 | 5 => {
                    s.add_constraint(Constraint::angle(
                        0,
                        DVec3::new(1.0, 0.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                        0.6,
                    ));
                    s.add_constraint(Constraint::angle(
                        0,
                        DVec3::new(1.0, 0.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                        0.6,
                    ));
                }
                // 6-7: angle 90° + perpendicular (identical demands).
                6 | 7 => {
                    s.add_constraint(Constraint::angle(
                        0,
                        DVec3::new(1.0, 0.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                        std::f64::consts::FRAC_PI_2,
                    ));
                    s.add_constraint(Constraint::perpendicular(
                        0,
                        DVec3::new(1.0, 0.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                    ));
                }
                // 8-9: duplicate parallel.
                _ => {
                    s.add_constraint(Constraint::parallel(
                        0,
                        DVec3::new(0.0, 1.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                    ));
                    s.add_constraint(Constraint::parallel(
                        0,
                        DVec3::new(0.0, 1.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                    ));
                }
            }
            s
        };

        let solver = tight_solver();
        for kind in 0..10usize {
            let system = build(kind);
            let r = solver.solve(&system);
            assert!(r.converged, "kind {kind}: redundant case must converge");
            let d = diagnose(&system, &r.positions, &r.rotations);
            assert!(
                !d.redundant.is_empty(),
                "kind {kind}: expected redundant rows, got {d:?}"
            );
            assert!(
                d.conflicting.is_empty(),
                "kind {kind}: redundant misclassified as conflicting: {d:?}"
            );
        }
    }

    #[test]
    fn under_seed_set_all_positive_dof() {
        let build = |kind: usize| -> ConstraintSystem {
            let mut s = ConstraintSystem::with_components(2);
            match kind {
                // 0-1: a single free body, no constraints.
                0 | 1 => {}
                // 2-3: one coincident between two free bodies.
                2 | 3 => {
                    s.add_constraint(Constraint::coincident(
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(1.0, 0.0, 0.0),
                    ));
                }
                // 4-5: one distance between two free bodies.
                4 | 5 => {
                    s.add_constraint(Constraint::distance(
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(2.0, 0.0, 0.0),
                        2.0,
                    ));
                }
                // 6-7: one concentric between two free bodies.
                6 | 7 => {
                    s.add_constraint(Constraint::concentric(
                        0,
                        DVec3::ZERO,
                        DVec3::new(0.0, 0.0, 1.0),
                        1,
                        DVec3::new(2.0, 0.0, 0.0),
                        DVec3::new(0.0, 0.0, 1.0),
                    ));
                }
                // 8-9: coincident + parallel.
                _ => {
                    s.add_constraint(Constraint::coincident(
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(1.0, 0.0, 0.0),
                    ));
                    s.add_constraint(Constraint::parallel(
                        0,
                        DVec3::new(0.0, 1.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                    ));
                }
            }
            s
        };

        for kind in 0..10usize {
            let system = build(kind);
            let (pos, rot) = ConstraintSolver::seed_fixed(&system);
            let d = diagnose(&system, &pos, &rot);
            assert!(
                d.dof > 0 && d.conflicting.is_empty(),
                "kind {kind}: expected under-constrained, got {d:?}"
            );
        }
    }

    /// A shaft in a bore: coincident + concentric is under-constrained by
    /// exactly the spin about the axis (dof 1 on the two-body assembly
    /// with a grounded base) — the mate-redundancy-adjacent DOF report.
    #[test]
    fn shaft_in_bore_reports_spin_dof() {
        let mut s = ConstraintSystem::with_components(2);
        s.add_constraint(Constraint::fixed_with_orientation(
            0,
            DVec3::ZERO,
            DQuat::IDENTITY,
        ));
        s.add_constraint(Constraint::coincident(
            0,
            DVec3::new(1.0, 0.0, 1.0),
            1,
            DVec3::new(0.0, 0.0, 0.0),
        ));
        s.add_constraint(Constraint::concentric(
            0,
            DVec3::new(1.0, 0.0, 1.0),
            DVec3::new(0.0, 0.0, 1.0),
            1,
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 1.0),
        ));
        let (pos, rot) = ConstraintSolver::seed_fixed(&s);
        let d = diagnose(&s, &pos, &rot);
        assert_eq!(d.dof, 1, "the spin about the shaft axis: {d:?}");
        assert!(d.conflicting.is_empty(), "{d:?}");
    }
}
