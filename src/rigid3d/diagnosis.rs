//! Rank-revealing diagnosis for assembly constraint systems (solver
//! roadmap M6.2) — the 2D [`crate::diagnosis`] machinery applied to the
//! rigid-pose Jacobian.
//!
//! The assembly Jacobian (m equations × 6·n pose columns) is analyzed by a
//! column-pivoted QR of its transpose, per BODY-CLUSTER of the constraint
//! graph (constraints joining different bodies are trivially independent,
//! so per-cluster QRs are equivalent to one global QR while scaling with
//! the cluster sizes). Dependent rows are classified by whether their
//! residual agrees with the least-squares step of the independent rows:
//!
//! - **redundant** — dependent and consistent (a duplicate or implied
//!   mate; removable without changing the assembly's solution);
//! - **conflicting** — dependent and inconsistent (no pose satisfies the
//!   whole system at this linearization);
//! - **partially_redundant** — the gray band, informational.
//!
//! `dof` is the true assembly DOF: 6·num_components − Σ rank over
//! clusters (bodies claimed by no constraint count their 6 fully).
//!
//! **Pose discipline**: rank is pose-dependent, so the caller chooses the
//! pose deliberately — redundancy is diagnosed at a TIGHTLY-SOLVED pose
//! (solve with a small tolerance first: dependent-row consistency is only
//! meaningful near the solution), conflicts at the authored/failed pose
//! where the contradiction is visible in the linearization. Same
//! discipline as the 2D diagnosis.

use crate::rigid3d::equations::{pack, RigidEquations, COLUMNS_PER_BODY};
use crate::rigid3d::{ConstraintSolver, ConstraintSystem, Point3};
use crate::system::{self, Equations as _, NoGauge};
use glam::{DQuat, DVec3};

pub use crate::diagnosis::{CONSIST_TOL, PARTIAL_TOL, RANK_REL_TOL};

/// Structured diagnosis of an assembly constraint system. The reported
/// constraint identifiers are each `Constraint`'s `id` field.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AssemblyDiagnosis {
    /// True assembly DOF: 6·num_components − Σ cluster rank.
    pub dof: i64,
    /// Rank of the constraint Jacobian over all clusters
    /// (`6·num_components − dof`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub rank: usize,
    /// Mate ids that are dependent but consistent.
    pub redundant: Vec<usize>,
    /// Mate ids whose demands are inconsistent with the rest.
    pub conflicting: Vec<usize>,
    /// Dependent rows in the gray band. Informational.
    pub partially_redundant: Vec<usize>,
    /// Mutually-dependent mate groups, by id: each group is every mate that
    /// takes part in one linear dependency among the rows — the answer to
    /// "which mates are redundant together" that does not depend on which
    /// member the pivoting happened to single out.
    #[cfg_attr(feature = "serde", serde(default))]
    pub dependency_groups: Vec<Vec<usize>>,
}

/// Diagnose an assembly at the given pose (see the pose discipline in the
/// module docs).
///
/// This is the shared diagnosis of the crate-internal `system` module run
/// over the rigid-pose equations: six columns per body. Suppressed and
/// removed constraints take no part, and a removed component counts no
/// freedom.
pub fn diagnose(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> AssemblyDiagnosis {
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let d = system::diagnose(&RigidEquations::new(system), &params, &fixed, &NoGauge);

    // Constraint indices → mate ids, keeping the order and dropping repeats
    // (two constraints may carry the same id).
    let ids = |indices: &[usize]| -> Vec<usize> {
        let mut out: Vec<usize> = Vec::with_capacity(indices.len());
        for &i in indices {
            let id = system.constraints[i].id;
            if !out.contains(&id) {
                out.push(id);
            }
        }
        out
    };
    AssemblyDiagnosis {
        dof: d.dof,
        rank: d.rank,
        redundant: ids(&d.redundant),
        conflicting: ids(&d.conflicting),
        partially_redundant: ids(&d.partially_redundant),
        dependency_groups: d.dependency_groups.iter().map(|g| ids(g)).collect(),
    }
}

/// The state of every body and every constraint of an assembly at the
/// given pose (see [`crate::status`] and [`crate::Sketch::status`]): the
/// entities are the bodies (`ComponentId`s; `None` for a removed one), the
/// constraints are indexed by their slot in `system.constraints` — not by
/// mate id, which two constraints may share. A body is under-defined when
/// some coordinate of it can still move ([`mobility`]); grounded bodies are
/// held by their rows. As with [`diagnose`], read it at a solved pose (or
/// at the failed one, for conflicts).
pub fn status(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> crate::status::Status {
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let eqs = RigidEquations::new(system);
    let diagnosis = system::diagnose(&eqs, &params, &fixed, &NoGauge);
    let movable = crate::status::movable_entities(
        &eqs,
        &params,
        &fixed,
        &NoGauge,
        system.num_components,
        &|b| b * COLUMNS_PER_BODY..(b + 1) * COLUMNS_PER_BODY,
    );
    let removed = |b: usize| system.is_component_removed(b);
    let movable_body = |b: usize| movable[b];
    let of_constraint = |c: usize| {
        let (first, second) = system.constraints[c].kind.bodies();
        std::iter::once(first).chain(second).collect()
    };
    crate::status::status_of(
        &eqs,
        &params,
        &fixed,
        &NoGauge,
        diagnosis,
        crate::status::Entities {
            count: system.num_components,
            witness: None,
            removed: &removed,
            movable: &movable_body,
            of_constraint: &of_constraint,
        },
    )
}

/// How each body can still move, in geometric terms (see
/// [`crate::freedom`]): per body (`None` for a removed one) the motions
/// left to it while the other bodies may move along — empty exactly when
/// [`status`] does not call it under-defined — and those left with every
/// other body held: the joint its mates leave it relative to its
/// neighbours (a turn about an axis, a slide, a ball joint's three turns
/// about a point). As with [`diagnose`], read it at a solved pose.
pub fn freedoms(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> Vec<Option<crate::freedom::EntityFreedom<crate::freedom::Motion3>>> {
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
pub fn conflicts(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> Vec<crate::conflict::Conflict> {
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    let eqs = RigidEquations::new(system);
    let diagnosis = system::diagnose(&eqs, &params, &fixed, &NoGauge);
    let components = system::components(&eqs, &params);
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
        if r.success || !crate::conflict::worth_retrying(r.status) {
            return !r.success;
        }
        let (positions, rots) = nudged(system, positions, rots);
        !solver.solve_from(&s, positions, rots).success
    };
    let groups = crate::conflict::conflicting_groups(&diagnosis);
    crate::conflict::find_conflicts(&components, &groups, &fails)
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
    let size = crate::space3d::entity::extent(&coordinates);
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

/// How the driven dimension `driven` (a `Distance` or `Angle` mate, not
/// necessarily in the system) follows the driving ones at the given pose
/// (see [`crate::sensitivity`] and [`crate::Sketch::sensitivities`]): for
/// every active `Distance` and `Angle` it depends on, its slot and
/// `∂m/∂v`, ascending. `None` when it is not determined or has no value.
pub fn sensitivities(
    system: &ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
    driven: &crate::rigid3d::Constraint,
) -> Option<Vec<(usize, f64)>> {
    let params = pack(positions, rots);
    let fixed = system.held_columns();
    // The diagnosis's view: a full `Fixed` is six equations on its body,
    // not a body taken out of the unknowns.
    let eqs = RigidEquations::new(system);
    // One constraint alone, over the same bodies.
    let alone = |c: crate::rigid3d::Constraint| {
        let mut s = ConstraintSystem::with_components(system.num_components);
        s.add_constraint(c);
        s
    };
    let residual = |c: &crate::rigid3d::Constraint, value: f64| {
        let mut c = *c;
        c.kind.set_value(value);
        let s = alone(c);
        let mut out = [0.0];
        RigidEquations::new(&s).residuals(0, &params, &mut out);
        out[0]
    };
    let mut at = *driven;
    let value = at.kind.measure(positions, rots)?;
    at.kind.set_value(value);
    if at.equation_count() != 1 {
        return None;
    }
    let slope = crate::sensitivity::value_slope(value, &|v| residual(&at, v));
    let s = alone(at);
    let mut rows: Vec<system::SparseRow> = vec![Vec::new()];
    RigidEquations::new(&s).jacobian(0, &params, &mut rows);
    let row = &rows[0];
    let slope_of = |j: usize| {
        if system.constraint_state(j) != crate::edit::ConstraintState::Active {
            return None;
        }
        let c = &system.constraints[j];
        let v = c.kind.value()?;
        Some(crate::sensitivity::value_slope(v, &|x| residual(c, x)))
    };
    crate::sensitivity::sensitivities(&eqs, &params, &fixed, &NoGauge, row, slope, &slope_of)
}

/// A what-if probe of an assembly at the given pose (see
/// [`crate::whatif`]): [`AssemblyWhatIf::would_add`] tells what one more
/// mate would do without diagnosing the assembly again.
pub fn what_if<'a>(
    system: &'a ConstraintSystem,
    positions: &[Point3],
    rots: &[DQuat],
) -> AssemblyWhatIf<'a> {
    AssemblyWhatIf {
        system,
        spaces: crate::whatif::RowSpaces::new(
            RigidEquations::new(system),
            pack(positions, rots),
            system.held_columns(),
            NoGauge,
        ),
    }
}

/// A what-if probe of an assembly (see [`what_if`]).
pub struct AssemblyWhatIf<'a> {
    system: &'a ConstraintSystem,
    spaces: crate::whatif::RowSpaces<RigidEquations<'a>, NoGauge>,
}

impl AssemblyWhatIf<'_> {
    /// What adding `constraint` would do, as [`diagnose`] would have it
    /// with the constraint added (see [`crate::WhatIf::would_add`]). As in
    /// the diagnosis, a full `Fixed` (with orientation) is six equations on
    /// its body: on a free body it is independent and takes six freedoms.
    pub fn would_add(&self, constraint: &crate::rigid3d::Constraint) -> crate::whatif::Addition {
        let mut with = self.system.clone();
        let slot = with.add_constraint(*constraint);
        self.spaces.would_add(
            &RigidEquations::new(&with),
            &with.held_columns(),
            slot,
            false,
        )
    }
}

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
pub fn mobility(system: &ConstraintSystem, positions: &[Point3], rots: &[DQuat]) -> Vec<[bool; 6]> {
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
                s.add_constraint(Constraint::fixed(0, 0, DVec3::ZERO));
                s.add_constraint(Constraint::fixed(1, 0, DVec3::new(dx, dy, dz)));
            }
            // 4-6: duplicate distance with different values.
            4..=6 => {
                s.add_constraint(Constraint::fixed(0, 0, DVec3::ZERO));
                s.add_constraint(Constraint::distance(
                    1,
                    0,
                    DVec3::ZERO,
                    1,
                    DVec3::new(2.0, 0.0, 0.0),
                    2.0,
                ));
                s.add_constraint(Constraint::distance(
                    2,
                    0,
                    DVec3::ZERO,
                    1,
                    DVec3::new(2.0, 0.0, 0.0),
                    2.0 + v * 2.0,
                ));
            }
            // 7-9: duplicate angle with different values.
            7..=9 => {
                s.add_constraint(Constraint::fixed(0, 0, DVec3::ZERO));
                s.add_constraint(Constraint::angle(
                    1,
                    0,
                    DVec3::new(1.0, 0.0, 0.0),
                    1,
                    DVec3::new(1.0, 0.0, 0.0),
                    0.5,
                ));
                s.add_constraint(Constraint::angle(
                    2,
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
                0,
                DVec3::ZERO,
                DQuat::IDENTITY,
            ));
            match kind {
                // 0-1: duplicate coincident.
                0 | 1 => {
                    s.add_constraint(Constraint::coincident(
                        1,
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(1.0, 0.5, 0.0),
                    ));
                    s.add_constraint(Constraint::coincident(
                        2,
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(1.0, 0.5, 0.0),
                    ));
                }
                // 2-3: duplicate distance, same value.
                2 | 3 => {
                    s.add_constraint(Constraint::distance(
                        1,
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(2.0, 0.0, 0.0),
                        2.0,
                    ));
                    s.add_constraint(Constraint::distance(
                        2,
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
                        1,
                        0,
                        DVec3::new(1.0, 0.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                        0.6,
                    ));
                    s.add_constraint(Constraint::angle(
                        2,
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
                        1,
                        0,
                        DVec3::new(1.0, 0.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                        std::f64::consts::FRAC_PI_2,
                    ));
                    s.add_constraint(Constraint::perpendicular(
                        2,
                        0,
                        DVec3::new(1.0, 0.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                    ));
                }
                // 8-9: duplicate parallel.
                _ => {
                    s.add_constraint(Constraint::parallel(
                        1,
                        0,
                        DVec3::new(0.0, 1.0, 0.0),
                        1,
                        DVec3::new(0.0, 1.0, 0.0),
                    ));
                    s.add_constraint(Constraint::parallel(
                        2,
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
            assert!(r.success, "kind {kind}: redundant case must converge");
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
                        0,
                        DVec3::ZERO,
                        1,
                        DVec3::new(1.0, 0.0, 0.0),
                    ));
                    s.add_constraint(Constraint::parallel(
                        1,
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
            0,
            DVec3::ZERO,
            DQuat::IDENTITY,
        ));
        s.add_constraint(Constraint::coincident(
            1,
            0,
            DVec3::new(1.0, 0.0, 1.0),
            1,
            DVec3::new(0.0, 0.0, 0.0),
        ));
        s.add_constraint(Constraint::concentric(
            2,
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
