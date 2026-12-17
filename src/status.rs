//! The state of every entity and constraint of a system, for a UI to show.
//!
//! [`Status`] gathers what [`crate::diagnosis::Diagnosis`] and the
//! per-parameter mobility say into one answer per entity and per
//! constraint. Each gets a single state, the most serious that applies,
//! so that a host can colour geometry by it directly; the facts behind it
//! stay available (`diagnose()`, `mobility()`).

use crate::diagnosis::Diagnosis;
use crate::elimination::{self, Elimination};
use crate::numerics::{self, RESIDUAL_TOL};
use crate::system::{self, Eliminated, Equations, Spare};

/// The state of an entity, from the least to the most serious. An entity
/// gets the most serious one that applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum EntityStatus {
    /// Nothing about it can move, and nothing on it is redundant.
    WellDefined,
    /// Some free parameter of it can still move without breaking any
    /// constraint (it is in the null space of the constraint Jacobian).
    UnderDefined,
    /// A constraint on it depends on others only where the geometry
    /// stands: at a configuration that is singular for it (an exact
    /// tangency), not in general (see [`ConstraintStatus::Singular`]). Its
    /// first-order motions there need not be real ones.
    Singular,
    /// A constraint on it is redundant (or partially redundant): removable
    /// without changing the solution.
    OverDefined,
    /// A constraint on it is not met where the geometry stands, in a
    /// component that is not at a solution (not solved yet, or a solve
    /// that failed).
    Unsolved,
    /// A constraint on it conflicts with the others.
    Conflicting,
}

/// The state of a constraint, from the least to the most serious. A
/// constraint gets the most serious one that applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum ConstraintStatus {
    /// Met, and independent of the others.
    Met,
    /// Met, and dependent on others only where the geometry stands: it
    /// could go without changing the rank here, but at a witness
    /// configuration — the geometry moved off, with the same geometric
    /// relations holding and every dimension at what it measures there —
    /// it is independent. The configuration is singular (an exact
    /// tangency, a dimension at a special value), not the constraint
    /// redundant. The 2D sketch, the 3D sketch and the assemblies look for
    /// a witness; a 3D sketch with workplanes does not, and there such a
    /// constraint is [`ConstraintStatus::Redundant`].
    Singular,
    /// Dependent on others and consistent with them: removable without
    /// changing the solution. Every member of a consistent dependency group
    /// (see [`Diagnosis::dependency_groups`]) is: each alone could go, not
    /// all together.
    Redundant,
    /// Dependent on others and only nearly consistent with them (the gray
    /// band of [`Diagnosis::partially_redundant`]).
    PartiallyRedundant,
    /// Not met where the geometry stands, in a component that is not at a
    /// solution.
    Unmet,
    /// Inconsistent with the others: no geometry meets them all. Every
    /// member of a dependency group that holds a conflict is, not only the
    /// one [`Diagnosis::conflicting`] names.
    Conflicting,
    /// Suppressed or removed: not part of the system.
    Inactive,
}

/// One state per entity and per constraint (see [`EntityStatus`],
/// [`ConstraintStatus`]), with the degrees of freedom and the dependency
/// groups of the diagnosis it is built from.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Status {
    /// Degrees of freedom left: free parameters − rank (see
    /// [`Diagnosis::dof`]).
    pub dof: i64,
    /// Per entity id; `None` for an entity that was removed.
    pub entities: Vec<Option<EntityStatus>>,
    /// Per constraint index.
    pub constraints: Vec<ConstraintStatus>,
    /// The constraints that depend on each other, group by group (see
    /// [`Diagnosis::dependency_groups`]).
    pub dependency_groups: Vec<Vec<usize>>,
}

impl Status {
    /// The entities in state `state`, ascending.
    pub fn entities_in(&self, state: EntityStatus) -> Vec<usize> {
        (0..self.entities.len())
            .filter(|&e| self.entities[e] == Some(state))
            .collect()
    }

    /// The constraints in state `state`, ascending.
    pub fn constraints_in(&self, state: ConstraintStatus) -> Vec<usize> {
        (0..self.constraints.len())
            .filter(|&c| self.constraints[c] == state)
            .collect()
    }
}

/// What a family tells [`status_of`] about its entities.
pub(crate) struct Entities<'a> {
    /// Of the constraints given (removable where the geometry stands, of a
    /// system of rank `.1` there), those that could still go at a witness
    /// configuration (see [`ConstraintStatus::Singular`]); `None` when the
    /// family has none or none was found.
    #[allow(clippy::type_complexity)]
    pub(crate) witness: Option<&'a dyn Fn(&[usize], usize) -> Option<Vec<usize>>>,
    /// Whether entity `e` was removed.
    pub(crate) removed: &'a dyn Fn(usize) -> bool,
    /// How many entities there are, and the columns of each (see
    /// [`movable_entities`]).
    pub(crate) count: usize,
    pub(crate) params_of: &'a dyn Fn(usize) -> std::ops::Range<usize>,
    /// The entities constraint `c` refers to.
    pub(crate) of_constraint: &'a dyn Fn(usize) -> Vec<usize>,
    /// Where the family's own solve leaves what reads as conflicting (see
    /// [`crate::diagnosis`]).
    pub(crate) settle: system::Settle<'a>,
}

/// What a limit is in a [`Status`], passed by `passed` (see
/// [`crate::limits`]): it is no equation of those, and is kept or not.
pub(crate) fn kept(passed: f64) -> ConstraintStatus {
    if passed.abs() <= RESIDUAL_TOL {
        ConstraintStatus::Met
    } else {
        ConstraintStatus::Unmet
    }
}

/// The [`Status`] of the system `eqs` at `params`. Whether a constraint is
/// met is read there; the rest where `settle` leaves the components that
/// read as conflicting there (see [`crate::diagnosis`]).
pub(crate) fn status_of<E: Equations + ?Sized, G: system::Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    entities: Entities<'_>,
) -> Status {
    let unmet = unmet_constraints(eqs, params);
    let (mut diagnosis, mut spares) = diagnose(eqs, params, fixed, gauge);
    let settled = (entities.settle)(&diagnosis);
    if let Some(at) = &settled {
        (diagnosis, spares) = diagnose(eqs, at, fixed, gauge);
    }
    let params = settled.as_deref().unwrap_or(params);
    let movable = movable_entities(
        eqs,
        params,
        fixed,
        gauge,
        entities.count,
        entities.params_of,
    );
    let n = eqs.constraint_count();
    let mut constraints = vec![ConstraintStatus::Met; n];
    for (c, state) in constraints.iter_mut().enumerate() {
        if eqs.equation_count(c) == 0 {
            *state = ConstraintStatus::Inactive;
        } else if unmet[c] {
            *state = ConstraintStatus::Unmet;
        }
    }
    fn raise(constraints: &mut [ConstraintStatus], list: &[usize], to: ConstraintStatus) {
        for &c in list {
            if constraints[c] != ConstraintStatus::Inactive && constraints[c] < to {
                constraints[c] = to;
            }
        }
    }
    // A conflict involves every member of its dependency group, not only
    // the representative the pivoting named.
    raise(
        &mut constraints,
        &diagnosis.conflicting,
        ConstraintStatus::Conflicting,
    );
    let in_conflict = |group: &[usize]| group.iter().any(|c| diagnosis.conflicting.contains(c));
    for group in &diagnosis.dependency_groups {
        if in_conflict(group) {
            raise(&mut constraints, group, ConstraintStatus::Conflicting);
        }
    }
    // A redundant constraint is one that could go without changing the
    // solution: dependent rows are not enough (two point coincidences of a
    // rigid body share the distance along their line, yet neither can go),
    // so each candidate — a member of a consistent dependency, or a row the
    // diagnosis named — is taken out on its own and kept as redundant if
    // the rank of its component does not drop.
    let partial = |c: usize| {
        diagnosis.partially_redundant.contains(&c)
            || diagnosis.dependency_groups.iter().any(|g| {
                g.contains(&c) && g.iter().any(|m| diagnosis.partially_redundant.contains(m))
            })
    };
    let mut candidates: Vec<usize> = diagnosis
        .redundant
        .iter()
        .chain(&diagnosis.partially_redundant)
        .copied()
        .chain(
            diagnosis
                .dependency_groups
                .iter()
                .filter(|g| !in_conflict(g))
                .flat_map(|g| g.iter().copied()),
        )
        .filter(|&c| constraints[c] != ConstraintStatus::Conflicting)
        .collect();
    candidates.sort_unstable();
    candidates.dedup();
    let here = removable(eqs, params, fixed, gauge, &spares, &candidates);
    // Removable here but not at a witness: dependent only where the
    // geometry stands.
    let generic = match entities.witness {
        Some(witness) if !here.is_empty() => witness(&here, diagnosis.rank),
        _ => None,
    };
    for c in here {
        let to = if generic.as_ref().is_some_and(|g| !g.contains(&c)) {
            ConstraintStatus::Singular
        } else if partial(c) {
            ConstraintStatus::PartiallyRedundant
        } else {
            ConstraintStatus::Redundant
        };
        raise(&mut constraints, &[c], to);
    }

    let mut states: Vec<Option<EntityStatus>> = movable
        .iter()
        .enumerate()
        .map(|(e, &movable)| {
            if (entities.removed)(e) {
                None
            } else if movable {
                Some(EntityStatus::UnderDefined)
            } else {
                Some(EntityStatus::WellDefined)
            }
        })
        .collect();
    for (c, &state) in constraints.iter().enumerate() {
        let to = match state {
            ConstraintStatus::Met | ConstraintStatus::Inactive => continue,
            ConstraintStatus::Singular => EntityStatus::Singular,
            ConstraintStatus::Redundant | ConstraintStatus::PartiallyRedundant => {
                EntityStatus::OverDefined
            }
            ConstraintStatus::Unmet => EntityStatus::Unsolved,
            ConstraintStatus::Conflicting => EntityStatus::Conflicting,
        };
        for e in (entities.of_constraint)(c) {
            if let Some(Some(current)) = states.get_mut(e) {
                if *current < to {
                    *current = to;
                }
            }
        }
    }
    Status {
        dof: diagnosis.dof,
        entities: states,
        constraints,
        dependency_groups: diagnosis.dependency_groups,
    }
}

/// The diagnosis of `eqs` at `params`, and of every component with dependent
/// rows which constraints could go, for [`removable`].
pub(crate) fn diagnose<E: Equations + ?Sized, G: system::Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
) -> (Diagnosis, Vec<Spare>) {
    let mut spares = Vec::new();
    let all = system::all_indices(eqs);
    let diagnosis = system::diagnose_of(eqs, &all, params, fixed, gauge, |component, group| {
        spares.extend(component.spare(group));
    });
    (diagnosis, spares)
}

/// The constraints among `candidates` that can each be taken out alone
/// without lowering the rank of their component: read off the relations
/// between the component's rows (`spares`, see [`diagnose`]), or where that
/// is too close to call by the rank of what is left without the constraint.
pub(crate) fn removable<E: Equations + ?Sized, G: system::Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    spares: &[Spare],
    candidates: &[usize],
) -> Vec<usize> {
    let mut out = Vec::new();
    for spare in spares {
        let rank_without = |c: usize| {
            let mut rest = spare.group.clone();
            rest.retain(|&k| k != c);
            system::diagnose_of(eqs, &rest, params, fixed, gauge, |_, _| {}).rank
        };
        let mine = candidates.iter().copied();
        out.extend(mine.filter(|&c| {
            spare.group.contains(&c)
                && (spare.can_go(c)).unwrap_or_else(|| rank_without(c) == spare.rank)
        }));
    }
    out
}

/// The motions the constraints leave one entity, each as an orthonormal
/// basis over the entity's own columns (its parameters, or a rigid body's
/// six coordinates), scaled as [`motion_spaces`] says.
#[derive(Debug, Clone, Default)]
pub(crate) struct MotionSpace {
    /// The motions of the entity while the rest may move along: the null
    /// space of the constraint Jacobian restricted to the entity.
    pub(crate) follow: Vec<Vec<f64>>,
    /// The motions of the entity with every other column held: the null
    /// space of the Jacobian's columns of the entity alone. Left empty
    /// unless asked for.
    pub(crate) own: Vec<Vec<f64>>,
}

/// Adds `v` to the orthonormal set `basis` (over `dim` numbers) when it is
/// not already in its span, by more than `tol`.
fn extend_basis(basis: &mut Vec<Vec<f64>>, dim: usize, v: Vec<f64>, tol: f64) {
    if basis.len() >= dim {
        return;
    }
    let mut v = numerics::reject(v, basis);
    let norm = numerics::norm(&v);
    if norm > tol {
        for x in &mut v {
            *x /= norm;
        }
        basis.push(v);
    }
}

/// Per entity (`count` of them, entity `e` stepped by the columns
/// `params_of(e)`: its parameters, or a rigid body's six coordinates), the
/// motions of it that no constraint resists and that are physical, not
/// just another way of storing it ([`MotionSpace`]). A motion is a
/// direction of the null space of the constraint Jacobian — over the
/// effective columns of `gauge`, which leave out what a representation
/// stores twice (a plane's normal length) — mapped back to the stored
/// parameters, scaled so that its largest entry is one, restricted to the
/// entity and with the entity's own soft gauge directions taken out (a
/// cylinder's axis point sliding along the axis); it counts when something
/// of it is still above the rank tolerance. A free parameter that no
/// constraint touches moves on its own. `own` also gives each entity's
/// motions with all other columns held.
pub(crate) fn motion_spaces<E: Equations + ?Sized, G: system::Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    count: usize,
    params_of: &dyn Fn(usize) -> std::ops::Range<usize>,
    own: bool,
) -> Vec<MotionSpace> {
    let tol = crate::diagnosis::RANK_REL_TOL;
    // Over the columns of the family (a rigid body stores seven numbers
    // and moves in six).
    let n_cols = eqs.column_count(params);
    let mut owner = vec![usize::MAX; n_cols];
    for e in 0..count {
        for p in params_of(e) {
            owner[p] = e;
        }
    }
    // The soft gauge directions of each entity.
    let soft = gauge.soft_directions(params, fixed);
    let mut soft_of: Vec<Vec<&system::SparseRow>> = vec![Vec::new(); count];
    for g in &soft {
        let e = g.first().map_or(usize::MAX, |&(p, _)| owner[p]);
        if e != usize::MAX && g.iter().all(|&(p, _)| owner[p] == e) {
            soft_of[e].push(g);
        }
    }
    let mut spaces = vec![MotionSpace::default(); count];
    // The part on entity `e` of a motion that is `moved` of its stored
    // parameters (the largest of all it moves by one), its own soft gauge
    // directions (unit vectors with disjoint supports) taken out; `None` when
    // nothing of it is left.
    let local = |e: usize, moved: &[(usize, f64)]| -> Option<Vec<f64>> {
        let range = params_of(e);
        let mut v = vec![0.0_f64; range.len()];
        moved.iter().for_each(|&(p, x)| v[p - range.start] = x);
        for g in &soft_of[e] {
            let along: f64 = g.iter().map(|&(p, w)| v[p - range.start] * w).sum();
            for &(p, w) in g.iter() {
                v[p - range.start] -= along * w;
            }
        }
        v.iter().any(|x| x.abs() > tol).then_some(v)
    };
    let mut touched_any = vec![false; n_cols];
    // The motion of the stored parameters that is being looked at.
    let mut moved = vec![0.0_f64; n_cols];
    for group in system::components(eqs, params) {
        let mut touched = system::touched_params(eqs, &group, params);
        for &p in &touched {
            touched_any[p] = true;
        }
        touched.retain(|&p| !fixed[p]);
        if touched.is_empty() {
            continue;
        }
        let eliminated = Eliminated::of(eqs, &group, params, fixed, gauge, touched);
        let columns = eliminated.columns();
        // A motion along the effective columns as one of the stored parameters,
        // by entity, the largest entry one.
        let mut to_motion = |along: &mut dyn Iterator<Item = (usize, f64)>| {
            let mut motion: system::SparseRow = Vec::new();
            for (c, by) in along {
                for &(p, w) in &columns[c] {
                    moved[p] += by * w;
                    motion.push((p, 0.0));
                }
            }
            motion.sort_unstable_by_key(|&(p, _)| p);
            motion.dedup_by_key(|&mut (p, _)| p);
            for (p, v) in &mut motion {
                *v = std::mem::take(&mut moved[*p]);
            }
            let scale = crate::elimination::largest(&motion);
            if scale > 0.0 {
                motion.iter_mut().for_each(|(_, v)| *v /= scale);
            }
            motion.retain(|&(p, _)| owner[p] != usize::MAX);
            motion
        };
        for motion in eliminated.by.motions() {
            let motion = to_motion(&mut motion.into_iter());
            for moved in motion.chunk_by(|a, b| owner[a.0] == owner[b.0]) {
                let e = owner[moved[0].0];
                if let Some(v) = local(e, moved) {
                    let dim = params_of(e).len();
                    extend_basis(&mut spaces[e].follow, dim, v, tol);
                }
            }
        }
        if !own {
            continue;
        }
        // Per entity, the columns that are its own, and the rows that have one.
        let mut own_columns: Vec<Vec<usize>> = vec![Vec::new(); count];
        let mut own_rows: Vec<Vec<usize>> = vec![Vec::new(); count];
        let mut place: Vec<Option<(usize, usize)>> = vec![None; columns.len()];
        for (c, column) in columns.iter().enumerate() {
            let e = column.first().map_or(usize::MAX, |&(p, _)| owner[p]);
            if e != usize::MAX && column.iter().all(|&(p, _)| owner[p] == e) {
                place[c] = Some((e, own_columns[e].len()));
                own_columns[e].push(c);
            }
        }
        for (r, row) in eliminated.rows.iter().enumerate() {
            for &(e, _) in row.iter().filter_map(|&(c, _)| place[c].as_ref()) {
                if own_rows[e].last() != Some(&r) {
                    own_rows[e].push(r);
                }
            }
        }
        for (e, mine) in own_columns.iter().enumerate() {
            if mine.is_empty() {
                continue;
            }
            let restricted = |&r: &usize| {
                let entries = eliminated.rows[r].iter();
                let of_it = |&(c, v): &(usize, f64)| Some((place[c].filter(|p| p.0 == e)?.1, v));
                let mut row: system::SparseRow = entries.filter_map(of_it).collect();
                elimination::equilibrate(&mut row);
                row
            };
            let rows: Vec<system::SparseRow> = own_rows[e].iter().map(restricted).collect();
            let dim = params_of(e).len();
            for motion in Elimination::of(&rows, mine.len()).motions() {
                let motion = to_motion(&mut motion.into_iter().map(|(at, v)| (mine[at], v)));
                if let Some(v) = local(e, &motion) {
                    extend_basis(&mut spaces[e].own, dim, v, tol);
                }
            }
        }
    }
    // A free parameter no constraint touches can move as it likes.
    for (p, &e) in owner.iter().enumerate() {
        if e != usize::MAX && !fixed[p] && !touched_any[p] {
            let range = params_of(e);
            let mut v = vec![0.0; range.len()];
            v[p - range.start] = 1.0;
            extend_basis(&mut spaces[e].follow, range.len(), v.clone(), tol);
            if own {
                extend_basis(&mut spaces[e].own, range.len(), v, tol);
            }
        }
    }
    spaces
}

/// Per entity (`count` of them, entity `e` stepped by the columns
/// `params_of(e)`), whether some motion of it that no constraint resists
/// is physical (see [`motion_spaces`]). Without a gauge this is "some
/// parameter of it is movable" (see [`crate::mobility`]).
pub(crate) fn movable_entities<E: Equations + ?Sized, G: system::Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    count: usize,
    params_of: &dyn Fn(usize) -> std::ops::Range<usize>,
) -> Vec<bool> {
    motion_spaces(eqs, params, fixed, gauge, count, params_of, false)
        .iter()
        .map(|m| !m.follow.is_empty())
        .collect()
}

/// Per constraint, whether it is not met where the geometry stands: some
/// equation of it is off by more than [`RESIDUAL_TOL`] in its own units (the
/// size of a small component, the precision of its numbers — as a solve
/// judges it), in a component that, judged as a solve judges it, is not at
/// a solution. A component at a solution has none, whatever its rounding.
fn unmet_constraints<E: Equations + ?Sized>(eqs: &E, params: &[f64]) -> Vec<bool> {
    let mut unmet = vec![false; eqs.constraint_count()];
    for group in system::components(eqs, params) {
        let n_eq = system::equation_total(eqs, &group);
        if n_eq == 0 {
            continue;
        }
        let unit = system::equation_unit(eqs, &group, params);
        // (A family with equations of several kinds gives each its unit.)
        let units = eqs.row_units(&group, params);
        let unit_of = |row: usize| units.as_ref().map_or(unit, |units| units[row]);
        let f = system::eval_residuals(eqs, &group, params);
        let mut size = vec![0.0_f64; n_eq];
        system::row_magnitudes(eqs, &group, params, &mut size);
        let weighed: Vec<f64> = (f.iter().zip(&size).enumerate())
            .map(|(row, (r, s))| r / numerics::weight_of(*s, RESIDUAL_TOL, unit_of(row)))
            .collect();
        if numerics::rms(&weighed) < RESIDUAL_TOL {
            continue;
        }
        let mut row = 0;
        for &c in &group {
            let count = eqs.equation_count(c);
            unmet[c] = weighed[row..row + count]
                .iter()
                .any(|v| v.is_nan() || v.abs() > RESIDUAL_TOL);
            row += count;
        }
    }
    unmet
}
