//! The family-independent pipeline.
//!
//! The 2D-sketch and 3D-geometric families differ in their entity and
//! constraint vocabularies and in nothing else. Everything downstream of
//! "constraint `i` has these residuals and these Jacobian rows" is shared
//! and lives here, written once against the [`Equations`] trait:
//!
//! - [`components`] — connected components of the constraint graph;
//! - [`solve_components`] — the per-component Newton solve;
//! - [`diagnose`] — the rank-revealing diagnosis;
//! - the helpers they share ([`eval_residuals`], [`analytic_jacobian`],
//!   [`touched_params`]).
//!
//! A family plugs in with an [`Equations`] adapter over its entity and
//! constraint lists, plus a [`Gauge`] if some of its storage parameters are
//! not physical freedoms (the 3D planes and cylinders).

use std::borrow::Cow;
use std::collections::HashMap;
use std::sync::OnceLock;

use crate::alias::{Aliases, ClassSpace, Classes};
use crate::cholesky::{Cholesky, Symbolic};
use crate::diagnosis::{Diagnosis, CONSIST_TOL, PARTIAL_TOL, RANK_REL_TOL};
use crate::elimination::{self, Elimination, MANY_COLUMNS};
use crate::numerics::{
    self, gt, householder_qr_column_pivoting, le, AdditiveSpace, CoreOptions, SolveResult,
    SolveStatus, SparseJacobian, StepSpace,
};
use crate::structure;

/// A sparse row or direction: `(parameter or column index, value)` pairs.
pub(crate) type SparseRow = Vec<(usize, f64)>;

/// An equation whose residual is linear in at most two parameters with
/// unit coefficients (see [`Equations::alias`]).
#[derive(Debug, Clone, Copy)]
pub(crate) enum Alias {
    /// The residual is `params[param] − params[base] − offset`.
    Offset {
        param: usize,
        base: usize,
        offset: f64,
    },
    /// The residual is `params[param] − value`.
    Value { param: usize, value: f64 },
}

/// `Sync` when the connected components of one system may be solved on
/// several threads (feature `rayon`), nothing otherwise: a family that
/// caches per constraint then pays for a lock only where one is needed.
#[cfg(feature = "rayon")]
pub(crate) trait SharedAcrossThreads: Sync {}
#[cfg(feature = "rayon")]
impl<T: Sync + ?Sized> SharedAcrossThreads for T {}
/// See the `rayon` version.
#[cfg(not(feature = "rayon"))]
pub(crate) trait SharedAcrossThreads {}
#[cfg(not(feature = "rayon"))]
impl<T: ?Sized> SharedAcrossThreads for T {}

/// A list of constraints, each contributing scalar equations over a flat
/// parameter vector.
///
/// With feature `rayon` it is `Sync` (see [`SharedAcrossThreads`]): a
/// component evaluates only its own constraints, so whatever an
/// implementation caches per constraint is never contended.
pub(crate) trait Equations: SharedAcrossThreads {
    /// Number of constraints.
    fn constraint_count(&self) -> usize;

    /// Number of scalar equations constraint `index` contributes.
    fn equation_count(&self, index: usize) -> usize;

    /// Residuals of constraint `index` at `params`, written to `out`
    /// (`equation_count(index)` long).
    fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]);

    /// Jacobian rows of constraint `index` at `params`: `out[r]` receives
    /// the `(column, derivative)` pairs of equation `r`. Every column the
    /// constraint touches is listed, whatever the derivative value — the
    /// decomposition reads the touched set from here.
    fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]);

    /// Number of columns: the coordinates that Jacobian entries, the fixed
    /// mask and the degrees of freedom are counted in. They are the stored
    /// parameters themselves unless the family steps on a manifold, where a
    /// rigid body has seven stored numbers and six columns.
    fn column_count(&self, params: &[f64]) -> usize {
        params.len()
    }

    /// The step space of the free columns `free` (sorted ascending): how a
    /// step in those columns moves the stored parameters. Additive by
    /// default — column `i` is parameter `i`.
    fn step_space(&self, free: &[usize]) -> Box<dyn StepSpace + '_> {
        Box::new(AdditiveSpace::new(free.to_vec()))
    }

    /// Whether [`Equations::step_space`] is the additive one, column `i`
    /// being parameter `i`: then a component can be solved in parts (see
    /// [`crate::structure`]), each over some of its parameters, and a debug
    /// build checks its Jacobian against finite differences at every solve.
    fn steps_are_additive(&self) -> bool {
        true
    }

    /// The size of the quantity that column `column` steps, for judging
    /// what a rounding of it is worth: the magnitude of the parameter by
    /// default.
    fn column_magnitude(&self, column: usize, params: &[f64]) -> f64 {
        params[column].abs()
    }

    /// The parameters a single step of a solve may take only so far, as
    /// `(parameter, distance)` in ascending order: those whose equations
    /// turn round within a distance that does not depend on the size of the
    /// drawing, such as the angle of a point on a circle (see
    /// [`numerics::within_limits`]). None by default.
    fn step_limits(&self) -> &[(usize, f64)] {
        &[]
    }

    /// How far one unit of a step of a solve of the constraints `group` takes
    /// each of the columns `columns`, from where `params` is. Of the steps
    /// that meet the equations a solve takes the shortest, so a column with a
    /// large scale is one that gives way to the others. `None` (the default)
    /// when all are one. Only a family whose steps are additive may return
    /// any.
    fn step_scales(
        &self,
        _group: &[usize],
        _columns: &[usize],
        _params: &[f64],
    ) -> Option<Vec<f64>> {
        None
    }

    /// The size of the geometry the constraints `group` act on, if every
    /// equation of the family is a length: a component smaller than one
    /// unit is then held to the tolerance in proportion to that size,
    /// rather than to an absolute number that would let its equations stop
    /// far short of holding relative to it. `None` (the default) keeps the
    /// tolerance absolute.
    ///
    /// `enough` is as large a size as the caller tells apart: one that is at
    /// least that may be given before it has been worked out in full.
    fn length_scale(&self, _group: &[usize], _params: &[f64], _enough: f64) -> Option<f64> {
        None
    }

    /// Equation `row` of constraint `index`, if its residual is exactly
    /// one parameter less another and a constant, or one parameter less a
    /// constant (see [`Alias`]): such an equation is eliminated before the
    /// solve rather than iterated on. `None` (the default) for any other.
    /// Only a family whose steps are additive may return one.
    fn alias(&self, _index: usize, _row: usize) -> Option<Alias> {
        None
    }

    /// The signed quantities of constraint `index` whose sign a continuous
    /// motion of the geometry is not meant to change — which side of its
    /// line a circle is tangent on, whether an angle's line runs along the
    /// angle or against it, which way round a line a horizontal constraint
    /// holds — pushed onto `out`. A quantity may read the constraint's own
    /// value (the angle): a signature is then taken against the values the
    /// geometry was solved for (see [`crate::branch`]).
    ///
    /// Nothing by default, and nothing for a constraint whose solutions
    /// are one connected set (a distance, a radius, a coincidence): there
    /// is no other side for those to come out on. Each quantity must be
    /// scale-free, so that a sign is read from it the same way whatever
    /// the size of the drawing (see [`crate::branch`]).
    fn branch_witnesses(&self, _index: usize, _params: &[f64], _out: &mut Vec<f64>) {}
}

/// The indices of every constraint, in order.
pub(crate) fn all_indices<E: Equations + ?Sized>(eqs: &E) -> Vec<usize> {
    (0..eqs.constraint_count()).collect()
}

/// Number of scalar equations of the constraints `indices`.
pub(crate) fn equation_total<E: Equations + ?Sized>(eqs: &E, indices: &[usize]) -> usize {
    indices.iter().map(|&i| eqs.equation_count(i)).sum()
}

/// The stacked residual vector of the constraints `indices` at `params`.
pub(crate) fn eval_residuals<E: Equations + ?Sized>(
    eqs: &E,
    indices: &[usize],
    params: &[f64],
) -> Vec<f64> {
    let mut f = vec![0.0_f64; equation_total(eqs, indices)];
    eval_residuals_into(eqs, indices, params, &mut f);
    f
}

/// RMS residual of the whole system as the equations state it.
pub(crate) fn residual_rms<E: Equations + ?Sized>(eqs: &E, params: &[f64]) -> f64 {
    numerics::rms(&eval_residuals(eqs, &all_indices(eqs), params))
}

/// [`eval_residuals`] into the caller's buffer, which has one entry per
/// equation of `indices`.
pub(crate) fn eval_residuals_into<E: Equations + ?Sized>(
    eqs: &E,
    indices: &[usize],
    params: &[f64],
    f: &mut [f64],
) {
    let mut row = 0;
    for &i in indices {
        let count = eqs.equation_count(i);
        eqs.residuals(i, params, &mut f[row..row + count]);
        row += count;
    }
    debug_assert_eq!(row, f.len());
}

/// Sentinel of [`Assembly`]: an entry whose column is held, which the
/// Jacobian has no column for.
const HELD: usize = usize::MAX;

/// How the Jacobian of one component is assembled from the per-constraint
/// rows of [`Equations::jacobian`], laid out once per solve.
///
/// Each equation's row of the [`SparseJacobian`] holds the free columns its
/// constraint lists, and every entry the constraint lists is mapped to its
/// slot in the values when the layout is made. A build then writes each
/// derivative straight to its slot, with no lookup of the column. (The
/// trait promises that a constraint lists the same columns whatever their
/// values, in a fixed order; an entry that arrives in another order is
/// still placed, by a search of its row.)
struct Assembly {
    /// The free columns the rows list, ascending: column `k` of the Jacobian
    /// is `free[k]`.
    free: Vec<usize>,
    /// Per column of the family, its Jacobian column, or [`HELD`].
    col_of: Vec<usize>,
    /// The column `col_of[0]` is for: the lowest one touched.
    col_base: usize,
    /// Per listed row, its row of the pattern, or [`HELD`] for a row the
    /// [`Shape`] leaves out.
    pattern_row: Vec<usize>,
    /// Row `r` lists entries `entry_starts[r]..entry_starts[r + 1]`.
    entry_starts: Vec<usize>,
    /// The column of each listed entry, as the layout saw it.
    listed: Vec<usize>,
    /// The slot of each listed entry in the values, or [`HELD`].
    slots: Vec<usize>,
}

/// What an [`Assembly`] lays out, beyond one column per free parameter
/// and one row per equation.
#[derive(Clone, Copy, Default)]
struct Shape<'a> {
    /// One column per unknown class of these, each member's entries summed
    /// into it; the parameters of a known class are held.
    classes: Option<&'a Classes>,
    /// Rows laid out with no entries (they still have residuals): the
    /// absorbed ones.
    empty: Option<&'a [bool]>,
    /// The rows laid out at all; the others are not part of the Jacobian.
    keep: Option<&'a [bool]>,
    /// The only columns that may be free, by key (the class root, or the
    /// parameter), ascending; any other is held.
    columns: Option<&'a [usize]>,
}

/// The columns each equation of a component lists, the first pass of an
/// [`Assembly`].
struct Listing {
    /// Row `r` lists entries `entry_starts[r]..entry_starts[r + 1]`.
    entry_starts: Vec<usize>,
    /// The column of each listed entry.
    listed: Vec<usize>,
    /// The columns listed, ascending, each once.
    touched: Vec<usize>,
}

impl Listing {
    fn new<E: Equations + ?Sized>(
        eqs: &E,
        indices: &[usize],
        params: &[f64],
        scratch: &mut Vec<SparseRow>,
    ) -> Self {
        let mut entry_starts = vec![0];
        let mut listed: Vec<usize> = Vec::new();
        for &i in indices {
            for row in jacobian_rows(eqs, i, params, scratch) {
                listed.extend(row.iter().map(|&(column, _)| column));
                entry_starts.push(listed.len());
            }
        }
        let mut touched = listed.clone();
        touched.sort_unstable();
        touched.dedup();
        Self {
            entry_starts,
            listed,
            touched,
        }
    }
}

impl Assembly {
    /// Lay out the Jacobian of `listing` over the columns `fixed` does not
    /// hold, in the [`Shape`] `shape`.
    fn lay_out(listing: Listing, fixed: &[bool], shape: Shape<'_>) -> (Self, SparseJacobian) {
        let Listing {
            entry_starts,
            listed,
            touched,
        } = listing;
        let n_listed_rows = entry_starts.len() - 1;
        let empty = |r: usize| shape.empty.is_some_and(|empty| empty[r]);
        let kept = |r: usize| shape.keep.is_none_or(|keep| keep[r]);
        // The key of a free column: its class root, or itself.
        let key = |c: usize| match shape.classes {
            Some(classes) if classes.is_known(c) => None,
            Some(classes) => Some(classes.root_of(c)),
            None => Some(c),
        };
        let allowed = |k: usize| {
            shape
                .columns
                .is_none_or(|cols| cols.binary_search(&k).is_ok())
        };
        let free_key = |c: usize| {
            if fixed[c] {
                return None;
            }
            key(c).filter(|&k| allowed(k))
        };

        // Over the span of the touched columns only: a component of a large
        // system touches a few columns far from zero.
        let col_base = touched.first().copied().unwrap_or(0);
        let mut col_of = vec![HELD; touched.last().map_or(0, |&c| c + 1 - col_base)];
        let free: Vec<usize> = if shape.classes.is_none() && shape.columns.is_none() {
            let free: Vec<usize> = touched.iter().copied().filter(|&c| !fixed[c]).collect();
            for (k, &c) in free.iter().enumerate() {
                col_of[c - col_base] = k;
            }
            free
        } else {
            // The keys that a laid-out row touches.
            let mut keys: Vec<usize> = Vec::new();
            for (r, span) in entry_starts.windows(2).enumerate() {
                if empty(r) || !kept(r) {
                    continue;
                }
                keys.extend(listed[span[0]..span[1]].iter().filter_map(|&c| free_key(c)));
            }
            keys.sort_unstable();
            keys.dedup();
            for &c in &touched {
                if let Some(k) = free_key(c) {
                    if let Ok(at) = keys.binary_search(&k) {
                        col_of[c - col_base] = at;
                    }
                }
            }
            keys
        };

        // Per laid-out row, its free columns ascending and each once,
        // written straight into the pattern's column list.
        let mut pattern_row = vec![HELD; n_listed_rows];
        let mut starts = Vec::with_capacity(entry_starts.len());
        let mut cols: Vec<usize> = Vec::with_capacity(listed.len());
        starts.push(0);
        for (r, span) in entry_starts.windows(2).enumerate() {
            if !kept(r) {
                continue;
            }
            pattern_row[r] = starts.len() - 1;
            let begin = cols.len();
            if !empty(r) {
                cols.extend(
                    listed[span[0]..span[1]]
                        .iter()
                        .map(|&c| col_of[c - col_base])
                        .filter(|&k| k != HELD),
                );
            }
            cols[begin..].sort_unstable();
            let mut unique = begin;
            for at in begin..cols.len() {
                if unique == begin || cols[at] != cols[unique - 1] {
                    cols[unique] = cols[at];
                    unique += 1;
                }
            }
            cols.truncate(unique);
            starts.push(cols.len());
        }
        let pattern = SparseJacobian::from_parts(free.len(), starts, cols);
        let mut assembly = Self {
            free,
            col_of,
            col_base,
            entry_starts,
            listed,
            pattern_row,
            slots: Vec::new(),
        };
        let mut slots = Vec::with_capacity(assembly.listed.len());
        for r in 0..n_listed_rows {
            for e in assembly.entry_starts[r]..assembly.entry_starts[r + 1] {
                slots.push(if empty(r) {
                    HELD
                } else {
                    assembly.slot(&pattern, r, assembly.listed[e])
                });
            }
        }
        assembly.slots = slots;
        (assembly, pattern)
    }

    /// The slot of column `column` in listed row `r`, or [`HELD`].
    fn slot(&self, pattern: &SparseJacobian, r: usize, column: usize) -> usize {
        let row = self.pattern_row[r];
        let k = column
            .checked_sub(self.col_base)
            .and_then(|at| self.col_of.get(at))
            .copied()
            .unwrap_or(HELD);
        if k == HELD || row == HELD {
            return HELD;
        }
        match pattern.row_cols(row).binary_search(&k) {
            Ok(at) => pattern.row_start(row) + at,
            Err(_) => {
                // Outside the layout: the constraint listed a column it did
                // not list when the layout was made (or the row was laid
                // out empty).
                debug_assert!(
                    pattern.row_cols(row).is_empty(),
                    "row {r} lists column {column} outside its pattern"
                );
                HELD
            }
        }
    }

    /// Write the Jacobian of the constraints `indices` (those it was laid
    /// out for) at `params` into the values of `j`, which arrive zeroed.
    /// `scratch` is reused between builds.
    fn assemble<E: Equations + ?Sized>(
        &self,
        eqs: &E,
        indices: &[usize],
        params: &[f64],
        j: &mut SparseJacobian,
        scratch: &mut Vec<SparseRow>,
    ) {
        let mut r = 0;
        for &i in indices {
            for row in jacobian_rows(eqs, i, params, scratch) {
                let base = self.entry_starts[r];
                let laid_out = &self.listed[base..self.entry_starts[r + 1]];
                for (k, &(column, v)) in row.iter().enumerate() {
                    let slot = if laid_out.get(k) == Some(&column) {
                        self.slots[base + k]
                    } else {
                        self.slot(j, r, column)
                    };
                    if slot != HELD {
                        j.values_mut()[slot] += v;
                    }
                }
                r += 1;
            }
        }
    }
}

/// The Jacobian rows of constraint `index` at `params`, written into the
/// first rows of `scratch`, which keeps its rows (and their capacity) from
/// one call to the next.
fn jacobian_rows<'s, E: Equations + ?Sized>(
    eqs: &E,
    index: usize,
    params: &[f64],
    scratch: &'s mut Vec<SparseRow>,
) -> &'s [SparseRow] {
    let count = eqs.equation_count(index);
    if scratch.len() < count {
        scratch.resize_with(count, Vec::new);
    }
    let rows = &mut scratch[..count];
    for row in rows.iter_mut() {
        row.clear();
    }
    eqs.jacobian(index, params, rows);
    rows
}

/// Per equation of the constraints `indices`, the size of the numbers it is
/// computed from: `Σ|∂f/∂q|·|q|` over every column the equation touches,
/// held or free. One rounding of those numbers moves the residual by about
/// `ε` times this.
pub(crate) fn row_magnitudes<E: Equations + ?Sized>(
    eqs: &E,
    indices: &[usize],
    params: &[f64],
    out: &mut [f64],
) {
    let mut scratch: Vec<SparseRow> = Vec::new();
    let mut row = 0;
    for &i in indices {
        for entries in jacobian_rows(eqs, i, params, &mut scratch) {
            out[row] = entries
                .iter()
                .map(|&(column, v)| v.abs() * eqs.column_magnitude(column, params))
                .sum();
            row += 1;
        }
    }
}

/// Sorted, de-duplicated set of the parameters the constraints `indices`
/// touch (fixed or not).
pub(crate) fn touched_params<E: Equations + ?Sized>(
    eqs: &E,
    indices: &[usize],
    params: &[f64],
) -> Vec<usize> {
    let mut touched: Vec<usize> = Vec::new();
    let mut scratch: Vec<SparseRow> = Vec::new();
    for &i in indices {
        let rows = jacobian_rows(eqs, i, params, &mut scratch);
        touched.extend(rows.iter().flatten().map(|&(p, _)| p));
    }
    touched.sort_unstable();
    touched.dedup();
    touched
}

/// Connected components of the constraint graph.
///
/// Constraints and parameters form a bipartite graph (a constraint is
/// adjacent to every parameter it touches); its components partition the
/// constraints into subsystems that share no parameter and can be solved,
/// diagnosed and skipped independently. Returns groups of constraint
/// indices, ordered by first appearance, so the partition is deterministic.
/// A constraint that touches no parameter forms a group of its own.
pub(crate) fn components<E: Equations + ?Sized>(eqs: &E, params: &[f64]) -> Vec<Vec<usize>> {
    components_of(eqs, &all_indices(eqs), params)
}

/// [`components`] of the constraints `indices` alone: the connected
/// components of the graph those constraints span, as groups of the given
/// indices in order of first appearance.
pub(crate) fn components_of<E: Equations + ?Sized>(
    eqs: &E,
    indices: &[usize],
    params: &[f64],
) -> Vec<Vec<usize>> {
    let mut partition = Partition::new(eqs.column_count(params));
    let mut scratch: Vec<SparseRow> = Vec::new();
    for &i in indices {
        // A constraint with no equations (suppressed or removed) is not part
        // of the system: it gets no group.
        if eqs.equation_count(i) > 0 {
            let rows = jacobian_rows(eqs, i, params, &mut scratch);
            partition.add(i, rows.iter().flatten().map(|&(p, _)| p));
        }
    }
    partition.groups()
}

/// Items grouped by the nodes they share, directly or through other items
/// (union–find over the nodes).
pub(crate) struct Partition {
    parent: Vec<usize>,
    /// Every item with the first of its nodes.
    items: Vec<(usize, Option<usize>)>,
}

impl Partition {
    /// No items yet, over the nodes `0..nodes`.
    pub(crate) fn new(nodes: usize) -> Self {
        Self {
            parent: (0..nodes).collect(),
            items: Vec::new(),
        }
    }

    fn root(&mut self, node: usize) -> usize {
        let mut root = node;
        while self.parent[root] != root {
            root = self.parent[root];
        }
        let mut at = node;
        while self.parent[at] != root {
            at = std::mem::replace(&mut self.parent[at], root);
        }
        root
    }

    /// Add `item`, which joins `nodes`.
    pub(crate) fn add(&mut self, item: usize, nodes: impl IntoIterator<Item = usize>) {
        let mut nodes = nodes.into_iter();
        let first = nodes.next();
        if let Some(first) = first {
            for node in nodes {
                let (a, b) = (self.root(first), self.root(node));
                self.parent[a] = b;
            }
        }
        self.items.push((item, first));
    }

    /// The groups, and the items in each, in the order the items were added;
    /// an item without nodes is a group of its own.
    ///
    /// Items are placed by the final roots: placed as they are added, the
    /// earlier ones would go by stale roots when a later item joins two
    /// established groups.
    pub(crate) fn groups(mut self) -> Vec<Vec<usize>> {
        let mut groups: Vec<Vec<usize>> = Vec::new();
        let mut group_of: HashMap<usize, usize> = HashMap::new();
        for (item, first) in std::mem::take(&mut self.items) {
            let place = match first {
                Some(node) => *group_of.entry(self.root(node)).or_insert(groups.len()),
                None => groups.len(),
            };
            if place == groups.len() {
                groups.push(Vec::new());
            }
            groups[place].push(item);
        }
        groups
    }
}

/// Solve the selected connected components (`only` holds ordinals into
/// `components`; `None` selects all), one Newton solve each. Unselected
/// components are not iterated and their parameters are not touched.
///
/// `after_solve` runs once the selected components are done, before the
/// final residual is taken; it receives the parameters and the sorted set
/// of parameters the solved components touch (the 3D family re-pins its
/// plane representation there).
///
/// The reported status is the most severe one among the solved components;
/// the failure policy of `options` applies to each component separately.
pub(crate) fn solve_components<E, F>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    components: &[Vec<usize>],
    only: Option<&[usize]>,
    options: &CoreOptions,
    after_solve: F,
) -> SolveResult
where
    E: Equations + ?Sized,
    F: FnOnce(&mut [f64], &[usize]),
{
    solve_parts(
        eqs,
        params,
        fixed,
        components,
        None,
        only,
        options,
        after_solve,
    )
}

/// [`solve_components`] over the components of `plans`, keeping the plan of
/// each component it solves there for the next solve (see [`Plan`]).
pub(crate) fn solve_planned<E: Equations + ?Sized>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    plans: &Plans,
    only: Option<&[usize]>,
    options: &CoreOptions,
) -> SolveResult {
    solve_parts(
        eqs,
        params,
        fixed,
        plans.components(),
        Some(plans),
        only,
        options,
        |_, _| {},
    )
}

#[allow(clippy::too_many_arguments)]
fn solve_parts<E, F>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    components: &[Vec<usize>],
    plans: Option<&Plans>,
    only: Option<&[usize]>,
    options: &CoreOptions,
    after_solve: F,
) -> SolveResult
where
    E: Equations + ?Sized,
    F: FnOnce(&mut [f64], &[usize]),
{
    let groups: Vec<&[usize]> = components
        .iter()
        .enumerate()
        .filter(|(ordinal, _)| only.is_none_or(|selected| selected.contains(ordinal)))
        .map(|(_, group)| group.as_slice())
        .collect();

    #[cfg(feature = "rayon")]
    let solved = {
        let runs = parallel_runs(eqs, &groups);
        if runs.len() >= 2 {
            solve_in_parallel(eqs, params, fixed, plans, &runs, options)
        } else {
            solve_in_turn(eqs, params, fixed, plans, &groups, options)
        }
    };
    #[cfg(not(feature = "rayon"))]
    let solved = solve_in_turn(eqs, params, fixed, plans, &groups, options);

    let mut iterations = 0usize;
    let mut converged = true;
    let mut status = SolveStatus::Converged;
    let mut solved_touched: Vec<usize> = Vec::new();
    for one in solved {
        iterations += one.result.iterations;
        converged &= one.result.converged;
        status = status.max(one.result.status);
        // Components share no parameters, so the union stays duplicate-free.
        solved_touched.extend(one.touched);
    }
    solved_touched.sort_unstable();
    after_solve(params, &solved_touched);

    SolveResult {
        converged,
        residual: residual_rms(eqs, params),
        iterations,
        status,
        satisfied_level: 0,
    }
}

/// What the solve of one component left behind.
struct Solved {
    result: SolveResult,
    /// The columns its constraints touch, held or free.
    touched: Vec<usize>,
    /// The stored parameters the solve may have changed (those of its free
    /// columns; a rigid body stores seven numbers for six columns).
    #[cfg(feature = "rayon")]
    moved: Vec<usize>,
}

/// Solve the components `groups` one after the other on `params`.
fn solve_in_turn<E: Equations + ?Sized>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    plans: Option<&Plans>,
    groups: &[&[usize]],
    options: &CoreOptions,
) -> Vec<Solved> {
    groups
        .iter()
        .map(|group| solve_one(eqs, group, plans, params, fixed, options))
        .collect()
}

/// Solve runs of components on the threads of the current rayon pool, one
/// task per run (see [`parallel_runs`]).
///
/// Each task works on its own copy of the parameters and solves its run in
/// turn on it; afterwards every component's moved parameters are copied
/// back. A component reads only the parameters its constraints touch and
/// writes only its own, so it computes exactly what it would in
/// [`solve_in_turn`]: the results are bitwise the same, whatever the number
/// of threads.
#[cfg(feature = "rayon")]
fn solve_in_parallel<E: Equations + ?Sized>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    plans: Option<&Plans>,
    runs: &[&[&[usize]]],
    options: &CoreOptions,
) -> Vec<Solved> {
    use rayon::prelude::*;

    let parts: Vec<(Vec<f64>, Vec<Solved>)> = {
        let start: &[f64] = params;
        runs.par_iter()
            .map(|run| {
                let mut local = start.to_vec();
                let done = solve_in_turn(eqs, &mut local, fixed, plans, run, options);
                (local, done)
            })
            .collect()
    };
    let mut solved = Vec::new();
    for (local, done) in parts {
        for one in done {
            for &i in &one.moved {
                params[i] = local[i];
            }
            solved.push(one);
        }
    }
    solved
}

/// The components `groups` cut into runs of consecutive components, the
/// tasks of [`solve_in_parallel`]: one per [`PARALLEL_RUN_EQUATIONS`]
/// equations, at most one per thread of the pool, each holding about the
/// same number of equations. A single run means there is too little to
/// share out, and the components are solved in turn.
///
/// A task has to be worth waking a thread for, and the slowest task sets
/// the time. Measured on this crate's fixtures (24 threads): one task per
/// component cost 20–65 µs more than solving in turn on systems of 2–10
/// small components, broke even at 20 rectangles and gained only 30% at
/// 200. Tasks of at least 64, 96 and 128 equations, the work shared out
/// evenly, all made 200 rectangles about twice as fast and 40 and 80
/// grounded bodies 10–17% faster; 20 rectangles (360 equations) gained 21%,
/// 25% and 8% — at 128 they make two tasks — so 96 it is. Below 192
/// equations nothing is shared out.
#[cfg(feature = "rayon")]
fn parallel_runs<'g, E: Equations + ?Sized>(
    eqs: &E,
    groups: &'g [&'g [usize]],
) -> Vec<&'g [&'g [usize]]> {
    let sizes: Vec<usize> = groups
        .iter()
        .map(|group| equation_total(eqs, group))
        .collect();
    let total: usize = sizes.iter().sum();
    let tasks = (total / PARALLEL_RUN_EQUATIONS).min(rayon::current_num_threads());
    if tasks < 2 {
        return vec![groups];
    }
    // Cut where the running total passes each multiple of an equal share.
    let mut runs = Vec::with_capacity(tasks);
    let (mut begin, mut held) = (0, 0);
    for (k, size) in sizes.iter().enumerate() {
        held += size;
        if runs.len() + 1 < tasks && held * tasks >= (runs.len() + 1) * total {
            runs.push(&groups[begin..=k]);
            begin = k + 1;
        }
    }
    if begin < groups.len() {
        runs.push(&groups[begin..]);
    }
    runs
}

/// The equations per task of the parallel solve (see [`parallel_runs`]).
#[cfg(feature = "rayon")]
const PARALLEL_RUN_EQUATIONS: usize = 96;

/// What the solve of one component needs that depends on the structure of
/// the system alone — which constraints are active, which parameters they
/// list, which are held — and not on any value: kept by [`Plans`] from one
/// solve to the next while the topology holds.
pub(crate) struct Plan {
    /// The columns the constraints touch, held or free, ascending.
    touched: Vec<usize>,
    /// The layout over every free parameter: made with the plan for a
    /// component without classes, and only if a solve needs it (it falls
    /// back to the whole system) for one with them.
    whole: OnceLock<(Assembly, SparseJacobian)>,
    /// With classes of aliased parameters (see [`crate::alias`]): which
    /// rows they absorb, the layout over the classes and its step space.
    classes: Option<ClassPlan>,
    /// The blocks the component falls into (see [`crate::structure`]),
    /// when there are at least two and the family steps additively.
    blocks: Option<Vec<BlockPlan>>,
}

/// The part of a [`Plan`] for a component solved over classes.
struct ClassPlan {
    /// Per equation, whether its classes absorb it (the same at every
    /// solve: it depends on the structure only, not on the offsets).
    absorbed: Vec<bool>,
    assembly: Assembly,
    pattern: SparseJacobian,
    space: ClassSpace,
}

impl Plan {
    /// The plan of the constraints `group`, and the classes found at
    /// `params` while making it (for the solve at hand to use).
    fn new<E: Equations + ?Sized>(
        eqs: &E,
        group: &[usize],
        params: &[f64],
        fixed: &[bool],
        scratch: &mut Vec<SparseRow>,
    ) -> (Self, Option<Classes>) {
        let listing = Listing::new(eqs, group, params, scratch);
        let touched = listing.touched.clone();
        let classes = Aliases::classes_of(eqs, group, &touched, params, fixed);
        let whole = OnceLock::new();
        let plan = match &classes {
            Some(classes) => {
                let (assembly, pattern) = Assembly::lay_out(
                    listing,
                    fixed,
                    Shape {
                        classes: Some(classes),
                        empty: Some(&classes.absorbed),
                        ..Shape::default()
                    },
                );
                let space = ClassSpace::new(classes, &assembly.free, fixed);
                Some(ClassPlan {
                    absorbed: classes.absorbed.clone(),
                    assembly,
                    pattern,
                    space,
                })
            }
            None => {
                let _ = whole.set(Assembly::lay_out(listing, fixed, Shape::default()));
                None
            }
        };
        let blocks = if eqs.steps_are_additive() {
            match (&plan, &classes) {
                (Some(class_plan), Some(classes)) => block_plans(
                    eqs,
                    group,
                    params,
                    fixed,
                    Some(classes),
                    &class_plan.pattern,
                    &class_plan.assembly.free,
                    &classes.absorbed,
                    scratch,
                ),
                _ => whole.get().and_then(|(assembly, pattern)| {
                    block_plans(
                        eqs,
                        group,
                        params,
                        fixed,
                        None,
                        pattern,
                        &assembly.free,
                        &vec![false; pattern.n_rows()],
                        scratch,
                    )
                }),
            }
        } else {
            None
        };
        (
            Self {
                touched,
                whole,
                classes: plan,
                blocks,
            },
            classes,
        )
    }

    /// The layout over every free parameter of the constraints `group`
    /// (listed afresh if the plan does not have it: what an equation lists
    /// does not depend on `params`).
    fn whole<E: Equations + ?Sized>(
        &self,
        eqs: &E,
        group: &[usize],
        params: &[f64],
        fixed: &[bool],
        scratch: &mut Vec<SparseRow>,
    ) -> &(Assembly, SparseJacobian) {
        self.whole.get_or_init(|| {
            Assembly::lay_out(
                Listing::new(eqs, group, params, scratch),
                fixed,
                Shape::default(),
            )
        })
    }
}

/// The connected components of a system and the [`Plan`] of each, made at
/// a component's first solve. Valid while the structure of the system does
/// not change; the owner keys it by its topology revision.
pub(crate) struct Plans {
    components: Vec<Vec<usize>>,
    /// Per constraint, the component it belongs to (`usize::MAX` for none).
    component_of: Vec<usize>,
    plans: Vec<OnceLock<Plan>>,
}

impl Plans {
    /// The components of `eqs` at `params`, with no plan made yet.
    pub(crate) fn new<E: Equations + ?Sized>(eqs: &E, params: &[f64]) -> Self {
        let components = components(eqs, params);
        let mut component_of = vec![usize::MAX; eqs.constraint_count()];
        for (ordinal, group) in components.iter().enumerate() {
            for &i in group {
                component_of[i] = ordinal;
            }
        }
        let plans = components.iter().map(|_| OnceLock::new()).collect();
        Self {
            components,
            component_of,
            plans,
        }
    }

    /// The components, as [`components`] gives them.
    pub(crate) fn components(&self) -> &[Vec<usize>] {
        &self.components
    }

    /// The constraints of the components `ordinals`, in one list.
    pub(crate) fn merged(&self, ordinals: &[usize]) -> Vec<usize> {
        let groups = ordinals.iter().map(|&ordinal| &self.components[ordinal]);
        groups.flatten().copied().collect()
    }

    /// The slot of the plan of the component `group` belongs to.
    fn slot(&self, group: &[usize]) -> Option<&OnceLock<Plan>> {
        let ordinal = *self.component_of.get(*group.first()?)?;
        self.plans.get(ordinal)
    }
}

/// One block of a component (see [`crate::structure`]), laid out for its
/// own solve: its equations over its own columns, the rest held.
struct BlockPlan {
    /// The constraints its equations belong to, in the order of the group.
    sub: Vec<usize>,
    /// Per equation of `sub`, whether it is one of the block's.
    keep: Vec<bool>,
    /// How many are.
    kept: usize,
    assembly: Assembly,
    pattern: SparseJacobian,
    /// Over classes, or over plain parameters.
    space: Box<dyn StepSpace + Send + Sync>,
}

/// The blocks of the component `group`, laid out on `pattern` (over the
/// columns `keys`; rows `skip` marks are left out), or `None` when it does
/// not fall into at least two.
#[allow(clippy::too_many_arguments)]
fn block_plans<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    fixed: &[bool],
    classes: Option<&Classes>,
    pattern: &SparseJacobian,
    keys: &[usize],
    skip: &[bool],
    scratch: &mut Vec<SparseRow>,
) -> Option<Vec<BlockPlan>> {
    let blocks = structure::blocks(pattern, skip);
    if blocks.len() < 2 {
        return None;
    }
    // The first row of each constraint of the group, and the constraint
    // (by position in the group) of each row.
    let mut first = Vec::with_capacity(group.len() + 1);
    let mut owner = Vec::new();
    first.push(0);
    for (at, &i) in group.iter().enumerate() {
        let count = eqs.equation_count(i);
        owner.extend(std::iter::repeat_n(at, count));
        first.push(first[at] + count);
    }
    let members = classes.map(|classes| ClassSpace::members(classes, fixed));
    let plans = blocks
        .iter()
        .map(|block| {
            let block_keys: Vec<usize> = block.cols.iter().map(|&k| keys[k]).collect();
            let mut positions: Vec<usize> = block.rows.iter().map(|&r| owner[r]).collect();
            positions.dedup();
            let sub: Vec<usize> = positions.iter().map(|&at| group[at]).collect();
            let mut keep = Vec::with_capacity(equation_total(eqs, &sub));
            for &at in &positions {
                for r in first[at]..first[at + 1] {
                    keep.push(block.rows.binary_search(&r).is_ok());
                }
            }
            let listing = Listing::new(eqs, &sub, params, scratch);
            let shape = Shape {
                classes,
                empty: None,
                keep: Some(&keep),
                columns: Some(&block_keys),
            };
            let (assembly, pattern) = Assembly::lay_out(listing, fixed, shape);
            let space: Box<dyn StepSpace + Send + Sync> = match &members {
                Some(members) => Box::new(ClassSpace::of_roots(members, &assembly.free)),
                None => Box::new(AdditiveSpace::new(assembly.free.clone())),
            };
            BlockPlan {
                sub,
                kept: block.rows.len(),
                keep,
                assembly,
                pattern,
                space,
            }
        })
        .collect();
    Some(plans)
}

/// Solve the blocks `blocks` of a component one after the other, each for
/// its own columns with the others held, each from where it stands. Stops
/// at the first that does not converge and reports it; the caller puts
/// the parameters back.
fn solve_blocks<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    blocks: &[BlockPlan],
    params: &mut [f64],
    unit: f64,
    scratch: &mut Vec<SparseRow>,
    options: &CoreOptions,
) -> SolveResult {
    let mut iterations = 0;
    let mut status = SolveStatus::Converged;
    for block in blocks {
        let small = solve_small_block(eqs, block, params, unit, scratch, options);
        let result = small.unwrap_or_else(|| {
            newton_over(
                eqs,
                &block.sub,
                Some(&block.keep),
                params,
                &*block.space,
                (&block.assembly, &block.pattern),
                unit,
                scratch,
                options,
            )
        });
        iterations += result.iterations;
        status = status.max(result.status);
        if !result.converged {
            return SolveResult {
                iterations,
                ..result
            };
        }
    }
    SolveResult {
        converged: true,
        residual: numerics::rms(&eval_residuals(eqs, group, params)),
        iterations,
        status,
        satisfied_level: 0,
    }
}

/// [`Equations::step_limits`] in the coordinates of `space`.
fn limits_in<E: Equations + ?Sized>(eqs: &E, space: &dyn StepSpace) -> Vec<(usize, f64)> {
    let limits = eqs.step_limits();
    if limits.is_empty() {
        return Vec::new();
    }
    let storage = space.storage().iter().enumerate();
    storage
        .filter_map(|(at, p)| {
            let found = limits.binary_search_by_key(p, |&(limited, _)| limited);
            Some((space.coordinate(at)?, limits[found.ok()?].1))
        })
        .collect()
}

/// The entries of `all` that `keep` marks, into the first of `out`.
fn compact(all: &[f64], keep: &[bool], out: &mut [f64]) {
    let kept = all.iter().zip(keep).filter(|(_, &keep)| keep);
    for (out, (v, _)) in out.iter_mut().zip(kept) {
        *out = *v;
    }
}

/// The largest square block solved by [`solve_small_block`].
const SMALL_BLOCK: usize = 3;

/// A square block of at most [`SMALL_BLOCK`] unknowns solved by plain
/// Newton steps on its dense Jacobian, each halved until it lowers the
/// residual, from where the block stands — so it settles on the root
/// nearest to that, as the block's equations see it. Converged, it takes
/// further steps while they strictly lower the residual (up to the polish
/// count), as the general loop does. `None` when it does not apply or does
/// not get there (a singular step, no step that helps, the iteration limit,
/// an equation that cannot be met to the tolerance where its numbers
/// stand): the general loop then takes the block from where it started.
fn solve_small_block<E: Equations + ?Sized>(
    eqs: &E,
    block: &BlockPlan,
    params: &mut [f64],
    unit: f64,
    scratch: &mut Vec<SparseRow>,
    options: &CoreOptions,
) -> Option<SolveResult> {
    let space = &*block.space;
    let n = space.dim();
    if n == 0 || n > SMALL_BLOCK || block.kept != n || options.norm != numerics::ResidualNorm::Rms {
        return None;
    }
    let tolerance = options.tolerance * unit;
    let limits = limits_in(eqs, space);
    let storage = space.storage();
    let start = numerics::save(params, storage);
    let mut all = vec![0.0_f64; block.keep.len()];
    let mut eval = |p: &[f64], f: &mut [f64; SMALL_BLOCK]| {
        eval_residuals_into(eqs, &block.sub, p, &mut all);
        compact(&all, &block.keep, f);
        numerics::rms(&f[..n])
    };
    let give_up = |params: &mut [f64]| {
        numerics::restore(params, storage, &start);
        None
    };
    let mut j = block.pattern.clone();
    let mut f = [0.0_f64; SMALL_BLOCK];
    let mut residual = eval(params, &mut f);
    let mut iterations = 0;
    let mut polish = 0;
    loop {
        if !residual.is_finite() {
            return give_up(params);
        }
        let converged = residual < tolerance;
        if converged && (residual == 0.0 || polish >= options.polish_steps) {
            break;
        }
        if !converged && iterations >= options.max_iterations {
            return give_up(params);
        }
        // The dense Jacobian of the block.
        j.values_mut().fill(0.0);
        block
            .assembly
            .assemble(eqs, &block.sub, params, &mut j, scratch);
        let mut a = [[0.0_f64; SMALL_BLOCK]; SMALL_BLOCK];
        for (r, row) in a.iter_mut().enumerate().take(n) {
            for (&c, &v) in j.row_cols(r).iter().zip(j.row_values(r)) {
                row[c] = v;
            }
        }
        let Some(step) = solve_dense(&mut a, &f, n) else {
            if converged {
                break;
            }
            return give_up(params);
        };
        let saved = numerics::save(params, storage);
        let mut taken = None;
        let mut scale = numerics::within_limits(&step[..n], &limits);
        for _ in 0..if converged { 1 } else { 20 } {
            let trial = step.map(|h| h * scale);
            space.apply(params, &saved, &trial[..n]);
            let mut f_new = [0.0_f64; SMALL_BLOCK];
            let r_new = eval(params, &mut f_new);
            if r_new < residual {
                taken = Some((f_new, r_new));
                break;
            }
            scale *= 0.5;
        }
        match taken {
            Some((f_new, r_new)) => {
                f = f_new;
                residual = r_new;
                if converged {
                    polish += 1;
                } else {
                    iterations += 1;
                }
            }
            None => {
                numerics::restore(params, storage, &saved);
                if converged {
                    break;
                }
                return give_up(params);
            }
        }
    }
    Some(SolveResult {
        converged: true,
        residual,
        iterations,
        status: SolveStatus::Converged,
        satisfied_level: 0,
    })
}

/// Solve `a·h = −f` for the leading `n × n` of `a` by Gaussian elimination
/// with partial pivoting; `None` if a pivot is not above `PIVOT_TOL`
/// relative to the largest entry.
fn solve_dense(
    a: &mut [[f64; SMALL_BLOCK]; SMALL_BLOCK],
    f: &[f64; SMALL_BLOCK],
    n: usize,
) -> Option<[f64; SMALL_BLOCK]> {
    let mut b = [0.0_f64; SMALL_BLOCK];
    for i in 0..n {
        b[i] = -f[i];
    }
    let scale = a[..n]
        .iter()
        .flat_map(|row| row[..n].iter())
        .fold(0.0_f64, |m, v| m.max(v.abs()));
    if scale == 0.0 || !scale.is_finite() {
        return None;
    }
    for k in 0..n {
        let pivot = (k..n)
            .max_by(|&x, &y| a[x][k].abs().total_cmp(&a[y][k].abs()))
            .expect("rows left");
        if a[pivot][k].abs() <= numerics::PIVOT_TOL * scale {
            return None;
        }
        a.swap(k, pivot);
        b.swap(k, pivot);
        for i in k + 1..n {
            let m = a[i][k] / a[k][k];
            for c in k..n {
                a[i][c] -= m * a[k][c];
            }
            b[i] -= m * b[k];
        }
    }
    let mut h = [0.0_f64; SMALL_BLOCK];
    for k in (0..n).rev() {
        let mut v = b[k];
        for c in k + 1..n {
            v -= a[k][c] * h[c];
        }
        h[k] = v / a[k][k];
    }
    h.iter().all(|v| v.is_finite()).then_some(h)
}

/// Solve one connected subsystem: only the free parameters its constraints
/// touch may move.
///
/// The equations that only alias one parameter to another or to a value
/// are eliminated first (see [`crate::alias`]): the parameters are put where
/// those equations say, and the solve runs over one column per class of
/// parameters still unknown. If that solve does not converge, the
/// parameters are put back and the component is solved over every
/// parameter, as without the elimination.
///
/// What depends on the structure alone comes from the component's [`Plan`]
/// in `plans`, made now if it is not there yet; without `plans` it is made
/// for this solve and dropped.
fn solve_one<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    plans: Option<&Plans>,
    params: &mut [f64],
    fixed: &[bool],
    options: &CoreOptions,
) -> Solved {
    let mut scratch: Vec<SparseRow> = Vec::new();
    let unit = equation_unit(eqs, group, params);
    // The component's plan, or one made for this solve alone.
    let own = OnceLock::new();
    let slot = plans.and_then(|plans| plans.slot(group)).unwrap_or(&own);
    let mut fresh: Option<Classes> = None;
    let plan = slot.get_or_init(|| {
        let (plan, classes) = Plan::new(eqs, group, params, fixed, &mut scratch);
        fresh = classes;
        plan
    });
    let touched = &plan.touched;

    // One-shot integration check (debug builds): the analytic assembly
    // must agree with central differences at the starting point, over
    // every parameter and before anything moves. The exhaustive
    // per-variant gates live with the constraint definitions; this catches
    // per-call assembly bugs (column mapping, mask filtering).
    #[cfg(debug_assertions)]
    if eqs.steps_are_additive() {
        let (assembly, pattern) = plan.whole(eqs, group, params, fixed, &mut scratch);
        let mut built = pattern.clone();
        assembly.assemble(eqs, group, params, &mut built, &mut scratch);
        debug_check_jacobian(eqs, group, params, &assembly.free, &built.to_dense());
    }

    // A start that is not a number is reported as it stands (`Diverged`),
    // not mended by putting the parameters where their classes say.
    let finite = touched.iter().all(|&p| params[p].is_finite());
    // The offsets and the known values follow the dimensions, so the classes
    // are found afresh; what they absorb does not change.
    let classes = (plan.classes.as_ref().filter(|_| finite)).and_then(|class_plan| {
        let found = fresh.or_else(|| Aliases::classes_of(eqs, group, touched, params, fixed))?;
        debug_assert_eq!(found.absorbed, class_plan.absorbed);
        Some((class_plan, found))
    });
    let movable: Vec<usize> = touched.iter().copied().filter(|&p| !fixed[p]).collect();
    let solved = |result: SolveResult, _moved: &[usize]| Solved {
        result,
        #[cfg(feature = "rayon")]
        moved: _moved.to_vec(),
        touched: touched.clone(),
    };
    // One way of solving it, from the start with the parameters put where
    // their classes say; one that does not get there leaves no trace.
    let mut attempt = |solve: &mut dyn FnMut(&mut [f64]) -> SolveResult| {
        let start = numerics::save(params, &movable);
        if let Some((_, classes)) = &classes {
            classes.snap(params, fixed);
        }
        let result = solve(params);
        if !result.converged {
            numerics::restore(params, &movable, &start);
        }
        result.converged.then_some(result)
    };
    let blocks = plan.blocks.as_ref().filter(|_| finite);
    if let Some(blocks) = blocks.filter(|_| classes.is_some() || plan.classes.is_none()) {
        let by_blocks = attempt(&mut |params| {
            solve_blocks(eqs, group, blocks, params, unit, &mut scratch, options)
        });
        if let Some(result) = by_blocks {
            return solved(result, &movable);
        }
    }
    if let Some((class_plan, _)) = &classes {
        let by_classes = attempt(&mut |params| {
            newton_over(
                eqs,
                group,
                None,
                params,
                &class_plan.space,
                (&class_plan.assembly, &class_plan.pattern),
                unit,
                &mut scratch,
                options,
            )
        });
        if let Some(result) = by_classes {
            return solved(result, &movable);
        }
    }

    // Over every free column the constraints touch.
    let (assembly, pattern) = plan.whole(eqs, group, params, fixed, &mut scratch);
    let space = eqs.step_space(&assembly.free);
    let result = newton_over(
        eqs,
        group,
        None,
        params,
        &*space,
        (assembly, pattern),
        unit,
        &mut scratch,
        options,
    );
    solved(result, space.storage())
}

/// A step space in which one unit of coordinate `k` is `scales[k]` of `space`
/// (see [`Equations::step_scales`]).
struct ScaledSpace<'a> {
    space: &'a dyn StepSpace,
    scales: &'a [f64],
}

impl StepSpace for ScaledSpace<'_> {
    fn dim(&self) -> usize {
        self.space.dim()
    }

    fn storage(&self) -> &[usize] {
        self.space.storage()
    }

    fn coordinate(&self, at: usize) -> Option<usize> {
        // Only what is not scaled is limited in how far it may go.
        (self.space.coordinate(at)).filter(|&k| self.scales[k] == 1.0)
    }

    fn sizes(&self, free: &[usize], size: &dyn Fn(usize) -> f64, out: &mut [f64]) {
        self.space.sizes(free, size, out);
        out.iter_mut().zip(self.scales).for_each(|(v, s)| *v /= s);
    }

    fn apply(&self, params: &mut [f64], saved: &[f64], step: &[f64]) {
        let step: Vec<f64> = step.iter().zip(self.scales).map(|(v, s)| v * s).collect();
        self.space.apply(params, saved, &step);
    }
}

/// The Newton solve of the constraints `group` over the columns of
/// `space`, whose Jacobian is laid out as `layout` says; with `keep`, of only
/// the equations it marks (one flag per equation of `group`).
#[allow(clippy::too_many_arguments)]
fn newton_over<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    keep: Option<&[bool]>,
    params: &mut [f64],
    space: &dyn StepSpace,
    layout: (&Assembly, &SparseJacobian),
    unit: f64,
    scratch: &mut Vec<SparseRow>,
    options: &CoreOptions,
) -> SolveResult {
    let (assembly, pattern) = layout;
    let scales = eqs.step_scales(group, &assembly.free, params);
    let scaled = scales.as_ref().map(|scales| ScaledSpace { space, scales });
    let space = scaled.as_ref().map_or(space, |scaled| scaled);
    // With `keep`, every equation of the constraints is evaluated and the
    // kept ones are passed on.
    let total = equation_total(eqs, group);
    let mut all = vec![0.0_f64; keep.map_or(0, |_| total)];
    let residuals = |p: &[f64], out: &mut [f64]| match keep {
        None => eval_residuals_into(eqs, group, p, out),
        Some(keep) => {
            eval_residuals_into(eqs, group, p, &mut all);
            compact(&all, keep, out);
        }
    };
    let mut rows = |p: &[f64], out: &mut [f64]| match keep {
        None => row_magnitudes(eqs, group, p, out),
        Some(keep) => {
            let mut all = vec![0.0_f64; total];
            row_magnitudes(eqs, group, p, &mut all);
            compact(&all, keep, out);
        }
    };
    let mut columns = |p: &[f64], out: &mut [f64]| {
        space.sizes(&assembly.free, &|c| eqs.column_magnitude(c, p), out);
    };
    numerics::newton_solve_in(
        params,
        space,
        pattern.n_rows(),
        residuals,
        numerics::Jacobian::Analytic {
            pattern: pattern.clone(),
            build: &mut |p, j| {
                assembly.assemble(eqs, group, p, j, scratch);
                if let Some(scales) = &scales {
                    numerics::scale_columns(j, scales);
                }
            },
        },
        Some(numerics::Magnitudes {
            columns: &mut columns,
            rows: &mut rows,
            unit,
            limits: &limits_in(eqs, space),
        }),
        options,
    )
}

/// The unit the equations of the component `group` are measured in: its
/// [`Equations::length_scale`] when that is below one, and one
/// otherwise — a model larger than a unit keeps the absolute tolerance,
/// which the precision of its numbers already bounds (see
/// [`numerics::PRECISION_ULPS`]). A size of zero (every point in one
/// place) or none at all gives one too.
pub(crate) fn equation_unit<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
) -> f64 {
    match eqs.length_scale(group, params, 1.0) {
        Some(size) if size > 0.0 && size < 1.0 => size,
        _ => 1.0,
    }
}

/// The debug-build cross-check of [`solve_one`]: the analytic Jacobian of a
/// component against central differences of its residuals.
///
/// A difference is only evidence where it can be trusted, and it cannot
/// always: a step of 1e-7 is a tenth of a feature one micron across
/// (truncation), and it is a single float spacing a billion units from the
/// origin (rounding). So a mismatch is put to a second difference at half
/// the step. The two extrapolate to a better estimate (the truncation error
/// falls by four when the step halves); an analytic entry that agrees with
/// that is right. Otherwise, if the two differences agree closely with each
/// other, they are resolving the derivative and the analytic entry is what
/// is wrong: this panics. If they do not, the entry is left unjudged.
///
/// A residual can also have no derivative here to be checked against. The
/// internal tangency of two spheres is `|r1 − r2|` against the distance
/// between their centres: at equal radii that has a corner, where an
/// implementation legitimately differentiates one side of it while a
/// central difference averages the two sides into something that is
/// neither. Such a row is recognised by its two one-sided differences
/// disagreeing — for a smooth residual they agree to within the step —
/// and is left unjudged too.
#[cfg(debug_assertions)]
fn debug_check_jacobian<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    params: &mut [f64],
    free: &[usize],
    analytic: &[Vec<f64>],
) {
    let n_eq = analytic.len();
    let mut eval = |p: &[f64], f: &mut [f64]| eval_residuals_into(eqs, group, p, f);
    let mut j_fd = vec![vec![0.0_f64; free.len()]; n_eq];
    numerics::numerical_jacobian_into(params, free, n_eq, &mut eval, &mut j_fd);

    // Rounding of the residuals, blown up by the division by the step: of
    // the numbers they are computed from, and of what they come to, where one
    // of those is a large constant.
    let mut size = vec![0.0_f64; n_eq];
    row_magnitudes(eqs, group, params, &mut size);
    let residuals = eval_residuals(eqs, group, params);
    size.iter_mut()
        .zip(residuals)
        .for_each(|(size, f)| *size += f.abs());
    let allowed = |row: usize, fd: f64| {
        1.0e-4 * (1.0 + fd.abs()) + 4.0 * f64::EPSILON * size[row] / (2.0 * numerics::FD_H)
    };

    for (ci, &param) in free.iter().enumerate() {
        let off: Vec<usize> = (0..n_eq)
            .filter(|&ri| (analytic[ri][ci] - j_fd[ri][ci]).abs() > allowed(ri, j_fd[ri][ci]))
            .collect();
        if off.is_empty() {
            continue;
        }
        // The second difference, and the two sides it is made of.
        let here = params[param];
        let h = 0.5 * numerics::fd_step(here);
        let (above, below) = (here + h, here - h);
        let mut at = |x: f64| {
            params[param] = x;
            eval_residuals(eqs, group, params)
        };
        let (f_above, f_below, f_here) = (at(above), at(below), at(here));
        for ri in off {
            let (va, vf) = (analytic[ri][ci], j_fd[ri][ci]);
            let limit = allowed(ri, vf);
            let half = (f_above[ri] - f_below[ri]) / (above - below);
            let up = (f_above[ri] - f_here[ri]) / (above - here);
            let down = (f_here[ri] - f_below[ri]) / (here - below);
            let corner = (up - down).abs() > 4.0 * limit;
            let extrapolated = (4.0 * half - vf) / 3.0;
            let wrong =
                !corner && (va - extrapolated).abs() > limit && (half - vf).abs() <= 0.25 * limit;
            assert!(
                !wrong,
                "analytic Jacobian drifts from finite differences at row {ri} col {ci}: {va} vs {vf}"
            );
        }
    }
}

/// Storage parameters that are not physical freedoms.
///
/// A family whose entities are stored with more parameters than they have
/// freedoms describes the surplus here, so the diagnosis does not report it
/// as degrees of freedom. The default is "none" (see [`NoGauge`]).
pub(crate) trait Gauge {
    /// Number of gauge dimensions that [`Gauge::effective_columns`] removes
    /// outright across the whole system.
    fn removed_dimensions(&self, _params: &[f64], _fixed: &[bool]) -> usize {
        0
    }

    /// The effective free directions of one component, as sparse
    /// combinations of its local columns (`touched[k]` is local column
    /// `k`). `None` means the columns are used as they are.
    fn effective_columns(
        &self,
        _params: &[f64],
        _fixed: &[bool],
        _touched: &[usize],
    ) -> Option<Vec<SparseRow>> {
        None
    }

    /// Directions (unit length, in global parameter indices) that are
    /// representation freedom unless a constraint row pins them. Each one
    /// that stays unpinned is subtracted from the degrees of freedom.
    fn soft_directions(&self, _params: &[f64], _fixed: &[bool]) -> Vec<SparseRow> {
        Vec::new()
    }
}

/// Every storage parameter is a physical freedom.
pub(crate) struct NoGauge;

impl Gauge for NoGauge {}

/// Rank-revealing diagnosis of the constraints at `params`.
///
/// Per connected component, the transposed Jacobian over the free
/// parameters is factored by a column-pivoted Householder QR: the pivot
/// columns are the independent constraint rows, and each remaining
/// (dependent) row is classified by whether its residual is the combination
/// of theirs that the row itself is — redundant, partially redundant, or
/// conflicting. Dependencies can only occur inside a component, so the
/// per-component analysis is equivalent to a global one. See
/// [`crate::diagnosis`] for the vocabulary.
pub(crate) fn diagnose<E, G>(eqs: &E, params: &[f64], fixed: &[bool], gauge: &G) -> Diagnosis
where
    E: Equations + ?Sized,
    G: Gauge + ?Sized,
{
    diagnose_of(eqs, &all_indices(eqs), params, fixed, gauge, |_, _| {})
}

/// [`diagnose`] of the constraints `indices` alone, as if there were no
/// others. `look` is shown every component and its constraints.
pub(crate) fn diagnose_of<E, G>(
    eqs: &E,
    indices: &[usize],
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    mut look: impl FnMut(&Component, &[usize]),
) -> Diagnosis
where
    E: Equations + ?Sized,
    G: Gauge + ?Sized,
{
    // Soft gauge directions; how many of them stay unpinned is settled per
    // component, and one that no component touches is unpinned by definition.
    let soft = gauge.soft_directions(params, fixed);
    let mut soft_seen = vec![false; soft.len()];
    let mut soft_free = 0usize;
    let mut d = Diagnosis::default();
    for group in &components_of(eqs, indices, params) {
        let component = Component::of(eqs, group, params, fixed, gauge, false);
        let part = component.diagnose(&soft, &mut soft_seen);
        look(&component, group);
        d.rank += component.rank;
        soft_free += part.soft_unpinned;
        d.conflicting.extend(part.conflicting);
        d.redundant.extend(part.redundant);
        d.partially_redundant.extend(part.partially_redundant);
        d.dependency_groups.extend(part.dependency_groups);
    }
    soft_free += soft_seen.iter().filter(|seen| !**seen).count();
    // Free columns (the fixed mask is indexed by column) less Σ rank_c:
    // parameters claimed by no component are unconstrained and count fully
    // (e.g. an entity whose only constraint pins one endpoint).
    let free = fixed.iter().filter(|held| !**held).count();
    let removed = gauge.removed_dimensions(params, fixed);
    d.dof = free as i64 - removed as i64 - soft_free as i64 - d.rank as i64;
    d
}

/// What [`diagnose`] finds in one component.
pub(crate) struct ComponentDiagnosis {
    /// Soft gauge directions the component touches and does not pin.
    pub(crate) soft_unpinned: usize,
    pub(crate) conflicting: Vec<usize>,
    pub(crate) redundant: Vec<usize>,
    pub(crate) partially_redundant: Vec<usize>,
    pub(crate) dependency_groups: Vec<Vec<usize>>,
    /// Per dependent row, how far its residual is from agreeing with those
    /// of the independent ones (none for a component nothing can move in).
    pub(crate) misses: Vec<f64>,
}

/// The equations of one connected component, as the diagnosis takes them:
/// each a row over the effective free directions, divided by its largest
/// entry so that a distance in mm and an angle in radians contribute alike
/// to the rank, and the rank-revealing factor of those rows.
pub(crate) struct Component {
    /// The free parameters the rows list, ascending.
    touched: Vec<usize>,
    /// The Jacobian over positions in `touched`, as the equations state it.
    raw: Vec<SparseRow>,
    /// The effective free directions (hard gauge is left out of them), as
    /// combinations of positions in `touched`; `None` when they are the
    /// parameters themselves.
    effective: Option<Vec<SparseRow>>,
    /// How many of those there are.
    n: usize,
    /// The constraint of every row.
    owner: Vec<usize>,
    /// The residual of every row, divided as the row is.
    f: Vec<f64>,
    /// What the thresholds on residuals are relative to, unless a residual
    /// is larger: the unit the equations are measured in (one, or the size
    /// of a component smaller than one; see [`equation_unit`]). With one for
    /// every component, a contradiction of 0.2% on a triangle 1e-6 across
    /// read as partially redundant.
    unit: f64,
    factored: Factored,
    pub(crate) rank: usize,
}

/// The rows of a [`Component`], and which of them depend on others.
enum Factored {
    Dense(Dense),
    Sparse(Sparse),
}

struct Dense {
    rows: Vec<Vec<f64>>,
    /// What [`householder_qr_column_pivoting`] leaves of the rows that can
    /// depend on each other, taken as columns, and the row at each of its
    /// positions: the independent ones first, `independent` of them. (Rows
    /// left out, [`numerics::peel`], are independent, and nothing depends on
    /// them.)
    factor: Vec<Vec<f64>>,
    pivots: Vec<usize>,
    independent: usize,
}

/// The same of a large component ([`Elimination`]).
struct Sparse {
    rows: Vec<SparseRow>,
    n: usize,
    relations: Vec<Relation>,
    /// The smallest pivot of the independent rows.
    smallest: f64,
}

/// A row that depends on others, and the coefficients of those.
type Relation = (usize, SparseRow);

impl Dense {
    fn of(rows: Vec<Vec<f64>>, whole: bool) -> (Self, usize) {
        let n_cols = rows.first().map_or(0, Vec::len);
        let peeled = if whole {
            Vec::new()
        } else {
            numerics::peel(&rows)
        };
        let mut left = vec![true; rows.len()];
        peeled.iter().for_each(|&(r, _)| left[r] = false);
        let left: Vec<usize> = (0..rows.len()).filter(|&r| left[r]).collect();
        let mut factor: Vec<Vec<f64>> = (0..n_cols)
            .map(|c| left.iter().map(|&r| rows[r][c]).collect())
            .collect();
        let (places, independent) = householder_qr_column_pivoting(&mut factor, RANK_REL_TOL);
        let pivots = places.into_iter().map(|at| left[at]).collect();
        let dense = Self {
            rows,
            factor,
            pivots,
            independent,
        };
        (dense, peeled.len() + independent)
    }

    /// The independent rows of the factor, in its order.
    fn independent(&self) -> &[usize] {
        &self.pivots[..self.independent]
    }

    /// In the order of the equations, read off the factor.
    fn relations(&self) -> Vec<Relation> {
        let mut places: Vec<usize> = (self.independent..self.pivots.len()).collect();
        places.sort_unstable_by_key(|&at| self.pivots[at]);
        places
            .into_iter()
            .map(|at| {
                let y = numerics::pivoted_coefficients(&self.factor, self.independent, at);
                let of = self.independent().iter().copied().zip(y).collect();
                (self.pivots[at], of)
            })
            .collect()
    }
}

/// The rows of a large component over its effective free directions.
pub(crate) struct Eliminated {
    /// Each divided by its largest entry, and those.
    pub(crate) rows: Vec<SparseRow>,
    pub(crate) largest: Vec<f64>,
    /// How many directions there are.
    n: usize,
    pub(crate) by: Elimination,
}

/// The rows `raw` over `n` columns, or over the combinations `effective` of
/// those; `None` when they are not many columns, or not sparse.
pub(crate) fn eliminate(
    raw: &[SparseRow],
    n: usize,
    effective: Option<&[SparseRow]>,
) -> Option<Eliminated> {
    let directions = effective.map_or(n, <[_]>::len);
    if directions < MANY_COLUMNS {
        return None;
    }
    let mut rows = match effective {
        None => raw.to_vec(),
        Some(columns) => sparse_over_columns(raw, n, columns),
    };
    let largest = rows.iter_mut().map(elimination::equilibrate).collect();
    Some(Eliminated {
        by: Elimination::of(&rows, directions)?,
        rows,
        largest,
        n: directions,
    })
}

impl Component {
    /// With `whole`, every row is in the factor, which is what a
    /// [`RowSpace`] is made from.
    pub(crate) fn of<E, G>(
        eqs: &E,
        group: &[usize],
        params: &[f64],
        fixed: &[bool],
        gauge: &G,
        whole: bool,
    ) -> Self
    where
        E: Equations + ?Sized,
        G: Gauge + ?Sized,
    {
        let mut touched = touched_params(eqs, group, params);
        touched.retain(|&p| !fixed[p]);
        let raw = sparse_jacobian(eqs, group, params, &touched);
        let effective = gauge.effective_columns(params, fixed, &touched);
        let n = effective.as_ref().map_or(touched.len(), Vec::len);
        let mut f = eval_residuals(eqs, group, params);
        let mut divide = |r: usize, largest: f64| {
            if largest > 0.0 {
                f[r] /= largest;
            }
        };
        let eliminated = (!whole)
            .then(|| eliminate(&raw, touched.len(), effective.as_deref()))
            .flatten();
        let (factored, rank) = if let Some(eliminated) = eliminated {
            let largest = eliminated.largest.iter().enumerate();
            largest.for_each(|(r, &largest)| divide(r, largest));
            let sparse = Sparse {
                relations: eliminated.by.relations(),
                smallest: eliminated.by.smallest(),
                rows: eliminated.rows,
                n: eliminated.n,
            };
            (Factored::Sparse(sparse), eliminated.by.rank())
        } else {
            let dense = to_dense(&raw, touched.len());
            let mut rows = match &effective {
                None => dense,
                Some(columns) => over_columns(&dense, columns),
            };
            for (r, row) in rows.iter_mut().enumerate() {
                divide(r, numerics::equilibrate(row));
            }
            let (dense, rank) = Dense::of(rows, whole);
            (Factored::Dense(dense), rank)
        };
        let owner = group
            .iter()
            .flat_map(|&c| std::iter::repeat_n(c, eqs.equation_count(c)))
            .collect();
        Self {
            touched,
            raw,
            effective,
            n,
            owner,
            f,
            unit: equation_unit(eqs, group, params),
            factored,
            rank,
        }
    }

    pub(crate) fn is_sparse(&self) -> bool {
        matches!(self.factored, Factored::Sparse(_))
    }

    /// The rows that depend on others.
    fn relations(&self) -> Cow<'_, [Relation]> {
        match &self.factored {
            Factored::Dense(dense) => Cow::Owned(dense.relations()),
            Factored::Sparse(sparse) => Cow::Borrowed(&sparse.relations),
        }
    }

    /// What is left of row `row` without its part in the rows `of`; its
    /// largest entry.
    fn left_of<'r>(&self, row: usize, of: impl Iterator<Item = &'r (usize, f64)>) -> f64 {
        match &self.factored {
            Factored::Dense(Dense { rows, .. }) => {
                let mut left = rows[row].clone();
                for &(r, y) in of {
                    for (l, v) in left.iter_mut().zip(&rows[r]) {
                        *l -= y * v;
                    }
                }
                numerics::largest(&left)
            }
            Factored::Sparse(Sparse { rows, n, .. }) => {
                let mut left = vec![0.0_f64; *n];
                rows[row].iter().for_each(|&(c, v)| left[c] = v);
                for &(r, y) in of {
                    rows[r].iter().for_each(|&(c, v)| left[c] -= y * v);
                }
                numerics::largest(&left)
            }
        }
    }

    /// The size of the smallest pivot of the independent rows next to the
    /// largest row: how well they are conditioned.
    fn smallest_pivot(&self) -> f64 {
        let smallest = match &self.factored {
            Factored::Dense(dense) => (0..dense.independent)
                .map(|k| dense.factor[k][k].abs())
                .fold(f64::INFINITY, f64::min),
            Factored::Sparse(sparse) => sparse.smallest,
        };
        smallest / self.largest_row()
    }

    fn largest_row(&self) -> f64 {
        match &self.factored {
            Factored::Dense(Dense { rows, .. }) => rows
                .iter()
                .map(|row| numerics::norm(row))
                .fold(0.0, f64::max),
            Factored::Sparse(Sparse { rows, .. }) => elimination::longest(rows),
        }
    }

    /// `soft` are the soft gauge directions, of which those the component
    /// touches are flagged in `soft_seen`.
    pub(crate) fn diagnose(
        &self,
        soft: &[SparseRow],
        soft_seen: &mut [bool],
    ) -> ComponentDiagnosis {
        let mut part = ComponentDiagnosis {
            soft_unpinned: unpinned_gauge_dims(&self.raw, &self.touched, soft, soft_seen),
            conflicting: Vec::new(),
            redundant: Vec::new(),
            partially_redundant: Vec::new(),
            dependency_groups: Vec::new(),
            misses: Vec::new(),
        };
        let scale = self.f.iter().fold(self.unit, |m, v| m.max(v.abs()));
        if self.n == 0 {
            // Nothing here can move: any unsatisfied residual is a genuine
            // conflict.
            let unmet = (self.f.iter().zip(&self.owner))
                .filter(|(fi, _)| fi.abs() > CONSIST_TOL * scale)
                .map(|(_, &c)| c);
            part.conflicting.extend(unmet);
            return part;
        }
        if self.rank == 0 {
            return part;
        }
        for (dep, of) in self.relations().iter() {
            let dep = *dep;
            // The dependency group: the coefficient support is the whole
            // mutually-dependent row group, invariant to pivot tie-breaking.
            // Self-verification: the reported group must be a REAL relation —
            // take the support out of the dependent row and reject the group
            // when what is left is not at roundoff (an ill-conditioned basis
            // must never surface a fake group).
            let max_c = of.iter().fold(1.0_f64, |m, (_, y)| m.max(y.abs()));
            let support = || of.iter().filter(|(_, y)| y.abs() > 1.0e-6 * max_c);
            // (The largest entry of a row is one.)
            if le(self.left_of(dep, support()), 1.0e-9) {
                let mut group: Vec<usize> = support()
                    .map(|&(row, _)| self.owner[row])
                    .chain(std::iter::once(self.owner[dep]))
                    .collect();
                group.sort_unstable();
                group.dedup();
                if group.len() > 1 && !part.dependency_groups.contains(&group) {
                    part.dependency_groups.push(group);
                }
            }

            // Whether it agrees: where the independent rows are met, a
            // dependent one is met too exactly when its residual is the same
            // combination of theirs. How far it is from that, to first order
            // in the geometry:
            let drive: f64 = of.iter().map(|&(row, y)| y * self.f[row]).sum();
            let miss = (self.f[dep] - drive).abs();
            let list = if miss <= CONSIST_TOL * scale {
                &mut part.redundant
            } else if miss <= PARTIAL_TOL * scale {
                &mut part.partially_redundant
            } else {
                &mut part.conflicting
            };
            if !list.contains(&self.owner[dep]) {
                list.push(self.owner[dep]);
            }
            part.misses.push(miss);
        }
        part
    }

    /// Which of its constraints, `group`, could go without the rank falling;
    /// `None` when no row depends on others, and so none could.
    pub(crate) fn spare(&self, group: &[usize]) -> Option<Spare> {
        let relations = self.relations();
        if relations.is_empty() {
            return None;
        }
        let error = (relations.iter())
            .map(|(dep, of)| self.left_of(*dep, of.iter()))
            .fold(0.0_f64, f64::max);
        // The error of a coefficient is that of its combination over the
        // smallest pivot of the rows combined.
        let known = self.rank == 0 || le(error, 0.1 * NOT_SPANNED * self.smallest_pivot());
        let mut zero: Vec<SparseRow> = vec![Vec::new(); self.owner.len()];
        let mut size = 1.0;
        match &self.factored {
            _ if !known => {}
            Factored::Dense(_) => {
                let combination = |(dep, of): &Relation| {
                    let mut combination = vec![0.0_f64; self.owner.len()];
                    combination[*dep] = 1.0;
                    of.iter().for_each(|&(row, y)| combination[row] = -y);
                    combination
                };
                let basis = numerics::orthonormal(relations.iter().map(combination).collect());
                for (k, basis) in basis.iter().enumerate() {
                    let entries = zero.iter_mut().zip(basis).filter(|(_, v)| **v != 0.0);
                    entries.for_each(|(row, &v)| row.push((k, v)));
                }
            }
            Factored::Sparse(_) => {
                for (k, (dep, of)) in relations.iter().enumerate() {
                    zero[*dep].push((k, 1.0));
                    of.iter().for_each(|&(row, y)| zero[row].push((k, -y)));
                }
                // No combination of them is longer than this, over the length
                // of its coefficients.
                let sum = |row: &SparseRow| row.iter().map(|(_, v)| v.abs()).sum::<f64>();
                let rows = zero.iter().map(sum).fold(0.0, f64::max);
                let combinations = (relations.iter()).map(|(_, of)| 1.0 + sum(of));
                size = (rows * combinations.fold(0.0, f64::max)).sqrt();
            }
        }
        Some(Spare {
            group: group.to_vec(),
            rank: self.rank,
            owner: self.owner.clone(),
            zero: known.then_some(zero),
            size,
        })
    }

    /// What it takes to test one more constraint against the component, every
    /// row of which is in the factor, without factoring it again; `None` when it has no row space (nothing
    /// in it can move, or no equation asks for a motion).
    pub(crate) fn into_row_space(self) -> Option<RowSpace> {
        if self.rank == 0 {
            return None;
        }
        let Factored::Dense(dense) = &self.factored else {
            unreachable!("every row is in the factor");
        };
        // The shortest step that takes the independent rows to zero.
        let independent = dense.independent();
        let f: Vec<f64> = independent.iter().map(|&row| self.f[row]).collect();
        debug_assert_eq!(independent.len(), self.rank, "rows are left out");
        let weights = numerics::pivoted_weights(&dense.factor, self.rank, &f);
        let mut z = vec![0.0_f64; self.n];
        for (&row, w) in independent.iter().zip(weights) {
            for (z, v) in z.iter_mut().zip(&dense.rows[row]) {
                *z += w * v;
            }
        }
        let independent = independent.iter().map(|&row| dense.rows[row].clone());
        Some(RowSpace {
            q: numerics::orthonormal(independent.collect()),
            largest_row: self.largest_row(),
            smallest_pivot: self.smallest_pivot(),
            z,
            f_max: numerics::largest(&self.f),
            columns: to_parameters(self.effective, &self.touched),
            touched: self.touched,
            raw: self.raw,
        })
    }
}

/// The row space of a [`Component`].
pub(crate) struct RowSpace {
    /// The free parameters the rows list, ascending, and the Jacobian over
    /// them as the equations state it.
    pub(crate) touched: Vec<usize>,
    pub(crate) raw: Vec<SparseRow>,
    /// The effective free directions, as combinations of parameters.
    pub(crate) columns: Vec<SparseRow>,
    /// An orthonormal basis of the span of the rows, over `columns`.
    pub(crate) q: Vec<Vec<f64>>,
    /// The norm of the largest row (the factor's yardstick).
    pub(crate) largest_row: f64,
    /// See [`Component::smallest_pivot`].
    pub(crate) smallest_pivot: f64,
    /// The shortest step that takes the independent rows to zero.
    pub(crate) z: Vec<f64>,
    /// The largest residual, in the units of the rows.
    pub(crate) f_max: f64,
}

/// Which constraints of a component could go without lowering its rank,
/// read off the relations between its rows.
///
/// A combination of the rows that is zero is one the rows could spare: with
/// the rows of a constraint taken out, the rank stays what it was exactly
/// when every one of them can be written in the others — when the zero
/// combinations, looked at on those rows alone, still span all of them. So
/// one factorisation answers for every constraint of the component, where
/// taking each out in turn and factoring the rest costs as many as there
/// are constraints in question.
pub(crate) struct Spare {
    /// The constraints of the component, and its rank.
    pub(crate) group: Vec<usize>,
    pub(crate) rank: usize,
    /// The constraint of every row.
    owner: Vec<usize>,
    /// Per row, its part in each of a basis of the zero combinations; `None`
    /// when they are not known well enough to read anything off them.
    zero: Option<Vec<SparseRow>>,
    /// What multiplying by that basis stretches at most; nothing shrinks by it.
    /// (One when it is orthonormal.)
    size: f64,
}

/// A constraint whose rows orthonormal zero combinations span with no pivot
/// below this can go ([`Spare::can_go`]) …
const SPANNED: f64 = 1.0e-5;
/// … and one with a pivot below this cannot; in between, the rank of what
/// would be left has to be looked at.
const NOT_SPANNED: f64 = 1.0e-8;

impl Spare {
    /// Whether constraint `c` can go without the rank falling; `None` when
    /// it is too close to call.
    pub(crate) fn can_go(&self, c: usize) -> Option<bool> {
        let zero = self.zero.as_ref()?;
        let mine = || (0..self.owner.len()).filter(|&r| self.owner[r] == c);
        // Over the combinations that have any of them.
        let mut at: Vec<usize> = mine().flat_map(|r| &zero[r]).map(|&(k, _)| k).collect();
        at.sort_unstable();
        at.dedup();
        let mut rows: Vec<Vec<f64>> = mine().map(|r| to_dense_row(&zero[r], &at)).collect();
        // Gram–Schmidt on the rows, the longest left first; the last pivot
        // is the one that decides.
        let mut pivot = 1.0_f64;
        while !rows.is_empty() {
            let at = (0..rows.len())
                .max_by(|&a, &b| numerics::norm(&rows[a]).total_cmp(&numerics::norm(&rows[b])))
                .expect("rows left");
            let mut row = rows.swap_remove(at);
            pivot = numerics::norm(&row);
            if pivot < NOT_SPANNED {
                return Some(false);
            }
            row.iter_mut().for_each(|v| *v /= pivot);
            rows.iter_mut()
                .for_each(|other| numerics::take_out(other, &row));
        }
        (pivot > SPANNED * self.size).then_some(true)
    }
}

/// The Jacobian of the constraints `group` over the parameters `columns`
/// (ascending), dense; entries of other parameters are dropped.
pub(crate) fn dense_jacobian<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    columns: &[usize],
) -> Vec<Vec<f64>> {
    let mut out = Vec::with_capacity(equation_total(eqs, group));
    let mut scratch: Vec<SparseRow> = Vec::new();
    for &i in group {
        for entries in jacobian_rows(eqs, i, params, &mut scratch) {
            let mut row = vec![0.0_f64; columns.len()];
            for (param, v) in entries {
                if let Ok(col) = columns.binary_search(param) {
                    row[col] += v;
                }
            }
            out.push(row);
        }
    }
    out
}

/// The Jacobian of the constraints `group` by positions in `columns`
/// (parameters, ascending); entries of other parameters are dropped.
pub(crate) fn sparse_jacobian<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    columns: &[usize],
) -> Vec<SparseRow> {
    let mut out = Vec::with_capacity(equation_total(eqs, group));
    let mut scratch: Vec<SparseRow> = Vec::new();
    for &i in group {
        for entries in jacobian_rows(eqs, i, params, &mut scratch) {
            let at = |&(p, v): &(usize, f64)| Some((columns.binary_search(&p).ok()?, v));
            out.push(gathered(entries.iter().filter_map(at).collect()));
        }
    }
    out
}

/// `entries` by columns, each once.
fn gathered(mut entries: SparseRow) -> SparseRow {
    entries.sort_by_key(|&(c, _)| c);
    entries.dedup_by(|next, kept| {
        let same = next.0 == kept.0;
        if same {
            kept.1 += next.1;
        }
        same
    });
    entries
}

/// `row` at the positions `at` (ascending).
fn to_dense_row(row: &SparseRow, at: &[usize]) -> Vec<f64> {
    let mut out = vec![0.0_f64; at.len()];
    for (c, v) in row {
        out[at.binary_search(c).expect("an entry at one of them")] = *v;
    }
    out
}

/// `rows` over `n` columns, dense.
fn to_dense(rows: &[SparseRow], n: usize) -> Vec<Vec<f64>> {
    let dense = |row: &SparseRow| {
        let mut out = vec![0.0_f64; n];
        row.iter().for_each(|&(c, v)| out[c] = v);
        out
    };
    rows.iter().map(dense).collect()
}

/// [`over_columns`] of sparse rows over `n` columns.
fn sparse_over_columns(raw: &[SparseRow], n: usize, columns: &[SparseRow]) -> Vec<SparseRow> {
    // Per column of `raw`, the combinations that have it.
    let mut of: Vec<SparseRow> = vec![Vec::new(); n];
    for (k, column) in columns.iter().enumerate() {
        column.iter().for_each(|&(c, w)| of[c].push((k, w)));
    }
    let along = |row: &SparseRow| {
        let entries = (row.iter()).flat_map(|&(c, v)| of[c].iter().map(move |&(k, w)| (k, v * w)));
        gathered(entries.collect())
    };
    raw.iter().map(along).collect()
}

/// The rows `raw` over `columns`, each a combination of the columns of `raw`.
fn over_columns(raw: &[Vec<f64>], columns: &[SparseRow]) -> Vec<Vec<f64>> {
    let along = |row: &[f64], column: &SparseRow| column.iter().map(|&(c, w)| row[c] * w).sum();
    raw.iter()
        .map(|row| columns.iter().map(|column| along(row, column)).collect())
        .collect()
}

/// Effective directions given as combinations of positions in `touched`
/// (`None` for the parameters themselves) as combinations of parameters.
pub(crate) fn to_parameters(
    effective: Option<Vec<SparseRow>>,
    touched: &[usize],
) -> Vec<SparseRow> {
    match effective {
        None => touched.iter().map(|&p| vec![(p, 1.0)]).collect(),
        Some(mut columns) => {
            for (at, _) in columns.iter_mut().flatten() {
                *at = touched[*at];
            }
            columns
        }
    }
}

/// The effective free directions of the constraints `group` over their free
/// parameters `touched`, as combinations of parameters, and the Jacobian
/// over those directions.
pub(crate) fn effective_jacobian<E, G>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    touched: &[usize],
) -> (Vec<SparseRow>, Vec<Vec<f64>>)
where
    E: Equations + ?Sized,
    G: Gauge + ?Sized,
{
    let raw = dense_jacobian(eqs, group, params, touched);
    let effective = gauge.effective_columns(params, fixed, touched);
    let rows = match &effective {
        None => raw,
        Some(columns) => over_columns(&raw, columns),
    };
    (to_parameters(effective, touched), rows)
}

/// [`effective_jacobian`] of a large component, eliminated; `None` as
/// [`eliminate`].
pub(crate) fn eliminated_jacobian<E, G>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    touched: &[usize],
) -> Option<(Vec<SparseRow>, Eliminated)>
where
    E: Equations + ?Sized,
    G: Gauge + ?Sized,
{
    if touched.len() < MANY_COLUMNS {
        return None;
    }
    let effective = gauge.effective_columns(params, fixed, touched);
    let raw = sparse_jacobian(eqs, group, params, touched);
    let eliminated = eliminate(&raw, touched.len(), effective.as_deref())?;
    Some((to_parameters(effective, touched), eliminated))
}

/// What the constraints of a component leave free ([`motions`]).
pub(crate) struct Motions {
    /// The effective free directions, as combinations of parameters.
    pub(crate) columns: Vec<SparseRow>,
    /// The Jacobian over those; of a large component each row is divided by its
    /// largest entry.
    pub(crate) rows: Vec<SparseRow>,
    /// The motions along them that no row resists: a basis.
    pub(crate) basis: Vec<SparseRow>,
}

/// The motions that the constraints `group` leave their free parameters
/// `touched`.
pub(crate) fn motions<E, G>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    touched: &[usize],
) -> Motions
where
    E: Equations + ?Sized,
    G: Gauge + ?Sized,
{
    if let Some((columns, eliminated)) =
        eliminated_jacobian(eqs, group, params, fixed, gauge, touched)
    {
        return Motions {
            columns,
            basis: eliminated.by.motions(),
            rows: eliminated.rows,
        };
    }
    let (columns, j) = effective_jacobian(eqs, group, params, fixed, gauge, touched);
    let sparse = |row: &Vec<f64>| {
        let entries = row.iter().copied().enumerate();
        entries.filter(|(_, v)| *v != 0.0).collect()
    };
    Motions {
        columns,
        rows: j.iter().map(sparse).collect(),
        basis: (numerics::null_space_basis(&j, RANK_REL_TOL).iter())
            .map(sparse)
            .collect(),
    }
}

/// Number of soft gauge directions that this component touches and that no
/// row of its Jacobian pins — freedom of the representation, not of the
/// geometry.
///
/// `raw` is the component Jacobian over its free parameters `touched`
/// (ascending). `seen` is flagged for every direction the component touches,
/// so the caller can count the directions no component touches at all. The
/// count is `k − rank(J·G)` for the `k` touched directions `G`: the dimension
/// of their span inside the null space.
pub(crate) fn unpinned_gauge_dims(
    raw: &[SparseRow],
    touched: &[usize],
    gauges: &[SparseRow],
    seen: &mut [bool],
) -> usize {
    let mut local: Vec<SparseRow> = Vec::new();
    for (gauge, flag) in gauges.iter().zip(seen.iter_mut()) {
        let cols: SparseRow = gauge
            .iter()
            .filter_map(|&(p, coeff)| Some((touched.binary_search(&p).ok()?, coeff)))
            .collect();
        if !cols.is_empty() {
            *flag = true;
            local.push(cols);
        }
    }
    if local.is_empty() {
        return 0;
    }

    // M = J·G, rows scaled to a unit largest Jacobian entry like the rank
    // analysis. Against such a row a unit gauge direction is O(1) when the
    // row pins it and roundoff when it does not.
    let mut m = vec![vec![0.0_f64; local.len()]; raw.len()];
    for (m_row, j_row) in m.iter_mut().zip(raw) {
        let scale = j_row.iter().fold(0.0_f64, |m, (_, v)| m.max(v.abs()));
        if !gt(scale, 0.0) {
            continue;
        }
        for (entry, cols) in m_row.iter_mut().zip(&local) {
            let at = |c: usize| j_row.binary_search_by_key(&c, |&(c, _)| c).ok();
            let along = cols.iter().filter_map(|&(c, w)| Some(j_row[at(c)?].1 * w));
            let v = along.sum::<f64>() / scale;
            if v.abs() > RANK_REL_TOL {
                *entry = v;
            }
        }
    }
    let (_, rank) = householder_qr_column_pivoting(&mut m, RANK_REL_TOL);
    local.len() - rank
}

// ── Drag: the motions the constraints leave free ─────────────────────────

/// The Tikhonov term of a drag's projector, relative to the largest
/// squared column norm of the equilibrated Jacobian (about `σ_max²`).
///
/// The projector onto the motions the constraints leave free is
/// `P = I − J⁺J`, and `λ(JᵀJ + λI)⁻¹` is that projector softened: along a
/// motion of singular value `σ` its eigenvalue is `λ/(σ² + λ)` — one along
/// a free motion, `λ/σ²` along a constrained one. Written that way the
/// regularised normal equations, factored once, give every column of the
/// projector a pull needs by back-substitution, instead of a decomposition
/// of the whole Jacobian for a null-space basis; and they are as sparse as
/// the constraints, so the factorisation is a sparse Cholesky (see
/// [`crate::cholesky`]) whose cost follows the entries rather than the cube
/// of the columns.
///
/// `λ` sets the sharpness and the conditioning together: the factored
/// matrix has a condition number of about `σ_max²/λ`, so this value spends
/// about half the digits of a double and damps every motion the geometry
/// determines to better than `1e-4` of the scale of the drawing.
const DRAG_LAMBDA: f64 = 1.0e-8;

/// What a drag's cursors can move at one configuration.
///
/// For each pulled parameter its row of `A = R P`, where `P` is the projector
/// onto the motions the constraints leave free (see [`DRAG_LAMBDA`]): row `i`
/// times a motion is how far that motion, as the constraints allow it, moves
/// parameter `i`. One the constraints hold has a row of the size of `λ`.
///
/// Motions are in the scaled coordinates `u = W Δp` of the drag weights,
/// over the free parameters of the component: column `k` is parameter
/// `free[k]`, and a scaled step `u` moves it by `scales[k] · u[k]`.
#[derive(Debug, Clone)]
pub(crate) struct HandleMap {
    /// One row of `A` per pulled parameter, over the columns.
    pub(crate) rows: Vec<Vec<f64>>,
    /// How far one scaled unit of each moves it: the norm its row would have
    /// if nothing held it.
    pub(crate) norms: Vec<f64>,
    /// The free parameters, in column order.
    pub(crate) free: Vec<usize>,
    /// What one scaled unit of each column is in its parameter: the
    /// inverse of its weight.
    pub(crate) scales: Vec<f64>,
}

/// The column scale of a parameter of drag weight `w`: its inverse, or one
/// for a weight that is not a positive, finite number.
pub(crate) fn drag_scale(w: f64) -> f64 {
    if w.is_finite() && w > 0.0 {
        1.0 / w
    } else {
        1.0
    }
}

/// The [`HandleMap`] of the parameters `pulled` over the free parameters of
/// the component `group` at `params`.
///
/// "Moves as little as possible" is measured with `weight_of`: in the
/// scaled coordinates the columns of the Jacobian are divided by the
/// weights, so a motion of unit length there costs `Σ wᵢ² Δpᵢ²` — twice
/// the weight moves a quarter as far for the same gain, and a very heavy
/// parameter hardly moves at all.
///
/// `symbolic` is the analysis of the factorisation (see
/// [`crate::cholesky`]) a caller keeps from one map to the next: used when
/// it is the analysis of this Jacobian's pattern, made afresh and left
/// there when it is not.
///
/// `None` when nothing may move, or when the factorisation refuses (a pivot
/// that is not a positive, finite number: a NaN in the Jacobian).
pub(crate) fn handle_map<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    fixed: &[bool],
    pulled: &[usize],
    weight_of: &dyn Fn(usize) -> f64,
    symbolic: &mut Option<Symbolic>,
) -> Option<HandleMap> {
    if pulled.is_empty() {
        return None;
    }
    let mut scratch: Vec<SparseRow> = Vec::new();
    let listing = Listing::new(eqs, group, params, &mut scratch);
    let (assembly, mut j) = Assembly::lay_out(listing, fixed, Shape::default());
    let (n, n_rows) = (assembly.free.len(), j.n_rows());
    if n == 0 || n_rows == 0 {
        return None;
    }
    assembly.assemble(eqs, group, params, &mut j, &mut scratch);

    // The scaled coordinates: column `k` of the Jacobian is divided by the
    // weight of its parameter.
    let scales: Vec<f64> = assembly
        .free
        .iter()
        .map(|&p| drag_scale(weight_of(p)))
        .collect();
    if scales.iter().any(|&s| s != 1.0) {
        numerics::scale_columns(&mut j, &scales);
    }

    // Every equation scaled to a largest entry of one, so that λ is
    // relative to the geometry rather than to the units of the equations.
    for r in 0..n_rows {
        numerics::equilibrate(j.row_values_mut(r));
    }

    // The diagonal of JᵀJ.
    let mut diagonal = vec![0.0_f64; n];
    for r in 0..n_rows {
        for (&c, v) in j.row_cols(r).iter().zip(j.row_values(r)) {
            diagonal[c] += v * v;
        }
    }
    let largest = numerics::largest(&diagonal);
    if largest <= 0.0 {
        return None;
    }
    let lambda = DRAG_LAMBDA * largest;
    if !symbolic.as_ref().is_some_and(|s| s.fits(&j)) {
        *symbolic = Some(Symbolic::of(&j));
    }
    let factors = Cholesky::factor(symbolic.as_ref()?, &j, lambda)?;

    // The column of the projector of each pulled parameter, times what one
    // scaled unit is in it (`Δpᵢ = uᵢ / wᵢ`): its row of `A = R P`.
    let mut rows: Vec<Vec<f64>> = Vec::with_capacity(pulled.len());
    let mut norms: Vec<f64> = Vec::with_capacity(pulled.len());
    for p in pulled {
        let mut row = vec![0.0_f64; n];
        let mut norm = 0.0;
        if let Ok(k) = assembly.free.binary_search(p) {
            row[k] = lambda;
            row = factors.solve(&row);
            row.iter_mut().for_each(|v| *v *= scales[k]);
            norm = scales[k];
        }
        rows.push(row);
        norms.push(norm);
    }
    Some(HandleMap {
        rows,
        norms,
        free: assembly.free,
        scales,
    })
}

#[cfg(all(test, feature = "rayon"))]
pub(crate) mod parallel_tests {
    use super::*;
    use crate::constraint::Constraint;
    use crate::entity::PointRef;
    use crate::solver::SketchEquations;
    use crate::Sketch;

    fn bits(v: &[f64]) -> Vec<u64> {
        v.iter().map(|x| x.to_bits()).collect()
    }

    /// Solve `groups` in turn and in parallel, one run per component (the
    /// most threads the parallel path can use), from the same start; both
    /// must leave the same parameters, bit for bit, and report the same.
    pub(crate) fn assert_paths_agree<E: Equations + ?Sized>(
        eqs: &E,
        start: &[f64],
        fixed: &[bool],
        groups: &[&[usize]],
    ) {
        let options = CoreOptions::from(&crate::SolveOptions::default());
        let mut in_turn = start.to_vec();
        let a = solve_in_turn(eqs, &mut in_turn, fixed, None, groups, &options);
        let runs: Vec<&[&[usize]]> = groups.chunks(1).collect();
        let mut parallel = start.to_vec();
        let b = solve_in_parallel(eqs, &mut parallel, fixed, None, &runs, &options);
        assert_ne!(bits(&in_turn), bits(start), "the start must need solving");
        assert_eq!(bits(&in_turn), bits(&parallel));
        assert_eq!(a.len(), b.len());
        for (a, b) in a.iter().zip(&b) {
            assert_eq!(a.result.status, b.result.status);
            assert_eq!(a.result.iterations, b.result.iterations);
            assert_eq!(a.result.residual.to_bits(), b.result.residual.to_bits());
            assert_eq!(a.touched, b.touched);
        }
    }

    /// `count` independent anchored segments of six equations each, knocked
    /// off their solution.
    fn segments(count: usize) -> Sketch {
        let mut sk = Sketch::new();
        for i in 0..count {
            let (x, y) = ((i % 4) as f64 * 10.0, (i / 4) as f64 * 10.0);
            let origin = sk.add_point(x, y);
            let side = sk.add_line(x, y, x + 3.0, y);
            sk.add_constraint(Constraint::fix_point(origin, x, y));
            sk.add_constraint(Constraint::coincident(
                PointRef::LineStart(side),
                PointRef::Point(origin),
            ));
            sk.add_constraint(Constraint::Horizontal(side));
            sk.add_constraint(Constraint::LineLength {
                line: side,
                length: 3.0 + i as f64,
            });
        }
        sk.drift_free_params(0.1, 3);
        sk
    }

    #[test]
    fn parallel_components_solve_bitwise_as_in_turn_2d() {
        let sk = segments(12);
        let eqs = SketchEquations::new(&sk.entities, &sk.constraints);
        let components = components(&eqs, &sk.params);
        assert_eq!(components.len(), 12);
        let groups: Vec<&[usize]> = components.iter().map(Vec::as_slice).collect();
        assert_paths_agree(&eqs, &sk.params, &sk.fixed, &groups);
    }

    /// One task per `PARALLEL_RUN_EQUATIONS` equations and at most one per
    /// thread, the components kept in order and shared out evenly; a
    /// system too small for two tasks stays in one run.
    #[test]
    fn parallel_runs_share_the_equations_out_evenly() {
        let threads = rayon::current_num_threads();
        for count in [1, 15, 16, 31, 32, 33, 50, 97, 400] {
            let sk = segments(count);
            let eqs = SketchEquations::new(&sk.entities, &sk.constraints);
            let components = components(&eqs, &sk.params);
            let groups: Vec<&[usize]> = components.iter().map(Vec::as_slice).collect();
            let runs = parallel_runs(&eqs, &groups);

            let total = 6 * count;
            let tasks = (total / PARALLEL_RUN_EQUATIONS).min(threads).max(1);
            assert_eq!(runs.len(), tasks, "{count} components");
            let rejoined: Vec<&[usize]> = runs.iter().flat_map(|run| run.iter().copied()).collect();
            assert_eq!(rejoined, groups, "{count} components");
            for run in &runs {
                let held: usize = run.iter().map(|group| equation_total(&eqs, group)).sum();
                assert!(
                    held.abs_diff(total / tasks) <= 6,
                    "{count} components: a run of {held} equations for a share of {}",
                    total / tasks
                );
            }
        }
    }
}

#[cfg(test)]
mod row_tests {
    use super::*;
    use crate::constraint::Constraint;
    use crate::Sketch;

    /// Every equation gets the size of its own numbers, whatever number of
    /// equations the constraints before it have.
    #[test]
    fn each_equation_has_the_size_of_its_own_numbers() {
        let mut sk = Sketch::new();
        let p = sk.add_point(3.0, -400.0);
        let line = sk.add_line(1.0, 50.0, 7.0, 50.0);
        sk.add_constraint(Constraint::fix_point(p, 3.0, -400.0));
        sk.add_constraint(Constraint::Horizontal(line));
        sk.add_constraint(Constraint::Coincident(p.into(), sk.line_start(line)));
        let eqs = crate::solver::SketchEquations::new(&sk.entities, &sk.constraints);
        let mut size = vec![f64::NAN; 5];
        row_magnitudes(&eqs, &[0, 1, 2], &sk.params, &mut size);
        assert_eq!(size, [3.0, 400.0, 100.0, 4.0, 450.0]);
        row_magnitudes(&eqs, &[2, 0], &sk.params, &mut size[..4]);
        assert_eq!(size[..4], [4.0, 450.0, 3.0, 400.0]);
    }
}

#[cfg(test)]
mod small_block_tests {
    use super::{solve_dense, SMALL_BLOCK};

    #[test]
    fn a_small_system_is_solved_with_pivoting() {
        // a·h = −f with a zero leading entry (needs a row exchange).
        let mut a = [[0.0, 2.0, 1.0], [1.0, 1.0, 0.0], [3.0, 0.0, 1.0]];
        let h = [1.0, -2.0, 0.5];
        let mut f = [0.0_f64; SMALL_BLOCK];
        for (fi, row) in f.iter_mut().zip(&a) {
            *fi = -(row[0] * h[0] + row[1] * h[1] + row[2] * h[2]);
        }
        let got = solve_dense(&mut a, &f, 3).expect("regular");
        for (g, e) in got.iter().zip(h) {
            assert!((g - e).abs() < 1e-14, "{got:?}");
        }
    }

    #[test]
    fn a_singular_or_empty_system_has_no_step() {
        let mut a = [[1.0, 2.0, 0.0], [2.0, 4.0, 0.0], [0.0, 0.0, 0.0]];
        assert!(solve_dense(&mut a, &[1.0, 1.0, 0.0], 2).is_none());
        let mut zero = [[0.0; SMALL_BLOCK]; SMALL_BLOCK];
        assert!(solve_dense(&mut zero, &[1.0, 0.0, 0.0], 1).is_none());
    }
}
