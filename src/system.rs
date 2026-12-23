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

use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

use crate::alias::{Aliases, ClassSpace, Classes};
use crate::cholesky::{Cholesky, Symbolic};
use crate::diagnosis::{Diagnosis, CONSIST_TOL, PARTIAL_TOL, RANK_REL_TOL};
use crate::elimination::{self, Elimination};
use crate::numerics::{
    self, le, AdditiveSpace, CoreOptions, SolveResult, SolveStatus, SparseJacobian, StepSpace,
};
use crate::structure;
use glam::DVec2;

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

    /// The solutions of a block of two equations, those of the constraints
    /// `sub` that `keep` marks, in two unknowns, each the parameters in
    /// `members` it moves: of a 2D sketch where they are the coordinates of
    /// one point and each equation puts it on a line or a circle the rest
    /// holds (C-10), the points both put it on, every one meeting the two
    /// equations, each as values of two stored parameters of the point, the
    /// first of the first unknown, which are returned with them. `None` where
    /// it is not that, as it is not by default.
    fn closed_form(
        &self,
        _sub: &[usize],
        _keep: &[bool],
        _members: [&[usize]; 2],
        _params: &[f64],
    ) -> Option<(Vec<[f64; 2]>, [usize; 2])> {
        None
    }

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

    /// Whether parameter `param` says where on a curve a point is: a number
    /// of no unit (an angle, a fraction of a line), where the other
    /// parameters are lengths; for the end of an arc, with how far the end
    /// moves along the arc, where `params` is, as it changes by one. A solve
    /// weighs it so (see [`along_curves`]). `None` for any other
    /// parameter, and for all by default.
    fn along_curve(&self, _param: usize, _params: &[f64]) -> Option<Along> {
        None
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

    /// The unit each equation of the constraints `group` is measured in, in
    /// order, for a family whose equations are of several kinds (lengths, and
    /// pure numbers such as angles): the Newton solve holds equation `i` to
    /// the tolerance in units of the `i`-th, so that what is small in one
    /// kind is not lost beside the other. `None` (the default) when every one
    /// is in the unit of [`equation_unit`].
    fn row_units(&self, _group: &[usize], _params: &[f64]) -> Option<Vec<f64>> {
        None
    }

    /// The size of what a drag of the constraints `group` goes by: how far ahead
    /// it looks, and how near to the cursor is there.
    fn drag_scale(&self, group: &[usize], params: &[f64]) -> f64 {
        let size = self.length_scale(group, params, f64::INFINITY);
        size.unwrap_or(1.0).max(1.0)
    }

    /// Whether a drag is to see to it that its steps stay on their branch by the
    /// constraints themselves (see [`crate::follow`]).
    fn is_followed(&self) -> bool {
        false
    }

    /// How far it is from one configuration to another, in the units of a step.
    fn apart(&self, a: &[f64], b: &[f64]) -> f64 {
        let off: Vec<f64> = a.iter().zip(b).map(|(a, b)| a - b).collect();
        numerics::norm(&off)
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
pub(crate) fn jacobian_rows<'s, E: Equations + ?Sized>(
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

/// Per column, the ordinal of the group of `components` whose rows list it;
/// `usize::MAX` for one that none does.
pub(crate) fn column_components<E: Equations + ?Sized>(
    eqs: &E,
    components: &[Vec<usize>],
    params: &[f64],
) -> Vec<usize> {
    let mut component_of = vec![usize::MAX; eqs.column_count(params)];
    for (k, group) in components.iter().enumerate() {
        for p in touched_params(eqs, group, params) {
            component_of[p] = k;
        }
    }
    component_of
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

/// The components a solve goes over: as a caller gives them, each laid out
/// for that solve alone, or those of [`Plans`], laid out once and kept there.
#[derive(Clone, Copy)]
pub(crate) enum Parts<'a> {
    Given(&'a [Vec<usize>]),
    Planned(&'a Plans),
}

impl<'a> Parts<'a> {
    /// The components, in order.
    pub(crate) fn components(self) -> &'a [Vec<usize>] {
        match self {
            Parts::Given(components) => components,
            Parts::Planned(plans) => plans.components(),
        }
    }

    fn plans(self) -> Option<&'a Plans> {
        match self {
            Parts::Given(_) => None,
            Parts::Planned(plans) => Some(plans),
        }
    }
}

/// Solve the selected connected components (`only` holds ordinals into
/// `parts`; `None` selects all), one Newton solve each. Unselected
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
    parts: Parts<'_>,
    only: Option<&[usize]>,
    options: &CoreOptions,
    after_solve: F,
) -> SolveResult
where
    E: Equations + ?Sized,
    F: FnOnce(&mut [f64], &[usize]),
{
    solve_parts(eqs, params, fixed, parts, only, options, after_solve)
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
    let parts = Parts::Planned(plans);
    solve_parts(eqs, params, fixed, parts, only, options, |_, _| {})
}

fn solve_parts<E, F>(
    eqs: &E,
    params: &mut [f64],
    fixed: &[bool],
    parts: Parts<'_>,
    only: Option<&[usize]>,
    options: &CoreOptions,
    after_solve: F,
) -> SolveResult
where
    E: Equations + ?Sized,
    F: FnOnce(&mut [f64], &[usize]),
{
    let (components, plans) = (parts.components(), parts.plans());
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
    /// The analysis of the pattern of `whole` (see [`numerics::Analysis`]).
    whole_analysis: numerics::Analysis,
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
    analysis: numerics::Analysis,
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
                    analysis: numerics::Analysis::new(),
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
                whole_analysis: numerics::Analysis::new(),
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
        // (An ordinal past the last component selects nothing.)
        let groups = ordinals
            .iter()
            .filter_map(|&ordinal| self.components.get(ordinal));
        groups.flatten().copied().collect()
    }

    /// The slot of the plan of the component `group` belongs to.
    fn slot(&self, group: &[usize]) -> Option<&OnceLock<Plan>> {
        let ordinal = *self.component_of.get(*group.first()?)?;
        self.plans.get(ordinal)
    }
}

/// The components of a model and what each one's solve needs that depends
/// on the structure alone ([`Plans`]), kept from one solve to the next while
/// the structure holds: while the key its owner makes of it is the same (its
/// topology revision, and a [`Digest`] of what a host may change without the
/// revision seeing it). A clone shares them.
#[derive(Clone, Default)]
pub(crate) struct PlanCache {
    key: Option<(u64, u64)>,
    plans: Option<Arc<Plans>>,
}

impl std::fmt::Debug for PlanCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PlanCache")
            .field("key", &self.key)
            .field("kept", &self.plans.is_some())
            .finish()
    }
}

impl PlanCache {
    /// The plans for `key`, made by `make` unless they are kept for it.
    pub(crate) fn get(&mut self, key: (u64, u64), make: impl FnOnce() -> Plans) -> Arc<Plans> {
        if self.key != Some(key) || self.plans.is_none() {
            self.plans = Some(Arc::new(make()));
            self.key = Some(key);
        }
        Arc::clone(self.plans.as_ref().expect("just made"))
    }
}

/// A [`PlanCache`] behind a lock, for a model that is solved through a
/// shared reference (an assembly). A clone starts with what the original
/// kept, and two are equal whatever they kept: it is not part of what the
/// model is.
#[derive(Default)]
pub(crate) struct SharedPlanCache(std::sync::Mutex<PlanCache>);

impl SharedPlanCache {
    /// [`PlanCache::get`].
    pub(crate) fn get(&self, key: (u64, u64), make: impl FnOnce() -> Plans) -> Arc<Plans> {
        let mut cache = self
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        cache.get(key, make)
    }

    fn kept(&self) -> PlanCache {
        let cache = self
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        cache.clone()
    }
}

impl Clone for SharedPlanCache {
    fn clone(&self) -> Self {
        Self(std::sync::Mutex::new(self.kept()))
    }
}

impl PartialEq for SharedPlanCache {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl std::fmt::Debug for SharedPlanCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.kept().fmt(f)
    }
}

/// A digest of 64-bit words (FNV-1a), for the key of a [`PlanCache`].
pub(crate) struct Digest(u64);

impl Digest {
    pub(crate) fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    pub(crate) fn mix(&mut self, word: u64) {
        self.0 = (self.0 ^ word).wrapping_mul(0x0000_0100_0000_01b3);
    }

    pub(crate) fn value(&self) -> u64 {
        self.0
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
    analysis: numerics::Analysis,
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
                analysis: numerics::Analysis::new(),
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
///
/// A block that comes to rest where its equations disagree a little
/// ([`SolveStatus::ConvergedRedundant`]) has not converged here: a block
/// holds what the others solve, and the component whole can still meet
/// them all.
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
                (&block.assembly, &block.pattern, &block.analysis),
                unit,
                scratch,
                options,
            )
        });
        iterations += result.iterations;
        status = status.max(result.status);
        if !result.converged || result.status == SolveStatus::ConvergedRedundant {
            return SolveResult {
                iterations,
                converged: false,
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
            let k = space.coordinate(at)?;
            Some((k, limits[found.ok()?].1 / space.scale(k)))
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

/// A block a solve takes, as [`crate::Sketch::construction`] reads it
/// (C-12).
pub(crate) struct BlockSummary {
    /// The constraints with an equation in it.
    pub(crate) constraints: Vec<usize>,
    /// How many unknowns it has.
    pub(crate) unknowns: usize,
    /// Of a point put where two lines or circles meet
    /// ([`Equations::closed_form`]): two stored parameters of it, and how
    /// many points the two meet in.
    pub(crate) point: Option<([usize; 2], usize)>,
}

/// Each block a solve of `eqs` from `params` takes, component after
/// component, in the order it takes them: a component that falls into no
/// blocks is one.
pub(crate) fn block_summaries<E: Equations + ?Sized>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
) -> Vec<BlockSummary> {
    let all = all_indices(eqs);
    let mut scratch = Vec::new();
    let mut out = Vec::new();
    for group in components_of(eqs, &all, params) {
        let (plan, _) = Plan::new(eqs, &group, params, fixed, &mut scratch);
        match (&plan.blocks, &plan.classes) {
            (Some(blocks), _) => {
                for b in blocks {
                    out.push(summarise(eqs, &b.sub, &b.keep, &*b.space, params));
                }
            }
            (None, Some(classes)) => {
                let keep: Vec<bool> = classes.absorbed.iter().map(|a| !a).collect();
                out.push(summarise(eqs, &group, &keep, &classes.space, params));
            }
            (None, None) => {
                let rows: usize = group.iter().map(|&c| eqs.equation_count(c)).sum();
                let free = (plan.whole.get()).map_or_else(Vec::new, |(a, _)| a.free.clone());
                let space = numerics::AdditiveSpace::new(free);
                out.push(summarise(eqs, &group, &vec![true; rows], &space, params));
            }
        }
    }
    out
}

/// The [`BlockSummary`] of the equations of `sub` that `keep` marks, over
/// `space`.
fn summarise<E: Equations + ?Sized>(
    eqs: &E,
    sub: &[usize],
    keep: &[bool],
    space: &dyn StepSpace,
    params: &[f64],
) -> BlockSummary {
    let (mut constraints, mut kept, mut row) = (Vec::new(), 0, 0);
    for &c in sub {
        let count = eqs.equation_count(c);
        let here = (row..row + count)
            .filter(|&r| keep.get(r) == Some(&true))
            .count();
        if here > 0 {
            constraints.push(c);
        }
        (kept, row) = (kept + here, row + count);
    }
    let unknowns = space.dim();
    let point = (unknowns == 2 && kept == 2)
        .then(|| {
            let storage = space.storage();
            let members: [Vec<usize>; 2] = std::array::from_fn(|u| {
                (storage.iter().enumerate())
                    .filter(|&(at, _)| space.coordinate(at) == Some(u))
                    .map(|(_, &k)| k)
                    .collect()
            });
            let found = eqs.closed_form(sub, keep, [&members[0], &members[1]], params);
            found.map(|(roots, at)| (at, roots.len()))
        })
        .flatten();
    BlockSummary {
        constraints,
        unknowns,
        point,
    }
}

/// The largest square block solved by [`solve_small_block`].
const SMALL_BLOCK: usize = 3;

/// A square block of at most [`SMALL_BLOCK`] unknowns solved by plain
/// Newton steps on its dense Jacobian, each halved until it lowers the
/// residual, from where the block stands — so it settles on a root near
/// that, as the block's equations see it. A point put on two lines or
/// circles ([`Equations::closed_form`], C-10) is put on the one of the
/// points where they meet that is nearest where it stood, if the steps
/// came to another or to none: so the root a block takes is the nearest,
/// and a block the steps cannot solve that has a root is solved. Converged, it takes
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
    let storage = space.storage();
    let start = numerics::save(params, storage);
    let newton = newton_small_block(eqs, block, params, unit, scratch, options);
    if space.dim() != 2 || block.kept != 2 || !options.small_blocks {
        return newton;
    }
    // Of a point put on two loci: the root nearest where it stood, which the
    // steps may have missed, or not reached (C-10).
    let members: [Vec<usize>; 2] = std::array::from_fn(|u| {
        (storage.iter().enumerate())
            .filter(|&(at, _)| space.coordinate(at) == Some(u))
            .map(|(_, &k)| k)
            .collect()
    });
    let Some((roots, [a, b])) =
        eqs.closed_form(&block.sub, &block.keep, [&members[0], &members[1]], params)
    else {
        return newton;
    };
    let where_from = |k: usize| start[storage.iter().position(|&s| s == k).expect("a member")];
    let from = DVec2::new(where_from(a), where_from(b));
    let nearest = roots
        .iter()
        .map(|r| DVec2::new(r[0], r[1]))
        .min_by(|p, q| (*p - from).length().total_cmp(&(*q - from).length()))?;
    if newton.is_some() {
        let here = DVec2::new(params[a], params[b]);
        let size = from.length().max(here.length()).max(1.0);
        if (here - nearest).length() <= 1.0e-6 * size {
            return newton;
        }
    }
    let kept = numerics::save(params, storage);
    // From where it stood, the step to the root: every member moves with it.
    let step = nearest - from;
    space.apply(
        params,
        &start,
        &[step.x / space.scale(0), step.y / space.scale(1)],
    );
    match newton_small_block(eqs, block, params, unit, scratch, options) {
        Some(result) => Some(result),
        None => {
            numerics::restore(params, storage, &kept);
            newton
        }
    }
}

/// [`solve_small_block`] by Newton's steps alone.
fn newton_small_block<E: Equations + ?Sized>(
    eqs: &E,
    block: &BlockPlan,
    params: &mut [f64],
    unit: f64,
    scratch: &mut Vec<SparseRow>,
    options: &CoreOptions,
) -> Option<SolveResult> {
    let space = &*block.space;
    let n = space.dim();
    if n == 0 || n > SMALL_BLOCK || block.kept != n || !options.small_blocks {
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
        if !converged && (iterations >= options.max_iterations || options.stop.is_stopped()) {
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
/// parameter, as without the elimination. So it is too where that solve
/// comes to rest with redundant equations that disagree a little
/// ([`SolveStatus::ConvergedRedundant`]): the solve over every parameter is
/// taken if it meets them, or comes to rest nearer.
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
    // Where the solve over the classes came to rest with redundant equations
    // disagreeing a little ([`SolveStatus::ConvergedRedundant`]), what it
    // found and where: the solve over every column may still meet them.
    let begun = numerics::save(params, &movable);
    let mut rested: Option<(SolveResult, Vec<f64>)> = None;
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
    // Blocks are laid out by which equations hold which unknowns, and solved
    // in turn, each from where it stands. An equation the others imply only
    // by their numbers (a point put on a circle by meeting an end of its
    // arc) leaves the system short of a freedom the layout does not see:
    // there a later block can have only a root that collapses geometry (the
    // radius at nothing, once an earlier block has settled the angles). A
    // solve made again for such a collapse takes the component whole.
    let blocks = plan
        .blocks
        .as_ref()
        .filter(|_| finite && !options.damped_whole);
    if let Some(blocks) = blocks.filter(|_| classes.is_some() || plan.classes.is_none()) {
        let by_blocks = attempt(&mut |params| {
            solve_blocks(eqs, group, blocks, params, unit, &mut scratch, options)
        });
        if let Some(result) = by_blocks {
            return solved(result, &movable);
        }
    }
    if let Some((class_plan, _)) = &classes {
        let mut ended = SolveStatus::Converged;
        let by_classes = attempt(&mut |params| {
            let result = newton_over(
                eqs,
                group,
                None,
                params,
                &class_plan.space,
                (
                    &class_plan.assembly,
                    &class_plan.pattern,
                    &class_plan.analysis,
                ),
                unit,
                &mut scratch,
                options,
            );
            ended = result.status;
            result
        });
        // A component that is one point two lines or circles put in place
        // (C-10), which the steps did not get to (not for running out of
        // iterations or being stopped: those are the host's to ask): put on
        // the nearest of the points where they meet, from where it stands,
        // and solved from there.
        let by_classes = by_classes.or_else(|| {
            let space = &class_plan.space;
            let keep: Vec<bool> = class_plan.absorbed.iter().map(|a| !a).collect();
            let kept = keep.iter().filter(|&&k| k).count();
            let asked = matches!(ended, SolveStatus::MaxIterations | SolveStatus::Interrupted);
            if space.dim() != 2 || kept != 2 || !options.small_blocks || asked {
                return None;
            }
            attempt(&mut |params| {
                let storage = space.storage();
                let members: [Vec<usize>; 2] = std::array::from_fn(|u| {
                    (storage.iter().enumerate())
                        .filter(|&(at, _)| space.coordinate(at) == Some(u))
                        .map(|(_, &k)| k)
                        .collect()
                });
                let found = eqs.closed_form(group, &keep, [&members[0], &members[1]], params);
                let nearest = found.and_then(|(roots, [a, b])| {
                    let from = DVec2::new(params[a], params[b]);
                    (roots.iter().map(|r| DVec2::new(r[0], r[1])))
                        .min_by(|p, q| (*p - from).length().total_cmp(&(*q - from).length()))
                        .map(|to| to - from)
                });
                let Some(step) = nearest else {
                    return SolveResult {
                        converged: false,
                        residual: f64::INFINITY,
                        iterations: 0,
                        status: SolveStatus::Stalled,
                        satisfied_level: 0,
                    };
                };
                let saved = numerics::save(params, storage);
                space.apply(
                    params,
                    &saved,
                    &[step.x / space.scale(0), step.y / space.scale(1)],
                );
                newton_over(
                    eqs,
                    group,
                    None,
                    params,
                    space,
                    (
                        &class_plan.assembly,
                        &class_plan.pattern,
                        &class_plan.analysis,
                    ),
                    unit,
                    &mut scratch,
                    options,
                )
            })
        });
        match by_classes {
            Some(result) if result.status == SolveStatus::ConvergedRedundant => {
                rested = Some((result, numerics::save(params, &movable)));
                numerics::restore(params, &movable, &begun);
            }
            Some(result) => return solved(result, &movable),
            None => {}
        }
    }

    // Over every free column the constraints touch.
    let (assembly, pattern) = plan.whole(eqs, group, params, fixed, &mut scratch);
    let space = eqs.step_space(&assembly.free);
    let mut result = newton_over(
        eqs,
        group,
        None,
        params,
        &*space,
        (assembly, pattern, &plan.whole_analysis),
        unit,
        &mut scratch,
        options,
    );
    // Of two rests where redundant equations disagree a little, the nearer;
    // a solve that met them outright wins over either.
    if let Some((rest, at)) = rested {
        let met = result.converged && result.status != SolveStatus::ConvergedRedundant;
        let nearer = result.converged && result.residual < rest.residual;
        let iterations = rest.iterations + result.iterations;
        if !met && !nearer {
            numerics::restore(params, &movable, &at);
            result = rest;
        }
        result.iterations = iterations;
    }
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
        self.space.coordinate(at)
    }

    fn scale(&self, k: usize) -> f64 {
        self.scales[k]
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

/// A parameter that says where on a curve a point is
/// ([`Equations::along_curve`]).
pub(crate) enum Along {
    /// An end of an arc (of a circle, an ellipse, a hyperbola or a
    /// parabola), with how far it moves along the arc as the parameter
    /// changes by one.
    ArcEnd(f64),
    /// A contact's place on what it touches, an end of an offset on it.
    Place,
}

/// The scales of the step over `columns` ([`Equations::step_scales`]), with
/// the parameters that say where on a curve a point is
/// ([`Equations::along_curve`]) taken in lengths: an end of an arc in units
/// of how far it moves along the arc, where `params` is (at least a
/// millionth of `unit`), and a contact's place or an end of an offset, in a
/// component smaller than a unit, in units of `unit`, its size. A step's
/// length, the trust radius and the shortest of the steps that meet the
/// equations then weigh a turn of an arc's end as the length of arc it
/// sweeps, whatever the size of the arc and of the drawing.
///
/// Weighed in its own unit, a turn was as dear as a length many times the
/// size of a small drawing, and the steps along a turn came out too short:
/// a D 0.0375 m wide, its two lines as far apart as its arc across, ran out
/// of iterations from more than half the starts 0.01 off that a D ten times
/// as large solves from (C-71). Weighed as a length of the drawing's size,
/// a turn of an arc much smaller than the drawing was still dear: of the
/// steps that meet the equations the shortest shrank the arc rather than
/// turn its ends, and a slot 0.018 m across (two half circles, two lines
/// tangent to them, nothing dimensioned) drawn off by half its radius had
/// both radii taken to nothing from every start (C-74). A contact's place
/// and an offset's ends are weighed as before. Weighed by how far they move
/// too, they changed nothing the corpora measure, but a point dragged by a
/// contact followed its curve less closely than one held on the curve
/// itself, and a flip of a tangency at a contact on an ellipse's offset was
/// no longer undone by a flip back.
fn along_curves<E: Equations + ?Sized>(
    eqs: &E,
    columns: &[usize],
    unit: f64,
    scales: Option<Vec<f64>>,
    params: &[f64],
) -> Option<Vec<f64>> {
    let small = unit > 0.0 && unit < 1.0;
    let mut scales = scales;
    for (k, &column) in columns.iter().enumerate() {
        let by = match eqs.along_curve(column, params) {
            Some(Along::ArcEnd(speed)) => speed.max(1e-6 * unit),
            Some(Along::Place) if small => unit,
            _ => continue,
        };
        if by.is_finite() && by > 0.0 {
            scales.get_or_insert_with(|| vec![1.0; columns.len()])[k] /= by;
        }
    }
    scales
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
    layout: (&Assembly, &SparseJacobian, &numerics::Analysis),
    unit: f64,
    scratch: &mut Vec<SparseRow>,
    options: &CoreOptions,
) -> SolveResult {
    let (assembly, pattern, analysis) = layout;
    let scales = eqs.step_scales(group, &assembly.free, params);
    let scales = along_curves(eqs, &assembly.free, unit, scales, params);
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
    // The units of the equations of a family that has several kinds of
    // them, taken where the solve starts.
    let units = eqs.row_units(group, params).map(|units| match keep {
        None => units,
        Some(keep) => {
            let mut kept = vec![0.0; pattern.n_rows()];
            compact(&units, keep, &mut kept);
            kept
        }
    });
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
            analysis: Some(analysis),
        },
        Some(numerics::Magnitudes {
            columns: &mut columns,
            rows: &mut rows,
            unit: match &units {
                Some(units) => numerics::Units::Each(units),
                None => numerics::Units::All(unit),
            },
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
    // A column whose terms all but cancel is still added and taken away at
    // its whole size, and rounds as large as it is: the centre of an arc far
    // out, in the coincidence of an end of the arc with that centre; the
    // centre of a long ellipse, in a point of it near the far end.
    let mut scratch: Vec<SparseRow> = Vec::new();
    let mut row = 0;
    for &c in group {
        for entries in jacobian_rows(eqs, c, params, &mut scratch) {
            let short = entries.iter().map(|&(column, v)| {
                (1.0 - v.abs()).max(0.0) * eqs.column_magnitude(column, params)
            });
            size[row] += short.sum::<f64>();
            row += 1;
        }
    }
    let residuals = eval_residuals(eqs, group, params);
    size.iter_mut()
        .zip(residuals)
        .for_each(|(size, f)| *size += f.abs());
    let allowed = |row: usize, fd: f64| {
        1.0e-4 * (1.0 + fd.abs()) + 4.0 * f64::EPSILON * size[row] / (2.0 * numerics::FD_H)
    };

    // A point next to this one, every free parameter moved by up to sixteen
    // steps: where
    // the differences there are not those here, the residual is not
    // differentiable here (the tip of a cone, as a tangency is at the centre of
    // its circle), and no difference can judge the value the analytic Jacobian
    // takes there.
    // (Each its own way and by its own amount, the same on every run: moved
    // alike, the two ends of a line would keep its length.)
    let mut nearby = params.to_vec();
    let mut next = numerics::uniform(0x4EA2);
    for &p in free {
        nearby[p] += 32.0 * (next() - 0.5) * numerics::fd_step(nearby[p]);
    }
    // And the analytic Jacobian there: one that changes by more than it may
    // from here to there changes on a scale shorter than the steps (a line far
    // shorter than they are), where no difference can follow it.
    let mut analytic_nearby: Vec<SparseRow> = Vec::new();
    for &c in group {
        analytic_nearby.extend(jacobian_rows(eqs, c, &nearby, &mut scratch).iter().cloned());
    }
    let analytic_there = |param: usize, row: usize| -> f64 {
        let entries = analytic_nearby[row].iter().filter(|&&(p, _)| p == param);
        entries.map(|&(_, v)| v).sum()
    };
    let difference_nearby = |param: usize, row: usize| {
        let mut there = nearby.clone();
        let (here, h) = (there[param], numerics::fd_step(there[param]));
        there[param] = here + h;
        let above = eval_residuals(eqs, group, &there)[row];
        there[param] = here - h;
        let below = eval_residuals(eqs, group, &there)[row];
        (above - below) / ((here + h) - (here - h))
    };

    for (ci, &param) in free.iter().enumerate() {
        let off: Vec<usize> = (0..n_eq)
            .filter(|&ri| (analytic[ri][ci] - j_fd[ri][ci]).abs() > allowed(ri, j_fd[ri][ci]))
            .collect();
        if off.is_empty() {
            continue;
        }
        // The second difference, and the two sides it is made of; and the
        // difference over a step much shorter, which tells a residual that is
        // smooth at the size of the steps from one with a corner nearer than
        // that (a line next to no length), where no step can judge.
        let here = params[param];
        let h = 0.5 * numerics::fd_step(here);
        let (above, below) = (here + h, here - h);
        let fine = numerics::fd_step(here) / 64.0;
        let (fine_above, fine_below) = (here + fine, here - fine);
        let mut at = |x: f64| {
            params[param] = x;
            eval_residuals(eqs, group, params)
        };
        let (f_fine_above, f_fine_below) = (at(fine_above), at(fine_below));
        let (f_above, f_below, f_here) = (at(above), at(below), at(here));
        for ri in off {
            let (va, vf) = (analytic[ri][ci], j_fd[ri][ci]);
            let limit = allowed(ri, vf);
            let half = (f_above[ri] - f_below[ri]) / (above - below);
            let up = (f_above[ri] - f_here[ri]) / (above - here);
            let down = (f_here[ri] - f_below[ri]) / (here - below);
            let corner = (up - down).abs() > 4.0 * limit;
            let closer = (f_fine_above[ri] - f_fine_below[ri]) / (fine_above - fine_below);
            // (Its rounding, over its shorter step.)
            let noise = 4.0 * f64::EPSILON * size[ri] / (fine_above - fine_below);
            // (The analytic Jacobian there against here has no rounding of a
            // difference in it: held to a part of itself. A line of no length
            // gives entries so large that the rounding the others allow
            // would let any change of it through.)
            let smooth = (closer - vf).abs() <= limit + noise
                && (difference_nearby(param, ri) - vf).abs() <= limit + noise
                && (analytic_there(param, ri) - va).abs() <= 1.0e-4 * (1.0 + va.abs());
            let extrapolated = (4.0 * half - vf) / 3.0;
            // An entry that a difference to one side agrees with is the
            // derivative on that side of a corner nearer than the steps reach
            // (the centre of a circle a billionth off its tangent), which the
            // central differences take the mean across.
            let one_side = (va - up).abs() <= limit || (va - down).abs() <= limit;
            let wrong = smooth
                && !corner
                && !one_side
                && (va - extrapolated).abs() > limit
                && (half - vf).abs() <= 0.25 * limit;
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
/// Per connected component, the rows of the Jacobian over the free parameters
/// are eliminated ([`Elimination`]): some are kept, which are independent, and
/// each that is left with nothing (a dependent one) is classified by whether its residual is the combination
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

/// Where a family's own solve leaves geometry that its diagnosis reads as
/// conflicting: given the diagnosis where the geometry stands, the
/// parameters (in the same layout) after a solve, on a copy, of every
/// connected component that holds a conflicting constraint; `None` when
/// there is none, or the solve moved nothing. See [`crate::diagnosis`].
pub(crate) type Settle<'a> = &'a dyn Fn(&Diagnosis) -> Option<Vec<f64>>;

/// [`diagnose`], read where `settle` leaves the components that read as
/// conflicting at `params` (see [`crate::diagnosis`]).
pub(crate) fn diagnose_settled<E, G>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    settle: Settle<'_>,
) -> Diagnosis
where
    E: Equations + ?Sized,
    G: Gauge + ?Sized,
{
    diagnose_of_settled(eqs, &all_indices(eqs), params, fixed, gauge, settle)
}

/// [`diagnose_settled`] of the constraints `indices` alone.
pub(crate) fn diagnose_of_settled<E, G>(
    eqs: &E,
    indices: &[usize],
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    settle: Settle<'_>,
) -> Diagnosis
where
    E: Equations + ?Sized,
    G: Gauge + ?Sized,
{
    let here = diagnose_of(eqs, indices, params, fixed, gauge, |_, _| {});
    match settle(&here) {
        Some(at) => diagnose_of(eqs, indices, &at, fixed, gauge, |_, _| {}),
        None => here,
    }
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
        // Called off: the rest is not looked at (the answer is not taken).
        if numerics::interrupted() {
            break;
        }
        let component = Component::of(eqs, group, params, fixed, gauge);
        soft_free += component.diagnose(&soft, &mut soft_seen, &mut d);
        look(&component, group);
        d.rank += component.rank;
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

/// The equations of some constraints, eliminated: each a row over the effective
/// free directions, divided by its largest entry so that a distance in mm and an
/// angle in radians contribute alike to the rank.
pub(crate) struct Eliminated {
    /// The free parameters the rows list, ascending.
    touched: Vec<usize>,
    /// The effective free directions (hard gauge is left out of them), as
    /// combinations of positions in `touched`, and the Jacobian over `touched`
    /// itself; `None` when they are the parameters themselves.
    effective: Option<(Vec<SparseRow>, Vec<SparseRow>)>,
    /// How many of those there are.
    n: usize,
    pub(crate) rows: Vec<SparseRow>,
    /// What each row was divided by; zero where there is nothing in it.
    pub(crate) largest: Vec<f64>,
    pub(crate) by: Elimination,
}

impl Eliminated {
    /// Those of the constraints `group`, over `touched`: the free ones of the
    /// parameters they list.
    pub(crate) fn of<E, G>(
        eqs: &E,
        group: &[usize],
        params: &[f64],
        fixed: &[bool],
        gauge: &G,
        touched: Vec<usize>,
    ) -> Self
    where
        E: Equations + ?Sized,
        G: Gauge + ?Sized,
    {
        let raw = sparse_jacobian(eqs, group, params, &touched);
        let (mut rows, effective) = match gauge.effective_columns(params, fixed, &touched) {
            None => (raw, None),
            Some(columns) => {
                let rows = over_columns(&raw, touched.len(), &columns);
                (rows, Some((columns, raw)))
            }
        };
        let n = effective.as_ref().map_or(touched.len(), |e| e.0.len());
        let largest = rows.iter_mut().map(elimination::equilibrate).collect();
        Self {
            by: Elimination::of(&rows, n),
            touched,
            effective,
            n,
            rows,
            largest,
        }
    }

    /// The effective free directions, as combinations of parameters.
    pub(crate) fn columns(&self) -> Vec<SparseRow> {
        let effective = self.effective.as_ref().map(|(columns, _)| columns.clone());
        to_parameters(effective, &self.touched)
    }

    /// The rows over positions in the parameters `touched`, each as large as it
    /// comes.
    fn over_touched(&self) -> &[SparseRow] {
        self.effective.as_ref().map_or(&self.rows, |(_, raw)| raw)
    }
}

/// A row that depends on others, and the coefficients of those.
type Relation = (usize, SparseRow);

/// The equations of one connected component, as the diagnosis takes them.
pub(crate) struct Component {
    eliminated: Eliminated,
    relations: Vec<Relation>,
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
    pub(crate) rank: usize,
}

impl Component {
    pub(crate) fn of<E, G>(
        eqs: &E,
        group: &[usize],
        params: &[f64],
        fixed: &[bool],
        gauge: &G,
    ) -> Self
    where
        E: Equations + ?Sized,
        G: Gauge + ?Sized,
    {
        let mut touched = touched_params(eqs, group, params);
        touched.retain(|&p| !fixed[p]);
        let eliminated = Eliminated::of(eqs, group, params, fixed, gauge, touched);
        let mut f = eval_residuals(eqs, group, params);
        for (f, largest) in f.iter_mut().zip(&eliminated.largest) {
            if *largest > 0.0 {
                *f /= largest;
            }
        }
        let owner = group
            .iter()
            .flat_map(|&c| std::iter::repeat_n(c, eqs.equation_count(c)))
            .collect();
        // Of a family whose equations are of several kinds, each in its own
        // unit, and the thresholds then in units of those.
        let unit = match eqs.row_units(group, params) {
            Some(units) => {
                f.iter_mut().zip(&units).for_each(|(f, unit)| *f /= unit);
                1.0
            }
            None => equation_unit(eqs, group, params),
        };
        Self {
            relations: eliminated.by.relations(),
            rank: eliminated.by.rank(),
            owner,
            f,
            unit,
            eliminated,
        }
    }

    /// What is left of row `row` without its part in the rows `of`; its
    /// largest entry.
    /// The largest entry of what is left of row `row` with the rows `of`
    /// taken from it as often as they say. `left` is as many zeros as there
    /// are columns, and is left so (one of each component's dependent rows
    /// to a vector of its own took 3 s of a diagnosis of 91 500, C-65).
    fn left_of<'r>(
        &self,
        row: usize,
        of: impl Iterator<Item = &'r (usize, f64)> + Clone,
        left: &mut [f64],
    ) -> f64 {
        let rows = &self.eliminated.rows;
        rows[row].iter().for_each(|&(c, v)| left[c] = v);
        for &(r, y) in of.clone() {
            rows[r].iter().for_each(|&(c, v)| left[c] -= y * v);
        }
        let mut largest = 0.0_f64;
        let touched = rows[row].iter().chain(of.flat_map(|&(r, _)| &rows[r]));
        for &(c, _) in touched {
            largest = largest.max(left[c].abs());
            left[c] = 0.0;
        }
        largest
    }

    /// Adds what [`diagnose`] finds in the component to `d` (all but the
    /// rank); returns how many of the soft gauge directions `soft` it touches
    /// and does not pin. Those it touches are flagged in `soft_seen`.
    pub(crate) fn diagnose(
        &self,
        soft: &[SparseRow],
        soft_seen: &mut [bool],
        d: &mut Diagnosis,
    ) -> usize {
        let soft_unpinned = self.eliminated.unpinned(soft, soft_seen);
        // (What this component adds starts here: no constraint is in two.)
        let groups = d.dependency_groups.len();
        let firsts = [
            d.redundant.len(),
            d.partially_redundant.len(),
            d.conflicting.len(),
        ];
        let scale = self.f.iter().fold(self.unit, |m, v| m.max(v.abs()));
        if self.eliminated.n == 0 {
            // Nothing here can move: any unsatisfied residual is a genuine
            // conflict.
            let unmet = (self.f.iter().zip(&self.owner))
                .filter(|(fi, _)| fi.abs() > CONSIST_TOL * scale)
                .map(|(_, &c)| c);
            d.conflicting.extend(unmet);
            return soft_unpinned;
        }
        if self.rank == 0 {
            return soft_unpinned;
        }
        let mut left = vec![0.0_f64; self.eliminated.n];
        for (dep, of) in &self.relations {
            if numerics::interrupted() {
                break;
            }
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
            if le(self.left_of(dep, support(), &mut left), 1.0e-9) {
                let mut group: Vec<usize> = support()
                    .map(|&(row, _)| self.owner[row])
                    .chain(std::iter::once(self.owner[dep]))
                    .collect();
                group.sort_unstable();
                group.dedup();
                if group.len() > 1 && !d.dependency_groups[groups..].contains(&group) {
                    d.dependency_groups.push(group);
                }
            }

            // Whether it agrees: where the independent rows are met, a
            // dependent one is met too exactly when its residual is the same
            // combination of theirs. How far it is from that, to first order
            // in the geometry:
            let drive: f64 = of.iter().map(|&(row, y)| y * self.f[row]).sum();
            let miss = (self.f[dep] - drive).abs();
            let (list, first) = if miss <= CONSIST_TOL * scale {
                (&mut d.redundant, firsts[0])
            } else if miss <= PARTIAL_TOL * scale {
                (&mut d.partially_redundant, firsts[1])
            } else {
                (&mut d.conflicting, firsts[2])
            };
            if !list[first..].contains(&self.owner[dep]) {
                list.push(self.owner[dep]);
            }
        }
        soft_unpinned
    }

    /// Which of its constraints, `group`, could go without the rank falling;
    /// `None` when no row depends on others, and so none could.
    pub(crate) fn spare(&self, group: &[usize]) -> Option<Spare> {
        let relations = &self.relations;
        if relations.is_empty() {
            return None;
        }
        let mut left = vec![0.0_f64; self.eliminated.n];
        let error = (relations.iter())
            .map(|(dep, of)| self.left_of(*dep, of.iter(), &mut left))
            .fold(0.0_f64, f64::max);
        // The error of a coefficient is that of its combination over the
        // smallest pivot of the rows combined.
        let eliminated = &self.eliminated;
        let smallest = eliminated.by.smallest() / elimination::longest(&eliminated.rows);
        let known = self.rank == 0 || le(error, 0.1 * NOT_SPANNED * smallest);
        // A row less the others it depends on is a combination that is zero.
        // With a row to itself each, none of them is made shorter than its
        // coefficients by adding them up; and none longer than this times.
        let mut zero: Vec<SparseRow> = vec![Vec::new(); self.owner.len()];
        for (k, (dep, of)) in relations.iter().enumerate() {
            zero[*dep].push((k, 1.0));
            of.iter().for_each(|&(row, y)| zero[row].push((k, -y)));
        }
        let sum = |row: &SparseRow| row.iter().map(|(_, v)| v.abs()).sum::<f64>();
        let rows = zero.iter().map(sum).fold(0.0, f64::max);
        let combinations = relations.iter().map(|(_, of)| 1.0 + sum(of));
        Some(Spare {
            group: group.to_vec(),
            rank: self.rank,
            owner: self.owner.clone(),
            zero: known.then_some(zero),
            size: (rows * combinations.fold(0.0, f64::max)).sqrt(),
        })
    }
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

/// The Jacobian of the constraints `group` at `params` over those of their
/// columns that `fixed` does not hold, and which those are.
pub(crate) fn free_jacobian<E: Equations + ?Sized>(
    eqs: &E,
    group: &[usize],
    params: &[f64],
    fixed: &[bool],
) -> (Vec<usize>, SparseJacobian) {
    let mut scratch: Vec<SparseRow> = Vec::new();
    let listing = Listing::new(eqs, group, params, &mut scratch);
    let (assembly, mut j) = Assembly::lay_out(listing, fixed, Shape::default());
    assembly.assemble(eqs, group, params, &mut j, &mut scratch);
    (assembly.free, j)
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

/// The rows `raw` over `n` columns as rows over `columns`, each a combination of
/// those.
fn over_columns(raw: &[SparseRow], n: usize, columns: &[SparseRow]) -> Vec<SparseRow> {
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

impl Eliminated {
    /// Number of soft gauge directions that this component touches and that no
    /// row of its Jacobian pins — freedom of the representation, not of the
    /// geometry.
    ///
    /// `seen` is flagged for every direction the component touches, so the
    /// caller can count the directions no component touches at all. The count
    /// is `k − rank(J·G)` for the `k` touched directions `G`: the dimension of
    /// their span inside the null space.
    fn unpinned(&self, gauges: &[SparseRow], seen: &mut [bool]) -> usize {
        // The directions by positions in `touched`.
        let mut count = 0;
        let mut of: Vec<SparseRow> = vec![Vec::new(); self.touched.len()];
        for (gauge, flag) in gauges.iter().zip(seen.iter_mut()) {
            let at = |&(p, w): &(usize, f64)| Some((self.touched.binary_search(&p).ok()?, w));
            let local: SparseRow = gauge.iter().filter_map(at).collect();
            if !local.is_empty() {
                *flag = true;
                local.iter().for_each(|&(c, w)| of[c].push((count, w)));
                count += 1;
            }
        }
        if count == 0 {
            return 0;
        }

        // M = J·G, rows scaled to a unit largest Jacobian entry like the rank
        // analysis. Against such a row a unit gauge direction is O(1) when the
        // row pins it and roundoff when it does not.
        let along = |row: &SparseRow| {
            let scale = crate::elimination::largest(row);
            let entries = row
                .iter()
                .flat_map(|&(c, v)| of[c].iter().map(move |&(k, w)| (k, v * w)));
            let mut along = gathered(entries.collect());
            along.iter_mut().for_each(|(_, v)| *v /= scale);
            along.retain(|(_, v)| v.abs() > RANK_REL_TOL);
            along
        };
        let m: Vec<SparseRow> = self.over_touched().iter().map(along).collect();
        count - Elimination::of(&m, count).rank()
    }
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

/// The same in a family whose drags are followed ([`Equations::is_followed`]). Near a
/// place where two branches cross the motion along the other is held by as little as
/// one likes, and with the term above it counted as free from `1e-4` on.
const FOLLOWED_LAMBDA: f64 = 1.0e-12;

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
    pulled: &[SparseRow],
    weight_of: &dyn Fn(usize) -> f64,
    symbolic: &mut Option<Symbolic>,
) -> Option<HandleMap> {
    if pulled.is_empty() {
        return None;
    }
    let (free, mut j) = free_jacobian(eqs, group, params, fixed);
    let (n, n_rows) = (free.len(), j.n_rows());
    if n == 0 || n_rows == 0 {
        return None;
    }

    // The scaled coordinates: column `k` of the Jacobian is divided by the
    // weight of its parameter.
    let scales: Vec<f64> = free.iter().map(|&p| drag_scale(weight_of(p))).collect();
    if scales.iter().any(|&s| s != 1.0) {
        numerics::scale_columns(&mut j, &scales);
    }

    // Every equation scaled to a largest entry of one, so that λ is
    // relative to the geometry rather than to the units of the equations.
    for r in 0..n_rows {
        numerics::equilibrate(j.row_values_mut(r));
    }

    // The diagonal of JᵀJ.
    let diagonal = j.column_squares();
    // (Where the equations say nothing, all is free.)
    let largest = numerics::largest(&diagonal);
    let ridge = if eqs.is_followed() {
        FOLLOWED_LAMBDA
    } else {
        DRAG_LAMBDA
    };
    let lambda = ridge * if largest > 0.0 { largest } else { 1.0 };
    let factors = Cholesky::factor(Symbolic::fitted(symbolic, &j), &j, lambda)?;

    // The column of the projector of each pulled parameter, times what one
    // scaled unit is in it (`Δpᵢ = uᵢ / wᵢ`): its row of `A = R P`.
    let mut rows: Vec<Vec<f64>> = Vec::with_capacity(pulled.len());
    let mut norms: Vec<f64> = Vec::with_capacity(pulled.len());
    for pull in pulled {
        let mut row = vec![0.0_f64; n];
        // (In units of what the first of them is scaled by.)
        let mut unit = 0.0;
        for &(p, v) in pull {
            if let Ok(k) = free.binary_search(&p) {
                unit = if unit == 0.0 { scales[k] } else { unit };
                row[k] = v * (scales[k] / unit);
            }
        }
        norms.push(numerics::norm(&row) * unit);
        row.iter_mut().for_each(|v| *v *= lambda);
        if unit != 0.0 {
            row = factors.solve(&row);
            row.iter_mut().for_each(|v| *v *= unit);
        }
        rows.push(row);
    }
    Some(HandleMap {
        rows,
        norms,
        free,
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

#[cfg(all(test, debug_assertions))]
mod jacobian_check_tests {
    use super::*;

    /// `x² + y = 2`, its derivative over `x` off by `wrong`.
    struct Parabola {
        wrong: f64,
    }

    impl Equations for Parabola {
        fn constraint_count(&self) -> usize {
            1
        }

        fn equation_count(&self, _index: usize) -> usize {
            1
        }

        fn residuals(&self, _index: usize, params: &[f64], out: &mut [f64]) {
            out[0] = params[0] * params[0] + params[1] - 2.0;
        }

        fn jacobian(&self, _index: usize, params: &[f64], out: &mut [SparseRow]) {
            out[0].extend([(0, 2.0 * params[0] + self.wrong), (1, 1.0)]);
        }
    }

    fn check(wrong: f64, at: [f64; 2]) {
        let eqs = Parabola { wrong };
        let mut params = at.to_vec();
        let analytic = [vec![2.0 * at[0] + wrong, 1.0]];
        debug_check_jacobian(&eqs, &[0], &mut params, &[0, 1], &analytic);
    }

    /// A wrong entry is caught where the residual is smooth, also a long way
    /// out (by more than a ten-thousandth of itself, which the check allows).
    #[test]
    #[should_panic(expected = "drifts from finite differences")]
    fn a_wrong_entry_is_caught() {
        check(0.01, [1.5, -0.25]);
    }

    #[test]
    #[should_panic(expected = "drifts from finite differences")]
    fn a_wrong_entry_is_caught_far_out() {
        check(1.0, [1000.0, -999_998.0]);
    }

    #[test]
    fn a_right_one_is_not() {
        check(0.0, [1.5, -0.25]);
        check(0.0, [1000.0, -999_998.0]);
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
