//! How a driven (reference) dimension follows the driving ones.
//!
//! A driven dimension is a dimensional constraint that is measured, not
//! enforced: `m(x)`, the value its residual would need. Where the system
//! stands (solved), the driving dimensions `v` hold `r(x, v) = 0`; moving
//! one of them moves the solution by `dx` with `J dx = −∂r/∂v · dv`, and
//! the driven one by `∇m · dx`. When `∇m` lies in the row space of `J`
//! (`∇m = Jᵀ y`) that change is the same whichever solution the motion
//! picks: `dm = −yᵀ (∂r/∂v) dv`, so one least-squares solve gives the
//! derivative with respect to every driving dimension at once. When it
//! does not, the driven dimension can change with no driving one changing
//! — it is not determined — and there is no derivative to give. Over the
//! effective columns of the gauge, like the diagnosis. Where driving
//! dimensions depend on each other (redundant), they cannot change alone;
//! the derivative is split between them by the least-squares solution of
//! smallest norm.

use std::collections::HashMap;

use crate::numerics::norm;
use crate::system::{self, Eliminated, Equations, Gauge, SparseRow};

/// `∇m` must be reproduced by the rows to this, relative to its size, to
/// count as determined.
const DETERMINED_TOL: f64 = 1.0e-6;

/// The derivative of a driven dimension with respect to every active
/// driving dimension of `eqs` at `params`: `driven_row` is the gradient of
/// the driven dimension's residual over the stored parameters,
/// `driven_slope` its derivative with respect to the driven value, and
/// `slope_of(j, row)` the derivative of residual `row` of constraint `j` with
/// respect to its value (`None` for a constraint without one). `None` when the
/// driven dimension is not determined; otherwise `(constraint, ∂m/∂v)`
/// for every driving dimension it depends on, ascending.
pub(crate) fn sensitivities<E: Equations + ?Sized, G: Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    driven_row: &SparseRow,
    driven_slope: f64,
    slope_of: &dyn Fn(usize, usize) -> Option<f64>,
) -> Option<Vec<(usize, f64)>> {
    if driven_slope == 0.0 || !driven_slope.is_finite() {
        return None;
    }
    // ∇m over the free parameters.
    let mut gradient: HashMap<usize, f64> = HashMap::new();
    for &(p, v) in driven_row {
        if !fixed[p] {
            *gradient.entry(p).or_insert(0.0) -= v / driven_slope;
        }
    }
    gradient.retain(|_, v| *v != 0.0);
    if gradient.is_empty() {
        return Some(Vec::new());
    }
    // The components the driven dimension reaches.
    let components = system::components(eqs, params);
    let mut component_of = vec![usize::MAX; eqs.column_count(params)];
    for (k, group) in components.iter().enumerate() {
        for p in system::touched_params(eqs, group, params) {
            component_of[p] = k;
        }
    }
    let mut merged: Vec<usize> = Vec::new();
    for &p in gradient.keys() {
        let c = component_of[p];
        if c == usize::MAX {
            // A free parameter no constraint touches: it moves freely.
            return None;
        }
        merged.push(c);
    }
    merged.sort_unstable();
    merged.dedup();
    let group: Vec<usize> = merged
        .iter()
        .flat_map(|&c| components[c].iter().copied())
        .collect();
    let mut touched = system::touched_params(eqs, &group, params);
    touched.retain(|&p| !fixed[p]);
    // ∇m over the effective columns, as a combination of the rows.
    let eliminated = Eliminated::of(eqs, &group, params, fixed, gauge, touched);
    let along = |column: &SparseRow| {
        let parts = column.iter();
        (parts.map(|(p, w)| gradient.get(p).copied().unwrap_or(0.0) * w)).sum()
    };
    let mut g: Vec<f64> = eliminated.columns().iter().map(along).collect();
    let g_norm = norm(&g);
    if g_norm == 0.0 {
        return Some(Vec::new());
    }
    let y = eliminated.by.coefficients(&mut g);
    if norm(&g) > DETERMINED_TOL * g_norm {
        return None;
    }
    let scale = &eliminated.largest;

    // dm/dv_j = −Σ y · ∂r/∂v_j over the equations of every dimension.
    let mut out = Vec::new();
    let mut row = 0;
    for &c in &group {
        let count = eqs.equation_count(c);
        let d: f64 = (0..count)
            .filter(|k| scale[row + k] > 0.0)
            .filter_map(|k| Some(-(y[row + k] / scale[row + k]) * slope_of(c, k)?))
            .sum();
        if d.abs() > 1.0e-12 {
            out.push((c, d));
        }
        row += count;
    }
    out.sort_unstable_by_key(|&(c, _)| c);
    Some(out)
}

/// The derivative of a residual with respect to the value it is driven
/// to, by central differences of `residual(value)`.
pub(crate) fn value_slope(value: f64, residual: &dyn Fn(f64) -> f64) -> f64 {
    let h = 1.0e-6 * value.abs().max(1.0);
    (residual(value + h) - residual(value - h)) / (2.0 * h)
}
