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

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

use crate::numerics::norm;
use crate::system::{self, Eliminated, Equations, Gauge, SparseRow};

/// How every parameter follows the dimensions ([`crate::Sketch::derivatives`],
/// [`crate::space3d::SpaceSketch::derivatives`]): per parameter, `(constraint,
/// ∂p/∂v)` for each dimension it depends on, or `None` where it is not
/// determined. Of an assembly ([`crate::rigid3d::assembly_derivatives`]) the
/// same per coordinate of each body's move and turn.
pub type Derivatives = Vec<Option<Vec<(usize, f64)>>>;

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
    let probe = Probe::new(eqs, params);
    probe.sensitivities(
        eqs,
        params,
        fixed,
        gauge,
        driven_row,
        driven_slope,
        slope_of,
    )
}

/// What [`sensitivities`] works out of a system where it stands, kept for
/// the next driven dimension asked of it: its components, and the
/// elimination of each set of them a driven dimension has reached. Of one
/// system at one place: a caller keeps it no longer than they stay put.
pub(crate) struct Probe {
    components: Vec<Vec<usize>>,
    /// The component of each column; `usize::MAX` for one no constraint
    /// touches.
    component_of: Vec<usize>,
    /// By the components merged: the constraints of them, and their
    /// elimination over their free parameters.
    eliminated: RefCell<HashMap<Vec<usize>, Kept>>,
}

/// The constraints of some components, and their elimination.
type Kept = Rc<(Vec<usize>, Eliminated)>;

/// The second derivatives of the residuals of some constraints along a way
/// the solution goes ([`second_derivatives`]).
type Curvature<'a> = dyn Fn(&[usize], &[f64]) -> Vec<f64> + 'a;

impl Probe {
    /// Of `eqs` at `params`: its components, nothing eliminated yet.
    pub(crate) fn new<E: Equations + ?Sized>(eqs: &E, params: &[f64]) -> Self {
        let components = system::components(eqs, params);
        let component_of = system::column_components(eqs, &components, params);
        Probe {
            components,
            component_of,
            eliminated: RefCell::new(HashMap::new()),
        }
    }

    /// [`sensitivities`], the elimination of what it reaches made once and
    /// kept.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sensitivities<E: Equations + ?Sized, G: Gauge>(
        &self,
        eqs: &E,
        params: &[f64],
        fixed: &[bool],
        gauge: &G,
        driven_row: &SparseRow,
        driven_slope: f64,
        slope_of: &dyn Fn(usize, usize) -> Option<f64>,
    ) -> Option<Vec<(usize, f64)>> {
        let (components, component_of) = (&self.components, &self.component_of);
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
        let kept = self.eliminated.borrow().get(&merged).cloned();
        let kept = kept.unwrap_or_else(|| {
            let group: Vec<usize> = merged
                .iter()
                .flat_map(|&c| components[c].iter().copied())
                .collect();
            let mut touched = system::touched_params(eqs, &group, params);
            touched.retain(|&p| !fixed[p]);
            let eliminated = Eliminated::of(eqs, &group, params, fixed, gauge, touched);
            let kept = Rc::new((group, eliminated));
            self.eliminated.borrow_mut().insert(merged, kept.clone());
            kept
        });
        let (group, eliminated) = (&kept.0, &kept.1);
        // ∇m over the effective columns, as a combination of the rows.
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
        for &c in group {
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
}

/// How every free parameter of `eqs` follows the active driving dimensions at
/// `params` (the solution's derivatives, by the implicit function theorem):
/// per parameter, `None` where it is not determined — it can move with no
/// dimension changing, a parameter of a part that is not fully defined, or of
/// what no constraint touches — and `(constraint, ∂p/∂v)` for each dimension
/// it depends on otherwise, ascending; nothing for a held one. A parameter is
/// a driven dimension of its own (`∇m` the unit vector of its column), so this
/// is [`sensitivities`] for all of them, with one elimination of each
/// component rather than one for each parameter. The parameters are the
/// columns `fixed` has one for: those of `params` for a sketch, the six of
/// each body's step for an assembly.
pub(crate) fn parameter_derivatives<E: Equations + ?Sized, G: Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    slope_of: &dyn Fn(usize, usize) -> Option<f64>,
) -> Derivatives {
    let mut out: Derivatives = fixed.iter().map(|&held| held.then(Vec::new)).collect();
    for group in system::components(eqs, params) {
        let mut touched = system::touched_params(eqs, &group, params);
        touched.retain(|&p| !fixed[p]);
        if touched.is_empty() {
            continue;
        }
        let eliminated = Eliminated::of(eqs, &group, params, fixed, gauge, touched.clone());
        // Where each parameter is in the effective columns.
        let columns = eliminated.columns();
        let mut place: HashMap<usize, Vec<(usize, f64)>> = HashMap::new();
        for (k, column) in columns.iter().enumerate() {
            for &(p, w) in column {
                place.entry(p).or_default().push((k, w));
            }
        }
        let n = columns.len();
        let scale = &eliminated.largest;
        // How each row's residual follows its value: the same for every
        // parameter, so read once (a 3D sketch reads it off its residual).
        let mut slopes: Vec<Option<f64>> = Vec::with_capacity(scale.len());
        for &c in &group {
            for k in 0..eqs.equation_count(c) {
                let row = slopes.len();
                slopes.push(if scale[row] > 0.0 {
                    slope_of(c, k)
                } else {
                    None
                });
            }
        }
        let relations = eliminated.by.relations();
        let shortest = eliminated.by.shortest(&relations);
        // (Long on a large component: a call that is stopped stops here.)
        for &p in touched
            .iter()
            .take_while(|_| !crate::numerics::interrupted())
        {
            let mut g = vec![0.0_f64; n];
            for &(k, w) in place.get(&p).into_iter().flatten() {
                g[k] += w;
            }
            let g_norm = norm(&g);
            if g_norm == 0.0 {
                continue;
            }
            let y = eliminated.by.coefficients_by(&mut g, &shortest);
            if norm(&g) > DETERMINED_TOL * g_norm {
                continue;
            }
            let mut by = Vec::new();
            let mut row = 0;
            for &c in &group {
                let count = eqs.equation_count(c);
                let d: f64 = (row..row + count)
                    .filter_map(|r| Some(-(y[r] / scale[r]) * slopes[r]?))
                    .sum();
                if d.abs() > 1.0e-12 {
                    by.push((c, d));
                }
                row += count;
            }
            by.sort_unstable_by_key(|&(c, _)| c);
            out[p] = Some(by);
        }
    }
    out
}

/// How every free parameter of `eqs` follows dimension `c` to the second
/// order, where the system stands (solved): `∂²p/∂v²`, the change of its
/// first derivative ([`parameter_derivatives`]) per unit change of the value
/// `v` of `c`, the others held.
///
/// Along the way the solution goes as `v` changes, `x(v)`, every residual
/// stays nothing: twice differentiated, `J x'' + b = 0`, where `b` is the
/// second derivative of the residuals along the way's tangent `(x', 1)` with
/// `x''` held: what `curvature(group, x')` gives for the rows of the
/// constraints `group` (of `c`'s component), from the residuals a step either
/// way along it. So `x''` is had as `x'` is, the same rows eliminated once:
/// `∂²p/∂v² = −yᵀ b` with `Jᵀ y = e_p`.
///
/// Per parameter: `Some(0.0)` for one held or of another component (it does
/// not move with `c`), `None` for each of a component that is not fully
/// determined (a way it goes is not one), and the derivative otherwise.
pub(crate) fn second_derivatives<E: Equations + ?Sized, G: Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
    slope_of: &dyn Fn(usize, usize) -> Option<f64>,
    c: usize,
    curvature: &Curvature<'_>,
) -> Vec<Option<f64>> {
    let mut out: Vec<Option<f64>> = vec![Some(0.0); fixed.len()];
    let components = system::components(eqs, params);
    let Some(group) = components.into_iter().find(|g| g.contains(&c)) else {
        return out;
    };
    let mut touched = system::touched_params(eqs, &group, params);
    touched.retain(|&p| !fixed[p]);
    if touched.is_empty() {
        return out;
    }
    let eliminated = Eliminated::of(eqs, &group, params, fixed, gauge, touched.clone());
    let columns = eliminated.columns();
    let mut place: HashMap<usize, Vec<(usize, f64)>> = HashMap::new();
    for (k, column) in columns.iter().enumerate() {
        for &(p, w) in column {
            place.entry(p).or_default().push((k, w));
        }
    }
    let n = columns.len();
    let scale = &eliminated.largest;
    let first: usize = (group.iter())
        .take_while(|&&j| j != c)
        .map(|&j| eqs.equation_count(j))
        .sum();
    let of_c = first..first + eqs.equation_count(c);
    let relations = eliminated.by.relations();
    let shortest = eliminated.by.shortest(&relations);
    // The first derivatives, and the rows' combination of each.
    let mut way = vec![0.0_f64; params.len()];
    let mut combinations: Vec<(usize, Vec<f64>)> = Vec::with_capacity(touched.len());
    for &p in &touched {
        let mut g = vec![0.0_f64; n];
        for &(k, w) in place.get(&p).into_iter().flatten() {
            g[k] += w;
        }
        let g_norm = norm(&g);
        let y = eliminated.by.coefficients_by(&mut g, &shortest);
        if g_norm == 0.0 || norm(&g) > DETERMINED_TOL * g_norm {
            for &q in &touched {
                out[q] = None;
            }
            return out;
        }
        way[p] = (of_c.clone())
            .filter(|&r| scale[r] > 0.0)
            .filter_map(|r| Some(-(y[r] / scale[r]) * slope_of(c, r - first)?))
            .sum();
        combinations.push((p, y));
    }
    let b = curvature(&group, &way);
    for (p, y) in combinations {
        let second: f64 = (0..b.len())
            .filter(|&r| scale[r] > 0.0)
            .map(|r| -(y[r] / scale[r]) * b[r])
            .sum();
        out[p] = Some(second);
    }
    out
}
