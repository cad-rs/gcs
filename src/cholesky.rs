//! Sparse Cholesky factorisation of regularised normal equations.
//!
//! A drag's predictor needs `(JᵀJ + λI)⁻¹` applied to a few vectors at
//! every substep (see `system::handle_map`), over every free parameter of
//! the component being dragged. Dense, that is a factorisation of cubic
//! cost: measured on forty free rectangles in one component (642 columns),
//! 18 ms of a 20 ms frame. But a constraint touches a handful of
//! parameters, so `JᵀJ` has a handful of entries per column, and ordered
//! well its factor has few more.
//!
//! The work splits in two. What depends on the pattern of `J` alone is a
//! [`Symbolic`]: the order, the pattern of the factor, and where each
//! product of two entries of a row of `J` lands in `JᵀJ`. A drag keeps it
//! from one substep to the next, for as long as the pattern stays the
//! same; the ordering is the dearer half (measured: 134 µs of the 190 µs
//! of a factorisation of those 642 columns, 1.25 ms on a grid of 210
//! points held by distances). [`Cholesky::factor`] then only does the
//! arithmetic.
//!
//! The order is minimum degree on the elimination graph: the column with
//! the fewest neighbours is eliminated first, ties going to the lowest
//! index, so the order — and the arithmetic after it — is a function of
//! the pattern alone. Eliminating a column joins its neighbours to one
//! another, and those neighbours are the pattern of its column of the
//! factor, so the order and the pattern come out of one pass. The numeric
//! factorisation is left-looking, column by column, into that pattern.
//!
//! `JᵀJ + λI` with `λ > 0` is positive definite, so no pivoting is needed;
//! a pivot that is not a positive, finite number (a NaN in `J`) refuses
//! the factorisation instead.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::numerics::SparseJacobian;

/// A fill-reducing order of the columns of the graph `adjacent` (each
/// column's neighbours, ascending, itself left out) and the pattern of
/// the factor's column at each step: minimum degree on the elimination
/// graph, ties to the lowest index.
///
/// Step `k` eliminates column `order[k]`; `patterns[k]` is its neighbours
/// at that point (columns, every one eliminated later), which is where its
/// column of the factor has entries below the diagonal.
pub(crate) fn minimum_degree(mut adjacent: Vec<Vec<usize>>) -> (Vec<usize>, Vec<Vec<usize>>) {
    let n = adjacent.len();
    // Entries go stale as degrees change; one is current while it holds
    // the degree its column has now.
    let mut queue: BinaryHeap<Reverse<(usize, usize)>> = adjacent
        .iter()
        .enumerate()
        .map(|(v, neighbours)| Reverse((neighbours.len(), v)))
        .collect();
    let mut eliminated = vec![false; n];
    let mut order = Vec::with_capacity(n);
    let mut patterns = Vec::with_capacity(n);
    let mut merged: Vec<usize> = Vec::new();
    while let Some(Reverse((degree, v))) = queue.pop() {
        if eliminated[v] || degree != adjacent[v].len() {
            continue;
        }
        if degree + 1 == n - order.len() {
            // Each of the rest is next to all of them, and is so to the end: the
            // degrees are the same, and the lowest index is first.
            let rest: Vec<usize> = (0..n).filter(|&u| !eliminated[u]).collect();
            patterns.extend((1..=rest.len()).map(|next| rest[next..].to_vec()));
            order.extend(rest);
            break;
        }
        eliminated[v] = true;
        let neighbours = std::mem::take(&mut adjacent[v]);
        for &u in &neighbours {
            // u's neighbours and v's, both ascending, merged without u and
            // v themselves.
            merged.clear();
            let (own, theirs) = (&adjacent[u], &neighbours);
            let (mut i, mut k) = (0, 0);
            while i < own.len() || k < theirs.len() {
                let next = match (own.get(i), theirs.get(k)) {
                    (Some(&x), Some(&y)) if x == y => {
                        i += 1;
                        k += 1;
                        x
                    }
                    (Some(&x), Some(&y)) if x < y => {
                        i += 1;
                        x
                    }
                    (Some(&x), None) => {
                        i += 1;
                        x
                    }
                    (_, Some(&y)) => {
                        k += 1;
                        y
                    }
                    (None, None) => unreachable!("the loop condition"),
                };
                if next != u && next != v {
                    merged.push(next);
                }
            }
            std::mem::swap(&mut adjacent[u], &mut merged);
            queue.push(Reverse((adjacent[u].len(), u)));
        }
        order.push(v);
        patterns.push(neighbours);
    }
    (order, patterns)
}

/// What a factorisation of `JᵀJ + λI` takes from the pattern of `J`
/// alone, for every `J` of that pattern and every `λ`.
///
/// Steps are the order of elimination: step `k` is column `order[k]` of
/// `J`. Both triangles below are over steps.
#[derive(Debug, Clone)]
pub(crate) struct Symbolic {
    /// The pattern this was made for (its values are not read).
    pattern: SparseJacobian,
    order: Vec<usize>,
    /// The lower triangle of `JᵀJ` by columns: column `k` is the rows
    /// `a_rows[a_starts[k]..a_starts[k + 1]]`, ascending, the diagonal
    /// first.
    a_starts: Vec<usize>,
    a_rows: Vec<usize>,
    /// For each row of `J`, and in it each pair of entries `x ≤ y` in
    /// that order: the entry of `a_rows` their product adds to.
    pairs: Vec<usize>,
    /// The factor below the diagonal by columns: column `k` is the rows
    /// `l_rows[l_starts[k]..l_starts[k + 1]]`, ascending.
    l_starts: Vec<usize>,
    l_rows: Vec<usize>,
    /// The same entries by rows: row `i` has entries in the columns
    /// `row_columns[row_starts[i]..row_starts[i + 1]]`, ascending.
    row_starts: Vec<usize>,
    row_columns: Vec<usize>,
}

/// Of `n` columns, the others each shares a row of `rows` with, ascending: two
/// columns are neighbours when a row has both.
pub(crate) fn neighbours<R>(n: usize, rows: impl IntoIterator<Item = R>) -> Vec<Vec<usize>>
where
    R: Iterator<Item = usize> + Clone,
{
    let mut adjacent: Vec<Vec<usize>> = vec![Vec::new(); n];
    for row in rows {
        for c in row.clone() {
            adjacent[c].extend(row.clone().filter(|&k| k != c));
        }
    }
    for neighbours in &mut adjacent {
        neighbours.sort_unstable();
        neighbours.dedup();
    }
    adjacent
}

/// Per column, its place in `order`.
pub(crate) fn steps(order: &[usize]) -> Vec<usize> {
    let mut step = vec![0usize; order.len()];
    order.iter().enumerate().for_each(|(k, &c)| step[c] = k);
    step
}

impl Symbolic {
    /// The analysis of the pattern of `j`.
    pub(crate) fn of(j: &SparseJacobian) -> Self {
        let n = j.n_cols();
        let rows = (0..j.n_rows()).map(|r| j.row_cols(r).iter().copied());
        let adjacent = neighbours(n, rows);

        let (order, patterns) = minimum_degree(adjacent.clone());
        let step = steps(&order);

        let mut a_starts = Vec::with_capacity(n + 1);
        let mut a_rows: Vec<usize> = Vec::new();
        a_starts.push(0);
        for &c in &order {
            let k = step[c];
            let begin = a_rows.len();
            a_rows.push(k);
            a_rows.extend(adjacent[c].iter().map(|&r| step[r]).filter(|&i| i > k));
            a_rows[begin + 1..].sort_unstable();
            a_starts.push(a_rows.len());
        }
        let mut pairs: Vec<usize> = Vec::new();
        for r in 0..j.n_rows() {
            let cols = j.row_cols(r);
            for (x, &cx) in cols.iter().enumerate() {
                for &cy in &cols[x..] {
                    let (column, row) = (step[cx].min(step[cy]), step[cx].max(step[cy]));
                    let entries = &a_rows[a_starts[column]..a_starts[column + 1]];
                    let at = entries
                        .binary_search(&row)
                        .expect("a pair of a row of J is an entry of JᵀJ");
                    pairs.push(a_starts[column] + at);
                }
            }
        }

        let mut l_starts = Vec::with_capacity(n + 1);
        let mut l_rows: Vec<usize> = Vec::new();
        l_starts.push(0);
        for pattern in &patterns {
            let begin = l_rows.len();
            l_rows.extend(pattern.iter().map(|&c| step[c]));
            l_rows[begin..].sort_unstable();
            l_starts.push(l_rows.len());
        }
        let mut row_starts = vec![0usize; n + 1];
        for &i in &l_rows {
            row_starts[i + 1] += 1;
        }
        for i in 0..n {
            row_starts[i + 1] += row_starts[i];
        }
        let mut row_columns = vec![0usize; l_rows.len()];
        let mut filled = row_starts.clone();
        for k in 0..n {
            for &i in &l_rows[l_starts[k]..l_starts[k + 1]] {
                row_columns[filled[i]] = k;
                filled[i] += 1;
            }
        }

        Self {
            pattern: j.clone(),
            order,
            a_starts,
            a_rows,
            pairs,
            l_starts,
            l_rows,
            row_starts,
            row_columns,
        }
    }

    /// The analysis in `slot`, made again unless it fits `j` (see
    /// [`Symbolic::fits`]).
    pub(crate) fn fitted<'s>(slot: &'s mut Option<Symbolic>, j: &SparseJacobian) -> &'s Symbolic {
        if !slot.as_ref().is_some_and(|s| s.fits(j)) {
            *slot = Some(Symbolic::of(j));
        }
        slot.as_ref().expect("made above")
    }

    /// Whether this is the analysis of the pattern of `j`.
    pub(crate) fn fits(&self, j: &SparseJacobian) -> bool {
        self.pattern.same_pattern(j)
    }

    /// The entries of the factor below the diagonal: the fill the order
    /// left.
    pub(crate) fn below_diagonal(&self) -> usize {
        self.l_rows.len()
    }
}

/// `JᵀJ + λI = L Lᵀ`, with the rows and columns taken in the order of a
/// [`Symbolic`].
pub(crate) struct Cholesky<'s> {
    symbolic: std::borrow::Cow<'s, Symbolic>,
    /// The factor below the diagonal, entry for entry of the symbolic
    /// `l_rows`.
    values: Vec<f64>,
    diagonal: Vec<f64>,
}

impl Cholesky<'static> {
    /// [`Cholesky::factor`] of a `j` whose pattern is made for it alone.
    pub(crate) fn of(j: &SparseJacobian, lambda: f64) -> Option<Self> {
        let symbolic = Symbolic::of(j);
        let (values, diagonal) = Cholesky::arithmetic(&symbolic, j, lambda)?;
        Some(Self {
            symbolic: std::borrow::Cow::Owned(symbolic),
            values,
            diagonal,
        })
    }
}

impl<'s> Cholesky<'s> {
    /// Factor `JᵀJ + λI` for a `j` of the pattern `symbolic` was made for;
    /// `None` when a pivot is not a positive, finite number.
    pub(crate) fn factor(symbolic: &'s Symbolic, j: &SparseJacobian, lambda: f64) -> Option<Self> {
        let (values, diagonal) = Self::arithmetic(symbolic, j, lambda)?;
        Some(Self {
            symbolic: std::borrow::Cow::Borrowed(symbolic),
            values,
            diagonal,
        })
    }

    /// The factor below the diagonal and the diagonal of [`Cholesky::factor`].
    fn arithmetic(s: &Symbolic, j: &SparseJacobian, lambda: f64) -> Option<(Vec<f64>, Vec<f64>)> {
        debug_assert!(s.fits(j), "a Jacobian of another pattern");
        let n = s.order.len();
        let mut a = vec![0.0_f64; s.a_rows.len()];
        for k in 0..n {
            a[s.a_starts[k]] = lambda;
        }
        let mut pair = s.pairs.iter();
        for r in 0..j.n_rows() {
            let vals = j.row_values(r);
            for (x, &vx) in vals.iter().enumerate() {
                for &vy in &vals[x..] {
                    let at = *pair.next().expect("one entry per pair");
                    a[at] += vx * vy;
                }
            }
        }

        // Left-looking: column k of L is column k of A less what the
        // columns before it that reach row k take away. Each of those is
        // read from row k down, which is where `next` keeps its place.
        let mut values = vec![0.0_f64; s.l_rows.len()];
        let mut diagonal = vec![0.0_f64; n];
        let mut next: Vec<usize> = s.l_starts[..n].to_vec();
        let mut x = vec![0.0_f64; n];
        for k in 0..n {
            for p in s.a_starts[k]..s.a_starts[k + 1] {
                x[s.a_rows[p]] = a[p];
            }
            for &j in &s.row_columns[s.row_starts[k]..s.row_starts[k + 1]] {
                let first = next[j];
                debug_assert_eq!(s.l_rows[first], k);
                let l_kj = values[first];
                for p in first..s.l_starts[j + 1] {
                    x[s.l_rows[p]] -= values[p] * l_kj;
                }
                next[j] = first + 1;
            }
            let pivot = x[k];
            x[k] = 0.0;
            if !(pivot > 0.0 && pivot.is_finite()) {
                return None;
            }
            let d = pivot.sqrt();
            diagonal[k] = d;
            for p in s.l_starts[k]..s.l_starts[k + 1] {
                let i = s.l_rows[p];
                values[p] = x[i] / d;
                x[i] = 0.0;
            }
        }
        Some((values, diagonal))
    }

    /// Solve `(JᵀJ + λI) x = b`.
    pub(crate) fn solve(&self, b: &[f64]) -> Vec<f64> {
        let s = &*self.symbolic;
        let n = s.order.len();
        let mut y: Vec<f64> = s.order.iter().map(|&c| b[c]).collect();
        // L z = y, then Lᵀ w = z, in place.
        for k in 0..n {
            let z = y[k] / self.diagonal[k];
            y[k] = z;
            for p in s.l_starts[k]..s.l_starts[k + 1] {
                y[s.l_rows[p]] -= self.values[p] * z;
            }
        }
        for k in (0..n).rev() {
            let mut sum = y[k];
            for p in s.l_starts[k]..s.l_starts[k + 1] {
                sum -= self.values[p] * y[s.l_rows[p]];
            }
            y[k] = sum / self.diagonal[k];
        }
        let mut x = vec![0.0_f64; n];
        for (k, &c) in s.order.iter().enumerate() {
            x[c] = y[k];
        }
        x
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numerics::{uniform, LuFactors, Square};

    /// A random sparse Jacobian: `rows` rows over `n` columns, each with
    /// up to `per_row` entries in random columns.
    fn random_jacobian(rows: usize, n: usize, per_row: usize, seed: u64) -> SparseJacobian {
        let mut draw = uniform(seed);
        let mut pattern: Vec<Vec<usize>> = Vec::new();
        for _ in 0..rows {
            let mut cols: Vec<usize> = (0..per_row)
                .map(|_| ((draw() * n as f64) as usize).min(n - 1))
                .collect();
            cols.sort_unstable();
            cols.dedup();
            pattern.push(cols);
        }
        let mut j = SparseJacobian::from_rows(n, &pattern);
        for v in j.values_mut() {
            *v = draw() * 2.0 - 1.0;
        }
        j
    }

    /// The pattern `rows` with every value one.
    fn ones(n: usize, rows: &[Vec<usize>]) -> SparseJacobian {
        let mut j = SparseJacobian::from_rows(n, rows);
        j.values_mut().fill(1.0);
        j
    }

    /// `JᵀJ + λI` written out in full.
    fn dense_normal(j: &SparseJacobian, lambda: f64) -> Vec<Vec<f64>> {
        let n = j.n_cols();
        let mut a = vec![vec![0.0_f64; n]; n];
        for r in 0..j.n_rows() {
            let (cols, vals) = (j.row_cols(r), j.row_values(r));
            for (&c, &v) in cols.iter().zip(vals) {
                for (&k, &w) in cols.iter().zip(vals) {
                    a[c][k] += v * w;
                }
            }
        }
        for (c, row) in a.iter_mut().enumerate() {
            row[c] += lambda;
        }
        a
    }

    /// Against a dense LU of the same matrix: the same solution, to the
    /// conditioning of the regularised system — and a factorisation that
    /// reuses the analysis of another Jacobian of the same pattern gives
    /// what a fresh one does, bit for bit.
    #[test]
    fn solves_what_a_dense_factorisation_solves() {
        for (seed, (rows, n, per_row, lambda)) in [
            (40, 50, 4, 1e-8),
            (60, 50, 3, 1e-3),
            (120, 90, 5, 1e-6),
            (10, 30, 2, 1e-8),
        ]
        .into_iter()
        .enumerate()
        {
            let j = random_jacobian(rows, n, per_row, seed as u64 + 1);
            let dense = dense_normal(&j, lambda);
            let symbolic = Symbolic::of(&j);
            let factors = Cholesky::factor(&symbolic, &j, lambda).expect("positive definite");
            let lu = LuFactors::factor(Square::from_rows(&dense)).expect("regular");
            let mut draw = uniform(seed as u64 + 100);
            let b: Vec<f64> = (0..n).map(|_| draw() - 0.5).collect();
            let x = factors.solve(&b);
            let reference = lu.solve(&mut b.clone());
            let scale = reference.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            let worst = x
                .iter()
                .zip(&reference)
                .map(|(p, q)| (p - q).abs())
                .fold(0.0_f64, f64::max);
            assert!(
                worst <= 1e-7 * scale,
                "case {seed}: differs by {worst:.3e} of {scale:.3e}"
            );
            // And it is a solution: the residual of A x = b, to rounding
            // of the products it sums (x is about 1/λ large).
            let residual = (0..n)
                .map(|r| (0..n).map(|c| dense[r][c] * x[c]).sum::<f64>() - b[r])
                .fold(0.0_f64, |m, v| m.max(v.abs()));
            let size = dense.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()))
                * x.iter().fold(0.0_f64, |m, v| m.max(v.abs()))
                * n as f64;
            assert!(
                residual <= 1e-13 * size,
                "case {seed}: residual {residual:.3e} of {size:.3e}"
            );

            // The same pattern with other values, factored with the
            // analysis made for `j`.
            let mut moved = j.clone();
            let mut nudge = uniform(seed as u64 + 200);
            for v in moved.values_mut() {
                *v += 0.25 * (nudge() - 0.5);
            }
            assert!(symbolic.fits(&moved));
            let reused = Cholesky::factor(&symbolic, &moved, lambda).expect("definite");
            let afresh_analysis = Symbolic::of(&moved);
            let afresh = Cholesky::factor(&afresh_analysis, &moved, lambda).expect("definite");
            let bits = |v: Vec<f64>| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
            assert_eq!(
                bits(reused.solve(&b)),
                bits(afresh.solve(&b)),
                "case {seed}"
            );
        }
    }

    /// An analysis is only for its own pattern.
    #[test]
    fn an_analysis_fits_its_own_pattern() {
        let j = ones(4, &[vec![0, 1], vec![1, 2], vec![2, 3]]);
        let symbolic = Symbolic::of(&j);
        assert!(symbolic.fits(&j));
        assert!(!symbolic.fits(&ones(4, &[vec![0, 1], vec![1, 3], vec![2, 3]])));
        assert!(!symbolic.fits(&ones(4, &[vec![0, 1], vec![1, 2]])));
        assert!(!symbolic.fits(&ones(5, &[vec![0, 1], vec![1, 2], vec![2, 3]])));
    }

    /// An arrow — one column coupled to every other, the others only to
    /// it — fills in completely when the hub goes first and not at all
    /// when it goes last. Minimum degree takes it when one leaf is left
    /// (the two tie, at one neighbour each).
    #[test]
    fn the_order_keeps_an_arrow_from_filling_in() {
        let n = 40;
        let rows: Vec<Vec<usize>> = (1..n).map(|c| vec![0, c]).collect();
        let symbolic = Symbolic::of(&ones(n, &rows));
        assert_eq!(symbolic.below_diagonal(), n - 1);
        let hub = symbolic.order.iter().position(|&c| c == 0);
        assert!(hub >= Some(n - 2), "the hub went at step {hub:?}");
    }

    /// A chain — each column coupled to the next — does not fill in.
    #[test]
    fn a_chain_does_not_fill_in() {
        let n = 30;
        let rows: Vec<Vec<usize>> = (0..n - 1).map(|c| vec![c, c + 1]).collect();
        assert_eq!(Symbolic::of(&ones(n, &rows)).below_diagonal(), n - 1);
    }

    /// A NaN in the matrix refuses the factorisation rather than giving a
    /// factor full of NaN.
    #[test]
    fn a_nan_is_refused() {
        let mut j = random_jacobian(20, 15, 3, 7);
        j.values_mut()[3] = f64::NAN;
        assert!(Cholesky::factor(&Symbolic::of(&j), &j, 1e-8).is_none());
    }
}
