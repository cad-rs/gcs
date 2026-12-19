//! What the rows of a matrix say more than once, and what they leave free.
//!
//! The diagnosis asks which equations are combinations of others, and which
//! motions none of them resists. An equation is on a handful of parameters, so
//! the columns are taken in an order that keeps the rows sparse
//! ([`explicit_minimum_degree`]). At each, one of the rows that still have it is kept, and
//! is taken from the others as often as it takes for them to lose it. A row that
//! is left with nothing depends on those that were kept, and going back over the
//! steps tells how. A column that the rows at it have nothing of, up to a
//! threshold, goes without a row: there is a motion with a one there.
//!
//! The row that is kept is the first of those whose entry is of a size with the
//! largest ([`AS_GOOD`]), so what is found to depend on others is rather what
//! was added after them.
//!
//! (Dense factorisations that take the largest first tell the same, but fill in
//! whatever is sparse: their cost went with the cube of the size, to seconds for
//! an assembly of 200 bodies, and which of several rows depends on the others was
//! up to the sizes of them.)

use crate::cholesky::{explicit_minimum_degree, Cholesky};
use crate::diagnosis::RANK_REL_TOL;
use crate::numerics::{dot, gt, LuFactors, SparseJacobian, Square};
use crate::system::SparseRow;

/// What an entry that is zero but for rounding is no larger than, of rows whose
/// largest is one.
const ROUNDING: f64 = 1.0e-14;

/// What is left of a row that is nothing but the roundings of the steps so far,
/// over what counts as nothing in a column. (A row with more left, be it as
/// little as that, goes on: what it depends on is known the better for it.)
const ROUNDED: f64 = 1.0e-3;

/// How large the entry of a row that is kept is at least, over the largest in
/// its column.
const AS_GOOD: f64 = 0.5;

/// Rows with one as their largest entry, eliminated.
pub(crate) struct Elimination {
    n_rows: usize,
    n_cols: usize,
    kept: Vec<Kept>,
    /// The rows left with nothing, and how many had been kept by then.
    nothing: Vec<(usize, usize)>,
    /// The columns without a row, and the same of them.
    free: Vec<(usize, usize)>,
}

/// A row that is kept.
struct Kept {
    row: usize,
    /// The column it is kept for, its entry there, and the others, all of
    /// columns that are taken later.
    column: usize,
    entry: f64,
    rest: SparseRow,
    /// The rows it is taken from, and how often.
    from: SparseRow,
}

impl Elimination {
    /// Of `rows` over `n` columns. Nothing is what is no larger than
    /// [`RANK_REL_TOL`] of the longest row.
    pub(crate) fn of(rows: &[SparseRow], n: usize) -> Self {
        let tol = RANK_REL_TOL * longest(rows);
        let columns = rows.iter().map(|row| row.iter().map(|&(c, _)| c));
        let (order, _) = explicit_minimum_degree(crate::cholesky::neighbours(n, columns));
        let step = crate::cholesky::steps(&order);

        let mut out = Self {
            n_rows: rows.len(),
            n_cols: n,
            kept: Vec::new(),
            nothing: Vec::new(),
            free: Vec::new(),
        };
        // The rows on their way, with their entries by steps, ascending, at the
        // first step that they have.
        let mut waiting: Vec<Vec<(usize, SparseRow)>> = vec![Vec::new(); n];
        for (r, row) in rows.iter().enumerate() {
            let mut row: SparseRow = row.iter().map(|&(c, v)| (step[c], v)).collect();
            row.sort_unstable_by_key(|&(k, _)| k);
            out.go_on(r, row, tol, &mut waiting);
        }
        for k in 0..n {
            if crate::numerics::interrupted() {
                // Called off: what is left is taken as nothing, every row
                // accounted for still.
                for k in k..n {
                    out.free.push((order[k], out.kept.len()));
                    for (r, _) in std::mem::take(&mut waiting[k]) {
                        out.nothing.push((r, out.kept.len()));
                    }
                }
                break;
            }
            let mut here = std::mem::take(&mut waiting[k]);
            let entry = |row: &SparseRow| row[0].1;
            let largest = (here.iter()).fold(0.0_f64, |m, (_, row)| m.max(entry(row).abs()));
            if !gt(largest, tol) {
                out.free.push((order[k], out.kept.len()));
                for (r, mut row) in here {
                    row.remove(0);
                    out.go_on(r, row, tol, &mut waiting);
                }
                continue;
            }
            let good = (here.iter().enumerate())
                .filter(|(_, (_, row))| entry(row).abs() >= AS_GOOD * largest)
                .min_by_key(|(_, (r, _))| *r);
            let (at, _) = good.expect("the largest is one");
            let (row, mut rest) = here.swap_remove(at);
            let (_, entry) = rest.remove(0);
            let mut from = Vec::with_capacity(here.len());
            for (r, other) in &mut here {
                let times = other[0].1 / entry;
                from.push((*r, times));
                *other = less(&other[1..], times, &rest);
            }
            rest.iter_mut().for_each(|(s, _)| *s = order[*s]);
            out.kept.push(Kept {
                row,
                column: order[k],
                entry,
                rest,
                from,
            });
            for (r, other) in here {
                out.go_on(r, other, tol, &mut waiting);
            }
        }
        out
    }

    /// Row `r`, of which `row` is left, to the next column that it has.
    fn go_on(
        &mut self,
        r: usize,
        row: SparseRow,
        tol: f64,
        waiting: &mut [Vec<(usize, SparseRow)>],
    ) {
        if row.iter().any(|(_, v)| gt(v.abs(), ROUNDED * tol)) {
            waiting[row[0].0].push((r, row));
        } else {
            self.nothing.push((r, self.kept.len()));
        }
    }

    pub(crate) fn rank(&self) -> usize {
        self.kept.len()
    }

    /// The smallest entry a row is kept for.
    pub(crate) fn smallest(&self) -> f64 {
        (self.kept.iter()).fold(f64::INFINITY, |m, kept| m.min(kept.entry.abs()))
    }

    /// The rows that depend on others, ascending, each with the coefficients of
    /// those: all of them rows that depend on none.
    ///
    /// Each is [`Elimination::go_back`] from the row, but over only the kept
    /// rows that took from a row it is made of so far (the others add
    /// nothing): an assembly of 2496 bodies has 91 500 rows that depend on
    /// others among 106 469, and going back over all the 14 969 kept ones for
    /// each took 43 s (C-65). The coefficients are the same, to the bit: each
    /// kept row's are summed as there, in the same order. Called off
    /// ([`crate::numerics::interrupted`]), the rest are not worked out.
    pub(crate) fn relations(&self) -> Vec<(usize, SparseRow)> {
        // The kept rows that took from each row, ascending.
        let mut took: Vec<Vec<usize>> = vec![Vec::new(); self.n_rows];
        for (k, kept) in self.kept.iter().enumerate() {
            kept.from.iter().for_each(|&(r, _)| took[r].push(k));
        }
        // What the row that is left with nothing is of the rows there were,
        // and which those are.
        let mut of = vec![0.0_f64; self.n_rows];
        let mut made_of: Vec<usize> = Vec::new();
        // The kept rows to go back over, the last first, each once a row.
        let mut next: std::collections::BinaryHeap<usize> = std::collections::BinaryHeap::new();
        let mut queued = vec![usize::MAX; self.kept.len()];
        let mut relations: Vec<(usize, SparseRow)> = Vec::with_capacity(self.nothing.len());
        for (at, &(r, kept)) in self.nothing.iter().enumerate() {
            if crate::numerics::interrupted() {
                break;
            }
            let mut from =
                |row: usize, below: usize, next: &mut std::collections::BinaryHeap<usize>| {
                    for &k in took[row].iter().take_while(|&&k| k < below) {
                        if queued[k] != at {
                            queued[k] = at;
                            next.push(k);
                        }
                    }
                };
            of[r] = 1.0;
            from(r, kept, &mut next);
            while let Some(k) = next.pop() {
                let kept = &self.kept[k];
                let times: f64 = kept.from.iter().map(|&(r, times)| times * of[r]).sum();
                of[kept.row] -= times;
                made_of.push(kept.row);
                from(kept.row, k, &mut next);
            }
            of[r] = 0.0;
            made_of.sort_unstable();
            let coefficients = made_of.drain(..).map(|r| (r, -std::mem::take(&mut of[r])));
            relations.push((
                r,
                coefficients.filter(|(_, v)| v.abs() > ROUNDING).collect(),
            ));
        }
        relations.sort_unstable_by_key(|&(r, _)| r);
        relations
    }

    /// The rows as they were when `kept` had been kept, as often as `of` says, in
    /// the rows there were.
    fn go_back(&self, of: &mut [f64], kept: usize) {
        for kept in self.kept[..kept].iter().rev() {
            let times: f64 = kept.from.iter().map(|&(r, times)| times * of[r]).sum();
            of[kept.row] -= times;
        }
    }

    /// The coefficients of the rows in `row`, as far as it is a combination of
    /// them; what is not is left in it. There are many where rows depend on
    /// others: these are the shortest.
    pub(crate) fn coefficients(&self, row: &mut [f64]) -> Vec<f64> {
        shortest(self.some_coefficients(row), &self.relations())
    }

    /// [`Elimination::coefficients`] of many rows, with what takes the
    /// relations from them made once ([`Elimination::shortest`]).
    pub(crate) fn coefficients_by(&self, row: &mut [f64], shortest: &Shortest) -> Vec<f64> {
        shortest.of(self.some_coefficients(row))
    }

    /// What takes `relations`, its [`Elimination::relations`], from rows of
    /// coefficients.
    pub(crate) fn shortest<'r>(&self, relations: &'r [(usize, SparseRow)]) -> Shortest<'r> {
        Shortest::new(relations, self.n_rows)
    }

    /// Coefficients of the rows in `row`, as far as it is a combination of
    /// them (what is not is left in it), of the many there are where rows
    /// depend on others: those of the rows that are kept.
    fn some_coefficients(&self, row: &mut [f64]) -> Vec<f64> {
        let mut of = vec![0.0_f64; self.n_rows];
        for kept in &self.kept {
            let times = row[kept.column] / kept.entry;
            if times != 0.0 {
                row[kept.column] = 0.0;
                kept.rest.iter().for_each(|&(c, v)| row[c] -= times * v);
                of[kept.row] = times;
            }
        }
        self.go_back(&mut of, self.kept.len());
        of
    }

    /// The motions the rows leave free, each over the columns: a basis.
    pub(crate) fn motions(&self) -> Vec<SparseRow> {
        let mut by = vec![0.0_f64; self.n_cols];
        let motion = |&(column, kept): &(usize, usize)| {
            by[column] = 1.0;
            for kept in self.kept[..kept].iter().rev() {
                let rest: f64 = kept.rest.iter().map(|&(c, v)| v * by[c]).sum();
                by[kept.column] = -rest / kept.entry;
            }
            let entries = by.iter_mut().enumerate();
            let entries = entries.map(|(c, v)| (c, std::mem::take(v)));
            entries.filter(|(_, v)| *v != 0.0).collect()
        };
        self.free.iter().map(motion).collect()
    }
}

/// `of` without what `relations` can take from it: conjugate gradients on the
/// least squares problem, which is a good one, as every relation has a row to
/// itself.
fn shortest(mut of: Vec<f64>, relations: &[(usize, SparseRow)]) -> Vec<f64> {
    let along = |of: &[f64]| -> Vec<f64> {
        let one =
            |(r, by): &(usize, SparseRow)| of[*r] - by.iter().map(|&(r, v)| v * of[r]).sum::<f64>();
        relations.iter().map(one).collect()
    };
    let mut s = along(&of);
    let mut p = s.clone();
    let mut rest = dot(&s, &s);
    let enough = 1.0e-30 * rest;
    for _ in 0..2 * relations.len() {
        if rest <= enough {
            break;
        }
        let mut q = vec![0.0_f64; of.len()];
        for ((r, by), p) in relations.iter().zip(&p) {
            q[*r] += p;
            by.iter().for_each(|&(r, v)| q[r] -= v * p);
        }
        let step = rest / dot(&q, &q);
        of.iter_mut().zip(&q).for_each(|(of, q)| *of -= step * q);
        s = along(&of);
        let next = dot(&s, &s);
        let keep = next / rest;
        p.iter_mut().zip(&s).for_each(|(p, s)| *p = s + keep * *p);
        rest = next;
    }
    of
}

/// What [`shortest`] does, for many: the relations, and the matrix of their
/// products with each other, `R Rᵀ`, factored, so that what they take from a
/// row of coefficients `y` is `Rᵀ (R Rᵀ)⁻¹ R y`, two passes over them and a
/// solve. (On a braced truss of 780 parameters, 255 relations of some 680 rows
/// each, conjugate gradients took a few hundred passes for each of its
/// parameters, 60 s for them all.) Every relation has a row to itself, with a
/// one there, so the matrix is one plus what is square: nothing below one in
/// it, and nothing to fear in solving with it.
///
/// Relations that share no row have no product. Where most pairs of them
/// share one (the truss) the matrix is factored as a full one; where few do
/// (an assembly chain of 500 bodies has 500 relations of a few rows each) as
/// the sparse matrix it is: full, its solves alone took five times as long
/// as conjugate gradients did there, and sparse, the truss's took three times
/// as long as full ones, its pattern alone hundreds of megabytes.
pub(crate) struct Shortest<'r> {
    relations: &'r [(usize, SparseRow)],
    products: Option<Products>,
}

/// `R Rᵀ`, factored.
enum Products {
    Full(LuFactors),
    Sparse(Box<Cholesky<'static>>),
}

impl<'r> Shortest<'r> {
    /// Of `relations` ([`Elimination::relations`]) among `rows` rows.
    pub(crate) fn new(relations: &'r [(usize, SparseRow)], rows: usize) -> Self {
        let m = relations.len();
        if m == 0 {
            return Self {
                relations,
                products: None,
            };
        }
        // `Rᵀ`: what each row has of each relation.
        let mut at: Vec<Vec<(usize, f64)>> = vec![Vec::new(); rows];
        for (i, (r, by)) in relations.iter().enumerate() {
            at[*r].push((i, 1.0));
            for &(s, v) in by {
                at[s].push((i, -v));
            }
        }
        // As many products as there are entries of the matrix, or a
        // quarter of them: it is as good as full.
        let pairs: usize = at.iter().map(|row| row.len() * row.len()).sum();
        let products = if 4 * pairs >= m * m {
            let mut full = Square::zeros(m);
            for entries in &at {
                for &(i, a) in entries {
                    let row = full.row_mut(i);
                    entries.iter().for_each(|&(j, b)| row[j] += a * b);
                }
            }
            LuFactors::factor(full).map(Products::Full)
        } else {
            let pattern: Vec<Vec<usize>> = (at.iter())
                .map(|row| row.iter().map(|&(i, _)| i).collect())
                .collect();
            let mut transposed = SparseJacobian::from_rows(m, &pattern);
            for (t, row) in at.iter().enumerate() {
                let values = transposed.row_values_mut(t);
                values.iter_mut().zip(row).for_each(|(v, &(_, x))| *v = x);
            }
            Cholesky::of(&transposed, 0.0).map(|c| Products::Sparse(Box::new(c)))
        };
        Self {
            relations,
            products,
        }
    }

    /// `of` without what the relations can take from it.
    pub(crate) fn of(&self, mut of: Vec<f64>) -> Vec<f64> {
        let Some(products) = &self.products else {
            return shortest(of, self.relations);
        };
        let along =
            |(r, by): &(usize, SparseRow)| of[*r] - by.iter().map(|&(s, v)| v * of[s]).sum::<f64>();
        let mut along: Vec<f64> = self.relations.iter().map(along).collect();
        let times = match products {
            Products::Full(lu) => lu.solve(&mut along),
            Products::Sparse(cholesky) => cholesky.solve(&along),
        };
        for ((r, by), times) in self.relations.iter().zip(times) {
            of[*r] -= times;
            by.iter().for_each(|&(s, v)| of[s] += v * times);
        }
        of
    }
}

/// The length of the longest of `rows`.
pub(crate) fn longest(rows: &[SparseRow]) -> f64 {
    let length = |row: &SparseRow| row.iter().map(|(_, v)| v * v).sum::<f64>().sqrt();
    rows.iter().map(length).fold(0.0, f64::max)
}

/// The largest magnitude in `row`; zero when it is empty
/// ([`crate::numerics::largest`] of a sparse row).
pub(crate) fn largest(row: &[(usize, f64)]) -> f64 {
    row.iter().fold(0.0_f64, |m, (_, v)| m.max(v.abs()))
}

/// [`crate::numerics::equilibrate`], leaving out what is zero.
pub(crate) fn equilibrate(row: &mut SparseRow) -> f64 {
    let scale = largest(row);
    row.retain(|&(_, v)| v != 0.0);
    if scale > 0.0 {
        row.iter_mut().for_each(|(_, v)| *v /= scale);
    }
    scale
}

/// `a − times·b`, without what is zero but for rounding.
fn less(a: &[(usize, f64)], times: f64, b: &[(usize, f64)]) -> SparseRow {
    let mut out = Vec::with_capacity(a.len() + b.len());
    let (mut i, mut k) = (0, 0);
    while i < a.len() || k < b.len() {
        let in_a = a.get(i).map_or(usize::MAX, |e| e.0);
        let in_b = b.get(k).map_or(usize::MAX, |e| e.0);
        let at = in_a.min(in_b);
        let mut v = 0.0;
        if in_a == at {
            v += a[i].1;
            i += 1;
        }
        if in_b == at {
            v -= times * b[k].1;
            k += 1;
        }
        if v.abs() > ROUNDING {
            out.push((at, v));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numerics::{norm, rank_of, uniform};

    /// Rows of five neighbours each among `n` columns in a ring, at random, the
    /// largest of each one.
    fn banded(n: usize, rows: usize, seed: u64) -> Vec<SparseRow> {
        let mut next = uniform(seed);
        let row = |r: usize| {
            let at = r * n / rows;
            let mut row: SparseRow = (0..5).map(|k| ((at + k) % n, next() - 0.5)).collect();
            row[0].1 += 1.0;
            row.sort_unstable_by_key(|&(c, _)| c);
            equilibrate(&mut row);
            row
        };
        (0..rows).map(row).collect()
    }

    /// `a + by·b`, as a row like those.
    fn sum(a: &SparseRow, by: f64, b: &SparseRow) -> SparseRow {
        let mut out = less(a, -by, b);
        equilibrate(&mut out);
        out
    }

    fn dense(row: &[(usize, f64)], n: usize) -> Vec<f64> {
        let mut out = vec![0.0; n];
        row.iter().for_each(|&(c, v)| out[c] = v);
        out
    }

    fn rank(rows: &[SparseRow], n: usize) -> usize {
        let rows: Vec<Vec<f64>> = rows.iter().map(|row| dense(row, n)).collect();
        rank_of(&rows, RANK_REL_TOL)
    }

    /// Which of `n` columns the rows `rows` leave some motion.
    fn movable(rows: &[&[f64]], n: usize) -> Vec<bool> {
        let sparse = |row: &&[f64]| row.iter().copied().enumerate().collect();
        let mut rows: Vec<SparseRow> = rows.iter().map(sparse).collect();
        rows.iter_mut().for_each(|row| {
            equilibrate(row);
        });
        let mut out = vec![false; n];
        for (c, v) in Elimination::of(&rows, n).motions().into_iter().flatten() {
            out[c] |= v.abs() > RANK_REL_TOL;
        }
        out
    }

    #[test]
    fn a_column_moves_where_a_motion_has_it() {
        for (rows, want) in [
            // Held by a row of its own, the others free.
            (&[&[1.0, 0.0, 0.0][..]][..], &[false, true, true][..]),
            // Two that go together, and two ways to say where they are.
            (&[&[1.0, 1.0]], &[true, true]),
            (
                &[&[1.0, 1.0, 0.0], &[1.0, -1.0, 0.0]],
                &[false, false, true],
            ),
            // Each held by what the others say.
            (
                &[&[1.0, 0.0, 0.0], &[-1.0, 2.0, 1.0], &[0.0, 2.0, 0.0]],
                &[false, false, false],
            ),
            // Nothing said.
            (&[&[0.0, 0.0]], &[true, true]),
            (&[], &[true]),
        ] {
            assert_eq!(movable(rows, want.len()), want, "{rows:?}");
        }
    }

    /// Of the differences along x and y and of all of it the last is on the
    /// other two, as much as its direction says.
    #[test]
    fn coefficients_of_a_relation_are_what_it_says() {
        let rows = vec![
            vec![(0, 1.0)],
            vec![(1, 1.0)],
            vec![(0, 0.75), (1, 1.0)],
            vec![],
        ];
        let e = Elimination::of(&rows, 3);
        assert_eq!((e.rank(), e.smallest()), (2, 1.0));
        let want = [(2, vec![(0, 0.75), (1, 1.0)]), (3, vec![])];
        assert_eq!(e.relations(), want);
        assert_eq!(e.motions(), [vec![(2, 1.0)]]);
    }

    /// Few rows, as many as columns, too many, and some that others make: in
    /// each case what is found is what the dense factorisations find, and it is
    /// so.
    #[test]
    fn what_depends_and_what_is_free_is_what_the_dense_factorisations_say() {
        let n = 150;
        for (name, count, again) in [
            ("few", 100, 0),
            ("square", 150, 0),
            ("too many", 190, 0),
            ("made of others", 100, 30),
        ] {
            for seed in 0..5 {
                let mut rows = banded(n, count, seed);
                for k in 0..again {
                    let made = sum(&rows[3 * k], 0.5, &rows[3 * k + 1]);
                    rows.insert(2 * k, made);
                }
                rows.push(Vec::new());
                let e = Elimination::of(&rows, n);
                assert_eq!(e.rank(), rank(&rows, n), "{name} {seed}");
                assert!(e.smallest() > 1e-6, "{name} {seed}: {}", e.smallest());

                let relations = e.relations();
                assert_eq!(relations.len(), rows.len() - e.rank());
                let depends = |r| relations.iter().any(|&(d, _)| d == r);
                for (r, of) in &relations {
                    let mut left = dense(&rows[*r], n);
                    for &(r, y) in of {
                        assert!(!depends(r));
                        rows[r].iter().for_each(|&(c, v)| left[c] -= y * v);
                    }
                    assert!(norm(&left) < 1e-11, "{name} {seed}: {}", norm(&left));
                }

                let motions = e.motions();
                assert_eq!(motions.len(), n - e.rank());
                let moved: Vec<Vec<f64>> = motions.iter().map(|m| dense(m, n)).collect();
                for m in &moved {
                    for row in &rows {
                        let along: f64 = row.iter().map(|&(c, v)| v * m[c]).sum();
                        assert!(along.abs() < 1e-11 * norm(m), "{name} {seed}: {along}");
                    }
                }
                // Together they are all there are.
                assert_eq!(rank_of(&moved, RANK_REL_TOL), moved.len(), "{name} {seed}");
            }
        }
    }

    /// Of two that say the same it is the later one that depends on the other.
    #[test]
    fn the_later_of_two_depends() {
        let mut rows = banded(150, 100, 3);
        let twin = rows[20].iter().map(|&(c, v)| (c, -v)).collect();
        rows.insert(60, twin);
        let relations = Elimination::of(&rows, 150).relations();
        assert_eq!(relations, [(60, vec![(20, -1.0)])]);
    }

    /// A row that is another but for a part in 1e10 is that one, and one that
    /// differs by a part in 1e7 is not; so with a column that the rows have as
    /// little of.
    #[test]
    fn nothing_is_what_the_dense_factorisation_takes_for_nothing() {
        let n = 150;
        for (by, dependent) in [(1e-10, true), (1e-7, false)] {
            let mut rows = banded(n, 100, 5);
            let mut near = rows[40].clone();
            near[1].1 += by;
            rows.push(near);
            assert_eq!(rank(&rows, n), 101 - usize::from(dependent));
            let e = Elimination::of(&rows, n);
            assert_eq!(e.rank(), rank(&rows, n), "{by}");

            let mut rows = banded(n, n, 6);
            rows.iter_mut().flatten().for_each(|(c, v)| {
                if *c == 70 {
                    *v *= by;
                }
            });
            let e = Elimination::of(&rows, n);
            assert_eq!(e.rank(), n - usize::from(dependent), "{by}");
            let free: Vec<SparseRow> = e.motions();
            assert_eq!(free.len(), usize::from(dependent), "{by}");
        }
    }

    /// The coefficients of a combination are the shortest there are, and what is
    /// no combination stays.
    #[test]
    fn coefficients_are_the_shortest() {
        let n = 150;
        let mut rows = banded(n, 100, 8);
        for k in 0..60 {
            // Each has a row in common with the next.
            let made = sum(&rows[k], 0.9, &rows[k + 1]);
            rows.push(made);
        }
        let e = Elimination::of(&rows, n);
        let mut next = uniform(2);
        let mut row = vec![0.0; n];
        for r in &rows {
            let by = next() - 0.5;
            r.iter().for_each(|&(c, v)| row[c] += by * v);
        }
        let mut left = row.clone();
        let y = e.coefficients(&mut left);
        assert!(norm(&left) < 1e-12, "{}", norm(&left));
        for (r, y) in rows.iter().zip(&y) {
            r.iter().for_each(|&(c, v)| row[c] -= y * v);
        }
        assert!(norm(&row) < 1e-12, "{}", norm(&row));
        // Nothing can be taken from them that changes nothing.
        for (r, of) in e.relations() {
            let along = y[r] - of.iter().map(|&(r, v)| v * y[r]).sum::<f64>();
            assert!(along.abs() < 1e-13, "{along}");
        }
        let motion = dense(&e.motions()[0], n);
        let mut left = motion.clone();
        e.coefficients(&mut left);
        assert!(dot(&left, &motion) > 0.1);
    }

    /// The coefficients of many rows, the relations' products factored once,
    /// are those of conjugate gradients: of short relations few of which share
    /// a row (factored sparse) and of relations that all share every row (in
    /// full).
    #[test]
    fn many_coefficients_are_as_short_as_one() {
        let n = 150;
        let mut short = banded(n, 100, 8);
        for k in 0..60 {
            let made = sum(&short[k], 0.9, &short[k + 1]);
            short.push(made);
        }
        let mut next = uniform(4);
        let mut full: Vec<SparseRow> = (0..30)
            .map(|_| (0..40).map(|c| (c, next() - 0.5)).collect())
            .collect();
        for k in 0..5 {
            let made = sum(&full[k], -0.3, &full[k + 7]);
            full.push(made);
        }
        for (rows, n, sparse) in [(short, n, true), (full, 40, false)] {
            let e = Elimination::of(&rows, n);
            let relations = e.relations();
            let shortest = e.shortest(&relations);
            let factored = matches!(shortest.products, Some(Products::Sparse(_)));
            assert_eq!(factored, sparse);
            for _ in 0..5 {
                let mut row = vec![0.0; n];
                for r in &rows {
                    let by = next() - 0.5;
                    r.iter().for_each(|&(c, v)| row[c] += by * v);
                }
                let (mut one, mut many) = (row.clone(), row);
                let (y, z) = (
                    e.coefficients(&mut one),
                    e.coefficients_by(&mut many, &shortest),
                );
                assert_eq!(one, many);
                let apart = y
                    .iter()
                    .zip(&z)
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0, f64::max);
                assert!(apart < 1e-12, "{apart}");
            }
        }
    }

    /// Rows that have everything are as good.
    #[test]
    fn what_is_full_is_eliminated_as_well() {
        let (n, mut next) = (40, uniform(4));
        let mut rows: Vec<SparseRow> = (0..30)
            .map(|_| (0..n).map(|c| (c, next() - 0.5)).collect())
            .collect();
        for k in 0..5 {
            let made = sum(&rows[k], -0.3, &rows[k + 7]);
            rows.push(made);
        }
        let e = Elimination::of(&rows, n);
        assert_eq!((e.rank(), rank(&rows, n)), (30, 30));
        for (r, of) in e.relations() {
            let mut left = dense(&rows[r], n);
            for (r, y) in of {
                rows[r].iter().for_each(|&(c, v)| left[c] -= y * v);
            }
            assert!(norm(&left) < 1e-12);
        }
        assert_eq!(e.motions().len(), 10);
    }

    /// The relations, taken over only the kept rows that matter, are those of
    /// going back over every kept row, to the bit: of rows that depend on
    /// others once, many times over, and in chains.
    #[test]
    fn relations_are_those_of_going_back_over_every_kept_row() {
        for seed in 0..6 {
            let n = 120;
            let mut rows = banded(n, 90, seed);
            let mut next = uniform(100 + seed);
            for k in 0..60 {
                // Of two rows, or of one made so before.
                let a = (next().abs() * rows.len() as f64) as usize % rows.len();
                let b = (k * 7 + seed as usize) % rows.len();
                rows.push(sum(&rows[a].clone(), next() - 0.5, &rows[b].clone()));
            }
            let e = Elimination::of(&rows, n);
            let mut of = vec![0.0_f64; e.n_rows];
            let every: Vec<(usize, SparseRow)> = {
                let mut out: Vec<(usize, SparseRow)> = (e.nothing.iter())
                    .map(|&(r, kept)| {
                        of[r] = 1.0;
                        e.go_back(&mut of, kept);
                        of[r] = 0.0;
                        let coefficients = of.iter_mut().enumerate();
                        let coefficients = coefficients.map(|(r, v)| (r, -std::mem::take(v)));
                        (
                            r,
                            coefficients.filter(|(_, v)| v.abs() > ROUNDING).collect(),
                        )
                    })
                    .collect();
                out.sort_unstable_by_key(|&(r, _)| r);
                out
            };
            assert!(every.len() >= 60, "{seed}: {}", every.len());
            let bits = |rel: &[(usize, SparseRow)]| -> Vec<(usize, Vec<(usize, u64)>)> {
                (rel.iter())
                    .map(|(r, row)| (*r, row.iter().map(|&(c, v)| (c, v.to_bits())).collect()))
                    .collect()
            };
            assert_eq!(bits(&e.relations()), bits(&every), "{seed}");
        }
    }

    /// Called off, an elimination ends at once with every row and column
    /// accounted for, and no relation is worked out (C-65).
    #[test]
    fn an_elimination_called_off_accounts_for_every_row() {
        let rows = banded(120, 150, 3);
        let whole = Elimination::of(&rows, 120);
        assert!(!whole.relations().is_empty());
        let stop = crate::Stop::new();
        stop.stop();
        let _watched = stop.watched();
        let e = Elimination::of(&rows, 120);
        assert_eq!(e.kept.len() + e.nothing.len(), rows.len());
        assert_eq!(e.kept.len() + e.free.len(), 120);
        assert!(e.relations().is_empty());
        assert!(whole.relations().is_empty());
    }
}
