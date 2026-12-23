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
//! [`Symbolic`]: the order, the pattern of the factor, its supernodes, and
//! where each product of two entries of a row of `J` lands in `JᵀJ`. A
//! drag keeps it from one substep to the next, for as long as the pattern
//! stays the same, and a solve keeps it with the plan of its component.
//! [`Cholesky::factor`] then only does the arithmetic.
//!
//! The order is minimum degree: the column with the fewest neighbours is
//! eliminated first, ties going to the lowest index, so the order — and the
//! arithmetic after it — is a function of the pattern alone. Eliminating a
//! column joins its neighbours to one another
//! ([`explicit_minimum_degree`]), which costs little where little fills in
//! and grows with the square of what does: on a grid of 5000 parameters
//! held by distances it took 30 ms. Past a bound on that work the order is
//! found on the quotient graph instead ([`minimum_degree`]), where an
//! eliminated column is kept as the set of columns it joins and columns
//! with the same neighbours go as one: 3 ms on that grid (C-02,
//! 2026-12-18). The pattern of the factor follows from the order.
//!
//! The numeric factorisation is left-looking by supernodes: runs of columns
//! with the same rows below them (the two coordinates of a point, the six
//! of a body, and the columns a separator joins), each kept as one block.
//! What an earlier supernode takes from a column is summed over its columns
//! before it is taken, once per entry: on that grid a factorisation took
//! 3.2–3.7 ms column by column and takes 1.7. A column that is a supernode
//! by itself is gathered in a dense column of all the steps, as column by
//! column, so that where little fills in it costs what it did.
//!
//! `JᵀJ + λI` with `λ > 0` is positive definite, so no pivoting is needed;
//! a pivot that is not a positive, finite number (a NaN in `J`) refuses
//! the factorisation instead.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::numerics::SparseJacobian;

/// A fill-reducing order of the columns of the graph `adjacent` (each
/// column's neighbours, ascending, itself left out): minimum degree on the
/// quotient graph, ties to the lowest index.
///
/// An eliminated column is kept as an element, the set of columns it joins
/// to one another, instead of joining them edge by edge; the elements next
/// to it are absorbed into it, so a column's neighbours are its own and those
/// of a few elements. Columns with the same neighbours (the two coordinates
/// of a point, from the start, and many more as the elimination goes on) are
/// taken as one, of their number in weight, and are eliminated together. The
/// degree is the weight of the other columns a column is next to. All of it
/// depends on the pattern alone.
pub(crate) fn minimum_degree(adjacent: &[Vec<usize>]) -> Vec<usize> {
    #[derive(Clone, Copy, PartialEq)]
    enum Kind {
        Variable,
        Element,
        Gone,
    }
    // A hash of ascending columns, to find the lists that may be the same.
    fn mixed(h: u64, c: usize) -> u64 {
        (h ^ c as u64).wrapping_mul(0x0000_0100_0000_01b3)
    }
    const SEED: u64 = 0xcbf2_9ce4_8422_2325;
    // Column `i` with its neighbours `adjacent`, ascending.
    fn closed(adjacent: &[usize], i: usize) -> impl Iterator<Item = usize> + '_ {
        let at = adjacent.partition_point(|&c| c < i);
        let (before, after) = adjacent.split_at(at);
        before
            .iter()
            .copied()
            .chain(std::iter::once(i))
            .chain(after.iter().copied())
    }

    let n = adjacent.len();
    let mut kind = vec![Kind::Variable; n];
    // A variable's neighbours that are variables, and the elements it is in.
    let mut vars: Vec<Vec<usize>> = adjacent.to_vec();
    let mut elems: Vec<Vec<usize>> = vec![Vec::new(); n];
    // An element's variables.
    let mut list: Vec<Vec<usize>> = vec![Vec::new(); n];
    // The columns a variable stands for besides itself.
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut weight = vec![1usize; n];
    let mut degree = vec![0usize; n];
    let mut mark = vec![0usize; n];
    let mut stamp = 0usize;
    let mut by_hash: Vec<(u64, usize)> = Vec::new();

    // `j` taken into `i`, which it is indistinguishable from.
    let merge = |i: usize,
                 j: usize,
                 kind: &mut [Kind],
                 weight: &mut [usize],
                 members: &mut [Vec<usize>]| {
        kind[j] = Kind::Gone;
        weight[i] += weight[j];
        let theirs = std::mem::take(&mut members[j]);
        members[i].push(j);
        members[i].extend(theirs);
    };

    // The columns with the same neighbours, themselves included.
    by_hash.extend((0..n).map(|i| (closed(&adjacent[i], i).fold(SEED, mixed), i)));
    by_hash.sort_unstable();
    let mut a = 0;
    while a < n {
        let mut b = a + 1;
        while b < n && by_hash[b].0 == by_hash[a].0 {
            b += 1;
        }
        for x in a..b {
            let i = by_hash[x].1;
            if kind[i] != Kind::Variable {
                continue;
            }
            for y in x + 1..b {
                let j = by_hash[y].1;
                if kind[j] == Kind::Variable && closed(&adjacent[i], i).eq(closed(&adjacent[j], j))
                {
                    merge(i, j, &mut kind, &mut weight, &mut members);
                }
            }
        }
        a = b;
    }
    for i in 0..n {
        if kind[i] == Kind::Variable {
            vars[i].retain(|&v| kind[v] == Kind::Variable && v != i);
        } else {
            vars[i] = Vec::new();
        }
    }

    let mut queue: BinaryHeap<Reverse<(usize, usize)>> = BinaryHeap::new();
    for i in 0..n {
        if kind[i] == Kind::Variable {
            degree[i] = vars[i].iter().map(|&v| weight[v]).sum();
            queue.push(Reverse((degree[i], i)));
        }
    }

    let mut order = Vec::with_capacity(n);
    let mut lp: Vec<usize> = Vec::new();
    while let Some(Reverse((d, p))) = queue.pop() {
        if kind[p] != Kind::Variable || d != degree[p] {
            continue;
        }
        // The variables p is next to, directly or through its elements, which
        // it absorbs.
        stamp += 1;
        mark[p] = stamp;
        lp.clear();
        for &v in &vars[p] {
            if kind[v] == Kind::Variable && mark[v] != stamp {
                mark[v] = stamp;
                lp.push(v);
            }
        }
        for &e in &elems[p] {
            for &v in &list[e] {
                if kind[v] == Kind::Variable && mark[v] != stamp {
                    mark[v] = stamp;
                    lp.push(v);
                }
            }
            kind[e] = Kind::Gone;
            list[e] = Vec::new();
        }
        lp.sort_unstable();
        kind[p] = Kind::Element;
        let start = order.len();
        order.push(p);
        order.append(&mut members[p]);
        order[start..].sort_unstable();
        vars[p] = Vec::new();
        elems[p] = Vec::new();

        // p is now an element of each of them: what it covers is no longer
        // an edge of their own.
        for &i in &lp {
            elems[i].retain(|&e| kind[e] == Kind::Element);
            elems[i].push(p);
            elems[i].sort_unstable();
            vars[i].retain(|&v| kind[v] == Kind::Variable && mark[v] != stamp);
            vars[i].sort_unstable();
        }
        list[p] = lp.clone();

        // Those of them that are now indistinguishable.
        by_hash.clear();
        by_hash.extend(lp.iter().map(|&i| {
            let h = vars[i].iter().fold(SEED, |h, &c| mixed(h, c));
            (
                elems[i]
                    .iter()
                    .fold(mixed(h, usize::MAX), |h, &c| mixed(h, c)),
                i,
            )
        }));
        by_hash.sort_unstable();
        let mut merged_any = false;
        let mut a = 0;
        while a < by_hash.len() {
            let mut b = a + 1;
            while b < by_hash.len() && by_hash[b].0 == by_hash[a].0 {
                b += 1;
            }
            for x in a..b {
                let i = by_hash[x].1;
                if kind[i] != Kind::Variable {
                    continue;
                }
                for y in x + 1..b {
                    let j = by_hash[y].1;
                    if kind[j] == Kind::Variable && vars[i] == vars[j] && elems[i] == elems[j] {
                        merge(i, j, &mut kind, &mut weight, &mut members);
                        vars[j] = Vec::new();
                        elems[j] = Vec::new();
                        merged_any = true;
                    }
                }
            }
            a = b;
        }
        if merged_any {
            // What was taken into another is in no list any more.
            stamp += 1;
            for &i in &lp {
                if kind[i] != Kind::Variable {
                    continue;
                }
                for &e in &elems[i] {
                    if mark[e] != stamp {
                        mark[e] = stamp;
                        list[e].retain(|&v| kind[v] == Kind::Variable);
                    }
                }
            }
        }

        // Their degrees afresh.
        for &i in &lp {
            if kind[i] != Kind::Variable {
                continue;
            }
            stamp += 1;
            mark[i] = stamp;
            let mut d = 0;
            for &v in &vars[i] {
                if kind[v] == Kind::Variable && mark[v] != stamp {
                    mark[v] = stamp;
                    d += weight[v];
                }
            }
            for &e in &elems[i] {
                for &v in &list[e] {
                    if mark[v] != stamp {
                        mark[v] = stamp;
                        d += weight[v];
                    }
                }
            }
            if d != degree[i] {
                degree[i] = d;
                queue.push(Reverse((d, i)));
            }
        }
    }
    order
}

/// For an order (`step` per column, its place in it), the pattern of each
/// column of the factor below the diagonal, in steps, ascending: a column's
/// own entries below the diagonal and those its children in the elimination
/// tree pass on.
pub(crate) fn factor_patterns(
    adjacent: &[Vec<usize>],
    order: &[usize],
    step: &[usize],
) -> Vec<Vec<usize>> {
    let n = order.len();
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut patterns: Vec<Vec<usize>> = Vec::with_capacity(n);
    let mut mark = vec![usize::MAX; n];
    for k in 0..n {
        let mut column = Vec::new();
        mark[k] = k;
        for &c in &adjacent[order[k]] {
            let i = step[c];
            if i > k && mark[i] != k {
                mark[i] = k;
                column.push(i);
            }
        }
        for &child in &children[k] {
            for &i in &patterns[child] {
                if i > k && mark[i] != k {
                    mark[i] = k;
                    column.push(i);
                }
            }
        }
        column.sort_unstable();
        if let Some(&parent) = column.first() {
            children[parent].push(k);
        }
        patterns.push(column);
    }
    patterns
}

/// A fill-reducing order of the columns of the graph `adjacent` (each
/// column's neighbours, ascending, itself left out) and the pattern of
/// the factor's column at each step: minimum degree on the elimination
/// graph, ties to the lowest index.
///
/// Step `k` eliminates column `order[k]`; `patterns[k]` is its neighbours
/// at that point (columns, every one eliminated later), which is where its
/// column of the factor has entries below the diagonal.
///
/// The factor takes this order while it costs little ([`Symbolic::of`]).
/// The elimination of the diagnosis ([`crate::elimination`]) takes its rows
/// in it whatever it costs: the order is also the order its pivots are
/// taken in, and the quotient graph's turned two verdicts of the 3D
/// inference on boxes drawn a thousandth off (C-02, 2026-12-18), where the
/// rank is decided too near the tolerance (see C-05).
pub(crate) fn explicit_minimum_degree(adjacent: Vec<Vec<usize>>) -> (Vec<usize>, Vec<Vec<usize>>) {
    explicit_minimum_degree_within(adjacent, usize::MAX).expect("no bound on the work")
}

/// [`explicit_minimum_degree`], unless joining the neighbours takes more
/// than `budget` entries in all: `None` then.
fn explicit_minimum_degree_within(
    mut adjacent: Vec<Vec<usize>>,
    budget: usize,
) -> Option<(Vec<usize>, Vec<Vec<usize>>)> {
    let n = adjacent.len();
    let mut work = 0usize;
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
            work += own.len() + theirs.len();
            if work > budget {
                return None;
            }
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
    Some((order, patterns))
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
    /// The supernodes of the factor: runs of steps whose columns have the
    /// same rows below the run. Supernode `s` is the steps
    /// `firsts[s]..firsts[s + 1]`.
    firsts: Vec<usize>,
    /// The rows of each supernode, ascending: its own steps, then those
    /// below it, `rows[row_starts[s]..row_starts[s + 1]]`.
    row_starts: Vec<usize>,
    rows: Vec<usize>,
    /// Where each supernode's block of the factor starts among the values:
    /// its columns one after the other, each over all of its rows.
    value_starts: Vec<usize>,
    /// The supernode of each step.
    owner: Vec<usize>,
    /// Per step, where its column of the factor starts among the values (at
    /// the diagonal) and among the rows (at itself), and where its rows end.
    diagonal_at: Vec<usize>,
    rows_at: Vec<usize>,
    rows_end: Vec<usize>,
    /// The entries of the factor below the diagonal.
    below: usize,
    /// How a factorisation is shared out among threads (C-09), worked out
    /// the first time one is.
    #[cfg(feature = "rayon")]
    schedule: std::sync::OnceLock<Schedule>,
}

/// What each supernode's factorisation takes and in what order, and how the
/// supernodes are shared out among threads, from the pattern alone (C-09).
#[cfg(feature = "rayon")]
#[derive(Debug, Clone)]
struct Schedule {
    /// Per supernode, those before it that take something from its columns,
    /// each with where its rows reach this one's steps, in the order the
    /// factorisation supernode after supernode takes them (see
    /// [`waiting_lists`]).
    updates: Vec<Vec<(usize, usize)>>,
    /// Subtrees of the supernodes' tree, each to be factored by one thread,
    /// its supernodes ascending; none of them takes from another.
    tasks: Vec<Vec<usize>>,
    /// The supernodes above the subtrees, ascending: factored after them all.
    rest: Vec<usize>,
    /// The work of the whole factorisation, in multiplications or so.
    work: f64,
}

/// The most columns a supernode is given.
const WIDEST: usize = 64;

/// How many entries per entry of the graph joining the neighbours of the
/// eliminated columns may take before the order is found on the quotient
/// graph instead.
const WORK_PER_ENTRY: usize = 8;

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
        // Joining the neighbours edge by edge costs little where little
        // fills in, and grows with the square of what does; past a bound,
        // the order is found on the quotient graph.
        let budget = WORK_PER_ENTRY * (adjacent.iter().map(Vec::len).sum::<usize>() + n);
        let (order, step, patterns) = match explicit_minimum_degree_within(adjacent.clone(), budget)
        {
            Some((order, mut patterns)) => {
                let step = steps(&order);
                for pattern in &mut patterns {
                    pattern.iter_mut().for_each(|c| *c = step[*c]);
                    pattern.sort_unstable();
                }
                (order, step, patterns)
            }
            None => {
                let order = minimum_degree(&adjacent);
                let step = steps(&order);
                let patterns = factor_patterns(&adjacent, &order, &step);
                (order, step, patterns)
            }
        };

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

        // Step k + 1 joins the supernode of step k when it is the first row
        // below k and the rest of k's rows are its own.
        let mut firsts = Vec::new();
        for k in 0..n {
            let joins = k > 0
                && patterns[k - 1].first() == Some(&k)
                && patterns[k - 1][1..] == patterns[k][..]
                && k - firsts.last().copied().unwrap_or(0) < WIDEST;
            if !joins {
                firsts.push(k);
            }
        }
        let supernodes = firsts.len();
        firsts.push(n);
        let mut row_starts = Vec::with_capacity(supernodes + 1);
        let mut rows: Vec<usize> = Vec::new();
        let mut value_starts = Vec::with_capacity(supernodes + 1);
        let mut owner = vec![0usize; n];
        row_starts.push(0);
        value_starts.push(0);
        let (mut diagonal_at, mut rows_at, mut rows_end) =
            (vec![0usize; n], vec![0usize; n], vec![0usize; n]);
        for at in 0..supernodes {
            let (first, end) = (firsts[at], firsts[at + 1]);
            rows.extend(first..end);
            rows.extend_from_slice(&patterns[end - 1]);
            row_starts.push(rows.len());
            let length = row_starts[at + 1] - row_starts[at];
            value_starts.push(value_starts[at] + length * (end - first));
            owner[first..end].fill(at);
            for (c, k) in (first..end).enumerate() {
                diagonal_at[k] = value_starts[at] + c * length + c;
                rows_at[k] = row_starts[at] + c;
                rows_end[k] = row_starts[at + 1];
            }
        }
        let below = patterns.iter().map(Vec::len).sum();

        Self {
            pattern: j.clone(),
            order,
            a_starts,
            a_rows,
            pairs,
            firsts,
            row_starts,
            rows,
            value_starts,
            owner,
            diagonal_at,
            rows_at,
            rows_end,
            below,
            #[cfg(feature = "rayon")]
            schedule: std::sync::OnceLock::new(),
        }
    }

    /// The supernode supernode `at` gives what it gives next to, once its
    /// rows reach row `from` of it: the owner of that row; `None` when it has
    /// none so far.
    fn next_target(&self, at: usize, from: usize) -> Option<usize> {
        let rows = &self.rows[self.row_starts[at]..self.row_starts[at + 1]];
        rows.get(from).map(|&r| self.owner[r])
    }

    /// Where the rows of supernode `other`, from `from` on, stop being among
    /// the steps of supernode `at`.
    fn reach_end(&self, other: usize, from: usize, at: usize) -> usize {
        let rows = &self.rows[self.row_starts[other]..self.row_starts[other + 1]];
        let end = self.firsts[at + 1];
        from + rows[from..].partition_point(|&r| r < end)
    }

    /// [`Schedule`], worked out for `threads` threads: the supernodes' tree,
    /// cut where a subtree's work is at most a quarter of a thread's share.
    #[cfg(feature = "rayon")]
    fn schedule(&self, threads: usize) -> &Schedule {
        self.schedule.get_or_init(|| {
            let supernodes = self.firsts.len() - 1;
            let updates = waiting_lists(self);
            let mut parent = vec![usize::MAX; supernodes];
            let mut work = vec![0.0_f64; supernodes];
            for at in 0..supernodes {
                let width = self.firsts[at + 1] - self.firsts[at];
                let length = self.row_starts[at + 1] - self.row_starts[at];
                work[at] = (width * length * length) as f64;
                if let Some(target) = self.next_target(at, width) {
                    parent[at] = target;
                }
            }
            // The work of each subtree; a parent is after its children.
            let mut subtree = work.clone();
            for at in 0..supernodes {
                if parent[at] != usize::MAX {
                    subtree[parent[at]] += subtree[at];
                }
            }
            let total: f64 = work.iter().sum();
            let limit = total / (4.0 * threads.max(1) as f64);
            let mut children = vec![Vec::new(); supernodes];
            let mut roots = Vec::new();
            for at in 0..supernodes {
                match parent[at] {
                    usize::MAX => roots.push(at),
                    p => children[p].push(at),
                }
            }
            // From the roots down: a subtree within the limit is a task, a
            // supernode above it is of the rest.
            let (mut tasks, mut rest) = (Vec::new(), Vec::new());
            let mut stack = roots;
            while let Some(at) = stack.pop() {
                if subtree[at] <= limit {
                    let mut members = Vec::new();
                    let mut below = vec![at];
                    while let Some(m) = below.pop() {
                        members.push(m);
                        below.extend(children[m].iter().copied());
                    }
                    members.sort_unstable();
                    tasks.push(members);
                } else {
                    rest.push(at);
                    stack.extend(children[at].iter().copied());
                }
            }
            rest.sort_unstable();
            tasks.sort_by_key(|t| std::cmp::Reverse(t.len()));
            Schedule {
                updates,
                tasks,
                rest,
                work: total,
            }
        })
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
        self.below
    }
}

/// Above this much work ([`Schedule::work`]) a factorisation is shared out
/// among threads. Measured on grids of points held by distances (24
/// threads), one supernode after another against shared out: 5000
/// parameters (work 1.1e7) 1.8 ms against 3.6, 12 800 (5.6e7) 7.0 against
/// 10.3, 45 000 (4.4e8) 49 against 41, 125 000 (2.4e9) 618 against 207.
/// Three quarters of the work is in the supernodes above the subtrees, and
/// a factorisation of a few milliseconds is cut too fine to gain from
/// threads.
#[cfg(feature = "rayon")]
const SHARED_WORK: f64 = 2.0e8;

/// Above this many multiplications of what it takes from those before it, a
/// supernode above the subtrees has its columns worked out side by side.
#[cfg(feature = "rayon")]
const SHARED_COLUMNS_WORK: f64 = 2.0e5;

/// What a supernode's arithmetic works in: per step, its place among the
/// rows of the supernode at hand; sums over the columns of one before it;
/// a dense column of all the steps. Left as it was found, but for `local`.
struct Scratch {
    local: Vec<usize>,
    sums: Vec<f64>,
    dense: Vec<f64>,
}

impl Scratch {
    /// Large enough for `s`: grown where it is not (what it holds is left
    /// as it was found, so nothing else needs clearing).
    #[cfg(feature = "rayon")]
    fn fit(&mut self, s: &Symbolic) {
        let n = s.order.len();
        if self.local.len() < n {
            self.local.resize(n, 0);
            self.dense.resize(n, 0.0);
        }
        let supernodes = s.firsts.len() - 1;
        let longest = (0..supernodes).map(|at| s.row_starts[at + 1] - s.row_starts[at]);
        let longest = longest.max().unwrap_or(0);
        if self.sums.len() < longest {
            self.sums.resize(longest, 0.0);
        }
    }

    fn new(s: &Symbolic) -> Self {
        let supernodes = s.firsts.len() - 1;
        let longest = (0..supernodes).map(|at| s.row_starts[at + 1] - s.row_starts[at]);
        Self {
            local: vec![0usize; s.order.len()],
            sums: vec![0.0_f64; longest.max().unwrap_or(0)],
            dense: vec![0.0_f64; s.order.len()],
        }
    }
}

/// Per supernode, those before it that take something from its columns,
/// each with where its rows reach this one's steps, in the order the
/// factorisation supernode after supernode takes them: each waits for one
/// supernode at a time, in a list of that one's, the last to come first;
/// once it has given to one it goes on to the next it has rows in.
#[cfg(feature = "rayon")]
fn waiting_lists(s: &Symbolic) -> Vec<Vec<(usize, usize)>> {
    const NONE: usize = usize::MAX;
    let supernodes = s.firsts.len() - 1;
    let mut first_waiting = vec![NONE; supernodes];
    let mut next_waiting = vec![NONE; supernodes];
    let mut reach = vec![0usize; supernodes];
    let mut lists = vec![Vec::new(); supernodes];
    for at in 0..supernodes {
        let mut other = std::mem::replace(&mut first_waiting[at], NONE);
        while other != NONE {
            lists[at].push((other, reach[other]));
            other = next_waiting[other];
        }
        let width = s.firsts[at + 1] - s.firsts[at];
        for k in 0..lists[at].len() {
            let (other, from) = lists[at][k];
            let to = if width == 1 {
                from + 1
            } else {
                s.reach_end(other, from, at)
            };
            if let Some(target) = s.next_target(other, to) {
                (reach[other], next_waiting[other]) = (to, first_waiting[target]);
                first_waiting[target] = other;
            }
        }
        if let Some(target) = s.next_target(at, width) {
            (reach[at], next_waiting[at]) = (width, first_waiting[target]);
            first_waiting[target] = at;
        }
    }
    lists
}

/// `JᵀJ + λI = L Lᵀ`, with the rows and columns taken in the order of a
/// [`Symbolic`].
pub(crate) struct Cholesky<'s> {
    symbolic: std::borrow::Cow<'s, Symbolic>,
    /// The factor, block by block of the supernodes, the diagonal included.
    values: Vec<f64>,
}

impl Cholesky<'static> {
    /// [`Cholesky::factor`] of a `j` whose pattern is made for it alone.
    pub(crate) fn of(j: &SparseJacobian, lambda: f64) -> Option<Self> {
        let symbolic = Symbolic::of(j);
        let values = Cholesky::arithmetic(&symbolic, j, lambda)?;
        Some(Self {
            symbolic: std::borrow::Cow::Owned(symbolic),
            values,
        })
    }
}

impl<'s> Cholesky<'s> {
    /// Factor `JᵀJ + λI` for a `j` of the pattern `symbolic` was made for;
    /// `None` when a pivot is not a positive, finite number.
    pub(crate) fn factor(symbolic: &'s Symbolic, j: &SparseJacobian, lambda: f64) -> Option<Self> {
        let values = Self::arithmetic(symbolic, j, lambda)?;
        Some(Self {
            symbolic: std::borrow::Cow::Borrowed(symbolic),
            values,
        })
    }

    /// The values of [`Cholesky::factor`], supernode after supernode,
    /// left-looking: a supernode's columns of `JᵀJ + λI`, less what each
    /// supernode before it that has rows among its steps takes away (summed
    /// over that supernode's columns before it is taken), then its own
    /// columns one after the other ([`Cholesky::supernode`]). A large one
    /// is shared out among the threads of the build that has them (C-09):
    /// subtrees of the supernodes' tree side by side, then the rest; each
    /// supernode takes from the others in the order it would one after the
    /// other, so the factor is the same to the last bit whatever the number
    /// of threads.
    fn arithmetic(s: &Symbolic, j: &SparseJacobian, lambda: f64) -> Option<Vec<f64>> {
        debug_assert!(s.fits(j), "a Jacobian of another pattern");
        let a = Self::normal(s, j, lambda);
        #[cfg(feature = "rayon")]
        {
            let threads = rayon::current_num_threads();
            if threads > 1 && Self::rough_work(s) >= SHARED_WORK {
                return Self::shared(s, &a, threads);
            }
        }
        Self::in_turn(s, &a)
    }

    /// The lower triangle of `JᵀJ + λI`, by columns as `a_rows` has it.
    fn normal(s: &Symbolic, j: &SparseJacobian, lambda: f64) -> Vec<f64> {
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
        a
    }

    /// The work of factoring by `s`, as [`Schedule::work`] counts it,
    /// without the schedule.
    #[cfg(feature = "rayon")]
    fn rough_work(s: &Symbolic) -> f64 {
        if let Some(schedule) = s.schedule.get() {
            return schedule.work;
        }
        (0..s.firsts.len() - 1)
            .map(|at| {
                let width = s.firsts[at + 1] - s.firsts[at];
                let length = s.row_starts[at + 1] - s.row_starts[at];
                (width * length * length) as f64
            })
            .sum()
    }

    /// The supernodes one after the other, each waiting for those before it
    /// in a list of its own (see [`waiting_lists`]).
    fn in_turn(s: &Symbolic, a: &[f64]) -> Option<Vec<f64>> {
        let n = s.order.len();
        let supernodes = s.firsts.len() - 1;
        let mut values = vec![0.0_f64; s.value_starts[supernodes]];
        let mut scratch = Scratch::new(s);
        const NONE: usize = usize::MAX;
        let mut first_waiting = vec![NONE; supernodes];
        let mut next_waiting = vec![NONE; supernodes];
        let mut reach = vec![0usize; supernodes];
        let mut list: Vec<(usize, usize)> = Vec::new();
        debug_assert!(scratch.dense.len() == n);
        for at in 0..supernodes {
            list.clear();
            let mut other = std::mem::replace(&mut first_waiting[at], NONE);
            while other != NONE {
                list.push((other, reach[other]));
                other = next_waiting[other];
            }
            {
                let (before, block) = values.split_at_mut(s.value_starts[at]);
                let block = &mut block[..s.value_starts[at + 1] - s.value_starts[at]];
                let theirs =
                    |other: usize| &before[s.value_starts[other]..s.value_starts[other + 1]];
                Self::supernode(s, at, a, &list, block, &theirs, &mut scratch)?;
            }
            // Each goes on to wait for the next it has rows in; then this one.
            let width = s.firsts[at + 1] - s.firsts[at];
            for &(other, from) in &list {
                let to = if width == 1 {
                    from + 1
                } else {
                    s.reach_end(other, from, at)
                };
                if let Some(target) = s.next_target(other, to) {
                    (reach[other], next_waiting[other]) = (to, first_waiting[target]);
                    first_waiting[target] = other;
                }
            }
            if let Some(target) = s.next_target(at, width) {
                (reach[at], next_waiting[at]) = (width, first_waiting[target]);
                first_waiting[target] = at;
            }
        }
        Some(values)
    }

    /// The supernodes shared out among `threads` threads by the schedule:
    /// its tasks side by side, each supernode's block made once and kept,
    /// then the rest in turn.
    #[cfg(feature = "rayon")]
    fn shared(s: &Symbolic, a: &[f64], threads: usize) -> Option<Vec<f64>> {
        use rayon::prelude::*;
        use std::sync::OnceLock;
        let schedule = s.schedule(threads);
        let supernodes = s.firsts.len() - 1;
        let blocks: Vec<OnceLock<Vec<f64>>> = (0..supernodes).map(|_| OnceLock::new()).collect();
        let make = |at: usize, scratch: &mut Scratch| -> Option<()> {
            let mut block = vec![0.0_f64; s.value_starts[at + 1] - s.value_starts[at]];
            let theirs = |other: usize| blocks[other].get().expect("made before").as_slice();
            Self::supernode(
                s,
                at,
                a,
                &schedule.updates[at],
                &mut block,
                &theirs,
                scratch,
            )?;
            blocks[at].set(block).expect("made once");
            Some(())
        };
        // Each thread keeps its scratch from one factorisation to the next.
        thread_local! {
            static SCRATCH: std::cell::RefCell<Option<Scratch>> = const { std::cell::RefCell::new(None) };
        }
        let done = schedule.tasks.par_iter().try_for_each(|task| {
            SCRATCH.with(|cell| {
                let mut kept = cell.borrow_mut();
                let scratch = kept.get_or_insert_with(|| Scratch::new(s));
                scratch.fit(s);
                task.iter().try_for_each(|&at| make(at, scratch))
            })
        });
        done?;
        let mut scratch = Scratch::new(s);
        for &at in &schedule.rest {
            let mut block = vec![0.0_f64; s.value_starts[at + 1] - s.value_starts[at]];
            let theirs = |other: usize| blocks[other].get().expect("made before").as_slice();
            let updates = &schedule.updates[at];
            if Self::update_work(s, at, updates) >= SHARED_COLUMNS_WORK {
                Self::supernode_shared(s, at, a, updates, &mut block, &theirs, &mut scratch)?;
            } else {
                Self::supernode(s, at, a, updates, &mut block, &theirs, &mut scratch)?;
            }
            blocks[at].set(block).expect("made once");
        }
        let mut values = Vec::with_capacity(s.value_starts[supernodes]);
        for block in blocks {
            values.extend_from_slice(&block.into_inner().expect("every supernode"));
        }
        Some(values)
    }

    /// What supernode `at` takes from `updates`, in multiplications.
    #[cfg(feature = "rayon")]
    fn update_work(s: &Symbolic, at: usize, updates: &[(usize, usize)]) -> f64 {
        let end = s.firsts[at + 1];
        (updates.iter())
            .map(|&(other, from)| {
                let their_rows = &s.rows[s.row_starts[other]..s.row_starts[other + 1]];
                let their_width = s.firsts[other + 1] - s.firsts[other];
                let to = from + their_rows[from..].partition_point(|&r| r < end);
                (from..to)
                    .map(|c| (their_width * (their_rows.len() - c)) as f64)
                    .sum::<f64>()
            })
            .sum()
    }

    /// [`Cholesky::supernode`] of a supernode of more than one column, what
    /// it takes from those before it worked out for its columns side by side:
    /// each column takes from them in the order it would one after the
    /// other, and nothing but it writes to it, so the block is the same to
    /// the last bit.
    #[cfg(feature = "rayon")]
    fn supernode_shared<'b>(
        s: &Symbolic,
        at: usize,
        a: &[f64],
        updates: &[(usize, usize)],
        block: &mut [f64],
        theirs: &(dyn Fn(usize) -> &'b [f64] + Sync),
        scratch: &mut Scratch,
    ) -> Option<()> {
        use rayon::prelude::*;
        let (first, end) = (s.firsts[at], s.firsts[at + 1]);
        let width = end - first;
        if width == 1 {
            return Self::supernode(s, at, a, updates, block, theirs, scratch);
        }
        let rows = &s.rows[s.row_starts[at]..s.row_starts[at + 1]];
        let length = rows.len();
        let local = &mut scratch.local;
        rows.iter().enumerate().for_each(|(i, &r)| local[r] = i);
        for k in first..end {
            let column = &mut block[(k - first) * length..];
            for p in s.a_starts[k]..s.a_starts[k + 1] {
                column[local[s.a_rows[p]]] = a[p];
            }
        }
        // Per column, what each of those before it gives it: which of them
        // (by its place among the updates) and at which of its rows.
        let mut gives: Vec<Vec<(usize, usize)>> = vec![Vec::new(); width];
        for (u, &(other, from)) in updates.iter().enumerate() {
            let their_rows = &s.rows[s.row_starts[other]..s.row_starts[other + 1]];
            let to = from + their_rows[from..].partition_point(|&r| r < end);
            for (c, &r) in their_rows.iter().enumerate().take(to).skip(from) {
                gives[r - first].push((u, c));
            }
        }
        let local: &[usize] = local;
        let longest = scratch.sums.len();
        thread_local! {
            static SUMS: std::cell::RefCell<Vec<f64>> = const { std::cell::RefCell::new(Vec::new()) };
        }
        block
            .par_chunks_mut(length)
            .zip(&gives)
            .for_each(|(target, given)| {
                SUMS.with(|cell| {
                    let mut sums = cell.borrow_mut();
                    if sums.len() < longest {
                        sums.resize(longest, 0.0);
                    }
                    for &(u, c) in given {
                        let other = updates[u].0;
                        let their_rows = &s.rows[s.row_starts[other]..s.row_starts[other + 1]];
                        let their_block = theirs(other);
                        let their_width = s.firsts[other + 1] - s.firsts[other];
                        let their_length = their_rows.len();
                        if their_width == 1 {
                            let l_c = their_block[c];
                            for (&r, l_i) in their_rows[c..].iter().zip(&their_block[c..]) {
                                target[local[r]] -= l_i * l_c;
                            }
                            continue;
                        }
                        let sums = &mut sums[c..their_length];
                        for t in 0..their_width {
                            let column = &their_block[t * their_length..(t + 1) * their_length];
                            let l_ct = column[c];
                            for (sum, l_it) in sums.iter_mut().zip(&column[c..]) {
                                *sum += l_it * l_ct;
                            }
                        }
                        for (&r, sum) in their_rows[c..].iter().zip(sums.iter_mut()) {
                            target[local[r]] -= *sum;
                            *sum = 0.0;
                        }
                    }
                });
            });
        Self::own_columns(block, width, length)
    }

    /// The block of supernode `at`: its columns of `JᵀJ + λI` (`a`), less
    /// what each of `updates` (a supernode before it, and where its rows
    /// reach this one's steps) takes away, in that order, then its own
    /// columns one after the other. `theirs` gives the block of each of
    /// those. `None` when a pivot is not a positive, finite number.
    fn supernode<'b>(
        s: &Symbolic,
        at: usize,
        a: &[f64],
        updates: &[(usize, usize)],
        block: &mut [f64],
        theirs: &dyn Fn(usize) -> &'b [f64],
        scratch: &mut Scratch,
    ) -> Option<()> {
        let (first, end) = (s.firsts[at], s.firsts[at + 1]);
        let width = end - first;
        let rows = &s.rows[s.row_starts[at]..s.row_starts[at + 1]];
        let length = rows.len();
        let Scratch { local, sums, dense } = scratch;
        // A column of one by itself is gathered in a dense column of all the
        // steps, as a factorisation column by column does: what it takes
        // from those before it goes straight to its row.
        if width == 1 {
            for p in s.a_starts[first]..s.a_starts[first + 1] {
                dense[s.a_rows[p]] = a[p];
            }
            for &(other, c) in updates {
                let their_rows = &s.rows[s.row_starts[other]..s.row_starts[other + 1]];
                let their_block = theirs(other);
                let their_width = s.firsts[other + 1] - s.firsts[other];
                let their_length = their_rows.len();
                debug_assert_eq!(their_rows[c], first);
                if their_width == 1 {
                    let l_c = their_block[c];
                    for (&r, l_i) in their_rows[c..].iter().zip(&their_block[c..]) {
                        dense[r] -= l_i * l_c;
                    }
                } else {
                    let sums = &mut sums[c..their_length];
                    for t in 0..their_width {
                        let column = &their_block[t * their_length..(t + 1) * their_length];
                        let l_ct = column[c];
                        for (sum, l_it) in sums.iter_mut().zip(&column[c..]) {
                            *sum += l_it * l_ct;
                        }
                    }
                    for (&r, sum) in their_rows[c..].iter().zip(sums.iter_mut()) {
                        dense[r] -= *sum;
                        *sum = 0.0;
                    }
                }
            }
            let pivot = dense[first];
            dense[first] = 0.0;
            if !(pivot > 0.0 && pivot.is_finite()) {
                for &r in &rows[1..] {
                    dense[r] = 0.0;
                }
                return None;
            }
            let d = pivot.sqrt();
            block[0] = d;
            for (l, &r) in block[1..].iter_mut().zip(&rows[1..]) {
                *l = dense[r] / d;
                dense[r] = 0.0;
            }
            return Some(());
        }
        rows.iter().enumerate().for_each(|(i, &r)| local[r] = i);
        for k in first..end {
            let column = &mut block[(k - first) * length..];
            for p in s.a_starts[k]..s.a_starts[k + 1] {
                column[local[s.a_rows[p]]] = a[p];
            }
        }
        for &(other, from) in updates {
            let their_rows = &s.rows[s.row_starts[other]..s.row_starts[other + 1]];
            let their_block = theirs(other);
            let their_width = s.firsts[other + 1] - s.firsts[other];
            let their_length = their_rows.len();
            let to = from + their_rows[from..].partition_point(|&r| r < end);
            for c in from..to {
                let target = &mut block[(their_rows[c] - first) * length..];
                if their_width == 1 {
                    let l_c = their_block[c];
                    for (&r, l_i) in their_rows[c..].iter().zip(&their_block[c..]) {
                        target[local[r]] -= l_i * l_c;
                    }
                    continue;
                }
                let sums = &mut sums[c..their_length];
                for t in 0..their_width {
                    let column = &their_block[t * their_length..(t + 1) * their_length];
                    let l_ct = column[c];
                    for (sum, l_it) in sums.iter_mut().zip(&column[c..]) {
                        *sum += l_it * l_ct;
                    }
                }
                for (&r, sum) in their_rows[c..].iter().zip(sums.iter_mut()) {
                    debug_assert_eq!(rows[local[r]], r);
                    target[local[r]] -= *sum;
                    *sum = 0.0;
                }
            }
        }
        Self::own_columns(block, width, length)
    }

    /// A supernode's own columns, one after the other, once all it takes
    /// from those before it is taken: each less what the columns before it
    /// in the block take, then divided by the root of its pivot. `None` when
    /// a pivot is not a positive, finite number.
    fn own_columns(block: &mut [f64], width: usize, length: usize) -> Option<()> {
        for c in 0..width {
            let (done, rest) = block.split_at_mut(c * length);
            let column = &mut rest[..length];
            for t in 0..c {
                let earlier = &done[t * length..(t + 1) * length];
                let l_ct = earlier[c];
                for (x, l_it) in column[c..].iter_mut().zip(&earlier[c..]) {
                    *x -= l_it * l_ct;
                }
            }
            let pivot = column[c];
            if !(pivot > 0.0 && pivot.is_finite()) {
                return None;
            }
            let d = pivot.sqrt();
            column[c] = d;
            column[c + 1..].iter_mut().for_each(|x| *x /= d);
        }
        Some(())
    }

    /// Solve `(JᵀJ + λI) x = b`.
    pub(crate) fn solve(&self, b: &[f64]) -> Vec<f64> {
        let s = &*self.symbolic;
        let n = s.order.len();
        let mut y: Vec<f64> = s.order.iter().map(|&c| b[c]).collect();
        // L z = y, then Lᵀ w = z, in place, column by column: each is its
        // diagonal, then the rows below it.
        let column = |k: usize| {
            let (d, from, to) = (s.diagonal_at[k], s.rows_at[k], s.rows_end[k]);
            (&s.rows[from + 1..to], &self.values[d..d + (to - from)])
        };
        for k in 0..n {
            let (rows, values) = column(k);
            let z = y[k] / values[0];
            y[k] = z;
            for (&i, l_ik) in rows.iter().zip(&values[1..]) {
                y[i] -= l_ik * z;
            }
        }
        for k in (0..n).rev() {
            let (rows, values) = column(k);
            let mut sum = y[k];
            for (&i, l_ik) in rows.iter().zip(&values[1..]) {
                sum -= l_ik * y[i];
            }
            y[k] = sum / values[0];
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

    /// The factorisation as it was before it could be shared out among
    /// threads (C-09): the reference the factor is the same as, to the last bit.
    fn arithmetic_before(s: &Symbolic, j: &SparseJacobian, lambda: f64) -> Option<Vec<f64>> {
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

        let supernodes = s.firsts.len() - 1;
        let mut values = vec![0.0_f64; s.value_starts[supernodes]];
        // Per step, its place among the rows of the supernode at hand.
        let mut local = vec![0usize; n];
        // Per supernode, the first of those before it still to take from it,
        // and per supernode that is to take from one, the next with it and
        // where its rows reach that one's steps: each waits for one at a time.
        const NONE: usize = usize::MAX;
        let mut first_waiting = vec![NONE; supernodes];
        let mut next_waiting = vec![NONE; supernodes];
        let mut reach = vec![0usize; supernodes];
        let longest = (0..supernodes).map(|at| s.row_starts[at + 1] - s.row_starts[at]);
        let mut sums = vec![0.0_f64; longest.max().unwrap_or(0)];
        // A column of one by itself is gathered in a dense column of all the
        // steps, as a factorisation column by column does: what it takes
        // from those before it goes straight to its row.
        let mut dense = vec![0.0_f64; n];
        for at in 0..supernodes {
            let (first, end) = (s.firsts[at], s.firsts[at + 1]);
            let width = end - first;
            let rows = &s.rows[s.row_starts[at]..s.row_starts[at + 1]];
            let length = rows.len();
            let (before, block) = values.split_at_mut(s.value_starts[at]);
            let block = &mut block[..length * width];
            if width == 1 {
                for p in s.a_starts[first]..s.a_starts[first + 1] {
                    dense[s.a_rows[p]] = a[p];
                }
                let mut other = std::mem::replace(&mut first_waiting[at], NONE);
                while other != NONE {
                    let after = next_waiting[other];
                    let c = reach[other];
                    let (_, other_end, their_rows, theirs) = supernode_of(s, other, before);
                    let their_width = other_end - s.firsts[other];
                    let their_length = their_rows.len();
                    debug_assert_eq!(their_rows[c], first);
                    if their_width == 1 {
                        let l_c = theirs[c];
                        for (&r, l_i) in their_rows[c..].iter().zip(&theirs[c..]) {
                            dense[r] -= l_i * l_c;
                        }
                    } else {
                        let sums = &mut sums[c..their_length];
                        for t in 0..their_width {
                            let column = &theirs[t * their_length..(t + 1) * their_length];
                            let l_ct = column[c];
                            for (sum, l_it) in sums.iter_mut().zip(&column[c..]) {
                                *sum += l_it * l_ct;
                            }
                        }
                        for (&r, sum) in their_rows[c..].iter().zip(sums.iter_mut()) {
                            dense[r] -= *sum;
                            *sum = 0.0;
                        }
                    }
                    if c + 1 < their_length {
                        let target = s.owner[their_rows[c + 1]];
                        (reach[other], next_waiting[other]) = (c + 1, first_waiting[target]);
                        first_waiting[target] = other;
                    }
                    other = after;
                }
                let pivot = dense[first];
                dense[first] = 0.0;
                if !(pivot > 0.0 && pivot.is_finite()) {
                    return None;
                }
                let d = pivot.sqrt();
                block[0] = d;
                for (l, &r) in block[1..].iter_mut().zip(&rows[1..]) {
                    *l = dense[r] / d;
                    dense[r] = 0.0;
                }
                if length > 1 {
                    let target = s.owner[rows[1]];
                    (reach[at], next_waiting[at]) = (1, first_waiting[target]);
                    first_waiting[target] = at;
                }
                continue;
            }
            rows.iter().enumerate().for_each(|(i, &r)| local[r] = i);
            for k in first..end {
                let column = &mut block[(k - first) * length..];
                for p in s.a_starts[k]..s.a_starts[k + 1] {
                    column[local[s.a_rows[p]]] = a[p];
                }
            }
            let mut other = std::mem::replace(&mut first_waiting[at], NONE);
            while other != NONE {
                let after = next_waiting[other];
                let from = reach[other];
                let (_, other_end, their_rows, theirs) = supernode_of(s, other, before);
                let their_width = other_end - s.firsts[other];
                let their_length = their_rows.len();
                let to = from + their_rows[from..].partition_point(|&r| r < end);
                for c in from..to {
                    let target = &mut block[(their_rows[c] - first) * length..];
                    if their_width == 1 {
                        let l_c = theirs[c];
                        for (&r, l_i) in their_rows[c..].iter().zip(&theirs[c..]) {
                            target[local[r]] -= l_i * l_c;
                        }
                        continue;
                    }
                    let sums = &mut sums[c..their_length];
                    for t in 0..their_width {
                        let column = &theirs[t * their_length..(t + 1) * their_length];
                        let l_ct = column[c];
                        for (sum, l_it) in sums.iter_mut().zip(&column[c..]) {
                            *sum += l_it * l_ct;
                        }
                    }
                    for (&r, sum) in their_rows[c..].iter().zip(sums.iter_mut()) {
                        debug_assert_eq!(rows[local[r]], r);
                        target[local[r]] -= *sum;
                        *sum = 0.0;
                    }
                }
                if to < their_length {
                    let target = s.owner[their_rows[to]];
                    (reach[other], next_waiting[other]) = (to, first_waiting[target]);
                    first_waiting[target] = other;
                }
                other = after;
            }
            for c in 0..width {
                let (done, rest) = block.split_at_mut(c * length);
                let column = &mut rest[..length];
                for t in 0..c {
                    let earlier = &done[t * length..(t + 1) * length];
                    let l_ct = earlier[c];
                    for (x, l_it) in column[c..].iter_mut().zip(&earlier[c..]) {
                        *x -= l_it * l_ct;
                    }
                }
                let pivot = column[c];
                if !(pivot > 0.0 && pivot.is_finite()) {
                    return None;
                }
                let d = pivot.sqrt();
                column[c] = d;
                column[c + 1..].iter_mut().for_each(|x| *x /= d);
            }
            if width < length {
                let target = s.owner[rows[width]];
                (reach[at], next_waiting[at]) = (width, first_waiting[target]);
                first_waiting[target] = at;
            }
        }
        Some(values)
    }

    /// The steps, rows and block of values of supernode `at`.
    fn supernode_of<'v, 's>(
        s: &'s Symbolic,
        at: usize,
        values: &'v [f64],
    ) -> (usize, usize, &'s [usize], &'v [f64]) {
        let (first, end) = (s.firsts[at], s.firsts[at + 1]);
        let rows = &s.rows[s.row_starts[at]..s.row_starts[at + 1]];
        let block = &values[s.value_starts[at]..s.value_starts[at + 1]];
        (first, end, rows, block)
    }

    /// The grid of `n × n` points held by distances to their neighbours: the
    /// pattern of its Jacobian, its values from a drawing a little off.
    fn grid(n: usize, seed: u64) -> SparseJacobian {
        let mut draw = uniform(seed);
        let mut rows = Vec::new();
        let at = |r: usize, c: usize| 2 * (r * n + c);
        for r in 0..n {
            for c in 0..n {
                let mut pair = |a: usize, b: usize| {
                    let mut cols = vec![a, a + 1, b, b + 1];
                    cols.sort_unstable();
                    rows.push(cols);
                };
                if c + 1 < n {
                    pair(at(r, c), at(r, c + 1));
                }
                if r + 1 < n {
                    pair(at(r, c), at(r + 1, c));
                }
            }
        }
        let mut j = SparseJacobian::from_rows(2 * n * n, &rows);
        for v in j.values_mut() {
            *v = draw() * 2.0 - 1.0;
        }
        j
    }

    /// Supernode after supernode, the factor is what it was before it could
    /// be shared out, to the last bit: on random patterns and on grids.
    #[test]
    fn the_factor_is_as_it_was() {
        let mut cases: Vec<(SparseJacobian, f64)> = vec![(grid(12, 3), 1e-9), (grid(30, 4), 1e-6)];
        for (seed, (rows, n, per_row)) in [(40, 50, 4), (60, 50, 3), (120, 90, 5), (400, 300, 6)]
            .into_iter()
            .enumerate()
        {
            cases.push((random_jacobian(rows, n, per_row, 10 + seed as u64), 1e-7));
        }
        for (k, (j, lambda)) in cases.iter().enumerate() {
            let s = Symbolic::of(j);
            let a = Cholesky::normal(&s, j, *lambda);
            let now = Cholesky::in_turn(&s, &a).expect("a factor");
            let before = arithmetic_before(&s, j, *lambda).expect("a factor");
            assert!(
                now.iter()
                    .zip(&before)
                    .all(|(x, y)| x.to_bits() == y.to_bits()),
                "case {k}"
            );
        }
    }

    /// Shared out among threads, however many, the factor is the same as one
    /// supernode after another, to the last bit; and where a pivot is not a
    /// positive number, both say so.
    #[cfg(feature = "rayon")]
    #[test]
    fn shared_out_the_factor_is_the_same_to_the_last_bit() {
        for (j, lambda) in [
            (grid(50, 7), 1e-9),
            (grid(36, 8), 1e-4),
            (random_jacobian(3000, 2400, 6, 9), 1e-7),
        ] {
            let s = Symbolic::of(&j);
            let a = Cholesky::normal(&s, &j, lambda);
            let alone = Cholesky::in_turn(&s, &a).expect("a factor");
            // Some supernode above the subtrees has its columns side by side.
            let schedule = s.schedule(8);
            let wide = (schedule.rest.iter()).any(|&at| {
                Cholesky::update_work(&s, at, &schedule.updates[at]) >= SHARED_COLUMNS_WORK
            });
            assert!(
                wide || j.n_cols() < 4000,
                "columns side by side are not tried"
            );
            for threads in [2, 3, 8, 24] {
                let pool = rayon::ThreadPoolBuilder::new()
                    .num_threads(threads)
                    .build()
                    .unwrap();
                let shared = pool
                    .install(|| Cholesky::shared(&s, &a, threads))
                    .expect("a factor");
                assert!(
                    shared
                        .iter()
                        .zip(&alone)
                        .all(|(x, y)| x.to_bits() == y.to_bits()),
                    "{threads} threads"
                );
            }
            // As `factor` takes it: shared out where it is large enough.
            let factored = Cholesky::factor(&s, &j, lambda).expect("a factor");
            assert!(factored
                .values
                .iter()
                .zip(&alone)
                .all(|(x, y)| x.to_bits() == y.to_bits()));
        }
        // A pivot of no positive number: no factor either way.
        let mut j = grid(40, 11);
        j.values_mut().fill(f64::NAN);
        let s = Symbolic::of(&j);
        let a = Cholesky::normal(&s, &j, 1e-9);
        assert!(Cholesky::in_turn(&s, &a).is_none());
        assert!(Cholesky::shared(&s, &a, 4).is_none());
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

    /// Columns that always come together, as the six of a body do, make
    /// supernodes as wide as that and wider, and the factor of the blocks
    /// solves what the dense one does.
    #[test]
    fn columns_that_go_together_are_factored_as_blocks() {
        // Bodies of six columns in a ring, each tied to the next by rows on
        // all twelve of their columns, and a few across the ring.
        let (bodies, width) = (30, 6);
        let n = bodies * width;
        let mut draw = uniform(31);
        let columns = |b: usize| (0..width).map(move |k| (b % bodies) * width + k);
        let mut rows: Vec<Vec<usize>> = Vec::new();
        for b in 0..bodies {
            for _ in 0..4 {
                let mut row: Vec<usize> = columns(b).chain(columns(b + 1)).collect();
                row.sort_unstable();
                rows.push(row);
            }
        }
        for b in [0, 7, 15] {
            let mut row: Vec<usize> = columns(b).chain(columns(b + 12)).collect();
            row.sort_unstable();
            rows.push(row);
        }
        let mut j = SparseJacobian::from_rows(n, &rows);
        j.values_mut()
            .iter_mut()
            .for_each(|v| *v = draw() * 2.0 - 1.0);
        let symbolic = Symbolic::of(&j);
        let widest = symbolic.firsts.windows(2).map(|w| w[1] - w[0]).max();
        assert!(widest >= Some(width), "{widest:?}");
        assert!(symbolic.firsts.len() - 1 <= n / width);
        let lambda = 1e-6;
        let factors = Cholesky::factor(&symbolic, &j, lambda).unwrap();
        let lu = LuFactors::factor(Square::from_rows(&dense_normal(&j, lambda))).unwrap();
        let b: Vec<f64> = (0..n).map(|_| draw() - 0.5).collect();
        let (x, reference) = (factors.solve(&b), lu.solve(&mut b.clone()));
        let scale = reference.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        let worst = x
            .iter()
            .zip(&reference)
            .map(|(p, q)| (p - q).abs())
            .fold(0.0, f64::max);
        assert!(worst <= 1e-8 * scale, "{worst:.3e} of {scale:.3e}");
    }

    /// The quotient-graph order takes the two coordinates of a point as
    /// one, and on a grid of points held by distances it fills in no more
    /// than the elimination graph's order did.
    #[test]
    fn the_quotient_graph_order_fills_no_more_than_the_explicit_one() {
        let side = 12;
        let at = |r: usize, c: usize| 2 * (r * side + c);
        let mut rows: Vec<Vec<usize>> = Vec::new();
        for r in 0..side {
            for c in 0..side {
                for (r2, c2) in [(r, c + 1), (r + 1, c)] {
                    if r2 < side && c2 < side {
                        let (a, b) = (at(r, c), at(r2, c2));
                        rows.push(vec![a, a + 1, b, b + 1]);
                    }
                }
            }
        }
        let n = 2 * side * side;
        let adjacent = neighbours(n, rows.iter().map(|r| r.iter().copied()));
        let order = minimum_degree(&adjacent);
        let mut sorted = order.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, (0..n).collect::<Vec<_>>());
        // The two coordinates of each point are taken one after the other.
        let step = steps(&order);
        assert!((0..n / 2).all(|p| step[2 * p].abs_diff(step[2 * p + 1]) == 1));
        let fill: usize = factor_patterns(&adjacent, &order, &step)
            .iter()
            .map(Vec::len)
            .sum();
        let (_, explicit) = explicit_minimum_degree(adjacent.clone());
        let explicit: usize = explicit.iter().map(Vec::len).sum();
        assert!(fill <= explicit, "{fill} {explicit}");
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
