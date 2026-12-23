//! What makes a B-spline of its control points: degree, knots, weights.
//!
//! The control points of a spline are parameters of the sketch; a solve
//! moves them. What is here is data that comes with them and stays as it
//! is: a [`Spline`] says, for a parameter `t`, how much of each control
//! point there is in the point of the curve at `t`.

use glam::DVec2;

/// The degree, the knots and the weights of a B-spline in a sketch (see
/// [`crate::Sketch::add_nurbs`]).
///
/// With `n` control points `Pᵢ` the curve is
///
/// ```text
/// C(t) = Σ wᵢ Nᵢ(t) Pᵢ / Σ wᵢ Nᵢ(t)
/// ```
///
/// over the B-spline functions `Nᵢ` of that degree on the knots, for `t`
/// from the knot at `degree` to the one at `n`. Before and after that the
/// curve goes on as the polynomial its first and its last piece are.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct Spline {
    /// The degree of its pieces: 1 is a chain of lines, 3 the usual one.
    pub degree: usize,
    /// The knots, in ascending order, each as often as it counts: one more
    /// than there are control points plus the degree.
    pub knots: Vec<f64>,
    /// The weight of each control point, all positive; empty when they are
    /// all the same.
    #[cfg_attr(feature = "serde", serde(default))]
    pub weights: Vec<f64>,
}

/// The control points stored in the parameters `p` of a spline.
pub(crate) fn control_points(p: &[f64]) -> impl Iterator<Item = DVec2> + '_ {
    (0..p.len() / 2).map(|i| DVec2::new(p[2 * i], p[2 * i + 1]))
}

/// How much of one control point there is at a parameter, and the first
/// four derivatives of that.
pub(crate) type Share = [f64; 5];

impl Spline {
    /// The spline of `degree` over `count` control points that starts at the
    /// first and ends at the last of them, running from `t = 0` to `t = 1` in
    /// pieces that take equally long. (With one control point more than the
    /// degree there is one piece, a Bézier curve.)
    ///
    /// # Panics
    ///
    /// If the degree is zero or there are too few control points for it.
    pub fn clamped(degree: usize, count: usize) -> Self {
        assert!(
            degree > 0 && count > degree,
            "a spline of degree {degree} over {count} control points"
        );
        let pieces = count - degree;
        let inner = (0..=pieces).map(|k| k as f64 / pieces as f64);
        let mut knots = vec![0.0; degree];
        knots.extend(inner);
        knots.extend(vec![1.0; degree]);
        Self {
            degree,
            knots,
            weights: Vec::new(),
        }
    }

    /// What is wrong with it over `count` control points, to follow "the
    /// spline …", if anything.
    pub fn defect(&self, count: usize) -> Option<&'static str> {
        let (p, u) = (self.degree, &self.knots);
        if p == 0 || count <= p {
            return Some("needs a degree of at least one, and more control points than that");
        }
        if u.len() != count + p + 1 {
            return Some("needs one knot more than its control points and its degree");
        }
        if !u.windows(2).all(|w| w[0] <= w[1]) || !u.iter().all(|k| k.is_finite()) {
            return Some("needs its knots finite and in ascending order");
        }
        if !(0..count).all(|i| u[i] < u[i + p + 1]) {
            return Some("has a knot too often: a control point is in no piece of it");
        }
        if !(self.weights.is_empty() || self.weights.len() == count)
            || !self.weights.iter().all(|w| w.is_finite() && *w > 0.0)
        {
            return Some("needs a positive weight for each control point, or none");
        }
        None
    }

    /// How many control points it is over.
    pub fn count(&self) -> usize {
        self.knots.len().saturating_sub(self.degree + 1)
    }

    /// The parameters it starts and ends at.
    pub(crate) fn ends(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.count()])
    }

    /// The parameters its pieces start and end at, ascending.
    pub(crate) fn breaks(&self) -> Vec<f64> {
        let mut breaks = self.knots[self.degree..=self.count()].to_vec();
        breaks.dedup();
        breaks
    }

    /// Whether the curve starts at its first control point, or
    /// (`at_end`) ends at its last.
    pub(crate) fn is_clamped(&self, at_end: bool) -> bool {
        let (p, n) = (self.degree, self.count());
        if at_end {
            self.knots[n] == self.knots[n + p - 1]
        } else {
            self.knots[1] == self.knots[p]
        }
    }

    /// The share of each control point in the point at `t`, those that have
    /// one: the index of the first, and theirs in order.
    pub(crate) fn shares(&self, t: f64) -> (usize, Vec<Share>) {
        let (p, n, u) = (self.degree, self.count(), &self.knots);
        // The piece `t` is in: the last one that starts at or before it and
        // has a length, so that the end of the curve is in its last piece.
        let end = u[n];
        let piece = (p..n)
            .rev()
            .find(|&k| u[k] <= t && u[k] < end)
            .unwrap_or_else(|| (p..n).find(|&k| u[k + 1] > u[p]).unwrap_or(p));
        // The functions of every degree up to this one, each from the one
        // below, in the first column; and from those of degree `p − k`, in
        // the column for it, the `k`-th derivatives.
        let mut shares = vec![[0.0; 5]; p + 1];
        shares[0][0] = 1.0;
        for q in 0..=p {
            let order = p - q;
            if (1..5).contains(&order) {
                shares.iter_mut().for_each(|share| share[order] = share[0]);
                for degree in q + 1..=p {
                    let by = degree as f64;
                    self.raise(piece, degree, &mut shares, order, |_, _| (-by, by));
                }
            }
            if q < p {
                self.raise(piece, q + 1, &mut shares, 0, |lo, hi| (hi - t, t - lo));
            }
        }
        if !self.weights.is_empty() {
            let weights = &self.weights[piece - p..=piece];
            make_rational(&mut shares, weights);
        }
        (piece - p, shares)
    }

    /// From the functions of one degree less than `degree` on `piece`, in
    /// `column`, to those of that degree or to the derivatives of them: each
    /// goes into two, by what `split` makes of the knots it is over. (The
    /// piece is between those, so they are apart.)
    fn raise(
        &self,
        piece: usize,
        degree: usize,
        shares: &mut [Share],
        column: usize,
        split: impl Fn(f64, f64) -> (f64, f64),
    ) {
        for k in (0..degree).rev() {
            let start = piece + 1 - degree + k;
            let (lo, hi) = (self.knots[start], self.knots[start + degree]);
            let part = shares[k][column] / (hi - lo);
            let (left, right) = split(lo, hi);
            shares[k][column] = left * part;
            shares[k + 1][column] += right * part;
        }
    }
}

/// The shares of weighted control points: `w N / Σ w N`, and its derivatives
/// by the quotient rule.
fn make_rational(shares: &mut [Share], weights: &[f64]) {
    let mut whole = [0.0; 5];
    for (share, w) in shares.iter_mut().zip(weights) {
        for (part, of_all) in share.iter_mut().zip(&mut whole) {
            *part *= w;
            *of_all += *part;
        }
    }
    let [w, w1, w2, w3, w4] = whole;
    for share in shares {
        let [a, a1, a2, a3, a4] = *share;
        let r = a / w;
        let r1 = (a1 - w1 * r) / w;
        let r2 = (a2 - 2.0 * w1 * r1 - w2 * r) / w;
        let r3 = (a3 - 3.0 * w1 * r2 - 3.0 * w2 * r1 - w3 * r) / w;
        let r4 = (a4 - 4.0 * w1 * r3 - 6.0 * w2 * r2 - 4.0 * w3 * r1 - w4 * r) / w;
        *share = [r, r1, r2, r3, r4];
    }
}

/// A spline through points, as [`Spline::through`] works it out.
#[derive(Debug, Clone, PartialEq)]
pub struct SplineThrough {
    /// Its degree and knots; no weights.
    pub spline: Spline,
    /// Its control points: one for each point, and one more for each
    /// derivative given.
    pub control_points: Vec<DVec2>,
    /// The parameter it passes each point at, in their order: 0 at the
    /// first, 1 at the last, and in between as far along as the chords from
    /// point to point so far are of all of them.
    pub parameters: Vec<f64>,
}

impl Spline {
    /// The spline of `degree` that passes through `points` in order: global
    /// interpolation, as in Piegl and Tiller's *The NURBS Book* (§9.2.1,
    /// and §9.2.2 for derivatives), with one control point for each point
    /// and one more for each derivative given.
    ///
    /// It passes the points at parameters as far apart as the chords between
    /// them ([`SplineThrough::parameters`]), and its knots are averages of
    /// those (one where a derivative is given counting twice), which makes
    /// the system one there is an answer to. `derivatives` is empty, or has
    /// for each point the derivative the curve is to have there, with
    /// respect to its parameter, or `None`: a derivative as long as all the
    /// chords together is as fast as the curve goes on average.
    ///
    /// ```
    /// use gcs::Spline;
    /// use glam::DVec2;
    ///
    /// // A cubic through two points, leaving each as it is told: a Bézier
    /// // curve whose inner control points are a third of the way along those.
    /// let ends = [DVec2::new(0.0, 0.0), DVec2::new(4.0, 0.0)];
    /// let leave = [Some(DVec2::new(0.0, 6.0)), Some(DVec2::new(0.0, -6.0))];
    /// let s = Spline::through(3, &ends, &leave).unwrap();
    /// assert_eq!(s.spline.knots, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
    /// assert!((s.control_points[1] - DVec2::new(0.0, 2.0)).length() < 1e-12);
    /// assert!((s.control_points[2] - DVec2::new(4.0, 2.0)).length() < 1e-12);
    /// ```
    ///
    /// # Errors
    ///
    /// What is wrong, to follow "the spline …": fewer than two points, a
    /// list of derivatives not one for each point, a degree of zero or not
    /// below the points and derivatives together, derivatives at degree
    /// one, a point or a derivative that is not finite, two points in a row
    /// at the same place, or points so nearly so that the answer is not to
    /// be trusted.
    pub fn through(
        degree: usize,
        points: &[DVec2],
        derivatives: &[Option<DVec2>],
    ) -> Result<SplineThrough, &'static str> {
        let n = points.len();
        if n < 2 {
            return Err("needs two points or more");
        }
        if !(derivatives.is_empty() || derivatives.len() == n) {
            return Err("needs a derivative or none for each point, or no list of them");
        }
        let given = derivatives.iter().flatten().count();
        if degree == 0 || n + given <= degree {
            return Err("needs a degree of one or more, below its points and derivatives together");
        }
        if given > 0 && degree < 2 {
            return Err("takes derivatives at degree two or more");
        }
        if !points
            .iter()
            .chain(derivatives.iter().flatten())
            .all(|p| p.is_finite())
        {
            return Err("needs its points and derivatives finite");
        }
        let chords: Vec<f64> = points.windows(2).map(|w| w[0].distance(w[1])).collect();
        if chords.contains(&0.0) {
            return Err("has two points in a row at the same place");
        }
        let all: f64 = chords.iter().sum();
        let mut parameters = vec![0.0];
        let mut along = 0.0;
        for chord in &chords[..n - 2] {
            along += chord;
            parameters.push(along / all);
        }
        parameters.push(1.0);
        // What the curve is to be at each parameter, in order: its point
        // (the derivative of order 0) or its derivative.
        let mut sites = Vec::with_capacity(n + given);
        for (k, (&t, &point)) in parameters.iter().zip(points).enumerate() {
            sites.push((t, 0, point));
            if let Some(&Some(d)) = derivatives.get(k) {
                sites.push((t, 1, d));
            }
        }
        let count = sites.len();
        let mut knots = vec![0.0; degree + 1];
        for j in 1..count - degree {
            let sum: f64 = sites[j..j + degree].iter().map(|site| site.0).sum();
            knots.push(sum / degree as f64);
        }
        knots.extend(std::iter::repeat_n(1.0, degree + 1));
        let spline = Spline {
            degree,
            knots,
            weights: Vec::new(),
        };
        if let Some(defect) = spline.defect(count) {
            return Err(defect);
        }
        let control_points = spline
            .collocate(&sites)
            .ok_or("has points too nearly in the same place to pass through them")?;
        Ok(SplineThrough {
            spline,
            control_points,
            parameters,
        })
    }

    /// The spline of `degree` through `points` with, at each, the derivative
    /// the spline through them alone has there ([`Spline::through`] with none
    /// given, of `degree`, or with too few points for that one below their
    /// count), and those derivatives: much the same curve as that one, with a
    /// control point more for each point, which a handle there can bend
    /// ([`crate::Sketch::add_spline_handles`]).
    ///
    /// # Errors
    ///
    /// What [`Spline::through`] says of either, to follow "the spline …";
    /// and points so far apart, for how near together two are, that a
    /// handle's length is no number.
    pub fn through_handled(
        degree: usize,
        points: &[DVec2],
    ) -> Result<(SplineThrough, Vec<DVec2>), &'static str> {
        // (Of a degree the points alone carry: below their count.)
        let alone = degree.min(points.len().saturating_sub(1)).max(1);
        let plain = Spline::through(alone, points, &[])?;
        // A handle's length is all the chords over a third of those beside
        // it: a number, however far apart and near together the points are.
        let chords: Vec<f64> = points.windows(2).map(|w| w[0].distance(w[1])).collect();
        let shortest = chords.iter().copied().fold(f64::INFINITY, f64::min);
        if !(3.0 * chords.iter().sum::<f64>() / shortest).is_finite() {
            return Err("has its points too far apart for how near together some are");
        }
        let natural: Vec<DVec2> = (plain.parameters.iter())
            .map(|&t| {
                let (first, shares) = plain.spline.shares(t);
                let along = shares.iter().enumerate();
                along
                    .map(|(k, share)| plain.control_points[first + k] * share[1])
                    .sum()
            })
            .collect();
        let given: Vec<Option<DVec2>> = natural.iter().copied().map(Some).collect();
        Ok((Spline::through(degree, points, &given)?, natural))
    }

    /// The control points over which it is what `sites` say, each a
    /// parameter, the order of a derivative (0 for the point) and what that
    /// is to be there; `None` when they are too nearly not one answer.
    ///
    /// Gaussian elimination with partial pivoting, row by row of the
    /// collocation matrix, the sites in ascending order. A row has the
    /// shares of `degree + 1` control points next to one another; when the
    /// one with the largest share of control point `c` takes it out of
    /// those below it, each of them has its shares in the `degree + 1`
    /// from `c + 1` on, so that the rows never grow and the work is
    /// proportional to the sites.
    fn collocate(&self, sites: &[(f64, usize, DVec2)]) -> Option<Vec<DVec2>> {
        let width = self.degree + 1;
        // Each row: the control point of its first share, its shares, and
        // what it is to come to.
        let mut rows: Vec<(usize, Vec<f64>, DVec2)> = sites
            .iter()
            .map(|&(t, order, value)| {
                let (first, shares) = self.shares(t);
                (first, shares.iter().map(|s| s[order]).collect(), value)
            })
            .collect();
        let largest = rows
            .iter()
            .flat_map(|row| &row.1)
            .fold(0.0_f64, |m, v| m.max(v.abs()));
        let count = rows.len();
        // The rows from `c` to `reached` are those whose first share is of
        // control point `c`: those that came in with it, and those left
        // when the one before was taken out. (As the sites ascend, so do the
        // first shares of the rows not reached.)
        let mut reached = 0;
        for c in 0..count {
            while reached < count && rows[reached].0 <= c {
                reached += 1;
            }
            let pivot =
                (c..reached).max_by(|&a, &b| rows[a].1[0].abs().total_cmp(&rows[b].1[0].abs()))?;
            rows.swap(c, pivot);
            let by = rows[c].1[0];
            // (Every share is finite, the points having been checked.)
            if by.abs() <= 1e-12 * largest {
                return None;
            }
            let (above, below) = rows.split_at_mut(c + 1);
            let top = &above[c];
            for row in &mut below[..reached - c - 1] {
                debug_assert_eq!(row.0, c);
                let factor = row.1[0] / by;
                let mut rest = vec![0.0; width];
                for j in 1..width {
                    rest[j - 1] = row.1[j] - factor * top.1[j];
                }
                *row = (c + 1, rest, row.2 - top.2 * factor);
            }
        }
        let mut control_points = vec![DVec2::ZERO; count];
        for c in (0..count).rev() {
            let (_, shares, value) = &rows[c];
            let mut rest = *value;
            for j in (1..width).filter(|j| c + j < count) {
                rest -= control_points[c + j] * shares[j];
            }
            control_points[c] = rest / shares[0];
        }
        control_points
            .iter()
            .all(|p| p.is_finite())
            .then_some(control_points)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::portable::Portable;

    fn at(s: &Spline, controls: &[DVec2], t: f64) -> [DVec2; 5] {
        let (first, shares) = s.shares(t);
        let mut out = [DVec2::ZERO; 5];
        for (share, control) in shares.iter().zip(&controls[first..]) {
            for (sum, by) in out.iter_mut().zip(share) {
                *sum += *control * *by;
            }
        }
        out
    }

    fn controls(n: usize) -> Vec<DVec2> {
        let of = |i: usize| DVec2::new(i as f64 + 0.3 * (i * i % 5) as f64, (i * 7 % 4) as f64);
        (0..n).map(of).collect()
    }

    /// Splines of every sort: one piece and many, every degree up to five,
    /// uneven knots, a knot that counts twice, knots that do not hold the
    /// ends, weights.
    fn samples() -> Vec<Spline> {
        let mut out = vec![Spline::clamped(3, 4), Spline::clamped(2, 7)];
        for degree in [1, 3, 4, 5] {
            out.push(Spline::clamped(degree, 9));
        }
        out.push(Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 0.5, 2.0, 2.0, 3.0, 7.0, 7.0, 7.0, 7.0],
            weights: vec![1.0, 2.0, 0.5, 1.0, 3.0, 1.0, 0.7, 1.0],
        });
        out.push(Spline {
            degree: 3,
            knots: (0..12).map(|k| k as f64 - 3.0).collect(),
            weights: Vec::new(),
        });
        out
    }

    #[test]
    fn the_shares_add_up_and_their_derivatives_are_those_of_the_curve() {
        for s in samples() {
            assert_eq!(s.defect(s.count()), None, "{s:?}");
            let controls = controls(s.count());
            let (start, end) = s.ends();
            // In every piece, and beyond the ends.
            for k in -2..=42 {
                let t = start + (end - start) * (k as f64 + 0.37) / 41.0;
                let sum = s
                    .shares(t)
                    .1
                    .iter()
                    .fold([0.0; 5], |sum, of| std::array::from_fn(|k| sum[k] + of[k]));
                for (k, want) in [1.0, 0.0, 0.0, 0.0].into_iter().enumerate() {
                    assert!((sum[k] - want).abs() < 1e-7, "{s:?} at {t}: {sum:?}");
                }
                let h = 1e-5 * (end - start);
                let (up, down) = (at(&s, &controls, t + h), at(&s, &controls, t - h));
                let here = at(&s, &controls, t);
                for k in 0..4 {
                    let fd = (up[k] - down[k]) / (2.0 * h);
                    let off = (fd - here[k + 1]).length();
                    let size = here[k + 1].length().max(1.0 / h.power(0.3 * k as f64));
                    // (Past the ends a rational one has poles, and its fifth
                    // derivative is far from constant.)
                    let close = if k < 3 { 1e-4 } else { 1e-3 };
                    assert!(off < close * size, "{s:?} at {t}, {k}: {off} of {size}");
                }
            }
        }
    }

    #[test]
    fn one_piece_is_a_bezier_curve_and_goes_on_as_one() {
        let s = Spline::clamped(3, 4);
        let c = controls(4);
        for t in [-0.4, 0.0, 0.3, 1.0, 1.3] {
            let u = 1.0 - t;
            let want = c[0] * (u * u * u)
                + c[1] * (3.0 * u * u * t)
                + c[2] * (3.0 * u * t * t)
                + c[3] * (t * t * t);
            assert!((at(&s, &c, t)[0] - want).length() < 1e-12, "{t}");
        }
    }

    #[test]
    fn with_the_right_weights_it_is_a_quarter_of_a_circle() {
        let s = Spline {
            weights: vec![1.0, 0.5f64.sqrt(), 1.0],
            ..Spline::clamped(2, 3)
        };
        let c = [DVec2::X, DVec2::ONE, DVec2::Y].map(|c| c * 2.0);
        for k in 0..=10 {
            let [point, d1, d2, ..] = at(&s, &c, k as f64 / 10.0);
            assert!((point.length() - 2.0).abs() < 1e-14, "{k}: {point}");
            let curvature = d1.perp_dot(d2) / d1.length().powi(3);
            assert!((curvature - 0.5).abs() < 1e-13, "{k}: {curvature}");
        }
    }

    #[test]
    fn it_starts_and_ends_at_control_points_when_its_knots_say_so() {
        for s in samples() {
            let controls = controls(s.count());
            let (start, end) = s.ends();
            for (at_end, t, control) in [
                (false, start, controls[0]),
                (true, end, controls[s.count() - 1]),
            ] {
                let there = (at(&s, &controls, t)[0] - control).length() < 1e-12;
                assert_eq!(s.is_clamped(at_end), there, "{s:?} {at_end}");
            }
        }
    }

    #[test]
    fn what_is_no_spline_is_told() {
        let good = Spline::clamped(3, 6);
        let with = |change: &dyn Fn(&mut Spline)| {
            let mut s = good.clone();
            change(&mut s);
            s.defect(6).unwrap_or("none")
        };
        assert_eq!(with(&|_| ()), "none");
        assert_eq!(with(&|s| s.weights = vec![1.0; 6]), "none");
        assert!(with(&|s| s.degree = 0).contains("degree"));
        assert!(with(&|s| s.degree = 4).contains("one knot more"));
        assert!(good.defect(3).is_some_and(|d| d.contains("more control")));
        assert!(with(&|s| s.knots[5] = 0.1).contains("ascending"));
        assert!(with(&|s| s.knots[9] = f64::INFINITY).contains("finite"));
        assert!(with(&|s| s.knots = vec![0.0; 10]).contains("too often"));
        assert!(with(&|s| s.weights = vec![1.0; 5]).contains("weight"));
        assert!(with(&|s| s.weights = vec![0.0; 6]).contains("weight"));
    }

    /// Points along a wavy path, none two in a row at the same place.
    fn wave(n: usize) -> Vec<DVec2> {
        (0..n)
            .map(|i| {
                let a = i as f64;
                DVec2::new(
                    a + 0.4 * (1.7 * a).sine(),
                    2.0 * (0.9 * a).cosine() + 0.1 * a * a,
                )
            })
            .collect()
    }

    #[test]
    fn through_passes_its_points_with_its_derivatives() {
        let points = wave(9);
        let some: Vec<Option<DVec2>> = (0..9)
            .map(|k| (k % 3 == 1).then(|| DVec2::new(5.0, -3.0 + k as f64)))
            .collect();
        let every: Vec<Option<DVec2>> = (0..9)
            .map(|k| Some(DVec2::new(4.0 + k as f64, 2.0)))
            .collect();
        let ends: Vec<Option<DVec2>> = (0..9)
            .map(|k| [0, 8].contains(&k).then(|| DVec2::new(1.0, 7.0)))
            .collect();
        for degree in 1..=5 {
            for derivatives in [&[][..], &some, &every, &ends] {
                if degree < 2 && !derivatives.is_empty() {
                    continue;
                }
                let s = Spline::through(degree, &points, derivatives).unwrap();
                let given = derivatives.iter().flatten().count();
                assert_eq!(s.control_points.len(), 9 + given);
                assert_eq!(s.spline.defect(9 + given), None);
                for (k, &t) in s.parameters.iter().enumerate() {
                    let [p, d, ..] = at(&s.spline, &s.control_points, t);
                    let what = format!("degree {degree}, {given} derivatives, point {k}");
                    assert!((p - points[k]).length() < 1e-9, "{what}: {p}");
                    if let Some(Some(want)) = derivatives.get(k) {
                        assert!((d - *want).length() < 1e-8, "{what}: {d} not {want}");
                    }
                }
            }
        }
    }

    #[test]
    fn through_puts_the_points_as_far_apart_as_their_chords() {
        let points = [
            DVec2::new(0.0, 0.0),
            DVec2::new(3.0, 4.0),
            DVec2::new(3.0, 5.0),
            DVec2::new(3.0, 9.0),
        ];
        let s = Spline::through(2, &points, &[]).unwrap();
        assert_eq!(s.parameters, [0.0, 0.5, 0.6, 1.0]);
        // At degree one it is the line through them.
        let s = Spline::through(1, &points, &[]).unwrap();
        assert_eq!(s.spline.knots, [0.0, 0.0, 0.5, 0.6, 1.0, 1.0]);
        for (c, p) in s.control_points.iter().zip(points) {
            assert!((*c - p).length() < 1e-12, "{c} not {p}");
        }
    }

    #[test]
    fn through_says_why_there_is_none() {
        let points = wave(4);
        let why = |degree, points: &[DVec2], derivatives: &[Option<DVec2>]| {
            Spline::through(degree, points, derivatives).unwrap_err()
        };
        assert!(why(3, &points[..1], &[]).contains("two points"));
        assert!(why(3, &points, &[None; 3]).contains("each point"));
        assert!(why(0, &points, &[]).contains("degree"));
        assert!(why(4, &points, &[]).contains("degree"));
        assert!(Spline::through(4, &points, &[Some(DVec2::X), None, None, None]).is_ok());
        assert!(why(1, &points, &[Some(DVec2::X), None, None, None]).contains("degree two"));
        let mut twice = points.clone();
        twice[2] = twice[1];
        assert!(why(3, &twice, &[]).contains("same place"));
        twice[2] = DVec2::new(f64::NAN, 0.0);
        assert!(why(3, &twice, &[]).contains("finite"));
        twice[2] = twice[1] + DVec2::new(1e-15, 0.0);
        assert!(why(3, &twice, &[]).contains("too nearly"));
    }
}
