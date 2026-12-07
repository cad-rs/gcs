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

    /// What is wrong with it over `count` control points, if anything.
    pub(crate) fn defect(&self, count: usize) -> Option<&'static str> {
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

#[cfg(test)]
mod tests {
    use super::*;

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
                    let size = here[k + 1].length().max(1.0 / h.powf(0.3 * k as f64));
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
}
