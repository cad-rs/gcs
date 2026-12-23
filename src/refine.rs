//! A spline made over without its curve changing, and one made to keep near
//! many samples (C-17): a knot inserted ([`Spline::with_knot`]), the degree
//! raised by one ([`Spline::elevated`]), and a spline fitted to samples within
//! a tolerance with as few control points as keep to it ([`Spline::fitted`]).
//!
//! The first two go by what the new spline can hold: a knot more, or a degree
//! more with each knot once more, makes a space of curves the old one is in,
//! so the new control points are those that pass through it at as many
//! places as there are of them (the Greville abscissae, where the system has
//! an answer). A rational spline is the same in homogeneous coordinates, its
//! weights coming out with its points.

use glam::{DVec2, DVec3};

use crate::spline::{Spline, SplineThrough};

/// The value of each basis function of `spline` (its weights left out) at
/// `t`, as a dense row of `count`.
fn basis_row(spline: &Spline, t: f64, count: usize) -> Vec<f64> {
    let plain = Spline {
        weights: Vec::new(),
        ..spline.clone()
    };
    let (first, shares) = plain.shares(t);
    let mut row = vec![0.0; count];
    for (k, share) in shares.iter().enumerate() {
        if let Some(cell) = row.get_mut(first + k) {
            *cell = share[0];
        }
    }
    row
}

/// The points of `spline` over `points` at `t`, in homogeneous coordinates:
/// `(w x, w y, w)`.
fn homogeneous(spline: &Spline, points: &[DVec2], t: f64) -> DVec3 {
    let row = basis_row(spline, t, points.len());
    let weight = |i: usize| spline.weights.get(i).copied().unwrap_or(1.0);
    (points.iter().enumerate()).fold(DVec3::ZERO, |sum, (i, p)| {
        sum + DVec3::new(p.x, p.y, 1.0) * (row[i] * weight(i))
    })
}

/// `a x = b` by Gaussian elimination with the largest pivot, `b` of three
/// columns; none where `a` is singular.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<DVec3>) -> Option<Vec<DVec3>> {
    let n = b.len();
    for col in 0..n {
        let pivot = (col..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        let largest = (a.iter().flatten()).fold(0.0_f64, |m, v| m.max(v.abs()));
        if a[pivot][col].abs() <= 1.0e-14 * largest.max(1.0e-300) {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..n {
            let f = a[row][col] / a[col][col];
            if f != 0.0 {
                for k in col..n {
                    a[row][k] -= f * a[col][k];
                }
                let carried = b[col] * f;
                b[row] -= carried;
            }
        }
    }
    let mut x = vec![DVec3::ZERO; n];
    for row in (0..n).rev() {
        let mut s = b[row];
        for k in row + 1..n {
            s -= x[k] * a[row][k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

/// The Greville abscissae of `spline`: the mean of the `degree` knots after
/// each control point's first.
fn greville(spline: &Spline) -> Vec<f64> {
    let p = spline.degree;
    (0..spline.count())
        .map(|i| spline.knots[i + 1..=i + p].iter().sum::<f64>() / p as f64)
        .collect()
}

/// The curve of `from` over `points` again, as a spline of the knots and the
/// degree of `to`, which can hold it: its control points and weights.
fn represented(from: &Spline, points: &[DVec2], to: Spline) -> Option<(Spline, Vec<DVec2>)> {
    represented_by(from, points, to, &|t| t)
}

/// [`represented`], the curve of `from` at `t` being where it is at `map(t)`
/// (of a closed one, within the period it is written over).
fn represented_by(
    from: &Spline,
    points: &[DVec2],
    to: Spline,
    map: &dyn Fn(f64) -> f64,
) -> Option<(Spline, Vec<DVec2>)> {
    let count = to.count();
    let at = greville(&to);
    let a: Vec<Vec<f64>> = at.iter().map(|&t| basis_row(&to, t, count)).collect();
    let b: Vec<DVec3> = at
        .iter()
        .map(|&t| homogeneous(from, points, map(t)))
        .collect();
    let solved = solve(a, b)?;
    if solved.iter().any(|q| q.z <= 0.0 || !q.is_finite()) {
        return None;
    }
    let made = solved
        .iter()
        .map(|q| DVec2::new(q.x / q.z, q.y / q.z))
        .collect();
    let weights = if from.weights.is_empty() {
        Vec::new()
    } else {
        solved.iter().map(|q| q.z).collect()
    };
    Some((Spline { weights, ..to }, made))
}

impl Spline {
    /// The same curve over `points` with the knot `t` once more: one control
    /// point more, the curve where it was (Boehm's insertion, as the space of
    /// the new knots holds the old curve). `t` is within the curve's
    /// parameters, and not yet as often a knot as the degree.
    ///
    /// ```
    /// use gcs::Spline;
    /// use glam::DVec2;
    ///
    /// let points = [(0.0, 0.0), (1.0, 2.0), (3.0, 2.0), (4.0, 0.0)].map(DVec2::from);
    /// let cubic = Spline::clamped(3, 4);
    /// let (more, at) = cubic.with_knot(&points, 0.5).unwrap();
    /// assert_eq!((more.count(), at.len()), (5, 5));
    /// // It still starts and ends where it did; each new control point is
    /// // halfway along a leg of the old ones: the middle one at (2, 2).
    /// assert!((at[0] - points[0]).length() < 1e-12 && (at[4] - points[3]).length() < 1e-12);
    /// assert!((at[2] - DVec2::new(2.0, 2.0)).length() < 1e-12);
    /// ```
    ///
    /// # Errors
    ///
    /// What is wrong, to follow "the spline …".
    pub fn with_knot(
        &self,
        points: &[DVec2],
        t: f64,
    ) -> Result<(Spline, Vec<DVec2>), &'static str> {
        if let Some(defect) = self.defect(points.len()) {
            return Err(defect);
        }
        let (start, end) = self.ends();
        if !(t > start && t < end) {
            return Err("takes a knot only between where it starts and ends");
        }
        let already = self.knots.iter().filter(|&&k| k == t).count();
        if already >= self.degree {
            return Err("has the knot as often as its degree already");
        }
        let at = self.knots.partition_point(|&k| k <= t);
        let mut knots = self.knots.clone();
        knots.insert(at, t);
        let to = Spline {
            degree: self.degree,
            knots,
            weights: Vec::new(),
        };
        represented(self, points, to).ok_or("could not be made over with the knot")
    }

    /// The same curve over `points` of one degree more: each knot once more,
    /// so that it is as smooth as it was at each, the curve where it was. Of a
    /// spline that starts at its first control point and ends at its last.
    ///
    /// ```
    /// use gcs::Spline;
    /// use glam::DVec2;
    ///
    /// // A line raised to a quadratic: its middle control point halfway.
    /// let ends = [DVec2::ZERO, DVec2::new(2.0, 4.0)];
    /// let (raised, at) = Spline::clamped(1, 2).elevated(&ends).unwrap();
    /// assert_eq!(raised.degree, 2);
    /// assert!((at[1] - DVec2::new(1.0, 2.0)).length() < 1e-12);
    /// ```
    ///
    /// # Errors
    ///
    /// What is wrong, to follow "the spline …".
    pub fn elevated(&self, points: &[DVec2]) -> Result<(Spline, Vec<DVec2>), &'static str> {
        if let Some(defect) = self.defect(points.len()) {
            return Err(defect);
        }
        if !(self.is_clamped(false) && self.is_clamped(true)) {
            return Err(
                "is raised only where it starts at its first control point and ends at its last",
            );
        }
        let mut knots = Vec::with_capacity(self.knots.len() * 2);
        let mut k = 0;
        while k < self.knots.len() {
            let value = self.knots[k];
            let times = self.knots[k..].iter().take_while(|&&v| v == value).count();
            knots.extend(std::iter::repeat_n(value, times + 1));
            k += times;
        }
        let to = Spline {
            degree: self.degree + 1,
            knots,
            weights: Vec::new(),
        };
        represented(self, points, to).ok_or("could not be raised")
    }

    /// A spline of `degree` that keeps within `tolerance` of each of
    /// `samples` at the parameter it gives it, with as few control points as
    /// do that: the least-squares fit with its ends at the first and last
    /// sample (*The NURBS Book* §9.4.1), the samples at parameters as far
    /// along as the chords between them, the knots placed so that every
    /// piece has samples (eq. 9.69), one control point more each time until
    /// it keeps to them. With as many control points as samples it passes
    /// through every one of them.
    ///
    /// ```
    /// use gcs::Spline;
    /// use glam::DVec2;
    ///
    /// // A hundred samples of a sine, within a thousandth: 25 control points
    /// // (within a tenth, 8; a millionth, 77).
    /// let samples: Vec<DVec2> =
    ///     (0..100).map(|k| DVec2::new(k as f64 / 10.0, (k as f64 / 10.0).sin())).collect();
    /// let fit = Spline::fitted(3, &samples, 1e-3).unwrap();
    /// assert!(fit.control_points.len() < 30);
    /// ```
    ///
    /// # Errors
    ///
    /// What is wrong, to follow "the spline …": fewer samples than two or
    /// than the degree is long, a degree of zero, a tolerance that is not a
    /// positive number, a sample that is not finite, or two samples in a row
    /// in one place.
    pub fn fitted(
        degree: usize,
        samples: &[DVec2],
        tolerance: f64,
    ) -> Result<SplineThrough, &'static str> {
        let m = samples.len();
        if degree == 0 || m < 2 || m <= degree {
            return Err("needs more samples than its degree, and a degree of one or more");
        }
        if !(tolerance > 0.0 && tolerance.is_finite()) {
            return Err("needs a tolerance that is a positive number");
        }
        if !samples.iter().all(|p| p.is_finite()) {
            return Err("needs its samples finite");
        }
        let chords: Vec<f64> = samples.windows(2).map(|w| w[0].distance(w[1])).collect();
        let total: f64 = chords.iter().sum();
        if chords.iter().any(|&c| c <= 1.0e-12 * total) {
            return Err("needs no two samples in a row in one place");
        }
        let mut t = vec![0.0];
        for c in &chords {
            t.push(t.last().unwrap() + c / total);
        }
        *t.last_mut().unwrap() = 1.0;
        let mut count = degree + 1;
        loop {
            let spline = placed(degree, count, &t);
            let points = least_squares(&spline, samples, &t).ok_or("could not be fitted")?;
            let off = (t.iter().zip(samples))
                .map(|(&u, q)| (crate::refine::point_at(&spline, &points, u) - *q).length())
                .fold(0.0_f64, f64::max);
            if off <= tolerance || count >= m {
                return Ok(SplineThrough {
                    spline,
                    control_points: points,
                    parameters: t,
                });
            }
            count += 1;
        }
    }
}

impl Spline {
    /// The closed spline of `degree` through `points` in order and back to
    /// the first: the periodic one (as smooth where it closes as anywhere
    /// else), written as a spline that starts at its first control point and
    /// ends at its last, both at the first point. It passes the points at
    /// parameters as far along as the chords so far are of all of them, the
    /// closing one among them, and its knots are those (between them, for an
    /// even degree).
    ///
    /// ```
    /// use gcs::Spline;
    /// use glam::DVec2;
    ///
    /// // Through the corners of a square: a closed, round curve.
    /// let corners = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)].map(DVec2::from);
    /// let closed = Spline::through_closed(3, &corners).unwrap();
    /// let (first, last) = (closed.control_points[0], *closed.control_points.last().unwrap());
    /// assert!((first - corners[0]).length() < 1e-12 && (last - corners[0]).length() < 1e-12);
    /// assert_eq!(closed.parameters, [0.0, 0.25, 0.5, 0.75]);
    /// ```
    ///
    /// # Errors
    ///
    /// What is wrong, to follow "the spline …": a degree of zero, fewer
    /// points than three or than the degree and one, a point that is not
    /// finite, or two points in a row (the last and the first among them) in
    /// one place.
    pub fn through_closed(degree: usize, points: &[DVec2]) -> Result<SplineThrough, &'static str> {
        let (p, n) = (degree, points.len());
        if p == 0 || n < 3 || n <= p {
            return Err("needs a degree of one or more and more points than that, three or more");
        }
        if !points.iter().all(|q| q.is_finite()) {
            return Err("needs its points finite");
        }
        let chords: Vec<f64> = (0..n)
            .map(|k| points[k].distance(points[(k + 1) % n]))
            .collect();
        let total: f64 = chords.iter().sum();
        if chords.iter().any(|&c| c <= 1.0e-12 * total) {
            return Err("needs no two points in a row in one place");
        }
        // The parameters, and those a period on or back.
        let mut t = vec![0.0];
        for c in &chords[..n - 1] {
            t.push(t.last().unwrap() + c / total);
        }
        let around = |k: isize| {
            let (period, at) = (k.div_euclid(n as isize), k.rem_euclid(n as isize) as usize);
            t[at] + period as f64
        };
        let knot = |k: isize| {
            if p % 2 == 1 {
                around(k)
            } else {
                (around(k) + around(k + 1)) / 2.0
            }
        };
        // Written over one period with the knots it goes on with either way:
        // n + p control points, the last p the first p again.
        let count = n + p;
        let knots: Vec<f64> = (0..=count + p)
            .map(|i| knot(i as isize - p as isize))
            .collect();
        let periodic = Spline {
            degree: p,
            knots,
            weights: Vec::new(),
        };
        let (start, end) = periodic.ends();
        let within = |mut u: f64| {
            while u < start {
                u += 1.0;
            }
            while u >= end {
                u -= 1.0;
            }
            u
        };
        let mut a = vec![vec![0.0; n]; n];
        for (k, row) in a.iter_mut().enumerate() {
            for (j, v) in basis_row(&periodic, within(t[k]), count)
                .into_iter()
                .enumerate()
            {
                row[j % n] += v;
            }
        }
        let b: Vec<DVec3> = points.iter().map(|q| DVec3::new(q.x, q.y, 0.0)).collect();
        let solved = solve(a, b).ok_or("could not be closed through its points")?;
        let wrapped: Vec<DVec2> = (0..count).map(|j| solved[j % n].truncate()).collect();
        // The same from the first point round to it, its ends at control
        // points: its breaks those of one period between.
        let mut knots = vec![0.0; p + 1];
        let mut inner: Vec<f64> = (-1..=n as isize + 1)
            .map(knot)
            .filter(|&k| k > 0.0 && k < 1.0)
            .collect();
        inner.sort_by(f64::total_cmp);
        inner.dedup();
        knots.extend(inner);
        knots.extend(vec![1.0; p + 1]);
        let clamped = Spline {
            degree: p,
            knots,
            weights: Vec::new(),
        };
        let (spline, mut control_points) = represented_by(&periodic, &wrapped, clamped, &within)
            .ok_or("could not be closed through its points")?;
        // Its ends are the first point, to the last bit.
        let last = control_points.len() - 1;
        (control_points[0], control_points[last]) = (points[0], points[0]);
        Ok(SplineThrough {
            spline,
            control_points,
            parameters: t,
        })
    }
}

/// The point of `spline` over `points` at `t`.
pub(crate) fn point_at(spline: &Spline, points: &[DVec2], t: f64) -> DVec2 {
    let h = homogeneous(spline, points, t);
    DVec2::new(h.x / h.z, h.y / h.z)
}

/// The clamped spline of `degree` over `count` control points whose inner
/// knots are placed among the parameters `t` so that every piece has some
/// (*The NURBS Book* eq. 9.69).
fn placed(degree: usize, count: usize, t: &[f64]) -> Spline {
    let (p, n, m) = (degree, count - 1, t.len() - 1);
    let mut knots = vec![0.0; p + 1];
    let d = (m + 1) as f64 / (n - p + 1) as f64;
    for j in 1..=n - p {
        let i = (j as f64 * d).floor() as usize;
        let alpha = j as f64 * d - i as f64;
        let (lo, hi) = (t[i.saturating_sub(1).min(m)], t[i.min(m)]);
        knots.push((1.0 - alpha) * lo + alpha * hi);
    }
    knots.extend(vec![1.0; p + 1]);
    Spline {
        degree,
        knots,
        weights: Vec::new(),
    }
}

/// The control points of `spline` nearest the samples at `t` in the
/// least-squares sense, its first and last at the first and last sample.
fn least_squares(spline: &Spline, samples: &[DVec2], t: &[f64]) -> Option<Vec<DVec2>> {
    let count = spline.count();
    let (first, last) = (samples[0], samples[samples.len() - 1]);
    if count == 2 {
        return Some(vec![first, last]);
    }
    let rows: Vec<Vec<f64>> = t.iter().map(|&u| basis_row(spline, u, count)).collect();
    let inner = count - 2;
    let mut a = vec![vec![0.0; inner]; inner];
    let mut b = vec![DVec3::ZERO; inner];
    for (row, q) in rows.iter().zip(samples) {
        let rest = *q - first * row[0] - last * row[count - 1];
        for i in 0..inner {
            let ni = row[i + 1];
            if ni == 0.0 {
                continue;
            }
            b[i] += DVec3::new(rest.x, rest.y, 0.0) * ni;
            for j in 0..inner {
                a[i][j] += ni * row[j + 1];
            }
        }
    }
    let solved = solve(a, b)?;
    let mut points = vec![first];
    points.extend(solved.iter().map(|q| DVec2::new(q.x, q.y)));
    points.push(last);
    Some(points)
}
