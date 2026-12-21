//! Curves taken out of a sketch, to be evaluated by themselves: where a curve
//! is at a parameter and how it runs there, the parameters it runs over, the
//! point of it nearest to a point, and where it is furthest along a direction.
//!
//! A [`Curve`] is what [`crate::Sketch::curve`] gives for a line, a circle,
//! an arc, an ellipse or an arc of one, a piece of a hyperbola or a parabola,
//! a spline or an offset: the curve's
//! entity and its parameters as they stand (and, for an offset, the curve it
//! is of), owned, so that a host can keep it, store it (with the `serde`
//! feature) and evaluate it without the sketch. Its parameter `t` is the one
//! the sketch's constraints see (see the table in [`crate::entity`]): the
//! fraction of a line, the angle of a circle or an ellipse, that of the
//! formulas of a hyperbola and a parabola, what a spline's knots are in, that
//! of the curve an offset is of; and it is evaluated by the
//! code the solver evaluates it by, so the two cannot drift apart.
//!
//! ```
//! use gcs::Sketch;
//! use glam::DVec2;
//!
//! let mut sk = Sketch::new();
//! let cam = sk.add_ellipse((0.0, 0.0), (3.0, 0.0), 2.0);
//! let curve = sk.curve(cam).unwrap();
//! let (start, end) = curve.range();
//! assert!(curve.is_closed() && (end - start - std::f64::consts::TAU).abs() < 1e-12);
//! // A roller at (0, 5) touches it at the top, where it runs along x.
//! let t = curve.nearest(DVec2::new(0.0, 5.0));
//! let at = curve.at(t);
//! assert!((at.point - DVec2::new(0.0, 2.0)).length() < 1e-9);
//! // A flat follower above it, its face across y, rests on the two places
//! // where the ellipse runs across y: its top and its bottom.
//! let lowest = curve.extremes(DVec2::Y);
//! assert_eq!(lowest.len(), 2);
//! ```

use std::f64::consts::TAU;

use glam::DVec2;

use crate::curve::{self, CURVES};
use crate::entity::{Entity, EntityKind, CENTRED};
use crate::spline::Spline;

/// A curve of a sketch, taken out of it with all it needs (see
/// [`crate::curves`]).
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(try_from = "Parts", into = "Parts")
)]
pub struct Curve {
    /// Its entity, last; before it, for an offset, the curve it is of. Their
    /// parameters are numbered from nothing, in `params`.
    entities: Vec<Entity>,
    params: Vec<f64>,
}

/// A curve the host evaluates: an edge of its kernel, an edge projected into
/// the sketch, a curve of a kind gcs has not. A sketch keeps it
/// ([`crate::Sketch::add_host_curve`]) as an entity with no parameters of its
/// own: the curve is where the host has it, and the solve moves what is
/// constrained to it, not it. A contact on it ([`crate::Sketch::add_contact`])
/// is a point that slides along it, and every relation at a point takes it as
/// it takes a curve of its own: a point on it, a line tangent to it there
/// ([`crate::Constraint::TangentAt`]), an angle or a curvature at it.
///
/// What the solve asks of it is its point and its first two derivatives at a
/// parameter, as [`Curve::at`] gives them of a sketch's own: `d1` must be the
/// derivative of `point`, and `d2` of `d1`, or the steps go wrong.
///
/// ```
/// use gcs::curves::{CurveSource, Jet};
/// use glam::DVec2;
///
/// /// The sine from 0 to 2π, as high as `amplitude`.
/// #[derive(Debug)]
/// struct Wave {
///     amplitude: f64,
/// }
///
/// impl CurveSource for Wave {
///     fn at(&self, t: f64) -> Jet {
///         let a = self.amplitude;
///         Jet {
///             point: DVec2::new(t, a * t.sin()),
///             d1: DVec2::new(1.0, a * t.cos()),
///             d2: DVec2::new(0.0, -a * t.sin()),
///         }
///     }
///     fn range(&self) -> (f64, f64) {
///         (0.0, std::f64::consts::TAU)
///     }
/// }
/// ```
pub trait CurveSource: std::fmt::Debug + Send + Sync {
    /// Where it is at `t`, which way it runs there and how that turns:
    /// `C(t)`, `C'(t)`, `C''(t)`. Asked of any `t`, also beyond the range
    /// (a solve can step there): a closed curve goes round, an open one on.
    fn at(&self, t: f64) -> Jet;

    /// The parameters it runs over, the first the smaller.
    fn range(&self) -> (f64, f64);

    /// Whether it closes on itself: where it ends is where it starts, and
    /// the parameter goes round. Not by default.
    fn is_closed(&self) -> bool {
        false
    }

    /// `C'''(t)`, what a curvature at a point of it changes by along it (a
    /// join of the same curvature on either side needs it). By default the
    /// change of `C''` over a hundred-thousandth of its range either side.
    fn d3(&self, t: f64) -> DVec2 {
        let (start, end) = self.range();
        let h = 1.0e-5 * (end - start).abs().max(1.0e-9);
        (self.at(t + h).d2 - self.at(t - h).d2) / (2.0 * h)
    }
}

/// A [`CurveSource`] a sketch keeps: shared, as cheap to copy as a
/// pointer, and the same as another exactly when it is the same source.
#[derive(Clone)]
pub struct HostCurve(pub std::sync::Arc<dyn CurveSource>);

impl std::fmt::Debug for HostCurve {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("HostCurve").field(&self.0).finish()
    }
}

impl PartialEq for HostCurve {
    fn eq(&self, other: &Self) -> bool {
        std::sync::Arc::ptr_eq(&self.0, &other.0)
    }
}

/// A curve at a value of its parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Jet {
    /// The point `C(t)`.
    pub point: DVec2,
    /// `C'(t)`: which way it runs, as long as it is fast. Of a circle its
    /// radius, of a line its length.
    pub d1: DVec2,
    /// `C''(t)`: the curvature is `C' × C'' / |C'|³`, to the left positive.
    pub d2: DVec2,
}

/// How many places [`Curve::nearest`] and [`Curve::extremes`] look at in
/// each piece of a curve before they close in on what lies between two of
/// them.
const PLACES: usize = 64;

/// How many halvings close in on a place between two neighbours: as many as
/// a number has bits.
const HALVINGS: usize = 64;

impl Curve {
    /// The curve `id` of the entities `entities` whose parameters are
    /// `params`, owned: `None` for one that is no curve, or an offset of
    /// what is no curve (or of an offset).
    pub(crate) fn of(id: usize, entities: &[Entity], params: &[f64]) -> Option<Self> {
        let e = entities.get(id)?;
        if !CURVES.contains(&e.kind) {
            return None;
        }
        let taken = |e: &Entity, start: usize| Entity {
            param_start: start,
            on: None,
            held: false,
            ..e.clone()
        };
        let own = |e: &Entity| params[e.params()].to_vec();
        if e.kind != EntityKind::Offset {
            return Some(Self {
                entities: vec![taken(e, 0)],
                params: own(e),
            });
        }
        let base = entities.get(e.on?)?;
        if !CURVES.contains(&base.kind) || base.kind == EntityKind::Offset {
            return None;
        }
        let mut offset = taken(e, base.param_count());
        offset.on = Some(0);
        let mut all = own(base);
        all.extend(own(e));
        Some(Self {
            entities: vec![taken(base, 0), offset],
            params: all,
        })
    }

    /// Its entity's number among `entities`.
    fn id(&self) -> usize {
        self.entities.len() - 1
    }

    fn view(&self) -> curve::Curve<'_> {
        curve::Curve::new(self.id(), &self.entities)
    }

    /// The entity of the one its parameter is of: itself, or for an offset
    /// the curve it is of.
    fn basis(&self) -> &Entity {
        &self.entities[0]
    }

    /// What kind of curve it is.
    pub fn kind(&self) -> crate::EntityKind {
        self.entities[self.id()].kind
    }

    /// Its parameters as they stood in the sketch, as [`crate::entity`] lays
    /// them out for its kind; of an offset, its distance and where it starts
    /// and ends (see [`Curve::offset`] for the curve it is of).
    pub fn params(&self) -> &[f64] {
        &self.params[self.entities[self.id()].params()]
    }

    /// Its degree, knots and weights, if it is a spline.
    pub fn spline(&self) -> Option<&Spline> {
        self.entities[self.id()].spline.as_deref()
    }

    /// Of an offset, how far it is to the left of the curve it is of, and that
    /// curve.
    pub fn offset(&self) -> Option<(f64, Curve)> {
        (self.kind() == EntityKind::Offset).then(|| {
            let base = self.basis();
            let curve = Curve {
                entities: vec![base.clone()],
                params: self.params[base.params()].to_vec(),
            };
            (self.params()[0], curve)
        })
    }

    /// Where it is at `t`, and how it runs there. Beyond its ends a line, an
    /// arc or a spline goes on as what it is a piece of: the line, the circle
    /// or ellipse, the branch of the hyperbola, the parabola, the polynomial
    /// of its first or last piece.
    pub fn at(&self, t: f64) -> Jet {
        let jet = curve::jet(self.view(), &self.params, t);
        Jet {
            point: jet.point,
            d1: jet.d1,
            d2: jet.d2,
        }
    }

    /// The parameters it starts and ends at, the first the smaller: 0 and 1
    /// for a line, a turn for a circle or an ellipse (from 0), from its start
    /// to its end counter-clockwise for an arc, what a spline's knots say,
    /// for a piece of a hyperbola or a parabola and for an offset those it is
    /// drawn between.
    pub fn range(&self) -> (f64, f64) {
        let [start, end] = self.view().range(&self.params);
        if start <= end {
            (start, end)
        } else {
            (end, start)
        }
    }

    /// Whether it closes on itself: a whole circle or ellipse, or a curve whose
    /// two ends are in one place (to a billionth of its size). A line never
    /// is.
    pub fn is_closed(&self) -> bool {
        let e = &self.entities[self.id()];
        if e.kind == EntityKind::Line {
            return false;
        }
        if let Some(host) = &self.basis().host {
            return host.0.is_closed();
        }
        if CENTRED.contains(&e.kind) && e.kind.ends().is_none() {
            return true;
        }
        let (start, end) = self.range();
        let (a, b) = (self.at(start).point, self.at(end).point);
        (a - b).length() <= 1e-9 * (1.0 + self.size())
    }

    /// How large it is: the spread of the points it is drawn between.
    fn size(&self) -> f64 {
        let points: Vec<DVec2> = self.samples().iter().map(|&t| self.at(t).point).collect();
        let (lo, hi) = points.iter().fold(
            (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
            |(lo, hi), p| (lo.min(*p), hi.max(*p)),
        );
        (hi - lo).length()
    }

    /// The parameters within its range where the pieces it is made of meet,
    /// its ends among them, ascending: only its ends for anything but a spline
    /// (or an offset of one). Between two of them it is one polynomial (or
    /// the offset of one).
    pub fn breaks(&self) -> Vec<f64> {
        let (start, end) = self.range();
        let mut breaks = vec![start];
        if let Some(spline) = self.basis().spline.as_deref() {
            breaks.extend(
                spline
                    .breaks()
                    .into_iter()
                    .filter(|&t| start < t && t < end),
            );
        }
        breaks.push(end);
        breaks
    }

    /// Parameters spread over its range: [`PLACES`] in each piece of it,
    /// evenly, the breaks among them.
    fn samples(&self) -> Vec<f64> {
        let breaks = self.breaks();
        let mut out = Vec::with_capacity(PLACES * breaks.len());
        for w in breaks.windows(2) {
            out.extend((0..PLACES).map(|k| w[0] + (w[1] - w[0]) * k as f64 / PLACES as f64));
        }
        out.push(*breaks.last().expect("a range has ends"));
        out
    }

    /// The parameter, within its range, of its point nearest to `at`.
    ///
    /// Of a line, a circle and an arc that is worked out, and is the nearest
    /// to rounding (an end of a line or an arc, if no point between them is
    /// nearer). Of an ellipse, a hyperbola, a parabola, a spline and an
    /// offset it is the nearest of
    /// every place the distance has a low between two of the places it
    /// looks at (64 a piece), closed in on, and of the ends: several
    /// lows are told apart (the eight of a piece of degree nine drawn as a
    /// zigzag), but one in a hollow narrower than the places are apart can
    /// be missed.
    pub fn nearest(&self, at: DVec2) -> f64 {
        let (start, end) = self.range();
        let distance = |t: f64| (self.at(t).point - at).length_squared();
        let e = &self.entities[self.id()];
        let worked_out = match e.kind {
            EntityKind::Line => {
                let t = curve::nearest(self.view(), &self.params, at);
                Some(t.clamp(start, end))
            }
            EntityKind::Circle => Some(self.within(curve::nearest(self.view(), &self.params, at))),
            EntityKind::Arc => {
                let t = self.within(curve::nearest(self.view(), &self.params, at));
                Some(if (start..=end).contains(&t) {
                    t
                } else if distance(start) <= distance(end) {
                    start
                } else {
                    end
                })
            }
            _ => None,
        };
        if let Some(t) = worked_out {
            return t;
        }
        // Where the distance grows along the curve, and where it falls.
        let grows = |t: f64| {
            let jet = self.at(t);
            (jet.point - at).dot(jet.d1)
        };
        let samples = self.samples();
        let mut candidates = vec![start, end];
        for w in samples.windows(2) {
            if grows(w[0]) <= 0.0 && grows(w[1]) >= 0.0 {
                candidates.push(close_in(w[0], w[1], |t| grows(t) <= 0.0));
            }
        }
        candidates
            .into_iter()
            .min_by(|&a, &b| distance(a).total_cmp(&distance(b)))
            .unwrap_or(start)
    }

    /// The parameters within its range where it runs across `n`, `C'(t) · n`
    /// nothing, ascending: where it is furthest along `n` or against it (or
    /// turns back across it), what a face across `n` rests on. Each is closed
    /// in on to rounding from two of the places it looks at (at least
    /// 64 a piece) between which `C' · n` changes sign; one where it
    /// only touches nothing without changing sign, or two closer together
    /// than the places are apart, can be missed. A line has none: it runs one
    /// way along its whole length.
    pub fn extremes(&self, n: DVec2) -> Vec<f64> {
        if self.kind() == EntityKind::Line {
            return Vec::new();
        }
        let across = |t: f64| self.at(t).d1.dot(n);
        let mut values: Vec<(f64, f64)> =
            self.samples().into_iter().map(|t| (t, across(t))).collect();
        let closed = self.is_closed();
        if closed {
            // Its end is its start once more: what it is there, it is at the
            // start, and is said of the start alone.
            let first = values[0].1;
            values.last_mut().expect("a range has ends").1 = first;
        }
        let mut out: Vec<f64> = Vec::new();
        for w in values.windows(2) {
            let ((lo, a), (hi, b)) = (w[0], w[1]);
            if a == 0.0 {
                out.push(lo);
            } else if b != 0.0 && (a < 0.0) != (b < 0.0) {
                out.push(close_in(lo, hi, |t| (across(t) < 0.0) == (a < 0.0)));
            }
        }
        let &(end, last) = values.last().expect("a range has ends");
        if !closed && last == 0.0 {
            out.push(end);
        }
        out
    }

    /// `t` taken into the turn its range starts with, for a round curve.
    fn within(&self, t: f64) -> f64 {
        let (start, _) = self.range();
        start + (t - start).rem_euclid(TAU)
    }
}

/// Between `lo` and `hi`, where `before` (true at `lo`, false at `hi`)
/// stops holding: by halves, as near as numbers go.
fn close_in(mut lo: f64, mut hi: f64, before: impl Fn(f64) -> bool) -> f64 {
    for _ in 0..HALVINGS {
        let mid = 0.5 * (lo + hi);
        if mid <= lo || mid >= hi {
            break;
        }
        if before(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// What a [`Curve`] is written as: its entities and their parameters, read
/// back only if they make a curve.
#[cfg(feature = "serde")]
#[derive(serde::Serialize, serde::Deserialize)]
struct Parts {
    entities: Vec<Entity>,
    params: Vec<f64>,
}

/// How a [`Curve`] is written: its entities (for an offset, the curve it is
/// of, then the offset) with their parameters numbered from nothing, and the
/// parameters.
#[cfg(feature = "schema")]
#[derive(schemars::JsonSchema)]
#[allow(dead_code)]
pub(crate) struct CurveSchema {
    entities: Vec<Entity>,
    params: Vec<f64>,
}

#[cfg(feature = "serde")]
impl From<Curve> for Parts {
    fn from(c: Curve) -> Self {
        Self {
            entities: c.entities,
            params: c.params,
        }
    }
}

#[cfg(feature = "serde")]
impl TryFrom<Parts> for Curve {
    type Error = String;

    fn try_from(parts: Parts) -> Result<Self, String> {
        let Parts { entities, params } = parts;
        // Laid out one after another from nothing, and as many parameters as
        // they have, before anything is read of them.
        let mut next = 0;
        for e in &entities {
            if e.param_start != next {
                return Err("not a curve: its entities' parameters are not numbered 
                            one after another from 0"
                    .into());
            }
            next += e.param_count();
        }
        if next != params.len() {
            return Err(format!(
                "not a curve: {next} parameters, not {}",
                params.len()
            ));
        }
        let made = match entities.as_slice() {
            [e] if e.kind != EntityKind::Offset => Curve::of(0, &entities, &params),
            [base, e] if e.kind == EntityKind::Offset && e.on == Some(0) => {
                let laid_out = e.param_start == base.param_count();
                laid_out.then(|| Curve::of(1, &entities, &params)).flatten()
            }
            _ => None,
        };
        let sound = |c: &Curve| {
            c.entities.iter().all(|e| {
                e.spline
                    .as_deref()
                    .is_none_or(|s| s.defect(e.param_count() / 2).is_none())
            })
        };
        match made {
            Some(c) if c.params == params && sound(&c) => Ok(c),
            _ => Err(
                "not a curve: one entity of a kind of curve, or an offset after \
                      the curve it is of, numbered from 0, and their parameters"
                    .into(),
            ),
        }
    }
}
