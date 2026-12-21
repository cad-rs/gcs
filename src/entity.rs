//! Geometric entity types and their parameter layout.
//!
//! All entity parameters are stored in a flat `Vec<f64>` owned by [`crate::Sketch`].
//! Each entity records its `param_start` offset into that vector.
//!
//! | Kind   | Params (relative offsets)                          |
//! |--------|----------------------------------------------------|
//! | Point  | `[0]`=x, `[1]`=y                                       |
//! | Line   | `[0]`=x1, `[1]`=y1, `[2]`=x2, `[3]`=y2                    |
//! | Circle | `[0]`=cx, `[1]`=cy, `[2]`=r                              |
//! | Arc    | `[0]`=cx, `[1]`=cy, `[2]`=r, `[3]`=start_angle, `[4]`=end_angle |
//! | Ellipse | `[0]`=cx, `[1]`=cy, `[2]`=mx, `[3]`=my, `[4]`=minor radius |
//! | EllipseArc | as the ellipse, then `[5]`=start, `[6]`=end          |
//! | HyperbolaArc | `[0]`=cx, `[1]`=cy, `[2]`=mx, `[3]`=my, `[4]`=minor radius, `[5]`=start, `[6]`=end |
//! | ParabolaArc | `[0]`=vx, `[1]`=vy, `[2]`=fx, `[3]`=fy, `[4]`=start, `[5]`=end |
//! | Spline | `[2i]`=x, `[2i + 1]`=y of control point `i`; the rest is [`Entity::spline`] |
//! | Offset | `[0]`=distance, `[1]`=start, `[2]`=end, the last two in the parameter of the curve it is of ([`Entity::on`]) |
//! | Contact | `[0]`=t, the place on its curve ([`Entity::on`])  |
//! | Variable | `[0]`=what it is worth                           |
//!
//! All but points, contacts and variables are **curves**: each has a point for every
//! value of a parameter `t` — the fraction of the way from start to end of
//! a line, the angle from +X (counter-clockwise, in radians) of a circle or
//! an arc, what its knots are in for a spline, and for an offset whatever
//! the curve it is of has (and for an ellipse, a hyperbola and a parabola as
//! below). A
//! [`Contact`](EntityKind::Contact) is a point that lives on one
//! of them: it stores its `t` and nothing else.
//!
//! An **ellipse** stores its centre `c`, the end `m` of its major axis and
//! its minor radius `b`. With `u` the unit vector from `c` to `m` and `v`
//! the one a quarter turn counter-clockwise from it, its points are
//!
//! ```text
//! C(t) = c + |m − c| cos t · u + b sin t · v
//! ```
//!
//! so `t = 0` is the major end `m` ([`PointRef::MajorEnd`]) and `t = π/2`
//! the minor end ([`PointRef::MinorEnd`]). This is the parameter STEP and
//! most modelling kernels give an ellipse; away from the axes it is not the
//! angle at which a point is seen from the centre. "Major" is a name, not
//! a promise: nothing keeps the minor radius the smaller of the two, and an
//! ellipse passes through being a circle without anything happening to it.
//! Its foci are on the longer axis, `√|a² − b²|` from the centre, with `a`
//! the major radius `|m − c|`: [`PointRef::Focus`] is the one on the side of
//! the major end (on the side of the minor end, while that is the longer).
//!
//! A **hyperbola** is stored the same way, its centre `c`, the vertex `m` of
//! the branch it is a piece of and its minor radius `b`:
//!
//! ```text
//! C(t) = c + cosh t · (m − c) + b sinh t · v
//! ```
//!
//! so `t = 0` is the vertex ([`PointRef::MajorEnd`]) and `t` grows the way
//! `v` points. Its asymptotes run from the centre to `m ± b v`; the minor end
//! [`PointRef::MinorEnd`] is `c + b v`, which is not on it, and its focus
//! [`PointRef::Focus`] is `√(a² + b²)` from the centre towards the vertex.
//! Only a piece of one branch is drawn, from a parameter to a larger one: a
//! whole branch has no end.
//!
//! A **parabola** is stored as its vertex `v` and its focus `f`. With
//! `d = f − v`,
//!
//! ```text
//! C(t) = v + t² d + 2t d⊥
//! ```
//!
//! where `d⊥` is `d` a quarter turn counter-clockwise: `t = 0` is the
//! vertex ([`PointRef::Vertex`]), and `t = ±1` the two points level with the
//! focus. The focal length `|d|` is the distance of the vertex from the
//! focus ([`PointRef::Focus`]). As the hyperbola, it is drawn as a piece,
//! from a parameter to a larger one.
//!
//! An **offset** is the curve at a distance from another, all along it: at `t`
//! that far to the left of the other's point at `t`, seen the way that runs.
//! Of a line or a circle that is a line or a circle, which
//! [`crate::Sketch::add_offset`] draws; of an ellipse or a spline it is
//! neither, and this is what it is kept as. It starts and ends at parameters of
//! its own, which can be before the start of the other curve and after its end.
//! Where the other bends to that side by more than one over the distance the
//! offset turns back on itself, in a loop between two cusps, and nothing here
//! cuts that off.

use crate::curve;
use crate::spline::Spline;

/// Index into the entity list of a [`crate::Sketch`].
pub type EntityId = usize;

/// The geometric kind of an entity.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityKind {
    /// A point: `x y`.
    Point,
    /// A line segment: `x y` of its start, then of its end.
    Line,
    /// A circle: `x y` of its centre, then its radius.
    Circle,
    /// An arc of a circle, counter-clockwise from its start angle to its end
    /// angle: `x y` of its centre, its radius, the two angles.
    Arc,
    /// A whole ellipse: see [`crate::Sketch::add_ellipse`].
    Ellipse,
    /// The piece of an ellipse between two values of its parameter: see
    /// [`crate::Sketch::add_ellipse_arc`].
    EllipseArc,
    /// A B-spline: see [`crate::Sketch::add_spline`].
    Spline,
    /// A piece of one branch of a hyperbola: see
    /// [`crate::Sketch::add_hyperbola_arc`].
    HyperbolaArc,
    /// A piece of a parabola: see [`crate::Sketch::add_parabola_arc`].
    ParabolaArc,
    /// The curve at a distance from another: see
    /// [`crate::Sketch::add_offset_curve`].
    Offset,
    /// A point on a curve, which stores where on it: see
    /// [`crate::Sketch::add_contact`].
    Contact,
    /// A number that the values of dimensions are worked out from, no
    /// geometry itself: see [`crate::Sketch::add_variable`].
    Variable,
    /// A curve the host evaluates, with no parameters of its own: see
    /// [`crate::Sketch::add_host_curve`].
    HostCurve,
}

impl EntityKind {
    /// Whether it is a curve: what a contact can be on
    /// ([`crate::Sketch::add_contact`]) and an offset be of.
    pub fn is_curve(self) -> bool {
        crate::curve::CURVES.contains(&self)
    }

    /// Number of scalar parameters this entity type uses. Zero for a
    /// spline, where it depends on how many control points that one has:
    /// [`Entity::param_count`] knows.
    pub fn param_count(self) -> usize {
        match self {
            EntityKind::Spline | EntityKind::HostCurve => 0,
            EntityKind::Point => 2,
            EntityKind::Line => 4,
            EntityKind::Circle | EntityKind::Offset => 3,
            EntityKind::Arc | EntityKind::Ellipse => 5,
            EntityKind::ParabolaArc => 6,
            EntityKind::EllipseArc | EntityKind::HyperbolaArc => 7,
            EntityKind::Contact | EntityKind::Variable => 1,
        }
    }

    /// Where an arc, or an offset, stores the parameter it starts at; the one
    /// it ends at is next to it. `None` for the rest.
    pub(crate) fn ends(self) -> Option<usize> {
        match self {
            EntityKind::Arc => Some(3),
            EntityKind::EllipseArc | EntityKind::HyperbolaArc => Some(5),
            EntityKind::ParabolaArc => Some(4),
            EntityKind::Offset => Some(1),
            _ => None,
        }
    }
}

/// Metadata for a single entity stored in a [`crate::Sketch`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct Entity {
    /// What it is.
    pub kind: EntityKind,
    /// Index of the first parameter in the sketch's flat `params` vector.
    pub param_start: usize,
    /// The curve a [`EntityKind::Contact`] is on, or an
    /// [`EntityKind::Offset`] is of; `None` for every other kind.
    #[cfg_attr(feature = "serde", serde(default))]
    pub on: Option<EntityId>,
    /// The degree, knots and weights of a [`EntityKind::Spline`]; `None` for
    /// every other kind.
    #[cfg_attr(feature = "serde", serde(default))]
    pub spline: Option<Box<Spline>>,
    /// Of a contact, whether its place along its curve is held (its
    /// parameter fixed), as the sketch keeps it: a point at a held place on a
    /// spline moves with the control points that have a share there and no
    /// others, so its equations list only those. False for every other
    /// entity, and for a contact the sketch has not marked (as one read from
    /// a file is until it is next solved): that lists them all, which is
    /// never wrong, only slower.
    #[cfg_attr(feature = "serde", serde(skip))]
    #[cfg_attr(feature = "schema", schemars(skip))]
    pub(crate) held: bool,
    /// The curve of a [`EntityKind::HostCurve`], as the host evaluates it;
    /// `None` for every other kind, and for one read from a file until the
    /// host gives it back ([`crate::Sketch::set_host_curve`]): a callback is
    /// not written.
    #[cfg_attr(feature = "serde", serde(skip))]
    #[cfg_attr(feature = "schema", schemars(skip))]
    pub host: Option<crate::curves::HostCurve>,
    /// Drawn to help, no part of what the sketch makes: a centre line, the
    /// circle a pattern goes round (see [`crate::Sketch::set_construction`]).
    /// It is solved as any other.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "std::ops::Not::not")
    )]
    pub construction: bool,
    /// The host's geometry brought in to be referred to, an edge of the model
    /// projected into the sketch: held where it is (see
    /// [`crate::Sketch::set_external`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "std::ops::Not::not")
    )]
    pub external: bool,
}

impl Entity {
    /// One of `kind` whose parameters start at `param_start`, on no curve
    /// and no spline.
    pub fn new(kind: EntityKind, param_start: usize) -> Self {
        Self {
            kind,
            param_start,
            on: None,
            spline: None,
            held: false,
            host: None,
            construction: false,
            external: false,
        }
    }

    /// A contact on the curve `on`.
    pub fn contact(on: EntityId, param_start: usize) -> Self {
        Self {
            on: Some(on),
            ..Self::new(EntityKind::Contact, param_start)
        }
    }

    /// Number of scalar parameters it uses.
    pub fn param_count(&self) -> usize {
        match &self.spline {
            Some(spline) => 2 * spline.count(),
            None => self.kind.param_count(),
        }
    }

    /// The indices of its parameters in the sketch's `params` vector.
    pub(crate) fn params(&self) -> std::ops::Range<usize> {
        self.param_start..self.param_start + self.param_count()
    }

    /// Absolute parameter index for a relative offset within this entity.
    #[inline]
    pub fn param(&self, offset: usize) -> usize {
        self.param_start + offset
    }
}

/// The entity `id`, the curve it is on or of, and the one that is of.
pub(crate) fn carried(id: EntityId, entities: &[Entity]) -> impl Iterator<Item = EntityId> + '_ {
    std::iter::successors(Some(id), |&e| entities.get(e)?.on).take(3)
}

/// The kinds that are an ellipse, or a piece of one.
pub(crate) const ELLIPTICAL: &[EntityKind] = &[EntityKind::Ellipse, EntityKind::EllipseArc];

/// The kinds stored as a centre, a major end and a minor radius: an ellipse
/// and a hyperbola.
pub(crate) const AXIAL: &[EntityKind] = &[
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
    EntityKind::HyperbolaArc,
];

/// The kinds that have a focus: the conics but the circle.
pub(crate) const FOCAL: &[EntityKind] = &[
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
    EntityKind::HyperbolaArc,
    EntityKind::ParabolaArc,
];

/// A parabola.
pub(crate) const PARABOLIC: &[EntityKind] = &[EntityKind::ParabolaArc];

/// The kinds that have a centre, stored first.
pub(crate) const CENTRED: &[EntityKind] = &[
    EntityKind::Circle,
    EntityKind::Arc,
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
    EntityKind::HyperbolaArc,
];

/// A reference to a specific 2D point within an entity.
///
/// Used by constraints that operate on points (e.g. Coincident, Fixed).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PointRef {
    /// A `Point` entity — the entity itself is the point.
    Point(EntityId),
    /// The start endpoint of a `Line` entity (params `[0,1]`).
    LineStart(EntityId),
    /// The end endpoint of a `Line` entity (params `[2,3]`).
    LineEnd(EntityId),
    /// The center of a `Circle`, an `Ellipse`, an arc of either or a
    /// `HyperbolaArc` (params `[0,1]`).
    Center(EntityId),
    /// The start endpoint of an arc of a circle, an ellipse, a hyperbola or
    /// a parabola, or of an offset (derived: where its curve is at the
    /// parameter it starts at).
    ArcStart(EntityId),
    /// The end endpoint of the same (derived likewise).
    ArcEnd(EntityId),
    /// The end of the major axis of an ellipse, or the vertex of a
    /// hyperbola (params `[2,3]`): the point at `t = 0`, whether or not an
    /// arc reaches it.
    MajorEnd(EntityId),
    /// The end of the minor axis of an ellipse, a quarter turn
    /// counter-clockwise from the major one (derived: the point at
    /// `t = π/2`); of a hyperbola, the point as far from the centre as its
    /// minor radius that way (derived, and not on it).
    MinorEnd(EntityId),
    /// The vertex of a `ParabolaArc` (params `[0,1]`): the point at `t = 0`.
    Vertex(EntityId),
    /// A focus: of a `ParabolaArc` its own (params `[2,3]`); of an ellipse
    /// or a hyperbola, the one on the side of the major end (derived, see
    /// [`crate::entity`]). The other is as far on the other side of the
    /// centre ([`crate::Constraint::SymmetricPoint`]).
    Focus(EntityId),
    /// A control point of a `Spline` entity (params `[2 index, 2 index + 1]`).
    /// It is on no curve, the first and the last one of a spline that starts
    /// and ends there included: for the direction the curve has at those
    /// there are [`PointRef::SplineStart`] and [`PointRef::SplineEnd`].
    Control {
        /// The spline.
        spline: EntityId,
        /// Which of its control points, from nought.
        index: usize,
    },
    /// The point a `Spline` entity starts at: its first control point, unless
    /// its knots have it start somewhere else (then it is derived).
    SplineStart(EntityId),
    /// The point a `Spline` entity ends at, likewise.
    SplineEnd(EntityId),
    /// The point of a `Contact` entity: where its curve is at its `t`
    /// (derived from the curve's parameters and `t`).
    OnCurve(EntityId),
}

impl PointRef {
    /// The same point of entity `id` (of `f` of its entity, when entities are
    /// numbered anew: see [`crate::Sketch::compact`]).
    pub fn renumbered(self, f: &mut dyn FnMut(EntityId) -> EntityId) -> PointRef {
        match self {
            PointRef::Point(id) => PointRef::Point(f(id)),
            PointRef::LineStart(id) => PointRef::LineStart(f(id)),
            PointRef::LineEnd(id) => PointRef::LineEnd(f(id)),
            PointRef::Center(id) => PointRef::Center(f(id)),
            PointRef::ArcStart(id) => PointRef::ArcStart(f(id)),
            PointRef::ArcEnd(id) => PointRef::ArcEnd(f(id)),
            PointRef::MajorEnd(id) => PointRef::MajorEnd(f(id)),
            PointRef::MinorEnd(id) => PointRef::MinorEnd(f(id)),
            PointRef::Vertex(id) => PointRef::Vertex(f(id)),
            PointRef::Focus(id) => PointRef::Focus(f(id)),
            PointRef::Control { spline, index } => PointRef::Control {
                spline: f(spline),
                index,
            },
            PointRef::SplineStart(id) => PointRef::SplineStart(f(id)),
            PointRef::SplineEnd(id) => PointRef::SplineEnd(f(id)),
            PointRef::OnCurve(id) => PointRef::OnCurve(f(id)),
        }
    }

    /// The entity this point belongs to.
    pub fn entity(&self) -> EntityId {
        match *self {
            PointRef::Point(id)
            | PointRef::LineStart(id)
            | PointRef::LineEnd(id)
            | PointRef::Center(id)
            | PointRef::ArcStart(id)
            | PointRef::ArcEnd(id)
            | PointRef::MajorEnd(id)
            | PointRef::MinorEnd(id)
            | PointRef::Vertex(id)
            | PointRef::Focus(id)
            | PointRef::Control { spline: id, .. }
            | PointRef::SplineStart(id)
            | PointRef::SplineEnd(id)
            | PointRef::OnCurve(id) => id,
        }
    }

    /// The entity kinds this kind of reference may point into.
    pub fn expected_kinds(&self) -> &'static [EntityKind] {
        match self {
            PointRef::Point(_) => &[EntityKind::Point],
            PointRef::LineStart(_) | PointRef::LineEnd(_) => &[EntityKind::Line],
            PointRef::Center(_) => CENTRED,
            PointRef::ArcStart(_) | PointRef::ArcEnd(_) => &[
                EntityKind::Arc,
                EntityKind::EllipseArc,
                EntityKind::HyperbolaArc,
                EntityKind::ParabolaArc,
                EntityKind::Offset,
            ],
            PointRef::MajorEnd(_) | PointRef::MinorEnd(_) => AXIAL,
            PointRef::Vertex(_) => PARABOLIC,
            PointRef::Focus(_) => FOCAL,
            PointRef::Control { .. } | PointRef::SplineStart(_) | PointRef::SplineEnd(_) => {
                &[EntityKind::Spline]
            }
            PointRef::OnCurve(_) => &[EntityKind::Contact],
        }
    }

    /// Where the coordinates of this point are stored, as absolute indices
    /// into the sketch parameter vector; `None` for a point that is derived
    /// from others: an endpoint of an arc, the minor end of an ellipse or a
    /// hyperbola, the focus of either, a contact, the end of a spline its
    /// knots do not clamp. What can be dragged
    /// ([`crate::Sketch::begin_drag`]) is a stored point.
    ///
    /// `entities` is the sketch's, which has this point's entity, of a kind
    /// [`PointRef::expected_kinds`] gives.
    pub fn stored(&self, entities: &[Entity]) -> Option<(usize, usize)> {
        let (id, first) = match *self {
            PointRef::Point(id)
            | PointRef::LineStart(id)
            | PointRef::Center(id)
            | PointRef::Vertex(id) => (id, 0),
            PointRef::LineEnd(id) | PointRef::MajorEnd(id) => (id, 2),
            PointRef::Focus(id) if entities[id].kind == EntityKind::ParabolaArc => (id, 2),
            PointRef::Control { spline, index } => (spline, 2 * index),
            PointRef::SplineStart(id) | PointRef::SplineEnd(id) => {
                let at_end = matches!(self, PointRef::SplineEnd(_));
                let spline = entities[id].spline.as_deref()?;
                if !spline.is_clamped(at_end) {
                    return None;
                }
                (id, if at_end { 2 * spline.count() - 2 } else { 0 })
            }
            PointRef::ArcStart(_)
            | PointRef::ArcEnd(_)
            | PointRef::MinorEnd(_)
            | PointRef::Focus(_)
            | PointRef::OnCurve(_) => return None,
        };
        let e = &entities[id];
        Some((e.param(first), e.param(first + 1)))
    }

    /// Return the (x_param_idx, y_param_idx) absolute indices into the sketch
    /// parameter vector. For derived points, which have none — arc endpoints,
    /// the minor end and the focus of an ellipse, contacts — returns those of the curve's
    /// first stored point (the center, a line's start) as a fallback; use
    /// `point_coords()` for the actual coordinates.
    pub fn param_indices(&self, entities: &[Entity]) -> (usize, usize) {
        self.stored(entities).unwrap_or_else(|| {
            let id = self.entity();
            let on = carried(id, entities).last().unwrap_or(id);
            let first = entities[on].param(0);
            if on == id && entities[id].kind == EntityKind::Contact {
                // On no curve: all it has is its `t`.
                (first, first)
            } else {
                (first, entities[on].param(1))
            }
        })
    }

    /// Compute the actual (x, y) coordinates of this point reference.
    /// For stored points (Point, LineStart, LineEnd, Center, MajorEnd,
    /// Vertex, Control, the focus of a parabola, and where a spline starts
    /// and ends if those are control points), reads directly from the
    /// parameter vector. For the others it computes where their curve is at
    /// their parameter: the angle an arc starts or ends at, the `t` of a
    /// contact; or, for a focus or the minor end of a hyperbola, which are on
    /// no curve, where the axes put them.
    pub fn point_coords(&self, params: &[f64], entities: &[Entity]) -> (f64, f64) {
        match self.stored(entities) {
            Some((x, y)) => (params[x], params[y]),
            None => match curve::off_curve(*self, params, entities) {
                Some((at, _)) => at.into(),
                None => curve::jet_at(*self, params, entities).point.into(),
            },
        }
    }
}
