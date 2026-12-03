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
//! | Contact | `[0]`=t, the place on its curve ([`Entity::on`])  |
//!
//! Lines, circles and arcs are **curves**: each has a point for every value
//! of a parameter `t` — the fraction of the way from start to end of a
//! line, the angle from +X (counter-clockwise, in radians) of a circle or
//! an arc. A [`Contact`](EntityKind::Contact) is a point that lives on one
//! of them: it stores its `t` and nothing else.

use crate::curve;

/// Index into the entity list of a [`crate::Sketch`].
pub type EntityId = usize;

/// The geometric kind of an entity.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityKind {
    Point,
    Line,
    Circle,
    Arc,
    /// A point on a curve, which stores where on it: see
    /// [`crate::Sketch::add_contact`].
    Contact,
}

impl EntityKind {
    /// Number of scalar parameters this entity type uses.
    pub fn param_count(self) -> usize {
        match self {
            EntityKind::Point => 2,
            EntityKind::Line => 4,
            EntityKind::Circle => 3,
            EntityKind::Arc => 5,
            EntityKind::Contact => 1,
        }
    }
}

/// Metadata for a single entity stored in a [`crate::Sketch`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone)]
pub struct Entity {
    pub kind: EntityKind,
    /// Index of the first parameter in the sketch's flat `params` vector.
    pub param_start: usize,
    /// The curve a [`EntityKind::Contact`] is on; `None` for every other
    /// kind.
    #[cfg_attr(feature = "serde", serde(default))]
    pub on: Option<EntityId>,
}

impl Entity {
    pub fn new(kind: EntityKind, param_start: usize) -> Self {
        Self {
            kind,
            param_start,
            on: None,
        }
    }

    /// A contact on the curve `on`.
    pub fn contact(on: EntityId, param_start: usize) -> Self {
        Self {
            kind: EntityKind::Contact,
            param_start,
            on: Some(on),
        }
    }

    /// The indices of its parameters in the sketch's `params` vector.
    pub(crate) fn params(&self) -> std::ops::Range<usize> {
        self.param_start..self.param_start + self.kind.param_count()
    }

    /// Absolute parameter index for a relative offset within this entity.
    #[inline]
    pub fn param(&self, offset: usize) -> usize {
        self.param_start + offset
    }
}

/// A reference to a specific 2D point within an entity.
///
/// Used by constraints that operate on points (e.g. Coincident, Fixed).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointRef {
    /// A `Point` entity — the entity itself is the point.
    Point(EntityId),
    /// The start endpoint of a `Line` entity (params `[0,1]`).
    LineStart(EntityId),
    /// The end endpoint of a `Line` entity (params `[2,3]`).
    LineEnd(EntityId),
    /// The center of a `Circle` or `Arc` entity (params `[0,1]`).
    Center(EntityId),
    /// The start endpoint of an `Arc` entity (derived from center + radius + start_angle).
    ArcStart(EntityId),
    /// The end endpoint of an `Arc` entity (derived from center + radius + end_angle).
    ArcEnd(EntityId),
    /// The point of a `Contact` entity: where its curve is at its `t`
    /// (derived from the curve's parameters and `t`).
    OnCurve(EntityId),
}

impl PointRef {
    /// The entity this point belongs to.
    pub fn entity(&self) -> EntityId {
        match *self {
            PointRef::Point(id)
            | PointRef::LineStart(id)
            | PointRef::LineEnd(id)
            | PointRef::Center(id)
            | PointRef::ArcStart(id)
            | PointRef::ArcEnd(id)
            | PointRef::OnCurve(id) => id,
        }
    }

    /// The entity kinds this kind of reference may point into.
    pub fn expected_kinds(&self) -> &'static [EntityKind] {
        match self {
            PointRef::Point(_) => &[EntityKind::Point],
            PointRef::LineStart(_) | PointRef::LineEnd(_) => &[EntityKind::Line],
            PointRef::Center(_) => &[EntityKind::Circle, EntityKind::Arc],
            PointRef::ArcStart(_) | PointRef::ArcEnd(_) => &[EntityKind::Arc],
            PointRef::OnCurve(_) => &[EntityKind::Contact],
        }
    }

    /// Where the coordinates of this point are stored, as absolute indices
    /// into the sketch parameter vector; `None` for a point that is derived
    /// from others: an endpoint of an arc, a contact.
    pub(crate) fn stored(&self, entities: &[Entity]) -> Option<(usize, usize)> {
        let (id, first) = match *self {
            PointRef::Point(id) | PointRef::LineStart(id) | PointRef::Center(id) => (id, 0),
            PointRef::LineEnd(id) => (id, 2),
            PointRef::ArcStart(_) | PointRef::ArcEnd(_) | PointRef::OnCurve(_) => return None,
        };
        let e = &entities[id];
        Some((e.param(first), e.param(first + 1)))
    }

    /// Return the (x_param_idx, y_param_idx) absolute indices into the sketch
    /// parameter vector. For derived points, which have none — arc endpoints
    /// and contacts — returns those of the curve's first stored point (the
    /// center, a line's start) as a fallback; use `point_coords()` for the
    /// actual coordinates.
    pub fn param_indices(&self, entities: &[Entity]) -> (usize, usize) {
        self.stored(entities).unwrap_or_else(|| {
            let id = self.entity();
            match (entities[id].kind, entities[id].on) {
                // On no curve: all it has is its `t`.
                (EntityKind::Contact, None) => (entities[id].param(0), entities[id].param(0)),
                (_, on) => {
                    let curve = &entities[on.unwrap_or(id)];
                    (curve.param(0), curve.param(1))
                }
            }
        })
    }

    /// Compute the actual (x, y) coordinates of this point reference.
    /// For stored points (Point, LineStart, LineEnd, Center), reads directly
    /// from the parameter vector. For derived points (ArcStart, ArcEnd),
    /// computes center + radius * (cos(angle), sin(angle)), and for a contact
    /// the point of its curve at its `t`.
    pub fn point_coords(&self, params: &[f64], entities: &[Entity]) -> (f64, f64) {
        match self.stored(entities) {
            Some((x, y)) => (params[x], params[y]),
            None => curve::jet_at(*self, params, entities).point.into(),
        }
    }
}
