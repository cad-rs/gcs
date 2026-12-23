//! 3D geometric entity types and their parameter layout.
//!
//! All entity parameters are stored in a flat `Vec<f64>` owned by [`crate::space3d::SpaceSketch`].
//! Each entity records its `param_start` offset into that vector.
//!
//! | Kind        | Params (relative offsets)                              |
//! |-------------|--------------------------------------------------------|
//! | SpacePoint  | `[0]`=x, `[1]`=y, `[2]`=z                                    |
//! | SpaceLine   | `[0]`=x1, `[1]`=y1, `[2]`=z1, `[3]`=x2, `[4]`=y2, `[5]`=z2       |
//! | Plane       | `[0]`=nx, `[1]`=ny, `[2]`=nz, `[3]`=d (distance from origin)  |
//! | Sphere      | `[0]`=cx, `[1]`=cy, `[2]`=cz, `[3]`=r                          |
//! | Cylinder    | `[0..3]`=axis point, `[3..6]`=axis direction, `[6]`=radius  |
//! | Cone        | `[0..3]`=apex, `[3..6]`=axis direction, `[6]`=half-angle     |
//! | Torus       | `[0..3]`=centre, `[3..6]`=axis direction, `[6]`=major radius, `[7]`=minor radius |
//! | Variable    | `[0]`=the number                                        |
//! | SpaceCircle | `[0]`=cx, `[1]`=cy, `[2]`=cz, `[3]`=r, plus a fixed frame      |
//! | SpaceArc    | `[0]`=cx, `[1]`=cy, `[2]`=cz, `[3]`=r, plus a fixed frame      |
//!
//! Circles and arcs carry their plane orientation as *frame metadata*
//! ([`SpaceFrame3`]), not as parameters: a 3D-3 curve always lies on a
//! workplane (the sketch workplane or an explicit per-element frame), so the
//! orientation is datum geometry held constant. Their free parameters are the
//! center (3) and the radius (1) — exactly the degrees of freedom the solver
//! may move, matching the plane-local reduction of the editable model.

use crate::portable::Portable;
use glam::DVec3;

use crate::numerics;

/// Index into the entity list of a [`crate::space3d::SpaceSketch`].
pub type SpaceEntityId = usize;

/// The geometric kind of a 3D entity.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpaceEntityKind {
    /// A point: `x y z`.
    SpacePoint,
    /// A line segment: `x y z` of its start, then of its end.
    SpaceLine,
    /// A plane: its unit normal `x y z`, then its distance from the origin
    /// along it.
    Plane,
    /// A sphere: `x y z` of its centre, then its radius.
    Sphere,
    /// A cylinder: `x y z` of a point of its axis, the direction of its axis,
    /// then its radius.
    Cylinder,
    /// A full circle: center + radius parameters over a fixed frame.
    SpaceCircle,
    /// A circular arc: center + radius parameters over a fixed frame plus a
    /// start/end angle span in the frame.
    SpaceArc,
    /// A Bezier spline: `3 * num_control_points` parameters (each control
    /// point is a world-space (x, y, z) triple).
    SpaceSpline,
    /// A cone: its apex, the direction of its axis into it, and the angle
    /// between the axis and its side. One half of it: the other side of the
    /// apex is another cone.
    Cone,
    /// A torus: its centre, the direction of its axis, the radius of the circle
    /// the middle of its tube goes round and the radius of the tube.
    Torus,
    /// A number the dimensions can be worked out from (see
    /// [`crate::space3d::SpaceSketch::set_constraint_expression`]): one
    /// parameter, the number. No geometry.
    Variable,
    /// Where a workplane that moves is (see
    /// [`crate::space3d::SpaceSketch::free_workplane`]): `x y z` of its
    /// origin, then the turn, as a rotation vector, that takes its axes from
    /// where they were when it was let move to where they are. Its origin is
    /// a point ([`SpacePointRef::Point`]).
    Frame,
    /// A surface: `rows × cols` control points (`3 * rows * cols`
    /// parameters, `x y z` each, row after row). By itself a Bézier patch,
    /// the tensor product of Bézier curves of degree `rows − 1` across the
    /// rows (its `u`, from 0 to 1) and `cols − 1` along them (its `v`); with
    /// a [`SurfaceBasis`] ([`SpaceEntity::surface`]) a B-spline surface of as
    /// many pieces as its knots make, rational where it has weights (a NURBS
    /// surface: a piece of a sphere, a cylinder or a torus exactly). Its
    /// control points are points ([`SpacePointRef::Control`], numbered row
    /// after row); its normal is `S_u × S_v`. Past its edges it goes on as
    /// the polynomials of its edge pieces do.
    Surface,
}

impl SpaceEntityKind {
    /// Number of scalar parameters this entity type uses.
    ///
    /// For [`SpaceEntityKind::SpaceSpline`] this returns 0 because the count
    /// depends on the number of control points (stored per-entity in
    /// [`SpaceEntity::control_point_count`]); callers must use
    /// [`SpaceEntity::param_count()` for the per-entity count.
    pub fn param_count(self) -> usize {
        match self {
            SpaceEntityKind::SpacePoint => 3,
            SpaceEntityKind::SpaceLine => 6,
            SpaceEntityKind::Plane => 4,
            SpaceEntityKind::Sphere => 4,
            SpaceEntityKind::Cylinder => 7,
            SpaceEntityKind::SpaceCircle => 4,
            SpaceEntityKind::SpaceArc => 4,
            SpaceEntityKind::SpaceSpline => 0,
            SpaceEntityKind::Cone => 7,
            SpaceEntityKind::Torus => 8,
            SpaceEntityKind::Variable => 1,
            SpaceEntityKind::Frame => 6,
            SpaceEntityKind::Surface => 0,
        }
    }

    /// Whether this kind is a circular curve (circle or arc).
    pub fn is_curve(self) -> bool {
        matches!(
            self,
            SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc
        )
    }
}

/// The fixed in-plane frame of a circle/arc entity.
///
/// `normal` and `x_dir` are unit length and orthogonal; the in-plane Y axis
/// is `normal × x_dir`. Angles are measured in that frame (radians, right
/// handed around `normal`). The frame origin is the entity center itself.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpaceFrame3 {
    /// Unit plane normal.
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
    pub normal: DVec3,
    /// Unit in-plane X direction (start-angle reference).
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
    pub x_dir: DVec3,
    /// Arc start angle in radians (ignored by full circles).
    pub start_angle: f64,
    /// Arc end angle in radians (ignored by full circles).
    pub end_angle: f64,
}

impl SpaceFrame3 {
    /// The canonical world XY frame at angle zero (the fallback frame).
    pub const XY: SpaceFrame3 = SpaceFrame3 {
        normal: DVec3::Z,
        x_dir: DVec3::X,
        start_angle: 0.0,
        end_angle: 0.0,
    };

    /// Builds a sanitized frame deterministically.
    ///
    /// Degenerate input never panics and never produces NaN:
    /// - a non-finite or zero normal falls back to `+Z`;
    /// - the X direction is projected into the plane; a non-finite,
    ///   zero-length or parallel X direction falls back to a deterministic
    ///   axis helper (`gp_Ax2`-style: the coordinate axis least aligned with
    ///   the normal);
    /// - non-finite angles fall back to zero.
    pub fn sanitized(normal: DVec3, x_dir: DVec3, start_angle: f64, end_angle: f64) -> Self {
        let normal = if normal.is_finite() {
            normal.try_normalize().unwrap_or(DVec3::Z)
        } else {
            DVec3::Z
        };
        let projected = if x_dir.is_finite() {
            x_dir - normal * x_dir.dot(normal)
        } else {
            DVec3::ZERO
        };
        let x_dir = projected
            .try_normalize()
            .unwrap_or_else(|| normal.cross(least_aligned_axis(normal)).normalize());
        Self {
            normal,
            x_dir,
            start_angle: if start_angle.is_finite() {
                start_angle
            } else {
                0.0
            },
            end_angle: if end_angle.is_finite() {
                end_angle
            } else {
                0.0
            },
        }
    }

    /// The derived in-plane Y direction.
    #[inline]
    pub fn y_dir(&self) -> DVec3 {
        self.normal.cross(self.x_dir)
    }

    /// Unit radial direction at frame angle `angle`.
    #[inline]
    pub fn radial(&self, angle: f64) -> DVec3 {
        self.x_dir * angle.cosine() + self.y_dir() * angle.sine()
    }

    /// The arc span in radians, normalized into `(0, 2π]`.
    ///
    /// The end angle is re-expressed as `start + span`, so the arc always
    /// travels counter-clockwise (around `normal`) from the start angle.
    pub fn arc_span(&self) -> f64 {
        let tau = std::f64::consts::TAU;
        let mut span = (self.end_angle - self.start_angle) % tau;
        if span <= 0.0 {
            span += tau;
        }
        span
    }

    /// The normalized end angle (`start_angle + arc_span()`).
    pub fn normalized_end_angle(&self) -> f64 {
        self.start_angle + self.arc_span()
    }
}

/// The knots, degrees and weights of a B-spline surface
/// ([`SpaceEntityKind::Surface`] with [`SpaceEntity::surface`]): over the
/// B-spline functions `Nᵢ(u)` across its rows and `Mⱼ(v)` along them,
///
/// ```text
/// S(u, v) = Σ wᵢⱼ Nᵢ(u) Mⱼ(v) Pᵢⱼ / Σ wᵢⱼ Nᵢ(u) Mⱼ(v)
/// ```
///
/// for `u` and `v` between the knots each starts and ends at.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceBasis {
    /// Across the rows (`u`): the degree and the knots, one more than the
    /// rows and the degree. Its weights are left empty: they are the
    /// surface's (`weights`).
    pub u: crate::Spline,
    /// Along the rows (`v`): the same over the control points of a row.
    pub v: crate::Spline,
    /// The weight of each control point, row after row, all positive; empty
    /// when they are all the same.
    #[cfg_attr(feature = "serde", serde(default))]
    pub weights: Vec<f64>,
}

impl SurfaceBasis {
    /// What is wrong with it for `rows` rows of `cols` control points, to
    /// follow "the surface …", if anything.
    pub fn defect(&self, rows: usize, cols: usize) -> Option<&'static str> {
        if !(self.u.weights.is_empty() && self.v.weights.is_empty()) {
            return Some("has its weights in its own list, not in its knots'");
        }
        if self.u.defect(rows).is_some() {
            return Some("needs across its rows a degree below the rows and one knot more than both, in order");
        }
        if self.v.defect(cols).is_some() {
            return Some("needs along its rows a degree below the columns and one knot more than both, in order");
        }
        let positive = self.weights.iter().all(|w| w.is_finite() && *w > 0.0);
        if !(self.weights.is_empty() || self.weights.len() == rows * cols) || !positive {
            return Some("needs a positive weight for each control point, or none");
        }
        None
    }
}

/// Metadata for a single 3D entity stored in a [`crate::space3d::SpaceSketch`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub struct SpaceEntity {
    /// What it is.
    pub kind: SpaceEntityKind,
    /// Index of the first parameter in the sketch's flat `params` vector.
    pub param_start: usize,
    /// Fixed in-plane frame for [`SpaceEntityKind::SpaceCircle`] and
    /// [`SpaceEntityKind::SpaceArc`]; `None` for every other kind.
    #[cfg_attr(feature = "serde", serde(default))]
    pub frame: Option<SpaceFrame3>,
    /// Number of control points for [`SpaceEntityKind::SpaceSpline`] and
    /// [`SpaceEntityKind::Surface`]; 0 for every other kind.
    #[cfg_attr(feature = "serde", serde(default))]
    pub control_point_count: usize,
    /// How many rows of control points a [`SpaceEntityKind::Surface`] has
    /// (`control_point_count` is that many times the number in a row); 0
    /// for every other kind.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "crate::space3d::entity::is_zero")
    )]
    pub rows: usize,
    /// The knots, degrees and weights of a [`SpaceEntityKind::Surface`] that
    /// is a B-spline surface; `None` for a Bézier patch and every other kind.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub surface: Option<Box<SurfaceBasis>>,
    /// The knots, degree and weights of a [`SpaceEntityKind::SpaceSpline`]
    /// that is a B-spline (with weights, a NURBS) curve; `None` for a Bézier
    /// curve and every other kind. Its control points are the entity's.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub spline: Option<Box<crate::Spline>>,
}

#[cfg(feature = "serde")]
pub(crate) fn is_zero(n: &usize) -> bool {
    *n == 0
}

impl SpaceEntity {
    /// One of `kind` whose parameters start at `param_start`, with no frame
    /// and no control points.
    pub fn new(kind: SpaceEntityKind, param_start: usize) -> Self {
        Self {
            kind,
            param_start,
            frame: None,
            control_point_count: 0,
            rows: 0,
            surface: None,
            spline: None,
        }
    }

    /// Constructs a circle/arc entity carrying its fixed frame.
    pub fn with_frame(kind: SpaceEntityKind, param_start: usize, frame: SpaceFrame3) -> Self {
        Self {
            kind,
            param_start,
            frame: Some(frame),
            control_point_count: 0,
            rows: 0,
            surface: None,
            spline: None,
        }
    }

    /// Constructs a spline entity with a given control point count.
    pub fn with_control_points(kind: SpaceEntityKind, param_start: usize, count: usize) -> Self {
        Self {
            kind,
            param_start,
            frame: None,
            control_point_count: count,
            rows: 0,
            surface: None,
            spline: None,
        }
    }

    /// The indices of its parameters in the sketch's `params` vector.
    pub(crate) fn params(&self) -> std::ops::Range<usize> {
        self.param_start..self.param_start + self.param_count()
    }

    /// Per-entity parameter count (for [`SpaceEntityKind::SpaceSpline`],
    /// which depends on the control point count).
    #[inline]
    pub fn param_count(&self) -> usize {
        match self.kind {
            SpaceEntityKind::SpaceSpline | SpaceEntityKind::Surface => self.control_point_count * 3,
            other => other.param_count(),
        }
    }

    /// Absolute parameter index for a relative offset within this entity.
    #[inline]
    pub fn param(&self, offset: usize) -> usize {
        self.param_start + offset
    }

    /// The fixed frame of a circle/arc entity (the canonical XY frame when a
    /// hand-built entity omits it).
    #[inline]
    pub fn curve_frame(&self) -> SpaceFrame3 {
        self.frame.unwrap_or(SpaceFrame3::XY)
    }
}

/// The coordinate axis least aligned with `v`: what to cross `v` with for a
/// direction square to it that does not jitter between nearby `v`.
pub(crate) fn least_aligned_axis(v: DVec3) -> DVec3 {
    let a = v.abs();
    if a.x <= a.y && a.x <= a.z {
        DVec3::X
    } else if a.y <= a.z {
        DVec3::Y
    } else {
        DVec3::Z
    }
}

/// How small a length counts as collapsed, next to the drawing `params`
/// describe: a millionth of its [`extent`](numerics::extent), and never zero.
pub(crate) fn collapse_tolerance(params: &[f64]) -> f64 {
    1.0e-6 * numerics::extent(params)
}

/// Whether an entity has collapsed: a line of no length, a plane normal or
/// cylinder axis of no length, a sphere, cylinder, circle or arc of no
/// radius, a cone or a torus without an axis or a torus without a tube. `p` is
/// the entity's own parameters and `tiny` what counts as
/// zero (see [`collapse_tolerance`]).
///
/// Such a configuration satisfies equations that the geometry it stands
/// for cannot: every relation between two directions is stated as a cross
/// product, which the zero vector meets whatever it is crossed with, so
/// two plane normals that contradict each other are "met" by a plane with
/// no normal at all. A solve that ends there has solved nothing, and a
/// conflict search does not count it as a solution either.
pub(crate) fn has_collapsed(kind: SpaceEntityKind, p: &[f64], tiny: f64) -> bool {
    let norm = |a: &[f64]| a.iter().map(|v| v * v).sum::<f64>().sqrt();
    match kind {
        SpaceEntityKind::SpaceLine => norm(&[p[3] - p[0], p[4] - p[1], p[5] - p[2]]) < tiny,
        SpaceEntityKind::Plane => norm(&p[0..3]) < tiny,
        SpaceEntityKind::Sphere | SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc => {
            p[3].abs() < tiny
        }
        SpaceEntityKind::Cylinder => norm(&p[3..6]) < tiny || p[6].abs() < tiny,
        SpaceEntityKind::Cone => norm(&p[3..6]) < tiny,
        SpaceEntityKind::Torus => norm(&p[3..6]) < tiny || p[7].abs() < tiny,
        SpaceEntityKind::SpacePoint
        | SpaceEntityKind::SpaceSpline
        | SpaceEntityKind::Surface
        | SpaceEntityKind::Variable
        | SpaceEntityKind::Frame => false,
    }
}
/// A reference to a specific 3D point within an entity.
///
/// Used by constraints that operate on points.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SpacePointRef {
    /// A `SpacePoint` entity — the entity itself is the point.
    Point(SpaceEntityId),
    /// The start endpoint of a `SpaceLine` entity (params `[0,1,2]`).
    LineStart(SpaceEntityId),
    /// The end endpoint of a `SpaceLine` entity (params `[3,4,5]`).
    LineEnd(SpaceEntityId),
    /// The center of a `Sphere` entity (params `[0,1,2]`).
    SphereCenter(SpaceEntityId),
    /// The center of a `SpaceCircle` entity (params `[0,1,2]`).
    CircleCenter(SpaceEntityId),
    /// The center of a `SpaceArc` entity (params `[0,1,2]`).
    ArcCenter(SpaceEntityId),
    /// The apex of a `Cone` entity (params `[0,1,2]`).
    ConeApex(SpaceEntityId),
    /// The centre of a `Torus` entity (params `[0,1,2]`).
    TorusCenter(SpaceEntityId),
    /// A control point of a `SpaceSpline` entity (params `[3 index, 3 index + 1,
    /// 3 index + 2]`), from nought: the first and the last are where the
    /// curve starts and ends (as [`crate::entity::PointRef::Control`] of a 2D
    /// one).
    Control {
        /// The spline.
        spline: SpaceEntityId,
        /// Which of its control points.
        index: usize,
    },
    /// A point of the 2D sketch on a workplane of the 3D sketch (see
    /// [`crate::space3d::SpaceSketch::add_workplane`]): where it is in space is
    /// where the plane has it.
    OnWorkplane {
        /// The workplane.
        workplane: crate::space3d::WorkplaneId,
        /// The point of its sketch.
        point: crate::entity::PointRef,
    },
}

impl SpacePointRef {
    /// The same point, its 3D entity `f` of that and a point of a workplane
    /// `on` of that (see [`crate::space3d::SpaceSketch::compact`]).
    pub(crate) fn renumbered(
        self,
        f: &mut dyn FnMut(SpaceEntityId) -> SpaceEntityId,
        on: &mut dyn FnMut(
            crate::space3d::WorkplaneId,
            crate::entity::PointRef,
        ) -> crate::entity::PointRef,
    ) -> Self {
        match self {
            SpacePointRef::Point(id) => SpacePointRef::Point(f(id)),
            SpacePointRef::LineStart(id) => SpacePointRef::LineStart(f(id)),
            SpacePointRef::LineEnd(id) => SpacePointRef::LineEnd(f(id)),
            SpacePointRef::SphereCenter(id) => SpacePointRef::SphereCenter(f(id)),
            SpacePointRef::CircleCenter(id) => SpacePointRef::CircleCenter(f(id)),
            SpacePointRef::ArcCenter(id) => SpacePointRef::ArcCenter(f(id)),
            SpacePointRef::ConeApex(id) => SpacePointRef::ConeApex(f(id)),
            SpacePointRef::TorusCenter(id) => SpacePointRef::TorusCenter(f(id)),
            SpacePointRef::Control { spline, index } => SpacePointRef::Control {
                spline: f(spline),
                index,
            },
            SpacePointRef::OnWorkplane { workplane, point } => SpacePointRef::OnWorkplane {
                workplane,
                point: on(workplane, point),
            },
        }
    }

    /// A point of the sketch on workplane `workplane`.
    pub fn on(workplane: crate::space3d::WorkplaneId, point: crate::entity::PointRef) -> Self {
        SpacePointRef::OnWorkplane { workplane, point }
    }

    /// The workplane and the point of its sketch, of a point on one.
    pub fn workplane(&self) -> Option<(crate::space3d::WorkplaneId, crate::entity::PointRef)> {
        match *self {
            SpacePointRef::OnWorkplane { workplane, point } => Some((workplane, point)),
            _ => None,
        }
    }

    /// The entity this reference points into: of a point of a workplane, the
    /// entity of its own sketch (see [`SpacePointRef::workplane`]).
    pub fn entity(&self) -> SpaceEntityId {
        match *self {
            SpacePointRef::OnWorkplane { point, .. } => point.entity(),
            SpacePointRef::Point(id)
            | SpacePointRef::LineStart(id)
            | SpacePointRef::LineEnd(id)
            | SpacePointRef::SphereCenter(id)
            | SpacePointRef::CircleCenter(id)
            | SpacePointRef::ArcCenter(id)
            | SpacePointRef::ConeApex(id)
            | SpacePointRef::TorusCenter(id)
            | SpacePointRef::Control { spline: id, .. } => id,
        }
    }

    /// The entity kinds this reference is valid for. The two curve centres
    /// accept a circle or an arc alike: both store the centre in the same
    /// place and every curve constraint treats them the same way.
    pub fn expected_kinds(&self) -> &'static [SpaceEntityKind] {
        match self {
            SpacePointRef::Point(_) => &[SpaceEntityKind::SpacePoint, SpaceEntityKind::Frame],
            SpacePointRef::LineStart(_) | SpacePointRef::LineEnd(_) => {
                &[SpaceEntityKind::SpaceLine]
            }
            SpacePointRef::SphereCenter(_) => &[SpaceEntityKind::Sphere],
            SpacePointRef::CircleCenter(_) | SpacePointRef::ArcCenter(_) => {
                &[SpaceEntityKind::SpaceCircle, SpaceEntityKind::SpaceArc]
            }
            SpacePointRef::ConeApex(_) => &[SpaceEntityKind::Cone],
            SpacePointRef::TorusCenter(_) => &[SpaceEntityKind::Torus],
            SpacePointRef::Control { .. } => {
                &[SpaceEntityKind::SpaceSpline, SpaceEntityKind::Surface]
            }
            SpacePointRef::OnWorkplane { .. } => &[],
        }
    }

    /// The current coordinates of the referenced point, of an entity of the 3D
    /// sketch (one of a workplane panics: see
    /// [`crate::space3d::SpaceSketch::point_position`]).
    pub fn point_coords(&self, params: &[f64], entities: &[SpaceEntity]) -> (f64, f64, f64) {
        let (x, y, z) = self.param_indices(entities);
        (params[x], params[y], params[z])
    }

    /// Return the (x_param_idx, y_param_idx, z_param_idx) absolute indices
    /// into the sketch parameter vector, of a point of an entity of the 3D
    /// sketch. A point of a workplane has none: it panics.
    pub fn param_indices(&self, entities: &[SpaceEntity]) -> (usize, usize, usize) {
        assert!(
            self.workplane().is_none(),
            "{self:?} is a point of a workplane, not of an entity of the 3D sketch"
        );
        let first = match *self {
            SpacePointRef::LineEnd(_) => 3,
            SpacePointRef::Control { index, .. } => 3 * index,
            _ => 0,
        };
        let e = &entities[self.entity()];
        (e.param(first), e.param(first + 1), e.param(first + 2))
    }
}

impl From<SpaceEntityId> for SpacePointRef {
    fn from(id: SpaceEntityId) -> Self {
        SpacePointRef::Point(id)
    }
}
