//! 3D geometric constraints and their residual equations.
//!
//! Each [`SpaceConstraint`] variant encodes one or more scalar equations f(x)=0.
//! The [`SpaceConstraint::residuals`] method evaluates those equations given the
//! current parameter vector, and [`SpaceConstraint::equation_count`] returns how
//! many equations the constraint contributes.

use crate::portable::Portable;
use glam::DVec3;

use crate::solver::SOLVER_NORM_TOL;
use crate::space3d::copies::{self, Copied, SpaceBy};
use crate::space3d::entity::{
    SpaceEntity, SpaceEntityId, SpaceEntityKind, SpacePointRef, SurfaceBasis,
};

/// A geometric constraint between 3D space entities.
// Each variant's documentation says what its fields are, which a line on
// each field would only say again.
#[allow(missing_docs)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub enum SpaceConstraint {
    // ── Point constraints ────────────────────────────────────────────────────
    /// Two points occupy the same location in 3D. (3 equations)
    Coincident(SpacePointRef, SpacePointRef),

    /// A point is fixed at a specific (x, y, z) location. (3 equations)
    Fixed {
        point: SpacePointRef,
        x: f64,
        y: f64,
        z: f64,
    },

    // ── Distance ─────────────────────────────────────────────────────────────
    /// Euclidean distance between two points equals `distance`. (1 equation)
    PointDistance {
        p1: SpacePointRef,
        p2: SpacePointRef,
        distance: f64,
    },

    /// Directed distance between two points along a direction:
    /// `(p1 − p2)·dir̂ = distance`. (1 equation)
    ///
    /// The direction is normalized internally; the sign follows the
    /// argument order, matching the 2D `DistanceX`/`DistanceY` discipline.
    PointDistanceAlongDir {
        p1: SpacePointRef,
        p2: SpacePointRef,
        dx: f64,
        dy: f64,
        dz: f64,
        distance: f64,
    },

    /// Length of a SpaceLine entity equals `length`. (1 equation)
    LineLength { line: SpaceEntityId, length: f64 },

    // ── Point-on-entity constraints ──────────────────────────────────────────
    /// A point lies on a line (infinite extension). (2 equations)
    PointOnLine {
        point: SpacePointRef,
        line: SpaceEntityId,
    },

    /// A point lies on a plane. (1 equation)
    PointOnPlane {
        point: SpacePointRef,
        plane: SpaceEntityId,
    },

    /// A point lies on a sphere surface. (1 equation)
    PointOnSphere {
        point: SpacePointRef,
        sphere: SpaceEntityId,
    },

    // ── Line orientation ─────────────────────────────────────────────────────
    /// A SpaceLine is parallel to a given direction vector (dx, dy, dz). (2 equations)
    /// The direction is normalized internally.
    LineParallelToDir {
        line: SpaceEntityId,
        dx: f64,
        dy: f64,
        dz: f64,
    },

    /// A SpaceLine is parallel to another SpaceLine. (2 equations)
    LineParallelLine(SpaceEntityId, SpaceEntityId),

    /// A SpaceLine is perpendicular to another SpaceLine. (1 equation)
    LinePerpendicularLine(SpaceEntityId, SpaceEntityId),

    /// Two SpaceLines have equal length. (1 equation: the difference of the
    /// lengths)
    EqualLineLength(SpaceEntityId, SpaceEntityId),

    // ── Plane constraints ────────────────────────────────────────────────────
    /// A plane has a fixed normal direction (nx, ny, nz). (2 equations)
    /// The normal is normalized internally.
    PlaneNormal {
        plane: SpaceEntityId,
        nx: f64,
        ny: f64,
        nz: f64,
    },

    /// Two planes are parallel (normals are parallel). (2 equations)
    PlaneParallel(SpaceEntityId, SpaceEntityId),

    /// Two planes are perpendicular (normals are orthogonal). (1 equation)
    PlanePerpendicular(SpaceEntityId, SpaceEntityId),

    /// A line lies in a plane (both endpoints on the plane). (2 equations)
    LineInPlane {
        line: SpaceEntityId,
        plane: SpaceEntityId,
    },

    /// A line is perpendicular to a plane (line direction parallel to plane normal). (2 equations)
    LinePerpendicularPlane {
        line: SpaceEntityId,
        plane: SpaceEntityId,
    },

    /// A line is parallel to a plane (line direction perpendicular to plane normal). (1 equation)
    LineParallelPlane {
        line: SpaceEntityId,
        plane: SpaceEntityId,
    },

    // ── Sphere constraints ───────────────────────────────────────────────────
    /// Sphere radius equals a fixed value. (1 equation)
    SphereRadius { sphere: SpaceEntityId, radius: f64 },

    /// Two spheres are tangent (distance between centers = sum/diff of radii). (1 equation)
    SphereTangent {
        s1: SpaceEntityId,
        s2: SpaceEntityId,
        external: bool,
    },

    /// Two spheres have equal radius. (1 equation)
    EqualSphereRadius(SpaceEntityId, SpaceEntityId),

    // ── Angle ────────────────────────────────────────────────────────────────
    /// Angle between two lines equals `angle_rad`. (1 equation)
    AngleLineLine {
        l1: SpaceEntityId,
        l2: SpaceEntityId,
        angle_rad: f64,
    },

    /// Angle between two planes equals `angle_rad`. (1 equation)
    AnglePlanePlane {
        p1: SpaceEntityId,
        p2: SpaceEntityId,
        angle_rad: f64,
    },

    /// Angle between a line and a plane equals `angle_rad`. (1 equation)
    AngleLinePlane {
        line: SpaceEntityId,
        plane: SpaceEntityId,
        angle_rad: f64,
    },

    /// The angle between the axis of a cylinder, a cone or a torus (the way
    /// it is stored, into a cone) and the direction `(dx, dy, dz)` equals
    /// `angle_rad`. (1 equation) How the axis of such a shape is turned: three of
    /// them about the coordinate axes hold it, as a line's direction is
    /// held.
    AxisAngle {
        shape: SpaceEntityId,
        dx: f64,
        dy: f64,
        dz: f64,
        angle_rad: f64,
    },

    // ── Distance (entity to entity) ──────────────────────────────────────────
    /// Distance from a point to a plane equals `distance`. (1 equation)
    PointPlaneDistance {
        point: SpacePointRef,
        plane: SpaceEntityId,
        distance: f64,
    },

    /// Distance from a point to the infinite line through the ends of a line
    /// equals `distance`. (1 equation)
    ///
    /// It has no slope where it is nothing: a point on a line is
    /// [`SpaceConstraint::PointOnLine`].
    PointLineDistance {
        point: SpacePointRef,
        line: SpaceEntityId,
        distance: f64,
    },

    /// Distance between two lines along the one line square to both equals
    /// `distance`, signed by the direction of `d1 × d2` (the directions from
    /// start to end): nothing where they cross. (1 equation)
    ///
    /// Two parallel lines have no such line, and this has no slope where they
    /// are: the distance between them is a [`SpaceConstraint::PointLineDistance`]
    /// from an end of one to the other.
    LineLineDistance {
        l1: SpaceEntityId,
        l2: SpaceEntityId,
        distance: f64,
    },

    /// How far the second plane is from the first along the first's normal
    /// equals `distance`, signed: of two parallel planes, the distance between
    /// them. (1 equation)
    PlanePlaneDistance {
        p1: SpaceEntityId,
        p2: SpaceEntityId,
        distance: f64,
    },

    // ── Cylinder constraints ─────────────────────────────────────────────────
    /// Two Cylinder/Sphere entities share the same center. (3 equations)
    Concentric3D(SpaceEntityId, SpaceEntityId),

    /// Cylinder radius equals a fixed value. (1 equation)
    CylinderRadius {
        cylinder: SpaceEntityId,
        radius: f64,
    },

    /// A point lies on a cylinder surface. (1 equation)
    PointOnCylinder {
        point: SpacePointRef,
        cylinder: SpaceEntityId,
    },

    /// Two cylinders with parallel axes are tangent. (1 equation)
    CylinderTangent {
        c1: SpaceEntityId,
        c2: SpaceEntityId,
        external: bool,
    },

    /// A plane is tangent to a sphere. (1 equation)
    PlaneTangentToSphere {
        plane: SpaceEntityId,
        sphere: SpaceEntityId,
    },

    // ── Cones and tori ───────────────────────────────────────────────────────
    /// A point lies on a cone: on the half of it that its axis points into.
    /// (1 equation: the distance from the surface, near it)
    PointOnCone {
        point: SpacePointRef,
        cone: SpaceEntityId,
    },

    /// The angle between a cone's axis and its side equals `angle` (radians).
    /// (1 equation)
    ConeAngle { cone: SpaceEntityId, angle: f64 },

    /// A point lies on a torus. (1 equation: the distance from the surface)
    PointOnTorus {
        point: SpacePointRef,
        torus: SpaceEntityId,
    },

    /// The radius of the circle the middle of a torus goes round equals
    /// `radius`. (1 equation)
    TorusMajorRadius { torus: SpaceEntityId, radius: f64 },

    /// The radius of the tube of a torus equals `radius`. (1 equation)
    TorusMinorRadius { torus: SpaceEntityId, radius: f64 },

    /// A point lies on a Bézier surface patch ([`SpaceEntityKind::Surface`]).
    /// (1 equation: how far it is along the normal from the point of the
    /// patch nearest it)
    ///
    /// The point it is nearest to is found anew at each evaluation, as a
    /// spline's is ([`SpaceConstraint::PointOnSpline`]). Past an edge of the
    /// patch the surface is taken to go on as its polynomials do: a point
    /// there is on the patch continued.
    PointOnSurface {
        point: SpacePointRef,
        surface: SpaceEntityId,
    },

    /// A point is `distance` from a surface, signed: positive on the side its
    /// normal points to — outside a sphere, a cylinder, a cone and a torus,
    /// along a plane's normal, along `S_u × S_v` of a Bézier patch. (1
    /// equation) At nothing it is on it, as `PointOnSphere`, `PointOnPlane`
    /// and the rest have it.
    PointSurfaceDistance {
        point: SpacePointRef,
        surface: SpaceEntityId,
        distance: f64,
    },

    // ── Circle/arc constraints (3D-3) ────────────────────────────────────────
    /// A point lies on a circle: it is in the circle's plane and at the
    /// radius in that plane. (2 equations)
    ///
    /// Equation 1 is the signed plane distance; equation 2 is the squared
    /// in-plane radius `|u|² − (u·n)² − r²` (smooth everywhere, no square
    /// root, and exactly the squared 2D radial residual when the circle lies
    /// on a workplane).
    PointOnCircle {
        point: SpacePointRef,
        circle: SpaceEntityId,
    },

    /// A point lies on the supporting circle of an arc. (2 equations)
    ///
    /// The equations are [`SpaceConstraint::PointOnCircle`]'s; the arc span
    /// is enforced by the editable-model translation, which projects an
    /// out-of-span point onto the nearer arc endpoint before solving (the
    /// same stick-to-the-endpoint behavior a 2D point-on-arc constraint has
    /// when dragged past its span).
    PointOnArc {
        point: SpacePointRef,
        arc: SpaceEntityId,
    },

    /// A line is tangent to a circle/arc: the distance from the center to
    /// the infinite line equals the radius. (1 equation)
    ///
    /// In 3D the distance is the perpendicular distance to the line; when
    /// the line and the circle share the workplane this is exactly the 2D
    /// `dist(center, line) − r` equation.
    LineTangentCircle {
        line: SpaceEntityId,
        circle: SpaceEntityId,
    },

    /// Two circles/arcs are tangent (center distance = sum or absolute
    /// difference of radii). (1 equation)
    CircleCircleTangent {
        c1: SpaceEntityId,
        c2: SpaceEntityId,
        external: bool,
    },

    /// Two circles/arcs have equal radius. (1 equation)
    EqualRadius(SpaceEntityId, SpaceEntityId),

    /// Circle/arc radius equals a fixed value. (1 equation)
    CircleRadius { circle: SpaceEntityId, radius: f64 },

    /// A point is the midpoint of a line segment. (3 equations)
    Midpoint {
        point: SpacePointRef,
        line: SpaceEntityId,
    },

    /// Two points are mirror images about a line: their midpoint lies on the
    /// line (2 equations) and the segment joining them is perpendicular to
    /// the line (1 equation). (3 equations)
    Symmetric {
        p1: SpacePointRef,
        p2: SpacePointRef,
        line: SpaceEntityId,
    },

    /// Two points are mirror images in a plane: the second is where the first
    /// is reflected to. (3 equations)
    SymmetricPlane {
        p1: SpacePointRef,
        p2: SpacePointRef,
        plane: SpaceEntityId,
    },

    /// A point coincides with one endpoint of an arc (the frame's start
    /// angle or its normalized end angle). (3 equations)
    PointAtArcEndpoint {
        point: SpacePointRef,
        arc: SpaceEntityId,
        at_start: bool,
    },

    // ── Spline constraints (3D-4) ──────────────────────────────────────────
    /// A point lies on a Bezier spline curve. (2 equations)
    ///
    /// The residual is the vector from the point to the nearest point on the
    /// curve, projected onto the plane perpendicular to the curve tangent at
    /// that point. The component along the tangent is free (the point can
    /// slide along the curve).
    PointOnSpline {
        point: SpacePointRef,
        spline: SpaceEntityId,
    },
    /// A point coincides with a spline endpoint (start or end control point).
    /// (3 equations)
    SplineEndpoint {
        point: SpacePointRef,
        spline: SpaceEntityId,
        at_start: bool,
    },
    /// A control point is the midpoint of two other control points on the
    /// same spline. (3 equations)
    SplineControlPointMidpoint {
        spline: SpaceEntityId,
        midpoint_index: usize,
        first_index: usize,
        second_index: usize,
    },
    /// Two control points on the same spline are mirror images about a line.
    /// (3 equations)
    SplineControlPointSymmetric {
        spline: SpaceEntityId,
        first_index: usize,
        second_index: usize,
        line: SpaceEntityId,
    },

    // ── Variables ────────────────────────────────────────────────────────────
    /// A variable ([`SpaceEntityKind::Variable`]) is worth `value`: its
    /// dimension, which an expression can give too (see
    /// [`crate::space3d::SpaceSketch::set_constraint_expression`]).
    /// (1 equation)
    VariableValue { variable: SpaceEntityId, value: f64 },

    // ── Copies ───────────────────────────────────────────────────────────────
    /// The entity `is` is the image of `of` under `by`: mirrored in a plane,
    /// moved, or turned about a line (see [`crate::space3d::copies`] and
    /// [`crate::space3d::SpaceSketch::add_copy`]). As many equations as the
    /// entity has freedoms: three for a point, six for a line, five for a
    /// cylinder, three for a plane. The angle of a turn is its value.
    Copy {
        of: SpaceEntityId,
        is: SpaceEntityId,
        by: Box<SpaceBy>,
    },
}

impl SpaceConstraint {
    /// It with every 3D entity it refers to `f` of that, and every point of a
    /// workplane `on` of that. What a host keeps of a sketch that it compacts
    /// ([`crate::space3d::SpaceSketch::compact`]) it renumbers with this and
    /// the [`crate::space3d::SpaceRenumbering`].
    pub fn renumber(
        &mut self,
        f: &mut dyn FnMut(SpaceEntityId) -> SpaceEntityId,
        on: &mut dyn FnMut(
            crate::space3d::WorkplaneId,
            crate::entity::PointRef,
        ) -> crate::entity::PointRef,
    ) {
        for p in self.points_mut() {
            *p = p.renumbered(f, on);
        }
        let id = |e: &mut SpaceEntityId, f: &mut dyn FnMut(SpaceEntityId) -> SpaceEntityId| {
            *e = f(*e);
        };
        match self {
            SpaceConstraint::Coincident(..)
            | SpaceConstraint::Fixed { .. }
            | SpaceConstraint::PointDistance { .. }
            | SpaceConstraint::PointDistanceAlongDir { .. } => {}
            SpaceConstraint::LineLength { line: e, .. }
            | SpaceConstraint::LineParallelToDir { line: e, .. }
            | SpaceConstraint::PointOnLine { line: e, .. }
            | SpaceConstraint::Midpoint { line: e, .. }
            | SpaceConstraint::PointOnPlane { plane: e, .. }
            | SpaceConstraint::PointPlaneDistance { plane: e, .. }
            | SpaceConstraint::PointOnSphere { sphere: e, .. }
            | SpaceConstraint::PlaneNormal { plane: e, .. }
            | SpaceConstraint::SphereRadius { sphere: e, .. }
            | SpaceConstraint::CylinderRadius { cylinder: e, .. }
            | SpaceConstraint::PointOnCylinder { cylinder: e, .. }
            | SpaceConstraint::PointOnCircle { circle: e, .. }
            | SpaceConstraint::PointOnArc { arc: e, .. }
            | SpaceConstraint::CircleRadius { circle: e, .. }
            | SpaceConstraint::Symmetric { line: e, .. }
            | SpaceConstraint::SymmetricPlane { plane: e, .. }
            | SpaceConstraint::PointLineDistance { line: e, .. }
            | SpaceConstraint::PointOnCone { cone: e, .. }
            | SpaceConstraint::ConeAngle { cone: e, .. }
            | SpaceConstraint::PointOnTorus { torus: e, .. }
            | SpaceConstraint::TorusMajorRadius { torus: e, .. }
            | SpaceConstraint::TorusMinorRadius { torus: e, .. }
            | SpaceConstraint::PointOnSurface { surface: e, .. }
            | SpaceConstraint::PointSurfaceDistance { surface: e, .. }
            | SpaceConstraint::PointAtArcEndpoint { arc: e, .. }
            | SpaceConstraint::PointOnSpline { spline: e, .. }
            | SpaceConstraint::SplineEndpoint { spline: e, .. }
            | SpaceConstraint::SplineControlPointMidpoint { spline: e, .. }
            | SpaceConstraint::AxisAngle { shape: e, .. }
            | SpaceConstraint::VariableValue { variable: e, .. } => id(e, f),
            SpaceConstraint::Copy { of, is, by } => {
                id(of, f);
                id(is, f);
                by.renumber_entity(f);
            }
            SpaceConstraint::LineParallelLine(a, b)
            | SpaceConstraint::LinePerpendicularLine(a, b)
            | SpaceConstraint::EqualLineLength(a, b)
            | SpaceConstraint::AngleLineLine { l1: a, l2: b, .. }
            | SpaceConstraint::PlaneParallel(a, b)
            | SpaceConstraint::PlanePerpendicular(a, b)
            | SpaceConstraint::AnglePlanePlane { p1: a, p2: b, .. }
            | SpaceConstraint::LineInPlane { line: a, plane: b }
            | SpaceConstraint::LinePerpendicularPlane { line: a, plane: b }
            | SpaceConstraint::LineParallelPlane { line: a, plane: b }
            | SpaceConstraint::AngleLinePlane {
                line: a, plane: b, ..
            }
            | SpaceConstraint::SphereTangent { s1: a, s2: b, .. }
            | SpaceConstraint::EqualSphereRadius(a, b)
            | SpaceConstraint::Concentric3D(a, b)
            | SpaceConstraint::CylinderTangent { c1: a, c2: b, .. }
            | SpaceConstraint::PlaneTangentToSphere {
                plane: a,
                sphere: b,
            }
            | SpaceConstraint::LineTangentCircle { line: a, circle: b }
            | SpaceConstraint::CircleCircleTangent { c1: a, c2: b, .. }
            | SpaceConstraint::EqualRadius(a, b)
            | SpaceConstraint::LineLineDistance { l1: a, l2: b, .. }
            | SpaceConstraint::PlanePlaneDistance { p1: a, p2: b, .. }
            | SpaceConstraint::SplineControlPointSymmetric {
                spline: a, line: b, ..
            } => {
                id(a, f);
                id(b, f);
            }
        }
    }

    pub(crate) fn points_mut(&mut self) -> Vec<&mut SpacePointRef> {
        match self {
            SpaceConstraint::Coincident(p1, p2)
            | SpaceConstraint::PointDistance { p1, p2, .. }
            | SpaceConstraint::PointDistanceAlongDir { p1, p2, .. }
            | SpaceConstraint::Symmetric { p1, p2, .. }
            | SpaceConstraint::SymmetricPlane { p1, p2, .. } => vec![p1, p2],
            SpaceConstraint::Fixed { point, .. }
            | SpaceConstraint::PointOnLine { point, .. }
            | SpaceConstraint::PointOnPlane { point, .. }
            | SpaceConstraint::PointOnSphere { point, .. }
            | SpaceConstraint::PointPlaneDistance { point, .. }
            | SpaceConstraint::PointLineDistance { point, .. }
            | SpaceConstraint::PointOnCylinder { point, .. }
            | SpaceConstraint::PointOnCone { point, .. }
            | SpaceConstraint::PointOnTorus { point, .. }
            | SpaceConstraint::PointOnSurface { point, .. }
            | SpaceConstraint::PointSurfaceDistance { point, .. }
            | SpaceConstraint::PointOnCircle { point, .. }
            | SpaceConstraint::PointOnArc { point, .. }
            | SpaceConstraint::Midpoint { point, .. }
            | SpaceConstraint::PointAtArcEndpoint { point, .. }
            | SpaceConstraint::PointOnSpline { point, .. }
            | SpaceConstraint::SplineEndpoint { point, .. } => vec![point],
            SpaceConstraint::Copy { by, .. } => by.points_mut(),
            _ => Vec::new(),
        }
    }

    /// The points it names.
    pub(crate) fn points(&self) -> Vec<SpacePointRef> {
        self.clone().points_mut().into_iter().map(|p| *p).collect()
    }

    // ── Convenience constructors ─────────────────────────────────────────────

    /// [`SpaceConstraint::Fixed`]: `point` held at `(x, y, z)`.
    pub fn fix_point(point: impl Into<SpacePointRef>, x: f64, y: f64, z: f64) -> Self {
        SpaceConstraint::Fixed {
            point: point.into(),
            x,
            y,
            z,
        }
    }

    /// [`SpaceConstraint::PointDistance`]: `p1` and `p2` `distance` apart.
    pub fn point_distance(
        p1: impl Into<SpacePointRef>,
        p2: impl Into<SpacePointRef>,
        distance: f64,
    ) -> Self {
        SpaceConstraint::PointDistance {
            p1: p1.into(),
            p2: p2.into(),
            distance,
        }
    }

    /// [`SpaceConstraint::Coincident`]: `p1` and `p2` in one place.
    pub fn coincident(p1: impl Into<SpacePointRef>, p2: impl Into<SpacePointRef>) -> Self {
        SpaceConstraint::Coincident(p1.into(), p2.into())
    }

    // ── Equation count ───────────────────────────────────────────────────────

    /// Number of scalar equations this constraint contributes, of the
    /// entities `entities` (how many a copy has depends on what it copies).
    pub fn equation_count(&self, entities: &[SpaceEntity]) -> usize {
        match self {
            SpaceConstraint::Copy { of, is, by } => {
                Copied::new(*of, *is, by, entities).equation_count()
            }
            SpaceConstraint::Coincident(..)
            | SpaceConstraint::Fixed { .. }
            | SpaceConstraint::Concentric3D(..)
            | SpaceConstraint::Midpoint { .. }
            | SpaceConstraint::Symmetric { .. }
            | SpaceConstraint::SymmetricPlane { .. }
            | SpaceConstraint::PointAtArcEndpoint { .. }
            | SpaceConstraint::SplineEndpoint { .. }
            | SpaceConstraint::SplineControlPointMidpoint { .. }
            | SpaceConstraint::SplineControlPointSymmetric { .. } => 3,
            SpaceConstraint::PointOnCircle { .. } | SpaceConstraint::PointOnArc { .. } => 2,
            SpaceConstraint::PointOnSpline { .. } => 2,
            SpaceConstraint::PointOnLine { .. }
            | SpaceConstraint::PlaneNormal { .. }
            | SpaceConstraint::PlaneParallel(..)
            | SpaceConstraint::LineInPlane { .. }
            | SpaceConstraint::LinePerpendicularPlane { .. }
            | SpaceConstraint::LineParallelToDir { .. }
            | SpaceConstraint::LineParallelLine(..) => 2,
            _ => 1,
        }
    }

    // ── Residual evaluation ──────────────────────────────────────────────────

    /// Evaluate the constraint residuals f(x) into `out`.
    ///
    /// `out` must have length == `equation_count()`.
    pub fn residuals(&self, params: &[f64], entities: &[SpaceEntity], out: &mut [f64]) {
        let at = |p: &SpacePointRef| point(params, entities, p);
        let line = |id: &SpaceEntityId| line_dir(params, &entities[*id]);
        let normal = |id: &SpaceEntityId| plane_normal(params, &entities[*id]);
        // Parameter `k` of an entity, and the three from `k` on.
        let param = |id: &SpaceEntityId, k: usize| params[entities[*id].param(k)];
        let triple = |id: &SpaceEntityId, k: usize| vec3(params, entities[*id].param(k));
        match self {
            // ── Points ───────────────────────────────────────────────────────
            SpaceConstraint::Coincident(p1, p2) => (at(p1) - at(p2)).write_to_slice(out),
            SpaceConstraint::Fixed { point, x, y, z } => {
                (at(point) - DVec3::new(*x, *y, *z)).write_to_slice(out);
            }
            SpaceConstraint::PointDistance { p1, p2, distance } => {
                out[0] = (at(p1) - at(p2)).length() - distance;
            }
            SpaceConstraint::PointDistanceAlongDir {
                p1,
                p2,
                dx,
                dy,
                dz,
                distance,
            } => {
                let along = unit(DVec3::new(*dx, *dy, *dz));
                out[0] = (at(p1) - at(p2)).dot(along) - distance;
            }
            SpaceConstraint::Midpoint { point, line } => {
                (at(point) - (triple(line, 0) + triple(line, 3)) * 0.5).write_to_slice(out);
            }
            SpaceConstraint::Symmetric { p1, p2, line } => {
                symmetric(params, at(p1), at(p2), &entities[*line], out);
            }
            SpaceConstraint::SymmetricPlane { p1, p2, plane } => {
                let (n, offset) = (normal(plane), param(plane, 3));
                let (len, _) = guarded_norm(n);
                let across = plane_distance(n, offset, at(p1));
                (at(p2) - at(p1) + n * (2.0 * across / len)).write_to_slice(out);
            }
            SpaceConstraint::PointLineDistance {
                point,
                line: l,
                distance,
            } => {
                out[0] = line_distance(at(point), triple(l, 0), line(l)) - distance;
            }
            SpaceConstraint::LineLineDistance { l1, l2, distance } => {
                let (a1, a2) = (triple(l1, 0), triple(l2, 0));
                out[0] = skew_distance(a2 - a1, line(l1), line(l2)) - distance;
            }
            SpaceConstraint::PlanePlaneDistance { p1, p2, distance } => {
                let foot = plane_foot(normal(p2), param(p2, 3));
                out[0] = plane_distance(normal(p1), param(p1, 3), foot) - distance;
            }
            SpaceConstraint::PointOnCone { point, cone } => {
                let near = Round::of(params, &entities[*cone], at(point));
                let angle = param(cone, 6);
                out[0] = near.across * angle.cosine() - near.along * angle.sine();
            }
            SpaceConstraint::ConeAngle { cone, angle } => out[0] = param(cone, 6) - angle,
            SpaceConstraint::PointOnTorus { point, torus } => {
                let near = Round::of(params, &entities[*torus], at(point));
                let tube = (near.across - param(torus, 6)).hypotenuse(near.along);
                out[0] = tube - param(torus, 7);
            }
            SpaceConstraint::TorusMajorRadius { torus, radius } => {
                out[0] = param(torus, 6) - radius;
            }
            SpaceConstraint::PointOnSurface { point, surface } => {
                let patch = Patch::of(params, &entities[*surface]);
                out[0] = patch.across(at(point)).distance;
            }
            SpaceConstraint::PointSurfaceDistance {
                point,
                surface,
                distance,
            } => {
                on_surface(*point, *surface, entities).residuals(params, entities, out);
                out[0] -= distance;
            }
            SpaceConstraint::TorusMinorRadius { torus, radius } => {
                out[0] = param(torus, 7) - radius;
            }

            // ── Lines ────────────────────────────────────────────────────────
            SpaceConstraint::LineLength { line: l, length } => {
                out[0] = line(l).length() - length;
            }
            SpaceConstraint::EqualLineLength(l1, l2) => {
                // The difference of the lengths, not of their squares: a
                // length, so it is judged on the scale of the geometry.
                out[0] = hypot(line(l1)) - hypot(line(l2));
            }
            SpaceConstraint::PointOnLine { point, line: l } => {
                let d = line(l);
                let [a, b] = two_of(d, (at(point) - triple(l, 0)).cross(d));
                let (len, _) = guarded_norm(d);
                (out[0], out[1]) = (a / len, b / len);
            }
            SpaceConstraint::LineParallelToDir {
                line: l,
                dx,
                dy,
                dz,
            } => {
                let d = line(l);
                let target = DVec3::new(*dx, *dy, *dz);
                let [a, b] = two_of(target, d.cross(unit(target)));
                let (len, _) = guarded_norm(d);
                (out[0], out[1]) = (a / len, b / len);
            }

            // ── Planes and spheres ───────────────────────────────────────────
            SpaceConstraint::PointOnPlane { point, plane } => {
                out[0] = normal(plane).dot(at(point)) - param(plane, 3);
            }
            SpaceConstraint::LineInPlane { line, plane } => {
                // Both endpoints must satisfy the plane equation.
                out[0] = normal(plane).dot(triple(line, 0)) - param(plane, 3);
                out[1] = normal(plane).dot(triple(line, 3)) - param(plane, 3);
            }
            SpaceConstraint::PlaneNormal { plane, nx, ny, nz } => {
                let target = DVec3::new(*nx, *ny, *nz);
                [out[0], out[1]] = two_of(target, normal(plane).cross(unit(target)));
            }
            SpaceConstraint::PointPlaneDistance {
                point,
                plane,
                distance,
            } => {
                out[0] = plane_distance(normal(plane), param(plane, 3), at(point)).abs() - distance;
            }
            SpaceConstraint::PlaneTangentToSphere { plane, sphere } => {
                let centre = triple(sphere, 0);
                out[0] =
                    plane_distance(normal(plane), param(plane, 3), centre).abs() - param(sphere, 3);
            }
            SpaceConstraint::PointOnSphere { point, sphere } => {
                out[0] = (at(point) - triple(sphere, 0)).length() - param(sphere, 3);
            }

            // ── Two directions ───────────────────────────────────────────────
            SpaceConstraint::LineParallelLine(l1, l2) => {
                let u = line(l1);
                [out[0], out[1]] = sines(u, line(l2), u);
            }
            SpaceConstraint::PlaneParallel(p1, p2) => {
                let u = normal(p1);
                [out[0], out[1]] = sines(u, normal(p2), u);
            }
            SpaceConstraint::LinePerpendicularPlane { line: l, plane } => {
                let n = normal(plane);
                [out[0], out[1]] = sines(line(l), n, n);
            }
            SpaceConstraint::LinePerpendicularLine(l1, l2) => out[0] = cosine(line(l1), line(l2)),
            SpaceConstraint::PlanePerpendicular(p1, p2) => out[0] = cosine(normal(p1), normal(p2)),
            SpaceConstraint::LineParallelPlane { line: l, plane } => {
                out[0] = cosine(line(l), normal(plane));
            }
            SpaceConstraint::AngleLineLine { l1, l2, angle_rad } => {
                out[0] = angle_rad.cosine() - cosine(line(l1), line(l2)).clamp(-1.0, 1.0);
            }
            SpaceConstraint::AnglePlanePlane { p1, p2, angle_rad } => {
                out[0] = angle_rad.cosine() - cosine(normal(p1), normal(p2)).clamp(-1.0, 1.0);
            }
            SpaceConstraint::AngleLinePlane {
                line: l,
                plane,
                angle_rad,
            } => {
                // The sine of the angle between line and plane is |dir·n|.
                let sine = cosine(line(l), normal(plane)).abs();
                out[0] = angle_rad.sine() - sine.clamp(0.0, 1.0);
            }
            SpaceConstraint::AxisAngle {
                shape,
                dx,
                dy,
                dz,
                angle_rad,
            } => {
                let way = DVec3::new(*dx, *dy, *dz);
                out[0] = angle_rad.cosine() - cosine(triple(shape, 3), way).clamp(-1.0, 1.0);
            }

            // ── Radii and centres ────────────────────────────────────────────
            SpaceConstraint::SphereRadius { sphere: e, radius }
            | SpaceConstraint::CircleRadius { circle: e, radius } => {
                out[0] = param(e, 3) - radius;
            }
            SpaceConstraint::CylinderRadius { cylinder, radius } => {
                out[0] = param(cylinder, 6) - radius;
            }
            SpaceConstraint::EqualSphereRadius(e1, e2) | SpaceConstraint::EqualRadius(e1, e2) => {
                out[0] = param(e1, 3) - param(e2, 3);
            }
            SpaceConstraint::Concentric3D(e1, e2) => {
                (triple(e1, 0) - triple(e2, 0)).write_to_slice(out);
            }
            SpaceConstraint::SphereTangent {
                s1: e1,
                s2: e2,
                external,
            }
            | SpaceConstraint::CircleCircleTangent {
                c1: e1,
                c2: e2,
                external,
            } => {
                let distance = (triple(e2, 0) - triple(e1, 0)).length();
                out[0] = distance - touching(param(e1, 3), param(e2, 3), *external);
            }

            // ── Cylinders ────────────────────────────────────────────────────
            SpaceConstraint::PointOnCylinder { point, cylinder } => {
                let (off, ..) = off_axis(params, &entities[*cylinder], at(point));
                out[0] = off.length() - param(cylinder, 6);
            }
            SpaceConstraint::CylinderTangent { c1, c2, external } => {
                let (off, ..) = off_axis(params, &entities[*c1], triple(c2, 0));
                out[0] = off.length() - touching(param(c1, 6), param(c2, 6), *external);
            }

            // ── Circles and arcs ─────────────────────────────────────────────
            SpaceConstraint::PointOnCircle { point, circle }
            | SpaceConstraint::PointOnArc { point, arc: circle } => {
                let r = param(circle, 3);
                let u = at(point) - triple(circle, 0);
                let h = u.dot(entities[*circle].curve_frame().normal);
                // Squared in-plane radius: |u|^2 - (u.n)^2 - r^2. Smooth,
                // no square root, and exactly the squared 2D radial residual
                // when the point and the curve share the workplane.
                out[0] = h;
                out[1] = u.length_squared() - h * h - r * r;
            }
            SpaceConstraint::LineTangentCircle { line: l, circle } => {
                let d = line(l);
                let (len, _) = guarded_norm(d);
                let (area, _) = guarded_norm((triple(circle, 0) - triple(l, 0)).cross(d));
                out[0] = area / len - param(circle, 3);
            }
            SpaceConstraint::PointAtArcEndpoint {
                point,
                arc,
                at_start,
            } => {
                let radial = arc_end_radial(&entities[*arc], *at_start);
                (at(point) - (triple(arc, 0) + radial * param(arc, 3))).write_to_slice(out);
            }

            // ── Splines ──────────────────────────────────────────────────────
            SpaceConstraint::PointOnSpline { point, spline } => {
                let e = &entities[*spline];
                if e.control_point_count < 2 {
                    (out[0], out[1]) = (0.0, 0.0);
                    return;
                }
                let curve = Curve::of(params, e);
                let p = at(point);
                let t = curve.nearest(p);
                let [c, tangent, _] = curve.at(t);
                let (speed, _) = guarded_norm(tangent);
                // The offset from the curve, its component along the tangent
                // taken out; the tangent's dominant axis is implied.
                let v = p - c;
                let u = tangent / speed;
                [out[0], out[1]] = two_of(tangent, v - u * v.dot(u));
            }
            SpaceConstraint::SplineEndpoint {
                point,
                spline,
                at_start,
            } => {
                let shares = spline_end(&entities[*spline], *at_start);
                let end: DVec3 = (shares.iter())
                    .map(|&(param, share)| vec3(params, param) * share)
                    .sum();
                (at(point) - end).write_to_slice(out);
            }
            SpaceConstraint::SplineControlPointMidpoint {
                spline,
                midpoint_index,
                first_index,
                second_index,
            } => {
                let cp = |index: &usize| triple(spline, index * 3);
                (cp(midpoint_index) - (cp(first_index) + cp(second_index)) * 0.5)
                    .write_to_slice(out);
            }
            SpaceConstraint::SplineControlPointSymmetric {
                spline,
                first_index,
                second_index,
                line,
            } => {
                let cp = |index: &usize| triple(spline, index * 3);
                let (first, second) = (cp(first_index), cp(second_index));
                symmetric(params, first, second, &entities[*line], out);
            }

            // ── Variables ────────────────────────────────────────────────────
            SpaceConstraint::VariableValue { variable, value } => {
                out[0] = param(variable, 0) - value;
            }

            // ── Copies ───────────────────────────────────────────────────────
            SpaceConstraint::Copy { of, is, by } => {
                Copied::new(*of, *is, by, entities).residuals(params, out);
            }
        }
    }

    // ── Analytic Jacobian ────────────────────────────────────────────────────

    /// Analytic Jacobian of this constraint's equations — the companion of
    /// [`SpaceConstraint::residuals`], kept in lockstep with it by the
    /// generic analytic-versus-finite-difference test in this module.
    ///
    /// `out` must have length == [`SpaceConstraint::equation_count`];
    /// `out[r]` receives the `(absolute parameter index, dr/dparam)` pairs
    /// for equation row `r`. Entries are pushed for every parameter the
    /// constraint structurally touches — even where the derivative is zero —
    /// so the constraint-graph decomposition sees the complete touch set.
    /// Parameter indices held by the solver's fixed mask are filtered by the
    /// caller.
    pub fn jacobian(
        &self,
        params: &[f64],
        entities: &[SpaceEntity],
        out: &mut [Vec<(usize, f64)>],
    ) {
        // Where a point and its three coordinates are; as in `residuals`,
        // parameter `k` of an entity and the three from `k` on.
        let place = |p: &SpacePointRef| p.param_indices(entities).0;
        let at = |p: &SpacePointRef| point(params, entities, p);
        let line = |id: &SpaceEntityId| line_dir(params, &entities[*id]);
        let normal = |id: &SpaceEntityId| plane_normal(params, &entities[*id]);
        let index = |id: &SpaceEntityId, k: usize| entities[*id].param(k);
        let param = |id: &SpaceEntityId, k: usize| params[index(id, k)];
        let triple = |id: &SpaceEntityId, k: usize| vec3(params, index(id, k));
        // The entries of a line by the gradient over its direction.
        let push_line = |row: &mut Vec<(usize, f64)>, id: &SpaceEntityId, by_dir: DVec3| {
            push(row, index(id, 0), -by_dir);
            push(row, index(id, 3), by_dir);
        };
        match self {
            // ── Points ───────────────────────────────────────────────────────
            SpaceConstraint::Coincident(p1, p2) => {
                per_axis(out, &[(place(p1), 1.0), (place(p2), -1.0)]);
            }
            SpaceConstraint::Fixed { point, .. } => per_axis(out, &[(place(point), 1.0)]),
            SpaceConstraint::PointDistance { p1, p2, .. } => {
                let g = length_gradient(at(p1) - at(p2));
                push(&mut out[0], place(p1), g);
                push(&mut out[0], place(p2), -g);
            }
            SpaceConstraint::PointDistanceAlongDir {
                p1, p2, dx, dy, dz, ..
            } => {
                let along = unit(DVec3::new(*dx, *dy, *dz));
                push(&mut out[0], place(p1), along);
                push(&mut out[0], place(p2), -along);
            }
            SpaceConstraint::Midpoint { point, line } => per_axis(
                out,
                &[
                    (place(point), 1.0),
                    (index(line, 0), -0.5),
                    (index(line, 3), -0.5),
                ],
            ),
            SpaceConstraint::Symmetric { p1, p2, line } => {
                symmetric_jacobian(params, place(p1), place(p2), &entities[*line], out);
            }
            SpaceConstraint::SymmetricPlane { p1, p2, plane } => {
                // r = p2 − p1 + 2 s n̂, s the signed distance of p1.
                let (n, offset, a) = (normal(plane), param(plane, 3), at(p1));
                let (len, _) = guarded_norm(n);
                let unit = n / len;
                let across = (n.dot(a) - offset) / len;
                let by_normal = (a - unit * across) / len;
                for (k, row) in out.iter_mut().enumerate() {
                    let axis = DVec3::AXES[k];
                    push(row, place(p1), unit * (2.0 * unit[k]) - axis);
                    push(row, place(p2), axis);
                    let turned = (axis - unit * unit[k]) * (2.0 * across / len);
                    push(row, index(plane, 0), by_normal * (2.0 * unit[k]) + turned);
                    row.push((index(plane, 3), -2.0 * unit[k] / len));
                }
            }
            SpaceConstraint::PointLineDistance { point, line: l, .. } => {
                let (by_at, by_dir) = line_distance_gradient(at(point), triple(l, 0), line(l));
                push(&mut out[0], place(point), by_at);
                push_line(&mut out[0], l, by_dir);
                push(&mut out[0], index(l, 0), -by_at);
            }
            SpaceConstraint::LineLineDistance { l1, l2, .. } => {
                let w = triple(l2, 0) - triple(l1, 0);
                let (by_w, by_d1, by_d2) = skew_distance_gradient(w, line(l1), line(l2));
                push_line(&mut out[0], l1, by_d1);
                push(&mut out[0], index(l1, 0), -by_w);
                push_line(&mut out[0], l2, by_d2);
                push(&mut out[0], index(l2, 0), by_w);
            }
            SpaceConstraint::PlanePlaneDistance { p1, p2, .. } => {
                let (n1, d1, n2, d2) = (normal(p1), param(p1, 3), normal(p2), param(p2, 3));
                let foot = plane_foot(n2, d2);
                let (len, d_len) = guarded_norm(n1);
                let s = plane_distance(n1, d1, foot);
                push(
                    &mut out[0],
                    index(p1, 0),
                    foot / len - n1 * (s * 2.0) * d_len / len,
                );
                out[0].push((index(p1, 3), -1.0 / len));
                let (by_normal, by_offset) = plane_foot_gradient(n2, d2, n1 / len);
                push(&mut out[0], index(p2, 0), by_normal);
                out[0].push((index(p2, 3), by_offset));
            }
            SpaceConstraint::PointOnCone { point, cone } => {
                let near = Round::of(params, &entities[*cone], at(point));
                let (cos, sin) = (param(cone, 6).cosine(), param(cone, 6).sine());
                let by_at = near.out * cos - near.axis * sin;
                push(&mut out[0], place(point), by_at);
                push(&mut out[0], index(cone, 0), -by_at);
                let by_axis = near.out * (-(near.along * cos + near.across * sin) / near.length);
                push(&mut out[0], index(cone, 3), by_axis);
                out[0].push((index(cone, 6), -(near.across * sin + near.along * cos)));
            }
            SpaceConstraint::ConeAngle { cone, .. } => out[0].push((index(cone, 6), 1.0)),
            // Along the normal at the nearest point: the point moves the
            // distance by the normal, each control point by its share of the
            // nearest point, against it. (The nearest point's own move is
            // along the patch, across the normal: it moves nothing.)
            SpaceConstraint::PointOnSurface { point, surface } => {
                let e = &entities[*surface];
                let patch = Patch::of(params, e);
                let near = patch.across(at(point));
                push(&mut out[0], place(point), near.normal);
                for (k, share) in patch.shares(near.u, near.v).into_iter().enumerate() {
                    push(&mut out[0], e.param(3 * k), -near.normal * share);
                }
            }
            SpaceConstraint::PointSurfaceDistance { point, surface, .. } => {
                on_surface(*point, *surface, entities).jacobian(params, entities, out);
            }
            SpaceConstraint::PointOnTorus { point, torus } => {
                let near = Round::of(params, &entities[*torus], at(point));
                let off = near.across - param(torus, 6);
                let tube = off.hypotenuse(near.along);
                let (by_across, by_along) = if tube > SOLVER_NORM_TOL {
                    (off / tube, near.along / tube)
                } else {
                    (0.0, 0.0)
                };
                let by_at = near.out * by_across + near.axis * by_along;
                push(&mut out[0], place(point), by_at);
                push(&mut out[0], index(torus, 0), -by_at);
                let turned = by_along * near.across - by_across * near.along;
                push(
                    &mut out[0],
                    index(torus, 3),
                    near.out * (turned / near.length),
                );
                out[0].push((index(torus, 6), -by_across));
                out[0].push((index(torus, 7), -1.0));
            }
            SpaceConstraint::TorusMajorRadius { torus, .. } => {
                out[0].push((index(torus, 6), 1.0));
            }
            SpaceConstraint::TorusMinorRadius { torus, .. } => {
                out[0].push((index(torus, 7), 1.0));
            }
            SpaceConstraint::VariableValue { variable, .. } => {
                out[0].push((index(variable, 0), 1.0));
            }
            SpaceConstraint::Copy { of, is, by } => {
                Copied::new(*of, *is, by, entities).jacobian(params, out);
            }

            // ── Lines ────────────────────────────────────────────────────────
            SpaceConstraint::LineLength { line: l, .. } => {
                push_line(&mut out[0], l, length_gradient(line(l)));
            }
            SpaceConstraint::EqualLineLength(l1, l2) => {
                // r = |d1| − |d2|: each end moves its length along the
                // line. A line of zero length has no gradient.
                let along = |d: DVec3| {
                    let length = hypot(d);
                    if length > 0.0 {
                        d / length
                    } else {
                        DVec3::ZERO
                    }
                };
                push_line(&mut out[0], l1, along(line(l1)));
                push_line(&mut out[0], l2, -along(line(l2)));
            }
            SpaceConstraint::PointOnLine { point, line: l } => {
                let rows = on_line_gradients(at(point) - triple(l, 0), line(l));
                for (row, (by_point, by_start, by_end)) in out.iter_mut().zip(rows) {
                    push(row, place(point), by_point);
                    push(row, index(l, 0), by_start);
                    push(row, index(l, 3), by_end);
                }
            }
            SpaceConstraint::LineParallelToDir {
                line: l,
                dx,
                dy,
                dz,
            } => {
                let d = line(l);
                let target = DVec3::new(*dx, *dy, *dz);
                let rows = sine_gradients(d, guarded_norm(d), unit(target), (1.0, 0.0), target);
                for (row, (by_d, _)) in out.iter_mut().zip(rows) {
                    push_line(row, l, by_d);
                }
            }

            // ── Planes and spheres ───────────────────────────────────────────
            SpaceConstraint::PointOnPlane { point, plane } => {
                push(&mut out[0], place(point), normal(plane));
                push(&mut out[0], index(plane, 0), at(point));
                out[0].push((index(plane, 3), -1.0));
            }
            SpaceConstraint::LineInPlane { line, plane } => {
                for (row, end) in out.iter_mut().zip([0, 3]) {
                    push(row, index(line, end), normal(plane));
                    push(row, index(plane, 0), triple(line, end));
                    row.push((index(plane, 3), -1.0));
                }
            }
            SpaceConstraint::PlaneNormal { plane, nx, ny, nz } => {
                let target = DVec3::new(*nx, *ny, *nz);
                let v = unit(target);
                for (row, axis) in out.iter_mut().zip(other_axes(target)) {
                    push(row, index(plane, 0), cross_u_deriv(axis, v));
                }
            }
            SpaceConstraint::PointPlaneDistance { point, plane, .. } => {
                let g = plane_distance_gradient(normal(plane), param(plane, 3), at(point));
                push(&mut out[0], place(point), g.by_point);
                push(&mut out[0], index(plane, 0), g.by_normal);
                out[0].push((index(plane, 3), g.by_offset));
            }
            SpaceConstraint::PlaneTangentToSphere { plane, sphere } => {
                let g = plane_distance_gradient(normal(plane), param(plane, 3), triple(sphere, 0));
                push(&mut out[0], index(sphere, 0), g.by_point);
                out[0].push((index(sphere, 3), -1.0));
                push(&mut out[0], index(plane, 0), g.by_normal);
                out[0].push((index(plane, 3), g.by_offset));
            }
            SpaceConstraint::PointOnSphere { point, sphere } => {
                let g = length_gradient(at(point) - triple(sphere, 0));
                push(&mut out[0], place(point), g);
                push(&mut out[0], index(sphere, 0), -g);
                out[0].push((index(sphere, 3), -1.0));
            }

            // ── Two directions ───────────────────────────────────────────────
            SpaceConstraint::LineParallelLine(l1, l2) => {
                let (u, v) = (line(l1), line(l2));
                let rows = sine_gradients(u, guarded_norm(u), v, guarded_norm(v), u);
                for (row, (by_u, by_v)) in out.iter_mut().zip(rows) {
                    push_line(row, l1, by_u);
                    push_line(row, l2, by_v);
                }
            }
            SpaceConstraint::PlaneParallel(p1, p2) => {
                let (u, v) = (normal(p1), normal(p2));
                let rows = sine_gradients(u, guarded_norm(u), v, guarded_norm(v), u);
                for (row, (by_u, by_v)) in out.iter_mut().zip(rows) {
                    push(row, index(p1, 0), by_u);
                    push(row, index(p2, 0), by_v);
                }
            }
            SpaceConstraint::LinePerpendicularPlane { line: l, plane } => {
                let (u, v) = (line(l), normal(plane));
                let rows = sine_gradients(u, guarded_norm(u), v, guarded_norm(v), v);
                for (row, (by_u, by_v)) in out.iter_mut().zip(rows) {
                    push_line(row, l, by_u);
                    push(row, index(plane, 0), by_v);
                }
            }
            SpaceConstraint::LinePerpendicularLine(l1, l2) => {
                let (_, by_u, by_v) = cosine_gradient(line(l1), line(l2));
                push_line(&mut out[0], l1, by_u);
                push_line(&mut out[0], l2, by_v);
            }
            SpaceConstraint::PlanePerpendicular(p1, p2) => {
                let (_, by_u, by_v) = cosine_gradient(normal(p1), normal(p2));
                push(&mut out[0], index(p1, 0), by_u);
                push(&mut out[0], index(p2, 0), by_v);
            }
            SpaceConstraint::LineParallelPlane { line: l, plane } => {
                let (_, by_u, by_v) = cosine_gradient(line(l), normal(plane));
                push_line(&mut out[0], l, by_u);
                push(&mut out[0], index(plane, 0), by_v);
            }
            SpaceConstraint::AngleLineLine { l1, l2, .. } => {
                let (by_u, by_v) = angle_gradient(line(l1), line(l2), false);
                push_line(&mut out[0], l1, by_u);
                push_line(&mut out[0], l2, by_v);
            }
            SpaceConstraint::AnglePlanePlane { p1, p2, .. } => {
                let (by_u, by_v) = angle_gradient(normal(p1), normal(p2), false);
                push(&mut out[0], index(p1, 0), by_u);
                push(&mut out[0], index(p2, 0), by_v);
            }
            SpaceConstraint::AngleLinePlane { line: l, plane, .. } => {
                let (by_u, by_v) = angle_gradient(line(l), normal(plane), true);
                push_line(&mut out[0], l, by_u);
                push(&mut out[0], index(plane, 0), by_v);
            }
            SpaceConstraint::AxisAngle {
                shape, dx, dy, dz, ..
            } => {
                let axis = vec3(params, entities[*shape].param(3));
                let (by_u, _) = angle_gradient(axis, DVec3::new(*dx, *dy, *dz), false);
                push(&mut out[0], index(shape, 3), by_u);
            }

            // ── Radii and centres ────────────────────────────────────────────
            SpaceConstraint::SphereRadius { sphere: e, .. }
            | SpaceConstraint::CircleRadius { circle: e, .. } => out[0].push((index(e, 3), 1.0)),
            SpaceConstraint::CylinderRadius { cylinder, .. } => {
                out[0].push((index(cylinder, 6), 1.0));
            }
            SpaceConstraint::EqualSphereRadius(e1, e2) | SpaceConstraint::EqualRadius(e1, e2) => {
                out[0].extend([(index(e1, 3), 1.0), (index(e2, 3), -1.0)]);
            }
            SpaceConstraint::Concentric3D(e1, e2) => {
                per_axis(out, &[(index(e1, 0), 1.0), (index(e2, 0), -1.0)]);
            }
            SpaceConstraint::SphereTangent {
                s1: e1,
                s2: e2,
                external,
            }
            | SpaceConstraint::CircleCircleTangent {
                c1: e1,
                c2: e2,
                external,
            } => {
                let g = length_gradient(triple(e2, 0) - triple(e1, 0));
                let (by_r1, by_r2) = touching_gradient(param(e1, 3), param(e2, 3), *external);
                push(&mut out[0], index(e1, 0), -g);
                out[0].push((index(e1, 3), -by_r1));
                push(&mut out[0], index(e2, 0), g);
                out[0].push((index(e2, 3), -by_r2));
            }

            // ── Cylinders ────────────────────────────────────────────────────
            SpaceConstraint::PointOnCylinder { point, cylinder } => {
                let (by_point, by_axis) =
                    off_axis_gradient(params, &entities[*cylinder], at(point));
                push(&mut out[0], place(point), by_point);
                push(&mut out[0], index(cylinder, 0), -by_point);
                push(&mut out[0], index(cylinder, 3), by_axis);
                out[0].push((index(cylinder, 6), -1.0));
            }
            SpaceConstraint::CylinderTangent { c1, c2, external } => {
                let (by_point, by_axis) = off_axis_gradient(params, &entities[*c1], triple(c2, 0));
                let (by_r1, by_r2) = touching_gradient(param(c1, 6), param(c2, 6), *external);
                push(&mut out[0], index(c1, 0), -by_point);
                push(&mut out[0], index(c1, 3), by_axis);
                out[0].push((index(c1, 6), -by_r1));
                push(&mut out[0], index(c2, 0), by_point);
                // The axis of the second cylinder does not enter the residual.
                push(&mut out[0], index(c2, 3), DVec3::ZERO);
                out[0].push((index(c2, 6), -by_r2));
            }

            // ── Circles and arcs ─────────────────────────────────────────────
            SpaceConstraint::PointOnCircle { point, circle }
            | SpaceConstraint::PointOnArc { point, arc: circle } => {
                let n = entities[*circle].curve_frame().normal;
                let u = at(point) - triple(circle, 0);
                // Row 0: u.n. Row 1: |u|^2 - (u.n)^2 - r^2; its gradient is
                // 2(u - (u.n)n), the in-plane radial direction scaled by 2r.
                let radial = (u - n * u.dot(n)) * 2.0;
                let by_r = [0.0, -2.0 * param(circle, 3)];
                for ((row, g), by_r) in out.iter_mut().zip([n, radial]).zip(by_r) {
                    push(row, place(point), g);
                    push(row, index(circle, 0), -g);
                    row.push((index(circle, 3), by_r));
                }
            }
            SpaceConstraint::LineTangentCircle { line: l, circle } => {
                let d = line(l);
                let q = triple(circle, 0) - triple(l, 0);
                let w = q.cross(d);
                let (len, _) = guarded_norm(d);
                let (area, d_area) = guarded_norm(w);
                let r = area / len;
                // The area |w| by q: (d × w)/|w|, by d: (w × q)/|w|.
                let by_q = d.cross(w) * 2.0 * d_area;
                let by_d = w.cross(q) * 2.0 * d_area;
                let by_len = d * r / (len * len);
                push(&mut out[0], index(circle, 0), by_q / len);
                out[0].push((index(circle, 3), -1.0));
                push(&mut out[0], index(l, 0), -(by_q + by_d) / len + by_len);
                push(&mut out[0], index(l, 3), by_d / len - by_len);
            }
            SpaceConstraint::PointAtArcEndpoint {
                point,
                arc,
                at_start,
            } => {
                per_axis(out, &[(place(point), 1.0), (index(arc, 0), -1.0)]);
                let radial = arc_end_radial(&entities[*arc], *at_start);
                for (axis, row) in out.iter_mut().enumerate() {
                    row.push((index(arc, 3), -radial[axis]));
                }
            }

            // ── Splines ──────────────────────────────────────────────────────
            // The residual is the offset v = p - c(t*) from the nearest
            // curve point, with its component along the tangent taken out.
            // Two regimes, each with its exact derivative:
            //
            // - The nearest point is inside the span (or at an end the
            //   point is not beyond). Then v is perpendicular to c'(t*),
            //   the residual is v itself, and t* follows the parameters:
            //   differentiating v . c' = 0 gives
            //   dt*/dq = (d(v . c')/dq) / (|c'|^2 - v . c'').
            // - The point lies beyond an end of the curve. Then t* stays at
            //   that end, and what moves is the tangent the residual is
            //   projected against.
            SpaceConstraint::PointOnSpline { point, spline } => {
                let e = &entities[*spline];
                let n = e.control_point_count;
                if n < 2 {
                    // A degenerate spline carries no row (the residual arm
                    // reports zeros for it).
                    return;
                }
                let curve = Curve::of(params, e);
                let p = at(point);
                let t = curve.nearest(p);
                let [c, d1, d2] = curve.at(t);
                let v = p - c;
                let speed_sq = d1.length_squared();
                let (speed, _) = guarded_norm(d1);
                let u = d1 / speed;

                // Beyond an end: t* sits on the bound and the offset still
                // has a component along the tangent, pointing outward.
                let along = v.dot(d1);
                let slack = 1.0e-9 * speed * v.length();
                let [start, end] = curve.range();
                let beyond_an_end = (t <= start && along < -slack) || (t >= end && along > slack);
                // |c'|^2 - v . c'': positive at a proper nearest point, zero
                // at a centre of curvature, where the nearest point is not
                // unique and t* has no derivative.
                let denom = speed_sq - v.dot(d2);
                let follows = !beyond_an_end && denom > 1.0e-12 * speed_sq;

                // Adds what the residual moves by with one parameter, given
                // dv/dq at fixed t (`dv`), d(v . c')/dq (`dg`) and dc'/dq
                // (`dd1`).
                let axes = other_axes(d1);
                let mut add = |param: usize, dv: DVec3, dg: f64, dd1: DVec3| {
                    let dr = if follows {
                        dv - d1 * (dg / denom)
                    } else {
                        // r = v - (v . u) u at fixed t, with
                        // du = (dd1 - u (u . dd1)) / |c'|.
                        let du = (dd1 - u * u.dot(dd1)) / speed;
                        dv - u * (dv.dot(u) + v.dot(du)) - du * v.dot(u)
                    };
                    for (row, axis) in out.iter_mut().zip(axes) {
                        row.push((param, dr[axis]));
                    }
                };
                for (a, axis) in DVec3::AXES.into_iter().enumerate() {
                    // The point: v moves with it, c' does not.
                    add(place(point) + a, axis, d1[a], DVec3::ZERO);
                }
                for (i, [basis, slope]) in curve.shares(t).into_iter().enumerate() {
                    // Control point i: the curve point moves by its share
                    // there (B_i of a Bézier curve), the tangent by that
                    // share's derivative.
                    for (a, axis) in DVec3::AXES.into_iter().enumerate() {
                        let dg = -basis * d1[a] + slope * v[a];
                        add(e.param(i * 3 + a), axis * -basis, dg, axis * slope);
                    }
                }
            }
            SpaceConstraint::SplineEndpoint {
                point,
                spline,
                at_start,
            } => {
                let mut terms = vec![(place(point), 1.0)];
                let shares = spline_end(&entities[*spline], *at_start);
                terms.extend(shares.into_iter().map(|(param, share)| (param, -share)));
                per_axis(out, &terms);
            }
            SpaceConstraint::SplineControlPointMidpoint {
                spline,
                midpoint_index,
                first_index,
                second_index,
            } => {
                let cp = |i: &usize| index(spline, i * 3);
                per_axis(
                    out,
                    &[
                        (cp(midpoint_index), 1.0),
                        (cp(first_index), -0.5),
                        (cp(second_index), -0.5),
                    ],
                );
            }
            SpaceConstraint::SplineControlPointSymmetric {
                spline,
                first_index,
                second_index,
                line,
            } => {
                let cp = |i: &usize| index(spline, i * 3);
                let (first, second) = (cp(first_index), cp(second_index));
                symmetric_jacobian(params, first, second, &entities[*line], out);
            }
        }
    }
}

const LINE: &[SpaceEntityKind] = &[SpaceEntityKind::SpaceLine];
const PLANE: &[SpaceEntityKind] = &[SpaceEntityKind::Plane];
const SPHERE: &[SpaceEntityKind] = &[SpaceEntityKind::Sphere];
const CYLINDER: &[SpaceEntityKind] = &[SpaceEntityKind::Cylinder];
const CURVE: &[SpaceEntityKind] = &[SpaceEntityKind::SpaceCircle, SpaceEntityKind::SpaceArc];
const ARC: &[SpaceEntityKind] = &[SpaceEntityKind::SpaceArc];
const SPLINE: &[SpaceEntityKind] = &[SpaceEntityKind::SpaceSpline];
const CONE: &[SpaceEntityKind] = &[SpaceEntityKind::Cone];
const TORUS: &[SpaceEntityKind] = &[SpaceEntityKind::Torus];
const SURFACE: &[SpaceEntityKind] = &[SpaceEntityKind::Surface];
/// What a point can be a distance from ([`SpaceConstraint::PointSurfaceDistance`]).
const SURFACES: &[SpaceEntityKind] = &[
    SpaceEntityKind::Plane,
    SpaceEntityKind::Sphere,
    SpaceEntityKind::Cylinder,
    SpaceEntityKind::Cone,
    SpaceEntityKind::Torus,
    SpaceEntityKind::Surface,
];
/// What has an axis stored as a direction: [`SpaceConstraint::AxisAngle`].
const AXIAL: &[SpaceEntityKind] = &[
    SpaceEntityKind::Cylinder,
    SpaceEntityKind::Cone,
    SpaceEntityKind::Torus,
];
/// What an expression's variable is, and a [`SpaceConstraint::VariableValue`]'s.
pub(crate) const VARIABLE: &[SpaceEntityKind] = &[SpaceEntityKind::Variable];
/// What can be copied: every kind but a variable and a workplane's frame.
const SHAPES: &[SpaceEntityKind] = &[
    SpaceEntityKind::SpacePoint,
    SpaceEntityKind::SpaceLine,
    SpaceEntityKind::Plane,
    SpaceEntityKind::Sphere,
    SpaceEntityKind::Cylinder,
    SpaceEntityKind::SpaceCircle,
    SpaceEntityKind::SpaceArc,
    SpaceEntityKind::SpaceSpline,
    SpaceEntityKind::Cone,
    SpaceEntityKind::Torus,
    SpaceEntityKind::Surface,
];
/// What `Concentric3D` accepts: every kind whose first three parameters are
/// a centre (or, for the cylinder, the axis point it uses as one).
const CENTERED: &[SpaceEntityKind] = &[
    SpaceEntityKind::Sphere,
    SpaceEntityKind::Torus,
    SpaceEntityKind::Cylinder,
    SpaceEntityKind::SpaceCircle,
    SpaceEntityKind::SpaceArc,
];

impl SpaceConstraint {
    /// Every entity this constraint refers to, each with the entity kinds
    /// that reference is valid for. An entity referred to twice is listed
    /// twice.
    ///
    /// A point of a workplane is on no entity of the 3D sketch, and is not
    /// among them.
    pub fn references(&self) -> Vec<(SpaceEntityId, &'static [SpaceEntityKind])> {
        // (Only a point of a workplane is of no kind of the 3D sketch.)
        let mut all = self.entity_references();
        all.retain(|(_, kinds)| !kinds.is_empty());
        all
    }

    fn entity_references(&self) -> Vec<(SpaceEntityId, &'static [SpaceEntityKind])> {
        let point = |p: &SpacePointRef| (p.entity(), p.expected_kinds());
        match self {
            SpaceConstraint::Coincident(p1, p2) => vec![point(p1), point(p2)],
            SpaceConstraint::Fixed { point: p, .. } => vec![point(p)],
            SpaceConstraint::PointDistance { p1, p2, .. }
            | SpaceConstraint::PointDistanceAlongDir { p1, p2, .. } => {
                vec![point(p1), point(p2)]
            }
            SpaceConstraint::LineLength { line, .. }
            | SpaceConstraint::LineParallelToDir { line, .. } => vec![(*line, LINE)],
            SpaceConstraint::AxisAngle { shape, .. } => vec![(*shape, AXIAL)],
            SpaceConstraint::PointOnLine { point: p, line }
            | SpaceConstraint::Midpoint { point: p, line } => vec![point(p), (*line, LINE)],
            SpaceConstraint::PointOnPlane { point: p, plane }
            | SpaceConstraint::PointPlaneDistance {
                point: p, plane, ..
            } => vec![point(p), (*plane, PLANE)],
            SpaceConstraint::PointOnSphere { point: p, sphere } => {
                vec![point(p), (*sphere, SPHERE)]
            }
            SpaceConstraint::LineParallelLine(l1, l2)
            | SpaceConstraint::LinePerpendicularLine(l1, l2)
            | SpaceConstraint::EqualLineLength(l1, l2)
            | SpaceConstraint::AngleLineLine { l1, l2, .. } => vec![(*l1, LINE), (*l2, LINE)],
            SpaceConstraint::PlaneNormal { plane, .. } => vec![(*plane, PLANE)],
            SpaceConstraint::PlaneParallel(p1, p2)
            | SpaceConstraint::PlanePerpendicular(p1, p2)
            | SpaceConstraint::AnglePlanePlane { p1, p2, .. } => {
                vec![(*p1, PLANE), (*p2, PLANE)]
            }
            SpaceConstraint::LineInPlane { line, plane }
            | SpaceConstraint::LinePerpendicularPlane { line, plane }
            | SpaceConstraint::LineParallelPlane { line, plane }
            | SpaceConstraint::AngleLinePlane { line, plane, .. } => {
                vec![(*line, LINE), (*plane, PLANE)]
            }
            SpaceConstraint::SphereRadius { sphere, .. } => vec![(*sphere, SPHERE)],
            SpaceConstraint::SphereTangent { s1, s2, .. }
            | SpaceConstraint::EqualSphereRadius(s1, s2) => vec![(*s1, SPHERE), (*s2, SPHERE)],
            SpaceConstraint::Concentric3D(e1, e2) => vec![(*e1, CENTERED), (*e2, CENTERED)],
            SpaceConstraint::CylinderRadius { cylinder, .. } => vec![(*cylinder, CYLINDER)],
            SpaceConstraint::PointOnCylinder { point: p, cylinder } => {
                vec![point(p), (*cylinder, CYLINDER)]
            }
            SpaceConstraint::CylinderTangent { c1, c2, .. } => {
                vec![(*c1, CYLINDER), (*c2, CYLINDER)]
            }
            SpaceConstraint::PlaneTangentToSphere { plane, sphere } => {
                vec![(*plane, PLANE), (*sphere, SPHERE)]
            }
            SpaceConstraint::PointOnCircle { point: p, circle }
            | SpaceConstraint::PointOnArc {
                point: p,
                arc: circle,
            } => vec![point(p), (*circle, CURVE)],
            SpaceConstraint::LineTangentCircle { line, circle } => {
                vec![(*line, LINE), (*circle, CURVE)]
            }
            SpaceConstraint::CircleCircleTangent { c1, c2, .. }
            | SpaceConstraint::EqualRadius(c1, c2) => vec![(*c1, CURVE), (*c2, CURVE)],
            SpaceConstraint::CircleRadius { circle, .. } => vec![(*circle, CURVE)],
            SpaceConstraint::Symmetric { p1, p2, line } => {
                vec![point(p1), point(p2), (*line, LINE)]
            }
            SpaceConstraint::SymmetricPlane { p1, p2, plane } => {
                vec![point(p1), point(p2), (*plane, PLANE)]
            }
            SpaceConstraint::PointLineDistance { point: p, line, .. } => {
                vec![point(p), (*line, LINE)]
            }
            SpaceConstraint::LineLineDistance { l1, l2, .. } => vec![(*l1, LINE), (*l2, LINE)],
            SpaceConstraint::PlanePlaneDistance { p1, p2, .. } => {
                vec![(*p1, PLANE), (*p2, PLANE)]
            }
            SpaceConstraint::PointOnCone { point: p, cone } => vec![point(p), (*cone, CONE)],
            SpaceConstraint::ConeAngle { cone, .. } => vec![(*cone, CONE)],
            SpaceConstraint::PointOnTorus { point: p, torus } => vec![point(p), (*torus, TORUS)],
            SpaceConstraint::PointOnSurface { point: p, surface } => {
                vec![point(p), (*surface, SURFACE)]
            }
            SpaceConstraint::PointSurfaceDistance {
                point: p, surface, ..
            } => vec![point(p), (*surface, SURFACES)],
            SpaceConstraint::TorusMajorRadius { torus, .. }
            | SpaceConstraint::TorusMinorRadius { torus, .. } => vec![(*torus, TORUS)],
            SpaceConstraint::PointAtArcEndpoint { point: p, arc, .. } => {
                vec![point(p), (*arc, ARC)]
            }
            SpaceConstraint::PointOnSpline { point: p, spline }
            | SpaceConstraint::SplineEndpoint {
                point: p, spline, ..
            } => vec![point(p), (*spline, SPLINE)],
            SpaceConstraint::SplineControlPointMidpoint { spline, .. } => {
                vec![(*spline, SPLINE)]
            }
            SpaceConstraint::SplineControlPointSymmetric { spline, line, .. } => {
                vec![(*spline, SPLINE), (*line, LINE)]
            }
            SpaceConstraint::VariableValue { variable, .. } => vec![(*variable, VARIABLE)],
            SpaceConstraint::Copy { of, is, by } => {
                let mut all = vec![(*of, SHAPES), (*is, SHAPES)];
                match **by {
                    SpaceBy::Mirror(plane) => all.push((plane, PLANE)),
                    SpaceBy::Move { from, to, .. } => all.extend([point(&from), point(&to)]),
                    SpaceBy::Turn { axis, .. } => all.push((axis, LINE)),
                }
                all
            }
        }
    }

    /// What is wrong with it beyond the kinds of what it refers to, of the
    /// entities `entities`, if something is: a copy of another kind than its
    /// original, of itself, or made by its own original or copy; a circle or an
    /// arc copied otherwise than by a move.
    pub(crate) fn misfit(&self, entities: &[SpaceEntity]) -> Option<&'static str> {
        match self {
            SpaceConstraint::Copy { of, is, by } => copies::misfit(*of, *is, by, entities),
            _ => None,
        }
    }

    /// The control points of a spline that this constraint addresses by
    /// index, as `(spline, indices)`; `None` for a constraint that addresses
    /// none. `SplineEndpoint` needs its spline to have a control point at
    /// all, which is reported here as index 0.
    pub fn control_point_indices(&self) -> Option<(SpaceEntityId, Vec<usize>)> {
        match self {
            SpaceConstraint::SplineEndpoint { spline, .. } => Some((*spline, vec![0])),
            SpaceConstraint::SplineControlPointMidpoint {
                spline,
                midpoint_index,
                first_index,
                second_index,
            } => Some((*spline, vec![*midpoint_index, *first_index, *second_index])),
            SpaceConstraint::SplineControlPointSymmetric {
                spline,
                first_index,
                second_index,
                ..
            } => Some((*spline, vec![*first_index, *second_index])),
            _ => None,
        }
    }

    /// The driving value of a dimensional constraint: the distance, length,
    /// radius or angle (radians) it asks for. `None` for constraints without
    /// a single scalar value (`Fixed` has three, the direction constraints
    /// carry a vector, the geometric relations have none).
    pub fn value(&self) -> Option<f64> {
        match self {
            SpaceConstraint::PointDistance { distance, .. }
            | SpaceConstraint::PointDistanceAlongDir { distance, .. }
            | SpaceConstraint::PointPlaneDistance { distance, .. }
            | SpaceConstraint::PointLineDistance { distance, .. }
            | SpaceConstraint::LineLineDistance { distance, .. }
            | SpaceConstraint::PlanePlaneDistance { distance, .. }
            | SpaceConstraint::PointSurfaceDistance { distance, .. } => Some(*distance),
            SpaceConstraint::LineLength { length, .. } => Some(*length),
            SpaceConstraint::SphereRadius { radius, .. }
            | SpaceConstraint::CylinderRadius { radius, .. }
            | SpaceConstraint::CircleRadius { radius, .. }
            | SpaceConstraint::TorusMajorRadius { radius, .. }
            | SpaceConstraint::TorusMinorRadius { radius, .. } => Some(*radius),
            SpaceConstraint::AngleLineLine { angle_rad, .. }
            | SpaceConstraint::AnglePlanePlane { angle_rad, .. }
            | SpaceConstraint::AngleLinePlane { angle_rad, .. }
            | SpaceConstraint::AxisAngle { angle_rad, .. } => Some(*angle_rad),
            SpaceConstraint::ConeAngle { angle, .. } => Some(*angle),
            SpaceConstraint::VariableValue { value, .. } => Some(*value),
            SpaceConstraint::Copy { by, .. } => match **by {
                SpaceBy::Turn { angle_rad, .. } => Some(angle_rad),
                _ => None,
            },
            _ => None,
        }
    }

    /// The derivative of the residual of equation `row` over
    /// [`SpaceConstraint::value`]: of a length, minus one; of an angle, of
    /// what its equation compares (a cosine, or a sine between a line and a
    /// plane); of a turned copy, of where the turn puts each image. Zero for a
    /// constraint without a value.
    pub(crate) fn value_slope(&self, row: usize, params: &[f64], entities: &[SpaceEntity]) -> f64 {
        match self {
            SpaceConstraint::AngleLineLine { angle_rad, .. }
            | SpaceConstraint::AnglePlanePlane { angle_rad, .. }
            | SpaceConstraint::AxisAngle { angle_rad, .. } => -angle_rad.sine(),
            SpaceConstraint::AngleLinePlane { angle_rad, .. } => angle_rad.cosine(),
            SpaceConstraint::Copy { of, is, by } if self.value().is_some() => {
                Copied::new(*of, *is, by, entities).angle_slope(row, params)
            }
            c if c.value().is_some() => -1.0,
            _ => 0.0,
        }
    }

    /// Set the driving value of a dimensional constraint (see
    /// [`SpaceConstraint::value`]). Returns `false`, changing nothing, for a
    /// constraint that has none.
    pub fn set_value(&mut self, value: f64) -> bool {
        match self {
            SpaceConstraint::PointDistance { distance, .. }
            | SpaceConstraint::PointDistanceAlongDir { distance, .. }
            | SpaceConstraint::PointPlaneDistance { distance, .. }
            | SpaceConstraint::PointLineDistance { distance, .. }
            | SpaceConstraint::LineLineDistance { distance, .. }
            | SpaceConstraint::PlanePlaneDistance { distance, .. }
            | SpaceConstraint::PointSurfaceDistance { distance, .. } => *distance = value,
            SpaceConstraint::LineLength { length, .. } => *length = value,
            SpaceConstraint::SphereRadius { radius, .. }
            | SpaceConstraint::CylinderRadius { radius, .. }
            | SpaceConstraint::CircleRadius { radius, .. }
            | SpaceConstraint::TorusMajorRadius { radius, .. }
            | SpaceConstraint::TorusMinorRadius { radius, .. } => *radius = value,
            SpaceConstraint::AngleLineLine { angle_rad, .. }
            | SpaceConstraint::AnglePlanePlane { angle_rad, .. }
            | SpaceConstraint::AngleLinePlane { angle_rad, .. }
            | SpaceConstraint::AxisAngle { angle_rad, .. } => *angle_rad = value,
            SpaceConstraint::ConeAngle { angle, .. } => *angle = value,
            SpaceConstraint::VariableValue { value: own, .. } => *own = value,
            SpaceConstraint::Copy { by, .. } => match &mut **by {
                SpaceBy::Turn { angle_rad, .. } => *angle_rad = value,
                _ => return false,
            },
            _ => return false,
        }
        true
    }

    /// Whether every number the constraint carries is finite: its driving
    /// value, the target position of a `Fixed`, the vector of a direction
    /// constraint.
    pub fn has_finite_values(&self) -> bool {
        let vector_is_finite = match self {
            SpaceConstraint::Fixed {
                x: a, y: b, z: c, ..
            }
            | SpaceConstraint::PointDistanceAlongDir {
                dx: a,
                dy: b,
                dz: c,
                ..
            }
            | SpaceConstraint::LineParallelToDir {
                dx: a,
                dy: b,
                dz: c,
                ..
            }
            | SpaceConstraint::AxisAngle {
                dx: a,
                dy: b,
                dz: c,
                ..
            }
            | SpaceConstraint::PlaneNormal {
                nx: a,
                ny: b,
                nz: c,
                ..
            } => a.is_finite() && b.is_finite() && c.is_finite(),
            SpaceConstraint::Copy { by, .. } => by.has_finite_values(),
            _ => true,
        };
        vector_is_finite && self.value().is_none_or(f64::is_finite)
    }

    /// What a dimensional constraint measures in the current geometry: the
    /// value that [`SpaceConstraint::value`] would have to be for the
    /// constraint to hold as things stand. This is how a dimension is read
    /// without driving anything. `None` for constraints without a scalar
    /// value.
    ///
    /// The angle constraints compare cosines (sines for line–plane), so
    /// they cannot tell an angle from its mirror image; the measurement is
    /// the principal value — `[0, π]` between two lines or two planes,
    /// `[0, π/2]` between a line and a plane. `PointPlaneDistance` and
    /// `PointLineDistance` are unsigned; `PointDistanceAlongDir` is signed, from
    /// `p2` to `p1`, and so are `LineLineDistance` and `PlanePlaneDistance`.
    pub fn measure(&self, params: &[f64], entities: &[SpaceEntity]) -> Option<f64> {
        let at = |p: &SpacePointRef| point(params, entities, p);
        let line = |id: &SpaceEntityId| line_dir(params, &entities[*id]);
        let normal = |id: &SpaceEntityId| plane_normal(params, &entities[*id]);
        match self {
            SpaceConstraint::PointDistance { p1, p2, .. } => Some((at(p1) - at(p2)).length()),
            SpaceConstraint::PointDistanceAlongDir {
                p1, p2, dx, dy, dz, ..
            } => {
                let dir = DVec3::new(*dx, *dy, *dz);
                Some((at(p1) - at(p2)).dot(dir) / guarded_norm(dir).0)
            }
            SpaceConstraint::LineLength { line: l, .. } => Some(line(l).length()),
            SpaceConstraint::SphereRadius { sphere, .. } => {
                Some(params[entities[*sphere].param(3)])
            }
            SpaceConstraint::CylinderRadius { cylinder, .. } => {
                Some(params[entities[*cylinder].param(6)])
            }
            SpaceConstraint::CircleRadius { circle, .. } => {
                Some(params[entities[*circle].param(3)])
            }
            SpaceConstraint::AngleLineLine { l1, l2, .. } => {
                Some(cosine(line(l1), line(l2)).clamp(-1.0, 1.0).arc_cosine())
            }
            SpaceConstraint::AnglePlanePlane { p1, p2, .. } => {
                Some(cosine(normal(p1), normal(p2)).clamp(-1.0, 1.0).arc_cosine())
            }
            SpaceConstraint::AngleLinePlane { line: l, plane, .. } => Some(
                cosine(line(l), normal(plane))
                    .abs()
                    .clamp(0.0, 1.0)
                    .arc_sine(),
            ),
            SpaceConstraint::AxisAngle {
                shape, dx, dy, dz, ..
            } => {
                let axis = vec3(params, entities[*shape].param(3));
                Some(
                    cosine(axis, DVec3::new(*dx, *dy, *dz))
                        .clamp(-1.0, 1.0)
                        .arc_cosine(),
                )
            }
            SpaceConstraint::PointPlaneDistance { point, plane, .. } => {
                let offset = params[entities[*plane].param(3)];
                Some(plane_distance(normal(plane), offset, at(point)).abs())
            }
            SpaceConstraint::PointLineDistance { point, line: l, .. } => {
                let start = vec3(params, entities[*l].param(0));
                Some(line_distance(at(point), start, line(l)))
            }
            SpaceConstraint::LineLineDistance { l1, l2, .. } => {
                let start = |l: &SpaceEntityId| vec3(params, entities[*l].param(0));
                Some(skew_distance(start(l2) - start(l1), line(l1), line(l2)))
            }
            SpaceConstraint::PlanePlaneDistance { p1, p2, .. } => {
                let offset = |p: &SpaceEntityId| params[entities[*p].param(3)];
                let foot = plane_foot(normal(p2), offset(p2));
                Some(plane_distance(normal(p1), offset(p1), foot))
            }
            SpaceConstraint::ConeAngle { cone, .. } => Some(params[entities[*cone].param(6)]),
            SpaceConstraint::PointSurfaceDistance { point, surface, .. } => {
                let mut out = [0.0];
                on_surface(*point, *surface, entities).residuals(params, entities, &mut out);
                Some(out[0])
            }
            SpaceConstraint::TorusMajorRadius { torus, .. } => {
                Some(params[entities[*torus].param(6)])
            }
            SpaceConstraint::TorusMinorRadius { torus, .. } => {
                Some(params[entities[*torus].param(7)])
            }
            SpaceConstraint::VariableValue { variable, .. } => {
                Some(params[entities[*variable].param(0)])
            }
            // How far the copy is turned from its original, all of it taken
            // together.
            SpaceConstraint::Copy { of, is, by } => match **by {
                SpaceBy::Turn { axis, .. } => {
                    Some(Copied::new(*of, *is, by, entities).turned_by(axis, params))
                }
                _ => None,
            },
            _ => None,
        }
    }
}

/// The three parameters from `first` on.
pub(crate) fn vec3(params: &[f64], first: usize) -> DVec3 {
    DVec3::from_slice(&params[first..])
}

/// Where a point is.
fn point(params: &[f64], entities: &[SpaceEntity], p: &SpacePointRef) -> DVec3 {
    vec3(params, p.param_indices(entities).0)
}

/// Direction vector of a line entity, `end - start`.
fn line_dir(params: &[f64], e: &SpaceEntity) -> DVec3 {
    vec3(params, e.param(3)) - vec3(params, e.param(0))
}

/// Normal vector of a plane entity.
fn plane_normal(params: &[f64], e: &SpaceEntity) -> DVec3 {
    vec3(params, e.param(0))
}

/// Adds the entries of the three parameters from `first` on.
fn push(row: &mut Vec<(usize, f64)>, first: usize, by: DVec3) {
    row.extend([(first, by.x), (first + 1, by.y), (first + 2, by.z)]);
}

/// Adds to three equations, one per axis, the entries of a combination of
/// points taken coordinate by coordinate: per point where its coordinates
/// are and its weight.
fn per_axis(out: &mut [Vec<(usize, f64)>], points: &[(usize, f64)]) {
    for (axis, row) in out.iter_mut().enumerate() {
        row.extend(points.iter().map(|&(first, weight)| (first + axis, weight)));
    }
}

/// The two axes left when the one `v` is largest along goes (ties broken
/// toward the lowest). A vector square to `v`, as a cross product with it
/// is, is zero when those two components of it are, for every direction of
/// `v`: the third is a combination of them.
fn other_axes(v: DVec3) -> [usize; 2] {
    let a = v.abs();
    if a.x >= a.y && a.x >= a.z {
        [1, 2]
    } else if a.y >= a.z {
        [0, 2]
    } else {
        [0, 1]
    }
}

/// The components of `c` along the [`other_axes`] of `v`.
pub(crate) fn two_of(v: DVec3, c: DVec3) -> [f64; 2] {
    other_axes(v).map(|axis| c[axis])
}

/// Derivative of `(u x v)_i` with respect to the components of `u`.
fn cross_u_deriv(i: usize, v: DVec3) -> DVec3 {
    match i {
        0 => DVec3::new(0.0, v.z, -v.y),
        1 => DVec3::new(-v.z, 0.0, v.x),
        _ => DVec3::new(v.y, -v.x, 0.0),
    }
}

/// Derivative of `(u x v)_i` with respect to the components of `v`.
fn cross_v_deriv(i: usize, u: DVec3) -> DVec3 {
    -cross_u_deriv(i, u)
}

/// The length of `v`, no less than [`SOLVER_NORM_TOL`], and its derivative
/// by the squared length, which is zero while that floor is active (the
/// equations then treat the length as a constant).
pub(crate) fn guarded_norm(v: DVec3) -> (f64, f64) {
    let l = v.length();
    if l > SOLVER_NORM_TOL {
        (l, 0.5 / l)
    } else {
        (SOLVER_NORM_TOL, 0.0)
    }
}

/// `v` at length one; a vector of no length stays short.
fn unit(v: DVec3) -> DVec3 {
    v / guarded_norm(v).0
}

/// The gradient of the length of `v` over `v`.
fn length_gradient(v: DVec3) -> DVec3 {
    v * 2.0 * guarded_norm(v).1
}

/// The length of `v` without squaring it.
fn hypot(v: DVec3) -> f64 {
    v.x.hypotenuse(v.y).hypotenuse(v.z)
}

/// The cosine of the angle between `u` and `v`.
fn cosine(u: DVec3, v: DVec3) -> f64 {
    u.dot(v) / (guarded_norm(u).0 * guarded_norm(v).0)
}

/// [`cosine`] and its gradients over `u` and `v`.
fn cosine_gradient(u: DVec3, v: DVec3) -> (f64, DVec3, DVec3) {
    let ((lu, dlu), (lv, dlv)) = (guarded_norm(u), guarded_norm(v));
    let d = lu * lv;
    let c = u.dot(v) / d;
    let by_u = v / d - u * (2.0 * dlu) / lu * c;
    let by_v = u / d - v * (2.0 * dlv) / lv * c;
    (c, by_u, by_v)
}

/// The gradients over `u` and `v` of a constant less their [`cosine`] — less
/// its magnitude when `unsigned` — cut off at one, where they are zero.
fn angle_gradient(u: DVec3, v: DVec3, unsigned: bool) -> (DVec3, DVec3) {
    let (c, by_u, by_v) = cosine_gradient(u, v);
    let slope = if c.abs() >= 1.0 {
        0.0
    } else if unsigned {
        -c.signum()
    } else {
        -1.0
    };
    (by_u * slope, by_v * slope)
}

/// Two independent components of `u × v` over both lengths, which are zero
/// when `u` and `v` are parallel; `reference` is the one of them the third
/// component is implied by (see [`other_axes`]).
pub(crate) fn sines(u: DVec3, v: DVec3, reference: DVec3) -> [f64; 2] {
    let d = guarded_norm(u).0 * guarded_norm(v).0;
    two_of(reference, u.cross(v)).map(|c| c / d)
}

/// The gradients of [`sines`] over `u` and `v`, given the [`guarded_norm`] of
/// each, or `(1.0, 0.0)` for one that the equation does not divide by.
pub(crate) fn sine_gradients(
    u: DVec3,
    (lu, dlu): (f64, f64),
    v: DVec3,
    (lv, dlv): (f64, f64),
    reference: DVec3,
) -> [(DVec3, DVec3); 2] {
    let d = lu * lv;
    let c = u.cross(v);
    other_axes(reference).map(|i| {
        let r = c[i] / d;
        (
            cross_u_deriv(i, v) / d - u * (2.0 * dlu) / lu * r,
            cross_v_deriv(i, u) / d - v * (2.0 * dlv) / lv * r,
        )
    })
}

/// Two independent components of `x × d` over the length of `d`, for a point
/// at `x` from the start of a line along `d`: their gradients over the
/// point, the line's start and its end.
pub(crate) fn on_line_gradients(x: DVec3, d: DVec3) -> [(DVec3, DVec3, DVec3); 2] {
    let (l, dl) = guarded_norm(d);
    let c = x.cross(d);
    other_axes(d).map(|i| {
        let (by_x, by_d) = (cross_u_deriv(i, d), cross_v_deriv(i, x));
        let by_length = d * (2.0 * dl) / l * (c[i] / l);
        (
            by_x / l,
            (-by_x - by_d) / l + by_length,
            by_d / l - by_length,
        )
    })
}

/// "Two points are mirror images about a line": `a` and `b` are the points,
/// `el` the line.
fn symmetric(params: &[f64], a: DVec3, b: DVec3, el: &SpaceEntity, out: &mut [f64]) {
    let d = line_dir(params, el);
    let (len, _) = guarded_norm(d);
    // The midpoint lies on the line: two independent cross rows.
    let x = (a + b) * 0.5 - vec3(params, el.param(0));
    let [c0, c1] = two_of(d, x.cross(d));
    (out[0], out[1]) = (c0 / len, c1 / len);
    // The joining segment is perpendicular to the line.
    out[2] = (b - a).dot(d) / len;
}

/// The Jacobian rows of [`symmetric`]; the points are given by where their
/// coordinates are.
fn symmetric_jacobian(
    params: &[f64],
    first: usize,
    second: usize,
    el: &SpaceEntity,
    out: &mut [Vec<(usize, f64)>],
) {
    let (a, b) = (vec3(params, first), vec3(params, second));
    let d = line_dir(params, el);
    let x = (a + b) * 0.5 - vec3(params, el.param(0));
    for (row, (by_mid, by_start, by_end)) in out.iter_mut().zip(on_line_gradients(x, d)) {
        push(row, first, by_mid * 0.5);
        push(row, second, by_mid * 0.5);
        push(row, el.param(0), by_start);
        push(row, el.param(3), by_end);
    }
    let (len, _) = guarded_norm(d);
    let s = b - a;
    let e = s.dot(d) / len;
    let by_d = s / len - d * e / (len * len);
    push(&mut out[2], first, -d / len);
    push(&mut out[2], second, d / len);
    push(&mut out[2], el.param(0), -by_d);
    push(&mut out[2], el.param(3), by_d);
}

/// The distance between the centres of two circles or spheres that touch,
/// from outside or one inside the other.
fn touching(r1: f64, r2: f64, external: bool) -> f64 {
    if external {
        r1 + r2
    } else {
        (r1 - r2).abs()
    }
}

/// The derivatives of [`touching`] by the radii.
fn touching_gradient(r1: f64, r2: f64, external: bool) -> (f64, f64) {
    if external {
        (1.0, 1.0)
    } else {
        let sign = (r1 - r2).signum();
        (sign, -sign)
    }
}

/// How far `at` is from the plane `normal · x = offset`, on its side.
fn plane_distance(normal: DVec3, offset: f64, at: DVec3) -> f64 {
    (normal.dot(at) - offset) / guarded_norm(normal).0
}

/// The gradient of the magnitude of a [`plane_distance`].
struct PlaneDistanceGradient {
    by_point: DVec3,
    by_normal: DVec3,
    by_offset: f64,
}

fn plane_distance_gradient(normal: DVec3, offset: f64, at: DVec3) -> PlaneDistanceGradient {
    let (len, d_len) = guarded_norm(normal);
    let s = plane_distance(normal, offset, at);
    let sign = if s > 0.0 {
        1.0
    } else if s < 0.0 {
        -1.0
    } else {
        0.0
    };
    PlaneDistanceGradient {
        by_point: normal * sign / len,
        by_normal: (at / len - normal * (s * 2.0) * d_len / len) * sign,
        by_offset: -sign / len,
    }
}

/// The distance of `at` from the line through `start` along `along`.
fn line_distance(at: DVec3, start: DVec3, along: DVec3) -> f64 {
    (at - start).cross(along).length() / guarded_norm(along).0
}

/// The gradients of a [`line_distance`] over `at` (`start` moves it the other
/// way) and over `along`. Nothing on the line itself, where it has none.
fn line_distance_gradient(at: DVec3, start: DVec3, along: DVec3) -> (DVec3, DVec3) {
    let (w, (len, _)) = (at - start, guarded_norm(along));
    let c = w.cross(along);
    let size = c.length();
    let c = if size > SOLVER_NORM_TOL {
        c / size
    } else {
        DVec3::ZERO
    };
    let by_at = along.cross(c) / len;
    (by_at, c.cross(w) / len - along * (size / (len * len * len)))
}

/// How far a point `w` from the start of one line, along `d1`, is from the
/// start of another, along `d2`, along the line square to both: `w · n̂` with
/// `n = d1 × d2`.
fn skew_distance(w: DVec3, d1: DVec3, d2: DVec3) -> f64 {
    let n = d1.cross(d2);
    w.dot(n) / guarded_norm(n).0
}

/// The gradients of a [`skew_distance`] over `w`, `d1` and `d2`.
fn skew_distance_gradient(w: DVec3, d1: DVec3, d2: DVec3) -> (DVec3, DVec3, DVec3) {
    let n = d1.cross(d2);
    let size = n.length();
    if size <= SOLVER_NORM_TOL {
        return (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
    }
    let unit = n / size;
    let by_n = (w - unit * w.dot(unit)) / size;
    (unit, d2.cross(by_n), by_n.cross(d1))
}

/// The point of the plane `normal · x = offset` nearest to the origin.
pub(crate) fn plane_foot(normal: DVec3, offset: f64) -> DVec3 {
    let (len, _) = guarded_norm(normal);
    normal * (offset / (len * len))
}

/// What `toward ·` [`plane_foot`] changes by with the normal and the offset.
pub(crate) fn plane_foot_gradient(normal: DVec3, offset: f64, toward: DVec3) -> (DVec3, f64) {
    let (len, _) = guarded_norm(normal);
    let square = len * len;
    let by_normal = (toward - normal * (2.0 * normal.dot(toward) / square)) * (offset / square);
    (by_normal, normal.dot(toward) / square)
}

/// Where a point is next to the axis of a cone or a torus: the first three
/// parameters of `e` a point on it, the next three its direction.
struct Round {
    /// How far along the axis, and how far from it.
    along: f64,
    across: f64,
    /// The direction of the axis, and the one square to it towards the point.
    axis: DVec3,
    out: DVec3,
    /// The length of the axis vector.
    length: f64,
}

impl Round {
    fn of(params: &[f64], e: &SpaceEntity, at: DVec3) -> Self {
        let (off, along, length) = off_axis(params, e, at);
        let axis = vec3(params, e.param(3)) / length;
        let across = off.length();
        let out = if across > SOLVER_NORM_TOL {
            off / across
        } else {
            DVec3::ZERO
        };
        Self {
            along,
            across,
            axis,
            out,
            length,
        }
    }
}

/// The part of the way from the axis point of `e` (a cylinder, a cone, a torus)
/// to `at` that is square to the axis, the length of the rest, and that of the
/// axis vector.
fn off_axis(params: &[f64], e: &SpaceEntity, at: DVec3) -> (DVec3, f64, f64) {
    let axis = vec3(params, e.param(3));
    let (len, _) = guarded_norm(axis);
    let along = axis / len;
    let v = at - vec3(params, e.param(0));
    let proj = v.dot(along);
    (v - along * proj, proj, len)
}

/// The gradients of the distance of `at` from the axis of cylinder `e`: over
/// `at` (the axis point moves it the other way) and over the axis vector.
fn off_axis_gradient(params: &[f64], e: &SpaceEntity, at: DVec3) -> (DVec3, DVec3) {
    let (off, proj, len) = off_axis(params, e, at);
    let slope = 2.0 * guarded_norm(off).1;
    (off * slope, off * (-proj * slope / len))
}

/// The unit vector from the centre of arc `e` to its start or end.
fn arc_end_radial(e: &SpaceEntity, at_start: bool) -> DVec3 {
    let frame = e.curve_frame();
    frame.radial(if at_start {
        frame.start_angle
    } else {
        frame.normalized_end_angle()
    })
}

/// Where spline `e` starts (or ends), as the shares of its control points
/// there, each by where it is stored: its first (last) control point whole,
/// of a Bézier curve and of a B-spline that starts (ends) at one; of
/// another, each control point's share at the knot it starts (ends) at.
fn spline_end(e: &SpaceEntity, at_start: bool) -> Vec<(usize, f64)> {
    let last = e.control_point_count.saturating_sub(1);
    let whole = vec![(e.param(if at_start { 0 } else { last * 3 }), 1.0)];
    let Some(basis) = e.spline.as_deref() else {
        return whole;
    };
    if basis.is_clamped(!at_start) || e.control_point_count == 0 {
        return whole;
    }
    let (start, end) = basis.ends();
    let t = if at_start { start } else { end };
    let n = e.control_point_count;
    (Curve::shares_of(basis, n, t).iter().enumerate())
        .filter(|(_, share)| share[0] != 0.0)
        .map(|(i, share)| (e.param(3 * i), share[0]))
        .collect()
}

/// A spline where it stands: its control points and, of a B-spline, its
/// knots and weights.
struct Curve<'a> {
    points: Vec<DVec3>,
    basis: Option<&'a crate::Spline>,
}

impl<'a> Curve<'a> {
    fn of(params: &[f64], e: &'a SpaceEntity) -> Self {
        Curve {
            points: control_points(params, e),
            basis: e.spline.as_deref(),
        }
    }

    /// Where its parameter runs: 0 to 1 of a Bézier curve, between the
    /// knots it starts and ends at of a B-spline.
    fn range(&self) -> [f64; 2] {
        self.basis.map_or([0.0, 1.0], |basis| {
            let (start, end) = basis.ends();
            [start, end]
        })
    }

    /// How many places the search for its nearest point looks at between
    /// its ends: twenty, of a B-spline as many in each piece, at most 400.
    fn samples(&self) -> usize {
        self.basis.map_or(20, |basis| {
            (20 * basis.breaks().len().saturating_sub(1)).clamp(20, 400)
        })
    }

    /// Of a B-spline of `n` control points: each one's share of the point at
    /// `t` and that share's first two derivatives (rational, of a curve with
    /// weights: [`crate::Spline`] makes them so); every control point listed,
    /// whether or not it has a share there.
    fn shares_of(basis: &crate::Spline, n: usize, t: f64) -> Vec<[f64; 3]> {
        let (first, shares) = basis.shares(t);
        let mut out = vec![[0.0; 3]; n];
        for (k, share) in shares.iter().enumerate() {
            if let Some(cell) = out.get_mut(first + k) {
                *cell = [share[0], share[1], share[2]];
            }
        }
        out
    }

    /// The point at `t` and its first two derivatives.
    fn at(&self, t: f64) -> [DVec3; 3] {
        let Some(basis) = self.basis else {
            let cp = &self.points;
            return [
                bezier_eval(cp, t),
                bezier_deriv(cp, t),
                bezier_second_deriv(cp, t),
            ];
        };
        let mut out = [DVec3::ZERO; 3];
        let shares = Self::shares_of(basis, self.points.len(), t);
        for (p, share) in self.points.iter().zip(&shares) {
            for d in 0..3 {
                out[d] += *p * share[d];
            }
        }
        out
    }

    /// Each control point's share of the point at `t`, and that share's
    /// derivative: what the point and the tangent move by with it.
    fn shares(&self, t: f64) -> Vec<[f64; 2]> {
        let n = self.points.len();
        let Some(basis) = self.basis else {
            return (0..n)
                .map(|i| [bernstein(n - 1, i, t), bernstein_deriv(n - 1, i, t)])
                .collect();
        };
        (Self::shares_of(basis, n, t).iter())
            .map(|share| [share[0], share[1]])
            .collect()
    }

    /// The parameter of its point nearest `p`: the nearer of the ends and of
    /// the nearest points between two samples where the distance stops
    /// falling and starts to rise.
    ///
    /// (A Newton step from the nearest sample alone runs to whatever point
    /// the distance is level at: from an end that is nearest, to a farthest
    /// point within, the bottom of a trough seen from beyond its centre of
    /// curvature.)
    fn nearest(&self, p: DVec3) -> f64 {
        let [lo, hi] = self.range();
        let samples = self.samples();
        // Half the square of the distance, and its slope (C − p)·C'.
        let far = |t: f64| (p - self.at(t)[0]).length_squared();
        let slope = |t: f64| {
            let [c, d1, _] = self.at(t);
            (c - p).dot(d1)
        };
        let mut best = (lo, far(lo));
        if far(hi) < best.1 {
            best = (hi, far(hi));
        }
        let (mut a, mut at_a) = (lo, slope(lo));
        for i in 1..=samples {
            let b = lo + (hi - lo) * (i as f64 / samples as f64);
            let at_b = slope(b);
            if at_a < 0.0 && at_b >= 0.0 {
                let t = self.nearest_between(p, a, b);
                let d = far(t);
                if d < best.1 {
                    best = (t, d);
                }
            }
            (a, at_a) = (b, at_b);
        }
        best.0
    }

    /// Its point nearest `p` between `lo` and `hi`, where the distance falls
    /// at `lo` and rises at `hi`: by Newton steps on the slope of the
    /// distance, halving the stretch instead where a step would leave it or
    /// the distance does not curve up.
    fn nearest_between(&self, p: DVec3, mut lo: f64, mut hi: f64) -> f64 {
        let mut t = 0.5 * (lo + hi);
        for _ in 0..64 {
            let [c, d1, d2] = self.at(t);
            let v = c - p;
            let slope = v.dot(d1);
            if slope == 0.0 {
                return t;
            }
            if slope < 0.0 {
                lo = t;
            } else {
                hi = t;
            }
            let curving = d1.length_squared() + v.dot(d2);
            let step = t - slope / curving;
            let next = if curving > 0.0 && lo < step && step < hi {
                step
            } else {
                0.5 * (lo + hi)
            };
            if next == t || hi - lo <= f64::EPSILON * hi.abs().max(1.0) {
                return next;
            }
            t = next;
        }
        t
    }
}

/// The constraint that puts `point` on `surface`, by its kind: what its
/// residual is is the point's signed distance from it.
fn on_surface(
    point: SpacePointRef,
    surface: SpaceEntityId,
    entities: &[SpaceEntity],
) -> SpaceConstraint {
    match entities[surface].kind {
        SpaceEntityKind::Plane => SpaceConstraint::PointOnPlane {
            point,
            plane: surface,
        },
        SpaceEntityKind::Sphere => SpaceConstraint::PointOnSphere {
            point,
            sphere: surface,
        },
        SpaceEntityKind::Cylinder => SpaceConstraint::PointOnCylinder {
            point,
            cylinder: surface,
        },
        SpaceEntityKind::Cone => SpaceConstraint::PointOnCone {
            point,
            cone: surface,
        },
        SpaceEntityKind::Torus => SpaceConstraint::PointOnTorus {
            point,
            torus: surface,
        },
        _ => SpaceConstraint::PointOnSurface { point, surface },
    }
}

/// A surface where it stands: its control points, row after row, and, of a
/// B-spline surface, its knots and weights.
struct Patch<'a> {
    rows: usize,
    cols: usize,
    points: Vec<DVec3>,
    basis: Option<&'a SurfaceBasis>,
}

/// Where a point is to a patch: the parameters of the patch's point nearest
/// it, the unit normal there and how far the point is along it.
struct Across {
    u: f64,
    v: f64,
    normal: DVec3,
    distance: f64,
}

impl<'a> Patch<'a> {
    fn of(params: &[f64], e: &'a SpaceEntity) -> Self {
        let rows = e.rows.max(1);
        Patch {
            rows,
            cols: (e.control_point_count / rows).max(1),
            points: control_points(params, e),
            basis: e.surface.as_deref(),
        }
    }

    /// Of a B-spline surface: each control point's weighted product of the
    /// functions across and along at `(u, v)`, and its derivatives along `u`,
    /// along `v`, along `u` twice, along both and along `v` twice, row after
    /// row; every control point listed, whether or not it has a share there.
    fn homogeneous(
        basis: &SurfaceBasis,
        rows: usize,
        cols: usize,
        u: f64,
        v: f64,
    ) -> Vec<[f64; 6]> {
        let functions = |of: &crate::Spline, t: f64, n: usize| {
            let (first, shares) = of.shares(t);
            let mut out = vec![[0.0; 3]; n];
            for (k, share) in shares.iter().enumerate() {
                if let Some(cell) = out.get_mut(first + k) {
                    *cell = [share[0], share[1], share[2]];
                }
            }
            out
        };
        let (across, along) = (functions(&basis.u, u, rows), functions(&basis.v, v, cols));
        (0..rows * cols)
            .map(|k| {
                let (a, b) = (across[k / cols], along[k % cols]);
                let w = basis.weights.get(k).copied().unwrap_or(1.0);
                [
                    a[0] * b[0],
                    a[1] * b[0],
                    a[0] * b[1],
                    a[2] * b[0],
                    a[1] * b[1],
                    a[0] * b[2],
                ]
                .map(|x| x * w)
            })
            .collect()
    }

    /// Of a B-spline surface: the point at `(u, v)` and its derivatives,
    /// along `u`, along `v`, along `u` twice, along both, along `v` twice,
    /// each from those of the weighted sum of the control points and of the
    /// weights (the quotient's rule).
    fn derivatives(&self, basis: &SurfaceBasis, u: f64, v: f64) -> [DVec3; 6] {
        let (mut w, mut a) = ([0.0; 6], [DVec3::ZERO; 6]);
        for (k, h) in Self::homogeneous(basis, self.rows, self.cols, u, v)
            .iter()
            .enumerate()
        {
            for d in 0..6 {
                w[d] += h[d];
                a[d] += self.points[k] * h[d];
            }
        }
        let s = a[0] / w[0];
        let su = (a[1] - s * w[1]) / w[0];
        let sv = (a[2] - s * w[2]) / w[0];
        let suu = (a[3] - su * (2.0 * w[1]) - s * w[3]) / w[0];
        let suv = (a[4] - su * w[2] - sv * w[1] - s * w[4]) / w[0];
        let svv = (a[5] - sv * (2.0 * w[2]) - s * w[5]) / w[0];
        [s, su, sv, suu, suv, svv]
    }

    /// Where its parameters run, across and along: 0 to 1 for a Bézier
    /// patch, between the knots each starts and ends at for a B-spline
    /// surface; and how many places of each the search for the nearest point
    /// starts from (eight a piece, as many as a Bézier patch has, and no
    /// more than sixty-four).
    fn ranges(&self) -> ([f64; 2], [f64; 2], [usize; 2]) {
        match self.basis {
            None => ([0.0, 1.0], [0.0, 1.0], [8, 8]),
            Some(basis) => {
                let span = |of: &crate::Spline| {
                    let (start, end) = of.ends();
                    let mut knots: Vec<f64> = (of.knots.iter().copied())
                        .filter(|k| (start..end).contains(k))
                        .collect();
                    knots.dedup();
                    ([start, end], (8 * knots.len()).clamp(8, 64))
                };
                let ((u, gu), (v, gv)) = (span(&basis.u), span(&basis.v));
                (u, v, [gu, gv])
            }
        }
    }

    /// Each control point's share of the point at `(u, v)`, row after row.
    fn shares(&self, u: f64, v: f64) -> Vec<f64> {
        if let Some(basis) = self.basis {
            let h = Self::homogeneous(basis, self.rows, self.cols, u, v);
            let total: f64 = h.iter().map(|h| h[0]).sum();
            return h.iter().map(|h| h[0] / total).collect();
        }
        let (m, n) = (self.rows - 1, self.cols - 1);
        let across: Vec<f64> = (0..self.rows).map(|i| bernstein(m, i, u)).collect();
        let along: Vec<f64> = (0..self.cols).map(|j| bernstein(n, j, v)).collect();
        (0..self.rows * self.cols)
            .map(|k| across[k / self.cols] * along[k % self.cols])
            .collect()
    }

    /// The second derivatives at `(u, v)`: along `u` twice, along both, along
    /// `v` twice.
    fn bends(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        if let Some(basis) = self.basis {
            let [_, _, _, uu, uv, vv] = self.derivatives(basis, u, v);
            return (uu, uv, vv);
        }
        let (m, n) = (self.rows - 1, self.cols - 1);
        let second = |k: usize, i: usize, t: f64| {
            if k < 2 {
                return 0.0;
            }
            let b = |j: Option<usize>| {
                j.filter(|&j| j <= k - 2)
                    .map_or(0.0, |j| bernstein(k - 2, j, t))
            };
            (k * (k - 1)) as f64 * (b(i.checked_sub(2)) - 2.0 * b(i.checked_sub(1)) + b(Some(i)))
        };
        let (mut uu, mut uv, mut vv) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
        for i in 0..self.rows {
            let (b, db, ddb) = (
                bernstein(m, i, u),
                bernstein_deriv(m, i, u),
                second(m, i, u),
            );
            for j in 0..self.cols {
                let (c, dc, ddc) = (
                    bernstein(n, j, v),
                    bernstein_deriv(n, j, v),
                    second(n, j, v),
                );
                let p = self.points[i * self.cols + j];
                uu += p * (ddb * c);
                uv += p * (db * dc);
                vv += p * (b * ddc);
            }
        }
        (uu, uv, vv)
    }

    /// The point at `(u, v)` and the derivatives there along `u` and `v`.
    fn at(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        if let Some(basis) = self.basis {
            let [s, su, sv, ..] = self.derivatives(basis, u, v);
            return (s, su, sv);
        }
        let (m, n) = (self.rows - 1, self.cols - 1);
        let (mut s, mut su, mut sv) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
        for i in 0..self.rows {
            let (b, db) = (bernstein(m, i, u), bernstein_deriv(m, i, u));
            for j in 0..self.cols {
                let (c, dc) = (bernstein(n, j, v), bernstein_deriv(n, j, v));
                let p = self.points[i * self.cols + j];
                s += p * (b * c);
                su += p * (db * c);
                sv += p * (b * dc);
            }
        }
        (s, su, sv)
    }

    /// Where `p` is to it: from the nearest of a grid of its points, Newton's
    /// steps on the square of the distance (the patch's bending left out where
    /// with it a step would not go downhill), each halved until it brings the
    /// point nearer (far from a patch that bends, a whole step can overshoot,
    /// and the steps go to and fro). Past the patch's edge its polynomials go
    /// on, so that the nearest point is one where the distance is level and
    /// the residual smooth: held within two patches' widths and a step, a
    /// point dragged out past the edge read as a corpus drag does gave a
    /// derivative a twentieth off; ten widths out it is held there.
    fn across(&self, p: DVec3) -> Across {
        let ([u0, u1], [v0, v1], [gu, gv]) = self.ranges();
        let (wu, wv) = (u1 - u0, v1 - v0);
        let mut best = (u0, v0, f64::INFINITY);
        for a in 0..=gu {
            for b in 0..=gv {
                let (u, v) = (
                    u0 + wu * (a as f64 / gu as f64),
                    v0 + wv * (b as f64 / gv as f64),
                );
                let d = (self.at(u, v).0 - p).length_squared();
                if d < best.2 {
                    best = (u, v, d);
                }
            }
        }
        let (mut u, mut v, mut far) = best;
        for _ in 0..60 {
            let (s, su, sv) = self.at(u, v);
            let r = s - p;
            let (g, h) = (su.dot(r), sv.dot(r));
            // Newton's, the patch's bending in, where that leaves the step
            // downhill; else without it.
            let (uu, uv, vv) = self.bends(u, v);
            let full = (
                su.dot(su) + uu.dot(r),
                su.dot(sv) + uv.dot(r),
                sv.dot(sv) + vv.dot(r),
            );
            let plain = (su.dot(su), su.dot(sv), sv.dot(sv));
            let downhill =
                |(a, b, c): (f64, f64, f64)| a > 0.0 && a * c - b * b > 1.0e-30 * a * c.abs();
            let (a, b, c) = if downhill(full) { full } else { plain };
            let det = a * c - b * b;
            if det.is_nan() || det.abs() <= 1.0e-30 {
                break;
            }
            let (mut du, mut dv) = ((-g * c + h * b) / det, (g * b - h * a) / det);
            let mut taken = false;
            for _ in 0..40 {
                let (nu, nv) = (
                    (u + du).clamp(u0 - 10.0 * wu, u1 + 10.0 * wu),
                    (v + dv).clamp(v0 - 10.0 * wv, v1 + 10.0 * wv),
                );
                let nearer = (self.at(nu, nv).0 - p).length_squared();
                if nearer <= far {
                    taken = (nu - u).abs().max((nv - v).abs()) > 1.0e-15;
                    (u, v, far) = (nu, nv, nearer);
                    break;
                }
                (du, dv) = (du / 2.0, dv / 2.0);
            }
            if !taken {
                break;
            }
        }
        let (s, su, sv) = self.at(u, v);
        let normal = su.cross(sv).normalize_or_zero();
        Across {
            u,
            v,
            normal,
            distance: (p - s).dot(normal),
        }
    }
}

fn control_points(params: &[f64], e: &SpaceEntity) -> Vec<DVec3> {
    (0..e.control_point_count)
        .map(|i| vec3(params, e.param(i * 3)))
        .collect()
}

// ── Bezier curve evaluation (3D-4) ─────────────────────────────────────────

/// Binomial coefficient C(n, k).
fn binom(n: usize, k: usize) -> f64 {
    if k > n {
        return 0.0;
    }
    let k = k.min(n - k);
    let mut result = 1.0;
    for i in 0..k {
        result = result * (n - i) as f64 / (i + 1) as f64;
    }
    result
}

/// The Bernstein polynomial `B_i` of degree `k` at `t`.
fn bernstein(k: usize, i: usize, t: f64) -> f64 {
    binom(k, i) * t.powi(i as i32) * (1.0 - t).powi((k - i) as i32)
}

/// The derivative of the Bernstein polynomial `B_i` of degree `k` at `t`:
/// `k (B_{i-1}^{k-1} - B_i^{k-1})`.
fn bernstein_deriv(k: usize, i: usize, t: f64) -> f64 {
    if k == 0 {
        return 0.0;
    }
    let lower = if i > 0 {
        bernstein(k - 1, i - 1, t)
    } else {
        0.0
    };
    let upper = if i < k { bernstein(k - 1, i, t) } else { 0.0 };
    k as f64 * (lower - upper)
}

/// Evaluate a Bezier curve at parameter `t`.
///
/// `cp` are the control points; the curve degree is `cp.len() - 1`.
fn bezier_eval(cp: &[DVec3], t: f64) -> DVec3 {
    let n = cp.len() - 1;
    let mut out = DVec3::ZERO;
    for (i, &p) in cp.iter().enumerate() {
        out += p * bernstein(n, i, t);
    }
    out
}

/// Evaluate the first derivative of a Bezier curve at parameter `t`: a
/// Bezier of one degree less, with control points `n (P_{i+1} - P_i)`.
fn bezier_deriv(cp: &[DVec3], t: f64) -> DVec3 {
    let n = cp.len() - 1;
    let mut out = DVec3::ZERO;
    for i in 0..n {
        out += (cp[i + 1] - cp[i]) * n as f64 * bernstein(n - 1, i, t);
    }
    out
}

/// Evaluate the second derivative of a Bezier curve at parameter `t`: a
/// Bezier of two degrees less, with control points
/// `n (n-1) (P_{i+2} - 2 P_{i+1} + P_i)`.
fn bezier_second_deriv(cp: &[DVec3], t: f64) -> DVec3 {
    let n = cp.len() - 1;
    if n < 2 {
        return DVec3::ZERO;
    }
    let scale = (n * (n - 1)) as f64;
    let mut out = DVec3::ZERO;
    for i in 0..n - 1 {
        out += (cp[i + 2] - cp[i + 1] * 2.0 + cp[i]) * (scale * bernstein(n - 2, i, t));
    }
    out
}

/// The parameter of the point on the Bézier curve of control points `cp`
/// nearest `p` (see `Curve::nearest`).
#[cfg(test)]
fn nearest_on_bezier(cp: &[DVec3], p: DVec3) -> f64 {
    let curve = Curve {
        points: cp.to_vec(),
        basis: None,
    };
    curve.nearest(p)
}

#[cfg(test)]
mod jacobian_tests {
    use super::*;
    use crate::space3d::entity::SpaceFrame3;

    /// Fixture entities: index 0/1 points, 2/3 lines, 4/5 planes,
    /// 6/7 spheres, 8/9 cylinders, 10/11 circles, 12/13 arcs, 14 a cubic
    /// spline, 15 a cone, 16 a torus.
    fn fixture() -> (Vec<f64>, Vec<SpaceEntity>) {
        let params = vec![
            0.3, -0.7, 1.1, // point 0
            2.2, 0.4, -0.9, // point 1
            1.3, -0.2, 0.5, 2.7, 1.4, -1.3, // line 2
            0.2, 1.1, -0.4, -1.6, 2.3, 0.8, // line 3
            0.6, -0.48, 0.64, 1.7, // plane 4
            0.0, 0.8, 0.6, -0.4, // plane 5
            0.5, 1.5, -2.0, 1.2, // sphere 6
            -1.1, 0.3, 0.9, 2.3, // sphere 7
            0.4, -0.6, 1.2, 0.3, 0.9, -0.2, 0.8, // cylinder 8
            1.7, 0.2, -0.5, -0.5, 0.4, 0.7, 1.4, // cylinder 9
            1.2, -0.8, 0.4, 1.5, // circle 10
            -0.6, 1.4, 0.9, 2.1, // circle 11
            0.7, 0.2, -1.1, 1.3, // arc 12
            -1.3, -0.5, 0.8, 0.9, // arc 13
            0.1, 0.2, -0.3, 1.2, 1.6, 0.4, 2.3, 1.1, 1.5, 3.4, -0.2, 0.6, // spline 14
            -0.8, 0.5, -1.4, 0.4, -0.3, 1.1, 0.5, // cone 15
            0.9, -1.2, 0.3, 0.2, 0.7, 0.9, 1.6, 0.4, // torus 16
            2.7, // variable 17
            0.4, 1.3, -0.6, -0.3, 0.6, 0.8, 0.35, // cone 18
            -0.7, 0.4, 1.5, 0.5, -0.2, 0.8, 1.2, 0.3, // torus 19
            1.1, -0.4, 0.2, 0.3, 1.5, 1.0, 1.9, -0.6, 0.7, 2.8, 0.9, -0.1, // spline 20
        ];
        let frame = |normal: glam::DVec3, x: glam::DVec3, a0: f64, a1: f64| {
            SpaceFrame3::sanitized(normal, x, a0, a1)
        };
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 0),
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 3),
            SpaceEntity::new(SpaceEntityKind::SpaceLine, 6),
            SpaceEntity::new(SpaceEntityKind::SpaceLine, 12),
            SpaceEntity::new(SpaceEntityKind::Plane, 18),
            SpaceEntity::new(SpaceEntityKind::Plane, 22),
            SpaceEntity::new(SpaceEntityKind::Sphere, 26),
            SpaceEntity::new(SpaceEntityKind::Sphere, 30),
            SpaceEntity::new(SpaceEntityKind::Cylinder, 34),
            SpaceEntity::new(SpaceEntityKind::Cylinder, 41),
            SpaceEntity::with_frame(
                SpaceEntityKind::SpaceCircle,
                48,
                frame(glam::DVec3::Z, glam::DVec3::X, 0.0, 0.0),
            ),
            SpaceEntity::with_frame(
                SpaceEntityKind::SpaceCircle,
                52,
                frame(
                    glam::DVec3::new(0.6, -0.48, 0.64),
                    glam::DVec3::new(0.0, 0.8, 0.6),
                    0.0,
                    0.0,
                ),
            ),
            SpaceEntity::with_frame(
                SpaceEntityKind::SpaceArc,
                56,
                frame(
                    glam::DVec3::new(0.6, -0.48, 0.64),
                    glam::DVec3::new(0.8, 0.6, 0.0),
                    -1.2,
                    1.1,
                ),
            ),
            SpaceEntity::with_frame(
                SpaceEntityKind::SpaceArc,
                60,
                frame(
                    glam::DVec3::new(0.0, 0.6, 0.8),
                    glam::DVec3::new(0.0, -0.8, 0.6),
                    2.0,
                    5.5,
                ),
            ),
            SpaceEntity::with_control_points(SpaceEntityKind::SpaceSpline, 64, 4),
            SpaceEntity::new(SpaceEntityKind::Cone, 76),
            SpaceEntity::new(SpaceEntityKind::Torus, 83),
            SpaceEntity::new(SpaceEntityKind::Variable, 91),
            SpaceEntity::new(SpaceEntityKind::Cone, 92),
            SpaceEntity::new(SpaceEntityKind::Torus, 99),
            SpaceEntity::with_control_points(SpaceEntityKind::SpaceSpline, 107, 4),
        ];
        (params, entities)
    }

    /// Every variant of the 3D constraint vocabulary at two parameter
    /// points. A variant added to `residuals` without a matching
    /// `jacobian` arm cannot compile; a wrong derivative fails here.
    fn all_variants() -> Vec<SpaceConstraint> {
        use SpacePointRef::{
            ArcCenter, CircleCenter, ConeApex, Control, LineEnd, LineStart, Point, SphereCenter,
            TorusCenter,
        };
        vec![
            SpaceConstraint::Coincident(Point(0), Point(1)),
            SpaceConstraint::Fixed {
                point: Point(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::Fixed {
                point: LineEnd(2),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::Fixed {
                point: SphereCenter(7),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::PointDistance {
                p1: Point(0),
                p2: LineStart(2),
                distance: 2.5,
            },
            SpaceConstraint::PointDistanceAlongDir {
                p1: Point(0),
                p2: LineEnd(3),
                dx: 0.2,
                dy: -0.7,
                dz: 0.4,
                distance: 1.5,
            },
            SpaceConstraint::LineLength {
                line: 2,
                length: 3.0,
            },
            SpaceConstraint::PointOnLine {
                point: Point(0),
                line: 2,
            },
            SpaceConstraint::PointOnPlane {
                point: Point(0),
                plane: 4,
            },
            SpaceConstraint::PointOnSphere {
                point: Point(0),
                sphere: 6,
            },
            SpaceConstraint::LineParallelToDir {
                line: 2,
                dx: 0.2,
                dy: 0.9,
                dz: -0.3,
            },
            SpaceConstraint::LineParallelLine(2, 3),
            SpaceConstraint::LinePerpendicularLine(2, 3),
            SpaceConstraint::EqualLineLength(2, 3),
            SpaceConstraint::PlaneNormal {
                plane: 4,
                nx: 0.1,
                ny: 0.7,
                nz: 0.3,
            },
            SpaceConstraint::PlaneParallel(4, 5),
            SpaceConstraint::PlanePerpendicular(4, 5),
            SpaceConstraint::LineInPlane { line: 2, plane: 4 },
            SpaceConstraint::LinePerpendicularPlane { line: 2, plane: 4 },
            SpaceConstraint::LineParallelPlane { line: 2, plane: 4 },
            SpaceConstraint::SphereRadius {
                sphere: 6,
                radius: 1.0,
            },
            SpaceConstraint::SphereTangent {
                s1: 6,
                s2: 7,
                external: true,
            },
            SpaceConstraint::SphereTangent {
                s1: 6,
                s2: 7,
                external: false,
            },
            SpaceConstraint::EqualSphereRadius(6, 7),
            SpaceConstraint::AngleLineLine {
                l1: 2,
                l2: 3,
                angle_rad: 0.7,
            },
            SpaceConstraint::AnglePlanePlane {
                p1: 4,
                p2: 5,
                angle_rad: 0.6,
            },
            SpaceConstraint::AngleLinePlane {
                line: 2,
                plane: 4,
                angle_rad: 0.4,
            },
            SpaceConstraint::PointPlaneDistance {
                point: Point(0),
                plane: 4,
                distance: 0.5,
            },
            SpaceConstraint::Concentric3D(6, 7),
            SpaceConstraint::CylinderRadius {
                cylinder: 8,
                radius: 0.8,
            },
            SpaceConstraint::PointOnCylinder {
                point: Point(0),
                cylinder: 8,
            },
            SpaceConstraint::CylinderTangent {
                c1: 8,
                c2: 9,
                external: true,
            },
            SpaceConstraint::CylinderTangent {
                c1: 8,
                c2: 9,
                external: false,
            },
            SpaceConstraint::PlaneTangentToSphere {
                plane: 4,
                sphere: 6,
            },
            // ── 3D-3 circle/arc family ───────────────────────────────────────
            SpaceConstraint::PointOnCircle {
                point: Point(0),
                circle: 10,
            },
            SpaceConstraint::PointOnArc {
                point: Point(1),
                arc: 12,
            },
            SpaceConstraint::LineTangentCircle {
                line: 2,
                circle: 10,
            },
            SpaceConstraint::LineTangentCircle {
                line: 3,
                circle: 12,
            },
            SpaceConstraint::CircleCircleTangent {
                c1: 10,
                c2: 11,
                external: true,
            },
            SpaceConstraint::CircleCircleTangent {
                c1: 10,
                c2: 11,
                external: false,
            },
            SpaceConstraint::EqualRadius(10, 11),
            SpaceConstraint::CircleRadius {
                circle: 10,
                radius: 1.5,
            },
            SpaceConstraint::Midpoint {
                point: Point(0),
                line: 2,
            },
            SpaceConstraint::Symmetric {
                p1: Point(0),
                p2: Point(1),
                line: 3,
            },
            SpaceConstraint::PointAtArcEndpoint {
                point: Point(0),
                arc: 12,
                at_start: true,
            },
            SpaceConstraint::PointAtArcEndpoint {
                point: LineEnd(3),
                arc: 13,
                at_start: false,
            },
            SpaceConstraint::Concentric3D(10, 12),
            SpaceConstraint::Fixed {
                point: CircleCenter(10),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::Fixed {
                point: ArcCenter(13),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::PointDistance {
                p1: CircleCenter(11),
                p2: ArcCenter(12),
                distance: 2.0,
            },
            SpaceConstraint::SplineEndpoint {
                point: Point(0),
                spline: 14,
                at_start: true,
            },
            SpaceConstraint::SplineEndpoint {
                point: LineEnd(2),
                spline: 14,
                at_start: false,
            },
            SpaceConstraint::SplineControlPointMidpoint {
                spline: 14,
                midpoint_index: 1,
                first_index: 0,
                second_index: 3,
            },
            SpaceConstraint::SplineControlPointSymmetric {
                spline: 14,
                first_index: 1,
                second_index: 2,
                line: 3,
            },
            // Nearest points at the start of the curve, inside it, and
            // (the sphere centre) wherever that one falls.
            SpaceConstraint::PointOnSpline {
                point: Point(0),
                spline: 14,
            },
            SpaceConstraint::PointOnSpline {
                point: Point(1),
                spline: 14,
            },
            SpaceConstraint::PointOnSpline {
                point: LineEnd(2),
                spline: 14,
            },
            SpaceConstraint::PointOnSpline {
                point: SphereCenter(7),
                spline: 14,
            },
            SpaceConstraint::PointLineDistance {
                point: Point(0),
                line: 3,
                distance: 0.7,
            },
            SpaceConstraint::PointLineDistance {
                point: LineEnd(2),
                line: 3,
                distance: 0.7,
            },
            SpaceConstraint::LineLineDistance {
                l1: 2,
                l2: 3,
                distance: 0.4,
            },
            SpaceConstraint::PlanePlaneDistance {
                p1: 4,
                p2: 5,
                distance: 1.1,
            },
            SpaceConstraint::PlanePlaneDistance {
                p1: 5,
                p2: 4,
                distance: -0.3,
            },
            SpaceConstraint::SymmetricPlane {
                p1: Point(0),
                p2: Point(1),
                plane: 4,
            },
            SpaceConstraint::SymmetricPlane {
                p1: LineStart(3),
                p2: SphereCenter(6),
                plane: 5,
            },
            SpaceConstraint::PointOnCone {
                point: Point(0),
                cone: 15,
            },
            SpaceConstraint::PointOnCone {
                point: Point(1),
                cone: 15,
            },
            SpaceConstraint::ConeAngle {
                cone: 15,
                angle: 0.6,
            },
            SpaceConstraint::PointOnTorus {
                point: Point(0),
                torus: 16,
            },
            SpaceConstraint::PointOnTorus {
                point: LineEnd(3),
                torus: 16,
            },
            SpaceConstraint::TorusMajorRadius {
                torus: 16,
                radius: 1.5,
            },
            SpaceConstraint::TorusMinorRadius {
                torus: 16,
                radius: 0.3,
            },
            SpaceConstraint::Concentric3D(16, 6),
            SpaceConstraint::Coincident(ConeApex(15), TorusCenter(16)),
            SpaceConstraint::PointDistance {
                p1: ConeApex(15),
                p2: Point(1),
                distance: 1.0,
            },
            SpaceConstraint::VariableValue {
                variable: 17,
                value: 1.5,
            },
            // The axes of a cylinder, a cone and a torus against a direction.
            SpaceConstraint::AxisAngle {
                shape: 8,
                dx: 1.0,
                dy: 0.2,
                dz: -0.3,
                angle_rad: 1.1,
            },
            SpaceConstraint::AxisAngle {
                shape: 15,
                dx: 0.0,
                dy: 1.0,
                dz: 0.0,
                angle_rad: 0.4,
            },
            SpaceConstraint::AxisAngle {
                shape: 16,
                dx: 0.3,
                dy: -0.4,
                dz: 1.0,
                angle_rad: 2.0,
            },
            // A control point of a spline, as a point of the rest.
            SpaceConstraint::fix_point(
                Control {
                    spline: 14,
                    index: 1,
                },
                1.0,
                1.5,
                0.5,
            ),
            SpaceConstraint::PointDistance {
                p1: Control {
                    spline: 20,
                    index: 3,
                },
                p2: Point(1),
                distance: 2.0,
            },
            // A copy of each kind, by each way there is.
            copy(0, 1, SpaceBy::Mirror(4)),
            copy(0, 1, turn(3, 0.7)),
            copy(2, 3, SpaceBy::Mirror(5)),
            copy(2, 3, moved(Point(0), LineEnd(2), 1.5)),
            copy(4, 5, turn(2, -1.1)),
            copy(4, 5, SpaceBy::Mirror(5)),
            copy(4, 5, moved(SphereCenter(6), Point(1), 0.5)),
            copy(6, 7, turn(3, 2.0)),
            copy(8, 9, turn(2, 0.4)),
            copy(8, 9, SpaceBy::Mirror(4)),
            copy(8, 9, moved(Point(0), Point(1), 1.0)),
            copy(10, 11, moved(Point(0), Point(1), 1.0)),
            copy(12, 13, moved(LineStart(2), LineEnd(2), -0.5)),
            copy(14, 20, turn(3, 1.3)),
            copy(15, 18, SpaceBy::Mirror(5)),
            copy(15, 18, turn(2, 0.9)),
            copy(16, 19, turn(3, -0.6)),
            copy(16, 19, moved(Point(1), Point(0), 2.0)),
        ]
    }

    fn copy(of: SpaceEntityId, is: SpaceEntityId, by: SpaceBy) -> SpaceConstraint {
        SpaceConstraint::Copy {
            of,
            is,
            by: Box::new(by),
        }
    }

    fn turn(axis: SpaceEntityId, angle_rad: f64) -> SpaceBy {
        SpaceBy::Turn { axis, angle_rad }
    }

    fn moved(from: SpacePointRef, to: SpacePointRef, times: f64) -> SpaceBy {
        SpaceBy::Move { from, to, times }
    }

    /// A copy drawn where it is to be, by each way there is, holds; and what
    /// a turned one measures is the angle it was turned by.
    #[test]
    fn a_copy_drawn_where_it_is_to_be_holds() {
        use SpacePointRef::{LineEnd, Point};
        let (mut params, entities) = fixture();
        for c in all_variants() {
            let SpaceConstraint::Copy { of, is, by } = &c else {
                continue;
            };
            // (Not one made by its own copy, which drawing it moves.)
            if by.entity() == Some(*is) {
                continue;
            }
            let image = copies::image_of(&entities[*of], by, &params, &entities);
            params[entities[*is].params()].copy_from_slice(&image);
            let mut f = vec![1.0; c.equation_count(&entities)];
            c.residuals(&params, &entities, &mut f);
            assert!(f.iter().all(|r| r.abs() < 1e-12), "{c:?}: {f:?}");
            if let SpaceBy::Turn { angle_rad, .. } = **by {
                let measured = c.measure(&params, &entities).unwrap();
                assert!((measured - angle_rad).abs() < 1e-12, "{c:?}: {measured}");
            }
        }
        // A copy moved by the way from one point to another (both of a
        // workplane's, say) is drawn by that way.
        let e = &entities[3];
        let shift = glam::DVec3::new(0.5, -1.0, 2.0);
        let moved_by = copies::image_moved(e, shift, &params);
        let by = moved(Point(0), LineEnd(3), 0.0);
        assert_eq!(
            copies::image_of(e, &by, &params, &entities),
            params[e.params()]
        );
        assert_eq!(moved_by[0], params[e.param(0)] + 0.5);
    }

    /// The slope of each dimension's residual over its value is the
    /// derivative a central difference of the residual finds.
    #[test]
    fn the_slope_over_the_value_is_the_derivative() {
        let (params, entities) = fixture();
        let mut checked = 0;
        for c in all_variants() {
            let rows = c.equation_count(&entities);
            let Some(value) = c.value() else {
                for row in 0..rows {
                    assert_eq!(c.value_slope(row, &params, &entities), 0.0, "{c:?}");
                }
                continue;
            };
            let at = |v: f64| {
                let mut c = c.clone();
                c.set_value(v);
                let mut f = vec![0.0; rows];
                c.residuals(&params, &entities, &mut f);
                f
            };
            let h = 1e-6;
            let (up, down) = (at(value + h), at(value - h));
            for row in 0..rows {
                let differed = (up[row] - down[row]) / (2.0 * h);
                let slope = c.value_slope(row, &params, &entities);
                assert!(
                    (slope - differed).abs() < 1e-7 * (1.0 + differed.abs()),
                    "{c:?} row {row}: {slope} vs {differed}"
                );
            }
            checked += 1;
        }
        assert!(checked >= 10, "only {checked}");
    }

    /// The cubic of the fixture (entity 14) and a point exactly on it.
    fn point_on_the_fixture_spline(t: f64) -> (Vec<f64>, Vec<SpaceEntity>) {
        let (mut params, entities) = fixture();
        let p = bezier_eval(&control_points(&params, &entities[14]), t);
        params[..3].copy_from_slice(&p.to_array());
        (params, entities)
    }

    fn on_fixture_spline() -> SpaceConstraint {
        SpaceConstraint::PointOnSpline {
            point: SpacePointRef::Point(0),
            spline: 14,
        }
    }

    /// The nearest-point parameter the constraint works with, read back
    /// from the fixture layout.
    fn nearest_parameter(params: &[f64], entities: &[SpaceEntity]) -> f64 {
        nearest_on_bezier(&control_points(params, &entities[14]), vec3(params, 0))
    }

    /// On the curve, and beside it where the nearest point is inside the
    /// span: the rows are the exact derivative, for the point and for every
    /// control point. Beside the curve this includes how the nearest point
    /// moves, which a Jacobian that held it fixed would get wrong.
    #[test]
    fn point_on_spline_jacobian_follows_the_nearest_point() {
        let c = on_fixture_spline();
        for t in [0.2, 0.45, 0.8] {
            let (mut params, entities) = point_on_the_fixture_spline(t);
            let mut f = [1.0_f64; 2];
            c.residuals(&params, &entities, &mut f);
            assert!(f.iter().all(|r| r.abs() < 1e-12), "on the curve: {f:?}");
            check_one(&c, &params, &entities);

            params[0] += 0.2;
            params[1] -= 0.3;
            params[2] += 0.25;
            let nearest = nearest_parameter(&params, &entities);
            assert!(nearest > 0.05 && nearest < 0.95, "t* = {nearest}");
            check_one(&c, &params, &entities);
        }
    }

    /// Beyond either end of the curve the nearest point is the end itself,
    /// and the rows are exact there too.
    #[test]
    fn point_on_spline_jacobian_is_exact_beyond_the_ends() {
        let c = on_fixture_spline();
        // Step back from the start and on from the end, along the tangent
        // and a little to the side.
        for (t, offset) in [(0.0, (-0.9, -1.0, -0.7)), (1.0, (0.8, -1.1, -0.5))] {
            let (mut params, entities) = point_on_the_fixture_spline(t);
            params[0] += offset.0;
            params[1] += offset.1;
            params[2] += offset.2;
            assert_eq!(nearest_parameter(&params, &entities), t);
            let mut f = [0.0_f64; 2];
            c.residuals(&params, &entities, &mut f);
            assert!(f.iter().any(|r| r.abs() > 0.1), "off to the side: {f:?}");
            check_one(&c, &params, &entities);
        }
    }

    /// A spline without control points contributes no row and must not
    /// panic while saying so.
    #[test]
    fn point_on_an_empty_spline_has_no_rows() {
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 0),
            SpaceEntity::with_control_points(SpaceEntityKind::SpaceSpline, 3, 0),
        ];
        let params = vec![1.0, 2.0, 3.0];
        let c = SpaceConstraint::PointOnSpline {
            point: SpacePointRef::Point(0),
            spline: 1,
        };
        let mut f = [1.0_f64; 2];
        c.residuals(&params, &entities, &mut f);
        assert_eq!(f, [0.0, 0.0]);
        let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); 2];
        c.jacobian(&params, &entities, &mut rows);
        assert!(rows.iter().all(Vec::is_empty));
    }

    fn check_one(c: &SpaceConstraint, params: &[f64], entities: &[SpaceEntity]) {
        let n_eq = c.equation_count(entities);
        let mut f = vec![0.0_f64; n_eq];
        c.residuals(params, entities, &mut f);
        let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n_eq];
        c.jacobian(params, entities, &mut rows);

        let h = 1.0e-6;
        for col in 0..params.len() {
            let mut p_plus = params.to_vec();
            p_plus[col] += h;
            let mut f_plus = vec![0.0_f64; n_eq];
            c.residuals(&p_plus, entities, &mut f_plus);
            let mut p_minus = params.to_vec();
            p_minus[col] -= h;
            let mut f_minus = vec![0.0_f64; n_eq];
            c.residuals(&p_minus, entities, &mut f_minus);

            for r in 0..n_eq {
                let fd = (f_plus[r] - f_minus[r]) / (2.0 * h);
                let mut analytic = 0.0_f64;
                for &(p, v) in &rows[r] {
                    if p == col {
                        analytic += v;
                    }
                }
                assert!(
                    (analytic - fd).abs() <= 1.0e-5 * (1.0 + fd.abs()),
                    "analytic Jacobian drifts from finite differences at row {r} col {col}: \
                     analytic {analytic} vs finite difference {fd} for {c:?}"
                );
            }
        }
    }

    #[test]
    fn analytic_jacobian_matches_finite_difference() {
        let (params, entities) = fixture();
        // Two evaluation points: the fixture and a deterministic perturbation,
        // so clamp/guard branches are exercised away from a single state.
        let mut perturbed = params.clone();
        for (i, v) in perturbed.iter_mut().enumerate() {
            *v += 0.037 * ((i % 7) as f64 - 3.0);
        }
        for c in all_variants() {
            check_one(&c, &params, &entities);
            check_one(&c, &perturbed, &entities);
        }
    }

    /// Structural completeness: every variant must report at least one
    /// touched parameter on every equation row (otherwise the constraint
    /// graph would drop its entities from the component it belongs to).
    #[test]
    fn every_row_touches_parameters() {
        let (params, entities) = fixture();
        for c in all_variants() {
            let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); c.equation_count(&entities)];
            c.jacobian(&params, &entities, &mut rows);
            for (r, row) in rows.iter().enumerate() {
                assert!(!row.is_empty(), "row {r} of {c:?} touches no parameter");
            }
        }
    }

    /// `references()` names exactly the entities whose parameters the
    /// Jacobian touches, and accepts the kind each of them has in the
    /// fixture. A variant whose reference list drifts from its equations
    /// fails here.
    #[test]
    fn references_agree_with_the_jacobian() {
        let (params, entities) = fixture();
        let owner = |param: usize| {
            entities
                .iter()
                .position(|e| (e.param_start..e.param_start + e.param_count()).contains(&param))
                .expect("every parameter belongs to an entity")
        };
        for c in all_variants() {
            let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); c.equation_count(&entities)];
            c.jacobian(&params, &entities, &mut rows);
            let mut touched: Vec<usize> = rows.iter().flatten().map(|&(p, _)| owner(p)).collect();
            touched.sort_unstable();
            touched.dedup();

            let references = c.references();
            let mut named: Vec<usize> = references.iter().map(|&(entity, _)| entity).collect();
            named.sort_unstable();
            named.dedup();
            assert_eq!(named, touched, "{c:?}");
            for (entity, expected) in references {
                assert!(
                    expected.contains(&entities[entity].kind),
                    "{c:?} rejects entity {entity}, a {:?}",
                    entities[entity].kind
                );
            }
        }
    }

    /// A dimension that holds measures its own value: for every variant
    /// with a value, setting the value to the measurement makes the
    /// residual vanish.
    #[test]
    fn a_dimension_set_to_its_measurement_holds() {
        let (params, entities) = fixture();
        let mut dimensions = 0;
        for mut c in all_variants() {
            let Some(measured) = c.measure(&params, &entities) else {
                assert_eq!(c.value(), None, "{c:?} has a value but no measurement");
                assert!(!c.set_value(1.0), "{c:?}");
                continue;
            };
            assert!(c.value().is_some(), "{c:?} measures but has no value");
            assert!(c.set_value(measured));
            assert_eq!(c.value(), Some(measured));
            // (A copy's value is only its angle: see
            // `a_copy_drawn_where_it_is_to_be_holds`.)
            if matches!(c, SpaceConstraint::Copy { .. }) {
                continue;
            }
            let mut f = vec![0.0_f64; c.equation_count(&entities)];
            c.residuals(&params, &entities, &mut f);
            assert!(
                f.iter().all(|r| r.abs() < 1e-12),
                "{c:?} measured {measured} but leaves {f:?}"
            );
            dimensions += 1;
        }
        assert!(dimensions >= 10, "only {dimensions} dimensional variants");
    }

    /// The PointOnLine rows select their cross-product pair from the line
    /// direction's dominant axis. The Jacobian must stay exact on every
    /// world-axis-aligned support line (the fixed y/z row pair used to
    /// degenerate on X/Y-aligned lines).
    #[test]
    fn point_on_line_jacobian_is_exact_for_axis_aligned_lines() {
        for direction in [(10.0, 0.0, 0.0), (0.0, 10.0, 0.0), (0.0, 0.0, 10.0)] {
            let params = vec![
                1.0,
                -2.0,
                3.0, // point
                4.0,
                5.0,
                6.0, // line start
                4.0 + direction.0,
                5.0 + direction.1,
                6.0 + direction.2, // line end
            ];
            let entities = vec![
                SpaceEntity::new(SpaceEntityKind::SpacePoint, 0),
                SpaceEntity::new(SpaceEntityKind::SpaceLine, 3),
            ];
            let c = SpaceConstraint::PointOnLine {
                point: SpacePointRef::Point(0),
                line: 1,
            };
            check_one(&c, &params, &entities);
        }
    }
}

#[cfg(test)]
mod point_on_line_tests {
    use super::*;
    use crate::space3d::sketch::SpaceSketch;

    /// Regression for the axis-aligned degeneracy: the point must reach the
    /// support line on X-, Y- and Z-aligned lines alike. The old fixed
    /// y/z cross-row pair left one coordinate free for X- and Y-aligned
    /// lines.
    #[test]
    fn point_reaches_every_axis_aligned_line() {
        for (start, end) in [
            ((1.0, -2.0, 3.0), (11.0, -2.0, 3.0)),
            ((1.0, -2.0, 3.0), (1.0, 8.0, 3.0)),
            ((1.0, -2.0, 3.0), (1.0, -2.0, 13.0)),
        ] {
            let mut sk = SpaceSketch::new();
            let line = sk.add_line(start.0, start.1, start.2, end.0, end.1, end.2);
            sk.fix_entity(line);
            // Offset in both transverse coordinates (and beyond the end
            // point, exercising the infinite support line).
            let point = sk.add_point(20.0, 6.0, 9.0);
            sk.add_constraint(SpaceConstraint::PointOnLine {
                point: SpacePointRef::Point(point),
                line,
            });

            let diagnosis = sk.diagnose();
            assert_eq!(
                diagnosis.dof, 1,
                "slide along the line remains: {diagnosis:?}"
            );
            assert!(diagnosis.conflicting.is_empty(), "{diagnosis:?}");

            let result = sk.solve();
            assert!(
                result.converged,
                "residual {} for {start:?}->{end:?}",
                result.residual
            );

            let (x, y, z) = sk.point_coords(point).unwrap();
            let p = glam::DVec3::new(x, y, z);
            let a = glam::DVec3::new(start.0, start.1, start.2);
            let b = glam::DVec3::new(end.0, end.1, end.2);
            let dir = (b - a).normalize();
            let transverse = (p - a) - (p - a).dot(dir) * dir;
            assert!(
                transverse.length() < 1.0e-9,
                "point {p:?} is {} off the line {a:?}->{b:?}",
                transverse.length()
            );
        }
    }

    /// A point on a diagonal line keeps both transverse rows independent.
    #[test]
    fn point_reaches_a_diagonal_line() {
        let mut sk = SpaceSketch::new();
        let line = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        sk.fix_entity(line);
        let point = sk.add_point(4.0, -2.0, 1.0);
        sk.add_constraint(SpaceConstraint::PointOnLine {
            point: SpacePointRef::Point(point),
            line,
        });
        let result = sk.solve();
        assert!(result.converged, "residual {}", result.residual);
        let (x, y, z) = sk.point_coords(point).unwrap();
        assert!((x - y).abs() < 1.0e-9, "({x}, {y}, {z})");
        assert!((y - z).abs() < 1.0e-9, "({x}, {y}, {z})");
    }
}
