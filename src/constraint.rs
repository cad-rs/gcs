//! Geometric constraints and their residual equations.
//!
//! Each [`Constraint`] variant encodes one or more scalar equations f(x)=0.
//! The [`Constraint::residuals`] method evaluates those equations given the
//! current parameter vector, and [`Constraint::equation_count`] returns how
//! many equations the constraint contributes.

use crate::portable::Portable;
use glam::DVec2;

use crate::copies::{By, Copied, Group};
use crate::curve;
use crate::entity::{
    Entity, EntityId, EntityKind, PointRef, AXIAL, CENTRED, ELLIPTICAL, PARABOLIC,
};
use crate::limits;
use crate::offset::{Offset, OFFSET};
use crate::solver::SOLVER_NORM_TOL;
use crate::system::Alias;

/// A geometric constraint between sketch entities.
// Each variant's documentation says what its fields are, which a line on
// each field would only say again.
#[allow(missing_docs)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub enum Constraint {
    // ── Point constraints ────────────────────────────────────────────────────
    /// Two points occupy the same location. (2 equations)
    Coincident(PointRef, PointRef),

    /// A point is fixed at a specific (x, y) location. (2 equations)
    Fixed { point: PointRef, x: f64, y: f64 },

    // ── Distance / length ────────────────────────────────────────────────────
    /// Euclidean distance between two points equals `distance`. (1 equation)
    ///
    /// A distance of nothing is a [`Constraint::Coincident`] said in one
    /// equation, and better said as one: the length of the gap has no slope
    /// where it closes (a cone), so one equation takes two freedoms there,
    /// which the diagnosis counts as one, and a solve comes to it slowly,
    /// across the cone's tip a step at a time (C-72: ten of the 42
    /// SketchGraphs sketches that ran out of iterations from starts 0.01 of
    /// their size off solved once their distances of nothing were
    /// coincidences).
    PointDistance {
        p1: PointRef,
        p2: PointRef,
        distance: f64,
    },

    /// Directed distance between two points along the X axis: `x1 − x2`
    /// equals `distance`. (1 equation)
    ///
    /// The residual is the signed difference, not `|Δx| − distance`: the
    /// linear form keeps the residual smooth at `Δx = 0` (an absolute-value
    /// residual has a vanishing/discontinuous Jacobian entry exactly at the
    /// symmetric initial guesses sketches commonly start from), and the
    /// finite-difference Jacobian integrates it exactly. An edge margin is
    /// expressed by the argument order — `DistanceX(edge_point, hole, m)`
    /// places the hole `m` units before `edge_point` along −X.
    DistanceX {
        p1: PointRef,
        p2: PointRef,
        distance: f64,
    },

    /// Directed distance between two points along the Y axis: `y1 − y2`
    /// equals `distance`. (1 equation)
    ///
    /// Signed for the same reason as [`Constraint::DistanceX`].
    DistanceY {
        p1: PointRef,
        p2: PointRef,
        distance: f64,
    },

    /// Length of a Line entity equals `length`. (1 equation)
    LineLength { line: EntityId, length: f64 },

    /// Distance from a line (infinite extension) to a point equals
    /// `distance`: positive when the point is on the line's left, seen from
    /// its start to its end, negative on its right. (1 equation)
    ///
    /// Signed for the same reason as [`Constraint::DistanceX`], and so that
    /// the point stays on the side it is asked for. Two lines a distance
    /// apart are an [`Constraint::Offset`] of one from the other
    /// ([`Constraint::line_distance`]).
    PointLineDistance {
        point: PointRef,
        line: EntityId,
        distance: f64,
    },

    /// The gap between a circle (or arc circle) and a line (infinite
    /// extension) equals `distance`, with the circle on the line's left or on
    /// its right. (1 equation)
    ///
    /// It is how far the nearest point of the circle is from the line. At
    /// zero the two are tangent (as with [`Constraint::Tangent`], which has
    /// the circle on whichever side it is), and a negative gap is an overlap.
    /// With `far`, how far its farthest point is: the centre's distance and
    /// the radius (as a drawing may measure to the far side of a hole).
    CircleLineDistance {
        circle: EntityId,
        line: EntityId,
        left: bool,
        distance: f64,
        #[cfg_attr(
            feature = "serde",
            serde(default, skip_serializing_if = "std::ops::Not::not")
        )]
        far: bool,
    },

    /// Distance of a point from a circle (or arc circle) equals `distance`:
    /// positive outside it, negative inside. (1 equation) With `far`, the
    /// distance to its farthest point: from the centre, and the radius.
    PointCircleDistance {
        point: PointRef,
        circle: EntityId,
        distance: f64,
        #[cfg_attr(
            feature = "serde",
            serde(default, skip_serializing_if = "std::ops::Not::not")
        )]
        far: bool,
    },

    /// The gap between two circles (or arc circles) equals `distance`. (1
    /// equation)
    ///
    /// Outside one another (`external: true`) it is what is between them on
    /// the line through their centres, dist(c1, c2) − r1 − r2; one inside the
    /// other, |r1 − r2| − dist(c1, c2). At zero they are tangent
    /// ([`Constraint::CircleCircleTangent`]), and a negative gap is an
    /// overlap. Concentric circles a distance apart are
    /// [`Constraint::Concentric`] and the inner gap.
    ///
    /// A drawing may measure to the far side of either circle instead
    /// (`far1`, `far2`): the gap is between two points on the line through
    /// the centres, one on each circle, and the far side of a circle is its
    /// point opposite the one the gap above is measured from. Outside one
    /// another, so, dist(c1, c2) − r1 − r2 and twice the radius of each
    /// circle measured to its far side. One inside the other, the distance
    /// from the inner circle's point to the outer's: from the near or the
    /// far side of the inner one to the wall of the outer one nearer it, or
    /// across to the wall opposite; either is positive where the inner one
    /// is inside.
    CircleCircleDistance {
        c1: EntityId,
        c2: EntityId,
        external: bool,
        distance: f64,
        #[cfg_attr(
            feature = "serde",
            serde(default, skip_serializing_if = "std::ops::Not::not")
        )]
        far1: bool,
        #[cfg_attr(
            feature = "serde",
            serde(default, skip_serializing_if = "std::ops::Not::not")
        )]
        far2: bool,
    },

    // ── Line orientation ─────────────────────────────────────────────────────
    /// A Line entity is horizontal (y1 == y2). (1 equation)
    Horizontal(EntityId),

    /// A Line entity is vertical (x1 == x2). (1 equation)
    Vertical(EntityId),

    /// Two points are at the same height (y1 == y2). (1 equation)
    HorizontalPoints(PointRef, PointRef),

    /// Two points are one above the other (x1 == x2). (1 equation)
    VerticalPoints(PointRef, PointRef),

    /// Angle of a line, from its start to its end, from +X (counter-clockwise)
    /// equals `angle_rad`. (1 equation: the length of the line times
    /// `sin(angle_rad − θ)`, as [`Constraint::Angle`])
    LineAngle { line: EntityId, angle_rad: f64 },

    // ── Line–line relations ──────────────────────────────────────────────────
    /// Two Line entities are parallel. (1 equation: the sine of the angle
    /// between them, so either sense of the second line satisfies it)
    Parallel(EntityId, EntityId),

    /// Two Line entities are perpendicular. (1 equation: the cosine of the
    /// angle between them)
    Perpendicular(EntityId, EntityId),

    /// Two Line entities have equal length. (1 equation: the difference of
    /// the lengths)
    EqualLength(EntityId, EntityId),

    /// The length of line `l1` is `ratio` times that of line `l2`. (1
    /// equation: `|l1| − ratio · |l2|`)
    LengthRatio {
        l1: EntityId,
        l2: EntityId,
        ratio: f64,
    },

    /// Two lines lie on one line. (2 equations: the distances of the ends of
    /// the second from the first) They may run the same way or opposite ways.
    Collinear(EntityId, EntityId),

    /// The angle from line `l1` to line `l2` equals the one from `l3` to
    /// `l4`. (1 equation: the sine of their difference, times the geometric
    /// mean of the four lengths) The same line may appear twice: `m` bisects
    /// the angle from `a` to `b` when the one from `a` to `m` equals the one
    /// from `m` to `b`.
    EqualAngle {
        l1: EntityId,
        l2: EntityId,
        l3: EntityId,
        l4: EntityId,
    },

    /// Angle from line `l1` to line `l2` equals `angle_rad`. (1 equation:
    /// `sin(angle_rad − θ)` for the angle `θ` the lines make, which also
    /// holds at `angle_rad + π`)
    ///
    /// The three angular relations are stated on the unit directions of the
    /// lines and multiplied by the geometric mean of the two lengths, so
    /// that their residual is a length like that of every other 2D
    /// equation: roughly how far the end of a line is from where the
    /// relation would put it.
    Angle {
        l1: EntityId,
        l2: EntityId,
        angle_rad: f64,
    },

    /// The angle at `vertex` from the direction to `a` to the direction to
    /// `b`, counter-clockwise, equals `angle_rad`: a three-point angle, with
    /// no lines drawn for it. (1 equation, that of [`Constraint::Angle`] on
    /// the two directions from the vertex, which also holds at
    /// `angle_rad + π`; which of the two the geometry is on is its side, as an
    /// angle between lines has it.)
    PointAngle {
        a: PointRef,
        vertex: PointRef,
        b: PointRef,
        angle_rad: f64,
    },

    // ── Circle / arc constraints ─────────────────────────────────────────────
    /// The angle an arc sweeps, counter-clockwise from its start to its end,
    /// equals `angle_rad`: its central angle. (1 equation, in radians: how
    /// much more it sweeps, taken round to within half a turn.)
    ArcAngle { arc: EntityId, angle_rad: f64 },

    /// Two Circle or Arc entities have equal radius. (1 equation)
    EqualRadius(EntityId, EntityId),

    /// A point lies on a circle (or arc circle). (1 equation)
    PointOnCircle { point: PointRef, circle: EntityId },

    /// A point lies on a line (infinite extension). (1 equation)
    PointOnLine { point: PointRef, line: EntityId },

    /// A circle is tangent to a line. (1 equation)
    ///
    /// The distance from the centre to the line, `|(C − P) × d| / |d|`, is
    /// the radius: the circle is on whichever side of the line it is drawn,
    /// and a solve keeps it there (the side is a branch witness: a solve
    /// that ends on the other side says
    /// [`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)). When another
    /// active constraint puts an end of the line on the circle —
    /// `PointOnCircle`, or a coincidence with an end of the arc — the solve
    /// and the diagnosis take the tangency at that point instead, as the
    /// line running along the circle's tangent there: the same solution,
    /// but a simple root rather than a double one, so it is found exactly
    /// and in a few steps, and the sketch reads as determined when it is
    /// (see `tests/tangency.rs`).
    Tangent { circle: EntityId, line: EntityId },

    /// Two circles are externally or internally tangent. (1 equation)
    ///
    /// External tangency: dist(c1, c2) = r1 + r2.
    /// Internal tangency: dist(c1, c2) = |r1 - r2|.
    /// The solver finds whichever solution is closest to the initial guess.
    /// Use `external: true` for external tangency, `false` for internal.
    CircleCircleTangent {
        c1: EntityId,
        c2: EntityId,
        external: bool,
    },

    /// Circle radius equals a fixed value. (1 equation)
    Radius { circle: EntityId, radius: f64 },

    /// Two arcs (or arc and circle) are tangent. (1 equation)
    ///
    /// Uses the same residual as `CircleCircleTangent` — arcs share the same
    /// center/radius parameter layout as circles.
    ArcArcTangent {
        a1: EntityId,
        a2: EntityId,
        external: bool,
    },

    /// Two points are symmetric about a line. (2 equations)
    ///
    /// The midpoint of p1–p2 lies on the line, and the segment p1–p2 is
    /// perpendicular to the line direction.
    Symmetric {
        p1: PointRef,
        p2: PointRef,
        line: EntityId,
    },

    /// Two points are symmetric about a third point: `p1 + p2 = 2·about`.
    /// (2 equations)
    ///
    /// The point-centered counterpart of [`Constraint::Symmetric`] — e.g.
    /// keeping a bore centered between two skeleton endpoints.
    SymmetricPoint {
        p1: PointRef,
        p2: PointRef,
        about: PointRef,
    },

    // ── Circle / arc relations ────────────────────────────────────────────────
    /// Two circles, ellipses or arcs of either share the same center.
    /// (2 equations)
    Concentric(EntityId, EntityId),

    /// A point is the midpoint of a Line segment, or of an Arc: halfway along
    /// it, on it. (2 equations)
    Midpoint { point: PointRef, line: EntityId },

    /// Circle/Arc diameter equals a fixed value. (1 equation)
    Diameter { circle: EntityId, diameter: f64 },

    // ── Ellipses, hyperbolas, parabolas ───────────────────────────────────────
    /// The major radius of an ellipse or a hyperbola, from its centre to its
    /// major end, equals a fixed value. (1 equation)
    MajorRadius { ellipse: EntityId, radius: f64 },

    /// The minor radius of an ellipse or a hyperbola equals a fixed value.
    /// (1 equation) Of an ellipse it may be the larger of the two.
    MinorRadius { ellipse: EntityId, radius: f64 },

    /// Two ellipses or hyperbolas (or one of each) have equal major radii.
    /// (1 equation)
    EqualMajorRadius(EntityId, EntityId),

    /// Two ellipses or hyperbolas have equal minor radii. (1 equation)
    EqualMinorRadius(EntityId, EntityId),

    /// Two parabolas have equal focal lengths, from the vertex to the focus.
    /// (1 equation) That of one is the distance between its
    /// [`PointRef::Vertex`] and its [`PointRef::Focus`].
    EqualFocalLength(EntityId, EntityId),

    /// A point is the weighted mean of others: `Σ wᵢ pᵢ / Σ wᵢ`, the centre
    /// of gravity of weights `wᵢ` at the points `pᵢ`. (2 equations) No
    /// weights is the same weight at each point, the centroid; of two points
    /// that is their midpoint.
    Centroid {
        point: PointRef,
        of: Vec<PointRef>,
        /// One for each point of `of`, or none. They are not to add up to
        /// nothing; one below nought pulls the mean away from its point.
        #[cfg_attr(feature = "serde", serde(default))]
        weights: Vec<f64>,
    },

    // ── Variables ─────────────────────────────────────────────────────────────
    /// A variable has this value: its dimension. (1 equation) Given an
    /// expression instead ([`crate::Sketch::set_constraint_expression`]) it
    /// makes the variable follow others.
    VariableValue { variable: EntityId, value: f64 },

    // ── Copies and groups ─────────────────────────────────────────────────────
    /// The entity `is` is the image of the entity `of`, which is of the same
    /// kind, under a mirror, a move or a turn (see [`crate::copies`]). (As many
    /// equations as they have parameters) [`crate::Sketch::add_copy`] draws
    /// the image and adds this. Either of the two can be what is dimensioned;
    /// the other follows.
    ///
    /// The angle of a turn is its value: it can be driven
    /// ([`crate::Sketch::set_constraint_value`]) and be an expression
    /// ([`crate::Sketch::set_constraint_expression`]), which is how a pattern
    /// round a centre is spaced.
    Copy {
        of: EntityId,
        is: EntityId,
        by: Box<By>,
    },

    /// The entities of a group only move as a whole: they slide and turn, and
    /// keep the shape they were given. (Three equations less than they have
    /// parameters, or two less when nothing in the shape tells a turn of it,
    /// as in circles about one centre.) `shape` is the parameters of each in
    /// turn, wherever the shape was drawn;
    /// [`crate::Sketch::add_rigid`] takes it from the sketch.
    Rigid {
        group: Vec<EntityId>,
        shape: Vec<f64>,
    },

    /// A line is at a distance from another, or a circle or an arc from
    /// another of those, all along it: parallel and the distance to the side,
    /// or about the same centre and that much smaller. Of any other curve, how
    /// far its offset ([`crate::Sketch::add_offset_curve`]) is from it, or
    /// from another offset of the same. (2 equations for a line, 3 for a
    /// circle, 1 for the rest, and one for each end that is `opposite`)
    ///
    /// The distance is signed, like that of a
    /// [`Constraint::PointLineDistance`]: positive to the left of the
    /// original, seen the way it runs, and a circle, an ellipse and an arc
    /// run counter-clockwise, so that a positive one is inside.
    ///
    /// `opposite` says of the start and of the end whether it is straight
    /// across from that of the original (of a whole ellipse both are at its
    /// major end); neither, if it is not given. An end that is not is free to
    /// be where the offset meets its neighbour.
    /// [`crate::Sketch::add_offset`] knows which is which along an outline.
    ///
    /// Of two lines with neither end across, it is the distance between two
    /// lines, a dimension like any other ([`Constraint::line_distance`]): `is`
    /// parallel to `of` and that far to its left, its ends free to slide.
    /// Flipped to the other side by its sign, as a
    /// [`Constraint::PointLineDistance`] is. Two equations, so not a limit:
    /// a gap kept in a range is a [`Constraint::Parallel`] and a
    /// [`Constraint::PointLineDistance`] with limits.
    ///
    /// Further in than a piece of an outline is long, there is nothing left of
    /// its offset: the equations go on to hold with a line that runs
    /// backwards and an arc of a negative radius, and the solve says
    /// [`crate::SolveStatus::BranchFlip`].
    Offset {
        of: EntityId,
        is: EntityId,
        distance: f64,
        #[cfg_attr(feature = "serde", serde(default))]
        opposite: [bool; 2],
    },

    // ── Curves at a point ─────────────────────────────────────────────────────
    /// Two curves run the same way at a point of each: their tangents there
    /// are parallel. (1 equation: the sine of the angle between them)
    ///
    /// `a` and `b` are points *on curves* — an end of a line, an end of an
    /// arc, an axis end of an ellipse, a contact ([`PointRef::OnCurve`]) —
    /// and the curve is the one the point belongs to. The relation is between
    /// the directions alone: that the two points are one, which is what makes
    /// the curves tangent, is a [`Constraint::Coincident`] of its own. So a
    /// line leaving an arc smoothly is
    ///
    /// ```text
    /// Coincident(LineStart(line), ArcEnd(arc))
    /// TangentAt { a: LineStart(line), b: ArcEnd(arc) }
    /// ```
    ///
    /// and the same line tangent to the arc somewhere along it has a
    /// contact `c` on the arc, with `PointOnLine { point: OnCurve(c), line }`
    /// and `TangentAt { a: OnCurve(c), b: LineStart(line) }` (a line runs
    /// the same way all along, so either end will do).
    ///
    /// Stated at a shared point the tangency is a simple root, which a
    /// solve finds exactly and in a few steps; the distance between a
    /// centre and a line, or between two centres, is a double root when the
    /// contact point is also held by something else.
    ///
    /// Either sense of the second curve satisfies it; a solve keeps the
    /// sense the curves are drawn with, and says
    /// [`crate::SolveStatus::BranchFlip`] when it cannot. Between two
    /// circles the sense is what tells outside from inside: counter-clockwise
    /// both, they run opposite ways where they touch from outside.
    ///
    /// The three relations at a point, like those between lines, are
    /// multiplied by the geometric mean of the two tangents' lengths (a
    /// line's length, a circle's radius, something between an ellipse's two),
    /// so that the residual is a length.
    TangentAt { a: PointRef, b: PointRef },

    /// Two curves cross at right angles at a point of each: the cosine of
    /// the angle between their tangents is zero. (1 equation) The points
    /// are as for [`Constraint::TangentAt`]; `b` a line's end makes the line
    /// normal to the curve of `a`.
    NormalAt { a: PointRef, b: PointRef },

    /// Two curves that are tangent at a point of each are as strongly curved
    /// there, and to the same side. (1 equation: the difference of the
    /// curvatures, times the square of a length)
    ///
    /// The points are as for [`Constraint::TangentAt`], which goes with it:
    /// what it says of curves that are not tangent is no more than a way to
    /// get there. With the points in one place ([`Constraint::Coincident`])
    /// as well, the joint is smooth to the second order (G2): two splines, or
    /// a spline and an arc or a line, with no jump in curvature. A line has
    /// none, so the other curve runs out flat.
    EqualCurvatureAt { a: PointRef, b: PointRef },

    /// Two curves that are tangent and as curved at a point of each have
    /// curvatures that change as fast along them there. (1 equation: the
    /// difference of the changes of curvature per length along, `dκ/ds`,
    /// times the cube of a length)
    ///
    /// With [`Constraint::Coincident`], [`Constraint::TangentAt`] and
    /// [`Constraint::EqualCurvatureAt`] at the same points, the joint is
    /// smooth to the third order (G3): the curvature goes on without a kink
    /// as well as without a jump. How fast it changes does not depend on which
    /// way a curve runs, so a joint of two ends is as one of an end and a
    /// start. The curvature of a line, a circle or an arc does not change: a
    /// curve joined to one at G3 has its curvature standing still there. At a
    /// point of an offset it is worked out from the curve that is offset
    /// (`κ'/(1 − dκ)³` of that, `d` to its left), as long as the offset has not
    /// turned back there.
    EqualCurvatureRateAt { a: PointRef, b: PointRef },

    /// How far it is along a curve from one point of it to another equals
    /// `length`. (1 equation)
    ///
    /// `from` and `to` are points on one curve, as for
    /// [`Constraint::TangentAt`]: the length of an arc is from its `ArcStart`
    /// to its `ArcEnd`, that of a piece of it from an end to a contact, or
    /// between two contacts. It is measured the way the curve's parameter
    /// grows — from start to end of a line, counter-clockwise round a circle,
    /// an ellipse and an arc of either — so a line's is negative when `to`
    /// comes first. Round a circle or an ellipse it is less than once round:
    /// what is measured is the piece that is drawn, and a length of more than
    /// there is cannot be met. A length of zero puts the two in one place,
    /// whichever way round is shorter.
    CurveLength {
        from: PointRef,
        to: PointRef,
        length: f64,
    },

    /// A contact stays between the ends of its curve, the ends included. (No
    /// equation while it does; past an end, the length of curve between the
    /// two is none)
    ///
    /// A **limit**, like a dimension given a range
    /// ([`crate::Sketch::set_constraint_limits`]): it takes no freedom away
    /// and the diagnosis does not count it, and a solve that would leave the
    /// contact past an end goes on to bring it back. It says nothing on a
    /// whole circle or ellipse, which have no ends.
    BetweenEnds(EntityId),

    /// The angle from the tangent at `a` to the tangent at `b` equals
    /// `angle_rad`. (1 equation: `sin(angle_rad − θ)` for the angle `θ` they
    /// make, as [`Constraint::Angle`]) The points are as for
    /// [`Constraint::TangentAt`], and the tangent of a circle, an ellipse or
    /// an arc runs counter-clockwise.
    AngleAt {
        a: PointRef,
        b: PointRef,
        angle_rad: f64,
    },

    /// The derivative of a curve at a point of it, with respect to the
    /// curve's parameter, is `times` the way from `from` to `to`: a handle
    /// that says which way the curve leaves the point and how fast. (2
    /// equations: the difference, along x and along y)
    ///
    /// `at` is a point on a curve, as for [`Constraint::TangentAt`]; `from`
    /// and `to` are points, usually the point itself and a free one, the
    /// handle. A handle moved turns the curve there and makes it run on
    /// further or less far before it bends away; a handle held holds both,
    /// and a handle given a length or an angle gives them to the curve.
    /// `times` is its value: how fast the curve goes for a handle a unit
    /// long. A spline's parameter runs from 0 to 1, so there a derivative as
    /// long as its chords together is as fast as the curve goes on average
    /// ([`crate::Spline::through`]); [`crate::Sketch::add_spline_handles`]
    /// makes a spline with a handle at each point it passes through.
    DerivativeAt {
        at: PointRef,
        from: PointRef,
        to: PointRef,
        times: f64,
    },
}

impl Constraint {
    // ── Convenience constructors ─────────────────────────────────────────────

    /// [`Constraint::Fixed`]: `point` held at `(x, y)`.
    pub fn fix_point(point: impl Into<PointRef>, x: f64, y: f64) -> Self {
        Constraint::Fixed {
            point: point.into(),
            x,
            y,
        }
    }

    /// [`Constraint::PointDistance`]: `p1` and `p2` `distance` apart.
    pub fn point_distance(p1: impl Into<PointRef>, p2: impl Into<PointRef>, distance: f64) -> Self {
        Constraint::PointDistance {
            p1: p1.into(),
            p2: p2.into(),
            distance,
        }
    }

    /// [`Constraint::DistanceX`]: `p1` `distance` to the right of `p2`.
    pub fn distance_x(p1: impl Into<PointRef>, p2: impl Into<PointRef>, distance: f64) -> Self {
        Constraint::DistanceX {
            p1: p1.into(),
            p2: p2.into(),
            distance,
        }
    }

    /// [`Constraint::DistanceY`]: `p1` `distance` above `p2`.
    pub fn distance_y(p1: impl Into<PointRef>, p2: impl Into<PointRef>, distance: f64) -> Self {
        Constraint::DistanceY {
            p1: p1.into(),
            p2: p2.into(),
            distance,
        }
    }

    /// [`Constraint::Coincident`]: `p1` and `p2` in one place.
    pub fn coincident(p1: impl Into<PointRef>, p2: impl Into<PointRef>) -> Self {
        Constraint::Coincident(p1.into(), p2.into())
    }

    /// The distance between two lines: `is` parallel to `of` and `distance`
    /// to its left, seen from its start to its end (negative: to its right),
    /// the ends of both free. An [`Constraint::Offset`] of `of` with neither
    /// end across.
    pub fn line_distance(of: EntityId, is: EntityId, distance: f64) -> Self {
        Constraint::Offset {
            of,
            is,
            distance,
            opposite: [false, false],
        }
    }

    // ── Equation count ───────────────────────────────────────────────────────

    /// Number of scalar equations this constraint contributes. One for a
    /// limit ([`Constraint::BetweenEnds`]), which is one while it is passed.
    pub fn equation_count(&self, entities: &[Entity]) -> usize {
        match self {
            Constraint::Copy { of, is, by } => Copied::new(*of, *is, by, entities).equation_count(),
            Constraint::Rigid { group, shape } => {
                Group::new(group, shape, entities).equation_count()
            }
            Constraint::Offset {
                of, is, opposite, ..
            } => Offset::new(*of, *is, *opposite, entities).equation_count(),
            Constraint::Coincident(..)
            | Constraint::Fixed { .. }
            | Constraint::Symmetric { .. }
            | Constraint::SymmetricPoint { .. }
            | Constraint::Concentric(..)
            | Constraint::Collinear(..)
            | Constraint::Midpoint { .. }
            | Constraint::Centroid { .. }
            | Constraint::DerivativeAt { .. } => 2,
            _ => 1,
        }
    }

    // ── Residual evaluation ──────────────────────────────────────────────────

    /// Evaluate the constraint residuals f(x) into `out`.
    ///
    /// `out` must have length == `equation_count(entities)`.
    pub fn residuals(&self, params: &[f64], entities: &[Entity], out: &mut [f64]) {
        let at = |p: &PointRef| DVec2::from(p.point_coords(params, entities));
        // Two parameters of an entity from `k` on: an end of a line, a centre.
        let pair = |id: &EntityId, k: usize| pair(params, &entities[*id], k);
        let radius = |id: &EntityId| params[entities[*id].param(2)];
        let minor = |id: &EntityId| params[entities[*id].param(4)];
        let direction = |line: &EntityId| line_direction(params, &entities[*line]);
        match self {
            // ── Points ───────────────────────────────────────────────────────
            Constraint::Coincident(p1, p2) => (at(p1) - at(p2)).write_to_slice(out),
            Constraint::Fixed { point, x, y } => {
                (at(point) - DVec2::new(*x, *y)).write_to_slice(out);
            }
            Constraint::PointDistance { p1, p2, distance } => {
                out[0] = (at(p1) - at(p2)).length() - distance;
            }
            Constraint::DistanceX { p1, p2, distance } => out[0] = at(p1).x - at(p2).x - distance,
            Constraint::DistanceY { p1, p2, distance } => out[0] = at(p1).y - at(p2).y - distance,
            Constraint::HorizontalPoints(p1, p2) => out[0] = at(p1).y - at(p2).y,
            Constraint::VerticalPoints(p1, p2) => out[0] = at(p1).x - at(p2).x,
            Constraint::Midpoint { point, line } => {
                let e = &entities[*line];
                let middle = match curve::arc_middle(e, params) {
                    Some((middle, _)) => middle,
                    None => (pair(line, 0) + pair(line, 2)) * 0.5,
                };
                (at(point) - middle).write_to_slice(out);
            }
            Constraint::SymmetricPoint { p1, p2, about } => {
                (at(p1) + at(p2) - at(about) * 2.0).write_to_slice(out);
            }
            Constraint::Centroid { point, of, weights } => {
                let mean =
                    centroid_weights(of, weights).fold(DVec2::ZERO, |sum, (p, w)| sum + at(p) * w);
                (at(point) - mean).write_to_slice(out);
            }
            Constraint::DerivativeAt {
                at: point,
                from,
                to,
                times,
            } => {
                let d1 = curve::jet_at(*point, params, entities).d1;
                (d1 - (at(to) - at(from)) * *times).write_to_slice(out);
            }
            Constraint::Symmetric { p1, p2, line } => {
                let (start, p1, p2) = (pair(line, 0), at(p1), at(p2));
                let d = pair(line, 2) - start;
                // The midpoint lies on the line, and the segment p1–p2 is
                // perpendicular to it.
                let (distance, ..) = line_distance((p1 + p2) * 0.5 - start, d);
                out[0] = distance;
                out[1] = (p2 - p1).dot(d) / d.length().max(SOLVER_NORM_TOL);
            }

            // ── Lines ────────────────────────────────────────────────────────
            Constraint::LineLength { line, length } => {
                out[0] = (pair(line, 2) - pair(line, 0)).length() - length;
            }
            Constraint::Horizontal(line) => out[0] = pair(line, 0).y - pair(line, 2).y,
            Constraint::Vertical(line) => out[0] = pair(line, 0).x - pair(line, 2).x,
            Constraint::LineAngle { line, angle_rad } => {
                let d = pair(line, 2) - pair(line, 0);
                out[0] = -DVec2::from_angle(*angle_rad).perp_dot(d);
            }
            // An ellipse and a hyperbola are stored from the centre to the
            // major end, and a parabola from its vertex to its focus, as a
            // line is from its start to its end.
            Constraint::EqualLength(l1, l2)
            | Constraint::EqualMajorRadius(l1, l2)
            | Constraint::EqualFocalLength(l1, l2)
            | Constraint::LengthRatio { l1, l2, .. } => {
                let ratio = self.value().unwrap_or(1.0);
                out[0] = direction(l1).length - ratio * direction(l2).length;
            }
            Constraint::Collinear(l1, l2) => {
                let start = pair(l1, 0);
                let d = pair(l1, 2) - start;
                out[0] = line_distance(pair(l2, 0) - start, d).0;
                out[1] = line_distance(pair(l2, 2) - start, d).0;
            }
            Constraint::EqualAngle { l1, l2, l3, l4 } => {
                let lines = [l1, l2, l3, l4].map(direction);
                out[0] = equal_angle(&lines).0;
            }
            // Stated on the unit directions and measured in the lines' own
            // length (see `angular_length`), so that each is a length
            // whatever the size of the lines.
            Constraint::Parallel(l1, l2)
            | Constraint::Perpendicular(l1, l2)
            | Constraint::Angle { l1, l2, .. } => {
                let (a, b) = (direction(l1), direction(l2));
                out[0] = angular_length(&a, &b) * bilinear(&a, &b, self.angular_form());
            }
            // The same on the directions from the vertex.
            Constraint::PointAngle { a, vertex, b, .. } => {
                let v = at(vertex);
                let (a, b) = (direction_of(at(a) - v), direction_of(at(b) - v));
                out[0] = angular_length(&a, &b) * bilinear(&a, &b, self.angular_form());
            }
            Constraint::ArcAngle { arc, angle_rad } => {
                let e = &entities[*arc];
                let sweep = params[e.param(4)] - params[e.param(3)];
                out[0] = within_half_a_turn(sweep - angle_rad);
            }
            Constraint::PointOnLine { point, line } => {
                let start = pair(line, 0);
                out[0] = line_distance(at(point) - start, pair(line, 2) - start).0;
            }

            // ── Circles ──────────────────────────────────────────────────────
            Constraint::Diameter { circle, diameter } => out[0] = radius(circle) - diameter / 2.0,
            Constraint::EqualRadius(c1, c2) => out[0] = radius(c1) - radius(c2),
            Constraint::Concentric(c1, c2) => (pair(c1, 0) - pair(c2, 0)).write_to_slice(out),
            Constraint::EqualMinorRadius(e1, e2) => out[0] = minor(e1) - minor(e2),
            Constraint::PointOnCircle { point, circle } => {
                out[0] = (at(point) - pair(circle, 0)).length() - radius(circle);
            }
            // The centre is the radius away from the line, on whichever side
            // it is.
            Constraint::Tangent { circle, line } => {
                let start = pair(line, 0);
                let (left, ..) = line_distance(pair(circle, 0) - start, pair(line, 2) - start);
                out[0] = left.abs() - radius(circle);
            }
            Constraint::CircleCircleDistance {
                far1,
                far2,
                distance,
                ..
            } if *far1 || *far2 => {
                out[0] = self.measure(params, entities).unwrap_or(0.0) - distance;
            }
            Constraint::CircleCircleTangent { c1, c2, external }
            | Constraint::CircleCircleDistance {
                c1, c2, external, ..
            }
            | Constraint::ArcArcTangent {
                a1: c1,
                a2: c2,
                external,
            } => {
                let gap = self.value().unwrap_or(0.0);
                let distance = (pair(c2, 0) - pair(c1, 0)).length();
                out[0] = if *external {
                    distance - (radius(c1) + radius(c2)) - gap
                } else {
                    distance - (radius(c1) - radius(c2)).abs() + gap
                };
            }

            // ── Curves at a point ─────────────────────────────────────────────
            Constraint::TangentAt { a, b }
            | Constraint::NormalAt { a, b }
            | Constraint::AngleAt { a, b, .. } => {
                let (s, k) = self.angular_form();
                let a = curve::jet_at(*a, params, entities).d1;
                let b = curve::jet_at(*b, params, entities).d1;
                out[0] = curve::angular(a, b, s, k).0;
            }
            Constraint::EqualCurvatureAt { a, b } => {
                out[0] = curve::bend(*a, *b, params, entities).0;
            }
            Constraint::EqualCurvatureRateAt { a, b } => {
                out[0] = curve::change_between(*a, *b, params, entities).0;
            }
            Constraint::BetweenEnds(_) => out[0] = limits::residual(self, None, params, entities),
            Constraint::CurveLength { from, to, length } => {
                let together = *length == 0.0;
                out[0] = curve::length(*from, *to, together, params, entities) - length;
            }

            Constraint::Copy { of, is, by } => {
                Copied::new(*of, *is, by, entities).residuals(params, out);
            }
            Constraint::Rigid { group, shape } => {
                Group::new(group, shape, entities).residuals(params, out);
            }
            Constraint::Offset {
                of,
                is,
                distance,
                opposite,
            } => Offset::new(*of, *is, *opposite, entities).residuals(*distance, params, out),

            // ── What is measured less what it is to be ────────────────────────
            // (So are distances and lengths above. Those are the commonest,
            // and going through `measure` costs a warm re-solve 2 to 5%.)
            Constraint::PointLineDistance { .. }
            | Constraint::Radius { .. }
            | Constraint::MajorRadius { .. }
            | Constraint::MinorRadius { .. }
            | Constraint::VariableValue { .. }
            | Constraint::PointCircleDistance { .. }
            | Constraint::CircleLineDistance { .. } => {
                let measured = self.measure(params, entities);
                out[0] = measured.unwrap_or(0.0) - self.value().unwrap_or(0.0);
            }
        }
    }

    // ── Analytic Jacobian ────────────────────────────────────────────────────

    /// Analytic Jacobian of this constraint's equations — the companion of
    /// [`Constraint::residuals`], kept in lockstep with it by the generic
    /// `analytic_jacobian_matches_finite_difference` test (a variant added
    /// without derivatives fails CI).
    ///
    /// `out` must have length == `equation_count(entities)`; `out[r]` receives the
    /// `(absolute parameter index, ∂rᵣ/∂param)` pairs for equation row `r`.
    /// Rows are sparse — a constraint touches 1–8 parameters. Parameter
    /// indices held by the solver's fixed mask are filtered by the caller.
    pub fn jacobian(&self, params: &[f64], entities: &[Entity], out: &mut [Vec<(usize, f64)>]) {
        let at = |p: &PointRef| DVec2::from(p.point_coords(params, entities));
        let moves = |p: &PointRef| point_moves(p, params, entities);
        let pair = |id: &EntityId, k: usize| pair(params, &entities[*id], k);
        let index = |id: &EntityId, k: usize| entities[*id].param(k);
        let direction = |line: &EntityId| line_direction(params, &entities[*line]);
        match self {
            // ── Points ───────────────────────────────────────────────────────
            Constraint::Coincident(p1, p2) => {
                per_axis(out, &[(moves(p1), 1.0), (moves(p2), -1.0)]);
            }
            Constraint::Fixed { point, .. } => per_axis(out, &[(moves(point), 1.0)]),
            Constraint::PointDistance { p1, p2, .. } => {
                let d = at(p1) - at(p2);
                // Guarded: at a coincident pair the residual's |·| kink makes
                // the derivative undefined; a zero gradient beats NaN
                // poisoning the whole system.
                let u = d / d.length().max(SOLVER_NORM_TOL);
                push_point(&mut out[0], u, &moves(p1));
                push_point(&mut out[0], -u, &moves(p2));
            }
            Constraint::DistanceX { p1, p2, .. } | Constraint::VerticalPoints(p1, p2) => {
                push_point(&mut out[0], DVec2::X, &moves(p1));
                push_point(&mut out[0], -DVec2::X, &moves(p2));
            }
            Constraint::DistanceY { p1, p2, .. } | Constraint::HorizontalPoints(p1, p2) => {
                push_point(&mut out[0], DVec2::Y, &moves(p1));
                push_point(&mut out[0], -DVec2::Y, &moves(p2));
            }
            Constraint::Midpoint { point, line } => {
                if let Some((_, middle)) = curve::arc_middle(&entities[*line], params) {
                    per_axis(out, &[(moves(point), 1.0), (middle, -1.0)]);
                } else {
                    per_axis(out, &[(moves(point), 1.0)]);
                    for (axis, row) in out.iter_mut().enumerate() {
                        row.extend([(index(line, axis), -0.5), (index(line, 2 + axis), -0.5)]);
                    }
                }
            }
            Constraint::SymmetricPoint { p1, p2, about } => per_axis(
                out,
                &[(moves(p1), 1.0), (moves(p2), 1.0), (moves(about), -2.0)],
            ),
            Constraint::Centroid { point, of, weights } => {
                let mut points = vec![(moves(point), 1.0)];
                points.extend(centroid_weights(of, weights).map(|(p, w)| (moves(p), -w)));
                per_axis(out, &points);
            }
            Constraint::DerivativeAt {
                at: point,
                from,
                to,
                times,
            } => per_axis(
                out,
                &[
                    (tangent_moves(point, params, entities), 1.0),
                    (moves(from), *times),
                    (moves(to), -*times),
                ],
            ),
            Constraint::Symmetric { p1, p2, line } => {
                let (moves1, moves2) = (moves(p1), moves(p2));
                let (start, p1, p2) = (pair(line, 0), at(p1), at(p2));
                let d = pair(line, 2) - start;
                let l = d.length().max(SOLVER_NORM_TOL);
                // The midpoint on the line: each point moves it by half.
                let mid = (p1 + p2) * 0.5;
                let (_, by_mid, by_start, by_end) = line_distance(mid - start, d);
                push_point(&mut out[0], by_mid * 0.5, &moves1);
                push_point(&mut out[0], by_mid * 0.5, &moves2);
                push(&mut out[0], index(line, 0), by_start);
                push(&mut out[0], index(line, 2), by_end);
                // The segment p1–p2 perpendicular to it: r = s·d / |d|.
                let s = p2 - p1;
                let by_d = s / l - d * (s.dot(d) / l) / (l * l);
                push_point(&mut out[1], -d / l, &moves1);
                push_point(&mut out[1], d / l, &moves2);
                push(&mut out[1], index(line, 0), -by_d);
                push(&mut out[1], index(line, 2), by_d);
            }

            // ── Lines ────────────────────────────────────────────────────────
            // Each end moves the length along the line. A line of zero
            // length has no direction and so no gradient.
            Constraint::LineLength { line: of, .. }
            | Constraint::MajorRadius { ellipse: of, .. } => {
                let u = direction(of).unit;
                push(&mut out[0], index(of, 0), -u);
                push(&mut out[0], index(of, 2), u);
            }
            Constraint::Horizontal(line) => {
                out[0].extend([(index(line, 1), 1.0), (index(line, 3), -1.0)]);
            }
            Constraint::Vertical(line) => {
                out[0].extend([(index(line, 0), 1.0), (index(line, 2), -1.0)]);
            }
            Constraint::LineAngle { line, angle_rad } => {
                let across = DVec2::from_angle(*angle_rad).perp();
                push(&mut out[0], index(line, 0), across);
                push(&mut out[0], index(line, 2), -across);
            }
            Constraint::EqualLength(l1, l2)
            | Constraint::EqualMajorRadius(l1, l2)
            | Constraint::EqualFocalLength(l1, l2)
            | Constraint::LengthRatio { l1, l2, .. } => {
                let ratio = self.value().unwrap_or(1.0);
                let (a, b) = (direction(l1).unit, direction(l2).unit * ratio);
                push(&mut out[0], index(l1, 0), -a);
                push(&mut out[0], index(l1, 2), a);
                push(&mut out[0], index(l2, 0), b);
                push(&mut out[0], index(l2, 2), -b);
            }
            Constraint::Collinear(l1, l2) => {
                let start = pair(l1, 0);
                let d = pair(l1, 2) - start;
                for (row, k) in out.iter_mut().zip([0, 2]) {
                    let (_, by_point, by_start, by_end) = line_distance(pair(l2, k) - start, d);
                    push(row, index(l2, k), by_point);
                    push(row, index(l1, 0), by_start);
                    push(row, index(l1, 2), by_end);
                }
            }
            Constraint::EqualAngle { l1, l2, l3, l4 } => {
                let ids = [l1, l2, l3, l4];
                let lines = ids.map(direction);
                let (residual, by) = equal_angle(&lines);
                for ((id, u), by) in ids.into_iter().zip(&lines).zip(by) {
                    // A fourth of the length is the line's.
                    push_direction(&mut out[0], index(id, 0), u, by, 0.75 * residual, 1.0);
                }
            }
            // The residual is `m·c`, with `c = s·(a·b) − k·(a×b)` bilinear in
            // the unit directions and `m` their `angular_length`.
            Constraint::Parallel(l1, l2)
            | Constraint::Perpendicular(l1, l2)
            | Constraint::Angle { l1, l2, .. } => {
                let (a, b) = (direction(l1), direction(l2));
                let (s, k) = self.angular_form();
                let c = bilinear(&a, &b, (s, k));
                let m = angular_length(&a, &b);
                // ∂(a×b)/∂a = −b⊥, ∂(a×b)/∂b = a⊥.
                let by_a = b.unit * s + b.unit.perp() * k;
                let by_b = a.unit * s - a.unit.perp() * k;
                push_direction(&mut out[0], index(l1, 0), &a, by_a, 0.5 * c, m);
                push_direction(&mut out[0], index(l2, 0), &b, by_b, 0.5 * c, m);
            }
            // The same, the ends of the directions the two points and their
            // start the vertex, which takes the opposite of both.
            Constraint::PointAngle { a, vertex, b, .. } => {
                let v = at(vertex);
                let (da, db) = (direction_of(at(a) - v), direction_of(at(b) - v));
                let (s, k) = self.angular_form();
                let c = bilinear(&da, &db, (s, k));
                let m = angular_length(&da, &db);
                let by_a = db.unit * s + db.unit.perp() * k;
                let by_b = da.unit * s - da.unit.perp() * k;
                let end_a = (by_a - da.unit * (0.5 * c)) * m * da.inverse;
                let end_b = (by_b - db.unit * (0.5 * c)) * m * db.inverse;
                push_point(&mut out[0], end_a, &moves(a));
                push_point(&mut out[0], end_b, &moves(b));
                push_point(&mut out[0], -(end_a + end_b), &moves(vertex));
            }
            Constraint::ArcAngle { arc, .. } => {
                out[0].extend([(index(arc, 4), 1.0), (index(arc, 3), -1.0)]);
            }
            Constraint::PointOnLine { point, line }
            | Constraint::PointLineDistance { point, line, .. } => {
                let start = pair(line, 0);
                let (_, by_point, by_start, by_end) =
                    line_distance(at(point) - start, pair(line, 2) - start);
                push_point(&mut out[0], by_point, &moves(point));
                push(&mut out[0], index(line, 0), by_start);
                push(&mut out[0], index(line, 2), by_end);
            }

            // ── Circles ──────────────────────────────────────────────────────
            Constraint::Radius { circle, .. } | Constraint::Diameter { circle, .. } => {
                out[0].push((index(circle, 2), 1.0));
            }
            Constraint::EqualRadius(c1, c2) => {
                out[0].extend([(index(c1, 2), 1.0), (index(c2, 2), -1.0)]);
            }
            Constraint::MinorRadius { ellipse, .. } => out[0].push((index(ellipse, 4), 1.0)),
            Constraint::VariableValue { variable, .. } => out[0].push((index(variable, 0), 1.0)),
            Constraint::Copy { of, is, by } => {
                Copied::new(*of, *is, by, entities).jacobian(params, out);
            }
            Constraint::Rigid { group, shape } => {
                Group::new(group, shape, entities).jacobian(params, out);
            }
            Constraint::Offset {
                of, is, opposite, ..
            } => Offset::new(*of, *is, *opposite, entities).jacobian(params, out),
            Constraint::EqualMinorRadius(e1, e2) => {
                out[0].extend([(index(e1, 4), 1.0), (index(e2, 4), -1.0)]);
            }
            Constraint::Concentric(c1, c2) => {
                for (axis, row) in out.iter_mut().enumerate() {
                    row.extend([(index(c1, axis), 1.0), (index(c2, axis), -1.0)]);
                }
            }
            Constraint::PointOnCircle { point, circle }
            | Constraint::PointCircleDistance { point, circle, .. } => {
                let d = at(point) - pair(circle, 0);
                let u = d / d.length().max(SOLVER_NORM_TOL);
                push_point(&mut out[0], u, &moves(point));
                push(&mut out[0], index(circle, 0), -u);
                let far = matches!(self, Constraint::PointCircleDistance { far: true, .. });
                out[0].push((index(circle, 2), if far { 1.0 } else { -1.0 }));
            }
            Constraint::Tangent { circle, line }
            | Constraint::CircleLineDistance { circle, line, .. } => {
                let start = pair(line, 0);
                let (left, by_centre, by_start, by_end) =
                    line_distance(pair(circle, 0) - start, pair(line, 2) - start);
                let side = match self {
                    Constraint::CircleLineDistance { left, .. } => side(*left),
                    // Whichever side the centre is on; on the line, the right.
                    _ => side(left > 0.0),
                };
                let far = matches!(self, Constraint::CircleLineDistance { far: true, .. });
                out[0].push((index(circle, 2), if far { 1.0 } else { -1.0 }));
                push(&mut out[0], index(circle, 0), by_centre * side);
                push(&mut out[0], index(line, 0), by_start * side);
                push(&mut out[0], index(line, 2), by_end * side);
            }
            Constraint::CircleCircleDistance {
                c1,
                c2,
                external,
                far1,
                far2,
                ..
            } if *far1 || *far2 => {
                let d = pair(c2, 0) - pair(c1, 0);
                let u = d / d.length().max(SOLVER_NORM_TOL);
                let (r1, r2) = (params[index(c1, 2)], params[index(c2, 2)]);
                let ([a1, a2], sign) = circle_sides(*external, [*far1, *far2], r1, r2);
                push(&mut out[0], index(c1, 0), -sign * u);
                push(&mut out[0], index(c2, 0), sign * u);
                out[0].extend([(index(c1, 2), -sign * a1), (index(c2, 2), sign * a2)]);
            }
            Constraint::CircleCircleTangent { c1, c2, external }
            | Constraint::CircleCircleDistance {
                c1, c2, external, ..
            }
            | Constraint::ArcArcTangent {
                a1: c1,
                a2: c2,
                external,
            } => {
                let d = pair(c2, 0) - pair(c1, 0);
                let u = d / d.length().max(SOLVER_NORM_TOL);
                // ∂/∂r₁ and ∂/∂r₂ of −(r₁ + r₂), of −|r₁ − r₂|.
                let (by_r1, by_r2) = if *external {
                    (-1.0, -1.0)
                } else {
                    let s = (params[index(c1, 2)] - params[index(c2, 2)]).signum();
                    (-s, s)
                };
                push(&mut out[0], index(c1, 0), -u);
                push(&mut out[0], index(c2, 0), u);
                out[0].extend([(index(c1, 2), by_r1), (index(c2, 2), by_r2)]);
            }

            // ── Curves at a point ─────────────────────────────────────────────
            Constraint::TangentAt { a, b }
            | Constraint::NormalAt { a, b }
            | Constraint::AngleAt { a, b, .. } => {
                let (s, k) = self.angular_form();
                let of = |p: &PointRef| curve::jet_at(*p, params, entities).d1;
                let (_, by_a, by_b) = curve::angular(of(a), of(b), s, k);
                push_point(&mut out[0], by_a, &tangent_moves(a, params, entities));
                push_point(&mut out[0], by_b, &tangent_moves(b, params, entities));
            }
            Constraint::EqualCurvatureAt { a, b } => {
                let (_, by) = curve::bend(*a, *b, params, entities);
                for (p, (by_d1, by_d2)) in [a, b].into_iter().zip(by) {
                    for of in curve::partials_at(*p, params, entities) {
                        out[0].push((of.param, by_d1.dot(of.d1) + by_d2.dot(of.d2)));
                    }
                }
            }
            Constraint::EqualCurvatureRateAt { a, b } => {
                out[0].extend(curve::change_between(*a, *b, params, entities).1);
            }
            Constraint::BetweenEnds(_) => {
                out[0].extend(limits::jacobian(self, None, params, entities));
            }
            Constraint::CurveLength { from, to, length } => {
                let together = *length == 0.0;
                out[0].extend(curve::length_moves(*from, *to, together, params, entities));
            }
        }
    }

    /// Which relation between two directions an angular constraint asks for:
    /// the `(s, k)` with which `s·cos θ − k·sin θ`, for the angle `θ` from
    /// the first to the second, is the sine of it, its cosine or
    /// `sin(angle − θ)`.
    fn angular_form(&self) -> (f64, f64) {
        match self {
            Constraint::Perpendicular(..) | Constraint::NormalAt { .. } => (1.0, 0.0),
            Constraint::Angle { angle_rad, .. }
            | Constraint::AngleAt { angle_rad, .. }
            | Constraint::PointAngle { angle_rad, .. } => angle_rad.sine_cosine(),
            // Parallel, tangent.
            _ => (0.0, -1.0),
        }
    }

    /// The derivative of the residual of equation `row` over
    /// [`Constraint::value`]; zero for a constraint that has none.
    pub(crate) fn value_slope(&self, row: usize, params: &[f64], entities: &[Entity]) -> f64 {
        let direction = |line: &EntityId| line_direction(params, &entities[*line]);
        match self {
            Constraint::Diameter { .. } => -0.5,
            Constraint::CircleCircleDistance {
                external: false,
                far1: false,
                far2: false,
                ..
            } => 1.0,
            Constraint::LengthRatio { l2, .. } => -direction(l2).length,
            Constraint::LineAngle { line, angle_rad } => {
                let line = &entities[*line];
                let d = pair(params, line, 2) - pair(params, line, 0);
                DVec2::from_angle(*angle_rad).dot(d)
            }
            // sin(angle − θ) turns into its cosine.
            Constraint::Angle { l1, l2, angle_rad } => {
                let (a, b) = (direction(l1), direction(l2));
                let (sin, cos) = angle_rad.sine_cosine();
                angular_length(&a, &b) * bilinear(&a, &b, (cos, -sin))
            }
            Constraint::AngleAt { a, b, angle_rad } => {
                let [a, b] = [a, b].map(|p| curve::jet_at(*p, params, entities).d1);
                let (sin, cos) = angle_rad.sine_cosine();
                curve::angular(a, b, cos, -sin).0
            }
            Constraint::PointAngle {
                a,
                vertex,
                b,
                angle_rad,
            } => {
                let at = |p: &PointRef| DVec2::from(p.point_coords(params, entities));
                let v = at(vertex);
                let (a, b) = (direction_of(at(a) - v), direction_of(at(b) - v));
                let (sin, cos) = angle_rad.sine_cosine();
                angular_length(&a, &b) * bilinear(&a, &b, (cos, -sin))
            }
            Constraint::ArcAngle { .. } => -1.0,
            Constraint::Copy { of, is, by } => match **by {
                By::Turn { about, .. } => {
                    Copied::new(*of, *is, by, entities).angle_slope(row, about, params)
                }
                _ => 0.0,
            },
            Constraint::Offset {
                of, is, opposite, ..
            } => Offset::new(*of, *is, *opposite, entities).distance_slope(row),
            _ if self.value().is_some() => -1.0,
            _ => 0.0,
        }
    }
}

// ── From<EntityId> for PointRef (Point entities only) ────────────────────────

impl From<EntityId> for PointRef {
    fn from(id: EntityId) -> Self {
        PointRef::Point(id)
    }
}

/// The two parameters of `e` from `k` on.
pub(crate) fn pair(params: &[f64], e: &Entity, k: usize) -> DVec2 {
    DVec2::new(params[e.param(k)], params[e.param(k + 1)])
}

/// The parameters a point depends on, each with how the point moves with it.
/// For a stored point they are its own two coordinates; a derived one (an
/// arc's endpoint, a contact) moves with its curve and along it, a focus with
/// the axes of its conic.
pub(crate) fn point_moves(
    p: &PointRef,
    params: &[f64],
    entities: &[Entity],
) -> Vec<(usize, DVec2)> {
    if let Some((x, y)) = p.stored(entities) {
        return vec![(x, DVec2::X), (y, DVec2::Y)];
    }
    if let Some((_, moves)) = curve::off_curve(*p, params, entities) {
        return moves.to_vec();
    }
    curve::partials_at(*p, params, entities)
        .into_iter()
        .map(|d| (d.param, d.point))
        .collect()
}

/// The points of a [`Constraint::Centroid`], each with its share of the mean:
/// its weight over the sum of them all, or one over how many there are.
fn centroid_weights<'a>(
    of: &'a [PointRef],
    weights: &'a [f64],
) -> impl Iterator<Item = (&'a PointRef, f64)> + 'a {
    let total = if weights.is_empty() {
        of.len() as f64
    } else {
        weights.iter().sum()
    };
    let weight = move |k: usize| weights.get(k).copied().unwrap_or(1.0) / total;
    of.iter().enumerate().map(move |(k, p)| (p, weight(k)))
}

/// The parameters the tangent of a point's curve depends on there, as
/// [`point_moves`].
fn tangent_moves(p: &PointRef, params: &[f64], entities: &[Entity]) -> Vec<(usize, DVec2)> {
    curve::partials_at(*p, params, entities)
        .into_iter()
        .map(|d| (d.param, d.d1))
        .collect()
}

/// The direction of a Line entity: its unit vector, its length and the
/// reciprocal of that.
#[derive(Default)]
struct Direction {
    unit: DVec2,
    length: f64,
    /// `1 / length`, or zero for a line of zero length.
    inverse: f64,
}

/// The [`Direction`] of line `e`. A line of zero length has no direction:
/// it reads as the zero vector with a zero gradient, which leaves the
/// relations it takes part in unmet and still (rather than NaN) until
/// something else gives it a length.
fn line_direction(params: &[f64], e: &Entity) -> Direction {
    direction_of(pair(params, e, 2) - pair(params, e, 0))
}

/// `x` less the whole turns that take it nearest to nought: within half a
/// turn of it.
fn within_half_a_turn(x: f64) -> f64 {
    x - std::f64::consts::TAU * (x / std::f64::consts::TAU).round()
}

/// The [`Direction`] of `d`, as of a line that far from its start to its end.
fn direction_of(d: DVec2) -> Direction {
    // `hypot` rather than a sum of squares: no underflow on tiny lines.
    let length = d.x.hypotenuse(d.y);
    if length > 0.0 {
        let inverse = 1.0 / length;
        Direction {
            unit: d * inverse,
            length,
            inverse,
        }
    } else {
        Direction::default()
    }
}

/// The length an angular relation between lines `a` and `b` is measured
/// in: the geometric mean of their lengths. A relation `c(a, b)` on the
/// unit directions is a pure number; stated as `√(|a|·|b|)·c` it is a
/// length, like every other 2D equation, so that one tolerance suits them
/// all at any size. (A product of the two lengths instead would be an area,
/// and would fall under the tolerance on small geometry long before the
/// relation held.)
fn angular_length(a: &Direction, b: &Direction) -> f64 {
    // Two roots rather than the root of the product: no underflow.
    a.length.sqrt() * b.length.sqrt()
}

/// `s·(a·b) − k·(a×b)` of the unit directions of two lines: what an angle
/// between them says, of the form `(s, k)` (see `Constraint::angular_form`).
fn bilinear(a: &Direction, b: &Direction, (s, k): (f64, f64)) -> f64 {
    s * a.unit.dot(b.unit) - k * a.unit.perp_dot(b.unit)
}

/// The sine of how much the angle from the first of four lines to the second
/// is more than that from the third to the fourth, in the geometric mean of
/// their lengths (see [`angular_length`]), and the gradient of it over each
/// unit direction.
fn equal_angle(lines: &[Direction; 4]) -> (f64, [DVec2; 4]) {
    let [a, b, c, d] = lines.each_ref().map(|line| line.unit);
    let m =
        angular_length(&lines[0], &lines[1]).sqrt() * angular_length(&lines[2], &lines[3]).sqrt();
    // The cosine and the sine of either angle.
    let (cos1, sin1) = (a.dot(b), a.perp_dot(b));
    let (cos2, sin2) = (c.dot(d), c.perp_dot(d));
    let by = [
        b.perp() * -cos2 - b * sin2,
        a.perp() * cos2 - a * sin2,
        d * sin1 + d.perp() * cos1,
        c * sin1 - c.perp() * cos1,
    ];
    (m * (sin1 * cos2 - cos1 * sin2), by.map(|g| g * m))
}

/// The sign of a distance from a line on that side of it.
fn side(left: bool) -> f64 {
    if left {
        1.0
    } else {
        -1.0
    }
}

/// How far a point at `u` from the start of a line along `d` is from the
/// line, positive on its left, and the gradients of that over the point, the
/// line's start and its end.
pub(crate) fn line_distance(u: DVec2, d: DVec2) -> (f64, DVec2, DVec2, DVec2) {
    let l = d.length().max(SOLVER_NORM_TOL);
    let distance = d.perp_dot(u) / l;
    let by_length = d * distance / (l * l);
    (
        distance,
        d.perp() / l,
        -(d - u).perp() / l + by_length,
        -u.perp() / l - by_length,
    )
}

/// Adds the entries of the two parameters from `first` on.
pub(crate) fn push(row: &mut Vec<(usize, f64)>, first: usize, by: DVec2) {
    row.extend([(first, by.x), (first + 1, by.y)]);
}

/// Adds the entries of a line, stored from `first` on, of a residual `m·c`,
/// where `c` depends on the line through its unit direction `u` with
/// `g = ∂c/∂u` and is linear in it (so `g·u = c`), and `m` is the geometric
/// mean of the lengths of `n` lines ([`angular_length`]).
///
/// Moving the end of the line by `δ` turns `u` by `(I − u·uᵀ)·δ / length`
/// and stretches `m` by `m·(u·δ) / (n·length)`, so the derivative with
/// respect to the end is `m·(g − (1 − 1/n)·c·u) / length`; `along` is that
/// `(1 − 1/n)·c`. The start moves it the other way.
fn push_direction(
    row: &mut Vec<(usize, f64)>,
    first: usize,
    u: &Direction,
    g: DVec2,
    along: f64,
    m: f64,
) {
    let by_end = (g - u.unit * along) * m * u.inverse;
    push(row, first, -by_end);
    push(row, first + 2, by_end);
}

/// Adds the entries of a point by the chain rule: `by` is the gradient over
/// the point, `moves` what moves it ([`point_moves`]).
fn push_point(row: &mut Vec<(usize, f64)>, by: DVec2, moves: &[(usize, DVec2)]) {
    for &(param, motion) in moves {
        let v = by.dot(motion);
        // Merge with an existing entry for the same parameter.
        if let Some(entry) = row.iter_mut().find(|(p, _)| *p == param) {
            entry.1 += v;
        } else {
            row.push((param, v));
        }
    }
}

/// Adds to two equations, one per axis, the entries of a combination of
/// points taken coordinate by coordinate: what moves each, and its weight.
fn per_axis(out: &mut [Vec<(usize, f64)>], points: &[(Vec<(usize, DVec2)>, f64)]) {
    for (row, axis) in out.iter_mut().zip(DVec2::AXES) {
        for (moves, weight) in points {
            push_point(row, axis * *weight, moves);
        }
    }
}

/// One thing a constraint is of.
#[derive(Debug, Clone, Copy)]
enum Operand {
    Point(PointRef),
    /// An entity named as itself, of one of these kinds.
    Entity(EntityId, &'static [EntityKind]),
}

const LINE: &[EntityKind] = &[EntityKind::Line];
const CONTACT: &[EntityKind] = &[EntityKind::Contact];
pub(crate) const VARIABLE: &[EntityKind] = &[EntityKind::Variable];
/// What can be copied, and be in a group.
pub(crate) const SHAPES: &[EntityKind] = &[
    EntityKind::Point,
    EntityKind::Line,
    EntityKind::Circle,
    EntityKind::Arc,
    EntityKind::Ellipse,
    EntityKind::EllipseArc,
    EntityKind::HyperbolaArc,
    EntityKind::ParabolaArc,
    EntityKind::Spline,
];
const LINE_OR_ARC: &[EntityKind] = &[EntityKind::Line, EntityKind::Arc];
const ARC: &[EntityKind] = &[EntityKind::Arc];
const CIRCULAR: &[EntityKind] = &[EntityKind::Circle, EntityKind::Arc];

/// The kinds a point reference may point into where the direction of its
/// curve is wanted: none for a point entity, a centre and a control point,
/// which are on no curve whatever entity they name.
fn direction_kinds(p: &PointRef) -> &'static [EntityKind] {
    match p {
        PointRef::Point(_)
        | PointRef::Center(_)
        | PointRef::Control { .. }
        | PointRef::Focus(_) => &[],
        // That of a hyperbola is not on it.
        PointRef::MinorEnd(_) => ELLIPTICAL,
        _ => p.expected_kinds(),
    }
}

impl Constraint {
    /// Equation `row` as an [`Alias`], when its residual is exactly one
    /// parameter less another and a constant, or one parameter less a
    /// constant: a coincidence, fixed point or axis distance of stored
    /// points (not the derived ends of an arc or a contact), horizontal and
    /// vertical lines and pairs of such points, equal radii, concentric
    /// circles, a radius or a diameter, a minor radius, the value of a
    /// variable, the offset of a circle.
    pub(crate) fn alias(&self, row: usize, entities: &[Entity]) -> Option<Alias> {
        let x = |p: &PointRef| Some(p.stored(entities)?.0);
        let y = |p: &PointRef| Some(p.stored(entities)?.1);
        let coordinate = |p: &PointRef| if row == 0 { x(p) } else { y(p) };
        let offset = |param: usize, base: usize, offset: f64| {
            Some(Alias::Offset {
                param,
                base,
                offset,
            })
        };
        let p = |id: &EntityId, k: usize| entities[*id].param(k);
        match self {
            Constraint::Coincident(p1, p2) => offset(coordinate(p1)?, coordinate(p2)?, 0.0),
            Constraint::Fixed { point, x, y } => Some(Alias::Value {
                param: coordinate(point)?,
                value: if row == 0 { *x } else { *y },
            }),
            Constraint::DistanceX { p1, p2, distance } => offset(x(p1)?, x(p2)?, *distance),
            Constraint::DistanceY { p1, p2, distance } => offset(y(p1)?, y(p2)?, *distance),
            Constraint::HorizontalPoints(p1, p2) => offset(y(p1)?, y(p2)?, 0.0),
            Constraint::VerticalPoints(p1, p2) => offset(x(p1)?, x(p2)?, 0.0),
            Constraint::Horizontal(l) => offset(p(l, 1), p(l, 3), 0.0),
            Constraint::Vertical(l) => offset(p(l, 0), p(l, 2), 0.0),
            Constraint::EqualRadius(c1, c2) => offset(p(c1, 2), p(c2, 2), 0.0),
            Constraint::EqualMinorRadius(e1, e2) => offset(p(e1, 4), p(e2, 4), 0.0),
            Constraint::MinorRadius { ellipse, radius } => Some(Alias::Value {
                param: p(ellipse, 4),
                value: *radius,
            }),
            Constraint::Concentric(c1, c2) => offset(p(c1, row), p(c2, row), 0.0),
            Constraint::Offset {
                of,
                is,
                distance,
                opposite,
            } => Offset::new(*of, *is, *opposite, entities).alias(row, *distance),
            Constraint::VariableValue { variable, value } => Some(Alias::Value {
                param: p(variable, 0),
                value: *value,
            }),
            Constraint::Radius { circle, radius } => Some(Alias::Value {
                param: p(circle, 2),
                value: *radius,
            }),
            Constraint::Diameter { circle, diameter } => Some(Alias::Value {
                param: p(circle, 2),
                value: diameter / 2.0,
            }),
            _ => None,
        }
    }

    /// Every entity this constraint refers to, each with the entity kinds
    /// that reference is valid for. An entity referred to twice is listed
    /// twice. A contact is listed itself, not the curve it is on
    /// ([`Entity::on`]).
    pub fn references(&self) -> Vec<(EntityId, &'static [EntityKind])> {
        let kinds = |p: PointRef| match self {
            Constraint::TangentAt { .. }
            | Constraint::NormalAt { .. }
            | Constraint::AngleAt { .. }
            | Constraint::EqualCurvatureAt { .. }
            | Constraint::EqualCurvatureRateAt { .. }
            | Constraint::CurveLength { .. } => direction_kinds(&p),
            Constraint::DerivativeAt { at, .. } if p == *at => direction_kinds(&p),
            _ => p.expected_kinds(),
        };
        self.operands()
            .map(|operand| match operand {
                Operand::Point(p) => (p.entity(), kinds(p)),
                Operand::Entity(id, kinds) => (id, kinds),
            })
            .collect()
    }

    /// The entities of [`Constraint::references`], without their kinds.
    pub(crate) fn entities(&self) -> impl Iterator<Item = EntityId> + '_ {
        self.operands().map(|operand| match operand {
            Operand::Point(p) => p.entity(),
            Operand::Entity(id, _) => id,
        })
    }

    /// The points it refers to.
    pub(crate) fn points(&self) -> impl Iterator<Item = PointRef> + '_ {
        self.operands().filter_map(|operand| match operand {
            Operand::Point(p) => Some(p),
            Operand::Entity(..) => None,
        })
    }

    /// What it is of: its points, then the entities it names beside them.
    /// (A list that takes no memory: the size of a component is worked out
    /// from it at every frame of a drag.)
    fn operands(&self) -> impl Iterator<Item = Operand> + '_ {
        let point = |p: &PointRef| Some(Operand::Point(*p));
        let of = |id: &EntityId, kinds| Some(Operand::Entity(*id, kinds));
        let line = |id| of(id, LINE);
        let operands: [Option<Operand>; 4] = match self {
            Constraint::Fixed { point: p, .. } | Constraint::Centroid { point: p, .. } => {
                [point(p), None, None, None]
            }
            Constraint::Coincident(p1, p2)
            | Constraint::HorizontalPoints(p1, p2)
            | Constraint::VerticalPoints(p1, p2)
            | Constraint::PointDistance { p1, p2, .. }
            | Constraint::DistanceX { p1, p2, .. }
            | Constraint::DistanceY { p1, p2, .. }
            | Constraint::TangentAt { a: p1, b: p2 }
            | Constraint::NormalAt { a: p1, b: p2 }
            | Constraint::AngleAt { a: p1, b: p2, .. }
            | Constraint::EqualCurvatureAt { a: p1, b: p2 }
            | Constraint::EqualCurvatureRateAt { a: p1, b: p2 }
            | Constraint::CurveLength {
                from: p1, to: p2, ..
            } => [point(p1), point(p2), None, None],
            Constraint::SymmetricPoint { p1, p2, about } => {
                [point(p1), point(p2), point(about), None]
            }
            Constraint::DerivativeAt { at, from, to, .. } => {
                [point(at), point(from), point(to), None]
            }
            Constraint::BetweenEnds(contact) => [of(contact, CONTACT), None, None, None],
            Constraint::VariableValue { variable, .. } => {
                [of(variable, VARIABLE), None, None, None]
            }
            Constraint::Copy { of: from, is, by } => {
                let (a, b) = match &**by {
                    By::Mirror(l) => (line(l), None),
                    By::Move { from, to, .. } => (point(from), point(to)),
                    By::Turn { about, .. } => (point(about), None),
                };
                [a, b, of(from, SHAPES), of(is, SHAPES)]
            }
            Constraint::Offset { of: from, is, .. } => {
                [of(from, curve::CURVES), of(is, OFFSET), None, None]
            }
            Constraint::Rigid { .. } => [None; 4],
            Constraint::LineLength { line: l, .. }
            | Constraint::LineAngle { line: l, .. }
            | Constraint::Horizontal(l)
            | Constraint::Vertical(l) => [line(l), None, None, None],
            Constraint::Parallel(l1, l2)
            | Constraint::Perpendicular(l1, l2)
            | Constraint::EqualLength(l1, l2)
            | Constraint::LengthRatio { l1, l2, .. }
            | Constraint::Collinear(l1, l2)
            | Constraint::Angle { l1, l2, .. } => [line(l1), line(l2), None, None],
            Constraint::EqualAngle { l1, l2, l3, l4 } => [line(l1), line(l2), line(l3), line(l4)],
            Constraint::PointAngle { a, vertex, b, .. } => {
                [point(a), point(vertex), point(b), None]
            }
            Constraint::ArcAngle { arc, .. } => [of(arc, ARC), None, None, None],
            Constraint::Concentric(c1, c2) => [of(c1, CENTRED), of(c2, CENTRED), None, None],
            Constraint::EqualMajorRadius(e1, e2) | Constraint::EqualMinorRadius(e1, e2) => {
                [of(e1, AXIAL), of(e2, AXIAL), None, None]
            }
            Constraint::EqualFocalLength(p1, p2) => {
                [of(p1, PARABOLIC), of(p2, PARABOLIC), None, None]
            }
            Constraint::MajorRadius { ellipse, .. } | Constraint::MinorRadius { ellipse, .. } => {
                [of(ellipse, AXIAL), None, None, None]
            }
            Constraint::EqualRadius(c1, c2)
            | Constraint::CircleCircleTangent { c1, c2, .. }
            | Constraint::CircleCircleDistance { c1, c2, .. }
            | Constraint::ArcArcTangent { a1: c1, a2: c2, .. } => {
                [of(c1, CIRCULAR), of(c2, CIRCULAR), None, None]
            }
            Constraint::Radius { circle, .. } | Constraint::Diameter { circle, .. } => {
                [of(circle, CIRCULAR), None, None, None]
            }
            Constraint::PointOnCircle { point: p, circle }
            | Constraint::PointCircleDistance {
                point: p, circle, ..
            } => [point(p), of(circle, CIRCULAR), None, None],
            Constraint::PointOnLine { point: p, line: l }
            | Constraint::PointLineDistance {
                point: p, line: l, ..
            } => [point(p), line(l), None, None],
            Constraint::Midpoint { point: p, line: l } => {
                [point(p), of(l, LINE_OR_ARC), None, None]
            }
            Constraint::Symmetric { p1, p2, line: l } => [point(p1), point(p2), line(l), None],
            Constraint::Tangent { circle, line: l }
            | Constraint::CircleLineDistance {
                circle, line: l, ..
            } => [of(circle, CIRCULAR), line(l), None, None],
        };
        let group: &[EntityId] = match self {
            Constraint::Rigid { group, .. } => group,
            _ => &[],
        };
        let members = group.iter().map(|&id| Operand::Entity(id, SHAPES));
        let weighed: &[PointRef] = match self {
            Constraint::Centroid { of, .. } => of,
            _ => &[],
        };
        let weighed = weighed.iter().map(|&p| Operand::Point(p));
        operands.into_iter().flatten().chain(members).chain(weighed)
    }

    /// It with every entity it refers to `f` of that, its points and the
    /// members of a group included; the same operands as
    /// [`Constraint::references`] lists. What a host keeps of a sketch that it
    /// compacts ([`crate::Sketch::compact`]) it renumbers with this and the
    /// [`crate::Renumbering`].
    pub fn renumber(&mut self, f: &mut dyn FnMut(EntityId) -> EntityId) {
        let point = |p: &mut PointRef, f: &mut dyn FnMut(EntityId) -> EntityId| {
            *p = p.renumbered(f);
        };
        let id = |e: &mut EntityId, f: &mut dyn FnMut(EntityId) -> EntityId| *e = f(*e);
        match self {
            Constraint::Fixed { point: p, .. } => point(p, f),
            Constraint::Centroid { point: p, of, .. } => {
                point(p, f);
                of.iter_mut().for_each(|p| point(p, f));
            }
            Constraint::Coincident(p1, p2)
            | Constraint::HorizontalPoints(p1, p2)
            | Constraint::VerticalPoints(p1, p2)
            | Constraint::PointDistance { p1, p2, .. }
            | Constraint::DistanceX { p1, p2, .. }
            | Constraint::DistanceY { p1, p2, .. }
            | Constraint::TangentAt { a: p1, b: p2 }
            | Constraint::NormalAt { a: p1, b: p2 }
            | Constraint::AngleAt { a: p1, b: p2, .. }
            | Constraint::EqualCurvatureAt { a: p1, b: p2 }
            | Constraint::EqualCurvatureRateAt { a: p1, b: p2 }
            | Constraint::CurveLength {
                from: p1, to: p2, ..
            } => {
                point(p1, f);
                point(p2, f);
            }
            Constraint::SymmetricPoint { p1, p2, about }
            | Constraint::PointAngle {
                a: p1,
                vertex: about,
                b: p2,
                ..
            }
            | Constraint::DerivativeAt {
                at: p1,
                from: about,
                to: p2,
                ..
            } => {
                point(p1, f);
                point(p2, f);
                point(about, f);
            }
            Constraint::ArcAngle { arc, .. } => id(arc, f),
            Constraint::BetweenEnds(e)
            | Constraint::VariableValue { variable: e, .. }
            | Constraint::LineLength { line: e, .. }
            | Constraint::LineAngle { line: e, .. }
            | Constraint::Horizontal(e)
            | Constraint::Vertical(e)
            | Constraint::MajorRadius { ellipse: e, .. }
            | Constraint::MinorRadius { ellipse: e, .. }
            | Constraint::Radius { circle: e, .. }
            | Constraint::Diameter { circle: e, .. } => id(e, f),
            Constraint::Copy { of, is, by } => {
                id(of, f);
                id(is, f);
                by.renumber(f);
            }
            Constraint::Offset { of: a, is: b, .. }
            | Constraint::Parallel(a, b)
            | Constraint::Perpendicular(a, b)
            | Constraint::EqualLength(a, b)
            | Constraint::LengthRatio { l1: a, l2: b, .. }
            | Constraint::Collinear(a, b)
            | Constraint::Angle { l1: a, l2: b, .. }
            | Constraint::Concentric(a, b)
            | Constraint::EqualMajorRadius(a, b)
            | Constraint::EqualMinorRadius(a, b)
            | Constraint::EqualFocalLength(a, b)
            | Constraint::EqualRadius(a, b)
            | Constraint::CircleCircleTangent { c1: a, c2: b, .. }
            | Constraint::CircleCircleDistance { c1: a, c2: b, .. }
            | Constraint::ArcArcTangent { a1: a, a2: b, .. }
            | Constraint::Tangent { circle: a, line: b }
            | Constraint::CircleLineDistance {
                circle: a, line: b, ..
            } => {
                id(a, f);
                id(b, f);
            }
            Constraint::EqualAngle { l1, l2, l3, l4 } => {
                for l in [l1, l2, l3, l4] {
                    id(l, f);
                }
            }
            Constraint::Rigid { group, .. } => group.iter_mut().for_each(|e| id(e, f)),
            Constraint::PointOnCircle {
                point: p,
                circle: e,
            }
            | Constraint::PointCircleDistance {
                point: p,
                circle: e,
                ..
            }
            | Constraint::PointOnLine { point: p, line: e }
            | Constraint::PointLineDistance {
                point: p, line: e, ..
            }
            | Constraint::Midpoint { point: p, line: e } => {
                point(p, f);
                id(e, f);
            }
            Constraint::Symmetric { p1, p2, line } => {
                point(p1, f);
                point(p2, f);
                id(line, f);
            }
        }
    }

    /// The driving value of a dimensional constraint: the distance, length,
    /// angle (radians), radius or diameter it asks for, or what a variable is
    /// worth. `None` for
    /// constraints without a single scalar value (`Fixed` has two; the
    /// geometric relations have none).
    pub fn value(&self) -> Option<f64> {
        match self {
            Constraint::PointDistance { distance, .. }
            | Constraint::DistanceX { distance, .. }
            | Constraint::DistanceY { distance, .. }
            | Constraint::PointLineDistance { distance, .. }
            | Constraint::CircleLineDistance { distance, .. }
            | Constraint::PointCircleDistance { distance, .. }
            | Constraint::CircleCircleDistance { distance, .. }
            | Constraint::Offset { distance, .. } => Some(*distance),
            Constraint::LengthRatio { ratio, .. } => Some(*ratio),
            Constraint::LineLength { length, .. } | Constraint::CurveLength { length, .. } => {
                Some(*length)
            }
            Constraint::Angle { angle_rad, .. }
            | Constraint::AngleAt { angle_rad, .. }
            | Constraint::PointAngle { angle_rad, .. }
            | Constraint::ArcAngle { angle_rad, .. }
            | Constraint::LineAngle { angle_rad, .. } => Some(*angle_rad),
            Constraint::Radius { radius, .. }
            | Constraint::MajorRadius { radius, .. }
            | Constraint::MinorRadius { radius, .. } => Some(*radius),
            Constraint::Diameter { diameter, .. } => Some(*diameter),
            Constraint::VariableValue { value, .. } => Some(*value),
            Constraint::DerivativeAt { times, .. } => Some(*times),
            Constraint::Copy { by, .. } => match **by {
                By::Turn { angle_rad, .. } => Some(angle_rad),
                _ => None,
            },
            _ => None,
        }
    }

    /// Set the driving value of a dimensional constraint (see
    /// [`Constraint::value`]). Returns `false`, changing nothing, for a
    /// constraint that has none.
    pub fn set_value(&mut self, value: f64) -> bool {
        match self {
            Constraint::PointDistance { distance, .. }
            | Constraint::DistanceX { distance, .. }
            | Constraint::DistanceY { distance, .. }
            | Constraint::PointLineDistance { distance, .. }
            | Constraint::CircleLineDistance { distance, .. }
            | Constraint::PointCircleDistance { distance, .. }
            | Constraint::CircleCircleDistance { distance, .. }
            | Constraint::Offset { distance, .. } => *distance = value,
            Constraint::LengthRatio { ratio, .. } => *ratio = value,
            Constraint::LineLength { length, .. } | Constraint::CurveLength { length, .. } => {
                *length = value
            }
            Constraint::Angle { angle_rad, .. }
            | Constraint::AngleAt { angle_rad, .. }
            | Constraint::PointAngle { angle_rad, .. }
            | Constraint::ArcAngle { angle_rad, .. }
            | Constraint::LineAngle { angle_rad, .. } => *angle_rad = value,
            Constraint::Radius { radius, .. }
            | Constraint::MajorRadius { radius, .. }
            | Constraint::MinorRadius { radius, .. } => *radius = value,
            Constraint::Diameter { diameter, .. } => *diameter = value,
            Constraint::VariableValue { value: own, .. } => *own = value,
            Constraint::DerivativeAt { times, .. } => *times = value,
            Constraint::Copy { by, .. } => match &mut **by {
                By::Turn { angle_rad, .. } => *angle_rad = value,
                _ => return false,
            },
            _ => return false,
        }
        true
    }

    /// Whether [`Constraint::value`] is an angle.
    pub(crate) fn has_angle(&self) -> bool {
        matches!(
            self,
            Constraint::Angle { .. }
                | Constraint::AngleAt { .. }
                | Constraint::PointAngle { .. }
                | Constraint::ArcAngle { .. }
                | Constraint::LineAngle { .. }
                | Constraint::Copy { .. }
        )
    }

    /// Whether [`Constraint::value`] is a length, rather than an angle, a
    /// ratio or what a variable is worth, which can be anything.
    pub(crate) fn has_length(&self) -> bool {
        let other = matches!(
            self,
            Constraint::LengthRatio { .. } | Constraint::VariableValue { .. }
        );
        self.value().is_some() && !self.has_angle() && !other
    }

    /// What does not fit together in the entities it is on, if anything: each
    /// of them is there, and of a kind it can be on.
    pub(crate) fn misfit(&self, entities: &[Entity]) -> Option<&'static str> {
        match self {
            Constraint::Copy { of, is, .. } => {
                let (a, b) = (&entities[*of], &entities[*is]);
                let same = a.kind == b.kind && a.spline == b.spline;
                match (of == is, same) {
                    (true, _) => Some("makes an entity a copy of itself"),
                    (_, false) => Some("has a copy that is another curve than its original"),
                    _ => None,
                }
            }
            Constraint::Offset { of, is, .. } => {
                let (a, b) = (&entities[*of], &entities[*is]);
                let fits = match b.kind {
                    EntityKind::Offset => b.on == Some(*of) || (a.kind == b.kind && b.on == a.on),
                    EntityKind::Line => a.kind == EntityKind::Line,
                    _ => CIRCULAR.contains(&a.kind),
                };
                match (of == is, fits) {
                    (true, _) => Some("makes an entity an offset of itself"),
                    (_, false) => Some("has an offset that is none of its original"),
                    _ => None,
                }
            }
            Constraint::Centroid { of, weights, .. } => {
                let total: f64 = weights.iter().sum();
                if of.is_empty() {
                    Some("has no points to be the centre of")
                } else if !weights.is_empty() && weights.len() != of.len() {
                    Some("has another number of weights than points")
                } else if !weights.is_empty() && total == 0.0 {
                    Some("has weights that add up to nothing")
                } else {
                    None
                }
            }
            Constraint::Rigid { group, shape } => {
                let total: usize = group.iter().map(|&id| entities[id].param_count()).sum();
                let twice = (1..group.len()).any(|k| group[..k].contains(&group[k]));
                match (twice, total == shape.len()) {
                    (true, _) => Some("has an entity twice in its group"),
                    (_, false) => Some("has a shape of another group"),
                    _ => None,
                }
            }
            _ => None,
        }
    }

    /// Whether every number the constraint carries is finite: its driving
    /// value, or the target position of a `Fixed`.
    pub fn has_finite_values(&self) -> bool {
        match self {
            Constraint::Fixed { x, y, .. } => x.is_finite() && y.is_finite(),
            Constraint::Rigid { shape, .. } => shape.iter().all(|v| v.is_finite()),
            Constraint::Centroid { weights, .. } => weights.iter().all(|v| v.is_finite()),
            Constraint::Copy { by, .. } => match **by {
                By::Mirror(_) => true,
                By::Move { times, .. } => times.is_finite(),
                By::Turn { angle_rad, .. } => angle_rad.is_finite(),
            },
            other => other.value().is_none_or(f64::is_finite),
        }
    }

    /// What a dimensional constraint measures in the current geometry: the
    /// value that [`Constraint::value`] would have to be for the constraint
    /// to hold as things stand. This is how a dimension is read without
    /// driving anything. `None` for constraints without a scalar value.
    ///
    /// An angle is reported from `l1` to `l2` (from the tangent at `a` to the
    /// tangent at `b`) in `(-π, π]`.
    pub fn measure(&self, params: &[f64], entities: &[Entity]) -> Option<f64> {
        let at = |p: &PointRef| DVec2::from(p.point_coords(params, entities));
        let along = |line: &EntityId| {
            let e = &entities[*line];
            pair(params, e, 2) - pair(params, e, 0)
        };
        let angle = |a: DVec2, b: DVec2| a.perp_dot(b).arc_tangent2(a.dot(b));
        let centre = |circle: &EntityId| pair(params, &entities[*circle], 0);
        let radius = |circle: &EntityId| params[entities[*circle].param(2)];
        let left_of = |p: DVec2, line: &EntityId| {
            line_distance(p - pair(params, &entities[*line], 0), along(line)).0
        };
        match self {
            Constraint::PointDistance { p1, p2, .. } => Some((at(p1) - at(p2)).length()),
            Constraint::DistanceX { p1, p2, .. } => Some(at(p1).x - at(p2).x),
            Constraint::DistanceY { p1, p2, .. } => Some(at(p1).y - at(p2).y),
            Constraint::LineLength { line: of, .. }
            | Constraint::MajorRadius { ellipse: of, .. } => Some(along(of).length()),
            Constraint::MinorRadius { ellipse, .. } => Some(params[entities[*ellipse].param(4)]),
            Constraint::Angle { l1, l2, .. } => Some(angle(along(l1), along(l2))),
            Constraint::PointAngle { a, vertex, b, .. } => {
                Some(angle(at(a) - at(vertex), at(b) - at(vertex)))
            }
            Constraint::ArcAngle { arc, .. } => {
                let e = &entities[*arc];
                let sweep = params[e.param(4)] - params[e.param(3)];
                Some(sweep.rem_euclid(std::f64::consts::TAU))
            }
            Constraint::LineAngle { line, .. } => Some(along(line).to_angle()),
            Constraint::LengthRatio { l1, l2, .. } => Some(along(l1).length() / along(l2).length()),
            Constraint::PointLineDistance { point, line, .. } => Some(left_of(at(point), line)),
            Constraint::CircleLineDistance {
                circle,
                line,
                left,
                far,
                ..
            } => {
                let r = if *far {
                    -radius(circle)
                } else {
                    radius(circle)
                };
                Some(side(*left) * left_of(centre(circle), line) - r)
            }
            Constraint::PointCircleDistance {
                point, circle, far, ..
            } => {
                let r = if *far {
                    -radius(circle)
                } else {
                    radius(circle)
                };
                Some((at(point) - centre(circle)).length() - r)
            }
            Constraint::CircleCircleDistance {
                c1,
                c2,
                external,
                far1,
                far2,
                ..
            } => {
                let apart = (centre(c2) - centre(c1)).length();
                let (r1, r2) = (radius(c1), radius(c2));
                Some(if *far1 || *far2 {
                    let ([a1, a2], sign) = circle_sides(*external, [*far1, *far2], r1, r2);
                    sign * (apart + a2 * r2 - a1 * r1)
                } else if *external {
                    apart - (r1 + r2)
                } else {
                    (r1 - r2).abs() - apart
                })
            }
            Constraint::AngleAt { a, b, .. } => Some(angle(
                curve::jet_at(*a, params, entities).d1,
                curve::jet_at(*b, params, entities).d1,
            )),
            // How many times the handle the derivative is, along it.
            Constraint::DerivativeAt {
                at: point,
                from,
                to,
                ..
            } => {
                let handle = at(to) - at(from);
                let d1 = curve::jet_at(*point, params, entities).d1;
                (handle.length_squared() > 0.0).then(|| d1.dot(handle) / handle.length_squared())
            }
            Constraint::CurveLength { from, to, .. } => {
                Some(curve::length(*from, *to, false, params, entities))
            }
            Constraint::Radius { circle, .. } => Some(radius(circle)),
            Constraint::Diameter { circle, .. } => Some(2.0 * radius(circle)),
            Constraint::VariableValue { variable, .. } => {
                Some(params[entities[*variable].param(0)])
            }
            Constraint::Offset {
                of, is, opposite, ..
            } => Some(Offset::new(*of, *is, *opposite, entities).measure(params)),
            Constraint::Copy { of, is, by } => match **by {
                By::Turn { about, .. } => {
                    Some(Copied::new(*of, *is, by, entities).turned_by(about, params))
                }
                _ => None,
            },
            _ => None,
        }
    }
}

/// What a [`Constraint::CircleCircleDistance`] measures to the far side of
/// either circle is between, of circles of radii `r1` and `r2`: of each, the
/// point on the line from the first centre to the second at `a·r` from its
/// centre along it (`a` one or minus one), and which way round along it the
/// gap is (one, or minus one). The gap is `sign · (dist + a2·r2 − a1·r1)`.
///
/// Outside one another the near sides face each other (`a1 = 1`,
/// `a2 = −1`), and the gap runs from the first to the second. One inside the
/// other (the inner one has the smaller radius), the near sides are the
/// inner circle's side away from the outer centre and the outer wall beyond
/// it (both `a` the sign of `r1 − r2`); the gap runs from the outer wall in,
/// unless the outer circle is measured to the wall opposite. The far side of
/// a circle turns its `a` round.
fn circle_sides(external: bool, far: [bool; 2], r1: f64, r2: f64) -> ([f64; 2], f64) {
    let turn = |a: f64, far: bool| if far { -a } else { a };
    if external {
        ([turn(1.0, far[0]), turn(-1.0, far[1])], 1.0)
    } else {
        let k = if r1 >= r2 { 1.0 } else { -1.0 };
        let outer_far = if k > 0.0 { far[0] } else { far[1] };
        (
            [turn(k, far[0]), turn(k, far[1])],
            if outer_far { 1.0 } else { -1.0 },
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::EntityKind;
    use crate::numerics::numerical_jacobian_into;

    /// A derived point has no coordinates of its own to eliminate: taking
    /// those it falls back to (a centre, a line's start) for it would put
    /// the other point there. A solve recovers from that by a second one
    /// over every parameter, so only its cost would show it.
    #[test]
    fn a_derived_point_is_no_alias() {
        let entities = [
            Entity::new(EntityKind::Point, 0),
            Entity::new(EntityKind::Arc, 2),
            Entity::contact(1, 7),
            Entity::new(EntityKind::EllipseArc, 8),
            Entity::new(EntityKind::Spline, 15),
            Entity::new(EntityKind::Spline, 23),
        ];
        // One that starts and ends at control points, and one that does not.
        let mut entities = entities;
        let clamped = crate::Spline::clamped(3, 4);
        let knots = (0..8).map(f64::from).collect();
        entities[5].spline = Some(Box::new(crate::Spline {
            knots,
            ..clamped.clone()
        }));
        entities[4].spline = Some(Box::new(clamped));
        let stored = PointRef::Point(0);
        for derived in [
            PointRef::ArcStart(1),
            PointRef::ArcEnd(1),
            PointRef::OnCurve(2),
            PointRef::ArcStart(3),
            PointRef::MinorEnd(3),
            PointRef::SplineStart(5),
            PointRef::SplineEnd(5),
        ] {
            for (a, b) in [(stored, derived), (derived, stored)] {
                for c in [
                    Constraint::Coincident(a, b),
                    Constraint::distance_x(a, b, 1.0),
                    Constraint::distance_y(a, b, 1.0),
                ] {
                    for row in 0..c.equation_count(&entities) {
                        assert!(c.alias(row, &entities).is_none(), "{c:?} row {row}");
                    }
                }
            }
            for c in [
                Constraint::HorizontalPoints(derived, stored),
                Constraint::VerticalPoints(stored, derived),
            ] {
                assert!(c.alias(0, &entities).is_none(), "{c:?}");
            }
            let fixed = Constraint::fix_point(derived, 0.0, 0.0);
            assert!(fixed.alias(0, &entities).is_none(), "{fixed:?}");
        }
        let control = |spline, index| PointRef::Control { spline, index };
        assert_eq!(PointRef::SplineStart(4).stored(&entities), Some((15, 16)));
        assert_eq!(PointRef::SplineEnd(4).stored(&entities), Some((21, 22)));
        assert_eq!(control(5, 2).stored(&entities), Some((27, 28)));
        for at in [
            PointRef::Center(1),
            PointRef::MajorEnd(3),
            PointRef::SplineEnd(4),
            control(5, 1),
        ] {
            let c = Constraint::Coincident(stored, at);
            assert!(c.alias(0, &entities).is_some(), "{c:?}");
        }
    }

    /// The generic M1.2-style lockstep gate (solver roadmap M2.1): EVERY
    /// constraint variant's analytic Jacobian must match central finite
    /// differences of its residuals, across deterministic sample
    /// configurations. A variant added without derivatives — or with a
    /// derivative that drifts from its residual — fails here.
    #[test]
    fn analytic_jacobian_matches_finite_difference() {
        // Entity layout: points 0-2, lines 3-4, circles 5-6, arcs 7-8,
        // contacts 9-11 on line 3, circle 5 and arc 8, ellipse 12 and
        // elliptical arc 13 with contacts 14 and 15, lines 16 and 17,
        // spline 18 with contact 19, variable 20; arcs of a hyperbola 21
        // and a parabola 22 with contacts 23 and 24, another of each 25
        // and 26, an ellipse 27 whose minor radius is the larger.
        let mut entities: Vec<Entity> = vec![
            Entity::new(EntityKind::Point, 0),   // params 0-1
            Entity::new(EntityKind::Point, 2),   // params 2-3
            Entity::new(EntityKind::Point, 4),   // params 4-5
            Entity::new(EntityKind::Line, 6),    // params 6-9
            Entity::new(EntityKind::Line, 10),   // params 10-13
            Entity::new(EntityKind::Circle, 14), // params 14-16
            Entity::new(EntityKind::Circle, 17), // params 17-19
            Entity::new(EntityKind::Arc, 20),    // params 20-24
            Entity::new(EntityKind::Arc, 25),    // params 25-29
            Entity::contact(3, 30),
            Entity::contact(5, 31),
            Entity::contact(8, 32),
            Entity::new(EntityKind::Ellipse, 33), // params 33-37
            Entity::new(EntityKind::EllipseArc, 38), // params 38-44
            Entity::contact(12, 45),
            Entity::contact(13, 46),
            Entity::new(EntityKind::Line, 47),   // params 47-50
            Entity::new(EntityKind::Line, 51),   // params 51-54
            Entity::new(EntityKind::Spline, 55), // params 55-66
            Entity::contact(18, 67),
            Entity::new(EntityKind::Variable, 68),
            Entity::new(EntityKind::HyperbolaArc, 69), // params 69-75
            Entity::new(EntityKind::ParabolaArc, 76),  // params 76-81
            Entity::contact(21, 82),
            Entity::contact(22, 83),
            Entity::new(EntityKind::HyperbolaArc, 84), // params 84-90
            Entity::new(EntityKind::ParabolaArc, 91),  // params 91-96
            Entity::new(EntityKind::Ellipse, 97),      // params 97-101
        ];
        entities[18].spline = Some(Box::new(crate::Spline {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 4.0, 4.0, 4.0, 4.0],
            weights: vec![1.0, 0.8, 1.5, 1.0, 2.0, 1.0],
        }));
        let n_params = 102;

        // Deterministic sample configurations (non-degenerate: no zero
        // lengths, no point-on-circle, no coincident points — the FD
        // comparison is meaningless at kinks).
        let samples: Vec<Vec<f64>> = (0..3)
            .map(|s| {
                let t = s as f64;
                vec![
                    1.0 + 0.3 * t,
                    2.0 - 0.2 * t, // p0
                    -1.0 + 0.4 * t,
                    3.0 + 0.1 * t, // p1
                    2.5 - 0.3 * t,
                    -2.0 + 0.5 * t, // p2
                    0.5 + 0.2 * t,
                    0.5,
                    4.0,
                    2.0 - 0.3 * t, // line 3
                    -3.0,
                    -1.0 + 0.4 * t,
                    1.0,
                    -2.5, // line 4
                    0.5 + 0.1 * t,
                    -1.0,
                    1.5, // circle 5
                    2.0,
                    2.0 + 0.2 * t,
                    2.5, // circle 6
                    1.0,
                    1.0,
                    2.0,
                    0.2,
                    2.4, // arc 7
                    -1.0 + 0.2 * t,
                    0.5,
                    3.0,
                    3.5,
                    5.9,           // arc 8
                    0.3 + 0.5 * t, // contact 9
                    0.8 - 1.1 * t, // contact 10
                    4.1 + 0.2 * t, // contact 11
                    0.4,
                    -0.6 + 0.2 * t,
                    3.1,
                    0.9,
                    1.4 + 0.3 * t, // ellipse 12
                    -1.5,
                    0.2,
                    -2.3 + 0.3 * t,
                    2.2,
                    2.9,
                    0.4,
                    2.1 + 0.3 * t, // elliptical arc 13
                    1.2 - 0.7 * t, // contact 14
                    -0.5 + t,      // contact 15
                    1.0,
                    0.3 - 0.4 * t,
                    -0.5,
                    2.6, // line 16
                    -2.0 + 0.3 * t,
                    0.1,
                    0.4,
                    -1.9, // line 17
                    -4.0,
                    0.2,
                    -2.9 + 0.3 * t,
                    2.1,
                    -0.7,
                    2.4,
                    0.9,
                    -1.0 - 0.4 * t,
                    2.8,
                    -1.2,
                    4.0,
                    1.1,           // spline 18
                    0.6 + 1.3 * t, // contact 19, a piece on each time
                    2.0 - 0.4 * t, // variable 20
                    0.3,
                    -0.2 + 0.1 * t,
                    2.1,
                    0.9 - 0.3 * t,
                    1.4 + 0.2 * t,
                    -0.8,
                    1.1 + 0.2 * t, // hyperbola 21
                    -1.0 + 0.2 * t,
                    0.5,
                    -0.6,
                    1.3 - 0.2 * t,
                    -1.5,
                    1.2,            // parabola 22
                    0.4 - 0.5 * t,  // contact 23
                    -0.7 + 0.6 * t, // contact 24
                    -0.5,
                    1.0,
                    -2.2 + 0.3 * t,
                    1.6,
                    0.8,
                    -1.0,
                    0.6, // hyperbola 25
                    2.0,
                    -1.0 + 0.2 * t,
                    2.9,
                    -0.4,
                    -0.9,
                    1.4, // parabola 26
                    -0.5 + 0.1 * t,
                    0.6,
                    0.7,
                    1.8 - 0.2 * t,
                    -2.4, // ellipse 27, its minor radius the larger
                ]
            })
            .collect();

        let variants: Vec<(&str, Constraint)> = vec![
            (
                "Coincident",
                Constraint::Coincident(PointRef::Point(0), PointRef::Point(1)),
            ),
            (
                "Fixed",
                Constraint::Fixed {
                    point: PointRef::Point(2),
                    x: 1.0,
                    y: 1.0,
                },
            ),
            (
                "PointDistance",
                Constraint::PointDistance {
                    p1: PointRef::Point(0),
                    p2: PointRef::LineEnd(3),
                    distance: 4.0,
                },
            ),
            (
                "DistanceX",
                Constraint::DistanceX {
                    p1: PointRef::Center(5),
                    p2: PointRef::Point(1),
                    distance: 2.0,
                },
            ),
            (
                "DistanceY",
                Constraint::DistanceY {
                    p1: PointRef::LineStart(4),
                    p2: PointRef::Center(6),
                    distance: 3.0,
                },
            ),
            (
                "LineLength",
                Constraint::LineLength {
                    line: 3,
                    length: 4.0,
                },
            ),
            ("Horizontal", Constraint::Horizontal(3)),
            ("Vertical", Constraint::Vertical(4)),
            ("Parallel", Constraint::Parallel(3, 4)),
            ("Perpendicular", Constraint::Perpendicular(3, 4)),
            ("EqualLength", Constraint::EqualLength(3, 4)),
            (
                "Angle",
                Constraint::Angle {
                    l1: 3,
                    l2: 4,
                    angle_rad: 0.7,
                },
            ),
            ("EqualRadius", Constraint::EqualRadius(5, 6)),
            (
                "Radius",
                Constraint::Radius {
                    circle: 5,
                    radius: 1.5,
                },
            ),
            (
                "PointOnCircle",
                Constraint::PointOnCircle {
                    point: PointRef::Point(2),
                    circle: 5,
                },
            ),
            (
                "PointOnLine",
                Constraint::PointOnLine {
                    point: PointRef::Point(2),
                    line: 3,
                },
            ),
            ("Tangent", Constraint::Tangent { circle: 5, line: 3 }),
            (
                "CircleCircleTangent-ext",
                Constraint::CircleCircleTangent {
                    c1: 5,
                    c2: 6,
                    external: true,
                },
            ),
            (
                "CircleCircleTangent-int",
                Constraint::CircleCircleTangent {
                    c1: 5,
                    c2: 6,
                    external: false,
                },
            ),
            (
                "ArcArcTangent",
                Constraint::ArcArcTangent {
                    a1: 7,
                    a2: 8,
                    external: false,
                },
            ),
            (
                "Symmetric",
                Constraint::Symmetric {
                    p1: PointRef::Point(0),
                    p2: PointRef::Point(1),
                    line: 3,
                },
            ),
            (
                "SymmetricPoint",
                Constraint::SymmetricPoint {
                    p1: PointRef::Point(0),
                    p2: PointRef::Center(5),
                    about: PointRef::Point(1),
                },
            ),
            ("Concentric", Constraint::Concentric(5, 6)),
            (
                "Midpoint",
                Constraint::Midpoint {
                    point: PointRef::Point(2),
                    line: 4,
                },
            ),
            (
                "Diameter",
                Constraint::Diameter {
                    circle: 6,
                    diameter: 5.0,
                },
            ),
            (
                "Coincident-contacts",
                Constraint::Coincident(PointRef::OnCurve(9), PointRef::OnCurve(10)),
            ),
            (
                "PointDistance-contact",
                Constraint::PointDistance {
                    p1: PointRef::OnCurve(11),
                    p2: PointRef::Center(8),
                    distance: 2.0,
                },
            ),
            (
                "PointOnLine-contact",
                Constraint::PointOnLine {
                    point: PointRef::OnCurve(10),
                    line: 4,
                },
            ),
            (
                "PointOnLine-contact-of-that-line",
                Constraint::PointOnLine {
                    point: PointRef::OnCurve(9),
                    line: 3,
                },
            ),
            (
                "Symmetric-contacts",
                Constraint::Symmetric {
                    p1: PointRef::OnCurve(10),
                    p2: PointRef::OnCurve(11),
                    line: 3,
                },
            ),
            (
                "TangentAt-contact-line",
                Constraint::TangentAt {
                    a: PointRef::OnCurve(10),
                    b: PointRef::LineEnd(4),
                },
            ),
            (
                "TangentAt-arc-ends",
                Constraint::TangentAt {
                    a: PointRef::ArcEnd(7),
                    b: PointRef::ArcStart(8),
                },
            ),
            (
                "TangentAt-one-arc",
                Constraint::TangentAt {
                    a: PointRef::OnCurve(11),
                    b: PointRef::ArcStart(8),
                },
            ),
            (
                "NormalAt-contacts",
                Constraint::NormalAt {
                    a: PointRef::OnCurve(9),
                    b: PointRef::OnCurve(11),
                },
            ),
            (
                "AngleAt",
                Constraint::AngleAt {
                    a: PointRef::LineStart(3),
                    b: PointRef::OnCurve(10),
                    angle_rad: 0.7,
                },
            ),
            (
                "MajorRadius",
                Constraint::MajorRadius {
                    ellipse: 12,
                    radius: 2.0,
                },
            ),
            (
                "MinorRadius",
                Constraint::MinorRadius {
                    ellipse: 13,
                    radius: 2.0,
                },
            ),
            ("EqualMajorRadius", Constraint::EqualMajorRadius(12, 13)),
            ("EqualMinorRadius", Constraint::EqualMinorRadius(13, 12)),
            ("Concentric-ellipse", Constraint::Concentric(12, 5)),
            (
                "Coincident-axis-ends",
                Constraint::Coincident(PointRef::MinorEnd(12), PointRef::MajorEnd(13)),
            ),
            (
                "PointDistance-ellipse-contact",
                Constraint::PointDistance {
                    p1: PointRef::OnCurve(14),
                    p2: PointRef::ArcStart(13),
                    distance: 2.0,
                },
            ),
            (
                "TangentAt-ellipses",
                Constraint::TangentAt {
                    a: PointRef::OnCurve(14),
                    b: PointRef::OnCurve(15),
                },
            ),
            (
                "NormalAt-axis-ends",
                Constraint::NormalAt {
                    a: PointRef::MajorEnd(12),
                    b: PointRef::MinorEnd(13),
                },
            ),
            (
                "AngleAt-ellipse-arc-end",
                Constraint::AngleAt {
                    a: PointRef::ArcEnd(13),
                    b: PointRef::LineEnd(4),
                    angle_rad: 0.4,
                },
            ),
            (
                "PointLineDistance",
                Constraint::PointLineDistance {
                    point: PointRef::Point(1),
                    line: 3,
                    distance: -0.5,
                },
            ),
            (
                "PointLineDistance-contact",
                Constraint::PointLineDistance {
                    point: PointRef::OnCurve(14),
                    line: 4,
                    distance: 0.5,
                },
            ),
            (
                "PointCircleDistance",
                Constraint::PointCircleDistance {
                    point: PointRef::ArcEnd(7),
                    circle: 6,
                    distance: 0.5,
                    far: false,
                },
            ),
            (
                "CircleLineDistance-left",
                Constraint::CircleLineDistance {
                    circle: 6,
                    line: 4,
                    left: true,
                    distance: 0.5,
                    far: false,
                },
            ),
            (
                "CircleLineDistance-right",
                Constraint::CircleLineDistance {
                    circle: 8,
                    line: 3,
                    left: false,
                    distance: 0.5,
                    far: false,
                },
            ),
            (
                "CircleCircleDistance-ext",
                Constraint::CircleCircleDistance {
                    c1: 5,
                    c2: 8,
                    external: true,
                    distance: 0.5,
                    far1: false,
                    far2: false,
                },
            ),
            (
                "CircleCircleDistance-int",
                Constraint::CircleCircleDistance {
                    c1: 5,
                    c2: 6,
                    external: false,
                    distance: 0.5,
                    far1: false,
                    far2: false,
                },
            ),
            (
                "PointCircleDistance-far",
                Constraint::PointCircleDistance {
                    point: PointRef::ArcEnd(7),
                    circle: 6,
                    distance: 0.5,
                    far: true,
                },
            ),
            (
                "CircleLineDistance-far",
                Constraint::CircleLineDistance {
                    circle: 6,
                    line: 4,
                    left: true,
                    distance: 0.5,
                    far: true,
                },
            ),
            (
                "CircleCircleDistance-ext-far1",
                Constraint::CircleCircleDistance {
                    c1: 5,
                    c2: 8,
                    external: true,
                    distance: 0.5,
                    far1: true,
                    far2: false,
                },
            ),
            (
                "CircleCircleDistance-ext-far-both",
                Constraint::CircleCircleDistance {
                    c1: 5,
                    c2: 8,
                    external: true,
                    distance: 0.5,
                    far1: true,
                    far2: true,
                },
            ),
            (
                "CircleCircleDistance-int-far1",
                Constraint::CircleCircleDistance {
                    c1: 5,
                    c2: 6,
                    external: false,
                    distance: 0.5,
                    far1: true,
                    far2: false,
                },
            ),
            (
                "CircleCircleDistance-int-far2",
                Constraint::CircleCircleDistance {
                    c1: 5,
                    c2: 6,
                    external: false,
                    distance: 0.5,
                    far1: false,
                    far2: true,
                },
            ),
            (
                "HorizontalPoints",
                Constraint::HorizontalPoints(PointRef::Point(0), PointRef::ArcStart(7)),
            ),
            (
                "VerticalPoints",
                Constraint::VerticalPoints(PointRef::OnCurve(10), PointRef::Center(6)),
            ),
            (
                "LineAngle",
                Constraint::LineAngle {
                    line: 4,
                    angle_rad: 0.7,
                },
            ),
            (
                "PointAngle",
                Constraint::PointAngle {
                    a: PointRef::Point(1),
                    vertex: PointRef::Point(0),
                    b: PointRef::LineEnd(3),
                    angle_rad: 1.1,
                },
            ),
            (
                "PointAngle derived",
                Constraint::PointAngle {
                    a: PointRef::ArcStart(7),
                    vertex: PointRef::OnCurve(10),
                    b: PointRef::ArcEnd(8),
                    angle_rad: -2.4,
                },
            ),
            (
                "ArcAngle",
                Constraint::ArcAngle {
                    arc: 8,
                    angle_rad: 2.0,
                },
            ),
            (
                "LengthRatio",
                Constraint::LengthRatio {
                    l1: 3,
                    l2: 4,
                    ratio: 1.7,
                },
            ),
            ("Collinear", Constraint::Collinear(3, 4)),
            (
                "EqualAngle",
                Constraint::EqualAngle {
                    l1: 3,
                    l2: 4,
                    l3: 16,
                    l4: 17,
                },
            ),
            (
                "EqualAngle-bisector",
                Constraint::EqualAngle {
                    l1: 3,
                    l2: 16,
                    l3: 16,
                    l4: 4,
                },
            ),
            (
                "Midpoint-arc",
                Constraint::Midpoint {
                    point: PointRef::Point(2),
                    line: 8,
                },
            ),
            (
                "PointDistance-control",
                Constraint::PointDistance {
                    p1: PointRef::Control {
                        spline: 18,
                        index: 2,
                    },
                    p2: PointRef::OnCurve(19),
                    distance: 2.0,
                },
            ),
            (
                "Coincident-spline",
                Constraint::Coincident(PointRef::OnCurve(19), PointRef::SplineEnd(18)),
            ),
            (
                "TangentAt-spline",
                Constraint::TangentAt {
                    a: PointRef::OnCurve(19),
                    b: PointRef::LineStart(4),
                },
            ),
            (
                "AngleAt-spline-start",
                Constraint::AngleAt {
                    a: PointRef::SplineStart(18),
                    b: PointRef::OnCurve(10),
                    angle_rad: 0.7,
                },
            ),
            (
                "EqualCurvatureAt-spline-circle",
                Constraint::EqualCurvatureAt {
                    a: PointRef::OnCurve(19),
                    b: PointRef::OnCurve(10),
                },
            ),
            (
                "EqualCurvatureAt-ellipse-spline",
                Constraint::EqualCurvatureAt {
                    a: PointRef::OnCurve(14),
                    b: PointRef::SplineEnd(18),
                },
            ),
            (
                "EqualCurvatureAt-line-spline",
                Constraint::EqualCurvatureAt {
                    a: PointRef::LineEnd(3),
                    b: PointRef::SplineStart(18),
                },
            ),
            (
                "EqualCurvatureAt-one-spline",
                Constraint::EqualCurvatureAt {
                    a: PointRef::SplineStart(18),
                    b: PointRef::OnCurve(19),
                },
            ),
            (
                "CurveLength-spline",
                Constraint::CurveLength {
                    from: PointRef::OnCurve(19),
                    to: PointRef::SplineEnd(18),
                    length: 2.0,
                },
            ),
            (
                "CurveLength-spline-back",
                Constraint::CurveLength {
                    from: PointRef::OnCurve(19),
                    to: PointRef::SplineStart(18),
                    length: -2.0,
                },
            ),
            (
                "VariableValue",
                Constraint::VariableValue {
                    variable: 20,
                    value: 1.5,
                },
            ),
            ("BetweenEnds-line", Constraint::BetweenEnds(9)),
            ("BetweenEnds-arc", Constraint::BetweenEnds(11)),
            ("BetweenEnds-ellipse-arc", Constraint::BetweenEnds(15)),
            ("BetweenEnds-spline", Constraint::BetweenEnds(19)),
            (
                "CurveLength-arc",
                Constraint::CurveLength {
                    from: PointRef::ArcStart(8),
                    to: PointRef::ArcEnd(8),
                    length: 2.0,
                },
            ),
            (
                "CurveLength-line-contact",
                Constraint::CurveLength {
                    from: PointRef::OnCurve(9),
                    to: PointRef::LineEnd(3),
                    length: 2.0,
                },
            ),
            (
                "CurveLength-ellipse-contact",
                Constraint::CurveLength {
                    from: PointRef::MinorEnd(12),
                    to: PointRef::OnCurve(14),
                    length: 2.0,
                },
            ),
            (
                "CurveLength-ellipse-arc",
                Constraint::CurveLength {
                    from: PointRef::OnCurve(15),
                    to: PointRef::ArcEnd(13),
                    length: 2.0,
                },
            ),
            (
                "Coincident-ellipse-focus",
                Constraint::Coincident(PointRef::Focus(12), PointRef::Point(1)),
            ),
            (
                "PointDistance-ellipse-arc-focus",
                Constraint::point_distance(PointRef::Focus(13), PointRef::Point(2), 1.0),
            ),
            (
                "Coincident-focus-on-the-minor-axis",
                Constraint::Coincident(PointRef::Focus(27), PointRef::Point(0)),
            ),
            (
                "Coincident-hyperbola-focus",
                Constraint::Coincident(PointRef::Focus(21), PointRef::Point(0)),
            ),
            (
                "Coincident-hyperbola-minor-end",
                Constraint::Coincident(PointRef::MinorEnd(21), PointRef::Point(2)),
            ),
            (
                "PointDistance-parabola-vertex-focus",
                Constraint::point_distance(PointRef::Vertex(22), PointRef::Focus(22), 2.0),
            ),
            (
                "Coincident-on-hyperbola",
                Constraint::Coincident(PointRef::OnCurve(23), PointRef::Point(1)),
            ),
            (
                "Coincident-on-parabola",
                Constraint::Coincident(PointRef::OnCurve(24), PointRef::Point(2)),
            ),
            (
                "TangentAt-hyperbola-line",
                Constraint::TangentAt {
                    a: PointRef::OnCurve(23),
                    b: PointRef::LineStart(3),
                },
            ),
            (
                "TangentAt-parabola-hyperbola-ends",
                Constraint::TangentAt {
                    a: PointRef::ArcStart(22),
                    b: PointRef::ArcEnd(21),
                },
            ),
            (
                "EqualCurvatureAt-conics",
                Constraint::EqualCurvatureAt {
                    a: PointRef::OnCurve(23),
                    b: PointRef::OnCurve(24),
                },
            ),
            (
                "EqualCurvatureRateAt-spline-circle",
                Constraint::EqualCurvatureRateAt {
                    a: PointRef::OnCurve(19),
                    b: PointRef::OnCurve(10),
                },
            ),
            (
                "EqualCurvatureRateAt-ellipse-spline",
                Constraint::EqualCurvatureRateAt {
                    a: PointRef::OnCurve(14),
                    b: PointRef::SplineEnd(18),
                },
            ),
            (
                "EqualCurvatureRateAt-line-spline",
                Constraint::EqualCurvatureRateAt {
                    a: PointRef::LineEnd(3),
                    b: PointRef::SplineStart(18),
                },
            ),
            (
                "EqualCurvatureRateAt-one-spline",
                Constraint::EqualCurvatureRateAt {
                    a: PointRef::SplineStart(18),
                    b: PointRef::OnCurve(19),
                },
            ),
            (
                "EqualCurvatureRateAt-conics",
                Constraint::EqualCurvatureRateAt {
                    a: PointRef::OnCurve(23),
                    b: PointRef::OnCurve(24),
                },
            ),
            (
                "EqualCurvatureRateAt-arc-ends",
                Constraint::EqualCurvatureRateAt {
                    a: PointRef::ArcStart(13),
                    b: PointRef::ArcEnd(22),
                },
            ),
            (
                "EqualCurvatureRateAt-hyperbola-ellipse",
                Constraint::EqualCurvatureRateAt {
                    a: PointRef::ArcEnd(21),
                    b: PointRef::OnCurve(15),
                },
            ),
            (
                "MajorRadius-hyperbola",
                Constraint::MajorRadius {
                    ellipse: 21,
                    radius: 2.0,
                },
            ),
            (
                "MinorRadius-hyperbola",
                Constraint::MinorRadius {
                    ellipse: 25,
                    radius: 1.0,
                },
            ),
            (
                "EqualMajorRadius-hyperbolas",
                Constraint::EqualMajorRadius(21, 25),
            ),
            (
                "EqualMinorRadius-hyperbola-ellipse",
                Constraint::EqualMinorRadius(21, 12),
            ),
            ("EqualFocalLength", Constraint::EqualFocalLength(22, 26)),
            (
                "Centroid",
                Constraint::Centroid {
                    point: PointRef::Point(0),
                    of: vec![PointRef::Point(1), PointRef::Point(2), PointRef::Focus(21)],
                    weights: vec![1.0, 2.0, 0.5],
                },
            ),
            (
                "Centroid-unweighted",
                Constraint::Centroid {
                    point: PointRef::OnCurve(23),
                    of: vec![PointRef::LineStart(3), PointRef::OnCurve(24)],
                    weights: Vec::new(),
                },
            ),
            (
                "CurveLength-hyperbola",
                Constraint::CurveLength {
                    from: PointRef::ArcStart(21),
                    to: PointRef::ArcEnd(21),
                    length: 3.0,
                },
            ),
            (
                "CurveLength-parabola",
                Constraint::CurveLength {
                    from: PointRef::OnCurve(24),
                    to: PointRef::ArcEnd(22),
                    length: 3.0,
                },
            ),
        ];

        for params in &samples {
            for (name, c) in &variants {
                let n_eq = c.equation_count(&entities);
                // A dimension can be read, and holds at what it reads.
                assert_eq!(
                    c.value().is_some(),
                    c.measure(params, &entities).is_some(),
                    "{name}"
                );
                if let Some(measured) = c.measure(params, &entities) {
                    let mut met = c.clone();
                    assert!(met.set_value(measured) && met.value() == Some(measured));
                    let mut out = [1.0];
                    met.residuals(params, &entities, &mut out);
                    assert!(out[0].abs() < 1e-12, "{name}: {} at {measured}", out[0]);
                }
                // How the residual goes with the value.
                let value = c.value().unwrap_or(0.0);
                let residual = |v: f64| {
                    let mut at = c.clone();
                    let mut out = [0.0; 2];
                    let has_value = at.set_value(v);
                    at.residuals(params, &entities, &mut out[..c.equation_count(&entities)]);
                    out[0] * f64::from(u8::from(has_value))
                };
                let h = 1.0e-6 * value.abs().max(1.0);
                let slope = (residual(value + h) - residual(value - h)) / (2.0 * h);
                let analytic = c.value_slope(0, params, &entities);
                assert!(
                    (analytic - slope).abs() < 1e-7,
                    "{name}: {analytic}, {slope}"
                );
                let mut analytic = vec![Vec::new(); n_eq];
                c.jacobian(params, &entities, &mut analytic);

                // Dense analytic for comparison.
                let mut ja = vec![vec![0.0_f64; n_params]; n_eq];
                for (r, entries) in analytic.iter().enumerate() {
                    assert!(
                        !entries.is_empty() || n_eq == 0,
                        "{name}: row {r} left empty by the analytic jacobian"
                    );
                    for &(p, v) in entries {
                        ja[r][p] += v;
                    }
                }

                // Finite differences of the residuals.
                let free: Vec<usize> = (0..n_params).collect();
                let mut eval = |p: &[f64], out: &mut [f64]| {
                    c.residuals(p, &entities, out);
                };
                let mut jfd = vec![vec![0.0_f64; n_params]; n_eq];
                numerical_jacobian_into(params, &free, n_eq, &mut eval, &mut jfd);

                for (r, (ra, rf)) in ja.iter().zip(jfd.iter()).enumerate() {
                    for (p, (va, vf)) in ra.iter().zip(rf.iter()).enumerate() {
                        assert!(
                            (va - vf).abs() <= 1.0e-5 * (1.0 + vf.abs()),
                            "{name}: analytic row {r} d/param {p} = {va} vs fd {vf} (sample params {params:?})"
                        );
                    }
                }
            }
        }
    }
}
