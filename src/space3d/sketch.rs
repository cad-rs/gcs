//! 3D parametric sketch — container for space entities and constraints.
//!
//! Analogous to the 2D [`crate::Sketch`] but operates in 3D space with the
//! entity kinds of [`SpaceEntityKind`]: points, lines, planes, spheres,
//! cylinders, circles, arcs and Bezier splines.

use crate::edit::{ConstraintState, SketchError};
use crate::expression::Expr;
use crate::limits::Range;
use crate::names::{NameError, Names};
use crate::numerics::{SolveOptions, SolveResult};
use crate::space3d::constraint::SpaceConstraint;
use crate::space3d::copies::SpaceBy;
use crate::space3d::entity::{
    SpaceEntity, SpaceEntityId, SpaceEntityKind, SpaceFrame3, SpacePointRef,
};
use crate::space3d::solver::SpaceEquations;
use crate::space3d::workplane::{Slot, Workplane, WorkplaneId};
use crate::system::{self, Parts, PlanCache};
use crate::{DragFrame, EntityId, PointRef, Sketch};
use std::sync::Arc;

/// A defect found by [`SpaceSketch::validate`].
pub type SpaceSketchError = SketchError<SpaceEntityKind>;

/// Detailed DOF analysis result for 3D sketches.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub struct SpaceDofReport {
    /// Number of free (non-fixed) parameters.
    pub free_params: usize,
    /// Total number of constraint equations.
    pub equations: usize,
    /// Rank of the constraint Jacobian over the free parameters at the
    /// current configuration.
    #[cfg_attr(feature = "serde", serde(default))]
    pub rank: usize,
    /// True degrees of freedom = effective free parameters − rank (the
    /// representation gauge of planes and cylinders is discounted).
    pub dof: i64,
    /// Count-based estimate = `free_params − equations`.
    #[cfg_attr(feature = "serde", serde(default))]
    pub structural_dof: i64,
    /// Indices of free parameters in the sketch's parameter vector.
    pub free_param_indices: Vec<usize>,
}

/// A 3D geometric constraint sketch.
///
/// Holds a flat parameter vector and a list of 3D entities and constraints,
/// and the workplanes with a 2D sketch on each (see
/// [`crate::space3d::workplane`]). Call [`SpaceSketch::solve`] to run the
/// Newton-Raphson solver.
///
/// Entity ids and constraint indices are stable: removing something leaves
/// its slot behind instead of shifting what comes after it. Edit through
/// the methods ([`SpaceSketch::add_constraint`],
/// [`SpaceSketch::remove_constraint`], [`SpaceSketch::remove_entity`], …);
/// pushing into or deleting from the public lists directly goes unnoticed
/// by [`SpaceSketch::topology_revision`], and deleting from them shifts
/// indices.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub struct SpaceSketch {
    /// Flat parameter vector shared by all entities.
    pub params: Vec<f64>,
    /// Entity metadata.
    pub entities: Vec<SpaceEntity>,
    /// Constraint slots, including suppressed and removed ones (see
    /// [`SpaceSketch::constraint_state`]).
    pub constraints: Vec<SpaceConstraint>,
    pub(crate) fixed: Vec<bool>,
    /// The state of each constraint slot (a missing entry means active).
    #[cfg_attr(feature = "serde", serde(default))]
    states: Vec<ConstraintState>,
    /// Per constraint slot: its priority level (see
    /// [`SpaceSketch::set_constraint_priority`]). A missing entry is level 0,
    /// a constraint that has to be satisfied.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    priorities: Vec<u16>,
    /// Per constraint slot: the range its dimension is to stay in, if it is
    /// a limit (see [`SpaceSketch::set_constraint_limits`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub(crate) ranges: Vec<Option<Range>>,
    /// Per constraint slot: the expression that is its dimension's value, if
    /// it has one (see [`SpaceSketch::set_constraint_expression`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub(crate) expressions: Vec<Option<Expr>>,
    /// Per entity: removed (a missing entry means present).
    #[cfg_attr(feature = "serde", serde(default))]
    removed: Vec<bool>,
    /// See [`SpaceSketch::topology_revision`].
    #[cfg_attr(feature = "serde", serde(default))]
    revision: u64,
    /// Per dimension slot a host has changed since the last solve that
    /// arrived: the value that solve met (see [`crate::jump`]). What a
    /// solve that cannot reach the new value walks from. Stored with the
    /// sketch, so that one read back goes on as this one would.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub(crate) pending: Vec<(usize, f64)>,
    /// The workplanes, each with a 2D sketch on it (see
    /// [`crate::space3d::workplane`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub(crate) workplanes: Vec<Workplane>,
    /// What the host calls its entities and constraints (see
    /// [`SpaceSketch::set_entity_name`]); those of a workplane are of its
    /// sketch.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Names::is_empty")
    )]
    names: Names,
    /// The drag running on this sketch, if one is (see
    /// [`SpaceSketch::begin_drag`]): over by the time a sketch is written out.
    #[cfg_attr(feature = "serde", serde(skip))]
    drag: Option<crate::drag::Session>,
    /// How many drags have been begun: the session a [`SpaceDrag`] names.
    #[cfg_attr(feature = "serde", serde(skip))]
    drags: u64,
    /// What the last solve kept of the structure (see [`PlanCache`]).
    #[cfg_attr(feature = "serde", serde(skip))]
    plans: PlanCache,
}

/// A drag of a 3D sketch that is running ([`SpaceSketch::begin_drag`]): what
/// [`SpaceSketch::drag_to`] and [`SpaceSketch::end_drag`] take, as a
/// [`crate::Drag`] is of a 2D sketch. It borrows nothing; beginning another
/// drag makes it stale, and a frame asked for with it moves nothing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpaceDrag {
    id: u64,
    handles: Vec<SpacePointRef>,
    budget: Option<usize>,
}

impl SpaceDrag {
    /// The points it moves, in the order their cursors are given.
    pub fn handles(&self) -> &[SpacePointRef] {
        &self.handles
    }

    /// The same drag, each frame given a budget of `iterations` Newton
    /// iterations, as [`crate::Drag::within`] has it.
    pub fn within(mut self, iterations: usize) -> SpaceDrag {
        self.budget = Some(iterations);
        self
    }
}

impl Default for SpaceSketch {
    fn default() -> Self {
        Self::new()
    }
}

impl crate::jump::Jumping for SpaceSketch {
    fn jump_params(&mut self) -> &mut Vec<f64> {
        &mut self.params
    }

    fn jump_pending(&mut self) -> &mut Vec<(usize, f64)> {
        &mut self.pending
    }

    fn jump_value(&self, slot: usize) -> Option<f64> {
        self.constraints.get(slot)?.value()
    }

    fn jump_set_value(&mut self, slot: usize, value: f64) -> bool {
        self.constraints[slot].set_value(value)
    }

    /// No 3D branch witness reads its constraint's value (the angles of
    /// this family have no side to watch), so `met` is not needed.
    fn jump_solve(&mut self, options: &SolveOptions, _met: &[(usize, f64)]) -> SolveResult {
        self.solve_all(options)
    }

    fn jump_residual(&self) -> f64 {
        system::residual_rms(&self.equations(), &self.params)
    }

    /// (With workplanes the derivatives are of the whole, those of the 3D
    /// sketch first: what a jump of it moves.)
    fn jump_first_order(&self, before: &[f64], jump: &[(usize, f64, f64)]) -> Vec<f64> {
        let mut at = self.clone();
        at.params.copy_from_slice(before);
        for &(slot, was, _) in jump {
            at.constraints[slot].set_value(was);
        }
        let mut first = crate::jump::first_order(&at.derivatives(), jump);
        first.truncate(self.params.len());
        first
    }
}

impl SpaceSketch {
    /// Create a new empty 3D sketch.
    pub fn new() -> Self {
        Self {
            params: Vec::new(),
            entities: Vec::new(),
            constraints: Vec::new(),
            fixed: Vec::new(),
            states: Vec::new(),
            priorities: Vec::new(),
            ranges: Vec::new(),
            expressions: Vec::new(),
            removed: Vec::new(),
            revision: 0,
            pending: Vec::new(),
            workplanes: Vec::new(),
            names: Names::default(),
            drag: None,
            drags: 0,
            plans: PlanCache::default(),
        }
    }

    /// Add a 3D point entity at the given coordinates.
    pub fn add_point(&mut self, x: f64, y: f64, z: f64) -> SpaceEntityId {
        self.push_entity(SpaceEntityKind::SpacePoint, &[x, y, z])
    }

    /// Add a 3D line entity from (x1,y1,z1) to (x2,y2,z2).
    pub fn add_line(
        &mut self,
        x1: f64,
        y1: f64,
        z1: f64,
        x2: f64,
        y2: f64,
        z2: f64,
    ) -> SpaceEntityId {
        self.push_entity(SpaceEntityKind::SpaceLine, &[x1, y1, z1, x2, y2, z2])
    }

    /// Add a plane entity with normal (nx,ny,nz) and distance d from origin.
    ///
    /// The `(normal, offset)` pair is stored in the fixed unit-normal
    /// representation: the normal is normalized on insertion (and the offset
    /// scaled with it), removing the redundant scale coordinate from the
    /// parameter vector. Uniform scaling leaves every constraint residual
    /// unchanged, so this does not alter the geometry.
    pub fn add_plane(&mut self, nx: f64, ny: f64, nz: f64, d: f64) -> SpaceEntityId {
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        let inv = if len > crate::numerics::SOLVER_NORM_TOL {
            1.0 / len
        } else {
            1.0
        };
        self.push_entity(
            SpaceEntityKind::Plane,
            &[nx * inv, ny * inv, nz * inv, d * inv],
        )
    }

    /// Add a sphere entity at (cx,cy,cz) with radius r.
    pub fn add_sphere(&mut self, cx: f64, cy: f64, cz: f64, r: f64) -> SpaceEntityId {
        self.push_entity(SpaceEntityKind::Sphere, &[cx, cy, cz, r])
    }

    /// Add a cylinder entity with axis point (cx,cy,cz), axis direction (ax,ay,az), and radius r.
    #[allow(clippy::too_many_arguments)]
    pub fn add_cylinder(
        &mut self,
        cx: f64,
        cy: f64,
        cz: f64,
        ax: f64,
        ay: f64,
        az: f64,
        r: f64,
    ) -> SpaceEntityId {
        self.push_entity(SpaceEntityKind::Cylinder, &[cx, cy, cz, ax, ay, az, r])
    }

    /// Add a cone: its apex, the direction of its axis into it, and the angle
    /// between the axis and its side (radians).
    pub fn add_cone(&mut self, apex: [f64; 3], axis: [f64; 3], angle: f64) -> SpaceEntityId {
        let [x, y, z] = apex;
        let [ax, ay, az] = axis;
        self.push_entity(SpaceEntityKind::Cone, &[x, y, z, ax, ay, az, angle])
    }

    /// Add a torus: its centre, the direction of its axis, the radius of the
    /// circle the middle of its tube goes round and the radius of the tube.
    pub fn add_torus(
        &mut self,
        centre: [f64; 3],
        axis: [f64; 3],
        major: f64,
        minor: f64,
    ) -> SpaceEntityId {
        let [x, y, z] = centre;
        let [ax, ay, az] = axis;
        self.push_entity(SpaceEntityKind::Torus, &[x, y, z, ax, ay, az, major, minor])
    }

    /// Add a circle entity (center, radius) over an explicit in-plane frame.
    ///
    /// The frame is fixed metadata (datum orientation), so the circle has
    /// four free parameters — center (3) plus radius (1) — and never carries
    /// a degenerate normal in the parameter vector. Degenerate input is
    /// sanitized deterministically by [`SpaceFrame3::sanitized`]; a
    /// non-positive or non-finite radius is pinned to the positive solver
    /// floor so every downstream residual stays finite.
    pub fn add_circle(
        &mut self,
        cx: f64,
        cy: f64,
        cz: f64,
        r: f64,
        frame: SpaceFrame3,
    ) -> SpaceEntityId {
        self.add_curve(SpaceEntityKind::SpaceCircle, cx, cy, cz, r, frame)
    }

    /// Add a circular arc entity (center, radius) over an explicit in-plane
    /// frame; the angles are carried by the frame's `start_angle` and
    /// `end_angle` (the end is re-expressed as `start + span` on every
    /// evaluation, so a wrapped angle pair is interpreted as the
    /// counter-clockwise span).
    pub fn add_arc(
        &mut self,
        cx: f64,
        cy: f64,
        cz: f64,
        r: f64,
        frame: SpaceFrame3,
    ) -> SpaceEntityId {
        self.add_curve(SpaceEntityKind::SpaceArc, cx, cy, cz, r, frame)
    }

    fn add_curve(
        &mut self,
        kind: SpaceEntityKind,
        cx: f64,
        cy: f64,
        cz: f64,
        r: f64,
        frame: SpaceFrame3,
    ) -> SpaceEntityId {
        // A degenerate frame can never enter the entity metadata: the
        // sanitizer normalizes/orthogonalizes deterministically, so every
        // residual over this curve sees a unit orthogonal basis.
        let frame = SpaceFrame3::sanitized(
            frame.normal,
            frame.x_dir,
            frame.start_angle,
            frame.end_angle,
        );
        let center = if cx.is_finite() && cy.is_finite() && cz.is_finite() {
            [cx, cy, cz]
        } else {
            [0.0, 0.0, 0.0]
        };
        let radius = if r.is_finite() && r > crate::numerics::SOLVER_NORM_TOL {
            r
        } else {
            crate::numerics::SOLVER_NORM_TOL
        };
        let id = self.push_entity(kind, &[center[0], center[1], center[2], radius]);
        self.entities[id].frame = Some(frame);
        id
    }

    /// Add a Bezier spline entity from control points.
    ///
    /// Each control point contributes 3 parameters (x, y, z). Minimum 4
    /// control points (cubic Bezier). Returns the entity id.
    pub fn add_spline(&mut self, control_points: &[(f64, f64, f64)]) -> SpaceEntityId {
        let init: Vec<f64> = control_points
            .iter()
            .flat_map(|&(x, y, z)| [x, y, z])
            .collect();
        let id = self.push_entity(SpaceEntityKind::SpaceSpline, &init);
        self.entities[id].control_point_count = control_points.len();
        id
    }

    /// Add a B-spline curve ([`SpaceEntityKind::SpaceSpline`]) of
    /// `control_points` over the knots, degree and weights of `basis` (with
    /// weights, a NURBS curve: a circle drawn exactly, say). It runs between
    /// the knots it starts and ends at, in pieces; its control points are
    /// points of the sketch, as a Bézier curve's are. Returns the entity id.
    ///
    /// ```
    /// use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    /// use gcs::Spline;
    ///
    /// // A quarter of a circle of radius 2 in the plane z = 1, exactly.
    /// let mut sk = SpaceSketch::new();
    /// let mut basis = Spline::clamped(2, 3);
    /// basis.weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
    /// let arc = sk.add_nurbs_spline(&[(2.0, 0.0, 1.0), (2.0, 2.0, 1.0), (0.0, 2.0, 1.0)], basis);
    /// sk.fix_entity(arc);
    /// let p = sk.add_point(1.0, 1.0, 1.0);
    /// sk.add_constraint(SpaceConstraint::PointOnSpline {
    ///     point: SpacePointRef::Point(p),
    ///     spline: arc,
    /// });
    /// assert!(sk.solve().converged);
    /// let (x, y, z) = sk.point_position(SpacePointRef::Point(p)).unwrap();
    /// assert!(((x * x + y * y).sqrt() - 2.0).abs() < 1e-9 && (z - 1.0).abs() < 1e-12);
    /// ```
    ///
    /// # Panics
    ///
    /// If `basis` does not fit that many control points (see
    /// [`crate::Spline::count`]): a degree of at least one and more control
    /// points than that, one knot more than both, in order, and a positive
    /// weight for each control point or none.
    pub fn add_nurbs_spline(
        &mut self,
        control_points: &[(f64, f64, f64)],
        basis: crate::Spline,
    ) -> SpaceEntityId {
        if let Some(defect) = basis.defect(control_points.len()) {
            panic!(
                "the spline of {} control points {defect}",
                control_points.len()
            );
        }
        let id = self.add_spline(control_points);
        self.entities[id].spline = Some(Box::new(basis));
        id
    }

    /// Add a Bézier surface patch ([`SpaceEntityKind::Surface`]) of `rows`
    /// rows of `cols` control points each, given row after row. Returns the
    /// entity id.
    ///
    /// # Panics
    ///
    /// Unless there are two or more rows and columns and `rows * cols`
    /// control points.
    pub fn add_surface(
        &mut self,
        rows: usize,
        cols: usize,
        control_points: &[(f64, f64, f64)],
    ) -> SpaceEntityId {
        assert!(
            rows >= 2 && cols >= 2 && control_points.len() == rows * cols,
            "a surface of {rows} by {cols}, with {} control points",
            control_points.len()
        );
        let init: Vec<f64> = (control_points.iter())
            .flat_map(|&(x, y, z)| [x, y, z])
            .collect();
        let id = self.push_entity(SpaceEntityKind::Surface, &init);
        self.entities[id].control_point_count = control_points.len();
        self.entities[id].rows = rows;
        id
    }

    /// Add a B-spline surface ([`SpaceEntityKind::Surface`] with a
    /// [`crate::space3d::SurfaceBasis`]) of `rows` rows of `cols` control
    /// points each, given row after row: as many pieces as its knots make,
    /// rational where it has weights. Returns the entity id.
    ///
    /// ```
    /// use gcs::space3d::{SpaceConstraint, SpaceSketch, SpacePointRef, SurfaceBasis};
    /// use gcs::Spline;
    ///
    /// // A quarter of a cylinder of radius 2 about the z axis, 3 high, exactly:
    /// // a quarter circle (a rational quadratic) across, a line along.
    /// let mut sk = SpaceSketch::new();
    /// let h = std::f64::consts::FRAC_1_SQRT_2;
    /// let ring = [(2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
    /// let points: Vec<(f64, f64, f64)> =
    ///     ring.iter().flat_map(|&(x, y)| [(x, y, 0.0), (x, y, 3.0)]).collect();
    /// let basis = SurfaceBasis {
    ///     u: Spline::clamped(2, 3),
    ///     v: Spline::clamped(1, 2),
    ///     weights: vec![1.0, 1.0, h, h, 1.0, 1.0],
    /// };
    /// let patch = sk.add_nurbs_surface(3, 2, &points, basis);
    /// sk.fix_entity(patch);
    /// // A point put on it is 2 from the axis, wherever it was.
    /// let p = sk.add_point(1.0, 1.0, 1.5);
    /// sk.add_constraint(SpaceConstraint::PointOnSurface {
    ///     point: SpacePointRef::Point(p),
    ///     surface: patch,
    /// });
    /// assert!(sk.solve().converged);
    /// let (x, y, _) = sk.point_position(SpacePointRef::Point(p)).unwrap();
    /// assert!((x.hypot(y) - 2.0).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// Unless there are two or more rows and columns and `rows * cols`
    /// control points, and `basis` is right for them
    /// ([`crate::space3d::SurfaceBasis::defect`]).
    pub fn add_nurbs_surface(
        &mut self,
        rows: usize,
        cols: usize,
        control_points: &[(f64, f64, f64)],
        basis: crate::space3d::SurfaceBasis,
    ) -> SpaceEntityId {
        if let Some(defect) = basis.defect(rows, cols) {
            panic!("the surface of {rows} by {cols} {defect}");
        }
        let id = self.add_surface(rows, cols, control_points);
        self.entities[id].surface = Some(Box::new(basis));
        id
    }

    /// Control points of a spline entity.
    pub fn spline_control_points(&self, id: SpaceEntityId) -> Option<Vec<(f64, f64, f64)>> {
        let e = self.entities.get(id)?;
        if e.kind != SpaceEntityKind::SpaceSpline {
            return None;
        }
        let n = e.control_point_count;
        Some(
            (0..n)
                .map(|i| {
                    (
                        self.params[e.param(i * 3)],
                        self.params[e.param(i * 3 + 1)],
                        self.params[e.param(i * 3 + 2)],
                    )
                })
                .collect(),
        )
    }

    /// Add a variable: a number, `value` for now, that 3D dimensions can be
    /// worked out from, as [`crate::Sketch::add_variable`] adds one to a 2D
    /// sketch. Returns its id.
    ///
    /// A variable is no geometry. It gets its value from a dimension of its
    /// own, [`SpaceConstraint::VariableValue`], and dimensions get theirs from
    /// it by [`SpaceSketch::set_constraint_expression`]. Without the first it
    /// is whatever the geometry makes it; what it is worth is the one
    /// parameter of the entity. One that nothing depends on is a degree of
    /// freedom.
    ///
    /// ```
    /// use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    /// use gcs::Expr;
    ///
    /// // A box a third as high as it is wide, its width a variable.
    /// let mut sk = SpaceSketch::new();
    /// let corner = sk.add_point(0.0, 0.0, 0.0);
    /// sk.fix_entity(corner);
    /// let across = sk.add_line(0.0, 0.0, 0.0, 5.0, 0.0, 0.0);
    /// let up = sk.add_line(0.0, 0.0, 0.0, 0.0, 0.0, 2.0);
    /// for (line, dx, dz) in [(across, 1.0, 0.0), (up, 0.0, 1.0)] {
    ///     sk.add_constraint(SpaceConstraint::coincident(SpacePointRef::LineStart(line), corner));
    ///     sk.add_constraint(SpaceConstraint::LineParallelToDir { line, dx, dy: 0.0, dz });
    /// }
    /// let width = sk.add_variable(6.0);
    /// let given = sk.add_constraint(SpaceConstraint::VariableValue { variable: width, value: 6.0 });
    /// for (line, length) in [(across, Expr::var(width)), (up, Expr::var(width) / 3.0)] {
    ///     let c = sk.add_constraint(SpaceConstraint::LineLength { line, length: 0.0 });
    ///     assert!(sk.set_constraint_expression(c, Some(length)));
    /// }
    /// sk.set_constraint_value(given, 9.0);
    /// assert!(sk.solve().converged);
    /// let (x, _, z) = sk.point_position(SpacePointRef::LineEnd(up)).unwrap();
    /// assert!(x.abs() < 1e-9 && (z - 3.0).abs() < 1e-9);
    /// ```
    pub fn add_variable(&mut self, value: f64) -> SpaceEntityId {
        self.push_entity(SpaceEntityKind::Variable, &[value])
    }

    /// Draw the image of the entity `of` under `by` — mirrored in a plane,
    /// moved, or turned about a line — and keep it that
    /// ([`SpaceConstraint::Copy`]), as [`crate::Sketch::add_copy`] does in 2D.
    /// Returns the entity and the constraint. A copy takes as many freedoms
    /// as its entity has (see [`crate::space3d::copies`]); one of these per
    /// instance is a pattern. A circle or an arc, whose plane is its frame and
    /// no parameter, is only moved.
    ///
    /// ```
    /// use gcs::space3d::{SpaceBy, SpaceConstraint, SpacePointRef, SpaceSketch};
    /// use std::f64::consts::TAU;
    ///
    /// // Five posts round an upright axis, each turned a fifth from the last.
    /// let mut sk = SpaceSketch::new();
    /// let axis = sk.add_line(0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    /// sk.fix_entity(axis);
    /// let post = sk.add_line(3.0, 0.0, 0.0, 3.0, 0.0, 2.0);
    /// for k in 1..5 {
    ///     let by = SpaceBy::Turn { axis, angle_rad: f64::from(k) * TAU / 5.0 };
    ///     sk.add_copy(post, by);
    /// }
    /// // The first is all there is to place and to size.
    /// assert_eq!(sk.dof(), 6);
    /// let (foot, top) = (SpacePointRef::LineStart(post), SpacePointRef::LineEnd(post));
    /// sk.add_constraint(SpaceConstraint::fix_point(foot, 4.0, 0.0, 0.0));
    /// sk.add_constraint(SpaceConstraint::fix_point(top, 4.0, 0.0, 3.0));
    /// assert!(sk.solve().converged);
    /// // The third is two fifths round.
    /// let (x, y, z) = sk.point_position(SpacePointRef::LineEnd(post + 2)).unwrap();
    /// let at = 2.0 * TAU / 5.0;
    /// assert!((x - 4.0 * at.cos()).abs() < 1e-9 && (y - 4.0 * at.sin()).abs() < 1e-9);
    /// assert!((z - 3.0).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// If `of` is no entity of this sketch, or a variable; if `by` is of what
    /// is not there (a point of a workplane is a point of `by`, as of a
    /// constraint) or not finite; for a circle or an arc turned or mirrored;
    /// for a copy made by its own original. [`SpaceSketch::try_add_copy`] says
    /// what is wrong instead.
    pub fn add_copy(&mut self, of: SpaceEntityId, by: SpaceBy) -> (SpaceEntityId, usize) {
        match self.try_add_copy(of, by) {
            Ok(added) => added,
            Err(errors) => panic!("{}", crate::edit::listed(&errors)),
        }
    }

    /// [`SpaceSketch::add_copy`], or what is wrong, adding nothing: what the
    /// copy's constraint would name that is not there or of another kind
    /// (named by the index it would have), and a
    /// [`SketchError::Misfit`] for what has no copies or none made so.
    pub fn try_add_copy(
        &mut self,
        of: SpaceEntityId,
        by: SpaceBy,
    ) -> Result<(SpaceEntityId, usize), Vec<SpaceSketchError>> {
        // What it names is there and of its kind: a copy of the original
        // would be, as far as that goes (but for being of itself).
        let slot = self.constraints.len();
        let probe = SpaceConstraint::Copy {
            of,
            is: of,
            by: Box::new(by),
        };
        let mut errors = Vec::new();
        self.constraint_defects(slot, &probe, None, &mut errors);
        let of_itself = crate::space3d::copies::OF_ITSELF;
        errors.retain(|e| !matches!(e, SketchError::Misfit { defect, .. } if *defect == of_itself));
        if errors.is_empty() {
            let defect = crate::space3d::copies::uncopyable(of, &self.entities[of], &by);
            if let Some(defect) = defect {
                let constraint = slot;
                errors.push(SketchError::Misfit { constraint, defect });
            }
        }
        if !errors.is_empty() {
            return Err(errors);
        }
        let e = self.entities[of].clone();
        let image = match by {
            // Its way, which a point of a workplane can give.
            SpaceBy::Move { from, to, times } => {
                let at = |p: SpacePointRef| {
                    let (x, y, z) = self.point_position(p).expect("checked");
                    glam::DVec3::new(x, y, z)
                };
                let shift = (at(to) - at(from)) * times;
                crate::space3d::copies::image_moved(&e, shift, &self.params)
            }
            _ => crate::space3d::copies::image_of(&e, &by, &self.params, &self.entities),
        };
        let is = self.push_entity(e.kind, &image);
        self.entities[is].control_point_count = e.control_point_count;
        self.entities[is].rows = e.rows;
        self.entities[is].surface = e.surface.clone();
        self.entities[is].spline = e.spline.clone();
        self.entities[is].frame = e.frame;
        let by = Box::new(by);
        Ok((
            is,
            self.add_constraint(SpaceConstraint::Copy { of, is, by }),
        ))
    }

    fn push_entity(&mut self, kind: SpaceEntityKind, init: &[f64]) -> SpaceEntityId {
        let id = self.entities.len();
        let param_start = self.params.len();
        self.params.extend_from_slice(init);
        self.fixed.resize(self.fixed.len() + init.len(), false);
        self.entities.push(SpaceEntity::new(kind, param_start));
        self.revision += 1;
        id
    }

    // ── Workplanes ────────────────────────────────────────────────────────────

    /// Add a workplane: the plane through `origin` across `normal`, held where
    /// it is, with an empty 2D sketch on it (see [`crate::space3d::workplane`]).
    /// The x of that sketch is along `x_axis`, or as near to it as is across
    /// `normal`; its y is the normal turned a quarter turn about the x, so that
    /// x, y and the normal are a right-handed frame.
    pub fn add_workplane(
        &mut self,
        origin: [f64; 3],
        normal: [f64; 3],
        x_axis: [f64; 3],
    ) -> WorkplaneId {
        let (origin, normal, x_axis) = (origin.into(), normal.into(), x_axis.into());
        self.workplanes.push(Workplane::new(origin, normal, x_axis));
        self.revision += 1;
        self.workplanes.len() - 1
    }

    /// The workplanes, in the order they were added.
    pub fn workplanes(&self) -> &[Workplane] {
        &self.workplanes
    }

    /// Names workplane `id` `name`, or gives it another name: what a host
    /// calls it, written with the sketch and read back. Workplanes keep their
    /// numbers, and so their names. An error where `name` is empty, there is
    /// no workplane `id`, or another workplane has the name (its number);
    /// then nothing is named.
    pub fn set_workplane_name(
        &mut self,
        id: WorkplaneId,
        name: impl Into<String>,
    ) -> Result<(), crate::names::NameError> {
        use crate::names::NameError;
        let name = name.into();
        if name.is_empty() {
            return Err(NameError::Empty);
        }
        if id >= self.workplanes.len() {
            return Err(NameError::NoSuch);
        }
        if let Some(other) = self.workplane_named(&name).filter(|&w| w != id) {
            return Err(NameError::Taken(other));
        }
        self.workplanes[id].name = Some(name);
        Ok(())
    }

    /// The name of workplane `id`, if it has one.
    pub fn workplane_name(&self, id: WorkplaneId) -> Option<&str> {
        self.workplanes.get(id)?.name()
    }

    /// The workplane named `name`, if one is.
    pub fn workplane_named(&self, name: &str) -> Option<WorkplaneId> {
        (self.workplanes.iter()).position(|w| w.name() == Some(name))
    }

    /// Lets workplane `id` move (see [`crate::space3d::workplane`]): from now
    /// on where it is, its origin and how it is turned, is an entity of this
    /// sketch ([`SpaceEntityKind::Frame`]), six unknowns that a solve finds
    /// with the rest, as the 3D constraints on the points of its sketch (and
    /// on the frame's origin, `SpacePointRef::Point(frame)`) have it. Its
    /// sketch goes with it, as drawn on it. Returns the frame, which
    /// [`SpaceSketch::fix_entity`] holds where it is; the one it has, for a
    /// workplane that moves already.
    ///
    /// # Panics
    ///
    /// If there is no workplane `id`.
    pub fn free_workplane(&mut self, id: WorkplaneId) -> SpaceEntityId {
        if let Some(frame) = self.workplanes[id].frame {
            return frame;
        }
        let origin = self.workplanes[id].origin();
        let frame = self.push_entity(
            SpaceEntityKind::Frame,
            &[origin.x, origin.y, origin.z, 0.0, 0.0, 0.0],
        );
        self.workplanes[id].frame = Some(frame);
        frame
    }

    /// Puts workplane `id`, one that moves, with its origin at `origin` and its
    /// axes turned by `turn` from where they were when it was let move: where
    /// the next solve starts from, its sketch with it. `false`, changing
    /// nothing, for a workplane that is held, or numbers that are not finite.
    ///
    /// # Panics
    ///
    /// If there is no workplane `id`.
    pub fn place_workplane(
        &mut self,
        id: WorkplaneId,
        origin: glam::DVec3,
        turn: glam::DQuat,
    ) -> bool {
        let Some(frame) = self.workplanes[id].frame else {
            return false;
        };
        let turn = turn.normalize();
        if !origin.is_finite() || !turn.is_finite() {
            return false;
        }
        let w = turn.to_scaled_axis();
        let at = self.entities[frame].param_start;
        self.params[at..at + 6].copy_from_slice(&[origin.x, origin.y, origin.z, w.x, w.y, w.z]);
        true
    }

    /// Where workplane `id` is: where it was put, or, for one that moves,
    /// where its frame has it now.
    ///
    /// # Panics
    ///
    /// If there is no workplane `id`.
    pub fn workplane_pose(&self, id: WorkplaneId) -> crate::space3d::WorkplanePose {
        self.workplanes[id].pose(&self.params, &self.entities)
    }

    /// The 2D sketch on workplane `id`.
    ///
    /// # Panics
    ///
    /// If there is no workplane `id`.
    pub fn workplane(&self, id: WorkplaneId) -> &Sketch {
        &self.workplanes[id].sketch
    }

    /// The 2D sketch on workplane `id`, to change: everything a 2D sketch has.
    /// A 3D constraint on one of its points is not changed with it: an entity
    /// removed here is still named by the 3D constraints on its points, which
    /// [`SpaceSketch::validate`] then reports
    /// ([`SpaceSketch::remove_workplane_entity`] removes them too).
    ///
    /// # Panics
    ///
    /// If there is no workplane `id`.
    pub fn workplane_mut(&mut self, id: WorkplaneId) -> &mut Sketch {
        &mut self.workplanes[id].sketch
    }

    /// Delete entity `id` of the sketch on workplane `workplane`, together with
    /// every constraint that refers to it, of that sketch and of this one.
    /// Returns the indices of the constraints removed with it in the numbering
    /// of reports (see [`SpaceSketch::constraint_slot`]), ascending; none
    /// when there is no such workplane, or no such entity on it.
    pub fn remove_workplane_entity(&mut self, workplane: WorkplaneId, id: EntityId) -> Vec<usize> {
        let there = self.workplanes.get(workplane).map(|w| &w.sketch);
        if !there.is_some_and(|plane| id < plane.entities.len() && !plane.is_entity_removed(id)) {
            return Vec::new();
        }
        let before = self.constraints.len()
            + (self.workplanes[..workplane].iter())
                .map(|w| w.sketch.constraints.len())
                .sum::<usize>();
        let mut removed: Vec<usize> = Vec::new();
        for c in 0..self.constraints.len() {
            let on = |p: &SpacePointRef| {
                p.workplane()
                    .is_some_and(|(w, q)| w == workplane && q.entity() == id)
            };
            if self.constraints[c].points().iter().any(on) && self.remove_constraint(c) {
                removed.push(c);
            }
        }
        let plane = self.workplanes[workplane].sketch.remove_entity(id);
        removed.extend(plane.into_iter().map(|c| before + c));
        removed
    }

    /// Where `point` is: a point of an entity of this sketch, or of the sketch
    /// on one of its workplanes, in space. `None` for a point there is not,
    /// nor of an entity removed.
    pub fn point_position(&self, point: SpacePointRef) -> Option<(f64, f64, f64)> {
        if let Some((workplane, at)) = point.workplane() {
            let w = self.workplanes.get(workplane).filter(|w| w.has(at))?;
            let (x, y) = at.point_coords(&w.sketch.params, &w.sketch.entities);
            let pose = w.pose(&self.params, &self.entities);
            return Some(pose.to_space(glam::DVec2::new(x, y)).into());
        }
        let e = self.entities.get(point.entity())?;
        let control = match point {
            SpacePointRef::Control { index, .. } => index < e.control_point_count,
            _ => true,
        };
        if !point.expected_kinds().contains(&e.kind)
            || self.is_entity_removed(point.entity())
            || !control
        {
            return None;
        }
        Some(point.point_coords(&self.params, &self.entities))
    }

    // ── Constraint management ─────────────────────────────────────────────────

    /// Add a constraint. Returns its index, which stays valid for the life
    /// of the sketch: removing other constraints does not shift it.
    ///
    /// # Panics
    ///
    /// If `constraint` does not fit the sketch
    /// ([`SpaceSketch::check_constraint`]), which would make a solve or a
    /// query panic later or answer nonsense;
    /// [`SpaceSketch::try_add_constraint`] says what is wrong instead.
    pub fn add_constraint(&mut self, constraint: SpaceConstraint) -> usize {
        match self.try_add_constraint(constraint) {
            Ok(index) => index,
            Err(errors) => panic!("{}", crate::edit::listed(&errors)),
        }
    }

    /// [`SpaceSketch::add_constraint`], or what is wrong with `constraint`
    /// ([`SpaceSketch::check_constraint`]), adding nothing.
    pub fn try_add_constraint(
        &mut self,
        constraint: SpaceConstraint,
    ) -> Result<usize, Vec<SpaceSketchError>> {
        self.check_constraint(&constraint)?;
        self.constraints.push(constraint);
        self.states
            .resize(self.constraints.len(), ConstraintState::Active);
        self.revision += 1;
        Ok(self.constraints.len() - 1)
    }

    /// Checks `constraint` as [`SpaceSketch::validate`] would once it were
    /// added, and adds nothing: what it refers to is there, not removed and of
    /// a kind it takes (a point of a workplane, one the workplane has), the
    /// control points it names are the spline's, and its values are finite.
    /// The errors name it by the index it would have.
    pub fn check_constraint(
        &self,
        constraint: &SpaceConstraint,
    ) -> Result<(), Vec<SpaceSketchError>> {
        let mut errors = Vec::new();
        self.constraint_defects(self.constraints.len(), constraint, None, &mut errors);
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// Whether constraint `index` is enforced, suppressed or removed; one
    /// that is not there is as good as removed.
    pub fn constraint_state(&self, index: usize) -> ConstraintState {
        if index >= self.constraints.len() {
            return ConstraintState::Removed;
        }
        self.states.get(index).copied().unwrap_or_default()
    }

    /// Delete constraint `index`. Its slot stays (so other indices do not
    /// shift) but it is never enforced again. Returns `false` if it was
    /// already removed.
    pub fn remove_constraint(&mut self, index: usize) -> bool {
        self.set_state(index, ConstraintState::Removed)
    }

    /// Enforce constraint `index` (`true`) or keep it without enforcing it
    /// (`false`). A suppressed dimension is a reference dimension: nothing
    /// drives it, and [`SpaceSketch::measure`] reads what it currently is.
    /// Returns `false`, changing nothing, for a removed constraint.
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> bool {
        if self.constraint_state(index) == ConstraintState::Removed {
            return false;
        }
        self.set_state(
            index,
            if enabled {
                ConstraintState::Active
            } else {
                ConstraintState::Suppressed
            },
        );
        true
    }

    /// Put a different constraint in slot `index` and make it active, an
    /// equation: the limits or the expression of the old one go with it.
    ///
    /// # Panics
    ///
    /// If there is no slot `index`, or `constraint` does not fit the sketch
    /// (as [`SpaceSketch::add_constraint`] panics);
    /// [`SpaceSketch::try_replace_constraint`] says what is wrong instead.
    pub fn replace_constraint(&mut self, index: usize, constraint: SpaceConstraint) {
        if let Err(errors) = self.try_replace_constraint(index, constraint) {
            panic!("{}", crate::edit::listed(&errors));
        }
    }

    /// [`SpaceSketch::replace_constraint`], or what is wrong, changing
    /// nothing: [`SketchError::ConstraintOutOfRange`] for a slot that is not
    /// there, what [`SpaceSketch::check_constraint`] finds in `constraint`
    /// (named by `index`).
    pub fn try_replace_constraint(
        &mut self,
        index: usize,
        constraint: SpaceConstraint,
    ) -> Result<(), Vec<SpaceSketchError>> {
        if index >= self.constraints.len() {
            return Err(vec![SketchError::ConstraintOutOfRange {
                constraint: index,
            }]);
        }
        let mut errors = Vec::new();
        self.constraint_defects(index, &constraint, None, &mut errors);
        if !errors.is_empty() {
            return Err(errors);
        }
        self.constraints[index] = constraint;
        if let Some(range) = self.ranges.get_mut(index) {
            *range = None;
        }
        if let Some(expression) = self.expressions.get_mut(index) {
            *expression = None;
        }
        self.states
            .resize(self.constraints.len(), ConstraintState::Active);
        self.states[index] = ConstraintState::Active;
        self.revision += 1;
        Ok(())
    }

    /// The driving value of dimensional constraint `index` (see
    /// [`SpaceConstraint::value`]); `None` also for one that is not there. Of
    /// one with an expression it is what that comes to: with the values the
    /// variables are given, and as they stand where they are not.
    /// Given by a constraint that has to hold: one of priority 0; a soft one
    /// ([`SpaceSketch::set_constraint_priority`]) may not have been met, and
    /// the variable is as the last solve left it.
    pub fn constraint_value(&self, index: usize) -> Option<f64> {
        match self.constraint_expression(index) {
            Some(_) => {
                let hard = self.states_up_to(0);
                self.equations_with(&hard).value(index, &self.params)
            }
            None => self.constraints.get(index)?.value(),
        }
    }

    /// Change the driving value of dimensional constraint `index` in place.
    /// The geometry is not touched until the next solve, which starts from
    /// where the sketch stands. Returns `false` for a constraint without a
    /// scalar value, for one whose value is an expression
    /// ([`SpaceSketch::set_constraint_expression`]), for one that is not
    /// there, and for a value that is not finite.
    ///
    /// This does not change which parameters any constraint touches, so
    /// [`SpaceSketch::topology_revision`] stays the same.
    ///
    /// The value the last solve met is remembered until a solve meets the
    /// new one: a jump too big to solve in one go is walked there instead
    /// (see [`SpaceSketch::solve_with`]). A value written straight into
    /// the public [`SpaceSketch::constraints`] list is not remembered, and
    /// such a jump is not walked.
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> bool {
        value.is_finite()
            && self.constraint_expression(index).is_none()
            && crate::jump::set_value(self, index, value)
    }

    /// What dimensional constraint `index` measures in the current
    /// geometry, whatever its state (see [`SpaceConstraint::measure`]);
    /// `None` also for one that is not there.
    pub fn measure(&self, index: usize) -> Option<f64> {
        let c = self.constraints.get(index)?;
        if on_workplanes(c) {
            return self.measure_with_planes(c);
        }
        c.measure(&self.params, &self.entities)
    }

    /// How hard 3D constraint `index` has to be satisfied, as
    /// [`crate::Sketch::set_constraint_priority`] has it of a 2D one: level
    /// 0, the default, is a constraint that does, and a higher level is one
    /// that gives way to every lower level — a soft constraint.
    ///
    /// [`SpaceSketch::solve`] takes the levels in turn: level 0 on its own
    /// first, then each level added to the ones below it, each solve
    /// starting from the solution of the last. The first level that cannot
    /// be met is left out, along with every level above it, and the
    /// geometry stays where the level below left it;
    /// [`SolveResult::satisfied_level`] is the highest level that was met.
    /// With workplanes the levels of the 3D constraints and of the sketches
    /// of the workplanes they name points of are one scale.
    ///
    /// A dimension of a level above zero is a weak one to a drag: while a
    /// drag runs it is not held, and when the drag ends it takes the value
    /// it measures (see [`SpaceSketch::end_drag`]). Every other constraint
    /// is kept while a drag runs.
    ///
    /// ```
    /// use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    ///
    /// // A rod of length 4 from a held point, wished to end at (5, 0, 0).
    /// let mut sk = SpaceSketch::new();
    /// let rod = sk.add_line(0.0, 0.0, 0.0, 3.0, 1.0, 1.0);
    /// let (start, end) = (SpacePointRef::LineStart(rod), SpacePointRef::LineEnd(rod));
    /// sk.add_constraint(SpaceConstraint::fix_point(start, 0.0, 0.0, 0.0));
    /// let length = sk.add_constraint(SpaceConstraint::LineLength { line: rod, length: 4.0 });
    /// let wish = sk.add_constraint(SpaceConstraint::fix_point(end, 5.0, 0.0, 0.0));
    /// assert!(sk.set_constraint_priority(wish, 1));
    /// // The rod keeps its length; the wish cannot be met, and is let go.
    /// let result = sk.solve();
    /// assert!(result.converged);
    /// assert_eq!(result.satisfied_level, 0);
    /// assert!((sk.measure(length).unwrap() - 4.0).abs() < 1e-9);
    /// ```
    ///
    /// `false`, changing nothing, for an index that is not a slot.
    pub fn set_constraint_priority(&mut self, index: usize, level: u16) -> bool {
        if index >= self.constraints.len() {
            return false;
        }
        if self.priorities.len() < self.constraints.len() {
            self.priorities.resize(self.constraints.len(), 0);
        }
        if self.priorities[index] != level {
            self.priorities[index] = level;
            // (What a drag holds has changed with it.)
            self.revision += 1;
        }
        true
    }

    /// The priority level of 3D constraint `index` (see
    /// [`SpaceSketch::set_constraint_priority`]); 0 unless it was set.
    pub fn constraint_priority(&self, index: usize) -> u16 {
        self.priorities.get(index).copied().unwrap_or(0)
    }

    /// Make 3D dimension `index` a limit, as
    /// [`crate::Sketch::set_constraint_limits`] makes a 2D one: what it
    /// measures is to stay between `min` and `max`, the ends included,
    /// instead of being its value. An infinite end is none:
    /// `(0.0, f64::INFINITY)` keeps a radius from going negative. `None`
    /// makes it an equation again, at the value it has.
    ///
    /// A limit that is kept says nothing: it takes no freedom away, the
    /// diagnosis does not count it, and the geometry is what it would be
    /// without it. When a solve comes out with one passed, it goes on from
    /// there until none is; when the rest cannot hold with the limits kept,
    /// the solve fails as it does when two dimensions disagree, the geometry
    /// is put back, and [`SpaceSketch::conflicts`] names the limit with what
    /// it is up against. For a limit that may give way, set its priority
    /// ([`SpaceSketch::set_constraint_priority`]). An angle in space is
    /// measured from nothing to a half turn (see [`SpaceConstraint::measure`])
    /// and its range is of that.
    ///
    /// ```
    /// use gcs::space3d::{SpaceConstraint, SpaceSketch};
    ///
    /// // A link of two to three between a held point and one that is moved.
    /// let mut sk = SpaceSketch::new();
    /// let (a, b) = (sk.add_point(0.0, 0.0, 0.0), sk.add_point(2.5, 0.0, 0.0));
    /// sk.add_constraint(SpaceConstraint::fix_point(a, 0.0, 0.0, 0.0));
    /// let at = sk.add_constraint(SpaceConstraint::fix_point(b, 2.5, 0.0, 0.0));
    /// let link = sk.add_constraint(SpaceConstraint::point_distance(a, b, 2.5));
    /// assert!(sk.set_constraint_limits(link, Some((2.0, 3.0))));
    /// sk.replace_constraint(at, SpaceConstraint::fix_point(b, 2.8, 0.0, 0.0));
    /// assert!(sk.solve().converged);
    /// sk.replace_constraint(at, SpaceConstraint::fix_point(b, 4.0, 0.0, 0.0));
    /// assert!(!sk.solve().converged);
    /// assert_eq!(sk.conflicts()[0].constraints, [link, at, 0]);
    /// ```
    ///
    /// `false`, changing nothing, for a constraint without a value
    /// ([`SpaceConstraint::value`]), with an expression for it
    /// ([`SpaceSketch::set_constraint_expression`]) or that is not there, and
    /// for a range with nothing in it or an end that is not a number.
    pub fn set_constraint_limits(&mut self, index: usize, limits: Option<(f64, f64)>) -> bool {
        let Some(range) = limits.map_or(Some(None), |(min, max)| Range::new(min, max).map(Some))
        else {
            return false;
        };
        let one =
            |c: &SpaceConstraint| c.value().is_some() && c.equation_count(&self.entities) == 1;
        if !self.constraints.get(index).is_some_and(one)
            || self.constraint_expression(index).is_some()
        {
            return false;
        }
        if self.ranges.len() <= index {
            self.ranges.resize(index + 1, None);
        }
        self.ranges[index] = range;
        self.revision += 1;
        true
    }

    /// The range 3D dimension `index` is to stay in, when it is a limit (see
    /// [`SpaceSketch::set_constraint_limits`]); infinite where it has no end.
    pub fn constraint_limits(&self, index: usize) -> Option<(f64, f64)> {
        Some(self.ranges.get(index)?.as_ref()?.ends())
    }

    /// Make the value of 3D dimension `index` what `expression` comes to, or,
    /// with `None`, a number again, the one it has come to: as
    /// [`crate::Sketch::set_constraint_expression`] does a 2D one's. Its
    /// variables are those of this sketch ([`SpaceSketch::add_variable`]).
    ///
    /// Where the variables in it are given a value
    /// ([`SpaceConstraint::VariableValue`]) this is the same as typing the
    /// result in, and follows them when they change. Where one is not, the
    /// solve finds it, together with the geometry, having first set it to what
    /// the geometry measures as nearly as it can (on a sketch with workplanes,
    /// whose 3D constraints are solved with the planes they name points of, it
    /// is not first set). The value of a variable can be an expression too, and
    /// they may depend on each other in a ring. An angle is in radians, as its
    /// value is.
    ///
    /// ```
    /// use gcs::space3d::{SpaceConstraint, SpaceSketch};
    /// use gcs::Expr;
    ///
    /// // Three points, the second 2 from the first, the third from the second
    /// // as far again and half as much, however far that is.
    /// let mut sk = SpaceSketch::new();
    /// let a = sk.add_point(0.0, 0.0, 0.0);
    /// sk.fix_entity(a);
    /// let (b, c) = (sk.add_point(1.0, 1.0, 0.0), sk.add_point(2.0, 1.0, 1.0));
    /// let step = sk.add_variable(0.0);
    /// let first = sk.add_constraint(SpaceConstraint::point_distance(a, b, 0.0));
    /// let second = sk.add_constraint(SpaceConstraint::point_distance(b, c, 0.0));
    /// assert!(sk.set_constraint_expression(first, Some(Expr::var(step))));
    /// assert!(sk.set_constraint_expression(second, Some(1.5 * Expr::var(step))));
    /// sk.add_constraint(SpaceConstraint::VariableValue { variable: step, value: 2.0 });
    /// assert!(sk.solve().converged);
    /// assert!((sk.measure(second).unwrap() - 3.0).abs() < 1e-9);
    /// assert_eq!(sk.constraint_value(second), Some(3.0));
    /// ```
    ///
    /// `false`, changing nothing, for a constraint without a value, one that
    /// is a limit ([`SpaceSketch::set_constraint_limits`]) or that is not
    /// there, and for an expression of what is no variable of the sketch or
    /// with a number in it that is not finite.
    pub fn set_constraint_expression(&mut self, index: usize, expression: Option<Expr>) -> bool {
        let value = (self.constraints.get(index)).and_then(|_| self.constraint_value(index));
        let Some(value) = value.filter(|_| self.constraint_limits(index).is_none()) else {
            return false;
        };
        let mut errors = Vec::new();
        let c = &self.constraints[index];
        self.constraint_defects(index, c, expression.as_ref(), &mut errors);
        if !errors.is_empty() || !value.is_finite() {
            return false;
        }
        self.constraints[index].set_value(value);
        if self.expressions.len() <= index {
            self.expressions.resize(index + 1, None);
        }
        self.expressions[index] = expression;
        self.pending.retain(|&(slot, _)| slot != index);
        self.revision += 1;
        true
    }

    /// The expression that is the value of 3D dimension `index`, if it has
    /// one (see [`SpaceSketch::set_constraint_expression`]).
    pub fn constraint_expression(&self, index: usize) -> Option<&Expr> {
        self.expressions.get(index)?.as_ref()
    }

    /// The states of the 3D constraints with those of a priority above
    /// `level` suppressed.
    pub(crate) fn states_up_to(&self, level: u16) -> Vec<ConstraintState> {
        let state = |i: usize| match self.constraint_state(i) {
            ConstraintState::Active if self.constraint_priority(i) > level => {
                ConstraintState::Suppressed
            }
            state => state,
        };
        (0..self.constraints.len()).map(state).collect()
    }

    /// The priority levels above zero that some active 3D constraint has,
    /// ascending; empty when the sketch has none, which is the ordinary
    /// case and keeps the ordinary solve.
    pub(crate) fn soft_levels(&self) -> Vec<u16> {
        let mut levels: Vec<u16> = (0..self.constraints.len())
            .filter(|&i| self.constraint_state(i) == ConstraintState::Active)
            .map(|i| self.constraint_priority(i))
            .filter(|&level| level > 0)
            .collect();
        levels.sort_unstable();
        levels.dedup();
        levels
    }

    /// The dimensions a drag lets go: active, of priority above zero, with a
    /// value of their own (not one an expression gives), and not a limit.
    fn weak_dimensions(&self) -> Vec<usize> {
        (0..self.constraints.len())
            .filter(|&c| {
                self.constraint_state(c) == ConstraintState::Active
                    && self.constraint_priority(c) > 0
                    && self.constraints[c].value().is_some()
                    && self.constraint_expression(c).is_none()
                    && self.constraint_limits(c).is_none()
            })
            .collect()
    }

    /// The states of the constraints as a drag holds them: as they are, but
    /// the weak dimensions let go.
    pub(crate) fn drag_states(&self) -> Vec<ConstraintState> {
        let mut states = self.states.clone();
        states.resize(self.constraints.len(), ConstraintState::Active);
        for c in self.weak_dimensions() {
            states[c] = ConstraintState::Suppressed;
        }
        states
    }

    fn set_state(&mut self, index: usize, state: ConstraintState) -> bool {
        if index >= self.constraints.len() {
            return false;
        }
        self.states
            .resize(self.constraints.len(), ConstraintState::Active);
        if self.states[index] == state {
            return false;
        }
        self.states[index] = state;
        if state == ConstraintState::Removed {
            self.names.forget_constraint(index);
        }
        self.revision += 1;
        true
    }

    // ── Entity removal ───────────────────────────────────────────────────────

    /// Takes out the slots of the entities and constraints that were removed,
    /// of the 3D sketch and of the sketch on each workplane, and numbers what
    /// is left anew, in the order it was (see [`crate::Sketch::compact`]).
    /// The workplanes are kept, and keep their numbers; a 3D constraint left
    /// on an entity that is not there, or on a point of a workplane that is
    /// not, goes too. What a host keeps by index has to be renumbered with the
    /// result, the reports' numbering of constraints (the 3D ones, then those
    /// of each workplane) with it. The topology revision moves.
    pub fn compact(&mut self) -> SpaceRenumbering {
        let workplanes: Vec<crate::edit::Renumbering> = self
            .workplanes
            .iter_mut()
            .map(|w| w.sketch.compact())
            .collect();
        let mut entity_of: Vec<Option<SpaceEntityId>> = vec![None; self.entities.len()];
        let (mut entities, mut params, mut fixed) = (Vec::new(), Vec::new(), Vec::new());
        for (id, e) in self.entities.iter().enumerate() {
            if self.is_entity_removed(id) {
                continue;
            }
            entity_of[id] = Some(entities.len());
            let range = e.params();
            let mut kept = e.clone();
            kept.param_start = params.len();
            params.extend_from_slice(&self.params[range.clone()]);
            fixed.extend_from_slice(&self.fixed[range]);
            entities.push(kept);
        }
        let there = |e: SpaceEntityId| entity_of.get(e).copied().flatten();
        for w in &mut self.workplanes {
            w.frame = w.frame.and_then(there);
        }
        let on_plane =
            |(w, p): (WorkplaneId, PointRef)| workplanes.get(w).and_then(|n| n.entity(p.entity()));
        let mut constraint_of: Vec<Option<usize>> = vec![None; self.constraints.len()];
        let (mut constraints, mut states) = (Vec::new(), Vec::new());
        let (mut priorities, mut ranges, mut expressions) = (Vec::new(), Vec::new(), Vec::new());
        for (index, c) in self.constraints.iter().enumerate() {
            let removed = self.constraint_state(index) == ConstraintState::Removed;
            let on_planes = c.points().into_iter().filter_map(|p| p.workplane());
            let expression = self.constraint_expression(index);
            let of_expression = expression.map_or(Vec::new(), Expr::variables);
            if removed
                || c.references().iter().any(|&(e, _)| there(e).is_none())
                || of_expression.iter().any(|&v| there(v).is_none())
                || on_planes.clone().any(|at| on_plane(at).is_none())
            {
                continue;
            }
            let expression = expression.cloned().map(|mut e| {
                e.renumber(&mut |v| there(v).expect("every variable it has is there"));
                e
            });
            let mut kept = c.clone();
            kept.renumber(
                &mut |e| there(e).expect("every entity it refers to is there"),
                &mut |w, p| {
                    let n = &workplanes[w];
                    p.renumbered(&mut |e| n.entity(e).expect("its point is there"))
                },
            );
            constraint_of[index] = Some(constraints.len());
            constraints.push(kept);
            states.push(self.constraint_state(index));
            priorities.push(self.constraint_priority(index));
            ranges.push(self.ranges.get(index).copied().flatten());
            expressions.push(expression);
        }
        let pending = self.pending.iter().filter_map(|&(slot, value)| {
            Some((constraint_of.get(slot).copied().flatten()?, value))
        });
        self.pending = pending.collect();
        (self.entities, self.params, self.fixed) = (entities, params, fixed);
        (self.constraints, self.states) = (constraints, states);
        // (None of either set is as good as all of them at the default.)
        let any_priority = priorities.iter().any(|&level| level > 0);
        self.priorities = if any_priority { priorities } else { Vec::new() };
        let any_range = ranges.iter().any(Option::is_some);
        self.ranges = if any_range { ranges } else { Vec::new() };
        let any_expression = expressions.iter().any(Option::is_some);
        self.expressions = if any_expression {
            expressions
        } else {
            Vec::new()
        };
        self.removed.clear();
        self.drag = None;
        self.revision += 1;
        let sketch = crate::edit::Renumbering {
            entities: entity_of,
            constraints: constraint_of,
        };
        self.names.renumber(&sketch);
        SpaceRenumbering { sketch, workplanes }
    }

    /// Delete an entity together with every constraint that refers to it (a
    /// variable, with every one whose expression has it). Returns the indices
    /// of the constraints removed with it (none for an entity that is not
    /// there or was removed already).
    ///
    /// The slot and the parameters of the entity stay in place (so other
    /// ids and parameter indices do not shift); the parameters are held and
    /// no longer count as freedoms.
    pub fn remove_entity(&mut self, id: SpaceEntityId) -> Vec<usize> {
        self.removed.resize(self.entities.len(), false);
        if self.removed.get(id) != Some(&false) {
            return Vec::new();
        }
        // A workplane that moved by it is held where it stands.
        for w in 0..self.workplanes.len() {
            if self.workplanes[w].frame == Some(id) {
                let pose = self.workplane_pose(w);
                self.workplanes[w].hold_at(pose);
            }
        }
        self.removed[id] = true;
        self.fixed[self.entities[id].params()].fill(true);
        self.names.forget_entity(id);
        self.revision += 1;

        let dependents: Vec<usize> = (0..self.constraints.len())
            .filter(|&index| self.constraint_state(index) != ConstraintState::Removed)
            .filter(|&index| {
                let of_expression = self.constraint_expression(index).map(Expr::variables);
                (self.constraints[index].references().iter()).any(|&(entity, _)| entity == id)
                    || of_expression.is_some_and(|variables| variables.contains(&id))
            })
            .collect();
        for &index in &dependents {
            self.set_state(index, ConstraintState::Removed);
        }
        dependents
    }

    /// Whether entity `id` has been removed.
    pub fn is_entity_removed(&self, id: SpaceEntityId) -> bool {
        self.removed.get(id).copied().unwrap_or(false)
    }

    // ── Names ────────────────────────────────────────────────────────────────

    /// Names entity `id` of the 3D sketch `name`, as
    /// [`Sketch::set_entity_name`] names one of a 2D sketch. Those of a
    /// workplane are named in its sketch
    /// ([`SpaceSketch::workplane_mut`]), apart: a name is one entity's in a
    /// sketch, and may be another's in another.
    pub fn set_entity_name(
        &mut self,
        id: SpaceEntityId,
        name: impl Into<String>,
    ) -> Result<(), NameError> {
        if id >= self.entities.len() || self.is_entity_removed(id) {
            return Err(NameError::NoSuch);
        }
        self.names.set_entity(id, name.into())
    }

    /// Names constraint `index` of the 3D sketch `name` (see
    /// [`SpaceSketch::set_entity_name`]).
    pub fn set_constraint_name(
        &mut self,
        index: usize,
        name: impl Into<String>,
    ) -> Result<(), NameError> {
        if index >= self.constraints.len()
            || self.constraint_state(index) == ConstraintState::Removed
        {
            return Err(NameError::NoSuch);
        }
        self.names.set_constraint(index, name.into())
    }

    /// The names of the entities and the constraints of the 3D sketch; those
    /// of a workplane are its sketch's ([`Sketch::names`]).
    pub fn names(&self) -> &Names {
        &self.names
    }

    /// The name of entity `index` of the numbering of reports (see
    /// [`SpaceSketch::entity_slot`]): of the 3D sketch, or of a workplane.
    pub fn reported_entity_name(&self, index: usize) -> Option<&str> {
        match self.entity_slot(index)? {
            Slot::Space(id) => self.names.entity(id),
            Slot::Workplane { workplane, index } => self.workplane(workplane).names().entity(index),
        }
    }

    /// The name of constraint `index` of the numbering of reports (see
    /// [`SpaceSketch::constraint_slot`]): of the 3D sketch, or of a workplane.
    pub fn reported_constraint_name(&self, index: usize) -> Option<&str> {
        match self.constraint_slot(index)? {
            Slot::Space(c) => self.names.constraint(c),
            Slot::Workplane { workplane, index } => {
                self.workplane(workplane).names().constraint(index)
            }
        }
    }

    /// A counter that changes whenever the structure of the system does:
    /// an entity or constraint added or removed, a constraint enabled,
    /// suppressed or replaced, a parameter fixed. Changing a dimension value
    /// or moving geometry leaves it alone, so anything derived from the
    /// structure alone (the components, for one) can be kept while it holds.
    ///
    /// The sketches of the workplanes count: a change to one of them changes it
    /// too.
    pub fn topology_revision(&self) -> u64 {
        let planes = self.workplanes.iter().map(|w| w.sketch.topology_revision());
        self.revision + planes.sum::<u64>()
    }

    // ── Model check ──────────────────────────────────────────────────────────

    /// What of how it is stored does not fit together, in words, as
    /// [`crate::Sketch`] has it: of the 3D sketch and of each workplane, its
    /// own sketch with it.
    #[cfg(feature = "serde")]
    pub(crate) fn malformed(&self) -> Vec<String> {
        let (params, entities) = (self.params.len(), self.entities.len());
        let constraints = self.constraints.len();
        let mut out = Vec::new();
        if self.fixed.len() != params {
            let fixed = self.fixed.len();
            out.push(format!("{fixed} fixed flags for {params} parameters"));
        }
        for (id, e) in self.entities.iter().enumerate() {
            let count = match e.kind {
                SpaceEntityKind::SpaceSpline | SpaceEntityKind::Surface => {
                    e.control_point_count.checked_mul(3)
                }
                kind => Some(kind.param_count()),
            };
            let patch = e.rows >= 2
                && e.control_point_count.is_multiple_of(e.rows)
                && e.control_point_count / e.rows >= 2;
            if e.kind == SpaceEntityKind::Surface && !patch {
                let (n, rows) = (e.control_point_count, e.rows);
                out.push(format!(
                    "entity {id} is a surface of {n} control points in {rows} rows: \
                     two or more rows of two or more"
                ));
            }
            match (&e.surface, e.kind) {
                (Some(basis), SpaceEntityKind::Surface) if patch => {
                    let (rows, cols) = (e.rows, e.control_point_count / e.rows);
                    if let Some(defect) = basis.defect(rows, cols) {
                        out.push(format!(
                            "entity {id} is a surface of {rows} by {cols} that {defect}"
                        ));
                    }
                }
                (Some(_), kind) if kind != SpaceEntityKind::Surface => {
                    out.push(format!(
                        "entity {id} is a {kind:?} with the knots of a surface"
                    ));
                }
                _ => {}
            }
            match (&e.spline, e.kind) {
                (Some(basis), SpaceEntityKind::SpaceSpline) => {
                    let n = e.control_point_count;
                    if let Some(defect) = basis.defect(n) {
                        out.push(format!(
                            "entity {id} is a spline of {n} control points that {defect}"
                        ));
                    }
                }
                (Some(_), kind) => {
                    out.push(format!(
                        "entity {id} is a {kind:?} with the knots of a spline"
                    ));
                }
                _ => {}
            }
            let end = count.and_then(|count| e.param_start.checked_add(count));
            if end.is_none_or(|end| end > params) {
                out.push(format!(
                    "entity {id} has parameters past the {params} there are"
                ));
            }
        }
        let longer = crate::edit::longer;
        out.extend(
            [
                longer(
                    "constraint states",
                    self.states.len(),
                    "constraints",
                    constraints,
                ),
                longer(
                    "priorities",
                    self.priorities.len(),
                    "constraints",
                    constraints,
                ),
                longer("ranges", self.ranges.len(), "constraints", constraints),
                longer(
                    "expressions",
                    self.expressions.len(),
                    "constraints",
                    constraints,
                ),
                longer("removals", self.removed.len(), "entities", entities),
            ]
            .into_iter()
            .flatten(),
        );
        for &(slot, _) in &self.pending {
            if slot >= constraints {
                out.push(format!("a change to constraint {slot}, which is not there"));
            }
        }
        out.extend(self.names.misfits(
            |id| id < entities && !self.is_entity_removed(id),
            |index| index < constraints && self.constraint_state(index) != ConstraintState::Removed,
        ));
        for (k, plane) in self.workplanes.iter().enumerate() {
            let named = match plane.name() {
                Some("") => Some("its name is empty".to_string()),
                Some(name) => (self.workplane_named(name).filter(|&w| w != k))
                    .map(|w| format!("its name {name:?} is workplane {w}'s too")),
                None => None,
            };
            let of_plane = (plane.malformed().into_iter())
                .chain(named)
                .chain(plane.sketch.malformed());
            out.extend(of_plane.map(|what| format!("workplane {k}: {what}")));
            // Where it is, for one that moves: a frame of its own, there.
            let Some(frame) = plane.frame else {
                continue;
            };
            let kind = self.entities.get(frame).map(|e| e.kind);
            if kind != Some(SpaceEntityKind::Frame) || self.is_entity_removed(frame) {
                out.push(format!(
                    "workplane {k} is where entity {frame} says, which is no frame"
                ));
            } else if (self.workplanes[..k].iter()).any(|w| w.frame == Some(frame)) {
                out.push(format!(
                    "workplane {k} is where entity {frame} says, as another one is"
                ));
            }
        }
        out
    }

    /// Check the model for defects that would make a solve meaningless or
    /// panic: constraints referring to entities that do not exist, were
    /// removed, or are of the wrong kind; spline control points that do not
    /// exist; points of workplanes that are not there
    /// ([`SketchError::Misfit`]); and values or parameters that are not finite.
    /// Removed constraints are not checked. The sketch on a workplane has a
    /// check of its own ([`crate::Sketch::validate`]).
    pub fn validate(&self) -> Result<(), Vec<SpaceSketchError>> {
        let mut errors = Vec::new();
        for (index, value) in self.params.iter().enumerate() {
            if !value.is_finite() && !self.is_param_of_removed_entity(index) {
                errors.push(SketchError::NonFiniteParameter { index });
            }
        }
        for (constraint, c) in self.constraints.iter().enumerate() {
            if self.constraint_state(constraint) == ConstraintState::Removed {
                continue;
            }
            let expression = self.constraint_expression(constraint);
            self.constraint_defects(constraint, c, expression, &mut errors);
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// What is wrong with `c` as constraint `constraint` with the expression
    /// `expression`, onto `errors` (see [`SpaceSketch::validate`]).
    fn constraint_defects(
        &self,
        constraint: usize,
        c: &SpaceConstraint,
        expression: Option<&Expr>,
        errors: &mut Vec<SpaceSketchError>,
    ) {
        let variables = expression.map_or(Vec::new(), Expr::variables);
        let of_expression = variables
            .into_iter()
            .map(|v| (v, crate::space3d::constraint::VARIABLE));
        let references = c.references();
        if references.iter().all(|&(e, _)| e < self.entities.len()) {
            if let Some(defect) = c.misfit(&self.entities) {
                errors.push(SketchError::Misfit { constraint, defect });
            }
        }
        for (entity, expected) in references.into_iter().chain(of_expression) {
            match self.entities.get(entity) {
                None => errors.push(SketchError::EntityOutOfRange { constraint, entity }),
                Some(_) if self.is_entity_removed(entity) => {
                    errors.push(SketchError::EntityRemoved { constraint, entity })
                }
                Some(found) if !expected.contains(&found.kind) => {
                    errors.push(SketchError::WrongEntityKind {
                        constraint,
                        entity,
                        found: found.kind,
                        expected,
                    })
                }
                Some(_) => {}
            }
        }
        // A control point of a spline it names, past its last.
        for p in c.points() {
            let SpacePointRef::Control {
                spline: entity,
                index,
            } = p
            else {
                continue;
            };
            let spline = (self.entities.get(entity)).filter(|e| {
                matches!(
                    e.kind,
                    SpaceEntityKind::SpaceSpline | SpaceEntityKind::Surface
                )
            });
            if let Some(count) = spline
                .map(|e| e.control_point_count)
                .filter(|&count| index >= count)
            {
                errors.push(SketchError::ControlPointOutOfRange {
                    constraint,
                    entity,
                    index,
                    count,
                });
            }
        }
        if let Some((entity, indices)) = c.control_point_indices() {
            // A reference that is not a spline was reported above.
            let spline = self
                .entities
                .get(entity)
                .filter(|e| e.kind == SpaceEntityKind::SpaceSpline);
            if let Some(spline) = spline {
                let count = spline.control_point_count;
                for index in indices.into_iter().filter(|&index| index >= count) {
                    errors.push(SketchError::ControlPointOutOfRange {
                        constraint,
                        entity,
                        index,
                        count,
                    });
                }
            }
        }
        if !c.has_finite_values() || !expression.is_none_or(Expr::has_finite_values) {
            errors.push(SketchError::NonFiniteValue { constraint });
        }
        self.workplane_point_defects(constraint, c, errors);
    }

    fn is_param_of_removed_entity(&self, index: usize) -> bool {
        let mut entities = self.entities.iter().enumerate();
        entities.any(|(id, e)| self.is_entity_removed(id) && e.params().contains(&index))
    }

    /// The enforced constraints of this sketch, as the pipeline sees them.
    /// The plans of the sketch as it stands, made afresh when the structure
    /// has changed (see [`PlanCache`]). Of a sketch without workplanes.
    fn current_plans(&mut self) -> Arc<system::Plans> {
        let key = self.plan_key();
        let eqs = SpaceEquations::with_states(
            &self.entities,
            &self.constraints,
            &self.states,
            &self.ranges,
            &self.expressions,
        );
        self.plans
            .get(key, || system::Plans::new(&eqs, &self.params))
    }

    /// The key of a [`PlanCache`]: the topology revision, and a digest of
    /// what the structure is read from besides (the entity list, which a host
    /// may edit directly, and the sizes of the parameter, constraint and state
    /// lists).
    fn plan_key(&self) -> (u64, u64) {
        let mut digest = system::Digest::new();
        digest.mix(self.params.len() as u64);
        digest.mix(self.constraints.len() as u64);
        digest.mix(self.states.len() as u64);
        for e in &self.entities {
            digest.mix(e.kind as u64);
            digest.mix(e.param_start as u64);
            digest.mix(e.control_point_count as u64);
            digest.mix(e.rows as u64);
            digest.mix(u64::from(e.frame.is_some()));
        }
        (self.revision, digest.value())
    }

    pub(crate) fn equations(&self) -> SpaceEquations<'_> {
        self.equations_with(&self.states)
    }

    /// The constraints of this sketch in the states `states`, as the pipeline
    /// sees them.
    fn equations_with<'a>(&'a self, states: &'a [ConstraintState]) -> SpaceEquations<'a> {
        SpaceEquations::with_states(
            &self.entities,
            &self.constraints,
            states,
            &self.ranges,
            &self.expressions,
        )
    }

    fn active_equation_count(&self) -> usize {
        let eqs = self.equations();
        system::equation_total(&eqs, &system::all_indices(&eqs))
    }

    // ── Fixing ────────────────────────────────────────────────────────────────

    /// Fix a specific parameter so the solver won't change it. `false`,
    /// changing nothing, for one that is not there or is held already.
    pub fn fix_param(&mut self, param_idx: usize) -> bool {
        if self.fixed.get(param_idx) != Some(&false) {
            return false;
        }
        self.fixed[param_idx] = true;
        self.revision += 1;
        true
    }

    /// Fix all parameters of an entity. `false`, changing nothing, for one
    /// that is not there, has been removed, or has all its parameters held
    /// already.
    pub fn fix_entity(&mut self, entity_id: SpaceEntityId) -> bool {
        let Some(params) = self.entities.get(entity_id).map(|e| e.params()) else {
            return false;
        };
        let free = params.clone().any(|p| self.fixed.get(p) == Some(&false));
        if self.is_entity_removed(entity_id) || !free {
            return false;
        }
        for p in params {
            self.fixed[p] = true;
        }
        self.revision += 1;
        true
    }

    /// Whether parameter `param_idx` is held (see [`SpaceSketch::fix_param`]);
    /// `false` past the end.
    pub fn is_param_fixed(&self, param_idx: usize) -> bool {
        self.fixed.get(param_idx).copied().unwrap_or(false)
    }

    /// Lets parameter `param_idx` move again, held by
    /// [`SpaceSketch::fix_param`] or [`SpaceSketch::fix_entity`]. `false`,
    /// changing nothing, for one that is not held, is past the end, or is of a
    /// removed entity: that stays held.
    pub fn unfix_param(&mut self, param_idx: usize) -> bool {
        let of_removed = (self.entities.iter().enumerate())
            .any(|(id, e)| self.is_entity_removed(id) && e.params().contains(&param_idx));
        if !self.is_param_fixed(param_idx) || of_removed {
            return false;
        }
        self.fixed[param_idx] = false;
        self.revision += 1;
        true
    }

    /// Lets every parameter of entity `entity_id` move again (see
    /// [`SpaceSketch::unfix_param`]). `false`, changing nothing, for one that
    /// is not there, has none held, or has been removed.
    pub fn unfix_entity(&mut self, entity_id: SpaceEntityId) -> bool {
        let Some(params) = self.entities.get(entity_id).map(|e| e.params()) else {
            return false;
        };
        let held = params.clone().any(|p| self.is_param_fixed(p));
        if self.is_entity_removed(entity_id) || !held {
            return false;
        }
        for p in params {
            self.fixed[p] = false;
        }
        self.revision += 1;
        true
    }

    /// Get the coordinates of a SpacePoint entity.
    pub fn point_coords(&self, id: SpaceEntityId) -> Option<(f64, f64, f64)> {
        let e = self.entities.get(id)?;
        if e.kind != SpaceEntityKind::SpacePoint {
            return None;
        }
        Some((
            self.params[e.param(0)],
            self.params[e.param(1)],
            self.params[e.param(2)],
        ))
    }

    /// Get the endpoints of a SpaceLine entity.
    pub fn line_endpoints(&self, id: SpaceEntityId) -> Option<(f64, f64, f64, f64, f64, f64)> {
        let e = self.entities.get(id)?;
        if e.kind != SpaceEntityKind::SpaceLine {
            return None;
        }
        Some((
            self.params[e.param(0)],
            self.params[e.param(1)],
            self.params[e.param(2)],
            self.params[e.param(3)],
            self.params[e.param(4)],
            self.params[e.param(5)],
        ))
    }

    // ── Parameter access ──────────────────────────────────────────────────────

    /// Copy of the full flat parameter vector (persistence-contract and
    /// inspection use).
    pub fn params_snapshot(&self) -> Vec<f64> {
        self.params.clone()
    }

    /// Overwrite the full flat parameter vector (corpus drift probes and
    /// warm-start experiments). Length must match.
    ///
    /// # Panics
    ///
    /// If `params` is not as long as the sketch's
    /// ([`SpaceSketch::params_snapshot`]).
    pub fn set_params(&mut self, params: Vec<f64>) {
        assert_eq!(
            params.len(),
            self.params.len(),
            "param vector length mismatch"
        );
        self.params = params;
    }

    /// Apply a deterministic seeded random drift of amplitude `amp` to the
    /// FREE parameters only — masked (fixed) parameters are untouched, so
    /// the drift probe never silently re-positions fixed geometry.
    ///
    /// Those of the sketches of the workplanes drift too, after those of this
    /// one, as [`Sketch::drift_free_params`] drifts a 2D sketch's (a
    /// contact, and an arc's end, slid along its curve), each seeded from
    /// the same sequence.
    pub fn drift_free_params(&mut self, amp: f64, seed: u64) {
        let mut next = crate::numerics::uniform(seed);
        for (v, &fixed) in self.params.iter_mut().zip(&self.fixed) {
            if !fixed {
                *v += (next() * 2.0 - 1.0) * amp;
            }
        }
        for w in &mut self.workplanes {
            w.sketch.drift_free_params(amp, next().to_bits());
        }
    }

    /// Re-pin every fully free plane to the unit-normal representation.
    /// Residual-invariant gauge fix (see [`crate::space3d::solver`]).
    pub fn normalize_planes(&mut self) {
        crate::space3d::solver::normalize_planes(&mut self.params, &self.entities, &self.fixed);
    }

    // ── Structural analysis ───────────────────────────────────────────────────

    /// Connected components of this sketch's constraint graph: groups of
    /// constraint indices that share parameters (see
    /// [`crate::space3d::graph`]). The solver runs per component; localized
    /// re-solve = solving only the components an edit landed in. Suppressed
    /// and removed constraints belong to no component.
    ///
    /// With workplanes, the constraints are those of the numbering of reports
    /// (see [`crate::space3d::workplane`]).
    pub fn components(&self) -> Vec<Vec<usize>> {
        if !self.workplanes.is_empty() {
            return self.components_with_planes();
        }
        system::components(&self.equations(), &self.params)
    }

    /// Rank-revealing diagnosis of the constraint system at the current
    /// parameters (true DOF, redundant / conflicting constraint indices,
    /// dependency groups). Suppressed and removed constraints take no
    /// part. A component that reads as conflicting where it stands is solved
    /// first, on a copy, and read where that solve leaves it (see
    /// [`crate::diagnosis`]). See [`crate::space3d::diagnosis`].
    ///
    /// With workplanes, it is the diagnosis of the whole, the constraints those
    /// of the numbering of reports (see [`crate::space3d::workplane`]).
    pub fn diagnose(&self) -> crate::space3d::diagnosis::SpaceDiagnosis {
        if !self.workplanes.is_empty() {
            return self.diagnose_with_planes();
        }
        let eqs = self.equations();
        let settle = |d: &crate::Diagnosis| self.settled(d).map(|t| t.params);
        system::diagnose_settled(&eqs, &self.params, &self.fixed, &eqs.gauge(), &settle)
    }

    /// A copy of the sketch whose components that hold a constraint
    /// `diagnosis` (numbered as reports are) names conflicting have been
    /// solved ([`SpaceSketch::solve_selected`]; see [`crate::diagnosis`]);
    /// `None` when there are none, or the solve moved nothing. A solve that
    /// stalls is tried again from a nudge of the parameters of those
    /// components alone, as a test of [`SpaceSketch::conflicts`] is (and as a
    /// 2D sketch does): from a start with no slope (two points in one place
    /// given a distance twice) a solve does not move.
    pub(crate) fn settled(&self, diagnosis: &crate::Diagnosis) -> Option<SpaceSketch> {
        if diagnosis.conflicting.is_empty() {
            return None;
        }
        let only = crate::conflict::in_conflict(&self.components(), diagnosis);
        let mut t = self.clone();
        let r = t.solve_selected(Some(&only));
        if !r.converged && crate::conflict::worth_retrying(r.status) {
            let tolerance = crate::numerics::RESIDUAL_TOL;
            let mut plain = self.plain_params();
            let reach = if self.workplanes.is_empty() {
                self.unmet_reach(Some(&only), tolerance)
            } else {
                self.plain_reach(&plain, Some(&only), tolerance, |_| true)
            };
            let mut next = crate::numerics::uniform(crate::conflict::NUDGE_SEED);
            crate::restart::nudge(&mut plain, &reach, crate::conflict::NUDGE, &mut next);
            let mut u = self.clone();
            u.set_plain_params(&plain);
            if u.solve_selected(Some(&only)).converged {
                t = u;
            }
        }
        (t.plain_params() != self.plain_params()).then_some(t)
    }

    /// What `constraint` (a dimension, not necessarily in the sketch)
    /// measures in the current geometry (see [`SpaceConstraint::measure`]).
    /// `None` also for one that does not fit the sketch
    /// ([`SpaceSketch::check_constraint`]).
    pub fn measure_constraint(&self, constraint: &SpaceConstraint) -> Option<f64> {
        self.check_constraint(constraint).ok()?;
        if on_workplanes(constraint) {
            return self.measure_with_planes(constraint);
        }
        constraint.measure(&self.params, &self.entities)
    }

    /// How the driven dimension `driven` follows the driving ones (see
    /// [`crate::sensitivity`] and [`crate::Sketch::sensitivities`]), over
    /// the gauge's effective columns.
    ///
    /// With workplanes, the driving dimensions are those of the numbering of
    /// reports (see [`crate::space3d::workplane`]), those of the planes among
    /// them. `None` also for a dimension that does not fit the sketch
    /// ([`SpaceSketch::check_constraint`]).
    pub fn sensitivities(&self, driven: &SpaceConstraint) -> Option<Vec<(usize, f64)>> {
        if self.check_constraint(driven).is_err() || driven.equation_count(&self.entities) != 1 {
            return None;
        }
        if !self.workplanes.is_empty() {
            return self.sensitivities_with_planes(driven);
        }
        let mut at = driven.clone();
        let value = self.measure_constraint(&at)?;
        at.set_value(value);
        let slope = at.value_slope(0, &self.params, &self.entities);
        let rows = [crate::space3d::solver::row_of(
            &self.entities,
            &self.params,
            &at,
        )];
        let eqs = self.equations();
        let slope_of = |j: usize, row: usize| eqs.driven_slope(j, row, &self.params);
        let by = crate::sensitivity::sensitivities(
            &eqs,
            &self.params,
            &self.fixed,
            &eqs.gauge(),
            &rows[0],
            slope,
            &slope_of,
        )?;
        Some(self.driving(eqs.given(), by))
    }

    /// The derivatives `by`, over the 3D dimensions, as those over what drives
    /// them: what has an expression for its value is driven by what gives its
    /// variables theirs (as a 2D sketch's are).
    pub(crate) fn driving(
        &self,
        given: &crate::variables::Given,
        mut by: Vec<(usize, f64)>,
    ) -> Vec<(usize, f64)> {
        let mut driving: std::collections::BTreeMap<usize, f64> = Default::default();
        while let Some((c, d)) = by.pop() {
            let Some(e) = self.constraint_expression(c) else {
                *driving.entry(c).or_default() += d;
                continue;
            };
            // An unknown variable in it follows, it does not drive.
            let stored = |v: SpaceEntityId| self.params[self.entities[v].param(0)];
            let worth = |v: SpaceEntityId| given.get(&v).map_or(stored(v), |&(value, _)| value);
            e.gradient(&worth, d, &mut |v, d| {
                by.extend(given.get(&v).map(|&(_, giver)| (giver, d)));
            });
        }
        driving.into_iter().collect()
    }

    /// How every parameter follows the dimensions where the sketch stands,
    /// as [`crate::Sketch::derivatives`] has it of a 2D sketch: per parameter,
    /// `(constraint, ∂p/∂v)` for each active dimension it depends on, or
    /// `None` where it is not determined (it can move with no dimension
    /// changing, a representation freedom among those: a plane's normal
    /// length, a cylinder's axis point along its axis); nothing for a held one.
    ///
    /// With workplanes, the parameters are those of the 3D sketch and then of
    /// each workplane's sketch in turn (as
    /// [`crate::interchange::Model::numbers`] has them), and the dimensions
    /// those of the numbering of reports (see [`crate::space3d::workplane`]).
    pub fn derivatives(&self) -> crate::Derivatives {
        if !self.workplanes.is_empty() {
            return self.derivatives_with_planes();
        }
        let eqs = self.equations();
        let slope_of = |j: usize, row: usize| eqs.driven_slope(j, row, &self.params);
        let all = crate::sensitivity::parameter_derivatives(
            &eqs,
            &self.params,
            &self.fixed,
            &eqs.gauge(),
            &slope_of,
        );
        let into = |d: Option<Vec<(usize, f64)>>| d.map(|by| self.driving(eqs.given(), by));
        all.into_iter().map(into).collect()
    }

    /// Dimensions that would define the sketch fully, as it stands (see
    /// [`crate::Sketch::auto_dimensions`]): what unknown variables are worth;
    /// a datum (the first point that cannot move, else the first point, `Fixed`
    /// first if it can move); then entity by entity a line's length, a sphere's, cylinder's,
    /// circle's or arc's radius, the angle of a cone, the radii of a torus, a
    /// plane's normal and its distance from the datum, the angles of the axis of
    /// a cylinder, a cone or a torus to the x, y and z axes
    /// ([`SpaceConstraint::AxisAngle`]), and the x, y and z distances of its
    /// points (an apex, a centre and a spline's control points among them) from
    /// the datum; then, of each workplane that moves, the same distances of the
    /// points of its sketch, which turn it.
    ///
    /// The entities are those of this sketch, and `datum` is a point of one of
    /// them (one of a workplane is not taken): what a workplane's sketch still
    /// needs on the plane, its own [`crate::Sketch::auto_dimensions`] says.
    /// What the 3D constraints on the points of workplanes hold is held here.
    ///
    /// # Panics
    ///
    /// If `datum` is no point of the sketch or of one of its workplanes
    /// ([`SpaceSketch::point_position`] has none for it).
    pub fn auto_dimensions(&self, datum: Option<SpacePointRef>) -> Vec<SpaceConstraint> {
        if let Some(datum) = datum {
            let there = self.point_position(datum).is_some();
            assert!(there, "{datum:?} is no point of the sketch");
        }
        let mut space = if self.workplanes.is_empty() {
            let eqs = self.equations();
            crate::autodim::NullBasis::of(&eqs, &self.params, &self.fixed, &eqs.gauge())
        } else {
            self.null_basis_with_planes()
        };
        let datum = datum.filter(|d| d.workplane().is_none());
        let mut out = Vec::new();
        if space.dimension() == 0 {
            return out;
        }
        let live: Vec<usize> = (0..self.entities.len())
            .filter(|&e| !self.is_entity_removed(e))
            .collect();
        let points_of = |e: usize| -> Vec<SpacePointRef> {
            match self.entities[e].kind {
                SpaceEntityKind::SpacePoint => vec![SpacePointRef::Point(e)],
                SpaceEntityKind::SpaceLine => {
                    vec![SpacePointRef::LineStart(e), SpacePointRef::LineEnd(e)]
                }
                SpaceEntityKind::Sphere => vec![SpacePointRef::SphereCenter(e)],
                SpaceEntityKind::SpaceCircle => vec![SpacePointRef::CircleCenter(e)],
                SpaceEntityKind::SpaceArc => vec![SpacePointRef::ArcCenter(e)],
                SpaceEntityKind::Cone => vec![SpacePointRef::ConeApex(e)],
                SpaceEntityKind::Torus => vec![SpacePointRef::TorusCenter(e)],
                SpaceEntityKind::SpaceSpline | SpaceEntityKind::Surface => (0..self.entities[e]
                    .control_point_count)
                    .map(|index| SpacePointRef::Control { spline: e, index })
                    .collect(),
                _ => Vec::new(),
            }
        };
        let stored = |p: SpacePointRef| -> [usize; 3] {
            let (x, y, z) = p.param_indices(&self.entities);
            [x, y, z]
        };
        let held = |p: SpacePointRef, space: &crate::autodim::NullBasis| {
            stored(p).iter().all(|&q| !space.moves(q))
        };
        let mut offer = |c: SpaceConstraint, space: &mut crate::autodim::NullBasis| {
            let one = [c];
            let rows = crate::autodim::rows_of(
                &SpaceEquations::new(&self.entities, &one),
                &self.params,
                &self.fixed,
            );
            let [c] = one;
            if space.take(&rows) {
                out.push(c);
            }
        };
        let measured = |mut c: SpaceConstraint| {
            if let Some(m) = c.measure(&self.params, &self.entities) {
                c.set_value(m);
            }
            c
        };
        // What unknown variables are worth comes first.
        for &e in &live {
            if self.entities[e].kind == SpaceEntityKind::Variable {
                let value = SpaceConstraint::VariableValue {
                    variable: e,
                    value: 0.0,
                };
                offer(measured(value), &mut space);
            }
        }
        let all: Vec<SpacePointRef> = live.iter().flat_map(|&e| points_of(e)).collect();
        let Some(datum) = datum
            .or_else(|| all.iter().copied().find(|&p| held(p, &space)))
            .or_else(|| all.first().copied())
        else {
            return out;
        };
        if !held(datum, &space) {
            let (x, y, z) = datum.point_coords(&self.params, &self.entities);
            offer(SpaceConstraint::fix_point(datum, x, y, z), &mut space);
        }
        for &e in &live {
            if space.dimension() == 0 {
                break;
            }
            let start = self.entities[e].param_start;
            match self.entities[e].kind {
                SpaceEntityKind::SpaceLine => offer(
                    measured(SpaceConstraint::LineLength {
                        line: e,
                        length: 0.0,
                    }),
                    &mut space,
                ),
                SpaceEntityKind::Sphere => offer(
                    measured(SpaceConstraint::SphereRadius {
                        sphere: e,
                        radius: 0.0,
                    }),
                    &mut space,
                ),
                SpaceEntityKind::Cone => offer(
                    measured(SpaceConstraint::ConeAngle {
                        cone: e,
                        angle: 0.0,
                    }),
                    &mut space,
                ),
                SpaceEntityKind::Torus => {
                    offer(
                        measured(SpaceConstraint::TorusMajorRadius {
                            torus: e,
                            radius: 0.0,
                        }),
                        &mut space,
                    );
                    offer(
                        measured(SpaceConstraint::TorusMinorRadius {
                            torus: e,
                            radius: 0.0,
                        }),
                        &mut space,
                    )
                }
                SpaceEntityKind::Cylinder => offer(
                    measured(SpaceConstraint::CylinderRadius {
                        cylinder: e,
                        radius: 0.0,
                    }),
                    &mut space,
                ),
                SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc => offer(
                    measured(SpaceConstraint::CircleRadius {
                        circle: e,
                        radius: 0.0,
                    }),
                    &mut space,
                ),
                SpaceEntityKind::Plane => {
                    let n = &self.params[start..start + 3];
                    offer(
                        SpaceConstraint::PlaneNormal {
                            plane: e,
                            nx: n[0],
                            ny: n[1],
                            nz: n[2],
                        },
                        &mut space,
                    );
                    offer(
                        measured(SpaceConstraint::PointPlaneDistance {
                            point: datum,
                            plane: e,
                            distance: 0.0,
                        }),
                        &mut space,
                    );
                }
                _ => {}
            }
            if matches!(
                self.entities[e].kind,
                SpaceEntityKind::Cylinder | SpaceEntityKind::Cone | SpaceEntityKind::Torus
            ) {
                for (dx, dy, dz) in [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)] {
                    let angle = SpaceConstraint::AxisAngle {
                        shape: e,
                        dx,
                        dy,
                        dz,
                        angle_rad: 0.0,
                    };
                    offer(measured(angle), &mut space);
                }
            }
            for p in points_of(e) {
                if p == datum {
                    continue;
                }
                for (dx, dy, dz) in [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)] {
                    offer(
                        measured(SpaceConstraint::PointDistanceAlongDir {
                            p1: p,
                            p2: datum,
                            dx,
                            dy,
                            dz,
                            distance: 0.0,
                        }),
                        &mut space,
                    );
                }
            }
        }
        // A plane that moves is turned by where the points of its sketch are.
        for (w, plane) in self.workplanes.iter().enumerate() {
            if plane.frame.is_none() {
                continue;
            }
            let sketch = &plane.sketch;
            let points = (0..sketch.entities.len())
                .filter(|&e| !sketch.is_entity_removed(e))
                .filter(|&e| sketch.entities[e].kind == crate::entity::EntityKind::Point);
            for e in points {
                if space.dimension() == 0 {
                    break;
                }
                let p = SpacePointRef::on(w, crate::entity::PointRef::Point(e));
                for (dx, dy, dz) in [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)] {
                    let mut c = SpaceConstraint::PointDistanceAlongDir {
                        p1: p,
                        p2: datum,
                        dx,
                        dy,
                        dz,
                        distance: 0.0,
                    };
                    if let Some(m) = self.measure_with_planes(&c) {
                        c.set_value(m);
                    }
                    if space.take(&[self.row_with_planes(&c)]) {
                        out.push(c);
                    }
                }
            }
        }
        out
    }

    /// Puts 3D constraint `index` on its other branch, and every other
    /// constraint on the branch it is on, as [`crate::Sketch::flip`] does in
    /// 2D: a line parallel to another line, to a direction, or along a
    /// plane's normal runs the other way.
    ///
    /// `None` when the constraint is not active, is not one of the sketch's
    /// own 3D constraints, or has no branch a flip reaches: the sense of a
    /// plane's normal or a cylinder's axis is how the entity is stored, not
    /// where it is, and an angle in space has no sense to turn over.
    ///
    /// It gets there as a dimension jump does, on a copy in which the
    /// constraint is the distance of the line's end from its start along the
    /// direction it runs with now, taken to minus itself; then the sketch is
    /// solved from where the copy is. When the copy cannot get there without
    /// turning another constraint over, or the sketch does not solve from
    /// there, the sketch is left as it was and the result says why.
    pub fn flip(&mut self, index: usize) -> Option<SolveResult> {
        self.flip_with(index, &SolveOptions::default())
    }

    /// [`SpaceSketch::flip`] with explicit [`SolveOptions`].
    pub fn flip_with(&mut self, index: usize, options: &SolveOptions) -> Option<SolveResult> {
        if index >= self.constraints.len()
            || self.constraint_state(index) != ConstraintState::Active
        {
            return None;
        }
        let triple = |e: SpaceEntityId, k: usize| {
            let at = self.entities[e].param_start + k;
            glam::DVec3::new(self.params[at], self.params[at + 1], self.params[at + 2])
        };
        let along = |line: SpaceEntityId| triple(line, 3) - triple(line, 0);
        let (line, direction) = match self.constraints[index] {
            SpaceConstraint::LineParallelLine(a, b) => (b, along(a)),
            SpaceConstraint::LineParallelToDir { line, dx, dy, dz } => {
                (line, glam::DVec3::new(dx, dy, dz))
            }
            SpaceConstraint::LinePerpendicularPlane { line, plane } => (line, triple(plane, 0)),
            _ => return None,
        };
        let direction = direction.normalize_or_zero();
        let from = along(line).dot(direction);
        if direction == glam::DVec3::ZERO || from == 0.0 || !from.is_finite() {
            return None;
        }
        let mut t = self.clone();
        t.replace_constraint(
            index,
            SpaceConstraint::PointDistanceAlongDir {
                p1: SpacePointRef::LineEnd(line),
                p2: SpacePointRef::LineStart(line),
                dx: direction.x,
                dy: direction.y,
                dz: direction.z,
                distance: from,
            },
        );
        t.set_constraint_value(index, -from);
        let options = &crate::sketch::once(options);
        let on_the_way = t.solve_with(options);
        if !crate::jump::arrived(&on_the_way) {
            return Some(on_the_way);
        }
        let (before, pending) = (self.plain_params(), std::mem::take(&mut self.pending));
        self.set_plain_params(&t.plain_params());
        let mut result = self.solve_with(options);
        if !crate::jump::arrived(&result) {
            self.set_plain_params(&before);
            self.pending = pending;
        }
        result.iterations += on_the_way.iterations;
        Some(result)
    }

    /// A what-if probe of the sketch at its current parameters (see
    /// [`crate::whatif`] and [`crate::Sketch::what_if`]).
    pub fn what_if(&self) -> SpaceWhatIf<'_> {
        if !self.workplanes.is_empty() {
            return SpaceWhatIf {
                sketch: self,
                probe: None,
            };
        }
        let eqs = self.equations();
        let gauge = eqs.gauge();
        let probe = crate::whatif::Probe::new(eqs, self.params.clone(), self.fixed.clone(), gauge);
        SpaceWhatIf {
            sketch: self,
            probe: Some(probe),
        }
    }

    /// The constraints that conflict, as minimal sets with a suggestion
    /// each (see [`crate::conflict`] and [`crate::Sketch::conflicts`]). A
    /// solve that only gets there by collapsing geometry (a line of no
    /// length, a plane normal or cylinder axis of no length, a radius of
    /// zero) counts as failing, as it does for [`SpaceSketch::solve`];
    /// geometry that was collapsed before, as the host drew it, does not.
    /// A test whose solve stalls is tried again from a start nudged off
    /// the sketch, as in 2D.
    ///
    /// With workplanes, the constraints are those of the numbering of reports
    /// (see [`crate::space3d::workplane`]).
    pub fn conflicts(&self) -> Vec<crate::conflict::Conflict> {
        let planes = self.workplanes.iter().map(|w| w.sketch.constraints.len());
        let count = self.constraints.len() + planes.sum::<usize>();
        let active: Vec<usize> = (0..count)
            .filter(|&c| self.slot_state(c) == ConstraintState::Active)
            .collect();
        let size = crate::numerics::extent(&self.plain_params());
        let fails = |on: &[usize]| {
            let mut t = self.clone();
            for &c in &active {
                if on.binary_search(&c).is_err() {
                    t.set_slot_enabled(c, false);
                }
            }
            let start = t.plain_params();
            let r = t.solve();
            if r.converged || !crate::conflict::worth_retrying(r.status) {
                return !r.converged;
            }
            t.set_plain_params(&start);
            t.drift_free_params(crate::conflict::NUDGE * size, crate::conflict::NUDGE_SEED);
            !t.solve().converged
        };
        // (Where the sketch stands: a hint, for a component that fails.)
        let here = if self.workplanes.is_empty() {
            let eqs = self.equations();
            system::diagnose(&eqs, &self.params, &self.fixed, &eqs.gauge())
        } else {
            self.diagnose_planes_here()
        };
        let mut groups = crate::conflict::conflicting_groups(&here);
        // A limit joins what it is between: it can be what does not go.
        let mut components = if self.workplanes.is_empty() {
            system::components(&self.equations().with_limits(), &self.params)
        } else {
            self.components_with_planes_limited()
        };
        // So can what gives a dimension its value, and without it there would
        // be none to disagree with.
        let eqs = self.equations();
        for slots in groups.iter_mut().chain(&mut components) {
            self.add_givers(slots, eqs.given());
        }
        crate::conflict::find_conflicts(&components, &groups, &fails)
    }

    /// Adds to the constraints `slots` (of the numbering of reports) those
    /// that give the variables of the 3D dimensions among them their values,
    /// and what those are worked out from in turn; ascending.
    fn add_givers(&self, slots: &mut Vec<usize>, given: &crate::variables::Given) {
        let mut next = 0;
        while next < slots.len() {
            let variables = self.constraint_expression(slots[next]).map(Expr::variables);
            for v in variables.into_iter().flatten() {
                if let Some(&(_, giver)) = given.get(&v) {
                    if !slots.contains(&giver) {
                        slots.push(giver);
                    }
                }
            }
            next += 1;
        }
        slots.sort_unstable();
    }

    /// What is wrong with the sketch, and what would mend it, as
    /// [`crate::Sketch::advise`] has it of a 2D sketch (see
    /// [`crate::advice`]): each conflict, with the value each of its
    /// dimensions would mend it at (the sketch solved without that dimension
    /// measures it so, and given it the dimension is in no conflict) and each
    /// of its members to take out; each redundant constraint that is in no
    /// conflict, to take out; and, for a sketch that can still move, the
    /// entities that can and the dimensions that would define it
    /// ([`SpaceSketch::auto_dimensions`]).
    ///
    /// With workplanes, the constraints and the entities are those of the
    /// numbering of reports (see [`crate::space3d::workplane`]), a dimension
    /// of a workplane's sketch among them; the dimensions offered are 3D ones,
    /// and what a workplane's sketch still needs is not among them.
    pub fn advise(&self) -> Vec<crate::advice::Advice<SpaceConstraint>> {
        use crate::advice::{Advice, Fix, Problem};
        let mut out = Vec::new();
        let conflicts = self.conflicts();
        for conflict in &conflicts {
            let mut fixes = Vec::new();
            for &c in &conflict.constraints {
                fixes.extend(self.value_that_mends(c));
                fixes.push(Fix::Remove { constraint: c });
            }
            out.push(Advice {
                problem: Problem::Conflict {
                    constraints: conflict.constraints.clone(),
                },
                fixes,
            });
        }
        let in_conflict = |c: &usize| conflicts.iter().any(|k| k.constraints.contains(c));
        let d = self.diagnose();
        // Not one that is dependent only where the geometry stands
        // (`Singular`): taken out, the geometry off that place lacks it.
        let status = (!d.redundant.is_empty()).then(|| self.status());
        let singular = |c: &usize| {
            (status.as_ref())
                .is_some_and(|s| s.constraints[*c] == crate::ConstraintStatus::Singular)
        };
        for &c in d
            .redundant
            .iter()
            .filter(|c| !in_conflict(c) && !singular(c))
        {
            out.push(Advice {
                problem: Problem::Redundant { constraint: c },
                fixes: vec![Fix::Remove { constraint: c }],
            });
        }
        if d.dof > 0 {
            let freedoms = self.freedoms();
            let entities = (freedoms.iter().enumerate())
                .filter(|(_, f)| f.as_ref().is_some_and(|f| !f.motions.is_empty()))
                .map(|(id, _)| id)
                .collect();
            out.push(Advice {
                problem: Problem::UnderDefined {
                    dof: d.dof,
                    entities,
                },
                fixes: (self.auto_dimensions(None).into_iter())
                    .map(|constraint| Fix::Add { constraint })
                    .collect(),
            });
        }
        out
    }

    /// The value of dimension `slot` (of the numbering of reports), of a
    /// conflict, that the rest of the sketch make it, as
    /// [`crate::Sketch::advise`] finds it (and checks it: where the sketch
    /// solved without it).
    fn value_that_mends(&self, slot: usize) -> Option<crate::advice::Fix<SpaceConstraint>> {
        let now = self.slot_value(slot)?;
        let mut without = self.clone();
        without.set_slot_enabled(slot, false);
        if !without.solve().converged {
            return None;
        }
        let value = without.measure_slot(slot)?;
        let mut mended = without;
        mended.set_slot_enabled(slot, true);
        if !mended.set_slot_value(slot, value) {
            return None;
        }
        let still = (mended.conflicts().iter()).any(|k| k.constraints.contains(&slot));
        (!still).then_some(crate::advice::Fix::SetValue {
            constraint: slot,
            value,
            now,
        })
    }

    /// How each entity can still move, in geometric terms (see
    /// [`crate::freedom`] and [`crate::Sketch::freedoms`]). A plane's
    /// normal length and a cylinder's axis point sliding along its axis are
    /// the way they are stored, not motions.
    ///
    /// With workplanes, the entities are those of the numbering of reports (see
    /// [`crate::space3d::workplane`]), and the motions of one of a workplane are
    /// in space: its turns are about the plane's normal.
    pub fn freedoms(&self) -> Vec<Option<crate::freedom::EntityFreedom<crate::freedom::Motion3>>> {
        if !self.workplanes.is_empty() {
            return self.freedoms_with_planes();
        }
        let eqs = self.equations();
        let spaces = crate::status::motion_spaces(
            &eqs,
            &self.params,
            &self.fixed,
            &eqs.gauge(),
            self.entities.len(),
            &|e| self.entities[e].params(),
            true,
        );
        let frame = |e: usize| {
            (!self.is_entity_removed(e)).then(|| {
                let entity = &self.entities[e];
                crate::freedom::frame_3d(entity.kind, &self.params[entity.params()])
            })
        };
        crate::freedom::freedoms_of(&spaces, &frame, crate::freedom::to_3d)
    }

    /// Per-parameter mobility at the current configuration, as
    /// [`crate::Sketch::mobility`] has it: whether a parameter can still move
    /// with every constraint kept, to first order. Of the parameters of this
    /// sketch, then those of each workplane's sketch in turn. A way a
    /// parameter is stored (a plane's normal along itself, the point of a
    /// cylinder's axis along the axis) moves none.
    pub fn mobility(&self) -> Vec<bool> {
        if !self.workplanes.is_empty() {
            return self.mobility_with_planes();
        }
        let eqs = self.equations();
        crate::mobility::mobility_with(&eqs, &self.params, &self.fixed, &eqs.gauge())
    }

    /// The state of every entity and constraint at the current parameters
    /// (see [`crate::status`] and [`crate::Sketch::status`]). An entity is
    /// under-defined only by a physical motion: a plane's normal length
    /// and a cylinder's axis point sliding along its axis are the way they
    /// are stored, not freedoms.
    ///
    /// A constraint that could go where the geometry stands, but not at a
    /// configuration of the same relations away from it (every dimension set
    /// to what it measures there), is
    /// [`Singular`](crate::ConstraintStatus::Singular), dependent only where
    /// the geometry stands: a point on a plane and on a sphere where the
    /// sphere touches the plane, say, as [`crate::Sketch::status`] has it.
    ///
    /// With workplanes, the entities and the constraints are those of the
    /// numbering of reports (see [`crate::space3d::workplane`]). A constraint of
    /// a workplane that is removable only where the geometry stands is
    /// [`crate::ConstraintStatus::Redundant`] here: no witness is looked for.
    pub fn status(&self) -> crate::status::Status {
        if !self.workplanes.is_empty() {
            return self.status_with_planes();
        }
        let eqs = self.equations();
        let witness = |candidates: &[usize], rank: usize| {
            let w = self.witness()?;
            // At a generic configuration no set of constraints has a lower
            // rank than here: with the same rank overall, every constraint
            // that could go here can go there too.
            let eqs = w.equations();
            let gauge = eqs.gauge();
            let (there, spares) = crate::status::diagnose(&eqs, &w.params, &w.fixed, &gauge);
            if there.rank == rank {
                return Some(candidates.to_vec());
            }
            Some(crate::status::removable(
                &eqs, &w.params, &w.fixed, &gauge, &spares, candidates,
            ))
        };
        let removed = |e: usize| self.is_entity_removed(e);
        let of_constraint = |c: usize| {
            self.constraints[c]
                .references()
                .into_iter()
                .map(|(e, _)| e)
                .collect()
        };
        let mut status = crate::status::status_of(
            &eqs,
            &self.params,
            &self.fixed,
            &eqs.gauge(),
            crate::status::Entities {
                witness: Some(&witness),
                removed: &removed,
                count: self.entities.len(),
                params_of: &|e| self.entities[e].params(),
                of_constraint: &of_constraint,
                settle: &|d| self.settled(d).map(|t| t.params),
            },
        );
        // A limit is no equation of those. It is kept or it is not.
        for c in eqs.limits() {
            status.constraints[c] = crate::status::kept(eqs.passed_by(c, &self.params));
        }
        status
    }

    /// The sketch at a configuration of the same relations away from where it
    /// stands, as [`crate::Sketch`]'s witness is: every dimension and hold
    /// set aside, the free geometry moved off by a tenth of its size and
    /// solved, then each given back with what it measures there. `None` when
    /// that solve does not converge, or comes out with a line of no length
    /// or a round entity of no radius (where the rank drops for no relation's
    /// sake). Of a sketch without workplanes.
    fn witness(&self) -> Option<SpaceSketch> {
        let mut w = self.clone();
        // (What dimensions with expressions say of each other is kept.)
        let dimensions: Vec<usize> = (0..w.constraints.len())
            .filter(|&c| w.constraint_state(c) == ConstraintState::Active)
            .filter(|&c| self.constraint_expression(c).is_none())
            .filter(|&c| {
                w.constraints[c].value().is_some()
                    || matches!(w.constraints[c], SpaceConstraint::Fixed { .. })
            })
            .collect();
        let scale = crate::numerics::extent(&self.params).max(f64::MIN_POSITIVE);
        for &c in &dimensions {
            w.set_constraint_enabled(c, false);
        }
        w.drift_free_params(0.1 * scale, 0x5717_E55E);
        if !w.solve().converged || w.has_collapsed(1e-6 * scale) {
            return None;
        }
        for &c in &dimensions {
            w.set_constraint_enabled(c, true);
            if let SpaceConstraint::Fixed { point, .. } = w.constraints[c] {
                let (x, y, z) = point.point_coords(&w.params, &w.entities);
                w.constraints[c] = SpaceConstraint::Fixed { point, x, y, z };
            } else {
                let measured = w.measure(c)?;
                w.constraints[c].set_value(measured);
            }
        }
        Some(w)
    }

    /// Whether a line is shorter than `tiny`, or a sphere, a cylinder, a
    /// circle or an arc of a smaller radius.
    fn has_collapsed(&self, tiny: f64) -> bool {
        (self.entities.iter().enumerate())
            .filter(|&(id, _)| !self.is_entity_removed(id))
            .any(|(_, e)| {
                let p = &self.params[e.params()];
                match e.kind {
                    SpaceEntityKind::SpaceLine => {
                        let d = [p[3] - p[0], p[4] - p[1], p[5] - p[2]];
                        d.iter().map(|v| v * v).sum::<f64>().sqrt() < tiny
                    }
                    SpaceEntityKind::Sphere => p[3].abs() < tiny,
                    SpaceEntityKind::Cylinder => p[6].abs() < tiny,
                    SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc => {
                        p.get(3).is_some_and(|r| r.abs() < tiny)
                    }
                    _ => false,
                }
            })
    }

    // ── Solver ────────────────────────────────────────────────────────────────

    /// Run the Newton-Raphson solver on this sketch (per connected
    /// component; the current parameters are the warm start).
    ///
    /// A component that does not converge gets its starting parameters
    /// back; use [`SpaceSketch::solve_with`] to keep the last iterate
    /// instead.
    pub fn solve(&mut self) -> SolveResult {
        self.solve_with(&SolveOptions::default())
    }

    /// [`SpaceSketch::solve`] with explicit [`SolveOptions`] (tolerance,
    /// iteration limit, what a failed solve leaves behind).
    ///
    /// A solve that does not arrive — it stalls, runs out of iterations,
    /// or lands on another branch
    /// ([`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)) —
    /// and has a dimension changed by
    /// [`SpaceSketch::set_constraint_value`] since the last solve that
    /// did arrive walks that change there a step at a time instead: from
    /// the value the last solve met to the value asked for, halving a
    /// step that fails, down to a thirty-second of the whole change. A
    /// solve that arrives in one go is untouched by this, down to the
    /// last bit and the iteration count.
    ///
    /// When even the walk cannot get there, the values stay the ones the
    /// host asked for and the status is the one the direct solve ended
    /// with. What the geometry is depends on what that solve had in hand:
    /// a solve that converged on another branch found a solution of the
    /// constraints, and that solution is given back, flip and all; a
    /// solve that did not converge had nothing, so the geometry stays at
    /// the furthest configuration the walk reached and `converged` is
    /// `false` — what the host sees is how far their value got.
    ///
    /// With workplanes (see [`crate::space3d::workplane`]), a workplane that no
    /// active 3D constraint names a point of is solved by its own sketch's
    /// [`crate::Sketch::solve_with`], and the rest together, a jump of a
    /// dimension of either walked as above. The result is that of all of it:
    /// converged if every part did, the largest residual, the iterations of
    /// all, the most serious status, and the highest priority level met.
    pub fn solve_with(&mut self, options: &SolveOptions) -> SolveResult {
        if !self.workplanes.is_empty() {
            return self.solve_planes(options);
        }
        // A solved drawing, its holds since moved alike, moved with them, and
        // a rough one moved by much more than it is off (as a 2D one is: see
        // `Sketch::solve_with`).
        let before = self.params.clone();
        let moved = self.moved_with_holds(&before, options.tolerance);
        if let Some(moved) = &moved {
            self.params.clone_from(moved);
        }
        let mut first = crate::jump::solve(self, options);
        if let Some(moved) = moved.as_ref().filter(|_| !first.converged) {
            // A failed solve puts the drawing back where the host had it.
            for (p, (m, b)) in moved.iter().zip(&before).enumerate() {
                if m != b {
                    self.params[p] = *b;
                }
            }
        }
        if moved.is_some()
            && !crate::jump::arrived(&first)
            && first.status != crate::numerics::SolveStatus::Interrupted
        {
            // Again from where it was drawn.
            let mut t = self.clone();
            t.params = before;
            let again = crate::jump::solve(&mut t, options);
            if crate::jump::arrived(&again) {
                (self.params, self.pending) = (t.params, t.pending);
                first = SolveResult {
                    iterations: first.iterations + again.iterations,
                    ..again
                };
            }
        }
        let reach = |sk: &Self| sk.unmet_reach(None, options.tolerance);
        let again = |sk: &mut Self| crate::jump::solve(sk, options);
        crate::restart::restarted(self, first, options.restarts, reach, again)
    }

    /// The geometry `at`, each component of it whose held points have all
    /// been moved by one and the same amount moved with them, as a 2D
    /// sketch's is (see [`crate::Sketch::solve_with`]): every free point of
    /// it by that much; only a component whose other constraints are met at
    /// `at` to `tolerance` (it was solved), or that is off them by much less
    /// than its holds moved ([`crate::sketch::Moved::FAR`]). Not a component that a
    /// hold that has not moved or a held point anchors, nor one with a plane
    /// in it (whose distance from the origin a move changes by its normal).
    /// `None` when no component is so. Of a sketch without workplanes.
    fn moved_with_holds(&self, at: &[f64], tolerance: f64) -> Option<Vec<f64>> {
        let eqs = self.equations();
        use crate::system::Equations as _;
        use glam::DVec3;
        let mut moved = at.to_vec();
        let mut any = false;
        for group in system::components(&eqs, at) {
            let mut offsets = group.iter().filter_map(|&c| match self.constraints[c] {
                SpaceConstraint::Fixed { point, x, y, z } if eqs.equation_count(c) > 0 => {
                    let (px, py, pz) = point.point_coords(at, &self.entities);
                    Some(DVec3::new(x - px, y - py, z - pz))
                }
                _ => None,
            });
            let Some(by) = offsets.next() else {
                continue;
            };
            let near = |off: DVec3| (off - by).length() <= 1e-9 * (1.0 + by.length());
            if by == DVec3::ZERO || !offsets.all(near) {
                continue;
            }
            let rest: Vec<usize> = (group.iter().copied())
                .filter(|&c| !matches!(self.constraints[c], SpaceConstraint::Fixed { .. }))
                .collect();
            let residuals = system::eval_residuals(&eqs, &rest, at);
            let unit = system::equation_unit(&eqs, &rest, at);
            let solved = crate::numerics::rms(&residuals) <= tolerance * unit;
            let far =
                by.length() > crate::sketch::Moved::FAR * crate::numerics::largest(&residuals);
            if !solved && !far {
                continue;
            }
            let touched = system::touched_params(&eqs, &group, at);
            let touches = |e: &SpaceEntity| {
                (0..e.param_count()).any(|k| touched.binary_search(&(e.param_start + k)).is_ok())
            };
            let present = (self.entities.iter().enumerate())
                .filter(|&(id, _)| !self.is_entity_removed(id))
                .map(|(_, e)| e);
            if present
                .clone()
                .any(|e| e.kind == SpaceEntityKind::Plane && touches(e))
            {
                continue;
            }
            // The coordinates of its points, those the component touches.
            let points: Vec<(usize, usize)> = present
                .flat_map(|e| (0..3 * translated(e)).map(move |k| (e.param_start + k, k)))
                .filter(|&(p, _)| touched.binary_search(&p).is_ok())
                .collect();
            if points.iter().any(|&(p, _)| self.fixed[p]) {
                continue;
            }
            for (p, k) in points {
                moved[p] += by[k % 3];
            }
            any = true;
        }
        any.then_some(moved)
    }

    /// What a restart of a solve of the components `only` moves, and how far
    /// (see [`crate::restart::unmet_reach`]); of a sketch without workplanes.
    fn unmet_reach(&self, only: Option<&[usize]>, tolerance: f64) -> Vec<(usize, f64)> {
        let (eqs, params) = (self.equations(), &self.params);
        let components = system::components(&eqs, params);
        crate::restart::unmet_reach(&eqs, &components, only, params, &self.fixed, tolerance)
    }

    /// One solve of the whole sketch from the geometry as it stands — every
    /// priority level in turn, as a 2D sketch is solved — with no walking of
    /// a jump.
    fn solve_all(&mut self, options: &SolveOptions) -> SolveResult {
        // Gauge fix before iterating: the solver's variable space is the
        // (unit normal, offset) representation.
        self.normalize_planes();
        let levels = self.soft_levels();
        if levels.is_empty() {
            return self.solve_selected_inner(None, options);
        }
        let signature = crate::branch::of_system(&self.equations(), &self.params);
        // The constraints that have to hold, first and on their own.
        let mut result = self.solve_up_to(0, options);
        if result.converged {
            let mut satisfied = 0;
            for level in levels {
                let before = self.params.clone();
                let attempt = self.solve_up_to(level, options);
                if !attempt.converged {
                    // This level and every level above it are out; the
                    // geometry stays where the level below left it.
                    self.params = before;
                    break;
                }
                satisfied = level;
                result = attempt;
            }
            result.satisfied_level = satisfied;
        }
        crate::branch::flag_turn_over(
            &self.equations(),
            &self.params,
            &signature,
            &mut result.status,
        );
        result
    }

    /// Solve with every active constraint of priority `level` or below, from
    /// the geometry as it stands, the branch not watched.
    fn solve_up_to(&mut self, level: u16, options: &SolveOptions) -> SolveResult {
        let states = self.states_up_to(level);
        // (Of the fields, so that the parameters can be lent apart.)
        let eqs = SpaceEquations::with_states(
            &self.entities,
            &self.constraints,
            &states,
            &self.ranges,
            &self.expressions,
        );
        let components = system::components(&eqs, &self.params);
        crate::space3d::solver::solve_within(
            &eqs,
            &mut self.params,
            &self.fixed,
            Parts::Given(&components),
            None,
            options,
        )
    }

    /// Begin dragging `handles`, points of this sketch the cursors are to
    /// carry, as [`crate::Sketch::begin_drag`] does a 2D sketch's: the
    /// constraints are kept, each handle taken as near its cursor as they
    /// let it, the rest moved as little as that takes, and no frame turns the
    /// sketch over onto another branch (see [`crate::drag`]). Nothing moves
    /// here. Beginning a drag ends any drag already running.
    ///
    /// With workplanes, a handle may be a point of one
    /// ([`SpacePointRef::on`]), and the drag is of the 3D sketch and its
    /// workplanes as one: the 3D constraints on the points of a plane's
    /// sketch are followed, its weak dimensions let go as the 3D sketch's
    /// are, and a workplane that moves ([`SpaceSketch::free_workplane`]) turns
    /// and slides as they take it. Such a drag does not stop at limits yet:
    /// the solve at its end meets them. A handle that is not there makes a
    /// drag whose frames move nothing.
    ///
    /// ```
    /// use gcs::rigid3d::Cursor;
    /// use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    /// use glam::DVec3;
    ///
    /// // A point 5 from a held one, dragged towards (0, 0, 9): it stays 5
    /// // away, as near the cursor as that lets it, and held at the end a few
    /// // frames more comes up to the top, (0, 0, 5).
    /// let mut sk = SpaceSketch::new();
    /// let held = sk.add_point(0.0, 0.0, 0.0);
    /// sk.fix_entity(held);
    /// let p = sk.add_point(3.0, 4.0, 0.0);
    /// sk.add_constraint(SpaceConstraint::point_distance(held, p, 5.0));
    /// let drag = sk.begin_drag(&[SpacePointRef::Point(p)]);
    /// let (from, to) = (DVec3::new(3.0, 4.0, 0.0), DVec3::new(0.0, 0.0, 9.0));
    /// for k in 1..=20 {
    ///     sk.drag_to(&drag, &[Cursor::At(from.lerp(to, k as f64 / 20.0))]);
    /// }
    /// for _ in 0..6 {
    ///     sk.drag_to(&drag, &[Cursor::At(to)]);
    /// }
    /// assert!(sk.end_drag(drag).converged);
    /// let (x, y, z) = SpacePointRef::Point(p).point_coords(&sk.params, &sk.entities);
    /// assert!((z - 5.0).abs() < 1e-6 && x.hypot(y) < 1e-3);
    /// ```
    pub fn begin_drag(&mut self, handles: &[SpacePointRef]) -> SpaceDrag {
        let id = self.drags + 1;
        self.drags = id;
        self.drag = None;
        let movable = |h: &SpacePointRef| {
            h.workplane().is_none()
                && (self.entities.get(h.entity()))
                    .is_some_and(|e| h.expected_kinds().contains(&e.kind))
                && !self.is_entity_removed(h.entity())
                // (A control point the spline or the patch has, too.)
                && self.point_position(*h).is_some()
        };
        if !self.workplanes.is_empty() {
            // Over the 3D sketch and its workplanes as one.
            self.drag = self.begin_joint_drag(id, handles);
        } else if handles.iter().all(movable) {
            let pulled = self.pulled(handles);
            let states = self.drag_states();
            let eqs = self.equations_with(&states);
            let plans = system::Plans::new(&eqs, &self.params);
            let weights = self.param_weights(&eqs);
            self.drag = Some(crate::drag::Session::new(
                id,
                &crate::drag::Spatial(&pulled),
                self.revision,
                &eqs,
                &self.params,
                &self.fixed,
                &plans,
                &|p| weights[p],
            ));
        }
        SpaceDrag {
            id,
            handles: handles.to_vec(),
            budget: None,
        }
    }

    /// The weight of each parameter to a drag of `eqs`: of an unknown variable
    /// next to nothing (see [`crate::variables`]), of the rest one.
    fn param_weights(&self, eqs: &SpaceEquations<'_>) -> Vec<f64> {
        use crate::system::Equations as _;
        let mut weights = vec![1.0_f64; self.params.len()];
        if eqs.has_expressions() {
            let slots = (0..self.constraints.len()).filter(|&c| eqs.equation_count(c) > 0);
            for (param, cost) in eqs.variable_costs(slots, &self.params) {
                weights[param] *= cost;
            }
        }
        weights
    }

    /// The parameters that `handles` are, x, y and z of each in turn.
    fn pulled(&self, handles: &[SpacePointRef]) -> Vec<usize> {
        let each = handles.iter().map(|h| h.param_indices(&self.entities));
        each.flat_map(|(x, y, z)| [x, y, z]).collect()
    }

    /// One frame of a drag: `cursors[i]` is where `drag.handles()[i]` is to
    /// go, a point or, for a cursor that is a pixel of a view, the line under
    /// it ([`crate::rigid3d::Cursor::On`]: how far along it the handle goes is
    /// then up to the sketch). Only the components the handles are in are
    /// solved. A stale token, a cursor for each handle missing or a number
    /// that is not finite moves nothing, and says
    /// [`crate::SolveStatus::Stalled`].
    pub fn drag_to(&mut self, drag: &SpaceDrag, cursors: &[crate::rigid3d::Cursor]) -> DragFrame {
        self.drag_to_with(drag, cursors, &SolveOptions::default())
    }

    /// [`SpaceSketch::drag_to`] with explicit [`SolveOptions`] for the
    /// frame's solves.
    pub fn drag_to_with(
        &mut self,
        drag: &SpaceDrag,
        cursors: &[crate::rigid3d::Cursor],
        options: &SolveOptions,
    ) -> DragFrame {
        use crate::rigid3d::Cursor;
        use glam::DVec3;
        let finite = |c: &Cursor| match *c {
            Cursor::At(at) => at.is_finite(),
            Cursor::On { origin, direction } => {
                origin.is_finite() && direction.is_finite() && direction != DVec3::ZERO
            }
        };
        let live = self.drag.as_ref().is_some_and(|s| s.id == drag.id)
            && cursors.len() == drag.handles.len()
            && cursors.iter().all(finite);
        if !live {
            return DragFrame {
                status: crate::numerics::SolveStatus::Stalled,
                residual: self.whole_residual(),
                iterations: 0,
                tracking_error: f64::INFINITY,
                reached: false,
            };
        }
        let at: Vec<f64> = (cursors.iter())
            .flat_map(|c| match *c {
                Cursor::At(at) => at.to_array(),
                Cursor::On { origin, .. } => origin.to_array(),
            })
            .collect();
        // What is looked at of each handle: all of it, or across the line.
        let seen: Vec<Vec<crate::system::SparseRow>> = (cursors.iter().enumerate())
            .map(|(n, c)| {
                let along = match *c {
                    Cursor::At(_) => DVec3::AXES.to_vec(),
                    Cursor::On { direction, .. } => {
                        let (x, y) = direction.normalize().any_orthonormal_pair();
                        vec![x, y]
                    }
                };
                let row = |axis: DVec3| (0..3).map(|k| (3 * n + k, axis[k])).collect();
                along.into_iter().map(row).collect()
            })
            .collect();
        let aim = crate::drag::Aim {
            at: &at,
            seen: Some(&seen),
        };
        let options = crate::numerics::CoreOptions::from(options);
        if !self.workplanes.is_empty() {
            let mut session = self.drag.take().expect("the session was just checked");
            let frame =
                self.joint_drag_frame(&mut session, &drag.handles, &aim, &options, drag.budget);
            self.drag = Some(session);
            return frame;
        }
        let pulled = self.pulled(&drag.handles);
        let states = self.drag_states();
        let eqs = SpaceEquations::with_states(
            &self.entities,
            &self.constraints,
            &states,
            &self.ranges,
            &self.expressions,
        );
        let plans = system::Plans::new(&eqs, &self.params);
        let weights = self.param_weights(&eqs);
        let weight_of = |p: usize| weights[p];
        let session = self.drag.as_mut().expect("the session was just checked");
        let limited = eqs.limits().next().is_some();
        let before = limited.then(|| (self.params.clone(), session.clone()));
        let frame = crate::drag::frame(
            &eqs,
            &mut self.params,
            &self.fixed,
            &plans,
            session,
            self.revision,
            &crate::drag::Spatial(&pulled),
            &aim,
            &weight_of,
            &options,
            drag.budget,
        );
        let frame = match before {
            Some((start, session)) => {
                let frame = (frame, start, session);
                self.stop_at_limits(frame, &states, &pulled, &aim, &weight_of, &options)
            }
            None => frame,
        };
        // (The planes as they are stored: the same planes.)
        crate::space3d::solver::normalize_planes(&mut self.params, &self.entities, &self.fixed);
        frame
    }

    /// Takes a frame of a drag back to where no limit is passed, as a 2D
    /// sketch's is (see [`crate::drag`]): of `(frame, start, session)`, the
    /// first is what it did with no regard for them, the others the geometry
    /// and the drag before it. The limit passed the furthest is held at its
    /// end and the frame is done again from the start, until none is.
    fn stop_at_limits(
        &mut self,
        (mut frame, start, session): (DragFrame, Vec<f64>, crate::drag::Session),
        states: &[ConstraintState],
        pulled: &[usize],
        aim: &crate::drag::Aim,
        weight_of: &dyn Fn(usize) -> f64,
        options: &crate::numerics::CoreOptions,
    ) -> DragFrame {
        let handles = crate::drag::Spatial(pulled);
        let mut constraints = self.constraints.clone();
        let mut ranges = self.ranges.clone();
        let mut iterations = frame.iterations;
        for _ in 0..crate::drag::STOPS {
            let eqs = SpaceEquations::with_states(
                &self.entities,
                &constraints,
                states,
                &ranges,
                &self.expressions,
            );
            let passed = |limit: usize| {
                let (was, is) = (
                    eqs.passed_by(limit, &start),
                    eqs.passed_by(limit, &self.params),
                );
                (was != is && is.abs() > options.tolerance).then_some((limit, is.abs()))
            };
            let worst = (eqs.limits().filter_map(passed)).max_by(|a, b| a.1.total_cmp(&b.1));
            let Some((limit, _)) = worst else {
                return frame;
            };
            let held = eqs.held(limit, &self.params).expect("it is passed");
            constraints[limit] = held;
            if let Some(range) = ranges.get_mut(limit) {
                *range = None;
            }
            self.params.copy_from_slice(&start);
            self.drag = Some(session.clone());
            let eqs = SpaceEquations::with_states(
                &self.entities,
                &constraints,
                states,
                &ranges,
                &self.expressions,
            );
            let plans = system::Plans::new(&eqs, &self.params);
            frame = crate::drag::frame_held(
                &eqs,
                &mut self.params,
                &self.fixed,
                &plans,
                &handles,
                aim,
                weight_of,
                options,
            );
            iterations += frame.iterations;
            frame.iterations = iterations;
        }
        // Held by more than it can be: it stays where it was.
        self.params = start;
        frame.tracking_error = crate::drag::distance_to(&handles, aim, &self.params);
        frame.reached = false;
        frame
    }

    /// End the drag and solve the whole sketch once more, from where the
    /// drag left it. A weak dimension (one of a priority above zero, which
    /// the drag did not hold: see [`SpaceSketch::set_constraint_priority`])
    /// first takes the value it measures there, so the solve keeps what the
    /// drag made of it. A stale token ends nothing; the solve happens either
    /// way.
    pub fn end_drag(&mut self, drag: SpaceDrag) -> SolveResult {
        if self.drag.as_ref().is_some_and(|s| s.id == drag.id) {
            self.drag = None;
            // A weak dimension takes what the drag made of it.
            for c in self.weak_dimensions() {
                let (Some(was), Some(is)) = (self.constraints[c].value(), self.measure(c)) else {
                    continue;
                };
                if (is - was).abs() > 1e-9 * was.abs().max(1.0) {
                    self.constraints[c].set_value(is);
                }
            }
            // And those of its workplanes, which a drag let go as well.
            for w in &mut self.workplanes {
                w.sketch.keep_dragged_dimensions();
            }
        }
        self.solve()
    }

    /// Localized solve: run Newton only on the selected components
    /// (ordinals into [`SpaceSketch::components`]); `None` selects all.
    /// Unselected components are not iterated and their parameters stay
    /// untouched.
    pub fn solve_selected(&mut self, only: Option<&[usize]>) -> SolveResult {
        self.solve_selected_with(only, &SolveOptions::default())
    }

    /// [`SpaceSketch::solve_selected`] with explicit [`SolveOptions`].
    ///
    /// A localized solve does not walk a dimension jump the way
    /// [`SpaceSketch::solve_with`] does: it solves what is selected,
    /// once. With workplanes it solves the components of the whole, the
    /// constraints of the workplanes in them all at once, whatever their
    /// priority (as a 2D localized solve does).
    pub fn solve_selected_with(
        &mut self,
        only: Option<&[usize]>,
        options: &SolveOptions,
    ) -> SolveResult {
        if !self.workplanes.is_empty() {
            return self.solve_planes_selected(only, options);
        }
        let first = self.solve_selected_once(only, options);
        let reach = |sk: &Self| sk.unmet_reach(only, options.tolerance);
        let again = |sk: &mut Self| sk.solve_selected_once(only, options);
        crate::restart::restarted(self, first, options.restarts, reach, again)
    }

    /// [`SpaceSketch::solve_selected_with`] of a sketch without workplanes,
    /// but for its restarts.
    fn solve_selected_once(
        &mut self,
        only: Option<&[usize]>,
        options: &SolveOptions,
    ) -> SolveResult {
        let result = self.solve_selected_inner(only, options);
        if crate::jump::arrived(&result) {
            // Whatever a host changed has been met: nothing to walk.
            self.pending.clear();
        }
        result
    }

    /// [`SpaceSketch::solve_selected_with`] without the bookkeeping a
    /// jump needs: the solve itself.
    fn solve_selected_inner(
        &mut self,
        only: Option<&[usize]>,
        options: &SolveOptions,
    ) -> SolveResult {
        let plans = self.current_plans();
        let eqs = SpaceEquations::with_states(
            &self.entities,
            &self.constraints,
            &self.states,
            &self.ranges,
            &self.expressions,
        );
        crate::space3d::solver::solve_equations(
            &eqs,
            &mut self.params,
            &self.fixed,
            Parts::Planned(&plans),
            only,
            options,
        )
    }

    /// Incremental re-solve: iterate only the components that contain one of
    /// the `changed_constraints` (indices into [`SpaceSketch::constraints`]),
    /// leaving every other component's parameters untouched. An empty (or
    /// unmatched) selection does not iterate and reports the current
    /// residual state instead — the warm start is the parameter vector as it
    /// stands.
    pub fn solve_incremental(&mut self, changed_constraints: &[usize]) -> SolveResult {
        self.solve_incremental_with(changed_constraints, &SolveOptions::default())
    }

    /// [`SpaceSketch::solve_incremental`] with explicit [`SolveOptions`].
    ///
    /// With workplanes, `changed_constraints` are in the numbering of reports
    /// (see [`crate::space3d::workplane`]), and what is solved is solved as by
    /// [`SpaceSketch::solve_selected_with`].
    pub fn solve_incremental_with(
        &mut self,
        changed_constraints: &[usize],
        options: &SolveOptions,
    ) -> SolveResult {
        if !self.workplanes.is_empty() {
            return self.solve_planes_incremental(changed_constraints, options);
        }
        let plans = self.current_plans();
        let eqs = SpaceEquations::with_states(
            &self.entities,
            &self.constraints,
            &self.states,
            &self.ranges,
            &self.expressions,
        );
        let selected: Vec<usize> = (plans.components())
            .iter()
            .enumerate()
            .filter(|(_, group)| group.iter().any(|c| changed_constraints.contains(c)))
            .map(|(ordinal, _)| ordinal)
            .collect();
        if selected.is_empty() {
            return crate::space3d::solver::residual_report(&eqs, &self.params, options.tolerance);
        }
        let result = crate::space3d::solver::solve_equations(
            &eqs,
            &mut self.params,
            &self.fixed,
            Parts::Planned(&plans),
            Some(&selected),
            options,
        );
        if crate::jump::arrived(&result) {
            // Whatever a host changed has been met: nothing to walk.
            self.pending.clear();
        }
        result
    }

    /// True degrees of freedom: effective free parameters − rank of the
    /// constraint Jacobian at the current parameters (the same account as
    /// [`SpaceSketch::diagnose`], which discounts the representation gauge
    /// of planes and cylinders).
    ///
    /// Redundant equations consume no freedom, so the value does not signal
    /// over-constraint by itself: read the redundant / conflicting sets
    /// from [`SpaceSketch::diagnose`] for that.
    /// [`SpaceSketch::structural_dof_estimate`] is the cheap count.
    pub fn dof(&self) -> i64 {
        self.diagnose().dof
    }

    /// Count-based estimate: (free parameters) − (equations of the active
    /// constraints).
    ///
    /// No factorisation, but only an estimate: it counts raw storage
    /// parameters (a plane has four for three physical freedoms, a cylinder
    /// seven for five) and treats every equation as independent.
    ///
    /// With workplanes, of the parameters and constraints of the workplanes as
    /// well.
    pub fn structural_dof_estimate(&self) -> i64 {
        if !self.workplanes.is_empty() {
            let (free, equations) = self.count_with_planes();
            return free.len() as i64 - equations as i64;
        }
        let free = self.fixed.iter().filter(|&&f| !f).count() as i64;
        free - self.active_equation_count() as i64
    }

    /// Detailed DOF analysis: free parameters, equations, Jacobian rank,
    /// the true DOF, the count-based estimate, and the free parameter
    /// indices.
    ///
    /// With workplanes, of the parameters and constraints of the workplanes as
    /// well: a parameter index counts those of this sketch first, then those of
    /// each workplane's sketch in turn.
    pub fn dof_analysis(&self) -> SpaceDofReport {
        let (free_param_indices, equations) = if self.workplanes.is_empty() {
            let free = (0..self.params.len()).filter(|&i| !self.fixed[i]).collect();
            (free, self.active_equation_count())
        } else {
            self.count_with_planes()
        };
        let diagnosis = self.diagnose();
        SpaceDofReport {
            free_params: free_param_indices.len(),
            equations,
            rank: diagnosis.rank,
            dof: diagnosis.dof,
            structural_dof: free_param_indices.len() as i64 - equations as i64,
            free_param_indices,
        }
    }
}

/// A what-if probe of a [`SpaceSketch`] (see [`crate::whatif`] and
/// [`crate::WhatIf`]). Made by [`SpaceSketch::what_if`].
pub struct SpaceWhatIf<'a> {
    sketch: &'a SpaceSketch,
    /// None with workplanes: each addition is then asked of the whole.
    probe:
        Option<crate::whatif::Probe<SpaceEquations<'a>, crate::space3d::diagnosis::SpaceGauge<'a>>>,
}

impl SpaceWhatIf<'_> {
    /// What adding `constraint` (on entities of the sketch) would do (see
    /// [`crate::WhatIf::would_add`]). Representation freedoms count as in
    /// [`SpaceSketch::diagnose`]: a constraint that only pins a cylinder's
    /// axis slide takes a rank but no freedom.
    ///
    /// # Panics
    ///
    /// If `constraint` does not fit the sketch, as
    /// [`SpaceSketch::add_constraint`] panics: ask
    /// [`SpaceSketch::check_constraint`] first.
    pub fn would_add(&self, constraint: &SpaceConstraint) -> crate::whatif::Addition {
        let sk = self.sketch;
        if let Err(errors) = sk.check_constraint(constraint) {
            panic!("{}", crate::edit::listed(&errors));
        }
        let Some(probe) = &self.probe else {
            return sk.would_add_with_planes(constraint);
        };
        let mut constraints = sk.constraints.clone();
        constraints.push(constraint.clone());
        let with = SpaceEquations::with_states(
            &sk.entities,
            &constraints,
            &sk.states,
            &sk.ranges,
            &sk.expressions,
        );
        let settle = |d: &crate::Diagnosis| sk.settled(d).map(|t| t.params);
        let settle_with = |d: &crate::Diagnosis| {
            let mut t = sk.clone();
            t.add_constraint(constraint.clone());
            t.settled(d).map(|t| t.params)
        };
        let slot = sk.constraints.len();
        probe.would_add(&with, &sk.fixed, slot, &settle, &settle_with)
    }
}

/// Whether `constraint` names a point of a workplane.
fn on_workplanes(constraint: &SpaceConstraint) -> bool {
    constraint.points().iter().any(|p| p.workplane().is_some())
}

impl crate::restart::Restartable for SpaceSketch {
    fn state(&mut self) -> (&mut Vec<f64>, &mut Vec<(usize, f64)>) {
        (&mut self.params, &mut self.pending)
    }
}

/// What [`SpaceSketch::compact`] did: the new ids of the 3D sketch's entities
/// and constraints, and those of the sketch on each workplane, in the
/// workplanes' order.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SpaceRenumbering {
    /// Of the 3D sketch.
    pub sketch: crate::edit::Renumbering,
    /// Of the sketch on each workplane.
    pub workplanes: Vec<crate::edit::Renumbering>,
}

/// How many points the parameters of `e` start with, an `x y z` each: what a
/// move of it moves. (A plane's distance from the origin is no point: see
/// `SpaceSketch::moved_with_holds`.)
fn translated(e: &SpaceEntity) -> usize {
    match e.kind {
        SpaceEntityKind::SpacePoint
        | SpaceEntityKind::Sphere
        | SpaceEntityKind::Cylinder
        | SpaceEntityKind::SpaceCircle
        | SpaceEntityKind::SpaceArc
        | SpaceEntityKind::Cone
        | SpaceEntityKind::Torus
        | SpaceEntityKind::Frame => 1,
        SpaceEntityKind::SpaceLine => 2,
        SpaceEntityKind::SpaceSpline | SpaceEntityKind::Surface => e.control_point_count,
        SpaceEntityKind::Plane | SpaceEntityKind::Variable => 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A point held at the origin, one 2 from it and a line from that one 3
    /// long, solved; the sketch, the two points and the hold.
    fn held_pair() -> (SpaceSketch, SpaceEntityId, SpaceEntityId, usize) {
        let mut sk = SpaceSketch::new();
        let (a, b) = (sk.add_point(0.0, 0.0, 0.0), sk.add_point(2.0, 0.0, 0.0));
        let line = sk.add_line(2.0, 0.0, 0.0, 2.0, 3.0, 0.0);
        let hold = sk.add_constraint(SpaceConstraint::fix_point(a, 0.0, 0.0, 0.0));
        sk.add_constraint(SpaceConstraint::point_distance(a, b, 2.0));
        sk.add_constraint(SpaceConstraint::coincident(
            b,
            SpacePointRef::LineStart(line),
        ));
        sk.add_constraint(SpaceConstraint::point_distance(
            SpacePointRef::LineStart(line),
            SpacePointRef::LineEnd(line),
            3.0,
        ));
        assert!(sk.solve().converged);
        (sk, a, b, hold)
    }

    #[test]
    fn a_space_drawing_is_moved_with_its_holds_only_when_nothing_else_holds_it() {
        // Its one hold moved: both points with it.
        let (mut sk, a, _, hold) = held_pair();
        sk.replace_constraint(hold, SpaceConstraint::fix_point(a, 5.0, 6.0, 7.0));
        let moved = sk.moved_with_holds(&sk.params, 1e-10).expect("moved");
        for (k, (m, p)) in moved.iter().zip(&sk.params).enumerate() {
            assert_eq!(m - p, [5.0, 6.0, 7.0][k % 3]);
        }
        // Not where a hold has not moved, a held point anchors it, or a plane
        // is in it; and a rough one only when it was moved by much more than
        // it is off, or the tolerance is loose.
        let (mut sk, a, b, hold) = held_pair();
        sk.add_constraint(SpaceConstraint::fix_point(b, 2.0, 0.0, 0.0));
        sk.replace_constraint(hold, SpaceConstraint::fix_point(a, 5.0, 6.0, 7.0));
        assert!(sk.moved_with_holds(&sk.params, 1e10).is_none());
        let (mut sk, a, b, hold) = held_pair();
        let pin = sk.add_point(2.0, 0.0, 0.0);
        sk.fix_entity(pin);
        sk.add_constraint(SpaceConstraint::point_distance(b, pin, 0.0));
        sk.replace_constraint(hold, SpaceConstraint::fix_point(a, 5.0, 6.0, 7.0));
        assert!(sk.moved_with_holds(&sk.params, 1e10).is_none());
        let (mut sk, a, b, hold) = held_pair();
        let plane = sk.add_plane(0.0, 0.0, 1.0, 0.0);
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: b.into(),
            plane,
        });
        sk.replace_constraint(hold, SpaceConstraint::fix_point(a, 5.0, 6.0, 7.0));
        assert!(sk.moved_with_holds(&sk.params, 1e10).is_none());
        let (mut sk, a, b, hold) = held_pair();
        let (x, _, _) = SpacePointRef::from(b).param_indices(&sk.entities);
        sk.params[x] += 0.5;
        // Rough by 0.5: moved by much more, it is moved; by about as much, not.
        sk.replace_constraint(hold, SpaceConstraint::fix_point(a, 5.0, 6.0, 7.0));
        assert!(sk.moved_with_holds(&sk.params, 1e-10).is_some());
        sk.replace_constraint(hold, SpaceConstraint::fix_point(a, 0.5, 0.0, 1.0));
        assert!(sk.moved_with_holds(&sk.params, 1e-10).is_none());
        assert!(sk.moved_with_holds(&sk.params, 1e10).is_some());
    }
}
