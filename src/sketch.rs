//! The main [`Sketch`] API.

use crate::portable::Portable;
use std::collections::BTreeMap;
use std::sync::Arc;

use glam::DVec2;

use crate::constraint::{Constraint, SHAPES, VARIABLE};
use crate::copies::By;
use crate::curve::{self, Curve};
use crate::drag::{self, Aim, Drag, DragFrame};
use crate::edit::{ConstraintState, SketchError};
use crate::entity::{carried, Entity, EntityId, EntityKind, PointRef};
use crate::expression::Expr;
use crate::limits::Range;
use crate::names::{NameError, Names};
use crate::numerics::CoreOptions;
use crate::offset;
use crate::solver::{solve_within, SketchEquations, SolveOptions, SolveResult};
use crate::spline::{control_points, Spline};
use crate::system::{self, Equations as _, NoGauge, PlanCache};
use crate::variables;

/// Detailed DOF analysis result.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub struct DofReport {
    /// Number of free (non-fixed) parameters.
    pub free_params: usize,
    /// Total number of constraint equations.
    pub equations: usize,
    /// Rank of the constraint Jacobian over the free parameters at the
    /// current configuration.
    #[cfg_attr(feature = "serde", serde(default))]
    pub rank: usize,
    /// True degrees of freedom = `free_params − rank`. Redundant equations
    /// consume none, so this is never negative.
    pub dof: i64,
    /// Count-based estimate = `free_params − equations`. Negative when there
    /// are more equations than free parameters.
    #[cfg_attr(feature = "serde", serde(default))]
    pub structural_dof: i64,
    /// Indices of free parameters in the sketch's parameter vector.
    pub free_param_indices: Vec<usize>,
}

/// How a sketch is built, block by block ([`Sketch::construction`], C-12).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, PartialEq)]
pub struct Construction {
    /// The blocks, in the order a solve takes them, component after
    /// component.
    pub steps: Vec<ConstructionStep>,
    /// Whether nothing is solved otherwise than point by point and unknown
    /// by unknown: a construction, as with ruler and compass.
    pub complete: bool,
}

/// One block of a [`Construction`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, PartialEq)]
pub enum ConstructionStep {
    /// A point put where two lines or circles meet: the constraints that put
    /// it there, and in how many points they meet (none: it cannot be put
    /// there); a solve takes the nearest to where it stands.
    Point {
        /// The point.
        point: PointRef,
        /// The constraints that put it there.
        constraints: Vec<usize>,
        /// In how many points they meet.
        roots: usize,
    },
    /// An unknown one equation fixes by itself (a coordinate, a radius, an
    /// angle, where the rest is placed).
    One {
        /// The constraint whose equation it is.
        constraints: Vec<usize>,
    },
    /// A part solved by Newton's steps over all its unknowns together.
    Numeric {
        /// Its constraints.
        constraints: Vec<usize>,
        /// How many unknowns it has.
        unknowns: usize,
    },
}

/// A 2D parametric sketch.
///
/// Holds geometric entities (points, lines, circles, arcs, and contacts on
/// those curves) and constraints between them.  Call [`solve`][Sketch::solve] to run the GCS solver.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Sketch {
    /// Flat parameter vector shared by all entities.
    pub(crate) params: Vec<f64>,
    /// `fixed[i] == true` means `params[i]` is held constant during solving.
    pub(crate) fixed: Vec<bool>,
    /// Entity metadata.
    pub entities: Vec<Entity>,
    /// Constraint list. Slots are never reused: see `states`.
    pub(crate) constraints: Vec<Constraint>,
    /// The state of each constraint slot (a missing entry means active).
    #[cfg_attr(feature = "serde", serde(default))]
    states: Vec<ConstraintState>,
    /// Per entity: removed (a missing entry means present).
    #[cfg_attr(feature = "serde", serde(default))]
    removed: Vec<bool>,
    /// See [`Sketch::topology_revision`].
    #[cfg_attr(feature = "serde", serde(default))]
    revision: u64,
    /// What the last solve kept of the structure (see [`PlanCache`]).
    #[cfg_attr(feature = "serde", serde(skip))]
    plans: PlanCache,
    /// Per entity: how reluctant it is to move in a drag (see
    /// [`Sketch::set_entity_weight`]). A missing entry is the default of
    /// one.
    #[cfg_attr(feature = "serde", serde(default))]
    weights: Vec<f64>,
    /// Per constraint slot: its priority level (see
    /// [`Sketch::set_constraint_priority`]). A missing entry is level 0,
    /// a constraint that has to be satisfied.
    #[cfg_attr(feature = "serde", serde(default))]
    priorities: Vec<u16>,
    /// Per constraint slot: the range its dimension is to stay in, if it is
    /// a limit (see [`Sketch::set_constraint_limits`]).
    #[cfg_attr(feature = "serde", serde(default))]
    ranges: Vec<Option<Range>>,
    /// Per constraint slot: the expression that is its dimension's value, if
    /// it has one (see [`Sketch::set_constraint_expression`]).
    #[cfg_attr(feature = "serde", serde(default))]
    expressions: Vec<Option<Expr>>,
    /// Per dimension slot a host has changed since the last solve that
    /// arrived: the value that solve met (see [`crate::jump`]). What a
    /// solve that cannot reach the new value walks from. Stored with the
    /// sketch, so that one read back goes on as this one would.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pending: Vec<(usize, f64)>,
    /// What the host calls its entities and constraints (see
    /// [`Sketch::set_entity_name`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Names::is_empty")
    )]
    names: Names,
    /// The drag running on this sketch, if one is (see
    /// [`Sketch::begin_drag`]). Not part of what a sketch is worth
    /// storing: a drag is over by the time one is written out.
    #[cfg_attr(feature = "serde", serde(skip))]
    drag: Option<crate::drag::Session>,
    /// How many drags have been begun: the session a [`Drag`] token names.
    #[cfg_attr(feature = "serde", serde(skip))]
    drags: u64,
    /// The plans of the sketch as a drag holds it, its weak dimensions let
    /// go (see [`Sketch::set_constraint_priority`]).
    #[cfg_attr(feature = "serde", serde(skip))]
    weak_plans: PlanCache,
    /// What the components the last solve failed came to before they were
    /// put back where they started (see [`Sketch::collapsed_where_failed`]).
    /// Not part of what a sketch is worth storing.
    #[cfg_attr(feature = "serde", serde(skip))]
    left: BTreeMap<usize, f64>,
}

impl Sketch {
    /// Create an empty sketch.
    pub fn new() -> Self {
        Self {
            params: Vec::new(),
            fixed: Vec::new(),
            entities: Vec::new(),
            constraints: Vec::new(),
            states: Vec::new(),
            removed: Vec::new(),
            revision: 0,
            plans: PlanCache::default(),
            weights: Vec::new(),
            priorities: Vec::new(),
            ranges: Vec::new(),
            expressions: Vec::new(),
            pending: Vec::new(),
            names: Names::default(),
            drag: None,
            drags: 0,
            weak_plans: PlanCache::default(),
            left: BTreeMap::new(),
        }
    }

    /// The plans of the sketch as it stands, made afresh when the structure
    /// has changed.
    fn current_plans(&mut self) -> Arc<system::Plans> {
        self.mark_held();
        let key = self.plan_key();
        let eqs = SketchEquations::with_states(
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
    /// may edit directly; the sizes of the parameter, constraint and state
    /// lists; and where on a spline each held place is: see
    /// [`curve::window`]).
    fn plan_key(&self) -> (u64, u64) {
        let mut digest = system::Digest::new();
        let mut mix = |word: u64| digest.mix(word);
        mix(self.params.len() as u64);
        mix(self.constraints.len() as u64);
        mix(self.states.len() as u64);
        for e in &self.entities {
            mix(e.kind as u64);
            mix(e.param_start as u64);
            mix(e.on.map_or(u64::MAX, |curve| curve as u64));
        }
        // Where each held place on a spline is: its equations list the
        // control points that have a share there, which a change of the
        // place by `set_params` can change.
        for id in 0..self.entities.len() {
            if let Some(first) = curve::window(id, &self.params, &self.entities) {
                mix(first as u64);
            }
        }
        (self.revision, digest.value())
    }

    // ── Entity constructors ───────────────────────────────────────────────────

    /// Add a 2D point.  Returns its [`EntityId`].
    pub fn add_point(&mut self, x: f64, y: f64) -> EntityId {
        self.push_entity(EntityKind::Point, &[x, y])
    }

    /// Add a line defined by two endpoints (x1,y1)→(x2,y2).
    pub fn add_line(&mut self, x1: f64, y1: f64, x2: f64, y2: f64) -> EntityId {
        self.push_entity(EntityKind::Line, &[x1, y1, x2, y2])
    }

    /// Add a circle with center (cx,cy) and radius r.
    pub fn add_circle(&mut self, cx: f64, cy: f64, r: f64) -> EntityId {
        self.push_entity(EntityKind::Circle, &[cx, cy, r])
    }

    /// Add an arc with center (cx,cy), radius r, from `start_angle` to
    /// `end_angle` (both in radians, counter-clockwise).
    pub fn add_arc(
        &mut self,
        cx: f64,
        cy: f64,
        r: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> EntityId {
        self.push_entity(EntityKind::Arc, &[cx, cy, r, start_angle, end_angle])
    }

    /// Add an ellipse with its centre, the end of its major axis and its
    /// minor radius.
    ///
    /// The major end is a point of the sketch like a line's end
    /// ([`PointRef::MajorEnd`]): the axis is turned by moving it, and a
    /// dimension or a coincidence can hold it. A point on the ellipse, and a
    /// curve tangent to it, are by way of a contact
    /// ([`Sketch::add_contact`]).
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{PointRef, Sketch};
    ///
    /// // Five by three, its major axis level, resting on the line y = 0.
    /// let mut sk = Sketch::new();
    /// let ground = sk.add_line(-9.0, 0.0, 9.0, 0.0);
    /// sk.fix_entity(ground);
    /// let e = sk.add_ellipse((0.3, 2.5), (4.0, 3.5), 2.0);
    /// let touch = sk.add_contact(e, (0.0, 0.0));
    /// sk.add_constraint(MajorRadius { ellipse: e, radius: 5.0 });
    /// sk.add_constraint(MinorRadius { ellipse: e, radius: 3.0 });
    /// sk.add_constraint(DistanceY {
    ///     p1: PointRef::MajorEnd(e),
    ///     p2: PointRef::Center(e),
    ///     distance: 0.0,
    /// });
    /// sk.add_constraint(PointOnLine { point: PointRef::OnCurve(touch), line: ground });
    /// sk.add_constraint(TangentAt {
    ///     a: PointRef::OnCurve(touch),
    ///     b: PointRef::LineStart(ground),
    /// });
    /// assert!(sk.solve().converged);
    /// assert!((sk.point_coords(PointRef::Center(e)).y - 3.0).abs() < 1e-9);
    /// // It can still roll nowhere, but slide along the ground.
    /// assert_eq!(sk.dof(), 1);
    /// ```
    pub fn add_ellipse(
        &mut self,
        center: impl Into<DVec2>,
        major_end: impl Into<DVec2>,
        minor_radius: f64,
    ) -> EntityId {
        let (c, m) = (center.into(), major_end.into());
        self.push_entity(EntityKind::Ellipse, &[c.x, c.y, m.x, m.y, minor_radius])
    }

    /// Add the piece of an ellipse (see [`Sketch::add_ellipse`]) from the
    /// parameter `start` counter-clockwise to `end`.
    ///
    /// The parameters are the `t` of [`crate::entity`], measured from the
    /// major end: what STEP and the modelling kernels call the parameter of
    /// a trimmed ellipse, not the angle its ends are seen at from the
    /// centre. They go with the ellipse when it turns.
    pub fn add_ellipse_arc(
        &mut self,
        center: impl Into<DVec2>,
        major_end: impl Into<DVec2>,
        minor_radius: f64,
        start: f64,
        end: f64,
    ) -> EntityId {
        let (c, m) = (center.into(), major_end.into());
        self.push_entity(
            EntityKind::EllipseArc,
            &[c.x, c.y, m.x, m.y, minor_radius, start, end],
        )
    }

    /// Add a piece of one branch of a hyperbola: of the one with its centre at
    /// `center` and the vertex of that branch at `vertex`, with the minor
    /// radius `minor_radius`, from the parameter `start` to `end`, the larger.
    ///
    /// Its point at `t` is `c + cosh t · (m − c) + b sinh t · v`, with `v` a
    /// quarter turn counter-clockwise from the way to the vertex (see
    /// [`crate::entity`]): `t = 0` is the vertex ([`PointRef::MajorEnd`]).
    /// Its asymptotes are at `atan(b / a)` either side of its axis. The
    /// constraints of an ellipse's radii hold of it as well
    /// ([`Constraint::MajorRadius`] and the rest); its focus is
    /// [`PointRef::Focus`], and a point on it is by way of a contact.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{PointRef, Sketch};
    ///
    /// // The branch x² / 9 − y² / 16 = 1 to the right of its centre: its
    /// // focus five from it.
    /// let mut sk = Sketch::new();
    /// let h = sk.add_hyperbola_arc((0.2, 0.1), (3.5, 0.4), 3.5, -1.0, 1.0);
    /// sk.add_constraint(Fixed { point: PointRef::Center(h), x: 0.0, y: 0.0 });
    /// sk.add_constraint(HorizontalPoints(PointRef::Center(h), PointRef::MajorEnd(h)));
    /// sk.add_constraint(MajorRadius { ellipse: h, radius: 3.0 });
    /// sk.add_constraint(MinorRadius { ellipse: h, radius: 4.0 });
    /// assert!(sk.solve().converged);
    /// let focus = sk.point_coords(PointRef::Focus(h));
    /// assert!((focus.x - 5.0).abs() < 1e-9 && focus.y.abs() < 1e-9);
    /// ```
    pub fn add_hyperbola_arc(
        &mut self,
        center: impl Into<DVec2>,
        vertex: impl Into<DVec2>,
        minor_radius: f64,
        start: f64,
        end: f64,
    ) -> EntityId {
        let (c, m) = (center.into(), vertex.into());
        self.push_entity(
            EntityKind::HyperbolaArc,
            &[c.x, c.y, m.x, m.y, minor_radius, start, end],
        )
    }

    /// Add a piece of the parabola with its vertex at `vertex` and its focus
    /// at `focus`, from the parameter `start` to `end`, the larger.
    ///
    /// Its point at `t` is `v + t² d + 2t d⊥`, with `d` from the vertex to
    /// the focus and `d⊥` a quarter turn counter-clockwise from it (see
    /// [`crate::entity`]): `t = 0` is the vertex ([`PointRef::Vertex`]) and
    /// `t = ±1` the points level with the focus ([`PointRef::Focus`]), whose
    /// distance from the vertex is the focal length. A point on it is by way
    /// of a contact.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{PointRef, Sketch};
    ///
    /// // y = x² / 4, its vertex at the origin: through (4, 4), with its
    /// // focus level with the vertex across.
    /// let mut sk = Sketch::new();
    /// let p = sk.add_parabola_arc((0.0, 0.0), (0.1, 1.3), -2.0, 2.0);
    /// sk.add_constraint(Fixed { point: PointRef::Vertex(p), x: 0.0, y: 0.0 });
    /// sk.add_constraint(VerticalPoints(PointRef::Vertex(p), PointRef::Focus(p)));
    /// let through = sk.add_contact(p, (4.0, 4.0));
    /// sk.add_constraint(Fixed { point: PointRef::OnCurve(through), x: 4.0, y: 4.0 });
    /// assert!(sk.solve().converged);
    /// let focus = sk.point_coords(PointRef::Focus(p));
    /// assert!(focus.x.abs() < 1e-9 && (focus.y - 1.0).abs() < 1e-9);
    /// ```
    pub fn add_parabola_arc(
        &mut self,
        vertex: impl Into<DVec2>,
        focus: impl Into<DVec2>,
        start: f64,
        end: f64,
    ) -> EntityId {
        let (v, f) = (vertex.into(), focus.into());
        self.push_entity(EntityKind::ParabolaArc, &[v.x, v.y, f.x, f.y, start, end])
    }

    /// Add a B-spline of `degree` over `control_points`, from the first of
    /// them to the last, with knots evenly spread from `t = 0` to `t = 1`
    /// ([`Spline::clamped`]).
    ///
    /// The control points are what a solve moves; constraints refer to them
    /// as [`PointRef::Control`]. The curve starts and ends at the first and
    /// the last, and there it has a direction
    /// ([`PointRef::SplineStart`], [`PointRef::SplineEnd`]), so it runs
    /// smoothly into a line or an arc with a coincidence and a
    /// [`Constraint::TangentAt`], and without a jump in curvature with
    /// [`Constraint::EqualCurvatureAt`] as well. A point on it in between is
    /// by way of a contact ([`Sketch::add_contact`]): free to slide, or, with
    /// its parameter fixed ([`Sketch::fix_entity`]), the point the curve is
    /// at there.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{PointRef, Sketch};
    ///
    /// // A cubic through the top of a hill, level where it starts.
    /// let mut sk = Sketch::new();
    /// let s = sk.add_spline(3, &[(0.0, 0.0), (1.0, 0.2), (2.0, 2.0), (3.0, 2.0), (4.0, 0.0)]);
    /// let ground = sk.add_line(-3.0, 0.0, 0.0, 0.0);
    /// sk.fix_entity(ground);
    /// let joint = (PointRef::LineEnd(ground), PointRef::SplineStart(s));
    /// sk.add_constraint(Coincident(joint.0, joint.1));
    /// sk.add_constraint(TangentAt { a: joint.0, b: joint.1 });
    /// let top = sk.add_contact(s, (2.5, 2.0));
    /// sk.add_constraint(Fixed { point: PointRef::OnCurve(top), x: 2.5, y: 2.0 });
    /// assert!(sk.solve().converged);
    /// assert!(sk.entity_params(s)[3].abs() < 1e-9); // the second control point
    /// ```
    ///
    /// # Panics
    ///
    /// If the degree is zero or there are too few control points for it.
    pub fn add_spline<P: Copy + Into<DVec2>>(
        &mut self,
        degree: usize,
        control_points: &[P],
    ) -> EntityId {
        self.add_nurbs(
            Spline::clamped(degree, control_points.len()),
            control_points,
        )
    }

    /// Add a B-spline with knots and weights of its own ([`Spline`]). They
    /// are data: a solve moves the control points and nothing else.
    ///
    /// A closed spline is an open one whose ends are held together: with the
    /// knots of a periodic one, its first `degree` control points coincident
    /// with its last.
    ///
    /// # Panics
    ///
    /// If `spline` is not one over that many control points (what
    /// [`Sketch::validate`] would report as [`SketchError::SplineDefect`]).
    pub fn add_nurbs<P: Copy + Into<DVec2>>(
        &mut self,
        spline: Spline,
        control_points: &[P],
    ) -> EntityId {
        if let Some(defect) = spline.defect(control_points.len()) {
            panic!("the spline {defect}: {spline:?}");
        }
        let coordinates: Vec<f64> = control_points
            .iter()
            .flat_map(|&p| p.into().to_array())
            .collect();
        let id = self.push_entity(EntityKind::Spline, &coordinates);
        self.entities[id].spline = Some(Box::new(spline));
        id
    }

    /// Add a spline of `degree` through `points` in order, and on it a
    /// contact at each of them: its fit points. Returns the spline and the
    /// contacts, in the order of the points. [`Spline::through`] works the
    /// spline out (and says what `derivatives` are).
    ///
    /// Each contact has its place along the curve held (its one parameter),
    /// so that where it is, the curve goes: held where they are (`Fixed`)
    /// the fit points define the spline, and one moved, or dimensioned, or
    /// put on something else, takes the curve with it. A derivative given at
    /// a point is a control point more, two degrees of freedom: a
    /// [`Constraint::TangentAt`] with a line holds the direction of the curve
    /// there, and a tangent at a point with no derivative given is one
    /// equation too many. Drag a fit point ([`Sketch::drag_to`] its
    /// [`PointRef::OnCurve`]) to bend the curve through where it is dragged.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{PointRef, Sketch};
    ///
    /// let mut sk = Sketch::new();
    /// let fit = [(0.0, 0.0), (2.0, 1.5), (4.0, 1.0), (5.0, -1.0), (8.0, 0.5)];
    /// let (_, fits) = sk.add_spline_through(3, &fit, &[]);
    /// let held: Vec<usize> = fits
    ///     .iter()
    ///     .zip(fit)
    ///     .map(|(&c, (x, y))| sk.add_constraint(Fixed { point: PointRef::OnCurve(c), x, y }))
    ///     .collect();
    /// assert!(sk.solve().converged);
    /// assert_eq!(sk.dof(), 0);
    /// // The fourth fit point lower: the curve goes through it there.
    /// let point = PointRef::OnCurve(fits[3]);
    /// sk.replace_constraint(held[3], Fixed { point, x: 5.0, y: -3.0 });
    /// assert!(sk.solve().converged);
    /// assert!((sk.point_coords(point).y + 3.0).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// If there is no such spline: what [`Spline::through`] would say.
    pub fn add_spline_through<P: Copy + Into<DVec2>>(
        &mut self,
        degree: usize,
        points: &[P],
        derivatives: &[Option<DVec2>],
    ) -> (EntityId, Vec<EntityId>) {
        let points: Vec<DVec2> = points.iter().map(|&p| p.into()).collect();
        let through = Spline::through(degree, &points, derivatives)
            .unwrap_or_else(|why| panic!("the spline of degree {degree} {why}"));
        let spline = self.add_nurbs(through.spline, &through.control_points);
        let fits = through
            .parameters
            .iter()
            .map(|&t| {
                let id = self.push_entity(EntityKind::Contact, &[t]);
                self.entities[id].on = Some(spline);
                self.fix_entity(id);
                id
            })
            .collect();
        (spline, fits)
    }

    /// The closed spline of `degree` through `points` and back to the first
    /// ([`Spline::through_closed`]): a spline from the first point round to
    /// it again, as smooth where it closes as anywhere else, and held so:
    /// its ends one ([`Constraint::Coincident`]), and its derivatives the same
    /// either side, up to the degree's less one (to the degree, for an even
    /// degree, where it closes inside a piece), each a control point the
    /// weighted mean of those it is worked out from ([`Constraint::Centroid`],
    /// some of its weights below nothing). The contacts at the points are
    /// held where they are along it, as [`Sketch::add_spline_through`] holds
    /// them (the first is its start); what holds the points is the host's,
    /// and with each held, nothing is left free.
    ///
    /// ```
    /// use gcs::constraint::Constraint::Fixed;
    /// use gcs::{PointRef, Sketch};
    ///
    /// let mut sk = Sketch::new();
    /// let corners = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
    /// let (_, fits) = sk.add_closed_spline_through(3, &corners);
    /// for (&c, (x, y)) in fits.iter().zip(corners) {
    ///     sk.add_constraint(Fixed { point: PointRef::OnCurve(c), x, y });
    /// }
    /// assert!(sk.solve().converged);
    /// assert_eq!(sk.dof(), 0);
    /// ```
    ///
    /// # Panics
    ///
    /// If there is no such spline: what [`Spline::through_closed`] would say.
    pub fn add_closed_spline_through<P: Copy + Into<DVec2>>(
        &mut self,
        degree: usize,
        points: &[P],
    ) -> (EntityId, Vec<EntityId>) {
        let points: Vec<DVec2> = points.iter().map(|&p| p.into()).collect();
        let through = Spline::through_closed(degree, &points)
            .unwrap_or_else(|why| panic!("the spline of degree {degree} {why}"));
        let spline = self.add_nurbs(through.spline, &through.control_points);
        let fits = (through.parameters.iter())
            .map(|&t| {
                let id = self.push_entity(EntityKind::Contact, &[t]);
                self.entities[id].on = Some(spline);
                self.fix_entity(id);
                id
            })
            .collect();
        let (start, end) = (PointRef::SplineStart(spline), PointRef::SplineEnd(spline));
        self.add_constraint(Constraint::Coincident(start, end));
        // Its derivatives the same either side, each as a control point the
        // weighted mean of those it is worked out from (the weights adding
        // up to one, some below nothing): to the degree's less one where it
        // closes at a knot of the periodic spline, to the degree where it
        // closes inside a piece (an even degree), which it is the same
        // polynomial either side of.
        let shape = (self.entities[spline].spline.as_deref().cloned()).expect("a spline");
        let count = shape.count();
        let (first, at_start) = shape.shares(0.0);
        let (from, at_end) = shape.shares(1.0);
        let control = |index| PointRef::Control { spline, index };
        let closes_at_a_knot = degree % 2 == 1;
        let highest = if closes_at_a_knot { degree - 1 } else { degree };
        for k in 1..=highest {
            let a = |i: usize| at_start.get(i - first).map_or(0.0, |share| share[k]);
            let b = |j: usize| at_end.get(j - from).map_or(0.0, |share| share[k]);
            let (mut of, mut weights) = (Vec::new(), Vec::new());
            for i in 0..k {
                of.push(control(i));
                weights.push(-a(i) / a(k));
            }
            for j in count - 1 - k..count {
                of.push(control(j));
                weights.push(b(j) / a(k));
            }
            self.add_constraint(Constraint::Centroid {
                point: control(k),
                of,
                weights,
            });
        }
        (spline, fits)
    }

    /// A spline of `degree` through `points` with a handle at each point it
    /// passes through: a point the curve's derivative there is held to by a
    /// [`Constraint::DerivativeAt`], so that moving a handle turns the curve
    /// there and makes it run on further or less far before it bends away,
    /// and a handle held holds both.
    ///
    /// The spline is [`Spline::through_handled`]'s: through the points with
    /// the derivatives the spline through them alone has there, and a control
    /// point more for each, much the same curve, not the same, and one the
    /// handles have the freedom to bend. Each handle points
    /// the way the curve goes at its point, as far from it as a third of the
    /// chords on either side, together halved (a third of the one chord at an
    /// end), where the curve goes as fast as it does on average, and further
    /// where it goes faster: its constraint's value, `times`, is all the
    /// chords together over that third. A host that moves the points and
    /// wants the handles' lengths to stay in step gives `times` anew
    /// ([`Sketch::set_constraint_value`]).
    ///
    /// The contacts at the points are held where they are along the curve,
    /// as [`Sketch::add_spline_through`] holds them; what holds the points
    /// themselves, and the handles, is the host's.
    ///
    /// ```
    /// use gcs::constraint::Constraint;
    /// use gcs::{PointRef, Sketch};
    ///
    /// let mut sk = Sketch::new();
    /// let points = [(0.0, 0.0), (2.0, 1.0), (4.0, 0.0)];
    /// let made = sk.add_spline_handles(3, &points);
    /// for (&fit, &(x, y)) in made.points.iter().zip(&points) {
    ///     sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(fit), x, y));
    /// }
    /// // As made, the curve is where its handles have it.
    /// assert_eq!(sk.solve().iterations, 0);
    /// // The middle handle held straight below its point: the curve leaves
    /// // the point heading down.
    /// let handle = PointRef::Point(made.handles[1]);
    /// sk.add_constraint(Constraint::fix_point(handle, 2.0, 0.5));
    /// assert!(sk.solve().converged);
    /// let t = sk.entity_params(made.points[1])[0];
    /// let d1 = sk.curve(made.spline).unwrap().at(t).d1;
    /// assert!(d1.x.abs() < 1e-9 && d1.y < 0.0);
    /// ```
    ///
    /// # Panics
    ///
    /// What [`Spline::through_handled`] says is wrong: what
    /// [`Sketch::add_spline_through`] panics on, and a degree below two,
    /// where a spline takes no derivatives.
    pub fn add_spline_handles<P: Copy + Into<DVec2>>(
        &mut self,
        degree: usize,
        points: &[P],
    ) -> SplineHandles {
        let points: Vec<DVec2> = points.iter().map(|&p| p.into()).collect();
        let (_, natural) = Spline::through_handled(degree, &points)
            .unwrap_or_else(|why| panic!("the spline of degree {degree} {why}"));
        let given: Vec<Option<DVec2>> = natural.iter().copied().map(Some).collect();
        let (spline, fits) = self.add_spline_through(degree, &points, &given);
        let chords: Vec<f64> = points.windows(2).map(|w| w[0].distance(w[1])).collect();
        let all: f64 = chords.iter().sum();
        let mut handles = Vec::with_capacity(fits.len());
        let mut derivatives = Vec::with_capacity(fits.len());
        for (k, (&fit, d)) in fits.iter().zip(&natural).enumerate() {
            let near = [k.checked_sub(1).map(|j| chords[j]), chords.get(k).copied()];
            let near: Vec<f64> = near.into_iter().flatten().collect();
            let unit = near.iter().sum::<f64>() / near.len() as f64 / 3.0;
            let times = all / unit;
            let at = points[k] + *d / times;
            let handle = self.add_point(at.x, at.y);
            handles.push(handle);
            derivatives.push(self.add_constraint(Constraint::DerivativeAt {
                at: PointRef::OnCurve(fit),
                from: PointRef::OnCurve(fit),
                to: PointRef::Point(handle),
                times,
            }));
        }
        SplineHandles {
            spline,
            points: fits,
            handles,
            derivatives,
        }
    }

    /// Curve `id` taken out of the sketch as it stands, to keep and evaluate
    /// without it (see [`crate::curves`]): a line, a circle, an arc, an
    /// ellipse or an arc of one, a spline, or an offset (with the curve it is
    /// of). `None` for what is no curve, and for a removed entity.
    ///
    /// ```
    /// use gcs::Sketch;
    ///
    /// let mut sk = Sketch::new();
    /// let edge = sk.add_line(0.0, 0.0, 4.0, 3.0);
    /// let curve = sk.curve(edge).unwrap();
    /// assert_eq!(curve.range(), (0.0, 1.0));
    /// assert_eq!(curve.at(0.5).point, glam::DVec2::new(2.0, 1.5));
    /// let point = sk.add_point(0.0, 0.0);
    /// assert!(sk.curve(point).is_none());
    /// ```
    pub fn curve(&self, id: EntityId) -> Option<crate::curves::Curve> {
        if self.is_entity_removed(id) {
            return None;
        }
        crate::curves::Curve::of(id, &self.entities, &self.params)
    }

    /// Add a contact: a point that lives on `curve` (a line, a circle, an
    /// ellipse, a hyperbola, a parabola, an arc or a spline), at the place
    /// nearest to `near`. Returns
    /// its [`EntityId`]; constraints refer to it as [`PointRef::OnCurve`].
    ///
    /// A contact stores one parameter, where along its curve it is (see
    /// [`crate::entity`]), and is on the curve by construction: a point
    /// coincident with it is on the curve, and several constraints that
    /// refer to the same contact share the place. That is how two curves
    /// are made tangent at a point that is also where something else
    /// happens ([`Constraint::TangentAt`]). Until something holds it, a
    /// contact is one degree of freedom, sliding along its curve.
    ///
    /// The ends of a line, an arc or a spline do not stop it: beyond them it
    /// is on the line, circle or ellipse they are cut from (a spline goes on
    /// as the polynomial its last piece is), as a point held by
    /// `PointOnLine` or `PointOnCircle` is.
    /// [`Sketch::is_contact_between_ends`] tells where it came to rest, and
    /// [`Constraint::BetweenEnds`] keeps it on what is drawn.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{PointRef, Sketch};
    ///
    /// // A line of length 8 from the origin, tangent to a circle.
    /// let mut sk = Sketch::new();
    /// let circle = sk.add_circle(5.0, 0.0, 2.0);
    /// sk.fix_entity(circle);
    /// let line = sk.add_line(0.0, 0.0, 8.0, 4.0);
    /// let touch = sk.add_contact(circle, (4.5, 2.0));
    /// sk.add_constraint(Fixed { point: PointRef::LineStart(line), x: 0.0, y: 0.0 });
    /// sk.add_constraint(LineLength { line, length: 8.0 });
    /// sk.add_constraint(PointOnLine { point: PointRef::OnCurve(touch), line });
    /// sk.add_constraint(TangentAt {
    ///     a: PointRef::OnCurve(touch),
    ///     b: PointRef::LineStart(line),
    /// });
    /// assert!(sk.solve().converged);
    /// assert_eq!(sk.dof(), 0);
    /// // The sine of its angle to the axis is the radius over the distance.
    /// assert!((sk.point_coords(PointRef::LineEnd(line)).y - 8.0 * 2.0 / 5.0).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// If `curve` is not an entity of this sketch, or not a curve.
    pub fn add_contact(&mut self, curve: EntityId, near: impl Into<DVec2>) -> EntityId {
        let e = &self.entities[curve];
        assert!(
            curve::CURVES.contains(&e.kind),
            "entity {curve} is a {:?}, not a curve",
            e.kind
        );
        let near = near.into();
        let t = curve::nearest(Curve::new(curve, &self.entities), &self.params, near);
        let id = self.push_entity(EntityKind::Contact, &[t]);
        self.entities[id].on = Some(curve);
        id
    }

    /// Add a curve the host evaluates (see [`crate::curves::CurveSource`]):
    /// an edge of its model, an edge projected into the sketch, a curve of a
    /// kind gcs has not. It has no parameters: it is where the host has it,
    /// and a solve moves what is constrained to it. A contact on it
    /// ([`Sketch::add_contact`]) is a point that slides along it, and takes
    /// part in every relation at a point (`TangentAt`, `NormalAt`, `AngleAt`,
    /// a point on it by a coincidence, a curvature). Returns its
    /// [`EntityId`].
    ///
    /// ```
    /// use std::sync::Arc;
    /// use gcs::constraint::Constraint::*;
    /// use gcs::curves::{CurveSource, Jet};
    /// use gcs::{PointRef, Sketch};
    /// use glam::DVec2;
    ///
    /// /// A parabola y = x² / 4, by x.
    /// #[derive(Debug)]
    /// struct Bowl;
    /// impl CurveSource for Bowl {
    ///     fn at(&self, t: f64) -> Jet {
    ///         Jet {
    ///             point: DVec2::new(t, t * t / 4.0),
    ///             d1: DVec2::new(1.0, t / 2.0),
    ///             d2: DVec2::new(0.0, 0.5),
    ///         }
    ///     }
    ///     fn range(&self) -> (f64, f64) {
    ///         (-5.0, 5.0)
    ///     }
    /// }
    ///
    /// // A line from (0, -1) tangent to the bowl: it touches it at x = 2.
    /// let mut sk = Sketch::new();
    /// let bowl = sk.add_host_curve(Arc::new(Bowl));
    /// let touch = sk.add_contact(bowl, (1.5, 0.6));
    /// let line = sk.add_line(0.0, -1.0, 3.0, 1.0);
    /// sk.add_constraint(Fixed { point: PointRef::LineStart(line), x: 0.0, y: -1.0 });
    /// sk.add_constraint(PointOnLine { point: PointRef::OnCurve(touch), line });
    /// sk.add_constraint(TangentAt { a: PointRef::OnCurve(touch), b: PointRef::LineStart(line) });
    /// assert!(sk.solve().converged);
    /// let at = sk.point_coords(PointRef::OnCurve(touch));
    /// assert!((at.x - 2.0).abs() < 1e-9 && (at.y - 1.0).abs() < 1e-9);
    /// ```
    pub fn add_host_curve(
        &mut self,
        source: std::sync::Arc<dyn crate::curves::CurveSource>,
    ) -> EntityId {
        let id = self.push_entity(EntityKind::HostCurve, &[]);
        self.entities[id].host = Some(crate::curves::HostCurve(source));
        id
    }

    /// Give curve `id` of the host's (see [`Sketch::add_host_curve`]) its
    /// source: another, where the host has moved it or changed it (what is
    /// on it follows at the next solve), or the one it had, to a sketch read
    /// from a file, which keeps no callback. `false`, changing nothing, for
    /// an entity that is no curve of the host's.
    pub fn set_host_curve(
        &mut self,
        id: EntityId,
        source: std::sync::Arc<dyn crate::curves::CurveSource>,
    ) -> bool {
        match self.entities.get_mut(id) {
            Some(e) if e.kind == EntityKind::HostCurve => {
                e.host = Some(crate::curves::HostCurve(source));
                self.revision += 1;
                true
            }
            _ => false,
        }
    }

    /// The curves of the host's that have no source: those of a sketch read
    /// from a file, until [`Sketch::set_host_curve`] gives them theirs. What
    /// is on one cannot be solved.
    pub fn host_curves_missing(&self) -> Vec<EntityId> {
        (0..self.entities.len())
            .filter(|&id| {
                let e = &self.entities[id];
                e.kind == EntityKind::HostCurve && e.host.is_none() && !self.is_entity_removed(id)
            })
            .collect()
    }

    /// Mark entity `id` as construction (`true`): drawn to help, no part of
    /// what the sketch makes, as a centre line or the circle a pattern goes
    /// round is. It is solved as any other; the mark is the host's, kept with
    /// the entity through edits and in a file. `false`, changing nothing, for
    /// an entity that is not there.
    pub fn set_construction(&mut self, id: EntityId, on: bool) -> bool {
        if id >= self.entities.len() || self.is_entity_removed(id) {
            return false;
        }
        self.entities[id].construction = on;
        true
    }

    /// Whether entity `id` is construction (see [`Sketch::set_construction`]).
    pub fn is_construction(&self, id: EntityId) -> bool {
        self.entities.get(id).is_some_and(|e| e.construction)
    }

    /// Mark entity `id` as external (`true`): the host's geometry brought in
    /// to be referred to, an edge of the model projected into the sketch. It
    /// is held where it is ([`Sketch::fix_entity`]); marked back (`false`),
    /// it is let go. `false`, changing nothing, for an entity that is not
    /// there.
    pub fn set_external(&mut self, id: EntityId, on: bool) -> bool {
        if id >= self.entities.len() || self.is_entity_removed(id) {
            return false;
        }
        self.entities[id].external = on;
        if on {
            self.fix_entity(id);
        } else {
            for p in self.entities[id].params() {
                self.unfix_param(p);
            }
        }
        self.revision += 1;
        true
    }

    /// Whether entity `id` is external (see [`Sketch::set_external`]).
    pub fn is_external(&self, id: EntityId) -> bool {
        self.entities.get(id).is_some_and(|e| e.external)
    }

    /// A point where curves `a` and `b` cross, the crossing nearest `near`:
    /// a contact on each ([`Sketch::add_contact`]) and a coincidence of the
    /// two. Returns the point (the first contact's), the two contacts, and
    /// the coincidence's index. Two parameters, two equations: it adds no
    /// freedom, and where the curves move it moves with them.
    ///
    /// ```
    /// use gcs::{PointRef, Sketch};
    ///
    /// let mut sk = Sketch::new();
    /// let a = sk.add_circle(0.0, 0.0, 5.0);
    /// let b = sk.add_line(-6.0, 3.0, 6.0, 3.0);
    /// sk.fix_entity(a);
    /// sk.fix_entity(b);
    /// let (at, _, _) = sk.add_intersection(a, b, (3.5, 3.5));
    /// assert!(sk.solve().converged);
    /// let p = sk.point_coords(at);
    /// assert!((p.x - 4.0).abs() < 1e-9 && (p.y - 3.0).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// If `a` or `b` is not an entity of this sketch, or not a curve.
    pub fn add_intersection(
        &mut self,
        a: EntityId,
        b: EntityId,
        near: impl Into<DVec2>,
    ) -> (PointRef, [EntityId; 2], usize) {
        let near = near.into();
        let (ca, cb) = (self.add_contact(a, near), self.add_contact(b, near));
        let (pa, pb) = (PointRef::OnCurve(ca), PointRef::OnCurve(cb));
        let c = self.add_constraint(Constraint::Coincident(pa, pb));
        (pa, [ca, cb], c)
    }

    /// Add a variable: a number, `value` for now, that dimensions can be
    /// worked out from. Returns its [`EntityId`].
    ///
    /// A variable is no geometry. It gets its value from a dimension of its
    /// own, [`Constraint::VariableValue`], and dimensions get theirs from it
    /// by [`Sketch::set_constraint_expression`]. Without the first it is
    /// whatever the geometry makes it; what it is worth is the one parameter
    /// of the entity ([`Sketch::entity_params`]). One that nothing depends on
    /// is a degree of freedom, as a point by itself is two.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{Constraint, Expr, PointRef, Sketch};
    ///
    /// // A rectangle half as high as it is wide.
    /// let mut sk = Sketch::new();
    /// let bottom = sk.add_line(0.0, 0.0, 8.0, 0.0);
    /// let side = sk.add_line(8.0, 0.0, 8.0, 3.0);
    /// sk.add_constraint(Constraint::fix_point(PointRef::LineStart(bottom), 0.0, 0.0));
    /// sk.add_constraint(Coincident(PointRef::LineEnd(bottom), PointRef::LineStart(side)));
    /// sk.add_constraint(Horizontal(bottom));
    /// sk.add_constraint(Vertical(side));
    /// let width = sk.add_variable(8.0);
    /// let given = sk.add_constraint(VariableValue { variable: width, value: 8.0 });
    /// for (line, length) in [(bottom, Expr::var(width)), (side, Expr::var(width) / 2.0)] {
    ///     let c = sk.add_constraint(LineLength { line, length: 0.0 });
    ///     assert!(sk.set_constraint_expression(c, Some(length)));
    /// }
    /// sk.set_constraint_value(given, 10.0);
    /// assert!(sk.solve().converged);
    /// let corner = sk.point_coords(PointRef::LineEnd(side));
    /// assert!((corner.x - 10.0).abs() < 1e-9 && (corner.y - 5.0).abs() < 1e-9);
    /// ```
    pub fn add_variable(&mut self, value: f64) -> EntityId {
        self.push_entity(EntityKind::Variable, &[value])
    }

    /// Draw the image of the entity `of` under `by`, and keep it that
    /// ([`Constraint::Copy`]). Returns the entity and the constraint.
    ///
    /// One of these per instance is a pattern:
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{By, Constraint, Expr, PointRef, Sketch};
    ///
    /// // Six holes round a centre, as far apart as a variable says.
    /// let mut sk = Sketch::new();
    /// let centre = sk.add_point(0.0, 0.0);
    /// sk.fix_entity(centre);
    /// let seed = sk.add_circle(20.0, 0.0, 3.0);
    /// let step = sk.add_variable(0.0);
    /// let full = std::f64::consts::TAU;
    /// sk.add_constraint(VariableValue { variable: step, value: full / 6.0 });
    /// for k in 1..6 {
    ///     let by = By::Turn {
    ///         about: PointRef::Point(centre),
    ///         angle_rad: f64::from(k) * full / 6.0,
    ///     };
    ///     let (_, turned) = sk.add_copy(seed, by);
    ///     sk.set_constraint_expression(turned, Some(f64::from(k) * Expr::var(step)));
    /// }
    /// // The seed is all there is to place and to size.
    /// assert_eq!(sk.dof(), 3);
    /// sk.add_constraint(Radius { circle: seed, radius: 2.5 });
    /// sk.add_constraint(Constraint::fix_point(PointRef::Center(seed), 18.0, 0.0));
    /// assert!(sk.solve().converged);
    /// // The fourth is across from it.
    /// assert!((sk.entity_params(seed + 4)[0] + 18.0).abs() < 1e-9);
    /// assert!((sk.entity_params(seed + 4)[2] - 2.5).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// If `of` is no entity of this sketch, or a contact or a variable, or
    /// the copy does not fit as [`Sketch::add_constraint`] has it (`by` of
    /// what is not there or not finite).
    pub fn add_copy(&mut self, of: EntityId, by: By) -> (EntityId, usize) {
        let e = &self.entities[of];
        assert!(SHAPES.contains(&e.kind), "a {:?} has no copies", e.kind);
        let (kind, spline) = (e.kind, e.spline.clone());
        let image = by.image_of(e, &self.params, &self.entities);
        let is = self.push_entity(kind, &image);
        self.entities[is].spline = spline;
        let by = Box::new(by);
        (is, self.add_constraint(Constraint::Copy { of, is, by }))
    }

    /// Keep the entities `group` as they lie to each other: from here on they
    /// move as one ([`Constraint::Rigid`]). Returns the constraint.
    ///
    /// The shape is what the sketch holds now, so it is for geometry that is
    /// drawn as it is to be: an outline, a symbol, an import. A point of it
    /// that is dragged, or held, takes the rest with it. To give it another
    /// shape, remove the constraint, change the geometry and add it again.
    ///
    /// # Panics
    ///
    /// If one of them is no entity of this sketch, or a contact or a
    /// variable, or is in the group twice, or the group does not fit as
    /// [`Sketch::add_constraint`] has it (its parameters not finite).
    pub fn add_rigid(&mut self, group: &[EntityId]) -> usize {
        let mut shape = Vec::new();
        for &id in group {
            let kind = self.entities[id].kind;
            assert!(SHAPES.contains(&kind), "a {kind:?} is in no group");
            shape.extend_from_slice(self.entity_params(id));
        }
        self.add_constraint(Constraint::Rigid {
            group: group.to_vec(),
            shape,
        })
    }

    /// Add the curve that is `distance` to the left of the curve `of` all
    /// along it, from opposite the start of that to opposite its end, or all
    /// round it. Returns its [`EntityId`].
    ///
    /// It goes with the curve it is of, and has three freedoms of its own: the
    /// distance, and where it starts and ends ([`crate::entity`] has the
    /// parameters). [`Sketch::add_offset`] adds one with a constraint for
    /// those, which is how to say what they are; by itself the curve finds
    /// them. An offset of an offset is one of the curve that is of, at both
    /// distances together.
    ///
    /// Its ends are [`PointRef::ArcStart`] and [`PointRef::ArcEnd`], a point on
    /// it is by way of a contact, and so it can be tangent, have a length, and
    /// do what else the relations at a point of a curve say.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{PointRef, Sketch};
    ///
    /// // How thick a band round an ellipse is that touches a line.
    /// let mut sk = Sketch::new();
    /// let ellipse = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 3.0);
    /// let line = sk.add_line(-9.0, 4.0, 9.0, 4.0);
    /// sk.fix_entity(ellipse);
    /// sk.fix_entity(line);
    /// let band = sk.add_offset_curve(ellipse, -0.5);
    /// let touch = sk.add_contact(band, (0.3, 3.5));
    /// sk.add_constraint(PointOnLine { point: PointRef::OnCurve(touch), line });
    /// sk.add_constraint(TangentAt {
    ///     a: PointRef::OnCurve(touch),
    ///     b: PointRef::LineStart(line),
    /// });
    /// assert!(sk.solve().converged);
    /// assert!((sk.entity_params(band)[0] + 1.0).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// If `of` is no entity of this sketch, or not a curve.
    pub fn add_offset_curve(&mut self, of: EntityId, distance: f64) -> EntityId {
        let e = &self.entities[of];
        assert!(
            curve::CURVES.contains(&e.kind),
            "a {:?} has no offset",
            e.kind
        );
        let basis = carried(of, &self.entities).last().unwrap_or(of);
        let from = if basis == of {
            0.0
        } else {
            self.params[e.param(0)]
        };
        let ends = Curve::new(of, &self.entities).places();
        let [start, end] = ends.map(|end| end.t(&self.params));
        let id = self.push_entity(EntityKind::Offset, &[from + distance, start, end]);
        self.entities[id].on = Some(basis);
        id
    }

    /// Draw the outline `outline` again at a distance from it, and keep it
    /// there. Returns the offset of each of its entities in turn, with the
    /// constraint that makes it that ([`Constraint::Offset`]).
    ///
    /// The entities are curves, one after the other as they meet, or one by
    /// itself. The offsets of lines, circles and arcs are lines, circles and
    /// arcs; those of ellipses and splines, and of offsets, are
    /// [`EntityKind::Offset`] ([`Sketch::add_offset_curve`]).
    ///
    /// The outline is closed if the last meets the first. It runs from the
    /// first to the second, whichever way each of them is drawn, and one by
    /// itself as that is: a line or a spline from start to end, the rest
    /// counter-clockwise. A positive distance is to the left of it, which is
    /// inside an outline that runs counter-clockwise.
    ///
    /// The distance is an expression ([`Sketch::set_constraint_expression`]),
    /// so that one variable moves all of it. A number is a number in each of
    /// the constraints.
    ///
    /// Where the outline goes on smoothly, as it is drawn now or as a tangency
    /// between the two says, the offset ends opposite it, and smoothly too; at
    /// a corner the pieces go on to where they meet, and are
    /// [`Constraint::Coincident`] there. What an arc about
    /// the corner would fill, or what is left when a piece has vanished, is
    /// another outline: the host's to draw.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{Expr, PointRef, Sketch};
    ///
    /// // A wall round a square, as thick as a variable says.
    /// let mut sk = Sketch::new();
    /// let at = [(0.0, 0.0), (8.0, 0.0), (8.0, 8.0), (0.0, 8.0)];
    /// let sides = [0, 1, 2, 3].map(|k| {
    ///     let (p, q) = (at[k], at[(k + 1) % 4]);
    ///     sk.add_line(p.0, p.1, q.0, q.1)
    /// });
    /// for side in sides {
    ///     sk.fix_entity(side);
    /// }
    /// let wall = sk.add_variable(1.0);
    /// let given = sk.add_constraint(VariableValue { variable: wall, value: 1.0 });
    /// let outside = sk.add_offset(&sides, -Expr::var(wall));
    /// assert_eq!(sk.dof(), 0);
    /// sk.set_constraint_value(given, 1.5);
    /// assert!(sk.solve().converged);
    /// let corner = sk.point_coords(PointRef::LineEnd(outside[1].0));
    /// assert!((corner.x - 9.5).abs() < 1e-9 && (corner.y - 9.5).abs() < 1e-9);
    /// ```
    ///
    /// # Panics
    ///
    /// If one of them is no entity of this sketch, or not a curve; or
    /// `distance` names what is no variable of the sketch, or is not finite.
    pub fn add_offset(
        &mut self,
        outline: &[EntityId],
        distance: impl Into<Expr>,
    ) -> Vec<(EntityId, usize)> {
        for &id in outline {
            let kind = self.entities[id].kind;
            assert!(curve::CURVES.contains(&kind), "a {kind:?} has no offset");
        }
        let left = distance.into();
        for v in left.variables() {
            let variable = self.entities.get(v).map(|e| e.kind) == Some(EntityKind::Variable);
            assert!(
                variable && !self.is_entity_removed(v),
                "an offset of entity {v}, which is no variable"
            );
        }
        assert!(left.has_finite_values(), "an offset that is not finite");
        // The variables that are given a value may not have it yet.
        let on = |c| self.constraint_state(c) == ConstraintState::Active;
        let given = variables::given(&self.constraints, &self.expressions, on);
        let worth = left.value(&|v| match given.get(&v) {
            Some(&(value, _)) => value,
            None => variables::stored(v, &self.params, &self.entities),
        });
        let held = (self.constraints.iter().enumerate()).filter(|&(c, _)| on(c));
        let held: Vec<&Constraint> = held.map(|(_, c)| c).collect();
        let pieces = offset::outline(outline, &held, &self.params, &self.entities);
        let n = outline.len();
        let mut drawn = Vec::with_capacity(n);
        for (k, (&of, piece)) in outline.iter().zip(&pieces).enumerate() {
            // Opposite where it starts and ends, but for the corners.
            let opposite = [!pieces[(k + n - 1) % n].corner, !piece.corner];
            let (by, distance, opposite) = if piece.forward {
                (left.clone(), worth, opposite)
            } else {
                (-left.clone(), -worth, [opposite[1], opposite[0]])
            };
            let e = &self.entities[of];
            let is = match offset::offset_of(e, &self.params, distance) {
                Some(drawn) => self.push_entity(e.kind, &drawn),
                None => self.add_offset_curve(of, distance),
            };
            let constraint = self.add_constraint(Constraint::Offset {
                of,
                is,
                distance,
                opposite,
            });
            if !matches!(left, Expr::Number(_)) {
                self.set_constraint_expression(constraint, Some(by));
            }
            drawn.push((is, constraint));
        }
        for (k, piece) in pieces.iter().enumerate() {
            let next = (k + 1) % n;
            if !piece.corner {
                continue;
            }
            let (a, b) = (drawn[k].0, drawn[next].0);
            let ends = [piece.forward, !pieces[next].forward];
            let [p, q] = [(a, ends[0]), (b, ends[1])]
                .map(|(id, last)| offset::end(id, &self.entities, last));
            offset::meet([a, b], ends, &mut self.params, &self.entities);
            self.add_constraint(Constraint::Coincident(p, q));
        }
        drawn
    }

    /// Whether the contact `id` is between the ends of its curve, the ends
    /// included (always, on a circle or an ellipse). `false` for an entity
    /// that is not a contact.
    pub fn is_contact_between_ends(&self, id: EntityId) -> bool {
        let Some(e) = self.entities.get(id) else {
            return false;
        };
        let within = |on| {
            let curve = Curve::new(on, &self.entities);
            curve::contains(curve, &self.params, self.params[e.param(0)])
        };
        e.kind == EntityKind::Contact && e.on.is_some_and(within)
    }

    fn push_entity(&mut self, kind: EntityKind, init: &[f64]) -> EntityId {
        let id = self.entities.len();
        let param_start = self.params.len();
        self.params.extend_from_slice(init);
        self.fixed.resize(self.fixed.len() + init.len(), false);
        self.entities.push(Entity::new(kind, param_start));
        self.revision += 1;
        id
    }

    // ── Parameter access ──────────────────────────────────────────────────────

    /// Read the current (x, y) of a point-like entity or point reference.
    ///
    /// # Panics
    ///
    /// If `p` is no point of an entity of this sketch (see
    /// [`Sketch::has_point`]).
    pub fn point_coords(&self, p: PointRef) -> DVec2 {
        let (x, y) = p.point_coords(&self.params, &self.entities);
        DVec2::new(x, y)
    }

    /// Whether `p` is a point of an entity of this sketch that has not been
    /// removed: the entity is there, of a kind that has such a point, and a
    /// control point is one its spline has. What [`Sketch::point_coords`]
    /// and the other calls that read a point take; [`Sketch::check_constraint`]
    /// asks the same of every point of a constraint.
    pub fn has_point(&self, p: PointRef) -> bool {
        let id = p.entity();
        let Some(e) = self.entities.get(id) else {
            return false;
        };
        let control = match p {
            PointRef::Control { index, .. } => e.spline.as_ref().is_some_and(|s| index < s.count()),
            _ => true,
        };
        !self.is_entity_removed(id) && p.expected_kinds().contains(&e.kind) && control
    }

    /// Read all parameters of an entity as a slice.
    ///
    /// # Panics
    ///
    /// If `id` is no entity of this sketch (one removed is still there:
    /// its parameters are where it left them).
    pub fn entity_params(&self, id: EntityId) -> &[f64] {
        &self.params[self.entities[id].params()]
    }

    /// Parameter index range owned by an entity.
    ///
    /// # Panics
    ///
    /// If `id` is no entity of this sketch.
    pub fn entity_param_range(&self, id: EntityId) -> std::ops::Range<usize> {
        self.entities[id].params()
    }

    /// Per-parameter mobility at the current configuration (see
    /// [`crate::mobility::mobility`]). Suppressed and removed constraints
    /// hold nothing.
    pub fn mobility(&self) -> Vec<bool> {
        crate::mobility::mobility_of(&self.equations(), &self.params, &self.fixed)
    }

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
    /// ([`Sketch::params_snapshot`]).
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
    /// the drift probe never silently re-positions fixed geometry. A
    /// contact's parameter is a fraction or an angle whatever the size of
    /// its curve, so the contact is slid along the curve by that much
    /// instead, and so are the ends of an offset and of an arc (of a circle,
    /// an ellipse, a hyperbola or a parabola): an arc's end turned by `amp`
    /// radians would be moved by `amp` times its radius, so that the same
    /// drawing in millimetres and in metres were drawn off by amounts a
    /// thousand times apart.
    pub fn drift_free_params(&mut self, amp: f64, seed: u64) {
        let mut next = crate::numerics::uniform(seed);
        // Per parameter of a place on a curve, what it changes by as the place
        // slides one unit.
        let slides: std::collections::HashMap<usize, f64> = (0..self.entities.len())
            .flat_map(|id| match self.entities[id].kind {
                EntityKind::Contact => vec![(0, PointRef::OnCurve(id))],
                EntityKind::Offset => {
                    vec![(1, PointRef::ArcStart(id)), (2, PointRef::ArcEnd(id))]
                }
                EntityKind::Arc => vec![(3, PointRef::ArcStart(id)), (4, PointRef::ArcEnd(id))],
                EntityKind::EllipseArc | EntityKind::HyperbolaArc => {
                    vec![(5, PointRef::ArcStart(id)), (6, PointRef::ArcEnd(id))]
                }
                EntityKind::ParabolaArc => {
                    vec![(4, PointRef::ArcStart(id)), (5, PointRef::ArcEnd(id))]
                }
                _ => Vec::new(),
            })
            .filter_map(|(k, place)| {
                let at = curve::jet_at(place, &self.params, &self.entities);
                let speed = at.d1.length();
                (speed > 0.0).then(|| (self.entities[place.entity()].param(k), 1.0 / speed))
            })
            .collect();
        for (i, v) in self.params.iter_mut().enumerate() {
            if !self.fixed[i] {
                let by = (next() * 2.0 - 1.0) * amp;
                *v += slides.get(&i).map_or(by, |slide| by * slide);
            }
        }
    }

    /// Fix a single parameter (by absolute index) so the solver won't move
    /// it. `false`, changing nothing, for one that is not there or is held
    /// already.
    pub fn fix_param(&mut self, param_idx: usize) -> bool {
        if self.fixed.get(param_idx) != Some(&false) {
            return false;
        }
        self.fixed[param_idx] = true;
        self.mark_held();
        self.revision += 1;
        true
    }

    /// Fix all parameters of an entity (equivalent to a rigid body
    /// constraint). `false`, changing nothing, for one that is not there,
    /// has been removed, or has all its parameters held already.
    pub fn fix_entity(&mut self, id: EntityId) -> bool {
        let Some(e) = self.entities.get(id) else {
            return false;
        };
        let params = e.params();
        if self.is_entity_removed(id) || !self.fixed[params.clone()].contains(&false) {
            return false;
        }
        self.fixed[params].fill(true);
        self.mark_held();
        self.revision += 1;
        true
    }

    /// Marks each contact whose place is held as such ([`Entity::held`]),
    /// as `fixed` says: after every change to what is held, and before a
    /// solve lays out its plans, since a sketch read from a file has none
    /// marked.
    fn mark_held(&mut self) {
        let fixed = &self.fixed;
        for e in &mut self.entities {
            e.held = e.kind == EntityKind::Contact && fixed[e.param_start];
        }
    }

    /// Whether parameter `param_idx` is held (see [`Sketch::fix_param`]).
    /// `false` for one that is not there.
    pub fn is_param_fixed(&self, param_idx: usize) -> bool {
        self.fixed.get(param_idx).copied().unwrap_or(false)
    }

    /// Lets parameter `param_idx` move again, held by [`Sketch::fix_param`]
    /// or [`Sketch::fix_entity`]. `false`, changing nothing, for one that is
    /// not held, or is of a removed entity: that stays held.
    pub fn unfix_param(&mut self, param_idx: usize) -> bool {
        if !self.is_param_fixed(param_idx) || self.is_param_of_removed_entity(param_idx) {
            return false;
        }
        self.fixed[param_idx] = false;
        self.mark_held();
        self.revision += 1;
        true
    }

    /// Lets every parameter of entity `id` move again (see
    /// [`Sketch::unfix_param`]). `false`, changing nothing, for one that has
    /// none held, has been removed, or is not there.
    pub fn unfix_entity(&mut self, id: EntityId) -> bool {
        let Some(params) = self.entities.get(id).map(Entity::params) else {
            return false;
        };
        if self.is_entity_removed(id) || !self.fixed[params.clone()].contains(&true) {
            return false;
        }
        self.fixed[params].fill(false);
        self.mark_held();
        self.revision += 1;
        true
    }

    // ── Constraint management ─────────────────────────────────────────────────

    /// Add a constraint. Returns its index, which stays valid for the life
    /// of the sketch: removing other constraints does not shift it.
    ///
    /// # Panics
    ///
    /// If `c` does not fit the sketch ([`Sketch::check_constraint`]): it
    /// refers to an entity that is not there, was removed or is of another
    /// kind, to a control point its spline does not have, or has a value
    /// that is not finite. Such a constraint would make a solve or a query
    /// panic later, or answer nonsense; [`Sketch::try_add_constraint`] says
    /// what is wrong instead.
    pub fn add_constraint(&mut self, c: Constraint) -> usize {
        match self.try_add_constraint(c) {
            Ok(index) => index,
            Err(errors) => panic!("{}", crate::edit::listed(&errors)),
        }
    }

    /// [`Sketch::add_constraint`], or what is wrong with `c`
    /// ([`Sketch::check_constraint`]), adding nothing: for a host that adds
    /// what a user gave it.
    pub fn try_add_constraint(&mut self, c: Constraint) -> Result<usize, Vec<SketchError>> {
        self.check_constraint(&c)?;
        self.constraints.push(c);
        self.states
            .resize(self.constraints.len(), ConstraintState::Active);
        self.revision += 1;
        Ok(self.constraints.len() - 1)
    }

    /// Every constraint slot, in index order — including suppressed and
    /// removed ones, whose state [`Sketch::constraint_state`] tells.
    pub fn constraints(&self) -> &[Constraint] {
        &self.constraints
    }

    /// Number of constraint slots (their indices are the positions in
    /// [`Sketch::constraints`]; removed slots are counted).
    pub fn constraints_len(&self) -> usize {
        self.constraints.len()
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
    /// drives it, and [`Sketch::measure`] reads what it currently is.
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
    /// If there is no slot `index`, or `c` does not fit the sketch (as
    /// [`Sketch::add_constraint`] panics); [`Sketch::try_replace_constraint`]
    /// says what is wrong instead.
    pub fn replace_constraint(&mut self, index: usize, c: Constraint) {
        if let Err(errors) = self.try_replace_constraint(index, c) {
            panic!("{}", crate::edit::listed(&errors));
        }
    }

    /// [`Sketch::replace_constraint`], or what is wrong, changing nothing:
    /// [`SketchError::ConstraintOutOfRange`] for a slot that is not there,
    /// what [`Sketch::check_constraint`] finds in `c` (named by `index`).
    pub fn try_replace_constraint(
        &mut self,
        index: usize,
        c: Constraint,
    ) -> Result<(), Vec<SketchError>> {
        if index >= self.constraints.len() {
            return Err(vec![SketchError::ConstraintOutOfRange {
                constraint: index,
            }]);
        }
        let mut errors = Vec::new();
        self.constraint_defects(index, &c, None, &mut errors);
        if !errors.is_empty() {
            return Err(errors);
        }
        self.constraints[index] = c;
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
    /// [`Constraint::value`]). Of one with an expression it is what that
    /// comes to: with the values the variables are given, and as they stand
    /// where they are not.
    /// Given by a constraint that has to hold: one of priority 0; a soft one
    /// ([`Sketch::set_constraint_priority`]) may not have been met, and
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
    /// ([`Sketch::set_constraint_expression`]), for one that is not there,
    /// and for a value that is not finite.
    ///
    /// This does not change which parameters any constraint touches, so
    /// [`Sketch::topology_revision`] stays the same.
    ///
    /// The value the last solve met is remembered until a solve meets the
    /// new one: a jump too big to solve in one go is walked there instead
    /// (see [`Sketch::solve_with`]).
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> bool {
        value.is_finite()
            && self.constraint_expression(index).is_none()
            && crate::jump::set_value(self, index, value)
    }

    /// What dimensional constraint `index` measures in the current
    /// geometry, whatever its state (see [`Constraint::measure`]). `None`
    /// also for one that is not there.
    pub fn measure(&self, index: usize) -> Option<f64> {
        self.constraints
            .get(index)?
            .measure(&self.params, &self.entities)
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

    /// Delete an entity together with every constraint that refers to it.
    /// Returns the indices of the constraints removed with it (none for an
    /// entity that is not there or was removed already). A rigid group
    /// ([`Constraint::Rigid`]) goes on without it, as long as any is left.
    ///
    /// The slot and the parameters of the entity stay in place (so other
    /// ids and parameter indices do not shift); the parameters are held and
    /// no longer count as freedoms.
    pub fn remove_entity(&mut self, id: EntityId) -> Vec<usize> {
        self.removed.resize(self.entities.len(), false);
        if self.removed.get(id) != Some(&false) {
            return Vec::new();
        }
        // A contact goes with the curve it is on, and an offset with the one
        // it is of.
        let gone: Vec<EntityId> = (0..self.entities.len())
            .filter(|&e| !self.removed[e] && carried(e, &self.entities).any(|on| on == id))
            .collect();
        for &e in &gone {
            self.removed[e] = true;
            self.fixed[self.entities[e].params()].fill(true);
            self.names.forget_entity(e);
        }
        self.mark_held();
        self.revision += 1;
        for c in &mut self.constraints {
            if let Constraint::Rigid { group, shape } = c {
                if group.iter().any(|e| !gone.contains(e)) {
                    leave_group(group, shape, &gone, &self.entities);
                }
            }
        }

        let dependents: Vec<usize> = (0..self.constraints.len())
            .filter(|&index| self.constraint_state(index) != ConstraintState::Removed)
            .filter(|&index| self.references(index).iter().any(|(e, _)| gone.contains(e)))
            .collect();
        for &index in &dependents {
            self.set_state(index, ConstraintState::Removed);
        }
        dependents
    }

    /// Every entity constraint `index` refers to, with the kinds it may be of
    /// ([`Constraint::references`]): also the variables of its expression.
    fn references(&self, index: usize) -> Vec<(EntityId, &'static [EntityKind])> {
        references_of(&self.constraints[index], self.constraint_expression(index))
    }

    /// Takes out the slots of the entities and constraints that have been
    /// removed, and numbers what is left anew, in the order it was: entity
    /// ids, parameter indices and constraint indices shift down over what is
    /// gone. Returns the new id or index of every old one (`None` for what is
    /// gone). Removed slots are otherwise kept forever, so that indices stay
    /// put: this is for a long editing session that is to stop growing, at a
    /// moment the host can renumber what it keeps.
    ///
    /// A constraint left referring to an entity that is not there (one added
    /// after its entity was removed, which [`Sketch::validate`] reports) goes
    /// too. Nothing moves, and a solve comes to what it would have before.
    /// What a host keeps by index has to be renumbered with the result: its
    /// entity ids and constraint indices, a snapshot of sides
    /// ([`Sketch::sides`]); a drag that is running is over, its token stale
    /// as after another [`Sketch::begin_drag`]. The topology revision moves.
    pub fn compact(&mut self) -> crate::edit::Renumbering {
        let mut entity_of: Vec<Option<EntityId>> = vec![None; self.entities.len()];
        let (mut entities, mut params, mut fixed, mut weights) = (vec![], vec![], vec![], vec![]);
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
            if !self.weights.is_empty() {
                weights.push(self.entity_weight(id));
            }
            entities.push(kept);
        }
        for e in &mut entities {
            e.on = e.on.and_then(|on| entity_of.get(on).copied().flatten());
        }
        let there = |e: &EntityId| entity_of.get(*e).copied().flatten();
        let mut constraint_of: Vec<Option<usize>> = vec![None; self.constraints.len()];
        let mut constraints = Vec::new();
        let (mut states, mut priorities, mut ranges, mut expressions) =
            (vec![], vec![], vec![], vec![]);
        for (index, c) in self.constraints.iter().enumerate() {
            let expression = self.constraint_expression(index);
            let references = references_of(c, expression);
            let removed = self.constraint_state(index) == ConstraintState::Removed;
            if removed || references.iter().any(|(e, _)| there(e).is_none()) {
                continue;
            }
            let mut to = |e: EntityId| there(&e).expect("every entity it refers to is there");
            let mut kept = c.clone();
            kept.renumber(&mut to);
            let expression = expression.cloned().map(|mut x| {
                x.renumber(&mut to);
                x
            });
            constraint_of[index] = Some(constraints.len());
            constraints.push(kept);
            states.push(self.constraint_state(index));
            priorities.push(self.constraint_priority(index));
            ranges.push(self.ranges.get(index).cloned().flatten());
            expressions.push(expression);
        }
        let pending = self.pending.iter().filter_map(|&(slot, value)| {
            Some((constraint_of.get(slot).copied().flatten()?, value))
        });
        self.pending = pending.collect();
        (self.entities, self.params, self.fixed, self.weights) = (entities, params, fixed, weights);
        (self.constraints, self.states) = (constraints, states);
        (self.priorities, self.ranges, self.expressions) = (priorities, ranges, expressions);
        self.removed.clear();
        self.drag = None;
        self.plans = PlanCache::default();
        self.weak_plans = PlanCache::default();
        self.revision += 1;
        let renumbering = crate::edit::Renumbering {
            entities: entity_of,
            constraints: constraint_of,
        };
        self.names.renumber(&renumbering);
        renumbering
    }

    /// Whether entity `id` has been removed.
    pub fn is_entity_removed(&self, id: EntityId) -> bool {
        self.removed.get(id).copied().unwrap_or(false)
    }

    // ── Names ────────────────────────────────────────────────────────────────

    /// Names entity `id` `name` (see [`crate::names`]). The entity keeps the
    /// name through every edit and [`Sketch::compact`], and loses it when it
    /// is removed; a new name for one that has a name takes its place. No
    /// other entity of the sketch can have it, and an entity that is not there
    /// (never added, or removed) cannot be named.
    pub fn set_entity_name(
        &mut self,
        id: EntityId,
        name: impl Into<String>,
    ) -> Result<(), NameError> {
        if id >= self.entities.len() || self.is_entity_removed(id) {
            return Err(NameError::NoSuch);
        }
        self.names.set_entity(id, name.into())
    }

    /// Names constraint `index` `name`, as [`Sketch::set_entity_name`] names
    /// an entity. The name is of the slot: a constraint put in it
    /// ([`Sketch::replace_constraint`]) has the name.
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

    /// The names of the entities and the constraints, looked up either way:
    /// what a report numbers, by name.
    pub fn names(&self) -> &Names {
        &self.names
    }

    /// A counter that changes whenever the structure of the system does:
    /// an entity or constraint added or removed, a constraint enabled,
    /// suppressed or replaced, a parameter fixed. Changing a dimension value
    /// or moving geometry leaves it alone, so anything derived from the
    /// structure alone (the components, for one) can be kept while it holds.
    pub fn topology_revision(&self) -> u64 {
        self.revision
    }

    // ── Model check ──────────────────────────────────────────────────────────

    /// What of how it is stored does not fit together, in words: parameters
    /// of an entity past the end of the list, a curve that is not there, more
    /// of a per-constraint or per-entity setting than there are of those.
    /// Nothing, for a sketch built through its methods, which keep these;
    /// one read from a file had nothing keep them ([`crate::interchange`]).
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
            if e.param_start
                .checked_add(e.param_count())
                .is_none_or(|end| end > params)
            {
                out.push(format!(
                    "entity {id} has parameters past the {params} there are"
                ));
            }
            if let Some(on) = e.on.filter(|&on| on >= entities) {
                out.push(format!("entity {id} is on entity {on}, which is not there"));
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
                longer("weights", self.weights.len(), "entities", entities),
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
        out
    }

    /// Check the model for defects that would make a solve meaningless or
    /// panic: constraints referring to entities that do not exist, were
    /// removed, or are of the wrong kind, control points a spline does not
    /// have, a curve length between points of two curves, contacts on no
    /// curve and offsets of none, splines that are none, copies of another kind
    /// than their originals, groups with another shape, and values or
    /// parameters that are not finite. Removed constraints are not checked.
    pub fn validate(&self) -> Result<(), Vec<SketchError>> {
        let mut errors = Vec::new();
        for (index, value) in self.params.iter().enumerate() {
            if !value.is_finite() && !self.is_param_of_removed_entity(index) {
                errors.push(SketchError::NonFiniteParameter { index });
            }
        }
        for (id, e) in self.entities.iter().enumerate() {
            let on_a_curve = e.on.is_some_and(|on| {
                self.entities
                    .get(on)
                    .is_some_and(|curve| curve::CURVES.contains(&curve.kind))
                    && !self.is_entity_removed(on)
            });
            if e.kind == EntityKind::Contact && !on_a_curve && !self.is_entity_removed(id) {
                errors.push(SketchError::ContactWithoutCurve { contact: id });
            }
            let of_an_offset = || (e.on).is_some_and(|on| self.entities[on].on.is_some());
            if e.kind == EntityKind::Offset
                && !self.is_entity_removed(id)
                && (!on_a_curve || of_an_offset())
            {
                errors.push(SketchError::OffsetWithoutCurve { offset: id });
            }
            if e.kind == EntityKind::Spline {
                let defect = match &e.spline {
                    Some(spline) => spline.defect(spline.count()),
                    None => Some("has no degree and no knots"),
                };
                if let Some(defect) = defect {
                    errors.push(SketchError::SplineDefect { spline: id, defect });
                }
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

    /// Checks `c` as [`Sketch::validate`] would once it were added, and adds
    /// nothing: what it refers to is there, not removed and of a kind it
    /// takes, the control points it names are the spline's, a curve length
    /// is between points of one curve, it fits the entities, and its values
    /// are finite. The errors name it by the index it would have.
    ///
    /// [`Sketch::add_constraint`] does not check (a sketch is checked as a
    /// whole when it is built by a host that can be trusted); this is for a
    /// host that adds constraints from what a user gave it, to refuse one
    /// that would make a solve panic before it is in the sketch.
    pub fn check_constraint(&self, c: &Constraint) -> Result<(), Vec<SketchError>> {
        let mut errors = Vec::new();
        self.constraint_defects(self.constraints.len(), c, None, &mut errors);
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// What is wrong with `c` as constraint `constraint` with the expression
    /// `expression`, onto `errors` (see [`Sketch::validate`]).
    fn constraint_defects(
        &self,
        constraint: usize,
        c: &Constraint,
        expression: Option<&Expr>,
        errors: &mut Vec<SketchError>,
    ) {
        let references = references_of(c, expression);
        if references.iter().all(|(e, _)| *e < self.entities.len()) {
            if let Constraint::CurveLength { from, to, .. } = c {
                let on = |p: &PointRef| curve::curve_of(*p, &self.entities);
                if let (Some(a), Some(b)) = (on(from), on(to)) {
                    if a != b {
                        errors.push(SketchError::DifferentCurves {
                            constraint,
                            curves: [a, b],
                        });
                    }
                }
            }
            if let Some(defect) = c.misfit(&self.entities) {
                errors.push(SketchError::Misfit { constraint, defect });
            }
        }
        for point in c.points() {
            let PointRef::Control { spline, index } = point else {
                continue;
            };
            let of = self.entities.get(spline).and_then(|e| e.spline.as_ref());
            if let Some(count) = of.map(|s| s.count()).filter(|&count| index >= count) {
                errors.push(SketchError::ControlPointOutOfRange {
                    constraint,
                    entity: spline,
                    index,
                    count,
                });
            }
        }
        for (entity, expected) in references {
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
        if !expression.map_or(c.has_finite_values(), Expr::has_finite_values) {
            errors.push(SketchError::NonFiniteValue { constraint });
        }
    }

    fn is_param_of_removed_entity(&self, index: usize) -> bool {
        let mut entities = self.entities.iter().enumerate();
        entities.any(|(id, e)| self.is_entity_removed(id) && e.params().contains(&index))
    }

    /// The states of the constraints with those of a priority above `level`
    /// suppressed.
    pub(crate) fn states_up_to(&self, level: u16) -> Vec<ConstraintState> {
        let state = |i: usize| match self.constraint_state(i) {
            ConstraintState::Active if self.constraint_priority(i) > level => {
                ConstraintState::Suppressed
            }
            state => state,
        };
        (0..self.constraints.len()).map(state).collect()
    }

    /// The constraints of this sketch in the states `states`, as the pipeline
    /// sees them.
    pub(crate) fn equations_with<'a>(
        &'a self,
        states: &'a [ConstraintState],
    ) -> SketchEquations<'a> {
        SketchEquations::with_states(
            &self.entities,
            &self.constraints,
            states,
            &self.ranges,
            &self.expressions,
        )
    }

    /// The enforced constraints of this sketch, as the pipeline sees them.
    /// How the sketch is built, block by block, as a solve from where it
    /// stands takes it (C-12): each point that two lines or circles put in
    /// place (two distances, a distance and a line, a length and an angle,
    /// along or across a held line…), the constraints that do and how many
    /// points they meet in, of which a solve takes the nearest to where it
    /// stands; each unknown one equation fixes by itself; and each part
    /// solved otherwise, by Newton's steps over all its unknowns together.
    /// It is a construction, point by point from what is placed before, as
    /// with ruler and compass, when nothing is solved otherwise.
    ///
    /// ```
    /// use gcs::constraint::Constraint::{Fixed, PointDistance};
    /// use gcs::{ConstructionStep, PointRef, Sketch};
    ///
    /// // A triangle on a held base, its apex by its distances to the ends.
    /// let mut sk = Sketch::new();
    /// let (a, b, c) = (sk.add_point(0.0, 0.0), sk.add_point(4.0, 0.0), sk.add_point(1.5, 2.0));
    /// sk.add_constraint(Fixed { point: PointRef::Point(a), x: 0.0, y: 0.0 });
    /// sk.add_constraint(Fixed { point: PointRef::Point(b), x: 4.0, y: 0.0 });
    /// let to_a = sk.add_constraint(PointDistance { p1: PointRef::Point(c), p2: PointRef::Point(a), distance: 3.0 });
    /// let to_b = sk.add_constraint(PointDistance { p1: PointRef::Point(c), p2: PointRef::Point(b), distance: 2.5 });
    /// let built = sk.construction();
    /// assert!(built.complete);
    /// let apex = ConstructionStep::Point { point: PointRef::Point(c), constraints: vec![to_a, to_b], roots: 2 };
    /// assert!(built.steps.contains(&apex));
    /// ```
    pub fn construction(&self) -> Construction {
        let eqs = self.equations();
        let blocks = crate::system::block_summaries(&eqs, &self.params, &self.fixed);
        let point_at = |[a, b]: [usize; 2]| {
            (self.entities.iter().enumerate())
                .flat_map(|(id, e)| match e.kind {
                    EntityKind::Point => vec![PointRef::Point(id)],
                    EntityKind::Line => vec![PointRef::LineStart(id), PointRef::LineEnd(id)],
                    EntityKind::Circle | EntityKind::Arc => vec![PointRef::Center(id)],
                    _ => Vec::new(),
                })
                .find(|p| {
                    p.stored(&self.entities)
                        .is_some_and(|(x, y)| (x, y) == (a, b) || (y, x) == (a, b))
                })
        };
        let steps: Vec<ConstructionStep> = (blocks.into_iter())
            .map(|b| {
                match (
                    b.point.and_then(|(at, roots)| Some((point_at(at)?, roots))),
                    b.unknowns,
                ) {
                    (Some((point, roots)), _) => ConstructionStep::Point {
                        point,
                        constraints: b.constraints,
                        roots,
                    },
                    (None, 0 | 1) => ConstructionStep::One {
                        constraints: b.constraints,
                    },
                    (None, unknowns) => ConstructionStep::Numeric {
                        constraints: b.constraints,
                        unknowns,
                    },
                }
            })
            .collect();
        let complete = !steps
            .iter()
            .any(|s| matches!(s, ConstructionStep::Numeric { .. }));
        Construction { steps, complete }
    }

    pub(crate) fn equations(&self) -> SketchEquations<'_> {
        self.equations_of(&self.constraints)
    }

    /// The same with other constraints in the slots.
    fn equations_of<'a>(&'a self, constraints: &'a [Constraint]) -> SketchEquations<'a> {
        SketchEquations::with_states(
            &self.entities,
            constraints,
            &self.states,
            &self.ranges,
            &self.expressions,
        )
    }

    // ── DOF analysis ─────────────────────────────────────────────────────────

    /// True degrees of freedom: free parameters − rank of the constraint
    /// Jacobian at the current parameters (the same account as
    /// [`Sketch::diagnose`]).
    ///
    /// - `dof > 0`: under-constrained (the sketch can still move).
    /// - `dof == 0`: no freedom left.
    ///
    /// Redundant equations consume no freedom, so the value is never
    /// negative and does not signal over-constraint by itself: read the
    /// redundant / conflicting sets from [`Sketch::diagnose`] for that.
    /// This runs a rank-revealing factorisation per connected component;
    /// [`Sketch::structural_dof_estimate`] is the cheap count.
    pub fn dof(&self) -> i64 {
        self.diagnose().dof
    }

    /// Count-based estimate: (free parameters) − (equations of the active
    /// constraints).
    ///
    /// No factorisation, but only an estimate: it is exact when every
    /// equation is independent, too low when some are redundant, and it
    /// counts across the whole sketch (a surplus in one place hides a
    /// freedom in another). A negative value does mean the system has
    /// redundant or conflicting equations.
    pub fn structural_dof_estimate(&self) -> i64 {
        let free = self.fixed.iter().filter(|&&f| !f).count() as i64;
        free - self.active_equation_count() as i64
    }

    fn active_equation_count(&self) -> usize {
        let eqs = self.equations();
        system::equation_total(&eqs, &system::all_indices(&eqs))
    }

    /// Detailed DOF analysis: free parameters, equations, Jacobian rank,
    /// the true DOF, the count-based estimate, and the free parameter
    /// indices.
    pub fn dof_analysis(&self) -> DofReport {
        let free_param_indices: Vec<usize> =
            (0..self.params.len()).filter(|&i| !self.fixed[i]).collect();
        let equations = self.active_equation_count();
        let diagnosis = self.diagnose();
        DofReport {
            free_params: free_param_indices.len(),
            equations,
            rank: diagnosis.rank,
            dof: diagnosis.dof,
            structural_dof: free_param_indices.len() as i64 - equations as i64,
            free_param_indices,
        }
    }

    // ── Solver ────────────────────────────────────────────────────────────────

    /// Run the Newton-Raphson GCS solver.
    ///
    /// Modifies entity parameters in-place.  Returns a [`SolveResult`]
    /// describing convergence. A connected component that does not converge
    /// gets its starting parameters back; use [`Sketch::solve_with`] to keep
    /// the last iterate instead.
    pub fn solve(&mut self) -> SolveResult {
        self.solve_with(&SolveOptions::default())
    }

    /// [`Sketch::solve`] with explicit [`SolveOptions`] (tolerance,
    /// iteration limit, what a failed solve leaves behind).
    ///
    /// With priorities set ([`Sketch::set_constraint_priority`]) the
    /// levels are taken in turn, each from the solution of the one below,
    /// and the first level that cannot be met is left out:
    /// [`SolveResult::satisfied_level`] is the last one that was.
    ///
    /// A solve that does not arrive — it stalls, runs out of iterations,
    /// or lands on another branch
    /// ([`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)) —
    /// and has a dimension changed by
    /// [`Sketch::set_constraint_value`] since the last solve that did
    /// arrive walks that change there a step at a time instead: from the
    /// value the last solve met to the value asked for, halving a step
    /// that fails, down to a thirty-second of the whole change. A solve
    /// that arrives in one go is untouched by this, down to the last bit
    /// and the iteration count.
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
    /// A solve that ends with a line the sketch had shrunk to no length, or
    /// a circle or arc to no radius, has not solved its constraints: that is
    /// not what the geometry stands for (see [`Sketch::conflicts`]). The
    /// components that did so are solved again from where they started,
    /// whole and by damped steps, and if that collapses geometry too, once
    /// more with what collapsed held at its size there; a solution that
    /// collapses nothing is kept. Without one, the solve fails,
    /// [`SolveStatus::Stalled`](crate::SolveStatus::Stalled), and what it
    /// moved is put back (unless the options keep the last
    /// iterate). Geometry the host drew of no size does not count, nor does
    /// a piece of an offset, which comes to nothing as its curve bends
    /// ([`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)), nor a
    /// place a walk passes on its way (a width through zero).
    ///
    /// A drawing moved by what holds it — its [`Constraint::Fixed`]s replaced
    /// by ones that hold its points elsewhere, all by the same amount — is
    /// moved with them first if it was solved: there it is a solution, in
    /// the configuration it had, however far the move (from where it was, a
    /// solve can stall, or arrive with a side no constraint holds mirrored).
    /// So is one drawn roughly when its holds moved by more than ten times as
    /// much as it is off its other constraints, and it is solved from there,
    /// every side as drawn; if that does not arrive, again from where it was.
    /// One drawn roughly and moved by less is solved from where it was drawn,
    /// and again from where it is moved with them if that does not arrive. Not
    /// a drawing that a hold that has not moved, or a held point, anchors as
    /// well. A solve that fails puts the drawing back where the host had it.
    ///
    /// One that does not converge is started again from elsewhere as many
    /// times as [`SolveOptions::restarts`] says: none by default.
    pub fn solve_with(&mut self, options: &SolveOptions) -> SolveResult {
        let first = self.solve_once(options);
        let reach = |sk: &Self| sk.unmet_reach(None, options.tolerance);
        let again = |sk: &mut Self| sk.solve_once(options);
        crate::restart::restarted(self, first, options.restarts, reach, again)
    }

    /// [`Sketch::solve_with`] but for its restarts.
    fn solve_once(&mut self, options: &SolveOptions) -> SolveResult {
        let (before, size, pending) = (
            self.params.clone(),
            self.drawing_size(),
            self.pending.clone(),
        );
        // A drawing that was solved, its holds since all moved alike, is a
        // solution once moved with them, in the configuration it had: from
        // where it was, a solve can stall, or come out mirrored where no
        // side is held, once the move is larger than the drawing.
        // So is a rough one moved by much more than it is off: from where it
        // was, a solve can come out with a side no constraint holds mirrored.
        let moved = self.moved_with_holds(&before, Moved::SolvedOrFar(options.tolerance));
        if let Some(moved) = &moved {
            self.params.clone_from(moved);
        }
        let mut result = crate::jump::solve(self, options);
        if let Some(moved) = moved.as_ref().filter(|_| !result.converged) {
            // A failed solve puts the drawing back where the host had it.
            for (p, (m, b)) in moved.iter().zip(&before).enumerate() {
                if m != b {
                    self.params[p] = *b;
                }
            }
        }
        if !crate::jump::arrived(&result)
            && result.status != crate::numerics::SolveStatus::Interrupted
        {
            // Again from the other start: from where it was drawn, when it was
            // moved; else (a rough one) from where it is moved with them.
            let other = match moved {
                Some(_) => Some(before.clone()),
                None => self.moved_with_holds(&before, Moved::Any),
            };
            if let Some(start) = other {
                let mut t = self.clone();
                t.params = start;
                let again = crate::jump::solve(&mut t, options);
                if crate::jump::arrived(&again) {
                    (self.params, self.pending) = (t.params, t.pending);
                    result = SolveResult {
                        iterations: result.iterations + again.iterations,
                        ..again
                    };
                }
            }
        }
        let first = result.clone();
        let collapsed = self.reject_collapsed(&before, size, &mut result, options);
        let failed = self.collapsed_where_failed(&before, size, &first, options);
        if let Some(collapsed) = Collapsed::either(collapsed, failed) {
            let again = Again {
                before: &before,
                size,
                met: &pending,
                first: &first,
            };
            self.again_damped(&collapsed, again, &mut result, options);
            if crate::jump::arrived(&result) {
                self.pending.clear();
            } else {
                // What was asked for is still to be met.
                self.pending = pending;
            }
        }
        result
    }

    /// The geometry `at`, each component of it whose held points have all
    /// been moved by one and the same amount moved with them: every free
    /// point of it by that much. Which components: see [`Moved`]. `None`
    /// when no component is so.
    ///
    /// A host moves a drawing by moving what holds it, a [`Constraint::Fixed`]
    /// replaced by one that holds the point elsewhere. A dimension changed by
    /// much is walked there ([`crate::jump`]); a held point is not, and a
    /// solve from the drawing where it was can stall, or come out on another
    /// branch, once the move is larger than the drawing (a solve may even
    /// arrive with an unheld side mirrored). Moved with what holds it, the
    /// drawing is where it is to be, whatever the distance: a translation
    /// keeps every relation of the drawing to itself, and its sides, and a
    /// solved drawing is a solution there as it stands. A component held in
    /// some other way as well (by a hold that has not moved, or by held
    /// points) is left where it is.
    fn moved_with_holds(&self, at: &[f64], which: Moved) -> Option<Vec<f64>> {
        let eqs = self.equations();
        let mut moved = at.to_vec();
        let mut any = false;
        for group in self.components() {
            let mut offsets = group.iter().filter_map(|&c| match self.constraints[c] {
                Constraint::Fixed { point, x, y } if eqs.equation_count(c) > 0 => {
                    let here: DVec2 = point.point_coords(at, &self.entities).into();
                    Some(DVec2::new(x, y) - here)
                }
                _ => None,
            });
            let Some(by) = offsets.next() else {
                continue;
            };
            let near = |off: DVec2| (off - by).length() <= 1e-9 * (1.0 + by.length());
            if by == DVec2::ZERO || !offsets.all(near) {
                continue;
            }
            if let Moved::SolvedOrFar(tolerance) = which {
                let rest: Vec<usize> = (group.iter().copied())
                    .filter(|&c| !matches!(self.constraints[c], Constraint::Fixed { .. }))
                    .collect();
                let residuals = system::eval_residuals(&eqs, &rest, at);
                let unit = system::equation_unit(&eqs, &rest, at);
                let solved = crate::numerics::rms(&residuals) <= tolerance * unit;
                let far = by.length() > Moved::FAR * crate::numerics::largest(&residuals);
                if !solved && !far {
                    continue;
                }
            }
            // The coordinates of its points, those the component touches: one
            // of them held anchors it.
            let touched = system::touched_params(&eqs, &group, at);
            let points: Vec<(usize, usize)> = (self.entities.iter().enumerate())
                .filter(|&(id, _)| !self.is_entity_removed(id))
                .flat_map(|(_, e)| {
                    (0..2 * crate::copies::Layout::of(e).points()).map(|k| (e.param(k), k))
                })
                .filter(|&(p, _)| touched.binary_search(&p).is_ok())
                .collect();
            if points.iter().any(|&(p, _)| self.fixed[p]) {
                continue;
            }
            for (p, k) in points {
                moved[p] += if k % 2 == 0 { by.x } else { by.y };
            }
            any = true;
        }
        any.then_some(moved)
    }

    /// What a restart of a solve of the components `only` moves, and how far
    /// (see [`crate::restart::unmet_reach`]).
    fn unmet_reach(&self, only: Option<&[usize]>, tolerance: f64) -> Vec<(usize, f64)> {
        let (eqs, params) = (self.equations(), &self.params);
        let components = self.components();
        crate::restart::unmet_reach(&eqs, &components, only, params, &self.fixed, tolerance)
    }

    /// One solve of the whole sketch from the geometry as it stands —
    /// every priority level in turn — with no walking of a jump. `met`:
    /// see [`Sketch::branch_signature`].
    fn solve_levels(&mut self, options: &SolveOptions, met: &[(usize, f64)]) -> SolveResult {
        let levels = self.soft_levels();
        if levels.is_empty() {
            return self.solve_selected_inner(None, &CoreOptions::from(options), met);
        }
        let signature = self.branch_signature(met);
        // The constraints that have to hold, first and on their own.
        let mut result = self.solve_up_to(0, options);
        if !result.converged {
            return result;
        }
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
        crate::branch::flag_turn_over(
            &self.equations(),
            &self.params,
            &signature,
            &mut result.status,
        );
        result
    }

    /// Which branch the geometry is on (see [`crate::branch`]): the side
    /// of every quantity the active constraints watch.
    ///
    /// `met` gives, for a dimension slot whose value has changed since the
    /// geometry was solved, the value it was solved for. A witness that
    /// reads its constraint's value (whether an angle's line runs along
    /// the angle or against it) is taken against that one: the geometry
    /// has not moved yet, and against the new value it would only say how
    /// far the solve has to go.
    fn branch_signature(&self, met: &[(usize, f64)]) -> Vec<i8> {
        if met.is_empty() {
            return crate::branch::of_system(&self.equations(), &self.params);
        }
        let mut constraints = self.constraints.clone();
        for &(slot, value) in met {
            constraints[slot].set_value(value);
        }
        crate::branch::of_system(&self.equations_of(&constraints), &self.params)
    }

    /// The priority levels above zero that some active constraint has,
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

    /// Solve with every active constraint of priority `level` or below,
    /// from the geometry as it stands. The plans of the whole sketch do
    /// not describe this system, so this one is laid out afresh.
    fn solve_up_to(&mut self, level: u16, options: &SolveOptions) -> SolveResult {
        let states = self.states_up_to(level);
        // (Of the fields, so that the parameters can be lent apart.)
        let eqs = SketchEquations::with_states(
            &self.entities,
            &self.constraints,
            &states,
            &self.ranges,
            &self.expressions,
        );
        let plans = system::Plans::new(&eqs, &self.params);
        solve_within(
            &eqs,
            &mut self.params,
            &self.fixed,
            &plans,
            None,
            &CoreOptions::from(options),
        )
    }

    /// Rank-revealing diagnosis of the constraint system at the current
    /// parameters (true DOF, redundant / conflicting constraint indices).
    /// Suppressed and removed constraints take no part. A component that
    /// reads as conflicting where it stands is solved first, on a copy, and
    /// read where that solve leaves it, so that a sketch not solved yet is
    /// not taken for a conflict; see [`crate::diagnosis`].
    pub fn diagnose(&self) -> crate::diagnosis::Diagnosis {
        system::diagnose_settled(
            &self.equations(),
            &self.params,
            &self.fixed,
            &NoGauge,
            &|d| self.settled(d),
        )
    }

    /// The parameters of a copy of the sketch whose components that hold a
    /// constraint `diagnosis` names conflicting have been solved
    /// ([`Sketch::solve_selected`]; see [`crate::diagnosis`]); `None` when
    /// there are none, or the solve moved nothing.
    fn settled(&self, diagnosis: &crate::diagnosis::Diagnosis) -> Option<Vec<f64>> {
        if diagnosis.conflicting.is_empty() {
            return None;
        }
        let only = crate::conflict::in_conflict(&self.components(), diagnosis);
        let mut t = self.clone();
        let r = t.solve_selected(Some(&only));
        if !r.converged && crate::conflict::worth_retrying(r.status) {
            // As a test of `conflicts` that stalls: again from a nudge, of the
            // parameters of those components alone.
            let mut u = self.clone();
            let reach = u.unmet_reach(Some(&only), crate::numerics::RESIDUAL_TOL);
            let mut next = crate::numerics::uniform(crate::conflict::NUDGE_SEED);
            crate::restart::nudge(&mut u.params, &reach, crate::conflict::NUDGE, &mut next);
            if u.solve_selected(Some(&only)).converged {
                t = u;
            }
        }
        (t.params != self.params).then_some(t.params)
    }

    /// The state of every entity and constraint at the current parameters
    /// (see [`crate::status`]): one [`EntityStatus`](crate::EntityStatus)
    /// per entity — the most serious of conflicting, unsolved,
    /// over-defined, under-defined and well-defined that applies — and one
    /// [`ConstraintStatus`](crate::ConstraintStatus) per constraint. It
    /// runs [`Sketch::diagnose`] and [`Sketch::mobility`] (a factorisation
    /// each per component); call it after a solve, not every frame. Whether
    /// a constraint is met is read where the geometry stands, the rest where
    /// [`Sketch::diagnose`] reads it: a sketch drawn off its solution has
    /// constraints [`Unmet`](crate::ConstraintStatus::Unmet), not
    /// [`Conflicting`](crate::ConstraintStatus::Conflicting), unless a solve
    /// of them fails too. When
    /// some constraint could go without lowering the rank, it also builds
    /// a witness configuration (the free geometry moved off by a fixed
    /// pseudo-random amount, the geometric relations solved for again,
    /// every dimension set to what it measures there) and tests those
    /// constraints there too: one that is independent at the witness is
    /// [`Singular`](crate::ConstraintStatus::Singular), dependent only
    /// where the geometry stands.
    pub fn status(&self) -> crate::status::Status {
        let eqs = self.equations();
        let witness = |candidates: &[usize], rank: usize| {
            let w = self.witness()?;
            // At a generic configuration no set of constraints has a lower
            // rank than here: with the same rank overall, every constraint
            // that could go here can go there too.
            let eqs = w.equations();
            let (there, spares) = crate::status::diagnose(&eqs, &w.params, &w.fixed, &NoGauge);
            if there.rank == rank {
                return Some(candidates.to_vec());
            }
            Some(crate::status::removable(
                &eqs, &w.params, &w.fixed, &NoGauge, &spares, candidates,
            ))
        };
        let removed = |e: usize| self.is_entity_removed(e);
        let of_constraint = |c: usize| eqs.acts_on(c).collect();
        let mut status = crate::status::status_of(
            &eqs,
            &self.params,
            &self.fixed,
            &NoGauge,
            crate::status::Entities {
                witness: Some(&witness),
                removed: &removed,
                count: self.entities.len(),
                params_of: &|e| self.entity_param_range(e),
                of_constraint: &of_constraint,
                settle: &|d| self.settled(d),
            },
        );
        // A limit is no equation of those. It is kept or it is not.
        for c in eqs.limits() {
            status.constraints[c] = crate::status::kept(eqs.passed_by(c, &self.params));
        }
        status
    }

    /// Puts constraint `index` on its other branch, and every other
    /// constraint on the branch it is on (the sides a solve keeps and a drag
    /// does not cross, see
    /// [`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)): what a
    /// host offers as "flip". A tangency goes to the other side of its line,
    /// a horizontal or vertical line points the other way, the second line
    /// of an angle, a parallel or a perpendicular runs the other way round
    /// (the angle `θ + π`), a symmetric pair changes sides.
    ///
    /// `None` when the constraint is not active, is a limit (a range has no
    /// other side), or has no other branch that a flip reaches: a distance,
    /// a coincidence, a point on a curve.
    /// A dimension whose side is part of its value (a signed distance, the
    /// side of [`Constraint::CircleLineDistance`]) is flipped by changing the
    /// value.
    ///
    /// It gets there as a dimension jump does ([`Sketch::solve_with`]), on a copy of
    /// the sketch in which the constraint is a dimension that says how far
    /// the other branch is: an angle is turned half a turn (a parallel, a
    /// perpendicular, a horizontal or vertical line, a tangency of curves at
    /// a point first become the angle they hold), a tangent circle's centre
    /// is taken from the radius off its line on one side to the radius on
    /// the other, each point of a symmetric pair from its distance off the
    /// mirror on one side to the same on the other. The copy is solved
    /// straight there first, and walked a step at a time only when that does
    /// not arrive; every stop must keep the other constraints' branches. A
    /// half turn goes first the way that ends nearer the angle the
    /// constraint stands for (so that a flip back retraces a flip), and the
    /// other way when that one cannot get there. Then the sketch is solved
    /// from where the copy is. When the copy cannot get there, or the sketch
    /// does not solve from there, the sketch is left as it was and the result
    /// says why (a [`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)
    /// when another constraint would have turned over); the iterations count
    /// both.
    pub fn flip(&mut self, index: usize) -> Option<SolveResult> {
        self.flip_with(index, &SolveOptions::default())
    }

    /// [`Sketch::flip`] with explicit [`SolveOptions`].
    pub fn flip_with(&mut self, index: usize, options: &SolveOptions) -> Option<SolveResult> {
        self.flip_all_with(&[index], options)
    }

    /// [`Sketch::flip`] of several constraints at once: each to its other
    /// branch, every other constraint on the branch it is on. What cannot be
    /// flipped one at a time can be together: one horizontal side of a
    /// rectangle cannot point the other way on its own, the two together
    /// can (the rectangle turned through zero width). `None` when one of
    /// them is not active, is a limit, has no branch a flip reaches, or is
    /// named twice; `Some` with an empty list does nothing and says so
    /// (`Converged`, no iterations).
    pub fn flip_all(&mut self, indices: &[usize]) -> Option<SolveResult> {
        self.flip_all_with(indices, &SolveOptions::default())
    }

    /// [`Sketch::flip_all`] with explicit [`SolveOptions`].
    pub fn flip_all_with(
        &mut self,
        indices: &[usize],
        options: &SolveOptions,
    ) -> Option<SolveResult> {
        let mut transits = Vec::with_capacity(indices.len());
        for (k, &index) in indices.iter().enumerate() {
            let usable = self.constraint_state(index) == ConstraintState::Active
                && self.constraint_limits(index).is_none()
                && !indices[..k].contains(&index);
            if !usable {
                return None;
            }
            transits.push((index, self.transit(index)?));
        }
        // What a flip puts in is made of what the geometry measures: of
        // geometry that is no number, nothing to put in.
        let fits = |c: &Constraint| self.check_constraint(c).is_ok();
        let made = |transit: &Transit| {
            fits(&transit.instead) && transit.extra.iter().all(|(c, _)| fits(c))
        };
        if !transits.iter().all(|(_, transit)| made(transit)) {
            return None;
        }
        if transits.is_empty() {
            return Some(SolveResult {
                converged: true,
                residual: 0.0,
                iterations: 0,
                status: crate::SolveStatus::Converged,
                satisfied_level: 0,
            });
        }
        let walk = |targets: &[f64]| {
            let mut t = self.clone();
            for (index, transit) in &transits {
                t.replace_constraint(*index, transit.instead.clone());
            }
            for ((index, transit), &to) in transits.iter().zip(targets) {
                for (c, to) in transit.extra.iter().cloned() {
                    let slot = t.add_constraint(c);
                    if let Some(to) = to {
                        t.set_constraint_value(slot, to);
                    }
                }
                t.set_constraint_value(*index, to);
            }
            let result = t.solve_with(&once(options));
            (t, result)
        };
        // A half turn either way round: one may be open and the other not
        // (the line swings past something it may not cross), and several
        // that turn together go the same way round (the sides of a rectangle
        // turned through zero width shear it, both one way). So: each the
        // way it prefers; all anticlockwise; all clockwise; each the other
        // way. (Any other mix is not tried.)
        let pick = |choose: &dyn Fn(f64, f64) -> f64| -> Vec<f64> {
            let each = transits.iter().map(|(_, transit)| match transit.back {
                Some(back) => choose(transit.to, back),
                None => transit.to,
            });
            each.collect()
        };
        let mut tries: Vec<Vec<f64>> = Vec::new();
        for targets in [
            pick(&|to, _| to),
            pick(&f64::max),
            pick(&f64::min),
            pick(&|_, back| back),
        ] {
            if !tries.contains(&targets) {
                tries.push(targets);
            }
        }
        let (mut t, mut on_the_way) = walk(&tries[0]);
        for targets in &tries[1..] {
            if crate::jump::arrived(&on_the_way) {
                break;
            }
            let (other, again) = walk(targets);
            if crate::jump::arrived(&again) {
                (t, on_the_way) = (other, again);
            } else {
                on_the_way.iterations += again.iterations;
            }
        }
        Some(self.take_from(&t, on_the_way, options))
    }

    /// Solves from `point` put at `at`: of the solutions the sketch has, the
    /// one a solve finds from there, which is the one nearest to it — a help
    /// point. Measured: a point on a line and a circle goes to the nearer of
    /// the two crossings from every start of a grid but those exactly as far
    /// from both (they stall); a line from a held point tangent to a circle
    /// takes the one of its four tangent directions nearest the way it was
    /// drawn, but where it was drawn exactly between two. The geometry as it
    /// is drawn is the help point of every solve; this is for a host that
    /// wants another solution than the one the sketch is on (the other
    /// crossing, the other tangent) without moving the geometry itself.
    ///
    /// The sides the result is on are those of the solution near `at`: a
    /// [`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip) is against
    /// the geometry with the point put there, and [`Sketch::sides`] before
    /// and after tells what turned. When the solve does not converge the
    /// sketch is left as it was. `None` for a point the sketch does not store
    /// itself (an arc's ends, a contact, an ellipse's minor end: they are
    /// worked out from their curve), of an entity that was removed, or with
    /// a coordinate that is held.
    pub fn solve_near(&mut self, point: PointRef, at: DVec2) -> Option<SolveResult> {
        self.solve_near_with(point, at, &SolveOptions::default())
    }

    /// [`Sketch::solve_near`] with explicit [`SolveOptions`].
    pub fn solve_near_with(
        &mut self,
        point: PointRef,
        at: DVec2,
        options: &SolveOptions,
    ) -> Option<SolveResult> {
        if !self.has_point(point) {
            return None;
        }
        let (x, y) = point.stored(&self.entities)?;
        let owner = self
            .entities
            .iter()
            .position(|e| e.params().any(|p| p == x))?;
        if self.is_entity_removed(owner) || self.fixed[x] || self.fixed[y] {
            return None;
        }
        let mut t = self.clone();
        (t.params[x], t.params[y]) = (at.x, at.y);
        let result = t.solve_with(&once(options));
        if result.converged {
            (self.params, self.pending) = (t.params, t.pending);
        }
        Some(result)
    }

    /// Which side every constraint that has one is on, as it stands: a
    /// snapshot to put the sketch back to with [`Sketch::restore_sides`].
    /// It can be kept with the document (with feature `serde`): the sides a
    /// host means a sketch to have, whatever its geometry comes to.
    pub fn sides(&self) -> Sides {
        let eqs = self.equations();
        let signature = |c| crate::branch::signature(&eqs, &[c], &self.params);
        Sides {
            signs: (0..self.constraints.len()).map(signature).collect(),
        }
    }

    /// Flips back, all together ([`Sketch::flip_all`]), every constraint
    /// that is on another side than in `sides`: what a host does after a
    /// solve from geometry drawn roughly, or moved by hand, comes out with
    /// something turned over
    /// ([`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)), to have
    /// the sketch it drew. A constraint added since the snapshot, or one
    /// whose side has no flip (an inner tangency's which-is-inside, a
    /// circle's radius through zero), is left as it is. `None` when nothing
    /// is to be flipped back.
    pub fn restore_sides(&mut self, sides: &Sides) -> Option<SolveResult> {
        self.restore_sides_with(sides, &SolveOptions::default())
    }

    /// [`Sketch::restore_sides`] with explicit [`SolveOptions`].
    pub fn restore_sides_with(
        &mut self,
        sides: &Sides,
        options: &SolveOptions,
    ) -> Option<SolveResult> {
        let now = self.sides();
        // (The first sign of a constraint is the side a flip changes.)
        let turned = |c: usize| match (sides.signs[c].first(), now.signs[c].first()) {
            (Some(&was), Some(&is)) => was != 0 && is != 0 && was != is,
            _ => false,
        };
        let flippable = |c: usize| {
            self.constraint_state(c) == ConstraintState::Active
                && self.constraint_limits(c).is_none()
                && self.transit(c).is_some()
        };
        let back: Vec<usize> = (0..sides.signs.len().min(now.signs.len()))
            .filter(|&c| turned(c) && flippable(c))
            .collect();
        if back.is_empty() {
            return None;
        }
        self.flip_all_with(&back, options)
    }

    /// Turns the points `a`, `b`, `c` the other way round — `c` to its
    /// mirror image across the line through `a` and `b`, as near as the
    /// constraints let it — and every constraint keeps its side: a branch
    /// that no constraint has a side for, such as which way a four-bar
    /// linkage is put together (`a`, `b` the far ends of its crank and its
    /// ground link, `c` where its coupler meets its rocker), or a bisector
    /// turned round. A solve keeps such a branch as it keeps any other: it
    /// is this that takes the sketch across.
    ///
    /// It gets there as [`Sketch::flip`] does, on a copy with a line through
    /// `a` and `b` and the distance of `c` from it taken to minus itself.
    /// `None` when `c` is on that line, or `a` and `b` are one point: the
    /// points run neither way round; and when one of them is no point of the
    /// sketch ([`Sketch::has_point`]).
    pub fn flip_turn(&mut self, a: PointRef, b: PointRef, c: PointRef) -> Option<SolveResult> {
        self.flip_turn_with(a, b, c, &SolveOptions::default())
    }

    /// [`Sketch::flip_turn`] with explicit [`SolveOptions`].
    pub fn flip_turn_with(
        &mut self,
        a: PointRef,
        b: PointRef,
        c: PointRef,
        options: &SolveOptions,
    ) -> Option<SolveResult> {
        if ![a, b, c].iter().all(|&p| self.has_point(p)) {
            return None;
        }
        let (from, to) = (self.point_coords(a), self.point_coords(b));
        let height = (to - from).perp_dot(self.point_coords(c) - from);
        if height == 0.0 || !height.is_finite() {
            return None;
        }
        let mut t = self.clone();
        let line = t.add_line(from.x, from.y, to.x, to.y);
        t.add_constraint(Constraint::Coincident(PointRef::LineStart(line), a));
        t.add_constraint(Constraint::Coincident(PointRef::LineEnd(line), b));
        let off = Constraint::PointLineDistance {
            point: c,
            line,
            distance: 0.0,
        };
        let distance = off.measure(&t.params, &t.entities)?;
        let slot = t.add_constraint(Constraint::PointLineDistance {
            point: c,
            line,
            distance,
        });
        t.set_constraint_value(slot, -distance);
        let on_the_way = t.solve_with(&once(options));
        Some(self.take_from(&t, on_the_way, options))
    }

    /// The end of a flip: when the copy `t` got there (`on_the_way`), the
    /// sketch takes its geometry and is solved from there, and is put back
    /// as it was when that does not arrive.
    fn take_from(
        &mut self,
        t: &Sketch,
        on_the_way: SolveResult,
        options: &SolveOptions,
    ) -> SolveResult {
        if !crate::jump::arrived(&on_the_way) {
            return on_the_way;
        }
        let (params, pending) = (self.params.clone(), std::mem::take(&mut self.pending));
        let n = self.params.len();
        self.params.copy_from_slice(&t.params[..n]);
        let mut result = self.solve_with(&once(options));
        if !crate::jump::arrived(&result) {
            (self.params, self.pending) = (params, pending);
        }
        result.iterations += on_the_way.iterations;
        result
    }

    /// How [`Sketch::flip`] gets constraint `index` to its other branch;
    /// `None` when it has none that a flip reaches.
    fn transit(&self, index: usize) -> Option<Transit> {
        use std::f64::consts::{FRAC_PI_2, PI};
        let along = |line: EntityId| {
            self.point_coords(PointRef::LineEnd(line))
                - self.point_coords(PointRef::LineStart(line))
        };
        let tangent = |point: PointRef| curve::jet_at(point, &self.params, &self.entities).d1;
        // Half a turn on from `from`, the angle `instead` holds now: first
        // the way that ends nearer `home`, the angle the constraint stands
        // for, so that a flip back retraces a flip rather than going on
        // round. (Both ways can be open and end on solutions no branch tells
        // apart: a bisector that the half turn takes on round to its reverse.)
        let turned = |instead: Constraint, from: f64, home: f64| {
            let (on, back) = (from + PI, from - PI);
            let (to, back) = if (back - home).abs() < (on - home).abs() {
                (back, on)
            } else {
                (on, back)
            };
            Transit {
                instead,
                extra: Vec::new(),
                to,
                back: Some(back),
            }
        };
        let half = |minus: bool| if minus { PI } else { 0.0 };
        let quarter = |minus: bool| if minus { -FRAC_PI_2 } else { FRAC_PI_2 };
        // The signed distance of `point` from `line` (left positive).
        let off = |point: PointRef, line: EntityId| {
            let height = Constraint::PointLineDistance {
                point,
                line,
                distance: 0.0,
            };
            let from = height.measure(&self.params, &self.entities)?;
            (from != 0.0).then_some(Constraint::PointLineDistance {
                point,
                line,
                distance: from,
            })
        };
        // Whether direction `b` runs along the angle `angle` from `a` (the
        // branch witness of an angle) or against it.
        let runs = |angle: f64, a: DVec2, b: DVec2| {
            angle.cosine() * a.dot(b) + angle.sine() * a.perp_dot(b) >= 0.0
        };
        // An angle held as `instead` with the value the geometry runs along:
        // its own, or that plus a half turn where it runs against it.
        let angle = |mut instead: Constraint, angle: f64, along: bool| {
            let from = if along { angle } else { angle + PI };
            instead.set_value(from);
            turned(instead, from, angle)
        };
        let c = self.constraints[index].clone();
        Some(match c {
            Constraint::Angle { l1, l2, angle_rad } => {
                angle(c, angle_rad, runs(angle_rad, along(l1), along(l2)))
            }
            Constraint::LineAngle { line, angle_rad } => {
                angle(c, angle_rad, runs(angle_rad, DVec2::X, along(line)))
            }
            Constraint::AngleAt { a, b, angle_rad } => {
                angle(c, angle_rad, runs(angle_rad, tangent(a), tangent(b)))
            }
            Constraint::PointAngle {
                a,
                vertex,
                b,
                angle_rad,
            } => {
                let v = self.point_coords(vertex);
                let (a, b) = (self.point_coords(a) - v, self.point_coords(b) - v);
                angle(c, angle_rad, runs(angle_rad, a, b))
            }
            Constraint::Parallel(l1, l2) => {
                let from = half(along(l1).dot(along(l2)) < 0.0);
                turned(
                    Constraint::Angle {
                        l1,
                        l2,
                        angle_rad: from,
                    },
                    from,
                    0.0,
                )
            }
            Constraint::Perpendicular(l1, l2) => {
                let from = quarter(along(l1).perp_dot(along(l2)) < 0.0);
                turned(
                    Constraint::Angle {
                        l1,
                        l2,
                        angle_rad: from,
                    },
                    from,
                    0.0,
                )
            }
            Constraint::Horizontal(line) => {
                let from = half(along(line).x < 0.0);
                turned(
                    Constraint::LineAngle {
                        line,
                        angle_rad: from,
                    },
                    from,
                    0.0,
                )
            }
            Constraint::Vertical(line) => {
                let from = quarter(along(line).y < 0.0);
                turned(
                    Constraint::LineAngle {
                        line,
                        angle_rad: from,
                    },
                    from,
                    0.0,
                )
            }
            Constraint::TangentAt { a, b } => {
                let from = half(tangent(a).dot(tangent(b)) < 0.0);
                turned(
                    Constraint::AngleAt {
                        a,
                        b,
                        angle_rad: from,
                    },
                    from,
                    0.0,
                )
            }
            Constraint::NormalAt { a, b } => {
                let from = quarter(tangent(a).perp_dot(tangent(b)) < 0.0);
                turned(
                    Constraint::AngleAt {
                        a,
                        b,
                        angle_rad: from,
                    },
                    from,
                    0.0,
                )
            }
            Constraint::Tangent { circle, line } => {
                let height = off(PointRef::Center(circle), line)?;
                Transit {
                    to: -height.value()?,
                    instead: height,
                    extra: Vec::new(),
                    back: None,
                }
            }
            // Each point to the same distance off the mirror on the other
            // side: the symmetry itself would hold its first point's side.
            Constraint::Symmetric { p1, p2, line } => {
                let (one, other) = (off(p1, line)?, off(p2, line)?);
                Transit {
                    to: -one.value()?,
                    instead: one,
                    extra: vec![(other.clone(), Some(-other.value()?))],
                    back: None,
                }
            }
            _ => return None,
        })
    }

    /// The constraints that conflict, as minimal sets with a suggestion
    /// each (see [`crate::conflict`]): for every connected component that
    /// does not solve from where the sketch stands, nor, when that solve
    /// stalls, from a start nudged off it, sets of constraints that cannot
    /// all hold while any one of them could go, newest first; taking out
    /// the first constraint of every set lets the sketch solve (from where
    /// it stands, unless that is a start with no slope, such as two
    /// coincident points given a distance, which a solve cannot leave).
    /// A solve that only gets there by collapsing geometry (a line of no
    /// length, a circle of no radius) counts as failing; geometry that was
    /// collapsed before, as the host drew it, is no constraint's doing and
    /// does not count.
    /// Empty when the sketch solves. Each test is a solve of a copy, so
    /// this costs about as many solves as the sets have members; the
    /// sketch is not touched.
    pub fn conflicts(&self) -> Vec<crate::conflict::Conflict> {
        let active: Vec<usize> = (0..self.constraints.len())
            .filter(|&c| self.constraint_state(c) == ConstraintState::Active)
            .collect();
        let size = self.drawing_size();
        let drawn = self.collapsed(size);
        let solves = |t: &mut Sketch| {
            let r = t.solve();
            let broke = t
                .collapsed(size)
                .iter()
                .zip(&drawn)
                .any(|(&now, &was)| now && !was);
            (r.converged && !broke, r.status)
        };
        let fails = |on: &[usize]| {
            let mut t = self.clone();
            for &c in &active {
                if on.binary_search(&c).is_err() {
                    t.set_constraint_enabled(c, false);
                }
            }
            let start = t.params.clone();
            let (solved, status) = solves(&mut t);
            if solved || !crate::conflict::worth_retrying(status) {
                return !solved;
            }
            t.params = start;
            t.drift_free_params(crate::conflict::NUDGE * size, crate::conflict::NUDGE_SEED);
            !solves(&mut t).0
        };
        // (Where the sketch stands: a hint, for a component that fails.)
        let here = system::diagnose(&self.equations(), &self.params, &self.fixed, &NoGauge);
        let mut groups = crate::conflict::conflicting_groups(&here);
        // A limit joins what it is between: it can be what does not go.
        let eqs = self.equations().with_limits();
        let mut components = system::components(&eqs, &self.params);
        // So can what gives a dimension its value, and without it there would
        // be none to disagree with.
        for slots in groups.iter_mut().chain(&mut components) {
            self.add_givers(slots, &eqs);
        }
        crate::conflict::find_conflicts(&components, &groups, &fails)
    }

    /// What is wrong with the sketch, and what would mend it (see
    /// [`crate::advice`]): each conflict, with taking out each of its members
    /// and, for a dimension of it, the value that mends it (the newest first);
    /// each redundant constraint outside a conflict, with taking it out; and,
    /// if the sketch can still move, the dimensions that would define it.
    /// Empty for a sketch that is fully defined and solves. It costs a
    /// diagnosis, [`Sketch::conflicts`], and for each dimension of a conflict
    /// a solve and another [`Sketch::conflicts`]; the sketch is not touched.
    pub fn advise(&self) -> Vec<crate::advice::Advice> {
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
            let dimensions = self.auto_dimensions(None);
            out.push(Advice {
                problem: Problem::UnderDefined {
                    dof: d.dof,
                    entities,
                },
                fixes: (dimensions.into_iter())
                    .map(|constraint| Fix::Add { constraint })
                    .collect(),
            });
        }
        out
    }

    /// The value of dimension `c`, of a conflict, that the rest of the sketch
    /// make it: what it measures once the sketch is solved without it (the
    /// whole sketch: without it, what it was on may be apart from the rest of
    /// its conflict); none for a constraint that is no dimension, has an
    /// expression, or is still in a conflict given that value.
    ///
    /// That last is asked where the sketch solved without it, where the rest
    /// holds and it does too at that value: whether it still conflicts there,
    /// not how a solve from where the host has the sketch would get there (a
    /// solve walks a changed dimension to its value, and one that another
    /// dimension already holds at that value is a contradiction at every step
    /// of the walk).
    ///
    /// A dimension of more than one equation (the distance between two
    /// lines, an [`Constraint::Offset`]) holds more than its value: without
    /// it, what it measures may be anything. Where measuring finds no value
    /// that mends, its value is let go instead, the rest of it kept (the
    /// dimension given a variable of its own, which the solve finds), and
    /// the value the variable comes to is asked the same.
    fn value_that_mends(&self, c: usize) -> Option<crate::advice::Fix> {
        let now = self.constraint_value(c)?;
        if self.constraint_expression(c).is_some() {
            return None;
        }
        let mut without = self.clone();
        without.set_constraint_enabled(c, false);
        let solved = without.solve();
        let measured = solved.converged.then(|| without.measure(c)).flatten();
        let mends = |at: &Sketch, value: f64| {
            let mut mended = at.clone();
            mended.set_constraint_enabled(c, true);
            if !mended.set_constraint_value(c, value) {
                return false;
            }
            let conflicts = mended.conflicts();
            !conflicts.iter().any(|k| k.constraints.contains(&c))
        };
        let found = match measured {
            Some(value) if mends(&without, value) => Some(value),
            _ if self.constraints[c].equation_count(&self.entities) > 1 => self
                .value_let_go(c)
                .filter(|(at, value)| mends(at, *value))
                .map(|(_, value)| value),
            _ => None,
        };
        found.map(|value| crate::advice::Fix::SetValue {
            constraint: c,
            value,
            now,
        })
    }

    /// The sketch solved with the value of dimension `c` let go (a variable
    /// of its own gives it, which the solve finds), as it was but for where
    /// its geometry is; and the value it came to.
    fn value_let_go(&self, c: usize) -> Option<(Sketch, f64)> {
        let now = self.constraint_value(c)?;
        let mut free = self.clone();
        let v = free.add_variable(now);
        if !free.set_constraint_expression(c, Some(Expr::Variable(v))) {
            return None;
        }
        if !free.solve().converged {
            return None;
        }
        let value = free.params[free.entities[v].param_start];
        // The variable is the last entity and its parameter the last: the
        // rest is laid out as in `self`.
        let mut at = self.clone();
        at.set_params(free.params[..self.params.len()].to_vec());
        Some((at, value))
    }

    /// Adds to the constraints `slots` those that give the variables their
    /// values are worked out from theirs, and so on; ascending.
    fn add_givers(&self, slots: &mut Vec<usize>, eqs: &SketchEquations) {
        let mut next = 0;
        while next < slots.len() {
            let variables = self.constraint_expression(slots[next]).map(Expr::variables);
            for v in variables.into_iter().flatten() {
                if let Some(&(_, giver)) = eqs.given.get(&v) {
                    if !slots.contains(&giver) {
                        slots.push(giver);
                    }
                }
            }
            next += 1;
        }
        slots.sort_unstable();
    }

    /// The size of the drawing: the mean of its active length dimensions
    /// (distances, lengths, radii, diameters), else the extent of its
    /// parameters, else one.
    fn drawing_size(&self) -> f64 {
        let eqs = self.equations();
        let sizes: Vec<f64> = (0..self.constraints.len())
            .filter(|&c| self.constraint_state(c) == ConstraintState::Active)
            .filter(|&c| self.constraints[c].has_length())
            .filter_map(|c| eqs.value(c, &self.params))
            .map(f64::abs)
            .filter(|v| v.is_finite() && *v > 0.0)
            .collect();
        if !sizes.is_empty() {
            return sizes.iter().sum::<f64>() / sizes.len() as f64;
        }
        crate::numerics::extent(&self.params)
    }

    /// Per entity, whether it has collapsed — a line of no length, a
    /// circle or arc of no radius, an ellipse with either radius gone, a
    /// spline with its control points all in one place — next to a drawing
    /// of size `size`; `false` for a removed entity.
    fn collapsed(&self, size: f64) -> Vec<bool> {
        let tiny = 1.0e-6 * size;
        (0..self.entities.len())
            .map(|e| {
                if self.is_entity_removed(e) {
                    return false;
                }
                let p = self.entity_params(e);
                match self.entities[e].kind {
                    EntityKind::Line => (p[2] - p[0]).hypotenuse(p[3] - p[1]) < tiny,
                    EntityKind::Circle | EntityKind::Arc => p[2].abs() < tiny,
                    EntityKind::Ellipse | EntityKind::EllipseArc | EntityKind::HyperbolaArc => {
                        (p[2] - p[0]).hypotenuse(p[3] - p[1]).min(p[4].abs()) < tiny
                    }
                    EntityKind::ParabolaArc => (p[2] - p[0]).hypotenuse(p[3] - p[1]) < tiny,
                    EntityKind::Spline => {
                        let first = DVec2::new(p[0], p[1]);
                        control_points(p).all(|c| (c - first).length() < tiny)
                    }
                    EntityKind::Point
                    | EntityKind::Contact
                    | EntityKind::Variable
                    | EntityKind::Offset
                    | EntityKind::HostCurve => false,
                }
            })
            .collect()
    }

    /// Fails a solve that only met its constraints by collapsing geometry that
    /// was not collapsed at `before` (see [`Sketch::collapsed`], of a drawing
    /// of size `size`): a line of no length meets an angle, a circle of no
    /// radius a tangency, and neither is what the geometry stands for. The
    /// components that did are put back where they started (unless the
    /// options keep the last iterate), and the solve has stalled, as in 3D.
    /// Geometry that was collapsed before, as the host drew it, does not
    /// count, nor does a piece of an offset, which can come to nothing as its
    /// curve bends (that is told by [`crate::SolveStatus::BranchFlip`]).
    /// What did, or `None`.
    fn reject_collapsed(
        &mut self,
        before: &[f64],
        size: f64,
        result: &mut SolveResult,
        options: &SolveOptions,
    ) -> Option<Collapsed> {
        let now = self.collapsed(size);
        if !now.contains(&true) {
            return None;
        }
        let after = std::mem::replace(&mut self.params, before.to_vec());
        let was = self.collapsed(size);
        self.params = after;
        let offset = |e: EntityId| {
            let mut slots = 0..self.constraints.len();
            slots.any(|c| {
                self.constraint_state(c) == ConstraintState::Active
                    && matches!(self.constraints[c], Constraint::Offset { is, .. } if is == e)
            })
        };
        let broke: Vec<EntityId> = (0..now.len())
            .filter(|&e| now[e] && !was[e] && !offset(e))
            .collect();
        if broke.is_empty() {
            return None;
        }
        result.converged = false;
        result.status = result.status.max(crate::SolveStatus::Stalled);
        // (Taken as they were at the start: what has collapsed can have lost
        // the terms that tied it to the rest.)
        let eqs = self.equations();
        let mut collapsed = Collapsed::default();
        collapsed.entities.clone_from(&broke);
        for (ordinal, group) in system::components(&eqs, before).into_iter().enumerate() {
            let touched = system::touched_params(&eqs, &group, before);
            let hit = |e: &EntityId| {
                let mut params = self.entities[*e].params();
                params.any(|p| touched.binary_search(&p).is_ok())
            };
            if broke.iter().any(hit) {
                collapsed.components.push(ordinal);
                collapsed.params.extend(touched);
            }
        }
        if options.on_failure == crate::FailurePolicy::Restore {
            for &p in &collapsed.params {
                self.params[p] = before[p];
            }
        }
        result.residual = system::residual_rms(&self.equations(), &self.params);
        Some(collapsed)
    }

    /// What a solve that failed, `result`, collapsed where it stopped, in
    /// the components it then put back where they started (as
    /// [`crate::FailurePolicy::Restore`] has it): what
    /// [`Sketch::reject_collapsed`] finds where a failed solve keeps what it
    /// came to. The sketch and `result` are left as they are; what the solve
    /// noted of where it stopped is dropped. `None` when it converged, kept
    /// what it came to, or collapsed nothing.
    ///
    /// So whether what collapsed is solved again ([`Sketch::again_damped`])
    /// is not up to what a failure leaves; before, one that put it back
    /// never was.
    fn collapsed_where_failed(
        &mut self,
        before: &[f64],
        size: f64,
        result: &SolveResult,
        options: &SolveOptions,
    ) -> Option<Collapsed> {
        let left = std::mem::take(&mut self.left);
        if result.converged
            || options.on_failure != crate::FailurePolicy::Restore
            || left.is_empty()
        {
            return None;
        }
        let restored = self.params.clone();
        // What was put back where this solve started, as it was before.
        for (&p, &was) in &left {
            if self.params[p] == before[p] {
                self.params[p] = was;
            }
        }
        let mut check = result.clone();
        let collapsed = self.reject_collapsed(before, size, &mut check, options);
        self.params = restored;
        collapsed
    }

    /// After a solve that collapsed geometry ([`Sketch::reject_collapsed`]):
    /// the components that did, again from where they started, whole and by
    /// Levenberg–Marquardt steps; and if that collapses geometry too, once
    /// more with what collapsed held at the size it started with.
    ///
    /// An equation that others imply (a redundant one) is met where they are
    /// met, and away from there only nearly: what is left of it is of second
    /// order. A Gauss–Newton step meets that too, and can do so along the one
    /// direction the other equations hardly hold, which scales the drawing:
    /// one full step took a centre-point rectangle (its corners symmetric
    /// about the centre, so its sides parallel twice over) to a point, from
    /// starts a hundredth of its size off (C-66). Damped steps do not go far
    /// along so weak a direction. Nor does a step of the whole: block by
    /// block, a redundancy the layout of the blocks does not see can leave a
    /// later block only a root that collapses (a half disc's radius at
    /// nothing, C-67).
    ///
    /// A start can also be off by more than a piece of the drawing is long,
    /// and then say little of where that piece goes: a free side of a small
    /// rectangle comes to nothing from such a start as readily as to any
    /// length. Held at the length it started with (a radius likewise), it is
    /// solved for as drawn where its length is free; where the rest decides
    /// that length the hold does not converge, and nothing comes of it. What
    /// is met with the holds is met without them.
    ///
    /// What the solve comes to is kept where it converges and collapses
    /// nothing, and the solve has then converged if the rest is met: the
    /// first solve had but for the collapse, or the whole now meets its
    /// constraints as a solve of no iterations judges them (the first did
    /// not converge only where it collapsed: about 90 SketchGraphs sketches
    /// drawn off by a tenth of their size came back so, and were said to
    /// have stalled). It is turned over or not as the whole now is against
    /// where it started (a collapse turns over what it collapses); else the
    /// first solve's failure stands. Not for a sketch with soft constraints,
    /// whose levels are solved in turn.
    fn again_damped(
        &mut self,
        collapsed: &Collapsed,
        again: Again<'_>,
        result: &mut SolveResult,
        options: &SolveOptions,
    ) {
        let Again {
            before,
            size,
            met,
            first,
        } = again;
        if !self.soft_levels().is_empty() || collapsed.components.is_empty() {
            return;
        }
        let damped = CoreOptions {
            damped_whole: true,
            ..CoreOptions::from(options)
        };
        // The components `which` from where they started, with the entities
        // `held` held at their sizes there: what it comes to, and the
        // sketch there, if it converges and collapses nothing; else what
        // collapsed.
        let attempt = |which: &Collapsed, held: &[EntityId]| {
            let mut t = self.clone();
            for &p in &which.params {
                t.params[p] = before[p];
            }
            for &e in held {
                let p = t.entity_params(e);
                let hold = match t.entities[e].kind {
                    EntityKind::Line => Constraint::LineLength {
                        line: e,
                        length: (p[2] - p[0]).hypotenuse(p[3] - p[1]),
                    },
                    EntityKind::Circle | EntityKind::Arc => Constraint::Radius {
                        circle: e,
                        radius: p[2].abs(),
                    },
                    _ => continue,
                };
                let _ = t.try_add_constraint(hold);
            }
            let pending = t.pending.clone();
            let solved = t.solve_selected_inner(Some(&which.components), &damped, &pending);
            if !solved.converged {
                return (solved, Err(None));
            }
            // Checked without the holds (they are met, so is all the rest).
            let mut found = self.clone();
            found.params = t.params;
            // The tolerance was met with the holds counted among the
            // equations, which they are not: from there a solve without them
            // (a step or two) meets the rest to it on their own.
            let solved = if held.is_empty() {
                solved
            } else {
                let rest = found.solve_selected_inner(Some(&which.components), &damped, &pending);
                if !rest.converged {
                    return (rest, Err(None));
                }
                SolveResult {
                    iterations: solved.iterations + rest.iterations,
                    ..rest
                }
            };
            let mut check = solved.clone();
            match found.reject_collapsed(before, size, &mut check, options) {
                Some(again) => (solved, Err(Some(again))),
                None => (solved, Ok(found.params)),
            }
        };
        let (mut again, mut found) = attempt(collapsed, &[]);
        result.iterations += again.iterations;
        if let Err(also) = &found {
            // What collapsed the first time, and this time.
            let mut which = Collapsed {
                components: collapsed.components.clone(),
                params: collapsed.params.clone(),
                entities: collapsed.entities.clone(),
            };
            if let Some(also) = also {
                which.components.extend(&also.components);
                which.params.extend(&also.params);
                which.entities.extend(&also.entities);
                for list in [
                    &mut which.components,
                    &mut which.params,
                    &mut which.entities,
                ] {
                    list.sort_unstable();
                    list.dedup();
                }
            }
            (again, found) = attempt(&which, &which.entities);
            result.iterations += again.iterations;
        }
        let Ok(params) = found else {
            return;
        };
        self.params = params;
        // How the rest of the sketch ended: as the first solve said, where it
        // converged; where it did not, as a solve of no iterations finds the
        // whole now (the first can have failed only in what collapsed).
        let rest = if first.converged {
            Some(first.status)
        } else {
            let judge = CoreOptions {
                max_iterations: 0,
                ..CoreOptions::from(options)
            };
            let judged = self.clone().solve_selected_inner(None, &judge, met);
            judged.converged.then_some(judged.status)
        };
        if let Some(rest) = rest {
            let unturned = |status| match status {
                crate::SolveStatus::BranchFlip => crate::SolveStatus::Converged,
                status => status,
            };
            let mut status = unturned(rest).max(unturned(again.status));
            let mut start = self.clone();
            start.params = before.to_vec();
            let signature = start.branch_signature(met);
            crate::branch::flag_turn_over(&self.equations(), &self.params, &signature, &mut status);
            result.converged = true;
            result.status = status;
        }
        result.residual = system::residual_rms(&self.equations(), &self.params);
    }

    /// Whether some entity has collapsed (see [`Sketch::collapsed`]).
    fn has_degenerate_geometry(&self, size: f64) -> bool {
        self.collapsed(size).contains(&true)
    }

    /// A witness configuration of the sketch (see [`Sketch::status`]): the
    /// same geometric relations holding at a generic place, and what
    /// dimensions have expressions say of each other, with every other
    /// dimension (and every `Fixed` target) set to what it measures there.
    /// `None` when the relations cannot be solved for there, or only by
    /// degenerate geometry (a line of no length, a circle of no radius).
    fn witness(&self) -> Option<Sketch> {
        let mut w = self.clone();
        let limits: Vec<usize> = self.equations().limits().collect();
        let dimensions: Vec<usize> = (0..w.constraints.len())
            .filter(|&c| w.constraint_state(c) == ConstraintState::Active && !limits.contains(&c))
            .filter(|&c| self.constraint_expression(c).is_none())
            .filter(|&c| {
                w.constraints[c].value().is_some()
                    || matches!(w.constraints[c], Constraint::Fixed { .. })
            })
            .collect();
        let scale = self.drawing_size();
        for &c in dimensions.iter().chain(&limits) {
            w.set_constraint_enabled(c, false);
        }
        w.drift_free_params(0.1 * scale, 0x5717_E55E);
        if !w.solve().converged {
            return None;
        }
        if w.has_degenerate_geometry(scale) {
            return None;
        }
        for &c in &dimensions {
            w.set_constraint_enabled(c, true);
            if let Constraint::Fixed { point, .. } = w.constraints[c] {
                let at = w.point_coords(point);
                w.constraints[c] = Constraint::Fixed {
                    point,
                    x: at.x,
                    y: at.y,
                };
            } else {
                let measured = w.measure(c)?;
                w.constraints[c].set_value(measured);
            }
        }
        Some(w)
    }

    /// How each entity can still move, in geometric terms (see
    /// [`crate::freedom`]): per entity id the motions left to it while the
    /// rest may move along — slide along a direction, turn about a point, a
    /// length, radius or sweep that can change — and those left with every
    /// other entity held; `None` for a removed entity. Its `motions` are
    /// empty exactly when [`Sketch::status`] does not call the entity
    /// under-defined. A contact moves by sliding along its curve, a
    /// translation along the tangent where it stands; what moves the curve
    /// under it is listed with the curve. Like the status, read it after a
    /// solve.
    pub fn freedoms(&self) -> Vec<Option<crate::freedom::EntityFreedom<crate::freedom::Motion2>>> {
        let spaces = crate::status::motion_spaces(
            &self.equations(),
            &self.params,
            &self.fixed,
            &NoGauge,
            self.entities.len(),
            &|e| self.entity_param_range(e),
            true,
        );
        self.freedoms_from(&spaces)
    }

    /// [`Sketch::freedoms`] of the motion spaces `spaces` of its entities.
    pub(crate) fn freedoms_from(
        &self,
        spaces: &[crate::status::MotionSpace],
    ) -> Vec<Option<crate::freedom::EntityFreedom<crate::freedom::Motion2>>> {
        let frame = |e: usize| {
            (!self.is_entity_removed(e))
                .then(|| crate::freedom::frame_2d(self.entities[e].kind, self.entity_params(e)))
        };
        let mut freedoms = crate::freedom::freedoms_of(spaces, &frame, crate::freedom::to_2d);
        for (e, freedom) in freedoms.iter_mut().enumerate() {
            let Some(freedom) = freedom else { continue };
            if self.entities[e].kind != EntityKind::Contact {
                continue;
            }
            let at = curve::jet_at(PointRef::OnCurve(e), &self.params, &self.entities);
            let slide = crate::freedom::Motion2::Translate {
                direction: at.d1.normalize_or_zero(),
            };
            for motions in [&mut freedom.motions, &mut freedom.own] {
                if !motions.is_empty() {
                    *motions = vec![slide.clone()];
                }
            }
        }
        freedoms
    }

    /// Connected components of the constraint graph: groups of constraint
    /// indices that share parameters (see [`crate::graph`]). The solver
    /// runs per component; localized re-solve = solving only the components
    /// an edit landed in. Suppressed and removed constraints belong to no
    /// component.
    pub fn components(&self) -> Vec<Vec<usize>> {
        system::components(&self.equations(), &self.params)
    }

    /// Localized solve: run Newton only on the selected components
    /// (ordinals into [`Sketch::components`]; one past the last selects
    /// nothing); `None` selects all.
    /// Unselected components are not iterated and their parameters stay
    /// untouched (solver roadmap M3.2).
    pub fn solve_selected(&mut self, only: Option<&[usize]>) -> SolveResult {
        self.solve_selected_with(only, &SolveOptions::default())
    }

    /// [`Sketch::solve_selected`] with explicit [`SolveOptions`].
    ///
    /// Reports [`SolveStatus::BranchFlip`](crate::SolveStatus::BranchFlip)
    /// when the solution is on another branch than the geometry was —
    /// a dimension changed by so much that the sketch came out mirrored —
    /// and keeps that solution; it is a drag that puts such a thing back
    /// (see [`crate::drag`]).
    ///
    /// A localized solve does not walk a dimension jump the way
    /// [`Sketch::solve_with`] does: it solves what is selected, once, and
    /// again from elsewhere as many times as [`SolveOptions::restarts`] says
    /// if that does not converge.
    pub fn solve_selected_with(
        &mut self,
        only: Option<&[usize]>,
        options: &SolveOptions,
    ) -> SolveResult {
        let first = self.solve_selected_once(only, options);
        let reach = |sk: &Self| sk.unmet_reach(only, options.tolerance);
        let again = |sk: &mut Self| sk.solve_selected_once(only, options);
        crate::restart::restarted(self, first, options.restarts, reach, again)
    }

    /// [`Sketch::solve_selected_with`] but for its restarts.
    fn solve_selected_once(
        &mut self,
        only: Option<&[usize]>,
        options: &SolveOptions,
    ) -> SolveResult {
        let met = self.pending.clone();
        let (before, size) = (self.params.clone(), self.drawing_size());
        let mut result = self.solve_selected_inner(only, &CoreOptions::from(options), &met);
        let first = result.clone();
        let collapsed = self.reject_collapsed(&before, size, &mut result, options);
        let failed = self.collapsed_where_failed(&before, size, &first, options);
        if let Some(collapsed) = Collapsed::either(collapsed, failed) {
            let again = Again {
                before: &before,
                size,
                met: &met,
                first: &first,
            };
            self.again_damped(&collapsed, again, &mut result, options);
        }
        if crate::jump::arrived(&result) {
            // Whatever a host changed has been met: nothing to walk.
            self.pending.clear();
        }
        result
    }

    /// [`Sketch::solve_selected_with`] without the bookkeeping a jump
    /// needs: the solve itself.
    fn solve_selected_inner(
        &mut self,
        only: Option<&[usize]>,
        options: &CoreOptions,
        met: &[(usize, f64)],
    ) -> SolveResult {
        let signature = self.branch_signature(met);
        let plans = self.current_plans();
        let eqs = SketchEquations::with_states(
            &self.entities,
            &self.constraints,
            &self.states,
            &self.ranges,
            &self.expressions,
        );
        let left = crate::numerics::Left::default();
        let options = CoreOptions {
            left: Some(left.clone()),
            ..options.clone()
        };
        let mut result = solve_within(&eqs, &mut self.params, &self.fixed, &plans, only, &options);
        crate::branch::flag_turn_over(&eqs, &self.params, &signature, &mut result.status);
        self.left = left.take();
        result
    }

    // ── Dragging ──────────────────────────────────────────────────────────────

    /// How reluctant `id` is to move when something else is dragged: a
    /// drag moves the geometry so that `Σ (weight · distance)²` over the
    /// entities is as small as it can be while the cursor is followed and
    /// the constraints hold, so an entity of twice the weight moves a
    /// quarter as far for the same gain, and a very heavy one hardly
    /// moves at all. The default is one.
    ///
    /// This is what a host marks an external reference with (a heavy
    /// weight: everything else gives first) or geometry just drawn (a
    /// light one: it absorbs the motion). It is not a constraint and not a
    /// hold: a weight cannot keep a constraint from being satisfied, and
    /// the only way to stop a parameter moving at all is
    /// [`Sketch::fix_param`]. Only drags consult it; `solve()` does not,
    /// so the solutions of a sketch are unchanged by it.
    ///
    /// Rejects a weight that is not a positive, finite number and changes
    /// nothing (`false`); `true` when it was set.
    pub fn set_entity_weight(&mut self, id: EntityId, weight: f64) -> bool {
        if !weight.is_finite() || weight <= 0.0 || id >= self.entities.len() {
            return false;
        }
        if self.weights.len() < self.entities.len() {
            self.weights.resize(self.entities.len(), 1.0);
        }
        self.weights[id] = weight;
        true
    }

    /// The weight of `id` (see [`Sketch::set_entity_weight`]); one unless
    /// it was set.
    pub fn entity_weight(&self, id: EntityId) -> f64 {
        self.weights.get(id).copied().unwrap_or(1.0)
    }

    /// How hard constraint `index` has to be satisfied: level 0, the
    /// default, is a constraint that does, and a higher level is one that
    /// gives way to every lower level — a soft constraint.
    ///
    /// [`Sketch::solve`] takes the levels in turn: level 0 on its own
    /// first, then each level added to the ones below it, each solve
    /// starting from the solution of the last. The first level that cannot
    /// be met is left out, along with every level above it, and the
    /// geometry stays where the level below left it;
    /// [`SolveResult::satisfied_level`] is the highest level that was met.
    /// So a sketch can carry a wish — "these two lines are equal if that
    /// can be arranged" — without its solve failing when it cannot.
    ///
    /// Levels need not be consecutive; only their order matters. A
    /// suppressed or removed constraint keeps its level and takes no part
    /// either way.
    ///
    /// A dimension of a level above zero is a weak one to a drag (the
    /// unlocked dimension of a sketcher): while a drag runs it is not held,
    /// the geometry follows the cursor as far as the rest lets it, and when
    /// the drag ends it takes the value it measures (see
    /// [`Sketch::end_drag`]). Every other constraint is kept while a drag
    /// runs: one of level zero, a soft relation that has no value (a soft
    /// horizontal stays horizontal), a dimension whose value an expression
    /// gives, a limit.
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
    /// the weak dimensions let go (one for each constraint).
    pub(crate) fn drag_states(&self) -> Vec<ConstraintState> {
        let mut states = self.states.clone();
        states.resize(self.constraints.len(), ConstraintState::Active);
        for c in self.weak_dimensions() {
            states[c] = ConstraintState::Suppressed;
        }
        states
    }

    /// The states of the constraints as a drag holds them, and the plans for
    /// those: as they are, but the weak dimensions let go.
    fn drag_view(&mut self) -> (Vec<ConstraintState>, Arc<system::Plans>) {
        let weak = self.weak_dimensions();
        let mut states = self.states.clone();
        if weak.is_empty() {
            return (states, self.current_plans());
        }
        states.resize(self.constraints.len(), ConstraintState::Active);
        for c in weak {
            states[c] = ConstraintState::Suppressed;
        }
        self.mark_held();
        let key = self.plan_key();
        let eqs = SketchEquations::with_states(
            &self.entities,
            &self.constraints,
            &states,
            &self.ranges,
            &self.expressions,
        );
        let plans = self
            .weak_plans
            .get(key, || system::Plans::new(&eqs, &self.params));
        (states, plans)
    }

    /// The priority level of constraint `index` (see
    /// [`Sketch::set_constraint_priority`]); 0 unless it was set.
    pub fn constraint_priority(&self, index: usize) -> u16 {
        self.priorities.get(index).copied().unwrap_or(0)
    }

    /// Make dimension `index` a limit: what it measures is to stay between
    /// `min` and `max`, the ends included, instead of being its value. An
    /// infinite end is none: `(0.0, f64::INFINITY)` keeps a radius from going
    /// negative, or a point on the left of its line. `None` makes it an
    /// equation again, at the value it has.
    ///
    /// A limit that is kept says nothing: it takes no freedom away, the
    /// diagnosis does not count it, and the geometry is what it would be
    /// without it. When a solve comes out with one passed, it goes on from
    /// there until none is; when the rest cannot hold with the limits kept,
    /// the solve fails as it does when two dimensions disagree, the geometry
    /// is put back, and [`Sketch::conflicts`] names the limit with what it is
    /// up against. For a limit that may give way, set its priority
    /// ([`Sketch::set_constraint_priority`]). The range of an angle holds at
    /// any turn of it.
    ///
    /// A contact is kept between the ends of its curve by a constraint of its
    /// own, [`Constraint::BetweenEnds`].
    ///
    /// ```
    /// use gcs::constraint::Constraint;
    /// use gcs::Sketch;
    ///
    /// // A link of two to three between a held point and one that is moved.
    /// let mut sk = Sketch::new();
    /// let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(2.5, 0.0));
    /// sk.add_constraint(Constraint::fix_point(a, 0.0, 0.0));
    /// let at = sk.add_constraint(Constraint::fix_point(b, 2.5, 0.0));
    /// let link = sk.add_constraint(Constraint::point_distance(a, b, 2.5));
    /// assert!(sk.set_constraint_limits(link, Some((2.0, 3.0))));
    /// sk.replace_constraint(at, Constraint::fix_point(b, 2.8, 0.0));
    /// assert!(sk.solve().converged);
    /// sk.replace_constraint(at, Constraint::fix_point(b, 4.0, 0.0));
    /// assert!(!sk.solve().converged);
    /// assert_eq!(sk.conflicts()[0].constraints, [link, at, 0]);
    /// ```
    ///
    /// `false`, changing nothing, for a constraint without a value
    /// ([`Constraint::value`]) or of more than one equation (the turn of a
    /// copy: make that a variable, and limit that), or with an expression for it
    /// ([`Sketch::set_constraint_expression`]), and for a range with nothing
    /// in it or an end that is not a number.
    pub fn set_constraint_limits(&mut self, index: usize, limits: Option<(f64, f64)>) -> bool {
        let Some(range) = limits.map_or(Some(None), |(min, max)| Range::new(min, max).map(Some))
        else {
            return false;
        };
        let one = |c: &Constraint| c.value().is_some() && c.equation_count(&self.entities) == 1;
        if !(self.constraints.get(index)).is_some_and(one)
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

    /// The range dimension `index` is to stay in, when it is a limit (see
    /// [`Sketch::set_constraint_limits`]); infinite where it has no end.
    pub fn constraint_limits(&self, index: usize) -> Option<(f64, f64)> {
        Some(self.ranges.get(index)?.as_ref()?.ends())
    }

    /// Make the value of dimension `index` what `expression` comes to, or,
    /// with `None`, a number again, the one it has come to.
    ///
    /// Where the variables in it are given a value
    /// ([`Constraint::VariableValue`]) this is the same as typing the result
    /// in, and follows them when they change: a solve after
    /// [`Sketch::set_constraint_value`] of a variable takes every dimension
    /// with it. Where one is not, the solve finds it, together with the
    /// geometry: with the sides of a triangle given as `a`, `b` and
    /// `12 − a − b`, the triangle is free to take any shape of that
    /// circumference. A variable that nothing else says anything of stays
    /// out of the way of the geometry and takes what it measures.
    ///
    /// The value of a variable can be an expression too, which is how one
    /// follows others. They may depend on each other in a ring; then they are
    /// solved for.
    ///
    /// ```
    /// use gcs::constraint::Constraint::*;
    /// use gcs::{Constraint, Expr, Sketch};
    ///
    /// // A triangle of circumference 12, one side of it twice another.
    /// let mut sk = Sketch::new();
    /// let corners = [(0.0, 0.0), (5.0, 0.0), (3.0, 3.0)].map(|(x, y)| sk.add_point(x, y));
    /// let (a, b) = (sk.add_variable(0.0), sk.add_variable(0.0));
    /// let lengths = [Expr::var(a), Expr::var(b), 12.0 - Expr::var(a) - Expr::var(b)];
    /// for (k, length) in lengths.into_iter().enumerate() {
    ///     let side = Constraint::point_distance(corners[k], corners[(k + 1) % 3], 4.0);
    ///     let side = sk.add_constraint(side);
    ///     assert!(sk.set_constraint_expression(side, Some(length)));
    /// }
    /// let twice = sk.add_constraint(VariableValue { variable: a, value: 0.0 });
    /// assert!(sk.set_constraint_expression(twice, Some(2.0 * Expr::var(b))));
    /// assert!(sk.solve().converged);
    /// let sides = [0, 1, 2].map(|side| sk.measure(side).unwrap());
    /// assert!((sides.iter().sum::<f64>() - 12.0).abs() < 1e-9);
    /// assert!((sides[0] - 2.0 * sides[1]).abs() < 1e-9);
    /// ```
    ///
    /// The plain functions of [`crate::solver`], which take a list of
    /// constraints, know nothing of it.
    ///
    /// `false`, changing nothing, for a constraint without a value
    /// ([`Constraint::value`]) and for one with limits
    /// ([`Sketch::set_constraint_limits`]).
    pub fn set_constraint_expression(&mut self, index: usize, expression: Option<Expr>) -> bool {
        let value = (self.constraints.get(index)).and_then(|_| self.constraint_value(index));
        let Some(value) = value.filter(|_| self.constraint_limits(index).is_none()) else {
            return false;
        };
        let mut errors = Vec::new();
        let c = &self.constraints[index];
        self.constraint_defects(index, c, expression.as_ref(), &mut errors);
        if !errors.is_empty() {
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

    /// The expression that is the value of dimension `index`, if it has one
    /// (see [`Sketch::set_constraint_expression`]).
    pub fn constraint_expression(&self, index: usize) -> Option<&Expr> {
        self.expressions.get(index)?.as_ref()
    }

    /// The weight of each parameter: the weight of the entity that owns
    /// it, for the drag's scaled coordinates; of an unknown variable next to
    /// nothing (see [`crate::variables`]).
    fn param_weights(&self) -> Vec<f64> {
        let mut weights = vec![1.0_f64; self.params.len()];
        for (id, entity) in self.entities.iter().enumerate() {
            let weight = self.entity_weight(id);
            if weight != 1.0 {
                weights[entity.params()].fill(weight);
            }
        }
        let eqs = self.equations();
        let slots = (0..self.expressions.len()).filter(|&c| eqs.equation_count(c) > 0);
        for (param, cost) in eqs.variable_costs(slots, &self.params) {
            weights[param] *= cost;
        }
        weights
    }

    /// Begin dragging `handles`, the points the cursor is to carry.
    ///
    /// The returned token is what [`Sketch::drag_to`] and
    /// [`Sketch::end_drag`] take; it borrows nothing, so the sketch may be
    /// diagnosed ([`Sketch::status`], [`Sketch::freedoms`]) while the drag
    /// runs. Beginning a drag ends any drag already running on this
    /// sketch.
    ///
    /// Nothing moves and nothing is solved here: a drag session is a frame
    /// of reference for the frames that follow (which components the drag
    /// reaches, which configuration to fall back to), not an edit. Dragging
    /// a point that no constraint touches, or that is held by
    /// [`Sketch::fix_param`], is allowed: the first follows its cursor
    /// exactly, the second does not move at all.
    ///
    /// An arc's endpoint is derived from its centre, radius and angles
    /// rather than stored, and is not a handle; nor is the minor end of an
    /// ellipse, or a contact, which is derived from its curve. Such a handle
    /// drags the centre, or the first point of the contact's curve (what
    /// [`PointRef::param_indices`] gives for it). To drag one of them, drag
    /// a point that is coincident with it.
    ///
    /// # Panics
    ///
    /// If a handle is no point of the sketch ([`Sketch::has_point`]).
    pub fn begin_drag(&mut self, handles: &[PointRef]) -> Drag {
        for handle in handles {
            assert!(
                self.has_point(*handle),
                "{handle:?} is no point of the sketch"
            );
            // (A derived point is pulled by the first point its curve stores,
            // and a curve of the host's stores none.)
            let curve = curve::curve_of(*handle, &self.entities);
            assert!(
                curve.is_none_or(|c| self.entities[c].kind != EntityKind::HostCurve),
                "{handle:?} is on a curve of the host's: drag a point held to it"
            );
        }
        let pulled = self.pulled(handles);
        let id = self.drags + 1;
        self.drags = id;
        let weights = self.param_weights();
        let (states, plans) = self.drag_view();
        let eqs = SketchEquations::with_states(
            &self.entities,
            &self.constraints,
            &states,
            &self.ranges,
            &self.expressions,
        );
        self.drag = Some(drag::Session::new(
            id,
            &pulled[..],
            self.revision,
            &eqs,
            &self.params,
            &self.fixed,
            &plans,
            &|param| weights[param],
        ));
        Drag {
            id,
            handles: handles.to_vec(),
            budget: None,
        }
    }

    /// The parameters that `handles` are, x and y of each in turn.
    fn pulled(&self, handles: &[PointRef]) -> Vec<usize> {
        let each = handles.iter().map(|h| h.param_indices(&self.entities));
        each.flat_map(<[usize; 2]>::from).collect()
    }

    /// One frame of a drag: `cursors[i]` is where `drag.handles()[i]`
    /// should be.
    ///
    /// The constraints are kept satisfied and the handles are taken as
    /// near their cursors as the constraints allow, moving the rest of the
    /// sketch as little as possible; see the [`crate::drag`] module for
    /// how. Only the components the dragged points belong to are solved.
    ///
    /// A token from a drag that is over moves nothing and reports
    /// [`crate::SolveStatus::Stalled`].
    pub fn drag_to(&mut self, drag: &Drag, cursors: &[(f64, f64)]) -> DragFrame {
        self.drag_to_with(drag, cursors, &SolveOptions::default())
    }

    /// [`Sketch::drag_to`] with explicit [`SolveOptions`] for the frame's
    /// solves.
    pub fn drag_to_with(
        &mut self,
        drag: &Drag,
        cursors: &[(f64, f64)],
        options: &SolveOptions,
    ) -> DragFrame {
        debug_assert_eq!(
            cursors.len(),
            drag.handles().len(),
            "one cursor per dragged handle"
        );
        if !self
            .drag
            .as_ref()
            .is_some_and(|session| session.id == drag.id)
        {
            // (A token from before a `compact` can name what is no longer
            // there: as far from its cursor as can be.)
            let here = |p: PointRef| {
                let e = self.entities.get(p.entity());
                let kind = e.is_some_and(|e| p.expected_kinds().contains(&e.kind));
                let control = match p {
                    PointRef::Control { index, .. } => e
                        .and_then(|e| e.spline.as_deref())
                        .is_some_and(|s| index < s.count()),
                    _ => true,
                };
                kind && control && !self.is_entity_removed(p.entity())
            };
            let tracking_error = drag
                .handles()
                .iter()
                .zip(cursors)
                .map(|(&handle, &(x, y))| {
                    if !here(handle) {
                        return f64::INFINITY;
                    }
                    let at = self.point_coords(handle);
                    (at.x - x).hypotenuse(at.y - y)
                })
                .fold(0.0_f64, f64::max);
            return DragFrame {
                status: crate::numerics::SolveStatus::Stalled,
                residual: system::residual_rms(&self.equations(), &self.params),
                iterations: 0,
                tracking_error,
                reached: false,
            };
        }
        let flat: Vec<f64> = cursors.iter().flat_map(|&(x, y)| [x, y]).collect();
        let aim = Aim {
            at: &flat,
            seen: None,
        };
        let pulled = self.pulled(drag.handles());
        let weights = self.param_weights();
        let (states, plans) = self.drag_view();
        let weight_of = |param: usize| weights[param];
        let options = CoreOptions::from(options);
        let eqs = SketchEquations::with_states(
            &self.entities,
            &self.constraints,
            &states,
            &self.ranges,
            &self.expressions,
        );
        let revision = self.revision;
        let session = self.drag.as_mut().expect("the session was just checked");
        let limited = eqs.limits().next().is_some();
        let before = limited.then(|| (self.params.clone(), session.clone()));
        let frame = drag::frame(
            &eqs,
            &mut self.params,
            &self.fixed,
            &plans,
            session,
            revision,
            &pulled[..],
            &aim,
            &weight_of,
            &options,
            drag.budget,
        );
        match before {
            Some((start, session)) => self.stop_at_limits(
                frame, start, session, &states, &pulled, &aim, &weight_of, &options,
            ),
            None => frame,
        }
    }

    /// Takes a frame of a drag back to where no limit is passed (see
    /// [`crate::drag`]): `frame` is what it did with no regard for them,
    /// `start` and `session` the geometry and the drag before it. The limit
    /// passed the furthest is held at its end and the frame is done again
    /// from the start, until none is.
    #[allow(clippy::too_many_arguments)]
    fn stop_at_limits(
        &mut self,
        mut frame: DragFrame,
        start: Vec<f64>,
        session: drag::Session,
        states: &[ConstraintState],
        pulled: &[usize],
        aim: &Aim,
        weight_of: &dyn Fn(usize) -> f64,
        options: &CoreOptions,
    ) -> DragFrame {
        let mut constraints = self.constraints.clone();
        let mut ranges = self.ranges.clone();
        let mut iterations = frame.iterations;
        for _ in 0..drag::STOPS {
            let eqs = SketchEquations::with_states(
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
            let eqs = SketchEquations::with_states(
                &self.entities,
                &constraints,
                states,
                &ranges,
                &self.expressions,
            );
            let plans = system::Plans::new(&eqs, &self.params);
            frame = drag::frame_held(
                &eqs,
                &mut self.params,
                &self.fixed,
                &plans,
                pulled,
                aim,
                weight_of,
                options,
            );
            iterations += frame.iterations;
            frame.iterations = iterations;
        }
        // Held by more than it can be: it stays where it was.
        self.params = start;
        frame.tracking_error = drag::distance_to(pulled, aim, &self.params);
        frame.reached = false;
        frame
    }

    /// End the drag and solve the whole sketch once more, from where the
    /// drag left it. A weak dimension (one of a priority above zero, which
    /// the drag did not hold: see [`Sketch::set_constraint_priority`]) first
    /// takes the value it measures there, so the solve keeps what the drag
    /// made of it.
    ///
    /// A token from a drag that is over ends nothing; the solve happens
    /// either way.
    pub fn end_drag(&mut self, drag: Drag) -> SolveResult {
        self.end_drag_with(drag, &SolveOptions::default())
    }

    /// [`Sketch::end_drag`] with explicit [`SolveOptions`] for the final
    /// solve.
    pub fn end_drag_with(&mut self, drag: Drag, options: &SolveOptions) -> SolveResult {
        if self
            .drag
            .as_ref()
            .is_some_and(|session| session.id == drag.id)
        {
            self.drag = None;
            self.keep_dragged_dimensions();
        }
        self.solve_with(&once(options))
    }

    /// Each weak dimension (one a drag lets go) takes what the drag made of
    /// it.
    pub(crate) fn keep_dragged_dimensions(&mut self) {
        for c in self.weak_dimensions() {
            let (Some(was), Some(is)) = (self.constraints[c].value(), self.measure(c)) else {
                continue;
            };
            if (is - was).abs() > 1e-9 * was.abs().max(1.0) {
                self.constraints[c].set_value(is);
            }
        }
    }

    // ── Convenience point-ref helpers ─────────────────────────────────────────

    // (Each of these only names the point: what takes it checks that it is
    // one of the sketch, as `Sketch::has_point` does.)

    /// Return a [`PointRef`] for a `Point` entity.
    pub fn point(&self, id: EntityId) -> PointRef {
        PointRef::Point(id)
    }

    /// Return a [`PointRef`] for the start of a `Line` entity.
    pub fn line_start(&self, id: EntityId) -> PointRef {
        PointRef::LineStart(id)
    }

    /// Return a [`PointRef`] for the end of a `Line` entity.
    pub fn line_end(&self, id: EntityId) -> PointRef {
        PointRef::LineEnd(id)
    }

    /// Return a [`PointRef`] for the center of a circle, an ellipse or an
    /// arc of either.
    pub fn center(&self, id: EntityId) -> PointRef {
        PointRef::Center(id)
    }
}

impl crate::restart::Restartable for Sketch {
    fn state(&mut self) -> (&mut Vec<f64>, &mut Vec<(usize, f64)>) {
        (&mut self.params, &mut self.pending)
    }
}

/// `options` without restarts: for a solve that is to find a solution near
/// one place (a flip, a help point, the end of a drag), not any.
pub(crate) fn once(options: &SolveOptions) -> SolveOptions {
    SolveOptions {
        restarts: 0,
        ..options.clone()
    }
}

/// Every entity `c` with the expression `expression` refers to, with the kinds
/// it may be of ([`Constraint::references`]): also the variables of the
/// expression.
fn references_of(
    c: &Constraint,
    expression: Option<&Expr>,
) -> Vec<(EntityId, &'static [EntityKind])> {
    let mut references = c.references();
    let variables = expression.map(Expr::variables);
    references.extend(variables.into_iter().flatten().map(|v| (v, VARIABLE)));
    references
}

/// Takes the entities `gone` out of a rigid group, and what they have of its
/// shape.
fn leave_group(
    group: &mut Vec<EntityId>,
    shape: &mut Vec<f64>,
    gone: &[EntityId],
    entities: &[Entity],
) {
    let mut left = Vec::new();
    let mut at = 0;
    for id in group.iter() {
        let next = (at + entities[*id].param_count()).min(shape.len());
        if !gone.contains(id) {
            left.extend_from_slice(&shape[at..next]);
        }
        at = next;
    }
    group.retain(|id| !gone.contains(id));
    *shape = left;
}

/// Which side every constraint of a sketch that has one is on (see
/// [`Sketch::sides`]), to put it back to with [`Sketch::restore_sides`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Sides {
    /// Per constraint slot, the signs of its branch witnesses: 1 or −1 for a
    /// side, 0 for none (a configuration on the boundary between two).
    signs: Vec<Vec<i8>>,
}

/// How [`Sketch::flip`] walks a constraint to its other branch: on a copy of
/// the sketch with `instead` in its place and `extra` beside it, the value
/// of `instead` is taken to `to` (or else to `back`, a half turn the other
/// way round), and that of each of `extra` to what it is paired with (or
/// kept, where that is `None`). `instead` has no branch of its own that the
/// walk crosses, so the constraint's own branch is not held against it.
struct Transit {
    instead: Constraint,
    extra: Vec<(Constraint, Option<f64>)>,
    to: f64,
    back: Option<f64>,
}

/// What [`Sketch::again_damped`] goes by: where the solve started, the size
/// of the drawing, the dimensions it met there (see
/// [`Sketch::branch_signature`]) and what the solve said before its collapse
/// was found.
#[derive(Clone, Copy)]
struct Again<'a> {
    before: &'a [f64],
    size: f64,
    met: &'a [(usize, f64)],
    first: &'a SolveResult,
}

/// What a solve collapsed ([`Sketch::reject_collapsed`]): the components
/// that did (ordinals into [`Sketch::components`]), the parameters they
/// touch, and the entities that collapsed.
#[derive(Default)]
struct Collapsed {
    components: Vec<usize>,
    params: Vec<usize>,
    entities: Vec<EntityId>,
}

impl Collapsed {
    /// What either collapsed, if either did.
    fn either(a: Option<Self>, b: Option<Self>) -> Option<Self> {
        match (a, b) {
            (Some(mut a), Some(b)) => {
                a.components.extend(b.components);
                a.params.extend(b.params);
                a.entities.extend(b.entities);
                a.components.sort_unstable();
                a.components.dedup();
                a.params.sort_unstable();
                a.params.dedup();
                a.entities.sort_unstable();
                a.entities.dedup();
                Some(a)
            }
            (a, b) => a.or(b),
        }
    }
}

/// A what-if probe of a [`Sketch`] as it stands (see [`crate::whatif`]):
/// [`WhatIf::would_add`] tells what one more constraint would do without
/// diagnosing the sketch again. Made by [`Sketch::what_if`]; it borrows the
/// sketch, so the sketch cannot change while it is alive.
pub struct WhatIf<'a> {
    sketch: &'a Sketch,
    probe: crate::whatif::Probe<SketchEquations<'a>, NoGauge>,
}

impl WhatIf<'_> {
    /// What adding `constraint` (on entities of the sketch) would do: its
    /// [`Verdict`](crate::whatif::Verdict) — independent, redundant,
    /// partially redundant or conflicting, as [`Sketch::diagnose`] would
    /// have it with the constraint added — and how many degrees of freedom
    /// it would take away. It costs a diagnosis of the connected component it
    /// is in, or of the several it joins (the first question about one, two),
    /// and, when it disagrees with them, a solve of them with it added, on a
    /// copy, to tell whether they still meet (see [`crate::whatif`]).
    ///
    /// # Panics
    ///
    /// If `constraint` does not fit the sketch, as [`Sketch::add_constraint`]
    /// panics: ask [`Sketch::check_constraint`] first.
    pub fn would_add(&self, constraint: &Constraint) -> crate::whatif::Addition {
        let sk = self.sketch;
        if let Err(errors) = sk.check_constraint(constraint) {
            panic!("{}", crate::edit::listed(&errors));
        }
        let mut constraints = sk.constraints.clone();
        constraints.push(constraint.clone());
        let with = sk.equations_of(&constraints);
        let settle = |d: &crate::Diagnosis| sk.settled(d);
        let settle_with = |d: &crate::Diagnosis| {
            let mut t = sk.clone();
            t.add_constraint(constraint.clone());
            t.settled(d)
        };
        let slot = sk.constraints.len();
        self.probe
            .would_add(&with, &sk.fixed, slot, &settle, &settle_with)
    }
}

impl Sketch {
    /// What `constraint` (a dimension, not necessarily in the sketch)
    /// measures in the current geometry (see [`Constraint::measure`]): a
    /// driven, or reference, dimension. `None` for a constraint without a
    /// scalar value, and for one that does not fit the sketch
    /// ([`Sketch::check_constraint`]).
    pub fn measure_constraint(&self, constraint: &Constraint) -> Option<f64> {
        self.check_constraint(constraint).ok()?;
        constraint.measure(&self.params, &self.entities)
    }

    /// How the driven dimension `driven` (a single-valued dimension, not
    /// necessarily in the sketch) follows the driving ones, where the
    /// sketch stands (see [`crate::sensitivity`]): for every active
    /// dimensional constraint it depends on, its index and `∂m/∂v`, the
    /// change of the driven value per unit change of that dimension's
    /// value with the others held, ascending. `None` when the driven
    /// dimension is not determined by the constraints (it can change with
    /// no driving dimension changing) or has no single value. A dimension
    /// with an expression for its value drives nothing; the variables in it
    /// do, by the constraints that give them theirs. Read it at
    /// a solved sketch; each call factors the components it reaches. `None`
    /// also for a dimension that does not fit the sketch
    /// ([`Sketch::check_constraint`]).
    pub fn sensitivities(&self, driven: &Constraint) -> Option<Vec<(usize, f64)>> {
        self.sensitivity_probe().sensitivities(driven)
    }

    /// What [`Sketch::sensitivities`] works out of the sketch where it stands,
    /// kept for every driven dimension asked of it after: its components,
    /// and the factorisation of each one a driven dimension reaches, made the
    /// first time and used again (a host that asks of many reference
    /// dimensions at once, or of the same as a cursor hovers). It borrows the
    /// sketch, which stays as it is while it is kept.
    pub fn sensitivity_probe(&self) -> SensitivityProbe<'_> {
        let eqs = self.equations();
        let probe = crate::sensitivity::Probe::new(&eqs, &self.params);
        SensitivityProbe {
            sketch: self,
            eqs,
            probe,
        }
    }

    /// How the solution follows dimension `dimension` to the second order,
    /// where the sketch stands (solved): per parameter, `∂²p/∂v²`, how fast
    /// its derivative ([`Sketch::derivatives`]) changes per unit change of
    /// the dimension's value, the others held. Worked out as the first
    /// derivatives are, from one factorisation of the dimension's component,
    /// with the second derivative of the residuals along the way the solution
    /// goes, from their values a small step either way along it. `Some(0.0)`
    /// for a parameter that does not move with the dimension (held, or of
    /// another component); `None` for each of a component that is not fully
    /// determined. `None` altogether for what is no active dimension with a
    /// value of its own (none, an expression's, or a limit).
    pub fn second_derivatives(&self, dimension: usize) -> Option<Vec<Option<f64>>> {
        let c = self.constraints.get(dimension)?;
        let value = c.value()?;
        let driving = self.constraint_state(dimension) == ConstraintState::Active
            && self.constraint_expression(dimension).is_none()
            && self.constraint_limits(dimension).is_none();
        if !driving {
            return None;
        }
        let eqs = self.equations();
        let slope_of = |j: usize, row: usize| eqs.driven_slope(j, row, &self.params);
        // The second derivative of the residuals along (x', 1), from a step
        // either way along it.
        let curvature = |group: &[usize], way: &[f64]| {
            let size = (self.params.iter()).fold(1.0_f64, |m, v| m.max(v.abs()));
            let fastest = way.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
            let h = 1.0e-4 * size / fastest;
            let at = |sign: f64| -> Vec<f64> {
                (self.params.iter().zip(way))
                    .map(|(x, w)| x + sign * h * w)
                    .collect()
            };
            let moved = |sign: f64| {
                let mut constraints = self.constraints.clone();
                constraints[dimension].set_value(value + sign * h);
                constraints
            };
            let (ahead, behind) = (moved(1.0), moved(-1.0));
            let (to_ahead, to_behind) = (self.equations_of(&ahead), self.equations_of(&behind));
            let (x_ahead, x_behind) = (at(1.0), at(-1.0));
            let mut b = Vec::new();
            for &j in group {
                let count = eqs.equation_count(j);
                let (mut here, mut fore, mut back) =
                    (vec![0.0; count], vec![0.0; count], vec![0.0; count]);
                eqs.residuals(j, &self.params, &mut here);
                to_ahead.residuals(j, &x_ahead, &mut fore);
                to_behind.residuals(j, &x_behind, &mut back);
                for k in 0..count {
                    b.push((fore[k] + back[k] - 2.0 * here[k]) / (h * h));
                }
            }
            b
        };
        Some(crate::sensitivity::second_derivatives(
            &eqs,
            &self.params,
            &self.fixed,
            &NoGauge,
            &slope_of,
            dimension,
            &curvature,
        ))
    }

    /// How the solution follows its dimensions, where the sketch stands
    /// (solved): for every parameter, its derivative with respect to every
    /// active dimensional constraint it depends on, `(index, ∂p/∂v)`,
    /// ascending — how far it moves per unit change of that dimension's value
    /// with the others held, by the implicit function theorem. `None` for a
    /// parameter that is not determined (it can move with no dimension
    /// changing: of a part that is not fully defined, or that no constraint
    /// touches), empty for one that is held. A dimension with an expression
    /// for its value drives nothing; the variables in it do, by the
    /// constraints that give them theirs (as [`Sketch::sensitivities`] has
    /// it, of which this is every parameter at once). Each component is
    /// factored once.
    pub fn derivatives(&self) -> crate::Derivatives {
        let eqs = self.equations();
        let slope_of = |j: usize, row: usize| eqs.driven_slope(j, row, &self.params);
        let all = crate::sensitivity::parameter_derivatives(
            &eqs,
            &self.params,
            &self.fixed,
            &NoGauge,
            &slope_of,
        );
        let into = |d: Option<Vec<(usize, f64)>>| d.map(|by| self.driving(&eqs, by));
        all.into_iter().map(into).collect()
    }

    /// Each of `variants` — dimensions and the values to give them — solved
    /// on a copy of the sketch, from where it stands, with `options`: what each
    /// came to, and its parameters. The sketch is not touched; a constraint
    /// that has no value to give (no dimension, or one whose value is an
    /// expression) is left as it is. With the `rayon` feature they are solved
    /// side by side; each comes out the same either way, to the last bit.
    ///
    /// (Starting each from where the derivatives put it,
    /// [`Sketch::derivatives`], was measured and left out: it takes the
    /// iterations down five to twenty times, to none where the dimensions act
    /// linearly, and the time not at all — an iteration costs little next to
    /// the rest of a solve.)
    pub fn solve_variants(
        &self,
        variants: &[Vec<(usize, f64)>],
        options: &SolveOptions,
    ) -> Vec<(SolveResult, Vec<f64>)> {
        let one = |values: &Vec<(usize, f64)>| {
            let mut copy = self.clone();
            for &(c, v) in values {
                copy.set_constraint_value(c, v);
            }
            let result = copy.solve_with(options);
            (result, copy.params)
        };
        #[cfg(feature = "rayon")]
        {
            use rayon::prelude::*;
            variants.par_iter().map(one).collect()
        }
        #[cfg(not(feature = "rayon"))]
        {
            variants.iter().map(one).collect()
        }
    }

    /// The derivatives `by`, of the dimensions of `eqs`, as those of what
    /// drives them: what has an expression for its value is driven by what
    /// gives its variables theirs.
    fn driving(&self, eqs: &SketchEquations, mut by: Vec<(usize, f64)>) -> Vec<(usize, f64)> {
        let mut driving: BTreeMap<usize, f64> = BTreeMap::new();
        while let Some((c, d)) = by.pop() {
            let Some(e) = self.constraint_expression(c) else {
                *driving.entry(c).or_default() += d;
                continue;
            };
            // An unknown variable in it follows, it does not drive.
            let given = |v: EntityId| eqs.given.get(&v).copied();
            let worth = |v: EntityId| given(v).map_or(self.entity_params(v)[0], |(value, _)| value);
            e.gradient(&worth, d, &mut |v, d| {
                by.extend(given(v).map(|(_, giver)| (giver, d)));
            });
        }
        driving.into_iter().collect()
    }

    /// Dimensions that would define the sketch fully, as it stands: a list
    /// of constraints, each set to what it measures, that together take
    /// away every freedom left — empty when the sketch is fully defined.
    /// Nothing is added to the sketch.
    ///
    /// What unknown variables are worth comes first. Positions are measured
    /// from `datum`: by default the first point that cannot move, else the
    /// first point, which is then suggested a `Fixed` before the rest (as a
    /// given datum is when it can move). Then, entity by entity: a circle's or
    /// arc's radius, an ellipse's two, a line's length, the distance of an
    /// offset, and the x and y distances of its points from the datum (a
    /// point, a line's two ends, a centre, the major end of an ellipse, the
    /// ends of an arc or an offset, a contact). A candidate is taken when each of its
    /// equations takes a freedom no earlier one took, so the result
    /// holds where the geometry stands and adds nothing redundant. A datum
    /// already held in one coordinate is not fixed: the distances of the
    /// points that cannot move from it measure it.
    ///
    /// # Panics
    ///
    /// If `datum` is no point of the sketch ([`Sketch::has_point`]).
    pub fn auto_dimensions(&self, datum: Option<PointRef>) -> Vec<Constraint> {
        if let Some(datum) = datum {
            assert!(self.has_point(datum), "{datum:?} is no point of the sketch");
        }
        let mut space =
            crate::autodim::NullBasis::of(&self.equations(), &self.params, &self.fixed, &NoGauge);
        let mut out = Vec::new();
        if space.dimension() == 0 {
            return out;
        }
        let live: Vec<usize> = (0..self.entities.len())
            .filter(|&e| !self.is_entity_removed(e))
            .collect();
        let points_of = |e: usize| -> Vec<PointRef> {
            match self.entities[e].kind {
                EntityKind::Point => vec![PointRef::Point(e)],
                EntityKind::Line => vec![PointRef::LineStart(e), PointRef::LineEnd(e)],
                EntityKind::Circle => vec![PointRef::Center(e)],
                EntityKind::Arc => vec![
                    PointRef::Center(e),
                    PointRef::ArcStart(e),
                    PointRef::ArcEnd(e),
                ],
                EntityKind::Ellipse => vec![PointRef::Center(e), PointRef::MajorEnd(e)],
                EntityKind::EllipseArc | EntityKind::HyperbolaArc => vec![
                    PointRef::Center(e),
                    PointRef::MajorEnd(e),
                    PointRef::ArcStart(e),
                    PointRef::ArcEnd(e),
                ],
                EntityKind::ParabolaArc => vec![
                    PointRef::Vertex(e),
                    PointRef::Focus(e),
                    PointRef::ArcStart(e),
                    PointRef::ArcEnd(e),
                ],
                EntityKind::Spline => (0..self.entities[e].param_count() / 2)
                    .map(|index| PointRef::Control { spline: e, index })
                    .collect(),
                EntityKind::Contact => vec![PointRef::OnCurve(e)],
                EntityKind::Offset => vec![PointRef::ArcStart(e), PointRef::ArcEnd(e)],
                EntityKind::Variable | EntityKind::HostCurve => Vec::new(),
            }
        };
        let held = |p: PointRef, space: &crate::autodim::NullBasis| {
            p.stored(&self.entities)
                .is_some_and(|(x, y)| !space.moves(x) && !space.moves(y))
        };
        let mut offer = |c: Constraint, space: &mut crate::autodim::NullBasis| {
            let one = [c];
            let rows = crate::autodim::rows_of(
                &SketchEquations::new(&self.entities, &one),
                &self.params,
                &self.fixed,
            );
            let [c] = one;
            if space.take(&rows) {
                out.push(c);
            }
        };
        let measured = |mut c: Constraint| {
            if let Some(m) = c.measure(&self.params, &self.entities) {
                c.set_value(m);
            }
            c
        };
        for &e in &live {
            if self.entities[e].kind == EntityKind::Variable {
                let value = Constraint::VariableValue {
                    variable: e,
                    value: 0.0,
                };
                offer(measured(value), &mut space);
            }
        }
        let all: Vec<PointRef> = live.iter().flat_map(|&e| points_of(e)).collect();
        let Some(datum) = datum
            .or_else(|| all.iter().copied().find(|&p| held(p, &space)))
            .or_else(|| {
                all.iter()
                    .copied()
                    .find(|&p| p.stored(&self.entities).is_some())
            })
        else {
            return out;
        };
        if !held(datum, &space) {
            let at = self.point_coords(datum);
            offer(
                Constraint::Fixed {
                    point: datum,
                    x: at.x,
                    y: at.y,
                },
                &mut space,
            );
        }
        for &e in &live {
            if space.dimension() == 0 {
                break;
            }
            match self.entities[e].kind {
                EntityKind::Circle | EntityKind::Arc => offer(
                    measured(Constraint::Radius {
                        circle: e,
                        radius: 0.0,
                    }),
                    &mut space,
                ),
                EntityKind::Line => offer(
                    measured(Constraint::LineLength {
                        line: e,
                        length: 0.0,
                    }),
                    &mut space,
                ),
                EntityKind::ParabolaArc => offer(
                    measured(Constraint::PointDistance {
                        p1: PointRef::Vertex(e),
                        p2: PointRef::Focus(e),
                        distance: 0.0,
                    }),
                    &mut space,
                ),
                EntityKind::Ellipse | EntityKind::EllipseArc | EntityKind::HyperbolaArc => {
                    for radius in [
                        Constraint::MajorRadius {
                            ellipse: e,
                            radius: 0.0,
                        },
                        Constraint::MinorRadius {
                            ellipse: e,
                            radius: 0.0,
                        },
                    ] {
                        offer(measured(radius), &mut space);
                    }
                }
                EntityKind::Offset => {
                    if let Some(of) = self.entities[e].on {
                        let distance = Constraint::Offset {
                            of,
                            is: e,
                            distance: 0.0,
                            opposite: [false; 2],
                        };
                        offer(measured(distance), &mut space);
                    }
                }
                EntityKind::Point
                | EntityKind::Contact
                | EntityKind::Spline
                | EntityKind::Variable
                | EntityKind::HostCurve => {}
            }
            for p in points_of(e) {
                if p == datum {
                    continue;
                }
                offer(
                    measured(Constraint::DistanceX {
                        p1: p,
                        p2: datum,
                        distance: 0.0,
                    }),
                    &mut space,
                );
                offer(
                    measured(Constraint::DistanceY {
                        p1: p,
                        p2: datum,
                        distance: 0.0,
                    }),
                    &mut space,
                );
            }
        }
        out
    }

    /// A what-if probe of the sketch at its current parameters (see
    /// [`WhatIf`]). Read it at a solved configuration, as the diagnosis.
    pub fn what_if(&self) -> WhatIf<'_> {
        WhatIf {
            sketch: self,
            probe: crate::whatif::Probe::new(
                self.equations(),
                self.params.clone(),
                self.fixed.clone(),
                NoGauge,
            ),
        }
    }
}

impl Default for Sketch {
    fn default() -> Self {
        Self::new()
    }
}

impl crate::jump::Jumping for Sketch {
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

    fn jump_solve(&mut self, options: &SolveOptions, met: &[(usize, f64)]) -> SolveResult {
        self.solve_levels(options, met)
    }

    fn jump_residual(&self) -> f64 {
        system::residual_rms(&self.equations(), &self.params)
    }

    fn jump_first_order(&self, before: &[f64], jump: &[(usize, f64, f64)]) -> Vec<f64> {
        let mut at = self.clone();
        at.params.copy_from_slice(before);
        for &(slot, was, _) in jump {
            at.constraints[slot].set_value(was);
        }
        crate::jump::first_order(&at.derivatives(), jump)
    }
}

/// What [`Sketch::add_spline_handles`] adds.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SplineHandles {
    /// The spline.
    pub spline: EntityId,
    /// A contact at each point it passes through, held where it is along it,
    /// in their order.
    pub points: Vec<EntityId>,
    /// A point for each: the handle the curve's derivative there is held to.
    pub handles: Vec<EntityId>,
    /// The [`Constraint::DerivativeAt`] of each.
    pub derivatives: Vec<usize>,
}

/// Which components of a drawing whose holds have all moved alike a solve
/// moves with them first (`moved_with_holds`, 2D and 3D sketches).
#[derive(Debug, Clone, Copy)]
pub(crate) enum Moved {
    /// One whose other constraints are met to this tolerance (it was
    /// solved), or that is off them by much less than the holds moved
    /// ([`Moved::FAR`]): drawn roughly, and then moved.
    SolvedOrFar(f64),
    /// Any.
    Any,
}

impl Moved {
    /// How many times the largest residual of a component's other
    /// constraints its holds have to have moved for it to count as moved,
    /// rather than drawn roughly: a rough start of the corpus has its holds
    /// as far off as the rest.
    pub(crate) const FAR: f64 = 10.0;
}

/// What [`Sketch::sensitivities`] works out of a sketch where it stands, kept
/// for the next driven dimension (see [`Sketch::sensitivity_probe`]).
pub struct SensitivityProbe<'a> {
    sketch: &'a Sketch,
    eqs: SketchEquations<'a>,
    probe: crate::sensitivity::Probe,
}

impl SensitivityProbe<'_> {
    /// [`Sketch::sensitivities`] of `driven`, the factorisations it needs
    /// made once for every call.
    pub fn sensitivities(&self, driven: &Constraint) -> Option<Vec<(usize, f64)>> {
        let sk = self.sketch;
        if sk.check_constraint(driven).is_err() || driven.equation_count(&sk.entities) != 1 {
            return None;
        }
        // Linearized where the driven dimension holds.
        let mut at = driven.clone();
        at.set_value(sk.measure_constraint(&at)?);
        let slope = at.value_slope(0, &sk.params, &sk.entities);
        let one = [at];
        let mut rows: Vec<system::SparseRow> = vec![Vec::new()];
        SketchEquations::new(&sk.entities, &one).jacobian(0, &sk.params, &mut rows);
        let eqs = &self.eqs;
        let slope_of = |j: usize, row: usize| eqs.driven_slope(j, row, &sk.params);
        let by = self.probe.sensitivities(
            eqs, &sk.params, &sk.fixed, &NoGauge, &rows[0], slope, &slope_of,
        )?;
        Some(sk.driving(eqs, by))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A held circle of radius 2 at the origin and a point on it where
    /// `x = 2` from the centre: singular there (both rows radial).
    fn singular_point() -> Sketch {
        let mut sk = Sketch::new();
        let circle = sk.add_circle(0.0, 0.0, 2.0);
        sk.fix_entity(circle);
        let p = sk.add_point(2.0, 0.0);
        sk.add_constraint(Constraint::PointOnCircle {
            point: PointRef::Point(p),
            circle,
        });
        sk.add_constraint(Constraint::DistanceX {
            p1: PointRef::Point(p),
            p2: PointRef::Center(circle),
            distance: 2.0,
        });
        sk
    }

    #[test]
    fn a_witness_keeps_the_relations_away_from_the_configuration() {
        let sk = singular_point();
        let w = sk.witness().expect("a witness");
        // Moved off the singular point by far more than the edge of the
        // solve's tolerance (about 1e-5 for a double root) or the rank
        // tolerance.
        let at = w.point_coords(PointRef::Point(1));
        assert!((at - DVec2::new(2.0, 0.0)).length() > 1e-3, "{at}");
        // On the circle still, with the dimension at what it measures.
        assert!((at.length() - 2.0).abs() < 1e-9, "{at}");
        assert_eq!(w.constraint_value(1), w.measure(1));
        // There the two rows are independent.
        assert_eq!(w.diagnose().dof, 0);
        assert_eq!(sk.diagnose().dof, 1);
        // Every constraint holds there.
        let mut again = w.clone();
        let r = again.solve();
        assert!(r.converged && r.iterations == 0, "{r:?}");
        // The sketch itself is untouched.
        assert_eq!(sk.point_coords(PointRef::Point(1)), DVec2::new(2.0, 0.0));
    }

    #[test]
    fn the_size_of_a_drawing_is_that_of_its_lengths() {
        // Not of the angles and ratios in it, small numbers next to them.
        let mut sk = Sketch::new();
        let a = sk.add_line(0.0, 0.0, 100.0, 0.0);
        let b = sk.add_line(0.0, 0.0, 50.0, 1.0);
        let angle_rad = 0.02;
        for c in [
            Constraint::Angle {
                l1: a,
                l2: b,
                angle_rad,
            },
            Constraint::AngleAt {
                a: PointRef::LineStart(a),
                b: PointRef::LineStart(b),
                angle_rad,
            },
            Constraint::LineAngle { line: b, angle_rad },
            Constraint::LengthRatio {
                l1: b,
                l2: a,
                ratio: 0.5,
            },
            Constraint::LineLength {
                line: a,
                length: 100.0,
            },
        ] {
            sk.add_constraint(c);
        }
        assert_eq!(sk.drawing_size(), 100.0);
        // Of one that is worked out, what it comes to now.
        let v = sk.add_variable(100.0);
        let given = sk.add_constraint(Constraint::VariableValue {
            variable: v,
            value: 100.0,
        });
        let length = sk.constraints.len() - 2;
        assert!(sk.set_constraint_expression(length, Some(Expr::var(v))));
        sk.set_constraint_value(given, 300.0);
        assert_eq!(sk.drawing_size(), 300.0);
    }

    #[test]
    fn no_witness_when_the_relations_only_hold_degenerately() {
        // Parallel and perpendicular at once: only a line of no length
        // meets both.
        let mut sk = Sketch::new();
        let l1 = sk.add_line(0.0, 0.0, 3.0, 4.0);
        sk.fix_entity(l1);
        let l2 = sk.add_line(0.0, 5.0, 1.0, 8.0);
        sk.add_constraint(Constraint::Parallel(l1, l2));
        sk.add_constraint(Constraint::Perpendicular(l1, l2));
        sk.add_constraint(Constraint::Fixed {
            point: PointRef::LineStart(l2),
            x: 0.0,
            y: 5.0,
        });
        assert!(sk.witness().is_none());
    }

    /// What the sketch marks as held places, as its parameters say:
    /// [`Entity::held`] of each contact, in the order of `contacts`.
    fn held(sk: &Sketch, contacts: &[EntityId]) -> Vec<bool> {
        contacts.iter().map(|&c| sk.entities[c].held).collect()
    }

    #[test]
    fn a_contact_is_marked_held_as_long_as_its_place_is() {
        let mut sk = Sketch::new();
        let (s, fits) =
            sk.add_spline_through(3, &[(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (3.0, 1.0)], &[]);
        assert_eq!(held(&sk, &fits), [true; 4]);
        let free = sk.add_contact(s, (1.5, 0.5));
        assert!(!sk.entities[free].held);
        sk.fix_param(sk.entities[free].param(0));
        assert!(sk.entities[free].held);
        assert!(sk.unfix_entity(fits[1]));
        assert_eq!(held(&sk, &fits), [true, false, true, true]);
        assert!(sk.unfix_param(sk.entities[fits[2]].param(0)));
        assert_eq!(held(&sk, &fits), [true, false, false, true]);
        // Nothing else is marked, whatever is held of it.
        sk.fix_entity(s);
        assert!(!sk.entities[s].held);
        // Read back, a sketch marks them again when it is next solved.
        #[cfg(feature = "serde")]
        {
            let text = serde_json::to_string(&sk).unwrap();
            let mut back: Sketch = serde_json::from_str(&text).unwrap();
            assert_eq!(held(&back, &fits), [false; 4]);
            back.solve();
            assert_eq!(held(&back, &fits), [true, false, false, true]);
        }
    }

    #[test]
    fn the_plans_are_made_again_when_a_held_place_is_in_another_piece() {
        // Six fit points of a cubic: pieces from 0 to about 0.37, 0.57 and
        // 1. A held place moved within its piece keeps the layout; moved
        // into another, its equations list other control points.
        let fit = [
            (0.0, 0.0),
            (2.0, 1.5),
            (4.0, 1.0),
            (5.0, -1.0),
            (8.0, 0.5),
            (10.0, 2.0),
        ];
        let mut sk = Sketch::new();
        let (_, fits) = sk.add_spline_through(3, &fit, &[]);
        let key = sk.plan_key();
        let place = sk.entities[fits[4]].param(0);
        let mut params = sk.params_snapshot();
        params[place] = 0.75;
        sk.set_params(params.clone());
        assert_eq!(sk.plan_key(), key, "the same piece");
        params[place] = 0.5;
        sk.set_params(params);
        assert_ne!(sk.plan_key(), key, "another piece");
    }

    #[test]
    fn a_held_place_on_a_spline_is_in_the_jacobian_with_what_has_a_share_there() {
        // A cubic through forty points has forty control points; a point at
        // a held place of it moves with four of them, and its equations list
        // those (and the place), so that a spline through many held points
        // is a band. Let go, the place can be anywhere along it.
        let fit: Vec<(f64, f64)> = (0..40)
            .map(|i| (i as f64, (0.7 * i as f64).sine()))
            .collect();
        let mut sk = Sketch::new();
        let (_, fits) = sk.add_spline_through(3, &fit, &[]);
        let rows = |sk: &Sketch| {
            let c = Constraint::fix_point(PointRef::OnCurve(fits[20]), 0.0, 0.0);
            let mut out = vec![Vec::new(); 2];
            c.jacobian(&sk.params, &sk.entities, &mut out);
            out.iter().map(Vec::len).collect::<Vec<_>>()
        };
        assert_eq!(rows(&sk), [9, 9]);
        assert!(sk.unfix_entity(fits[20]));
        assert_eq!(rows(&sk), [81, 81]);
    }

    /// A unit square, its first corner held at the origin by a `Fixed`, and
    /// solved; with that hold.
    fn held_square() -> (Sketch, usize, [EntityId; 4]) {
        let mut sk = Sketch::new();
        let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        let lines = [0, 1, 2, 3].map(|k| {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            sk.add_line(a.0, a.1, b.0, b.1)
        });
        for k in 0..4 {
            let (a, b) = (lines[k], lines[(k + 1) % 4]);
            sk.add_constraint(Constraint::Coincident(
                PointRef::LineEnd(a),
                PointRef::LineStart(b),
            ));
        }
        sk.add_constraint(Constraint::Horizontal(lines[0]));
        sk.add_constraint(Constraint::Vertical(lines[1]));
        sk.add_constraint(Constraint::Horizontal(lines[2]));
        sk.add_constraint(Constraint::Vertical(lines[3]));
        let hold = sk.add_constraint(Constraint::fix_point(
            PointRef::LineStart(lines[0]),
            0.0,
            0.0,
        ));
        assert!(sk.solve().converged);
        (sk, hold, lines)
    }

    #[test]
    fn a_drawing_is_moved_with_its_holds_only_when_nothing_else_holds_it() {
        let to = |sk: &mut Sketch, hold: usize, line: EntityId, x: f64, y: f64| {
            sk.replace_constraint(hold, Constraint::fix_point(PointRef::LineStart(line), x, y));
        };
        // Its one hold moved: every point with it, by as much.
        let (mut sk, hold, lines) = held_square();
        to(&mut sk, hold, lines[0], 50.0, -20.0);
        let moved = sk
            .moved_with_holds(&sk.params, Moved::SolvedOrFar(1e-10))
            .expect("moved");
        for (k, (a, b)) in moved.iter().zip(&sk.params).enumerate() {
            assert_eq!(a - b, if k % 2 == 0 { 50.0 } else { -20.0 });
        }
        // Not where a hold has not moved, or held geometry anchors it.
        let (mut sk, hold, lines) = held_square();
        sk.add_constraint(Constraint::fix_point(
            PointRef::LineStart(lines[2]),
            1.0,
            1.0,
        ));
        to(&mut sk, hold, lines[0], 50.0, -20.0);
        assert!(sk.moved_with_holds(&sk.params, Moved::Any).is_none());
        let (mut sk, hold, lines) = held_square();
        let pin = sk.add_point(1.0, 1.0);
        sk.fix_entity(pin);
        sk.add_constraint(Constraint::Coincident(
            PointRef::Point(pin),
            PointRef::LineStart(lines[2]),
        ));
        to(&mut sk, hold, lines[0], 50.0, -20.0);
        assert!(sk.moved_with_holds(&sk.params, Moved::Any).is_none());
        // A rough one when its hold moved by much more than it is off (0.3),
        // else only when asked for any.
        let (mut sk, hold, lines) = held_square();
        let mut rough = sk.params_snapshot();
        rough[sk.entities[lines[1]].param(2)] += 0.3;
        sk.set_params(rough);
        to(&mut sk, hold, lines[0], 50.0, -20.0);
        assert!(sk
            .moved_with_holds(&sk.params, Moved::SolvedOrFar(1e-10))
            .is_some());
        to(&mut sk, hold, lines[0], 0.5, 1.0);
        assert!(sk
            .moved_with_holds(&sk.params, Moved::SolvedOrFar(1e-10))
            .is_none());
        assert!(sk.moved_with_holds(&sk.params, Moved::Any).is_some());
        // Where a place along a curve is held, the place is no anchor.
        let mut sk = Sketch::new();
        let fit = [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (3.0, 1.0)];
        let (_, fits) = sk.add_spline_through(3, &fit, &[]);
        let holds: Vec<usize> = (fits.iter().zip(fit))
            .map(|(&c, (x, y))| {
                sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), x, y))
            })
            .collect();
        for ((&hold, &c), (x, y)) in holds.iter().zip(&fits).zip(fit) {
            sk.replace_constraint(
                hold,
                Constraint::fix_point(PointRef::OnCurve(c), x + 9.0, y),
            );
        }
        let moved = sk
            .moved_with_holds(&sk.params, Moved::SolvedOrFar(1e-10))
            .expect("moved");
        for &c in &fits {
            let t = sk.entities[c].param(0);
            assert_eq!(moved[t], sk.params[t], "the place along the curve");
        }
    }
}
