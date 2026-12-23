//! Workplanes: planes of a 3D sketch, each with a 2D sketch on it.
//!
//! A workplane is a plane in space — an origin and two axes at right angles to
//! each other, held where it is unless it is let move — with a 2D [`Sketch`] on
//! it that has all a 2D sketch has. A point of that sketch at `(x, y)` is in space at the origin, `x`
//! along the first axis and `y` along the second; a 3D constraint names it as
//! [`SpacePointRef::OnWorkplane`] (see [`SpacePointRef::on`]).
//!
//! ```
//! use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
//! use gcs::{Constraint, PointRef};
//!
//! let mut s = SpaceSketch::new();
//! // The plane z = 2, its x along the world's.
//! let top = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
//! let plane = s.workplane_mut(top);
//! let circle = plane.add_circle(0.0, 0.0, 1.0);
//! plane.fix_entity(circle);
//! let on = plane.add_point(0.8, 0.5);
//! plane.add_constraint(Constraint::PointOnCircle { point: PointRef::Point(on), circle });
//!
//! // A line in space from the origin to that point on the circle.
//! let line = s.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 2.0);
//! s.add_constraint(SpaceConstraint::fix_point(SpacePointRef::LineStart(line), 0.0, 0.0, 0.0));
//! s.add_constraint(SpaceConstraint::Coincident(
//!     SpacePointRef::LineEnd(line),
//!     SpacePointRef::on(top, PointRef::Point(on)),
//! ));
//! assert!(s.solve().converged);
//! let (x, y, z) = s.point_position(SpacePointRef::LineEnd(line)).unwrap();
//! assert!((x.hypot(y) - 1.0).abs() < 1e-9 && (z - 2.0).abs() < 1e-9);
//! ```
//!
//! A 3D sketch and the sketches of its workplanes are one system. A workplane
//! no 3D constraint names a point of is solved as its sketch solves itself,
//! priorities, limits, variables and walked jumps alike; the 3D constraints and
//! the workplanes they name points of are solved together. Of the latter what
//! is not the same as in a 2D sketch: a variable with no value is not first set
//! to what the geometry has before the solve, and a 2D drag drags its plane's
//! sketch alone, the 3D constraints on its points not followed (a drag of the
//! 3D sketch, [`SpaceSketch::begin_drag`], takes points of its planes as
//! handles and follows them).
//!
//! A workplane let move ([`SpaceSketch::free_workplane`]) is where an entity of
//! the 3D sketch says, its frame ([`SpaceEntityKind::Frame`]): six unknowns,
//! its origin and the turn of its axes from where they were, solved with the
//! rest. The frame's point is the plane's origin, which 3D constraints name as
//! any other point; [`SpaceSketch::workplane_pose`] says where the plane is.
//!
//! ```
//! use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
//! use gcs::PointRef;
//!
//! // A plane let move, its origin pinned to the world's and its point (2, 0)
//! // to one held at (0, 0, 2): the plane comes to stand up.
//! let mut s = SpaceSketch::new();
//! let plane = s.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
//! let frame = s.free_workplane(plane);
//! s.add_constraint(SpaceConstraint::fix_point(SpacePointRef::Point(frame), 0.0, 0.0, 0.0));
//! let q = s.workplane_mut(plane).add_point(2.0, 0.0);
//! s.workplane_mut(plane).fix_entity(q);
//! let up = s.add_point(0.0, 0.0, 2.0);
//! s.fix_entity(up);
//! s.add_constraint(SpaceConstraint::Coincident(
//!     SpacePointRef::on(plane, PointRef::Point(q)),
//!     SpacePointRef::Point(up),
//! ));
//! assert!(s.solve().converged);
//! let pose = s.workplane_pose(plane);
//! assert!((pose.axes[0] - glam::DVec3::Z).length() < 1e-9);
//! ```
//!
//! What a report numbers ([`SpaceSketch::diagnose`], [`SpaceSketch::status`],
//! [`SpaceSketch::conflicts`], [`SpaceSketch::components`], …) it numbers in one
//! list: the constraints of the 3D sketch first, then those of each workplane in
//! turn, and the entities the same way. [`SpaceSketch::constraint_slot`] and
//! [`SpaceSketch::entity_slot`] say where a number is. The numbers hold for as
//! long as nothing is added to an earlier sketch of the list.
//!
//! Inside, a 3D constraint on a point of a workplane is put on a point entity
//! that stands for it, made for the while and gone after, and that point is held
//! where the plane has the 2D one by three equations more. Those come first, so
//! that of what is said twice, it is never they that are named.

use crate::portable::Portable;
use std::sync::OnceLock;

use glam::{DVec2, DVec3};

use crate::edit::ConstraintState;
use crate::entity::PointRef;
use crate::freedom::{EntityFreedom, Motion2, Motion3};
use crate::numerics::{SolveOptions, SolveResult, SolveStatus};
use crate::solver::SketchEquations;
use crate::space3d::constraint::SpaceConstraint;
use crate::space3d::diagnosis::SpaceGauge;
use crate::space3d::entity::{SpaceEntity, SpaceEntityKind, SpacePointRef};
use crate::space3d::solver::{Put, SpaceEquations};
use crate::space3d::SpaceSketch;
use crate::system::{self, Alias, Equations, SparseRow};
use crate::Sketch;

/// Index into the workplanes of a [`SpaceSketch`].
pub type WorkplaneId = usize;

/// A plane of a 3D sketch with a 2D sketch on it (see the [module docs](self)).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone)]
pub struct Workplane {
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
    origin: DVec3,
    #[cfg_attr(feature = "schema", schemars(with = "[[f64; 3]; 2]"))]
    axes: [DVec3; 2],
    pub(crate) sketch: Sketch,
    /// For one that moves, the entity of the 3D sketch that says where it is
    /// ([`SpaceEntityKind::Frame`]); `origin` and `axes` are then where it was
    /// when it was let move. `None` for one held where it is.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub(crate) frame: Option<usize>,
    /// What a host calls it (see [`SpaceSketch::set_workplane_name`]): no
    /// other workplane's name.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub(crate) name: Option<String>,
}

/// Where a workplane is: its origin and the directions of the x and the y of
/// its sketch (see [`SpaceSketch::workplane_pose`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WorkplanePose {
    /// Where `(0, 0)` of its sketch is.
    pub origin: DVec3,
    /// The directions of the x and the y of its sketch: unit, at right angles.
    pub axes: [DVec3; 2],
}

impl WorkplanePose {
    /// The direction across it, about which its x turns into its y.
    pub fn normal(&self) -> DVec3 {
        self.axes[0].cross(self.axes[1])
    }

    /// Where the point `at` of its sketch is in space.
    pub fn to_space(&self, at: DVec2) -> DVec3 {
        self.origin + self.axes[0] * at.x + self.axes[1] * at.y
    }

    /// A direction `d` of its sketch, in space.
    pub(crate) fn along(&self, d: DVec2) -> DVec3 {
        self.axes[0] * d.x + self.axes[1] * d.y
    }
}

/// What a direction `v`, turned by the rotation vector `w` (the turn `R`), changes
/// by as `w` does: `δ(R v) = −(R v)× J δw`, where `J` is the left Jacobian of
/// the turn; the columns, one per component of `w`.
fn turned_by(w: DVec3, turned: DVec3) -> [DVec3; 3] {
    let angle = w.length();
    let (a, b) = if angle < 1.0e-4 {
        let square = angle * angle;
        (0.5 - square / 24.0, 1.0 / 6.0 - square / 120.0)
    } else {
        let square = angle * angle;
        (
            (1.0 - angle.cosine()) / square,
            (angle - angle.sine()) / (square * angle),
        )
    };
    // J e_k = e_k + a w × e_k + b w × (w × e_k); then −(R v) × that.
    DVec3::AXES.map(|e| {
        let j = e + w.cross(e) * a + w.cross(w.cross(e)) * b;
        -turned.cross(j)
    })
}

impl Workplane {
    /// Whether its axes are what one built has: of unit length and square to
    /// each other; in words, what is not.
    #[cfg(feature = "serde")]
    pub(crate) fn malformed(&self) -> Option<String> {
        let [x, y] = self.axes;
        let unit = |v: DVec3| (v.length() - 1.0).abs() <= 1.0e-9;
        (!(unit(x) && unit(y) && x.dot(y).abs() <= 1.0e-9))
            .then(|| "its axes are not of unit length and square to each other".to_string())
    }

    /// The plane through `origin` across `normal`, its first axis as near to
    /// `x_axis` as that leaves it (any across `normal` where that is along it).
    pub(crate) fn new(origin: DVec3, normal: DVec3, x_axis: DVec3) -> Self {
        let normal = normal.try_normalize().unwrap_or(DVec3::Z);
        let x = (x_axis - normal * x_axis.dot(normal)).try_normalize();
        let x = x.unwrap_or_else(|| normal.any_orthonormal_vector());
        Self {
            origin,
            axes: [x, normal.cross(x)],
            sketch: Sketch::new(),
            frame: None,
            name: None,
        }
    }

    /// Where it is at `params`, those of the 3D sketch (first among them),
    /// of which `entities` are the entities: where its frame says, for one that
    /// moves; where it was put, for one held.
    pub(crate) fn pose(&self, params: &[f64], entities: &[SpaceEntity]) -> WorkplanePose {
        let Some(frame) = self.frame.and_then(|f| entities.get(f)) else {
            return WorkplanePose {
                origin: self.origin,
                axes: self.axes,
            };
        };
        let at = |k: usize| params[frame.param(k)];
        let turn = glam::DQuat::from_scaled_axis(DVec3::new(at(3), at(4), at(5)));
        WorkplanePose {
            origin: DVec3::new(at(0), at(1), at(2)),
            axes: self.axes.map(|a| turn * a),
        }
    }

    /// For one that moves, the entity of its frame (see
    /// [`SpaceSketch::free_workplane`]).
    pub fn frame(&self) -> Option<usize> {
        self.frame
    }

    /// Its name, if it has one (see [`SpaceSketch::set_workplane_name`]).
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }

    /// Holds it at `pose`, where it stands: no frame any more.
    pub(crate) fn hold_at(&mut self, pose: WorkplanePose) {
        (self.origin, self.axes, self.frame) = (pose.origin, pose.axes, None);
    }

    /// Where `(0, 0)` of its sketch is; of one that moves, where it was when
    /// it was let move ([`SpaceSketch::workplane_pose`] says where it is).
    pub fn origin(&self) -> DVec3 {
        self.origin
    }

    /// The directions of the x and the y of its sketch: unit, at right angles;
    /// of one that moves, as they were when it was let move.
    pub fn axes(&self) -> [DVec3; 2] {
        self.axes
    }

    /// The direction across it, about which its x turns into its y.
    pub fn normal(&self) -> DVec3 {
        self.axes[0].cross(self.axes[1])
    }

    /// Where the point `at` of its sketch is in space; of one that moves, as
    /// it was when it was let move ([`WorkplanePose::to_space`] of
    /// [`SpaceSketch::workplane_pose`] says where it is).
    pub fn to_space(&self, at: DVec2) -> DVec3 {
        self.origin + self.axes[0] * at.x + self.axes[1] * at.y
    }

    /// Whether `point` is a point of its sketch that a constraint can name.
    pub(crate) fn has(&self, point: PointRef) -> bool {
        let Some(e) = self.sketch.entities.get(point.entity()) else {
            return false;
        };
        let count = e.spline.as_deref().map_or(0, |s| s.count());
        point.expected_kinds().contains(&e.kind)
            && !matches!(point, PointRef::Control { index, .. } if index >= count)
            && !self.sketch.is_entity_removed(point.entity())
    }
}

/// Where a constraint or an entity that a report of a 3D sketch numbers is (see
/// the [module docs](self)).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Slot {
    /// Of the 3D sketch itself, at this index.
    Space(usize),
    /// Of the sketch on a workplane, at this index of it.
    Workplane {
        /// The workplane.
        workplane: WorkplaneId,
        /// The index in its sketch.
        index: usize,
    },
}

/// The sketch on one workplane, within a [`Whole`].
struct Plane<'a> {
    eqs: SketchEquations<'a>,
    /// Its first constraint in the whole, and how many constraints of the
    /// planes before it there are.
    first: usize,
    before: usize,
    /// Its first parameter in the whole, and how many it has.
    offset: usize,
    len: usize,
    /// How many constraints it has.
    count: usize,
    /// Its first entity in the numbering of reports.
    base: usize,
}

/// A point of a workplane that a 3D constraint names, and the point entity that
/// stands for it.
struct Proxy {
    workplane: WorkplaneId,
    point: PointRef,
    id: usize,
    /// Whether an active constraint names it: then it is held where the point
    /// is.
    live: bool,
}

/// Which part of a [`Whole`] a constraint is of.
#[derive(Clone, Copy)]
enum Part {
    Binding(usize),
    Space(usize),
    Plane(usize, usize),
}

/// A 3D sketch and the sketches of its workplanes as one system (see the
/// [module docs](self)).
///
/// The parameters are those of the 3D sketch, then those of each workplane in
/// turn, then three of each standing point. The constraints are the three
/// equations of each standing point, those of the 3D sketch (and any more asked
/// about), then those of each workplane in turn.
pub(crate) struct Whole<'a> {
    pub(crate) entities: Vec<SpaceEntity>,
    /// The 3D constraints as they are put (on the standing points), and as they
    /// were given.
    constraints: Vec<SpaceConstraint>,
    named: Vec<SpaceConstraint>,
    /// The sketch it is of, and its workplanes.
    sketch: &'a SpaceSketch,
    workplanes: &'a [Workplane],
    planes: Vec<Plane<'a>>,
    proxies: Vec<Proxy>,
    /// How many constraints the 3D sketch has (without those asked about).
    own: usize,
    /// Where the parameters of the standing points start.
    standing: usize,
    count: usize,
    limits: OnceLock<Vec<(usize, f64)>>,
    /// Whether the limits of the 3D constraints are in (see
    /// [`SpaceEquations::with_limits`]).
    limited: bool,
    /// What each 3D constraint slot is to a solve, worked out once.
    put: Put,
}

impl<'a> Whole<'a> {
    /// Of `sketch`, with the constraints `extra` after its own, enforced if `on`.
    pub(crate) fn of(sketch: &'a SpaceSketch, extra: &[SpaceConstraint], on: bool) -> Self {
        let eqs = sketch.workplanes.iter().map(|w| w.sketch.equations());
        Self::with(sketch, extra, on, eqs.collect(), None)
    }

    /// The whole as a drag holds it: [`Whole::of`] with the dimensions a drag
    /// lets go let go, of the 3D sketch and, by `planes` (the states of the
    /// constraints of each workplane as a drag holds them), of its workplanes.
    fn dragged(
        sketch: &'a SpaceSketch,
        extra: &[SpaceConstraint],
        planes: &'a [Vec<ConstraintState>],
    ) -> Self {
        let eqs = (sketch.workplanes.iter().zip(planes)).map(|(w, s)| w.sketch.equations_with(s));
        Self::with(
            sketch,
            extra,
            true,
            eqs.collect(),
            Some(sketch.drag_states()),
        )
    }

    /// [`Whole::of`] with the limits in, of the 3D sketch and of its
    /// workplanes alike.
    pub(crate) fn limited(sketch: &'a SpaceSketch) -> Self {
        let eqs = sketch
            .workplanes
            .iter()
            .map(|w| w.sketch.equations().with_limits());
        Self::with(sketch, &[], true, eqs.collect(), None).with_limits()
    }

    /// The same with the limits of the 3D constraints in.
    fn with_limits(mut self) -> Self {
        self.limited = true;
        self
    }

    /// [`Whole::of`] with the equations `eqs` of each workplane, and the 3D
    /// constraints in the states `states` (as they are, if none).
    fn with(
        sketch: &'a SpaceSketch,
        extra: &[SpaceConstraint],
        on: bool,
        eqs: Vec<SketchEquations<'a>>,
        states: Option<Vec<ConstraintState>>,
    ) -> Self {
        let own = sketch.constraints.len();
        let named: Vec<SpaceConstraint> = sketch.constraints.iter().chain(extra).cloned().collect();
        let mut states: Vec<ConstraintState> =
            states.unwrap_or_else(|| (0..own).map(|c| sketch.constraint_state(c)).collect());
        let added = if on {
            ConstraintState::Active
        } else {
            ConstraintState::Suppressed
        };
        states.resize(named.len(), added);

        let mut planes = Vec::with_capacity(eqs.len());
        let mut offset = sketch.params.len();
        let (mut before, mut base) = (0, sketch.entities.len());
        for (w, eqs) in sketch.workplanes.iter().zip(eqs) {
            let (len, count) = (w.sketch.params.len(), w.sketch.constraints.len());
            planes.push(Plane {
                eqs,
                first: 0,
                before,
                offset,
                len,
                count,
                base,
            });
            offset += len;
            before += count;
            base += w.sketch.entities.len();
        }
        let standing = offset;

        let mut entities = sketch.entities.clone();
        let mut proxies: Vec<Proxy> = Vec::new();
        let mut constraints = named.clone();
        for (c, constraint) in constraints.iter_mut().enumerate() {
            for p in constraint.points_mut() {
                let Some((workplane, point)) = p.workplane() else {
                    continue;
                };
                if !sketch
                    .workplanes
                    .get(workplane)
                    .is_some_and(|w| w.has(point))
                {
                    continue;
                }
                let same = |x: &Proxy| (x.workplane, x.point) == (workplane, point);
                let k = proxies.iter().position(same).unwrap_or_else(|| {
                    let at = standing + 3 * proxies.len();
                    entities.push(SpaceEntity::new(SpaceEntityKind::SpacePoint, at));
                    proxies.push(Proxy {
                        workplane,
                        point,
                        id: entities.len() - 1,
                        live: false,
                    });
                    proxies.len() - 1
                });
                proxies[k].live |= states[c] == ConstraintState::Active;
                *p = SpacePointRef::Point(proxies[k].id);
            }
        }
        let mut first = proxies.len() + named.len();
        for plane in &mut planes {
            plane.first = first;
            first += plane.count;
        }
        let put = Put::of(&constraints, &states, &sketch.ranges, &sketch.expressions);
        Self {
            entities,
            constraints,
            named,
            sketch,
            workplanes: &sketch.workplanes,
            planes,
            proxies,
            own,
            standing,
            count: first,
            limits: OnceLock::new(),
            limited: false,
            put,
        }
    }

    /// The parameters of the whole, from `plain`: those of the 3D sketch and of
    /// each workplane in turn.
    pub(crate) fn params_of(&self, plain: &[f64]) -> Vec<f64> {
        let mut params = plain[..self.standing].to_vec();
        for proxy in &self.proxies {
            let at = self.place(proxy.workplane, proxy.point, &params);
            params.extend(at.to_array());
        }
        params
    }

    /// The parameters of the whole, from those of the sketch and its
    /// workplanes.
    pub(crate) fn params(&self) -> Vec<f64> {
        self.params_of(&self.sketch.plain_params())
    }

    /// Which of them are held: a standing point that no active constraint
    /// names among them, as it is no part of the system.
    pub(crate) fn fixed(&self) -> Vec<bool> {
        let mut fixed = self.sketch.fixed.clone();
        for w in self.workplanes {
            fixed.extend_from_slice(&w.sketch.fixed);
        }
        fixed.extend(self.proxies.iter().flat_map(|p| [!p.live; 3]));
        fixed
    }

    pub(crate) fn gauge(&self) -> SpaceGauge<'_> {
        SpaceGauge {
            entities: &self.entities,
        }
    }

    fn space(&self) -> SpaceEquations<'_> {
        let ranges = &self.sketch.ranges;
        let eqs = SpaceEquations::with_put(&self.entities, &self.constraints, &self.put, ranges);
        if self.limited {
            eqs.with_limits()
        } else {
            eqs
        }
    }

    /// The parameters of plane `k` among `params`.
    fn of_plane<'p>(&self, k: usize, params: &'p [f64]) -> &'p [f64] {
        &params[self.planes[k].offset..][..self.planes[k].len]
    }

    /// Where a point of a workplane is in space, at `params`.
    fn place(&self, workplane: WorkplaneId, point: PointRef, params: &[f64]) -> DVec3 {
        let w = &self.workplanes[workplane];
        let at = self.of_plane(workplane, params);
        let (x, y) = point.point_coords(at, &w.sketch.entities);
        self.pose(workplane, params).to_space(DVec2::new(x, y))
    }

    /// Where workplane `workplane` is at `params`.
    fn pose(&self, workplane: WorkplaneId, params: &[f64]) -> WorkplanePose {
        self.workplanes[workplane].pose(params, &self.entities)
    }

    /// How a point of a workplane, `at` in its sketch, moves in space with each
    /// parameter of the whole: those of the sketch, and of the plane's frame
    /// if it moves.
    fn moves(
        &self,
        workplane: WorkplaneId,
        point: PointRef,
        params: &[f64],
    ) -> Vec<(usize, DVec3)> {
        let w = &self.workplanes[workplane];
        let pose = self.pose(workplane, params);
        let offset = self.planes[workplane].offset;
        let at = self.of_plane(workplane, params);
        let entities = &w.sketch.entities;
        // How the point in space moves with each parameter of the plane: a
        // point on a curve with it, a focus with the axes of its conic.
        let mut by: Vec<(usize, DVec3)> = match point.stored(entities) {
            Some((px, py)) => vec![(offset + px, pose.axes[0]), (offset + py, pose.axes[1])],
            None => (crate::constraint::point_moves(&point, at, entities).into_iter())
                .map(|(param, by)| (offset + param, pose.along(by)))
                .collect(),
        };
        if let Some(frame) = w.frame.map(|f| &self.entities[f]) {
            let (x, y) = point.point_coords(at, entities);
            let from = pose.along(DVec2::new(x, y));
            let turn = DVec3::new(
                params[frame.param(3)],
                params[frame.param(4)],
                params[frame.param(5)],
            );
            by.extend((0..3).map(|k| (frame.param(k), DVec3::AXES[k])));
            let turned = turned_by(turn, from);
            by.extend((0..3).map(|k| (frame.param(3 + k), turned[k])));
        }
        by
    }

    fn part(&self, index: usize) -> Part {
        let bindings = self.proxies.len();
        if index < bindings {
            return Part::Binding(index);
        }
        if index < bindings + self.named.len() {
            return Part::Space(index - bindings);
        }
        let k = (self.planes.iter())
            .position(|p| (p.first..p.first + p.count).contains(&index))
            .expect("a constraint of a workplane");
        Part::Plane(k, index - self.planes[k].first)
    }

    /// Constraint `index` of the whole in the numbering of reports; none for
    /// the equations of a standing point and a constraint asked about.
    pub(crate) fn report(&self, index: usize) -> Option<usize> {
        match self.part(index) {
            Part::Binding(_) => None,
            Part::Space(c) => (c < self.own).then_some(c),
            Part::Plane(k, j) => Some(self.own + self.planes[k].before + j),
        }
    }

    /// Constraint `reported` of the numbering of reports, in the whole.
    pub(crate) fn index_of(&self, reported: usize) -> Option<usize> {
        Some(match self.sketch.constraint_slot(reported)? {
            Slot::Space(c) => self.proxies.len() + c,
            Slot::Workplane { workplane, index } => self.planes[workplane].first + index,
        })
    }

    /// How many constraints the numbering of reports has.
    fn reported_count(&self) -> usize {
        self.own + self.planes.last().map_or(0, |p| p.before + p.count)
    }

    /// The indices `list` of the whole in the numbering of reports, ascending.
    pub(crate) fn reported(&self, list: &[usize]) -> Vec<usize> {
        let mut out: Vec<usize> = list.iter().filter_map(|&c| self.report(c)).collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// How many of the equations of the standing points are enforced.
    fn bound(&self) -> usize {
        3 * self.proxies.iter().filter(|p| p.live).count()
    }

    /// A diagnosis of the whole in the numbering of reports, its rank that of
    /// the constraints alone. (Each standing point that is held takes its three
    /// freedoms and three of the rank, whatever else there is.)
    pub(crate) fn report_diagnosis(&self, d: crate::Diagnosis) -> crate::Diagnosis {
        let groups = d.dependency_groups.iter().map(|g| self.reported(g));
        let dependency_groups: Vec<Vec<usize>> = groups.filter(|g| !g.is_empty()).collect();
        crate::Diagnosis {
            rank: d.rank - self.bound(),
            redundant: self.reported(&d.redundant),
            conflicting: self.reported(&d.conflicting),
            partially_redundant: self.reported(&d.partially_redundant),
            dependency_groups,
            ..d
        }
    }

    /// How many entities the numbering of reports has.
    pub(crate) fn entity_count(&self) -> usize {
        let planes = self.workplanes.iter().map(|w| w.sketch.entities.len());
        self.sketch.entities.len() + planes.sum::<usize>()
    }

    /// The parameters of entity `e` of the numbering of reports, in the whole.
    fn entity_params(&self, e: usize) -> std::ops::Range<usize> {
        match self.sketch.entity_slot(e) {
            Some(Slot::Space(e)) => self.entities[e].params(),
            Some(Slot::Workplane { workplane, index }) => {
                let range = self.workplanes[workplane].sketch.entities[index].params();
                let offset = self.planes[workplane].offset;
                range.start + offset..range.end + offset
            }
            None => 0..0,
        }
    }

    fn entity_removed(&self, e: usize) -> bool {
        match self.sketch.entity_slot(e) {
            Some(Slot::Space(e)) => self.sketch.is_entity_removed(e),
            Some(Slot::Workplane { workplane, index }) => {
                self.workplanes[workplane].sketch.is_entity_removed(index)
            }
            None => true,
        }
    }

    /// The entities constraint `index` of the whole acts on, in the numbering of
    /// reports.
    fn acts_on(&self, index: usize) -> Vec<usize> {
        let point = |w: WorkplaneId, p: PointRef| self.planes[w].base + p.entity();
        match self.part(index) {
            Part::Binding(b) => vec![point(self.proxies[b].workplane, self.proxies[b].point)],
            Part::Space(c) => {
                let c = &self.named[c];
                let mut on: Vec<usize> = c.references().into_iter().map(|(e, _)| e).collect();
                let points = c.points().into_iter().filter_map(|p| p.workplane());
                let known = points.filter(|&(w, _)| w < self.planes.len());
                on.extend(known.map(|(w, p)| point(w, p)));
                on
            }
            Part::Plane(k, j) => {
                let base = self.planes[k].base;
                self.planes[k].eqs.acts_on(j).map(|e| base + e).collect()
            }
        }
    }

    /// The limits of the 3D sketch and of the workplanes that are passed, in
    /// the numbering of the whole.
    fn passed_limits(&self, params: &[f64]) -> Vec<usize> {
        let space = self.space();
        let bindings = self.proxies.len();
        let own = (space.limits()).filter(|&l| l < self.own && space.passed_by(l, params) != 0.0);
        let mut out: Vec<usize> = own.map(|l| bindings + l).collect();
        for (k, plane) in self.planes.iter().enumerate() {
            let at = self.of_plane(k, params);
            let passed = plane
                .eqs
                .limits()
                .filter(|&l| plane.eqs.passed_by(l, at) != 0.0);
            out.extend(passed.map(|l| plane.first + l));
        }
        out
    }

    /// The rows of the equations of standing point `b`, whether they are
    /// enforced or not.
    fn binding_rows(&self, b: usize, params: &[f64], out: &mut [SparseRow]) {
        let proxy = &self.proxies[b];
        let first = self.entities[proxy.id].param_start;
        let by = self.moves(proxy.workplane, proxy.point, params);
        for (axis, row) in out.iter_mut().enumerate().take(3) {
            row.push((first + axis, 1.0));
            row.extend(by.iter().map(|&(p, v)| (p, -v[axis])));
        }
    }

    /// `row`, over the columns of the whole, with what it has on the standing
    /// points put on what moves them.
    fn substituted(&self, row: &SparseRow, params: &[f64]) -> SparseRow {
        let mut out = SparseRow::new();
        let mut rows: Vec<SparseRow> = vec![Vec::new(); 3];
        for &(col, v) in row {
            let Some(at) = col.checked_sub(self.standing) else {
                out.push((col, v));
                continue;
            };
            rows.iter_mut().for_each(Vec::clear);
            self.binding_rows(at / 3, params, &mut rows);
            let by = rows[at % 3].iter().filter(|&&(p, _)| p != col);
            out.extend(by.map(|&(p, d)| (p, -v * d)));
        }
        out
    }

    /// Solves the components that have one of the constraints `chosen`
    /// (ascending, in the numbering of the whole) at `params`.
    fn solve(
        &self,
        params: &mut [f64],
        fixed: &[bool],
        chosen: &[usize],
        options: &SolveOptions,
    ) -> SolveResult {
        let components = system::components(self, params);
        let picked = |g: &Vec<usize>| g.iter().any(|c| chosen.binary_search(c).is_ok());
        let only: Vec<usize> = (components.iter().enumerate())
            .filter(|(_, g)| picked(g))
            .map(|(o, _)| o)
            .collect();
        crate::space3d::solver::solve_space_components(
            self,
            &self.entities,
            params,
            fixed,
            crate::system::Parts::Given(&components),
            Some(&only),
            options,
        )
    }
}

impl Equations for Whole<'_> {
    fn constraint_count(&self) -> usize {
        self.count
    }

    fn equation_count(&self, index: usize) -> usize {
        match self.part(index) {
            Part::Binding(b) => 3 * usize::from(self.proxies[b].live),
            Part::Space(c) => self.space().equation_count(c),
            Part::Plane(k, j) => self.planes[k].eqs.equation_count(j),
        }
    }

    fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]) {
        match self.part(index) {
            Part::Binding(b) => {
                let proxy = &self.proxies[b];
                if !proxy.live {
                    return;
                }
                let first = self.entities[proxy.id].param_start;
                let standing = DVec3::from_slice(&params[first..]);
                let there = self.place(proxy.workplane, proxy.point, params);
                (standing - there).write_to_slice(out);
            }
            Part::Space(c) => self.space().residuals(c, params, out),
            Part::Plane(k, j) => self.planes[k]
                .eqs
                .residuals(j, self.of_plane(k, params), out),
        }
    }

    fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]) {
        match self.part(index) {
            Part::Binding(b) if self.proxies[b].live => self.binding_rows(b, params, out),
            Part::Binding(_) => {}
            Part::Space(c) => self.space().jacobian(c, params, out),
            Part::Plane(k, j) => {
                let before: Vec<usize> = out.iter().map(Vec::len).collect();
                self.planes[k]
                    .eqs
                    .jacobian(j, self.of_plane(k, params), out);
                let offset = self.planes[k].offset;
                for (row, from) in out.iter_mut().zip(before) {
                    row[from..].iter_mut().for_each(|(c, _)| *c += offset);
                }
            }
        }
    }

    fn branch_witnesses(&self, index: usize, params: &[f64], out: &mut Vec<f64>) {
        match self.part(index) {
            Part::Binding(_) => {}
            Part::Space(c) => self.space().branch_witnesses(c, params, out),
            Part::Plane(k, j) => {
                (self.planes[k].eqs).branch_witnesses(j, self.of_plane(k, params), out)
            }
        }
    }

    fn step_limits(&self) -> &[(usize, f64)] {
        self.limits.get_or_init(|| {
            let each = self.planes.iter().flat_map(|plane| {
                let limits = plane.eqs.step_limits().iter();
                limits.map(|&(p, by)| (plane.offset + p, by))
            });
            each.collect()
        })
    }

    fn step_scales(&self, group: &[usize], columns: &[usize], params: &[f64]) -> Option<Vec<f64>> {
        let mut scales: Option<Vec<f64>> = None;
        // The unknown variables of the 3D constraints, which are the 3D
        // sketch's own parameters, numbered so in the whole.
        let space = self.space();
        if space.has_expressions() {
            let own = group.iter().filter_map(|&c| match self.part(c) {
                Part::Space(c) => Some(c),
                _ => None,
            });
            let costs = space.variable_costs(own, params);
            if !costs.is_empty() {
                let all = scales.get_or_insert_with(|| vec![1.0; columns.len()]);
                for (scale, column) in all.iter_mut().zip(columns) {
                    if let Some(cost) = costs.get(column) {
                        *scale = 1.0 / cost;
                    }
                }
            }
        }
        for (k, plane) in self.planes.iter().enumerate() {
            let range = plane.offset..plane.offset + plane.len;
            let own: Vec<usize> = (group.iter())
                .filter(|&&c| (plane.first..plane.first + plane.count).contains(&c))
                .map(|&c| c - plane.first)
                .collect();
            let at: Vec<usize> = (0..columns.len())
                .filter(|&i| range.contains(&columns[i]))
                .collect();
            if own.is_empty() || at.is_empty() {
                continue;
            }
            let local: Vec<usize> = at.iter().map(|&i| columns[i] - plane.offset).collect();
            if let Some(found) = plane
                .eqs
                .step_scales(&own, &local, self.of_plane(k, params))
            {
                let all = scales.get_or_insert_with(|| vec![1.0; columns.len()]);
                at.iter().zip(found).for_each(|(&i, s)| all[i] = s);
            }
        }
        scales
    }

    fn alias(&self, index: usize, row: usize) -> Option<Alias> {
        let Part::Plane(k, j) = self.part(index) else {
            return None;
        };
        let shift = self.planes[k].offset;
        Some(match self.planes[k].eqs.alias(j, row)? {
            Alias::Offset {
                param,
                base,
                offset,
            } => Alias::Offset {
                param: param + shift,
                base: base + shift,
                offset,
            },
            Alias::Value { param, value } => Alias::Value {
                param: param + shift,
                value,
            },
        })
    }

    /// The largest of that of its 3D constraints and of those on each
    /// workplane (which are lengths of the same unit).
    fn length_scale(&self, group: &[usize], params: &[f64], enough: f64) -> Option<f64> {
        let mut space = Vec::new();
        let mut planes: Vec<Vec<usize>> = vec![Vec::new(); self.planes.len()];
        for &index in group {
            match self.part(index) {
                Part::Space(c) => space.push(c),
                Part::Plane(k, j) => planes[k].push(j),
                Part::Binding(_) => {}
            }
        }
        let mut size = (!space.is_empty())
            .then(|| self.space().length_scale(&space, params, enough))
            .flatten();
        for (k, own) in planes.iter().enumerate() {
            if own.is_empty() {
                continue;
            }
            let on = self.planes[k]
                .eqs
                .length_scale(own, self.of_plane(k, params), enough);
            size = match (size, on) {
                (Some(a), Some(b)) => Some(a.max(b)),
                (a, b) => a.or(b),
            };
        }
        size
    }
}

/// The 3D constraints and the workplanes they name points of, as one
/// [`crate::jump::Jumping`] sketch: the parameters are those of the 3D sketch
/// and of each workplane in turn, the dimension slots those of the numbering of
/// reports.
struct Joint<'s> {
    sketch: &'s mut SpaceSketch,
    joined: Vec<bool>,
    params: Vec<f64>,
    pending: Vec<(usize, f64)>,
}

impl<'s> Joint<'s> {
    fn new(sketch: &'s mut SpaceSketch, joined: Vec<bool>) -> Self {
        let mut pending = std::mem::take(&mut sketch.pending);
        let mut before = sketch.constraints.len();
        for (w, &joined) in sketch.workplanes.iter_mut().zip(&joined) {
            if joined {
                let own = std::mem::take(crate::jump::Jumping::jump_pending(&mut w.sketch));
                pending.extend(own.into_iter().map(|(slot, was)| (before + slot, was)));
            }
            before += w.sketch.constraints.len();
        }
        Self {
            params: sketch.plain_params(),
            sketch,
            joined,
            pending,
        }
    }

    /// Leaves the geometry, and what is still to be walked, with the sketches.
    fn finish(self) {
        self.sketch.set_plain_params(&self.params);
        for (slot, was) in self.pending {
            match self.sketch.constraint_slot(slot) {
                Some(Slot::Space(c)) => self.sketch.pending.push((c, was)),
                Some(Slot::Workplane { workplane, index }) => {
                    let plane = &mut self.sketch.workplanes[workplane].sketch;
                    crate::jump::Jumping::jump_pending(plane).push((index, was));
                }
                None => {}
            }
        }
    }
}

impl crate::restart::Restartable for Joint<'_> {
    fn state(&mut self) -> (&mut Vec<f64>, &mut Vec<(usize, f64)>) {
        (&mut self.params, &mut self.pending)
    }
}

impl Joint<'_> {
    /// What a restart of it moves, and how far: the parameters of the 3D
    /// sketch and of the workplanes joined to it (those solved on their own
    /// are not solved again).
    fn unmet_reach(&self, tolerance: f64) -> Vec<(usize, f64)> {
        let own = self.sketch.params.len();
        let (mut planes, mut at) = (Vec::new(), own);
        for (w, &joined) in self.sketch.workplanes.iter().zip(&self.joined) {
            let len = w.sketch.params.len();
            if joined {
                planes.push(at..at + len);
            }
            at += len;
        }
        let may = |p: usize| p < own || planes.iter().any(|r| r.contains(&p));
        self.sketch.plain_reach(&self.params, None, tolerance, may)
    }
}

/// A sketch with workplanes as a restart of a selected solve sees it: its
/// parameters and those of its workplanes in turn, and what the 3D sketch has
/// still to walk.
struct Plain<'s> {
    sketch: &'s mut SpaceSketch,
    params: Vec<f64>,
    pending: Vec<(usize, f64)>,
}

impl crate::restart::Restartable for Plain<'_> {
    fn state(&mut self) -> (&mut Vec<f64>, &mut Vec<(usize, f64)>) {
        (&mut self.params, &mut self.pending)
    }
}

impl crate::jump::Jumping for Joint<'_> {
    fn jump_params(&mut self) -> &mut Vec<f64> {
        &mut self.params
    }

    fn jump_pending(&mut self) -> &mut Vec<(usize, f64)> {
        &mut self.pending
    }

    fn jump_value(&self, slot: usize) -> Option<f64> {
        match self.sketch.constraint_slot(slot)? {
            Slot::Space(c) => self.sketch.constraints[c].value(),
            Slot::Workplane { workplane, index } => {
                let plane = &self.sketch.workplanes[workplane].sketch;
                crate::jump::Jumping::jump_value(plane, index)
            }
        }
    }

    fn jump_set_value(&mut self, slot: usize, value: f64) -> bool {
        self.sketch.set_slot_value(slot, value)
    }

    fn jump_solve(&mut self, options: &SolveOptions, met: &[(usize, f64)]) -> SolveResult {
        self.sketch.set_plain_params(&self.params);
        let result = self.sketch.solve_joined(&self.joined, options, met);
        self.params = self.sketch.plain_params();
        result
    }

    fn jump_residual(&self) -> f64 {
        let whole = Whole::of(self.sketch, &[], true);
        system::residual_rms(&whole, &whole.params_of(&self.params))
    }

    /// (The derivatives of the whole, in the numbering of its parameters and
    /// of the reports, as a jump of it has them.)
    fn jump_first_order(&self, before: &[f64], jump: &[(usize, f64, f64)]) -> Vec<f64> {
        let mut at = self.sketch.clone();
        at.set_plain_params(before);
        for &(slot, was, _) in jump {
            at.set_slot_value(slot, was);
        }
        crate::jump::first_order(&at.derivatives(), jump)
    }
}

impl Whole<'_> {
    /// The parameters of `handles` in the whole, x, y and z of each in turn: a
    /// point of the 3D sketch's own, a point of a workplane the point that
    /// stands for it (one stands for each, in [`SpaceSketch::drag_whole`]).
    fn pulled(&self, handles: &[SpacePointRef]) -> Vec<usize> {
        let of = |h: &SpacePointRef| match h.workplane() {
            Some((w, point)) => {
                let proxy = (self.proxies.iter())
                    .find(|x| (x.workplane, x.point) == (w, point))
                    .expect("a point that stands for each handle");
                SpacePointRef::Point(proxy.id).param_indices(&self.entities)
            }
            None => h.param_indices(&self.entities),
        };
        handles
            .iter()
            .flat_map(|h| <[usize; 3]>::from(of(h)))
            .collect()
    }
}

impl SpaceSketch {
    /// What changes when the sketch or the sketch of a workplane does: the
    /// revisions of all of them, together.
    fn joint_revision(&self) -> u64 {
        (self.workplanes.iter()).fold(self.topology_revision(), |r, w| {
            r.wrapping_mul(1_000_003)
                .wrapping_add(w.sketch.topology_revision())
        })
    }

    /// The whole a drag of `handles` moves, as a drag holds it (see
    /// [`Whole::dragged`]; `planes` are the states of the constraints of each
    /// workplane, [`SpaceSketch::plane_drag_states`]): each point of a
    /// workplane among them named by a coincidence with itself, which holds
    /// wherever it is and puts a point in space for it, held where the plane
    /// has it (so that a plane that moves turns with it, though no constraint
    /// names its points).
    fn drag_whole<'a>(
        &'a self,
        handles: &[SpacePointRef],
        planes: &'a [Vec<ConstraintState>],
    ) -> Whole<'a> {
        let named: Vec<SpaceConstraint> = (handles.iter())
            .filter(|h| h.workplane().is_some())
            .map(|&h| SpaceConstraint::Coincident(h, h))
            .collect();
        Whole::dragged(self, &named, planes)
    }

    /// The states of the constraints of each workplane as a drag holds them.
    fn plane_drag_states(&self) -> Vec<Vec<ConstraintState>> {
        (self.workplanes.iter())
            .map(|w| w.sketch.drag_states())
            .collect()
    }

    /// A drag of a sketch with workplanes (see [`SpaceSketch::begin_drag`]):
    /// its session, over the whole, its handles points of the 3D sketch or of
    /// a workplane; `None` when one is not there.
    pub(crate) fn begin_joint_drag(
        &self,
        id: u64,
        handles: &[SpacePointRef],
    ) -> Option<crate::drag::Session> {
        let there = |h: &SpacePointRef| match h.workplane() {
            Some((w, point)) => self.workplanes.get(w).is_some_and(|w| w.has(point)),
            // (A control point the spline or the patch has, too.)
            None => {
                (self.entities.get(h.entity()))
                    .is_some_and(|e| h.expected_kinds().contains(&e.kind))
                    && !self.is_entity_removed(h.entity())
                    && self.point_position(*h).is_some()
            }
        };
        if !handles.iter().all(there) {
            return None;
        }
        let planes = self.plane_drag_states();
        let whole = self.drag_whole(handles, &planes);
        let (params, fixed) = (whole.params(), whole.fixed());
        let plans = system::Plans::new(&whole, &params);
        let pulled = whole.pulled(handles);
        Some(crate::drag::Session::new(
            id,
            &crate::drag::Spatial(&pulled),
            self.joint_revision(),
            &whole,
            &params,
            &fixed,
            &plans,
            &|_| 1.0,
        ))
    }

    /// A frame of a drag begun by [`SpaceSketch::begin_joint_drag`]: the whole
    /// moved as the drag of a 2D sketch moves it ([`crate::drag`]), and put
    /// back into the 3D sketch and its workplanes.
    pub(crate) fn joint_drag_frame(
        &mut self,
        session: &mut crate::drag::Session,
        handles: &[SpacePointRef],
        aim: &crate::drag::Aim,
        options: &crate::numerics::CoreOptions,
        budget: Option<usize>,
    ) -> crate::drag::DragFrame {
        let revision = self.joint_revision();
        let (frame, plain) = {
            let planes = self.plane_drag_states();
            let whole = self.drag_whole(handles, &planes);
            let (mut params, fixed) = (whole.params(), whole.fixed());
            let plans = system::Plans::new(&whole, &params);
            let pulled = whole.pulled(handles);
            let frame = crate::drag::frame(
                &whole,
                &mut params,
                &fixed,
                &plans,
                session,
                revision,
                &crate::drag::Spatial(&pulled),
                aim,
                &|_| 1.0,
                options,
                budget,
            );
            (frame, params[..whole.standing].to_vec())
        };
        self.set_plain_params(&plain);
        crate::space3d::solver::normalize_planes(&mut self.params, &self.entities, &self.fixed);
        frame
    }
}

/// Adds to `result` the result `one` of another part of a solve.
fn merge(result: &mut Option<SolveResult>, one: SolveResult) {
    let Some(all) = result else {
        *result = Some(one);
        return;
    };
    all.absorb(&one);
    all.residual = all.residual.max(one.residual);
    all.satisfied_level = all.satisfied_level.max(one.satisfied_level);
}

impl SpaceSketch {
    /// How far the sketch is from meeting its constraints, those of its
    /// workplanes and those on their points among them (the RMS residual).
    pub(crate) fn whole_residual(&self) -> f64 {
        if self.workplanes.is_empty() {
            return crate::jump::Jumping::jump_residual(self);
        }
        let whole = Whole::of(self, &[], true);
        system::residual_rms(&whole, &whole.params_of(&self.plain_params()))
    }

    /// The parameters of the 3D sketch and then of each workplane's sketch in
    /// turn: as [`SpaceSketch::derivatives`], [`SpaceSketch::alternatives`] and
    /// [`SpaceSketch::solve_variants`] number theirs, and as
    /// [`crate::interchange::Model::numbers`] has them. Without workplanes,
    /// [`SpaceSketch::params_snapshot`].
    pub fn all_params(&self) -> Vec<f64> {
        self.plain_params()
    }

    /// Puts [`SpaceSketch::all_params`] back: where an alternative is, or a
    /// variant came to.
    ///
    /// # Panics
    ///
    /// If `params` is not as long as [`SpaceSketch::all_params`].
    pub fn set_all_params(&mut self, params: &[f64]) {
        let length = self.params.len()
            + self
                .workplanes
                .iter()
                .map(|w| w.sketch.params.len())
                .sum::<usize>();
        assert_eq!(params.len(), length, "param vector length mismatch");
        self.set_plain_params(params);
    }

    /// The parameters of the 3D sketch and of each workplane in turn.
    pub(crate) fn plain_params(&self) -> Vec<f64> {
        let mut params = self.params.clone();
        for w in &self.workplanes {
            params.extend_from_slice(&w.sketch.params);
        }
        params
    }

    /// Each of `variants` — dimensions, by the numbering of the reports (the
    /// 3D sketch's, then each workplane's in turn: see
    /// [`SpaceSketch::constraint_slot`]), and the values to give them — solved
    /// on a copy of the sketch, from where it stands, with `options`: what
    /// each came to, and its parameters, the 3D sketch's and then each
    /// workplane's in turn. The sketch is not touched; a constraint that has no
    /// value to give is left as it is. With the `rayon` feature they are
    /// solved side by side; each comes out the same either way, to the last
    /// bit. (As [`crate::Sketch::solve_variants`] does a 2D sketch's.)
    ///
    /// ```
    /// use gcs::space3d::{SpaceConstraint, SpaceSketch};
    /// use gcs::SolveOptions;
    ///
    /// // A line from a held point, 3 long, then 4 and 5 long.
    /// let mut sk = SpaceSketch::new();
    /// let line = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    /// sk.add_constraint(SpaceConstraint::fix_point(
    ///     gcs::space3d::SpacePointRef::LineStart(line),
    ///     0.0,
    ///     0.0,
    ///     0.0,
    /// ));
    /// let length = sk.add_constraint(SpaceConstraint::LineLength { line, length: 3.0 });
    /// let each = sk.solve_variants(&[vec![(length, 4.0)], vec![(length, 5.0)]], &SolveOptions::default());
    /// for ((result, params), want) in each.iter().zip([4.0, 5.0]) {
    ///     assert!(result.converged);
    ///     let end = glam::DVec3::new(params[3], params[4], params[5]);
    ///     assert!((end.length() - want).abs() < 1e-9);
    /// }
    /// ```
    pub fn solve_variants(
        &self,
        variants: &[Vec<(usize, f64)>],
        options: &SolveOptions,
    ) -> Vec<(SolveResult, Vec<f64>)> {
        let one = |values: &Vec<(usize, f64)>| {
            let mut copy = self.clone();
            for &(slot, value) in values {
                if value.is_finite() {
                    copy.set_slot_value(slot, value);
                }
            }
            let result = copy.solve_with(options);
            (result, copy.plain_params())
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

    /// Puts [`SpaceSketch::plain_params`] back.
    pub(crate) fn set_plain_params(&mut self, plain: &[f64]) {
        let (own, mut rest) = plain.split_at(self.params.len());
        self.params.copy_from_slice(own);
        for w in &mut self.workplanes {
            let (mine, after) = rest.split_at(w.sketch.params.len());
            w.sketch.params.copy_from_slice(mine);
            rest = after;
        }
    }

    /// The value of dimension slot `slot` of the numbering of reports; none
    /// for a constraint without one, or one whose value an expression gives.
    pub(crate) fn slot_value(&self, slot: usize) -> Option<f64> {
        match self.constraint_slot(slot)? {
            Slot::Space(c) if self.constraint_expression(c).is_some() => None,
            Slot::Space(c) => self.constraint_value(c),
            Slot::Workplane { workplane, index } => {
                let plane = &self.workplanes[workplane].sketch;
                if plane.constraint_expression(index).is_some() {
                    return None;
                }
                plane.constraint_value(index)
            }
        }
    }

    /// What dimension slot `slot` of the numbering of reports measures where
    /// the sketch stands, whatever its state.
    pub(crate) fn measure_slot(&self, slot: usize) -> Option<f64> {
        match self.constraint_slot(slot)? {
            Slot::Space(c) => self.measure(c),
            Slot::Workplane { workplane, index } => {
                self.workplanes[workplane].sketch.measure(index)
            }
        }
    }

    /// Puts `value` in dimension slot `slot` of the numbering of reports,
    /// without it counting as a jump.
    pub(crate) fn set_slot_value(&mut self, slot: usize, value: f64) -> bool {
        match self.constraint_slot(slot) {
            Some(Slot::Space(c)) => self.constraints[c].set_value(value),
            Some(Slot::Workplane { workplane, index }) => {
                let plane = &mut self.workplanes[workplane].sketch;
                crate::jump::Jumping::jump_set_value(plane, index, value)
            }
            None => false,
        }
    }

    /// Enforces constraint `slot` of the numbering of reports, or not.
    pub(crate) fn set_slot_enabled(&mut self, slot: usize, enabled: bool) -> bool {
        match self.constraint_slot(slot) {
            Some(Slot::Space(c)) => self.set_constraint_enabled(c, enabled),
            Some(Slot::Workplane { workplane, index }) => {
                let plane = &mut self.workplanes[workplane].sketch;
                plane.set_constraint_enabled(index, enabled)
            }
            None => false,
        }
    }

    /// The state of constraint `slot` of the numbering of reports.
    pub(crate) fn slot_state(&self, slot: usize) -> ConstraintState {
        match self.constraint_slot(slot) {
            Some(Slot::Space(c)) => self.constraint_state(c),
            Some(Slot::Workplane { workplane, index }) => {
                self.workplanes[workplane].sketch.constraint_state(index)
            }
            None => ConstraintState::Removed,
        }
    }

    /// Which workplanes an active 3D constraint names a point of.
    fn joined(&self) -> Vec<bool> {
        let mut joined = vec![false; self.workplanes.len()];
        for (c, constraint) in self.constraints.iter().enumerate() {
            if self.constraint_state(c) != ConstraintState::Active {
                continue;
            }
            for p in constraint.points() {
                if let Some(joined) = p.workplane().and_then(|(w, _)| joined.get_mut(w)) {
                    *joined = true;
                }
            }
        }
        joined
    }

    /// [`SpaceSketch::solve_with`] of a sketch with workplanes: those no 3D
    /// constraint names a point of on their own, then the rest together.
    ///
    /// Each part restarts as [`crate::SolveOptions::restarts`] says: a plane on
    /// its own as a 2D sketch does, the rest together as one.
    pub(crate) fn solve_planes(&mut self, options: &SolveOptions) -> SolveResult {
        let joined = self.joined();
        let mut result = None;
        for (w, &joined) in self.workplanes.iter_mut().zip(&joined) {
            if !joined {
                merge(&mut result, w.sketch.solve_with(options));
            }
        }
        let mut joint = Joint::new(self, joined);
        let first = crate::jump::solve(&mut joint, options);
        let reach = |j: &Joint<'_>| j.unmet_reach(options.tolerance);
        let again = |j: &mut Joint<'_>| crate::jump::solve(j, options);
        let one = crate::restart::restarted(&mut joint, first, options.restarts, reach, again);
        joint.finish();
        merge(&mut result, one);
        result.expect("the 3D constraints are solved")
    }

    /// What a restart of a solve of the components `only` of the whole (all,
    /// if none) moves from `plain` (see [`crate::restart::unmet_reach`]): of
    /// the parameters of the 3D sketch and its workplanes, those `may` lets
    /// move. (The points that stand for points of workplanes follow those.)
    pub(crate) fn plain_reach(
        &self,
        plain: &[f64],
        only: Option<&[usize]>,
        tolerance: f64,
        may: impl Fn(usize) -> bool,
    ) -> Vec<(usize, f64)> {
        let whole = Whole::of(self, &[], true);
        let params = whole.params_of(plain);
        let components = system::components(&whole, &params);
        let fixed = whole.fixed();
        let mut reach =
            crate::restart::unmet_reach(&whole, &components, only, &params, &fixed, tolerance);
        reach.retain(|&(p, _)| p < plain.len() && may(p));
        reach
    }

    /// One solve of the 3D constraints and the workplanes `joined` together,
    /// from where they stand: priority level by priority level, as a 2D sketch
    /// is solved. `met`: see [`crate::jump::Jumping::jump_solve`].
    fn solve_joined(
        &mut self,
        joined: &[bool],
        options: &SolveOptions,
        met: &[(usize, f64)],
    ) -> SolveResult {
        self.normalize_planes();
        let signature = self.signature(met);
        let chosen: Vec<usize> = {
            let whole = Whole::of(self, &[], true);
            let of_free_plane =
                |c: &usize| matches!(whole.part(*c), Part::Plane(k, _) if !joined[k]);
            (0..whole.constraint_count())
                .filter(|c| !of_free_plane(c))
                .collect()
        };
        let mut levels: Vec<u16> = (self.workplanes.iter().zip(joined))
            .filter(|(_, &joined)| joined)
            .flat_map(|(w, _)| w.sketch.soft_levels())
            .chain(self.soft_levels())
            .collect();
        levels.sort_unstable();
        levels.dedup();
        let mut result;
        if levels.is_empty() {
            result = self.solve_pass(&chosen, None, options);
        } else {
            result = self.solve_pass(&chosen, Some(0), options);
            if !result.converged {
                return result;
            }
            let mut satisfied = 0;
            for level in levels {
                let before = self.plain_params();
                let attempt = self.solve_pass(&chosen, Some(level), options);
                if !attempt.converged {
                    self.set_plain_params(&before);
                    break;
                }
                satisfied = level;
                result = attempt;
            }
            result.satisfied_level = satisfied;
        }
        self.flag_turn_over(&signature, &mut result.status);
        result
    }

    /// Which branch the geometry is on (see [`crate::branch`]), with the
    /// dimension slots `met` at the values they were solved for.
    fn signature(&self, met: &[(usize, f64)]) -> Vec<i8> {
        let mut then = std::borrow::Cow::Borrowed(self);
        for &(slot, value) in met {
            then.to_mut().set_slot_value(slot, value);
        }
        let whole = Whole::of(&then, &[], true);
        crate::branch::of_system(&whole, &whole.params())
    }

    fn flag_turn_over(&self, signature: &[i8], status: &mut SolveStatus) {
        let whole = Whole::of(self, &[], true);
        crate::branch::flag_turn_over(&whole, &whole.params(), signature, status);
    }

    /// Solves the components of the whole that have one of the constraints
    /// `chosen`, with those of the 3D sketch and of the workplanes up to
    /// priority `level` (all, if none), and goes on from there with the limits
    /// of both in where one has been passed (see [`crate::limits`]); if that
    /// fails, once more from the start. The residual is that of the
    /// constraints solved.
    fn solve_pass(
        &mut self,
        chosen: &[usize],
        level: Option<u16>,
        options: &SolveOptions,
    ) -> SolveResult {
        let states: Vec<Vec<ConstraintState>> = match level {
            Some(level) => (self.workplanes.iter())
                .map(|w| w.sketch.states_up_to(level))
                .collect(),
            None => Vec::new(),
        };
        let eqs = |limited: bool| -> Vec<SketchEquations<'_>> {
            let each = self.workplanes.iter().enumerate().map(|(k, w)| {
                let eqs = match level {
                    Some(_) => w.sketch.equations_with(&states[k]),
                    None => w.sketch.equations(),
                };
                if limited {
                    eqs.with_limits()
                } else {
                    eqs
                }
            });
            each.collect()
        };
        let (result, plain) = {
            let whole = Whole::with(
                self,
                &[],
                true,
                eqs(false),
                level.map(|l| self.states_up_to(l)),
            );
            let (mut params, fixed) = (whole.params(), whole.fixed());
            let start = params.clone();
            let mut result = whole.solve(&mut params, &fixed, chosen, options);
            // Of what it solved.
            let residual = |eqs: &Whole, params: &[f64]| {
                crate::numerics::rms(&system::eval_residuals(eqs, chosen, params))
            };
            result.residual = residual(&whole, &params);
            let passed = whole.passed_limits(&params);
            if !passed.is_empty() {
                let limited = Whole::with(
                    self,
                    &[],
                    true,
                    eqs(true),
                    level.map(|l| self.states_up_to(l)),
                )
                .with_limits();
                let components = system::components(&limited, &params);
                let solved = |g: &&Vec<usize>| g.iter().any(|c| chosen.binary_search(c).is_ok());
                let touched = |g: &&Vec<usize>| g.iter().any(|c| passed.contains(c));
                for group in components.iter().filter(solved).filter(touched) {
                    let mut one = limited.solve(&mut params, &fixed, group, options);
                    if !one.converged {
                        result.iterations += one.iterations;
                        for p in system::touched_params(&limited, group, &params) {
                            params[p] = start[p];
                        }
                        one = limited.solve(&mut params, &fixed, group, options);
                    }
                    result.absorb(&one);
                }
                result.residual = residual(&limited, &params);
            }
            (result, params[..whole.standing].to_vec())
        };
        self.set_plain_params(&plain);
        // (A plane that moves, turned the short way: the same plane.)
        crate::space3d::solver::wrap_turns(&mut self.params, &self.entities, &self.fixed);
        result
    }

    /// [`SpaceSketch::solve_selected_with`] of a sketch with workplanes: the
    /// components `only` of [`SpaceSketch::components`] (all, if none), all
    /// their constraints at once.
    pub(crate) fn solve_planes_selected(
        &mut self,
        only: Option<&[usize]>,
        options: &SolveOptions,
    ) -> SolveResult {
        let chosen = {
            let whole = Whole::of(self, &[], true);
            let components = system::components(&whole, &whole.params());
            let picked = components.iter().enumerate();
            let picked = picked.filter(|(o, _)| only.is_none_or(|s| s.contains(o)));
            let mut chosen: Vec<usize> = picked.flat_map(|(_, g)| g.iter().copied()).collect();
            chosen.sort_unstable();
            chosen
        };
        let first = self.solve_chosen(&chosen, options);
        let mut plain = Plain {
            params: self.plain_params(),
            pending: self.pending.clone(),
            sketch: self,
        };
        let reach = |p: &Plain<'_>| {
            p.sketch
                .plain_reach(&p.params, only, options.tolerance, |_| true)
        };
        let again = |p: &mut Plain<'_>| {
            p.sketch.set_plain_params(&p.params);
            p.sketch.pending.clone_from(&p.pending);
            let result = p.sketch.solve_chosen(&chosen, options);
            (p.params, p.pending) = (p.sketch.plain_params(), p.sketch.pending.clone());
            result
        };
        let result = crate::restart::restarted(&mut plain, first, options.restarts, reach, again);
        plain.sketch.set_plain_params(&plain.params);
        plain.sketch.pending = plain.pending;
        result
    }

    /// [`SpaceSketch::solve_incremental_with`] of a sketch with workplanes:
    /// `changed` in the numbering of reports.
    pub(crate) fn solve_planes_incremental(
        &mut self,
        changed: &[usize],
        options: &SolveOptions,
    ) -> SolveResult {
        let chosen = {
            let whole = Whole::of(self, &[], true);
            let params = whole.params();
            let changed: Vec<usize> = changed.iter().filter_map(|&c| whole.index_of(c)).collect();
            let components = system::components(&whole, &params);
            let picked = components
                .iter()
                .filter(|g| g.iter().any(|c| changed.contains(c)));
            let mut chosen: Vec<usize> = picked.flatten().copied().collect();
            if chosen.is_empty() {
                let tolerance = options.tolerance;
                return crate::space3d::solver::residual_report(&whole, &params, tolerance);
            }
            chosen.sort_unstable();
            chosen
        };
        self.solve_chosen(&chosen, options)
    }

    fn solve_chosen(&mut self, chosen: &[usize], options: &SolveOptions) -> SolveResult {
        let signature = self.signature(&[]);
        let mut result = self.solve_pass(chosen, None, options);
        self.flag_turn_over(&signature, &mut result.status);
        if crate::jump::arrived(&result) {
            // Whatever a host changed has been met: nothing to walk.
            self.pending.clear();
            for w in &mut self.workplanes {
                crate::jump::Jumping::jump_pending(&mut w.sketch).clear();
            }
        }
        result
    }

    /// [`SpaceSketch::components`] of a sketch with workplanes.
    pub(crate) fn components_with_planes(&self) -> Vec<Vec<usize>> {
        let whole = Whole::of(self, &[], true);
        let components = system::components(&whole, &whole.params());
        components.iter().map(|g| whole.reported(g)).collect()
    }

    /// [`SpaceSketch::components_with_planes`] with the limits in, of the 3D
    /// sketch and of its workplanes: each joins what it is between.
    pub(crate) fn components_with_planes_limited(&self) -> Vec<Vec<usize>> {
        let whole = Whole::limited(self);
        let components = system::components(&whole, &whole.params());
        components.iter().map(|g| whole.reported(g)).collect()
    }

    /// [`SpaceSketch::diagnose`] of a sketch with workplanes.
    pub(crate) fn diagnose_with_planes(&self) -> crate::Diagnosis {
        let whole = Whole::of(self, &[], true);
        let (params, fixed) = (whole.params(), whole.fixed());
        let settle = self.settle_planes(&whole);
        let d = system::diagnose_settled(&whole, &params, &fixed, &whole.gauge(), &settle);
        whole.report_diagnosis(d)
    }

    /// [`SpaceSketch::diagnose_with_planes`] where the geometry stands, with
    /// nothing solved.
    pub(crate) fn diagnose_planes_here(&self) -> crate::Diagnosis {
        let whole = Whole::of(self, &[], true);
        let (params, fixed) = (whole.params(), whole.fixed());
        whole.report_diagnosis(system::diagnose(&whole, &params, &fixed, &whole.gauge()))
    }

    /// [`SpaceSketch::settled`] for a diagnosis of `whole`, the whole of this
    /// sketch: in its numbering, and the parameters of the whole.
    fn settle_planes<'w>(
        &'w self,
        whole: &'w Whole<'_>,
    ) -> impl Fn(&crate::Diagnosis) -> Option<Vec<f64>> + 'w {
        move |d| {
            let solved = self.settled(&whole.report_diagnosis(d.clone()))?;
            Some(Whole::of(&solved, &[], true).params())
        }
    }

    /// The free parameters (of the 3D sketch and of each workplane in turn), and
    /// how many equations the constraints have.
    pub(crate) fn count_with_planes(&self) -> (Vec<usize>, usize) {
        let whole = Whole::of(self, &[], true);
        let fixed = whole.fixed();
        let free = (0..whole.standing).filter(|&p| !fixed[p]).collect();
        let constraints = (0..whole.constraint_count()).filter(|&c| whole.report(c).is_some());
        (free, constraints.map(|c| whole.equation_count(c)).sum())
    }

    /// What 3D constraint `constraint` measures, of a sketch with workplanes:
    /// taken as one asked about, on the same standing points as one of the
    /// sketch's.
    pub(crate) fn measure_with_planes(&self, constraint: &SpaceConstraint) -> Option<f64> {
        let whole = Whole::of(self, std::slice::from_ref(constraint), false);
        whole.constraints[self.constraints.len()].measure(&whole.params(), &whole.entities)
    }

    /// [`SpaceSketch::status`] of a sketch with workplanes.
    pub(crate) fn status_with_planes(&self) -> crate::status::Status {
        let whole = Whole::of(self, &[], true);
        let (params, fixed, gauge) = (whole.params(), whole.fixed(), whole.gauge());
        let removed = |e: usize| whole.entity_removed(e);
        let of_constraint = |c: usize| whole.acts_on(c);
        let status = crate::status::status_of(
            &whole,
            &params,
            &fixed,
            &gauge,
            crate::status::Entities {
                witness: None,
                removed: &removed,
                count: whole.entity_count(),
                params_of: &|e| whole.entity_params(e),
                of_constraint: &of_constraint,
                settle: &self.settle_planes(&whole),
            },
        );
        let mut constraints = vec![crate::ConstraintStatus::Inactive; whole.reported_count()];
        for c in 0..whole.constraint_count() {
            if let Some(to) = whole.report(c) {
                constraints[to] = status.constraints[c];
            }
        }
        // What is drawn on a plane that moves is not defined where the plane
        // can take it somewhere, however well it is on the plane.
        let mut entities = status.entities;
        if self.workplanes.iter().any(|w| w.frame.is_some()) {
            let freedoms = self.freedoms_with_planes();
            for (k, plane) in whole.planes.iter().enumerate() {
                let Some(frame) = self.workplanes[k].frame else {
                    continue;
                };
                let Some(by) = freedoms[frame].as_ref().map(|f| f.motions.clone()) else {
                    continue;
                };
                for e in 0..self.workplanes[k].sketch.entities.len() {
                    let at = &mut entities[plane.base + e];
                    if *at == Some(crate::EntityStatus::WellDefined)
                        && !self.carried(k, e, &by).is_empty()
                    {
                        *at = Some(crate::EntityStatus::UnderDefined);
                    }
                }
            }
        }
        // A limit is no equation of those: it is kept or it is not (as in 2D).
        let space = whole.space();
        for c in space.limits().filter(|&c| c < whole.own) {
            constraints[c] = crate::status::kept(space.passed_by(c, &params));
        }
        for (k, plane) in whole.planes.iter().enumerate() {
            let at = whole.of_plane(k, &params);
            for c in plane.eqs.limits() {
                let passed = plane.eqs.passed_by(c, at);
                constraints[whole.own + plane.before + c] = crate::status::kept(passed);
            }
        }
        let groups = status.dependency_groups.iter().map(|g| whole.reported(g));
        crate::status::Status {
            dof: status.dof,
            entities,
            constraints,
            dependency_groups: groups.filter(|g| !g.is_empty()).collect(),
        }
    }

    /// [`SpaceSketch::freedoms`] of a sketch with workplanes: the motions of an
    /// entity of a workplane are in space, its turns about the plane's normal.
    /// [`SpaceSketch::mobility`] of a sketch with workplanes: that of the
    /// whole, its standing points left out.
    pub(crate) fn mobility_with_planes(&self) -> Vec<bool> {
        let whole = Whole::of(self, &[], true);
        let (params, fixed) = (whole.params(), whole.fixed());
        let mut movable = crate::mobility::mobility_with(&whole, &params, &fixed, &whole.gauge());
        movable.truncate(whole.standing);
        movable
    }

    pub(crate) fn freedoms_with_planes(&self) -> Vec<Option<EntityFreedom<Motion3>>> {
        let whole = Whole::of(self, &[], true);
        let (params, fixed) = (whole.params(), whole.fixed());
        let spaces = crate::status::motion_spaces(
            &whole,
            &params,
            &fixed,
            &whole.gauge(),
            whole.entity_count(),
            &|e| whole.entity_params(e),
            true,
        );
        let own = self.entities.len();
        let frame = |e: usize| {
            (!self.is_entity_removed(e)).then(|| {
                let entity = &self.entities[e];
                crate::freedom::frame_3d(entity.kind, &self.params[entity.params()])
            })
        };
        let mut out = crate::freedom::freedoms_of(&spaces[..own], &frame, crate::freedom::to_3d);
        for (plane, w) in whole.planes.iter().zip(&self.workplanes) {
            let count = w.sketch.entities.len();
            let flat = w
                .sketch
                .freedoms_from(&spaces[plane.base..plane.base + count]);
            let pose = w.pose(&self.params, &self.entities);
            let in_space = |m: Motion2| match m {
                Motion2::Translate { direction } => Motion3::Translate {
                    direction: pose.along(direction),
                },
                Motion2::Rotate { center } => Motion3::Rotate {
                    axis: pose.normal(),
                    point: pose.to_space(center),
                },
                Motion2::Resize { what } => Motion3::Resize { what },
                Motion2::Other { velocity } => Motion3::Other { velocity },
            };
            out.extend(flat.into_iter().map(|f| {
                f.map(|f| EntityFreedom {
                    motions: f.motions.into_iter().map(in_space).collect(),
                    own: f.own.into_iter().map(in_space).collect(),
                })
            }));
        }
        // What is drawn on a plane that moves goes with it: each motion of the
        // frame that moves it is one of its own.
        for (k, plane) in whole.planes.iter().enumerate() {
            let Some(frame) = self.workplanes[k].frame else {
                continue;
            };
            let Some(by) = out[frame].as_ref().map(|f| f.motions.clone()) else {
                continue;
            };
            for e in 0..self.workplanes[k].sketch.entities.len() {
                if let Some(f) = out[plane.base + e].as_mut() {
                    f.motions.extend(self.carried(k, e, &by));
                }
            }
        }
        out
    }

    /// Of the motions `by` of the frame of workplane `w` (one that moves),
    /// those that move entity `e` of its sketch in space: one of the points
    /// that say where it is, or, of what is curved, the way it faces.
    pub(crate) fn carried(&self, w: WorkplaneId, e: usize, by: &[Motion3]) -> Vec<Motion3> {
        use crate::entity::EntityKind;
        let plane = &self.workplanes[w];
        let sketch = &plane.sketch;
        if sketch.is_entity_removed(e) {
            return Vec::new();
        }
        let pose = plane.pose(&self.params, &self.entities);
        let kind = sketch.entities[e].kind;
        let points: Vec<PointRef> = match kind {
            EntityKind::Point => vec![PointRef::Point(e)],
            EntityKind::Line => vec![PointRef::LineStart(e), PointRef::LineEnd(e)],
            EntityKind::Circle => vec![PointRef::Center(e)],
            EntityKind::Arc => vec![
                PointRef::Center(e),
                PointRef::ArcStart(e),
                PointRef::ArcEnd(e),
            ],
            EntityKind::Ellipse | EntityKind::EllipseArc | EntityKind::HyperbolaArc => {
                vec![
                    PointRef::Center(e),
                    PointRef::MajorEnd(e),
                    PointRef::MinorEnd(e),
                ]
            }
            EntityKind::ParabolaArc => vec![PointRef::Vertex(e), PointRef::Focus(e)],
            EntityKind::Spline => (0..crate::copies::Layout::of(&sketch.entities[e]).points())
                .map(|index| PointRef::Control { spline: e, index })
                .collect(),
            EntityKind::Contact => vec![PointRef::OnCurve(e)],
            // A number is nowhere; what follows another is where that is.
            _ => return Vec::new(),
        };
        let curved = !matches!(
            kind,
            EntityKind::Point | EntityKind::Line | EntityKind::Spline | EntityKind::Contact
        );
        let places: Vec<DVec3> = (points.iter())
            .map(|p| {
                let (x, y) = p.point_coords(&sketch.params, &sketch.entities);
                pose.to_space(DVec2::new(x, y))
            })
            .collect();
        let normal = pose.normal();
        let tol = crate::diagnosis::RANK_REL_TOL;
        let moves = |m: &Motion3| match *m {
            Motion3::Rotate { axis, point } | Motion3::Screw { axis, point, .. } => {
                matches!(m, Motion3::Screw { .. })
                    || (curved && axis.cross(normal).length() > tol)
                    || (places.iter()).any(|x| {
                        (*x - point).cross(axis).length() > tol * (1.0 + (*x - point).length())
                    })
            }
            Motion3::Resize { .. } => false,
            _ => true,
        };
        by.iter().filter(|m| moves(m)).cloned().collect()
    }

    /// [`SpaceSketch::sensitivities`] of a sketch with workplanes.
    pub(crate) fn sensitivities_with_planes(
        &self,
        driven: &SpaceConstraint,
    ) -> Option<Vec<(usize, f64)>> {
        let mut at = driven.clone();
        let value = self.measure_with_planes(&at)?;
        at.set_value(value);
        let whole = Whole::of(self, std::slice::from_ref(&at), false);
        let (params, fixed) = (whole.params(), whole.fixed());
        let lowered = &whole.constraints[self.constraints.len()];
        let slope = lowered.value_slope(0, &params, &whole.entities);
        let driven_row = crate::space3d::solver::row_of(&whole.entities, &params, lowered);
        let row = whole.substituted(&driven_row, &params);
        let space = whole.space();
        let slope_of = |j: usize, row: usize| match whole.part(j) {
            Part::Space(c) => space.driven_slope(c, row, &params),
            Part::Plane(k, i) => {
                let at = whole.of_plane(k, &params);
                whole.planes[k].eqs.driven_slope(i, row, at)
            }
            Part::Binding(_) => None,
        };
        let by = crate::sensitivity::sensitivities(
            &whole,
            &params,
            &fixed,
            &whole.gauge(),
            &row,
            slope,
            &slope_of,
        )?;
        let reported = by
            .into_iter()
            .filter_map(|(c, d)| Some((whole.report(c)?, d)));
        Some(self.driving(space.given(), reported.collect()))
    }

    /// [`SpaceSketch::derivatives`] of a sketch with workplanes: of the
    /// parameters of the 3D sketch and of each workplane's in turn, by the
    /// dimensions of the numbering of reports.
    pub(crate) fn derivatives_with_planes(&self) -> crate::Derivatives {
        let whole = Whole::of(self, &[], true);
        let (params, fixed) = (whole.params(), whole.fixed());
        let space = whole.space();
        let slope_of = |j: usize, row: usize| match whole.part(j) {
            Part::Space(c) => space.driven_slope(c, row, &params),
            Part::Plane(k, i) => {
                let at = whole.of_plane(k, &params);
                whole.planes[k].eqs.driven_slope(i, row, at)
            }
            Part::Binding(_) => None,
        };
        let all = crate::sensitivity::parameter_derivatives(
            &whole,
            &params,
            &fixed,
            &whole.gauge(),
            &slope_of,
        );
        // The standing points' parameters come after the sketches'.
        let plain = self.plain_params().len();
        // (The whole orders its constraints as the reports do, after its
        // bindings, which are no dimension.)
        let reported = |by: Vec<(usize, f64)>| {
            let by = by.into_iter();
            let by = by.filter_map(|(c, d)| Some((whole.report(c)?, d)));
            self.driving(space.given(), by.collect())
        };
        all.into_iter()
            .take(plain)
            .map(|d| d.map(reported))
            .collect()
    }

    /// [`SpaceSketch::would_add`] of a sketch with workplanes.
    pub(crate) fn would_add_with_planes(
        &self,
        constraint: &SpaceConstraint,
    ) -> crate::whatif::Addition {
        use crate::whatif::Addition;
        let extra = std::slice::from_ref(constraint);
        let (off, on) = (Whole::of(self, extra, false), Whole::of(self, extra, true));
        // (The same parameters, the standing points of `constraint` held in one.)
        let params = off.params();
        let total = |w: &Whole| system::equation_total(w, &system::all_indices(w));
        let equations = total(&on) - total(&off);
        if equations == 0 {
            return Addition::NOTHING;
        }
        // What conflicts is read where a solve of the sketch leaves it, with
        // the constraint added or not (see [`crate::diagnosis`]).
        let settle = |with: bool, d: &crate::Diagnosis| {
            if d.conflicting.is_empty() {
                return None;
            }
            let mut t = self.clone();
            if with {
                t.add_constraint(constraint.clone());
            }
            let solved = t.settled(&t.diagnose_planes_here())?;
            let mut at = self.clone();
            at.set_plain_params(&solved.plain_params());
            Some(Whole::of(&at, extra, with).params())
        };
        let before = system::diagnose_settled(&off, &params, &off.fixed(), &off.gauge(), &|d| {
            settle(false, d)
        });
        let after =
            system::diagnose_settled(&on, &params, &on.fixed(), &on.gauge(), &|d| settle(true, d));
        Addition::between(&before, &after, equations)
    }

    /// The row of the one-equation 3D constraint `c` asked about, of a sketch
    /// with workplanes: over the columns of the whole, what it has on the
    /// standing points put on what moves them, the held ones left out (as
    /// [`crate::autodim::rows_of`] has a constraint's).
    pub(crate) fn row_with_planes(&self, c: &SpaceConstraint) -> SparseRow {
        let whole = Whole::of(self, std::slice::from_ref(c), false);
        let (params, fixed) = (whole.params(), whole.fixed());
        let lowered = &whole.constraints[self.constraints.len()];
        let row = crate::space3d::solver::row_of(&whole.entities, &params, lowered);
        let mut row = whole.substituted(&row, &params);
        row.retain(|&(p, _)| !fixed[p]);
        row.sort_unstable_by_key(|&(p, _)| p);
        row
    }

    /// The null space [`SpaceSketch::auto_dimensions`] starts from, of a sketch
    /// with workplanes: over the columns of the whole, those of the 3D sketch
    /// first.
    pub(crate) fn null_basis_with_planes(&self) -> crate::autodim::NullBasis {
        let whole = Whole::of(self, &[], true);
        let (params, fixed) = (whole.params(), whole.fixed());
        crate::autodim::NullBasis::of(&whole, &params, &fixed, &whole.gauge())
    }

    /// Where constraint `index` of the numbering of reports is (see the
    /// [module docs](self)): of the 3D sketch, or of a workplane; `None` past
    /// the end.
    pub fn constraint_slot(&self, index: usize) -> Option<Slot> {
        let counts = self.workplanes.iter().map(|w| w.sketch.constraints.len());
        slot(index, self.constraints.len(), counts)
    }

    /// Where entity `index` of the numbering of reports is (see the
    /// [module docs](self)): of the 3D sketch, or of a workplane; `None` past
    /// the end.
    pub fn entity_slot(&self, index: usize) -> Option<Slot> {
        let counts = self.workplanes.iter().map(|w| w.sketch.entities.len());
        slot(index, self.entities.len(), counts)
    }

    /// The defects of the points of workplanes that the constraints name.
    pub(crate) fn workplane_point_defects(
        &self,
        constraint: usize,
        c: &SpaceConstraint,
        errors: &mut Vec<crate::space3d::SpaceSketchError>,
    ) {
        for (workplane, point) in c.points().into_iter().filter_map(|p| p.workplane()) {
            if !self.workplanes.get(workplane).is_some_and(|w| w.has(point)) {
                errors.push(crate::edit::SketchError::Misfit {
                    constraint,
                    defect: "a point of a workplane that the workplane does not have",
                });
            }
        }
    }
}

/// Where `index` of a numbering of `own` and then `counts` in turn is.
fn slot(index: usize, own: usize, counts: impl Iterator<Item = usize>) -> Option<Slot> {
    let Some(mut at) = index.checked_sub(own) else {
        return Some(Slot::Space(index));
    };
    for (workplane, count) in counts.enumerate() {
        if at < count {
            return Some(Slot::Workplane {
                workplane,
                index: at,
            });
        }
        at -= count;
    }
    None
}
