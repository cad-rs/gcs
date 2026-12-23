//! What the bindings of `gcs` for other languages share (`bindings/wasm`,
//! `bindings/python`): a model of each family held between calls — a 2D
//! sketch ([`Sketch`]), a 3D sketch with its workplanes ([`SpaceSketch`]), an
//! assembly ([`Assembly`], moved by a [`Motion`]) — built, solved, diagnosed
//! and dragged a call at a time, with every call checked first so that none
//! panics on what a host gives it; and requests by name that edit and ask
//! about a model of any family in one call ([`agent`]), which each of them
//! also takes one edit or query at a time (`edit`, `query`).
//!
//! `gcs` itself trusts its caller: an entity id past the end, a point of the
//! wrong kind of entity, a constraint on what is not there is a panic, or a
//! solve that panics later. A host in another language cannot be held to
//! that, and a panic there is worse than an error (in WebAssembly it is the
//! end of the module). So here every id is looked up and every point and
//! constraint checked against the sketch as it is ([`Sketch::check_point`],
//! [`gcs::Sketch::check_constraint`]), every number given is finite, and
//! the sketch is validated ([`gcs::Sketch::validate`]) before anything that
//! solves or diagnoses it; what fails is an [`Error`] that says what is
//! wrong, and changes nothing.
//!
//! The values that are more than a number (a point, a constraint, the
//! options of a solve and what a solve, a diagnosis or a drag frame comes
//! to) are those of `gcs`, which the bindings write and read in the JSON of
//! [`gcs::interchange`]: a point is `{"LineStart": 3}`, a constraint
//! `{"PointDistance": {"p1": {"Point": 0}, "p2": {"Point": 1}, "distance": 5}}`.

pub mod agent;
mod assembly;
#[doc(hidden)]
pub mod fuzz;
mod space;

pub use agent::request;
pub use assembly::{Assembly, Motion, Pose, Solved};
pub use space::{SpaceSketch, WorkplaneAt};

use gcs::interchange::Model;
use gcs::{
    Addition, Conflict, Constraint, ConstraintState, Diagnosis, Drag, DragFrame, EntityFreedom,
    EntityId, EntityKind, Motion2, PointRef, Sides, SolveOptions, SolveResult, Status,
};

/// What a call could not do, and why, in words.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Error(String);

impl Error {
    fn new(message: impl Into<String>) -> Self {
        Error(message.into())
    }

    /// What is wrong.
    pub fn message(&self) -> &str {
        &self.0
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

/// What a call comes to, or why it could not be made.
pub type Result<T> = std::result::Result<T, Error>;

/// The numbers `values`, finite, or an error that names `what` they are.
fn finite(what: &str, values: &[f64]) -> Result<()> {
    match values.iter().find(|v| !v.is_finite()) {
        Some(v) => Err(Error::new(format!("{what}: {v} is not a finite number"))),
        None => Ok(()),
    }
}

/// The errors of a model check, as one.
fn checked<E: std::fmt::Display>(result: std::result::Result<(), Vec<E>>) -> Result<()> {
    result.map_err(|errors| {
        let each: Vec<String> = errors.iter().map(|e| e.to_string()).collect();
        Error::new(each.join("; "))
    })
}

/// A 2D sketch held between the calls of a host (see the [crate docs](crate)).
#[derive(Debug, Clone, Default)]
pub struct Sketch {
    sketch: gcs::Sketch,
}

impl Sketch {
    /// An empty sketch.
    pub fn new() -> Self {
        Self::default()
    }

    /// The sketch of a document of [`gcs::interchange`] (checked as reading
    /// one is); a document of another family is an error.
    pub fn from_json(text: &str) -> Result<Self> {
        match Model::from_json(text).map_err(|e| Error::new(e.to_string()))? {
            Model::Sketch { sketch } => Ok(Sketch { sketch: *sketch }),
            other => Err(Error::new(format!(
                "a document of the {} family, not of a sketch",
                other.family()
            ))),
        }
    }

    /// It as a document of [`gcs::interchange`].
    pub fn to_json(&self) -> Result<String> {
        let model = Model::Sketch {
            sketch: Box::new(self.sketch.clone()),
        };
        model.to_json().map_err(|e| Error::new(e.to_string()))
    }

    /// The sketch itself.
    pub fn sketch(&self) -> &gcs::Sketch {
        &self.sketch
    }

    // ── Entities ────────────────────────────────────────────────────────────

    /// Adds a point at `(x, y)`; its id.
    pub fn add_point(&mut self, x: f64, y: f64) -> Result<EntityId> {
        finite("a point", &[x, y])?;
        Ok(self.sketch.add_point(x, y))
    }

    /// Adds a line from `(x1, y1)` to `(x2, y2)`; its id.
    pub fn add_line(&mut self, x1: f64, y1: f64, x2: f64, y2: f64) -> Result<EntityId> {
        finite("a line", &[x1, y1, x2, y2])?;
        Ok(self.sketch.add_line(x1, y1, x2, y2))
    }

    /// Adds a circle about `(cx, cy)` of radius `r`; its id.
    pub fn add_circle(&mut self, cx: f64, cy: f64, r: f64) -> Result<EntityId> {
        finite("a circle", &[cx, cy, r])?;
        Ok(self.sketch.add_circle(cx, cy, r))
    }

    /// Adds an arc about `(cx, cy)` of radius `r`, counter-clockwise from the
    /// angle `start` to `end` (radians); its id.
    pub fn add_arc(&mut self, cx: f64, cy: f64, r: f64, start: f64, end: f64) -> Result<EntityId> {
        finite("an arc", &[cx, cy, r, start, end])?;
        Ok(self.sketch.add_arc(cx, cy, r, start, end))
    }

    /// Adds an ellipse about `(cx, cy)` with the end of its major axis at
    /// `(mx, my)` and the minor radius `minor`; its id.
    pub fn add_ellipse(
        &mut self,
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
    ) -> Result<EntityId> {
        finite("an ellipse", &[cx, cy, mx, my, minor])?;
        Ok(self.sketch.add_ellipse((cx, cy), (mx, my), minor))
    }

    /// Adds a point on the curve `curve` (a line, circle, arc, ellipse,
    /// hyperbola, parabola, spline or offset), where it is nearest to
    /// `(x, y)`; its id. Its point is `{"OnCurve": id}`.
    pub fn add_contact(&mut self, curve: EntityId, x: f64, y: f64) -> Result<EntityId> {
        finite("a contact", &[x, y])?;
        let kind = self.entity(curve)?;
        if !kind.is_curve() {
            return Err(Error::new(format!(
                "entity {curve} is a {kind:?}, not a curve"
            )));
        }
        Ok(self.sketch.add_contact(curve, (x, y)))
    }

    /// Adds a variable of the value `value`, which expressions can refer to;
    /// its id.
    pub fn add_variable(&mut self, value: f64) -> Result<EntityId> {
        finite("a variable", &[value])?;
        Ok(self.sketch.add_variable(value))
    }

    /// Adds the piece of an ellipse about `(cx, cy)` with the end of its
    /// major axis at `(mx, my)` and the minor radius `minor`, from the
    /// parameter `start` counter-clockwise to `end` (see
    /// [`gcs::Sketch::add_ellipse_arc`]); its id.
    #[allow(clippy::too_many_arguments)]
    pub fn add_ellipse_arc(
        &mut self,
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
        start: f64,
        end: f64,
    ) -> Result<EntityId> {
        finite("an arc of an ellipse", &[cx, cy, mx, my, minor, start, end])?;
        Ok(self
            .sketch
            .add_ellipse_arc((cx, cy), (mx, my), minor, start, end))
    }

    /// Adds a piece of the branch of a hyperbola about `(cx, cy)` whose
    /// vertex is `(mx, my)`, with the minor radius `minor`, from the
    /// parameter `start` to `end` (see [`gcs::Sketch::add_hyperbola_arc`]);
    /// its id.
    #[allow(clippy::too_many_arguments)]
    pub fn add_hyperbola_arc(
        &mut self,
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
        start: f64,
        end: f64,
    ) -> Result<EntityId> {
        finite(
            "an arc of a hyperbola",
            &[cx, cy, mx, my, minor, start, end],
        )?;
        Ok(self
            .sketch
            .add_hyperbola_arc((cx, cy), (mx, my), minor, start, end))
    }

    /// Adds a piece of the parabola with its vertex at `(vx, vy)` and its
    /// focus at `(fx, fy)`, from the parameter `start` to `end` (see
    /// [`gcs::Sketch::add_parabola_arc`]); its id.
    pub fn add_parabola_arc(
        &mut self,
        vx: f64,
        vy: f64,
        fx: f64,
        fy: f64,
        start: f64,
        end: f64,
    ) -> Result<EntityId> {
        finite("an arc of a parabola", &[vx, vy, fx, fy, start, end])?;
        Ok(self.sketch.add_parabola_arc((vx, vy), (fx, fy), start, end))
    }

    /// Adds the B-spline of degree `degree` over the control points
    /// `points`, clamped to its first and last, its pieces equally long (see
    /// [`gcs::Sketch::add_spline`]); its id. Its control points are
    /// `{"Control": {"spline": id, "index": k}}`.
    pub fn add_spline(&mut self, degree: usize, points: &[[f64; 2]]) -> Result<EntityId> {
        finite("a spline", points.as_flattened())?;
        if degree == 0 || points.len() <= degree {
            return Err(Error::new(format!(
                "a spline of degree {degree} takes more than {degree} control points, and a \
                 degree of at least 1: there are {}",
                points.len()
            )));
        }
        Ok(self.sketch.add_spline(degree, points))
    }

    /// Adds the B-spline of degree `degree` through the points `points`, with
    /// the derivatives `derivatives` there where one is given (none, or one
    /// for each point), and a contact held at each of the points (see
    /// [`gcs::Sketch::add_spline_through`]): its id and theirs.
    pub fn add_spline_through(
        &mut self,
        degree: usize,
        points: &[[f64; 2]],
        derivatives: Option<&[Option<[f64; 2]>]>,
    ) -> Result<(EntityId, Vec<EntityId>)> {
        let points: Vec<glam::DVec2> = points.iter().map(|&p| p.into()).collect();
        let derivatives: Vec<Option<glam::DVec2>> = match derivatives {
            Some(given) => given.iter().map(|d| d.map(Into::into)).collect(),
            None => Vec::new(),
        };
        // What would make it panic is what this says is wrong.
        if let Err(why) = gcs::Spline::through(degree, &points, &derivatives) {
            return Err(Error::new(format!("the spline of degree {degree} {why}")));
        }
        Ok(self
            .sketch
            .add_spline_through(degree, &points, &derivatives))
    }

    /// Adds the closed spline of degree `degree` through `points` and back to
    /// the first, held closed and smooth there (see
    /// [`gcs::Sketch::add_closed_spline_through`]); its id and the contacts
    /// at the points.
    pub fn add_closed_spline_through(
        &mut self,
        degree: usize,
        points: &[[f64; 2]],
    ) -> Result<(EntityId, Vec<EntityId>)> {
        let points: Vec<glam::DVec2> = points.iter().map(|&p| p.into()).collect();
        // What would make it panic is what this says is wrong.
        if let Err(why) = gcs::Spline::through_closed(degree, &points) {
            return Err(Error::new(format!("the spline of degree {degree} {why}")));
        }
        Ok(self.sketch.add_closed_spline_through(degree, &points))
    }

    /// Adds a spline of degree `degree` through `points` with a handle at
    /// each, a point its derivative there is held to (see
    /// [`gcs::Sketch::add_spline_handles`]).
    pub fn add_spline_handles(
        &mut self,
        degree: usize,
        points: &[[f64; 2]],
    ) -> Result<gcs::SplineHandles> {
        let points: Vec<glam::DVec2> = points.iter().map(|&p| p.into()).collect();
        // What would make it panic is what this says is wrong.
        if let Err(why) = gcs::Spline::through_handled(degree, &points) {
            return Err(Error::new(format!("the spline of degree {degree} {why}")));
        }
        Ok(self.sketch.add_spline_handles(degree, &points))
    }

    /// Adds the curve `distance` to the left of the curve `of` all along it
    /// (see [`gcs::Sketch::add_offset_curve`]); its id.
    pub fn add_offset_curve(&mut self, of: EntityId, distance: f64) -> Result<EntityId> {
        finite("an offset", &[distance])?;
        let kind = self.entity(of)?;
        if !kind.is_curve() {
            return Err(Error::new(format!(
                "entity {of} is a {kind:?}, not a curve"
            )));
        }
        Ok(self.sketch.add_offset_curve(of, distance))
    }

    /// Draws the outline `outline` again at the distance `distance` from it
    /// and keeps it there (see [`gcs::Sketch::add_offset`]): the curves one
    /// after the other as they meet, or one by itself, each once; the
    /// distance a number or an expression of variables, to the left of the
    /// outline as it runs. The offset of each piece in turn, with the
    /// constraint that keeps it so; where two pieces meet at a corner their
    /// offsets are made to meet too.
    pub fn add_offset(
        &mut self,
        outline: &[EntityId],
        distance: gcs::Expr,
    ) -> Result<Vec<(EntityId, usize)>> {
        if outline.is_empty() {
            return Err(Error::new("an offset of no outline"));
        }
        for (k, &id) in outline.iter().enumerate() {
            let kind = self.entity(id)?;
            if !kind.is_curve() {
                return Err(Error::new(format!(
                    "entity {id} is a {kind:?}, not a curve"
                )));
            }
            if outline[..k].contains(&id) {
                return Err(Error::new(format!("entity {id} is in the outline twice")));
            }
        }
        for id in distance.variables() {
            let kind = self.entity(id)?;
            if kind != EntityKind::Variable {
                return Err(Error::new(format!(
                    "an offset of variables: entity {id} is a {kind:?}"
                )));
            }
        }
        if !distance.has_finite_values() {
            return Err(Error::new("an offset that is not finite"));
        }
        Ok(self.sketch.add_offset(outline, distance))
    }

    /// That entity `id` is one that can be copied or put in a rigid group:
    /// there, and not a contact, a variable or an offset.
    fn shape(&self, id: EntityId) -> Result<()> {
        use EntityKind::*;
        match self.entity(id)? {
            Point | Line | Circle | Arc | Ellipse | EllipseArc | HyperbolaArc | ParabolaArc
            | Spline => Ok(()),
            kind => Err(Error::new(format!(
                "entity {id} is a {kind:?}, which has no copies and is in no group"
            ))),
        }
    }

    /// Adds a copy of entity `of`, as `by` says it lies to it (see
    /// [`gcs::Sketch::add_copy`]): its id, and the constraint that keeps it
    /// so.
    pub fn add_copy(&mut self, of: EntityId, by: gcs::By) -> Result<(EntityId, usize)> {
        self.shape(of)?;
        match by {
            gcs::By::Mirror(line) => {
                let kind = self.entity(line)?;
                if kind != EntityKind::Line {
                    return Err(Error::new(format!(
                        "a mirror is a line: entity {line} is a {kind:?}"
                    )));
                }
            }
            gcs::By::Move { from, to, times } => {
                self.check_point(from)?;
                self.check_point(to)?;
                finite("how many times the way", &[times])?;
            }
            gcs::By::Turn { about, angle_rad } => {
                self.check_point(about)?;
                finite("an angle", &[angle_rad])?;
            }
        }
        Ok(self.sketch.add_copy(of, by))
    }

    /// Keeps the entities `group` as they lie to each other now (see
    /// [`gcs::Sketch::add_rigid`]); the constraint.
    pub fn add_rigid(&mut self, group: &[EntityId]) -> Result<usize> {
        if group.is_empty() {
            return Err(Error::new("a rigid group of nothing"));
        }
        for (k, &id) in group.iter().enumerate() {
            self.shape(id)?;
            if group[..k].contains(&id) {
                return Err(Error::new(format!("entity {id} is in the group twice")));
            }
        }
        Ok(self.sketch.add_rigid(group))
    }

    /// Removes entity `id` and every constraint on it; the indices of those.
    pub fn remove_entity(&mut self, id: EntityId) -> Result<Vec<usize>> {
        self.entity(id)?;
        Ok(self.sketch.remove_entity(id))
    }

    /// Holds every parameter of entity `id` where it is.
    pub fn fix_entity(&mut self, id: EntityId) -> Result<()> {
        self.entity(id)?;
        self.sketch.fix_entity(id);
        Ok(())
    }

    /// Marks an entity construction or not (see
    /// [`gcs::Sketch::set_construction`]).
    pub fn set_construction(&mut self, id: EntityId, on: bool) -> Result<()> {
        self.entity(id)?;
        self.sketch.set_construction(id, on);
        Ok(())
    }

    /// Marks an entity external, held where it is, or not (see
    /// [`gcs::Sketch::set_external`]).
    pub fn set_external(&mut self, id: EntityId, on: bool) -> Result<()> {
        self.entity(id)?;
        self.sketch.set_external(id, on);
        Ok(())
    }

    /// Where curves `a` and `b` cross, nearest `(x, y)`: a contact on each and
    /// a coincidence of the two (see [`gcs::Sketch::add_intersection`]); the
    /// two contacts and the coincidence.
    pub fn add_intersection(
        &mut self,
        a: EntityId,
        b: EntityId,
        x: f64,
        y: f64,
    ) -> Result<([EntityId; 2], usize)> {
        finite("an intersection", &[x, y])?;
        for curve in [a, b] {
            let kind = self.entity(curve)?;
            if !kind.is_curve() {
                return Err(Error::new(format!(
                    "entity {curve} is a {kind:?}, not a curve"
                )));
            }
        }
        let (_, contacts, constraint) = self.sketch.add_intersection(a, b, (x, y));
        Ok((contacts, constraint))
    }

    /// Takes out the slots of the entities and constraints that were removed
    /// and numbers what is left anew (see [`gcs::Sketch::compact`]): the new
    /// id of every old entity and constraint. A drag that is running is
    /// over.
    pub fn compact(&mut self) -> gcs::Renumbering {
        self.sketch.compact()
    }

    /// Lets every parameter of entity `id` move again (nothing, for one with
    /// none held).
    pub fn unfix_entity(&mut self, id: EntityId) -> Result<()> {
        self.entity(id)?;
        self.sketch.unfix_entity(id);
        Ok(())
    }

    /// How reluctant entity `id` is to move when something else is dragged
    /// (one by default): a positive number.
    pub fn set_entity_weight(&mut self, id: EntityId, weight: f64) -> Result<()> {
        self.entity(id)?;
        finite("a weight", &[weight])?;
        if weight <= 0.0 {
            return Err(Error::new(format!(
                "a weight of {weight}: it is to be positive"
            )));
        }
        self.sketch.set_entity_weight(id, weight);
        Ok(())
    }

    /// Names entity `id` `name` (see [`gcs::names`]): no other entity's name,
    /// kept through [`Sketch::compact`], gone with the entity.
    pub fn set_entity_name(&mut self, id: EntityId, name: &str) -> Result<()> {
        self.entity(id)?;
        let named = self.sketch.set_entity_name(id, name);
        named.map_err(|e| Error::new(format!("entity {id} cannot be named {name:?}: {e}")))
    }

    /// The name of entity `id`; none for one without a name.
    pub fn entity_name(&self, id: EntityId) -> Option<String> {
        self.sketch.names().entity(id).map(str::to_owned)
    }

    /// The entity named `name`; none if no entity is.
    pub fn entity_named(&self, name: &str) -> Option<EntityId> {
        self.sketch.names().entity_named(name)
    }

    /// Names constraint `index` `name`, as [`Sketch::set_entity_name`] an
    /// entity.
    pub fn set_constraint_name(&mut self, index: usize, name: &str) -> Result<()> {
        self.constraint_slot(index)?;
        let named = self.sketch.set_constraint_name(index, name);
        named.map_err(|e| Error::new(format!("constraint {index} cannot be named {name:?}: {e}")))
    }

    /// The name of constraint `index`; none for one without a name.
    pub fn constraint_name(&self, index: usize) -> Option<String> {
        self.sketch.names().constraint(index).map(str::to_owned)
    }

    /// The constraint named `name`; none if no constraint is.
    pub fn constraint_named(&self, name: &str) -> Option<usize> {
        self.sketch.names().constraint_named(name)
    }

    /// How many entity slots there are (the removed ones too: ids do not
    /// shift).
    pub fn entity_count(&self) -> usize {
        self.sketch.entities.len()
    }

    /// The kind of entity `id`.
    pub fn entity_kind(&self, id: EntityId) -> Result<EntityKind> {
        self.entity(id)
    }

    /// The parameters of entity `id`, as [`EntityKind`] says they are laid
    /// out.
    pub fn entity_params(&self, id: EntityId) -> Result<Vec<f64>> {
        self.entity(id)?;
        Ok(self.sketch.entity_params(id).to_vec())
    }

    /// Every parameter of the sketch, in order.
    pub fn params(&self) -> Vec<f64> {
        self.sketch.params_snapshot()
    }

    /// Where point `p` is.
    pub fn point_coords(&self, p: PointRef) -> Result<[f64; 2]> {
        self.check_point(p)?;
        Ok(self.sketch.point_coords(p).to_array())
    }

    /// Entity `id` is in the sketch and not removed; its kind.
    fn entity(&self, id: EntityId) -> Result<EntityKind> {
        let count = self.sketch.entities.len();
        let Some(e) = self.sketch.entities.get(id) else {
            return Err(Error::new(format!(
                "there is no entity {id}: there are {count}"
            )));
        };
        if self.sketch.is_entity_removed(id) {
            return Err(Error::new(format!("entity {id} has been removed")));
        }
        Ok(e.kind)
    }

    /// That `p` is a point of this sketch: of an entity that is there, not
    /// removed and of a kind that has such a point, and of a spline a
    /// control point it has.
    pub fn check_point(&self, p: PointRef) -> Result<()> {
        let id = p.entity();
        let kind = self
            .entity(id)
            .map_err(|e| Error::new(format!("{p:?}: {e}")))?;
        let kinds = p.expected_kinds();
        if !kinds.contains(&kind) {
            return Err(Error::new(format!(
                "{p:?}: entity {id} is a {kind:?}, where it needs one of {kinds:?}"
            )));
        }
        if let PointRef::Control { index, .. } = p {
            let spline = self.sketch.entities[id].spline.as_deref();
            let count = spline.map_or(0, |s| s.count());
            if index >= count {
                return Err(Error::new(format!(
                    "{p:?}: the spline has {count} control points"
                )));
            }
        }
        Ok(())
    }

    /// `p`, checked to be a point of this sketch.
    fn point_of(&self, p: PointRef) -> Result<PointRef> {
        self.check_point(p)?;
        Ok(p)
    }

    /// Point entity `id`'s point.
    pub fn point(&self, id: EntityId) -> Result<PointRef> {
        self.point_of(PointRef::Point(id))
    }

    /// Where line `id` starts.
    pub fn line_start(&self, id: EntityId) -> Result<PointRef> {
        self.point_of(PointRef::LineStart(id))
    }

    /// Where line `id` ends.
    pub fn line_end(&self, id: EntityId) -> Result<PointRef> {
        self.point_of(PointRef::LineEnd(id))
    }

    /// The centre of circle, arc, ellipse or elliptical arc `id`.
    pub fn center(&self, id: EntityId) -> Result<PointRef> {
        self.point_of(PointRef::Center(id))
    }

    /// Where arc `id` starts.
    pub fn arc_start(&self, id: EntityId) -> Result<PointRef> {
        self.point_of(PointRef::ArcStart(id))
    }

    /// Where arc `id` ends.
    pub fn arc_end(&self, id: EntityId) -> Result<PointRef> {
        self.point_of(PointRef::ArcEnd(id))
    }

    // ── Constraints ─────────────────────────────────────────────────────────

    /// Adds constraint `c` once it is checked against the sketch
    /// ([`gcs::Sketch::check_constraint`]); its index.
    pub fn add_constraint(&mut self, c: Constraint) -> Result<usize> {
        checked(self.sketch.check_constraint(&c))?;
        Ok(self.sketch.add_constraint(c))
    }

    /// How many constraint slots there are (the removed ones too: indices do
    /// not shift).
    pub fn constraint_count(&self) -> usize {
        self.sketch.constraints_len()
    }

    /// Constraint `index`.
    pub fn constraint(&self, index: usize) -> Result<Constraint> {
        self.constraint_slot(index)?;
        Ok(self.sketch.constraints()[index].clone())
    }

    /// Constraint `index` is there and not removed.
    fn constraint_slot(&self, index: usize) -> Result<()> {
        let count = self.sketch.constraints_len();
        if index >= count {
            return Err(Error::new(format!(
                "there is no constraint {index}: there are {count}"
            )));
        }
        if self.sketch.constraint_state(index) == ConstraintState::Removed {
            return Err(Error::new(format!("constraint {index} has been removed")));
        }
        Ok(())
    }

    /// Removes constraint `index` (its slot stays).
    pub fn remove_constraint(&mut self, index: usize) -> Result<()> {
        self.constraint_slot(index)?;
        self.sketch.remove_constraint(index);
        Ok(())
    }

    /// Enforces constraint `index` (`true`) or keeps it without enforcing it.
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> Result<()> {
        self.constraint_slot(index)?;
        self.sketch.set_constraint_enabled(index, enabled);
        Ok(())
    }

    /// The value of dimension `index`; none for a constraint without one.
    pub fn constraint_value(&self, index: usize) -> Result<Option<f64>> {
        self.constraint_slot(index)?;
        Ok(self.sketch.constraint_value(index))
    }

    /// Sets the value of dimension `index` to `value` (solved for by the
    /// next solve).
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> Result<()> {
        self.constraint_slot(index)?;
        finite("a value", &[value])?;
        if self.sketch.set_constraint_value(index, value) {
            Ok(())
        } else {
            Err(Error::new(format!(
                "constraint {index} has no value to set (or an expression gives it)"
            )))
        }
    }

    /// What dimension `index` measures as the geometry stands; none for a
    /// constraint without a value.
    pub fn measure(&self, index: usize) -> Result<Option<f64>> {
        self.constraint_slot(index)?;
        checked(self.sketch.validate())?;
        Ok(self.sketch.measure(index))
    }

    /// How hard constraint `index` is to be met: 0 (the default) is a
    /// constraint that is to be, a higher level one that gives way to each
    /// lower one.
    pub fn set_constraint_priority(&mut self, index: usize, level: u16) -> Result<()> {
        self.constraint_slot(index)?;
        self.sketch.set_constraint_priority(index, level);
        Ok(())
    }

    /// Makes dimension `index` a limit, what it measures to stay between
    /// `min` and `max` (an infinite end is none), or with `None` an equation
    /// again.
    pub fn set_constraint_limits(
        &mut self,
        index: usize,
        limits: Option<(f64, f64)>,
    ) -> Result<()> {
        self.constraint_slot(index)?;
        if let Some((min, max)) = limits {
            if min.is_nan() || max.is_nan() || min > max {
                return Err(Error::new(format!(
                    "limits from {min} to {max}: two numbers, the first not above the second"
                )));
            }
        }
        if self.sketch.set_constraint_limits(index, limits) {
            Ok(())
        } else {
            Err(Error::new(format!(
                "constraint {index} is no dimension to limit"
            )))
        }
    }

    // ── Solving and diagnosing ──────────────────────────────────────────────

    /// The sketch, validated.
    fn valid(&self) -> Result<&gcs::Sketch> {
        checked(self.sketch.validate())?;
        Ok(&self.sketch)
    }

    /// Solves it, with `options` or the default ones.
    pub fn solve(&mut self, options: Option<SolveOptions>) -> Result<SolveResult> {
        let options = options.unwrap_or_default();
        finite("a tolerance", &[options.tolerance])?;
        self.valid()?;
        Ok(self.sketch.solve_with(&options))
    }

    /// What is defined, free, redundant and conflicting.
    pub fn diagnose(&self) -> Result<Diagnosis> {
        Ok(self.valid()?.diagnose())
    }

    /// How each constraint and entity stands.
    pub fn status(&self) -> Result<Status> {
        Ok(self.valid()?.status())
    }

    /// The sets of constraints that conflict.
    pub fn conflicts(&self) -> Result<Vec<Conflict>> {
        Ok(self.valid()?.conflicts())
    }

    /// The degrees of freedom left.
    pub fn dof(&self) -> Result<i64> {
        Ok(self.valid()?.dof())
    }

    /// What adding `c` would come to, without adding it.
    pub fn would_add(&self, c: &Constraint) -> Result<Addition> {
        checked(self.sketch.check_constraint(c))?;
        Ok(self.valid()?.what_if().would_add(c))
    }

    /// Up to `count` other solutions of a sketch its dimensions define, the
    /// nearest first, from `tries` starts (see [`gcs::Sketch::alternatives`]).
    /// At most a thousand tries.
    pub fn alternatives(&self, count: usize, tries: usize) -> Result<Vec<gcs::Alternative>> {
        if tries > 1000 {
            return Err(Error::new(format!("{tries} tries: at most 1000")));
        }
        Ok(self.valid()?.alternatives(count, tries))
    }

    /// The sketch moved to `params` (an alternative's), as many as it has.
    pub fn set_params(&mut self, params: Vec<f64>) -> Result<()> {
        let count = self.sketch.params_snapshot().len();
        if params.len() != count {
            return Err(Error::new(format!(
                "{} parameters for {count}",
                params.len()
            )));
        }
        finite("parameters", &params)?;
        self.sketch.set_params(params);
        Ok(())
    }

    /// How every parameter follows the dimensions where the sketch stands
    /// (see [`gcs::Sketch::derivatives`]): per parameter, `(constraint,
    /// ∂p/∂v)` for each dimension it depends on, or none where it is not
    /// determined.
    pub fn derivatives(&self) -> Result<gcs::Derivatives> {
        Ok(self.valid()?.derivatives())
    }

    /// Each of `variants` (dimensions and the values to give them) solved on
    /// a copy (see [`gcs::Sketch::solve_variants`]): what each came to, and
    /// its parameters. Every constraint is to be a dimension of the sketch,
    /// every value finite.
    pub fn solve_variants(
        &self,
        variants: &[Vec<(usize, f64)>],
        options: Option<SolveOptions>,
    ) -> Result<Vec<(SolveResult, Vec<f64>)>> {
        for values in variants {
            for &(c, v) in values {
                self.constraint_slot(c)?;
                finite("a value", &[v])?;
                if self.sketch.constraint_value(c).is_none()
                    || self.sketch.constraint_expression(c).is_some()
                {
                    return Err(Error::new(format!(
                        "constraint {c} has no value to give: no dimension, or one given by an expression"
                    )));
                }
            }
        }
        let options = options.unwrap_or_default();
        finite("a tolerance", &[options.tolerance])?;
        Ok(self.valid()?.solve_variants(variants, &options))
    }

    /// The relations the drawing nearly has, as constraints to add (see
    /// [`gcs::Sketch::infer`]); the default tolerances if none.
    pub fn infer(&self, tolerances: Option<gcs::Tolerances>) -> Result<Vec<gcs::Inference>> {
        let tolerances = tolerances.unwrap_or_default();
        finite("tolerances", &[tolerances.angle_rad, tolerances.length])?;
        if tolerances.angle_rad < 0.0 || tolerances.length < 0.0 {
            return Err(Error::new("tolerances are not negative"));
        }
        Ok(self.valid()?.infer(tolerances))
    }

    /// What is wrong with the sketch, and what would mend it (see
    /// [`gcs::Sketch::advise`]).
    pub fn advise(&self) -> Result<Vec<gcs::Advice>> {
        Ok(self.valid()?.advise())
    }

    /// How each entity can still move, by id; none for a removed one (see
    /// [`gcs::Sketch::freedoms`]).
    pub fn freedoms(&self) -> Result<Vec<Option<EntityFreedom<Motion2>>>> {
        Ok(self.valid()?.freedoms())
    }

    /// How what `driven` measures changes with each dimension that drives the
    /// sketch, by its index; none where that is not determined (see
    /// [`gcs::Sketch::sensitivities`]).
    pub fn sensitivities(&self, driven: &Constraint) -> Result<Option<Vec<(usize, f64)>>> {
        checked(self.sketch.check_constraint(driven))?;
        Ok(self.valid()?.sensitivities(driven))
    }

    /// What `c` measures where the sketch stands, without adding it; none
    /// for a constraint that is no dimension.
    pub fn measure_constraint(&self, c: &Constraint) -> Result<Option<f64>> {
        checked(self.sketch.check_constraint(c))?;
        Ok(self.valid()?.measure_constraint(c))
    }

    /// Dimensions that would define the sketch fully as it stands, measured
    /// from `datum` (see [`gcs::Sketch::auto_dimensions`]).
    pub fn auto_dimensions(&self, datum: Option<PointRef>) -> Result<Vec<Constraint>> {
        if let Some(p) = datum {
            self.check_point(p)?;
        }
        Ok(self.valid()?.auto_dimensions(datum))
    }

    /// Puts constraint `index` on its other side (see [`gcs::Sketch::flip`]);
    /// none for one that has no side.
    pub fn flip(&mut self, index: usize) -> Result<Option<SolveResult>> {
        self.constraint_slot(index)?;
        self.valid()?;
        Ok(self.sketch.flip(index))
    }

    /// Puts the constraints `indices` on their other sides all together (see
    /// [`gcs::Sketch::flip_all`]); none when one of them has no side a flip
    /// reaches, or is named twice.
    pub fn flip_all(&mut self, indices: &[usize]) -> Result<Option<SolveResult>> {
        for &index in indices {
            self.constraint_slot(index)?;
        }
        self.valid()?;
        Ok(self.sketch.flip_all(indices))
    }

    /// Turns the points `a`, `b`, `c` the other way round, every constraint
    /// keeping its side (see [`gcs::Sketch::flip_turn`]); none when they run
    /// neither way round.
    pub fn flip_turn(
        &mut self,
        a: PointRef,
        b: PointRef,
        c: PointRef,
    ) -> Result<Option<SolveResult>> {
        for p in [a, b, c] {
            self.check_point(p)?;
        }
        self.valid()?;
        Ok(self.sketch.flip_turn(a, b, c))
    }

    /// Which side every constraint that has one is on, as it stands (see
    /// [`gcs::Sketch::sides`]): to put it back to with
    /// [`Sketch::restore_sides`].
    pub fn sides(&self) -> Result<Sides> {
        Ok(self.valid()?.sides())
    }

    /// Flips back every constraint that is on another side than in `sides`
    /// (see [`gcs::Sketch::restore_sides`]); none when nothing is.
    pub fn restore_sides(&mut self, sides: &Sides) -> Result<Option<SolveResult>> {
        self.valid()?;
        Ok(self.sketch.restore_sides(sides))
    }

    /// Gives dimension `index` the value of `expression`, over the variables
    /// of the sketch, or takes the one it has away (see
    /// [`gcs::Sketch::set_constraint_expression`]).
    pub fn set_constraint_expression(
        &mut self,
        index: usize,
        expression: Option<gcs::Expr>,
    ) -> Result<()> {
        self.constraint_slot(index)?;
        for id in expression.iter().flat_map(gcs::Expr::variables) {
            let kind = self.entity(id)?;
            if kind != EntityKind::Variable {
                return Err(Error::new(format!(
                    "an expression is of variables: entity {id} is a {kind:?}"
                )));
            }
        }
        if self.sketch.set_constraint_expression(index, expression) {
            Ok(())
        } else {
            Err(Error::new(format!(
                "constraint {index} has no value for an expression to give (or has limits)"
            )))
        }
    }

    /// Solves from point `p` put at `(x, y)`: the solution nearest to it
    /// (see [`gcs::Sketch::solve_near`]).
    pub fn solve_near(&mut self, p: PointRef, x: f64, y: f64) -> Result<Option<SolveResult>> {
        self.check_point(p)?;
        finite("a help point", &[x, y])?;
        self.valid()?;
        Ok(self.sketch.solve_near(p, (x, y).into()))
    }

    // ── Dragging ────────────────────────────────────────────────────────────

    /// Begins dragging the points `handles`, each a stored point (not the end
    /// of an arc, the minor end of an ellipse or a contact: drag a point
    /// coincident with one of those); with `budget`, each frame spends at
    /// most about that many Newton iterations (see [`gcs::Drag::within`]).
    pub fn begin_drag(&mut self, handles: &[PointRef], budget: Option<usize>) -> Result<Drag> {
        if handles.is_empty() {
            return Err(Error::new("a drag of no point"));
        }
        for &handle in handles {
            self.check_point(handle)?;
            if handle.stored(&self.sketch.entities).is_none() {
                return Err(Error::new(format!(
                    "{handle:?} is worked out from other points, not stored: drag a point coincident with it"
                )));
            }
        }
        self.valid()?;
        let drag = self.sketch.begin_drag(handles);
        Ok(match budget {
            Some(iterations) => drag.within(iterations),
            None => drag,
        })
    }

    /// One frame of `drag`: `cursors[i]` is where its `i`-th handle is to
    /// be.
    pub fn drag_to(&mut self, drag: &Drag, cursors: &[(f64, f64)]) -> Result<DragFrame> {
        let handles = drag.handles().len();
        if cursors.len() != handles {
            return Err(Error::new(format!(
                "{} cursors for {handles} handles: one each",
                cursors.len()
            )));
        }
        let flat: Vec<f64> = cursors.iter().flat_map(|&(x, y)| [x, y]).collect();
        finite("a cursor", &flat)?;
        for &handle in drag.handles() {
            self.check_point(handle)?;
        }
        self.valid()?;
        Ok(self.sketch.drag_to(drag, cursors))
    }

    /// Ends `drag` with a solve of the whole sketch.
    pub fn end_drag(&mut self, drag: Drag) -> Result<SolveResult> {
        self.valid()?;
        Ok(self.sketch.end_drag(drag))
    }

    // ── Edits and queries by name ───────────────────────────────────────────

    /// Makes `edit`, an edit as a request of the family `sketch` takes it
    /// (`{"edit": "add_spline_through", "points": [[0, 0], [1, 2], [3, 1]]}`):
    /// what it came to. What the typed calls do not have (splines, offsets,
    /// copies, rigid groups, expressions, inference, …) is among them. An edit
    /// that cannot be made makes nothing.
    pub fn edit(&mut self, edit: serde_json::Value) -> Result<serde_json::Value> {
        agent::edit_sketch(self, edit)
    }

    /// The answer to `query`, a query as a request of the family `sketch`
    /// asks it (`{"query": "advise"}`).
    pub fn query(&self, query: serde_json::Value) -> Result<serde_json::Value> {
        agent::query_sketch(self, query)
    }
}
