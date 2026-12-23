//! The edits and the queries of a 2D sketch (`"family": "sketch"`).

use serde::Deserialize;
use serde_json::{json, Value};

use gcs::interchange::Model;
use gcs::{Constraint, ConstraintState, EntityId, PointRef, SolveOptions};

use super::{other_family, read_error, resolved, standing, unstanding, Agent, Calls, Ref};
use crate::{finite, Error, Result, Sketch};

/// An edit of a 2D sketch. Where it takes an entity or a constraint, its
/// number or its name will do; in a constraint or a point every text is the
/// name of an entity.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "edit", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Edit {
    /// Add a point at (x, y).
    AddPoint {
        x: f64,
        y: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a line from (x1, y1) to (x2, y2).
    AddLine {
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a circle about (cx, cy) of radius r.
    AddCircle {
        cx: f64,
        cy: f64,
        r: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add an arc about (cx, cy) of radius r, counter-clockwise from the
    /// angle start to the angle end, in radians.
    AddArc {
        cx: f64,
        cy: f64,
        r: f64,
        start: f64,
        end: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add an ellipse about (cx, cy) whose major axis ends at (mx, my), with
    /// the minor radius `minor`.
    AddEllipse {
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a point that stays on a curve (a circle, an arc, an ellipse, a
    /// hyperbola, a parabola), where it is nearest to (x, y): its point is
    /// `{"OnCurve": <its name>}`, for a tangency at it or a dimension to it.
    AddContact {
        /// The curve.
        curve: Ref,
        x: f64,
        y: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a variable of the value `value`.
    AddVariable {
        value: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add the piece of an ellipse about (cx, cy), its major axis ending at
    /// (mx, my), its minor radius `minor`, from the parameter `start`
    /// counter-clockwise to `end` (measured from the major end, in radians).
    AddEllipseArc {
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
        start: f64,
        end: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a piece of one branch of a hyperbola about (cx, cy), the vertex of
    /// that branch at (mx, my), its minor radius `minor`, from the parameter
    /// `start` to `end`, the larger (0 is the vertex; the point at `t` is
    /// `c + cosh t·(m − c) + minor·sinh t·v`, `v` a quarter turn
    /// counter-clockwise from the way to the vertex). Its vertex is
    /// `{"MajorEnd": …}`, its focus `{"Focus": …}`.
    AddHyperbolaArc {
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
        start: f64,
        end: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a piece of the parabola with its vertex at (vx, vy) and its focus
    /// at (fx, fy), from the parameter `start` to `end`, the larger (the
    /// point at `t` is `v + t²·d + 2t·d⊥`, `d` from the vertex to the focus:
    /// 0 is the vertex, ±1 level with the focus). Its points are
    /// `{"Vertex": …}` and `{"Focus": …}`.
    AddParabolaArc {
        vx: f64,
        vy: f64,
        fx: f64,
        fy: f64,
        start: f64,
        end: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a B-spline of degree `degree` over the control points `points`
    /// ([x, y] each, more than the degree), through the first and the last.
    /// A control point of it is `{"Control": {"spline": <its name>, "index":
    /// k}}`; its ends `{"SplineStart": …}` and `{"SplineEnd": …}`.
    AddSpline {
        degree: usize,
        points: Vec<[f64; 2]>,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add the B-spline of degree `degree` through the points `points`, with
    /// the derivative given at each point where one is (`derivatives`: none,
    /// or one for each point, null where there is none), and a contact held
    /// at each point: to move a point, set where its contact is.
    AddSplineThrough {
        degree: usize,
        points: Vec<[f64; 2]>,
        derivatives: Option<Vec<Option<[f64; 2]>>>,
        /// Closed: through the points and back to the first, as smooth where
        /// it closes as anywhere else and held so (no derivatives given).
        closed: Option<bool>,
        /// A name for it, its own in the sketch.
        name: Option<String>,
        /// Names for the contacts, one for each point.
        point_names: Option<Vec<String>>,
    },
    /// Add a spline of degree `degree` (two or more) through the points
    /// `points`, with a handle at each: a point the curve's derivative there
    /// is held to (`DerivativeAt`, whose value is the rate), so that a handle
    /// moved, given a length or an angle bends the curve there. Its points
    /// are contacts held where they are along it; what holds them, and the
    /// handles, is up to the edits that follow.
    AddSplineHandles {
        degree: usize,
        points: Vec<[f64; 2]>,
        /// A name for it, its own in the sketch.
        name: Option<String>,
        /// Names for the contacts at the points, one for each.
        point_names: Option<Vec<String>>,
        /// Names for the handles, one for each point.
        handle_names: Option<Vec<String>>,
    },
    /// Add the curve `distance` to the left of the curve `of` all along it
    /// (to the right, below 0): it goes with that curve.
    AddOffsetCurve {
        of: Ref,
        distance: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Draw the outline `outline` again `distance` to the left of it (to the
    /// right, below 0) and keep it there: the curves one after the other as
    /// they meet (closed if the last meets the first), or one by itself. Where
    /// it goes on smoothly the offset does too; at a corner the pieces go on
    /// to where they meet, and are coincident there. The distance is a number,
    /// or an expression of variables by name (`{"Variable": "wall"}`), so that
    /// one variable moves all of it. Answers with the offset of each piece in
    /// turn and the constraint (an `Offset`) that keeps it.
    AddOffset {
        outline: Vec<Ref>,
        #[cfg_attr(feature = "schema", schemars(with = "serde_json::Value"))]
        distance: Value,
        /// Names for the offsets, one for each piece.
        names: Option<Vec<String>>,
        /// Names for their constraints, one for each piece.
        constraint_names: Option<Vec<String>>,
    },
    /// Add a copy of the entity `of` that lies to it as `by` says, and the
    /// constraint that keeps it so: `{"Mirror": "axis"}`, `{"Move": {"from":
    /// {"Point": "a"}, "to": {"Point": "b"}, "times": 2}}`, `{"Turn":
    /// {"about": {"Point": "o"}, "angle_rad": 1.0472}}` (the angle is the
    /// constraint's value).
    AddCopy {
        of: Ref,
        by: Value,
        /// A name for the copy, its own in the sketch.
        name: Option<String>,
        /// A name for the constraint, its own among the constraints.
        constraint_name: Option<String>,
    },
    /// Keep the entities `group` as they lie to each other now: they move as
    /// one from here on.
    AddRigid {
        group: Vec<Ref>,
        /// A name for the constraint, its own among the constraints.
        name: Option<String>,
    },
    /// Give a dimension the value of an expression over the variables, or
    /// none to take its expression away: `{"Variable": "width"}`,
    /// `{"Number": 2}`, `{"Combine": ["Multiply", {"Number": 2}, {"Variable":
    /// "width"}]}`, `{"Apply": ["Sqrt", …]}` (every form is in the schema
    /// of a document).
    SetExpression {
        constraint: Ref,
        expression: Option<Value>,
    },
    /// Add a constraint: `{"Horizontal": "base"}`, `{"Coincident": [{"LineEnd":
    /// "base"}, {"LineStart": "side"}]}`, `{"LineLength": {"line": "base",
    /// "length": 40}}`, `{"Fixed": {"point": {"Point": "p"}, "x": 0, "y": 0}}`,
    /// `{"PointDistance": {"p1": {"Point": "p"}, "p2": {"Point": "q"},
    /// "distance": 5}}`, `{"Tangent": {"circle": "c", "line": "base"}}`, two
    /// lines 3 apart, the second to the left of the first `{"Offset": {"of":
    /// "base", "is": "rail", "distance": 3}}`; every kind there is is in the
    /// schema of a document.
    Constrain {
        /// The constraint, its entities by name or number.
        constraint: Value,
        /// A name for it, its own among the constraints of the sketch.
        name: Option<String>,
    },
    /// Remove an entity and every constraint on it.
    RemoveEntity { entity: Ref },
    /// Remove a constraint.
    RemoveConstraint { constraint: Ref },
    /// Set the value a dimension drives (a length, a distance, an angle in
    /// radians); the geometry follows at the next solve.
    SetValue { constraint: Ref, value: f64 },
    /// Enforce a constraint (true), or keep it only to measure (false).
    Enable { constraint: Ref, enabled: bool },
    /// Make a dimension soft: it gives way to those of a lower level (0, the
    /// default, is hard).
    SetPriority { constraint: Ref, level: u16 },
    /// Let a dimension be anywhere from min to max (none for no end); both
    /// none takes the limits away.
    SetLimits {
        constraint: Ref,
        min: Option<f64>,
        max: Option<f64>,
    },
    /// Hold every parameter of an entity where it is.
    Fix { entity: Ref },
    /// Let every parameter of an entity move again.
    Unfix { entity: Ref },
    /// Mark an entity construction (`on`, the default) or not: drawn to help,
    /// no part of what the sketch makes. It is solved as any other.
    Construction { entity: Ref, on: Option<bool> },
    /// Mark an entity external (`on`, the default) or not: the host's
    /// geometry brought in to be referred to, held where it is; marked back,
    /// it is let go.
    External { entity: Ref, on: Option<bool> },
    /// Where two curves `a` and `b` cross, the crossing nearest `(x, y)`: a
    /// contact on each, held together. The answer has the point
    /// (`{"OnCurve": …}`, the first contact, named `name`), the two contacts and
    /// the constraint that holds them together.
    Intersect {
        a: Ref,
        b: Ref,
        x: f64,
        y: f64,
        /// A name for the point (the first contact).
        name: Option<String>,
    },
    /// How reluctant an entity is to move when another is dragged (1 by
    /// default).
    SetWeight { entity: Ref, weight: f64 },
    /// Name an entity (or give it another name).
    NameEntity { entity: Ref, name: String },
    /// Name a constraint (or give it another name).
    NameConstraint { constraint: Ref, name: String },
    /// Solve the sketch, from where it stands.
    Solve {
        /// The options of the solve; the defaults if none.
        options: Option<SolveOptions>,
        /// How long it may take, in seconds: past that it stops, `Interrupted`,
        /// what it had not solved put back. No limit if none.
        seconds: Option<f64>,
    },
    /// Put a constraint on its other side (a tangency, an angle, a side of a
    /// line) and solve.
    Flip { constraint: Ref },
    /// Put several constraints on their other sides all together and solve:
    /// what cannot be flipped one at a time can be together.
    FlipAll { constraints: Vec<Ref> },
    /// Turn the points a, b, c the other way round (c to the other side of the
    /// line through a and b), every constraint keeping its side: a linkage
    /// put together the other way, say.
    FlipTurn { a: Value, b: Value, c: Value },
    /// Flip back every constraint that is on another side than in `sides`
    /// (what the query `sides` gave), and solve.
    RestoreSides { sides: gcs::Sides },
    /// Drag points of the sketch the way a user drags them, frame by frame:
    /// the constraints kept, each handle as near its cursor as they let it, no
    /// frame turning the sketch over onto another branch; then a solve of the
    /// whole sketch, a weak dimension (one of a priority above zero) taking
    /// what it measures. The answer has what each frame did (`reached`,
    /// `tracking_error`, `status`, …) and the solve's `outcome`; the same
    /// request comes out the same every time.
    Drag {
        /// The points: `{"Point": "p"}`, `{"LineEnd": "base"}`, `{"Center":
        /// "c"}` (stored ones: an arc's end is worked out from its centre).
        handles: Vec<Value>,
        /// Where each handle is to be, frame after frame: a list of `[x, y]`
        /// per frame, one for each handle in turn.
        frames: Vec<Vec<[f64; 2]>>,
        /// How many iterations a frame may take; no limit if none.
        budget: Option<usize>,
    },
    /// Solve for the solution nearest to `point` put at (x, y).
    SolveNear {
        /// A point: `{"Point": "p"}`, `{"LineEnd": "base"}`, `{"Center": "c"}`.
        point: Value,
        x: f64,
        y: f64,
    },
    /// Take out what was removed and number the rest anew (names stay).
    Compact,
    /// Move the sketch to another of its solutions: the one numbered `index`
    /// (from 0) of those the query `alternatives` gives with the same `count`
    /// and `tries` (the same every time).
    TakeAlternative {
        index: usize,
        count: Option<usize>,
        tries: Option<usize>,
    },
    /// Add the relations the drawing nearly has (points nearly in one place,
    /// lines nearly level, upright, parallel or square, a circle nearly
    /// touching a line, ...): those as confident as `min_confidence` or more
    /// (0 to 1; all, if none). Each is a constraint of its own, to take out by
    /// itself if it is not meant; the query `infer` shows them first.
    Infer {
        /// How near the drawing has to come; the defaults (one degree, and one
        /// hundredth of the size of what is related) if none.
        tolerances: Option<gcs::Tolerances>,
        min_confidence: Option<f64>,
    },
}

/// A question about a 2D sketch.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "query", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Query {
    /// Every entity (its kind and parameters) and every constraint (what it
    /// is, its state, its value).
    Describe,
    /// The degrees of freedom left.
    Dof,
    /// Degrees of freedom, and the constraints that are redundant, that
    /// conflict, and that depend on each other.
    Diagnose,
    /// How each entity (well-, under-, over-defined) and each constraint (met,
    /// redundant, conflicting, …) stands.
    Status,
    /// The sets of constraints that cannot all hold, each with the one to take
    /// out.
    Conflicts,
    /// How each entity that is not fully defined can still move.
    Freedoms,
    /// Other solutions of a sketch its dimensions define (no freedom left),
    /// the nearest first: the other ways it goes together, a figure turned
    /// over. Each with how far it is, and its entities' parameters. None for a
    /// sketch that can still move.
    Alternatives {
        /// How many at most: 8 if none.
        count: Option<usize>,
        /// How many starts to look from: 32 if none (at most 1000).
        tries: Option<usize>,
    },
    /// How each entity's parameters follow the dimensions, where the sketch
    /// stands: per parameter, how far it moves per unit change of each
    /// dimension it depends on, or none where it is not determined (it can
    /// move with no dimension changing).
    Derivatives,
    /// Which side every constraint that has one is on, as it stands: to keep,
    /// and to put the sketch back to with the edit `restore_sides`.
    Sides,
    /// The relations the drawing nearly has, as constraints that could be
    /// added all at once, the most confident first (see the edit `infer`).
    Infer {
        /// How near the drawing has to come; the defaults if none.
        tolerances: Option<gcs::Tolerances>,
    },
    /// What is wrong with the sketch, and what would mend it: each conflict,
    /// with the value each of its dimensions would mend it at and the
    /// constraints that could go; each redundant constraint; the dimensions
    /// that would define a sketch that can still move. Each fix is an edit as
    /// `edit_sketch` takes it.
    Advise,
    /// What adding a constraint would do (independent, redundant, conflicting),
    /// without adding it.
    WouldAdd {
        /// The constraint, as `constrain` takes it.
        constraint: Value,
    },
    /// What a constraint of the sketch (its name or number) or a dimension not
    /// added (a constraint, with any value) measures where the sketch stands.
    Measure {
        /// A name, a number, or a constraint.
        constraint: Value,
    },
    /// How fast what `of` measures changes with each dimension that drives the
    /// sketch; none where that is not determined.
    Sensitivities {
        /// A dimension not added (a constraint, with any value).
        of: Value,
    },
    /// Dimensions that would define the sketch fully as it stands, from a
    /// datum point.
    AutoDimensions {
        /// The point to measure from; the first held point, if none.
        datum: Option<Value>,
    },
    /// What the model comes to, solved on a copy from where it stands and
    /// diagnosed there: whether it converged and how the solve ended, the
    /// freedoms left, how many constraints are redundant and how many
    /// conflict, whether it is fully defined; and, of a 2D sketch against a
    /// `reference` (a model as an answer gives one), how like it it is by the
    /// names of the entities they share. What a reward for what writes
    /// models is made of; the model is not touched.
    Evaluate {
        /// The model to compare with.
        reference: Option<Value>,
        /// The options of the solves; the defaults if none.
        options: Option<gcs::SolveOptions>,
    },
    /// Each of `variants` — dimensions and drives (names or numbers) and the
    /// values to give them — solved on a copy from where the model stands
    /// (side by side where the build has threads): for each, how its solve
    /// ended and, with `geometry`, where everything is then. The model is not
    /// touched. At most 1000.
    Variants {
        /// The variants, each a list of `{"constraint": …, "value": …}`.
        variants: Vec<Vec<super::Setting>>,
        /// The options of the solves; the defaults if none.
        options: Option<gcs::SolveOptions>,
        /// Whether each answer has where everything is: no if none.
        geometry: Option<bool>,
    },
}

impl Calls for Sketch {
    fn entity_ref(&self, id: EntityId) -> Value {
        self.entity_name(id).map_or_else(|| id.into(), Value::from)
    }

    fn constraint_ref(&self, index: usize) -> Value {
        self.constraint_name(index)
            .map_or_else(|| index.into(), Value::from)
    }

    fn is_constraint_removed(&self, index: usize) -> bool {
        self.sketch.constraint_state(index) == ConstraintState::Removed
    }
}

impl Sketch {
    pub(super) fn entity_of(&self, r: &Ref) -> Result<EntityId> {
        r.number("entity", |name| self.entity_named(name))
    }

    pub(super) fn constraint_of(&self, r: &Ref) -> Result<usize> {
        r.number("constraint", |name| self.constraint_named(name))
    }

    /// `value` with each text in it the entity of that name.
    pub(super) fn resolved(&self, value: Value) -> Result<Value> {
        resolved(value, &|name| self.entity_of(&Ref::Name(name.to_owned())))
    }

    /// The constraint `value` stands for, its entities by number or by name.
    fn constraint_from(&self, value: Value) -> Result<Constraint> {
        serde_json::from_value(self.resolved(value)?).map_err(read_error)
    }

    fn point_from(&self, value: Value) -> Result<PointRef> {
        serde_json::from_value(self.resolved(value)?).map_err(read_error)
    }

    /// The expression `value` stands for, its variables by number or by name.
    fn expression_from(&self, value: Value) -> Result<gcs::Expr> {
        super::expression_from(value, &|name| self.entity_of(&Ref::Name(name)))
    }

    /// Expression `e` written out, each variable in it called as an answer
    /// calls it.
    fn expression_named(&self, e: &gcs::Expr) -> Value {
        super::expression_named(e, &|id| self.entity_ref(id))
    }

    /// Constraint `c` written out, each entity in it called as an answer
    /// calls it.
    pub(super) fn named(&self, c: &Constraint) -> Value {
        let mut standing_in = c.clone();
        standing_in.renumber(&mut standing);
        let written = serde_json::to_value(&standing_in).expect("a constraint is JSON");
        unstanding(written, &|id| self.entity_ref(id))
    }

    /// Names what was just added `name`, if it is given one, and says what
    /// it is called.
    fn added_entity(&mut self, id: EntityId, name: Option<String>) -> Result<Value> {
        if let Some(name) = name {
            self.set_entity_name(id, &name)?;
        }
        Ok(json!({ "entity": self.entity_ref(id) }))
    }
}

impl Agent for Sketch {
    type Edit = Edit;
    type Query = Query;

    fn empty() -> Self {
        Sketch::new()
    }

    fn read(model: Model) -> Result<Self> {
        match model {
            Model::Sketch { sketch } => Ok(Sketch { sketch: *sketch }),
            other => Err(other_family(&other, "sketch")),
        }
    }

    fn write(&self) -> Model {
        Model::Sketch {
            sketch: Box::new(self.sketch.clone()),
        }
    }

    fn make(&mut self, edit: Edit) -> Result<Value> {
        let done = json!({});
        Ok(match edit {
            Edit::AddPoint { x, y, name } => {
                let id = self.add_point(x, y)?;
                self.added_entity(id, name)?
            }
            Edit::AddLine {
                x1,
                y1,
                x2,
                y2,
                name,
            } => {
                let id = self.add_line(x1, y1, x2, y2)?;
                self.added_entity(id, name)?
            }
            Edit::AddCircle { cx, cy, r, name } => {
                let id = self.add_circle(cx, cy, r)?;
                self.added_entity(id, name)?
            }
            Edit::AddArc {
                cx,
                cy,
                r,
                start,
                end,
                name,
            } => {
                let id = self.add_arc(cx, cy, r, start, end)?;
                self.added_entity(id, name)?
            }
            Edit::AddEllipse {
                cx,
                cy,
                mx,
                my,
                minor,
                name,
            } => {
                let id = self.add_ellipse(cx, cy, mx, my, minor)?;
                self.added_entity(id, name)?
            }
            Edit::AddContact { curve, x, y, name } => {
                let curve = self.entity_of(&curve)?;
                let id = self.add_contact(curve, x, y)?;
                self.added_entity(id, name)?
            }
            Edit::AddVariable { value, name } => {
                let id = self.add_variable(value)?;
                self.added_entity(id, name)?
            }
            Edit::AddEllipseArc {
                cx,
                cy,
                mx,
                my,
                minor,
                start,
                end,
                name,
            } => {
                let id = self.add_ellipse_arc(cx, cy, mx, my, minor, start, end)?;
                self.added_entity(id, name)?
            }
            Edit::AddHyperbolaArc {
                cx,
                cy,
                mx,
                my,
                minor,
                start,
                end,
                name,
            } => {
                let id = self.add_hyperbola_arc(cx, cy, mx, my, minor, start, end)?;
                self.added_entity(id, name)?
            }
            Edit::AddParabolaArc {
                vx,
                vy,
                fx,
                fy,
                start,
                end,
                name,
            } => {
                let id = self.add_parabola_arc(vx, vy, fx, fy, start, end)?;
                self.added_entity(id, name)?
            }
            Edit::AddSpline {
                degree,
                points,
                name,
            } => {
                let id = self.add_spline(degree, &points)?;
                self.added_entity(id, name)?
            }
            Edit::AddSplineThrough {
                degree,
                points,
                derivatives,
                closed,
                name,
                point_names,
            } => {
                if let Some(names) = &point_names {
                    if names.len() != points.len() {
                        return Err(Error::new(format!(
                            "{} names for {} points",
                            names.len(),
                            points.len()
                        )));
                    }
                }
                let (id, fits) = if closed == Some(true) {
                    if derivatives.is_some() {
                        return Err(Error::new(
                            "a closed spline through points is given no derivatives",
                        ));
                    }
                    self.add_closed_spline_through(degree, &points)?
                } else {
                    self.add_spline_through(degree, &points, derivatives.as_deref())?
                };
                let mut added = self.added_entity(id, name)?;
                for (k, name) in point_names.into_iter().flatten().enumerate() {
                    self.set_entity_name(fits[k], &name)?;
                }
                let fits: Vec<Value> = fits.iter().map(|&f| self.entity_ref(f)).collect();
                added["points"] = fits.into();
                added
            }
            Edit::AddSplineHandles {
                degree,
                points,
                name,
                point_names,
                handle_names,
            } => {
                for names in [&point_names, &handle_names].into_iter().flatten() {
                    if names.len() != points.len() {
                        return Err(Error::new(format!(
                            "{} names for {} points",
                            names.len(),
                            points.len()
                        )));
                    }
                }
                let made = self.add_spline_handles(degree, &points)?;
                let mut added = self.added_entity(made.spline, name)?;
                for (ids, names) in [(&made.points, point_names), (&made.handles, handle_names)] {
                    for (&id, name) in ids.iter().zip(names.into_iter().flatten()) {
                        self.set_entity_name(id, &name)?;
                    }
                }
                let call = |ids: &[EntityId]| -> Vec<Value> {
                    ids.iter().map(|&id| self.entity_ref(id)).collect()
                };
                added["points"] = call(&made.points).into();
                added["handles"] = call(&made.handles).into();
                let constraints: Vec<Value> = (made.derivatives.iter())
                    .map(|&c| self.constraint_ref(c))
                    .collect();
                added["constraints"] = constraints.into();
                added
            }
            Edit::AddOffset {
                outline,
                distance,
                names,
                constraint_names,
            } => {
                let outline =
                    (outline.iter().map(|r| self.entity_of(r))).collect::<Result<Vec<_>>>()?;
                for (what, given) in [("names", &names), ("constraint names", &constraint_names)] {
                    if let Some(given) = given.as_ref().filter(|g| g.len() != outline.len()) {
                        return Err(Error::new(format!(
                            "{} {what} for {} pieces: one each",
                            given.len(),
                            outline.len()
                        )));
                    }
                }
                let distance = match distance {
                    Value::Number(n) => gcs::Expr::Number(n.as_f64().unwrap_or(f64::NAN)),
                    other => self.expression_from(other)?,
                };
                let made = self.add_offset(&outline, distance)?;
                for (k, &(id, c)) in made.iter().enumerate() {
                    if let Some(name) = names.as_ref().map(|n| &n[k]) {
                        self.set_entity_name(id, name)?;
                    }
                    if let Some(name) = constraint_names.as_ref().map(|n| &n[k]) {
                        self.set_constraint_name(c, name)?;
                    }
                }
                let entities: Vec<Value> =
                    made.iter().map(|&(id, _)| self.entity_ref(id)).collect();
                let constraints: Vec<Value> =
                    made.iter().map(|&(_, c)| self.constraint_ref(c)).collect();
                json!({ "entities": entities, "constraints": constraints })
            }
            Edit::AddOffsetCurve { of, distance, name } => {
                let of = self.entity_of(&of)?;
                let id = self.add_offset_curve(of, distance)?;
                self.added_entity(id, name)?
            }
            Edit::AddCopy {
                of,
                by,
                name,
                constraint_name,
            } => {
                let of = self.entity_of(&of)?;
                let by: gcs::By = serde_json::from_value(self.resolved(by)?).map_err(read_error)?;
                let (id, index) = self.add_copy(of, by)?;
                let mut added = self.added_entity(id, name)?;
                if let Some(name) = constraint_name {
                    self.set_constraint_name(index, &name)?;
                }
                added["constraint"] = self.constraint_ref(index);
                added
            }
            Edit::AddRigid { group, name } => {
                let group =
                    (group.iter().map(|r| self.entity_of(r))).collect::<Result<Vec<_>>>()?;
                let index = self.add_rigid(&group)?;
                if let Some(name) = name {
                    self.set_constraint_name(index, &name)?;
                }
                json!({ "constraint": self.constraint_ref(index) })
            }
            Edit::SetExpression {
                constraint,
                expression,
            } => {
                let index = self.constraint_of(&constraint)?;
                let expression = match expression {
                    Some(e) => Some(self.expression_from(e)?),
                    None => None,
                };
                self.set_constraint_expression(index, expression)?;
                done
            }
            Edit::Constrain { constraint, name } => {
                let c = self.constraint_from(constraint)?;
                let index = self.add_constraint(c)?;
                if let Some(name) = name {
                    self.set_constraint_name(index, &name)?;
                }
                json!({ "constraint": self.constraint_ref(index) })
            }
            Edit::RemoveEntity { entity } => {
                let id = self.entity_of(&entity)?;
                // What goes is called as it was before it went.
                let before = self.clone();
                let removed = self.remove_entity(id)?;
                json!({ "removed": before.constraint_refs(&removed) })
            }
            Edit::RemoveConstraint { constraint } => {
                let index = self.constraint_of(&constraint)?;
                self.remove_constraint(index)?;
                done
            }
            Edit::SetValue { constraint, value } => {
                let index = self.constraint_of(&constraint)?;
                self.set_constraint_value(index, value)?;
                done
            }
            Edit::Enable {
                constraint,
                enabled,
            } => {
                let index = self.constraint_of(&constraint)?;
                self.set_constraint_enabled(index, enabled)?;
                done
            }
            Edit::SetPriority { constraint, level } => {
                let index = self.constraint_of(&constraint)?;
                self.set_constraint_priority(index, level)?;
                done
            }
            Edit::SetLimits {
                constraint,
                min,
                max,
            } => {
                let index = self.constraint_of(&constraint)?;
                let limits = match (min, max) {
                    (None, None) => None,
                    (min, max) => Some((
                        min.unwrap_or(f64::NEG_INFINITY),
                        max.unwrap_or(f64::INFINITY),
                    )),
                };
                self.set_constraint_limits(index, limits)?;
                done
            }
            Edit::Fix { entity } => {
                self.fix_entity(self.entity_of(&entity)?)?;
                done
            }
            Edit::Unfix { entity } => {
                self.unfix_entity(self.entity_of(&entity)?)?;
                done
            }
            Edit::Construction { entity, on } => {
                self.set_construction(self.entity_of(&entity)?, on.unwrap_or(true))?;
                done
            }
            Edit::External { entity, on } => {
                self.set_external(self.entity_of(&entity)?, on.unwrap_or(true))?;
                done
            }
            Edit::Intersect { a, b, x, y, name } => {
                let (a, b) = (self.entity_of(&a)?, self.entity_of(&b)?);
                let ([first, second], constraint) = self.add_intersection(a, b, x, y)?;
                let named = self.added_entity(first, name)?;
                json!({
                    "point": { "OnCurve": named["entity"] },
                    "contacts": [named["entity"], self.entity_ref(second)],
                    "constraint": self.constraint_ref(constraint),
                })
            }
            Edit::SetWeight { entity, weight } => {
                self.set_entity_weight(self.entity_of(&entity)?, weight)?;
                done
            }
            Edit::NameEntity { entity, name } => {
                self.set_entity_name(self.entity_of(&entity)?, &name)?;
                done
            }
            Edit::NameConstraint { constraint, name } => {
                self.set_constraint_name(self.constraint_of(&constraint)?, &name)?;
                done
            }
            Edit::Solve { options, seconds } => {
                let mut options = options.unwrap_or_default();
                if let Some(stop) = super::stop_after(seconds)? {
                    options.stop = stop;
                }
                json!({ "outcome": self.solve(Some(options))? })
            }
            Edit::Flip { constraint } => {
                let index = self.constraint_of(&constraint)?;
                json!({ "outcome": self.flip(index)? })
            }
            Edit::FlipAll { constraints } => {
                let indices = (constraints.iter().map(|r| self.constraint_of(r)))
                    .collect::<Result<Vec<_>>>()?;
                json!({ "outcome": self.flip_all(&indices)? })
            }
            Edit::FlipTurn { a, b, c } => {
                let (a, b, c) = (
                    self.point_from(a)?,
                    self.point_from(b)?,
                    self.point_from(c)?,
                );
                json!({ "outcome": self.flip_turn(a, b, c)? })
            }
            Edit::RestoreSides { sides } => json!({ "outcome": self.restore_sides(&sides)? }),
            Edit::SolveNear { point, x, y } => {
                let point = self.point_from(point)?;
                json!({ "outcome": self.solve_near(point, x, y)? })
            }
            Edit::Drag {
                handles,
                frames,
                budget,
            } => {
                let handles = (handles.into_iter().map(|h| self.point_from(h)))
                    .collect::<Result<Vec<_>>>()?;
                // Every frame is checked before any is made.
                for (k, frame) in frames.iter().enumerate() {
                    if frame.len() != handles.len() {
                        return Err(Error::new(format!(
                            "frame {k} has {} cursors for {} handles: one each",
                            frame.len(),
                            handles.len()
                        )));
                    }
                    finite("a cursor", frame.as_flattened())?;
                }
                let drag = self.begin_drag(&handles, budget)?;
                let mut made = Vec::with_capacity(frames.len());
                for frame in &frames {
                    let cursors: Vec<(f64, f64)> = frame.iter().map(|&[x, y]| (x, y)).collect();
                    made.push(self.drag_to(&drag, &cursors)?);
                }
                json!({ "frames": made, "outcome": self.end_drag(drag)? })
            }
            Edit::Compact => json!({ "renumbering": self.compact() }),
            Edit::TakeAlternative {
                index,
                count,
                tries,
            } => {
                let (count, tries) = super::asked_alternatives(count, tries)?;
                let found = self.alternatives(count, tries)?;
                let Some(taken) = found.into_iter().nth(index) else {
                    return Err(Error::new(format!("there is no alternative {index}")));
                };
                self.set_params(taken.params)?;
                json!({ "distance": taken.distance })
            }
            Edit::Infer {
                tolerances,
                min_confidence,
            } => {
                let least = min_confidence.unwrap_or(0.0);
                let mut added = Vec::new();
                for i in self.infer(tolerances)? {
                    if i.confidence >= least {
                        let index = self.add_constraint(i.constraint)?;
                        added.push(json!({
                            "constraint": self.constraint_ref(index),
                            "is": self.named(&self.sketch().constraints()[index]),
                            "confidence": i.confidence,
                        }));
                    }
                }
                json!({ "added": added })
            }
        })
    }

    fn ask(&self, query: Query) -> Result<Value> {
        Ok(match query {
            Query::Evaluate { reference, options } => {
                super::evaluated(&self.write(), reference, options)?
            }
            Query::Variants {
                variants,
                options,
                geometry,
            } => {
                let slot = |c: Value| {
                    let r: Ref = serde_json::from_value(c).map_err(read_error)?;
                    self.constraint_of(&r)
                };
                let variants = super::variants_of(variants, &slot)?;
                let options = super::solve_options(options)?;
                let solved = self.solve_variants(&variants, Some(options))?;
                let sk = self.sketch();
                let each = solved.into_iter().map(|(outcome, params)| {
                    let mut d = json!({ "outcome": outcome });
                    if geometry == Some(true) {
                        let entities: Vec<Value> = (0..sk.entities.len())
                            .filter(|&id| !sk.is_entity_removed(id))
                            .map(|id| {
                                let e = &sk.entities[id];
                                let range = e.param_start..e.param_start + e.param_count();
                                json!({ "entity": self.entity_ref(id), "params": params[range] })
                            })
                            .collect();
                        d["entities"] = entities.into();
                    }
                    d
                });
                Value::Array(each.collect())
            }
            Query::Describe => self.describe()?,
            Query::Dof => self.dof()?.into(),
            Query::Diagnose => super::diagnosis(&self.diagnose()?, self),
            Query::Status => super::status(&self.status()?, self),
            Query::Conflicts => super::conflicts(&self.conflicts()?, self),
            Query::Freedoms => super::freedoms(self.freedoms()?, self),
            Query::Advise => super::advice(
                &self.advise()?,
                &self.diagnose()?.dependency_groups,
                self,
                &|c, e| super::of_constraint(self, c, e),
                &|k| self.named(k),
            ),
            Query::Alternatives { count, tries } => {
                let (count, tries) = super::asked_alternatives(count, tries)?;
                let found = self.alternatives(count, tries)?;
                let each = found.iter().map(|a| {
                    let mut at = self.clone();
                    at.sketch.set_params(a.params.clone());
                    let sk = at.sketch();
                    let entities: Vec<Value> = (0..sk.entities.len())
                        .filter(|&id| !sk.is_entity_removed(id))
                        .map(|id| json!({ "entity": self.entity_ref(id), "params": sk.entity_params(id) }))
                        .collect();
                    json!({ "distance": a.distance, "entities": entities })
                });
                Value::Array(each.collect())
            }
            Query::Sides => serde_json::to_value(self.sides()?).expect("sides are JSON"),
            Query::Derivatives => {
                let all = self.derivatives()?;
                let sk = self.sketch();
                let each = (0..sk.entities.len())
                    .filter(|&id| !sk.is_entity_removed(id))
                    .map(|id| {
                        let e = &sk.entities[id];
                        let params: Vec<Value> = (e.param_start..e.param_start + e.param_count())
                            .map(|p| super::rates(&all[p], self))
                            .collect();
                        json!({ "entity": self.entity_ref(id), "params": params })
                    });
                Value::Array(each.collect())
            }
            Query::Infer { tolerances } => (self.infer(tolerances)?.iter())
                .map(|i| json!({ "constraint": self.named(&i.constraint), "confidence": i.confidence }))
                .collect(),
            Query::WouldAdd { constraint } => {
                let c = self.constraint_from(constraint)?;
                serde_json::to_value(self.would_add(&c)?).expect("JSON")
            }
            Query::Measure { constraint } => match constraint {
                Value::Object(_) => {
                    let c = self.constraint_from(constraint)?;
                    self.measure_constraint(&c)?.into()
                }
                other => {
                    let r: Ref = serde_json::from_value(other).map_err(read_error)?;
                    self.measure(self.constraint_of(&r)?)?.into()
                }
            },
            Query::Sensitivities { of } => {
                let driven = self.constraint_from(of)?;
                match self.sensitivities(&driven)? {
                    None => Value::Null,
                    Some(slopes) => (slopes.into_iter())
                        .map(|(c, slope)| json!({ "constraint": self.constraint_ref(c), "slope": slope }))
                        .collect(),
                }
            }
            Query::AutoDimensions { datum } => {
                let datum = datum.map(|p| self.point_from(p)).transpose()?;
                let dimensions = self.auto_dimensions(datum)?;
                dimensions.iter().map(|c| self.named(c)).collect()
            }
        })
    }
}

impl Sketch {
    /// Every entity there is, with its kind and parameters, and every
    /// constraint, with what it is, its state and its value.
    pub(super) fn describe(&self) -> Result<Value> {
        let sk = self.sketch();
        let entities = (0..sk.entities.len())
            .filter(|&id| !sk.is_entity_removed(id))
            .map(|id| {
                let mut d = json!({
                    "entity": self.entity_ref(id),
                    "kind": sk.entities[id].kind,
                    "params": sk.entity_params(id),
                });
                if let Some(s) = &sk.entities[id].spline {
                    d["degree"] = s.degree.into();
                    d["knots"] = s.knots.clone().into();
                }
                if sk.is_construction(id) {
                    d["construction"] = true.into();
                }
                if sk.is_external(id) {
                    d["external"] = true.into();
                }
                d
            });
        let constraints = (0..sk.constraints_len())
            .filter(|&c| sk.constraint_state(c) != ConstraintState::Removed)
            .map(|c| {
                let mut d = json!({
                    "constraint": self.constraint_ref(c),
                    "is": self.named(&sk.constraints()[c]),
                    "state": sk.constraint_state(c),
                });
                if let Ok(Some(value)) = self.constraint_value(c) {
                    d["value"] = value.into();
                }
                if let Some(e) = sk.constraint_expression(c) {
                    d["expression"] = self.expression_named(e);
                }
                super::put_priority_and_limits(
                    &mut d,
                    sk.constraint_priority(c),
                    sk.constraint_limits(c),
                );
                d
            });
        Ok(json!({
            "entities": entities.collect::<Vec<_>>(),
            "constraints": constraints.collect::<Vec<_>>(),
        }))
    }
}
