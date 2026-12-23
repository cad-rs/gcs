//! The edits and the queries of a 3D sketch (`"family": "space"`), and of
//! the 2D sketches on its workplanes.

use serde::Deserialize;
use serde_json::{json, Value};

use gcs::interchange::Model;
use gcs::space3d::{Slot, SpaceConstraint, SpacePointRef};
use gcs::{ConstraintState, SolveOptions};

use super::plane::Edit as PlaneEdit;
use super::{other_family, read_error, standing, unstanding, Agent, Calls, Ref};
use crate::{finite, Error, Result, Sketch};

/// A 3D sketch, edited and asked about by name.
pub(super) use crate::space::SpaceSketch as Space;

/// An edit of a 3D sketch. Where it takes an entity or a constraint, its
/// number or its name will do. In a constraint or a point every text is the
/// name of an entity: of the 3D sketch, or in a point of the sketch on a
/// workplane, `{"OnWorkplane": {"workplane": 0, "point": {"LineEnd":
/// "rim"}}}`, of that sketch. A point in space, and a direction, is
/// `[x, y, z]`.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "edit", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum SpaceEdit {
    /// Add a point at `at`.
    AddPoint {
        at: [f64; 3],
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a copy of the entity `of` that lies to it as `by` says, and the
    /// constraint that keeps it so: `{"Mirror": "plane"}`, `{"Move": {"from":
    /// {"Point": "a"}, "to": {"Point": "b"}, "times": 2}}`, `{"Turn": {"axis":
    /// "line", "angle_rad": 1.0472}}` (about the line, the right hand's way
    /// from its start to its end; the angle is the constraint's value). A
    /// circle or an arc is only moved.
    AddCopy {
        of: Ref,
        by: Value,
        /// A name for the copy, its own in the sketch.
        name: Option<String>,
        /// A name for the constraint, its own among the constraints.
        constraint_name: Option<String>,
    },
    /// Add a variable, a number that 3D dimensions can be worked out from
    /// (`set_expression`); `{"VariableValue": {"variable": "w", "value": 5}}`
    /// gives it a value.
    AddVariable {
        value: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a line from `from` to `to`.
    AddLine {
        from: [f64; 3],
        to: [f64; 3],
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a plane through the point `through`, across `normal`. Its
    /// parameters are its normal, made of length 1, and its distance from
    /// the origin along it.
    AddPlane {
        through: [f64; 3],
        normal: [f64; 3],
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a sphere about `center` of radius `r`.
    AddSphere {
        center: [f64; 3],
        r: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a cylinder of radius `r` about the axis through `through` along
    /// `axis`.
    AddCylinder {
        through: [f64; 3],
        axis: [f64; 3],
        r: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a cone: its apex, the direction of its axis into it, and the
    /// angle between the axis and its side, in radians.
    AddCone {
        apex: [f64; 3],
        axis: [f64; 3],
        angle: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a torus about `center` and the direction `axis`: `major` the
    /// radius of the circle the middle of its tube goes round, `minor` that
    /// of the tube.
    AddTorus {
        center: [f64; 3],
        axis: [f64; 3],
        major: f64,
        minor: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a circle about `center` of radius `r`, in the plane across
    /// `normal`.
    AddCircle {
        center: [f64; 3],
        r: f64,
        normal: [f64; 3],
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add an arc about `center` of radius `r`, in the plane across `normal`:
    /// counter-clockwise about the normal from the angle `start` to `end`, in
    /// radians, measured from `x_axis` (as near to it as is in the plane).
    AddArc {
        center: [f64; 3],
        r: f64,
        normal: [f64; 3],
        x_axis: [f64; 3],
        start: f64,
        end: f64,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a spline of `control_points`: a Bézier curve of four or more, or
    /// with `basis` a B-spline curve, `{"degree": 3, "knots": [...],
    /// "weights": [...]}`, knots one more than the control points and the
    /// degree, weights one per control point or none (a NURBS curve). Its
    /// control points are points, `{"Control": {"spline": "rail", "index":
    /// 2}}`; a point is put on it by `PointOnSpline`, at its start or end by
    /// `SplineEndpoint` (where the knots say it starts and ends).
    AddSpline {
        control_points: Vec<[f64; 3]>,
        /// The knots, degree and weights of a B-spline curve.
        basis: Option<gcs::Spline>,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a surface: `rows` rows of control points, the same number in
    /// each, given row after row (two or more of each). A Bézier patch, or
    /// with `basis` a B-spline surface: `{"u": {"degree": 2, "knots": [...]},
    /// "v": {...}, "weights": [...]}`, knots one more than the rows (the
    /// columns) and the degree, weights one per control point or none (a
    /// NURBS surface). Its control points are points,
    /// `{"Control": {"spline": "patch", "index": 4}}`; a point is put on it
    /// by `PointOnSurface`, and at a distance from it by
    /// `PointSurfaceDistance`.
    AddSurface {
        rows: usize,
        control_points: Vec<[f64; 3]>,
        /// The knots, degrees and weights of a B-spline surface.
        basis: Option<gcs::space3d::SurfaceBasis>,
        /// A name for it, its own in the sketch.
        name: Option<String>,
    },
    /// Add a workplane: the plane through `origin` across `normal`, held
    /// where it is, with an empty 2D sketch on it. The x of that sketch is
    /// along `x_axis` (as near to it as is across the normal; any, if none),
    /// its y the normal turned a quarter turn about the x. It is called by
    /// its number, from 0 in the order they are added (workplanes are not
    /// removed, and keep their numbers), or by its name: wherever a workplane
    /// is taken, and in what is answered.
    AddWorkplane {
        origin: [f64; 3],
        normal: [f64; 3],
        x_axis: Option<[f64; 3]>,
        /// A name for it, no other workplane's.
        name: Option<String>,
    },
    /// Name a workplane (or give it another name).
    NameWorkplane { workplane: Ref, name: String },
    /// Let workplane `workplane` move: where it is, its origin and how it is
    /// turned, becomes six unknowns that a solve finds with the rest, as the
    /// 3D constraints on the points of its sketch have it, its sketch going
    /// with it. Answers with the entity of the 3D sketch that says where it
    /// is (its frame), whose point (`{"Point": frame}`) is the plane's
    /// origin, and which a fix holds where it stands; the one it has, for a
    /// workplane that moves already. Removing the frame holds the plane where
    /// it stands. A description gives a workplane where it is now, and its
    /// `frame` if it moves.
    FreeWorkplane {
        workplane: Ref,
        /// A name for its frame, its own in the sketch.
        name: Option<String>,
    },
    /// Make `edits` to the 2D sketch on workplane `workplane`: the edits of a
    /// 2D sketch that add, constrain, remove, set a value, fix or name (a
    /// solve, a flip and a compact are of the whole 3D sketch, made by its
    /// own edits). Its entities and constraints are named apart from those
    /// of the 3D sketch and of other workplanes; a 3D constraint takes a
    /// point of it as `{"OnWorkplane": {"workplane": 0, "point": …}}` (the
    /// workplane by its number or its name).
    Workplane {
        workplane: Ref,
        #[cfg_attr(feature = "schema", schemars(with = "Vec<PlaneEdit>"))]
        edits: Vec<Value>,
    },
    /// Add a constraint: `{"LineLength": {"line": "edge", "length": 5}}`,
    /// `{"Coincident": [{"LineEnd": "a"}, {"LineStart": "b"}]}`,
    /// `{"PointOnPlane": {"point": {"Point": "p"}, "plane": "floor"}}`,
    /// `{"Fixed": {"point": {"Point": "p"}, "x": 0, "y": 0, "z": 0}}`; every
    /// kind there is is in the schema of a document (`SpaceConstraint`).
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
    /// Make a 3D constraint soft: it gives way to those of a lower level (0,
    /// the default, is hard). Its levels and those of the sketches on the
    /// workplanes it names points of are one scale.
    SetPriority { constraint: Ref, level: u16 },
    /// Let a 3D dimension be anywhere from min to max (none for no end); both
    /// none takes the limits away. An angle is from 0 to pi.
    SetLimits {
        constraint: Ref,
        min: Option<f64>,
        max: Option<f64>,
    },
    /// Give a 3D dimension the value of an expression over the variables of
    /// the 3D sketch, or none to take its expression away: `{"Variable":
    /// "width"}`, `{"Combine": ["Multiply", {"Number": 2}, {"Variable":
    /// "width"}]}` (every form is in the schema of a document). An angle is in
    /// radians.
    SetExpression {
        constraint: Ref,
        expression: Option<Value>,
    },
    /// Hold every parameter of an entity where it is.
    Fix { entity: Ref },
    /// Let every parameter of an entity move again.
    Unfix { entity: Ref },
    /// Name an entity (or give it another name).
    NameEntity { entity: Ref, name: String },
    /// Name a constraint (or give it another name).
    NameConstraint { constraint: Ref, name: String },
    /// Solve the sketch, with the sketches on its workplanes, from where it
    /// stands.
    Solve {
        /// The options of the solve; the defaults if none.
        options: Option<SolveOptions>,
        /// How long it may take, in seconds: past that it stops, `Interrupted`,
        /// what it had not solved put back. No limit if none.
        seconds: Option<f64>,
    },
    /// Make a line that is parallel to another, to a direction or along a
    /// plane's normal run the other way, and solve.
    Flip { constraint: Ref },
    /// Drag points of the 3D sketch the way a user drags them, frame by
    /// frame: the constraints kept, each handle as near its cursor as they let
    /// it, no frame turning the sketch over onto another branch; then a solve
    /// of the whole sketch, a weak dimension taking what it measures. With
    /// workplanes, a handle may be a point of one (`{"OnWorkplane": …}`, its
    /// cursor in space), and the sketch and its workplanes are dragged as one:
    /// the 3D constraints on a plane's points followed, a workplane that moves
    /// carried; such a drag does not stop at limits yet (the solve at the end
    /// meets them). The answer has what each frame did and the solve's
    /// `outcome`; the same request comes out the same every time.
    Drag {
        /// The points: `{"Point": "p"}`, `{"LineEnd": "post"}`,
        /// `{"SphereCenter": "ball"}`.
        handles: Vec<Value>,
        /// Where each handle is to go, frame after frame, one cursor for each
        /// handle in turn: `{"At": [x, y, z]}`, or `{"On": {"origin": [x, y,
        /// z], "direction": [x, y, z]}}`, the line under a pixel of a view
        /// (how far along it is then up to the sketch).
        frames: Vec<Vec<gcs::rigid3d::Cursor>>,
        /// How many iterations a frame may take; no limit if none.
        budget: Option<usize>,
    },
    /// Move the sketch to another of its solutions: the one numbered `index`
    /// (from 0) of those the query `alternatives` gives with the same `count`
    /// and `tries` (the same every time).
    TakeAlternative {
        index: usize,
        count: Option<usize>,
        tries: Option<usize>,
    },
    /// Add the relations the 3D drawing nearly has (points nearly in one
    /// place, lines nearly along an axis, parallel or square, points nearly on
    /// a plane, a line or a sphere, ...): those as confident as
    /// `min_confidence` or more (0 to 1; all, if none). Each is a constraint of
    /// its own, to take out by itself if it is not meant; the query `infer`
    /// shows them first.
    Infer {
        /// How near the drawing has to come; the defaults (one degree, and one
        /// hundredth of the size of what is related) if none.
        tolerances: Option<gcs::Tolerances>,
        min_confidence: Option<f64>,
    },
    /// Take out what was removed, of the 3D sketch and of each workplane's,
    /// and number the rest anew (names stay).
    Compact,
}

/// A question about a 3D sketch. The constraints and the entities of the
/// answers are those of the 3D sketch and of the sketches on its workplanes:
/// one of a workplane is `{"workplane": 0, "constraint": …}`.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "query", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum SpaceQuery {
    /// Every entity (its kind and parameters) and every constraint (what it
    /// is, its state, its value), and every workplane (where it is, and its
    /// sketch's entities and constraints).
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
    /// What is wrong with the sketch, and what would mend it: each conflict,
    /// with the value each of its dimensions would mend it at and the
    /// constraints that could go; each redundant constraint; the 3D
    /// dimensions that would define a sketch that can still move. Each fix is
    /// an edit as `edit_space` takes it (one of a workplane's sketch, inside a
    /// `workplane` edit).
    Advise,
    /// The relations the 3D drawing nearly has, as constraints that could be
    /// added all at once, the most confident first (see the edit `infer`).
    Infer {
        /// How near the drawing has to come; the defaults if none.
        tolerances: Option<gcs::Tolerances>,
    },
    /// Other solutions of a sketch its dimensions define (no freedom left),
    /// the nearest first: a point mirrored, a line the other way. Each with how
    /// far it is, and its entities' parameters (those of the workplanes'
    /// among them). None for a sketch that can still move.
    Alternatives {
        /// How many at most: 8 if none.
        count: Option<usize>,
        /// How many starts to look from: 32 if none (at most 1000).
        tries: Option<usize>,
    },
    /// How each entity's parameters follow the dimensions, where the sketch
    /// stands (those of the workplanes' entities among them): per parameter,
    /// how far it moves per unit change of each dimension it depends on, or
    /// none where it is not determined (it can move with no dimension
    /// changing).
    Derivatives,
    /// What adding a 3D constraint would do (independent, redundant,
    /// conflicting), without adding it.
    WouldAdd {
        /// The constraint, as `constrain` takes it.
        constraint: Value,
    },
    /// What a constraint measures where the sketch stands: one of the 3D
    /// sketch (its name or number), one of a workplane (`{"workplane": 0,
    /// "constraint": …}`), or a 3D dimension not added (a constraint, with
    /// any value).
    Measure {
        /// A name, a number, a constraint of a workplane, or a constraint.
        constraint: Value,
    },
    /// How fast what `of` measures changes with each dimension that drives the
    /// sketch; none where that is not determined.
    Sensitivities {
        /// A 3D dimension not added (a constraint, with any value).
        of: Value,
    },
    /// 3D dimensions that would define the 3D sketch fully as it stands, from
    /// a datum point (what a workplane's sketch still needs, the query
    /// `describe` and its own dimensions say).
    AutoDimensions {
        /// The point to measure from, of a 3D entity; the first held point,
        /// if none.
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

/// A constraint of the sketch on a workplane.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct OnPlane {
    workplane: Ref,
    constraint: Ref,
}

impl Calls for Space {
    fn entity_ref(&self, index: usize) -> Value {
        match self.sketch.entity_slot(index) {
            Some(Slot::Space(id)) => self.space_entity_ref(id),
            Some(Slot::Workplane { workplane, index }) => {
                let names = self.sketch.workplane(workplane).names();
                let called = names
                    .entity(index)
                    .map_or_else(|| index.into(), Value::from);
                json!({ "workplane": self.workplane_ref(workplane), "entity": called })
            }
            None => index.into(),
        }
    }

    fn constraint_ref(&self, index: usize) -> Value {
        match self.sketch.constraint_slot(index) {
            Some(Slot::Space(c)) => {
                (self.sketch.names().constraint(c)).map_or_else(|| c.into(), Value::from)
            }
            Some(Slot::Workplane { workplane, index }) => {
                let names = self.sketch.workplane(workplane).names();
                let called = (names.constraint(index)).map_or_else(|| index.into(), Value::from);
                json!({ "workplane": self.workplane_ref(workplane), "constraint": called })
            }
            None => index.into(),
        }
    }

    fn is_constraint_removed(&self, index: usize) -> bool {
        let state = match self.sketch.constraint_slot(index) {
            Some(Slot::Space(c)) => self.sketch.constraint_state(c),
            Some(Slot::Workplane { workplane, index }) => {
                self.sketch.workplane(workplane).constraint_state(index)
            }
            None => ConstraintState::Removed,
        };
        state == ConstraintState::Removed
    }
}

impl Space {
    /// Workplane `w` as an answer calls it: its name, or its number.
    fn workplane_ref(&self, w: usize) -> Value {
        (self.sketch.workplane_name(w)).map_or_else(|| w.into(), Value::from)
    }

    /// The workplane `r` names, by number or by name, there.
    fn workplane_of(&self, r: &Ref) -> Result<usize> {
        let w = r.number("workplane", |name| self.sketch.workplane_named(name))?;
        self.workplane(w)?;
        Ok(w)
    }

    /// The workplane `value` names, by number or by name, there.
    fn workplane_in(&self, value: &Value) -> Result<usize> {
        let r: Ref = serde_json::from_value(value.clone()).map_err(read_error)?;
        self.workplane_of(&r)
    }

    /// Entity `id` of the 3D sketch as an answer calls it.
    fn space_entity_ref(&self, id: usize) -> Value {
        (self.sketch.names().entity(id)).map_or_else(|| id.into(), Value::from)
    }

    fn entity_of(&self, r: &Ref) -> Result<usize> {
        let id = r.number("entity", |name| self.sketch.names().entity_named(name))?;
        self.entity(id)?;
        Ok(id)
    }

    /// The dimension `c` names, of the 3D sketch or (`{"workplane": 0,
    /// "constraint": …}`) of a workplane, by the numbering of the reports:
    /// one with a value of its own to give.
    fn valued_slot(&self, c: Value) -> Result<usize> {
        let sk = &self.sketch;
        let (slot, valued) = match c {
            Value::Object(map) if map.contains_key("workplane") => {
                let on: OnPlane = serde_json::from_value(Value::Object(map)).map_err(read_error)?;
                let w = self.workplane_of(&on.workplane)?;
                let plane = Sketch {
                    sketch: self.workplane(w)?.clone(),
                };
                let index = plane.constraint_of(&on.constraint)?;
                let before: usize = (0..w).map(|w| sk.workplane(w).constraints().len()).sum();
                let valued = plane.sketch().constraint_value(index).is_some()
                    && plane.sketch().constraint_expression(index).is_none();
                (sk.constraints.len() + before + index, valued)
            }
            other => {
                let r: Ref = serde_json::from_value(other).map_err(read_error)?;
                let c = self.constraint_of(&r)?;
                let valued =
                    sk.constraints[c].value().is_some() && sk.constraint_expression(c).is_none();
                (c, valued)
            }
        };
        if !valued {
            return Err(Error::new(format!(
                "constraint {slot} has no value to give: no dimension, or one given by an expression"
            )));
        }
        Ok(slot)
    }

    /// Every entity there is, of the 3D sketch and of its workplanes, with
    /// its parameters in `plain` (the 3D sketch's, then each workplane's in
    /// turn).
    fn entities_at(&self, plain: &[f64]) -> Vec<Value> {
        let sk = &self.sketch;
        let mut out: Vec<Value> = (0..sk.entities.len())
            .filter(|&id| !sk.is_entity_removed(id))
            .map(|id| {
                let e = &sk.entities[id];
                let range = e.param_start..e.param_start + e.param_count();
                json!({ "entity": self.space_entity_ref(id), "params": plain[range] })
            })
            .collect();
        let mut offset = sk.params.len();
        for w in 0..sk.workplanes().len() {
            let plane = sk.workplane(w);
            let names = plane.names();
            for id in (0..plane.entities.len()).filter(|&id| !plane.is_entity_removed(id)) {
                let e = &plane.entities[id];
                let range = e.param_start..e.param_start + e.param_count();
                let called = names.entity(id).map_or_else(|| id.into(), Value::from);
                out.push(json!({
                    "entity": { "workplane": self.workplane_ref(w), "entity": called },
                    "params": plain[offset + range.start..offset + range.end],
                }));
            }
            offset += plane.params_snapshot().len();
        }
        out
    }

    /// Constraint `r` of the 3D sketch, there and not removed.
    fn constraint_of(&self, r: &Ref) -> Result<usize> {
        let c = r.number("constraint", |name| {
            self.sketch.names().constraint_named(name)
        })?;
        let count = self.sketch.constraints.len();
        if c >= count {
            return Err(Error::new(format!(
                "there is no constraint {c}: there are {count}"
            )));
        }
        if self.sketch.constraint_state(c) == ConstraintState::Removed {
            return Err(Error::new(format!("constraint {c} has been removed")));
        }
        Ok(c)
    }

    /// `value` with each text in it the entity of that name: of the 3D
    /// sketch, or of a workplane's in a point of it.
    fn resolved(&self, value: Value) -> Result<Value> {
        Ok(match value {
            Value::Object(mut map) if map.len() == 1 && map.contains_key("OnWorkplane") => {
                let mut on = map.remove("OnWorkplane").expect("it is there");
                if let Some(called) = on.get("workplane").filter(|w| w.is_string()) {
                    on["workplane"] = self.workplane_in(called)?.into();
                }
                if let Some(w) = on.get("workplane").and_then(Value::as_u64) {
                    let plane = self.workplane(w as usize)?;
                    if let Some(point) = on.get_mut("point") {
                        let named = |name: &str| {
                            (plane.names().entity_named(name)).ok_or_else(|| {
                                Error::new(format!("no entity of workplane {w} is named {name:?}"))
                            })
                        };
                        *point = super::resolved(point.take(), &named)?;
                    }
                }
                json!({ "OnWorkplane": on })
            }
            Value::String(name) => self.entity_of(&Ref::Name(name))?.into(),
            Value::Array(items) => {
                let items = items.into_iter().map(|v| self.resolved(v));
                Value::Array(items.collect::<Result<_>>()?)
            }
            Value::Object(map) => {
                let entries = map.into_iter().map(|(k, v)| Ok((k, self.resolved(v)?)));
                Value::Object(entries.collect::<Result<_>>()?)
            }
            other => other,
        })
    }

    /// The constraint `value` stands for, its entities by number or by name.
    fn constraint_from(&self, value: Value) -> Result<SpaceConstraint> {
        serde_json::from_value(self.resolved(value)?).map_err(read_error)
    }

    /// Constraint `c` written out, each entity in it called as an answer
    /// calls it.
    fn named(&self, c: &SpaceConstraint) -> Value {
        let mut standing_in = c.clone();
        standing_in.renumber(&mut standing, &mut |_, p| p.renumbered(&mut standing));
        let written = serde_json::to_value(&standing_in).expect("a constraint is JSON");
        self.unstanding(written)
    }

    fn unstanding(&self, value: Value) -> Value {
        match value {
            Value::Object(mut map) if map.len() == 1 && map.contains_key("OnWorkplane") => {
                let mut on = map.remove("OnWorkplane").expect("it is there");
                let w = on.get("workplane").and_then(Value::as_u64).unwrap_or(0) as usize;
                if let Some(point) = on.get_mut("point") {
                    let names = self.sketch.workplane(w).names();
                    let call = |id: usize| names.entity(id).map_or_else(|| id.into(), Value::from);
                    *point = unstanding(point.take(), &call);
                }
                on["workplane"] = self.workplane_ref(w);
                json!({ "OnWorkplane": on })
            }
            Value::Array(items) => items.into_iter().map(|v| self.unstanding(v)).collect(),
            Value::Object(map) => Value::Object(
                map.into_iter()
                    .map(|(k, v)| (k, self.unstanding(v)))
                    .collect(),
            ),
            other => unstanding(other, &|id| self.space_entity_ref(id)),
        }
    }

    /// Edit `e` of constraint `slot` of the numbering of reports: of the 3D
    /// sketch, or inside the edit of the workplane it is of.
    fn fix_of(&self, slot: usize, mut e: Value) -> Value {
        match self.sketch.constraint_slot(slot) {
            Some(Slot::Workplane { workplane, index }) => {
                let names = self.sketch.workplane(workplane).names();
                e["constraint"] =
                    (names.constraint(index)).map_or_else(|| index.into(), Value::from);
                json!({ "edit": "workplane", "workplane": self.workplane_ref(workplane), "edits": [e] })
            }
            _ => super::of_constraint(self, slot, e),
        }
    }

    /// Names what was just added `name`, if it is given one, and says what
    /// it is called.
    fn added_entity(&mut self, id: usize, name: Option<String>) -> Result<Value> {
        if let Some(name) = name {
            self.name_entity(id, &name)?;
        }
        Ok(json!({ "entity": self.space_entity_ref(id) }))
    }

    fn name_entity(&mut self, id: usize, name: &str) -> Result<()> {
        let named = self.sketch.set_entity_name(id, name);
        named.map_err(|e| Error::new(format!("entity {id} cannot be named {name:?}: {e}")))
    }

    /// The edit `edit` of the sketch on workplane `w`, made.
    fn make_on(&mut self, w: usize, edit: PlaneEdit) -> Result<Value> {
        let whole = match &edit {
            PlaneEdit::Solve { .. } => Some("solve"),
            PlaneEdit::Flip { .. } => Some("flip"),
            PlaneEdit::SolveNear { .. } => Some("solve_near"),
            PlaneEdit::Compact => Some("compact"),
            PlaneEdit::TakeAlternative { .. } => Some("take_alternative"),
            PlaneEdit::Infer { .. } => Some("infer"),
            _ => None,
        };
        if let Some(kind) = whole {
            return Err(Error::new(format!(
                "a {kind} is of the whole 3D sketch, not of a workplane's"
            )));
        }
        let alone = match &edit {
            PlaneEdit::FlipAll { .. } => Some("flip_all"),
            PlaneEdit::FlipTurn { .. } => Some("flip_turn"),
            PlaneEdit::RestoreSides { .. } => Some("restore_sides"),
            _ => None,
        };
        if let Some(kind) = alone {
            return Err(Error::new(format!(
                "a {kind} is of a 2D sketch on its own: a 3D sketch flips one constraint (flip)"
            )));
        }
        if let PlaneEdit::Drag { .. } = &edit {
            return Err(Error::new(
                "a drag of the sketch on a workplane is a drag of the 3D sketch (drag), its \
                 handles {\"OnWorkplane\": …}: the 3D constraints on its points are followed",
            ));
        }
        if let PlaneEdit::RemoveEntity { entity } = &edit {
            // The 3D constraints on its points go with it.
            let plane = Sketch {
                sketch: self.workplane(w)?.clone(),
            };
            let id = plane.entity_of(entity)?;
            plane.entity(id)?;
            let before = self.clone();
            let removed = self.sketch.remove_workplane_entity(w, id);
            return Ok(json!({ "removed": before.constraint_refs(&removed) }));
        }
        self.workplane(w)?;
        let mut plane = Sketch {
            sketch: std::mem::take(self.sketch.workplane_mut(w)),
        };
        let made = plane.make(edit);
        *self.sketch.workplane_mut(w) = plane.sketch;
        made
    }

    /// The edit `edit`, made.
    fn made(&mut self, edit: SpaceEdit) -> Result<Value> {
        let done = json!({});
        Ok(match edit {
            SpaceEdit::AddPoint { at, name } => {
                let id = self.add_point(at)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddCopy {
                of,
                by,
                name,
                constraint_name,
            } => {
                let of = self.entity_of(&of)?;
                let by: gcs::space3d::SpaceBy =
                    serde_json::from_value(self.resolved(by)?).map_err(read_error)?;
                let (id, index) = self.add_copy(of, by)?;
                let mut added = self.added_entity(id, name)?;
                if let Some(name) = constraint_name {
                    let named = self.sketch.set_constraint_name(index, name.clone());
                    named.map_err(|e| {
                        Error::new(format!("constraint {index} cannot be named {name:?}: {e}"))
                    })?;
                }
                added["constraint"] = self.constraint_ref(index);
                added
            }
            SpaceEdit::AddVariable { value, name } => {
                let id = self.add_variable(value)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddLine { from, to, name } => {
                let id = self.add_line(from, to)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddPlane {
                through,
                normal,
                name,
            } => {
                let id = self.add_plane(through, normal)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddSphere { center, r, name } => {
                let id = self.add_sphere(center, r)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddCylinder {
                through,
                axis,
                r,
                name,
            } => {
                let id = self.add_cylinder(through, axis, r)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddCone {
                apex,
                axis,
                angle,
                name,
            } => {
                let id = self.add_cone(apex, axis, angle)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddTorus {
                center,
                axis,
                major,
                minor,
                name,
            } => {
                let id = self.add_torus(center, axis, major, minor)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddCircle {
                center,
                r,
                normal,
                name,
            } => {
                let id = self.add_circle(center, r, normal)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddArc {
                center,
                r,
                normal,
                x_axis,
                start,
                end,
                name,
            } => {
                let id = self.add_arc(center, r, normal, x_axis, start, end)?;
                self.added_entity(id, name)?
            }
            SpaceEdit::AddSpline {
                control_points,
                basis,
                name,
            } => {
                let id = match basis {
                    Some(basis) => self.add_nurbs_spline(&control_points, basis)?,
                    None => self.add_spline(&control_points)?,
                };
                self.added_entity(id, name)?
            }
            SpaceEdit::AddSurface {
                rows,
                control_points,
                basis,
                name,
            } => {
                let cols = control_points.len().checked_div(rows).unwrap_or(0);
                let id = match basis {
                    Some(basis) => self.add_nurbs_surface(rows, cols, &control_points, basis)?,
                    None => self.add_surface(rows, cols, &control_points)?,
                };
                self.added_entity(id, name)?
            }
            SpaceEdit::AddWorkplane {
                origin,
                normal,
                x_axis,
                name,
            } => {
                if let Some(other) = name.as_deref().and_then(|n| self.sketch.workplane_named(n)) {
                    return Err(Error::new(format!(
                        "a workplane named {:?}: workplane {other} is",
                        name.unwrap_or_default()
                    )));
                }
                let w = self.add_workplane(origin, normal, x_axis)?;
                if let Some(name) = name {
                    self.set_workplane_name(w, &name)?;
                }
                json!({ "workplane": self.workplane_ref(w) })
            }
            SpaceEdit::NameWorkplane { workplane, name } => {
                let w = self.workplane_of(&workplane)?;
                self.set_workplane_name(w, &name)?;
                done
            }
            SpaceEdit::FreeWorkplane { workplane, name } => {
                let frame = self.free_workplane(self.workplane_of(&workplane)?)?;
                self.added_entity(frame, name)?
            }
            SpaceEdit::Workplane { workplane, edits } => {
                let workplane = self.workplane_of(&workplane)?;
                let mut results = Vec::with_capacity(edits.len());
                for (at, edit) in edits.into_iter().enumerate() {
                    let kind = (edit.get("edit").and_then(Value::as_str))
                        .unwrap_or("?")
                        .to_owned();
                    let made = (serde_json::from_value::<PlaneEdit>(edit).map_err(read_error))
                        .and_then(|edit| self.make_on(workplane, edit));
                    results.push(
                        made.map_err(|e| {
                            Error::new(format!("edit {at} ({kind}): {}", e.message()))
                        })?,
                    );
                }
                json!({ "results": results })
            }
            SpaceEdit::Constrain { constraint, name } => {
                let c = self.constraint_from(constraint)?;
                let index = self.add_constraint(c)?;
                if let Some(name) = name {
                    let named = self.sketch.set_constraint_name(index, name.clone());
                    named.map_err(|e| {
                        Error::new(format!("constraint {index} cannot be named {name:?}: {e}"))
                    })?;
                }
                json!({ "constraint": self.constraint_ref(index) })
            }
            SpaceEdit::RemoveEntity { entity } => {
                let id = self.entity_of(&entity)?;
                // What goes is called as it was before it went.
                let before = self.clone();
                let removed = self.sketch.remove_entity(id);
                json!({ "removed": before.constraint_refs(&removed) })
            }
            SpaceEdit::RemoveConstraint { constraint } => {
                let c = self.constraint_of(&constraint)?;
                self.sketch.remove_constraint(c);
                done
            }
            SpaceEdit::SetValue { constraint, value } => {
                let c = self.constraint_of(&constraint)?;
                finite("a value", &[value])?;
                if !self.sketch.set_constraint_value(c, value) {
                    return Err(Error::new(format!("constraint {c} has no value to set")));
                }
                done
            }
            SpaceEdit::Enable {
                constraint,
                enabled,
            } => {
                let c = self.constraint_of(&constraint)?;
                self.sketch.set_constraint_enabled(c, enabled);
                done
            }
            SpaceEdit::SetPriority { constraint, level } => {
                let c = self.constraint_of(&constraint)?;
                self.sketch.set_constraint_priority(c, level);
                done
            }
            SpaceEdit::SetLimits {
                constraint,
                min,
                max,
            } => {
                let c = self.constraint_of(&constraint)?;
                let limits = match (min, max) {
                    (None, None) => None,
                    (min, max) => Some((
                        min.unwrap_or(f64::NEG_INFINITY),
                        max.unwrap_or(f64::INFINITY),
                    )),
                };
                if let Some((min, max)) = limits.filter(|(min, max)| min > max) {
                    return Err(Error::new(format!(
                        "limits from {min} to {max}: two numbers, the first not above the second"
                    )));
                }
                if !self.sketch.set_constraint_limits(c, limits) {
                    return Err(Error::new(format!(
                        "constraint {c} is no dimension to limit (or has an expression)"
                    )));
                }
                done
            }
            SpaceEdit::SetExpression {
                constraint,
                expression,
            } => {
                let c = self.constraint_of(&constraint)?;
                let expression = match expression {
                    Some(e) => Some(super::expression_from(e, &|name| {
                        self.entity_of(&Ref::Name(name))
                    })?),
                    None => None,
                };
                if !self.sketch.set_constraint_expression(c, expression) {
                    return Err(Error::new(format!(
                        "constraint {c} has no value for an expression to give (or has limits), \
                         or the expression is of what is no variable"
                    )));
                }
                done
            }
            SpaceEdit::Fix { entity } => {
                self.fix_entity(self.entity_of(&entity)?)?;
                done
            }
            SpaceEdit::Unfix { entity } => {
                self.unfix_entity(self.entity_of(&entity)?)?;
                done
            }
            SpaceEdit::NameEntity { entity, name } => {
                self.name_entity(self.entity_of(&entity)?, &name)?;
                done
            }
            SpaceEdit::NameConstraint { constraint, name } => {
                let c = self.constraint_of(&constraint)?;
                let named = self.sketch.set_constraint_name(c, name.clone());
                named.map_err(|e| {
                    Error::new(format!("constraint {c} cannot be named {name:?}: {e}"))
                })?;
                done
            }
            SpaceEdit::Solve { options, seconds } => {
                let mut options = options.unwrap_or_default();
                finite("a tolerance", &[options.tolerance])?;
                if let Some(stop) = super::stop_after(seconds)? {
                    options.stop = stop;
                }
                json!({ "outcome": self.sketch.solve_with(&options) })
            }
            SpaceEdit::Flip { constraint } => {
                let c = self.constraint_of(&constraint)?;
                json!({ "outcome": self.sketch.flip(c) })
            }
            SpaceEdit::Drag {
                handles,
                frames,
                budget,
            } => {
                if handles.is_empty() {
                    return Err(Error::new("a drag of no point"));
                }
                let handles =
                    (handles.into_iter().map(|h| self.handle(h))).collect::<Result<Vec<_>>>()?;
                // Every frame is checked before any is made.
                for (k, frame) in frames.iter().enumerate() {
                    if frame.len() != handles.len() {
                        return Err(Error::new(format!(
                            "frame {k} has {} cursors for {} handles: one each",
                            frame.len(),
                            handles.len()
                        )));
                    }
                    frame.iter().try_for_each(super::cursor_fits)?;
                }
                let mut drag = self.sketch.begin_drag(&handles);
                if let Some(budget) = budget {
                    drag = drag.within(budget);
                }
                let made: Vec<_> = (frames.iter())
                    .map(|frame| self.sketch.drag_to(&drag, frame))
                    .collect();
                json!({ "frames": made, "outcome": self.sketch.end_drag(drag) })
            }
            SpaceEdit::TakeAlternative {
                index,
                count,
                tries,
            } => {
                let (count, tries) = super::asked_alternatives(count, tries)?;
                let found = self.sketch.alternatives(count, tries);
                let Some(taken) = found.into_iter().nth(index) else {
                    return Err(Error::new(format!("there is no alternative {index}")));
                };
                self.set_plain(&taken.params);
                json!({ "distance": taken.distance })
            }
            SpaceEdit::Infer {
                tolerances,
                min_confidence,
            } => {
                let least = min_confidence.unwrap_or(0.0);
                let mut added = Vec::new();
                for i in self.sketch.infer(super::tolerances(tolerances)?) {
                    if i.confidence >= least {
                        let is = self.named(&i.constraint);
                        let index = self.sketch.add_constraint(i.constraint);
                        added.push(json!({
                            "constraint": self.constraint_ref(index),
                            "is": is,
                            "confidence": i.confidence,
                        }));
                    }
                }
                json!({ "added": added })
            }
            SpaceEdit::Compact => {
                let r = self.sketch.compact();
                json!({ "renumbering": { "sketch": r.sketch, "workplanes": r.workplanes } })
            }
        })
    }

    /// Every entity there is, with its kind and parameters, every
    /// constraint, with what it is, its state and its value, and every
    /// workplane, with where it is and what its sketch has.
    fn describe(&self) -> Result<Value> {
        let sk = &self.sketch;
        let entities = (0..sk.entities.len())
            .filter(|&id| !sk.is_entity_removed(id))
            .map(|id| {
                let e = &sk.entities[id];
                let start = e.param_start;
                let mut d = json!({
                    "entity": self.space_entity_ref(id),
                    "kind": e.kind,
                    "params": sk.params[start..start + e.param_count()],
                });
                if let Some(frame) = e.frame {
                    d["frame"] = serde_json::to_value(frame).expect("a frame is JSON");
                }
                d
            });
        let constraints = (0..sk.constraints.len())
            .filter(|&c| sk.constraint_state(c) != ConstraintState::Removed)
            .map(|c| {
                let mut d = json!({
                    "constraint": self.constraint_ref(c),
                    "is": self.named(&sk.constraints[c]),
                    "state": sk.constraint_state(c),
                });
                if let Some(value) = sk.constraint_value(c) {
                    d["value"] = value.into();
                }
                if let Some(e) = sk.constraint_expression(c) {
                    d["expression"] = super::expression_named(e, &|id| self.space_entity_ref(id));
                }
                super::put_priority_and_limits(
                    &mut d,
                    sk.constraint_priority(c),
                    sk.constraint_limits(c),
                );
                d
            });
        let workplanes = sk.workplanes().iter().enumerate().map(|(w, plane)| {
            let on = Sketch {
                sketch: sk.workplane(w).clone(),
            };
            let mut d = on.describe()?;
            d["workplane"] = self.workplane_ref(w);
            let pose = sk.workplane_pose(w);
            d["origin"] = pose.origin.to_array().into();
            d["axes"] = json!([pose.axes[0].to_array(), pose.axes[1].to_array()]);
            if let Some(frame) = plane.frame() {
                d["frame"] = self.space_entity_ref(frame);
            }
            Ok(d)
        });
        Ok(json!({
            "entities": entities.collect::<Vec<_>>(),
            "constraints": constraints.collect::<Vec<_>>(),
            "workplanes": workplanes.collect::<Result<Vec<_>>>()?,
        }))
    }

    /// The parameters of the 3D sketch and then of each workplane's, put in.
    fn set_plain(&mut self, plain: &[f64]) {
        let (own, mut rest) = plain.split_at(self.sketch.params.len());
        self.sketch.set_params(own.to_vec());
        for w in 0..self.sketch.workplanes().len() {
            let len = self.sketch.workplane(w).params_snapshot().len();
            let (mine, after) = rest.split_at(len);
            self.sketch.workplane_mut(w).set_params(mine.to_vec());
            rest = after;
        }
    }

    /// Every entity that is there, of the 3D sketch and of each workplane's,
    /// by name, with its parameters.
    fn entities(&self) -> Vec<Value> {
        let sk = &self.sketch;
        let mut each: Vec<Value> = (0..sk.entities.len())
            .filter(|&id| !sk.is_entity_removed(id))
            .map(|id| {
                let e = &sk.entities[id];
                let params = &sk.params[e.param_start..e.param_start + e.param_count()];
                json!({ "entity": self.space_entity_ref(id), "params": params })
            })
            .collect();
        let mut index = sk.entities.len();
        for w in 0..sk.workplanes().len() {
            let on = sk.workplane(w);
            for id in (0..on.entities.len()).filter(|&id| !on.is_entity_removed(id)) {
                let params = on.entity_params(id);
                each.push(json!({ "entity": self.entity_ref(index + id), "params": params }));
            }
            index += on.entities.len();
        }
        each
    }

    /// The derivatives of every entity's parameters, by name: of the 3D
    /// sketch's entities, then of each workplane's, whose parameters come
    /// after the 3D sketch's in [`SpaceSketch::derivatives`].
    fn derivatives(&self) -> Value {
        let sk = &self.sketch;
        let all = sk.derivatives();
        let of = |id: Value, range: std::ops::Range<usize>| {
            let params: Vec<Value> = range.map(|p| super::rates(&all[p], self)).collect();
            json!({ "entity": id, "params": params })
        };
        let mut each: Vec<Value> = (0..sk.entities.len())
            .filter(|&id| !sk.is_entity_removed(id))
            .map(|id| {
                let e = &sk.entities[id];
                of(
                    self.space_entity_ref(id),
                    e.param_start..e.param_start + e.param_count(),
                )
            })
            .collect();
        let (mut offset, mut index) = (sk.params.len(), sk.entities.len());
        for w in 0..sk.workplanes().len() {
            let on = sk.workplane(w);
            for id in (0..on.entities.len()).filter(|&id| !on.is_entity_removed(id)) {
                let e = &on.entities[id];
                let start = offset + e.param_start;
                each.push(of(
                    self.entity_ref(index + id),
                    start..start + e.param_count(),
                ));
            }
            offset += on.params_snapshot().len();
            index += on.entities.len();
        }
        Value::Array(each)
    }

    /// Point `value`, of an entity of the 3D sketch that is there.
    fn datum(&self, value: Value) -> Result<SpacePointRef> {
        self.own_point(value, "a datum")
    }

    /// Point `value`, of an entity of the 3D sketch that is there: `what` is
    /// to be one, and none of a workplane.
    /// The point `value` names as a handle of a drag: of the 3D sketch or of a
    /// workplane's.
    fn handle(&self, value: Value) -> Result<SpacePointRef> {
        let p: SpacePointRef =
            serde_json::from_value(self.resolved(value.clone())?).map_err(read_error)?;
        let Some((w, at)) = p.workplane() else {
            return self.own_point(value, "a handle");
        };
        self.workplane(w)?;
        if self.sketch.point_position(p).is_none() {
            return Err(Error::new(format!(
                "a handle {at:?} that is no point of the sketch on workplane {w}"
            )));
        }
        Ok(p)
    }

    fn own_point(&self, value: Value, what: &str) -> Result<SpacePointRef> {
        let p: SpacePointRef = serde_json::from_value(self.resolved(value)?).map_err(read_error)?;
        if p.workplane().is_some() {
            return Err(Error::new(format!(
                "{what} of a workplane: one of the 3D sketch"
            )));
        }
        let kind = self.entity(p.entity())?;
        if !p.expected_kinds().contains(&kind) {
            return Err(Error::new(format!(
                "{p:?}: entity {} is a {kind:?}",
                p.entity()
            )));
        }
        Ok(p)
    }
}

impl Agent for Space {
    type Edit = SpaceEdit;
    type Query = SpaceQuery;

    fn empty() -> Self {
        Space::default()
    }

    fn read(model: Model) -> Result<Self> {
        match model {
            Model::Space { sketch } => Ok(Space { sketch: *sketch }),
            other => Err(other_family(&other, "space")),
        }
    }

    fn write(&self) -> Model {
        Model::Space {
            sketch: Box::new(self.sketch.clone()),
        }
    }

    fn make(&mut self, edit: SpaceEdit) -> Result<Value> {
        self.made(edit)
    }

    fn ask(&self, query: SpaceQuery) -> Result<Value> {
        let sk = &self.sketch;
        Ok(match query {
            SpaceQuery::Evaluate { reference, options } => {
                super::evaluated(&self.write(), reference, options)?
            }
            SpaceQuery::Variants {
                variants,
                options,
                geometry,
            } => {
                let variants = super::variants_of(variants, &|c| self.valued_slot(c))?;
                let options = super::solve_options(options)?;
                let solved = sk.solve_variants(&variants, &options);
                let each = solved.into_iter().map(|(outcome, params)| {
                    let mut d = json!({ "outcome": outcome });
                    if geometry == Some(true) {
                        d["entities"] = self.entities_at(&params).into();
                    }
                    d
                });
                Value::Array(each.collect())
            }
            SpaceQuery::Describe => self.describe()?,
            SpaceQuery::Dof => sk.dof().into(),
            SpaceQuery::Diagnose => super::diagnosis(&sk.diagnose(), self),
            SpaceQuery::Status => super::status(&sk.status(), self),
            SpaceQuery::Conflicts => super::conflicts(&sk.conflicts(), self),
            SpaceQuery::Freedoms => super::freedoms(sk.freedoms(), self),
            SpaceQuery::Infer { tolerances } => (sk.infer(super::tolerances(tolerances)?).iter())
                .map(|i| json!({ "constraint": self.named(&i.constraint), "confidence": i.confidence }))
                .collect(),
            SpaceQuery::Alternatives { count, tries } => {
                let (count, tries) = super::asked_alternatives(count, tries)?;
                let each = sk.alternatives(count, tries).into_iter().map(|a| {
                    let mut at = self.clone();
                    at.set_plain(&a.params);
                    json!({ "distance": a.distance, "entities": at.entities() })
                });
                Value::Array(each.collect())
            }
            SpaceQuery::Derivatives => self.derivatives(),
            SpaceQuery::Advise => super::advice(
                &sk.advise(),
                &sk.diagnose().dependency_groups,
                self,
                &|c, e| self.fix_of(c, e),
                &|k| self.named(k),
            ),
            SpaceQuery::WouldAdd { constraint } => {
                let c = self.constraint_from(constraint)?;
                self.fits(&c)?;
                serde_json::to_value(sk.what_if().would_add(&c)).expect("JSON")
            }
            SpaceQuery::Measure { constraint } => match constraint {
                Value::Object(map) if map.contains_key("workplane") => {
                    let on: OnPlane =
                        serde_json::from_value(Value::Object(map)).map_err(read_error)?;
                    let plane = Sketch {
                        sketch: self.workplane(self.workplane_of(&on.workplane)?)?.clone(),
                    };
                    plane.measure(plane.constraint_of(&on.constraint)?)?.into()
                }
                Value::Object(_) => {
                    let c = self.constraint_from(constraint)?;
                    self.fits(&c)?;
                    sk.measure_constraint(&c).into()
                }
                other => {
                    let r: Ref = serde_json::from_value(other).map_err(read_error)?;
                    sk.measure(self.constraint_of(&r)?).into()
                }
            },
            SpaceQuery::Sensitivities { of } => {
                let driven = self.constraint_from(of)?;
                self.fits(&driven)?;
                match sk.sensitivities(&driven) {
                    None => Value::Null,
                    Some(slopes) => (slopes.into_iter())
                        .map(|(c, slope)| json!({ "constraint": self.constraint_ref(c), "slope": slope }))
                        .collect(),
                }
            }
            SpaceQuery::AutoDimensions { datum } => {
                let datum = datum.map(|p| self.datum(p)).transpose()?;
                (sk.auto_dimensions(datum).iter())
                    .map(|c| self.named(c))
                    .collect()
            }
        })
    }
}
