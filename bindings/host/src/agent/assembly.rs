//! The edits and the queries of an assembly (`"family": "assembly"`): rigid
//! bodies, where each is and how it is turned, and the constraints between
//! them.

use glam::{DQuat, DVec3};
use serde::Deserialize;
use serde_json::{json, Map, Value};

use gcs::interchange::Model;
use gcs::rigid3d::{Constraint, ConstraintKind, PoseSolveOptions};
use gcs::ConstraintState;

use super::{other_family, read_error, Agent, Calls, Ref};
use crate::assembly::turn;
use crate::{finite, Error, Result};

/// An assembly, edited and asked about by name.
pub(super) use crate::assembly::Assembly;

/// An edit of an assembly. Where it takes a body or a constraint, its number
/// or its name will do. In a constraint, a body (`body`, `body1`, `body2`,
/// `mirror_body`) and the joint a drive, a limit, a gear or a rack works on
/// (`joint`, `joint1`, `joint2`, `pinion`, `slide`: a `Joint` constraint) is
/// its name or its number. A point, and a direction, is `[x, y, z]`, in the
/// body's own frame where it is of a body; a rotation is the quaternion
/// `[x, y, z, w]`.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "edit", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum AssemblyEdit {
    /// Add a body, at `position` (the origin if none), turned by `rotation`
    /// (not at all if none), `scale` times as large as the constraints on it
    /// draw it (1 if none: see `scale`).
    AddBody {
        position: Option<[f64; 3]>,
        rotation: Option<[f64; 4]>,
        scale: Option<f64>,
        /// A name for it, its own in the assembly.
        name: Option<String>,
    },
    /// Make a body `scale` times as large as the constraints on it draw it: a
    /// scaled instance of a part. The points, frames, faces and radii, curves
    /// and grips given in its coordinates go `scale` times as far out;
    /// directions, angles, dimensions, gaps, drives and the pose it is held at
    /// stay as they are. A description gives a body's `scale` when it is not 1.
    Scale { body: Ref, scale: f64 },
    /// Put a body at `position`, turned by `rotation` (what is not given
    /// stays as it is): where the next solve starts from.
    Place {
        body: Ref,
        position: Option<[f64; 3]>,
        rotation: Option<[f64; 4]>,
    },
    /// Hold a body where it is, turned as it is: a `Fixed` constraint with
    /// its pose.
    Ground {
        body: Ref,
        /// A name for the constraint.
        name: Option<String>,
    },
    /// Add a constraint: `{"Joint": {"body1": "base", "frame1": {"origin":
    /// [0, 0, 0], "rotation": [0, 0, 0, 1]}, "body2": "arm", "frame2": {…},
    /// "joint": "Revolute"}}`, `{"Drive": {"joint": "hinge", "coordinate":
    /// "Angle", "value": 0.5}}`, `{"Mate": {"body1": "a", "face1": {"Plane":
    /// {"origin": [0, 0, 0], "normal": [0, 0, 1]}}, "body2": "b", "face2": {…},
    /// "relation": {"Touch": {"gap": 0}}, "flipped": false}}`, `{"Distance": {"body1": "a",
    /// "point1": [0, 0, 0], "body2": "b", "point2": [0, 0, 0], "distance":
    /// 5}}`; every kind there is is in the schema of a document
    /// (`ConstraintKind`).
    Constrain {
        /// The constraint, its bodies and joints by name or number.
        constraint: Value,
        /// A name for it, its own among the constraints of the assembly.
        name: Option<String>,
    },
    /// Remove a body and every constraint on it.
    RemoveBody { body: Ref },
    /// Remove a constraint.
    RemoveConstraint { constraint: Ref },
    /// Set the value a dimension or a drive asks for (a distance, an angle in
    /// radians, a joint's coordinate); the bodies follow at the next solve.
    SetValue { constraint: Ref, value: f64 },
    /// Enforce a constraint (true), or keep it only to measure (false).
    Enable { constraint: Ref, enabled: bool },
    /// Name a body (or give it another name).
    NameBody { body: Ref, name: String },
    /// Name a constraint (or give it another name).
    NameConstraint { constraint: Ref, name: String },
    /// Solve the assembly, from where its bodies are.
    Solve {
        /// The options of the solve; the defaults where none.
        options: Option<PoseSolveOptions>,
        /// How long it may take, in seconds: past that it stops, `Interrupted`,
        /// what it had not solved put back. No limit if none.
        seconds: Option<f64>,
    },
    /// Drive the assembly the way it moves, frame after frame: take the values
    /// of drives (or of any constraint with a value: a distance, an angle, a
    /// joint's coordinate) to others, together and evenly, the bodies
    /// following by steps short enough to keep to the way it is put together,
    /// and straight on where two ways meet (one motion for all the frames: how
    /// it came there says how to go on). Where it goes no further, or a limit of
    /// a joint stops it, it stops there (`reached` false) and the values are
    /// where it got. The answer has, of each frame, the values, how it ended,
    /// the iterations, and the poses if asked for; the same request comes out
    /// the same every time.
    Drive {
        /// What to take where, frame after frame: `[[{"constraint": "motor",
        /// "value": 1.57}], [{"constraint": "motor", "value": 3.14}]]`.
        frames: Vec<Vec<DriveTo>>,
        /// Whether each frame's answer has where each body is then.
        poses: Option<bool>,
        /// Whether it stops where two bodies that carry shapes (`shapes`)
        /// come to touch, as at a limit: it takes none further into each
        /// other. Each frame's answer then names the pairs that touch where
        /// it stopped (`touching`).
        contact: Option<bool>,
    },
    /// Give a body the shapes it carries, in its own coordinates (none takes
    /// them away): `{"Sphere": {"center": [x, y, z], "radius": r}}`,
    /// `{"Capsule": {"a": […], "b": […], "radius": r}}`, `{"Cylinder": {"a":
    /// […], "b": […], "radius": r}}` (flat ends), `{"Cuboid": {"center": […],
    /// "half": [x, y, z], "rotation": [x, y, z, w]}}`, `{"Hull": {"points":
    /// [[…], …]}}` (the convex hull), `{"Mesh": {"points": [[…], …],
    /// "triangles": [[i, j, k], …]}}` (a closed surface, as the part is, not
    /// convex: each triangle counter-clockwise seen from outside). The
    /// queries `interference` and `clearance` read them, and a `drive` or a
    /// `drag` with `contact`.
    Shapes {
        body: Ref,
        shapes: Vec<gcs::rigid3d::Shape>,
    },
    /// Drag bodies by points of them, frame by frame, the way the assembly
    /// moves: each grip as near its cursor as the constraints let it. The
    /// answer has what each frame did (`reached`, `tracking_error`, …), and
    /// the poses if asked for.
    Drag {
        /// The points taken hold of: `{"body": "arm", "point": [x, y, z]}`,
        /// in the body's own coordinates.
        grips: Vec<GripAt>,
        /// Where each grip is to go, frame after frame, one cursor for each in
        /// turn: `{"At": [x, y, z]}`, or `{"On": {"origin": [x, y, z],
        /// "direction": [x, y, z]}}`, the line under a pixel of a view.
        frames: Vec<Vec<gcs::rigid3d::Cursor>>,
        /// Whether each frame's answer has where each body is then.
        poses: Option<bool>,
        /// Whether it stops where two bodies that carry shapes (`shapes`)
        /// come to touch: it takes none further into each other. Each
        /// frame's answer then names the pairs that touch (`touching`).
        contact: Option<bool>,
    },
    /// Move the bodies to another pose the constraints allow: the one
    /// numbered `index` (from 0) of those the query `alternatives` gives with
    /// the same `count` and `tries` (the same every time).
    TakeAlternative {
        index: usize,
        count: Option<usize>,
        tries: Option<usize>,
    },
    /// Make bodies one rigid body: from now on they keep the poses they have
    /// to each other now, and a solve takes them as one body (six unknowns
    /// for all of them). The answer has the group's number.
    Group { bodies: Vec<Ref> },
    /// Let the bodies of rigid group `group` move apart again.
    Ungroup { group: usize },
    /// Put another assembly into this one as a sub-assembly named `name`:
    /// `assembly` is the model of an assembly (as the answer of an edit
    /// gives one), its bodies and constraints new ones here, its names
    /// under `name` (`"crank/hinge"`), placed by the frame `at` (`{"origin":
    /// [x, y, z], "rotation": [x, y, z, w]}`, none for where it is). Rigid
    /// (the default), it is one rigid group and its constraints come in
    /// suppressed: it is solved as it stands. Flexible, its constraints are
    /// enforced. Either way it comes in free: what it grounds holds its
    /// bodies to each other, and the constraints here place it. The answer
    /// has its bodies here, by name or number.
    Insert {
        name: String,
        #[cfg_attr(feature = "schema", schemars(with = "serde_json::Map<String, Value>"))]
        assembly: Value,
        at: Option<gcs::rigid3d::Frame>,
        rigid: Option<bool>,
    },
    /// Keep a curve for cams and paths to run on (`{"Cam": {"body1": "cam",
    /// "frame": {…}, "profile": 0, "body2": "follower", "point": [0, 0, 0],
    /// "radius": 0.3}}`, `{"Path": {…}}`): the entity `entity` (its name or
    /// number) of the 2D sketch `sketch` (the model of a sketch, as the
    /// answer of an edit gives one): a line, a circle, an arc, an ellipse or
    /// an arc of one, a piece of a hyperbola or a parabola, a spline or an
    /// offset. The answer has its number, which a cam or a path names as its
    /// `profile`.
    AddProfile {
        #[cfg_attr(feature = "schema", schemars(with = "serde_json::Map<String, Value>"))]
        sketch: Value,
        entity: Ref,
    },
    /// Take out what was removed and number the rest anew (names stay).
    Compact,
}

/// Where a drive is to take a value.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub(super) struct DriveTo {
    /// The drive, or another constraint with a value: its name or number.
    constraint: Ref,
    /// What it is to come to.
    value: f64,
}

/// A point of a body taken hold of.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub(super) struct GripAt {
    /// The body: its name or number.
    body: Ref,
    /// The point, in the body's own coordinates.
    point: [f64; 3],
}

/// A question about an assembly.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "query", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum AssemblyQuery {
    /// Every body (where it is, how it is turned) and every constraint (what
    /// it is, its state, its value).
    Describe,
    /// The degrees of freedom left.
    Dof,
    /// Degrees of freedom, and the constraints that are redundant, that
    /// conflict, and that depend on each other.
    Diagnose,
    /// How each body (well-, under-, over-defined) and each constraint (met,
    /// redundant, conflicting, …) stands.
    Status,
    /// The sets of constraints that cannot all hold, each with the one to take
    /// out.
    Conflicts,
    /// How each body that is not fully defined can still move.
    Freedoms,
    /// What is wrong with the assembly, and what would mend it: each
    /// conflict, with the value each of its dimensions and drives would mend
    /// it at and the constraints that could go; each redundant constraint;
    /// the bodies that can still move. Each fix is an edit as
    /// `edit_assembly` takes it.
    Advise,
    /// Other poses of an assembly its constraints define (no freedom left),
    /// the nearest first: the other way a linkage goes together. Each with
    /// how far it is, and where each body is and how it is turned. None for
    /// an assembly that can still move.
    Alternatives {
        /// How many at most: 8 if none.
        count: Option<usize>,
        /// How many starts to look from: 32 if none (at most 1000).
        tries: Option<usize>,
    },
    /// How each body's pose follows the dimensions and drives where the
    /// bodies are: per body, the rates of its move along X, Y and Z and of
    /// its turn about its own x, y and z axes, each how far it goes per unit
    /// change of each dimension or drive it depends on, or none where it is
    /// not determined.
    Derivatives,
    /// What adding a constraint would do (independent, redundant,
    /// conflicting), without adding it.
    WouldAdd {
        /// The constraint, as `constrain` takes it.
        constraint: Value,
    },
    /// Which bodies (of those that carry shapes) go into each other where
    /// they stand, or come nearer than `gap`: each pair once, the lower
    /// first, with how far apart they are (below nothing: how far into each
    /// other, the least way to part them) and the points of each that is
    /// measured between.
    Interference { gap: Option<f64> },
    /// How far apart two bodies are where they stand (below nothing: how
    /// far into each other), and the points of each that is measured
    /// between; nothing where either carries no shapes.
    Clearance { a: Ref, b: Ref },
    /// What a constraint of the assembly (its name or number) or one not
    /// added (a constraint, with any value) measures where the bodies are.
    Measure {
        /// A name, a number, or a constraint.
        constraint: Value,
    },
    /// Drives and dimensions that would define the assembly fully as it
    /// stands, as constraints `constrain` takes: a drive of each coordinate of
    /// each joint, a body held where it is, distances from a body's points to
    /// those of one that is held. Each takes a freedom no other does.
    AutoDimensions,
    /// How fast what `of` measures changes with each dimension and drive of
    /// the assembly; none where that is not determined.
    Sensitivities {
        /// A dimension not added (a `Distance`, an `Angle`, a `Drive`, a
        /// `Mate`'s gap or angle, with any value).
        of: Value,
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

/// The fields of constraint kind `kind` that are a body.
const BODIES: [&str; 4] = ["body", "body1", "body2", "mirror_body"];

/// The fields of constraint kind `kind` that are a joint (a constraint).
fn joints(kind: &str) -> &'static [&'static str] {
    match kind {
        "Drive" | "Limit" => &["joint"],
        "Gear" | "Coupling" => &["joint1", "joint2"],
        "Rack" => &["pinion", "slide"],
        _ => &[],
    }
}

impl Calls for Assembly {
    const ENTITY: &'static str = "body";
    const ENTITIES: &'static str = "bodies";

    fn entity_ref(&self, id: usize) -> Value {
        (self.system.names().entity(id)).map_or_else(|| id.into(), Value::from)
    }

    fn constraint_ref(&self, index: usize) -> Value {
        (self.system.names().constraint(index)).map_or_else(|| index.into(), Value::from)
    }

    fn is_constraint_removed(&self, index: usize) -> bool {
        self.system.constraint_state(index) == ConstraintState::Removed
    }
}

impl Assembly {
    fn body_of(&self, r: &Ref) -> Result<usize> {
        let id = r.number("body", |name| self.system.names().entity_named(name))?;
        self.body(id)?;
        Ok(id)
    }

    fn constraint_of(&self, r: &Ref) -> Result<usize> {
        let c = r.number("constraint", |name| {
            self.system.names().constraint_named(name)
        })?;
        self.constraint_slot(c)?;
        Ok(c)
    }

    /// The constraint `value` stands for, its bodies and joints by number or
    /// by name.
    fn constraint_from(&self, value: Value) -> Result<Constraint> {
        let Value::Object(map) = value else {
            return Err(Error::new(
                "a constraint is an object of one kind: {\"Distance\": {…}}",
            ));
        };
        let mut resolved = Map::new();
        for (kind, mut fields) in map {
            if let Some(fields) = fields.as_object_mut() {
                for field in BODIES {
                    if let Some(Value::String(name)) = fields.get(field) {
                        let body = self.body_of(&Ref::Name(name.clone()))?;
                        fields.insert(field.into(), body.into());
                    }
                }
                for &field in joints(&kind) {
                    if let Some(Value::String(name)) = fields.get(field) {
                        let joint = self.constraint_of(&Ref::Name(name.clone()))?;
                        fields.insert(field.into(), joint.into());
                    }
                }
            }
            resolved.insert(kind, fields);
        }
        let kind: ConstraintKind =
            serde_json::from_value(Value::Object(resolved)).map_err(read_error)?;
        Ok(Constraint::new(kind))
    }

    /// Constraint `c` written out, its bodies and joints called as an answer
    /// calls them.
    fn named(&self, c: &Constraint) -> Value {
        let mut written = serde_json::to_value(c.kind).expect("a constraint is JSON");
        if let Some(map) = written.as_object_mut() {
            for (kind, fields) in map.iter_mut() {
                let Some(fields) = fields.as_object_mut() else {
                    continue;
                };
                for field in BODIES {
                    if let Some(id) = fields.get(field).and_then(Value::as_u64) {
                        fields.insert(field.into(), self.entity_ref(id as usize));
                    }
                }
                for &field in joints(kind) {
                    if let Some(index) = fields.get(field).and_then(Value::as_u64) {
                        fields.insert(field.into(), self.constraint_ref(index as usize));
                    }
                }
            }
        }
        written
    }

    /// Adds `c`, named `name` if given; what it is called.
    fn added_constraint(&mut self, c: Constraint, name: Option<String>) -> Result<Value> {
        self.fits(&c)?;
        let index = self.system.add_constraint(c);
        if let Some(name) = name {
            let named = self.system.set_constraint_name(index, name.clone());
            named.map_err(|e| {
                Error::new(format!("constraint {index} cannot be named {name:?}: {e}"))
            })?;
        }
        Ok(json!({ "constraint": self.constraint_ref(index) }))
    }

    /// The assembly on the move, from where its bodies are.
    fn motion(&self) -> gcs::rigid3d::Motion {
        let (positions, rotations) = (self.positions.clone(), self.rotations.clone());
        gcs::rigid3d::Motion::new(&self.system, positions, rotations)
    }

    /// Where each body that is there is as `motion` has it, by name.
    fn poses_of(&self, motion: &gcs::rigid3d::Motion) -> Value {
        let (positions, rotations) = motion.poses();
        let bodies = (0..self.system.num_components)
            .filter(|&b| !self.system.is_component_removed(b))
            .map(|b| {
                json!({
                    "body": self.entity_ref(b),
                    "position": positions[b].to_array(),
                    "rotation": rotations[b].to_array(),
                })
            });
        Value::Array(bodies.collect())
    }

    /// What `c` measures where the bodies are: added to a copy, if it is not
    /// of the assembly.
    fn measured(&self, c: &Constraint) -> Result<Option<f64>> {
        self.fits(c)?;
        let mut probe = self.system.clone();
        let index = probe.add_constraint(*c);
        Ok(probe.measure(index, &self.positions, &self.rotations))
    }

    fn made(&mut self, edit: AssemblyEdit) -> Result<Value> {
        let done = json!({});
        Ok(match edit {
            AssemblyEdit::AddBody {
                position,
                rotation,
                scale,
                name,
            } => {
                let id = self.add_body(
                    position.unwrap_or([0.0; 3]),
                    rotation.unwrap_or([0.0, 0.0, 0.0, 1.0]),
                    scale.unwrap_or(1.0),
                )?;
                if let Some(name) = name {
                    let named = self.system.set_component_name(id, name.clone());
                    named.map_err(|e| {
                        Error::new(format!("body {id} cannot be named {name:?}: {e}"))
                    })?;
                }
                json!({ "body": self.entity_ref(id) })
            }
            AssemblyEdit::Scale { body, scale } => {
                self.set_body_scale(self.body_of(&body)?, scale)?;
                done
            }
            AssemblyEdit::Place {
                body,
                position,
                rotation,
            } => {
                self.place(self.body_of(&body)?, position, rotation)?;
                done
            }
            AssemblyEdit::Ground { body, name } => {
                let id = self.body_of(&body)?;
                let c = Constraint::new(ConstraintKind::Fixed {
                    body: id,
                    position: self.positions[id],
                    orientation: Some(self.rotations[id]),
                });
                self.added_constraint(c, name)?
            }
            AssemblyEdit::Constrain { constraint, name } => {
                let c = self.constraint_from(constraint)?;
                self.added_constraint(c, name)?
            }
            AssemblyEdit::RemoveBody { body } => {
                let id = self.body_of(&body)?;
                // What goes is called as it was before it went.
                let before = self.clone();
                let removed = self.system.remove_component(id);
                json!({ "removed": before.constraint_refs(&removed) })
            }
            AssemblyEdit::RemoveConstraint { constraint } => {
                let c = self.constraint_of(&constraint)?;
                self.system.remove_constraint(c);
                done
            }
            AssemblyEdit::SetValue { constraint, value } => {
                let c = self.constraint_of(&constraint)?;
                finite("a value", &[value])?;
                if !self.system.set_constraint_value(c, value) {
                    return Err(Error::new(format!("constraint {c} has no value to set")));
                }
                done
            }
            AssemblyEdit::Enable {
                constraint,
                enabled,
            } => {
                let c = self.constraint_of(&constraint)?;
                self.system.set_constraint_enabled(c, enabled);
                done
            }
            AssemblyEdit::NameBody { body, name } => {
                let id = self.body_of(&body)?;
                let named = self.system.set_component_name(id, name.clone());
                named
                    .map_err(|e| Error::new(format!("body {id} cannot be named {name:?}: {e}")))?;
                done
            }
            AssemblyEdit::NameConstraint { constraint, name } => {
                let c = self.constraint_of(&constraint)?;
                let named = self.system.set_constraint_name(c, name.clone());
                named.map_err(|e| {
                    Error::new(format!("constraint {c} cannot be named {name:?}: {e}"))
                })?;
                done
            }
            AssemblyEdit::Solve { options, seconds } => {
                let mut options = options.unwrap_or_default();
                finite("a tolerance", &[options.tolerance])?;
                if let Some(stop) = super::stop_after(seconds)? {
                    options.stop = stop;
                }
                json!({ "outcome": self.solve_with(options) })
            }
            AssemblyEdit::Drive {
                frames,
                poses,
                contact,
            } => {
                // Every frame is checked before any is made.
                let mut asked: Vec<Vec<(usize, f64)>> = Vec::with_capacity(frames.len());
                for frame in &frames {
                    let mut one: Vec<(usize, f64)> = Vec::with_capacity(frame.len());
                    for d in frame {
                        let c = self.constraint_of(&d.constraint)?;
                        self.drivable(c, d.value)?;
                        if one.iter().any(|&(other, _)| other == c) {
                            return Err(Error::new(format!(
                                "constraint {c} is driven twice in a frame"
                            )));
                        }
                        one.push((c, d.value));
                    }
                    asked.push(one);
                }
                let mut motion = self.motion();
                if contact == Some(true) {
                    motion.stop_at_contact(Some(Vec::new()));
                }
                let mut made = Vec::with_capacity(asked.len());
                for one in &asked {
                    let frame = motion.drive_to(one);
                    let mut answer = json!({
                        "reached": frame.reached,
                        "values": frame.values,
                        "status": frame.status,
                        "residual": frame.residual,
                        "iterations": frame.iterations,
                    });
                    if contact == Some(true) {
                        let touching: Vec<Value> = (frame.touching.iter())
                            .map(|&(a, b)| json!([self.entity_ref(a), self.entity_ref(b)]))
                            .collect();
                        answer["touching"] = touching.into();
                    }
                    if poses == Some(true) {
                        answer["poses"] = self.poses_of(&motion);
                    }
                    made.push(answer);
                }
                (self.positions, self.rotations) = motion.poses();
                // What is driven keeps what it came to.
                for one in &asked {
                    for &(c, _) in one {
                        if let Some(value) = motion.system().constraint_value(c) {
                            self.system.set_constraint_value(c, value);
                        }
                    }
                }
                json!({ "frames": made })
            }
            AssemblyEdit::Drag {
                grips,
                frames,
                poses,
                contact,
            } => {
                if grips.is_empty() {
                    return Err(Error::new("a drag of no grip"));
                }
                let mut held = Vec::with_capacity(grips.len());
                for g in &grips {
                    finite("a grip", &g.point)?;
                    let body = self.body_of(&g.body)?;
                    held.push(gcs::rigid3d::Grip {
                        body,
                        point: g.point.into(),
                    });
                }
                // Every frame is checked before any is made.
                for (k, frame) in frames.iter().enumerate() {
                    if frame.len() != held.len() {
                        return Err(Error::new(format!(
                            "frame {k} has {} cursors for {} grips: one each",
                            frame.len(),
                            held.len()
                        )));
                    }
                    frame.iter().try_for_each(super::cursor_fits)?;
                }
                let mut motion = self.motion();
                if contact == Some(true) {
                    motion.stop_at_contact(Some(Vec::new()));
                }
                let mut made = Vec::with_capacity(frames.len());
                for frame in &frames {
                    let drags: Vec<_> = held.iter().copied().zip(frame.iter().copied()).collect();
                    let mut answer = json!(motion.drag_to(&drags));
                    if contact == Some(true) {
                        let touching: Vec<Value> = (motion.touching().into_iter())
                            .map(|(a, b)| json!([self.entity_ref(a), self.entity_ref(b)]))
                            .collect();
                        answer["touching"] = touching.into();
                    }
                    if poses == Some(true) {
                        answer["poses"] = self.poses_of(&motion);
                    }
                    made.push(answer);
                }
                (self.positions, self.rotations) = motion.poses();
                json!({ "frames": made })
            }
            AssemblyEdit::TakeAlternative {
                index,
                count,
                tries,
            } => {
                let (count, tries) = super::asked_alternatives(count, tries)?;
                let found = gcs::rigid3d::assembly_alternatives(
                    &self.system,
                    &self.positions,
                    &self.rotations,
                    count,
                    tries,
                );
                let Some(taken) = found.into_iter().nth(index) else {
                    return Err(Error::new(format!("there is no alternative {index}")));
                };
                (self.positions, self.rotations) = poses(&taken.params);
                json!({ "distance": taken.distance })
            }
            AssemblyEdit::Group { bodies } => {
                let ids = (bodies.iter().map(|b| self.body_of(b))).collect::<Result<Vec<_>>>()?;
                let (positions, rotations) = (&self.positions, &self.rotations);
                let group = self.system.add_rigid_group(&ids, positions, rotations);
                let group = group.map_err(|e| Error::new(format!("no rigid group: {e}")))?;
                json!({ "group": group })
            }
            AssemblyEdit::Ungroup { group } => {
                if !self.system.remove_rigid_group(group) {
                    return Err(Error::new(format!("there is no rigid group {group}")));
                }
                done
            }
            AssemblyEdit::Insert {
                name,
                assembly,
                at,
                rigid,
            } => {
                let read = super::model_of(assembly)
                    .map_err(|e| Error::new(format!("not an assembly: {e}")))?;
                let gcs::interchange::Model::Assembly {
                    system,
                    positions,
                    rotations,
                } = read
                else {
                    return Err(Error::new("not an assembly: another kind of model"));
                };
                let at = at.unwrap_or(gcs::rigid3d::Frame::new(DVec3::ZERO, DQuat::IDENTITY));
                finite("a frame", &at.origin.to_array())?;
                let at = gcs::rigid3d::Frame::new(at.origin, turn(at.rotation.to_array())?);
                let first = self.system.num_components;
                let inserted = self.system.add_subassembly(
                    &name,
                    &system,
                    &positions,
                    &rotations,
                    at,
                    rigid.unwrap_or(true),
                );
                let inserted = inserted.map_err(|e| Error::new(format!("no sub-assembly: {e}")))?;
                self.positions.extend(&inserted.positions);
                self.rotations.extend(&inserted.rotations);
                let bodies: Vec<Value> = (first..self.system.num_components)
                    .map(|b| self.entity_ref(b))
                    .collect();
                json!({ "subassembly": inserted.subassembly, "bodies": bodies })
            }
            AssemblyEdit::AddProfile { sketch, entity } => {
                let read = super::model_of(sketch)
                    .map_err(|e| Error::new(format!("not a sketch: {e}")))?;
                let gcs::interchange::Model::Sketch { sketch } = read else {
                    return Err(Error::new("not a sketch: another kind of model"));
                };
                let id = entity.number("entity", |name| sketch.names().entity_named(name))?;
                let Some(curve) = sketch.curve(id) else {
                    return Err(Error::new(format!(
                        "entity {id} of the sketch is no curve a cam can run on"
                    )));
                };
                json!({ "profile": self.system.add_profile(curve) })
            }
            AssemblyEdit::Shapes { body, shapes } => {
                let id = self.body_of(&body)?;
                let wrong =
                    (shapes.iter().enumerate()).find_map(|(k, s)| s.defect().map(|why| (k, why)));
                if let Some((k, why)) = wrong {
                    return Err(Error::new(format!("shape {k} {why}")));
                }
                self.system.set_shapes(id, shapes);
                json!({ "shapes": self.system.shapes(id).len() })
            }
            AssemblyEdit::Compact => {
                let r = self.compact();
                json!({ "renumbering": { "bodies": r.entities, "constraints": r.constraints } })
            }
        })
    }

    /// Every body, with its pose, and every constraint, with what it is, its
    /// state and its value.
    fn describe(&self) -> Value {
        let sys = &self.system;
        let bodies = (0..sys.num_components)
            .filter(|&b| !sys.is_component_removed(b))
            .map(|b| {
                let mut d = json!({
                    "body": self.entity_ref(b),
                    "position": self.positions[b].to_array(),
                    "rotation": self.rotations[b].to_array(),
                });
                if sys.component_scale(b) != 1.0 {
                    d["scale"] = sys.component_scale(b).into();
                }
                d
            });
        let constraints = (0..sys.constraints.len())
            .filter(|&c| !self.is_constraint_removed(c))
            .map(|c| {
                let mut d = json!({
                    "constraint": self.constraint_ref(c),
                    "is": self.named(&sys.constraints[c]),
                    "state": sys.constraint_state(c),
                });
                if let Some(value) = sys.constraint_value(c) {
                    d["value"] = value.into();
                }
                if let Some(now) = sys.measure(c, &self.positions, &self.rotations) {
                    d["measured"] = now.into();
                }
                d
            });
        let groups = (0..sys.rigid_group_count())
            .filter(|&g| !sys.rigid_group(g).is_empty())
            .map(|g| {
                let bodies: Vec<Value> = (sys.rigid_group(g).iter())
                    .map(|m| self.entity_ref(m.body))
                    .collect();
                json!({ "group": g, "bodies": bodies })
            });
        let subassemblies = sys.subassemblies().iter().map(|sub| {
            let bodies: Vec<Value> = (sub.bodies.iter().flatten())
                .map(|&b| self.entity_ref(b))
                .collect();
            json!({ "name": sub.name, "rigid": sub.rigid, "bodies": bodies })
        });
        let mut out = json!({
            "bodies": bodies.collect::<Vec<_>>(),
            "constraints": constraints.collect::<Vec<_>>(),
        });
        let groups: Vec<Value> = groups.collect();
        if !groups.is_empty() {
            out["groups"] = groups.into();
        }
        let subassemblies: Vec<Value> = subassemblies.collect();
        if !subassemblies.is_empty() {
            out["subassemblies"] = subassemblies.into();
        }
        out
    }
}

/// The poses the numbers `params` are: per body `x y z` of its position,
/// then `x y z w` of its rotation.
fn poses(params: &[f64]) -> (Vec<DVec3>, Vec<DQuat>) {
    let bodies = params.chunks(7);
    let positions = bodies.clone().map(|b| DVec3::new(b[0], b[1], b[2]));
    let rotations = bodies.map(|b| DQuat::from_xyzw(b[3], b[4], b[5], b[6]));
    (positions.collect(), rotations.collect())
}

impl Agent for Assembly {
    type Edit = AssemblyEdit;
    type Query = AssemblyQuery;

    fn empty() -> Self {
        Assembly::default()
    }

    fn read(model: Model) -> Result<Self> {
        match model {
            Model::Assembly {
                system,
                positions,
                rotations,
            } => Ok(Assembly::of(*system, positions, rotations)),
            other => Err(other_family(&other, "assembly")),
        }
    }

    fn write(&self) -> Model {
        self.model()
    }

    fn make(&mut self, edit: AssemblyEdit) -> Result<Value> {
        self.made(edit)
    }

    fn ask(&self, query: AssemblyQuery) -> Result<Value> {
        let (sys, at, turned) = (&self.system, &self.positions, &self.rotations);
        Ok(match query {
            AssemblyQuery::Evaluate { reference, options } => {
                super::evaluated(&self.write(), reference, options)?
            }
            AssemblyQuery::Variants {
                variants,
                options,
                geometry,
            } => {
                let slot = |c: Value| {
                    let r: Ref = serde_json::from_value(c).map_err(read_error)?;
                    let c = self.constraint_of(&r)?;
                    match sys.constraint_value(c) {
                        Some(_) => Ok(c),
                        None => Err(Error::new(format!(
                            "constraint {c} has no value to give: no dimension or drive"
                        ))),
                    }
                };
                let variants = super::variants_of(variants, &slot)?;
                let options = PoseSolveOptions::from(&super::solve_options(options)?);
                let solved =
                    gcs::rigid3d::assembly_solve_variants(sys, at, turned, &variants, &options);
                let each = solved.into_iter().map(|r| {
                    let mut d = json!({
                        "outcome": {
                            "converged": r.converged,
                            "status": r.status,
                            "residual": r.residual,
                            "iterations": r.iterations,
                        }
                    });
                    if geometry == Some(true) {
                        let bodies: Vec<Value> = (0..sys.num_components)
                            .filter(|&b| !sys.is_component_removed(b))
                            .map(|b| {
                                json!({
                                    "body": self.entity_ref(b),
                                    "position": r.positions[b].to_array(),
                                    "rotation": r.rotations[b].to_array(),
                                })
                            })
                            .collect();
                        d["bodies"] = bodies.into();
                    }
                    d
                });
                Value::Array(each.collect())
            }
            AssemblyQuery::Describe => self.describe(),
            AssemblyQuery::Dof => gcs::rigid3d::diagnose_assembly(sys, at, turned).dof.into(),
            AssemblyQuery::Diagnose => {
                super::diagnosis(&gcs::rigid3d::diagnose_assembly(sys, at, turned), self)
            }
            AssemblyQuery::Status => {
                super::status(&gcs::rigid3d::assembly_status(sys, at, turned), self)
            }
            AssemblyQuery::Conflicts => {
                super::conflicts(&gcs::rigid3d::assembly_conflicts(sys, at, turned), self)
            }
            AssemblyQuery::Freedoms => {
                super::freedoms(gcs::rigid3d::assembly_freedoms(sys, at, turned), self)
            }
            AssemblyQuery::Alternatives { count, tries } => {
                let (count, tries) = super::asked_alternatives(count, tries)?;
                let found = gcs::rigid3d::assembly_alternatives(sys, at, turned, count, tries);
                let each = found.iter().map(|a| {
                    let (pos, rot) = poses(&a.params);
                    let bodies: Vec<Value> = (0..sys.num_components)
                        .filter(|&b| !sys.is_component_removed(b))
                        .map(|b| {
                            json!({
                                "body": self.entity_ref(b),
                                "position": pos[b].to_array(),
                                "rotation": rot[b].to_array(),
                            })
                        })
                        .collect();
                    json!({ "distance": a.distance, "bodies": bodies })
                });
                Value::Array(each.collect())
            }
            AssemblyQuery::Derivatives => {
                let all = gcs::rigid3d::assembly_derivatives(sys, at, turned);
                let each = (0..sys.num_components)
                    .filter(|&b| !sys.is_component_removed(b))
                    .map(|b| {
                        let rates = |k: std::ops::Range<usize>| -> Vec<Value> {
                            k.map(|k| super::rates(&all[6 * b + k], self)).collect()
                        };
                        json!({ "body": self.entity_ref(b), "move": rates(0..3), "turn": rates(3..6) })
                    });
                Value::Array(each.collect())
            }
            AssemblyQuery::Advise => super::advice(
                &gcs::rigid3d::advise_assembly(sys, at, turned),
                &gcs::rigid3d::diagnose_assembly(sys, at, turned).dependency_groups,
                self,
                &|c, e| super::of_constraint(self, c, e),
                &|k| self.named(k),
            ),
            AssemblyQuery::Interference { gap } => {
                let gap = gap.unwrap_or(0.0);
                if !(gap.is_finite() && gap >= 0.0) {
                    return Err(Error::new(format!(
                        "a gap of {gap}: a number, nothing or more"
                    )));
                }
                (gcs::rigid3d::interference(sys, at, turned, gap).iter())
                    .map(|i| {
                        json!({
                            "a": self.entity_ref(i.a),
                            "b": self.entity_ref(i.b),
                            "distance": i.clearance.distance,
                            "on_a": i.clearance.on_a.to_array(),
                            "on_b": i.clearance.on_b.to_array(),
                        })
                    })
                    .collect()
            }
            AssemblyQuery::Clearance { a, b } => {
                let (a, b) = (self.body_of(&a)?, self.body_of(&b)?);
                match gcs::rigid3d::clearance(sys, at, turned, a, b) {
                    None => Value::Null,
                    Some(c) => json!({
                        "distance": c.distance,
                        "on_a": c.on_a.to_array(),
                        "on_b": c.on_b.to_array(),
                    }),
                }
            }
            AssemblyQuery::AutoDimensions => {
                let offered = gcs::rigid3d::assembly_auto_dimensions(sys, at, turned);
                offered.iter().map(|c| self.named(c)).collect()
            }
            AssemblyQuery::WouldAdd { constraint } => {
                let c = self.constraint_from(constraint)?;
                self.fits(&c)?;
                let probe = gcs::rigid3d::assembly_what_if(sys, at, turned);
                serde_json::to_value(probe.would_add(&c)).expect("JSON")
            }
            AssemblyQuery::Measure { constraint } => match constraint {
                Value::Object(_) => self.measured(&self.constraint_from(constraint)?)?.into(),
                other => {
                    let r: Ref = serde_json::from_value(other).map_err(read_error)?;
                    sys.measure(self.constraint_of(&r)?, at, turned).into()
                }
            },
            AssemblyQuery::Sensitivities { of } => {
                let driven = self.constraint_from(of)?;
                self.fits(&driven)?;
                match gcs::rigid3d::assembly_sensitivities(sys, at, turned, &driven) {
                    None => Value::Null,
                    Some(slopes) => (slopes.into_iter())
                        .map(|(c, slope)| json!({ "constraint": self.constraint_ref(c), "slope": slope }))
                        .collect(),
                }
            }
        })
    }
}
