//! The WebAssembly binding of `gcs`: a typed class for each family to build,
//! solve, diagnose and move a call at a time — `Sketch` (2D, dragged),
//! `SpaceSketch` (3D, with its workplanes, dragged) and `Assembly` (rigid
//! bodies, driven and dragged by a `Motion`), each of which also takes one
//! edit or query by name at a time (`edit`, `query`) — and `request`, one
//! JSON request in and one answer out (see `gcs_host::agent`: edits and
//! queries of a model of any family by name, and the solves and diagnoses of
//! every family).
//!
//! ```sh
//! cargo build -p gcs-wasm --target wasm32-unknown-unknown --profile wasm
//! wasm-bindgen --target nodejs --remove-name-section --out-dir bindings/wasm/pkg \
//!     target/wasm32-unknown-unknown/wasm/gcs_wasm.wasm
//! node bindings/wasm/test.mjs
//! node bindings/wasm/agreement.mjs
//! node bindings/wasm/planegcs_check.mjs
//! ```
//!
//! (`--target web` or `bundler` for a browser; the TypeScript types are made
//! with the JavaScript.) The `wasm` profile (in the workspace's `Cargo.toml`)
//! makes it 5.0 MB, 1.5 gzipped. It solves as a native build does, to the
//! last bit: `agreement.mjs` solves documents of the 2D corpus a native build
//! solved (`agreement.json`) and compares every number. `planegcs.mjs` turns
//! a sketch in planegcs's JSON into a request (`docs/FROM_PLANEGCS.md`), and
//! `planegcs_check.mjs` solves its cases as planegcs solved them.
//!
//! ```js
//! const sk = new Sketch();
//! const line = sk.addLine(0, 0, 4, 1);
//! sk.addConstraint({ Fixed: { point: sk.lineStart(line), x: 0, y: 0 } });
//! sk.addConstraint({ Horizontal: line });
//! sk.solve();                                   // { converged: true, … }
//! const drag = sk.beginDrag([sk.lineEnd(line)], 30);  // 30 iterations a frame
//! sk.dragTo(drag, [3, 2]);                      // { reached: false, tracking_error: 2, … }
//! sk.endDrag(drag);
//! sk.pointCoords(sk.lineEnd(line));             // [3, 0]: it stays level
//!
//! const asm = new Assembly();
//! const base = asm.addBody(), arm = asm.addBody();
//! asm.ground(base);
//! const frame = { origin: [0, 0, 0], rotation: [0, 0, 0, 1] };
//! const hinge = asm.addConstraint({ Joint: { body1: base, frame1: frame,
//!   body2: arm, frame2: frame, joint: "Revolute" } });
//! const motor = asm.addConstraint({ Drive: { joint: hinge, coordinate: "Angle", value: 0 } });
//! const motion = asm.beginMotion();
//! asm.driveTo(motion, [[motor, 1.5]]);           // { reached: true, … }
//! asm.pose(arm).rotation;                         // a turn of 1.5 about z
//! ```
//!
//! What is more than a number (a point, a constraint, options, results)
//! goes in and comes out as a plain object of the JSON of
//! `gcs::interchange`: a point is `{ LineStart: 3 }`, a constraint
//! `{ PointDistance: { p1: { Point: 0 }, p2: { Point: 1 }, distance: 5 } }`.
//! A call given what does not fit the sketch (an id past the end, a point of
//! the wrong kind of entity, a constraint on what is not there, a number that
//! is not finite) throws an `Error` that says what is wrong and changes
//! nothing (the checks are those of `gcs-host`, which the Python binding
//! shares). A panic of the solver itself, which no input should be able to
//! cause, throws an `Error` that says so; the module is not to be used after
//! one, but loaded again.

use serde::de::DeserializeOwned;
use serde::Serialize;
use wasm_bindgen::prelude::*;

/// Answers a request, a JSON text, with a JSON text: edits or queries of a
/// sketch by name, a solve, a diagnosis, or an error with a message.
#[wasm_bindgen]
pub fn request(text: &str) -> String {
    gcs_host::request(text)
}

#[wasm_bindgen]
extern "C" {
    /// The time in milliseconds since the page or the process began, never
    /// going back.
    #[wasm_bindgen(js_namespace = performance, js_name = now)]
    fn performance_now() -> f64;
}

/// Makes a panic an `Error` thrown to the caller with what it was, rather than
/// a bare `unreachable`. The module is left as the panic left it. And gives
/// the solver JavaScript's clock to keep a solve's time by: the standard
/// library has none here.
#[wasm_bindgen(start)]
fn start() {
    std::panic::set_hook(Box::new(|info| {
        wasm_bindgen::throw_str(&format!(
            "the solver panicked ({info}): please report what led to it; load the module again before using it further"
        ))
    }));
    gcs::Stop::set_clock(|| performance_now() / 1000.0);
}

#[wasm_bindgen(typescript_custom_section)]
const TYPES: &'static str = r#"
/** A point of a sketch: which entity, and which of its points. */
export type PointRef =
  | { Point: number } | { LineStart: number } | { LineEnd: number } | { Center: number }
  | { ArcStart: number } | { ArcEnd: number } | { MajorEnd: number } | { MinorEnd: number }
  | { Vertex: number } | { Focus: number }
  | { Control: { spline: number; index: number } } | { SplineStart: number }
  | { SplineEnd: number } | { OnCurve: number };
/**
 * A constraint as `gcs::constraint::Constraint` is written in JSON: its kind
 * and what it is on, as `{ Horizontal: 3 }`,
 * `{ Coincident: [{ LineEnd: 0 }, { LineStart: 1 }] }` or
 * `{ PointDistance: { p1: { Point: 0 }, p2: { Point: 1 }, distance: 5 } }`.
 */
export type Constraint = { [kind: string]: unknown };
export type EntityKind =
  | "Point" | "Line" | "Circle" | "Arc" | "Ellipse" | "EllipseArc" | "HyperbolaArc"
  | "ParabolaArc" | "Spline" | "Offset" | "Contact" | "Variable";
export type SolveStatus =
  | "Converged" | "ConvergedToPrecision" | "ConvergedRedundant" | "BranchFlip"
  | "MaxIterations" | "Interrupted" | "Stalled" | "Singular" | "Diverged";
/** What is not given is the default: 1e-10, 100, "Restore", 0. */
export interface SolveOptions {
  tolerance?: number;
  max_iterations?: number;
  on_failure?: "Restore" | "KeepLast";
  /** How many times a solve that does not converge is started again from elsewhere. */
  restarts?: number;
}
export interface SolveResult {
  converged: boolean;
  residual: number;
  iterations: number;
  status: SolveStatus;
  satisfied_level: number;
}
export interface DragFrame {
  status: SolveStatus;
  residual: number;
  iterations: number;
  tracking_error: number;
  reached: boolean;
}
export interface Diagnosis {
  dof: number;
  rank: number;
  redundant: number[];
  conflicting: number[];
  partially_redundant: number[];
  dependency_groups: number[][];
}
export type ConstraintStatus =
  | "Met" | "Singular" | "Redundant" | "PartiallyRedundant" | "Unmet"
  | "Conflicting" | "Inactive";
export type EntityStatus =
  | "WellDefined" | "UnderDefined" | "Singular" | "OverDefined" | "Unsolved"
  | "Conflicting";
export interface Status {
  dof: number;
  entities: (EntityStatus | null)[];
  constraints: ConstraintStatus[];
  dependency_groups: number[][];
}
export interface Conflict {
  constraints: number[];
}
export interface Addition {
  verdict: "Independent" | "Redundant" | "PartiallyRedundant" | "Conflicting";
  removes: number;
}
/** Per old entity id and constraint index: the new one, null for what is gone. */
export interface Renumbering {
  entities: (number | null)[];
  constraints: (number | null)[];
}
/** A point, or a direction, in space. */
export type Vec3 = [number, number, number] | ArrayLike<number>;
/** A rotation: the quaternion `[x, y, z, w]`. */
export type Quat = [number, number, number, number] | ArrayLike<number>;
/** A point of a 3D sketch, or of the sketch on one of its workplanes. */
export type SpacePointRef =
  | { Point: number } | { LineStart: number } | { LineEnd: number } | { SphereCenter: number }
  | { CircleCenter: number } | { ArcCenter: number } | { ConeApex: number }
  | { TorusCenter: number } | { Control: { spline: number; index: number } }
  | { OnWorkplane: { workplane: number; point: PointRef } };
/**
 * A constraint of a 3D sketch, as `{ LineLength: { line: 2, length: 5 } }` or
 * `{ PointOnPlane: { point: { Point: 0 }, plane: 1 } }`.
 */
export type SpaceConstraint = { [kind: string]: unknown };
export type SpaceEntityKind =
  | "SpacePoint" | "SpaceLine" | "Plane" | "Sphere" | "Cylinder" | "SpaceCircle"
  | "SpaceArc" | "SpaceSpline" | "Cone" | "Torus" | "Variable" | "Frame";
/**
 * Where a handle or a grip of a drag in space is to go: a point, or the line
 * under a pixel of a view (how far along it is then up to the model).
 */
export type Cursor =
  | Vec3 | { At: Vec3 } | { On: { origin: Vec3; direction: Vec3 } };
/** Where a workplane is; the entity of its frame, for one that moves; its name. */
export interface WorkplaneAt {
  origin: [number, number, number];
  axes: [[number, number, number], [number, number, number]];
  frame: number | null;
  name: string | null;
}
/** Of the 3D sketch, and of the sketch on each workplane. */
export interface SpaceRenumbering {
  sketch: Renumbering;
  workplanes: Renumbering[];
}
/**
 * A constraint of an assembly, as `{ Joint: { body1, frame1, body2, frame2,
 * joint: "Revolute" } }` or `{ Drive: { joint: 2, coordinate: "Angle", value: 0.5 } }`.
 */
export type AssemblyConstraint = { [kind: string]: unknown };
/** Where a body is, and how it is turned. */
export interface Pose {
  position: [number, number, number];
  rotation: [number, number, number, number];
}
/** What is not given is the default: 1e-10, 100, 1, 1e-10, "Restore", 0. */
export interface PoseSolveOptions {
  tolerance?: number;
  max_iterations?: number;
  damping?: number;
  lm_lambda?: number;
  on_failure?: "Restore" | "KeepLast";
  restarts?: number;
}
export interface PoseSolveResult {
  converged: boolean;
  status: SolveStatus;
  iterations: number;
  residual: number;
}
/** Whether the values are those asked for, and the values as they are. */
export interface DriveFrame {
  reached: boolean;
  values: number[];
  status: SolveStatus;
  residual: number;
  iterations: number;
}
/** Per old body and constraint: the new one, null for what is gone. */
export interface AssemblyRenumbering {
  bodies: (number | null)[];
  constraints: (number | null)[];
}
"#;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = JSON, catch)]
    fn stringify(value: &JsValue) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(js_namespace = JSON, catch)]
    fn parse(text: &str) -> Result<JsValue, JsValue>;
}

/// `value`, a plain object, read as a `T` by way of its JSON.
fn from_js<T: DeserializeOwned>(what: &str, value: &JsValue) -> Result<T, JsError> {
    let text = stringify(value).ok().and_then(|text| text.as_string());
    let text = text.ok_or_else(|| JsError::new(&format!("{what}: no value JSON can hold")))?;
    let read = |e: serde_json::Error| JsError::new(&format!("{what}: {e}"));
    // By way of a value, as the requests read theirs: one reader of each type.
    let value: serde_json::Value = serde_json::from_str(&text).map_err(read)?;
    serde_json::from_value(value).map_err(read)
}

/// `value` as a plain object, by way of its JSON.
fn to_js<T: Serialize>(value: &T) -> Result<JsValue, JsError> {
    let text = serde_json::to_string(value).map_err(|e| JsError::new(&e.to_string()))?;
    parse(&text).map_err(|_| JsError::new("an answer JSON.parse would not read"))
}

/// The error of the host, thrown.
fn thrown(e: gcs_host::Error) -> JsError {
    JsError::new(e.message())
}

/// A 2D sketch, built, solved, diagnosed and dragged a call at a time.
#[wasm_bindgen]
#[derive(Default)]
pub struct Sketch {
    host: gcs_host::Sketch,
}

/// An open drag of a sketch: what `beginDrag` gives and `dragTo` and
/// `endDrag` take.
#[wasm_bindgen]
pub struct Drag {
    drag: gcs::Drag,
}

#[wasm_bindgen]
impl Drag {
    /// The points it moves, in the order their cursors are given.
    #[wasm_bindgen(getter, unchecked_return_type = "PointRef[]")]
    pub fn handles(&self) -> Result<JsValue, JsError> {
        to_js(&self.drag.handles())
    }
}

#[wasm_bindgen]
impl Sketch {
    /// An empty sketch.
    #[wasm_bindgen(constructor)]
    pub fn new() -> Sketch {
        Sketch::default()
    }

    /// The sketch of a document of `gcs::interchange` (checked as reading
    /// one is).
    #[wasm_bindgen(js_name = fromJson)]
    pub fn from_json(text: &str) -> Result<Sketch, JsError> {
        let host = gcs_host::Sketch::from_json(text).map_err(thrown)?;
        Ok(Sketch { host })
    }

    /// It as a document of `gcs::interchange`.
    #[wasm_bindgen(js_name = toJson)]
    pub fn to_json(&self) -> Result<String, JsError> {
        self.host.to_json().map_err(thrown)
    }

    /// Adds a point at `(x, y)`; its id.
    #[wasm_bindgen(js_name = addPoint)]
    pub fn add_point(&mut self, x: f64, y: f64) -> Result<usize, JsError> {
        self.host.add_point(x, y).map_err(thrown)
    }

    /// Adds a line from `(x1, y1)` to `(x2, y2)`; its id.
    #[wasm_bindgen(js_name = addLine)]
    pub fn add_line(&mut self, x1: f64, y1: f64, x2: f64, y2: f64) -> Result<usize, JsError> {
        self.host.add_line(x1, y1, x2, y2).map_err(thrown)
    }

    /// Adds a circle about `(cx, cy)` of radius `r`; its id.
    #[wasm_bindgen(js_name = addCircle)]
    pub fn add_circle(&mut self, cx: f64, cy: f64, r: f64) -> Result<usize, JsError> {
        self.host.add_circle(cx, cy, r).map_err(thrown)
    }

    /// Adds an arc about `(cx, cy)` of radius `r`, counter-clockwise from the
    /// angle `start` to `end` (radians); its id.
    #[wasm_bindgen(js_name = addArc)]
    pub fn add_arc(
        &mut self,
        cx: f64,
        cy: f64,
        r: f64,
        start: f64,
        end: f64,
    ) -> Result<usize, JsError> {
        self.host.add_arc(cx, cy, r, start, end).map_err(thrown)
    }

    /// Adds an ellipse about `(cx, cy)`, the end of its major axis at
    /// `(mx, my)`, of minor radius `minor`; its id.
    #[wasm_bindgen(js_name = addEllipse)]
    pub fn add_ellipse(
        &mut self,
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
    ) -> Result<usize, JsError> {
        self.host.add_ellipse(cx, cy, mx, my, minor).map_err(thrown)
    }

    /// Adds the piece of an ellipse about `(cx, cy)`, the end of its major
    /// axis at `(mx, my)`, of minor radius `minor`, from the parameter
    /// `start` counter-clockwise to `end`; its id.
    #[wasm_bindgen(js_name = addEllipseArc)]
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
    ) -> Result<usize, JsError> {
        self.host
            .add_ellipse_arc(cx, cy, mx, my, minor, start, end)
            .map_err(thrown)
    }

    /// Adds a piece of the branch of a hyperbola about `(cx, cy)` whose
    /// vertex is `(mx, my)`, of minor radius `minor`, from the parameter
    /// `start` to `end`; its id.
    #[wasm_bindgen(js_name = addHyperbolaArc)]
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
    ) -> Result<usize, JsError> {
        self.host
            .add_hyperbola_arc(cx, cy, mx, my, minor, start, end)
            .map_err(thrown)
    }

    /// Adds a piece of the parabola with its vertex at `(vx, vy)` and its
    /// focus at `(fx, fy)`, from the parameter `start` to `end`; its id.
    #[wasm_bindgen(js_name = addParabolaArc)]
    pub fn add_parabola_arc(
        &mut self,
        vx: f64,
        vy: f64,
        fx: f64,
        fy: f64,
        start: f64,
        end: f64,
    ) -> Result<usize, JsError> {
        self.host
            .add_parabola_arc(vx, vy, fx, fy, start, end)
            .map_err(thrown)
    }

    /// Adds a point on curve `curve` where it is nearest `(x, y)`; its id
    /// (its point is `{ OnCurve: id }`).
    #[wasm_bindgen(js_name = addContact)]
    pub fn add_contact(&mut self, curve: usize, x: f64, y: f64) -> Result<usize, JsError> {
        self.host.add_contact(curve, x, y).map_err(thrown)
    }

    /// Adds a variable of the value `value`; its id.
    #[wasm_bindgen(js_name = addVariable)]
    pub fn add_variable(&mut self, value: f64) -> Result<usize, JsError> {
        self.host.add_variable(value).map_err(thrown)
    }

    /// Removes entity `id` and every constraint on it; the indices of those.
    #[wasm_bindgen(js_name = removeEntity, unchecked_return_type = "number[]")]
    pub fn remove_entity(&mut self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.remove_entity(id).map_err(thrown)?)
    }

    /// Holds every parameter of entity `id` where it is.
    #[wasm_bindgen(js_name = fixEntity)]
    pub fn fix_entity(&mut self, id: usize) -> Result<(), JsError> {
        self.host.fix_entity(id).map_err(thrown)
    }

    /// Takes out the slots of what was removed and numbers what is left anew:
    /// the new id of every old entity and constraint (null for what is gone).
    #[wasm_bindgen(unchecked_return_type = "Renumbering")]
    pub fn compact(&mut self) -> Result<JsValue, JsError> {
        to_js(&self.host.compact())
    }

    /// Lets every parameter of entity `id` move again.
    #[wasm_bindgen(js_name = unfixEntity)]
    pub fn unfix_entity(&mut self, id: usize) -> Result<(), JsError> {
        self.host.unfix_entity(id).map_err(thrown)
    }

    /// How reluctant entity `id` is to move when something else is dragged.
    #[wasm_bindgen(js_name = setEntityWeight)]
    pub fn set_entity_weight(&mut self, id: usize, weight: f64) -> Result<(), JsError> {
        self.host.set_entity_weight(id, weight).map_err(thrown)
    }

    /// Names entity `id` `name`: no other entity's name, kept through
    /// `compact`, gone with the entity.
    #[wasm_bindgen(js_name = setEntityName)]
    pub fn set_entity_name(&mut self, id: usize, name: &str) -> Result<(), JsError> {
        self.host.set_entity_name(id, name).map_err(thrown)
    }

    /// The name of entity `id`, if it has one.
    #[wasm_bindgen(js_name = entityName)]
    pub fn entity_name(&self, id: usize) -> Option<String> {
        self.host.entity_name(id)
    }

    /// The entity named `name`, if one is.
    #[wasm_bindgen(js_name = entityNamed)]
    pub fn entity_named(&self, name: &str) -> Option<usize> {
        self.host.entity_named(name)
    }

    /// Names constraint `index` `name`, as `setEntityName` an entity.
    #[wasm_bindgen(js_name = setConstraintName)]
    pub fn set_constraint_name(&mut self, index: usize, name: &str) -> Result<(), JsError> {
        self.host.set_constraint_name(index, name).map_err(thrown)
    }

    /// The name of constraint `index`, if it has one.
    #[wasm_bindgen(js_name = constraintName)]
    pub fn constraint_name(&self, index: usize) -> Option<String> {
        self.host.constraint_name(index)
    }

    /// The constraint named `name`, if one is.
    #[wasm_bindgen(js_name = constraintNamed)]
    pub fn constraint_named(&self, name: &str) -> Option<usize> {
        self.host.constraint_named(name)
    }

    /// How many entity slots there are (ids do not shift on removal).
    #[wasm_bindgen(getter, js_name = entityCount)]
    pub fn entity_count(&self) -> usize {
        self.host.entity_count()
    }

    /// The kind of entity `id`.
    #[wasm_bindgen(js_name = entityKind, unchecked_return_type = "EntityKind")]
    pub fn entity_kind(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.entity_kind(id).map_err(thrown)?)
    }

    /// The parameters of entity `id`.
    #[wasm_bindgen(js_name = entityParams, unchecked_return_type = "number[]")]
    pub fn entity_params(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.entity_params(id).map_err(thrown)?)
    }

    /// Every parameter of the sketch, in order.
    #[wasm_bindgen(unchecked_return_type = "number[]")]
    pub fn params(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.params())
    }

    /// Where point `p` is: `[x, y]`.
    #[wasm_bindgen(js_name = pointCoords, unchecked_return_type = "[number, number]")]
    pub fn point_coords(
        &self,
        #[wasm_bindgen(unchecked_param_type = "PointRef")] p: JsValue,
    ) -> Result<JsValue, JsError> {
        let p = from_js("a point", &p)?;
        to_js(&self.host.point_coords(p).map_err(thrown)?)
    }

    /// Point entity `id`'s point.
    #[wasm_bindgen(unchecked_return_type = "PointRef")]
    pub fn point(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.point(id).map_err(thrown)?)
    }

    /// Where line `id` starts.
    #[wasm_bindgen(js_name = lineStart, unchecked_return_type = "PointRef")]
    pub fn line_start(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.line_start(id).map_err(thrown)?)
    }

    /// Where line `id` ends.
    #[wasm_bindgen(js_name = lineEnd, unchecked_return_type = "PointRef")]
    pub fn line_end(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.line_end(id).map_err(thrown)?)
    }

    /// The centre of circle, arc or ellipse `id`.
    #[wasm_bindgen(unchecked_return_type = "PointRef")]
    pub fn center(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.center(id).map_err(thrown)?)
    }

    /// Where arc `id` starts.
    #[wasm_bindgen(js_name = arcStart, unchecked_return_type = "PointRef")]
    pub fn arc_start(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.arc_start(id).map_err(thrown)?)
    }

    /// Where arc `id` ends.
    #[wasm_bindgen(js_name = arcEnd, unchecked_return_type = "PointRef")]
    pub fn arc_end(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.arc_end(id).map_err(thrown)?)
    }

    /// Adds constraint `c`, once it is checked against the sketch; its
    /// index.
    #[wasm_bindgen(js_name = addConstraint)]
    pub fn add_constraint(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Constraint")] c: JsValue,
    ) -> Result<usize, JsError> {
        let c = from_js("a constraint", &c)?;
        self.host.add_constraint(c).map_err(thrown)
    }

    /// How many constraint slots there are (indices do not shift on
    /// removal).
    #[wasm_bindgen(getter, js_name = constraintCount)]
    pub fn constraint_count(&self) -> usize {
        self.host.constraint_count()
    }

    /// Constraint `index`.
    #[wasm_bindgen(unchecked_return_type = "Constraint")]
    pub fn constraint(&self, index: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.constraint(index).map_err(thrown)?)
    }

    /// Removes constraint `index` (its slot stays).
    #[wasm_bindgen(js_name = removeConstraint)]
    pub fn remove_constraint(&mut self, index: usize) -> Result<(), JsError> {
        self.host.remove_constraint(index).map_err(thrown)
    }

    /// Enforces constraint `index`, or keeps it without enforcing it.
    #[wasm_bindgen(js_name = setConstraintEnabled)]
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> Result<(), JsError> {
        self.host
            .set_constraint_enabled(index, enabled)
            .map_err(thrown)
    }

    /// The value of dimension `index`; undefined for a constraint without
    /// one.
    #[wasm_bindgen(js_name = constraintValue)]
    pub fn constraint_value(&self, index: usize) -> Result<Option<f64>, JsError> {
        self.host.constraint_value(index).map_err(thrown)
    }

    /// Sets the value of dimension `index` (met by the next solve).
    #[wasm_bindgen(js_name = setConstraintValue)]
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> Result<(), JsError> {
        self.host.set_constraint_value(index, value).map_err(thrown)
    }

    /// What dimension `index` measures as the geometry stands; undefined for
    /// a constraint without a value.
    pub fn measure(&self, index: usize) -> Result<Option<f64>, JsError> {
        self.host.measure(index).map_err(thrown)
    }

    /// How hard constraint `index` is to be met: 0 (the default) is to be,
    /// a higher level gives way to each lower one.
    #[wasm_bindgen(js_name = setConstraintPriority)]
    pub fn set_constraint_priority(&mut self, index: usize, level: u16) -> Result<(), JsError> {
        self.host
            .set_constraint_priority(index, level)
            .map_err(thrown)
    }

    /// Makes dimension `index` a limit between `limits[0]` and `limits[1]`
    /// (an infinite end is none), or with `null` an equation again.
    #[wasm_bindgen(js_name = setConstraintLimits)]
    pub fn set_constraint_limits(
        &mut self,
        index: usize,
        #[wasm_bindgen(unchecked_param_type = "[number, number] | null")] limits: JsValue,
    ) -> Result<(), JsError> {
        let limits = match limits.is_null() || limits.is_undefined() {
            true => None,
            // (JSON has no infinity: the ends are read as numbers here.)
            false => {
                let ends = pair_of(&limits).ok_or_else(|| JsError::new("limits: two numbers"))?;
                Some(ends)
            }
        };
        self.host
            .set_constraint_limits(index, limits)
            .map_err(thrown)
    }

    /// Solves it, with `options` or the default ones.
    #[wasm_bindgen(unchecked_return_type = "SolveResult")]
    pub fn solve(
        &mut self,
        #[wasm_bindgen(unchecked_optional_param_type = "SolveOptions")] options: Option<JsValue>,
    ) -> Result<JsValue, JsError> {
        let options = match options.filter(|o| !o.is_undefined() && !o.is_null()) {
            Some(o) => Some(from_js("solve options", &o)?),
            None => None,
        };
        to_js(&self.host.solve(options).map_err(thrown)?)
    }

    /// What is defined, free, redundant and conflicting.
    #[wasm_bindgen(unchecked_return_type = "Diagnosis")]
    pub fn diagnose(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.diagnose().map_err(thrown)?)
    }

    /// How each constraint and entity stands.
    #[wasm_bindgen(unchecked_return_type = "Status")]
    pub fn status(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.status().map_err(thrown)?)
    }

    /// The sets of constraints that conflict.
    #[wasm_bindgen(unchecked_return_type = "Conflict[]")]
    pub fn conflicts(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.conflicts().map_err(thrown)?)
    }

    /// The degrees of freedom left.
    pub fn dof(&self) -> Result<f64, JsError> {
        // (A number: an i64 would come out a BigInt.)
        Ok(self.host.dof().map_err(thrown)? as f64)
    }

    /// What adding `c` would do, without adding it.
    #[wasm_bindgen(js_name = wouldAdd, unchecked_return_type = "Addition")]
    pub fn would_add(
        &self,
        #[wasm_bindgen(unchecked_param_type = "Constraint")] c: JsValue,
    ) -> Result<JsValue, JsError> {
        let c = from_js("a constraint", &c)?;
        to_js(&self.host.would_add(&c).map_err(thrown)?)
    }

    /// Puts constraint `index` on its other side; null for one that has no
    /// side.
    #[wasm_bindgen(unchecked_return_type = "SolveResult | null")]
    pub fn flip(&mut self, index: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.flip(index).map_err(thrown)?)
    }

    /// Solves from point `p` put at `(x, y)`: the solution nearest to it;
    /// null where there is none to find from there.
    #[wasm_bindgen(js_name = solveNear, unchecked_return_type = "SolveResult | null")]
    pub fn solve_near(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "PointRef")] p: JsValue,
        x: f64,
        y: f64,
    ) -> Result<JsValue, JsError> {
        let p = from_js("a point", &p)?;
        to_js(&self.host.solve_near(p, x, y).map_err(thrown)?)
    }

    /// Begins dragging `handles`, stored points (not an arc's ends, an
    /// ellipse's minor end or a contact: drag a point coincident with one);
    /// with `budget`, each frame spends about that many Newton iterations at
    /// most and catches up over the frames after.
    #[wasm_bindgen(js_name = beginDrag)]
    pub fn begin_drag(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "PointRef[]")] handles: JsValue,
        budget: Option<u32>,
    ) -> Result<Drag, JsError> {
        let handles: Vec<gcs::PointRef> = from_js("drag handles", &handles)?;
        let budget = budget.map(|b| b as usize);
        let drag = self.host.begin_drag(&handles, budget).map_err(thrown)?;
        Ok(Drag { drag })
    }

    /// One frame of `drag`: `cursors` is `[x0, y0, x1, y1, …]`, where each of
    /// its handles is to be.
    #[wasm_bindgen(js_name = dragTo, unchecked_return_type = "DragFrame")]
    pub fn drag_to(
        &mut self,
        drag: &Drag,
        #[wasm_bindgen(unchecked_param_type = "ArrayLike<number>")] cursors: Vec<f64>,
    ) -> Result<JsValue, JsError> {
        if !cursors.len().is_multiple_of(2) {
            return Err(JsError::new("cursors: an x and a y for each handle"));
        }
        let pairs: Vec<(f64, f64)> = cursors.chunks(2).map(|c| (c[0], c[1])).collect();
        to_js(&self.host.drag_to(&drag.drag, &pairs).map_err(thrown)?)
    }

    /// Ends `drag` with a solve of the whole sketch.
    #[wasm_bindgen(js_name = endDrag, unchecked_return_type = "SolveResult")]
    pub fn end_drag(&mut self, drag: Drag) -> Result<JsValue, JsError> {
        to_js(&self.host.end_drag(drag.drag).map_err(thrown)?)
    }

    /// Makes `edit`, an edit as a request of the family `sketch` takes it, by
    /// name or number (what the calls above do not have: splines through
    /// points, offsets, copies, rigid groups, expressions, …): what it came
    /// to. One that cannot be made makes nothing.
    pub fn edit(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "{ edit: string; [field: string]: unknown }")]
        edit: JsValue,
    ) -> Result<JsValue, JsError> {
        let edit = from_js("an edit", &edit)?;
        to_js(&self.host.edit(edit).map_err(thrown)?)
    }

    /// The answer to `query`, a query as a request of the family `sketch`
    /// asks it (`{ query: "advise" }`).
    pub fn query(
        &self,
        #[wasm_bindgen(unchecked_param_type = "{ query: string; [field: string]: unknown }")]
        query: JsValue,
    ) -> Result<JsValue, JsError> {
        let query = from_js("a query", &query)?;
        to_js(&self.host.query(query).map_err(thrown)?)
    }
}

/// `v` as `[x, y, z]`.
fn vec3(what: &str, v: &[f64]) -> Result<[f64; 3], JsError> {
    <[f64; 3]>::try_from(v).map_err(|_| JsError::new(&format!("{what}: three numbers, x, y and z")))
}

/// `value`, a list, as the cursors of a drag in space: each `[x, y, z]`, a
/// point to go to, or `{ On: { origin, direction } }`, the line under a pixel
/// of a view.
fn cursors_of(value: &JsValue) -> Result<Vec<gcs::rigid3d::Cursor>, JsError> {
    let each: Vec<serde_json::Value> = from_js("cursors", value)?;
    let one = |v: serde_json::Value| match v {
        serde_json::Value::Array(_) => {
            let at: [f64; 3] =
                serde_json::from_value(v).map_err(|e| JsError::new(&format!("a cursor: {e}")))?;
            Ok(gcs::rigid3d::Cursor::At(at.into()))
        }
        other => serde_json::from_value(other).map_err(|e| JsError::new(&format!("a cursor: {e}"))),
    };
    each.into_iter().map(one).collect()
}

/// An open drag of a 3D sketch: what `beginDrag` gives and `dragTo` and
/// `endDrag` take.
#[wasm_bindgen]
pub struct SpaceDrag {
    drag: gcs::space3d::SpaceDrag,
}

#[wasm_bindgen]
impl SpaceDrag {
    /// The points it moves, in the order their cursors are given.
    #[wasm_bindgen(getter, unchecked_return_type = "SpacePointRef[]")]
    pub fn handles(&self) -> Result<JsValue, JsError> {
        to_js(&self.drag.handles())
    }
}

/// A 3D sketch, with the 2D sketches on its workplanes, built, solved,
/// diagnosed and dragged a call at a time. What a diagnosis or a status
/// reports numbers the constraints of the workplanes' sketches after its own,
/// workplane by workplane.
#[wasm_bindgen]
#[derive(Default)]
pub struct SpaceSketch {
    host: gcs_host::SpaceSketch,
}

#[wasm_bindgen]
impl SpaceSketch {
    /// An empty 3D sketch.
    #[wasm_bindgen(constructor)]
    pub fn new() -> SpaceSketch {
        SpaceSketch::default()
    }

    /// The 3D sketch of a document of `gcs::interchange` (checked as reading
    /// one is).
    #[wasm_bindgen(js_name = fromJson)]
    pub fn from_json(text: &str) -> Result<SpaceSketch, JsError> {
        let host = gcs_host::SpaceSketch::from_json(text).map_err(thrown)?;
        Ok(SpaceSketch { host })
    }

    /// It as a document of `gcs::interchange`.
    #[wasm_bindgen(js_name = toJson)]
    pub fn to_json(&self) -> Result<String, JsError> {
        self.host.to_json().map_err(thrown)
    }

    /// Adds a point at `at`, `[x, y, z]`; its id.
    #[wasm_bindgen(js_name = addPoint)]
    pub fn add_point(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] at: Vec<f64>,
    ) -> Result<usize, JsError> {
        self.host.add_point(vec3("a point", &at)?).map_err(thrown)
    }

    /// Adds a line from `start` to `end`; its id.
    #[wasm_bindgen(js_name = addLine)]
    pub fn add_line(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] start: Vec<f64>,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] end: Vec<f64>,
    ) -> Result<usize, JsError> {
        let (start, end) = (vec3("a line", &start)?, vec3("a line", &end)?);
        self.host.add_line(start, end).map_err(thrown)
    }

    /// Adds the plane through `through` across `normal`; its id.
    #[wasm_bindgen(js_name = addPlane)]
    pub fn add_plane(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] through: Vec<f64>,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] normal: Vec<f64>,
    ) -> Result<usize, JsError> {
        let (through, normal) = (vec3("a plane", &through)?, vec3("a plane", &normal)?);
        self.host.add_plane(through, normal).map_err(thrown)
    }

    /// Adds a sphere about `center` of radius `r`; its id.
    #[wasm_bindgen(js_name = addSphere)]
    pub fn add_sphere(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] center: Vec<f64>,
        r: f64,
    ) -> Result<usize, JsError> {
        let center = vec3("a sphere", &center)?;
        self.host.add_sphere(center, r).map_err(thrown)
    }

    /// Adds a cylinder of radius `r` about the axis through `through` along
    /// `axis`; its id.
    #[wasm_bindgen(js_name = addCylinder)]
    pub fn add_cylinder(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] through: Vec<f64>,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] axis: Vec<f64>,
        r: f64,
    ) -> Result<usize, JsError> {
        let (through, axis) = (vec3("a cylinder", &through)?, vec3("a cylinder", &axis)?);
        self.host.add_cylinder(through, axis, r).map_err(thrown)
    }

    /// Adds a cone: its apex, the direction of its axis into it, and the angle
    /// between the axis and its side, in radians; its id.
    #[wasm_bindgen(js_name = addCone)]
    pub fn add_cone(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] apex: Vec<f64>,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] axis: Vec<f64>,
        angle: f64,
    ) -> Result<usize, JsError> {
        let (apex, axis) = (vec3("a cone", &apex)?, vec3("a cone", &axis)?);
        self.host.add_cone(apex, axis, angle).map_err(thrown)
    }

    /// Adds a torus about `center` and `axis`: `major` the radius of the
    /// circle the middle of its tube goes round, `minor` that of the tube; its
    /// id.
    #[wasm_bindgen(js_name = addTorus)]
    pub fn add_torus(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] center: Vec<f64>,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] axis: Vec<f64>,
        major: f64,
        minor: f64,
    ) -> Result<usize, JsError> {
        let (center, axis) = (vec3("a torus", &center)?, vec3("a torus", &axis)?);
        self.host
            .add_torus(center, axis, major, minor)
            .map_err(thrown)
    }

    /// Adds a circle about `center` of radius `r`, in the plane across
    /// `normal`; its id.
    #[wasm_bindgen(js_name = addCircle)]
    pub fn add_circle(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] center: Vec<f64>,
        r: f64,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] normal: Vec<f64>,
    ) -> Result<usize, JsError> {
        let (center, normal) = (vec3("a circle", &center)?, vec3("a circle", &normal)?);
        self.host.add_circle(center, r, normal).map_err(thrown)
    }

    /// Adds an arc about `center` of radius `r`, in the plane across `normal`,
    /// counter-clockwise about it from the angle `start` to `end` (radians)
    /// measured from `xAxis`; its id.
    #[wasm_bindgen(js_name = addArc)]
    pub fn add_arc(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] center: Vec<f64>,
        r: f64,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] normal: Vec<f64>,
        #[wasm_bindgen(js_name = xAxis, unchecked_param_type = "Vec3")] x_axis: Vec<f64>,
        start: f64,
        end: f64,
    ) -> Result<usize, JsError> {
        let center = vec3("an arc", &center)?;
        let (normal, x_axis) = (vec3("an arc", &normal)?, vec3("an arc", &x_axis)?);
        self.host
            .add_arc(center, r, normal, x_axis, start, end)
            .map_err(thrown)
    }

    /// Adds a Bézier spline of `controlPoints`, four or more `[x, y, z]`; its
    /// id.
    #[wasm_bindgen(js_name = addSpline)]
    pub fn add_spline(
        &mut self,
        #[wasm_bindgen(js_name = controlPoints, unchecked_param_type = "Vec3[]")]
        control_points: JsValue,
    ) -> Result<usize, JsError> {
        let points: Vec<[f64; 3]> = from_js("control points", &control_points)?;
        self.host.add_spline(&points).map_err(thrown)
    }

    /// Adds a variable of the value `value`; its id.
    #[wasm_bindgen(js_name = addVariable)]
    pub fn add_variable(&mut self, value: f64) -> Result<usize, JsError> {
        self.host.add_variable(value).map_err(thrown)
    }

    /// Adds a copy of entity `of` that lies to it as `by` says (`{ Mirror:
    /// plane }`, `{ Move: { from, to, times } }`, `{ Turn: { axis, angle_rad }
    /// }`), and the constraint that keeps it so: `[copy, constraint]`.
    #[wasm_bindgen(js_name = addCopy, unchecked_return_type = "[number, number]")]
    pub fn add_copy(
        &mut self,
        of: usize,
        #[wasm_bindgen(unchecked_param_type = "{ [how: string]: unknown }")] by: JsValue,
    ) -> Result<JsValue, JsError> {
        let by = from_js("a copy", &by)?;
        to_js(&self.host.add_copy(of, by).map_err(thrown)?)
    }

    /// Adds a workplane through `origin` across `normal`, its sketch's x
    /// along `xAxis` (any, if none); its number.
    #[wasm_bindgen(js_name = addWorkplane)]
    pub fn add_workplane(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] origin: Vec<f64>,
        #[wasm_bindgen(unchecked_param_type = "Vec3")] normal: Vec<f64>,
        #[wasm_bindgen(js_name = xAxis, unchecked_optional_param_type = "Vec3")] x_axis: Option<
            Vec<f64>,
        >,
    ) -> Result<usize, JsError> {
        let (origin, normal) = (vec3("a workplane", &origin)?, vec3("a workplane", &normal)?);
        let x_axis = x_axis.map(|x| vec3("a workplane", &x)).transpose()?;
        self.host
            .add_workplane(origin, normal, x_axis)
            .map_err(thrown)
    }

    /// Lets workplane `workplane` move; the entity of its frame.
    #[wasm_bindgen(js_name = freeWorkplane)]
    pub fn free_workplane(&mut self, workplane: usize) -> Result<usize, JsError> {
        self.host.free_workplane(workplane).map_err(thrown)
    }

    /// How many workplanes there are.
    #[wasm_bindgen(getter, js_name = workplaneCount)]
    pub fn workplane_count(&self) -> usize {
        self.host.workplane_count()
    }

    /// Where workplane `workplane` is: `{ origin, axes, frame, name }`.
    #[wasm_bindgen(js_name = workplaneAt, unchecked_return_type = "WorkplaneAt")]
    pub fn workplane_at(&self, workplane: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.workplane_at(workplane).map_err(thrown)?)
    }

    /// Names workplane `workplane` `name`: no other workplane's.
    #[wasm_bindgen(js_name = setWorkplaneName)]
    pub fn set_workplane_name(&mut self, workplane: usize, name: &str) -> Result<(), JsError> {
        self.host
            .set_workplane_name(workplane, name)
            .map_err(thrown)
    }

    /// The name of workplane `workplane`, if it has one.
    #[wasm_bindgen(js_name = workplaneName)]
    pub fn workplane_name(&self, workplane: usize) -> Option<String> {
        self.host.workplane_name(workplane)
    }

    /// The workplane named `name`, if one is.
    #[wasm_bindgen(js_name = workplaneNamed)]
    pub fn workplane_named(&self, name: &str) -> Option<usize> {
        self.host.workplane_named(name)
    }

    /// A copy of the 2D sketch on workplane `workplane`, to read (it is
    /// edited by `edit`).
    #[wasm_bindgen(js_name = workplaneSketch)]
    pub fn workplane_sketch(&self, workplane: usize) -> Result<Sketch, JsError> {
        let host = self.host.workplane_sketch(workplane).map_err(thrown)?;
        Ok(Sketch { host })
    }

    /// Removes entity `id` and every constraint on it; the indices of those.
    #[wasm_bindgen(js_name = removeEntity, unchecked_return_type = "number[]")]
    pub fn remove_entity(&mut self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.remove_entity(id).map_err(thrown)?)
    }

    /// Holds every parameter of entity `id` where it is.
    #[wasm_bindgen(js_name = fixEntity)]
    pub fn fix_entity(&mut self, id: usize) -> Result<(), JsError> {
        self.host.fix_entity(id).map_err(thrown)
    }

    /// Lets every parameter of entity `id` move again.
    #[wasm_bindgen(js_name = unfixEntity)]
    pub fn unfix_entity(&mut self, id: usize) -> Result<(), JsError> {
        self.host.unfix_entity(id).map_err(thrown)
    }

    /// Takes out what was removed and numbers the rest anew: of the 3D
    /// sketch and of each workplane's, the new id of every old entity and
    /// constraint.
    #[wasm_bindgen(unchecked_return_type = "SpaceRenumbering")]
    pub fn compact(&mut self) -> Result<JsValue, JsError> {
        let r = self.host.compact();
        to_js(&serde_json::json!({ "sketch": r.sketch, "workplanes": r.workplanes }))
    }

    /// Names entity `id` `name`.
    #[wasm_bindgen(js_name = setEntityName)]
    pub fn set_entity_name(&mut self, id: usize, name: &str) -> Result<(), JsError> {
        self.host.set_entity_name(id, name).map_err(thrown)
    }

    /// The name of entity `id`, if it has one.
    #[wasm_bindgen(js_name = entityName)]
    pub fn entity_name(&self, id: usize) -> Option<String> {
        self.host.entity_name(id)
    }

    /// The entity named `name`, if one is.
    #[wasm_bindgen(js_name = entityNamed)]
    pub fn entity_named(&self, name: &str) -> Option<usize> {
        self.host.entity_named(name)
    }

    /// Names constraint `index` `name`.
    #[wasm_bindgen(js_name = setConstraintName)]
    pub fn set_constraint_name(&mut self, index: usize, name: &str) -> Result<(), JsError> {
        self.host.set_constraint_name(index, name).map_err(thrown)
    }

    /// The name of constraint `index`, if it has one.
    #[wasm_bindgen(js_name = constraintName)]
    pub fn constraint_name(&self, index: usize) -> Option<String> {
        self.host.constraint_name(index)
    }

    /// The constraint named `name`, if one is.
    #[wasm_bindgen(js_name = constraintNamed)]
    pub fn constraint_named(&self, name: &str) -> Option<usize> {
        self.host.constraint_named(name)
    }

    /// How many entity slots there are (ids do not shift on removal).
    #[wasm_bindgen(getter, js_name = entityCount)]
    pub fn entity_count(&self) -> usize {
        self.host.entity_count()
    }

    /// The kind of entity `id`.
    #[wasm_bindgen(js_name = entityKind, unchecked_return_type = "SpaceEntityKind")]
    pub fn entity_kind(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.entity_kind(id).map_err(thrown)?)
    }

    /// The parameters of entity `id`.
    #[wasm_bindgen(js_name = entityParams, unchecked_return_type = "number[]")]
    pub fn entity_params(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.entity_params(id).map_err(thrown)?)
    }

    /// Every parameter of the 3D sketch, in order.
    #[wasm_bindgen(unchecked_return_type = "number[]")]
    pub fn params(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.params())
    }

    /// Where point `p` is, in space: `[x, y, z]`.
    #[wasm_bindgen(js_name = pointCoords, unchecked_return_type = "[number, number, number]")]
    pub fn point_coords(
        &self,
        #[wasm_bindgen(unchecked_param_type = "SpacePointRef")] p: JsValue,
    ) -> Result<JsValue, JsError> {
        let p = from_js("a point", &p)?;
        to_js(&self.host.point_coords(p).map_err(thrown)?)
    }

    /// Adds constraint `c`, once it is checked against the sketch; its index.
    #[wasm_bindgen(js_name = addConstraint)]
    pub fn add_constraint(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "SpaceConstraint")] c: JsValue,
    ) -> Result<usize, JsError> {
        let c = from_js("a constraint", &c)?;
        self.host.add_constraint(c).map_err(thrown)
    }

    /// How many constraint slots the 3D sketch has.
    #[wasm_bindgen(getter, js_name = constraintCount)]
    pub fn constraint_count(&self) -> usize {
        self.host.constraint_count()
    }

    /// Constraint `index`.
    #[wasm_bindgen(unchecked_return_type = "SpaceConstraint")]
    pub fn constraint(&self, index: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.constraint(index).map_err(thrown)?)
    }

    /// Removes constraint `index` (its slot stays).
    #[wasm_bindgen(js_name = removeConstraint)]
    pub fn remove_constraint(&mut self, index: usize) -> Result<(), JsError> {
        self.host.remove_constraint(index).map_err(thrown)
    }

    /// Enforces constraint `index`, or keeps it without enforcing it.
    #[wasm_bindgen(js_name = setConstraintEnabled)]
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> Result<(), JsError> {
        self.host
            .set_constraint_enabled(index, enabled)
            .map_err(thrown)
    }

    /// The value of dimension `index`; undefined for a constraint without
    /// one.
    #[wasm_bindgen(js_name = constraintValue)]
    pub fn constraint_value(&self, index: usize) -> Result<Option<f64>, JsError> {
        self.host.constraint_value(index).map_err(thrown)
    }

    /// Sets the value of dimension `index` (met by the next solve).
    #[wasm_bindgen(js_name = setConstraintValue)]
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> Result<(), JsError> {
        self.host.set_constraint_value(index, value).map_err(thrown)
    }

    /// What dimension `index` measures as the geometry stands.
    pub fn measure(&self, index: usize) -> Result<Option<f64>, JsError> {
        self.host.measure(index).map_err(thrown)
    }

    /// How hard constraint `index` is to be met: 0 (the default) is to be.
    #[wasm_bindgen(js_name = setConstraintPriority)]
    pub fn set_constraint_priority(&mut self, index: usize, level: u16) -> Result<(), JsError> {
        self.host
            .set_constraint_priority(index, level)
            .map_err(thrown)
    }

    /// Makes dimension `index` a limit between `limits[0]` and `limits[1]`
    /// (an infinite end is none), or with null an equation again.
    #[wasm_bindgen(js_name = setConstraintLimits)]
    pub fn set_constraint_limits(
        &mut self,
        index: usize,
        #[wasm_bindgen(unchecked_param_type = "[number, number] | null")] limits: JsValue,
    ) -> Result<(), JsError> {
        let limits = if limits.is_null() || limits.is_undefined() {
            None
        } else {
            let pair = pair_of(&limits);
            Some(pair.ok_or_else(|| JsError::new("limits: two numbers, or null"))?)
        };
        self.host
            .set_constraint_limits(index, limits)
            .map_err(thrown)
    }

    /// Solves it, with the sketches on its workplanes.
    #[wasm_bindgen(unchecked_return_type = "SolveResult")]
    pub fn solve(
        &mut self,
        #[wasm_bindgen(unchecked_optional_param_type = "SolveOptions")] options: Option<JsValue>,
    ) -> Result<JsValue, JsError> {
        let options = match options.filter(|o| !o.is_undefined() && !o.is_null()) {
            Some(o) => Some(from_js("solve options", &o)?),
            None => None,
        };
        to_js(&self.host.solve(options).map_err(thrown)?)
    }

    /// What is defined, free, redundant and conflicting.
    #[wasm_bindgen(unchecked_return_type = "Diagnosis")]
    pub fn diagnose(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.diagnose().map_err(thrown)?)
    }

    /// How each constraint and entity stands.
    #[wasm_bindgen(unchecked_return_type = "Status")]
    pub fn status(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.status().map_err(thrown)?)
    }

    /// The sets of constraints that conflict.
    #[wasm_bindgen(unchecked_return_type = "Conflict[]")]
    pub fn conflicts(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.conflicts().map_err(thrown)?)
    }

    /// The degrees of freedom left.
    pub fn dof(&self) -> Result<f64, JsError> {
        Ok(self.host.dof().map_err(thrown)? as f64)
    }

    /// What adding `c` would do, without adding it.
    #[wasm_bindgen(js_name = wouldAdd, unchecked_return_type = "Addition")]
    pub fn would_add(
        &self,
        #[wasm_bindgen(unchecked_param_type = "SpaceConstraint")] c: JsValue,
    ) -> Result<JsValue, JsError> {
        let c = from_js("a constraint", &c)?;
        to_js(&self.host.would_add(&c).map_err(thrown)?)
    }

    /// Puts constraint `index` on its other side and solves; null for one
    /// that has no side.
    #[wasm_bindgen(unchecked_return_type = "SolveResult | null")]
    pub fn flip(&mut self, index: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.flip(index).map_err(thrown)?)
    }

    /// Begins dragging `handles`, points of the 3D sketch or of a
    /// workplane's; with `budget`, each frame spends about that many Newton
    /// iterations at most.
    #[wasm_bindgen(js_name = beginDrag)]
    pub fn begin_drag(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "SpacePointRef[]")] handles: JsValue,
        budget: Option<u32>,
    ) -> Result<SpaceDrag, JsError> {
        let handles: Vec<gcs::space3d::SpacePointRef> = from_js("drag handles", &handles)?;
        let budget = budget.map(|b| b as usize);
        let drag = self.host.begin_drag(&handles, budget).map_err(thrown)?;
        Ok(SpaceDrag { drag })
    }

    /// One frame of `drag`: `cursors[i]` is where its `i`-th handle is to go.
    #[wasm_bindgen(js_name = dragTo, unchecked_return_type = "DragFrame")]
    pub fn drag_to(
        &mut self,
        drag: &SpaceDrag,
        #[wasm_bindgen(unchecked_param_type = "Cursor[]")] cursors: JsValue,
    ) -> Result<JsValue, JsError> {
        let cursors = cursors_of(&cursors)?;
        to_js(&self.host.drag_to(&drag.drag, &cursors).map_err(thrown)?)
    }

    /// Ends `drag` with a solve of the whole sketch.
    #[wasm_bindgen(js_name = endDrag, unchecked_return_type = "SolveResult")]
    pub fn end_drag(&mut self, drag: SpaceDrag) -> Result<JsValue, JsError> {
        to_js(&self.host.end_drag(drag.drag).map_err(thrown)?)
    }

    /// Makes `edit`, an edit as a request of the family `space` takes it, by
    /// name or number: what it came to. One that cannot be made makes
    /// nothing.
    pub fn edit(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "{ edit: string; [field: string]: unknown }")]
        edit: JsValue,
    ) -> Result<JsValue, JsError> {
        let edit = from_js("an edit", &edit)?;
        to_js(&self.host.edit(edit).map_err(thrown)?)
    }

    /// The answer to `query`, a query as a request of the family `space` asks
    /// it.
    pub fn query(
        &self,
        #[wasm_bindgen(unchecked_param_type = "{ query: string; [field: string]: unknown }")]
        query: JsValue,
    ) -> Result<JsValue, JsError> {
        let query = from_js("a query", &query)?;
        to_js(&self.host.query(query).map_err(thrown)?)
    }
}

/// An assembly on the move: what `Assembly.beginMotion` gives and `driveTo`
/// and `dragTo` take, frame after frame. A change to the assembly by anything
/// else ends it.
#[wasm_bindgen]
pub struct Motion {
    motion: gcs_host::Motion,
}

/// An assembly of rigid bodies, built, solved, diagnosed and moved a call at
/// a time.
#[wasm_bindgen]
#[derive(Default)]
pub struct Assembly {
    host: gcs_host::Assembly,
}

#[wasm_bindgen]
impl Assembly {
    /// An empty assembly.
    #[wasm_bindgen(constructor)]
    pub fn new() -> Assembly {
        Assembly::default()
    }

    /// The assembly of a document of `gcs::interchange` (checked as reading
    /// one is).
    #[wasm_bindgen(js_name = fromJson)]
    pub fn from_json(text: &str) -> Result<Assembly, JsError> {
        let host = gcs_host::Assembly::from_json(text).map_err(thrown)?;
        Ok(Assembly { host })
    }

    /// It as a document of `gcs::interchange`.
    #[wasm_bindgen(js_name = toJson)]
    pub fn to_json(&self) -> Result<String, JsError> {
        self.host.to_json().map_err(thrown)
    }

    /// Adds a body at `position` (the origin if none), turned by `rotation`
    /// (a quaternion `[x, y, z, w]`; not at all if none), `scale` times as
    /// large as the constraints on it draw it (1 if none); its id.
    #[wasm_bindgen(js_name = addBody)]
    pub fn add_body(
        &mut self,
        #[wasm_bindgen(unchecked_optional_param_type = "Vec3")] position: Option<Vec<f64>>,
        #[wasm_bindgen(unchecked_optional_param_type = "Quat")] rotation: Option<Vec<f64>>,
        #[wasm_bindgen(unchecked_optional_param_type = "number")] scale: Option<f64>,
    ) -> Result<usize, JsError> {
        let position = position.map(|p| vec3("a position", &p)).transpose()?;
        let rotation = rotation.map(|q| quat(&q)).transpose()?;
        self.host
            .add_body(
                position.unwrap_or([0.0; 3]),
                rotation.unwrap_or([0.0, 0.0, 0.0, 1.0]),
                scale.unwrap_or(1.0),
            )
            .map_err(thrown)
    }

    /// How many body slots there are (ids do not shift on removal).
    #[wasm_bindgen(getter, js_name = bodyCount)]
    pub fn body_count(&self) -> usize {
        self.host.body_count()
    }

    /// Where body `id` is and how it is turned: `{ position, rotation }`.
    #[wasm_bindgen(unchecked_return_type = "Pose")]
    pub fn pose(&self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.pose(id).map_err(thrown)?)
    }

    /// Puts body `id` at `position`, turned by `rotation` (what is not given
    /// stays as it is): where the next solve starts from.
    pub fn place(
        &mut self,
        id: usize,
        #[wasm_bindgen(unchecked_optional_param_type = "Vec3")] position: Option<Vec<f64>>,
        #[wasm_bindgen(unchecked_optional_param_type = "Quat")] rotation: Option<Vec<f64>>,
    ) -> Result<(), JsError> {
        let position = position.map(|p| vec3("a position", &p)).transpose()?;
        let rotation = rotation.map(|q| quat(&q)).transpose()?;
        self.host.place(id, position, rotation).map_err(thrown)
    }

    /// Makes body `id` `scale` times as large as the constraints on it draw
    /// it.
    #[wasm_bindgen(js_name = setBodyScale)]
    pub fn set_body_scale(&mut self, id: usize, scale: f64) -> Result<(), JsError> {
        self.host.set_body_scale(id, scale).map_err(thrown)
    }

    /// Holds body `id` where it is, turned as it is: the index of the
    /// constraint that does.
    pub fn ground(&mut self, id: usize) -> Result<usize, JsError> {
        self.host.ground(id).map_err(thrown)
    }

    /// Removes body `id` and every constraint on it; the indices of those.
    #[wasm_bindgen(js_name = removeBody, unchecked_return_type = "number[]")]
    pub fn remove_body(&mut self, id: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.remove_body(id).map_err(thrown)?)
    }

    /// Names body `id` `name`.
    #[wasm_bindgen(js_name = setBodyName)]
    pub fn set_body_name(&mut self, id: usize, name: &str) -> Result<(), JsError> {
        self.host.set_body_name(id, name).map_err(thrown)
    }

    /// The name of body `id`, if it has one.
    #[wasm_bindgen(js_name = bodyName)]
    pub fn body_name(&self, id: usize) -> Option<String> {
        self.host.body_name(id)
    }

    /// The body named `name`, if one is.
    #[wasm_bindgen(js_name = bodyNamed)]
    pub fn body_named(&self, name: &str) -> Option<usize> {
        self.host.body_named(name)
    }

    /// Takes out what was removed and numbers the rest anew: per old body and
    /// constraint, the new one.
    #[wasm_bindgen(unchecked_return_type = "AssemblyRenumbering")]
    pub fn compact(&mut self) -> Result<JsValue, JsError> {
        let r = self.host.compact();
        to_js(&serde_json::json!({ "bodies": r.entities, "constraints": r.constraints }))
    }

    /// Adds constraint `c` (`{ Joint: {…} }`, `{ Drive: {…} }`, `{ Mate: {…}
    /// }`, …), once it is checked against the assembly; its index.
    #[wasm_bindgen(js_name = addConstraint)]
    pub fn add_constraint(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "AssemblyConstraint")] c: JsValue,
    ) -> Result<usize, JsError> {
        let c = from_js("a constraint", &c)?;
        self.host.add_constraint(c).map_err(thrown)
    }

    /// How many constraint slots there are.
    #[wasm_bindgen(getter, js_name = constraintCount)]
    pub fn constraint_count(&self) -> usize {
        self.host.constraint_count()
    }

    /// Constraint `index`.
    #[wasm_bindgen(unchecked_return_type = "AssemblyConstraint")]
    pub fn constraint(&self, index: usize) -> Result<JsValue, JsError> {
        to_js(&self.host.constraint(index).map_err(thrown)?)
    }

    /// Removes constraint `index` (its slot stays).
    #[wasm_bindgen(js_name = removeConstraint)]
    pub fn remove_constraint(&mut self, index: usize) -> Result<(), JsError> {
        self.host.remove_constraint(index).map_err(thrown)
    }

    /// Enforces constraint `index`, or keeps it without enforcing it.
    #[wasm_bindgen(js_name = setConstraintEnabled)]
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> Result<(), JsError> {
        self.host
            .set_constraint_enabled(index, enabled)
            .map_err(thrown)
    }

    /// The value of dimension or drive `index`; undefined for a constraint
    /// without one.
    #[wasm_bindgen(js_name = constraintValue)]
    pub fn constraint_value(&self, index: usize) -> Result<Option<f64>, JsError> {
        self.host.constraint_value(index).map_err(thrown)
    }

    /// Sets the value of dimension or drive `index` (met by the next solve).
    #[wasm_bindgen(js_name = setConstraintValue)]
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> Result<(), JsError> {
        self.host.set_constraint_value(index, value).map_err(thrown)
    }

    /// What constraint `index` measures where the bodies are.
    pub fn measure(&self, index: usize) -> Result<Option<f64>, JsError> {
        self.host.measure(index).map_err(thrown)
    }

    /// Names constraint `index` `name`.
    #[wasm_bindgen(js_name = setConstraintName)]
    pub fn set_constraint_name(&mut self, index: usize, name: &str) -> Result<(), JsError> {
        self.host.set_constraint_name(index, name).map_err(thrown)
    }

    /// The name of constraint `index`, if it has one.
    #[wasm_bindgen(js_name = constraintName)]
    pub fn constraint_name(&self, index: usize) -> Option<String> {
        self.host.constraint_name(index)
    }

    /// The constraint named `name`, if one is.
    #[wasm_bindgen(js_name = constraintNamed)]
    pub fn constraint_named(&self, name: &str) -> Option<usize> {
        self.host.constraint_named(name)
    }

    /// Solves it from where its bodies are.
    #[wasm_bindgen(unchecked_return_type = "PoseSolveResult")]
    pub fn solve(
        &mut self,
        #[wasm_bindgen(unchecked_optional_param_type = "PoseSolveOptions")] options: Option<
            JsValue,
        >,
    ) -> Result<JsValue, JsError> {
        let options = match options.filter(|o| !o.is_undefined() && !o.is_null()) {
            Some(o) => Some(from_js("solve options", &o)?),
            None => None,
        };
        to_js(&self.host.solve(options).map_err(thrown)?)
    }

    /// What is defined, free, redundant and conflicting.
    #[wasm_bindgen(unchecked_return_type = "Diagnosis")]
    pub fn diagnose(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.diagnose().map_err(thrown)?)
    }

    /// How each body and constraint stands.
    #[wasm_bindgen(unchecked_return_type = "Status")]
    pub fn status(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.status().map_err(thrown)?)
    }

    /// The sets of constraints that conflict.
    #[wasm_bindgen(unchecked_return_type = "Conflict[]")]
    pub fn conflicts(&self) -> Result<JsValue, JsError> {
        to_js(&self.host.conflicts().map_err(thrown)?)
    }

    /// The degrees of freedom left.
    pub fn dof(&self) -> Result<f64, JsError> {
        Ok(self.host.dof().map_err(thrown)? as f64)
    }

    /// What adding `c` would do, without adding it.
    #[wasm_bindgen(js_name = wouldAdd, unchecked_return_type = "Addition")]
    pub fn would_add(
        &self,
        #[wasm_bindgen(unchecked_param_type = "AssemblyConstraint")] c: JsValue,
    ) -> Result<JsValue, JsError> {
        let c = from_js("a constraint", &c)?;
        to_js(&self.host.would_add(c).map_err(thrown)?)
    }

    /// Begins moving it the way it is put together, from where its bodies
    /// are.
    #[wasm_bindgen(js_name = beginMotion)]
    pub fn begin_motion(&self) -> Result<Motion, JsError> {
        let motion = self.host.begin_motion().map_err(thrown)?;
        Ok(Motion { motion })
    }

    /// One frame of `motion`, by drives: each `[constraint, value]` of `to`
    /// taken there, together and evenly, the bodies following.
    #[wasm_bindgen(js_name = driveTo, unchecked_return_type = "DriveFrame")]
    pub fn drive_to(
        &mut self,
        motion: &mut Motion,
        #[wasm_bindgen(unchecked_param_type = "[number, number][]")] to: JsValue,
    ) -> Result<JsValue, JsError> {
        let to: Vec<(usize, f64)> = from_js("what to drive", &to)?;
        to_js(
            &self
                .host
                .drive_to(&mut motion.motion, &to)
                .map_err(thrown)?,
        )
    }

    /// One frame of `motion`, by grips: `grips[i]`, a `[body, [x, y, z]]`, a
    /// point of a body in its own coordinates, taken as near `cursors[i]` as
    /// the constraints let it.
    #[wasm_bindgen(js_name = dragTo, unchecked_return_type = "DragFrame")]
    pub fn drag_to(
        &mut self,
        motion: &mut Motion,
        #[wasm_bindgen(unchecked_param_type = "[number, Vec3][]")] grips: JsValue,
        #[wasm_bindgen(unchecked_param_type = "Cursor[]")] cursors: JsValue,
    ) -> Result<JsValue, JsError> {
        let grips: Vec<(usize, [f64; 3])> = from_js("grips", &grips)?;
        let cursors = cursors_of(&cursors)?;
        if cursors.len() != grips.len() {
            return Err(JsError::new(&format!(
                "{} cursors for {} grips: one each",
                cursors.len(),
                grips.len()
            )));
        }
        let drags: Vec<_> = (grips.into_iter())
            .map(|(body, point)| gcs::rigid3d::Grip {
                body,
                point: point.into(),
            })
            .zip(cursors)
            .collect();
        to_js(
            &self
                .host
                .drag_to(&mut motion.motion, &drags)
                .map_err(thrown)?,
        )
    }

    /// Makes `edit`, an edit as a request of the family `assembly` takes it,
    /// by name or number: what it came to. One that cannot be made makes
    /// nothing.
    pub fn edit(
        &mut self,
        #[wasm_bindgen(unchecked_param_type = "{ edit: string; [field: string]: unknown }")]
        edit: JsValue,
    ) -> Result<JsValue, JsError> {
        let edit = from_js("an edit", &edit)?;
        to_js(&self.host.edit(edit).map_err(thrown)?)
    }

    /// The answer to `query`, a query as a request of the family `assembly`
    /// asks it.
    pub fn query(
        &self,
        #[wasm_bindgen(unchecked_param_type = "{ query: string; [field: string]: unknown }")]
        query: JsValue,
    ) -> Result<JsValue, JsError> {
        let query = from_js("a query", &query)?;
        to_js(&self.host.query(query).map_err(thrown)?)
    }
}

/// `v` as a quaternion `[x, y, z, w]`.
fn quat(v: &[f64]) -> Result<[f64; 4], JsError> {
    <[f64; 4]>::try_from(v)
        .map_err(|_| JsError::new("a rotation: four numbers, the quaternion x, y, z and w"))
}

/// `[a, b]`, two numbers (an infinite one too, which JSON cannot hold).
fn pair_of(value: &JsValue) -> Option<(f64, f64)> {
    let a = js_index(value, 0)?.as_f64()?;
    let b = js_index(value, 1)?.as_f64()?;
    Some((a, b))
}

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = Reflect, js_name = get, catch)]
    fn reflect_get(target: &JsValue, key: &JsValue) -> Result<JsValue, JsValue>;
}

/// `value[index]`.
fn js_index(value: &JsValue, index: u32) -> Option<JsValue> {
    reflect_get(value, &JsValue::from(index)).ok()
}
