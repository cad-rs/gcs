//! The WebAssembly binding of `gcs`: a typed `Sketch` class to build, solve,
//! diagnose and drag a 2D sketch a call at a time, and `request`, one JSON
//! request in and one answer out (see `gcs_host::agent`: edits and queries of a
//! 2D sketch by name, and the solves and diagnoses of every family).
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
//! makes it 4.7 MB, 1.4 gzipped. It solves as a native build does, to the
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
    serde_json::from_str(&text).map_err(|e| JsError::new(&format!("{what}: {e}")))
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
