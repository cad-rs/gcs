//! The Python binding of `gcs`: the module `gcs`, with a class for each
//! family to build, solve, diagnose and move a call at a time — `Sketch` (2D,
//! dragged), `SpaceSketch` (3D, with its workplanes, dragged) and `Assembly`
//! (rigid bodies, driven and dragged by a `Motion`), each of which also takes
//! one edit or query by name at a time (`edit`, `query`) — and `request`, one
//! JSON request in and one answer out (see `gcs_host::agent`: edits and
//! queries of a model of any family by name, and the solves and diagnoses of
//! every family).
//!
//! ```sh
//! cd bindings/python
//! uvx maturin build --release --out dist     # a wheel, for CPython 3.9 on
//! uv run --no-project --with dist/*.whl --with pytest pytest tests
//! ```
//!
//! ```python
//! import gcs
//! sk = gcs.Sketch()
//! line = sk.add_line(0, 0, 4, 1)
//! sk.add_constraint({"Fixed": {"point": sk.line_start(line), "x": 0, "y": 0}})
//! sk.add_constraint({"Horizontal": line})
//! sk.solve()                               # {'converged': True, ...}
//! drag = sk.begin_drag([sk.line_end(line)], budget=30)
//! sk.drag_to(drag, [(3, 2)])               # {'reached': False, 'tracking_error': 2.0, ...}
//! sk.end_drag(drag)
//! sk.point_coords(sk.line_end(line))       # (3.0, 0.0): it stays level
//!
//! asm = gcs.Assembly()
//! base, arm = asm.add_body(), asm.add_body()
//! asm.ground(base)
//! frame = {"origin": [0, 0, 0], "rotation": [0, 0, 0, 1]}
//! hinge = asm.add_constraint({"Joint": {"body1": base, "frame1": frame,
//!                             "body2": arm, "frame2": frame, "joint": "Revolute"}})
//! motor = asm.add_constraint({"Drive": {"joint": hinge, "coordinate": "Angle", "value": 0}})
//! motion = asm.begin_motion()
//! asm.drive_to(motion, [(motor, 1.5)])     # {'reached': True, ...}
//! asm.pose(arm)["rotation"]                # a turn of 1.5 about z
//! ```
//!
//! What is more than a number (a point, a constraint, options, results)
//! goes in and comes out as the dicts and lists of the JSON of
//! `gcs::interchange`: a point is `{"LineStart": 3}`, a constraint
//! `{"PointDistance": {"p1": {"Point": 0}, "p2": {"Point": 1}, "distance": 5}}`;
//! the package `gcs` (`python/gcs`) has their types (`SolveResult`,
//! `DragFrame`, … as `TypedDict`s), and the stub `_gcs.pyi` the classes'. This
//! is its module `gcs._gcs`. A call given what does not fit the sketch (an id past
//! the end, a point of the wrong kind of entity, a constraint on what is not
//! there, a number that is not finite) raises `ValueError` with what is wrong,
//! and changes nothing (the checks are those of `gcs-host`, which the
//! WebAssembly binding shares).

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use serde::de::DeserializeOwned;
use serde::Serialize;

/// `value`, of dicts, lists, strings and numbers, read as a `T` by way of its
/// JSON.
fn from_py<T: DeserializeOwned>(what: &str, value: &Bound<'_, PyAny>) -> PyResult<T> {
    let json = value.py().import("json")?;
    let text: String = json
        .call_method1("dumps", (value,))
        .map_err(|e| PyValueError::new_err(format!("{what}: {e}")))?
        .extract()?;
    serde_json::from_str(&text).map_err(|e| PyValueError::new_err(format!("{what}: {e}")))
}

/// `value` as dicts, lists, strings and numbers, by way of its JSON.
fn to_py<T: Serialize>(py: Python<'_>, value: &T) -> PyResult<Py<PyAny>> {
    let text = serde_json::to_string(value).map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok(py.import("json")?.call_method1("loads", (text,))?.unbind())
}

/// The error of the host, raised.
fn raised(e: gcs_host::Error) -> PyErr {
    PyValueError::new_err(e.message().to_string())
}

/// Answers a request, a JSON text, with a JSON text: edits or queries of a
/// sketch by name, a solve, a diagnosis, or an error with a message.
#[pyfunction]
fn request(text: &str) -> String {
    gcs_host::request(text)
}

/// An open drag of a sketch: what `begin_drag` gives and `drag_to` and
/// `end_drag` take.
#[pyclass(module = "gcs", frozen)]
struct Drag {
    drag: gcs::Drag,
}

#[pymethods]
impl Drag {
    /// The points it moves, in the order their cursors are given.
    #[getter]
    fn handles(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.drag.handles())
    }
}

/// A 2D sketch, built, solved, diagnosed and dragged a call at a time.
#[pyclass(module = "gcs")]
#[derive(Default)]
struct Sketch {
    host: gcs_host::Sketch,
}

#[pymethods]
impl Sketch {
    /// An empty sketch.
    #[new]
    fn new() -> Self {
        Sketch::default()
    }

    /// The sketch of a document of `gcs::interchange` (checked as reading one
    /// is).
    #[staticmethod]
    fn from_json(text: &str) -> PyResult<Self> {
        let host = gcs_host::Sketch::from_json(text).map_err(raised)?;
        Ok(Sketch { host })
    }

    /// It as a document of `gcs::interchange`.
    fn to_json(&self) -> PyResult<String> {
        self.host.to_json().map_err(raised)
    }

    /// Adds a point at `(x, y)`; its id.
    fn add_point(&mut self, x: f64, y: f64) -> PyResult<usize> {
        self.host.add_point(x, y).map_err(raised)
    }

    /// Adds a line from `(x1, y1)` to `(x2, y2)`; its id.
    fn add_line(&mut self, x1: f64, y1: f64, x2: f64, y2: f64) -> PyResult<usize> {
        self.host.add_line(x1, y1, x2, y2).map_err(raised)
    }

    /// Adds a circle about `(cx, cy)` of radius `r`; its id.
    fn add_circle(&mut self, cx: f64, cy: f64, r: f64) -> PyResult<usize> {
        self.host.add_circle(cx, cy, r).map_err(raised)
    }

    /// Adds an arc about `(cx, cy)` of radius `r`, counter-clockwise from the
    /// angle `start` to `end` (radians); its id.
    fn add_arc(&mut self, cx: f64, cy: f64, r: f64, start: f64, end: f64) -> PyResult<usize> {
        self.host.add_arc(cx, cy, r, start, end).map_err(raised)
    }

    /// Adds an ellipse about `(cx, cy)`, the end of its major axis at
    /// `(mx, my)`, of minor radius `minor`; its id.
    fn add_ellipse(&mut self, cx: f64, cy: f64, mx: f64, my: f64, minor: f64) -> PyResult<usize> {
        self.host.add_ellipse(cx, cy, mx, my, minor).map_err(raised)
    }

    /// Adds the piece of an ellipse about `(cx, cy)`, the end of its major
    /// axis at `(mx, my)`, of minor radius `minor`, from the parameter
    /// `start` counter-clockwise to `end`; its id.
    #[allow(clippy::too_many_arguments)]
    fn add_ellipse_arc(
        &mut self,
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
        start: f64,
        end: f64,
    ) -> PyResult<usize> {
        self.host
            .add_ellipse_arc(cx, cy, mx, my, minor, start, end)
            .map_err(raised)
    }

    /// Adds a piece of the branch of a hyperbola about `(cx, cy)` whose
    /// vertex is `(mx, my)`, of minor radius `minor`, from the parameter
    /// `start` to `end`; its id.
    #[allow(clippy::too_many_arguments)]
    fn add_hyperbola_arc(
        &mut self,
        cx: f64,
        cy: f64,
        mx: f64,
        my: f64,
        minor: f64,
        start: f64,
        end: f64,
    ) -> PyResult<usize> {
        self.host
            .add_hyperbola_arc(cx, cy, mx, my, minor, start, end)
            .map_err(raised)
    }

    /// Adds a piece of the parabola with its vertex at `(vx, vy)` and its
    /// focus at `(fx, fy)`, from the parameter `start` to `end`; its id.
    fn add_parabola_arc(
        &mut self,
        vx: f64,
        vy: f64,
        fx: f64,
        fy: f64,
        start: f64,
        end: f64,
    ) -> PyResult<usize> {
        self.host
            .add_parabola_arc(vx, vy, fx, fy, start, end)
            .map_err(raised)
    }

    /// Adds a point on curve `curve` where it is nearest `(x, y)`; its id
    /// (its point is `{"OnCurve": id}`).
    fn add_contact(&mut self, curve: usize, x: f64, y: f64) -> PyResult<usize> {
        self.host.add_contact(curve, x, y).map_err(raised)
    }

    /// Adds a variable of the value `value`; its id.
    fn add_variable(&mut self, value: f64) -> PyResult<usize> {
        self.host.add_variable(value).map_err(raised)
    }

    /// Removes entity `id` and every constraint on it; the indices of those.
    fn remove_entity(&mut self, id: usize) -> PyResult<Vec<usize>> {
        self.host.remove_entity(id).map_err(raised)
    }

    /// Holds every parameter of entity `id` where it is.
    fn fix_entity(&mut self, id: usize) -> PyResult<()> {
        self.host.fix_entity(id).map_err(raised)
    }

    /// Takes out the slots of what was removed and numbers what is left anew:
    /// the new id of every old entity and constraint (`None` for what is
    /// gone).
    fn compact(&mut self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.compact())
    }

    /// Lets every parameter of entity `id` move again.
    fn unfix_entity(&mut self, id: usize) -> PyResult<()> {
        self.host.unfix_entity(id).map_err(raised)
    }

    /// How reluctant entity `id` is to move when something else is dragged.
    fn set_entity_weight(&mut self, id: usize, weight: f64) -> PyResult<()> {
        self.host.set_entity_weight(id, weight).map_err(raised)
    }

    /// Names entity `id` `name`: no other entity's name, kept through
    /// `compact`, gone with the entity.
    fn set_entity_name(&mut self, id: usize, name: &str) -> PyResult<()> {
        self.host.set_entity_name(id, name).map_err(raised)
    }

    /// The name of entity `id`, if it has one.
    fn entity_name(&self, id: usize) -> Option<String> {
        self.host.entity_name(id)
    }

    /// The entity named `name`, if one is.
    fn entity_named(&self, name: &str) -> Option<usize> {
        self.host.entity_named(name)
    }

    /// Names constraint `index` `name`, as `set_entity_name` an entity.
    fn set_constraint_name(&mut self, index: usize, name: &str) -> PyResult<()> {
        self.host.set_constraint_name(index, name).map_err(raised)
    }

    /// The name of constraint `index`, if it has one.
    fn constraint_name(&self, index: usize) -> Option<String> {
        self.host.constraint_name(index)
    }

    /// The constraint named `name`, if one is.
    fn constraint_named(&self, name: &str) -> Option<usize> {
        self.host.constraint_named(name)
    }

    /// How many entity slots there are (ids do not shift on removal).
    #[getter]
    fn entity_count(&self) -> usize {
        self.host.entity_count()
    }

    /// The kind of entity `id`: `"Point"`, `"Line"`, `"Circle"`, …
    fn entity_kind(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.entity_kind(id).map_err(raised)?)
    }

    /// The parameters of entity `id`.
    fn entity_params(&self, id: usize) -> PyResult<Vec<f64>> {
        self.host.entity_params(id).map_err(raised)
    }

    /// Every parameter of the sketch, in order.
    fn params(&self) -> Vec<f64> {
        self.host.params()
    }

    /// Where point `p` is: `(x, y)`.
    fn point_coords(&self, p: &Bound<'_, PyAny>) -> PyResult<(f64, f64)> {
        let p = from_py("a point", p)?;
        let [x, y] = self.host.point_coords(p).map_err(raised)?;
        Ok((x, y))
    }

    /// Point entity `id`'s point.
    fn point(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.point(id).map_err(raised)?)
    }

    /// Where line `id` starts.
    fn line_start(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.line_start(id).map_err(raised)?)
    }

    /// Where line `id` ends.
    fn line_end(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.line_end(id).map_err(raised)?)
    }

    /// The centre of circle, arc or ellipse `id`.
    fn center(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.center(id).map_err(raised)?)
    }

    /// Where arc `id` starts.
    fn arc_start(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.arc_start(id).map_err(raised)?)
    }

    /// Where arc `id` ends.
    fn arc_end(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.arc_end(id).map_err(raised)?)
    }

    /// Adds constraint `c`, once it is checked against the sketch; its index.
    fn add_constraint(&mut self, c: &Bound<'_, PyAny>) -> PyResult<usize> {
        let c = from_py("a constraint", c)?;
        self.host.add_constraint(c).map_err(raised)
    }

    /// How many constraint slots there are (indices do not shift on removal).
    #[getter]
    fn constraint_count(&self) -> usize {
        self.host.constraint_count()
    }

    /// Constraint `index`.
    fn constraint(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.constraint(index).map_err(raised)?)
    }

    /// Removes constraint `index` (its slot stays).
    fn remove_constraint(&mut self, index: usize) -> PyResult<()> {
        self.host.remove_constraint(index).map_err(raised)
    }

    /// Enforces constraint `index`, or keeps it without enforcing it.
    fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> PyResult<()> {
        self.host
            .set_constraint_enabled(index, enabled)
            .map_err(raised)
    }

    /// The value of dimension `index`; `None` for a constraint without one.
    fn constraint_value(&self, index: usize) -> PyResult<Option<f64>> {
        self.host.constraint_value(index).map_err(raised)
    }

    /// Sets the value of dimension `index` (met by the next solve).
    fn set_constraint_value(&mut self, index: usize, value: f64) -> PyResult<()> {
        self.host.set_constraint_value(index, value).map_err(raised)
    }

    /// What dimension `index` measures as the geometry stands; `None` for a
    /// constraint without a value.
    fn measure(&self, index: usize) -> PyResult<Option<f64>> {
        self.host.measure(index).map_err(raised)
    }

    /// How hard constraint `index` is to be met: 0 (the default) is to be, a
    /// higher level gives way to each lower one.
    fn set_constraint_priority(&mut self, index: usize, level: u16) -> PyResult<()> {
        self.host
            .set_constraint_priority(index, level)
            .map_err(raised)
    }

    /// Makes dimension `index` a limit between `limits[0]` and `limits[1]` (an
    /// infinite end is none), or with `None` an equation again.
    fn set_constraint_limits(&mut self, index: usize, limits: Option<(f64, f64)>) -> PyResult<()> {
        self.host
            .set_constraint_limits(index, limits)
            .map_err(raised)
    }

    /// Solves it, with `options` or the default ones.
    #[pyo3(signature = (options=None))]
    fn solve(&mut self, py: Python<'_>, options: Option<&Bound<'_, PyAny>>) -> PyResult<Py<PyAny>> {
        let options = match options {
            Some(o) => Some(from_py("solve options", o)?),
            None => None,
        };
        to_py(py, &self.host.solve(options).map_err(raised)?)
    }

    /// What is defined, free, redundant and conflicting.
    fn diagnose(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.diagnose().map_err(raised)?)
    }

    /// How each constraint and entity stands.
    fn status(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.status().map_err(raised)?)
    }

    /// The sets of constraints that conflict.
    fn conflicts(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.conflicts().map_err(raised)?)
    }

    /// The degrees of freedom left.
    fn dof(&self) -> PyResult<i64> {
        self.host.dof().map_err(raised)
    }

    /// Up to `count` other solutions of a sketch its dimensions define, the
    /// nearest first, from `tries` starts: a list of `{params, distance}`.
    #[pyo3(signature = (count=8, tries=32))]
    fn alternatives(&self, py: Python<'_>, count: usize, tries: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.alternatives(count, tries).map_err(raised)?)
    }

    /// How every parameter follows the dimensions: per parameter, a list of
    /// `(constraint, dp/dv)`, or `None` where it is not determined.
    fn derivatives(&self) -> PyResult<gcs::Derivatives> {
        self.host.derivatives().map_err(raised)
    }

    /// Each of `variants` (lists of `(constraint, value)`) solved on a copy:
    /// a list of `(result, parameters)`. The sketch is not touched.
    #[pyo3(signature = (variants, options=None))]
    fn solve_variants(
        &self,
        py: Python<'_>,
        variants: Vec<Vec<(usize, f64)>>,
        options: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<Vec<(Py<PyAny>, Vec<f64>)>> {
        let options = match options {
            Some(o) => Some(from_py("solve options", o)?),
            None => None,
        };
        let solved = (self.host.solve_variants(&variants, options)).map_err(raised)?;
        let each = solved.into_iter().map(|(r, p)| Ok((to_py(py, &r)?, p)));
        each.collect()
    }

    /// What adding `c` would do, without adding it.
    fn would_add(&self, py: Python<'_>, c: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let c = from_py("a constraint", c)?;
        to_py(py, &self.host.would_add(&c).map_err(raised)?)
    }

    /// Puts constraint `index` on its other side; `None` for one that has no
    /// side.
    fn flip(&mut self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.flip(index).map_err(raised)?)
    }

    /// Solves from point `p` put at `(x, y)`: the solution nearest to it;
    /// `None` where there is none to find from there.
    fn solve_near(
        &mut self,
        py: Python<'_>,
        p: &Bound<'_, PyAny>,
        x: f64,
        y: f64,
    ) -> PyResult<Py<PyAny>> {
        let p = from_py("a point", p)?;
        to_py(py, &self.host.solve_near(p, x, y).map_err(raised)?)
    }

    /// Begins dragging `handles`, stored points (not an arc's ends, an
    /// ellipse's minor end or a contact: drag a point coincident with one);
    /// with `budget`, each frame spends about that many Newton iterations at
    /// most and catches up over the frames after.
    #[pyo3(signature = (handles, budget=None))]
    fn begin_drag(&mut self, handles: &Bound<'_, PyAny>, budget: Option<usize>) -> PyResult<Drag> {
        let handles: Vec<gcs::PointRef> = from_py("drag handles", handles)?;
        let drag = self.host.begin_drag(&handles, budget).map_err(raised)?;
        Ok(Drag { drag })
    }

    /// One frame of `drag`: `cursors[i]`, an `(x, y)`, is where its `i`-th
    /// handle is to be.
    fn drag_to(
        &mut self,
        py: Python<'_>,
        drag: &Drag,
        cursors: Vec<(f64, f64)>,
    ) -> PyResult<Py<PyAny>> {
        to_py(
            py,
            &self.host.drag_to(&drag.drag, &cursors).map_err(raised)?,
        )
    }

    /// Ends `drag` with a solve of the whole sketch.
    fn end_drag(&mut self, py: Python<'_>, drag: &Drag) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.end_drag(drag.drag.clone()).map_err(raised)?)
    }

    /// Makes `edit`, an edit as a request of the family `sketch` takes it, by
    /// name or number (what the calls above do not have: splines through
    /// points, offsets, copies, rigid groups, expressions, …): what it came
    /// to. One that cannot be made makes nothing.
    fn edit(&mut self, py: Python<'_>, edit: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let edit = from_py("an edit", edit)?;
        to_py(py, &self.host.edit(edit).map_err(raised)?)
    }

    /// The answer to `query`, a query as a request of the family `sketch`
    /// asks it (`{"query": "advise"}`).
    fn query(&self, py: Python<'_>, query: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let query = from_py("a query", query)?;
        to_py(py, &self.host.query(query).map_err(raised)?)
    }

    fn __repr__(&self) -> String {
        let (entities, constraints) = (self.host.entity_count(), self.host.constraint_count());
        format!("<gcs.Sketch of {entities} entities and {constraints} constraints>")
    }
}

/// `value` as a `[x, y, z]`.
fn vec3(what: &str, value: &Bound<'_, PyAny>) -> PyResult<[f64; 3]> {
    value
        .extract::<[f64; 3]>()
        .map_err(|_| PyValueError::new_err(format!("{what}: three numbers, x, y and z")))
}

/// `value` as a cursor of a 3D drag: `(x, y, z)`, a point to go to, or
/// `{"On": {"origin": …, "direction": …}}`, the line under a pixel of a view.
fn cursor(value: &Bound<'_, PyAny>) -> PyResult<gcs::rigid3d::Cursor> {
    match value.extract::<[f64; 3]>() {
        Ok(at) => Ok(gcs::rigid3d::Cursor::At(at.into())),
        Err(_) => from_py("a cursor", value),
    }
}

/// The cursors `values`, one for each handle or grip.
fn cursors(values: &Bound<'_, PyAny>) -> PyResult<Vec<gcs::rigid3d::Cursor>> {
    let mut each = Vec::new();
    for value in values.try_iter()? {
        each.push(cursor(&value?)?);
    }
    Ok(each)
}

/// An open drag of a 3D sketch: what `begin_drag` gives and `drag_to` and
/// `end_drag` take.
#[pyclass(module = "gcs", frozen)]
struct SpaceDrag {
    drag: gcs::space3d::SpaceDrag,
}

#[pymethods]
impl SpaceDrag {
    /// The points it moves, in the order their cursors are given.
    #[getter]
    fn handles(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.drag.handles())
    }
}

/// A 3D sketch, with the 2D sketches on its workplanes, built, solved,
/// diagnosed and dragged a call at a time.
#[pyclass(module = "gcs")]
#[derive(Default)]
struct SpaceSketch {
    host: gcs_host::SpaceSketch,
}

#[pymethods]
impl SpaceSketch {
    /// An empty 3D sketch.
    #[new]
    fn new() -> Self {
        SpaceSketch::default()
    }

    /// The 3D sketch of a document of `gcs::interchange` (checked as reading
    /// one is).
    #[staticmethod]
    fn from_json(text: &str) -> PyResult<Self> {
        let host = gcs_host::SpaceSketch::from_json(text).map_err(raised)?;
        Ok(SpaceSketch { host })
    }

    /// It as a document of `gcs::interchange`.
    fn to_json(&self) -> PyResult<String> {
        self.host.to_json().map_err(raised)
    }

    /// Adds a point at `at`, an `(x, y, z)`; its id.
    fn add_point(&mut self, at: &Bound<'_, PyAny>) -> PyResult<usize> {
        let at = vec3("a point", at)?;
        self.host.add_point(at).map_err(raised)
    }

    /// Adds a line from `start` to `end`; its id.
    fn add_line(&mut self, start: &Bound<'_, PyAny>, end: &Bound<'_, PyAny>) -> PyResult<usize> {
        let (start, end) = (vec3("a line", start)?, vec3("a line", end)?);
        self.host.add_line(start, end).map_err(raised)
    }

    /// Adds the plane through `through` across `normal`; its id.
    fn add_plane(
        &mut self,
        through: &Bound<'_, PyAny>,
        normal: &Bound<'_, PyAny>,
    ) -> PyResult<usize> {
        let (through, normal) = (vec3("a plane", through)?, vec3("a plane", normal)?);
        self.host.add_plane(through, normal).map_err(raised)
    }

    /// Adds a sphere about `center` of radius `r`; its id.
    fn add_sphere(&mut self, center: &Bound<'_, PyAny>, r: f64) -> PyResult<usize> {
        let center = vec3("a sphere", center)?;
        self.host.add_sphere(center, r).map_err(raised)
    }

    /// Adds a cylinder of radius `r` about the axis through `through` along
    /// `axis`; its id.
    fn add_cylinder(
        &mut self,
        through: &Bound<'_, PyAny>,
        axis: &Bound<'_, PyAny>,
        r: f64,
    ) -> PyResult<usize> {
        let (through, axis) = (vec3("a cylinder", through)?, vec3("a cylinder", axis)?);
        self.host.add_cylinder(through, axis, r).map_err(raised)
    }

    /// Adds a cone: its apex, the direction of its axis into it, and the angle
    /// between the axis and its side, in radians; its id.
    fn add_cone(
        &mut self,
        apex: &Bound<'_, PyAny>,
        axis: &Bound<'_, PyAny>,
        angle: f64,
    ) -> PyResult<usize> {
        let (apex, axis) = (vec3("a cone", apex)?, vec3("a cone", axis)?);
        self.host.add_cone(apex, axis, angle).map_err(raised)
    }

    /// Adds a torus about `center` and `axis`: `major` the radius of the
    /// circle the middle of its tube goes round, `minor` that of the tube; its
    /// id.
    fn add_torus(
        &mut self,
        center: &Bound<'_, PyAny>,
        axis: &Bound<'_, PyAny>,
        major: f64,
        minor: f64,
    ) -> PyResult<usize> {
        let (center, axis) = (vec3("a torus", center)?, vec3("a torus", axis)?);
        self.host
            .add_torus(center, axis, major, minor)
            .map_err(raised)
    }

    /// Adds a circle about `center` of radius `r`, in the plane across
    /// `normal`; its id.
    fn add_circle(
        &mut self,
        center: &Bound<'_, PyAny>,
        r: f64,
        normal: &Bound<'_, PyAny>,
    ) -> PyResult<usize> {
        let (center, normal) = (vec3("a circle", center)?, vec3("a circle", normal)?);
        self.host.add_circle(center, r, normal).map_err(raised)
    }

    /// Adds an arc about `center` of radius `r`, in the plane across
    /// `normal`, counter-clockwise about it from the angle `start` to `end`
    /// (radians) measured from `x_axis`; its id.
    #[allow(clippy::too_many_arguments)]
    fn add_arc(
        &mut self,
        center: &Bound<'_, PyAny>,
        r: f64,
        normal: &Bound<'_, PyAny>,
        x_axis: &Bound<'_, PyAny>,
        start: f64,
        end: f64,
    ) -> PyResult<usize> {
        let center = vec3("an arc", center)?;
        let (normal, x_axis) = (vec3("an arc", normal)?, vec3("an arc", x_axis)?);
        self.host
            .add_arc(center, r, normal, x_axis, start, end)
            .map_err(raised)
    }

    /// Adds a Bézier spline of `control_points`, four or more `(x, y, z)`;
    /// its id.
    fn add_spline(&mut self, control_points: &Bound<'_, PyAny>) -> PyResult<usize> {
        let mut points = Vec::new();
        for p in control_points.try_iter()? {
            points.push(vec3("a control point", &p?)?);
        }
        self.host.add_spline(&points).map_err(raised)
    }

    /// Adds a variable of the value `value`; its id.
    fn add_variable(&mut self, value: f64) -> PyResult<usize> {
        self.host.add_variable(value).map_err(raised)
    }

    /// Adds a copy of entity `of` that lies to it as `by` says (`{"Mirror":
    /// plane}`, `{"Move": {"from": …, "to": …, "times": 2}}`, `{"Turn":
    /// {"axis": line, "angle_rad": 1.0}}`), and the constraint that keeps it
    /// so: the copy's id and the constraint's index.
    fn add_copy(&mut self, of: usize, by: &Bound<'_, PyAny>) -> PyResult<(usize, usize)> {
        let by = from_py("a copy", by)?;
        self.host.add_copy(of, by).map_err(raised)
    }

    /// Adds a workplane through `origin` across `normal`, its sketch's x
    /// along `x_axis` (any, if none); its number.
    #[pyo3(signature = (origin, normal, x_axis=None))]
    fn add_workplane(
        &mut self,
        origin: &Bound<'_, PyAny>,
        normal: &Bound<'_, PyAny>,
        x_axis: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let (origin, normal) = (vec3("a workplane", origin)?, vec3("a workplane", normal)?);
        let x_axis = x_axis.map(|x| vec3("a workplane", x)).transpose()?;
        self.host
            .add_workplane(origin, normal, x_axis)
            .map_err(raised)
    }

    /// Lets workplane `workplane` move; the entity of its frame.
    fn free_workplane(&mut self, workplane: usize) -> PyResult<usize> {
        self.host.free_workplane(workplane).map_err(raised)
    }

    /// How many workplanes there are.
    #[getter]
    fn workplane_count(&self) -> usize {
        self.host.workplane_count()
    }

    /// Where workplane `workplane` is: `{origin, axes, frame, name}`.
    fn workplane_at(&self, py: Python<'_>, workplane: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.workplane_at(workplane).map_err(raised)?)
    }

    /// Names workplane `workplane` `name`: no other workplane's.
    fn set_workplane_name(&mut self, workplane: usize, name: &str) -> PyResult<()> {
        self.host
            .set_workplane_name(workplane, name)
            .map_err(raised)
    }

    /// The name of workplane `workplane`, if it has one.
    fn workplane_name(&self, workplane: usize) -> Option<String> {
        self.host.workplane_name(workplane)
    }

    /// The workplane named `name`, if one is.
    fn workplane_named(&self, name: &str) -> Option<usize> {
        self.host.workplane_named(name)
    }

    /// A copy of the 2D sketch on workplane `workplane`, to read (it is
    /// edited by `edit`).
    fn workplane_sketch(&self, workplane: usize) -> PyResult<Sketch> {
        let host = self.host.workplane_sketch(workplane).map_err(raised)?;
        Ok(Sketch { host })
    }

    /// Removes entity `id` and every constraint on it; the indices of those.
    fn remove_entity(&mut self, id: usize) -> PyResult<Vec<usize>> {
        self.host.remove_entity(id).map_err(raised)
    }

    /// Holds every parameter of entity `id` where it is.
    fn fix_entity(&mut self, id: usize) -> PyResult<()> {
        self.host.fix_entity(id).map_err(raised)
    }

    /// Lets every parameter of entity `id` move again.
    fn unfix_entity(&mut self, id: usize) -> PyResult<()> {
        self.host.unfix_entity(id).map_err(raised)
    }

    /// Takes out what was removed and numbers the rest anew: of the 3D
    /// sketch and of each workplane's, the new id of every old entity and
    /// constraint.
    fn compact(&mut self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let r = self.host.compact();
        let r = serde_json::json!({ "sketch": r.sketch, "workplanes": r.workplanes });
        to_py(py, &r)
    }

    /// Names entity `id` `name`.
    fn set_entity_name(&mut self, id: usize, name: &str) -> PyResult<()> {
        self.host.set_entity_name(id, name).map_err(raised)
    }

    /// The name of entity `id`, if it has one.
    fn entity_name(&self, id: usize) -> Option<String> {
        self.host.entity_name(id)
    }

    /// The entity named `name`, if one is.
    fn entity_named(&self, name: &str) -> Option<usize> {
        self.host.entity_named(name)
    }

    /// Names constraint `index` `name`.
    fn set_constraint_name(&mut self, index: usize, name: &str) -> PyResult<()> {
        self.host.set_constraint_name(index, name).map_err(raised)
    }

    /// The name of constraint `index`, if it has one.
    fn constraint_name(&self, index: usize) -> Option<String> {
        self.host.constraint_name(index)
    }

    /// The constraint named `name`, if one is.
    fn constraint_named(&self, name: &str) -> Option<usize> {
        self.host.constraint_named(name)
    }

    /// How many entity slots there are (ids do not shift on removal).
    #[getter]
    fn entity_count(&self) -> usize {
        self.host.entity_count()
    }

    /// The kind of entity `id`: `"SpacePoint"`, `"SpaceLine"`, `"Plane"`, …
    fn entity_kind(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.entity_kind(id).map_err(raised)?)
    }

    /// The parameters of entity `id`.
    fn entity_params(&self, id: usize) -> PyResult<Vec<f64>> {
        self.host.entity_params(id).map_err(raised)
    }

    /// Every parameter of the 3D sketch, in order.
    fn params(&self) -> Vec<f64> {
        self.host.params()
    }

    /// Where point `p` is, in space: `(x, y, z)`.
    fn point_coords(&self, p: &Bound<'_, PyAny>) -> PyResult<(f64, f64, f64)> {
        let p = from_py("a point", p)?;
        let [x, y, z] = self.host.point_coords(p).map_err(raised)?;
        Ok((x, y, z))
    }

    /// Adds constraint `c`, once it is checked against the sketch; its index.
    fn add_constraint(&mut self, c: &Bound<'_, PyAny>) -> PyResult<usize> {
        let c = from_py("a constraint", c)?;
        self.host.add_constraint(c).map_err(raised)
    }

    /// How many constraint slots the 3D sketch has.
    #[getter]
    fn constraint_count(&self) -> usize {
        self.host.constraint_count()
    }

    /// Constraint `index`.
    fn constraint(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.constraint(index).map_err(raised)?)
    }

    /// Removes constraint `index` (its slot stays).
    fn remove_constraint(&mut self, index: usize) -> PyResult<()> {
        self.host.remove_constraint(index).map_err(raised)
    }

    /// Enforces constraint `index`, or keeps it without enforcing it.
    fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> PyResult<()> {
        self.host
            .set_constraint_enabled(index, enabled)
            .map_err(raised)
    }

    /// The value of dimension `index`; `None` for a constraint without one.
    fn constraint_value(&self, index: usize) -> PyResult<Option<f64>> {
        self.host.constraint_value(index).map_err(raised)
    }

    /// Sets the value of dimension `index` (met by the next solve).
    fn set_constraint_value(&mut self, index: usize, value: f64) -> PyResult<()> {
        self.host.set_constraint_value(index, value).map_err(raised)
    }

    /// What dimension `index` measures as the geometry stands.
    fn measure(&self, index: usize) -> PyResult<Option<f64>> {
        self.host.measure(index).map_err(raised)
    }

    /// How hard constraint `index` is to be met: 0 (the default) is to be.
    fn set_constraint_priority(&mut self, index: usize, level: u16) -> PyResult<()> {
        self.host
            .set_constraint_priority(index, level)
            .map_err(raised)
    }

    /// Makes dimension `index` a limit between `limits[0]` and `limits[1]`,
    /// or with `None` an equation again.
    fn set_constraint_limits(&mut self, index: usize, limits: Option<(f64, f64)>) -> PyResult<()> {
        self.host
            .set_constraint_limits(index, limits)
            .map_err(raised)
    }

    /// Solves it, with the sketches on its workplanes.
    #[pyo3(signature = (options=None))]
    fn solve(&mut self, py: Python<'_>, options: Option<&Bound<'_, PyAny>>) -> PyResult<Py<PyAny>> {
        let options = options.map(|o| from_py("solve options", o)).transpose()?;
        to_py(py, &self.host.solve(options).map_err(raised)?)
    }

    /// What is defined, free, redundant and conflicting.
    fn diagnose(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.diagnose().map_err(raised)?)
    }

    /// How each constraint and entity stands.
    fn status(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.status().map_err(raised)?)
    }

    /// The sets of constraints that conflict.
    fn conflicts(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.conflicts().map_err(raised)?)
    }

    /// The degrees of freedom left.
    fn dof(&self) -> PyResult<i64> {
        self.host.dof().map_err(raised)
    }

    /// What adding `c` would do, without adding it.
    fn would_add(&self, py: Python<'_>, c: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let c = from_py("a constraint", c)?;
        to_py(py, &self.host.would_add(&c).map_err(raised)?)
    }

    /// Puts constraint `index` on its other side and solves; `None` for one
    /// that has no side.
    fn flip(&mut self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.flip(index).map_err(raised)?)
    }

    /// Begins dragging `handles`, points of the 3D sketch or of a
    /// workplane's; with `budget`, each frame spends about that many Newton
    /// iterations at most.
    #[pyo3(signature = (handles, budget=None))]
    fn begin_drag(
        &mut self,
        handles: &Bound<'_, PyAny>,
        budget: Option<usize>,
    ) -> PyResult<SpaceDrag> {
        let handles: Vec<gcs::space3d::SpacePointRef> = from_py("drag handles", handles)?;
        let drag = self.host.begin_drag(&handles, budget).map_err(raised)?;
        Ok(SpaceDrag { drag })
    }

    /// One frame of `drag`: `cursors[i]` is where its `i`-th handle is to go,
    /// `(x, y, z)` or `{"On": {"origin": …, "direction": …}}`.
    fn drag_to(
        &mut self,
        py: Python<'_>,
        drag: &SpaceDrag,
        cursors: &Bound<'_, PyAny>,
    ) -> PyResult<Py<PyAny>> {
        let cursors = self::cursors(cursors)?;
        to_py(
            py,
            &self.host.drag_to(&drag.drag, &cursors).map_err(raised)?,
        )
    }

    /// Ends `drag` with a solve of the whole sketch.
    fn end_drag(&mut self, py: Python<'_>, drag: &SpaceDrag) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.end_drag(drag.drag.clone()).map_err(raised)?)
    }

    /// Makes `edit`, an edit as a request of the family `space` takes it, by
    /// name or number: what it came to. One that cannot be made makes
    /// nothing.
    fn edit(&mut self, py: Python<'_>, edit: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let edit = from_py("an edit", edit)?;
        to_py(py, &self.host.edit(edit).map_err(raised)?)
    }

    /// The answer to `query`, a query as a request of the family `space` asks
    /// it.
    fn query(&self, py: Python<'_>, query: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let query = from_py("a query", query)?;
        to_py(py, &self.host.query(query).map_err(raised)?)
    }

    fn __repr__(&self) -> String {
        let (entities, constraints) = (self.host.entity_count(), self.host.constraint_count());
        let planes = self.host.workplane_count();
        format!(
            "<gcs.SpaceSketch of {entities} entities, {constraints} constraints and {planes} workplanes>"
        )
    }
}

/// An assembly on the move: what `Assembly.begin_motion` gives and
/// `drive_to` and `drag_to` take, frame after frame. A change to the
/// assembly by anything else ends it.
#[pyclass(module = "gcs")]
struct Motion {
    motion: gcs_host::Motion,
}

/// An assembly of rigid bodies, built, solved, diagnosed and moved a call at
/// a time.
#[pyclass(module = "gcs")]
#[derive(Default)]
struct Assembly {
    host: gcs_host::Assembly,
}

#[pymethods]
impl Assembly {
    /// An empty assembly.
    #[new]
    fn new() -> Self {
        Assembly::default()
    }

    /// The assembly of a document of `gcs::interchange` (checked as reading
    /// one is).
    #[staticmethod]
    fn from_json(text: &str) -> PyResult<Self> {
        let host = gcs_host::Assembly::from_json(text).map_err(raised)?;
        Ok(Assembly { host })
    }

    /// It as a document of `gcs::interchange`.
    fn to_json(&self) -> PyResult<String> {
        self.host.to_json().map_err(raised)
    }

    /// Adds a body at `position`, turned by `rotation` (a quaternion `(x, y,
    /// z, w)`), `scale` times as large as the constraints on it draw it; its
    /// id.
    #[pyo3(signature = (position=None, rotation=None, scale=1.0))]
    fn add_body(
        &mut self,
        position: Option<&Bound<'_, PyAny>>,
        rotation: Option<[f64; 4]>,
        scale: f64,
    ) -> PyResult<usize> {
        let position = position.map(|p| vec3("a position", p)).transpose()?;
        let rotation = rotation.unwrap_or([0.0, 0.0, 0.0, 1.0]);
        self.host
            .add_body(position.unwrap_or([0.0; 3]), rotation, scale)
            .map_err(raised)
    }

    /// How many body slots there are (ids do not shift on removal).
    #[getter]
    fn body_count(&self) -> usize {
        self.host.body_count()
    }

    /// Where body `id` is and how it is turned: `{position, rotation}`.
    fn pose(&self, py: Python<'_>, id: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.pose(id).map_err(raised)?)
    }

    /// Puts body `id` at `position`, turned by `rotation` (what is not given
    /// stays as it is): where the next solve starts from.
    #[pyo3(signature = (id, position=None, rotation=None))]
    fn place(
        &mut self,
        id: usize,
        position: Option<&Bound<'_, PyAny>>,
        rotation: Option<[f64; 4]>,
    ) -> PyResult<()> {
        let position = position.map(|p| vec3("a position", p)).transpose()?;
        self.host.place(id, position, rotation).map_err(raised)
    }

    /// Makes body `id` `scale` times as large as the constraints on it draw
    /// it.
    fn set_body_scale(&mut self, id: usize, scale: f64) -> PyResult<()> {
        self.host.set_body_scale(id, scale).map_err(raised)
    }

    /// Holds body `id` where it is, turned as it is: the index of the
    /// constraint that does.
    fn ground(&mut self, id: usize) -> PyResult<usize> {
        self.host.ground(id).map_err(raised)
    }

    /// Removes body `id` and every constraint on it; the indices of those.
    fn remove_body(&mut self, id: usize) -> PyResult<Vec<usize>> {
        self.host.remove_body(id).map_err(raised)
    }

    /// Names body `id` `name`.
    fn set_body_name(&mut self, id: usize, name: &str) -> PyResult<()> {
        self.host.set_body_name(id, name).map_err(raised)
    }

    /// The name of body `id`, if it has one.
    fn body_name(&self, id: usize) -> Option<String> {
        self.host.body_name(id)
    }

    /// The body named `name`, if one is.
    fn body_named(&self, name: &str) -> Option<usize> {
        self.host.body_named(name)
    }

    /// Takes out what was removed and numbers the rest anew: per old body
    /// and constraint, the new one.
    fn compact(&mut self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let r = self.host.compact();
        let r = serde_json::json!({ "bodies": r.entities, "constraints": r.constraints });
        to_py(py, &r)
    }

    /// Adds constraint `c` (`{"Joint": {…}}`, `{"Drive": {…}}`, `{"Mate":
    /// {…}}`, …), once it is checked against the assembly; its index.
    fn add_constraint(&mut self, c: &Bound<'_, PyAny>) -> PyResult<usize> {
        let c = from_py("a constraint", c)?;
        self.host.add_constraint(c).map_err(raised)
    }

    /// How many constraint slots there are.
    #[getter]
    fn constraint_count(&self) -> usize {
        self.host.constraint_count()
    }

    /// Constraint `index`.
    fn constraint(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.constraint(index).map_err(raised)?)
    }

    /// Removes constraint `index` (its slot stays).
    fn remove_constraint(&mut self, index: usize) -> PyResult<()> {
        self.host.remove_constraint(index).map_err(raised)
    }

    /// Enforces constraint `index`, or keeps it without enforcing it.
    fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> PyResult<()> {
        self.host
            .set_constraint_enabled(index, enabled)
            .map_err(raised)
    }

    /// The value of dimension or drive `index`; `None` for a constraint
    /// without one.
    fn constraint_value(&self, index: usize) -> PyResult<Option<f64>> {
        self.host.constraint_value(index).map_err(raised)
    }

    /// Sets the value of dimension or drive `index` (met by the next solve).
    fn set_constraint_value(&mut self, index: usize, value: f64) -> PyResult<()> {
        self.host.set_constraint_value(index, value).map_err(raised)
    }

    /// What constraint `index` measures where the bodies are.
    fn measure(&self, index: usize) -> PyResult<Option<f64>> {
        self.host.measure(index).map_err(raised)
    }

    /// Names constraint `index` `name`.
    fn set_constraint_name(&mut self, index: usize, name: &str) -> PyResult<()> {
        self.host.set_constraint_name(index, name).map_err(raised)
    }

    /// The name of constraint `index`, if it has one.
    fn constraint_name(&self, index: usize) -> Option<String> {
        self.host.constraint_name(index)
    }

    /// The constraint named `name`, if one is.
    fn constraint_named(&self, name: &str) -> Option<usize> {
        self.host.constraint_named(name)
    }

    /// Solves it from where its bodies are.
    #[pyo3(signature = (options=None))]
    fn solve(&mut self, py: Python<'_>, options: Option<&Bound<'_, PyAny>>) -> PyResult<Py<PyAny>> {
        let options = options.map(|o| from_py("solve options", o)).transpose()?;
        to_py(py, &self.host.solve(options).map_err(raised)?)
    }

    /// What is defined, free, redundant and conflicting.
    fn diagnose(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.diagnose().map_err(raised)?)
    }

    /// How each body and constraint stands.
    fn status(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.status().map_err(raised)?)
    }

    /// The sets of constraints that conflict.
    fn conflicts(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &self.host.conflicts().map_err(raised)?)
    }

    /// The degrees of freedom left.
    fn dof(&self) -> PyResult<i64> {
        self.host.dof().map_err(raised)
    }

    /// What adding `c` would do, without adding it.
    fn would_add(&self, py: Python<'_>, c: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let c = from_py("a constraint", c)?;
        to_py(py, &self.host.would_add(c).map_err(raised)?)
    }

    /// Begins moving it the way it is put together, from where its bodies
    /// are.
    fn begin_motion(&self) -> PyResult<Motion> {
        let motion = self.host.begin_motion().map_err(raised)?;
        Ok(Motion { motion })
    }

    /// One frame of `motion`, by drives: each `(constraint, value)` of `to`
    /// taken there, together and evenly, the bodies following.
    fn drive_to(
        &mut self,
        py: Python<'_>,
        motion: &mut Motion,
        to: Vec<(usize, f64)>,
    ) -> PyResult<Py<PyAny>> {
        let frame = self.host.drive_to(&mut motion.motion, &to);
        to_py(py, &frame.map_err(raised)?)
    }

    /// One frame of `motion`, by grips: `grips[i]`, a `(body, (x, y, z))`, a
    /// point of a body in its own coordinates, taken as near `cursors[i]` as
    /// the constraints let it.
    fn drag_to(
        &mut self,
        py: Python<'_>,
        motion: &mut Motion,
        grips: Vec<(usize, [f64; 3])>,
        cursors: &Bound<'_, PyAny>,
    ) -> PyResult<Py<PyAny>> {
        let cursors = self::cursors(cursors)?;
        if cursors.len() != grips.len() {
            return Err(PyValueError::new_err(format!(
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
        let frame = self.host.drag_to(&mut motion.motion, &drags);
        to_py(py, &frame.map_err(raised)?)
    }

    /// Makes `edit`, an edit as a request of the family `assembly` takes it,
    /// by name or number: what it came to. One that cannot be made makes
    /// nothing.
    fn edit(&mut self, py: Python<'_>, edit: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let edit = from_py("an edit", edit)?;
        to_py(py, &self.host.edit(edit).map_err(raised)?)
    }

    /// The answer to `query`, a query as a request of the family `assembly`
    /// asks it.
    fn query(&self, py: Python<'_>, query: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let query = from_py("a query", query)?;
        to_py(py, &self.host.query(query).map_err(raised)?)
    }

    fn __repr__(&self) -> String {
        let (bodies, constraints) = (self.host.body_count(), self.host.constraint_count());
        format!("<gcs.Assembly of {bodies} bodies and {constraints} constraints>")
    }
}

/// The JSON Schema of a file of the interchange format, as a JSON text: of
/// `"document"`, `"log"`, `"request"` or `"answer"`.
#[pyfunction]
fn schema(kind: &str) -> PyResult<String> {
    use gcs::interchange::Schema;
    let of = Schema::ALL.into_iter().find(|s| s.name() == kind);
    let of = of.ok_or_else(|| {
        PyValueError::new_err(format!(
            "no schema of {kind:?}: there are document, log, request and answer"
        ))
    })?;
    Ok(gcs::interchange::schema(of).to_string())
}

/// The JSON Schema of the edits and the queries of `request`, family by
/// family, as a JSON text `{"sketch": {"edit": …, "query": …}, "space": {…},
/// "assembly": {…}}`.
#[pyfunction]
fn agent_schema() -> String {
    gcs_host::agent::schema().to_string()
}

/// The module `gcs._gcs`, which `gcs` (`python/gcs/__init__.py`) takes its
/// classes from.
#[pymodule]
#[pyo3(name = "_gcs")]
fn gcs_python(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Sketch>()?;
    m.add_class::<Drag>()?;
    m.add_class::<SpaceSketch>()?;
    m.add_class::<SpaceDrag>()?;
    m.add_class::<Assembly>()?;
    m.add_class::<Motion>()?;
    m.add_function(wrap_pyfunction!(request, m)?)?;
    m.add_function(wrap_pyfunction!(schema, m)?)?;
    m.add_function(wrap_pyfunction!(agent_schema, m)?)?;
    Ok(())
}
