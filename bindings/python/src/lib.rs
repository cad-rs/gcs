//! The Python binding of `gcs`: the module `gcs`, with a `Sketch` class to
//! build, solve, diagnose and drag a 2D sketch a call at a time, and
//! `request`, one JSON request in and one answer out (see `gcs_host::agent`:
//! edits and queries of a 2D sketch by name, and the solves and diagnoses of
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

    fn __repr__(&self) -> String {
        let (entities, constraints) = (self.host.entity_count(), self.host.constraint_count());
        format!("<gcs.Sketch of {entities} entities and {constraints} constraints>")
    }
}

/// The module `gcs._gcs`, which `gcs` (`python/gcs/__init__.py`) takes its
/// classes from.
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

#[pymodule]
#[pyo3(name = "_gcs")]
fn gcs_python(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Sketch>()?;
    m.add_class::<Drag>()?;
    m.add_function(wrap_pyfunction!(request, m)?)?;
    m.add_function(wrap_pyfunction!(schema, m)?)?;
    m.add_function(wrap_pyfunction!(agent_schema, m)?)?;
    Ok(())
}
