//! Requests by name, for a host that is a program writing models (an agent,
//! a model): in one JSON call a 2D sketch, a 3D sketch or an assembly is
//! edited, or asked about, and every entity, body and constraint in the call
//! may be called by the name it was given ([`gcs::names`]) as well as by its
//! number.
//!
//! ```json
//! { "format": "gcs", "version": 1, "request": "edit", "model": { … },
//!   "edits": [ { "edit": "add_line", "name": "base", "x1": 0, "y1": 0, "x2": 4, "y2": 0.2 },
//!              { "edit": "constrain", "name": "flat", "constraint": { "Horizontal": "base" } },
//!              { "edit": "solve" } ] }
//! → { "format": "gcs", "version": 1, "answer": "edited", "model": { … },
//!     "results": [ { "entity": "base" }, { "constraint": "flat" }, { "outcome": { … } } ] }
//!
//! { "format": "gcs", "version": 1, "request": "query", "model": { … },
//!   "queries": [ { "query": "conflicts" }, { "query": "describe" } ] }
//! → { "format": "gcs", "version": 1, "answer": "queried", "results": [ [ … ], { … } ] }
//!
//! { "format": "gcs", "version": 1, "request": "edit", "family": "space",
//!   "edits": [ { "edit": "add_line", "name": "edge", "from": [0, 0, 0], "to": [4, 0.2, 1] },
//!              { "edit": "constrain", "constraint": { "LineLength": { "line": "edge", "length": 5 } } } ] }
//! ```
//!
//! The `model` is a document's: `{"family": "sketch", "sketch": {…}}` (a 2D
//! sketch), `{"family": "space", "sketch": {…}}` (a 3D sketch, with its
//! workplanes) or `{"family": "assembly", "system": {…}, "positions": […],
//! "rotations": […]}`. Its family says what the edits and the queries are
//! (`schema()`, under the `schema` feature, has them, family by family). An
//! edit without a model starts from an empty one of the family `family`: a 2D
//! sketch, if none is given.
//!
//! In a constraint (and a point) of a call, a text is the name of what it
//! stands for: of an entity in a sketch, `{"Horizontal": "base"}`,
//! `{"Coincident": [{"LineEnd": "base"}, {"LineStart": "side"}]}`; of a
//! point of the sketch on a workplane, in that sketch, `{"OnWorkplane":
//! {"workplane": 0, "point": {"LineEnd": "rim"}}}`; of a body, or of the
//! joint a drive, a limit, a gear or a rack works on, in an assembly. Where an
//! edit or a query takes an entity, a body or a constraint, it takes its
//! number or its name. What is answered calls everything that has a name by
//! its name, and the rest by its number; what is of the sketch on a workplane
//! is `{"workplane": 0, "entity": …}` or `{"workplane": 0, "constraint": …}`.
//!
//! The edits of a call are made one after another, on a copy: if one cannot
//! be made, none is, and the answer is an error that says which (`at`, from
//! 0) and why. A request that is neither an edit nor a query is answered by
//! [`gcs::interchange::request`] (a solve or a diagnosis, of any family).
//!
//! A call may be given a time, `"seconds": 10`, for all it asks: past it,
//! what was being made or asked stops ([`gcs::Stop::during`]), and the answer
//! is `{"answer": "interrupted", "at": …, "message": …}`, with the answers to
//! the queries before (`results`); of edits none is made. (A solve's own
//! `seconds` is of it alone, and ends it `Interrupted`.)

mod assembly;
mod plane;
mod space;

use serde::de::DeserializeOwned;
use serde::Deserialize;
use serde_json::{json, Value};

use gcs::interchange::{Model, FORMAT, VERSION};

use crate::{Error, Result, Sketch};

/// Answers `text`, a request (see the [module docs](self)).
pub fn request(text: &str) -> String {
    let asked: Value = match serde_json::from_str(text) {
        Ok(v) => v,
        Err(_) => return gcs::interchange::request(text),
    };
    let kind = asked.get("request").and_then(Value::as_str);
    if !matches!(kind, Some("edit" | "query")) {
        return gcs::interchange::request(text);
    }
    let answer = match header(&asked).and_then(|()| answer(asked)) {
        Ok(answer) => answer,
        Err((at, e)) => {
            let mut error = json!({ "answer": "error", "message": e.message() });
            if let Some(at) = at {
                error["at"] = at.into();
            }
            error
        }
    };
    let mut file = json!({ "format": FORMAT, "version": VERSION });
    file.as_object_mut()
        .unwrap()
        .extend(answer.as_object().unwrap().clone());
    serde_json::to_string_pretty(&file).expect("plain JSON")
}

/// The JSON Schema of an edit and of a query of each family, for a host
/// that writes them (an agent's tools, say): `{"sketch": {"edit": …,
/// "query": …}, "space": {…}, "assembly": {…}}`.
#[cfg(feature = "schema")]
pub fn schema() -> Value {
    fn root<T: schemars::JsonSchema>() -> Value {
        let settings = schemars::generate::SchemaSettings::draft2020_12();
        settings
            .into_generator()
            .into_root_schema_for::<T>()
            .to_value()
    }
    json!({
        "sketch": { "edit": root::<plane::Edit>(), "query": root::<plane::Query>() },
        "space": { "edit": root::<space::SpaceEdit>(), "query": root::<space::SpaceQuery>() },
        "assembly": {
            "edit": root::<assembly::AssemblyEdit>(),
            "query": root::<assembly::AssemblyQuery>(),
        },
    })
}

/// Why a request was not answered: the edit or the query it came to, if one
/// did, and what was wrong.
type Failed = (Option<usize>, Error);

fn header(asked: &Value) -> std::result::Result<(), Failed> {
    let format = asked.get("format").and_then(Value::as_str);
    let version = asked.get("version").and_then(Value::as_u64);
    if format != Some(FORMAT) {
        return Err((
            None,
            Error::new(format!("not a {FORMAT} file: format {format:?}")),
        ));
    }
    if version != Some(u64::from(VERSION)) {
        let said = format!("version {version:?} of the format; this reads {VERSION}");
        return Err((None, Error::new(said)));
    }
    Ok(())
}

/// What is asked.
#[derive(Deserialize)]
#[serde(tag = "request", rename_all = "snake_case")]
enum Asked {
    Edit {
        #[serde(default)]
        model: Option<Value>,
        /// The family of the model to start from, without one.
        #[serde(default)]
        family: Option<Family>,
        edits: Vec<Value>,
        /// How long the edits may take, in all.
        #[serde(default)]
        seconds: Option<f64>,
    },
    Query {
        model: Value,
        queries: Vec<Value>,
        /// How long the queries may take, in all.
        #[serde(default)]
        seconds: Option<f64>,
    },
}

/// The time a call is given, and what stops it then.
struct Within {
    stop: gcs::Stop,
    seconds: f64,
}

impl Within {
    fn of(seconds: Option<f64>) -> std::result::Result<Option<Within>, Failed> {
        let stop = stop_after(seconds).map_err(|e| (None, e))?;
        Ok(stop
            .zip(seconds)
            .map(|(stop, seconds)| Within { stop, seconds }))
    }
}

/// The family of a model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Family {
    Sketch,
    Space,
    Assembly,
}

impl Family {
    /// The family of `model`, as its `family` says.
    fn of(model: &Value) -> Result<Family> {
        let said = model.get("family").cloned().unwrap_or(Value::Null);
        serde_json::from_value(said.clone()).map_err(|_| {
            Error::new(format!(
                "a model of the family {said}: one of \"sketch\", \"space\", \"assembly\""
            ))
        })
    }

    fn name(self) -> &'static str {
        match self {
            Family::Sketch => "sketch",
            Family::Space => "space",
            Family::Assembly => "assembly",
        }
    }
}

fn answer(asked: Value) -> std::result::Result<Value, Failed> {
    let asked: Asked = serde_json::from_value(strip(asked)).map_err(|e| (None, read_error(e)))?;
    match asked {
        Asked::Edit {
            model,
            family,
            edits,
            seconds,
        } => {
            let within = Within::of(seconds)?;
            let of_model = (model.as_ref().map(Family::of).transpose()).map_err(|e| (None, e))?;
            let family = match (of_model, family) {
                (Some(m), Some(f)) if m != f => {
                    let said = format!(
                        "a model of the {} family, edited as one of the {}",
                        m.name(),
                        f.name()
                    );
                    return Err((None, Error::new(said)));
                }
                (m, f) => m.or(f).unwrap_or(Family::Sketch),
            };
            let within = within.as_ref();
            match family {
                Family::Sketch => edited::<Sketch>(model, edits, within),
                Family::Space => edited::<space::Space>(model, edits, within),
                Family::Assembly => edited::<assembly::Assembly>(model, edits, within),
            }
        }
        Asked::Query {
            model,
            queries,
            seconds,
        } => {
            let within = Within::of(seconds)?;
            let within = within.as_ref();
            match Family::of(&model).map_err(|e| (None, e))? {
                Family::Sketch => queried::<Sketch>(model, queries, within),
                Family::Space => queried::<space::Space>(model, queries, within),
                Family::Assembly => queried::<assembly::Assembly>(model, queries, within),
            }
        }
    }
}

/// A model of a family, edited and asked about by name.
trait Agent: Sized + Clone {
    /// Its edits.
    type Edit: DeserializeOwned;
    /// Its questions.
    type Query: DeserializeOwned;
    /// An empty one.
    fn empty() -> Self;
    /// The one `model` is, checked as reading a document checks it; one of
    /// another family is an error.
    fn read(model: Model) -> Result<Self>;
    /// It as a document's model.
    fn write(&self) -> Model;
    /// Makes `edit`: what it came to.
    fn make(&mut self, edit: Self::Edit) -> Result<Value>;
    /// The answer to `query`.
    fn ask(&self, query: Self::Query) -> Result<Value>;
}

/// Makes `edit`, one edit of `agent`'s family as a request has it: what it
/// came to. An edit that cannot be made makes nothing.
fn edit_one<A: Agent>(agent: &mut A, edit: Value) -> Result<Value> {
    let edit = serde_json::from_value::<A::Edit>(edit).map_err(read_error)?;
    let before = agent.clone();
    let made = agent.make(edit);
    if made.is_err() {
        *agent = before;
    }
    made
}

/// The answer to `query`, one query of `agent`'s family as a request has it.
fn query_one<A: Agent>(agent: &A, query: Value) -> Result<Value> {
    let query = serde_json::from_value::<A::Query>(query).map_err(read_error)?;
    agent.ask(query)
}

/// One edit of a 2D sketch ([`Sketch::edit`]).
pub(crate) fn edit_sketch(sketch: &mut Sketch, edit: Value) -> Result<Value> {
    edit_one(sketch, edit)
}

/// One query of a 2D sketch ([`Sketch::query`]).
pub(crate) fn query_sketch(sketch: &Sketch, query: Value) -> Result<Value> {
    query_one(sketch, query)
}

/// One edit of a 3D sketch ([`crate::SpaceSketch::edit`]).
pub(crate) fn edit_space(sketch: &mut crate::SpaceSketch, edit: Value) -> Result<Value> {
    edit_one(sketch, edit)
}

/// One query of a 3D sketch ([`crate::SpaceSketch::query`]).
pub(crate) fn query_space(sketch: &crate::SpaceSketch, query: Value) -> Result<Value> {
    query_one(sketch, query)
}

/// One edit of an assembly ([`crate::Assembly::edit`]).
pub(crate) fn edit_assembly(assembly: &mut crate::Assembly, edit: Value) -> Result<Value> {
    edit_one(assembly, edit)
}

/// One query of an assembly ([`crate::Assembly::query`]).
pub(crate) fn query_assembly(assembly: &crate::Assembly, query: Value) -> Result<Value> {
    query_one(assembly, query)
}

fn edited<A: Agent>(
    model: Option<Value>,
    edits: Vec<Value>,
    within: Option<&Within>,
) -> std::result::Result<Value, Failed> {
    let mut agent = match model {
        Some(model) => model_of(model).and_then(A::read).map_err(|e| (None, e))?,
        None => A::empty(),
    };
    let results = each(edits, "edit", within, |edit| {
        serde_json::from_value::<A::Edit>(edit)
            .map_err(read_error)
            .and_then(|edit| agent.make(edit))
    })?;
    let results = match results {
        Each::Done(results) => results,
        // Nothing is made: the model is as it was.
        Each::Stopped { at, said, .. } => return Ok(interrupted(at, said, None)),
    };
    let model = value_of(&agent.write()).map_err(|e| (None, e))?;
    Ok(json!({ "answer": "edited", "model": model, "results": results }))
}

fn queried<A: Agent>(
    model: Value,
    queries: Vec<Value>,
    within: Option<&Within>,
) -> std::result::Result<Value, Failed> {
    let agent = model_of(model).and_then(A::read).map_err(|e| (None, e))?;
    let results = each(queries, "query", within, |query| {
        serde_json::from_value::<A::Query>(query)
            .map_err(read_error)
            .and_then(|query| agent.ask(query))
    })?;
    Ok(match results {
        Each::Done(results) => json!({ "answer": "queried", "results": results }),
        Each::Stopped { at, said, results } => interrupted(at, said, Some(results)),
    })
}

/// What [`each`] came to: an answer to every one, or where the time ran out.
enum Each {
    Done(Vec<Value>),
    Stopped {
        at: usize,
        said: String,
        results: Vec<Value>,
    },
}

/// The answer of a call whose time ran out at `at`, with the answers before.
fn interrupted(at: usize, said: String, results: Option<Vec<Value>>) -> Value {
    let mut answer = json!({ "answer": "interrupted", "at": at, "message": said });
    if let Some(results) = results {
        answer["results"] = results.into();
    }
    answer
}

/// What `answer` comes to for each of `asked` in turn (an edit or a query,
/// as `field` says which), or why the first that fails does, and which it is;
/// or, `within` a time, where that ran out.
fn each(
    asked: Vec<Value>,
    field: &str,
    within: Option<&Within>,
    mut answer: impl FnMut(Value) -> Result<Value>,
) -> std::result::Result<Each, Failed> {
    let mut results = Vec::with_capacity(asked.len());
    for (at, one) in asked.into_iter().enumerate() {
        let kind = (one.get(field).and_then(Value::as_str))
            .unwrap_or("?")
            .to_owned();
        let answered = match within {
            None => answer(one),
            Some(within) => match within.stop.during(|| answer(one)) {
                Some(answered) => answered,
                None => {
                    let said = format!(
                        "{field} {at} ({kind}): not done in {} seconds",
                        within.seconds
                    );
                    return Ok(Each::Stopped { at, said, results });
                }
            },
        };
        let answered = answered.map_err(|e| {
            let said = format!("{field} {at} ({kind}): {}", e.message());
            (Some(at), Error::new(said))
        })?;
        results.push(answered);
    }
    Ok(Each::Done(results))
}

/// The request without its header, which [`Asked`] does not have.
fn strip(mut asked: Value) -> Value {
    if let Some(map) = asked.as_object_mut() {
        map.remove("format");
        map.remove("version");
    }
    asked
}

/// What the check of a constraint found, as the check of a model words it:
/// the constraint would make the model one not to solve.
pub(crate) fn unfit<E: std::fmt::Display>(errors: Vec<E>) -> Error {
    let what: Vec<String> = errors.iter().map(E::to_string).collect();
    Error::new(gcs::interchange::Error::Invalid(what).to_string())
}

fn read_error(e: serde_json::Error) -> Error {
    Error::new(e.to_string())
}

/// The expression `value` stands for, its variables by number or by name, a
/// name looked up by `entity_of` (only theirs: the names of functions and
/// operators are texts too).
fn expression_from(value: Value, entity_of: &dyn Fn(String) -> Result<usize>) -> Result<gcs::Expr> {
    fn variables(value: Value, entity_of: &dyn Fn(String) -> Result<usize>) -> Result<Value> {
        Ok(match value {
            Value::Object(map) => {
                let entries = map.into_iter().map(|(k, v)| {
                    let v = match (k.as_str(), v) {
                        ("Variable", Value::String(name)) => entity_of(name)?.into(),
                        (_, v) => variables(v, entity_of)?,
                    };
                    Ok((k, v))
                });
                Value::Object(entries.collect::<Result<_>>()?)
            }
            Value::Array(items) => {
                let items = items.into_iter().map(|v| variables(v, entity_of));
                Value::Array(items.collect::<Result<_>>()?)
            }
            other => other,
        })
    }
    serde_json::from_value(variables(value, entity_of)?).map_err(read_error)
}

/// Expression `e` written out, each variable in it called as `entity_ref`
/// calls it.
fn expression_named(e: &gcs::Expr, entity_ref: &dyn Fn(usize) -> Value) -> Value {
    fn call(value: Value, entity_ref: &dyn Fn(usize) -> Value) -> Value {
        match value {
            Value::Object(map) => Value::Object(
                map.into_iter()
                    .map(|(k, v)| match (k.as_str(), v) {
                        ("Variable", Value::Number(n)) if n.as_u64().is_some() => {
                            let id = n.as_u64().unwrap() as usize;
                            (k, entity_ref(id))
                        }
                        (_, v) => (k, call(v, entity_ref)),
                    })
                    .collect(),
            ),
            Value::Array(items) => {
                Value::Array(items.into_iter().map(|v| call(v, entity_ref)).collect())
            }
            other => other,
        }
    }
    let written = serde_json::to_value(e).expect("an expression is JSON");
    call(written, entity_ref)
}

/// That the cursor of a 3D drag is one: of numbers, along a direction.
pub(crate) fn cursor_fits(cursor: &gcs::rigid3d::Cursor) -> Result<()> {
    let numbers = match *cursor {
        gcs::rigid3d::Cursor::At(at) => at.to_array().to_vec(),
        gcs::rigid3d::Cursor::On { origin, direction } => {
            if direction == glam::DVec3::ZERO {
                return Err(Error::new("a cursor along no direction"));
            }
            [origin.to_array(), direction.to_array()].concat()
        }
    };
    crate::finite("a cursor", &numbers)
}

/// Puts what `describe` says of a constraint's priority (when it is above
/// zero) and limits (when it is one: `{"min", "max"}`, none for no end) into
/// `d`.
fn put_priority_and_limits(d: &mut Value, level: u16, limits: Option<(f64, f64)>) {
    if level > 0 {
        d["priority"] = level.into();
    }
    if let Some((min, max)) = limits {
        let end = |v: f64| v.is_finite().then_some(v);
        d["limits"] = json!({ "min": end(min), "max": end(max) });
    }
}

/// A dimension or a drive and the value to give it, of a variant (the query
/// `variants`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
struct Setting {
    /// Its name or number; of a 3D sketch, one of a workplane's is
    /// `{"workplane": 0, "constraint": …}`.
    constraint: Value,
    /// The value to give it.
    value: f64,
}

/// The most variants one query solves.
const MOST_VARIANTS: usize = 1000;

/// The variants `variants`, no more than [`MOST_VARIANTS`], each setting a
/// finite value, with each constraint the number `slot` gives it.
fn variants_of(
    variants: Vec<Vec<Setting>>,
    slot: &dyn Fn(Value) -> Result<usize>,
) -> Result<Vec<Vec<(usize, f64)>>> {
    if variants.len() > MOST_VARIANTS {
        return Err(Error::new(format!(
            "{} variants: at most {MOST_VARIANTS} at a time",
            variants.len()
        )));
    }
    let each = variants.into_iter().map(|settings| {
        let each = settings.into_iter().map(|s| {
            if !s.value.is_finite() {
                return Err(Error::new(format!(
                    "a value of {}: not a finite number",
                    s.value
                )));
            }
            Ok((slot(s.constraint)?, s.value))
        });
        each.collect::<Result<Vec<_>>>()
    });
    each.collect()
}

/// The options of a query that solves, checked: the defaults if none.
fn solve_options(options: Option<gcs::SolveOptions>) -> Result<gcs::SolveOptions> {
    let options = options.unwrap_or_default();
    if !(options.tolerance.is_finite() && options.tolerance > 0.0) {
        return Err(Error::new(format!(
            "a tolerance of {}: a finite number above nothing",
            options.tolerance
        )));
    }
    Ok(options)
}

/// What `model` comes to, and how like `reference` it is (the query
/// `evaluate`).
fn evaluated(
    model: &Model,
    reference: Option<Value>,
    options: Option<gcs::SolveOptions>,
) -> Result<Value> {
    let reference = reference.map(model_of).transpose()?;
    let options = solve_options(options)?;
    let e = gcs::interchange::evaluate(model, reference.as_ref(), &options);
    serde_json::to_value(e).map_err(|e| Error::new(e.to_string()))
}

/// The model of a document whose `model` is `model`, checked.
fn model_of(model: Value) -> Result<Model> {
    let text = json!({ "format": FORMAT, "version": VERSION, "model": model }).to_string();
    Model::from_json(&text).map_err(|e| Error::new(e.to_string()))
}

/// `model` as the `model` of a document.
fn value_of(model: &Model) -> Result<Value> {
    let text = model.to_json().map_err(|e| Error::new(e.to_string()))?;
    let mut file: Value = serde_json::from_str(&text).expect("a document is JSON");
    Ok(file["model"].take())
}

/// The error a model of the family `family` is, read as one of `wanted`.
fn other_family(model: &Model, wanted: &str) -> Error {
    let family = model.family();
    Error::new(format!(
        "a model of the {family} family, not of the {wanted}"
    ))
}

/// An entity, a body or a constraint: its number, or its name.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(untagged)]
enum Ref {
    /// Its number: an entity's or a body's id, a constraint's index.
    Number(usize),
    /// The name it was given.
    Name(String),
}

impl Ref {
    /// The number `self` is, by `named` if it is a name; `what` it is of
    /// (`"entity"`, `"constraint"`, …) for the error of a name not given.
    fn number(&self, what: &str, named: impl Fn(&str) -> Option<usize>) -> Result<usize> {
        match self {
            Ref::Number(n) => Ok(*n),
            Ref::Name(name) => {
                named(name).ok_or_else(|| Error::new(format!("no {what} is named {name:?}")))
            }
        }
    }
}

/// `value` with each text in it the number `named` gives for it.
fn resolved(value: Value, named: &dyn Fn(&str) -> Result<usize>) -> Result<Value> {
    Ok(match value {
        Value::String(name) => named(&name)?.into(),
        Value::Array(items) => {
            let items = items.into_iter().map(|v| resolved(v, named));
            Value::Array(items.collect::<Result<_>>()?)
        }
        Value::Object(map) => {
            let entries = map.into_iter().map(|(k, v)| Ok((k, resolved(v, named)?)));
            Value::Object(entries.collect::<Result<_>>()?)
        }
        other => other,
    })
}

/// Numbers that stand for entity ids while a constraint is written out:
/// above any id there is, below what JSON holds to the last digit.
const STANDING: u64 = 1 << 50;

/// The number that stands for entity `id`.
fn standing(id: usize) -> usize {
    STANDING as usize + id
}

/// `value` with each number in it that stands for an entity
/// ([`standing`]) as `call` calls that entity.
fn unstanding(value: Value, call: &dyn Fn(usize) -> Value) -> Value {
    match value {
        Value::Number(n) if n.as_u64().is_some_and(|n| n >= STANDING) => {
            call((n.as_u64().unwrap() - STANDING) as usize)
        }
        Value::Array(items) => items.into_iter().map(|v| unstanding(v, call)).collect(),
        Value::Object(map) => Value::Object(
            map.into_iter()
                .map(|(k, v)| (k, unstanding(v, call)))
                .collect(),
        ),
        other => other,
    }
}

/// How an answer calls what a model has, by its number in the model's
/// reports (its diagnosis, status, conflicts, freedoms): by its name, if it
/// has one.
trait Calls {
    /// What an entity is called in an answer: `"entity"`, or `"body"`.
    const ENTITY: &'static str = "entity";

    /// What entities are called in an answer: `"entities"`, or `"bodies"`.
    const ENTITIES: &'static str = "entities";

    /// Entity `index`.
    fn entity_ref(&self, index: usize) -> Value;

    /// Constraint `index`.
    fn constraint_ref(&self, index: usize) -> Value;

    /// Whether constraint `index` has been removed (and is left out).
    fn is_constraint_removed(&self, index: usize) -> bool;

    fn constraint_refs(&self, indices: &[usize]) -> Value {
        indices.iter().map(|&c| self.constraint_ref(c)).collect()
    }
}

/// A diagnosis, by name.
fn diagnosis(d: &gcs::Diagnosis, calls: &impl Calls) -> Value {
    json!({
        "dof": d.dof,
        "rank": d.rank,
        "redundant": calls.constraint_refs(&d.redundant),
        "conflicting": calls.constraint_refs(&d.conflicting),
        "partially_redundant": calls.constraint_refs(&d.partially_redundant),
        "dependency_groups": d.dependency_groups.iter()
            .map(|g| calls.constraint_refs(g)).collect::<Vec<_>>(),
    })
}

/// How each entity and constraint stands, by name.
fn status<C: Calls>(s: &gcs::Status, calls: &C) -> Value {
    let entities = (s.entities.iter().enumerate()).filter_map(|(id, e)| {
        let mut one = json!({ "status": (*e)? });
        one[C::ENTITY] = calls.entity_ref(id);
        Some(one)
    });
    let constraints = (s.constraints.iter().enumerate())
        .filter(|&(c, _)| !calls.is_constraint_removed(c))
        .map(|(c, status)| json!({ "constraint": calls.constraint_ref(c), "status": status }));
    json!({
        "dof": s.dof,
        "entities": entities.collect::<Vec<_>>(),
        "constraints": constraints.collect::<Vec<_>>(),
        "dependency_groups": s.dependency_groups.iter()
            .map(|g| calls.constraint_refs(g)).collect::<Vec<_>>(),
    })
}

/// The sets of constraints that conflict, each with the one to take out, by
/// name.
fn conflicts(conflicts: &[gcs::Conflict], calls: &impl Calls) -> Value {
    let each = conflicts.iter().map(|c| {
        json!({
            "constraints": calls.constraint_refs(&c.constraints),
            "suggested": calls.constraint_ref(c.suggested()),
        })
    });
    Value::Array(each.collect())
}

/// How each entity that can still move can, by name.
fn freedoms<C: Calls, M: serde::Serialize>(
    freedoms: Vec<Option<gcs::EntityFreedom<M>>>,
    calls: &C,
) -> Value {
    let free = (freedoms.into_iter().enumerate()).filter_map(|(id, f)| {
        let f = f?;
        (!f.motions.is_empty() || !f.own.is_empty()).then(|| {
            let mut one = json!({ "motions": f.motions, "own": f.own });
            one[C::ENTITY] = calls.entity_ref(id);
            one
        })
    });
    Value::Array(free.collect())
}

/// Advice, by name: each problem with its cause and its fixes, each fix an
/// edit as an `edit` request of the family takes it. `groups` are the
/// diagnosis's dependency groups (what a redundant constraint repeats);
/// `edit(c, e)` is the edit `e` made of constraint `c` (`e` with its
/// `"constraint"`, or inside the edit of the sketch `c` is of); `added(k)`
/// is the constraint `k` as `constrain` takes it.
fn advice<C, A: Calls>(
    advice: &[gcs::Advice<C>],
    groups: &[Vec<usize>],
    calls: &A,
    edit: &dyn Fn(usize, Value) -> Value,
    added: &dyn Fn(&C) -> Value,
) -> Value {
    let fix = |f: &gcs::Fix<C>| match f {
        gcs::Fix::SetValue {
            constraint, value, ..
        } => edit(*constraint, json!({ "edit": "set_value", "value": value })),
        gcs::Fix::Remove { constraint } => {
            edit(*constraint, json!({ "edit": "remove_constraint" }))
        }
        gcs::Fix::Add { constraint } => {
            json!({ "edit": "constrain", "constraint": added(constraint) })
        }
    };
    let each = advice.iter().map(|a| {
        let fixes: Vec<Value> = a.fixes.iter().map(fix).collect();
        match &a.problem {
            gcs::Problem::Conflict { constraints } => {
                let cause = a.fixes.iter().filter_map(|f| match f {
                    gcs::Fix::SetValue {
                        constraint,
                        value,
                        now,
                    } => Some(json!({
                        "constraint": calls.constraint_ref(*constraint),
                        "asks": now,
                        "the_rest_make_it": value,
                    })),
                    _ => None,
                });
                json!({
                    "problem": { "conflict": calls.constraint_refs(constraints) },
                    "cause": cause.collect::<Vec<_>>(),
                    "fixes": fixes,
                })
            }
            gcs::Problem::Redundant { constraint } => {
                let with = groups.iter().find(|g| g.contains(constraint));
                let others: Vec<usize> = (with.into_iter().flatten())
                    .copied()
                    .filter(|c| c != constraint)
                    .collect();
                json!({
                    "problem": { "redundant": calls.constraint_ref(*constraint) },
                    "cause": { "repeats": calls.constraint_refs(&others) },
                    "fixes": fixes,
                })
            }
            gcs::Problem::UnderDefined { dof, entities } => {
                let free: Vec<Value> = entities.iter().map(|&e| calls.entity_ref(e)).collect();
                let mut under = json!({ "dof": dof });
                under[A::ENTITIES] = free.into();
                json!({ "problem": { "under_defined": under }, "fixes": fixes })
            }
        }
    });
    Value::Array(each.collect())
}

/// Edit `e` of constraint `c`, called as `calls` calls it.
fn of_constraint(calls: &impl Calls, c: usize, mut e: Value) -> Value {
    e["constraint"] = calls.constraint_ref(c);
    e
}

/// The derivative `d` of one parameter, by name: none where it is not
/// determined, else how far it moves per unit change of each dimension it
/// depends on.
fn rates(d: &Option<Vec<(usize, f64)>>, calls: &impl Calls) -> Value {
    match d {
        None => Value::Null,
        Some(by) => (by.iter())
            .map(|&(c, slope)| json!({ "constraint": calls.constraint_ref(c), "slope": slope }))
            .collect(),
    }
}

/// The alternatives asked for: `count` (8 if none) of those found from
/// `tries` starts (32 if none, at most a thousand).
fn asked_alternatives(count: Option<usize>, tries: Option<usize>) -> Result<(usize, usize)> {
    let tries = tries.unwrap_or(32);
    if tries > 1000 {
        return Err(Error::new(format!("{tries} tries: at most 1000")));
    }
    Ok((count.unwrap_or(8), tries))
}

/// `tolerances` (the defaults if none): finite, not below 0.
fn tolerances(tolerances: Option<gcs::Tolerances>) -> Result<gcs::Tolerances> {
    let t = tolerances.unwrap_or_default();
    let screen = t.screen.unwrap_or(0.0);
    crate::finite("tolerances", &[t.angle_rad, t.length, screen])?;
    if t.angle_rad < 0.0 || t.length < 0.0 || screen < 0.0 {
        return Err(Error::new("tolerances are not negative"));
    }
    Ok(t)
}

/// A stop after `seconds`, if given: a number, not below 0.
fn stop_after(seconds: Option<f64>) -> Result<Option<gcs::Stop>> {
    let Some(seconds) = seconds else {
        return Ok(None);
    };
    if !(seconds.is_finite() && seconds >= 0.0) {
        let said = format!("{seconds} seconds: a time is a number, not below 0");
        return Err(Error::new(said));
    }
    Ok(Some(gcs::Stop::after(std::time::Duration::from_secs_f64(
        seconds,
    ))))
}
