//! Systems in files: a versioned JSON document, and a log of a solve to replay.
//!
//! A **document** holds one system of one of the three families ([`Model`]): a
//! 2D sketch, a 3D sketch (its workplanes with it), or an assembly with the poses
//! of its bodies. It is written as
//!
//! ```json
//! { "format": "gcs", "version": 1, "model": { "family": "sketch", "sketch": { … } } }
//! ```
//!
//! A **solve log** ([`SolveLog`]) is what it takes to make a solve again: the
//! system as it was before, the call that was made ([`Call`]: which solve, with
//! which options), and what came of it ([`Outcome`]). A host makes one where it
//! would make the call — [`SolveLog::sketch`], [`SolveLog::space`] and
//! [`SolveLog::assembly`] make the call and log it — and writes it out when the
//! solve did something it should not have. [`SolveLog::replay`] makes the same
//! call on a copy of the system logged, and [`Outcome::same`] says whether it
//! came out the same, to the last bit; the `gcs-replay` tool does both for a file.
//!
//! ```
//! use gcs::constraint::Constraint;
//! use gcs::interchange::{Call, SolveLog};
//! use gcs::{Sketch, SolveOptions};
//!
//! let mut sk = Sketch::new();
//! let line = sk.add_line(0.0, 0.0, 3.0, 1.0);
//! sk.add_constraint(Constraint::Horizontal(line));
//! let (result, log) = SolveLog::sketch(&mut sk, Call::solve(SolveOptions::default()));
//! assert!(result.converged);
//!
//! let text = log.to_json().unwrap();
//! let read = SolveLog::from_json(&text).unwrap();
//! let (again, _) = read.replay().unwrap();
//! assert!(again.same(&log.outcome));
//! ```
//!
//! What is stored is everything a solve starts from: the parameters, the
//! constraints and their states, priorities, limits and expressions, and a jump
//! of a dimension that is still to be walked. A drag in progress is not: the
//! calls logged are solves. Numbers are written to the last bit and read back so.
//! JSON has no way to write a number that is not finite (NaN, an infinity), so a
//! system with one cannot be written: [`Error::NotFinite`].
//!
//! Reading checks the format and the version: a file of another version of the
//! format is an error ([`Error::Version`]); older ones are not read. And it
//! checks the model ([`Model::check`]): a file is not made by the methods that
//! keep a system whole, and one with an entity's parameters past the end of
//! the list, a constraint on what is not there or of the wrong kind, or an
//! assembly without a pose for each body would panic or read the wrong numbers
//! when solved. Such a file is an error ([`Error::Invalid`]), and so is a
//! request with such a model.
//!
//! [`request`] answers requests in the same JSON, for hosts that are not written
//! in Rust (the C and WebAssembly bindings in `bindings/` are this one function):
//!
//! ```json
//! { "format": "gcs", "version": 1, "request": "solve", "model": { … }, "call": { "call": "solve", "options": { … } } }
//! → { "format": "gcs", "version": 1, "answer": "solved", "outcome": { … }, "model": { … } }
//!
//! { "format": "gcs", "version": 1, "request": "diagnose", "model": { … } }
//! → { "format": "gcs", "version": 1, "answer": "diagnosed", "diagnosis": { … }, "status": { … } }
//! ```
//!
//! What cannot be answered is `{ "format": "gcs", "version": 1, "answer":
//! "error", "message": "…" }`.
//!
//! With the `schema` feature, `schema` is the JSON Schema of each of these files
//! (a document, a log, a request, an answer); the repository has them in
//! `schema/`.

use crate::portable::Portable;
use glam::{DQuat, DVec3};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};

use crate::numerics::{SolveOptions, SolveResult, SolveStatus};
use crate::rigid3d::{ConstraintSolver, ConstraintSystem, PoseSolveOptions, PoseSolveResult};
use crate::space3d::SpaceSketch;
use crate::Sketch;

/// What the `format` of a file says.
pub const FORMAT: &str = "gcs";

/// The version of the format this writes and reads.
pub const VERSION: u32 = 1;

/// One system of one family (see the [module docs](self)).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "family", rename_all = "snake_case")]
pub enum Model {
    /// A 2D sketch.
    Sketch {
        /// The sketch.
        sketch: Box<Sketch>,
    },
    /// A 3D sketch, with its workplanes.
    Space {
        /// The sketch.
        sketch: Box<SpaceSketch>,
    },
    /// An assembly and the poses of its bodies, by component id.
    Assembly {
        /// Its bodies and constraints.
        system: Box<ConstraintSystem>,
        /// Where each body is.
        #[cfg_attr(feature = "schema", schemars(with = "Vec<[f64; 3]>"))]
        positions: Vec<DVec3>,
        /// How each body is turned.
        #[cfg_attr(feature = "schema", schemars(with = "Vec<[f64; 4]>"))]
        rotations: Vec<DQuat>,
    },
}

/// A solve that was made (see the [module docs](self)).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "call", rename_all = "snake_case")]
pub enum Call {
    /// `solve_with(options)` of a sketch, 2D or 3D.
    Solve {
        /// The options of the solve.
        options: SolveOptions,
    },
    /// `solve_selected_with(only, options)` of a sketch, 2D or 3D.
    SolveSelected {
        /// The constraints whose components are solved; all, if none.
        only: Option<Vec<usize>>,
        /// The options of the solve.
        options: SolveOptions,
    },
    /// `solve_incremental_with(changed, options)` of a 3D sketch.
    SolveIncremental {
        /// The entities that changed.
        changed: Vec<usize>,
        /// The options of the solve.
        options: SolveOptions,
    },
    /// Of an assembly: [`ConstraintSolver::solve_components_from`] with
    /// `options`, the poses logged and [`ConstraintSolver::components`],
    /// `only` those (all, if none). [`ConstraintSolver::solve_from`] is this
    /// with `only` none.
    SolvePoses {
        /// The clusters solved, by their place in the list of them; all, if
        /// none.
        only: Option<Vec<usize>>,
        /// The options of the solve.
        options: PoseSolveOptions,
    },
}

impl Call {
    /// [`Call::Solve`].
    pub fn solve(options: SolveOptions) -> Self {
        Call::Solve { options }
    }

    /// [`Call::SolvePoses`] of every cluster.
    pub fn solve_poses(options: PoseSolveOptions) -> Self {
        Call::SolvePoses {
            only: None,
            options,
        }
    }

    /// What it is called.
    pub fn name(&self) -> &'static str {
        match self {
            Call::Solve { .. } => "solve",
            Call::SolveSelected { .. } => "solve_selected",
            Call::SolveIncremental { .. } => "solve_incremental",
            Call::SolvePoses { .. } => "solve_poses",
        }
    }
}

/// What came of a solve.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Outcome {
    /// `converged` of a sketch or of an assembly.
    pub converged: bool,
    /// How it ended.
    pub status: SolveStatus,
    /// The Newton iterations it took.
    pub iterations: usize,
    /// The RMS residual at the end.
    pub residual: f64,
    /// The highest priority level met (a 2D sketch's; zero elsewhere).
    pub satisfied_level: u16,
    /// Where the system is at the end ([`Model::numbers`]).
    pub numbers: Vec<f64>,
}

impl Outcome {
    /// Whether `other` is this, to the last bit of every number.
    pub fn same(&self, other: &Outcome) -> bool {
        self.differences(other).is_empty()
    }

    /// What of `other` is not this, in words; empty when it is the same.
    pub fn differences(&self, other: &Outcome) -> Vec<String> {
        let mut out = Vec::new();
        if self.converged != other.converged {
            out.push(format!(
                "converged {} → {}",
                self.converged, other.converged
            ));
        }
        if self.status != other.status {
            out.push(format!("status {:?} → {:?}", self.status, other.status));
        }
        if self.iterations != other.iterations {
            out.push(format!(
                "iterations {} → {}",
                self.iterations, other.iterations
            ));
        }
        if self.residual.to_bits() != other.residual.to_bits() {
            out.push(format!(
                "residual {:e} → {:e}",
                self.residual, other.residual
            ));
        }
        if self.satisfied_level != other.satisfied_level {
            let (a, b) = (self.satisfied_level, other.satisfied_level);
            out.push(format!("satisfied level {a} → {b}"));
        }
        if self.numbers.len() != other.numbers.len() {
            let (a, b) = (self.numbers.len(), other.numbers.len());
            out.push(format!("{a} numbers → {b}"));
        } else {
            let pairs = self.numbers.iter().zip(&other.numbers);
            let apart: Vec<f64> = (pairs.filter(|(a, b)| a.to_bits() != b.to_bits()))
                .map(|(a, b)| (a - b).abs())
                .collect();
            if let Some(most) = apart.iter().copied().reduce(f64::max) {
                let n = apart.len();
                out.push(format!("{n} numbers other, by up to {most:e}"));
            }
        }
        out
    }

    fn of_sketch(result: &SolveResult, numbers: Vec<f64>) -> Self {
        Outcome {
            converged: result.converged,
            status: result.status,
            iterations: result.iterations,
            residual: result.residual,
            satisfied_level: result.satisfied_level,
            numbers,
        }
    }

    fn of_poses(result: &PoseSolveResult) -> Self {
        Outcome {
            converged: result.converged,
            status: result.status,
            iterations: result.iterations,
            residual: result.residual,
            satisfied_level: 0,
            numbers: pose_numbers(&result.positions, &result.rotations),
        }
    }
}

/// What reading or writing a file can come to.
#[derive(Debug)]
pub enum Error {
    /// Not JSON, or not of the shape of what was read.
    Json(serde_json::Error),
    /// Its `format` is not [`FORMAT`].
    Format(String),
    /// Its version of the format is not [`VERSION`].
    Version(u32),
    /// What was to be written would not read back as itself: it has a number
    /// that is not finite, which JSON has no way to write.
    NotFinite,
    /// A model that is not one to solve ([`Model::check`]): what is wrong
    /// with it, in words.
    Invalid(Vec<String>),
    /// A call that the family of the model has not (an assembly's on a sketch,
    /// a sketch's on an assembly).
    Call {
        /// The family of the model ([`Model::family`]).
        family: &'static str,
        /// The call ([`Call::name`]).
        call: &'static str,
    },
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Json(e) => write!(f, "{e}"),
            Error::Format(found) => write!(f, "a file of format {found:?}, not {FORMAT:?}"),
            Error::Version(found) => {
                write!(
                    f,
                    "version {found} of the format; this reads version {VERSION}"
                )
            }
            Error::NotFinite => f.write_str("a number that is not finite, which JSON cannot hold"),
            Error::Invalid(what) => write!(f, "a model not to solve: {}", what.join("; ")),
            Error::Call { family, call } => write!(f, "a {call} call on a model of a {family}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::Json(e) => Some(e),
            _ => None,
        }
    }
}

impl From<serde_json::Error> for Error {
    fn from(e: serde_json::Error) -> Self {
        Error::Json(e)
    }
}

/// Per body `x y z` of its position, then `x y z w` of its rotation.
fn pose_numbers(positions: &[DVec3], rotations: &[DQuat]) -> Vec<f64> {
    let each = positions.iter().zip(rotations);
    let flat = each.flat_map(|(p, q)| p.to_array().into_iter().chain(q.to_array()));
    flat.collect()
}

impl Model {
    /// Which family it is of.
    pub fn family(&self) -> &'static str {
        match self {
            Model::Sketch { .. } => "sketch",
            Model::Space { .. } => "space",
            Model::Assembly { .. } => "assembly",
        }
    }

    /// Where it is: the parameters of a 2D sketch; those of a 3D sketch and of
    /// each of its workplanes in turn; of an assembly, per body `x y z` of its
    /// position and then `x y z w` of its rotation.
    pub fn numbers(&self) -> Vec<f64> {
        match self {
            Model::Sketch { sketch } => sketch.params_snapshot(),
            Model::Space { sketch } => sketch.plain_params(),
            Model::Assembly {
                positions,
                rotations,
                ..
            } => pose_numbers(positions, rotations),
        }
    }

    /// It as a document (see the [module docs](self)).
    pub fn to_json(&self) -> Result<String, Error> {
        write(&File {
            format: FORMAT.into(),
            version: VERSION,
            body: Document {
                model: self.clone(),
            },
        })
    }

    /// The model of a document, checked ([`Model::check`]).
    pub fn from_json(text: &str) -> Result<Self, Error> {
        let model = read::<Document>(text)?.model;
        model.check()?;
        Ok(model)
    }

    /// That it is a model to solve: how it is stored fits together as the
    /// methods that build one keep it (no parameters of an entity past the
    /// end of the list, no flag or setting for what is not there, a pose for
    /// each body of an assembly), and it passes the model check of its family
    /// ([`Sketch::validate`], [`SpaceSketch::validate`] and that of the sketch
    /// on each workplane, [`ConstraintSystem::validate`]). Else
    /// [`Error::Invalid`], with what is wrong.
    pub fn check(&self) -> Result<(), Error> {
        let what: Vec<String> = match self {
            Model::Sketch { sketch } => {
                let mut what = sketch.malformed();
                if what.is_empty() {
                    if let Err(errors) = sketch.validate() {
                        what.extend(errors.iter().map(|e| e.to_string()));
                    }
                }
                what
            }
            Model::Space { sketch } => {
                let mut what = sketch.malformed();
                if what.is_empty() {
                    if let Err(errors) = sketch.validate() {
                        what.extend(errors.iter().map(|e| e.to_string()));
                    }
                    for (k, plane) in sketch.workplanes.iter().enumerate() {
                        if let Err(errors) = plane.sketch.validate() {
                            what.extend(errors.iter().map(|e| format!("workplane {k}: {e}")));
                        }
                    }
                }
                what
            }
            Model::Assembly {
                system,
                positions,
                rotations,
            } => {
                let mut what = system.malformed();
                let bodies = system.num_components;
                if positions.len() != bodies || rotations.len() != bodies {
                    let (p, r) = (positions.len(), rotations.len());
                    what.push(format!(
                        "{p} positions and {r} rotations for {bodies} bodies"
                    ));
                }
                for (body, rotation) in rotations.iter().enumerate() {
                    if rotation.length() <= 1.0e-12 {
                        what.push(format!("body {body} has a rotation of no length"));
                    }
                }
                if what.is_empty() {
                    if let Err(errors) = system.validate() {
                        what.extend(errors.iter().map(|e| e.to_string()));
                    }
                }
                what
            }
        };
        if what.is_empty() {
            Ok(())
        } else {
            Err(Error::Invalid(what))
        }
    }

    /// Make `call` on it; what came of it.
    fn apply(&mut self, call: &Call) -> Result<Outcome, Error> {
        let family = self.family();
        let wrong = || Error::Call {
            family,
            call: call.name(),
        };
        Ok(match self {
            Model::Sketch { sketch } => {
                let result = solve_sketch(sketch, call).ok_or_else(wrong)?;
                Outcome::of_sketch(&result, sketch.params_snapshot())
            }
            Model::Space { sketch } => {
                let result = solve_space(sketch, call).ok_or_else(wrong)?;
                Outcome::of_sketch(&result, sketch.plain_params())
            }
            Model::Assembly {
                system,
                positions,
                rotations,
            } => {
                let result = solve_poses(system, positions, rotations, call).ok_or_else(wrong)?;
                (*positions, *rotations) = (result.positions.clone(), result.rotations.clone());
                Outcome::of_poses(&result)
            }
        })
    }
}

fn solve_sketch(sketch: &mut Sketch, call: &Call) -> Option<SolveResult> {
    Some(match call {
        Call::Solve { options } => sketch.solve_with(options),
        Call::SolveSelected { only, options } => {
            sketch.solve_selected_with(only.as_deref(), options)
        }
        Call::SolveIncremental { .. } | Call::SolvePoses { .. } => return None,
    })
}

fn solve_space(sketch: &mut SpaceSketch, call: &Call) -> Option<SolveResult> {
    Some(match call {
        Call::Solve { options } => sketch.solve_with(options),
        Call::SolveSelected { only, options } => {
            sketch.solve_selected_with(only.as_deref(), options)
        }
        Call::SolveIncremental { changed, options } => {
            sketch.solve_incremental_with(changed, options)
        }
        Call::SolvePoses { .. } => return None,
    })
}

fn solve_poses(
    system: &ConstraintSystem,
    positions: &[DVec3],
    rotations: &[DQuat],
    call: &Call,
) -> Option<PoseSolveResult> {
    let Call::SolvePoses { only, options } = call else {
        return None;
    };
    let solver = ConstraintSolver::with_options(options.clone());
    let components = ConstraintSolver::components(system);
    let (positions, rotations) = (positions.to_vec(), rotations.to_vec());
    let only = only.as_deref();
    Some(solver.solve_components_from(system, &components, only, positions, rotations))
}

/// A solve as it was made (see the [module docs](self)).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SolveLog {
    /// The system as it was before the solve.
    pub model: Model,
    /// The solve that was made.
    pub call: Call,
    /// What came of it.
    pub outcome: Outcome,
}

impl SolveLog {
    /// Make `call` on `sketch`, as `sketch.solve_with(…)` and the others would,
    /// and log it.
    ///
    /// Panics on [`Call::SolveIncremental`] and [`Call::SolvePoses`], which a 2D
    /// sketch has not.
    pub fn sketch(sketch: &mut Sketch, call: Call) -> (SolveResult, SolveLog) {
        let model = Model::Sketch {
            sketch: Box::new(sketch.clone()),
        };
        let result = solve_sketch(sketch, &call).expect("a call that a 2D sketch has");
        let outcome = Outcome::of_sketch(&result, sketch.params_snapshot());
        let log = SolveLog {
            model,
            call,
            outcome,
        };
        (result, log)
    }

    /// [`SolveLog::sketch`] of a 3D sketch. Panics on [`Call::SolvePoses`].
    pub fn space(sketch: &mut SpaceSketch, call: Call) -> (SolveResult, SolveLog) {
        let model = Model::Space {
            sketch: Box::new(sketch.clone()),
        };
        let result = solve_space(sketch, &call).expect("a call that a 3D sketch has");
        let outcome = Outcome::of_sketch(&result, sketch.plain_params());
        let log = SolveLog {
            model,
            call,
            outcome,
        };
        (result, log)
    }

    /// Make `call` (a [`Call::SolvePoses`]) on `system` from the poses
    /// `positions` and `rotations`, and log it.
    ///
    /// Panics on another call, which an assembly has not.
    pub fn assembly(
        system: &ConstraintSystem,
        positions: Vec<DVec3>,
        rotations: Vec<DQuat>,
        call: Call,
    ) -> (PoseSolveResult, SolveLog) {
        let result = solve_poses(system, &positions, &rotations, &call)
            .expect("a call that an assembly has");
        let log = SolveLog {
            model: Model::Assembly {
                system: Box::new(system.clone()),
                positions,
                rotations,
            },
            call,
            outcome: Outcome::of_poses(&result),
        };
        (result, log)
    }

    /// Make the call again on a copy of the system logged: what comes of it,
    /// and the system after.
    pub fn replay(&self) -> Result<(Outcome, Model), Error> {
        let mut model = self.model.clone();
        let outcome = model.apply(&self.call)?;
        Ok((outcome, model))
    }

    /// It as a file (see the [module docs](self)).
    pub fn to_json(&self) -> Result<String, Error> {
        write(&File {
            format: FORMAT.into(),
            version: VERSION,
            body: self.clone(),
        })
    }

    /// The log of a file, its model checked ([`Model::check`]).
    pub fn from_json(text: &str) -> Result<Self, Error> {
        let log = read::<SolveLog>(text)?;
        log.model.check()?;
        Ok(log)
    }
}

/// A file: what it is, and what it holds.
#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
struct File<T> {
    format: String,
    version: u32,
    #[serde(flatten)]
    body: T,
}

/// What a document holds.
#[derive(Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
struct Document {
    model: Model,
}

/// What a file says it is.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
struct Header {
    format: String,
    version: u32,
}

fn write<T: Serialize + DeserializeOwned>(file: &File<T>) -> Result<String, Error> {
    let text = serde_json::to_string_pretty(file)?;
    // A number JSON cannot hold is written as `null`, which does not read back
    // as a number.
    let back: File<T> = serde_json::from_str(&text).map_err(|_| Error::NotFinite)?;
    if serde_json::to_string_pretty(&back)? != text {
        return Err(Error::NotFinite);
    }
    Ok(text)
}

fn read<T: DeserializeOwned>(text: &str) -> Result<T, Error> {
    let header: Header = serde_json::from_str(text)?;
    if header.format != FORMAT {
        return Err(Error::Format(header.format));
    }
    if header.version != VERSION {
        return Err(Error::Version(header.version));
    }
    Ok(serde_json::from_str::<File<T>>(text)?.body)
}

/// What [`request`] is asked.
#[derive(Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "request", rename_all = "snake_case")]
enum Request {
    Solve { model: Model, call: Call },
    Diagnose { model: Model },
}

/// What [`request`] answers.
#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "answer", rename_all = "snake_case")]
enum Answer {
    Solved {
        outcome: Outcome,
        model: Model,
    },
    Diagnosed {
        diagnosis: crate::Diagnosis,
        status: crate::status::Status,
    },
    Error {
        message: String,
    },
}

/// Answers the request `text`, JSON in and out (see the [module docs](self)):
/// a solve, with the system as it is after it and what came of it, or a
/// diagnosis and the status of the system. What cannot be answered (not JSON, of
/// another format or version, a model that is not one to solve, a call the
/// family has not, a number JSON cannot hold) is answered as an error with a
/// message.
pub fn request(text: &str) -> String {
    let asked = read::<Request>(text).and_then(|asked| {
        let (Request::Solve { model, .. } | Request::Diagnose { model }) = &asked;
        model.check().map(|()| asked)
    });
    let answer = match asked {
        Err(e) => Answer::Error {
            message: e.to_string(),
        },
        Ok(Request::Solve { mut model, call }) => match model.apply(&call) {
            Ok(outcome) => Answer::Solved { outcome, model },
            Err(e) => Answer::Error {
                message: e.to_string(),
            },
        },
        Ok(Request::Diagnose { model }) => {
            let (diagnosis, status) = model.diagnose();
            Answer::Diagnosed { diagnosis, status }
        }
    };
    let file = |body| File {
        format: FORMAT.into(),
        version: VERSION,
        body,
    };
    write(&file(answer)).unwrap_or_else(|e| {
        let message = format!("the answer cannot be written: {e}");
        serde_json::to_string_pretty(&file(Answer::Error { message })).expect("plain text")
    })
}

/// What a model comes to, solved where it stands: for a benchmark of what is
/// written by something else (a model writing sketches), against a reference
/// if there is one ([`evaluate`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Evaluation {
    /// Its family: `sketch`, `space` or `assembly`.
    pub family: String,
    /// Whether it solves from where it stands.
    pub converged: bool,
    /// How the solve ended.
    pub status: SolveStatus,
    /// The freedoms left, solved.
    pub dof: i64,
    /// How many constraints are redundant, solved.
    pub redundant: usize,
    /// How many conflict, solved.
    pub conflicting: usize,
    /// Solved, with no freedom left, nothing redundant and nothing
    /// conflicting: what a drawing that says what it means is.
    pub fully_defined: bool,
    /// Against the reference, of a 2D sketch: what its named entities come to.
    pub reference: Option<Likeness>,
}

/// How like a reference a 2D sketch is, by the names they share: their
/// entities matched by name, each of the same kind, their points laid on the
/// reference's by the rigid motion that fits them best (without changing
/// their size), and how far apart they are then, with how far apart their
/// radii are.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Likeness {
    /// The reference's named entities that the sketch has, of the same kind.
    pub matched: usize,
    /// The reference's named entities it has not, or not of that kind.
    pub missing: Vec<String>,
    /// The largest distance between matched points (and radii), fitted.
    pub worst: f64,
    /// The mean of them.
    pub mean: f64,
}

/// What `model` comes to, solved on a copy from where it stands (with
/// `options`) and diagnosed there; and, for a 2D sketch and a 2D `reference`
/// (solved the same way), how like it it is by the names they share (see
/// [`Likeness`]).
pub fn evaluate(model: &Model, reference: Option<&Model>, options: &SolveOptions) -> Evaluation {
    let solved = solved(model, options);
    let (converged, status) = solved.1;
    let (d, _) = solved.0.diagnose();
    let likeness = match (&solved.0, reference) {
        (Model::Sketch { sketch }, Some(reference)) => match solved_model(reference, options) {
            Model::Sketch { sketch: reference } => Some(likeness(sketch, &reference)),
            _ => None,
        },
        _ => None,
    };
    Evaluation {
        family: model.family().into(),
        converged,
        status,
        dof: d.dof,
        redundant: d.redundant.len(),
        conflicting: d.conflicting.len(),
        fully_defined: converged
            && d.dof == 0
            && d.redundant.is_empty()
            && d.conflicting.is_empty(),
        reference: likeness,
    }
}

fn solved_model(model: &Model, options: &SolveOptions) -> Model {
    solved(model, options).0
}

/// `model` solved on a copy: the copy, whether it converged, and how it ended.
fn solved(model: &Model, options: &SolveOptions) -> (Model, (bool, SolveStatus)) {
    let mut copy = model.clone();
    let ended = match &mut copy {
        Model::Sketch { sketch } => {
            let r = sketch.solve_with(options);
            (r.converged, r.status)
        }
        Model::Space { sketch } => {
            let r = sketch.solve_with(options);
            (r.converged, r.status)
        }
        Model::Assembly {
            system,
            positions,
            rotations,
        } => {
            let solver = ConstraintSolver::with_options(PoseSolveOptions::from(options));
            let r = solver.solve_from(system, positions.clone(), rotations.clone());
            *positions = r.positions.clone();
            *rotations = r.rotations.clone();
            (r.converged, r.status)
        }
    };
    (copy, ended)
}

/// How like `reference` `sketch` is (see [`Likeness`]).
fn likeness(sketch: &Sketch, reference: &Sketch) -> Likeness {
    use crate::entity::{EntityKind, PointRef};
    let points = |kind: EntityKind, id: usize| -> Vec<PointRef> {
        match kind {
            EntityKind::Point => vec![PointRef::Point(id)],
            EntityKind::Line => vec![PointRef::LineStart(id), PointRef::LineEnd(id)],
            EntityKind::Circle => vec![PointRef::Center(id)],
            EntityKind::Arc => vec![
                PointRef::Center(id),
                PointRef::ArcStart(id),
                PointRef::ArcEnd(id),
            ],
            EntityKind::Ellipse | EntityKind::EllipseArc | EntityKind::HyperbolaArc => {
                vec![PointRef::Center(id), PointRef::MajorEnd(id)]
            }
            EntityKind::ParabolaArc => vec![PointRef::Vertex(id), PointRef::Focus(id)],
            _ => Vec::new(),
        }
    };
    let radius = |sk: &Sketch, kind: EntityKind, id: usize| {
        matches!(kind, EntityKind::Circle | EntityKind::Arc).then(|| sk.entity_params(id)[2].abs())
    };
    let (mut ours, mut theirs, mut radii) = (Vec::new(), Vec::new(), Vec::new());
    let mut missing = Vec::new();
    let mut matched = 0;
    for (id, name) in reference.names().entities() {
        if reference.is_entity_removed(id) {
            continue;
        }
        let kind = reference.entities[id].kind;
        let mine = sketch.names().entity_named(name);
        let Some(mine) =
            mine.filter(|&m| !sketch.is_entity_removed(m) && sketch.entities[m].kind == kind)
        else {
            missing.push(name.to_owned());
            continue;
        };
        matched += 1;
        for (p, q) in points(kind, mine).into_iter().zip(points(kind, id)) {
            ours.push(sketch.point_coords(p));
            theirs.push(reference.point_coords(q));
        }
        if let (Some(a), Some(b)) = (radius(sketch, kind, mine), radius(reference, kind, id)) {
            radii.push((a - b).abs());
        }
    }
    // The rigid motion that lays ours on theirs best (Kabsch, in the plane).
    let centre = |ps: &[glam::DVec2]| {
        ps.iter().fold(glam::DVec2::ZERO, |s, p| s + *p) / (ps.len().max(1) as f64)
    };
    let (co, ct) = (centre(&ours), centre(&theirs));
    let (mut cos, mut sin) = (0.0, 0.0);
    for (a, b) in ours.iter().zip(&theirs) {
        let (a, b) = (*a - co, *b - ct);
        cos += a.dot(b);
        sin += a.perp_dot(b);
    }
    let turn = glam::DVec2::from_angle(sin.arc_tangent2(cos));
    let apart: Vec<f64> = (ours.iter().zip(&theirs))
        .map(|(a, b)| (turn.rotate(*a - co) + ct).distance(*b))
        .chain(radii)
        .collect();
    let worst = apart.iter().fold(0.0_f64, |m, d| m.max(*d));
    let mean = if apart.is_empty() {
        0.0
    } else {
        apart.iter().sum::<f64>() / apart.len() as f64
    };
    Likeness {
        matched,
        missing,
        worst,
        mean,
    }
}

/// Which of the files of this format [`schema`] describes.
#[cfg(feature = "schema")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Schema {
    /// A document: one system ([`Model::to_json`]).
    Document,
    /// A solve log ([`SolveLog::to_json`]).
    Log,
    /// What [`request`] is asked.
    Request,
    /// What [`request`] answers.
    Answer,
}

#[cfg(feature = "schema")]
impl Schema {
    /// Every file there is a schema of.
    pub const ALL: [Schema; 4] = [
        Schema::Document,
        Schema::Log,
        Schema::Request,
        Schema::Answer,
    ];

    /// A short name of it: `document`, `log`, `request` or `answer`.
    pub fn name(self) -> &'static str {
        match self {
            Schema::Document => "document",
            Schema::Log => "log",
            Schema::Request => "request",
            Schema::Answer => "answer",
        }
    }
}

/// The JSON Schema (draft 2020-12) of a file of this format, made from the
/// types that are written: every family, entity and constraint kind is a
/// definition of its own, and `format` and `version` are what this writes
/// and reads. A host in another language, or a model that writes systems,
/// checks what it writes against it; the schemas of this version are also
/// in the repository, under `schema/`.
///
/// What a schema cannot say, [`Model::check`] does: that what a constraint
/// refers to is there and of its kind, that the parameters of an entity are
/// in the list, that a name is of something there.
#[cfg(feature = "schema")]
pub fn schema(of: Schema) -> serde_json::Value {
    let generator = schemars::generate::SchemaSettings::draft2020_12().into_generator();
    let root = match of {
        Schema::Document => generator.into_root_schema_for::<File<Document>>(),
        Schema::Log => generator.into_root_schema_for::<File<SolveLog>>(),
        Schema::Request => generator.into_root_schema_for::<File<Request>>(),
        Schema::Answer => generator.into_root_schema_for::<File<Answer>>(),
    };
    let mut value = root.to_value();
    value["title"] = format!("gcs {} (format version {VERSION})", of.name()).into();
    value["description"] = match of {
        Schema::Document => {
            "One system of one family: a 2D sketch, a 3D sketch with its workplanes, or an \n             assembly with the poses of its bodies."
        }
        Schema::Log => {
            "A solve as it was made: the system before it, the call, and what came of it."
        }
        Schema::Request => {
            "What `request` is asked: a solve of a model with a call, or a diagnosis of a model."
        }
        Schema::Answer => {
            "What `request` answers: the model solved and the outcome, a diagnosis and the \n             status, or an error."
        }
    }
    .into();
    value["properties"]["format"] = serde_json::json!({ "const": FORMAT });
    value["properties"]["version"] = serde_json::json!({ "const": VERSION });
    value
}

impl Model {
    /// Its diagnosis and its status, as the family has them.
    fn diagnose(&self) -> (crate::Diagnosis, crate::status::Status) {
        match self {
            Model::Sketch { sketch } => (sketch.diagnose(), sketch.status()),
            Model::Space { sketch } => (sketch.diagnose(), sketch.status()),
            Model::Assembly {
                system,
                positions,
                rotations,
            } => {
                let diagnosis = crate::rigid3d::diagnose_assembly(system, positions, rotations);
                let status = crate::rigid3d::assembly_status(system, positions, rotations);
                (diagnosis, status)
            }
        }
    }
}
