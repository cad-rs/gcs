//! The edits and the queries of a 2D sketch (`"family": "sketch"`).

use serde::Deserialize;
use serde_json::{json, Value};

use gcs::interchange::Model;
use gcs::{Constraint, ConstraintState, EntityId, PointRef, SolveOptions};

use super::{other_family, read_error, resolved, standing, unstanding, Agent, Calls, Ref};
use crate::{Error, Result, Sketch};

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
    /// Add a point that stays on a curve (a circle, an arc, an ellipse), where
    /// it is nearest to (x, y): its point is `{"OnCurve": <its name>}`, for a
    /// tangency at it or a dimension to it.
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
    /// Add a constraint: `{"Horizontal": "base"}`, `{"Coincident": [{"LineEnd":
    /// "base"}, {"LineStart": "side"}]}`, `{"LineLength": {"line": "base",
    /// "length": 40}}`, `{"Fixed": {"point": {"Point": "p"}, "x": 0, "y": 0}}`,
    /// `{"PointDistance": {"p1": {"Point": "p"}, "p2": {"Point": "q"},
    /// "distance": 5}}`, `{"Tangent": {"circle": "c", "line": "base"}}`; every
    /// kind there is is in the schema of a document.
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
            Edit::SolveNear { point, x, y } => {
                let point = self.point_from(point)?;
                json!({ "outcome": self.solve_near(point, x, y)? })
            }
            Edit::Compact => json!({ "renumbering": self.compact() }),
            Edit::TakeAlternative {
                index,
                count,
                tries,
            } => {
                let found = self.alternatives(count.unwrap_or(8), tries.unwrap_or(32))?;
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
            Query::Describe => self.describe()?,
            Query::Dof => self.dof()?.into(),
            Query::Diagnose => super::diagnosis(&self.diagnose()?, self),
            Query::Status => super::status(&self.status()?, self),
            Query::Conflicts => super::conflicts(&self.conflicts()?, self),
            Query::Freedoms => super::freedoms(self.freedoms()?, self),
            Query::Advise => self.advice()?,
            Query::Alternatives { count, tries } => {
                let found = self.alternatives(count.unwrap_or(8), tries.unwrap_or(32))?;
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
            Query::Derivatives => {
                let all = self.derivatives()?;
                let sk = self.sketch();
                let each = (0..sk.entities.len())
                    .filter(|&id| !sk.is_entity_removed(id))
                    .map(|id| {
                        let e = &sk.entities[id];
                        let params: Vec<Value> = (e.param_start..e.param_start + e.param_count())
                            .map(|p| match &all[p] {
                                None => Value::Null,
                                Some(by) => (by.iter())
                                    .map(|&(c, d)| json!({ "constraint": self.constraint_ref(c), "slope": d }))
                                    .collect(),
                            })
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
    /// What is wrong and what would mend it, by name: each problem with its
    /// cause and its fixes, each fix an edit as an `edit` request takes it.
    fn advice(&self) -> Result<Value> {
        let advice = self.advise()?;
        let groups = self.diagnose()?.dependency_groups;
        let each = advice.iter().map(|a| {
            let fixes: Vec<Value> = a.fixes.iter().map(|f| self.fix(f)).collect();
            match &a.problem {
                gcs::Problem::Conflict { constraints } => {
                    let cause = a.fixes.iter().filter_map(|f| match f {
                        gcs::Fix::SetValue {
                            constraint,
                            value,
                            now,
                        } => Some(json!({
                            "constraint": self.constraint_ref(*constraint),
                            "asks": now,
                            "the_rest_make_it": value,
                        })),
                        _ => None,
                    });
                    json!({
                        "problem": { "conflict": self.constraint_refs(constraints) },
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
                        "problem": { "redundant": self.constraint_ref(*constraint) },
                        "cause": { "repeats": self.constraint_refs(&others) },
                        "fixes": fixes,
                    })
                }
                gcs::Problem::UnderDefined { dof, entities } => {
                    let free: Vec<Value> = entities.iter().map(|&e| self.entity_ref(e)).collect();
                    json!({
                        "problem": { "under_defined": { "dof": dof, "entities": free } },
                        "fixes": fixes,
                    })
                }
            }
        });
        Ok(Value::Array(each.collect()))
    }

    /// Fix `f` as the edit that makes it.
    fn fix(&self, f: &gcs::Fix) -> Value {
        match f {
            gcs::Fix::SetValue {
                constraint, value, ..
            } => json!({
                "edit": "set_value",
                "constraint": self.constraint_ref(*constraint),
                "value": value,
            }),
            gcs::Fix::Remove { constraint } => json!({
                "edit": "remove_constraint",
                "constraint": self.constraint_ref(*constraint),
            }),
            gcs::Fix::Add { constraint } => json!({
                "edit": "constrain",
                "constraint": self.named(constraint),
            }),
        }
    }

    /// Every entity there is, with its kind and parameters, and every
    /// constraint, with what it is, its state and its value.
    pub(super) fn describe(&self) -> Result<Value> {
        let sk = self.sketch();
        let entities = (0..sk.entities.len())
            .filter(|&id| !sk.is_entity_removed(id))
            .map(|id| {
                json!({
                    "entity": self.entity_ref(id),
                    "kind": sk.entities[id].kind,
                    "params": sk.entity_params(id),
                })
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
                d
            });
        Ok(json!({
            "entities": entities.collect::<Vec<_>>(),
            "constraints": constraints.collect::<Vec<_>>(),
        }))
    }
}
