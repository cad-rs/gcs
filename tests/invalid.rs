//! What is not there is refused, never a panic (C-08): systems of the three
//! families edited at random through their methods — constraints of every
//! kind, drawn from the JSON Schema with their entities, bodies, joints and
//! control points numbered at random (so that many name what is not there,
//! was removed, or is of another kind), entities removed, values, limits,
//! priorities and expressions set, holds put on and taken off, slots and ids
//! past the end — and after every edit: the system still passes its own
//! check (`validate`), and every query and solve answers without a panic.
//!
//! What still panics is what has no way to say no and says so in its docs
//! (`add_constraint` of one that does not fit, a point that is not there
//! read, poses of another count than the bodies): those are not called here
//! with what they refuse.

#![cfg(feature = "schema")]

use std::panic::{catch_unwind, AssertUnwindSafe};

use gcs::entity::PointRef;
use gcs::interchange::{schema, Schema};
use gcs::rigid3d::{self, ConstraintSolver, ConstraintSystem};
use gcs::space3d::{SpaceBy, SpaceConstraint, SpaceFrame3, SpacePointRef, SpaceSketch};
use gcs::{Constraint, Expr, Sketch, SolveOptions};
use glam::{DQuat, DVec2, DVec3};
use serde::de::DeserializeOwned;
use serde_json::Value;

/// Cases per family; `GCS_INVALID_CASES` asks for others.
fn cases() -> usize {
    let asked = std::env::var("GCS_INVALID_CASES").ok();
    asked.and_then(|n| n.parse().ok()).unwrap_or(150)
}

/// The draws of a family, the same on every run; `GCS_INVALID_SEED` explores
/// others.
fn rng(family: u64) -> Rng {
    let asked = std::env::var("GCS_INVALID_SEED").ok();
    let seed: u64 = asked.and_then(|n| n.parse().ok()).unwrap_or(0);
    Rng((family ^ seed.wrapping_mul(0x9E37_79B9_7F4A_7C15)).max(1))
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        // xorshift64
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }

    fn chance(&mut self, one_in: usize) -> bool {
        self.below(one_in) == 0
    }

    /// A number: mostly a small one, now and then nothing, one past every
    /// bound, or one that is not finite.
    fn number(&mut self) -> f64 {
        match self.below(20) {
            0 => 0.0,
            1 => f64::NAN,
            2 => f64::INFINITY,
            3 => 1e12,
            _ => (self.below(2001) as f64 - 1000.0) / 250.0,
        }
    }
}

/// The definitions of the document schema.
fn definitions() -> Value {
    schema(Schema::Document)["$defs"].clone()
}

/// An instance of `schema`, its integers below `bound`. Past a depth of four
/// a choice takes its first way that does not go deeper (an expression ends
/// in a number).
fn instance(defs: &Value, schema: &Value, rng: &mut Rng, bound: usize, depth: usize) -> Value {
    if let Some(name) = schema.get("$ref").and_then(Value::as_str) {
        let name = name.rsplit('/').next().unwrap();
        return instance(defs, &defs[name], rng, bound, depth + 1);
    }
    if let Some(ways) = (schema.get("oneOf").or(schema.get("anyOf"))).and_then(Value::as_array) {
        let way = if depth > 12 { 0 } else { rng.below(ways.len()) };
        return instance(defs, &ways[way], rng, bound, depth + 1);
    }
    if let Some(value) = schema.get("const") {
        return value.clone();
    }
    if let Some(values) = schema.get("enum").and_then(Value::as_array) {
        return values[rng.below(values.len())].clone();
    }
    let kind = match &schema["type"] {
        Value::Array(kinds) => kinds[rng.below(kinds.len())].as_str().unwrap_or("null"),
        kind => kind.as_str().unwrap_or("null"),
    };
    match kind {
        "integer" => Value::from(rng.below(bound)),
        "number" => {
            let x = rng.number();
            serde_json::Number::from_f64(x).map_or(Value::from(0.0), Value::Number)
        }
        "boolean" => Value::from(rng.chance(2)),
        "string" => Value::from("x"),
        "array" => {
            if let Some(items) = schema.get("prefixItems").and_then(Value::as_array) {
                let each = items
                    .iter()
                    .map(|s| instance(defs, s, rng, bound, depth + 1));
                return Value::Array(each.collect());
            }
            let least = schema["minItems"].as_u64().unwrap_or(0) as usize;
            let most = schema["maxItems"]
                .as_u64()
                .map_or(least + 4, |m| m as usize);
            let count = least + rng.below(most.min(least + 4) - least + 1);
            let item = &schema["items"];
            Value::Array(
                (0..count)
                    .map(|_| instance(defs, item, rng, bound, depth + 1))
                    .collect(),
            )
        }
        "object" => {
            let mut out = serde_json::Map::new();
            if let Some(properties) = schema.get("properties").and_then(Value::as_object) {
                for (name, property) in properties {
                    out.insert(
                        name.clone(),
                        instance(defs, property, rng, bound, depth + 1),
                    );
                }
            }
            Value::Object(out)
        }
        _ => Value::Null,
    }
}

/// One of the definition `name`, its integers below `bound`, if one is made
/// in a few tries.
fn one<T: DeserializeOwned>(defs: &Value, name: &str, rng: &mut Rng, bound: usize) -> Option<T> {
    (0..8).find_map(|_| serde_json::from_value(instance(defs, &defs[name], rng, bound, 0)).ok())
}

/// Runs `f`, and names it in `panicked` if it panics. `GCS_INVALID_TRACE`
/// says what takes more than a second (`2`: also each call before it is made,
/// so that the last says which one does not come back).
fn calm<T>(panicked: &mut Vec<String>, what: &str, f: impl FnOnce() -> T) -> Option<T> {
    if std::env::var("GCS_INVALID_TRACE").is_ok_and(|t| t == "2") {
        eprintln!("call {what}");
    }
    let started = std::time::Instant::now();
    let done = catch_unwind(AssertUnwindSafe(f));
    if std::env::var_os("GCS_INVALID_TRACE").is_some() && started.elapsed().as_secs_f64() > 1.0 {
        eprintln!("slow: {what} took {:?}", started.elapsed());
    }
    match done {
        Ok(t) => Some(t),
        Err(e) => {
            let message = (e.downcast_ref::<String>().cloned())
                .or_else(|| e.downcast_ref::<&str>().map(|s| s.to_string()))
                .unwrap_or_default();
            panicked.push(format!("{what}: {message}"));
            None
        }
    }
}

/// A short solve: the queries are about not panicking, not about arriving.
fn short() -> SolveOptions {
    SolveOptions {
        max_iterations: 20,
        restarts: 0,
        ..SolveOptions::default()
    }
}

// ── 2D ───────────────────────────────────────────────────────────────────────

/// A sketch of one entity of every kind, a few of them held and tied.
fn plane_sketch() -> Sketch {
    let mut sk = Sketch::new();
    let p = sk.add_point(0.0, 0.0);
    let l = sk.add_line(1.0, 0.0, 3.0, 1.0);
    let c = sk.add_circle(5.0, 5.0, 1.0);
    sk.add_arc(-3.0, 2.0, 1.5, 0.2, 2.0);
    sk.add_ellipse((0.0, 6.0), (2.0, 6.0), 1.0);
    sk.add_ellipse_arc((6.0, -2.0), (8.0, -2.0), 1.0, 0.0, 2.0);
    let s = sk.add_spline(2, &[(0.0, -3.0), (1.0, -1.0), (3.0, -3.0), (4.0, -2.0)]);
    sk.add_contact(c, (6.0, 5.0));
    sk.add_variable(2.0);
    sk.add_offset_curve(l, 0.5);
    sk.fix_entity(p);
    sk.add_constraint(Constraint::Coincident(
        PointRef::LineStart(l),
        PointRef::Point(p),
    ));
    sk.add_constraint(Constraint::Radius {
        circle: c,
        radius: 1.0,
    });
    sk.add_constraint(Constraint::Coincident(
        PointRef::Control {
            spline: s,
            index: 0,
        },
        PointRef::Point(p),
    ));
    sk
}

/// Every query of a sketch, and the calls that say no to what is not there
/// given that, `rng` choosing their arguments.
fn ask_plane(sk: &Sketch, defs: &Value, rng: &mut Rng, panicked: &mut Vec<String>) {
    let bound = sk.entities.len() + 3;
    let index = rng.below(sk.constraints_len() + 3);
    let point = one::<PointRef>(defs, "PointRef", rng, bound);
    let c = one::<Constraint>(defs, "Constraint", rng, bound);
    calm(panicked, "validate", || sk.validate());
    calm(panicked, "dof", || sk.dof());
    calm(panicked, "structural_dof_estimate", || {
        sk.structural_dof_estimate()
    });
    calm(panicked, "dof_analysis", || sk.dof_analysis());
    calm(panicked, "mobility", || sk.mobility());
    calm(panicked, "components", || sk.components());
    calm(panicked, "diagnose", || sk.diagnose());
    calm(panicked, "status", || sk.status());
    calm(panicked, "conflicts", || sk.conflicts());
    calm(panicked, "advise", || sk.advise());
    calm(panicked, "freedoms", || sk.freedoms());
    calm(panicked, "derivatives", || sk.derivatives());
    calm(panicked, "infer", || sk.infer(Default::default()));
    calm(panicked, "auto_dimensions", || sk.auto_dimensions(None));
    calm(panicked, "sides", || sk.sides());
    calm(panicked, "alternatives", || sk.alternatives(1, 1));
    calm(panicked, "constraint_value", || sk.constraint_value(index));
    calm(panicked, "measure", || sk.measure(index));
    calm(panicked, "is_contact_between_ends", || {
        sk.is_contact_between_ends(rng.below(bound))
    });
    calm(panicked, "solve", || sk.clone().solve_with(&short()));
    calm(panicked, "solve_selected", || {
        sk.clone().solve_selected_with(Some(&[index]), &short())
    });
    calm(panicked, "flip", || sk.clone().flip_with(index, &short()));
    calm(panicked, "solve_variants", || {
        sk.solve_variants(&[vec![(index, 1.0)]], &short())
    });
    calm(panicked, "compact", || sk.clone().compact());
    if let Some(point) = point {
        calm(panicked, "has_point", || sk.has_point(point));
        calm(panicked, "solve_near", || {
            sk.clone().solve_near(point, DVec2::ONE)
        });
        let others = (PointRef::Point(0), PointRef::LineEnd(1));
        calm(panicked, "flip_turn", || {
            sk.clone().flip_turn(point, others.0, others.1)
        });
        if sk.has_point(point) {
            calm(panicked, "point_coords", || sk.point_coords(point));
            calm(panicked, "auto_dimensions from", || {
                sk.auto_dimensions(Some(point))
            });
            calm(panicked, "drag", || {
                let mut t = sk.clone();
                let drag = t.begin_drag(&[point]);
                t.drag_to(&drag, &[(1.0, 2.0)]);
                t.end_drag(drag)
            });
        }
    }
    if let Some(c) = c {
        let fits = sk.check_constraint(&c).is_ok();
        calm(panicked, "measure_constraint", || sk.measure_constraint(&c));
        calm(panicked, "sensitivities", || sk.sensitivities(&c));
        if fits {
            calm(panicked, "would_add", || sk.what_if().would_add(&c));
        }
    }
}

/// One edit of `sk` at random, what is not there given as often as not.
fn edit_plane(sk: &mut Sketch, defs: &Value, rng: &mut Rng, panicked: &mut Vec<String>) {
    let bound = sk.entities.len() + 3;
    let index = rng.below(sk.constraints_len() + 3);
    let id = rng.below(bound);
    let param = rng.below(sk.params_snapshot().len() + 3);
    match rng.below(14) {
        0..=3 => {
            if let Some(c) = one::<Constraint>(defs, "Constraint", rng, bound) {
                let fits = sk.check_constraint(&c).is_ok();
                let added = calm(panicked, "try_add_constraint", || sk.try_add_constraint(c));
                if added.is_some_and(|added| added.is_ok() != fits) {
                    panicked.push("check_constraint and try_add_constraint disagree".into());
                }
            }
        }
        4 => {
            if let Some(c) = one::<Constraint>(defs, "Constraint", rng, bound) {
                calm(panicked, "try_replace_constraint", || {
                    sk.try_replace_constraint(index, c)
                });
            }
        }
        5 => {
            calm(panicked, "remove_entity", || sk.remove_entity(id));
        }
        6 => {
            calm(panicked, "remove_constraint", || {
                sk.remove_constraint(index)
            });
        }
        7 => {
            let on = rng.chance(2);
            calm(panicked, "set_constraint_enabled", || {
                sk.set_constraint_enabled(index, on)
            });
        }
        8 => {
            let value = rng.number();
            calm(panicked, "set_constraint_value", || {
                sk.set_constraint_value(index, value)
            });
        }
        9 => {
            let (a, b) = (rng.number(), rng.number());
            calm(panicked, "set_constraint_limits", || {
                sk.set_constraint_limits(index, Some((a.min(b), a.max(b))))
            });
        }
        10 => {
            let level = rng.below(4) as u16;
            calm(panicked, "set_constraint_priority", || {
                sk.set_constraint_priority(index, level)
            });
        }
        11 => {
            let expression = one::<Expr>(defs, "Expr", rng, bound);
            calm(panicked, "set_constraint_expression", || {
                sk.set_constraint_expression(index, expression)
            });
        }
        12 => {
            calm(panicked, "holds", || {
                let held = [sk.fix_entity(id), sk.unfix_entity(id), sk.fix_param(param)];
                (held, sk.unfix_param(param), sk.is_param_fixed(param))
            });
        }
        _ => {
            calm(panicked, "set_entity_weight", || {
                sk.set_entity_weight(id, 2.0)
            });
        }
    }
}

#[test]
fn a_two_d_sketch_refuses_what_is_not_there() {
    let defs = definitions();
    let mut rng = rng(0x2D_C08);
    let mut panicked = Vec::new();
    for case in 0..cases() {
        let mut sk = plane_sketch();
        for step in 0..1 + rng.below(6) {
            let mut here = Vec::new();
            edit_plane(&mut sk, &defs, &mut rng, &mut here);
            if let Err(errors) = sk.validate() {
                here.push(format!("left invalid: {errors:?}"));
            }
            ask_plane(&sk, &defs, &mut rng, &mut here);
            panicked.extend(
                here.into_iter()
                    .map(|p| format!("case {case} step {step}: {p}")),
            );
        }
    }
    assert!(
        panicked.is_empty(),
        "{} panics:\n{}",
        panicked.len(),
        panicked.join("\n")
    );
}

// ── 3D ───────────────────────────────────────────────────────────────────────

/// A 3D sketch of one entity of every kind and a workplane with a line on
/// it, a few of them held and tied.
fn space_sketch() -> SpaceSketch {
    let mut sk = SpaceSketch::new();
    let p = sk.add_point(0.0, 0.0, 0.0);
    let l = sk.add_line(1.0, 0.0, 0.0, 2.0, 1.0, 0.5);
    sk.add_plane(0.0, 0.0, 1.0, -1.0);
    let s = sk.add_sphere(4.0, 0.0, 0.0, 1.0);
    sk.add_cylinder(0.0, 4.0, 0.0, 0.0, 0.0, 1.0, 0.5);
    sk.add_cone([0.0, -4.0, 0.0], [0.0, 0.0, 1.0], 0.4);
    sk.add_torus([-4.0, 0.0, 0.0], [0.0, 0.0, 1.0], 2.0, 0.5);
    let frame = SpaceFrame3::sanitized(DVec3::Z, DVec3::X, 0.0, 1.5);
    sk.add_circle(0.0, 0.0, 3.0, 1.0, frame);
    sk.add_arc(0.0, 0.0, -3.0, 1.0, frame);
    sk.add_spline(&[
        (0.0, 0.0, 5.0),
        (1.0, 1.0, 5.0),
        (2.0, 0.0, 5.0),
        (3.0, 1.0, 5.0),
    ]);
    sk.add_variable(2.0);
    let w = sk.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let on = sk.workplane_mut(w).add_line(0.0, 0.0, 1.0, 1.0);
    sk.fix_entity(p);
    sk.add_constraint(SpaceConstraint::Coincident(
        SpacePointRef::LineStart(l),
        SpacePointRef::Point(p),
    ));
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: s,
        radius: 1.0,
    });
    sk.add_constraint(SpaceConstraint::Coincident(
        SpacePointRef::on(w, PointRef::LineStart(on)),
        SpacePointRef::LineEnd(l),
    ));
    sk
}

/// Every query of a 3D sketch, and the calls that say no to what is not
/// there given that.
fn ask_space(sk: &SpaceSketch, defs: &Value, rng: &mut Rng, panicked: &mut Vec<String>) {
    let bound = sk.entities.len() + 3;
    let index = rng.below(sk.constraints.len() + 3);
    let point = one::<SpacePointRef>(defs, "SpacePointRef", rng, bound);
    let c = one::<SpaceConstraint>(defs, "SpaceConstraint", rng, bound);
    calm(panicked, "validate", || sk.validate());
    calm(panicked, "dof", || sk.dof());
    calm(panicked, "structural_dof_estimate", || {
        sk.structural_dof_estimate()
    });
    calm(panicked, "dof_analysis", || sk.dof_analysis());
    calm(panicked, "mobility", || sk.mobility());
    calm(panicked, "components", || sk.components());
    calm(panicked, "diagnose", || sk.diagnose());
    calm(panicked, "status", || sk.status());
    calm(panicked, "conflicts", || sk.conflicts());
    calm(panicked, "advise", || sk.advise());
    calm(panicked, "freedoms", || sk.freedoms());
    calm(panicked, "derivatives", || sk.derivatives());
    calm(panicked, "infer", || sk.infer(Default::default()));
    calm(panicked, "auto_dimensions", || sk.auto_dimensions(None));
    calm(panicked, "alternatives", || sk.alternatives(1, 1));
    calm(panicked, "constraint_value", || sk.constraint_value(index));
    calm(panicked, "constraint_limits", || {
        let expression = sk.constraint_expression(index).cloned();
        (
            sk.constraint_limits(index),
            sk.constraint_priority(index),
            expression,
        )
    });
    calm(panicked, "measure", || sk.measure(index));
    calm(panicked, "solve", || sk.clone().solve_with(&short()));
    calm(panicked, "solve_selected", || {
        sk.clone().solve_selected_with(Some(&[index]), &short())
    });
    calm(panicked, "solve_incremental", || {
        sk.clone().solve_incremental_with(&[index], &short())
    });
    calm(panicked, "flip", || sk.clone().flip_with(index, &short()));
    calm(panicked, "compact", || sk.clone().compact());
    if let Some(point) = point {
        let there = calm(panicked, "point_position", || sk.point_position(point));
        if there.flatten().is_some() {
            calm(panicked, "auto_dimensions from", || {
                sk.auto_dimensions(Some(point))
            });
        }
        calm(panicked, "drag", || {
            let mut t = sk.clone();
            let drag = t.begin_drag(&[point]);
            t.drag_to(&drag, &[rigid3d::Cursor::At(DVec3::ONE)]);
            t.end_drag(drag)
        });
    }
    if let Some(c) = c {
        let fits = sk.check_constraint(&c).is_ok();
        calm(panicked, "measure_constraint", || sk.measure_constraint(&c));
        calm(panicked, "sensitivities", || sk.sensitivities(&c));
        if fits {
            calm(panicked, "would_add", || sk.what_if().would_add(&c));
        }
    }
}

/// One edit of `sk` at random, what is not there given as often as not.
fn edit_space(sk: &mut SpaceSketch, defs: &Value, rng: &mut Rng, panicked: &mut Vec<String>) {
    let bound = sk.entities.len() + 3;
    let index = rng.below(sk.constraints.len() + 3);
    let id = rng.below(bound);
    let param = rng.below(sk.params_snapshot().len() + 3);
    match rng.below(14) {
        13 => {
            if let Some(by) = one::<SpaceBy>(defs, "SpaceBy", rng, bound) {
                calm(panicked, "try_add_copy", || sk.try_add_copy(id, by));
            }
        }
        12 => {
            let expression = one::<Expr>(defs, "Expr", rng, bound);
            calm(panicked, "set_constraint_expression", || {
                sk.set_constraint_expression(index, expression)
            });
        }
        10 => {
            let (a, b) = (rng.number(), rng.number());
            calm(panicked, "set_constraint_limits", || {
                sk.set_constraint_limits(index, Some((a.min(b), a.max(b))))
            });
        }
        11 => {
            let level = rng.below(4) as u16;
            calm(panicked, "set_constraint_priority", || {
                sk.set_constraint_priority(index, level)
            });
        }
        0..=3 => {
            if let Some(c) = one::<SpaceConstraint>(defs, "SpaceConstraint", rng, bound) {
                let fits = sk.check_constraint(&c).is_ok();
                let added = calm(panicked, "try_add_constraint", || sk.try_add_constraint(c));
                if added.is_some_and(|added| added.is_ok() != fits) {
                    panicked.push("check_constraint and try_add_constraint disagree".into());
                }
            }
        }
        4 => {
            if let Some(c) = one::<SpaceConstraint>(defs, "SpaceConstraint", rng, bound) {
                calm(panicked, "try_replace_constraint", || {
                    sk.try_replace_constraint(index, c)
                });
            }
        }
        5 => {
            calm(panicked, "remove_entity", || sk.remove_entity(id));
        }
        6 => {
            let workplane = rng.below(2);
            let on = rng.below(4);
            calm(panicked, "remove_workplane_entity", || {
                sk.remove_workplane_entity(workplane, on)
            });
        }
        7 => {
            calm(panicked, "remove_constraint", || {
                sk.remove_constraint(index)
            });
            let on = rng.chance(2);
            calm(panicked, "set_constraint_enabled", || {
                sk.set_constraint_enabled(index, on)
            });
        }
        8 => {
            let value = rng.number();
            calm(panicked, "set_constraint_value", || {
                sk.set_constraint_value(index, value)
            });
        }
        _ => {
            calm(panicked, "holds", || {
                let held = [sk.fix_entity(id), sk.unfix_entity(id), sk.fix_param(param)];
                (held, sk.unfix_param(param), sk.is_param_fixed(param))
            });
        }
    }
}

#[test]
fn a_three_d_sketch_refuses_what_is_not_there() {
    let defs = definitions();
    let mut rng = rng(0x3D_C08);
    let mut panicked = Vec::new();
    for case in 0..cases() {
        let mut sk = space_sketch();
        for step in 0..1 + rng.below(6) {
            let mut here = Vec::new();
            edit_space(&mut sk, &defs, &mut rng, &mut here);
            if let Err(errors) = sk.validate() {
                here.push(format!("left invalid: {errors:?}"));
            }
            ask_space(&sk, &defs, &mut rng, &mut here);
            panicked.extend(
                here.into_iter()
                    .map(|p| format!("case {case} step {step}: {p}")),
            );
        }
    }
    assert!(
        panicked.is_empty(),
        "{} panics:\n{}",
        panicked.len(),
        panicked.join("\n")
    );
}

// ── Assemblies ───────────────────────────────────────────────────────────────

/// Three bodies: the first held, the second on a hinge to it that a drive
/// turns, the third a distance from the second; and where they are.
fn assembly() -> (ConstraintSystem, Vec<DVec3>, Vec<DQuat>) {
    let mut system = ConstraintSystem::with_components(3);
    system.add_constraint(rigid3d::Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let frame = rigid3d::Frame::new(DVec3::X, DQuat::IDENTITY);
    let hinge = system.add_constraint(rigid3d::Constraint::joint(
        0,
        frame,
        1,
        rigid3d::Frame::new(DVec3::ZERO, DQuat::IDENTITY),
        rigid3d::Joint::Revolute,
    ));
    system.add_constraint(rigid3d::Constraint::drive(
        hinge,
        rigid3d::Coordinate::Angle,
        0.3,
    ));
    system.add_constraint(rigid3d::Constraint::coincident(1, DVec3::Y, 2, DVec3::ZERO));
    let positions = vec![DVec3::ZERO, DVec3::X, DVec3::new(1.0, 1.0, 0.0)];
    (system, positions, vec![DQuat::IDENTITY; 3])
}

/// Every query of an assembly at its poses, and the calls that say no to
/// what is not there given that.
fn ask_assembly(
    (system, positions, rotations): &(ConstraintSystem, Vec<DVec3>, Vec<DQuat>),
    defs: &Value,
    rng: &mut Rng,
    panicked: &mut Vec<String>,
) {
    let (s, p, r) = (system, positions.as_slice(), rotations.as_slice());
    let bound = system.num_components + 3;
    let index = rng.below(system.constraints.len() + 3);
    let c = one::<rigid3d::Constraint>(defs, "Constraint2", rng, bound);
    let solver = ConstraintSolver::new();
    calm(panicked, "validate", || s.validate());
    calm(panicked, "max_dof", || s.max_dof());
    calm(panicked, "components", || ConstraintSolver::components(s));
    calm(panicked, "diagnose", || rigid3d::diagnose_assembly(s, p, r));
    calm(panicked, "status", || rigid3d::assembly_status(s, p, r));
    calm(panicked, "freedoms", || rigid3d::assembly_freedoms(s, p, r));
    calm(panicked, "conflicts", || {
        rigid3d::assembly_conflicts(s, p, r)
    });
    calm(panicked, "advise", || rigid3d::advise_assembly(s, p, r));
    calm(panicked, "derivatives", || {
        rigid3d::assembly_derivatives(s, p, r)
    });
    calm(panicked, "mobility", || rigid3d::assembly_mobility(s, p, r));
    calm(panicked, "alternatives", || {
        rigid3d::assembly_alternatives(s, p, r, 1, 1)
    });
    calm(panicked, "solve", || solver.solve(s));
    calm(panicked, "solve_from", || {
        solver.solve_from(s, p.to_vec(), r.to_vec())
    });
    calm(panicked, "constraint_value", || s.constraint_value(index));
    calm(panicked, "measure", || s.measure(index, p, r));
    calm(panicked, "is_active", || s.is_active(index));
    calm(panicked, "bodies_of", || s.bodies_of(index).count());
    calm(panicked, "drive", || {
        rigid3d::Motion::new(s, p.to_vec(), r.to_vec()).drive_to(&[(index, 0.5)])
    });
    let body = rng.below(bound);
    calm(panicked, "drag", || {
        let grip = rigid3d::Grip {
            body,
            point: DVec3::ZERO,
        };
        let mut motion = rigid3d::Motion::new(s, p.to_vec(), r.to_vec());
        motion.drag_to(&[(grip, rigid3d::Cursor::At(DVec3::ONE))])
    });
    if let Some(c) = c {
        let fits = s.check_constraint(&c).is_ok();
        calm(panicked, "sensitivities", || {
            rigid3d::assembly_sensitivities(s, p, r, &c)
        });
        if fits {
            calm(panicked, "would_add", || {
                rigid3d::assembly_what_if(s, p, r).would_add(&c)
            });
        }
    }
}

/// One edit of an assembly at random, what is not there given as often as
/// not.
fn edit_assembly(
    system: &mut ConstraintSystem,
    defs: &Value,
    rng: &mut Rng,
    panicked: &mut Vec<String>,
) {
    let bound = system.num_components + 3;
    let index = rng.below(system.constraints.len() + 3);
    match rng.below(8) {
        0..=3 => {
            if let Some(c) = one::<rigid3d::Constraint>(defs, "Constraint2", rng, bound) {
                let fits = system.check_constraint(&c).is_ok();
                let added = calm(panicked, "try_add_constraint", || {
                    system.try_add_constraint(c)
                });
                if added.is_some_and(|added| added.is_ok() != fits) {
                    panicked.push("check_constraint and try_add_constraint disagree".into());
                }
            }
        }
        4 => {
            if let Some(c) = one::<rigid3d::Constraint>(defs, "Constraint2", rng, bound) {
                calm(panicked, "try_replace_constraint", || {
                    system.try_replace_constraint(index, c)
                });
            }
        }
        5 => {
            let id = rng.below(bound);
            calm(panicked, "remove_component", || system.remove_component(id));
        }
        6 => {
            calm(panicked, "remove_constraint", || {
                system.remove_constraint(index)
            });
            let on = rng.chance(2);
            calm(panicked, "set_constraint_enabled", || {
                system.set_constraint_enabled(index, on)
            });
        }
        _ => {
            let value = rng.number();
            calm(panicked, "set_constraint_value", || {
                system.set_constraint_value(index, value)
            });
        }
    }
}

#[test]
fn an_assembly_refuses_what_is_not_there() {
    let defs = definitions();
    let mut rng = rng(0xA5_C08);
    let mut panicked = Vec::new();
    for case in 0..cases() {
        let mut model = assembly();
        for step in 0..1 + rng.below(6) {
            let mut here = Vec::new();
            edit_assembly(&mut model.0, &defs, &mut rng, &mut here);
            if let Err(errors) = model.0.validate() {
                here.push(format!("left invalid: {errors:?}"));
            }
            ask_assembly(&model, &defs, &mut rng, &mut here);
            panicked.extend(
                here.into_iter()
                    .map(|p| format!("case {case} step {step}: {p}")),
            );
        }
    }
    assert!(
        panicked.is_empty(),
        "{} panics:\n{}",
        panicked.len(),
        panicked.join("\n")
    );
}
