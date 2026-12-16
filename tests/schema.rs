//! The JSON Schema of the interchange format (`gcs::interchange::schema`): the
//! files of it in the repository are what it makes; what is written meets it,
//! of every family, and so do logs, requests and answers; and what does not
//! fit is refused by it. (The three corpora check their own documents and logs
//! against it too.)
#![cfg(feature = "schema")]

#[path = "../benches/common/mod.rs"]
mod common;
#[path = "support/schema.rs"]
mod schema;

use std::path::PathBuf;

use gcs::constraint::Constraint;
use gcs::interchange::{request, Call, Model, Schema, SolveLog};
use gcs::rigid3d::{ConstraintSolver, PoseSolveOptions};
use gcs::{Sketch, SolveOptions};
use serde_json::{json, Value};

fn kept(of: Schema) -> PathBuf {
    let file = format!("{}.schema.json", of.name());
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("schema")
        .join(file)
}

/// The schemas in `schema/` are those the crate makes: written again with
/// `GCS_WRITE_SCHEMA=1` when the types change.
#[test]
fn the_schemas_in_the_repository_are_these() {
    for of in Schema::ALL {
        let made = serde_json::to_string_pretty(&gcs::interchange::schema(of)).unwrap() + "\n";
        if std::env::var_os("GCS_WRITE_SCHEMA").is_some() {
            std::fs::create_dir_all(kept(of).parent().unwrap()).unwrap();
            std::fs::write(kept(of), &made).unwrap();
        }
        let file = std::fs::read_to_string(kept(of)).expect("written with GCS_WRITE_SCHEMA=1");
        assert!(
            file.replace("\r\n", "\n") == made,
            "schema/{}.schema.json is not what the crate makes: write it again with \
             GCS_WRITE_SCHEMA=1",
            of.name()
        );
    }
}

/// Documents of the three families, named, their solve logs, requests to
/// solve and diagnose them, and the answers, an error among them, each meet
/// the schema of what it is.
#[test]
fn what_is_written_meets_its_schema() {
    let mut sketch = common::rectangle_chain(3);
    sketch.set_entity_name(0, "first").unwrap();
    sketch.set_constraint_name(0, "joined").unwrap();
    let mut space = common::truss(12);
    space.set_entity_name(0, "base").unwrap();
    let mut system = common::assembly_chain(3);
    system.set_component_name(0, "ground").unwrap();
    let (positions, rotations) = ConstraintSolver::seed_fixed(&system);

    let solve = Call::solve(SolveOptions::default());
    let (_, plane_log) = SolveLog::sketch(&mut sketch.clone(), solve.clone());
    let (_, space_log) = SolveLog::space(&mut space.clone(), solve.clone());
    let poses = Call::solve_poses(PoseSolveOptions::default());
    let (_, assembly_log) =
        SolveLog::assembly(&system, positions.clone(), rotations.clone(), poses.clone());
    let models = [
        (
            "a 2D sketch",
            Model::Sketch {
                sketch: Box::new(sketch),
            },
            solve.clone(),
        ),
        (
            "a 3D sketch",
            Model::Space {
                sketch: Box::new(space),
            },
            solve,
        ),
        (
            "an assembly",
            Model::Assembly {
                system: Box::new(system),
                positions,
                rotations,
            },
            poses,
        ),
    ];
    for (what, model, call) in &models {
        let text = model.to_json().unwrap();
        schema::assert_meets(Schema::Document, &text, what);
        let mut asked: Value = serde_json::from_str(&text).unwrap();
        asked["request"] = "diagnose".into();
        schema::assert_meets(Schema::Request, &asked.to_string(), what);
        schema::assert_meets(Schema::Answer, &request(&asked.to_string()), what);
        asked["request"] = "solve".into();
        asked["call"] = serde_json::to_value(call).unwrap();
        schema::assert_meets(Schema::Request, &asked.to_string(), what);
        schema::assert_meets(Schema::Answer, &request(&asked.to_string()), what);
    }
    for (what, log) in [
        ("a 2D log", plane_log),
        ("a 3D log", space_log),
        ("an assembly log", assembly_log),
    ] {
        schema::assert_meets(Schema::Log, &log.to_json().unwrap(), what);
    }
    schema::assert_meets(Schema::Answer, &request("{"), "an error");
}

/// What does not fit is refused: another format or version, a constraint of no
/// kind there is, a number where a list is, a list too short for a point in
/// space, a negative index, a field missing, a request of no kind there is.
#[test]
fn what_does_not_fit_is_refused() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 3.0, 1.0);
    sk.add_constraint(Constraint::Horizontal(line));
    let plane: Value = serde_json::from_str(
        &Model::Sketch {
            sketch: Box::new(sk),
        }
        .to_json()
        .unwrap(),
    )
    .unwrap();
    let system = common::assembly_chain(1);
    let (positions, rotations) = ConstraintSolver::seed_fixed(&system);
    let assembly = Model::Assembly {
        system: Box::new(system),
        positions,
        rotations,
    };
    let assembly: Value = serde_json::from_str(&assembly.to_json().unwrap()).unwrap();
    let document = schema::of(Schema::Document);
    assert_eq!(schema::errors(document, &plane), Vec::<String>::new());
    assert_eq!(schema::errors(document, &assembly), Vec::<String>::new());

    let changed = |from: &Value, pointer: &str, to: Value| {
        let mut v = from.clone();
        *v.pointer_mut(pointer)
            .unwrap_or_else(|| panic!("{pointer}")) = to;
        v
    };
    let mut without_params = plane.clone();
    without_params["model"]["sketch"]
        .as_object_mut()
        .unwrap()
        .remove("params");
    let wrong = [
        ("another format", changed(&plane, "/format", json!("other"))),
        ("another version", changed(&plane, "/version", json!(2))),
        (
            "a constraint of no kind",
            changed(
                &plane,
                "/model/sketch/constraints/0",
                json!({"Sideways": 0}),
            ),
        ),
        (
            "a number for a list",
            changed(&plane, "/model/sketch/params", json!(4)),
        ),
        (
            "a negative index",
            changed(&plane, "/model/sketch/constraints/0/Horizontal", json!(-1)),
        ),
        (
            "two numbers for a point in space",
            changed(&assembly, "/model/positions/0", json!([0.0, 0.0])),
        ),
        ("a field missing", without_params),
    ];
    for (what, value) in &wrong {
        assert!(!schema::errors(document, value).is_empty(), "{what}");
    }
    let mut asked = plane.clone();
    asked["request"] = "dance".into();
    assert!(!schema::errors(schema::of(Schema::Request), &asked).is_empty());
}

/// The README's catalogue says how many constraints each family has: as many
/// as the requests can name.
#[test]
fn the_readme_counts_the_constraints_there_are() {
    let schema = serde_json::to_value(gcs::interchange::schema(Schema::Request)).unwrap();
    let kinds = |name: &str| match schema["$defs"][name]["oneOf"].as_array() {
        Some(them) => them.len(),
        None => panic!("{name} is one of several kinds"),
    };
    let readme =
        std::fs::read_to_string(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("README.md"))
            .unwrap();
    let said = |family: &str| -> usize {
        let head = format!("- **{family}** (");
        let Some(at) = readme.find(&head) else {
            panic!("the README's catalogue has the {family} family")
        };
        let count = readme[at + head.len()..].split(')').next().unwrap();
        count.parse().unwrap()
    };
    assert_eq!(said("2D"), kinds("Constraint"), "2D");
    assert_eq!(
        said("3D geometric"),
        kinds("SpaceConstraint"),
        "3D geometric"
    );
    assert_eq!(
        said("3D rigid pose"),
        kinds("ConstraintKind"),
        "3D rigid pose"
    );
}
