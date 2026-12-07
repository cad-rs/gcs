//! Documents and solve logs (P8.1): written, read back and solved again, the
//! same to the last bit; and the `gcs-replay` tool.
#![cfg(feature = "serde")]

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::interchange::{Call, Error, Model, SolveLog, FORMAT, VERSION};
use gcs::rigid3d::{Constraint as Mate, ConstraintSolver, ConstraintSystem, PoseSolveOptions};
use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
use gcs::{Expr, Sketch, SolveOptions, SolveStatus};
use glam::{DQuat, DVec3};

/// A rectangle whose width is driven by a signed distance (as in
/// `tests/jump.rs`), with a limit, a priority and a width that is a variable:
/// what a 2D sketch has besides geometry. Returns it and the width dimension.
fn rectangle() -> (Sketch, usize) {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    let bottom = sk.add_line(0.0, 0.0, 4.0, 0.0);
    let right = sk.add_line(4.0, 0.0, 4.0, 3.0);
    let top = sk.add_line(4.0, 3.0, 0.0, 3.0);
    let left = sk.add_line(0.0, 3.0, 0.0, 0.0);
    sk.add_constraint(Constraint::fix_point(origin, 0.0, 0.0));
    sk.add_constraint(Constraint::Coincident(
        PointRef::LineStart(bottom),
        PointRef::Point(origin),
    ));
    for (end, start) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(end),
            PointRef::LineStart(start),
        ));
    }
    sk.add_constraint(Constraint::Horizontal(bottom));
    sk.add_constraint(Constraint::Horizontal(top));
    sk.add_constraint(Constraint::Vertical(right));
    sk.add_constraint(Constraint::Vertical(left));
    let height = sk.add_constraint(Constraint::distance_y(
        PointRef::LineEnd(right),
        PointRef::LineStart(right),
        3.0,
    ));
    assert!(sk.set_constraint_limits(height, Some((1.0, 5.0))));
    let wide = sk.add_variable(4.0);
    let width = sk.add_constraint(Constraint::distance_x(
        PointRef::LineEnd(bottom),
        PointRef::Point(origin),
        4.0,
    ));
    assert!(sk.set_constraint_expression(width, Some(Expr::var(wide))));
    let lean = sk.add_constraint(Constraint::LineLength {
        line: right,
        length: 3.5,
    });
    sk.set_constraint_priority(lean, 1);
    (sk, width)
}

/// Logged, written, read back and replayed: the same.
fn replays(log: &SolveLog) {
    let text = log.to_json().unwrap();
    let read = SolveLog::from_json(&text).unwrap();
    assert_eq!(read.call, log.call);
    let (again, _) = read.replay().unwrap();
    let differences = log.outcome.differences(&again);
    assert!(differences.is_empty(), "{differences:?}");
}

/// A 2D sketch with a limit, a priority and an expression, and a value changed
/// to the other side of zero, which takes a walk: logged and replayed the same.
#[test]
fn a_two_d_solve_replays() {
    let (mut sk, width) = rectangle();
    let (first, log) = SolveLog::sketch(&mut sk, Call::solve(SolveOptions::default()));
    assert!(first.converged, "{first:?}");
    replays(&log);

    // The width, a number again, to −4: walked, as a solve does.
    assert!(sk.set_constraint_expression(width, None));
    sk.set_constraint_value(width, -4.0);
    let (walked, log) = SolveLog::sketch(&mut sk, Call::solve(SolveOptions::default()));
    assert_eq!(walked.status, SolveStatus::Converged, "{walked:?}");
    replays(&log);
    // Without the jump stored, the replay would not walk it.
    let text = log.to_json().unwrap();
    assert!(text.contains("\"pending\""), "the jump is stored");

    let (local, log) = SolveLog::sketch(
        &mut sk,
        Call::SolveSelected {
            only: Some(vec![0]),
            options: SolveOptions::default(),
        },
    );
    assert!(local.converged);
    replays(&log);
}

/// A 3D sketch with a workplane, solved whole and incrementally.
#[test]
fn a_three_d_solve_with_a_workplane_replays() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.3, 1.0], [1.0, 0.0, 0.0]);
    let plane = s.workplane_mut(wp);
    let circle = plane.add_circle(0.0, 0.0, 1.0);
    let q = plane.add_point(0.8, 0.5);
    plane.add_constraint(Constraint::PointOnCircle {
        point: PointRef::Point(q),
        circle,
    });
    let radius = plane.add_constraint(Constraint::Radius {
        circle,
        radius: 1.0,
    });
    let line = s.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    s.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(line),
        0.0,
        0.0,
        0.0,
    ));
    s.add_constraint(SpaceConstraint::Coincident(
        SpacePointRef::LineEnd(line),
        SpacePointRef::on(wp, PointRef::Point(q)),
    ));
    let (result, log) = SolveLog::space(&mut s, Call::solve(SolveOptions::default()));
    assert!(result.converged, "{result:?}");
    replays(&log);

    s.workplane_mut(wp).set_constraint_value(radius, 1.7);
    let changed = vec![s.constraints.len() + radius];
    let call = Call::SolveIncremental {
        changed,
        options: SolveOptions::default(),
    };
    let (result, log) = SolveLog::space(&mut s, call);
    assert!(result.converged, "{result:?}");
    replays(&log);
}

/// An assembly from poses that are not where its mates put the bodies.
#[test]
fn an_assembly_solve_replays() {
    let mut system = ConstraintSystem::with_components(2);
    // (The first argument of each is its id.)
    system.add_constraint(Mate::fixed_with_orientation(
        0,
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    system.add_constraint(Mate::distance(1, 0, DVec3::X, 1, DVec3::ZERO, 2.5));
    system.add_constraint(Mate::coincident(
        2,
        0,
        DVec3::Y,
        1,
        DVec3::new(0.0, 1.0, 0.0),
    ));
    let positions = vec![DVec3::ZERO, DVec3::new(0.3, 0.7, 1.9)];
    let rotations = vec![DQuat::IDENTITY, DQuat::from_rotation_z(0.4)];
    let options = PoseSolveOptions::default();
    let call = Call::solve_poses(options.clone());
    let (result, log) = SolveLog::assembly(&system, positions.clone(), rotations.clone(), call);
    let direct = ConstraintSolver::with_options(options).solve_from(&system, positions, rotations);
    assert_eq!(result.positions, direct.positions);
    assert_eq!(result.iterations, direct.iterations);
    replays(&log);
}

/// A document of each family reads back as what was written.
#[test]
fn documents_read_back() {
    let (sk, _) = rectangle();
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([1.0, 2.0, 3.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]);
    s.workplane_mut(wp).add_point(0.5, 0.25);
    s.add_point(1.0, 2.0, 3.0);
    let models = [
        Model::Sketch {
            sketch: Box::new(sk),
        },
        Model::Space {
            sketch: Box::new(s),
        },
        Model::Assembly {
            system: Box::new(ConstraintSystem::with_components(1)),
            positions: vec![DVec3::new(0.1, 0.2, 0.3)],
            rotations: vec![DQuat::from_rotation_x(0.1)],
        },
    ];
    for model in models {
        let text = model.to_json().unwrap();
        assert!(text.contains(&format!("\"format\": \"{FORMAT}\"")));
        assert!(text.contains(&format!("\"family\": \"{}\"", model.family())));
        let back = Model::from_json(&text).unwrap();
        assert_eq!(back.family(), model.family());
        let bits = |m: &Model| m.numbers().iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&back), bits(&model));
        assert_eq!(back.to_json().unwrap(), text);
    }
}

/// What is not a file of this format and version is said to be so; what JSON
/// cannot hold is not written; a call a family has not is not made.
#[test]
fn what_cannot_be_read_or_written() {
    let model = Model::Sketch {
        sketch: Box::new(Sketch::new()),
    };
    let text = model.to_json().unwrap();
    let other = text.replace(&format!("\"version\": {VERSION}"), "\"version\": 99");
    assert!(matches!(Model::from_json(&other), Err(Error::Version(99))));
    let other = text.replace("\"format\": \"gcs\"", "\"format\": \"other\"");
    assert!(matches!(Model::from_json(&other), Err(Error::Format(f)) if f == "other"));
    assert!(matches!(Model::from_json("{"), Err(Error::Json(_))));
    // A document is no log.
    assert!(matches!(SolveLog::from_json(&text), Err(Error::Json(_))));

    let mut sk = Sketch::new();
    sk.add_point(f64::NAN, 1.0);
    let model = Model::Sketch {
        sketch: Box::new(sk.clone()),
    };
    assert!(matches!(model.to_json(), Err(Error::NotFinite)));
    let (_, log) = SolveLog::sketch(&mut sk, Call::solve(SolveOptions::default()));
    assert!(matches!(log.to_json(), Err(Error::NotFinite)));

    let (_, mut log) = SolveLog::sketch(&mut Sketch::new(), Call::solve(SolveOptions::default()));
    log.call = Call::solve_poses(PoseSolveOptions::default());
    assert!(matches!(
        log.replay(),
        Err(Error::Call {
            family: "sketch",
            call: "solve_poses"
        })
    ));
}

/// A file whose model is not one to solve is not read, and a request with one
/// is answered with what is wrong: it would panic, or read the wrong numbers.
#[test]
fn a_model_that_is_not_one_to_solve_is_not_read() {
    use gcs::interchange::request;
    let mut sk = Sketch::new();
    let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(3.0, 4.0));
    sk.add_constraint(Constraint::point_distance(a, b, 5.0));
    let mut space = SpaceSketch::new();
    let wp = space.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    space.workplane_mut(wp).add_point(0.5, 0.25);
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Mate::fixed(0, 0, DVec3::ZERO));
    let assembly = Model::Assembly {
        system: Box::new(system),
        positions: vec![DVec3::ZERO; 2],
        rotations: vec![DQuat::IDENTITY; 2],
    };
    let documents = [
        Model::Sketch {
            sketch: Box::new(sk),
        },
        Model::Space {
            sketch: Box::new(space),
        },
        assembly,
    ]
    .map(|model| serde_json::from_str::<serde_json::Value>(&model.to_json().unwrap()).unwrap());
    let [plane, space, assembly] = &documents;
    // Each broken one way, and what it is said to be.
    let broken: Vec<(serde_json::Value, &str)> = vec![
        (
            with(
                plane,
                &["model", "sketch", "entities", "1", "param_start"],
                9.into(),
            ),
            "entity 1 has parameters past the 4 there are",
        ),
        (
            with(
                plane,
                &["model", "sketch", "fixed"],
                serde_json::json!([false]),
            ),
            "1 fixed flags for 4 parameters",
        ),
        (
            with(
                plane,
                &[
                    "model",
                    "sketch",
                    "constraints",
                    "0",
                    "PointDistance",
                    "p2",
                    "Point",
                ],
                7.into(),
            ),
            "entity 7",
        ),
        (
            with(
                space,
                &[
                    "model",
                    "sketch",
                    "workplanes",
                    "0",
                    "sketch",
                    "entities",
                    "0",
                    "param_start",
                ],
                5.into(),
            ),
            "workplane 0: entity 0 has parameters past",
        ),
        (
            with(
                assembly,
                &["model", "positions"],
                serde_json::json!([[0.0, 0.0, 0.0]]),
            ),
            "1 positions and 2 rotations for 2 bodies",
        ),
        (
            with(
                assembly,
                &["model", "rotations", "1"],
                serde_json::json!([0.0, 0.0, 0.0, 0.0]),
            ),
            "body 1 has a rotation of no length",
        ),
        (
            with(assembly, &["model", "system", "num_components"], 1.into()),
            "2 positions and 2 rotations for 1 bodies",
        ),
    ];
    for (document, said) in &broken {
        let text = document.to_string();
        match Model::from_json(&text) {
            Err(Error::Invalid(what)) => {
                assert!(what.iter().any(|w| w.contains(said)), "{what:?} for {said}")
            }
            other => panic!("{other:?} for {said}"),
        }
        let mut asked = document.clone();
        asked["request"] = "diagnose".into();
        let answer: serde_json::Value = serde_json::from_str(&request(&asked.to_string())).unwrap();
        assert_eq!(answer["answer"], "error", "{answer}");
        assert!(
            answer["message"].as_str().unwrap().contains(said),
            "{answer}"
        );
    }
    // As written, each reads back.
    for document in &documents {
        assert!(Model::from_json(&document.to_string()).is_ok());
    }
}

/// `document` with what is at `path` changed to `value`.
fn with(
    document: &serde_json::Value,
    path: &[&str],
    value: serde_json::Value,
) -> serde_json::Value {
    let mut changed = document.clone();
    let mut at = &mut changed;
    for key in path {
        at = match key.parse::<usize>() {
            Ok(index) => &mut at[index],
            Err(_) => &mut at[*key],
        };
    }
    *at = value;
    changed
}

/// The tool replays a log and says it is the same; one whose outcome was
/// changed is not; what is not a log is an error.
#[test]
fn the_tool_replays_logs() {
    let dir = std::env::temp_dir().join(format!("gcs-replay-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (mut sk, _) = rectangle();
    let (_, log) = SolveLog::sketch(&mut sk, Call::solve(SolveOptions::default()));
    let good = dir.join("good.json");
    std::fs::write(&good, log.to_json().unwrap()).unwrap();
    let mut changed = log.clone();
    changed.outcome.iterations += 1;
    let bad = dir.join("changed.json");
    std::fs::write(&bad, changed.to_json().unwrap()).unwrap();
    let broken = dir.join("broken.json");
    std::fs::write(&broken, "{ \"format\": \"gcs\" }").unwrap();

    let run = |files: &[&std::path::Path]| {
        let out = std::process::Command::new(env!("CARGO_BIN_EXE_gcs-replay"))
            .args(files)
            .output()
            .unwrap();
        (out.status.code(), String::from_utf8(out.stdout).unwrap())
    };
    let (code, text) = run(&[&good]);
    assert_eq!(code, Some(0), "{text}");
    assert!(text.contains("the same, to the last bit"), "{text}");
    assert!(text.contains("before the solve: "), "{text}");
    let (code, text) = run(&[&good, &bad]);
    assert_eq!(code, Some(1), "{text}");
    assert!(text.contains("differs: iterations"), "{text}");
    let (code, _) = run(&[&good, &bad, &broken]);
    assert_eq!(code, Some(2));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// What `request` answers, JSON in and out: a solve, a diagnosis, and what
/// cannot be answered, as an error with a message.
#[test]
fn requests_are_answered() {
    use gcs::interchange::request;
    let (sk, _) = rectangle();
    let model = Model::Sketch {
        sketch: Box::new(sk),
    };
    let doc: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    let with = |fields: serde_json::Value| {
        let mut asked = serde_json::json!({ "format": FORMAT, "version": VERSION });
        for (k, v) in fields.as_object().unwrap() {
            asked[k] = v.clone();
        }
        let answer: serde_json::Value = serde_json::from_str(&request(&asked.to_string())).unwrap();
        answer
    };
    let call = serde_json::to_value(Call::solve(SolveOptions::default())).unwrap();
    let solved =
        with(serde_json::json!({ "request": "solve", "model": doc["model"], "call": call }));
    assert_eq!(solved["answer"], "solved", "{solved}");
    assert_eq!(solved["outcome"]["converged"], true);
    assert_eq!(solved["model"]["family"], "sketch");

    let diagnosed = with(serde_json::json!({ "request": "diagnose", "model": solved["model"] }));
    assert_eq!(diagnosed["answer"], "diagnosed", "{diagnosed}");
    assert!(diagnosed["diagnosis"]["dof"].is_i64());
    assert!(diagnosed["status"]["constraints"].is_array());

    let poses = serde_json::to_value(Call::solve_poses(PoseSolveOptions::default())).unwrap();
    let wrong =
        with(serde_json::json!({ "request": "solve", "model": doc["model"], "call": poses }));
    assert_eq!(wrong["answer"], "error");
    assert!(
        wrong["message"].as_str().unwrap().contains("solve_poses"),
        "{wrong}"
    );
    let broken: serde_json::Value = serde_json::from_str(&request("{")).unwrap();
    assert_eq!(broken["answer"], "error");
}
