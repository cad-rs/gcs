//! Requests by name of a 3D sketch (with workplanes) and of an assembly
//! (`gcs_host::agent`): built, solved and asked about in JSON calls that call
//! everything by its name; what cannot be made makes nothing; and no request,
//! however wrong, panics.

use gcs_host::request;
use serde_json::{json, Value};

/// Asks `request` (a JSON value without its header) and reads the answer.
fn ask(mut asked: Value) -> Value {
    asked["format"] = "gcs".into();
    asked["version"] = 1.into();
    let answer: Value =
        serde_json::from_str(&request(&asked.to_string())).expect("an answer is JSON");
    seed(&asked, &answer);
    answer
}

/// With `GCS_FUZZ_SEEDS=<dir>`, `asked` kept in `<dir>/request_<family>/` as
/// a seed of the fuzz target of its family (C-48), when it was answered
/// rather than refused: up to 80 a family, named by what they are.
fn seed(asked: &Value, answer: &Value) {
    use std::hash::{Hash, Hasher};
    let Some(dir) = std::env::var_os("GCS_FUZZ_SEEDS") else {
        return;
    };
    if answer["answer"] == "error" {
        return;
    }
    let family = (asked.get("family").or_else(|| asked["model"].get("family")))
        .and_then(Value::as_str)
        .unwrap_or("sketch");
    let dir = std::path::Path::new(&dir).join(format!("request_{family}"));
    std::fs::create_dir_all(&dir).expect("a directory");
    if std::fs::read_dir(&dir).expect("a directory").count() >= 80 {
        return;
    }
    let text = asked.to_string();
    let mut hash = std::collections::hash_map::DefaultHasher::new();
    text.hash(&mut hash);
    std::fs::write(dir.join(format!("{:016x}.json", hash.finish())), text).expect("written");
}

/// Makes `edits` to `model` (an empty one of `family` if none); the answer.
fn edit(family: &str, model: Option<&Value>, edits: Value) -> Value {
    let mut asked = json!({ "request": "edit", "family": family, "edits": edits });
    if let Some(model) = model {
        asked["model"] = model.clone();
    }
    ask(asked)
}

fn query(model: &Value, queries: Value) -> Value {
    let answer = ask(json!({ "request": "query", "model": model, "queries": queries }));
    assert_eq!(answer["answer"], "queried", "{answer}");
    answer["results"].clone()
}

/// A post standing up from a held floor at a held spot, 5 long, drawn
/// leaning; and a solve.
fn post() -> Value {
    json!([
        { "edit": "add_plane", "name": "floor", "through": [0, 0, 0], "normal": [0, 0, 1] },
        { "edit": "fix", "entity": "floor" },
        { "edit": "add_point", "name": "spot", "at": [1, 2, 0] },
        { "edit": "fix", "entity": "spot" },
        { "edit": "add_line", "name": "post", "from": [1.1, 2.2, 0.3], "to": [1.5, 1.8, 4] },
        { "edit": "constrain", "name": "foot",
          "constraint": { "Coincident": [{ "LineStart": "post" }, { "Point": "spot" }] } },
        { "edit": "constrain", "name": "upright",
          "constraint": { "LinePerpendicularPlane": { "line": "post", "plane": "floor" } } },
        { "edit": "constrain", "name": "height",
          "constraint": { "LineLength": { "line": "post", "length": 5 } } },
        { "edit": "solve" }
    ])
}

fn close(a: &Value, b: &[f64]) -> bool {
    let a = a.as_array().expect("numbers");
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(a, b)| (a.as_f64().unwrap() - b).abs() < 1e-7)
}

/// A 3D dimension kept in a range and a wish made soft, by name: the post
/// wished up to 7 gives way where its height may not go past 5.5, and comes as
/// far as it may when the wish is a hard one no more; `describe` says both,
/// and taking the range away makes the height an equation again.
#[test]
fn a_space_dimension_is_kept_in_a_range_and_a_wish_made_soft_by_name() {
    let built = edit("space", None, post());
    let edited = edit(
        "space",
        Some(&built["model"]),
        json!([
            { "edit": "set_limits", "constraint": "height", "min": 4, "max": 5.5 },
            { "edit": "constrain", "name": "tall", "constraint":
              { "PointDistanceAlongDir": { "p1": { "LineEnd": "post" }, "p2": { "Point": "spot" },
                                           "dx": 0, "dy": 0, "dz": 1, "distance": 7 } } },
            { "edit": "set_priority", "constraint": "tall", "level": 1 },
            { "edit": "solve" },
        ]),
    );
    assert_eq!(edited["answer"], "edited", "{edited}");
    let outcome = &edited["results"][3]["outcome"];
    assert_eq!(outcome["converged"], true, "{edited}");
    assert_eq!(outcome["satisfied_level"], 0, "{edited}");
    let model = &edited["model"];
    let described = &query(model, json!([{ "query": "describe" }]))[0];
    let of = |name: &str| {
        let all = described["constraints"].as_array().unwrap().iter();
        all.clone()
            .find(|c| c["constraint"] == name)
            .unwrap()
            .clone()
    };
    assert_eq!(of("height")["limits"], json!({ "min": 4.0, "max": 5.5 }));
    assert_eq!(of("tall")["priority"], 1);
    assert!(of("foot").get("priority").is_none() && of("foot").get("limits").is_none());
    // Without the range's top, the wish is met.
    let open = edit(
        "space",
        Some(model),
        json!([
            { "edit": "set_limits", "constraint": "height", "min": 4 },
            { "edit": "solve" },
            { "edit": "set_limits", "constraint": "height" },
        ]),
    );
    assert_eq!(
        open["results"][1]["outcome"]["satisfied_level"], 1,
        "{open}"
    );
    let answers = query(
        &open["model"],
        json!([{ "query": "measure", "constraint": "height" }, { "query": "describe" }]),
    );
    assert!(
        (answers[0].as_f64().unwrap() - 7.0).abs() < 1e-9,
        "{answers:?}"
    );
    let height = (answers[1]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "height")
        .unwrap();
    assert!(height.get("limits").is_none(), "{height}");
}

/// A 3D dimension worked out from a variable, by name: the post as tall as
/// a variable given 6 says, and `describe` gives the expression with the
/// variable's name in it.
#[test]
fn a_space_dimension_is_worked_out_from_a_variable_by_name() {
    let built = edit("space", None, post());
    let edited = edit(
        "space",
        Some(&built["model"]),
        json!([
            { "edit": "add_variable", "name": "h", "value": 5 },
            { "edit": "constrain", "name": "given",
              "constraint": { "VariableValue": { "variable": "h", "value": 3 } } },
            { "edit": "set_expression", "constraint": "height",
              "expression": { "Combine": ["Multiply", { "Number": 2 }, { "Variable": "h" }] } },
            { "edit": "solve" },
        ]),
    );
    assert_eq!(edited["answer"], "edited", "{edited}");
    assert_eq!(
        edited["results"][3]["outcome"]["converged"], true,
        "{edited}"
    );
    let model = &edited["model"];
    let answers = query(
        model,
        json!([{ "query": "measure", "constraint": "height" }, { "query": "describe" }]),
    );
    assert!(
        (answers[0].as_f64().unwrap() - 6.0).abs() < 1e-9,
        "{answers:?}"
    );
    let height = (answers[1]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "height")
        .unwrap();
    assert_eq!(
        height["expression"],
        json!({ "Combine": ["Multiply", { "Number": 2.0 }, { "Variable": "h" }] }),
        "{height}"
    );
    assert_eq!(height["value"], 6.0);
    // A value of its own is refused while it has one; and what is no
    // variable is none to have in one.
    for (bad, said) in [
        (
            json!({ "edit": "set_value", "constraint": "height", "value": 2 }),
            "no value to set",
        ),
        (
            json!({ "edit": "set_expression", "constraint": "height",
                    "expression": { "Variable": "spot" } }),
            "no variable",
        ),
        (
            json!({ "edit": "set_expression", "constraint": "height",
                    "expression": { "Variable": "nothing" } }),
            "nothing",
        ),
    ] {
        let answer = edit("space", Some(model), json!([bad]));
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
}

/// Copies of the post by name: turned about an axis, mirrored in a plane,
/// moved; each copy and its constraint named, and solved with the post.
/// What has no copies made so is refused, and makes nothing.
#[test]
fn a_space_entity_is_copied_by_name() {
    let built = edit("space", None, post());
    let edited = edit(
        "space",
        Some(&built["model"]),
        json!([
            { "edit": "add_line", "name": "axis", "from": [0, 0, 0], "to": [0, 0, 1] },
            { "edit": "fix", "entity": "axis" },
            { "edit": "add_copy", "of": "post", "name": "turned", "constraint_name": "turning",
              "by": { "Turn": { "axis": "axis", "angle_rad": std::f64::consts::FRAC_PI_2 } } },
            { "edit": "add_plane", "name": "wall", "through": [3, 0, 0], "normal": [1, 0, 0] },
            { "edit": "fix", "entity": "wall" },
            { "edit": "add_copy", "of": "post", "name": "mirrored", "by": { "Mirror": "wall" } },
            { "edit": "add_copy", "of": "post", "name": "moved",
              "by": { "Move": { "from": { "Point": "spot" }, "to": { "LineEnd": "post" }, "times": 1 } } },
            { "edit": "solve" },
        ]),
    );
    assert_eq!(edited["answer"], "edited", "{edited}");
    assert_eq!(
        edited["results"][2],
        json!({ "entity": "turned", "constraint": "turning" })
    );
    assert_eq!(
        edited["results"][7]["outcome"]["converged"], true,
        "{edited}"
    );
    let described = &query(&edited["model"], json!([{ "query": "describe" }]))[0];
    let params = |name: &str| {
        let all = described["entities"].as_array().unwrap().iter();
        all.clone().find(|e| e["entity"] == name).unwrap()["params"].clone()
    };
    // The post from (1, 2, 0) up 5: a quarter turn about z, in x = 3, and
    // moved up by itself.
    assert!(
        close(&params("turned"), &[-2.0, 1.0, 0.0, -2.0, 1.0, 5.0]),
        "{described}"
    );
    assert!(
        close(&params("mirrored"), &[5.0, 2.0, 0.0, 5.0, 2.0, 5.0]),
        "{described}"
    );
    assert!(
        close(&params("moved"), &[1.0, 2.0, 5.0, 1.0, 2.0, 10.0]),
        "{described}"
    );
    let turning = (described["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "turning")
        .unwrap();
    assert!((turning["value"].as_f64().unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    // A circle turned is refused, and nothing is made.
    let refused = edit(
        "space",
        Some(&edited["model"]),
        json!([
            { "edit": "add_circle", "name": "ring", "center": [0, 0, 1], "normal": [0, 0, 1], "r": 1 },
            { "edit": "add_copy", "of": "ring", "by": { "Turn": { "axis": "axis", "angle_rad": 1 } } },
        ]),
    );
    assert_eq!(refused["answer"], "error", "{refused}");
    let message = refused["message"].as_str().unwrap();
    assert!(message.contains("circle or an arc"), "{message}");
}

/// Built by name in one call and solved, the post stands up; asked about,
/// the answers call its entities and constraints by name; a repeated and a
/// conflicting constraint are called by name too.
#[test]
fn a_space_sketch_is_built_and_asked_about_by_name() {
    let built = edit("space", None, post());
    assert_eq!(built["answer"], "edited", "{built}");
    assert_eq!(built["model"]["family"], "space");
    let results = built["results"].as_array().unwrap();
    assert_eq!(results[0], json!({ "entity": "floor" }));
    assert_eq!(results[5], json!({ "constraint": "foot" }));
    assert_eq!(results[8]["outcome"]["converged"], true, "{built}");
    let model = &built["model"];

    let answers = query(
        model,
        json!([{ "query": "describe" }, { "query": "diagnose" }, { "query": "status" }]),
    );
    let posts: Vec<&Value> = (answers[0]["entities"].as_array().unwrap().iter())
        .filter(|e| e["entity"] == "post")
        .collect();
    assert!(
        close(&posts[0]["params"], &[1.0, 2.0, 0.0, 1.0, 2.0, 5.0]),
        "{}",
        answers[0]
    );
    let height = (answers[0]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "height")
        .unwrap();
    assert_eq!(
        height["is"],
        json!({ "LineLength": { "line": "post", "length": 5.0 } })
    );
    assert_eq!(height["value"], 5.0);
    assert_eq!(answers[1]["dof"], 0, "{}", answers[1]);
    assert!(answers[2]["entities"]
        .as_array()
        .unwrap()
        .iter()
        .any(|e| e["entity"] == "post"));

    // On the floor already: redundant, by name.
    let again = edit(
        "space",
        Some(model),
        json!([{ "edit": "constrain", "name": "grounded",
                 "constraint": { "PointOnPlane": { "point": { "LineStart": "post" }, "plane": "floor" } } }]),
    );
    let diagnosis = &query(&again["model"], json!([{ "query": "diagnose" }]))[0];
    assert_eq!(diagnosis["redundant"], json!(["grounded"]), "{diagnosis}");

    // 5 and 6 long at once: a conflict, the newest first and to take out.
    let tall = edit(
        "space",
        Some(model),
        json!([{ "edit": "constrain", "name": "tall",
                 "constraint": { "LineLength": { "line": "post", "length": 6 } } }]),
    );
    let conflicts = &query(&tall["model"], json!([{ "query": "conflicts" }]))[0];
    assert_eq!(
        conflicts,
        &json!([{ "constraints": ["tall", "height"], "suggested": "tall" }])
    );

    // What a dimension not added measures, and what adding it would do.
    let answers = query(
        model,
        json!([
            { "query": "measure", "constraint": { "PointDistance": { "p1": { "Point": "spot" }, "p2": { "LineEnd": "post" }, "distance": 0 } } },
            { "query": "would_add", "constraint": { "LineLength": { "line": "post", "length": 5 } } },
            { "query": "sensitivities", "of": { "PointDistance": { "p1": { "Point": "spot" }, "p2": { "LineEnd": "post" }, "distance": 0 } } },
            { "query": "measure", "constraint": "height" },
        ]),
    );
    assert!(
        (answers[0].as_f64().unwrap() - 5.0).abs() < 1e-7,
        "{answers}"
    );
    assert_eq!(
        answers[1],
        json!({ "verdict": "Redundant", "removes": 0 }),
        "{answers}"
    );
    assert_eq!(
        answers[2],
        json!([{ "constraint": "height", "slope": 1.0 }])
    );
    assert!((answers[3].as_f64().unwrap() - 5.0).abs() < 1e-7);
}

/// The sketch on a workplane is edited by name inside a `workplane` edit, its
/// points tied to 3D entities by name; answers call what is of it
/// `{"workplane": 0, …}`; an entity of it removed takes the 3D constraints on
/// its points with it; a compact keeps every name.
#[test]
fn a_workplane_is_edited_and_reported_by_name() {
    // The post without its height and its solve: the beam's plane is where
    // it ends.
    let mut edits = post().as_array().unwrap().clone();
    edits.truncate(7);
    edits.extend(
        json!([
            { "edit": "add_workplane", "origin": [0, 0, 5], "normal": [0, 0, 1], "x_axis": [1, 0, 0] },
            { "edit": "workplane", "workplane": 0, "edits": [
                { "edit": "add_line", "name": "beam", "x1": 1.2, "y1": 1.9, "x2": 4, "y2": 2.3 },
                { "edit": "constrain", "name": "level", "constraint": { "Horizontal": "beam" } },
                { "edit": "constrain", "name": "span", "constraint": { "LineLength": { "line": "beam", "length": 3 } } }
            ] },
            { "edit": "constrain", "name": "joint", "constraint": { "Coincident": [
                { "LineEnd": "post" },
                { "OnWorkplane": { "workplane": 0, "point": { "LineStart": "beam" } } }
            ] } },
            { "edit": "solve" }
        ])
        .as_array()
        .unwrap()
        .iter()
        .cloned(),
    );
    let built = edit("space", None, Value::Array(edits));
    assert_eq!(built["answer"], "edited", "{built}");
    let results = built["results"].as_array().unwrap();
    assert_eq!(results[7], json!({ "workplane": 0 }));
    assert_eq!(
        results[8],
        json!({ "results": [{ "entity": "beam" }, { "constraint": "level" }, { "constraint": "span" }] })
    );
    assert_eq!(results[10]["outcome"]["converged"], true, "{built}");
    let model = &built["model"];

    let answers = query(
        model,
        json!([{ "query": "describe" }, { "query": "diagnose" }, { "query": "status" }]),
    );
    let plane = &answers[0]["workplanes"][0];
    assert_eq!(plane["workplane"], 0);
    assert!(close(&plane["origin"], &[0.0, 0.0, 5.0]));
    let beam = &plane["entities"][0];
    assert_eq!(beam["entity"], "beam");
    assert!(close(&beam["params"], &[1.0, 2.0, 4.0, 2.0]), "{beam}");
    let joint = (answers[0]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "joint")
        .unwrap();
    assert_eq!(
        joint["is"]["Coincident"][1],
        json!({ "OnWorkplane": { "workplane": 0, "point": { "LineStart": "beam" } } })
    );
    assert_eq!(answers[1]["dof"], 0, "{}", answers[1]);
    assert_eq!(answers[1]["redundant"], json!([]), "{}", answers[1]);
    let constraints = answers[2]["constraints"].as_array().unwrap();
    assert!(constraints
        .iter()
        .any(|c| c["constraint"] == json!({ "workplane": 0, "constraint": "level" })));
    let entities = answers[2]["entities"].as_array().unwrap();
    assert!(entities
        .iter()
        .any(|e| e["entity"] == json!({ "workplane": 0, "entity": "beam" })));

    // What a dimension of the workplane measures.
    let span = &query(
        model,
        json!([{ "query": "measure", "constraint": { "workplane": 0, "constraint": "span" } }]),
    )[0];
    assert!((span.as_f64().unwrap() - 3.0).abs() < 1e-7);

    // The beam taken out takes the joint with it; the rest keep their names
    // through a compact.
    let removed = edit(
        "space",
        Some(model),
        json!([
            { "edit": "workplane", "workplane": 0, "edits": [{ "edit": "remove_entity", "entity": "beam" }] },
            { "edit": "compact" },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(removed["answer"], "edited", "{removed}");
    let gone = &removed["results"][0]["results"][0]["removed"];
    assert_eq!(
        gone,
        &json!(["joint", { "workplane": 0, "constraint": "level" }, { "workplane": 0, "constraint": "span" }])
    );
    let after = &query(&removed["model"], json!([{ "query": "describe" }]))[0];
    let names: Vec<&Value> = (after["constraints"].as_array().unwrap().iter())
        .map(|c| &c["constraint"])
        .collect();
    assert_eq!(names, [&json!("foot"), &json!("upright")]);
    assert_eq!(after["workplanes"][0]["entities"], json!([]));
}

/// A workplane let move (`free_workplane`) is put where the 3D constraints on
/// its sketch take it: its frame is an entity of the 3D sketch, named, and
/// a description says where the plane is now.
#[test]
fn a_workplane_that_moves_is_put_where_its_points_go() {
    let built = edit(
        "space",
        None,
        json!([
            { "edit": "add_point", "name": "pin", "at": [0, 0, 1] },
            { "edit": "add_point", "name": "tip", "at": [0, 3, 1] },
            { "edit": "fix", "entity": "pin" },
            { "edit": "fix", "entity": "tip" },
            { "edit": "add_workplane", "origin": [0, 0, 0], "normal": [0, 0, 1], "x_axis": [1, 0, 0] },
            { "edit": "free_workplane", "workplane": 0, "name": "lid" },
            { "edit": "workplane", "workplane": 0, "edits": [
                { "edit": "add_point", "name": "corner", "x": 2.5, "y": 0.2 },
                { "edit": "constrain", "constraint": { "Fixed": { "point": { "Point": "corner" }, "x": 3, "y": 0 } } }
            ] },
            { "edit": "constrain", "constraint": { "Coincident": [{ "Point": "lid" }, { "Point": "pin" }] } },
            { "edit": "constrain", "constraint": { "Coincident": [
                { "OnWorkplane": { "workplane": 0, "point": { "Point": "corner" } } },
                { "Point": "tip" }
            ] } },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    assert_eq!(built["results"][5], json!({ "entity": "lid" }));
    assert_eq!(built["results"][9]["outcome"]["converged"], true, "{built}");
    let answers = query(
        &built["model"],
        json!([{ "query": "describe" }, { "query": "diagnose" }]),
    );
    let plane = &answers[0]["workplanes"][0];
    assert_eq!(plane["frame"], "lid");
    assert!(close(&plane["origin"], &[0.0, 0.0, 1.0]), "{plane}");
    // The x of its sketch now points at the tip; the plane may still turn
    // about it.
    assert!(close(&plane["axes"][0], &[0.0, 1.0, 0.0]), "{plane}");
    assert_eq!(answers[1]["dof"], 1, "{}", answers[1]);

    // A point drawn 2 up its y, dragged round that line by a radian: the
    // plane turns with it.
    let y: Vec<f64> = (plane["axes"][1].as_array().unwrap().iter())
        .map(|v| v.as_f64().unwrap())
        .collect();
    let (u, v) = ([y[0], y[1], y[2]], [y[2], 0.0, -y[0]]);
    let round = |t: f64| -> Vec<f64> {
        (0..3)
            .map(|k| [0.0, 0.0, 1.0][k] + 2.0 * (t.cos() * u[k] + t.sin() * v[k]))
            .collect()
    };
    let frames: Vec<Value> = (1..=10)
        .map(|k| json!([{ "At": round(0.1 * f64::from(k)) }]))
        .collect();
    let dragged = edit(
        "space",
        Some(&built["model"]),
        json!([
            { "edit": "workplane", "workplane": 0, "edits": [
                { "edit": "add_point", "name": "flag", "x": 0, "y": 2 },
                { "edit": "constrain", "constraint": { "Fixed": { "point": { "Point": "flag" }, "x": 0, "y": 2 } } }
            ] },
            { "edit": "drag", "handles": [{ "OnWorkplane": { "workplane": 0, "point": { "Point": "flag" } } }],
              "frames": frames }
        ]),
    );
    assert_eq!(dragged["answer"], "edited", "{dragged}");
    let done = &dragged["results"][1];
    assert!(
        (done["frames"].as_array().unwrap().iter()).all(|f| f["reached"] == true),
        "{done}"
    );
    let after = &query(&dragged["model"], json!([{ "query": "describe" }]))[0];
    let want: Vec<f64> = (0..3)
        .map(|k| 1.0_f64.cos() * u[k] + 1.0_f64.sin() * v[k])
        .collect();
    assert!(close(&after["workplanes"][0]["axes"][1], &want), "{after}");
    assert!(
        close(&after["workplanes"][0]["origin"], &[0.0, 0.0, 1.0]),
        "{after}"
    );
}

/// An edit that cannot be made, at any place in the list, makes none of
/// them: the answer says which and why.
#[test]
fn what_cannot_be_made_in_space_makes_nothing() {
    let built = edit("space", None, post());
    let model = &built["model"];
    let wrong = [
        (
            json!({ "edit": "constrain", "constraint": { "LineLength": { "line": "nowhere", "length": 1 } } }),
            "no entity is named \"nowhere\"",
        ),
        (
            json!({ "edit": "constrain", "constraint": { "LineLength": { "line": "floor", "length": 1 } } }),
            "Plane",
        ),
        (
            json!({ "edit": "constrain", "constraint": { "Coincident": [{ "OnWorkplane": { "workplane": 3, "point": { "Point": 0 } } }, { "Point": "spot" }] } }),
            "no workplane 3",
        ),
        (
            json!({ "edit": "add_point", "at": [0, 1] }),
            "invalid length 2",
        ),
        (
            json!({ "edit": "add_spline", "control_points": [[0, 0, 0], [1, 0, 0]] }),
            "four or more",
        ),
        (
            json!({ "edit": "set_value", "constraint": "foot", "value": 2 }),
            "no value to set",
        ),
        (
            json!({ "edit": "set_limits", "constraint": "foot", "min": 1 }),
            "no dimension to limit",
        ),
        (
            json!({ "edit": "set_limits", "constraint": "height", "min": 2, "max": 1 }),
            "the first not above the second",
        ),
        (
            json!({ "edit": "remove_entity", "entity": 17 }),
            "no entity 17",
        ),
        (
            json!({ "edit": "workplane", "workplane": 0, "edits": [] }),
            "no workplane 0",
        ),
        (json!({ "edit": "solve", "seconds": -1 }), "not below 0"),
    ];
    for (bad, said) in wrong {
        let answer = edit(
            "space",
            Some(model),
            json!([{ "edit": "set_value", "constraint": "height", "value": 7 }, bad]),
        );
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        assert_eq!(answer["at"], 1, "{answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
    // In a workplane: what is of the whole is not made there.
    let planed = edit(
        "space",
        Some(model),
        json!([
            { "edit": "add_workplane", "origin": [0, 0, 0], "normal": [0, 0, 1] },
            { "edit": "workplane", "workplane": 0, "edits": [{ "edit": "solve" }] }
        ]),
    );
    assert_eq!(planed["at"], 1, "{planed}");
    assert!(planed["message"]
        .as_str()
        .unwrap()
        .contains("of the whole 3D sketch"));
    // Nor a flip of several, or of a turn, or the sides put back, which a 2D
    // sketch on its own has; a spline is drawn there as in one.
    for alone in [
        json!({ "edit": "flip_all", "constraints": [] }),
        json!({ "edit": "flip_turn", "a": { "Point": 0 }, "b": { "Point": 0 }, "c": { "Point": 0 } }),
        json!({ "edit": "restore_sides", "sides": { "signs": [] } }),
    ] {
        let refused = edit(
            "space",
            Some(model),
            json!([
                { "edit": "add_workplane", "origin": [0, 0, 0], "normal": [0, 0, 1] },
                { "edit": "workplane", "workplane": 0, "edits": [alone] }
            ]),
        );
        let said = refused["message"].as_str().unwrap();
        assert!(said.contains("of a 2D sketch on its own"), "{said}");
    }
    let drawn = edit(
        "space",
        Some(model),
        json!([
            { "edit": "add_workplane", "origin": [0, 0, 0], "normal": [0, 0, 1] },
            { "edit": "workplane", "workplane": 0, "edits": [
                { "edit": "add_spline", "name": "curve", "degree": 2, "points": [[0, 0], [1, 1], [2, 0]] }
            ] }
        ]),
    );
    assert_eq!(
        drawn["results"][1]["results"][0],
        json!({ "entity": "curve" }),
        "{drawn}"
    );
    // A model of another family.
    let crossed = edit("assembly", Some(model), json!([]));
    assert_eq!(crossed["answer"], "error");
    assert!(
        crossed["message"]
            .as_str()
            .unwrap()
            .contains("space family"),
        "{crossed}"
    );
}

/// The post's top dragged up, its height weak: it follows to 8, and the
/// height comes to that; the same request answers the same, to the bit; what
/// is no drag is refused.
#[test]
fn a_space_sketch_is_dragged_by_name() {
    let built = edit("space", None, post());
    let frames: Vec<Value> = (1..=10)
        .map(|k| json!([{ "At": [1.0, 2.0, 5.0 + 0.3 * f64::from(k)] }]))
        .collect();
    let edits = json!([
        { "edit": "set_priority", "constraint": "height", "level": 1 },
        { "edit": "drag", "handles": [{ "LineEnd": "post" }], "frames": frames },
    ]);
    let dragged = edit("space", Some(&built["model"]), edits.clone());
    assert_eq!(dragged["answer"], "edited", "{dragged}");
    let done = &dragged["results"][1];
    let made = done["frames"].as_array().unwrap();
    assert_eq!(made.len(), 10);
    assert!(made.iter().all(|f| f["reached"] == true), "{done}");
    assert_eq!(done["outcome"]["converged"], true, "{done}");
    let height = &query(
        &dragged["model"],
        json!([{ "query": "measure", "constraint": "height" }]),
    )[0];
    assert!((height.as_f64().unwrap() - 8.0).abs() < 1e-6, "{height}");
    // Again: the same, to the bit.
    assert_eq!(edit("space", Some(&built["model"]), edits), dragged);
    for (bad, said) in [
        (
            json!({ "edit": "drag", "handles": [], "frames": [] }),
            "no point",
        ),
        (
            json!({ "edit": "drag", "handles": [{ "LineEnd": "post" }], "frames": [[]] }),
            "0 cursors for 1 handles",
        ),
        (
            json!({ "edit": "drag", "handles": [{ "LineEnd": "post" }],
                    "frames": [[{ "On": { "origin": [0, 0, 0], "direction": [0, 0, 0] } }]] }),
            "no direction",
        ),
    ] {
        let answer = edit("space", Some(&built["model"]), json!([bad]));
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
}

/// The hinged arm driven a turn and a half by its motor, by name; and, the
/// motor off, dragged round by its tip. Each the same again, to the bit.
#[test]
fn an_assembly_is_driven_and_dragged_by_name() {
    let built = edit("assembly", None, hinge());
    // A quarter turn on, then all the way: where the arm is after each.
    let pi = std::f64::consts::PI;
    let drive = json!([{ "edit": "drive", "poses": true, "frames": [
        [{ "constraint": "turn", "value": 0.5 + pi / 2.0 }],
        [{ "constraint": "turn", "value": 3.0 * pi }],
    ] }]);
    let driven = edit("assembly", Some(&built["model"]), drive.clone());
    assert_eq!(driven["answer"], "edited", "{driven}");
    let made = driven["results"][0]["frames"].as_array().unwrap();
    assert!(made.iter().all(|f| f["reached"] == true), "{driven}");
    assert!((made[1]["values"][0].as_f64().unwrap() - 3.0 * pi).abs() < 1e-9);
    // The arm's x axis, turned by the quaternion, is a quarter on from half a
    // radian after the first.
    let arm = (made[0]["poses"].as_array().unwrap().iter())
        .find(|b| b["body"] == "arm")
        .unwrap();
    let q: Vec<f64> = arm["rotation"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_f64().unwrap())
        .collect();
    let x_axis = glam::DQuat::from_xyzw(q[0], q[1], q[2], q[3]) * glam::DVec3::X;
    let at = 0.5 + pi / 2.0;
    assert!(
        (x_axis - glam::DVec3::new(at.cos(), at.sin(), 0.0)).length() < 1e-9,
        "{arm}"
    );
    let described = &query(&driven["model"], json!([{ "query": "describe" }]))[0];
    let turn = (described["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "turn")
        .unwrap();
    assert!((turn["value"].as_f64().unwrap() - 3.0 * std::f64::consts::PI).abs() < 1e-9);
    assert_eq!(edit("assembly", Some(&built["model"]), drive), driven);

    // The motor off, the tip taken round a quarter turn from where it is.
    let frames: Vec<Value> = (1..=12)
        .map(|k| {
            let a = 0.5 + f64::from(k) * std::f64::consts::FRAC_PI_2 / 12.0;
            json!([{ "At": [2.0 * a.cos(), 2.0 * a.sin(), 0.0] }])
        })
        .collect();
    let drag = json!([
        { "edit": "enable", "constraint": "turn", "enabled": false },
        { "edit": "drag", "grips": [{ "body": "arm", "point": [2, 0, 0] }], "frames": frames },
    ]);
    let dragged = edit("assembly", Some(&built["model"]), drag.clone());
    assert_eq!(dragged["answer"], "edited", "{dragged}");
    let made = dragged["results"][1]["frames"].as_array().unwrap();
    assert!(made.iter().all(|f| f["reached"] == true), "{dragged}");
    let hinge_angle = &query(
        &dragged["model"],
        json!([{ "query": "measure", "constraint": "turn" }]),
    )[0];
    let expected = 0.5 + std::f64::consts::FRAC_PI_2;
    assert!(
        (hinge_angle.as_f64().unwrap() - expected).abs() < 1e-6,
        "{hinge_angle}"
    );
    assert_eq!(edit("assembly", Some(&built["model"]), drag), dragged);
    // What drives nothing, or twice.
    for (bad, said) in [
        (
            json!({ "edit": "drive", "frames": [[{ "constraint": "hinge", "value": 1 }]] }),
            "no enforced",
        ),
        (
            json!({ "edit": "drive", "frames": [[{ "constraint": "turn", "value": 1 }, { "constraint": "turn", "value": 2 }]] }),
            "twice",
        ),
        (
            json!({ "edit": "drag", "grips": [], "frames": [] }),
            "no grip",
        ),
    ] {
        let answer = edit("assembly", Some(&built["model"]), json!([bad]));
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
}

/// The hinged arm without its motor: what would define it is a drive of the
/// hinge, by name, offered by `auto_dimensions` and in the advice as an edit
/// that, made as it is, leaves no freedom.
#[test]
fn what_would_define_an_assembly_is_offered_by_name() {
    let built = edit("assembly", None, hinge());
    let free = edit(
        "assembly",
        Some(&built["model"]),
        json!([{ "edit": "remove_constraint", "constraint": "turn" }]),
    );
    let answers = query(
        &free["model"],
        json!([{ "query": "auto_dimensions" }, { "query": "advise" }]),
    );
    let offered = answers[0].as_array().unwrap();
    assert_eq!(offered.len(), 1, "{answers:?}");
    let drive = &offered[0]["Drive"];
    assert_eq!(drive["joint"], "hinge", "{answers:?}");
    assert_eq!(drive["coordinate"], "Angle");
    assert!(
        (drive["value"].as_f64().unwrap() - 0.5).abs() < 1e-9,
        "{drive}"
    );
    let advice = answers[1].as_array().unwrap();
    let fixes = advice[0]["fixes"].as_array().unwrap();
    assert_eq!(fixes[0]["edit"], "constrain", "{advice:?}");
    let mended = edit(
        "assembly",
        Some(&free["model"]),
        Value::Array(fixes.clone()),
    );
    assert_eq!(mended["answer"], "edited", "{mended}");
    let dof = &query(&mended["model"], json!([{ "query": "dof" }]))[0];
    assert_eq!(dof, &json!(0), "{dof}");
}

/// A base held still and an arm on a hinge driven to half a radian: built,
/// solved and asked about by name.
fn hinge() -> Value {
    let frame = json!({ "origin": [0, 0, 0], "rotation": [0, 0, 0, 1] });
    json!([
        { "edit": "add_body", "name": "base" },
        { "edit": "add_body", "name": "arm", "position": [0.1, -0.2, 0.05], "rotation": [0.02, 0, 0.1, 1] },
        { "edit": "ground", "body": "base", "name": "held" },
        { "edit": "constrain", "name": "hinge", "constraint": { "Joint": {
            "body1": "base", "frame1": frame, "body2": "arm", "frame2": frame, "joint": "Revolute" } } },
        { "edit": "constrain", "name": "turn", "constraint": { "Drive": {
            "joint": "hinge", "coordinate": "Angle", "value": 0.5 } } },
        { "edit": "solve" }
    ])
}

#[test]
fn an_assembly_is_built_and_asked_about_by_name() {
    let built = edit("assembly", None, hinge());
    assert_eq!(built["answer"], "edited", "{built}");
    assert_eq!(built["model"]["family"], "assembly");
    let results = built["results"].as_array().unwrap();
    assert_eq!(results[1], json!({ "body": "arm" }));
    assert_eq!(results[2], json!({ "constraint": "held" }));
    assert_eq!(results[5]["outcome"]["converged"], true, "{built}");
    let model = &built["model"];

    let answers = query(
        model,
        json!([
            { "query": "describe" }, { "query": "diagnose" }, { "query": "status" },
            { "query": "measure", "constraint": "turn" }, { "query": "dof" }
        ]),
    );
    let turn = (answers[0]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "turn")
        .unwrap();
    assert_eq!(
        turn["is"],
        json!({ "Drive": { "joint": "hinge", "coordinate": "Angle", "value": 0.5 } })
    );
    let hinge = (answers[0]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "hinge")
        .unwrap();
    assert_eq!(hinge["is"]["Joint"]["body2"], "arm");
    assert_eq!(hinge["is"]["Joint"]["joint"], "Revolute");
    assert_eq!(answers[1]["dof"], 0, "{}", answers[1]);
    assert!(answers[2]["entities"]
        .as_array()
        .unwrap()
        .iter()
        .any(|b| b["body"] == "arm"));
    assert!(
        (answers[3].as_f64().unwrap() - 0.5).abs() < 1e-7,
        "{answers}"
    );
    assert_eq!(answers[4], 0);

    // Driven on to 1.2 by name, it follows; a second drive of the hinge
    // conflicts with the first, and the hinge they drive.
    let on = edit(
        "assembly",
        Some(model),
        json!([{ "edit": "set_value", "constraint": "turn", "value": 1.2 }, { "edit": "solve" }]),
    );
    let turned = &query(
        &on["model"],
        json!([{ "query": "measure", "constraint": "turn" }]),
    )[0];
    assert!((turned.as_f64().unwrap() - 1.2).abs() < 1e-7, "{turned}");
    let twice = edit(
        "assembly",
        Some(model),
        json!([{ "edit": "constrain", "name": "again", "constraint": { "Drive": {
            "joint": "hinge", "coordinate": "Angle", "value": 0.9 } } }]),
    );
    let conflicts = &query(&twice["model"], json!([{ "query": "conflicts" }]))[0];
    assert_eq!(
        conflicts,
        &json!([{ "constraints": ["again", "turn", "hinge"], "suggested": "again" }])
    );

    // The arm taken out takes the hinge and its drive with it, called by
    // name; a compact keeps the names.
    let removed = edit(
        "assembly",
        Some(model),
        json!([{ "edit": "remove_body", "body": "arm" }, { "edit": "compact" }]),
    );
    assert_eq!(
        removed["results"][0]["removed"],
        json!(["hinge", "turn"]),
        "{removed}"
    );
    let after = &query(&removed["model"], json!([{ "query": "describe" }]))[0];
    assert_eq!(after["bodies"].as_array().unwrap().len(), 1);
    assert_eq!(after["bodies"][0]["body"], "base");
    assert_eq!(after["constraints"][0]["constraint"], "held");
}

/// The hinge put into another assembly as a sub-assembly, rigid and
/// flexible, by name; and two bodies made one rigid group.
#[test]
fn a_subassembly_and_a_rigid_group_are_made_by_name() {
    let built = edit("assembly", None, hinge());
    let crank = &built["model"];
    let parent = json!([
        { "edit": "add_body", "name": "ground" },
        { "edit": "ground", "body": "ground" },
        { "edit": "insert", "name": "crank", "assembly": crank,
          "at": { "origin": [0, 3, 0], "rotation": [0, 0, 0, 1] } },
        { "edit": "constrain", "name": "mount", "constraint": { "Lock": {
            "body1": "ground", "body2": "crank/base", "translation": [0, 3, 0],
            "rotation": [0, 0, 0, 1] } } },
        { "edit": "solve" }
    ]);
    let rigid = edit("assembly", None, parent.clone());
    assert_eq!(rigid["answer"], "edited", "{rigid}");
    assert_eq!(
        rigid["results"][2],
        json!({ "subassembly": 0, "bodies": ["crank/base", "crank/arm"] })
    );
    let answers = query(
        &rigid["model"],
        json!([{ "query": "describe" }, { "query": "dof" }]),
    );
    assert_eq!(answers[1], 0, "{answers}");
    assert_eq!(
        answers[0]["subassemblies"],
        json!([{ "name": "crank", "rigid": true, "bodies": ["crank/base", "crank/arm"] }])
    );
    assert_eq!(
        answers[0]["groups"][0]["bodies"],
        json!(["crank/base", "crank/arm"])
    );
    let turn = (answers[0]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "crank/turn")
        .unwrap();
    assert_eq!(turn["state"], "Suppressed");

    // Flexible, its drive is enforced and can be changed from here.
    let mut flexible = parent;
    flexible[2]["rigid"] = false.into();
    let flexible = edit("assembly", None, flexible);
    assert_eq!(flexible["answer"], "edited", "{flexible}");
    let on = edit(
        "assembly",
        Some(&flexible["model"]),
        json!([{ "edit": "set_value", "constraint": "crank/turn", "value": 1.0 }, { "edit": "solve" }]),
    );
    let turned = &query(
        &on["model"],
        json!([{ "query": "measure", "constraint": "crank/turn" }, { "query": "dof" }]),
    );
    assert!((turned[0].as_f64().unwrap() - 1.0).abs() < 1e-7, "{turned}");
    assert_eq!(turned[1], 0);

    // Two loose bodies made one: six freedoms for the two.
    let grouped = edit(
        "assembly",
        None,
        json!([
            { "edit": "add_body", "name": "a" },
            { "edit": "add_body", "name": "b", "position": [1, 0, 0] },
            { "edit": "group", "bodies": ["a", "b"] }
        ]),
    );
    assert_eq!(grouped["results"][2], json!({ "group": 0 }), "{grouped}");
    let dof = &query(&grouped["model"], json!([{ "query": "dof" }]))[0];
    assert_eq!(dof, &json!(6));
    let apart = edit(
        "assembly",
        Some(&grouped["model"]),
        json!([{ "edit": "ungroup", "group": 0 }]),
    );
    let dof = &query(&apart["model"], json!([{ "query": "dof" }]))[0];
    assert_eq!(dof, &json!(12));
    let wrong = edit(
        "assembly",
        Some(&grouped["model"]),
        json!([{ "edit": "insert", "name": "x", "assembly": { "family": "sketch" } }]),
    );
    assert_eq!(wrong["answer"], "error", "{wrong}");
}

/// A disc cam drawn in a 2D sketch, kept as a profile, and a roller on a
/// slide riding it; a belt of the cam's shaft to a pulley: by name (C-18).
#[test]
fn a_cam_and_a_belt_are_made_by_name() {
    let disc = edit(
        "sketch",
        None,
        json!([{ "edit": "add_circle", "name": "disc", "cx": 0.4, "cy": 0, "r": 1.5 }]),
    );
    assert_eq!(disc["answer"], "edited", "{disc}");
    let plain = json!({ "origin": [0, 0, 0], "rotation": [0, 0, 0, 1] });
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let up = json!({ "origin": [0, 0, 0], "rotation": [-half, 0, 0, half] });
    let built = edit(
        "assembly",
        None,
        json!([
            { "edit": "add_body", "name": "base" },
            { "edit": "ground", "body": "base" },
            { "edit": "add_body", "name": "cam" },
            { "edit": "add_body", "name": "follower", "position": [0, 1.7, 0] },
            { "edit": "add_body", "name": "pulley", "position": [4, 0, 0] },
            { "edit": "constrain", "name": "shaft", "constraint": { "Joint": {
                "body1": "base", "frame1": plain, "body2": "cam", "frame2": plain, "joint": "Revolute" } } },
            { "edit": "constrain", "name": "guide", "constraint": { "Joint": {
                "body1": "base", "frame1": up, "body2": "follower", "frame2": up, "joint": "Prismatic" } } },
            { "edit": "constrain", "name": "axle", "constraint": { "Joint": {
                "body1": "base", "frame1": { "origin": [4, 0, 0], "rotation": [0, 0, 0, 1] },
                "body2": "pulley", "frame2": plain, "joint": "Revolute" } } },
            { "edit": "add_profile", "sketch": disc["model"], "entity": "disc" },
            { "edit": "constrain", "name": "ride", "constraint": { "Cam": {
                "body1": "cam", "frame": plain, "profile": 0, "body2": "follower",
                "point": [0, 0, 0], "radius": 0.3 } } },
            { "edit": "constrain", "name": "belt", "constraint": { "Coupling": {
                "joint1": "shaft", "coordinate1": "Angle", "joint2": "axle",
                "coordinate2": "Angle", "ratio": 2, "offset": 0 } } },
            { "edit": "constrain", "name": "turn", "constraint": { "Drive": {
                "joint": "shaft", "coordinate": "Angle", "value": 0.6 } } },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    assert_eq!(built["results"][8], json!({ "profile": 0 }));
    let answers = query(
        &built["model"],
        json!([
            { "query": "dof" },
            { "query": "measure", "constraint": "ride" },
            { "query": "measure", "constraint": "belt" }
        ]),
    );
    assert_eq!(answers[0], 0, "{answers}");
    assert!(
        (answers[1].as_f64().unwrap() - 0.3).abs() < 1e-7,
        "{answers}"
    );
    assert!(answers[2].as_f64().unwrap().abs() < 1e-7, "{answers}");
    let wrong = edit(
        "assembly",
        Some(&built["model"]),
        json!([{ "edit": "add_profile", "sketch": disc["model"], "entity": "nothing" }]),
    );
    assert_eq!(wrong["answer"], "error", "{wrong}");
}

#[test]
fn what_cannot_be_made_in_an_assembly_makes_nothing() {
    let built = edit("assembly", None, hinge());
    let model = &built["model"];
    let wrong = [
        (
            json!({ "edit": "constrain", "constraint": { "Drive": { "joint": "nowhere", "coordinate": "Angle", "value": 1 } } }),
            "no constraint is named \"nowhere\"",
        ),
        (
            json!({ "edit": "constrain", "constraint": { "Drive": { "joint": "held", "coordinate": "Angle", "value": 1 } } }),
            "",
        ),
        (
            json!({ "edit": "constrain", "constraint": { "Distance": { "body1": "arm", "point1": [0, 0, 0], "body2": "ghost", "point2": [0, 0, 0], "distance": 1 } } }),
            "no body is named \"ghost\"",
        ),
        (
            json!({ "edit": "add_body", "rotation": [0, 0, 0, 0] }),
            "no length",
        ),
        (
            json!({ "edit": "place", "body": 9, "position": [0, 0, 0] }),
            "no body 9",
        ),
        (
            json!({ "edit": "set_value", "constraint": "hinge", "value": 1 }),
            "no value to set",
        ),
        (
            json!({ "edit": "constrain", "constraint": 3 }),
            "an object of one kind",
        ),
    ];
    for (bad, said) in wrong {
        let answer = edit(
            "assembly",
            Some(model),
            json!([{ "edit": "set_value", "constraint": "turn", "value": 0.7 }, bad]),
        );
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        assert_eq!(answer["at"], 1, "{answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
}

/// Edits and queries of every kind, of a 3D sketch and of an assembly, with
/// names and numbers right and wrong, numbers of every size, in random
/// order: every answer is JSON, and none panics.
#[test]
fn no_request_of_space_or_assembly_panics() {
    let mut seed = 17u64;
    let mut next = move |n: u64| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed % n
    };
    let names = ["a", "b", "c", "", "nowhere"];
    let mut answered = [0usize; 4];
    for round in 0..80 {
        let family = if round % 2 == 0 { "space" } else { "assembly" };
        let mut model: Option<Value> = None;
        for _ in 0..25 {
            let mut pick = |n: u64| next(n);
            let r: Value = if pick(2) == 0 {
                names[pick(5) as usize].into()
            } else {
                (pick(8) as i64 - 1).into()
            };
            let x: Value =
                [json!(0.5), json!(-3), json!(1e300), json!(7), json!(0)][pick(5) as usize].clone();
            let name: Value = names[pick(5) as usize].into();
            let v3 = json!([x, 1, 0]);
            let (edits, queries) = if family == "space" {
                let point = [
                    json!({ "Point": r }),
                    json!({ "LineEnd": r }),
                    json!({ "SphereCenter": r }),
                    json!({ "OnWorkplane": { "workplane": pick(3), "point": { "LineStart": r } } }),
                ][pick(4) as usize]
                    .clone();
                let by = [
                    json!({ "Mirror": r }),
                    json!({ "Move": { "from": point, "to": { "Point": r }, "times": x } }),
                    json!({ "Turn": { "axis": r, "angle_rad": x } }),
                ][pick(3) as usize]
                    .clone();
                let edits = vec![
                    json!({ "edit": "add_point", "at": v3, "name": name }),
                    json!({ "edit": "add_line", "from": [0, 0, 0], "to": v3, "name": name }),
                    json!({ "edit": "add_plane", "through": v3, "normal": [0, x, 1], "name": name }),
                    json!({ "edit": "add_sphere", "center": v3, "r": x, "name": name }),
                    json!({ "edit": "add_circle", "center": v3, "r": x, "normal": [x, 0, 0], "name": name }),
                    json!({ "edit": "add_spline", "control_points": [v3, [0, 0, 0], [1, 1, 1], [2, 0, x]] }),
                    json!({ "edit": "add_workplane", "origin": v3, "normal": [0, 0, x] }),
                    json!({ "edit": "workplane", "workplane": pick(3), "edits": [
                        { "edit": "add_line", "x1": 0, "y1": 0, "x2": x, "y2": 1, "name": name },
                        { "edit": "remove_entity", "entity": r }
                    ] }),
                    json!({ "edit": "constrain", "constraint": { "LineLength": { "line": r, "length": x } }, "name": name }),
                    json!({ "edit": "constrain", "constraint": { "PointDistance": { "p1": point, "p2": { "Point": r }, "distance": x } } }),
                    json!({ "edit": "constrain", "constraint": { "PointOnPlane": { "point": point, "plane": r } } }),
                    json!({ "edit": "remove_entity", "entity": r }),
                    json!({ "edit": "remove_constraint", "constraint": r }),
                    json!({ "edit": "set_value", "constraint": r, "value": x }),
                    json!({ "edit": "enable", "constraint": r, "enabled": false }),
                    json!({ "edit": "fix", "entity": r }),
                    json!({ "edit": "name_entity", "entity": r, "name": name }),
                    json!({ "edit": "solve" }),
                    json!({ "edit": "take_alternative", "index": 0, "tries": 4 }),
                    json!({ "edit": "infer" }),
                    json!({ "edit": "flip", "constraint": r }),
                    json!({ "edit": "compact" }),
                    json!({ "edit": "set_priority", "constraint": r, "level": pick(3) }),
                    json!({ "edit": "set_limits", "constraint": r, "min": x, "max": 9 }),
                    json!({ "edit": "add_variable", "value": x, "name": name }),
                    json!({ "edit": "set_expression", "constraint": r, "expression": { "Variable": r } }),
                    json!({ "edit": "add_copy", "of": r, "by": by }),
                    json!({ "edit": "drag", "handles": [point], "budget": pick(3), "frames": [
                        [{ "At": v3 }],
                        [{ "On": { "origin": v3, "direction": [0, x, 1] } }],
                    ] }),
                ];
                let queries = vec![
                    json!({ "query": "describe" }),
                    json!({ "query": "diagnose" }),
                    json!({ "query": "status" }),
                    json!({ "query": "conflicts" }),
                    json!({ "query": "advise" }),
                    json!({ "query": "freedoms" }),
                    json!({ "query": "derivatives" }),
                    json!({ "query": "alternatives", "count": 2, "tries": 4 }),
                    json!({ "query": "infer" }),
                    json!({ "query": "measure", "constraint": r }),
                    json!({ "query": "measure", "constraint": { "workplane": pick(2), "constraint": r } }),
                    json!({ "query": "would_add", "constraint": { "LineLength": { "line": r, "length": 1 } } }),
                    json!({ "query": "sensitivities", "of": { "PointDistance": { "p1": point, "p2": { "Point": r }, "distance": 1 } } }),
                    json!({ "query": "auto_dimensions", "datum": point }),
                ];
                (edits, queries)
            } else {
                let frame = json!({ "origin": v3, "rotation": [0, 0, x, 1] });
                let edits = vec![
                    json!({ "edit": "add_body", "position": v3, "name": name }),
                    json!({ "edit": "add_body", "rotation": [x, 0, 0, 1] }),
                    json!({ "edit": "place", "body": r, "position": v3 }),
                    json!({ "edit": "ground", "body": r, "name": name }),
                    json!({ "edit": "constrain", "name": name, "constraint": { "Joint": {
                        "body1": r, "frame1": frame, "body2": names[pick(5) as usize], "frame2": frame, "joint": "Revolute" } } }),
                    json!({ "edit": "constrain", "constraint": { "Drive": { "joint": r, "coordinate": "Angle", "value": x } } }),
                    json!({ "edit": "constrain", "constraint": { "Distance": {
                        "body1": r, "point1": v3, "body2": pick(4), "point2": [0, 0, 0], "distance": x } } }),
                    json!({ "edit": "remove_body", "body": r }),
                    json!({ "edit": "remove_constraint", "constraint": r }),
                    json!({ "edit": "set_value", "constraint": r, "value": x }),
                    json!({ "edit": "name_body", "body": r, "name": name }),
                    json!({ "edit": "solve" }),
                    json!({ "edit": "take_alternative", "index": 0, "tries": 4 }),
                    json!({ "edit": "compact" }),
                    json!({ "edit": "drive", "poses": true, "frames": [[{ "constraint": r, "value": x }], []] }),
                    json!({ "edit": "drag", "grips": [{ "body": r, "point": v3 }], "frames": [
                        [{ "At": v3 }],
                        [{ "On": { "origin": v3, "direction": [x, 0, 1] } }],
                    ] }),
                ];
                let queries = vec![
                    json!({ "query": "describe" }),
                    json!({ "query": "diagnose" }),
                    json!({ "query": "status" }),
                    json!({ "query": "conflicts" }),
                    json!({ "query": "advise" }),
                    json!({ "query": "freedoms" }),
                    json!({ "query": "derivatives" }),
                    json!({ "query": "alternatives", "count": 2, "tries": 4 }),
                    json!({ "query": "auto_dimensions" }),
                    json!({ "query": "measure", "constraint": r }),
                    json!({ "query": "would_add", "constraint": { "Drive": { "joint": r, "coordinate": "Angle", "value": 1 } } }),
                    json!({ "query": "sensitivities", "of": { "Distance": {
                        "body1": r, "point1": v3, "body2": 0, "point2": [0, 0, 0], "distance": 1 } } }),
                ];
                (edits, queries)
            };
            let one = edits[pick(edits.len() as u64) as usize].clone();
            let asked = query_or_edit(family, model.as_ref(), one);
            let k = if family == "space" { 0 } else { 2 };
            if asked["answer"] == "edited" {
                model = Some(asked["model"].clone());
                answered[k] += 1;
            }
            if let Some(m) = &model {
                let q = queries[pick(queries.len() as u64) as usize].clone();
                let answer = ask(json!({ "request": "query", "model": m, "queries": [q] }));
                answered[k + 1] += usize::from(answer["answer"] == "queried");
            }
        }
    }
    eprintln!("answered (space edits, queries; assembly edits, queries): {answered:?}");
    assert!(answered.iter().all(|&n| n > 200), "{answered:?}");
}

fn query_or_edit(family: &str, model: Option<&Value>, one: Value) -> Value {
    edit(family, model, json!([one]))
}

/// Advice by name, of a 3D sketch and of an assembly: a conflict with its
/// cause and its fixes, each an edit that, made as it is, mends it (one of a
/// workplane's dimension inside a `workplane` edit); a body that can still
/// turn, named.
#[test]
fn advice_of_space_and_assembly_is_edits_that_mend() {
    let built = edit(
        "space",
        None,
        json!([
            { "edit": "add_workplane", "origin": [0, 0, 5], "normal": [0, 0, 1], "x_axis": [1, 0, 0] },
            { "edit": "workplane", "workplane": 0, "edits": [
                { "edit": "add_line", "name": "beam", "x1": 0, "y1": 0, "x2": 3.2, "y2": 0.1 },
                { "edit": "constrain", "constraint": { "Fixed": { "point": { "LineStart": "beam" }, "x": 0, "y": 0 } } },
                { "edit": "constrain", "constraint": { "Horizontal": "beam" } },
                { "edit": "constrain", "name": "span", "constraint": { "LineLength": { "line": "beam", "length": 3 } } }
            ] },
            { "edit": "constrain", "name": "reach", "constraint": { "PointDistance": {
                "p1": { "OnWorkplane": { "workplane": 0, "point": { "LineStart": "beam" } } },
                "p2": { "OnWorkplane": { "workplane": 0, "point": { "LineEnd": "beam" } } },
                "distance": 4 } } }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    let model = &built["model"];
    let advice = &query(model, json!([{ "query": "advise" }]))[0];
    let conflict = &advice[0];
    let span = json!({ "workplane": 0, "constraint": "span" });
    // Newest first: the workplane's constraints come after the 3D ones.
    assert_eq!(
        conflict["problem"]["conflict"],
        json!([span, "reach"]),
        "{advice}"
    );
    let fixes = conflict["fixes"].as_array().unwrap();
    assert!(
        fixes.contains(&json!({ "edit": "workplane", "workplane": 0, "edits": [
        { "edit": "remove_constraint", "constraint": "span" }
    ] })),
        "{advice}"
    );
    assert!(conflict["cause"]
        .as_array()
        .unwrap()
        .iter()
        .any(|c| c["constraint"] == span && c["asks"] == 3.0));
    for fix in fixes {
        let mended = edit("space", Some(model), json!([fix, { "edit": "solve" }]));
        assert_eq!(mended["answer"], "edited", "{fix}: {mended}");
        let left = &query(&mended["model"], json!([{ "query": "conflicts" }]))[0];
        assert_eq!(left, &json!([]), "{fix}");
    }

    let twice = edit(
        "assembly",
        None,
        json!([
            { "edit": "add_body", "name": "base" },
            { "edit": "add_body", "name": "arm", "position": [0.1, -0.2, 0.05] },
            { "edit": "ground", "body": "base" },
            { "edit": "constrain", "name": "hinge", "constraint": { "Joint": {
                "body1": "base", "frame1": { "origin": [0, 0, 0], "rotation": [0, 0, 0, 1] },
                "body2": "arm", "frame2": { "origin": [0, 0, 0], "rotation": [0, 0, 0, 1] },
                "joint": "Revolute" } } }
        ]),
    );
    let free = &query(&twice["model"], json!([{ "query": "advise" }]))[0];
    let drive = json!({ "edit": "constrain", "constraint": { "Drive": {
        "joint": "hinge", "coordinate": "Angle", "value": 0.0 } } });
    assert_eq!(
        free,
        &json!([{ "problem": { "under_defined": { "dof": 1, "bodies": ["arm"] } }, "fixes": [drive] }])
    );
    let driven = edit(
        "assembly",
        Some(&twice["model"]),
        json!([
            { "edit": "constrain", "name": "turn", "constraint": { "Drive": { "joint": "hinge", "coordinate": "Angle", "value": 0.5 } } },
            { "edit": "constrain", "name": "again", "constraint": { "Drive": { "joint": "hinge", "coordinate": "Angle", "value": 0.9 } } }
        ]),
    );
    let advice = &query(&driven["model"], json!([{ "query": "advise" }]))[0];
    assert_eq!(
        advice[0]["problem"],
        json!({ "conflict": ["again", "turn", "hinge"] })
    );
    let first = &advice[0]["fixes"][0];
    assert_eq!(first["edit"], "set_value");
    assert_eq!(first["constraint"], "again");
    assert!(
        (first["value"].as_f64().unwrap() - 0.5).abs() < 1e-9,
        "{advice}"
    );
    for fix in advice[0]["fixes"].as_array().unwrap() {
        let mended = edit(
            "assembly",
            Some(&driven["model"]),
            json!([fix, { "edit": "solve" }]),
        );
        assert_eq!(mended["answer"], "edited", "{fix}: {mended}");
        assert_eq!(
            mended["results"][1]["outcome"]["converged"], true,
            "{fix}: {mended}"
        );
    }
}

/// The derivatives, by name: the post's top goes up with its height, the
/// beam's end on the workplane along with its span (a dimension of the
/// workplane's, called as one); the driven arm turns about its own z with its
/// drive, one for one.
#[test]
fn derivatives_of_space_and_assembly_by_name() {
    // One rate per dimension, as (name, slope).
    let rates = |v: &Value| -> Vec<(Value, f64)> {
        (v.as_array().expect("determined").iter())
            .map(|r| (r["constraint"].clone(), r["slope"].as_f64().unwrap()))
            .filter(|(_, s)| s.abs() > 1e-9)
            .collect()
    };
    let one = |v: &Value, name: Value| {
        let r = rates(v);
        assert_eq!(r.len(), 1, "{v}");
        assert_eq!(r[0].0, name, "{v}");
        assert!((r[0].1 - 1.0).abs() < 1e-9, "{v}");
    };
    let built = edit("space", None, post());
    let d = &query(&built["model"], json!([{ "query": "derivatives" }]))[0];
    let of = |d: &Value, name: &Value| {
        (d.as_array().unwrap().iter())
            .find(|e| &e["entity"] == name)
            .unwrap_or_else(|| panic!("{name}: {d}"))["params"]
            .clone()
    };
    let post_params = of(d, &json!("post"));
    one(&post_params[5], json!("height"));
    assert_eq!(of(d, &json!("floor")), json!([[], [], [], []]), "held");

    let mut edits = post().as_array().unwrap().clone();
    edits.truncate(7);
    edits.extend(
        json!([
            { "edit": "add_workplane", "origin": [0, 0, 5], "normal": [0, 0, 1], "x_axis": [1, 0, 0] },
            { "edit": "workplane", "workplane": 0, "edits": [
                { "edit": "add_line", "name": "beam", "x1": 1.2, "y1": 1.9, "x2": 4, "y2": 2.3 },
                { "edit": "constrain", "constraint": { "Horizontal": "beam" } },
                { "edit": "constrain", "name": "span", "constraint": { "LineLength": { "line": "beam", "length": 3 } } }
            ] },
            { "edit": "constrain", "constraint": { "Coincident": [
                { "LineEnd": "post" },
                { "OnWorkplane": { "workplane": 0, "point": { "LineStart": "beam" } } }
            ] } },
            { "edit": "solve" }
        ])
        .as_array()
        .unwrap()
        .iter()
        .cloned(),
    );
    let planed = edit("space", None, Value::Array(edits));
    let d = &query(&planed["model"], json!([{ "query": "derivatives" }]))[0];
    let beam = of(d, &json!({ "workplane": 0, "entity": "beam" }));
    one(&beam[2], json!({ "workplane": 0, "constraint": "span" }));

    let hinged = edit("assembly", None, hinge());
    let d = &query(&hinged["model"], json!([{ "query": "derivatives" }]))[0];
    let arm = (d.as_array().unwrap().iter())
        .find(|b| b["body"] == "arm")
        .unwrap();
    one(&arm["turn"][2], json!("turn"));
    let base = (d.as_array().unwrap().iter())
        .find(|b| b["body"] == "base")
        .unwrap();
    assert_eq!(base["move"], json!([[], [], []]), "held");
}

/// Other solutions, by name: a point at given distances from a held
/// triangle's corners, mirrored through its plane; the other way a four-bar
/// goes together. Each taken, the model is there.
#[test]
fn alternatives_of_space_and_assembly_are_taken_by_name() {
    let built = edit(
        "space",
        None,
        json!([
            { "edit": "add_point", "name": "a", "at": [0, 0, 0] },
            { "edit": "add_point", "name": "b", "at": [4, 0, 0] },
            { "edit": "add_point", "name": "c", "at": [0, 3, 0] },
            { "edit": "fix", "entity": "a" }, { "edit": "fix", "entity": "b" }, { "edit": "fix", "entity": "c" },
            { "edit": "add_point", "name": "apex", "at": [1.2, 0.9, 2.1] },
            { "edit": "constrain", "constraint": { "PointDistance": { "p1": { "Point": "a" }, "p2": { "Point": "apex" }, "distance": 3 } } },
            { "edit": "constrain", "constraint": { "PointDistance": { "p1": { "Point": "b" }, "p2": { "Point": "apex" }, "distance": 4 } } },
            { "edit": "constrain", "constraint": { "PointDistance": { "p1": { "Point": "c" }, "p2": { "Point": "apex" }, "distance": 3.5 } } },
            { "edit": "solve" }
        ]),
    );
    let model = &built["model"];
    let found = &query(model, json!([{ "query": "alternatives" }]))[0];
    assert_eq!(found.as_array().unwrap().len(), 1, "{found}");
    let apex = |entities: &Value| {
        (entities.as_array().unwrap().iter())
            .find(|e| e["entity"] == "apex")
            .unwrap()["params"][2]
            .as_f64()
            .unwrap()
    };
    let mirrored = apex(&found[0]["entities"]);
    let taken = edit(
        "space",
        Some(model),
        json!([{ "edit": "take_alternative", "index": 0 }]),
    );
    let described = &query(&taken["model"], json!([{ "query": "describe" }]))[0];
    let z = apex(&described["entities"]);
    assert!((z - mirrored).abs() < 1e-12 && z < -1.0, "{z} {mirrored}");

    let at = |x: f64| json!({ "origin": [x, 0, 0], "rotation": [0, 0, 0, 1] });
    let hinge = |name: &str, a: &str, xa: f64, b: &str, xb: f64| {
        json!({ "edit": "constrain", "name": name, "constraint": { "Joint": {
            "body1": a, "frame1": at(xa), "body2": b, "frame2": at(xb), "joint": "Revolute" } } })
    };
    let z = |angle: f64| json!([0, 0, (angle / 2.0f64).sin(), (angle / 2.0f64).cos()]);
    let four = edit(
        "assembly",
        None,
        json!([
            { "edit": "add_body", "name": "base" },
            { "edit": "add_body", "name": "crank", "rotation": z(0.9) },
            { "edit": "add_body", "name": "coupler", "position": [0.62, 0.78, 0], "rotation": z(0.3) },
            { "edit": "add_body", "name": "rocker", "position": [4, 0, 0], "rotation": z(2.0) },
            { "edit": "ground", "body": "base" },
            hinge("shaft", "base", 0.0, "crank", 0.0),
            hinge("pin", "crank", 1.0, "coupler", 0.0),
            hinge("elbow", "coupler", 3.5, "rocker", 2.0),
            hinge("pivot", "rocker", 0.0, "base", 4.0),
            { "edit": "constrain", "constraint": { "Drive": { "joint": "shaft", "coordinate": "Angle", "value": 0.9 } } },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(four["answer"], "edited", "{four}");
    let model = &four["model"];
    let found = &query(model, json!([{ "query": "alternatives" }]))[0];
    assert_eq!(found.as_array().unwrap().len(), 1, "{found}");
    let rocker = |bodies: &Value| {
        (bodies.as_array().unwrap().iter())
            .find(|b| b["body"] == "rocker")
            .unwrap()["rotation"]
            .clone()
    };
    let other = rocker(&found[0]["bodies"]);
    let taken = edit(
        "assembly",
        Some(model),
        json!([{ "edit": "take_alternative", "index": 0 }]),
    );
    let described = &query(&taken["model"], json!([{ "query": "describe" }]))[0];
    assert_eq!(rocker(&described["bodies"]), other);
    let before = &query(model, json!([{ "query": "describe" }]))[0];
    assert_ne!(rocker(&before["bodies"]), other);
    let none = edit(
        "assembly",
        Some(model),
        json!([{ "edit": "take_alternative", "index": 3 }]),
    );
    assert!(
        none["message"]
            .as_str()
            .unwrap()
            .contains("no alternative 3"),
        "{none}"
    );
}

/// A corner of three edges drawn roughly in space: the query `infer` names
/// what it nearly is (the edges' starts in one place, each edge along its
/// axis), the edit `infer` adds it, and it solves so.
#[test]
fn a_rough_corner_in_space_is_made_what_it_nearly_is() {
    let rough = edit(
        "space",
        None,
        json!([
            { "edit": "add_line", "name": "x", "from": [0, 0, 0], "to": [3, 0.02, -0.01] },
            { "edit": "add_line", "name": "y", "from": [0.01, -0.01, 0], "to": [0.02, 2, 0.01] },
            { "edit": "add_line", "name": "z", "from": [-0.01, 0, 0.01], "to": [0, -0.02, 4] }
        ]),
    );
    let model = &rough["model"];
    let offered = &query(model, json!([{ "query": "infer" }]))[0];
    let is: Vec<&Value> = (offered.as_array().unwrap().iter())
        .map(|i| &i["constraint"])
        .collect();
    assert!(
        is.iter()
            .any(|c| c["Coincident"].as_array().is_some_and(|p| {
                p.contains(&json!({ "LineStart": "x" })) && p.contains(&json!({ "LineStart": "y" }))
            })),
        "{offered}"
    );
    assert!(
        is.contains(
            &&json!({ "LineParallelToDir": { "line": "z", "dx": 0.0, "dy": 0.0, "dz": 1.0 } })
        ),
        "{offered}"
    );
    let made = edit(
        "space",
        Some(model),
        json!([{ "edit": "infer" }, { "edit": "solve" }]),
    );
    assert_eq!(made["answer"], "edited", "{made}");
    let added = made["results"][0]["added"].as_array().unwrap();
    assert_eq!(added.len(), offered.as_array().unwrap().len());
    assert_eq!(made["results"][1]["outcome"]["converged"], true, "{made}");
    let bad = edit(
        "space",
        Some(model),
        json!([{ "edit": "infer", "tolerances": { "angle_rad": -1, "length": 0.01 } }]),
    );
    assert!(
        bad["message"].as_str().unwrap().contains("not negative"),
        "{bad}"
    );
}

/// A body put in twice as large as it is drawn (issue #7): a shaft drawn 0.5
/// across laid on the floor by a tangent mate lies with its axis 1 above it;
/// a description gives its scale; a scale of nothing is refused.
#[test]
fn a_scaled_body_lies_as_large_as_it_is() {
    let built = edit(
        "assembly",
        None,
        json!([
            { "edit": "add_body", "name": "floor" },
            { "edit": "add_body", "name": "shaft", "position": [0.2, 0.1, 2.0], "scale": 2 },
            { "edit": "ground", "body": "floor" },
            { "edit": "constrain", "constraint": { "Mate": {
                "body1": "floor", "face1": { "Plane": { "origin": [0, 0, 0], "normal": [0, 0, 1] } },
                "body2": "shaft", "face2": { "Cylinder": { "origin": [0, 0, 0], "axis": [1, 0, 0], "radius": 0.5 } },
                "relation": { "Touch": { "gap": 0 } }, "flipped": false } } },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    let described = &query(&built["model"], json!([{ "query": "describe" }]))[0];
    let shaft = &described["bodies"][1];
    assert_eq!(shaft["scale"], 2.0, "{shaft}");
    assert!(
        (shaft["position"][2].as_f64().unwrap() - 1.0).abs() < 1e-7,
        "{shaft}"
    );
    assert!(described["bodies"][0].get("scale").is_none());
    let wrong = edit(
        "assembly",
        Some(&built["model"]),
        json!([{ "edit": "scale", "body": "shaft", "scale": 0 }]),
    );
    assert_eq!(wrong["answer"], "error", "{wrong}");
    assert!(wrong["message"]
        .as_str()
        .unwrap()
        .contains("0 times as large"));
}

/// What a model comes to (`evaluate`) and its variants solved on copies
/// (`variants`), in every family (C-32): the post, the hinge and a bar.
#[test]
fn every_family_is_evaluated_and_varied() {
    // A 3D post: fully defined; 6 and 7 high.
    let post = edit("space", None, post());
    let model = &post["model"];
    let answers = query(
        model,
        json!([
            { "query": "evaluate" },
            { "query": "variants", "geometry": true, "variants": [
                [{ "constraint": "height", "value": 6 }],
                [{ "constraint": "height", "value": 7 }]
            ] }
        ]),
    );
    let judged = &answers[0];
    assert_eq!(judged["family"], "space");
    assert_eq!(judged["converged"], true, "{judged}");
    assert_eq!(judged["fully_defined"], true, "{judged}");
    for (variant, high) in answers[1].as_array().unwrap().iter().zip([6.0, 7.0]) {
        assert_eq!(variant["outcome"]["converged"], true, "{variant}");
        let line = (variant["entities"].as_array().unwrap().iter())
            .find(|e| e["entity"] == "post")
            .unwrap();
        assert!(
            (line["params"][5].as_f64().unwrap() - high).abs() < 1e-7,
            "{line}"
        );
    }
    // The model as it was.
    let after = &query(
        model,
        json!([{ "query": "measure", "constraint": "height" }]),
    )[0];
    assert!((after.as_f64().unwrap() - 5.0).abs() < 1e-7);

    // The hinge, turned to 1 and 2.
    let hinge = edit("assembly", None, hinge());
    let answers = query(
        &hinge["model"],
        json!([
            { "query": "evaluate" },
            { "query": "variants", "geometry": true, "variants": [
                [{ "constraint": "turn", "value": 1 }],
                [{ "constraint": "turn", "value": 2 }]
            ] },
            { "query": "variants", "variants": [[{ "constraint": "turn", "value": 1 }]] }
        ]),
    );
    assert_eq!(answers[0]["family"], "assembly");
    assert_eq!(answers[0]["fully_defined"], true, "{}", answers[0]);
    for (variant, angle) in answers[1].as_array().unwrap().iter().zip([1.0_f64, 2.0]) {
        assert_eq!(variant["outcome"]["converged"], true, "{variant}");
        let arm = &variant["bodies"][1];
        assert_eq!(arm["body"], "arm");
        // A turn about z by the angle: (0, 0, sin(a/2), cos(a/2)).
        let w = arm["rotation"][3].as_f64().unwrap();
        assert!((2.0 * w.acos() - angle).abs() < 1e-7, "{arm}");
    }
    assert!(answers[2][0].get("bodies").is_none());

    // A bar 4 long, against itself: every name matched, nothing apart.
    let bar = edit(
        "sketch",
        None,
        json!([
            { "edit": "add_line", "name": "bar", "x1": 0, "y1": 0, "x2": 4, "y2": 0.2 },
            { "edit": "constrain", "constraint": { "Fixed": { "point": { "LineStart": "bar" }, "x": 0, "y": 0 } } },
            { "edit": "constrain", "constraint": { "Horizontal": "bar" } },
            { "edit": "constrain", "name": "width", "constraint": { "LineLength": { "line": "bar", "length": 4 } } },
            { "edit": "solve" }
        ]),
    );
    let model = &bar["model"];
    let answers = query(
        model,
        json!([
            { "query": "evaluate", "reference": model },
            { "query": "variants", "geometry": true, "variants": [[{ "constraint": "width", "value": 9 }]] }
        ]),
    );
    let judged = &answers[0];
    assert_eq!(judged["fully_defined"], true, "{judged}");
    assert_eq!(judged["reference"]["matched"], 1, "{judged}");
    assert!(
        judged["reference"]["worst"].as_f64().unwrap() < 1e-9,
        "{judged}"
    );
    let bar = &answers[1][0]["entities"][0];
    assert!(close(&bar["params"], &[0.0, 0.0, 9.0, 0.0]), "{bar}");

    // What is not a dimension, or not a number, is refused.
    for (model, bad, said) in [
        (
            model,
            json!([[{ "constraint": 1, "value": 2 }]]),
            "no value to give",
        ),
        (
            &post["model"],
            json!([[{ "constraint": "upright", "value": 2 }]]),
            "no value to give",
        ),
        (
            &hinge["model"],
            json!([[{ "constraint": "hinge", "value": 2 }]]),
            "no value to give",
        ),
        (
            model,
            json!([[{ "constraint": "width", "value": "x" }]]),
            "invalid type",
        ),
    ] {
        let queries = json!([{ "query": "variants", "variants": bad }]);
        let answer = ask(json!({ "request": "query", "model": model, "queries": queries }));
        assert_eq!(answer["answer"], "error", "{answer}");
        assert!(
            answer["message"].as_str().unwrap().contains(said),
            "{answer}"
        );
    }
}

/// The angle of a cone's axis and a control point of a spline, by name
/// (C-75): put in, solved, and written back as they were put in.
#[test]
fn an_axis_angle_and_a_control_point_are_named() {
    let built = edit(
        "space",
        None,
        json!([
            { "edit": "add_cone", "name": "cone", "apex": [0, 0, 0], "axis": [0.1, 0.2, 1], "angle": 0.5 },
            { "edit": "fix", "entity": "cone" },
            { "edit": "add_spline", "name": "s", "control_points": [[0, 0, 0], [1, 2, 0], [3, -1, 1], [4, 1, 0]] },
            { "edit": "constrain", "name": "held",
              "constraint": { "Fixed": { "point": { "Control": { "spline": "s", "index": 1 } }, "x": 1.5, "y": 2.5, "z": 0.5 } } },
            { "edit": "add_cylinder", "name": "shaft", "through": [0, 0, 0], "axis": [0, 0.3, 1], "r": 1 },
            { "edit": "constrain", "name": "tilt",
              "constraint": { "AxisAngle": { "shape": "shaft", "dx": 0, "dy": 0, "dz": 1, "angle_rad": 0.2 } } },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    let results = built["results"].as_array().unwrap();
    assert_eq!(
        results.last().unwrap()["outcome"]["converged"],
        true,
        "{built}"
    );
    let answers = query(&built["model"], json!([{ "query": "describe" }]));
    let of = |name: &str| {
        (answers[0]["constraints"].as_array().unwrap().iter())
            .find(|c| c["constraint"] == name)
            .unwrap()
            .clone()
    };
    assert_eq!(
        of("held")["is"],
        json!({ "Fixed": { "point": { "Control": { "spline": "s", "index": 1 } }, "x": 1.5, "y": 2.5, "z": 0.5 } })
    );
    assert_eq!(of("tilt")["is"]["AxisAngle"]["shape"], "shaft");
    assert!(
        (of("tilt")["value"].as_f64().unwrap() - 0.2).abs() < 1e-12,
        "{}",
        of("tilt")
    );
}
