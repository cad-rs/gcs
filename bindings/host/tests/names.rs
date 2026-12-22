//! What was left of the protocol by name (C-61): a workplane called by its
//! name wherever it is taken and in every answer, the name written with the
//! model and read back; and an outline offset with its corners
//! (`add_offset`), each piece's offset and constraint by name.

use gcs_host::request;
use serde_json::{json, Value};

fn ask(mut asked: Value) -> Value {
    asked["format"] = "gcs".into();
    asked["version"] = 1.into();
    serde_json::from_str(&request(&asked.to_string())).expect("an answer is JSON")
}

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

fn near(v: &Value, want: f64) -> bool {
    (v.as_f64().unwrap() - want).abs() < 1e-9
}

/// A deck 2 above the floor, named, with a post standing on it from the
/// floor: its foot a point of the deck's sketch, by the deck's name.
fn deck() -> Value {
    let built = edit(
        "space",
        None,
        json!([
            { "edit": "add_workplane", "name": "deck", "origin": [0, 0, 2], "normal": [0, 0, 1], "x_axis": [1, 0, 0] },
            { "edit": "workplane", "workplane": "deck", "edits": [
                { "edit": "add_point", "name": "foot", "x": 1, "y": 1 },
                { "edit": "constrain", "name": "spot",
                  "constraint": { "Fixed": { "point": { "Point": "foot" }, "x": 1, "y": 1 } } }
            ] },
            { "edit": "add_line", "name": "post", "from": [1.2, 0.9, 2.1], "to": [1.5, 1.2, 5] },
            { "edit": "constrain", "name": "on deck", "constraint": { "Coincident": [
                { "LineStart": "post" },
                { "OnWorkplane": { "workplane": "deck", "point": { "Point": "foot" } } }
            ] } },
            { "edit": "constrain", "constraint": { "LineLength": { "line": "post", "length": 3 } } },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    assert_eq!(built["results"][0], json!({ "workplane": "deck" }));
    built["model"].clone()
}

#[test]
fn a_workplane_is_called_by_its_name_wherever_it_is_taken() {
    let model = deck();
    // Written with the model and read back.
    assert_eq!(model["sketch"]["workplanes"][0]["name"], "deck");
    let answers = query(
        &model,
        json!([
            { "query": "describe" },
            { "query": "status" },
            { "query": "measure", "constraint": { "workplane": "deck", "constraint": "spot" } }
        ]),
    );
    let described = &answers[0];
    assert_eq!(described["workplanes"][0]["workplane"], "deck");
    assert_eq!(
        described["constraints"][0]["is"]["Coincident"][1],
        json!({ "OnWorkplane": { "workplane": "deck", "point": { "Point": "foot" } } })
    );
    let held = (answers[1]["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"].get("workplane").is_some())
        .expect("the deck's own constraint");
    assert_eq!(
        held["constraint"],
        json!({ "workplane": "deck", "constraint": "spot" })
    );
    // The foot is held: no value to measure.
    assert_eq!(answers[2], Value::Null);

    // Renamed, let move by name, and a name another has is refused.
    let renamed = edit(
        "space",
        Some(&model),
        json!([
            { "edit": "name_workplane", "workplane": "deck", "name": "landing" },
            { "edit": "free_workplane", "workplane": "landing", "name": "landing frame" }
        ]),
    );
    assert_eq!(renamed["answer"], "edited", "{renamed}");
    assert_eq!(renamed["results"][1], json!({ "entity": "landing frame" }));
    let again = query(&renamed["model"], json!([{ "query": "describe" }]));
    assert_eq!(again[0]["workplanes"][0]["workplane"], "landing");
    assert_eq!(again[0]["workplanes"][0]["frame"], "landing frame");
    for (bad, said) in [
        (
            json!([{ "edit": "add_workplane", "name": "deck", "origin": [0, 0, 0], "normal": [0, 0, 1] }]),
            "workplane 0 is",
        ),
        (
            json!([{ "edit": "workplane", "workplane": "nowhere", "edits": [] }]),
            "no workplane is named \"nowhere\"",
        ),
        (
            json!([{ "edit": "name_workplane", "workplane": 0, "name": "" }]),
            "cannot be empty",
        ),
    ] {
        let answer = edit("space", Some(&model), bad.clone());
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
    // Two workplanes of one name in a model read are a model not to solve.
    let mut twice = model.clone();
    let mut other = twice["sketch"]["workplanes"][0].clone();
    other["origin"] = json!([0, 0, 7]);
    twice["sketch"]["workplanes"]
        .as_array_mut()
        .unwrap()
        .push(other);
    let answer =
        ask(json!({ "request": "query", "model": twice, "queries": [{ "query": "dof" }] }));
    assert_eq!(answer["answer"], "error", "{answer}");
    let message = answer["message"].as_str().unwrap();
    assert!(message.contains("is workplane 0's too"), "{message}");
}

#[test]
fn the_typed_3d_sketch_names_its_workplanes_too() {
    let mut sk = gcs_host::SpaceSketch::new();
    let w = sk.add_workplane([0.0; 3], [0.0, 0.0, 1.0], None).unwrap();
    sk.set_workplane_name(w, "base").unwrap();
    assert_eq!(sk.workplane_named("base"), Some(w));
    assert_eq!(sk.workplane_at(w).unwrap().name.as_deref(), Some("base"));
    let other = sk
        .add_workplane([0.0, 0.0, 1.0], [0.0, 0.0, 1.0], None)
        .unwrap();
    assert!(sk.set_workplane_name(other, "base").is_err());
    let read = gcs_host::SpaceSketch::from_json(&sk.to_json().unwrap()).unwrap();
    assert_eq!(read.workplane_name(w).as_deref(), Some("base"));
    assert_eq!(read.workplane_name(other), None);
}

/// A rectangle 10 by 6 held where it is, its sides named, and its wall 1
/// thick inside: four offsets meeting at four corners, by name.
#[test]
fn an_outline_is_offset_with_its_corners_by_name() {
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)];
    let names = ["bottom", "right", "top", "left"];
    let mut edits = Vec::new();
    for k in 0..4 {
        let ((x1, y1), (x2, y2)) = (corners[k], corners[(k + 1) % 4]);
        edits.push(
            json!({ "edit": "add_line", "name": names[k], "x1": x1, "y1": y1, "x2": x2, "y2": y2 }),
        );
        edits.push(json!({ "edit": "fix", "entity": names[k] }));
    }
    edits.push(json!({ "edit": "add_variable", "name": "wall", "value": 1 }));
    edits.push(json!({ "edit": "constrain", "name": "thick",
                       "constraint": { "VariableValue": { "variable": "wall", "value": 1 } } }));
    edits.push(
        json!({ "edit": "add_offset", "outline": names, "distance": { "Variable": "wall" },
                       "names": ["in bottom", "in right", "in top", "in left"],
                       "constraint_names": ["b", "r", "t", "l"] }),
    );
    edits.push(json!({ "edit": "solve" }));
    let built = edit("sketch", None, Value::Array(edits));
    assert_eq!(built["answer"], "edited", "{built}");
    let offset = &built["results"][10];
    assert_eq!(
        offset["entities"],
        json!(["in bottom", "in right", "in top", "in left"])
    );
    assert_eq!(offset["constraints"], json!(["b", "r", "t", "l"]));
    let answers = query(
        &built["model"],
        json!([{ "query": "describe" }, { "query": "dof" }, { "query": "measure", "constraint": "t" }]),
    );
    assert_eq!(answers[1], 0, "{answers}");
    assert!(near(&answers[2], 1.0), "{answers}");
    let inside = (answers[0]["entities"].as_array().unwrap().iter())
        .find(|e| e["entity"] == "in bottom")
        .unwrap();
    let p = inside["params"].as_array().unwrap();
    let want = [1.0, 1.0, 9.0, 1.0];
    assert!(p.iter().zip(want).all(|(v, w)| near(v, w)), "{inside}");
    // The corners are held together: the wall made 2 moves them all.
    let thicker = edit(
        "sketch",
        Some(&built["model"]),
        json!([{ "edit": "set_value", "constraint": "thick", "value": 2 }, { "edit": "solve" }]),
    );
    let answers = query(&thicker["model"], json!([{ "query": "describe" }]));
    let top = (answers[0]["entities"].as_array().unwrap().iter())
        .find(|e| e["entity"] == "in top")
        .unwrap();
    let p = top["params"].as_array().unwrap();
    let want = [8.0, 4.0, 2.0, 4.0];
    assert!(p.iter().zip(want).all(|(v, w)| near(v, w)), "{top}");
    // What is no outline is refused, and nothing is made.
    for (bad, said) in [
        (
            json!({ "edit": "add_offset", "outline": [], "distance": 1 }),
            "no outline",
        ),
        (
            json!({ "edit": "add_offset", "outline": ["top", "top"], "distance": 1 }),
            "twice",
        ),
        (
            json!({ "edit": "add_offset", "outline": ["wall"], "distance": 1 }),
            "not a curve",
        ),
        (
            json!({ "edit": "add_offset", "outline": ["top"], "distance": { "Variable": "top" } }),
            "of variables",
        ),
        (
            json!({ "edit": "add_offset", "outline": ["top"], "distance": 1, "names": ["a", "b"] }),
            "2 names for 1 pieces",
        ),
    ] {
        let answer = edit("sketch", Some(&built["model"]), json!([bad.clone()]));
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
}
