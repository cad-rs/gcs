//! Interference and clearance by name (C-22): an arm on a hinge given a
//! rod, a block given to the base; which bodies go into each other, how far
//! apart they are, and a drive that stops where they touch.

use gcs_host::request;
use serde_json::{json, Value};

fn ask(mut asked: Value) -> Value {
    asked["format"] = "gcs".into();
    asked["version"] = 1.into();
    serde_json::from_str(&request(&asked.to_string())).expect("an answer is JSON")
}

fn edit(model: Option<&Value>, edits: Value) -> Value {
    let mut asked = json!({ "request": "edit", "family": "assembly", "edits": edits });
    if let Some(model) = model {
        asked["model"] = model.clone();
    }
    ask(asked)
}

fn query(model: &Value, queries: Value) -> Vec<Value> {
    let answer = ask(json!({ "request": "query", "model": model, "queries": queries }));
    assert_eq!(answer["answer"], "queried", "{answer}");
    answer["results"].as_array().unwrap().clone()
}

#[test]
fn bodies_say_how_far_apart_they_are_and_a_drive_stops_where_they_touch() {
    let frame = json!({ "origin": [0, 0, 0], "rotation": [0, 0, 0, 1] });
    let built = edit(
        None,
        json!([
            { "edit": "add_body", "name": "base" },
            { "edit": "add_body", "name": "arm" },
            { "edit": "ground", "body": "base" },
            { "edit": "constrain", "name": "hinge", "constraint": { "Joint": {
                "body1": "base", "frame1": frame, "body2": "arm", "frame2": frame, "joint": "Revolute" } } },
            { "edit": "constrain", "name": "turn", "constraint": { "Drive": {
                "joint": "hinge", "coordinate": "Angle", "value": 0 } } },
            { "edit": "shapes", "body": "base", "shapes": [{ "Cuboid": {
                "center": [2.5, 2, 0], "half": [0.5, 1, 1], "rotation": [0, 0, 0, 1] } }] },
            { "edit": "shapes", "body": "arm", "shapes": [{ "Capsule": {
                "a": [0.5, 0, 0], "b": [4, 0, 0], "radius": 0.1 } }] },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    let model = &built["model"];
    let answers = query(
        model,
        json!([
            { "query": "clearance", "a": "base", "b": "arm" },
            { "query": "interference" },
            { "query": "interference", "gap": 1.0 }
        ]),
    );
    // The rod lies 0.9 below the block's lower face.
    assert!(
        (answers[0]["distance"].as_f64().unwrap() - 0.9).abs() < 1e-9,
        "{}",
        answers[0]
    );
    assert_eq!(answers[1], json!([]));
    assert_eq!(answers[2][0]["a"], "base");
    assert_eq!(answers[2][0]["b"], "arm");

    // Turned at the block, with contact: it stops where they touch.
    let driven = edit(
        Some(model),
        json!([{ "edit": "drive", "contact": true, "frames": [[{ "constraint": "turn", "value": 1.5 }]] }]),
    );
    assert_eq!(driven["answer"], "edited", "{driven}");
    let made = &driven["results"][0]["frames"][0];
    assert_eq!(made["reached"], false, "{made}");
    assert_eq!(made["touching"], json!([["base", "arm"]]));
    let gap = query(
        &driven["model"],
        json!([{ "query": "clearance", "a": "base", "b": "arm" }]),
    );
    assert!(
        gap[0]["distance"].as_f64().unwrap().abs() < 1e-5,
        "{}",
        gap[0]
    );
    // Without, it turns into the block (at 0.6 the rod is in it).
    let through = edit(
        Some(model),
        json!([{ "edit": "drive", "frames": [[{ "constraint": "turn", "value": 0.6 }]] }]),
    );
    assert_eq!(
        through["results"][0]["frames"][0]["reached"], true,
        "{through}"
    );
    let into = query(&through["model"], json!([{ "query": "interference" }]));
    assert_eq!(into[0].as_array().map(Vec::len), Some(1), "{}", into[0]);

    // A shape that is not right is refused, saying why.
    let refused = edit(
        Some(model),
        json!([{ "edit": "shapes", "body": "arm", "shapes": [{ "Sphere": { "center": [0, 0, 0], "radius": 0 } }] }]),
    );
    assert_eq!(refused["answer"], "error", "{refused}");
    assert!(
        refused["message"].as_str().unwrap().contains("radius"),
        "{refused}"
    );
}

/// Dragged by its rod's tip at the block, with contact: the arm stops where
/// they touch, and the frame names them.
#[test]
fn a_drag_stops_where_they_touch_by_name() {
    let frame = json!({ "origin": [0, 0, 0], "rotation": [0, 0, 0, 1] });
    let built = edit(
        None,
        json!([
            { "edit": "add_body", "name": "base" },
            { "edit": "add_body", "name": "arm" },
            { "edit": "ground", "body": "base" },
            { "edit": "constrain", "name": "hinge", "constraint": { "Joint": {
                "body1": "base", "frame1": frame, "body2": "arm", "frame2": frame, "joint": "Revolute" } } },
            { "edit": "shapes", "body": "base", "shapes": [{ "Cuboid": {
                "center": [2.5, 2, 0], "half": [0.5, 1, 1], "rotation": [0, 0, 0, 1] } }] },
            { "edit": "shapes", "body": "arm", "shapes": [{ "Capsule": {
                "a": [0.5, 0, 0], "b": [4, 0, 0], "radius": 0.1 } }] },
            { "edit": "solve" }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    let dragged = edit(
        Some(&built["model"]),
        json!([{ "edit": "drag", "contact": true, "grips": [{ "body": "arm", "point": [4, 0, 0] }],
                 "frames": [[{ "At": [0, 4, 0] }]] }]),
    );
    assert_eq!(dragged["answer"], "edited", "{dragged}");
    let made = &dragged["results"][0]["frames"][0];
    assert_eq!(made["reached"], false, "{made}");
    assert_eq!(made["touching"], json!([["base", "arm"]]));
    let gap = query(
        &dragged["model"],
        json!([{ "query": "clearance", "a": "base", "b": "arm" }]),
    );
    assert!(
        gap[0]["distance"].as_f64().unwrap().abs() < 1e-5,
        "{}",
        gap[0]
    );
}

/// A part given as a mesh by name is as far as its surface; a mesh that is
/// not closed is refused, saying so.
#[test]
fn a_mesh_by_name() {
    let points = json!([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]);
    let tetrahedron = json!({ "Mesh": { "points": points,
        "triangles": [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]] } });
    let built = edit(
        None,
        json!([
            { "edit": "add_body", "name": "part" },
            { "edit": "add_body", "name": "ball" },
            { "edit": "shapes", "body": "part", "shapes": [tetrahedron] },
            { "edit": "shapes", "body": "ball", "shapes": [{ "Sphere": { "center": [2, 0, 0], "radius": 0.5 } }] }
        ]),
    );
    assert_eq!(built["answer"], "edited", "{built}");
    let gap = query(
        &built["model"],
        json!([{ "query": "clearance", "a": "part", "b": "ball" }]),
    );
    // The nearest of the part to the ball's centre is its corner at x = 1.
    let distance = gap[0]["distance"].as_f64().unwrap();
    assert!((distance - 0.5).abs() < 1e-9, "{}", gap[0]);
    let open =
        json!({ "Mesh": { "points": points, "triangles": [[0, 2, 1], [0, 1, 3], [0, 3, 2]] } });
    let refused = edit(
        Some(&built["model"]),
        json!([{ "edit": "shapes", "body": "part", "shapes": [open] }]),
    );
    assert_eq!(refused["answer"], "error", "{refused}");
    assert!(
        refused["message"].as_str().unwrap().contains("closed"),
        "{refused}"
    );
}
