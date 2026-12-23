//! A surface patch and a distance from a surface by name (C-21): the edit
//! `add_surface`, a point put on it and one held off a sphere, by their
//! names; what is no patch refused.

use gcs_host::request;
use serde_json::{json, Value};

fn edit(edits: Value) -> Value {
    let asked = json!({ "format": "gcs", "version": 1, "request": "edit", "family": "space", "edits": edits });
    serde_json::from_str(&request(&asked.to_string())).expect("an answer is JSON")
}

#[test]
fn a_patch_and_a_sphere_hold_points_by_name() {
    let mut net = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            let z = if (i, j) == (1, 1) { 4.0 } else { 0.0 };
            net.push(json!([2.0 * f64::from(i), 2.0 * f64::from(j), z]));
        }
    }
    let built = edit(json!([
        { "edit": "add_surface", "name": "dome", "rows": 3, "control_points": net },
        { "edit": "fix", "entity": "dome" },
        { "edit": "add_point", "name": "top", "at": [2.0, 2.0, 3.0] },
        { "edit": "add_point", "name": "o", "at": [0, 0, 0] },
        { "edit": "fix", "entity": "o" },
        { "edit": "constrain", "constraint": { "PointOnSurface": { "point": { "Point": "top" }, "surface": "dome" } } },
        { "edit": "constrain", "constraint": { "PointDistanceAlongDir": {
            "p1": { "Point": "top" }, "p2": { "Point": "o" }, "dx": 1, "dy": 0, "dz": 0, "distance": 2 } } },
        { "edit": "constrain", "constraint": { "PointDistanceAlongDir": {
            "p1": { "Point": "top" }, "p2": { "Point": "o" }, "dx": 0, "dy": 1, "dz": 0, "distance": 2 } } },
        { "edit": "add_sphere", "name": "ball", "center": [10, 0, 0], "r": 2 },
        { "edit": "fix", "entity": "ball" },
        { "edit": "add_point", "name": "off", "at": [13, 0.5, 0] },
        { "edit": "constrain", "name": "gap", "constraint": { "PointSurfaceDistance": {
            "point": { "Point": "off" }, "surface": "ball", "distance": 1.5 } } },
        { "edit": "solve" }
    ]));
    assert_eq!(built["answer"], "edited", "{built}");
    let asked = json!({ "format": "gcs", "version": 1, "request": "query", "model": built["model"], "queries": [
        { "query": "describe" }, { "query": "measure", "constraint": "gap" }
    ] });
    let answer: Value = serde_json::from_str(&request(&asked.to_string())).unwrap();
    let results = &answer["results"];
    let top = (results[0]["entities"].as_array().unwrap().iter())
        .find(|e| e["entity"] == "top")
        .unwrap();
    // The dome is 1 high over its middle.
    assert!(
        (top["params"][2].as_f64().unwrap() - 1.0).abs() < 1e-9,
        "{top}"
    );
    assert!(
        (results[1].as_f64().unwrap() - 1.5).abs() < 1e-9,
        "{answer}"
    );
    let dome = (results[0]["entities"].as_array().unwrap().iter())
        .find(|e| e["entity"] == "dome")
        .unwrap();
    assert_eq!(dome["kind"], "Surface");

    for (bad, said) in [
        (
            json!({ "edit": "add_surface", "rows": 2, "control_points": [[0, 0, 0], [1, 0, 0], [0, 1, 0]] }),
            "two or more",
        ),
        (
            json!({ "edit": "add_surface", "rows": 1, "control_points": [[0, 0, 0], [1, 0, 0]] }),
            "two or more",
        ),
        (
            json!({ "edit": "constrain", "constraint": { "PointOnSurface": { "point": { "Point": "top" }, "surface": "ball" } } }),
            "Sphere",
        ),
    ] {
        let mut asked = json!({ "format": "gcs", "version": 1, "request": "edit", "model": built["model"], "edits": [bad.clone()] });
        asked["model"] = built["model"].clone();
        let answer: Value = serde_json::from_str(&request(&asked.to_string())).unwrap();
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
}
