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

/// A NURBS surface by name: a quarter of a cylinder of radius 2, drawn
/// exactly (`basis`), holds a point 0.5 out from it 2.5 from the axis; a
/// basis that does not fit its rows is refused, saying why.
#[test]
fn a_nurbs_surface_holds_a_point_by_name() {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let net = json!([
        [2, 0, 0],
        [2, 0, 3],
        [2, 2, 0],
        [2, 2, 3],
        [0, 2, 0],
        [0, 2, 3]
    ]);
    let basis = json!({
        "u": { "degree": 2, "knots": [0, 0, 0, 1, 1, 1] },
        "v": { "degree": 1, "knots": [0, 0, 1, 1] },
        "weights": [1, 1, h, h, 1, 1]
    });
    let built = edit(json!([
        { "edit": "add_surface", "name": "wall", "rows": 3, "control_points": net, "basis": basis },
        { "edit": "fix", "entity": "wall" },
        { "edit": "add_point", "name": "p", "at": [1.0, 1.4, 1.0] },
        { "edit": "constrain", "name": "gap", "constraint": { "PointSurfaceDistance": {
            "point": { "Point": "p" }, "surface": "wall", "distance": 0.5 } } },
        { "edit": "solve" }
    ]));
    assert_eq!(built["answer"], "edited", "{built}");
    let asked = json!({ "format": "gcs", "version": 1, "request": "query", "model": built["model"],
        "queries": [{ "query": "describe" }] });
    let answer: Value = serde_json::from_str(&request(&asked.to_string())).unwrap();
    let p = (answer["results"][0]["entities"].as_array().unwrap().iter())
        .find(|e| e["entity"] == "p")
        .unwrap();
    let (x, y) = (
        p["params"][0].as_f64().unwrap(),
        p["params"][1].as_f64().unwrap(),
    );
    assert!((x.hypot(y) - 2.5).abs() < 1e-9, "{p}");

    let wrong = json!({ "u": { "degree": 2, "knots": [0, 0, 0, 1, 1, 1] },
        "v": { "degree": 1, "knots": [0, 0, 1, 1] }, "weights": [1, 1, 1] });
    let refused = edit(json!([
        { "edit": "add_surface", "rows": 3, "control_points": net, "basis": wrong }
    ]));
    assert_eq!(refused["answer"], "error", "{refused}");
    let message = refused["message"].as_str().unwrap();
    assert!(message.contains("weight"), "{message}");
}

/// A whole circle as a NURBS curve by name: a point put on it is at its
/// radius; a basis that does not fit is refused, saying why.
#[test]
fn a_nurbs_circle_holds_a_point_by_name() {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let square = [
        [2, 0],
        [2, 2],
        [0, 2],
        [-2, 2],
        [-2, 0],
        [-2, -2],
        [0, -2],
        [2, -2],
        [2, 0],
    ];
    let points: Vec<Value> = square.iter().map(|[x, y]| json!([x, y, 1])).collect();
    let basis = json!({
        "degree": 2,
        "knots": [0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1],
        "weights": [1, h, 1, h, 1, h, 1, h, 1]
    });
    let built = edit(json!([
        { "edit": "add_spline", "name": "ring", "control_points": points, "basis": basis },
        { "edit": "fix", "entity": "ring" },
        { "edit": "add_point", "name": "p", "at": [1.0, 1.7, 1.4] },
        { "edit": "constrain", "constraint": { "PointOnSpline": { "point": { "Point": "p" }, "spline": "ring" } } },
        { "edit": "solve" }
    ]));
    assert_eq!(built["answer"], "edited", "{built}");
    let asked = json!({ "format": "gcs", "version": 1, "request": "query", "model": built["model"],
        "queries": [{ "query": "describe" }] });
    let answer: Value = serde_json::from_str(&request(&asked.to_string())).unwrap();
    let p = (answer["results"][0]["entities"].as_array().unwrap().iter())
        .find(|e| e["entity"] == "p")
        .unwrap();
    let at: Vec<f64> = (0..3).map(|k| p["params"][k].as_f64().unwrap()).collect();
    assert!(
        (at[0].hypot(at[1]) - 2.0).abs() < 1e-9 && (at[2] - 1.0).abs() < 1e-9,
        "{p}"
    );
    let refused = edit(json!([
        { "edit": "add_spline", "control_points": points, "basis": { "degree": 2, "knots": [0, 0, 0, 1, 1, 1] } }
    ]));
    assert_eq!(refused["answer"], "error", "{refused}");
    assert!(
        refused["message"].as_str().unwrap().contains("knot"),
        "{refused}"
    );
}
