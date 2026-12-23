//! A closed spline through points by name (C-17): the edit
//! `add_spline_through` with `closed`, its points held, nothing left free;
//! with derivatives, refused.

use gcs_host::request;
use serde_json::{json, Value};

fn ask(asked: Value) -> Value {
    let mut asked = asked;
    asked["format"] = "gcs".into();
    asked["version"] = 1.into();
    serde_json::from_str(&request(&asked.to_string())).expect("an answer is JSON")
}

#[test]
fn a_closed_spline_through_points_is_made_and_held_by_name() {
    let corners = [[3.0, 0.0], [0.0, 2.0], [-3.0, 0.0], [0.0, -2.0]];
    let mut edits = vec![
        json!({ "edit": "add_spline_through", "name": "loop", "degree": 3,
        "points": corners, "closed": true, "point_names": ["e", "n", "w", "s"] }),
    ];
    for (name, [x, y]) in ["e", "n", "w", "s"].iter().zip(corners) {
        edits.push(json!({ "edit": "constrain", "constraint": {
            "Fixed": { "point": { "OnCurve": name }, "x": x, "y": y } } }));
    }
    edits.push(json!({ "edit": "solve" }));
    let built = ask(json!({ "request": "edit", "edits": edits }));
    assert_eq!(built["answer"], "edited", "{built}");
    assert_eq!(built["results"][0]["points"], json!(["e", "n", "w", "s"]));
    let asked = ask(
        json!({ "request": "query", "model": built["model"], "queries": [{ "query": "dof" }] }),
    );
    assert_eq!(asked["results"][0], 0, "{asked}");

    let refused = ask(
        json!({ "request": "edit", "edits": [{ "edit": "add_spline_through", "degree": 3,
        "points": corners, "closed": true, "derivatives": [null, null, null, null] }] }),
    );
    assert_eq!(refused["answer"], "error", "{refused}");
    let message = refused["message"].as_str().unwrap();
    assert!(message.contains("no derivatives"), "{message}");
}
