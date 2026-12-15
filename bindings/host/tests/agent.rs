//! Requests by name (`gcs_host::agent`): a sketch built, solved and asked
//! about in JSON calls that call everything by its name; what cannot be made
//! makes nothing; and no request, however wrong, panics.

use gcs_host::request;
use serde_json::{json, Value};

/// Asks `request` (a JSON value without its header) and reads the answer.
fn ask(mut asked: Value) -> Value {
    asked["format"] = "gcs".into();
    asked["version"] = 1.into();
    serde_json::from_str(&request(&asked.to_string())).expect("an answer is JSON")
}

/// The edits of a rectangle 4 by 3 with its lower left corner at the origin,
/// every line and dimension named, drawn off its solution, and a solve.
fn rectangle() -> Value {
    json!([
        { "edit": "add_line", "name": "bottom", "x1": 0, "y1": 0, "x2": 4.2, "y2": 0.1 },
        { "edit": "add_line", "name": "right", "x1": 4.2, "y1": 0.1, "x2": 4.1, "y2": 3.1 },
        { "edit": "add_line", "name": "top", "x1": 4.1, "y1": 3.1, "x2": -0.1, "y2": 2.9 },
        { "edit": "add_line", "name": "left", "x1": -0.1, "y1": 2.9, "x2": 0, "y2": 0 },
        { "edit": "constrain", "constraint": { "Coincident": [{ "LineEnd": "bottom" }, { "LineStart": "right" }] } },
        { "edit": "constrain", "constraint": { "Coincident": [{ "LineEnd": "right" }, { "LineStart": "top" }] } },
        { "edit": "constrain", "constraint": { "Coincident": [{ "LineEnd": "top" }, { "LineStart": "left" }] } },
        { "edit": "constrain", "constraint": { "Coincident": [{ "LineEnd": "left" }, { "LineStart": "bottom" }] } },
        { "edit": "constrain", "name": "level", "constraint": { "Horizontal": "bottom" } },
        { "edit": "constrain", "constraint": { "Horizontal": "top" } },
        { "edit": "constrain", "constraint": { "Vertical": "left" } },
        { "edit": "constrain", "constraint": { "Vertical": "right" } },
        { "edit": "constrain", "name": "corner",
          "constraint": { "Fixed": { "point": { "LineStart": "bottom" }, "x": 0, "y": 0 } } },
        { "edit": "constrain", "name": "width", "constraint": { "LineLength": { "line": "bottom", "length": 4 } } },
        { "edit": "constrain", "name": "height", "constraint": { "LineLength": { "line": "left", "length": 3 } } },
        { "edit": "solve" }
    ])
}

/// Built by name in one call and solved, a rectangle is fully defined; asked
/// about, the answers call its lines and dimensions by name; driven to
/// another width in a second call, it follows.
#[test]
fn a_rectangle_is_built_and_asked_about_by_name() {
    let built = ask(json!({ "request": "edit", "edits": rectangle() }));
    assert_eq!(built["answer"], "edited", "{built}");
    let results = built["results"].as_array().unwrap();
    assert_eq!(results[0], json!({ "entity": "bottom" }));
    assert_eq!(
        results[4],
        json!({ "constraint": 0 }),
        "unnamed: its number"
    );
    assert_eq!(results[13], json!({ "constraint": "width" }));
    assert_eq!(results[15]["outcome"]["converged"], true, "{}", results[15]);
    let model = built["model"].clone();
    assert_eq!(model["sketch"]["names"]["entities"]["top"], 2);

    let asked = ask(json!({ "request": "query", "model": model, "queries": [
        { "query": "dof" },
        { "query": "diagnose" },
        { "query": "conflicts" },
        { "query": "measure", "constraint": "width" },
        { "query": "measure", "constraint": { "PointDistance": { "p1": { "LineStart": "bottom" }, "p2": { "LineEnd": "right" }, "distance": 0 } } },
        { "query": "describe" },
        { "query": "would_add", "constraint": { "Horizontal": "bottom" } },
        { "query": "sensitivities", "of": { "PointDistance": { "p1": { "LineStart": "bottom" }, "p2": { "LineEnd": "right" }, "distance": 0 } } },
    ] }));
    assert_eq!(asked["answer"], "queried", "{asked}");
    let r = &asked["results"];
    assert_eq!(r[0], 0);
    assert_eq!(r[1]["dof"], 0);
    assert_eq!(r[2], json!([]));
    assert!((r[3].as_f64().unwrap() - 4.0).abs() < 1e-9);
    assert!(
        (r[4].as_f64().unwrap() - 5.0).abs() < 1e-9,
        "the diagonal: {}",
        r[4]
    );
    let described = &r[5];
    assert_eq!(described["entities"][0]["entity"], "bottom");
    assert_eq!(described["entities"][0]["kind"], "Line");
    let width = (described["constraints"].as_array().unwrap().iter())
        .find(|c| c["constraint"] == "width")
        .expect("the width");
    assert_eq!(
        width["is"],
        json!({ "LineLength": { "line": "bottom", "length": 4.0 } })
    );
    assert_eq!(width["value"], 4.0);
    assert_eq!(r[6]["verdict"], "Redundant", "{}", r[6]);
    let slopes = r[7].as_array().expect("determined");
    let by = |name: &str| {
        slopes
            .iter()
            .find(|s| s["constraint"] == name)
            .map(|s| s["slope"].as_f64().unwrap())
    };
    // The diagonal of 4 by 3 grows 4/5 as fast as the width, 3/5 as the height.
    assert!((by("width").unwrap() - 0.8).abs() < 1e-6, "{slopes:?}");
    assert!((by("height").unwrap() - 0.6).abs() < 1e-6, "{slopes:?}");

    let wider = ask(json!({ "request": "edit", "model": model, "edits": [
        { "edit": "set_value", "constraint": "width", "value": 6 },
        { "edit": "solve" },
    ] }));
    let at = &wider["model"]["sketch"]["params"];
    assert!(
        (at[2].as_f64().unwrap() - 6.0).abs() < 1e-9,
        "the bottom ends at 6: {at}"
    );
}

/// A conflict, a dimension too many, and the freedoms of what is free are
/// answered by name; auto-dimensions write the entities they are on by name.
#[test]
fn reports_call_things_by_name() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_point", "name": "p", "x": 0, "y": 0 },
        { "edit": "add_point", "name": "q", "x": 3, "y": 4 },
        { "edit": "fix", "entity": "p" },
        { "edit": "constrain", "name": "d5", "constraint": { "PointDistance": { "p1": { "Point": "p" }, "p2": { "Point": "q" }, "distance": 5 } } },
        { "edit": "constrain", "name": "d6", "constraint": { "PointDistance": { "p1": { "Point": "p" }, "p2": { "Point": "q" }, "distance": 6 } } },
    ] }));
    let model = built["model"].clone();
    let asked = ask(json!({ "request": "query", "model": model, "queries": [
        { "query": "conflicts" }, { "query": "diagnose" }, { "query": "status" },
    ] }));
    let r = &asked["results"];
    assert_eq!(
        r[0],
        json!([{ "constraints": ["d6", "d5"], "suggested": "d6" }]),
        "{asked}"
    );
    assert_eq!(r[1]["conflicting"], json!(["d6"]));
    let d6 = (r[2]["constraints"].as_array().unwrap().iter()).find(|c| c["constraint"] == "d6");
    assert_eq!(d6.unwrap()["status"], "Conflicting");

    let freed = ask(json!({ "request": "edit", "model": model, "edits": [
        { "edit": "remove_constraint", "constraint": "d6" },
        { "edit": "remove_constraint", "constraint": "d5" },
    ] }));
    let asked = ask(
        json!({ "request": "query", "model": freed["model"], "queries": [
        { "query": "freedoms" }, { "query": "auto_dimensions", "datum": { "Point": "p" } },
    ] }),
    );
    let r = &asked["results"];
    assert_eq!(r[0].as_array().unwrap().len(), 1, "{}", r[0]);
    assert_eq!(r[0][0]["entity"], "q");
    let dims = r[1].as_array().unwrap();
    assert_eq!(dims.len(), 2, "{}", r[1]);
    for d in dims {
        let body = d.as_object().unwrap().values().next().unwrap();
        let mut ends = [body["p1"].to_string(), body["p2"].to_string()];
        ends.sort();
        assert_eq!(ends, [r#"{"Point":"p"}"#, r#"{"Point":"q"}"#], "{d}");
    }
}

/// An entity removed by name takes its constraints with it, called by the
/// names they had; compacted, the rest are still found by name.
#[test]
fn removed_and_compacted_by_name() {
    let mut edits = rectangle();
    let more = json!([
        { "edit": "add_point", "name": "stray", "x": 9, "y": 9 },
        { "edit": "constrain", "name": "held", "constraint": { "Fixed": { "point": { "Point": "stray" }, "x": 9, "y": 9 } } },
        { "edit": "remove_entity", "entity": "stray" },
        { "edit": "compact" },
        { "edit": "set_value", "constraint": "height", "value": 2 },
        { "edit": "solve" },
    ]);
    edits
        .as_array_mut()
        .unwrap()
        .extend(more.as_array().unwrap().clone());
    let built = ask(json!({ "request": "edit", "edits": edits }));
    assert_eq!(built["answer"], "edited", "{built}");
    let results = built["results"].as_array().unwrap();
    assert_eq!(results[18], json!({ "removed": ["held"] }));
    assert_eq!(results[21]["outcome"]["converged"], true);
    let names = &built["model"]["sketch"]["names"];
    assert_eq!(names["entities"].get("stray"), None);
    assert_eq!(names["constraints"].get("held"), None);
}

/// What cannot be made makes nothing: an answer that is an error, which says
/// which edit and why, and no model; the same for a query, a name nothing
/// has, a field no edit has, and a request of another format.
#[test]
fn what_cannot_be_made_makes_nothing() {
    let bad = |edits: Value| ask(json!({ "request": "edit", "edits": edits }));
    let answer = bad(json!([
        { "edit": "add_point", "name": "p", "x": 0, "y": 0 },
        { "edit": "constrain", "constraint": { "Horizontal": "nowhere" } },
    ]));
    assert_eq!(answer["answer"], "error", "{answer}");
    assert_eq!(answer["at"], 1);
    assert!(
        answer["message"]
            .as_str()
            .unwrap()
            .contains("no entity is named \"nowhere\""),
        "{answer}"
    );
    assert_eq!(answer.get("model"), None);
    let answer = bad(json!([{ "edit": "add_circle", "cx": 0, "cy": 0, "radius": 1 }]));
    assert!(
        answer["message"]
            .as_str()
            .unwrap()
            .contains("unknown field `radius`"),
        "{answer}"
    );
    let answer = bad(json!([
        { "edit": "add_point", "name": "p", "x": 0, "y": 0 },
        { "edit": "add_point", "name": "p", "x": 1, "y": 0 },
    ]));
    assert!(
        answer["message"]
            .as_str()
            .unwrap()
            .contains("the name is taken"),
        "{answer}"
    );
    let answer = bad(json!([{ "edit": "constrain", "constraint": { "Horizontal": 7 } }]));
    assert_eq!(answer["answer"], "error", "{answer}");
    let answer = bad(json!([{ "edit": "dance" }]));
    assert!(
        answer["message"]
            .as_str()
            .unwrap()
            .contains("edit 0 (dance)"),
        "{answer}"
    );

    let model = ask(json!({ "request": "edit", "edits": rectangle() }))["model"].clone();
    let answer = ask(json!({ "request": "query", "model": model, "queries": [
        { "query": "dof" }, { "query": "measure", "constraint": "breadth" },
    ] }));
    assert_eq!(
        (answer["answer"].as_str(), answer["at"].as_u64()),
        (Some("error"), Some(1))
    );

    let other: Value = serde_json::from_str(&request(
        &json!({ "format": "gcs", "version": 9, "request": "edit", "edits": [] }).to_string(),
    ))
    .unwrap();
    assert!(
        other["message"].as_str().unwrap().contains("version"),
        "{other}"
    );
}

/// A solve and a diagnosis are answered as `gcs::interchange::request` does,
/// for a 2D sketch and for the other families.
#[test]
fn solves_and_diagnoses_are_answered_as_before() {
    let model = ask(json!({ "request": "edit", "edits": rectangle() }))["model"].clone();
    let answer = ask(json!({ "request": "diagnose", "model": model }));
    assert_eq!(answer["answer"], "diagnosed", "{answer}");
    assert_eq!(answer["diagnosis"]["dof"], 0);
    let assembly = json!({ "family": "assembly",
        "system": { "constraints": [], "num_components": 1 },
        "positions": [[0.0, 0.0, 0.0]], "rotations": [[0.0, 0.0, 0.0, 1.0]] });
    let answer = ask(json!({ "request": "diagnose", "model": assembly }));
    assert_eq!(answer["diagnosis"]["dof"], 6, "{answer}");
}

/// Edits and queries of every kind, with names and numbers right and wrong,
/// numbers of every size, in random order: every answer is JSON, and none
/// panics.
#[test]
fn no_request_panics() {
    let mut seed = 11u64;
    let mut next = move |n: u64| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed % n
    };
    let names = ["a", "b", "c", "", "nowhere"];
    let mut answered = [0usize; 2];
    for _ in 0..60 {
        let mut model: Option<Value> = None;
        for _ in 0..25 {
            let mut pick = |n: u64| next(n);
            let r: Value = if pick(2) == 0 {
                names[pick(5) as usize].into()
            } else {
                (pick(8) as i64 - 1).into()
            };
            let x: Value =
                [json!(0.5), json!(-3), json!(1e300), json!(7)][pick(4) as usize].clone();
            let name: Value = names[pick(5) as usize].into();
            let point = [
                json!({ "Point": r }),
                json!({ "LineEnd": r }),
                json!({ "Center": r }),
            ][pick(3) as usize]
                .clone();
            let edits = [
                json!({ "edit": "add_point", "name": name, "x": x, "y": 1 }),
                json!({ "edit": "add_line", "x1": 0, "y1": 0, "x2": x, "y2": 1, "name": name }),
                json!({ "edit": "add_circle", "cx": 0, "cy": x, "r": x, "name": name }),
                json!({ "edit": "add_contact", "curve": r, "x": 0, "y": 0 }),
                json!({ "edit": "constrain", "constraint": { "Horizontal": r }, "name": name }),
                json!({ "edit": "constrain", "constraint": { "PointDistance": { "p1": point, "p2": { "Point": r }, "distance": x } } }),
                json!({ "edit": "remove_entity", "entity": r }),
                json!({ "edit": "remove_constraint", "constraint": r }),
                json!({ "edit": "set_value", "constraint": r, "value": x }),
                json!({ "edit": "set_limits", "constraint": r, "min": x, "max": 0 }),
                json!({ "edit": "name_entity", "entity": r, "name": name }),
                json!({ "edit": "solve" }),
                json!({ "edit": "flip", "constraint": r }),
                json!({ "edit": "solve_near", "point": point, "x": x, "y": 0 }),
                json!({ "edit": "compact" }),
            ];
            let queries = [
                json!({ "query": "describe" }),
                json!({ "query": "diagnose" }),
                json!({ "query": "status" }),
                json!({ "query": "conflicts" }),
                json!({ "query": "freedoms" }),
                json!({ "query": "advise" }),
                json!({ "query": "measure", "constraint": r }),
                json!({ "query": "would_add", "constraint": { "Vertical": r } }),
                json!({ "query": "sensitivities", "of": { "PointDistance": { "p1": point, "p2": { "Point": r }, "distance": 1 } } }),
                json!({ "query": "auto_dimensions", "datum": point }),
            ];
            let edit = edits[pick(edits.len() as u64) as usize].clone();
            let query = queries[pick(queries.len() as u64) as usize].clone();
            let mut asked = json!({ "request": "edit", "edits": [edit] });
            if let Some(m) = &model {
                asked["model"] = m.clone();
            }
            let answer = ask(asked);
            if answer["answer"] == "edited" {
                model = Some(answer["model"].clone());
                answered[0] += 1;
            }
            if let Some(m) = &model {
                let answer = ask(json!({ "request": "query", "model": m, "queries": [query] }));
                answered[1] += usize::from(answer["answer"] == "queried");
            }
        }
    }
    eprintln!(
        "{} edits made, {} queries answered",
        answered[0], answered[1]
    );
    assert!(answered[0] > 300 && answered[1] > 300, "{answered:?}");
}

/// Advice, by name: a conflict with its cause (what each dimension asks, what
/// the rest make it) and its fixes, each an edit that, made, mends it; a
/// sketch that can still move, with the dimensions that define it, made as
/// they are given.
#[test]
fn advice_is_edits_that_mend() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_point", "name": "p", "x": 0, "y": 0 },
        { "edit": "add_point", "name": "q", "x": 3, "y": 4 },
        { "edit": "fix", "entity": "p" },
        { "edit": "constrain", "name": "d5", "constraint": { "PointDistance": { "p1": { "Point": "p" }, "p2": { "Point": "q" }, "distance": 5 } } },
        { "edit": "constrain", "name": "d6", "constraint": { "PointDistance": { "p1": { "Point": "p" }, "p2": { "Point": "q" }, "distance": 6 } } },
    ] }));
    let model = built["model"].clone();
    let asked =
        ask(json!({ "request": "query", "model": model, "queries": [{ "query": "advise" }] }));
    let advice = &asked["results"][0];
    // It conflicts, and can still turn about p besides.
    assert_eq!(advice.as_array().unwrap().len(), 2, "{advice}");
    assert_eq!(
        advice[1]["problem"]["under_defined"]["entities"],
        json!(["q"])
    );
    assert_eq!(advice[0]["problem"], json!({ "conflict": ["d6", "d5"] }));
    let cause = &advice[0]["cause"][0];
    assert_eq!(
        (&cause["constraint"], &cause["asks"]),
        (&json!("d6"), &json!(6.0))
    );
    assert!(
        (cause["the_rest_make_it"].as_f64().unwrap() - 5.0).abs() < 1e-9,
        "{cause}"
    );
    let fixes = advice[0]["fixes"].as_array().unwrap();
    assert_eq!(fixes.len(), 4, "a value and taking out, for each");
    for fix in fixes {
        let mended =
            ask(json!({ "request": "edit", "model": model, "edits": [fix, { "edit": "solve" }] }));
        assert_eq!(mended["answer"], "edited", "{fix}: {mended}");
        assert_eq!(mended["results"][1]["outcome"]["converged"], true, "{fix}");
        let left = ask(
            json!({ "request": "query", "model": mended["model"], "queries": [{ "query": "conflicts" }] }),
        );
        assert_eq!(left["results"][0], json!([]), "{fix}");
    }

    let free = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_line", "name": "base", "x1": 0, "y1": 0, "x2": 4, "y2": 1 },
    ] }));
    let asked = ask(
        json!({ "request": "query", "model": free["model"], "queries": [{ "query": "advise" }] }),
    );
    let advice = &asked["results"][0][0];
    assert_eq!(
        advice["problem"]["under_defined"]["entities"],
        json!(["base"])
    );
    let fixes = advice["fixes"].clone();
    let defined = ask(json!({ "request": "edit", "model": free["model"], "edits": fixes }));
    let dof = ask(
        json!({ "request": "query", "model": defined["model"], "queries": [{ "query": "dof" }] }),
    );
    assert_eq!(dof["results"][0], 0, "{defined}");
}

/// A rectangle drawn roughly, by name: `infer` shows what it nearly is, the
/// edit `infer` makes it so (each relation a constraint of its own, which
/// can be taken out by itself), and solved it is a rectangle.
#[test]
fn a_rough_drawing_is_made_what_it_nearly_is() {
    let drawn = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_line", "name": "bottom", "x1": 0, "y1": 0, "x2": 40, "y2": 0.1 },
        { "edit": "add_line", "name": "right", "x1": 40.05, "y1": 0.1, "x2": 40.1, "y2": 30 },
        { "edit": "add_line", "name": "top", "x1": 40.1, "y1": 30, "x2": 0.05, "y2": 29.9 },
        { "edit": "add_line", "name": "left", "x1": 0.05, "y1": 29.92, "x2": 0, "y2": 0 },
    ] }));
    let model = drawn["model"].clone();
    let shown =
        ask(json!({ "request": "query", "model": model, "queries": [{ "query": "infer" }] }));
    let shown = shown["results"][0].as_array().unwrap().clone();
    assert_eq!(shown.len(), 8, "{shown:?}");
    assert!(shown
        .iter()
        .any(|i| i["constraint"] == json!({ "Horizontal": "bottom" })));
    let made = ask(json!({ "request": "edit", "model": model, "edits": [
        { "edit": "infer" }, { "edit": "solve" },
    ] }));
    assert_eq!(made["answer"], "edited", "{made}");
    let added = made["results"][0]["added"].as_array().unwrap();
    assert_eq!(added.len(), 8);
    assert_eq!(made["results"][1]["outcome"]["converged"], true);
    let asked =
        ask(json!({ "request": "query", "model": made["model"], "queries": [{ "query": "dof" }] }));
    assert_eq!(asked["results"][0], 4, "placed, and its width and height");
    // One of them, taken out by itself.
    let level = added
        .iter()
        .find(|a| a["is"] == json!({ "Horizontal": "bottom" }))
        .unwrap();
    let freed = ask(
        json!({ "request": "edit", "model": made["model"], "edits": [
        { "edit": "remove_constraint", "constraint": level["constraint"] },
    ] }),
    );
    let asked = ask(
        json!({ "request": "query", "model": freed["model"], "queries": [{ "query": "dof" }] }),
    );
    assert_eq!(asked["results"][0], 5);
}

/// A solve given no time stops at once, interrupted, the drawing as it was;
/// a time that is no time is refused.
#[test]
fn a_solve_is_given_a_time() {
    let edits = rectangle().as_array().unwrap()[..15].to_vec();
    let drawn = ask(json!({ "request": "edit", "edits": edits }));
    let model = drawn["model"].clone();
    let stopped = ask(json!({ "request": "edit", "model": model, "edits": [
        { "edit": "solve", "seconds": 0 },
    ] }));
    assert_eq!(stopped["answer"], "edited", "{stopped}");
    let outcome = &stopped["results"][0]["outcome"];
    assert_eq!(
        (&outcome["converged"], &outcome["status"]),
        (&json!(false), &json!("Interrupted"))
    );
    assert_eq!(
        stopped["model"]["sketch"]["params"],
        model["sketch"]["params"]
    );
    let solved = ask(json!({ "request": "edit", "model": model, "edits": [
        { "edit": "solve", "seconds": 60 },
    ] }));
    assert_eq!(solved["results"][0]["outcome"]["converged"], true);
    let refused = ask(json!({ "request": "edit", "model": model, "edits": [
        { "edit": "solve", "seconds": -1 },
    ] }));
    assert!(
        refused["message"].as_str().unwrap().contains("not below 0"),
        "{refused}"
    );
}

/// How each entity's parameters follow the dimensions, by name: the right
/// side's end moves one for one with the width.
#[test]
fn derivatives_by_name() {
    let built = ask(json!({ "request": "edit", "edits": rectangle() }));
    let asked = ask(
        json!({ "request": "query", "model": built["model"], "queries": [{ "query": "derivatives" }] }),
    );
    let entities = asked["results"][0].as_array().unwrap();
    let right = entities.iter().find(|e| e["entity"] == "right").unwrap();
    // Its end's x: the third parameter of a line.
    let end_x = right["params"][2].as_array().unwrap();
    let width = end_x.iter().find(|d| d["constraint"] == "width").unwrap();
    assert!(
        (width["slope"].as_f64().unwrap() - 1.0).abs() < 1e-9,
        "{right}"
    );
}

/// The other way a four-bar goes together, by name: asked for, then taken.
#[test]
fn the_other_solution_is_taken() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_point", "name": "a", "x": 0, "y": 0 },
        { "edit": "add_point", "name": "d", "x": 4, "y": 0 },
        { "edit": "add_point", "name": "b", "x": 0.6, "y": 0.8 },
        { "edit": "add_point", "name": "c", "x": 3, "y": 2 },
        { "edit": "fix", "entity": "a" }, { "edit": "fix", "entity": "b" }, { "edit": "fix", "entity": "d" },
        { "edit": "constrain", "constraint": { "PointDistance": { "p1": { "Point": "b" }, "p2": { "Point": "c" }, "distance": 3.5 } } },
        { "edit": "constrain", "constraint": { "PointDistance": { "p1": { "Point": "c" }, "p2": { "Point": "d" }, "distance": 2.5 } } },
        { "edit": "solve" },
    ] }));
    let model = built["model"].clone();
    let asked = ask(
        json!({ "request": "query", "model": model, "queries": [{ "query": "alternatives" }] }),
    );
    let found = asked["results"][0].as_array().unwrap();
    assert_eq!(found.len(), 1, "{found:?}");
    let c = found[0]["entities"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["entity"] == "c")
        .unwrap();
    assert!(c["params"][1].as_f64().unwrap() < 0.0, "below: {c}");
    let taken = ask(
        json!({ "request": "edit", "model": model, "edits": [{ "edit": "take_alternative", "index": 0 }] }),
    );
    assert_eq!(taken["answer"], "edited", "{taken}");
    let y = taken["model"]["sketch"]["params"][7].as_f64().unwrap();
    assert!(y < 0.0);
    let none = ask(
        json!({ "request": "edit", "model": model, "edits": [{ "edit": "take_alternative", "index": 3 }] }),
    );
    assert!(
        none["message"]
            .as_str()
            .unwrap()
            .contains("no alternative 3"),
        "{none}"
    );
}
