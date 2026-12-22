//! Requests by name (`gcs_host::agent`): a sketch built, solved and asked
//! about in JSON calls that call everything by its name; what cannot be made
//! makes nothing; and no request, however wrong, panics.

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

/// The rectangle's far corner dragged out, its width and height weak: it
/// follows the cursor, and the dimensions come to what the drag made of them;
/// the same request answers the same, to the bit; what is no drag is refused.
#[test]
fn a_rectangle_is_dragged_by_name() {
    let built = ask(json!({ "request": "edit", "edits": rectangle() }));
    let frames: Vec<Value> = (1..=10)
        .map(|k| {
            let t = f64::from(k) / 10.0;
            json!([[4.0 + 2.0 * t, 3.0 + 2.0 * t]])
        })
        .collect();
    let asked = json!({ "request": "edit", "model": built["model"], "edits": [
        { "edit": "set_priority", "constraint": "width", "level": 1 },
        { "edit": "set_priority", "constraint": "height", "level": 1 },
        { "edit": "drag", "handles": [{ "LineEnd": "right" }], "frames": frames },
    ] });
    let dragged = ask(asked.clone());
    assert_eq!(dragged["answer"], "edited", "{dragged}");
    let done = &dragged["results"][2];
    let made = done["frames"].as_array().unwrap();
    assert!(made.iter().all(|f| f["reached"] == true), "{done}");
    assert_eq!(done["outcome"]["converged"], true, "{done}");
    let measured = ask(
        json!({ "request": "query", "model": dragged["model"], "queries": [
        { "query": "measure", "constraint": "width" },
        { "query": "measure", "constraint": "height" },
    ] }),
    );
    let results = &measured["results"];
    assert!(
        (results[0].as_f64().unwrap() - 6.0).abs() < 1e-6,
        "{measured}"
    );
    assert!(
        (results[1].as_f64().unwrap() - 5.0).abs() < 1e-6,
        "{measured}"
    );
    assert_eq!(ask(asked), dragged);
    for (bad, said) in [
        (
            json!({ "edit": "drag", "handles": [{ "LineEnd": "right" }], "frames": [[[1, 1], [2, 2]]] }),
            "2 cursors for 1 handles",
        ),
        (
            json!({ "edit": "drag", "handles": [{ "Point": "nowhere" }], "frames": [] }),
            "nowhere",
        ),
        (
            json!({ "edit": "drag", "handles": [], "frames": [] }),
            "no point",
        ),
    ] {
        let answer = ask(json!({ "request": "edit", "model": built["model"], "edits": [bad] }));
        assert_eq!(answer["answer"], "error", "{bad}: {answer}");
        let message = answer["message"].as_str().unwrap();
        assert!(message.contains(said), "{bad}: {message}");
    }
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
            let other: Value = names[pick(5) as usize].into();
            let degree = pick(4);
            let all = [json!([0, 0]), json!([x, 1]), json!([2, x]), json!([3, 0])];
            let points = Value::Array(all[..pick(5) as usize].to_vec());
            let by = [
                json!({ "Mirror": r }),
                json!({ "Move": { "from": point, "to": { "Point": r }, "times": x } }),
                json!({ "Turn": { "about": point, "angle_rad": x } }),
            ][pick(3) as usize]
                .clone();
            let expression = [
                Value::Null,
                json!({ "Variable": r }),
                json!({ "Combine": ["Divide", { "Number": x }, { "Variable": r }] }),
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
                json!({ "edit": "add_variable", "value": x, "name": name }),
                json!({ "edit": "add_ellipse_arc", "cx": 0, "cy": 0, "mx": x, "my": 1, "minor": x, "start": 0, "end": x, "name": name }),
                json!({ "edit": "add_hyperbola_arc", "cx": 0, "cy": 0, "mx": x, "my": 1, "minor": x, "start": -1, "end": x, "name": name }),
                json!({ "edit": "add_parabola_arc", "vx": 0, "vy": x, "fx": 1, "fy": 0, "start": -1, "end": x, "name": name }),
                json!({ "edit": "constrain", "constraint": { "Centroid": { "point": point, "of": [{ "Focus": r }, { "Vertex": r }], "weights": [x, 1] } } }),
                json!({ "edit": "constrain", "constraint": { "EqualFocalLength": [r, other] } }),
                json!({ "edit": "add_spline", "degree": degree, "points": points, "name": name }),
                json!({ "edit": "add_spline_through", "degree": degree, "points": points }),
                json!({ "edit": "add_spline_handles", "degree": degree, "points": points, "name": name }),
                json!({ "edit": "add_offset_curve", "of": r, "distance": x, "name": name }),
                json!({ "edit": "add_copy", "of": r, "by": by }),
                json!({ "edit": "add_rigid", "group": [r, other], "name": name }),
                json!({ "edit": "set_expression", "constraint": r, "expression": expression }),
                json!({ "edit": "flip_all", "constraints": [r, other] }),
                json!({ "edit": "flip_turn", "a": point, "b": { "Point": r }, "c": { "Center": r } }),
                json!({ "edit": "restore_sides", "sides": { "signs": [[1], [-1, 0], []] } }),
                json!({ "edit": "drag", "handles": [point], "frames": [[[x, 1]], [[0, x]]], "budget": pick(3) }),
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
                json!({ "query": "sides" }),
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

/// The rest of the 2D vocabulary, by name: a copy across a line, a radius an
/// expression of a variable gives, a spline and one through points, an
/// offset, a rigid group (of what can be in one); and the flips of several
/// constraints and of a turn, and the sides put back.
#[test]
fn the_rest_of_the_vocabulary_by_name() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_line", "name": "axis", "x1": 0, "y1": -5, "x2": 0, "y2": 5 },
        { "edit": "fix", "entity": "axis" },
        { "edit": "add_circle", "name": "c", "cx": 3, "cy": 1, "r": 1 },
        { "edit": "constrain", "constraint": { "Fixed": { "point": { "Center": "c" }, "x": 3, "y": 1 } } },
        { "edit": "add_copy", "of": "c", "by": { "Mirror": "axis" }, "name": "c2", "constraint_name": "mirrored" },
        { "edit": "add_variable", "name": "r", "value": 1.5 },
        { "edit": "constrain", "constraint": { "VariableValue": { "variable": "r", "value": 1.5 } } },
        { "edit": "constrain", "name": "radius", "constraint": { "Radius": { "circle": "c", "radius": 1 } } },
        { "edit": "set_expression", "constraint": "radius",
          "expression": { "Combine": ["Multiply", { "Number": 2 }, { "Variable": "r" }] } },
        { "edit": "add_spline", "name": "s", "degree": 3, "points": [[5, 0], [6, 1], [7, -1], [8, 0], [9, 1]] },
        { "edit": "add_spline_through", "name": "t", "degree": 3, "points": [[0, 7], [1, 8], [2, 7], [3, 8]],
          "point_names": ["t0", "t1", "t2", "t3"] },
        { "edit": "add_offset_curve", "name": "ring", "of": "c", "distance": 0.5 },
        { "edit": "add_rigid", "name": "held", "group": ["s", "t"] },
        { "edit": "solve" },
    ] }));
    assert_eq!(built["answer"], "edited", "{built}");
    let results = built["results"].as_array().unwrap();
    assert_eq!(
        results[4],
        json!({ "entity": "c2", "constraint": "mirrored" })
    );
    assert_eq!(
        results[10],
        json!({ "entity": "t", "points": ["t0", "t1", "t2", "t3"] })
    );
    assert_eq!(results[12], json!({ "constraint": "held" }));
    assert_eq!(results[13]["outcome"]["converged"], true, "{}", results[13]);

    let model = built["model"].clone();
    let asked =
        ask(json!({ "request": "query", "model": model, "queries": [{ "query": "describe" }] }));
    let described = &asked["results"][0];
    let entity = |name: &str| {
        let all = described["entities"].as_array().unwrap();
        all.iter().find(|e| e["entity"] == name).unwrap().clone()
    };
    let constraint = |name: &str| {
        let all = described["constraints"].as_array().unwrap();
        all.iter()
            .find(|c| c["constraint"] == name)
            .unwrap()
            .clone()
    };
    // Across the axis, and of the radius twice the variable.
    let c2 = entity("c2")["params"].clone();
    assert!((c2[0].as_f64().unwrap() + 3.0).abs() < 1e-9, "{c2}");
    assert!((c2[2].as_f64().unwrap() - 3.0).abs() < 1e-9, "{c2}");
    assert_eq!(entity("s")["degree"], 3);
    assert_eq!(entity("ring")["kind"], "Offset");
    assert_eq!(
        constraint("radius")["expression"],
        json!({ "Combine": ["Multiply", { "Number": 2.0 }, { "Variable": "r" }] })
    );
    assert_eq!(
        constraint("mirrored")["is"]["Copy"]["by"],
        json!({ "Mirror": "axis" })
    );

    // What is no shape is in no group, and what cannot be made makes nothing.
    for wrong in [
        json!({ "edit": "add_rigid", "group": ["c", "ring"] }),
        json!({ "edit": "add_rigid", "group": [] }),
        json!({ "edit": "add_copy", "of": "c", "by": { "Mirror": "c" } }),
        json!({ "edit": "add_spline", "degree": 3, "points": [[0, 0], [1, 1], [2, 0]] }),
        json!({ "edit": "add_spline_through", "degree": 1, "points": [[0, 0], [0, 0]] }),
        json!({ "edit": "add_offset_curve", "of": "r", "distance": 1 }),
        json!({ "edit": "set_expression", "constraint": "radius", "expression": { "Variable": "c" } }),
        json!({ "edit": "set_expression", "constraint": "held", "expression": { "Number": 1 } }),
    ] {
        let answer = ask(json!({ "request": "edit", "model": model, "edits": [wrong] }));
        assert_eq!(answer["answer"], "error", "{wrong} → {answer}");
    }

    // A triangle on a fixed base turned the other way round; the sides of
    // the first put back with what it was.
    let triangle = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_point", "name": "a", "x": 0, "y": 0 },
        { "edit": "add_point", "name": "b", "x": 4, "y": 0 },
        { "edit": "add_point", "name": "c", "x": 2, "y": 3 },
        { "edit": "fix", "entity": "a" }, { "edit": "fix", "entity": "b" },
        { "edit": "constrain", "constraint": { "PointDistance": { "p1": { "Point": "a" }, "p2": { "Point": "c" }, "distance": 3.6 } } },
        { "edit": "constrain", "constraint": { "PointDistance": { "p1": { "Point": "b" }, "p2": { "Point": "c" }, "distance": 3.6 } } },
        { "edit": "solve" },
    ] }));
    let model = triangle["model"].clone();
    let sides =
        ask(json!({ "request": "query", "model": model, "queries": [{ "query": "sides" }] }));
    let sides = sides["results"][0].clone();
    let turned = ask(json!({ "request": "edit", "model": model, "edits": [
        { "edit": "flip_turn", "a": { "Point": "a" }, "b": { "Point": "b" }, "c": { "Point": "c" } },
        { "edit": "flip_all", "constraints": [] },
    ] }));
    assert_eq!(turned["answer"], "edited", "{turned}");
    assert_eq!(
        turned["results"][0]["outcome"]["converged"], true,
        "{turned}"
    );
    assert_eq!(turned["results"][1]["outcome"]["iterations"], 0, "{turned}");
    let below = turned["model"]["sketch"]["params"][5].as_f64().unwrap();
    assert!(below < -2.9, "c below the base: {below}");
    // Nothing a flip turns tells the sides apart here: none to put back.
    let back = ask(
        json!({ "request": "edit", "model": turned["model"], "edits": [
        { "edit": "restore_sides", "sides": sides },
    ] }),
    );
    assert_eq!(back["answer"], "edited", "{back}");
    assert_eq!(back["results"][0]["outcome"], Value::Null, "{back}");
}

/// A call given a time: past it, the answer says where it ran out, with the
/// answers before; of edits none is made. Given none, or time enough, it is
/// answered as without.
#[test]
fn a_call_is_given_a_time() {
    let built = ask(json!({ "request": "edit", "edits": rectangle() }));
    let model = built["model"].clone();
    let queries = json!([{ "query": "dof" }, { "query": "alternatives" }]);
    let late = ask(json!({ "request": "query", "model": model, "queries": queries, "seconds": 0 }));
    assert_eq!(late["answer"], "interrupted", "{late}");
    assert_eq!(late["at"], 0);
    assert_eq!(late["results"], json!([]));
    let said = late["message"].as_str().unwrap();
    assert!(
        said.contains("query 0 (dof): not done in 0 seconds"),
        "{said}"
    );
    let timely =
        ask(json!({ "request": "query", "model": model, "queries": queries, "seconds": 60 }));
    assert_eq!(timely["answer"], "queried", "{timely}");
    assert_eq!(timely["results"][0], 0);

    let edits =
        json!([{ "edit": "set_value", "constraint": "width", "value": 5 }, { "edit": "solve" }]);
    let late = ask(json!({ "request": "edit", "model": model, "edits": edits, "seconds": 0 }));
    assert_eq!(late["answer"], "interrupted", "{late}");
    assert!(
        late.get("model").is_none() && late.get("results").is_none(),
        "{late}"
    );
    let timely = ask(json!({ "request": "edit", "model": model, "edits": edits, "seconds": 60 }));
    assert_eq!(
        timely["results"][1]["outcome"]["converged"], true,
        "{timely}"
    );

    let wrong =
        ask(json!({ "request": "query", "model": model, "queries": queries, "seconds": -1 }));
    assert_eq!(wrong["answer"], "error", "{wrong}");
}

/// A spline with handles, by name: its points held, one handle held below its
/// point, the curve leaves the point heading down; the constraint that holds
/// the derivative to the handle is written out with the names.
#[test]
fn a_spline_with_handles_by_name() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_spline_handles", "name": "s", "degree": 3,
          "points": [[0, 0], [2, 1], [4, 0]],
          "point_names": ["a", "b", "c"], "handle_names": ["ha", "hb", "hc"] },
        { "edit": "constrain", "constraint": { "Fixed": { "point": { "OnCurve": "a" }, "x": 0, "y": 0 } } },
        { "edit": "constrain", "constraint": { "Fixed": { "point": { "OnCurve": "b" }, "x": 2, "y": 1 } } },
        { "edit": "constrain", "constraint": { "Fixed": { "point": { "OnCurve": "c" }, "x": 4, "y": 0 } } },
        { "edit": "constrain", "name": "down",
          "constraint": { "Fixed": { "point": { "Point": "hb" }, "x": 2, "y": 0.5 } } },
        { "edit": "solve" },
    ] }));
    assert_eq!(built["answer"], "edited", "{built}");
    let made = &built["results"][0];
    assert_eq!(made["entity"], "s");
    assert_eq!(made["points"], json!(["a", "b", "c"]));
    assert_eq!(made["handles"], json!(["ha", "hb", "hc"]));
    assert_eq!(made["constraints"], json!([0, 1, 2]));
    assert_eq!(built["results"][5]["outcome"]["converged"], true, "{built}");
    let asked = ask(
        json!({ "request": "query", "model": built["model"], "queries": [{ "query": "describe" }] }),
    );
    let held = &asked["results"][0]["constraints"][1];
    assert_eq!(
        held["is"]["DerivativeAt"]["to"],
        json!({ "Point": "hb" }),
        "{held}"
    );
    for wrong in [
        json!({ "edit": "add_spline_handles", "degree": 1, "points": [[0, 0], [1, 1]] }),
        json!({ "edit": "add_spline_handles", "degree": 3, "points": [[0, 0], [0, 0]] }),
        json!({ "edit": "add_spline_handles", "degree": 3, "points": [[0, 0], [1, 1]], "handle_names": ["one"] }),
    ] {
        let answer = ask(json!({ "request": "edit", "edits": [wrong] }));
        assert_eq!(answer["answer"], "error", "{wrong} → {answer}");
    }
}

/// A hyperbola drawn through its foci and a point, a parabola of the same
/// focal length as another, a mean of points: by name, as the rest.
#[test]
fn conics_by_name() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_point", "name": "f1", "x": -5, "y": 0 },
        { "edit": "add_point", "name": "f2", "x": 5, "y": 0 },
        { "edit": "fix", "entity": "f1" }, { "edit": "fix", "entity": "f2" },
        { "edit": "add_hyperbola_arc", "name": "h", "cx": 0.3, "cy": 0.2, "mx": 2.5, "my": 0.4,
          "minor": 3, "start": -1, "end": 1 },
        { "edit": "constrain", "constraint": { "Coincident": [{ "Focus": "h" }, { "Point": "f2" }] } },
        { "edit": "constrain", "constraint": { "SymmetricPoint": {
            "p1": { "Point": "f1" }, "p2": { "Point": "f2" }, "about": { "Center": "h" } } } },
        { "edit": "add_contact", "name": "on", "curve": "h", "x": 4, "y": 2.5 },
        { "edit": "constrain", "constraint": { "Fixed": { "point": { "OnCurve": "on" },
          "x": 4.012304838914534, "y": 3.552423928750492 } } },
        { "edit": "add_parabola_arc", "name": "p", "vx": 0, "vy": 5, "fx": 0, "fy": 6.5, "start": -1, "end": 1 },
        { "edit": "fix", "entity": "p" },
        { "edit": "add_parabola_arc", "name": "q", "vx": 4, "vy": 5, "fx": 4.2, "fy": 7, "start": -1, "end": 1 },
        { "edit": "constrain", "constraint": { "Fixed": { "point": { "Vertex": "q" }, "x": 4, "y": 5 } } },
        { "edit": "constrain", "constraint": { "VerticalPoints": [{ "Vertex": "q" }, { "Focus": "q" }] } },
        { "edit": "constrain", "name": "same", "constraint": { "EqualFocalLength": ["p", "q"] } },
        { "edit": "add_point", "name": "m", "x": 0, "y": 0 },
        { "edit": "constrain", "name": "mean", "constraint": { "Centroid": {
            "point": { "Point": "m" }, "of": [{ "Focus": "p" }, { "Focus": "q" }] } } },
        { "edit": "solve" },
    ] }));
    assert_eq!(built["answer"], "edited", "{built}");
    let results = built["results"].as_array().unwrap();
    assert_eq!(
        results.last().unwrap()["outcome"]["converged"],
        true,
        "{built}"
    );
    let model = built["model"].clone();
    let asked = ask(json!({ "request": "query", "model": model, "queries": [
        { "query": "describe" }, { "query": "freedoms" },
    ] }));
    let described = &asked["results"][0];
    let entity = |name: &str| {
        let all = described["entities"].as_array().unwrap();
        all.iter().find(|e| e["entity"] == name).unwrap().clone()
    };
    assert_eq!(entity("h")["kind"], "HyperbolaArc");
    assert_eq!(entity("q")["kind"], "ParabolaArc");
    let h = entity("h")["params"].clone();
    let b = h[4].as_f64().unwrap();
    assert!((b.abs() - 4.0).abs() < 1e-6, "{h}");
    let q = entity("q")["params"].clone();
    assert!((q[3].as_f64().unwrap() - 6.5).abs() < 1e-9, "{q}");
    // The mean is between the two foci.
    let m = entity("m")["params"].clone();
    assert!((m[0].as_f64().unwrap() - 2.0).abs() < 1e-9, "{m}");
    assert!((m[1].as_f64().unwrap() - 6.5).abs() < 1e-9, "{m}");
    let constraints = described["constraints"].as_array().unwrap();
    let same = constraints
        .iter()
        .find(|c| c["constraint"] == "same")
        .unwrap();
    assert_eq!(same["is"], json!({ "EqualFocalLength": ["p", "q"] }));
    let mean = constraints
        .iter()
        .find(|c| c["constraint"] == "mean")
        .unwrap();
    assert_eq!(
        mean["is"]["Centroid"]["of"],
        json!([{ "Focus": "p" }, { "Focus": "q" }])
    );
    // A point on no curve has no direction; a parabola has no centre.
    for wrong in [
        json!({ "edit": "constrain", "constraint": { "TangentAt": { "a": { "Focus": "h" }, "b": { "OnCurve": "on" } } } }),
        json!({ "edit": "constrain", "constraint": { "Coincident": [{ "Center": "p" }, { "Point": "m" }] } }),
        json!({ "edit": "constrain", "constraint": { "Centroid": { "point": { "Point": "m" }, "of": [] } } }),
    ] {
        let answer = ask(json!({ "request": "edit", "model": model, "edits": [wrong] }));
        assert_eq!(answer["answer"], "error", "{wrong} → {answer}");
    }
}

/// Construction and external marks, and where two curves cross, by name
/// (C-16).
#[test]
fn construction_external_and_crossings_by_name() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_line", "name": "centre", "x1": 0, "y1": -5, "x2": 0, "y2": 5 },
        { "edit": "add_circle", "name": "hole", "cx": 0, "cy": 0, "r": 5 },
        { "edit": "add_line", "name": "edge", "x1": -6, "y1": 3, "x2": 6, "y2": 3 },
        { "edit": "construction", "entity": "centre" },
        { "edit": "external", "entity": "edge" },
        { "edit": "fix", "entity": "hole" },
        { "edit": "intersect", "a": "hole", "b": "edge", "x": 3.5, "y": 3.5, "name": "corner" },
        { "edit": "solve" },
    ] }));
    assert_eq!(built["answer"], "edited", "{built}");
    let crossing = &built["results"][6];
    assert_eq!(
        crossing["point"],
        json!({ "OnCurve": "corner" }),
        "{crossing}"
    );
    let answers = ask(
        json!({ "request": "query", "model": built["model"], "queries": [
        { "query": "describe" },
        { "query": "dof" },
    ] }),
    );
    assert_eq!(answers["answer"], "queried", "{answers}");
    let entities = answers["results"][0]["entities"].as_array().unwrap();
    let find = |name: &str| entities.iter().find(|e| e["entity"] == name).unwrap();
    assert_eq!(find("centre")["construction"], true);
    assert_eq!(find("edge")["external"], true);
    assert!(find("hole").get("external").is_none());
    // On the circle at the angle of (4, 3).
    let t = find("corner")["params"][0].as_f64().unwrap();
    assert!((t - 3.0_f64.atan2(4.0)).abs() < 1e-9, "{t}");
    // The centre line is free, four; the rest held.
    assert_eq!(answers["results"][1], 4);
}

/// Two lines a distance apart by name (C-23): an `Offset` with no ends said,
/// the second line kept parallel to the first and that far to its left, its
/// value measured and set like any dimension's.
#[test]
fn two_lines_are_kept_a_distance_apart_by_name() {
    let built = ask(json!({ "request": "edit", "edits": [
        { "edit": "add_line", "name": "base", "x1": 0, "y1": 0, "x2": 6, "y2": 0 },
        { "edit": "fix", "entity": "base" },
        { "edit": "add_line", "name": "rail", "x1": 1, "y1": 2.6, "x2": 5, "y2": 3.3 },
        { "edit": "constrain", "name": "gap",
          "constraint": { "Offset": { "of": "base", "is": "rail", "distance": 3 } } },
        { "edit": "solve" },
        { "edit": "set_value", "constraint": "gap", "value": -2 },
        { "edit": "solve" }
    ] }));
    assert_eq!(built["answer"], "edited", "{built}");
    let asked = ask(
        json!({ "request": "query", "model": built["model"], "queries": [
        { "query": "measure", "constraint": "gap" }, { "query": "describe" }
    ] }),
    );
    let near = |v: &Value, want: f64| (v.as_f64().unwrap() - want).abs() < 1e-12;
    assert!(near(&asked["results"][0], -2.0), "{asked}");
    let rail = (asked["results"][1]["entities"].as_array().unwrap().iter())
        .find(|e| e["entity"] == "rail")
        .unwrap();
    let params = rail["params"].as_array().unwrap();
    let want = [1.0, -2.0, 5.0, -2.0];
    assert!(params.iter().zip(want).all(|(v, w)| near(v, w)), "{rail}");
    let gap = (asked["results"][1]["constraints"]
        .as_array()
        .unwrap()
        .iter())
    .find(|c| c["constraint"] == "gap")
    .unwrap();
    assert_eq!(
        gap["is"]["Offset"]["opposite"],
        json!([false, false]),
        "{gap}"
    );
}
