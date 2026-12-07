//! A JSON Schema check for the tests, of the keywords the schemas of
//! `gcs::interchange::schema` use, each as draft 2020-12 has it. A keyword it
//! does not know is a panic, not a pass: nothing in a schema goes unchecked.
//! (`format` is an annotation in 2020-12, and is read as one; the ranges of
//! the integers are in `minimum` and `maximum`.)

use std::sync::OnceLock;

use gcs::interchange::{schema, Schema};
use serde_json::{Map, Value};

/// The keywords that say what a value is, the cheap ones first: a value that
/// is not one of a branch of a `oneOf` is told so soon.
const CHECKED: [&str; 14] = [
    "type",
    "const",
    "required",
    "minItems",
    "maxItems",
    "minimum",
    "maximum",
    "additionalProperties",
    "prefixItems",
    "items",
    "properties",
    "$ref",
    "oneOf",
    "anyOf",
];

/// The keywords that only say something about a value.
const ANNOTATIONS: [&str; 6] = [
    "$schema",
    "$defs",
    "title",
    "description",
    "default",
    "format",
];

/// Panics at a keyword of `schema` the check does not know, anywhere in it.
fn known(schema: &Value) {
    let Value::Object(map) = schema else {
        return;
    };
    for (key, rule) in map {
        let key = key.as_str();
        assert!(
            CHECKED.contains(&key) || ANNOTATIONS.contains(&key),
            "a keyword the check does not know: {key}"
        );
        match key {
            "properties" | "$defs" => rule.as_object().unwrap().values().for_each(known),
            "prefixItems" | "oneOf" | "anyOf" => rule.as_array().unwrap().iter().for_each(known),
            "items" | "additionalProperties" => known(rule),
            _ => {}
        }
    }
}

/// Why `value` does not meet `schema`; nothing, if it does.
pub fn errors(schema: &Value, value: &Value) -> Vec<String> {
    let mut out = Vec::new();
    check(schema, schema, value, "", Some(&mut out));
    out
}

/// The schema of `of`, made once.
pub fn of(of: Schema) -> &'static Value {
    static SCHEMAS: OnceLock<Vec<Value>> = OnceLock::new();
    let all = SCHEMAS.get_or_init(|| {
        let all: Vec<Value> = Schema::ALL.iter().map(|&s| schema(s)).collect();
        all.iter().for_each(known);
        all
    });
    &all[Schema::ALL.iter().position(|&s| s == of).unwrap()]
}

/// Panics, saying where and why, unless the JSON `text` meets the schema of
/// `kind`; `what` says what it is.
pub fn assert_meets(kind: Schema, text: &str, what: &str) {
    let value: Value = serde_json::from_str(text).expect("JSON");
    if check(of(kind), of(kind), &value, "", None) {
        return;
    }
    let wrong = errors(of(kind), &value);
    panic!(
        "{what} is not a {}: {:?}",
        kind.name(),
        &wrong[..wrong.len().min(5)]
    );
}

/// Whether `value` meets `schema` (of the schema `root`): with `out`, every
/// reason it does not, at `at`; without, it stops at the first.
fn check(
    root: &Value,
    schema: &Value,
    value: &Value,
    at: &str,
    mut out: Option<&mut Vec<String>>,
) -> bool {
    let map = match schema {
        Value::Object(map) => map,
        Value::Bool(true) => return true,
        Value::Bool(false) => {
            if let Some(out) = out {
                out.push(format!("{at}: nothing may be here"));
            }
            return false;
        }
        _ => panic!("not a schema: {schema}"),
    };
    let mut met = true;
    // The cheap keywords first, then those that look inside.
    let cheap = |key: &str| CHECKED[..7].contains(&key);
    let keys = (map.iter().filter(|(k, _)| cheap(k))).chain(map.iter().filter(|(k, _)| !cheap(k)));
    for (key, rule) in keys {
        let key = key.as_str();
        let mut wrong = |why: String| {
            met = false;
            if let Some(out) = out.as_deref_mut() {
                out.push(format!("{at}: {why}"));
            }
        };
        let here = |name: &dyn std::fmt::Display, out: &Option<&mut Vec<String>>| {
            if out.is_some() {
                format!("{at}/{name}")
            } else {
                String::new()
            }
        };
        match key {
            "type" => {
                let ok = match rule {
                    Value::String(t) => is(t, value),
                    Value::Array(ts) => ts.iter().any(|t| is(t.as_str().unwrap(), value)),
                    _ => panic!("a type: {rule}"),
                };
                if !ok {
                    wrong(format!("{value} is not of type {rule}"));
                }
            }
            "const" => {
                if value != rule {
                    wrong(format!("{value} is not {rule}"));
                }
            }
            "required" => {
                if let Value::Object(v) = value {
                    for name in rule.as_array().unwrap() {
                        if !v.contains_key(name.as_str().unwrap()) {
                            wrong(format!("{name} is missing"));
                        }
                    }
                }
            }
            "minItems" | "maxItems" => {
                if let Value::Array(xs) = value {
                    let bound = rule.as_u64().unwrap() as usize;
                    if (key == "minItems" && xs.len() < bound)
                        || (key == "maxItems" && xs.len() > bound)
                    {
                        wrong(format!("{} items, past the {key} {bound}", xs.len()));
                    }
                }
            }
            "minimum" | "maximum" => {
                if let Some(x) = value.as_f64() {
                    let bound = rule.as_f64().unwrap();
                    if (key == "minimum" && x < bound) || (key == "maximum" && x > bound) {
                        wrong(format!("{x} is past the {key} {bound}"));
                    }
                }
            }
            "additionalProperties" => {
                if let Value::Object(v) = value {
                    let known = map.get("properties").and_then(Value::as_object);
                    for (name, x) in v {
                        if !known.is_some_and(|k: &Map<String, Value>| k.contains_key(name)) {
                            let at = here(name, &out);
                            met &= check(root, rule, x, &at, out.as_deref_mut());
                        }
                    }
                }
            }
            "prefixItems" => {
                if let Value::Array(xs) = value {
                    for (i, (sub, x)) in rule.as_array().unwrap().iter().zip(xs).enumerate() {
                        let at = here(&i, &out);
                        met &= check(root, sub, x, &at, out.as_deref_mut());
                    }
                }
            }
            "items" => {
                if let Value::Array(xs) = value {
                    let before = map
                        .get("prefixItems")
                        .map_or(0, |p| p.as_array().unwrap().len());
                    for (i, x) in xs.iter().enumerate().skip(before) {
                        let at = here(&i, &out);
                        met &= check(root, rule, x, &at, out.as_deref_mut());
                    }
                }
            }
            "properties" => {
                if let Value::Object(v) = value {
                    for (name, sub) in rule.as_object().unwrap() {
                        if let Some(x) = v.get(name) {
                            let at = here(name, &out);
                            met &= check(root, sub, x, &at, out.as_deref_mut());
                        }
                    }
                }
            }
            "$ref" => {
                let path = rule.as_str().unwrap();
                let name = path.strip_prefix("#/$defs/").expect("a local definition");
                let target = root["$defs"].get(name).expect("a definition there is");
                met &= check(root, target, value, at, out.as_deref_mut());
            }
            "oneOf" | "anyOf" => {
                let branches = rule.as_array().unwrap();
                let passing = (branches.iter())
                    .filter(|sub| check(root, sub, value, at, None))
                    .count();
                if passing == 0 || (key == "oneOf" && passing > 1) {
                    met = false;
                    if let Some(out) = out.as_deref_mut() {
                        let n = branches.len();
                        out.push(format!("{at}: meets {passing} of the {n} of {key}"));
                    }
                }
            }
            _ => {}
        }
        if !met && out.is_none() {
            return false;
        }
    }
    met
}

/// Whether `value` is of the JSON Schema type `t`.
fn is(t: &str, value: &Value) -> bool {
    match t {
        "null" => value.is_null(),
        "boolean" => value.is_boolean(),
        "string" => value.is_string(),
        "array" => value.is_array(),
        "object" => value.is_object(),
        "number" => value.is_number(),
        "integer" => value.as_f64().is_some_and(|x| x.fract() == 0.0),
        _ => panic!("a type the check does not know: {t}"),
    }
}
