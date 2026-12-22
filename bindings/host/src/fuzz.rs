//! What the fuzz targets of `fuzz/` run (C-48), here so that a test on the
//! stable toolchain runs it too, on the inputs `fuzz/corpus/` keeps:
//! `cargo test -p gcs-host --test fuzz_corpus`. Not part of the interface.

use serde_json::Value;

/// A request of `family` (`"sketch"`, `"space"` or `"assembly"`) made of
/// `data`, and its answer, which is JSON whatever `data` is. Read as a JSON
/// object, its family, and that of the model it has, is made `family`, so that
/// what is made of it stays one of that family's; otherwise the text goes as
/// it is.
pub fn request_of(family: &str, data: &[u8]) -> String {
    let text = String::from_utf8_lossy(data);
    let text = match serde_json::from_str::<Value>(&text) {
        Ok(Value::Object(mut asked)) => {
            if asked.contains_key("family") {
                asked.insert("family".into(), family.into());
            }
            if let Some(Value::Object(model)) = asked.get_mut("model") {
                if model.contains_key("family") {
                    model.insert("family".into(), family.into());
                }
            }
            Value::Object(asked).to_string()
        }
        _ => text.into_owned(),
    };
    let answer = crate::request(&text);
    assert!(
        serde_json::from_str::<Value>(&answer).is_ok(),
        "an answer is JSON: {answer}"
    );
    answer
}

/// A document of `gcs::interchange` read from `data`: one that reads is
/// written, and what is written reads back and is written the same again.
pub fn read_document(data: &[u8]) {
    let Ok(text) = std::str::from_utf8(data) else {
        return;
    };
    let Ok(model) = gcs::interchange::Model::from_json(text) else {
        return;
    };
    let once = model.to_json().expect("a model that was read is written");
    let again = gcs::interchange::Model::from_json(&once).expect("what is written reads");
    assert_eq!(
        again.to_json().expect("written"),
        once,
        "what is written is written the same again"
    );
}
