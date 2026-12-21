//! The C ABI called as C calls it: pointers in and out.

use std::ffi::{CStr, CString};

use gcs_c::{gcs_free, gcs_request, gcs_version};

/// The answer to `request`, given back after it is read.
fn ask(request: &str) -> serde_json::Value {
    let asked = CString::new(request).unwrap();
    // SAFETY: a valid C string; the answer is read and given back once.
    unsafe {
        let answer = gcs_request(asked.as_ptr());
        assert!(!answer.is_null());
        let text = CStr::from_ptr(answer).to_str().unwrap().to_owned();
        gcs_free(answer);
        serde_json::from_str(&text).unwrap()
    }
}

#[test]
fn a_request_is_answered_through_the_abi() {
    // Two points, the first held, five apart.
    let mut sk = gcs::Sketch::new();
    let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(3.0, 1.0));
    sk.add_constraint(gcs::Constraint::fix_point(a, 0.0, 0.0));
    sk.add_constraint(gcs::Constraint::point_distance(a, b, 5.0));
    let model = gcs::interchange::Model::Sketch {
        sketch: Box::new(sk),
    };
    let doc: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    let request = serde_json::json!({
        "format": "gcs",
        "version": 1,
        "request": "solve",
        "model": doc["model"],
        "call": { "call": "solve", "options": gcs::SolveOptions::default() },
    });
    let answer = ask(&request.to_string());
    assert_eq!(answer["answer"], "solved", "{answer}");
    let params = answer["model"]["sketch"]["params"].as_array().unwrap();
    let (x, y) = (params[2].as_f64().unwrap(), params[3].as_f64().unwrap());
    assert!((x.hypot(y) - 5.0).abs() < 1e-9);

    let broken = ask("not json");
    assert_eq!(broken["answer"], "error");
    // SAFETY: null is allowed in both.
    unsafe {
        assert!(gcs_request(std::ptr::null()).is_null());
        gcs_free(std::ptr::null_mut());
    }
}

/// The header declares what the library exports.
#[test]
fn the_header_declares_the_functions() {
    let header = include_str!("../gcs.h");
    assert!(header.contains("char *gcs_request(const char *request);"));
    assert!(header.contains("void gcs_free(char *answer);"));
}

/// The library says its version, which is the header's.
#[test]
fn the_version_is_the_library_s_and_the_header_s() {
    // SAFETY: a static NUL-terminated text.
    let version = unsafe { CStr::from_ptr(gcs_version()) }.to_str().unwrap();
    assert_eq!(version, env!("CARGO_PKG_VERSION"));
    let header = include_str!("../gcs.h");
    assert!(
        header.contains(&format!("#define GCS_VERSION \"{version}\"")),
        "gcs.h says another version than {version}"
    );
}
