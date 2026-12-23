//! The C ABI of `gcs`: one request in, one answer out, both JSON (see
//! `gcs_host::agent` for what is asked and answered: edits and queries of a 2D
//! sketch by name, and `gcs::interchange::request`'s solves and diagnoses of
//! every family). The declarations are in `gcs.h`.
//!
//! ```c
//! char *answer = gcs_request("{\"format\":\"gcs\",\"version\":1,\"request\":\"diagnose\",\"model\":{...}}");
//! /* ... read the JSON ... */
//! gcs_free(answer);
//! ```

use std::ffi::{c_char, CStr, CString};

/// Answers `request`, a NUL-terminated JSON text in UTF-8 (bytes that are not
/// UTF-8 are read as U+FFFD), with a NUL-terminated JSON text the host gives
/// back to [`gcs_free`]. A request that cannot be answered is answered as an
/// error with a message; null only for a null request. A panic of the solver is
/// answered as an error too, and does not unwind into the host.
///
/// # Safety
///
/// `request` is null or points to a NUL-terminated string that stays valid
/// for the call.
#[no_mangle]
pub unsafe extern "C" fn gcs_request(request: *const c_char) -> *mut c_char {
    if request.is_null() {
        return std::ptr::null_mut();
    }
    // SAFETY: as the caller promises.
    let text = unsafe { CStr::from_ptr(request) }.to_string_lossy();
    let answer = std::panic::catch_unwind(|| gcs_host::request(&text)).unwrap_or_else(|_| {
        let message = "the solver panicked: please report the request";
        format!(
            "{{\"format\":\"{}\",\"version\":{},\"answer\":\"error\",\"message\":\"{message}\"}}",
            gcs::interchange::FORMAT,
            gcs::interchange::VERSION
        )
    });
    // (JSON text has no NUL in it: a NUL in a string is written `\u0000`.)
    CString::new(answer).map_or(std::ptr::null_mut(), CString::into_raw)
}

/// The version of gcs this library is, as `GCS_VERSION` in `gcs.h` is
/// written (`"0.7.0"`): a static NUL-terminated text, not to be given back to
/// [`gcs_free`]. A host built against one header sees that it is linked to
/// the library of another before it asks anything.
#[no_mangle]
pub extern "C" fn gcs_version() -> *const c_char {
    concat!(env!("CARGO_PKG_VERSION"), "\0").as_ptr().cast()
}

/// Gives back an answer of [`gcs_request`]. Null is nothing to give back.
///
/// # Safety
///
/// `answer` is null or an answer of [`gcs_request`] not given back before.
#[no_mangle]
pub unsafe extern "C" fn gcs_free(answer: *mut c_char) {
    if !answer.is_null() {
        // SAFETY: as the caller promises, it came from `CString::into_raw`.
        drop(unsafe { CString::from_raw(answer) });
    }
}
