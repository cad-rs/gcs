//! A request of the assembly family, as the agent protocol takes one: the answer is
//! JSON, and nothing panics (see `gcs_host::fuzz::request_of`).
#![no_main]

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    gcs_host::fuzz::request_of("assembly", data);
});
