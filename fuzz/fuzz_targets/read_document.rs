//! A document of `gcs::interchange` read: what reads is written, and read and
//! written again the same (see `gcs_host::fuzz::read_document`).
#![no_main]

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    gcs_host::fuzz::read_document(data);
});
