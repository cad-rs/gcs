//! The WebAssembly binding of `gcs`: one request in, one answer out, both JSON
//! (see `gcs::interchange::request` for what is asked and answered).
//!
//! ```sh
//! cargo build -p gcs-wasm --target wasm32-unknown-unknown --release
//! wasm-bindgen --target nodejs --out-dir bindings/wasm/pkg \
//!     target/wasm32-unknown-unknown/release/gcs_wasm.wasm
//! node bindings/wasm/test.mjs
//! ```
//!
//! (`--target web` or `bundler` for a browser; the TypeScript types are made
//! with the JavaScript.)

use wasm_bindgen::prelude::*;

/// Answers a request, a JSON text, with a JSON text: a solve, a diagnosis, or
/// an error with a message.
#[wasm_bindgen]
pub fn request(text: &str) -> String {
    gcs::interchange::request(text)
}
