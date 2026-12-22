//! The inputs the fuzz targets of `fuzz/` keep (C-48), run through what each
//! target runs (`gcs_host::fuzz`), on the stable toolchain and in every test
//! run: the seeds in `fuzz/seeds/<target>/` — the requests the protocol's tests
//! make, of each family, and small documents of the three corpora — and, in
//! `fuzz/regressions/<target>/`, an input a run of the fuzzer found something
//! with, kept once it is mended.

use std::path::{Path, PathBuf};

fn inputs(target: &str) -> Vec<PathBuf> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../fuzz");
    let mut found = Vec::new();
    for dir in ["seeds", "regressions"] {
        let Ok(entries) = std::fs::read_dir(root.join(dir).join(target)) else {
            continue;
        };
        found.extend(entries.map(|e| e.expect("an entry").path()));
    }
    found.sort();
    found
}

/// What a target runs on an input.
type Run<'a> = &'a dyn Fn(&[u8]);

#[test]
fn every_input_of_every_target_goes_through() {
    let targets: [(&str, Run); 4] = [
        ("request_sketch", &|d| {
            gcs_host::fuzz::request_of("sketch", d);
        }),
        ("request_space", &|d| {
            gcs_host::fuzz::request_of("space", d);
        }),
        ("request_assembly", &|d| {
            gcs_host::fuzz::request_of("assembly", d);
        }),
        ("read_document", &|d| gcs_host::fuzz::read_document(d)),
    ];
    for (target, run) in targets {
        let inputs = inputs(target);
        assert!(inputs.len() >= 50, "{target}: {} inputs", inputs.len());
        for path in inputs {
            let data = std::fs::read(&path).expect("an input");
            run(&data);
        }
    }
}
