//! `gcs-eval [--reference <ref.json>] <model.json>…`: what each model comes to,
//! solved where it stands (see `gcs::interchange::evaluate`): whether it
//! solves, the freedoms left, how many constraints are redundant and how many
//! conflict, whether it is fully defined; and, with a reference, how like it a
//! 2D sketch is by the names they share. For a benchmark of sketches written by
//! something else, against what they were to be.
//!
//! It prints one line of JSON a file, `{"file": …, "family": …, …}`. The exit
//! code is 0 when every file was read, and 2 when one could not be.

use std::process::ExitCode;

use gcs::interchange::{evaluate, Model};
use gcs::SolveOptions;

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|a| a == "-h" || a == "--help") {
        eprintln!("usage: gcs-eval [--reference <ref.json>] <model.json>…");
        eprintln!("Solves each model and says what it comes to, against the reference if given.");
        return ExitCode::from(2);
    }
    let reference = match args.iter().position(|a| a == "--reference") {
        Some(at) if at + 1 < args.len() => {
            let file = args.remove(at + 1);
            args.remove(at);
            match read(&file) {
                Ok(model) => Some(model),
                Err(e) => {
                    eprintln!("{file}: {e}");
                    return ExitCode::from(2);
                }
            }
        }
        Some(_) => {
            eprintln!("--reference needs a file");
            return ExitCode::from(2);
        }
        None => None,
    };
    let mut code = 0;
    for file in &args {
        match read(file) {
            Ok(model) => {
                let e = evaluate(&model, reference.as_ref(), &SolveOptions::default());
                let mut line = serde_json::to_value(&e).expect("JSON");
                line["file"] = file.as_str().into();
                println!("{line}");
            }
            Err(e) => {
                println!(
                    "{}",
                    serde_json::json!({ "file": file, "error": e.to_string() })
                );
                code = 2;
            }
        }
    }
    ExitCode::from(code)
}

fn read(file: &str) -> Result<Model, Box<dyn std::error::Error>> {
    Ok(Model::from_json(&std::fs::read_to_string(file)?)?)
}
