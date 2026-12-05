//! `gcs-replay <log.json>…`: make the solve of each log again, and say whether
//! it came out as logged, to the last bit (see `gcs::interchange`).
//!
//! For each file it prints the family and the call, what was logged and what
//! the replay gave, the differences if there are any, and a diagnosis of the
//! system as it was before the solve. The exit code is 0 when every replay came
//! out as logged, 1 when one did not, and 2 when a file could not be read.

use std::process::ExitCode;

use gcs::interchange::{Model, Outcome, SolveLog};

fn main() -> ExitCode {
    let files: Vec<String> = std::env::args().skip(1).collect();
    if files.is_empty() || files.iter().any(|f| f == "-h" || f == "--help") {
        eprintln!("usage: gcs-replay <log.json>…");
        eprintln!("Makes the solve of each log again and compares it with what was logged.");
        return ExitCode::from(2);
    }
    let mut worst = 0;
    for file in &files {
        let code = match replay(file) {
            Ok(true) => 0,
            Ok(false) => 1,
            Err(e) => {
                println!("{file}: {e}");
                2
            }
        };
        worst = worst.max(code);
    }
    ExitCode::from(worst)
}

/// Whether the log in `file` replays as logged.
fn replay(file: &str) -> Result<bool, Box<dyn std::error::Error>> {
    let text = std::fs::read_to_string(file)?;
    let log = SolveLog::from_json(&text)?;
    let (again, _) = log.replay()?;
    println!("{file}: {} {}", log.model.family(), log.call.name());
    println!("  logged:   {}", summary(&log.outcome));
    println!("  replayed: {}", summary(&again));
    let differences = log.outcome.differences(&again);
    if differences.is_empty() {
        println!("  the same, to the last bit");
    }
    for d in &differences {
        println!("  differs: {d}");
    }
    println!("  before the solve: {}", diagnosis(&log.model));
    Ok(differences.is_empty())
}

fn summary(o: &Outcome) -> String {
    format!(
        "{:?}, converged {}, {} iterations, residual {:e}, level {}",
        o.status, o.converged, o.iterations, o.residual, o.satisfied_level
    )
}

fn diagnosis(model: &Model) -> String {
    let (dof, redundant, conflicting) = match model {
        Model::Sketch { sketch } => {
            let d = sketch.diagnose();
            (d.dof, d.redundant, d.conflicting)
        }
        Model::Space { sketch } => {
            let d = sketch.diagnose();
            (d.dof, d.redundant, d.conflicting)
        }
        Model::Assembly {
            system,
            positions,
            rotations,
        } => {
            let d = gcs::rigid3d::diagnose_assembly(system, positions, rotations);
            (d.dof, d.redundant, d.conflicting)
        }
    };
    format!("{dof} degrees of freedom, redundant {redundant:?}, conflicting {conflicting:?}")
}
