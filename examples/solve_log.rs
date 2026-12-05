//! A solve logged, written to a file, read back and made again, the same to the
//! last bit: what a host sends with a report of a solve that went wrong.
//!
//! `cargo run --example solve_log --features serde`, then
//! `cargo run --features serde --bin gcs-replay -- <the file it names>`

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::interchange::{Call, SolveLog};
use gcs::{Sketch, SolveOptions};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 3.0, 1.0);
    let circle = sk.add_circle(4.0, -1.5, 1.0);
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), 0.0, 0.0));
    sk.add_constraint(Constraint::Tangent { circle, line });
    sk.add_constraint(Constraint::Radius {
        circle,
        radius: 2.0,
    });

    // Where the host would call `sk.solve_with(&options)`:
    let (result, log) = SolveLog::sketch(&mut sk, Call::solve(SolveOptions::default()));
    println!("solved: {:?}", result.status);

    let path = std::env::temp_dir().join("gcs-solve-log.json");
    std::fs::write(&path, log.to_json()?)?;
    println!("logged to {}", path.display());

    let read = SolveLog::from_json(&std::fs::read_to_string(&path)?)?;
    let (again, _) = read.replay()?;
    println!(
        "replayed the same to the last bit: {}",
        again.same(&log.outcome)
    );
    Ok(())
}
