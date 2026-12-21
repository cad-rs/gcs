//! `cargo xtask corpus throughput [<source>…] [--limit <n>]`: how fast gcs
//! judges and varies the sketches of a corpus, on one thread (C-32).
//!
//! For each 2D sketch, `interchange::evaluate` (a solve on a copy from where
//! it stands, and a diagnosis there: what a reward for what writes sketches
//! is made of); and, of a sketch with a dimension that has a value of its
//! own, `Sketch::solve_variants` of eight variants of the first such, 1% to
//! 8% larger. Each is called off after 10 s (`Stop`), and what is called off
//! counts with the time it took.

use std::time::{Duration, Instant};

use gcs::interchange::{evaluate, Model};
use gcs::{SolveOptions, Stop};

use crate::cases;
use crate::sources::Source;

const LIMIT: Duration = Duration::from_secs(10);

/// Times, and how many of them.
#[derive(Default)]
struct Timed {
    each: Vec<Duration>,
    called_off: usize,
}

impl Timed {
    fn total(&self) -> Duration {
        self.each.iter().sum()
    }

    fn quantile(&mut self, q: f64) -> f64 {
        self.each.sort_unstable();
        let i = ((self.each.len() as f64 - 1.0) * q).round() as usize;
        self.each.get(i).map_or(0.0, |d| d.as_secs_f64() * 1e3)
    }
}

pub fn throughput(source: &Source, limit: Option<usize>) -> Result<(), String> {
    let options = SolveOptions::default();
    let (mut judged, mut varied) = (Timed::default(), Timed::default());
    let (mut converged, mut fully_defined) = (0usize, 0usize);
    let (mut variants, mut variants_converged) = (0usize, 0usize);
    let started = Instant::now();
    cases::each(&source.converted(), limit, |_, model| {
        let Model::Sketch { sketch } = &model else {
            return Ok(());
        };
        let t = Instant::now();
        let e = Stop::after(LIMIT).during(|| evaluate(&model, None, &options));
        judged.each.push(t.elapsed());
        match e {
            Some(e) => {
                converged += usize::from(e.converged);
                fully_defined += usize::from(e.fully_defined);
            }
            None => judged.called_off += 1,
        }
        let dimension = (0..sketch.constraints().len()).find(|&c| {
            sketch.constraint_value(c).is_some_and(|v| v != 0.0)
                && sketch.constraint_expression(c).is_none()
        });
        if let Some(c) = dimension {
            let v = sketch.constraint_value(c).expect("a dimension");
            let each: Vec<Vec<(usize, f64)>> = (1..=8)
                .map(|k| vec![(c, v * (1.0 + 0.01 * f64::from(k)))])
                .collect();
            let t = Instant::now();
            let solved = Stop::after(LIMIT).during(|| sketch.solve_variants(&each, &options));
            varied.each.push(t.elapsed());
            variants += each.len();
            match solved {
                Some(solved) => {
                    variants_converged += solved.iter().filter(|(r, _)| r.converged).count();
                }
                None => varied.called_off += 1,
            }
        }
        if judged.each.len().is_multiple_of(10_000) {
            eprintln!(
                "  {} sketches, {:.0} s",
                judged.each.len(),
                started.elapsed().as_secs_f64()
            );
        }
        Ok(())
    })?;
    let n = judged.each.len();
    if n == 0 {
        println!("  no 2D sketches");
        return Ok(());
    }
    let per_second = |count: usize, t: Duration| count as f64 / t.as_secs_f64().max(1e-9);
    println!(
        "  evaluate: {n} sketches in {:.1} s on one thread: {:.0} a second; median {:.3} ms, 99% {:.2}, called off {}",
        judged.total().as_secs_f64(),
        per_second(n, judged.total()),
        judged.quantile(0.5),
        judged.quantile(0.99),
        judged.called_off
    );
    println!(
        "    converged {converged} ({:.2}%), fully defined {fully_defined} ({:.2}%)",
        100.0 * converged as f64 / n as f64,
        100.0 * fully_defined as f64 / n as f64
    );
    let sets = varied.each.len();
    println!(
        "  solve_variants: {variants} variants of {sets} sketches in {:.1} s on one thread: {:.0} a second; a set of eight: median {:.3} ms, 99% {:.2}, called off {}",
        varied.total().as_secs_f64(),
        per_second(variants, varied.total()),
        varied.quantile(0.5),
        varied.quantile(0.99),
        varied.called_off
    );
    println!(
        "    converged {variants_converged} ({:.2}%)",
        100.0 * variants_converged as f64 / variants.max(1) as f64
    );
    Ok(())
}
