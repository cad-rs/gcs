//! `cargo xtask corpus <command> [<source>…]`: the real corpora gcs is
//! measured on (tracking item C-47).
//!
//! Every corpus gcs's tests generate is made by gcs's own code. These are
//! not: assemblies and sketches people drew in a CAD system, published by
//! others. `sources.toml` pins each (where its files are, how large, their
//! SHA-256, or the commit of the git repository they are in; its licence,
//! whether its cases may be put in this repository and whether it may be
//! used commercially). The files, and the cases converted
//! from them, are kept outside the repository: `GCS_CORPUS_DIR`, or a
//! `gcs-corpus` folder in the user's cache.
//!
//! ```text
//! cargo xtask corpus list                     the sources, and what of each is here
//! cargo xtask corpus fetch [<source>…]        download what is not here, and check it
//! cargo xtask corpus verify [<source>…]       check again what is here
//! cargo xtask corpus update [<source>…]       what upstream has now, against the pins
//! cargo xtask corpus census [<source>…] [--limit <n>]
//!                                             count what the sketches hold (kinds of
//!                                             entity and constraint, references outside,
//!                                             expressions, units)
//! cargo xtask corpus convert [<source>…] [--limit <n>] [--files]
//!                                             write the cases as gcs documents
//! cargo xtask corpus report [<source>…] [--limit <n>]
//!                                             measure gcs on the converted cases
//! cargo xtask corpus throughput [<source>…] [--limit <n>]
//!                                             how fast the 2D sketches are
//!                                             evaluated and varied, on one thread
//! cargo xtask corpus sample <source> <n>      copy n cases into tests/ (only a
//!                                             source that may be redistributed)
//! cargo xtask corpus show <source> <id>       a sketch a case was converted from,
//!                                             as the source has it
//! ```
//!
//! The report takes half as many cases at a time as the machine has threads.
//! `XTASK_ONLY=<id>[,<id>…]` reports only the cases whose ids contain one of
//! those; `XTASK_DETAIL=1` prints each constraint the case as stored does not
//! meet and each solve again that failed; `XTASK_UNSOLVED=<file>` writes a
//! line for each case met as stored with no conflict that did not solve
//! again: the amount it was drawn off by, its id, its bodies or entities and
//! why;
//! `XTASK_PARAMETERS=1` has the census print the parameter ids too.
//!
//! With no source named, every one. A source that may be used only for
//! non-commercial research is fetched and converted only with
//! `--non-commercial-research` (none is listed now).
//!
//! The converted cases are a gzipped line of JSON each, with a gcs document
//! (`converted/<source>/cases.jsonl.gz`, see `cases.rs`); with `--files`
//! also laid out as the corpora's `export_benchmark` writes them
//! (`converted/<source>/files/`: a `manifest.json` and a document for each
//! case), so that the tools in `tools/` run on them as they are.

mod automate;
mod cases;
mod fcsketch;
mod fetch;
mod freecad;
mod github;
mod onshape;
mod report;
mod sample;
mod sketchgraphs;
mod slvsketch;
mod solvespace;
mod sources;
mod throughput;

use std::process::ExitCode;

use sources::{Format, Source};

struct Options {
    command: String,
    names: Vec<String>,
    limit: Option<usize>,
    files: bool,
    non_commercial: bool,
}

fn options() -> Result<Options, String> {
    let mut args = std::env::args().skip(1);
    match args.next().as_deref() {
        Some("corpus") => {}
        _ => {
            return Err(
                "usage: cargo xtask corpus <command> [<source>…] (help: cargo xtask corpus help)"
                    .into(),
            )
        }
    }
    let command = args.next().unwrap_or_else(|| "help".into());
    let mut out = Options {
        command,
        names: Vec::new(),
        limit: None,
        files: false,
        non_commercial: false,
    };
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--limit" => {
                let n = args.next().ok_or("--limit wants a number")?;
                out.limit = Some(
                    n.parse()
                        .map_err(|_| format!("--limit {n}: not a number"))?,
                );
            }
            "--non-commercial-research" => out.non_commercial = true,
            "--files" => out.files = true,
            other if other.starts_with("--") => return Err(format!("{other}: no such option")),
            other => out.names.push(other.to_string()),
        }
    }
    Ok(out)
}

/// The sources named, or all; refusing one only for non-commercial research
/// where that was not said.
fn chosen<'a>(
    all: &'a [Source],
    options: &Options,
    using: bool,
) -> Result<Vec<&'a Source>, String> {
    let mut out = Vec::new();
    if options.names.is_empty() {
        out.extend(all.iter());
    } else {
        for name in &options.names {
            let source = (all.iter().find(|s| &s.name == name))
                .ok_or_else(|| format!("{name}: no such source (cargo xtask corpus list)"))?;
            out.push(source);
        }
    }
    if using && !options.non_commercial {
        if let Some(s) = out.iter().find(|s| !s.commercial) {
            return Err(format!(
                "{}: only for non-commercial research ({}); say --non-commercial-research to use it so",
                s.name, s.licence
            ));
        }
    }
    Ok(out)
}

fn run() -> Result<(), String> {
    let options = options()?;
    let manifest = sources::load()?;
    let all = &manifest.sources;
    match options.command.as_str() {
        "list" => {
            println!("corpora in {}", sources::cache_dir().display());
            for s in all {
                let (files, here) = match github::pin(s) {
                    Some(_) => match github::here(s) {
                        Some((n, here)) => (n.to_string(), here),
                        None => ("?".into(), 0),
                    },
                    None => (
                        s.files.len().to_string(),
                        (s.files.iter())
                            .filter(|f| s.downloads().join(&f.name).exists())
                            .count(),
                    ),
                };
                let converted = s.converted().join("manifest.json").exists();
                println!(
                    "{:<16} {} files, {} here; converted: {}\n                 {} ({})\n                 licence: {}; into the repository: {}; commercial use: {}",
                    s.name,
                    files,
                    here,
                    if converted { "yes" } else { "no" },
                    s.title,
                    s.homepage,
                    s.licence,
                    if s.redistribute { "yes" } else { "no" },
                    if s.commercial { "yes" } else { "no" },
                );
            }
        }
        "fetch" => {
            for s in chosen(all, &options, true)? {
                println!("{}", s.name);
                fetch::fetch(s)?;
            }
        }
        "verify" => {
            for s in chosen(all, &options, false)? {
                println!("{}", s.name);
                fetch::verify(s)?;
            }
        }
        "update" => {
            for s in chosen(all, &options, false)? {
                println!("{}", s.name);
                fetch::update(s)?;
            }
        }
        "convert" => {
            for s in chosen(all, &options, true)? {
                println!("{}", s.name);
                match s.format {
                    Format::Automate => automate::convert(s, options.limit, options.files)?,
                    Format::Sketchgraphs => sketchgraphs::convert(s, options.limit, options.files)?,
                    Format::Freecad => freecad::convert(s, options.limit, options.files)?,
                    Format::Solvespace => solvespace::convert(s, options.limit, options.files)?,
                }
            }
        }
        "census" => {
            for s in chosen(all, &options, true)? {
                println!("{}", s.name);
                match s.format {
                    Format::Sketchgraphs => sketchgraphs::census(s, options.limit)?,
                    Format::Freecad => freecad::census(s, options.limit)?,
                    Format::Solvespace => solvespace::census(s, options.limit)?,
                    Format::Automate => {
                        println!("  (convert says what its assemblies are made of)")
                    }
                }
            }
        }
        "throughput" => {
            for s in chosen(all, &options, true)? {
                println!("{}", s.name);
                throughput::throughput(s, options.limit)?;
            }
        }
        "report" => {
            for s in chosen(all, &options, true)? {
                println!("{}", s.name);
                report::report(s, options.limit)?;
            }
        }
        "sample" => {
            let [name, n] = &options.names[..] else {
                return Err("usage: cargo xtask corpus sample <source> <n>".into());
            };
            let n: usize = n.parse().map_err(|_| format!("{n}: not a number"))?;
            let source = (all.iter().find(|s| &s.name == name))
                .ok_or_else(|| format!("{name}: no such source"))?;
            println!("{}", source.name);
            sample::sample(source, n)?;
        }
        "show" => {
            let [name, id] = &options.names[..] else {
                return Err("usage: cargo xtask corpus show <source> <id>".into());
            };
            let source = (all.iter().find(|s| &s.name == name))
                .ok_or_else(|| format!("{name}: no such source"))?;
            match source.format {
                Format::Sketchgraphs => sketchgraphs::show(source, id)?,
                Format::Freecad => freecad::show(source, id)?,
                Format::Solvespace => solvespace::show(source, id)?,
                Format::Automate => {
                    return Err(format!(
                        "{name}: show is for sketches (its convert says more)"
                    ))
                }
            }
        }
        "help" | "--help" | "-h" => {
            let docs = include_str!("main.rs");
            let usage: Vec<&str> = (docs.lines())
                .skip_while(|l| !l.starts_with("//! ```text"))
                .skip(1)
                .take_while(|l| !l.starts_with("//! ```"))
                .map(|l| l.trim_start_matches("//! "))
                .collect();
            println!("{}", usage.join("\n"));
        }
        other => {
            return Err(format!(
                "{other}: no such command (cargo xtask corpus help)"
            ))
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(why) => {
            eprintln!("error: {why}");
            ExitCode::FAILURE
        }
    }
}
