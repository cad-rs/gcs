//! gcs and OndselSolver on the same assemblies, on the same machine (tracking
//! item C-46).
//!
//! Every case of the assembly corpus (its documents, as the corpus's
//! `export_benchmark` writes them) whose constraints OndselSolver has joints
//! for is written as parts, markers and joints, which the driver in `driver/`
//! builds through OndselSolver's ASMT classes and solves as FreeCAD's assembly
//! workbench does (`runPreDrag`). gcs solves the same case from the same poses.
//! One judge, gcs's residual of the case at the poses each solver left, says
//! whether each solved it, whatever each says; OndselSolver's own word is that
//! it threw nothing, which is how FreeCAD tells, and the joints it dropped
//! equations of as redundant are told too. Then a case that is to solve is
//! started again from poses drawn off, the same for both; and a chain of more
//! and more bodies is timed.
//!
//! What becomes of each constraint (markers are frames on a part, or on the
//! assembly, which is the world):
//!
//! - `Fixed`: a fixed joint (with an orientation) or a spherical one (without)
//!   between a marker of the assembly where the body is held and one at the
//!   body's origin;
//! - `Coincident`, `Distance`: a spherical joint, a sphere–sphere joint of that
//!   distance, between markers at the two points;
//! - `Angle`, `Parallel`, `Perpendicular`: an angle joint, a parallel-axes one, a
//!   perpendicular one, between markers whose Z axes are the two directions;
//! - `Concentric`: a cylindrical joint between markers on the two axes;
//! - `PointOnPlane`: a point-in-plane joint;
//! - `Lock`: a fixed joint;
//! - `Joint`: the joint of that kind between markers at its two frames, the
//!   drives of its coordinates folded in: the first marker moved and turned by
//!   what they hold, and the joint what is left free (a revolute joint with
//!   its angle driven is a fixed joint; a cylindrical one with its angle driven
//!   a translational one, with its slide driven a revolute one; a screw is a
//!   cylindrical joint and OndselSolver's screw relation, as FreeCAD has it).
//!
//! Mates of faces, gears, racks, limits and symmetric mates are not given to
//! OndselSolver here, nor a joint driven in only part of a way that leaves
//! something no joint of it says, nor a coordinate driven to two values (a
//! marker has one place).
//!
//! OndselSolver is LGPL: this is outside the workspace and the package, it is
//! not linked with it, and CI does not run it. Run:
//!
//! ```text
//! GCS_BENCHMARK=<dir> cargo test --release --all-features --test assembly_corpus \
//!     export_benchmark -- --ignored
//! (build the driver: driver/CMakeLists.txt)
//! cargo run --release -- <ondsel-run> <dir>/assembly <work> [repeats]
//! ```
//!
//! and its results are recorded in benches/BASELINE.md.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use gcs::interchange::Model;
use gcs::rigid3d::{
    diagnose_assembly, Constraint, ConstraintKind, ConstraintSolver, ConstraintSystem, Coordinate,
    Frame, Joint, PoseSolveOptions,
};
use glam::{DQuat, DVec3};
use serde_json::Value;

/// How near the residual is to be to nothing, for the judge: of an assembly
/// whose bodies are as far as `s` from the origin, 1e-8 · max(1, s).
const JUDGE: f64 = 1e-8;
/// How near two solutions are to be one.
const SAME: f64 = 1e-6;
/// How far the bodies are moved off, and turned (as many radians), and how
/// many times each.
const AMOUNTS: [f64; 3] = [0.1, 0.5, 2.0];
const TRIES: usize = 2;

// ── OndselSolver's side of a case ───────────────────────────────────────────

/// A case as the driver reads it.
#[derive(Default)]
struct Asm {
    lines: Vec<String>,
    markers: usize,
}

fn pose(p: DVec3, q: DQuat) -> String {
    format!(
        "{:e} {:e} {:e} {:e} {:e} {:e} {:e}",
        p.x, p.y, p.z, q.x, q.y, q.z, q.w
    )
}

/// A turn that takes Z to `dir`.
fn along(dir: DVec3) -> DQuat {
    DQuat::from_rotation_arc(DVec3::Z, dir.normalize())
}

impl Asm {
    fn new(positions: &[DVec3], rotations: &[DQuat]) -> Self {
        let lines = (positions.iter().zip(rotations).enumerate())
            .map(|(b, (p, q))| format!("part b{b} {}", pose(*p, *q)))
            .collect();
        Self { lines, markers: 0 }
    }

    /// A marker on `body` (on the assembly: `None`), and its name.
    fn marker(&mut self, body: Option<usize>, at: DVec3, turn: DQuat) -> String {
        let name = format!("m{}", self.markers);
        self.markers += 1;
        let owner = body.map_or("-".to_string(), |b| format!("b{b}"));
        self.lines
            .push(format!("marker {owner} {name} {}", pose(at, turn)));
        match body {
            Some(b) => format!("/OndselAssembly/b{b}/{name}"),
            None => format!("/OndselAssembly/{name}"),
        }
    }

    fn joint(&mut self, kind: &str, name: &str, i: &str, j: &str, fields: &[(&str, f64)]) {
        let mut line = format!("joint {kind} {name} {i} {j}");
        for (field, value) in fields {
            line += &format!(" {field} {value:e}");
        }
        self.lines.push(line);
    }

    fn text(&self) -> String {
        self.lines.join("\n") + "\n"
    }
}

fn variant(kind: &ConstraintKind) -> String {
    let text = format!("{kind:?}");
    text.split([' ', '{', '('])
        .next()
        .unwrap_or("?")
        .to_string()
}

/// A joint with the drives of its coordinates folded in (see the module docs).
#[allow(clippy::too_many_arguments)]
fn joint(
    asm: &mut Asm,
    name: &str,
    body1: usize,
    frame1: Frame,
    body2: usize,
    frame2: Frame,
    joint: Joint,
    driven: &[(Coordinate, f64)],
) -> Result<(), String> {
    use Coordinate::*;
    let has = |c: Coordinate| driven.iter().any(|(d, _)| *d == c);
    let value = |c: Coordinate| {
        (driven.iter())
            .find(|(d, _)| *d == c)
            .map_or(0.0, |(_, v)| *v)
    };
    // A drive is folded into a marker: a coordinate has one value there.
    let twice = |(c, v): &(Coordinate, f64)| driven.iter().any(|(d, w)| d == c && w != v);
    if driven.iter().any(twice) {
        return Err("a coordinate driven to two values".into());
    }
    let mut angle = value(Angle);
    let off = DVec3::new(value(X), value(Y), value(Z));
    let kinds: &[&str] = match joint {
        Joint::Revolute if has(Angle) => &["Fixed"],
        Joint::Revolute => &["Revolute"],
        Joint::Prismatic if has(Z) => &["Fixed"],
        Joint::Prismatic => &["Translational"],
        Joint::Cylindrical => match (has(Angle), has(Z)) {
            (false, false) => &["Cylindrical"],
            (true, false) => &["Translational"],
            (false, true) => &["Revolute"],
            (true, true) => &["Fixed"],
        },
        Joint::Ball => &["Spherical"],
        Joint::Planar => match (has(X), has(Y), has(Angle)) {
            (false, false, false) => &["Planar"],
            (true, true, false) => &["Revolute"],
            (true, true, true) => &["Fixed"],
            (false, false, true) => &["PointInPlane", "NoRotation"],
            _ => return Err("a planar joint driven in part".into()),
        },
        Joint::Universal => match (has(Angle), has(Bend)) {
            (false, false) => &["Universal"],
            (true, true) => &["Fixed"],
            _ => return Err("a universal joint driven in part".into()),
        },
        Joint::Screw { pitch } => match (has(Angle), has(Z)) {
            (false, false) => &["Cylindrical", "Screw"],
            (false, true) => {
                angle = TAU * off.z / pitch;
                &["Fixed"]
            }
            (true, true) => &["Fixed"],
            (true, false) => return Err("a screw driven by its turn".into()),
        },
    };
    let turn = DQuat::from_rotation_z(angle) * DQuat::from_rotation_x(value(Bend));
    let first = asm.marker(
        Some(body1),
        frame1.origin + frame1.rotation * off,
        frame1.rotation * turn,
    );
    // OndselSolver's universal joint holds the Z axes of the two square: that of
    // the second is the second frame's X.
    let second_turn = if kinds == ["Universal"] {
        frame2.rotation * DQuat::from_rotation_y(FRAC_PI_2)
    } else {
        frame2.rotation
    };
    let second = asm.marker(Some(body2), frame2.origin, second_turn);
    for (k, kind) in kinds.iter().enumerate() {
        let own = if kinds.len() > 1 {
            format!("{name}{}", ["a", "b"][k])
        } else {
            name.to_string()
        };
        let pitch = match joint {
            Joint::Screw { pitch } if *kind == "Screw" => vec![("pitch", pitch)],
            _ => Vec::new(),
        };
        asm.joint(kind, &own, &first, &second, &pitch);
    }
    Ok(())
}

/// The case for OndselSolver, or why not.
fn ondsel(
    system: &ConstraintSystem,
    positions: &[DVec3],
    rotations: &[DQuat],
) -> Result<Asm, String> {
    use ConstraintKind as K;
    let mut asm = Asm::new(positions, rotations);
    let mut drives: HashMap<usize, Vec<(Coordinate, f64)>> = HashMap::new();
    for (_, c) in system.active_constraints() {
        match &c.kind {
            K::Drive {
                joint,
                coordinate,
                value,
            } => drives
                .entry(*joint)
                .or_default()
                .push((*coordinate, *value)),
            K::Gear { .. } | K::Rack { .. } | K::Limit { .. } => {
                return Err(format!("a {}", variant(&c.kind)))
            }
            _ => {}
        }
    }
    let still = DQuat::IDENTITY;
    for (i, c) in system.active_constraints() {
        let name = format!("c{i}");
        match &c.kind {
            K::Fixed {
                body,
                position,
                orientation,
            } => {
                let a = asm.marker(None, *position, orientation.unwrap_or(still));
                let b = asm.marker(Some(*body), DVec3::ZERO, still);
                let kind = if orientation.is_some() {
                    "Fixed"
                } else {
                    "Spherical"
                };
                asm.joint(kind, &name, &a, &b, &[]);
            }
            K::Coincident {
                body1,
                point1,
                body2,
                point2,
            } => {
                let a = asm.marker(Some(*body1), *point1, still);
                let b = asm.marker(Some(*body2), *point2, still);
                asm.joint("Spherical", &name, &a, &b, &[]);
            }
            K::Distance {
                body1,
                point1,
                body2,
                point2,
                distance,
            } => {
                let a = asm.marker(Some(*body1), *point1, still);
                let b = asm.marker(Some(*body2), *point2, still);
                asm.joint("SphSph", &name, &a, &b, &[("distanceIJ", *distance)]);
            }
            K::Angle {
                body1,
                dir1,
                body2,
                dir2,
                angle,
            } => {
                let a = asm.marker(Some(*body1), DVec3::ZERO, along(*dir1));
                let b = asm.marker(Some(*body2), DVec3::ZERO, along(*dir2));
                asm.joint("Angle", &name, &a, &b, &[("theIzJz", *angle)]);
            }
            K::Parallel {
                body1,
                dir1,
                body2,
                dir2,
            }
            | K::Perpendicular {
                body1,
                dir1,
                body2,
                dir2,
            } => {
                let a = asm.marker(Some(*body1), DVec3::ZERO, along(*dir1));
                let b = asm.marker(Some(*body2), DVec3::ZERO, along(*dir2));
                let kind = if matches!(c.kind, K::Parallel { .. }) {
                    "ParallelAxes"
                } else {
                    "Perpendicular"
                };
                asm.joint(kind, &name, &a, &b, &[]);
            }
            K::Concentric {
                body1,
                point1,
                dir1,
                body2,
                point2,
                dir2,
            } => {
                let a = asm.marker(Some(*body1), *point1, along(*dir1));
                let b = asm.marker(Some(*body2), *point2, along(*dir2));
                asm.joint("Cylindrical", &name, &a, &b, &[]);
            }
            K::PointOnPlane {
                body1,
                plane_point,
                plane_normal,
                body2,
                point,
            } => {
                let a = asm.marker(Some(*body1), *plane_point, along(*plane_normal));
                let b = asm.marker(Some(*body2), *point, still);
                asm.joint("PointInPlane", &name, &a, &b, &[("offset", 0.0)]);
            }
            K::Lock {
                body1,
                body2,
                translation,
                rotation,
            } => {
                let a = asm.marker(Some(*body1), *translation, *rotation);
                let b = asm.marker(Some(*body2), DVec3::ZERO, still);
                asm.joint("Fixed", &name, &a, &b, &[]);
            }
            K::Joint {
                body1,
                frame1,
                body2,
                frame2,
                joint: kind,
            } => {
                let driven = drives.get(&i).map_or(&[][..], |d| &d[..]);
                joint(
                    &mut asm, &name, *body1, *frame1, *body2, *frame2, *kind, driven,
                )?;
            }
            K::Drive { joint: of, .. } => {
                let kind = system.constraints.get(*of).map(|c| &c.kind);
                if !matches!(kind, Some(K::Joint { .. })) {
                    return Err("a drive of what is no joint".into());
                }
            }
            other => return Err(format!("a {}", variant(other))),
        }
    }
    Ok(asm)
}

/// What OndselSolver made of a case.
#[derive(Clone, Default)]
struct Ondsel {
    solved: bool,
    ms: f64,
    dropped: Vec<String>,
    thrown: String,
    positions: Vec<DVec3>,
    rotations: Vec<DQuat>,
}

/// Each file solved by the driver, `repeats` times; a file it falls over on is
/// left out of what comes back (and the rest run again without it).
fn by_ondsel(
    driver: &Path,
    files: &[PathBuf],
    repeats: usize,
    work: &Path,
) -> HashMap<PathBuf, Ondsel> {
    let mut out: HashMap<PathBuf, Ondsel> = HashMap::new();
    let mut left: Vec<PathBuf> = files.to_vec();
    while !left.is_empty() {
        let list = work.join("list.txt");
        let lines: Vec<String> = left.iter().map(|f| f.display().to_string()).collect();
        fs::write(&list, lines.join("\n") + "\n").expect("the list");
        let results = work.join("results.txt");
        let _ = fs::remove_file(&results);
        let status = Command::new(driver)
            .arg(&list)
            .arg(repeats.to_string())
            .arg(&results)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .expect("the driver runs");
        let text = fs::read_to_string(&results).unwrap_or_default();
        let mut current: Option<(PathBuf, Ondsel)> = None;
        for line in text.lines() {
            let words: Vec<&str> = line.split('\t').collect();
            match words[0] {
                "case" => {
                    if let Some((path, done)) = current.take() {
                        out.insert(path, done);
                    }
                    current = Some((
                        PathBuf::from(words[1]),
                        Ondsel {
                            solved: words[2] == "1",
                            ms: words[3].parse().unwrap_or(f64::NAN),
                            dropped: if words[4] == "-" {
                                Vec::new()
                            } else {
                                words[4].split(',').map(str::to_string).collect()
                            },
                            thrown: words[5].to_string(),
                            ..Ondsel::default()
                        },
                    ));
                }
                // In whatever order it keeps them: by name.
                "part" => {
                    let body: usize = words[1][1..].parse().expect("b<body>");
                    let n: Vec<f64> = words[2..].iter().map(|w| w.parse().unwrap()).collect();
                    let (_, done) = current.as_mut().expect("a case before its parts");
                    if done.positions.len() <= body {
                        done.positions.resize(body + 1, DVec3::NAN);
                        done.rotations.resize(body + 1, DQuat::NAN);
                    }
                    done.positions[body] = DVec3::new(n[0], n[1], n[2]);
                    done.rotations[body] = DQuat::from_xyzw(n[3], n[4], n[5], n[6]).normalize();
                }
                _ => {}
            }
        }
        if let Some((path, done)) = current.take() {
            out.insert(path, done);
        }
        let before = left.len();
        left.retain(|f| !out.contains_key(f));
        if left.len() == before || status.success() {
            // What it fell over on: the first it said nothing of.
            if let Some(first) = left.first().cloned() {
                out.insert(
                    first.clone(),
                    Ondsel {
                        thrown: "the driver fell over".into(),
                        ..Ondsel::default()
                    },
                );
                left.remove(0);
            }
        }
    }
    out
}

// ── the judge and gcs ───────────────────────────────────────────────────────

fn scale(positions: &[DVec3]) -> f64 {
    positions
        .iter()
        .map(|p| p.abs().max_element())
        .fold(1.0, f64::max)
}

/// gcs's residual of the case where the bodies are.
fn residual(system: &ConstraintSystem, positions: &[DVec3], rotations: &[DQuat]) -> f64 {
    let options = PoseSolveOptions {
        max_iterations: 0,
        ..PoseSolveOptions::default()
    };
    (ConstraintSolver::with_options(options))
        .solve_from(system, positions.to_vec(), rotations.to_vec())
        .residual
}

fn met(system: &ConstraintSystem, positions: &[DVec3], rotations: &[DQuat]) -> bool {
    if positions.len() != system.num_components {
        return false;
    }
    let r = residual(system, positions, rotations);
    r.is_finite() && r <= JUDGE * scale(positions)
}

fn same(a: (&[DVec3], &[DQuat]), b: (&[DVec3], &[DQuat])) -> bool {
    if a.0.len() != b.0.len() {
        return false;
    }
    let size = scale(a.0);
    let near =
        a.0.iter()
            .zip(b.0)
            .all(|(p, q)| (*p - *q).length() <= SAME * size);
    let turned = (a.1.iter().zip(b.1)).all(|(p, q)| 2.0 * p.dot(*q).abs().min(1.0).acos() <= SAME);
    near && turned
}

struct Solved {
    met: bool,
    says: bool,
    time: Duration,
    positions: Vec<DVec3>,
    rotations: Vec<DQuat>,
}

fn by_gcs(
    system: &ConstraintSystem,
    positions: &[DVec3],
    rotations: &[DQuat],
    repeats: usize,
) -> Solved {
    let mut times = Vec::new();
    let mut last = None;
    for _ in 0..repeats {
        let t = Instant::now();
        let r = ConstraintSolver::new().solve_from(system, positions.to_vec(), rotations.to_vec());
        times.push(t.elapsed());
        last = Some(r);
    }
    let r = last.expect("solved once");
    times.sort();
    Solved {
        met: met(system, &r.positions, &r.rotations),
        says: r.converged,
        time: times[times.len() / 2],
        positions: r.positions,
        rotations: r.rotations,
    }
}

// ── starts drawn off ────────────────────────────────────────────────────────

struct Uniform(u64);

impl Uniform {
    /// Between −1 and 1.
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }

    fn vector(&mut self) -> DVec3 {
        DVec3::new(self.next(), self.next(), self.next())
    }
}

/// The bodies that a fixed orientation holds: never moved off.
fn grounded(system: &ConstraintSystem) -> Vec<bool> {
    let mut out = vec![false; system.num_components];
    for (_, c) in system.active_constraints() {
        if let ConstraintKind::Fixed {
            body,
            orientation: Some(_),
            ..
        } = c.kind
        {
            out[body] = true;
        }
    }
    out
}

fn drawn_off(
    system: &ConstraintSystem,
    positions: &[DVec3],
    rotations: &[DQuat],
    amount: f64,
    rng: &mut Uniform,
) -> (Vec<DVec3>, Vec<DQuat>) {
    let held = grounded(system);
    let mut p = positions.to_vec();
    let mut r = rotations.to_vec();
    for b in 0..p.len() {
        if !held[b] {
            p[b] += rng.vector() * amount;
            r[b] = (r[b] * DQuat::from_scaled_axis(rng.vector() * amount)).normalize();
        }
    }
    (p, r)
}

// ── a chain, for how the two scale ──────────────────────────────────────────

/// k bodies, each held to the one before by two coincidences and an angle
/// (the corpus's chain family, longer).
fn chain(k: usize) -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(1);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let mut base = 0;
    for i in 0..k {
        let body = s.num_components;
        s.num_components += 1;
        let t = DVec3::new((i % 5) as f64 * 2.0, (i / 5) as f64 * 1.5, 1.0);
        s.add_constraint(Constraint::coincident(base, t, body, DVec3::ZERO));
        s.add_constraint(Constraint::coincident(
            base,
            DVec3::new(t.x + 2.0, t.y, t.z),
            body,
            DVec3::new(2.0, 0.0, 0.0),
        ));
        s.add_constraint(Constraint::angle(
            base,
            DVec3::new(0.0, 1.0, 0.0),
            body,
            DVec3::new(0.0, 0.0, 1.0),
            FRAC_PI_2,
        ));
        base = body;
    }
    s
}

// ── the run ─────────────────────────────────────────────────────────────────

struct Case {
    id: String,
    family: String,
    expect: String,
    system: ConstraintSystem,
    positions: Vec<DVec3>,
    rotations: Vec<DQuat>,
}

fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1e3
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let driver = PathBuf::from(args.get(1).expect("the driver"));
    let docs = PathBuf::from(args.get(2).expect("the corpus's documents"));
    let work = PathBuf::from(args.get(3).expect("a directory to work in"));
    let repeats: usize = args.get(4).map_or(5, |r| r.parse().unwrap());
    fs::create_dir_all(&work).expect("the work directory");
    let manifest: Value = serde_json::from_str(
        &fs::read_to_string(docs.join("manifest.json")).expect("the manifest"),
    )
    .unwrap();

    let mut skipped: BTreeMap<String, usize> = BTreeMap::new();
    let mut cases = Vec::new();
    let mut files = Vec::new();
    // `VS_ONLY=<prefix>[,<prefix>…]`: those cases alone, each told of, and no
    // chain (to look into a few).
    let only = std::env::var("VS_ONLY").ok();
    for entry in manifest["cases"].as_array().unwrap() {
        let id = entry["id"].as_str().unwrap().to_string();
        if (only.as_ref()).is_some_and(|o| !o.split(',').any(|o| id.starts_with(o))) {
            continue;
        }
        let text = fs::read_to_string(docs.join(format!("{id}.json"))).expect("the document");
        let Ok(Model::Assembly {
            system,
            positions,
            rotations,
        }) = Model::from_json(&text)
        else {
            panic!("{id} is no assembly");
        };
        match ondsel(&system, &positions, &rotations) {
            Ok(asm) => {
                let file = work.join(format!("{id}.ond"));
                fs::write(&file, asm.text()).expect("written");
                files.push(file);
                cases.push(Case {
                    id,
                    family: entry["family"].as_str().unwrap().to_string(),
                    expect: entry["expect"].as_str().unwrap().to_string(),
                    system: *system,
                    positions,
                    rotations,
                });
            }
            Err(why) => *skipped.entry(why).or_default() += 1,
        }
    }
    println!(
        "gcs (this tree) and OndselSolver (FreeCAD's fork) on the assembly corpus, {repeats} repeats, the median"
    );
    println!(
        "\nnot given to OndselSolver: {}",
        skipped.values().sum::<usize>()
    );
    for (why, n) in &skipped {
        println!("  {n:>4}  {why}");
    }

    let results = by_ondsel(&driver, &files, repeats, &work);
    // expect -> counts
    let mut solved: BTreeMap<String, BTreeMap<&str, usize>> = BTreeMap::new();
    let mut times: BTreeMap<String, (usize, f64, f64)> = BTreeMap::new();
    let mut ratios = Vec::new();
    let mut notes = Vec::new();
    let mut references = Vec::new();
    for (case, file) in cases.iter().zip(&files) {
        let o = results.get(file).cloned().unwrap_or_default();
        let g = by_gcs(&case.system, &case.positions, &case.rotations, repeats);
        let o_met = met(&case.system, &o.positions, &o.rotations);
        let row = solved.entry(case.expect.clone()).or_default();
        let mut count = |what| *row.entry(what).or_default() += 1;
        count("cases");
        if g.met {
            count("gcs");
        }
        if g.says {
            count("gcs says");
        }
        if o.solved {
            count("ondsel says");
        }
        if o_met {
            count("ondsel");
        }
        if o.solved && !o_met {
            count("ondsel says, not met");
        }
        if !o.dropped.is_empty() {
            count("ondsel dropped");
        }
        if g.met && o_met && case.expect != "under" {
            if same((&g.positions, &g.rotations), (&o.positions, &o.rotations)) {
                count("same");
            } else {
                count("other");
                notes.push(format!("{} ({}): another solution", case.id, case.expect));
            }
        }
        let at = if g.met {
            (&g.positions, &g.rotations)
        } else {
            (&case.positions, &case.rotations)
        };
        let d = diagnose_assembly(&case.system, at.0, at.1);
        if !d.redundant.is_empty() || !d.partially_redundant.is_empty() {
            count("gcs redundant");
        }
        if !d.conflicting.is_empty() {
            count("gcs conflict");
        }
        if g.met != o_met || o.solved != o_met {
            let r = if o.positions.len() == case.system.num_components {
                residual(&case.system, &o.positions, &o.rotations)
            } else {
                f64::NAN
            };
            notes.push(format!(
                "{} ({}): gcs {}; OndselSolver met {o_met} (residual {r:.2e}), says {} ({}), dropped {}",
                case.id,
                case.expect,
                g.met,
                o.solved,
                o.thrown,
                o.dropped.len()
            ));
        }
        if g.met && o_met {
            let t = times.entry(case.family.clone()).or_default();
            t.0 += 1;
            t.1 += ms(g.time);
            t.2 += o.ms;
            ratios.push(o.ms / ms(g.time));
        }
        references.push((g, o_met.then_some(o)));
    }
    println!(
        "\nsolved, by the judge (expect: cases | gcs | OndselSolver | it says solved | of which not met |"
        );
    println!("  both the same solution | another | OndselSolver dropped equations | gcs finds redundant | gcs finds a conflict)");
    for (expect, row) in &solved {
        let n = |what: &str| row.get(what).copied().unwrap_or(0);
        println!(
            "  {expect:<10} {:>4} | {:>4} | {:>4} | {:>4} | {:>4} | {:>4} | {:>4} | {:>4} | {:>4} | {:>4}",
            n("cases"),
            n("gcs"),
            n("ondsel"),
            n("ondsel says"),
            n("ondsel says, not met"),
            n("same"),
            n("other"),
            n("ondsel dropped"),
            n("gcs redundant"),
            n("gcs conflict"),
        );
    }
    println!("\ncold solve, both solved (family: cases | gcs ms | OndselSolver ms, summed)");
    for (family, (n, g, o)) in &times {
        println!("  {family:<10} {n:>4} | {g:>9.3} | {o:>9.3}");
    }
    ratios.sort_by(f64::total_cmp);
    if !ratios.is_empty() {
        let geo = (ratios.iter().map(|r| r.ln()).sum::<f64>() / ratios.len() as f64).exp();
        println!(
            "  OndselSolver / gcs per case: geometric mean {geo:.2}, median {:.2}, from {:.2} to {:.2}",
            ratios[ratios.len() / 2],
            ratios[0],
            ratios[ratios.len() - 1]
        );
    }

    if only.is_some() {
        for note in &notes {
            println!("  {note}");
        }
        for ((case, (g, _)), file) in cases.iter().zip(&references).zip(&files) {
            println!("{}: gcs {:?} {:?}", case.id, g.positions, g.rotations);
            if let Some(o) = results.get(file) {
                println!("  OndselSolver {:?} {:?}", o.positions, o.rotations);
            }
            let text = fs::read_to_string(file).unwrap();
            for line in text.lines() {
                println!("    {line}");
            }
        }
    }
    // The cases to solve that gcs solved, from its solution drawn off: as near
    // as an edit starts from, or far.
    let mut rng = Uniform(0x6f6e_6473_656c);
    let mut starts = Vec::new();
    let mut off_files = Vec::new();
    for (k, (case, (g, _))) in cases.iter().zip(&references).enumerate() {
        if case.expect != "solve" || !g.met {
            continue;
        }
        for (a, amount) in AMOUNTS.iter().enumerate() {
            for t in 0..TRIES {
                let (p, r) = drawn_off(&case.system, &g.positions, &g.rotations, *amount, &mut rng);
                let asm = ondsel(&case.system, &p, &r).expect("given before");
                let file = work.join(format!("{}-off{a}-{t}.ond", case.id));
                fs::write(&file, asm.text()).expect("written");
                off_files.push(file);
                starts.push((k, a, p, r));
            }
        }
    }
    let off = by_ondsel(&driver, &off_files, 1, &work);
    let mut far = [[0usize; 7]; AMOUNTS.len()];
    let mut far_families: BTreeMap<String, [usize; 3]> = BTreeMap::new();
    for ((k, a, p, r), file) in starts.iter().zip(&off_files) {
        let case = &cases[*k];
        let (g, _) = &references[*k];
        let fg = by_gcs(&case.system, p, r, 1);
        let fo = off.get(file).cloned().unwrap_or_default();
        let fo_met = met(&case.system, &fo.positions, &fo.rotations);
        let row = &mut far[*a];
        row[0] += 1;
        row[1] += usize::from(fg.met);
        let g_back = fg.met && same((&g.positions, &g.rotations), (&fg.positions, &fg.rotations));
        row[2] += usize::from(g_back);
        row[3] += usize::from(fo_met);
        let o_back = fo_met && same((&g.positions, &g.rotations), (&fo.positions, &fo.rotations));
        row[4] += usize::from(o_back);
        row[5] += usize::from(fo.solved && !fo_met);
        row[6] += usize::from(!fo.dropped.is_empty());
        if only.is_some() {
            let r = if fo.positions.len() == case.system.num_components {
                residual(&case.system, &fo.positions, &fo.rotations)
            } else {
                f64::NAN
            };
            println!(
                "{} off {}: gcs {} back {g_back}; OndselSolver met {fo_met} (residual {r:.2e}) back {o_back}, says {} ({}), dropped {:?}, {} parts",
                case.id, AMOUNTS[*a], fg.met, fo.solved, fo.thrown, fo.dropped, fo.positions.len()
            );
        }
        if *a == AMOUNTS.len() - 1 {
            let f = far_families.entry(case.family.clone()).or_default();
            f[0] += 1;
            f[1] += usize::from(g_back);
            f[2] += usize::from(o_back);
        }
    }
    println!("\nfrom gcs's solution drawn off, the cases to solve, back there or not");
    println!(
        "  (amount: starts | gcs solved, back | OndselSolver solved, back, says solved but not, dropped equations)"
    );
    for (a, row) in far.iter().enumerate() {
        println!(
            "  {:>4}: {:>5} | {:>5} {:>5} | {:>5} {:>5} {:>5} {:>5}",
            AMOUNTS[a], row[0], row[1], row[2], row[3], row[4], row[5], row[6]
        );
    }
    println!(
        "  by family, drawn off by {} (family: starts | gcs back | OndselSolver back)",
        AMOUNTS[AMOUNTS.len() - 1]
    );
    for (family, f) in &far_families {
        println!("    {family:<10} {:>4} | {:>4} | {:>4}", f[0], f[1], f[2]);
    }

    if only.is_some() {
        return;
    }
    println!("\nnotes: {}", notes.len());
    for note in &notes {
        println!("  {note}");
    }

    println!(
        "\na chain of bodies, from its solution drawn off by {} (bodies: gcs ms met | OndselSolver ms met)",
        AMOUNTS[0]
    );
    // Longer is hours for OndselSolver (200 bodies: 2.4 h; 500 had not come
    // back after 10 h): see benches/BASELINE.md.
    for k in [20usize, 50, 100] {
        let system = chain(k);
        let (p, r) = ConstraintSolver::seed_fixed(&system);
        let solution = ConstraintSolver::new().solve_from(&system, p, r);
        let (p, r) = drawn_off(
            &system,
            &solution.positions,
            &solution.rotations,
            AMOUNTS[0],
            &mut rng,
        );
        let g = by_gcs(&system, &p, &r, repeats);
        let asm = ondsel(&system, &p, &r).expect("a chain");
        let file = work.join(format!("chain-{k}.ond"));
        fs::write(&file, asm.text()).expect("written");
        // Minutes a solve from 100 bodies on: once.
        let times = if k >= 100 { 1 } else { repeats };
        let o = by_ondsel(&driver, std::slice::from_ref(&file), times, &work);
        let o = o.get(&file).cloned().unwrap_or_default();
        let o_met = met(&system, &o.positions, &o.rotations);
        println!(
            "  {k:>4}: {:>9.2} {} | {:>9.2} {o_met} ({}), dropped equations of {} joints",
            ms(g.time),
            g.met,
            o.ms,
            o.thrown,
            o.dropped.len()
        );
    }
}
