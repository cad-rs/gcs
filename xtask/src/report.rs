//! What gcs makes of the converted cases of a source.
//!
//! For an assembly (the poses its CAD system left it in, which met its
//! mates there):
//!
//! - **as stored**: the residual of the case at those poses, as gcs reads
//!   its constraints; and of each constraint alone, by kind, so that a kind
//!   read otherwise than the CAD system meant shows;
//! - **diagnosis** there: the freedoms left, redundancy, conflict;
//! - **solved again** from those poses drawn off (each body not fixed moved
//!   by up to the amount times the assembly's size and turned by up to the
//!   amount in radians, about each axis): whether it solves (to 1e-9 of the
//!   size, or the solver's tolerance where that is more), and comes back to
//!   them where nothing is left free; counted apart for the cases met as
//!   stored with no conflict, which are the ones that have to solve, and
//!   those of them that did not listed; a solve is called off at `LIMIT`;
//!   why those did not, by amount (see `why_not_assembly`, `why_not`);
//! - **time**: the solve from the poses drawn off by the least amount, and
//!   the diagnosis, each case on one thread with others busy beside it; a
//!   diagnosis is called off at `LIMIT` too, and its case is then not solved
//!   again.
//!
//! A sketch the same, its entities for the bodies: every number of it that
//! is not held drawn off by up to the amount times its size.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Mutex};
use std::time::{Duration, Instant};

use gcs::interchange::Model;
use gcs::numerics::RESIDUAL_TOL;
use gcs::rigid3d::{
    diagnose_assembly, Constraint, ConstraintKind, ConstraintSolver, ConstraintSystem,
    PoseSolveOptions,
};
use gcs::{EntityKind, FailurePolicy, Sketch, SolveOptions, SolveStatus, Stop};
use glam::{DQuat, DVec3};

use crate::cases;
use crate::sources::Source;

const AMOUNTS: [f64; 2] = [0.01, 0.1];
/// How long a solve from a start drawn off may take before it is called off
/// (and counted so).
const LIMIT: Duration = Duration::from_secs(10);
/// What a solve is to bring the residual to, to count as solved: 1e-9 of the
/// size, or the solver's own tolerance where that is more (in an assembly
/// of a few millimetres).
fn solved_to(size: f64) -> f64 {
    (1e-9 * size).max(RESIDUAL_TOL)
}

/// The bands the residual as stored is counted in, against the size.
const BANDS: [f64; 4] = [1e-12, 1e-9, 1e-6, 1e-3];

/// The size of an assembly: the largest distance of a body's origin from
/// their middle, and at least a millimetre (the data is in metres).
fn size(positions: &[DVec3]) -> f64 {
    let n = positions.len().max(1) as f64;
    let middle = positions.iter().copied().sum::<DVec3>() / n;
    positions
        .iter()
        .map(|p| (*p - middle).length())
        .fold(1e-3, f64::max)
}

fn residual(system: &ConstraintSystem, positions: &[DVec3], rotations: &[DQuat]) -> f64 {
    let options = PoseSolveOptions {
        max_iterations: 0,
        ..PoseSolveOptions::default()
    };
    (ConstraintSolver::with_options(options))
        .solve_from(system, positions.to_vec(), rotations.to_vec())
        .residual
}

/// What a constraint is, for counting: a joint by its kind.
fn kind(system: &ConstraintSystem, i: usize) -> String {
    let c = &system.constraints[i];
    match &c.kind {
        ConstraintKind::Joint { joint, .. } => {
            let text = format!("{joint:?}");
            format!("Joint {}", text.split([' ', '{']).next().unwrap_or("?"))
        }
        other => {
            let text = format!("{other:?}");
            text.split([' ', '{', '('])
                .next()
                .unwrap_or("?")
                .to_string()
        }
    }
}

/// The residual of constraint `i` alone (with the joints it names, for a
/// drive, a gear, a rack or a limit): a system of only the bodies it is on,
/// so that it costs the same in an assembly of thousands as in one of two.
fn alone(system: &ConstraintSystem, i: usize, positions: &[DVec3], rotations: &[DQuat]) -> f64 {
    let mut kind = system.constraints[i].kind;
    let joints: Vec<&mut usize> = match &mut kind {
        ConstraintKind::Drive { joint, .. } | ConstraintKind::Limit { joint, .. } => vec![joint],
        ConstraintKind::Gear { joint1, joint2, .. } => vec![joint1, joint2],
        ConstraintKind::Rack { pinion, slide, .. } => vec![pinion, slide],
        _ => vec![],
    };
    let mut kept: Vec<ConstraintKind> = Vec::new();
    for (k, joint) in joints.into_iter().enumerate() {
        kept.push(system.constraints[*joint].kind);
        *joint = k;
    }
    kept.push(kind);
    let mut bodies: Vec<usize> = Vec::new();
    for c in &kept {
        for b in c.bodies() {
            if !bodies.contains(&b) {
                bodies.push(b);
            }
        }
    }
    let mut one = ConstraintSystem::with_components(bodies.len());
    for c in kept {
        let c = c.map_bodies(|b| bodies.iter().position(|x| *x == b).unwrap_or(0));
        one.add_constraint(Constraint::new(c));
    }
    let p: Vec<DVec3> = bodies.iter().map(|b| positions[*b]).collect();
    let q: Vec<DQuat> = bodies.iter().map(|b| rotations[*b]).collect();
    residual(&one, &p, &q)
}

/// How a joint or a lock is off where the bodies are: the second frame
/// against the first, the distance of the origins and the turn between the
/// Z axes and of the whole (for `XTASK_DETAIL`).
fn detail(kind: &ConstraintKind, positions: &[DVec3], rotations: &[DQuat]) -> String {
    let world = |b: usize, origin: DVec3, turn: DQuat| {
        (positions[b] + rotations[b] * origin, rotations[b] * turn)
    };
    let (a, b) = match *kind {
        ConstraintKind::Joint {
            body1,
            frame1,
            body2,
            frame2,
            ..
        } => (
            world(body1, frame1.origin, frame1.rotation),
            world(body2, frame2.origin, frame2.rotation),
        ),
        ConstraintKind::Lock {
            body1,
            body2,
            translation,
            rotation,
        } => (
            world(body1, translation, rotation),
            world(body2, DVec3::ZERO, DQuat::IDENTITY),
        ),
        _ => return String::new(),
    };
    let offset = a.1.inverse() * (b.0 - a.0);
    let z = (a.1 * DVec3::Z).angle_between(b.1 * DVec3::Z).to_degrees();
    let whole = (a.1.inverse() * b.1).to_axis_angle();
    format!(
        "offset in the first frame {:.3e} {:.3e} {:.3e}, Z axes {z:.2}°, turn {:.2}° about {:.2?}",
        offset.x,
        offset.y,
        offset.z,
        whole.1.to_degrees(),
        whole.0
    )
}

struct Uniform(u64);

impl Uniform {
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

fn fixed(system: &ConstraintSystem) -> Vec<bool> {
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

fn back(a: (&[DVec3], &[DQuat]), b: (&[DVec3], &[DQuat]), size: f64) -> bool {
    let near =
        a.0.iter()
            .zip(b.0)
            .all(|(p, q)| (*p - *q).length() <= 1e-6 * size);
    let turned = (a.1.iter().zip(b.1)).all(|(p, q)| 2.0 * p.dot(*q).abs().min(1.0).acos() <= 1e-6);
    near && turned
}

/// Solves from a start drawn off by an amount.
#[derive(Default, Clone, Copy)]
struct Again {
    starts: usize,
    /// to `solved_to`
    solved: usize,
    /// starts of cases met as stored (to 1e-9 of the size), with no conflict
    clean: usize,
    clean_solved: usize,
    /// starts of cases with nothing left free
    still: usize,
    /// of those, solved and back where they were stored
    back: usize,
    /// called off at `LIMIT`
    stopped: usize,
}

#[derive(Default)]
struct Tally {
    cases: usize,
    bodies: usize,
    constraints: usize,
    bands: [usize; BANDS.len() + 1],
    /// kind -> (constraints, met alone to 1e-9 of the size, to 1e-6)
    kinds: BTreeMap<String, (usize, usize, usize)>,
    dof_zero: usize,
    redundant: usize,
    conflicting: usize,
    /// by amount
    again: [Again; AMOUNTS.len()],
    /// Cases met as stored with no conflict that a solve from the least
    /// amount off did not bring back to that: id, bodies or entities.
    unsolved: Vec<(String, usize)>,
    /// Cases met as stored with no conflict that a solve from an amount off
    /// did not bring back: amount, id, bodies or entities, why.
    unsolved_why: Vec<(f64, String, usize, String)>,
    /// by amount: why cases met as stored with no conflict were not solved
    /// again (`why_not_assembly`, `why_not`), and how many
    why: [BTreeMap<String, usize>; AMOUNTS.len()],
    /// by amount: why sketches with nothing left free that solved did not
    /// come back (`astray`), and how many
    astray: [BTreeMap<String, usize>; AMOUNTS.len()],
    solve_times: Vec<Duration>,
    diagnose_times: Vec<Duration>,
    /// the diagnosis by case: time, id, bodies or entities
    slowest_diagnoses: Vec<(Duration, String, usize)>,
    /// diagnoses called off at `LIMIT` (their cases are not solved again)
    diagnoses_stopped: usize,
    worst: Vec<(f64, String)>,
    slowest: Vec<(Duration, String, usize)>,
}

/// What gcs makes of a sketch, as of an assembly: at its geometry as
/// stored, the residual (of all and of each constraint alone) and the
/// diagnosis; then solved again from it drawn off (every number not held
/// moved by up to the amount times the size), and back where nothing is left
/// free.
/// Whether two sets of a sketch's numbers put it in the same place, each to
/// `tol`: an angle (an arc's ends, an ellipse's arc's, a contact's place on
/// a circle or an ellipse) the same once round or more.
pub fn same_place(sketch: &Sketch, a: &[f64], b: &[f64], tol: f64) -> bool {
    let mut turns = vec![false; a.len()];
    for e in &sketch.entities {
        let at: &[usize] = match e.kind {
            EntityKind::Arc => &[3, 4],
            EntityKind::EllipseArc => &[5, 6],
            EntityKind::Contact => {
                let on = e.on.map(|c| sketch.entities[c].kind);
                match on {
                    Some(
                        EntityKind::Circle
                        | EntityKind::Arc
                        | EntityKind::Ellipse
                        | EntityKind::EllipseArc,
                    ) => &[0],
                    _ => &[],
                }
            }
            _ => &[],
        };
        for k in at {
            if let Some(t) = turns.get_mut(e.param_start + k) {
                *t = true;
            }
        }
    }
    (a.iter().zip(b).zip(&turns)).all(|((x, y), &turn)| {
        let d = x - y;
        let d = if turn {
            d - (d / std::f64::consts::TAU).round() * std::f64::consts::TAU
        } else {
            d
        };
        d.abs() <= tol
    })
}

/// The residual of a sketch where it is: the root mean square of all its
/// equations, as a solve reports it. Not a solve of no iterations: that
/// sets first what one equation alone fixes (a radius dimensioned, say),
/// and so meets what the sketch as stored does not.
pub fn at_rest(sketch: &Sketch) -> f64 {
    let params = sketch.params_snapshot();
    let (mut sum, mut count) = (0.0, 0usize);
    let mut out = Vec::new();
    for c in sketch.constraints() {
        out.clear();
        out.resize(c.equation_count(&sketch.entities), 0.0);
        c.residuals(&params, &sketch.entities, &mut out);
        sum += out.iter().map(|x| x * x).sum::<f64>();
        count += out.len();
    }
    (sum / count.max(1) as f64).sqrt()
}

fn sketch_case(tally: &mut Tally, id: &str, sketch: Sketch, s: f64, rng: &mut Uniform) {
    tally.cases += 1;
    tally.bodies += sketch.entities.len();
    let n = sketch.constraints().len();
    tally.constraints += n;
    let r = at_rest(&sketch) / s;
    let band = BANDS.iter().position(|b| r <= *b).unwrap_or(BANDS.len());
    tally.bands[band] += 1;
    tally.worst.push((r, id.to_string()));
    // Each constraint alone: the root mean square of its own equations, as
    // the solve reports the residual of all.
    let params = sketch.params_snapshot();
    let mut out = Vec::new();
    for (i, c) in sketch.constraints().iter().enumerate() {
        out.clear();
        out.resize(c.equation_count(&sketch.entities), 0.0);
        c.residuals(&params, &sketch.entities, &mut out);
        let sum = out.iter().map(|x| x * x).sum::<f64>();
        let r = (sum / out.len().max(1) as f64).sqrt() / s;
        let text = format!("{c:?}");
        let k = text
            .split([' ', '{', '('])
            .next()
            .unwrap_or("?")
            .to_string();
        if r > 1e-9 && std::env::var_os("XTASK_DETAIL").is_some() {
            println!("    {id}: {k} #{i} residual {r:.3e}: {text}");
        }
        let row = tally.kinds.entry(k).or_default();
        row.0 += 1;
        row.1 += usize::from(r <= 1e-9);
        row.2 += usize::from(r <= 1e-6);
    }
    let t = Instant::now();
    let d = Stop::after(LIMIT).during(|| sketch.diagnose());
    tally.diagnosed(t.elapsed(), id, sketch.entities.len(), d.is_none());
    let Some(d) = d else {
        return;
    };
    tally.dof_zero += usize::from(d.dof == 0);
    tally.redundant += usize::from(!d.redundant.is_empty() || !d.partially_redundant.is_empty());
    tally.conflicting += usize::from(!d.conflicting.is_empty());
    let clean = r <= 1e-9 && d.conflicting.is_empty();
    // Where nothing is left free, where a solve from as stored goes: the
    // solution the stored geometry is (FreeCAD's, say, is only as near it as
    // its solver's tolerance, and a tangency's contact is a double root,
    // as far off as the square root of that).
    let stored = if d.dof == 0 {
        let mut home = sketch.clone();
        home.solve();
        home.params_snapshot()
    } else {
        sketch.params_snapshot()
    };
    for (a, amount) in AMOUNTS.iter().enumerate() {
        let mut again = sketch.clone();
        let seed = (rng.next().to_bits()) ^ a as u64;
        again.drift_free_params(amount * s, seed);
        let start = again.clone();
        let t = Instant::now();
        let solved = Stop::after(LIMIT).during(|| again.solve());
        let took = t.elapsed();
        if a == 0 {
            tally.solve_times.push(took);
            tally
                .slowest
                .push((took, id.to_string(), sketch.entities.len()));
        }
        let mut status = None;
        let solved = solved.map(|solved| {
            let here = again.params_snapshot();
            let near = same_place(&sketch, &here, &stored, 1e-6 * s.max(1.0));
            let met = solved.residual <= solved_to(s);
            status = Some(solved.status);
            if met && !near && d.dof == 0 && std::env::var_os("XTASK_DETAIL").is_some() {
                let (k, _) = (here.iter().zip(&stored))
                    .map(|(x, y)| (x - y).abs())
                    .enumerate()
                    .fold((0, 0.0), |m, (k, v)| if v > m.1 { (k, v) } else { m });
                let owner = (sketch.entities.iter().enumerate())
                    .rfind(|(_, e)| e.param_start <= k)
                    .map(|(i, e)| format!("entity {i} {:?}", e.kind))
                    .unwrap_or_default();
                println!(
                    "    {id}: from {amount} off, solved ({:?}) but not back: parameter {k} of {owner} {} for {} (of {})",
                    solved.status,
                    here[k],
                    stored[k],
                    here.len()
                );
            }
            if !met && std::env::var_os("XTASK_DETAIL").is_some() {
                println!(
                    "    {id}: from {amount} off, {:?} after {} iterations, residual {:.3e} of the size",
                    solved.status,
                    solved.iterations,
                    solved.residual / s
                );
            }
            (met, near)
        });
        if let (Some((true, false)), Some(status)) = (solved, status) {
            if d.dof == 0 {
                let why = astray(
                    &sketch,
                    [&stored, &start.params_snapshot(), &again.params_snapshot()],
                    amount * s,
                    status,
                );
                *tally.astray[a].entry(why).or_default() += 1;
            }
        }
        if clean && !solved.is_some_and(|(met, _)| met) {
            let why = match solved {
                Some(_) => why_not(&sketch, &start, s, *amount),
                None => "called off".into(),
            };
            tally.not_again(a, id, sketch.entities.len(), why);
        }
        tally.again(a, id, sketch.entities.len(), clean, d.dof == 0, solved);
    }
}

/// The length of each line and the radius of each circle or arc of
/// `sketch` at `params`; `None` for other entities.
/// How long each line, circle and arc of a sketch is where `params` put it:
/// a line's length, a circle's radius, an arc's length along it (what a
/// start drawn off can turn over).
fn lengths(sketch: &Sketch, params: &[f64]) -> Vec<Option<f64>> {
    sketch
        .entities
        .iter()
        .map(|e| {
            let p = &params[e.param_start..];
            match e.kind {
                EntityKind::Line => Some((p[2] - p[0]).hypot(p[3] - p[1])),
                EntityKind::Circle => Some(p[2].abs()),
                EntityKind::Arc => Some(p[2].abs() * (p[4] - p[3]).abs()),
                _ => None,
            }
        })
        .collect()
}

fn sizes(sketch: &Sketch, params: &[f64]) -> Vec<Option<f64>> {
    sketch
        .entities
        .iter()
        .map(|e| {
            let p = &params[e.param_start..];
            match e.kind {
                EntityKind::Line => Some((p[2] - p[0]).hypot(p[3] - p[1])),
                EntityKind::Circle | EntityKind::Arc => Some(p[2].abs()),
                _ => None,
            }
        })
        .collect()
}

/// The lines, circles and arcs of a sketch that run the other way in `b`
/// than in `a` (a line's direction reversed, a radius gone negative), with
/// their lengths or radii in `a`.
fn turned(sketch: &Sketch, a: &[f64], b: &[f64]) -> Vec<f64> {
    (sketch.entities.iter())
        .filter_map(|e| {
            let (p, q) = (&a[e.param_start..], &b[e.param_start..]);
            match e.kind {
                EntityKind::Line => {
                    let (u, v) = ((p[2] - p[0], p[3] - p[1]), (q[2] - q[0], q[3] - q[1]));
                    (u.0 * v.0 + u.1 * v.1 < 0.0).then(|| u.0.hypot(u.1))
                }
                EntityKind::Circle => (p[2] * q[2] < 0.0).then(|| p[2].abs()),
                EntityKind::Arc => (p[2] * q[2] < 0.0).then(|| p[2].abs() * (p[4] - p[3]).abs()),
                _ => None,
            }
        })
        .collect()
}

/// Why a sketch with nothing left free, solved from a start drawn off by
/// `off`, did not come back where a solve from as stored goes (`places`:
/// there, the start, where it came to):
///
/// - the start turned a line or a circle over (one no longer than the start
///   can change a length by, 2·√2 times `off`, or a longer one), and the
///   solve kept it so;
/// - the solve turned one over;
/// - else how the solve ended: it found another solution.
fn astray(sketch: &Sketch, places: [&[f64]; 3], off: f64, status: SolveStatus) -> String {
    let [home, start, came] = places;
    let short = |turned: &[f64]| {
        if turned
            .iter()
            .any(|&l| l <= 2.0 * std::f64::consts::SQRT_2 * off)
        {
            "no longer than the start is off"
        } else {
            "longer than the start is off"
        }
    };
    let by_start = turned(sketch, home, start);
    if !by_start.is_empty() {
        return format!("the start turned a piece over, {}", short(&by_start));
    }
    let by_solve = turned(sketch, home, came);
    if !by_solve.is_empty() {
        return format!("the solve turned a piece over, {}", short(&by_solve));
    }
    format!("{status:?}, elsewhere")
}

/// Why a sketch of size `s` met as stored with no conflict was not solved
/// again from `start` (drawn off by `amount`):
///
/// - not met to gcs's own tolerance as stored: solved from where it was
///   stored, it does not converge (its numbers disagree by less than 1e-9
///   of the size, and more than gcs takes as met);
/// - a line or circle came to nothing (its length or radius under 1e-6 of
///   the size where the solve stopped, and not at the start), one no longer
///   (a line, an arc along it, a circle's radius) than a start drawn off by
///   the amount can change a length by (2·√2 times the amount, of the size),
///   or a longer one;
/// - else how the solve ended, and whether it was as near as the report
///   asks (`solved_to`) where it stopped: short of gcs's own tolerance,
///   which is of each equation's own unit, not of the size.
fn why_not(sketch: &Sketch, start: &Sketch, s: f64, amount: f64) -> String {
    let mut stored = sketch.clone();
    if !Stop::after(LIMIT)
        .during(|| stored.solve())
        .is_some_and(|r| r.converged)
    {
        return "not met to gcs's tolerance as stored".into();
    }
    let mut kept = start.clone();
    let options = SolveOptions {
        on_failure: FailurePolicy::KeepLast,
        ..SolveOptions::default()
    };
    let Some(ended) = Stop::after(LIMIT).during(|| kept.solve_with(&options)) else {
        return "called off".into();
    };
    let (was, began, came) = (
        sizes(sketch, &sketch.params_snapshot()),
        sizes(sketch, &start.params_snapshot()),
        sizes(sketch, &kept.params_snapshot()),
    );
    // How long what came to nothing was: an arc's length, not its radius.
    let long = lengths(sketch, &sketch.params_snapshot());
    if std::env::var_os("XTASK_DETAIL").is_some() {
        for e in 0..was.len() {
            if let (Some(w), Some(b), Some(c)) = (was[e], began[e], came[e]) {
                if c < 1e-6 * s && b >= 1e-6 * s {
                    println!(
                        "      entity {e} {:?} came to nothing: {w:.3e} as stored ({:.3e} long), {b:.3e} at the start; off {:.3e}",
                        sketch.entities[e].kind,
                        long[e].unwrap_or(0.0),
                        amount * s
                    );
                }
            }
        }
    }
    if std::env::var_os("XTASK_DETAIL").is_some() {
        let params = kept.params_snapshot();
        let mut out = Vec::new();
        let mut each: Vec<(f64, usize)> = (kept.constraints().iter().enumerate())
            .map(|(i, c)| {
                out.clear();
                out.resize(c.equation_count(&kept.entities), 0.0);
                c.residuals(&params, &kept.entities, &mut out);
                (out.iter().map(|x| x * x).sum::<f64>().sqrt(), i)
            })
            .collect();
        each.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (r, i) in each.into_iter().take(3) {
            let c = &kept.constraints()[i];
            let on: Vec<String> = (c.references().into_iter())
                .map(|(e, _)| match long[e] {
                    Some(l) => format!("{e} {:?} {:.2e}", sketch.entities[e].kind, l / s),
                    None => format!("{e} {:?}", sketch.entities[e].kind),
                })
                .collect();
            println!(
                "      least met where it stopped: {:.3e} of the size, #{i} {c:?} on {on:?}",
                r / s
            );
        }
    }
    let gone = (0..was.len())
        .filter_map(|e| match (was[e], began[e], came[e]) {
            (Some(_), Some(began), Some(came)) if came < 1e-6 * s && began >= 1e-6 * s => long[e],
            _ => None,
        })
        .reduce(f64::min);
    // What a start drawn off can turn over: a piece no longer than that.
    let reach = 2.0 * std::f64::consts::SQRT_2 * amount * s;
    match gone {
        Some(was) if was <= reach => {
            "a line or circle came to nothing, no longer than the start is off".into()
        }
        Some(_) => "a line or circle came to nothing".into(),
        None if ended.residual <= solved_to(s) => {
            format!("{:?}, within 1e-9 of the size", ended.status)
        }
        // Where the three constraints least met where it stopped are on a
        // line, circle or arc no longer than the start is off (C-72): what
        // the start made of it, not the solve.
        None if worst_on(&kept, 3).any(|e| long[e].is_some_and(|l| l <= reach)) => {
            format!(
                "{:?}, at a piece no longer than the start is off",
                ended.status
            )
        }
        None if ended.residual <= 1e-8 * s => {
            format!("{:?}, within 1e-8 of the size", ended.status)
        }
        None => format!("{:?}", ended.status),
    }
}

/// The entities the `n` constraints of `sketch` least met where it is refer
/// to.
fn worst_on(sketch: &Sketch, n: usize) -> impl Iterator<Item = usize> + '_ {
    let params = sketch.params_snapshot();
    let mut out = Vec::new();
    let mut each: Vec<(f64, usize)> = (sketch.constraints().iter().enumerate())
        .map(|(i, c)| {
            out.clear();
            out.resize(c.equation_count(&sketch.entities), 0.0);
            c.residuals(&params, &sketch.entities, &mut out);
            (out.iter().map(|x| x * x).sum::<f64>(), i)
        })
        .collect();
    each.sort_by(|a, b| b.0.total_cmp(&a.0));
    each.truncate(n);
    (each.into_iter()).flat_map(move |(_, i)| {
        let c = &sketch.constraints()[i];
        c.references().into_iter().map(|(e, _)| e)
    })
}

fn quantiles(times: &mut [Duration]) -> String {
    if times.is_empty() {
        return "-".into();
    }
    times.sort();
    let at = |q: f64| times[((times.len() - 1) as f64 * q).round() as usize].as_secs_f64() * 1e3;
    format!(
        "median {:.3} ms, 90% {:.3}, 99% {:.3}, most {:.3}",
        at(0.5),
        at(0.9),
        at(0.99),
        at(1.0)
    )
}

/// A stream of numbers of its own for each case, from its id: what a case
/// is drawn off by is the same whatever order the cases are taken in.
fn seed(id: &str) -> Uniform {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for b in id.bytes() {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    Uniform(h | 1)
}

impl Tally {
    /// A diagnosis that took `took`, of case `id` of `size` bodies or
    /// entities, and whether it was called off.
    fn diagnosed(&mut self, took: Duration, id: &str, size: usize, stopped: bool) {
        self.diagnose_times.push(took);
        self.slowest_diagnoses.push((took, id.to_string(), size));
        self.diagnoses_stopped += usize::from(stopped);
    }

    /// A solve from a start drawn off by `AMOUNTS[a]`: `None` where it was
    /// called off, else whether it met the constraints and came back where
    /// the case was stored.
    fn again(
        &mut self,
        a: usize,
        id: &str,
        size: usize,
        clean: bool,
        still: bool,
        solved: Option<(bool, bool)>,
    ) {
        let row = &mut self.again[a];
        row.starts += 1;
        row.clean += usize::from(clean);
        row.still += usize::from(still);
        let (met, back) = solved.unwrap_or_default();
        row.stopped += usize::from(solved.is_none());
        row.solved += usize::from(met);
        row.clean_solved += usize::from(clean && met);
        row.back += usize::from(still && met && back);
        if clean && !met && a == 0 {
            self.unsolved.push((id.to_string(), size));
        }
    }

    /// A case met as stored with no conflict that a solve from
    /// `AMOUNTS[a]` off did not bring back, and why.
    fn not_again(&mut self, a: usize, id: &str, size: usize, why: String) {
        *self.why[a].entry(why.clone()).or_default() += 1;
        self.unsolved_why
            .push((AMOUNTS[a], id.to_string(), size, why));
    }

    fn merge(&mut self, o: Tally) {
        self.cases += o.cases;
        self.bodies += o.bodies;
        self.constraints += o.constraints;
        for (a, b) in self.bands.iter_mut().zip(o.bands) {
            *a += b;
        }
        for (k, (n, met, near)) in o.kinds {
            let row = self.kinds.entry(k).or_default();
            row.0 += n;
            row.1 += met;
            row.2 += near;
        }
        self.dof_zero += o.dof_zero;
        self.redundant += o.redundant;
        self.conflicting += o.conflicting;
        for (a, b) in self.again.iter_mut().zip(o.again) {
            a.starts += b.starts;
            a.solved += b.solved;
            a.clean += b.clean;
            a.clean_solved += b.clean_solved;
            a.still += b.still;
            a.back += b.back;
            a.stopped += b.stopped;
        }
        self.unsolved.extend(o.unsolved);
        self.unsolved_why.extend(o.unsolved_why);
        for (a, b) in self.astray.iter_mut().zip(o.astray) {
            for (k, n) in b {
                *a.entry(k).or_default() += n;
            }
        }
        for (a, b) in self.why.iter_mut().zip(o.why) {
            for (k, n) in b {
                *a.entry(k).or_default() += n;
            }
        }
        self.solve_times.extend(o.solve_times);
        self.diagnose_times.extend(o.diagnose_times);
        self.slowest_diagnoses.extend(o.slowest_diagnoses);
        self.diagnoses_stopped += o.diagnoses_stopped;
        self.worst.extend(o.worst);
        self.slowest.extend(o.slowest);
    }
}

/// Why an assembly of size `s` met as stored with no conflict was not solved
/// again from `start` (its poses drawn off):
///
/// - not met to gcs's own tolerance as stored: solved from where it was
///   stored, it does not converge;
/// - a part far out: the size is more than a thousand times the median
///   distance of a body from where most of them are (the median of each
///   coordinate), so it is that of a part alone, and the start
///   moves the rest by up to the amount times that (a part that a planar
///   mate let slide 83 km away puts millimetre parts kilometres off);
/// - else how the solve ended, and whether it was as near as the report
///   asks (`solved_to`) where it stopped.
fn why_not_assembly(
    system: &ConstraintSystem,
    stored: (&[DVec3], &[DQuat]),
    start: (&[DVec3], &[DQuat]),
    s: f64,
) -> String {
    let solve = |options: PoseSolveOptions, (p, q): (&[DVec3], &[DQuat])| {
        Stop::after(LIMIT).during(|| {
            ConstraintSolver::with_options(options).solve_from(system, p.to_vec(), q.to_vec())
        })
    };
    if !solve(PoseSolveOptions::default(), stored).is_some_and(|r| r.converged) {
        return "not met to gcs's tolerance as stored".into();
    }
    // Of the median body, in each coordinate: where most of the parts are.
    let median = |values: &mut Vec<f64>| {
        values.sort_by(f64::total_cmp);
        values.get(values.len() / 2).copied().unwrap_or(0.0)
    };
    let coordinate = |k: usize| median(&mut stored.0.iter().map(|p| p[k]).collect());
    let middle = DVec3::new(coordinate(0), coordinate(1), coordinate(2));
    let mut out: Vec<f64> = stored.0.iter().map(|p| (*p - middle).length()).collect();
    if s > 1e3 * median(&mut out).max(1e-3) {
        return "a part far out: the size is its alone".into();
    }
    let options = PoseSolveOptions {
        on_failure: FailurePolicy::KeepLast,
        ..PoseSolveOptions::default()
    };
    match solve(options, start) {
        None => "called off".into(),
        Some(ended) if ended.residual <= solved_to(s) => {
            format!("{:?}, within 1e-9 of the size", ended.status)
        }
        Some(ended) => format!("{:?}", ended.status),
    }
}

/// What gcs makes of an assembly (the module's doc says what is measured).
fn assembly_case(
    tally: &mut Tally,
    id: &str,
    system: &ConstraintSystem,
    positions: &[DVec3],
    rotations: &[DQuat],
) {
    let mut rng = seed(id);
    let s = size(positions);
    tally.cases += 1;
    tally.bodies += positions.len();
    tally.constraints += system.active_constraints().count();

    let whole = Instant::now();
    let r = residual(system, positions, rotations) / s;
    let band = BANDS.iter().position(|b| r <= *b).unwrap_or(BANDS.len());
    tally.bands[band] += 1;
    tally.worst.push((r, id.to_string()));
    for (i, c) in system.active_constraints() {
        let k = kind(system, i);
        let r = alone(system, i, positions, rotations) / s;
        let met = r <= 1e-9;
        if !met && std::env::var_os("XTASK_DETAIL").is_some() {
            // A drive, by its joint.
            let of = match c.kind {
                ConstraintKind::Drive { joint, .. } => &system.constraints[joint].kind,
                _ => &c.kind,
            };
            println!(
                "    {id}: {k} #{i} residual {r:.3e}: {}",
                detail(of, positions, rotations)
            );
        }
        let row = tally.kinds.entry(k).or_default();
        row.0 += 1;
        row.1 += usize::from(met);
        row.2 += usize::from(r <= 1e-6);
    }
    let checked = whole.elapsed();

    let t = Instant::now();
    let d = Stop::after(LIMIT).during(|| diagnose_assembly(system, positions, rotations));
    let diagnosed = t.elapsed();
    tally.diagnosed(diagnosed, id, positions.len(), d.is_none());
    let Some(d) = d else {
        return;
    };
    tally.dof_zero += usize::from(d.dof == 0);
    tally.redundant += usize::from(!d.redundant.is_empty() || !d.partially_redundant.is_empty());
    tally.conflicting += usize::from(!d.conflicting.is_empty());

    let clean = r <= 1e-9 && d.conflicting.is_empty();
    let held = fixed(system);
    let mut solves = Vec::new();
    for (a, amount) in AMOUNTS.iter().enumerate() {
        let mut p = positions.to_vec();
        let mut q = rotations.to_vec();
        for b in 0..p.len() {
            if !held[b] {
                p[b] += rng.vector() * amount * s;
                q[b] = (q[b] * DQuat::from_scaled_axis(rng.vector() * *amount)).normalize();
            }
        }
        // (The start is kept, for `why_not_assembly`.)
        let (from_p, from_q) = (p.clone(), q.clone());
        let t = Instant::now();
        let solved = Stop::after(LIMIT)
            .during(|| ConstraintSolver::new().solve_from(system, from_p, from_q));
        let took = t.elapsed();
        if a == 0 {
            tally.solve_times.push(took);
            tally.slowest.push((took, id.to_string(), positions.len()));
        }
        solves.push(match &solved {
            Some(solved) => format!(
                "{:.1} s, {} iterations",
                took.as_secs_f64(),
                solved.iterations
            ),
            None => format!("{:.1} s, called off", took.as_secs_f64()),
        });
        let solved = solved.map(|solved| {
            let met = solved.residual <= solved_to(s);
            if !met && std::env::var_os("XTASK_DETAIL").is_some() {
                println!(
                    "    {id}: from {amount} off, {:?} after {} iterations, residual {:.3e} of the size",
                    solved.status,
                    solved.iterations,
                    solved.residual / s
                );
            }
            (met, back((positions, rotations), (&solved.positions, &solved.rotations), s))
        });
        if clean && !solved.is_some_and(|(met, _)| met) {
            let why = match solved {
                Some(_) => why_not_assembly(system, (positions, rotations), (&p, &q), s),
                None => "called off".into(),
            };
            tally.not_again(a, id, positions.len(), why);
        }
        tally.again(a, id, positions.len(), clean, d.dof == 0, solved);
    }
    if whole.elapsed().as_secs_f64() > 1.0 {
        eprintln!(
            "  slow: {id} ({} bodies, {} constraints): as stored {:.1} s, diagnosis {:.1} s, solves {}",
            positions.len(),
            system.active_constraints().count(),
            checked.as_secs_f64(),
            diagnosed.as_secs_f64(),
            solves.join("; ")
        );
    }
}

/// Measures gcs on the converted cases of `source`, half as many at a time
/// as the machine has threads (the times are of one case on one thread, the
/// others busy beside it).
pub fn report(source: &Source, limit: Option<usize>) -> Result<(), String> {
    type Job = (String, f64, Model);
    let workers = std::thread::available_parallelism().map_or(1, |n| (n.get() / 2).max(1));
    let (send, receive) = mpsc::sync_channel::<Job>(4 * workers);
    let receive = Mutex::new(receive);
    let started = Instant::now();
    let mut tally = Tally::default();
    // What each worker is on and since when, for a watch that says which
    // case one has been on for a minute.
    let on: Vec<Mutex<Option<(String, Instant, bool)>>> =
        (0..workers).map(|_| Mutex::new(None)).collect();
    let over = AtomicBool::new(false);
    let read = std::thread::scope(|scope| {
        scope.spawn(|| {
            while !over.load(Ordering::Relaxed) {
                std::thread::sleep(Duration::from_millis(500));
                for slot in &on {
                    if let Ok(mut slot) = slot.lock() {
                        if let Some((id, since, told)) = slot.as_mut() {
                            if !*told && since.elapsed() > Duration::from_secs(60) {
                                eprintln!("  still on {id} after a minute");
                                *told = true;
                            }
                        }
                    }
                }
            }
        });
        let handles: Vec<_> = (on.iter())
            .map(|slot| {
                let receive = &receive;
                scope.spawn(move || {
                    let mut tally = Tally::default();
                    loop {
                        let job = receive.lock().map_err(|e| e.to_string())?.recv();
                        let Ok((id, s, model)) = job else { break };
                        if let Ok(mut slot) = slot.lock() {
                            *slot = Some((id.clone(), Instant::now(), false));
                        }
                        match model {
                            Model::Assembly {
                                system,
                                positions,
                                rotations,
                            } => assembly_case(&mut tally, &id, &system, &positions, &rotations),
                            Model::Sketch { sketch } => {
                                sketch_case(&mut tally, &id, *sketch, s, &mut seed(&id))
                            }
                            _ => return Err(format!("{id}: neither an assembly nor a sketch")),
                        }
                    }
                    Ok::<Tally, String>(tally)
                })
            })
            .collect();
        let mut sent = 0usize;
        let only = std::env::var("XTASK_ONLY").ok();
        let read = cases::each(&source.converted(), limit, |line, model| {
            let id = line["id"].as_str().unwrap_or("?").to_string();
            if only
                .as_ref()
                .is_some_and(|only| !only.split(',').any(|o| id.contains(o)))
            {
                return Ok(());
            }
            let s = line["size"].as_f64().unwrap_or(1e-3);
            send.send((id, s, model)).map_err(|e| e.to_string())?;
            sent += 1;
            if sent.is_multiple_of(10_000) {
                eprintln!("  {sent} cases, {:.0} s", started.elapsed().as_secs_f64());
            }
            Ok(())
        });
        drop(send);
        let mut failed = None;
        for handle in handles {
            match handle.join() {
                Ok(Ok(t)) => tally.merge(t),
                Ok(Err(why)) => failed = Some(why),
                Err(_) => failed = Some("a worker panicked".to_string()),
            }
        }
        over.store(true, Ordering::Relaxed);
        match failed {
            Some(why) => Err(why),
            None => read,
        }
    })?;
    println!(
        "  {read} cases read in {:.0} s, {workers} at a time",
        started.elapsed().as_secs_f64()
    );
    print(source, &mut tally);
    Ok(())
}

fn print(source: &Source, t: &mut Tally) {
    println!(
        "  {} cases, {} bodies or entities, {} constraints ({})",
        t.cases, t.bodies, t.constraints, source.title
    );
    println!("  as stored, the residual against the size:");
    let mut lower = 0.0;
    for (i, n) in t.bands.iter().enumerate() {
        let label = match BANDS.get(i) {
            Some(b) if lower == 0.0 => format!("<= {b:e}"),
            Some(b) => format!("{lower:e} to {b:e}"),
            None => format!("> {lower:e}"),
        };
        println!("    {label:<20} {n:>8}");
        lower = BANDS.get(i).copied().unwrap_or(lower);
    }
    println!(
        "  each constraint alone, as stored (kind: constraints, met to 1e-9 of the size, to 1e-6):"
    );
    for (k, (n, met, near)) in &t.kinds {
        println!("    {k:<22} {n:>8} {met:>8} {near:>8}");
    }
    println!(
        "  diagnosis as stored: nothing left free {}, redundant {}, a conflict {}",
        t.dof_zero, t.redundant, t.conflicting
    );
    println!(
        "  solved again from there drawn off (amount: starts, solved; of cases met as stored \
         with no conflict: starts, solved;\n    with nothing left free: starts, back; called off at {} s)",
        LIMIT.as_secs()
    );
    for (a, row) in t.again.iter().enumerate() {
        println!(
            "    {:>5}: {:>8} {:>8}; {:>8} {:>8}; {:>8} {:>8}; {:>4}",
            AMOUNTS[a],
            row.starts,
            row.solved,
            row.clean,
            row.clean_solved,
            row.still,
            row.back,
            row.stopped
        );
    }
    if t.why.iter().any(|w| !w.is_empty()) {
        println!(
            "  met as stored with no conflict, and not solved again, why (amount: why, cases):"
        );
        for (a, why) in t.why.iter().enumerate() {
            let mut why: Vec<_> = why.iter().collect();
            why.sort_by(|x, y| y.1.cmp(x.1).then(x.0.cmp(y.0)));
            for (k, n) in why {
                println!("    {:>5}: {k:<64} {n:>8}", AMOUNTS[a]);
            }
        }
    }
    if t.astray.iter().any(|w| !w.is_empty()) {
        println!("  nothing left free, solved, and not back, why (amount: why, cases):");
        for (a, why) in t.astray.iter().enumerate() {
            let mut why: Vec<_> = why.iter().collect();
            why.sort_by(|x, y| y.1.cmp(x.1).then(x.0.cmp(y.0)));
            for (k, n) in why {
                println!("    {:>5}: {k:<64} {n:>8}", AMOUNTS[a]);
            }
        }
    }
    t.unsolved.sort_by(|a, b| a.1.cmp(&b.1).then(a.0.cmp(&b.0)));
    println!(
        "  met as stored with no conflict, and not solved again from {} off: {}",
        AMOUNTS[0],
        t.unsolved.len()
    );
    for (id, n) in t.unsolved.iter().take(12) {
        println!("    {id} ({n})");
    }
    if let Some(path) = std::env::var_os("XTASK_UNSOLVED") {
        t.unsolved_why.sort_by(|a, b| {
            (a.0.total_cmp(&b.0))
                .then(a.2.cmp(&b.2))
                .then(a.1.cmp(&b.1))
        });
        let lines: Vec<String> = t
            .unsolved_why
            .iter()
            .map(|(amount, id, n, why)| format!("{amount} {id} {n} {why}\n"))
            .collect();
        if let Err(e) = std::fs::write(&path, lines.concat()) {
            eprintln!("  {}: {e}", std::path::Path::new(&path).display());
        }
    }
    println!(
        "  solve from drawn off by {}: {}",
        AMOUNTS[0],
        quantiles(&mut t.solve_times)
    );
    println!(
        "  diagnosis: {}; called off at {} s: {} (those cases are not solved again)",
        quantiles(&mut t.diagnose_times),
        LIMIT.as_secs(),
        t.diagnoses_stopped
    );
    t.worst.sort_by(|a, b| b.0.total_cmp(&a.0));
    println!("  the largest residuals as stored:");
    for (r, id) in t.worst.iter().take(5) {
        println!("    {r:.3e}  {id}");
    }
    for (what, list) in [
        ("solves", &mut t.slowest),
        ("diagnoses", &mut t.slowest_diagnoses),
    ] {
        list.sort_by_key(|a| std::cmp::Reverse(a.0));
        println!("  the slowest {what}:");
        for (d, id, bodies) in list.iter().take(5) {
            println!(
                "    {:.3} ms  {id} ({bodies} bodies)",
                d.as_secs_f64() * 1e3
            );
        }
    }
}
