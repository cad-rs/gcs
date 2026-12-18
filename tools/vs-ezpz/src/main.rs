//! gcs and ezpz on the same problems, on the same machine.
//!
//! The 2D corpus, as its solver-neutral export has it
//! (`tests/corpus/planegcs_export.json`): every case whose entities and
//! constraints ezpz can say (points, lines, circles, arcs; the constraints
//! mapped below) is built for both solvers from the same numbers and solved
//! by each with its defaults. Each is asked whether it solved it and which
//! of its numbers are left free; the cold solve is timed, the median of a few
//! repeats. Then a grid of n × n points with a distance along every edge,
//! one component that neither can split, for how the two scale.
//!
//! `cargo run --release -- [export] [repeats] [matched]`: with `matched`,
//! ezpz is held to gcs's tolerance and iterations (1e-10, 100) rather than
//! its own (1e-8, 35). Where the two disagree on whether a case is solved,
//! ezpz's warnings are printed beside it.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use ezpz::datatypes::inputs::{
    DatumCircle, DatumCircularArc, DatumDistance, DatumLineSegment, DatumPoint,
};
use ezpz::datatypes::{Angle, AngleKind};
use ezpz::{CircleSide, Config, Constraint as Ez, ConstraintRequest, Id, IdGenerator, LineSide};
use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::Sketch;
use serde_json::Value;

/// An entity of the export, as each solver has it.
#[derive(Clone, Copy)]
enum Shape {
    Point(DatumPoint),
    Line(DatumLineSegment),
    Circle(DatumCircle),
    Arc(DatumCircularArc),
}

/// A case built for both solvers, or why it could not be.
struct Built {
    sketch: Sketch,
    requests: Vec<ConstraintRequest>,
    guesses: Vec<(Id, f64)>,
    /// ezpz's numbers in the order of gcs's parameters, where they are the
    /// same numbers (not for an arc: gcs has its angles, ezpz its ends).
    same: Vec<Option<Id>>,
}

fn num(v: &Value) -> f64 {
    v.as_f64().expect("a number")
}

fn build(case: &Value) -> Result<Built, String> {
    let mut sketch = Sketch::new();
    let mut ids = IdGenerator::default();
    let mut guesses = Vec::new();
    let mut requests = Vec::new();
    let mut shapes = Vec::new();
    let mut same = Vec::new();
    let point = |ids: &mut IdGenerator, guesses: &mut Vec<(Id, f64)>, x: f64, y: f64| {
        let p = DatumPoint::new(ids);
        guesses.push((p.id_x(), x));
        guesses.push((p.id_y(), y));
        p
    };
    for e in case["entities"].as_array().unwrap() {
        let p: Vec<f64> = e["params"].as_array().unwrap().iter().map(num).collect();
        let kind = e["kind"].as_str().unwrap();
        let shape = match kind {
            "point" => {
                sketch.add_point(p[0], p[1]);
                let q = point(&mut ids, &mut guesses, p[0], p[1]);
                same.extend([Some(q.id_x()), Some(q.id_y())]);
                Shape::Point(q)
            }
            "line" => {
                sketch.add_line(p[0], p[1], p[2], p[3]);
                let a = point(&mut ids, &mut guesses, p[0], p[1]);
                let b = point(&mut ids, &mut guesses, p[2], p[3]);
                same.extend([a, b].iter().flat_map(|q| [Some(q.id_x()), Some(q.id_y())]));
                Shape::Line(DatumLineSegment::new(a, b))
            }
            "circle" => {
                sketch.add_circle(p[0], p[1], p[2]);
                let center = point(&mut ids, &mut guesses, p[0], p[1]);
                let radius = DatumDistance::new(ids.next_id());
                guesses.push((radius.id, p[2]));
                same.extend([Some(center.id_x()), Some(center.id_y()), Some(radius.id)]);
                Shape::Circle(DatumCircle { center, radius })
            }
            "arc" => {
                let (cx, cy, r, a0, a1) = (p[0], p[1], p[2], p[3], p[4]);
                sketch.add_arc(cx, cy, r, a0, a1);
                let center = point(&mut ids, &mut guesses, cx, cy);
                let start = point(&mut ids, &mut guesses, cx + r * a0.cos(), cy + r * a0.sin());
                let end = point(&mut ids, &mut guesses, cx + r * a1.cos(), cy + r * a1.sin());
                let arc = DatumCircularArc { center, start, end };
                // An arc of ezpz is three points: that they are one is a constraint.
                requests.push(ConstraintRequest::highest_priority(Ez::Arc(arc)));
                same.extend([None; 5]);
                Shape::Arc(arc)
            }
            other => return Err(format!("entity {other}")),
        };
        shapes.push(shape);
    }
    let entity = |v: &Value| v.as_u64().unwrap() as usize;
    let line = |v: &Value| match shapes[entity(v)] {
        Shape::Line(l) => Ok(l),
        _ => Err("a line that is not one".to_string()),
    };
    let circle = |v: &Value| match shapes[entity(v)] {
        Shape::Circle(c) => Ok(c),
        Shape::Arc(_) => Err("a circle relation on an arc".to_string()),
        _ => Err("a circle that is not one".to_string()),
    };
    // [entity, position]: 1 start (or the point), 2 end, 3 centre, 4 and 5 an
    // arc's start and end.
    let at = |v: &Value| -> Result<(PointRef, DatumPoint), String> {
        let (id, pos) = (entity(&v[0]), v[1].as_u64().unwrap());
        Ok(match (shapes[id], pos) {
            (Shape::Point(p), 1) => (PointRef::Point(id), p),
            (Shape::Line(l), 1) => (PointRef::LineStart(id), l.p0),
            (Shape::Line(l), 2) => (PointRef::LineEnd(id), l.p1),
            (Shape::Circle(c), 3) => (PointRef::Center(id), c.center),
            (Shape::Arc(a), 3) => (PointRef::Center(id), a.center),
            (Shape::Arc(a), 4) => (PointRef::ArcStart(id), a.start),
            (Shape::Arc(a), 5) => (PointRef::ArcEnd(id), a.end),
            _ => return Err(format!("point {pos} of entity {id}")),
        })
    };
    let mut ez = |c: Ez| requests.push(ConstraintRequest::highest_priority(c));
    // What the export says is held (`fixed`, per parameter) is no unknown of
    // either: gcs holds the parameter, ezpz fixes the number it has for it
    // (all three points of an arc that is held whole; a part of one held has
    // no such numbers).
    let mut first = 0;
    for (e, shape) in case["entities"].as_array().unwrap().iter().zip(&shapes) {
        let p: Vec<f64> = e["params"].as_array().unwrap().iter().map(num).collect();
        if let Some(held) = e.get("fixed").and_then(Value::as_array) {
            let held: Vec<bool> = held.iter().map(|h| h.as_bool().unwrap()).collect();
            for (k, _) in held.iter().enumerate().filter(|(_, &h)| h) {
                sketch.fix_param(first + k);
            }
            match shape {
                Shape::Arc(arc) => {
                    if !held.iter().all(|&h| h) {
                        return Err("a part of an arc held".to_string());
                    }
                    let (cx, cy, r) = (p[0], p[1], p[2]);
                    for (q, (x, y)) in [
                        (arc.center, (cx, cy)),
                        (arc.start, (cx + r * p[3].cos(), cy + r * p[3].sin())),
                        (arc.end, (cx + r * p[4].cos(), cy + r * p[4].sin())),
                    ] {
                        ez(Ez::Fixed(q.id_x(), x));
                        ez(Ez::Fixed(q.id_y(), y));
                    }
                }
                _ => {
                    for (k, _) in held.iter().enumerate().filter(|(_, &h)| h) {
                        let id = same[first + k].expect("a number of both");
                        ez(Ez::Fixed(id, p[k]));
                    }
                }
            }
        }
        first += p.len();
    }
    for c in case["constraints"].as_array().unwrap() {
        let kind = c["kind"].as_str().unwrap();
        let value = || num(&c["value"]);
        let gcs_constraint = match kind {
            "Fixed" => {
                let (p, q) = at(&c["point"])?;
                let (x, y) = (num(&c["x"]), num(&c["y"]));
                ez(Ez::Fixed(q.id_x(), x));
                ez(Ez::Fixed(q.id_y(), y));
                Constraint::Fixed { point: p, x, y }
            }
            "Coincident" => {
                let ((p1, a), (p2, b)) = (at(&c["p1"])?, at(&c["p2"])?);
                ez(Ez::PointsCoincident(a, b));
                Constraint::Coincident(p1, p2)
            }
            "Horizontal" => {
                ez(Ez::Horizontal(line(&c["line"])?));
                Constraint::Horizontal(entity(&c["line"]))
            }
            "Vertical" => {
                ez(Ez::Vertical(line(&c["line"])?));
                Constraint::Vertical(entity(&c["line"]))
            }
            "LineLength" => {
                let l = line(&c["line"])?;
                ez(Ez::Distance(l.p0, l.p1, value()));
                Constraint::LineLength {
                    line: entity(&c["line"]),
                    length: value(),
                }
            }
            "PointDistance" => {
                let ((p1, a), (p2, b)) = (at(&c["p1"])?, at(&c["p2"])?);
                ez(Ez::Distance(a, b, value()));
                Constraint::PointDistance {
                    p1,
                    p2,
                    distance: value(),
                }
            }
            // Both are x1 − x2 (and y1 − y2) = the value.
            "DistanceX" => {
                let ((p1, a), (p2, b)) = (at(&c["p1"])?, at(&c["p2"])?);
                ez(Ez::HorizontalDistance(a, b, value()));
                Constraint::DistanceX {
                    p1,
                    p2,
                    distance: value(),
                }
            }
            "DistanceY" => {
                let ((p1, a), (p2, b)) = (at(&c["p1"])?, at(&c["p2"])?);
                ez(Ez::VerticalDistance(a, b, value()));
                Constraint::DistanceY {
                    p1,
                    p2,
                    distance: value(),
                }
            }
            "Radius" | "Diameter" => {
                let radius = if kind == "Radius" {
                    value()
                } else {
                    value() / 2.0
                };
                let id = entity(&c["circle"]);
                match shapes[id] {
                    Shape::Circle(circle) => ez(Ez::CircleRadius(circle, radius)),
                    Shape::Arc(arc) => ez(Ez::ArcRadius(arc, radius)),
                    _ => return Err("a radius of what is not round".into()),
                }
                if kind == "Radius" {
                    Constraint::Radius { circle: id, radius }
                } else {
                    Constraint::Diameter {
                        circle: id,
                        diameter: value(),
                    }
                }
            }
            "Midpoint" => {
                let (p, q) = at(&c["point"])?;
                ez(Ez::Midpoint(line(&c["line"])?, q));
                Constraint::Midpoint {
                    point: p,
                    line: entity(&c["line"]),
                }
            }
            // Symmetric about a point: the point is the middle of the two.
            "SymmetricPoint" => {
                let ((p1, a), (p2, b), (about, m)) =
                    (at(&c["p1"])?, at(&c["p2"])?, at(&c["about"])?);
                ez(Ez::Midpoint(DatumLineSegment::new(a, b), m));
                Constraint::SymmetricPoint { p1, p2, about }
            }
            "PointOnCircle" => {
                let (p, q) = at(&c["point"])?;
                let round = circle(&c["circle"])?;
                ez(Ez::DistanceVar(round.center, q, round.radius));
                Constraint::PointOnCircle {
                    point: p,
                    circle: entity(&c["circle"]),
                }
            }
            "Parallel" | "Perpendicular" | "Angle" => {
                let (l1, l2) = (line(&c["l1"])?, line(&c["l2"])?);
                let (e1, e2) = (entity(&c["l1"]), entity(&c["l2"]));
                match kind {
                    "Parallel" => {
                        ez(Ez::LinesAtAngle(l1, l2, AngleKind::Parallel));
                        Constraint::Parallel(e1, e2)
                    }
                    "Perpendicular" => {
                        ez(Ez::LinesAtAngle(l1, l2, AngleKind::Perpendicular));
                        Constraint::Perpendicular(e1, e2)
                    }
                    _ => {
                        let angle = num(&c["angle"]);
                        ez(Ez::LinesAtAngle(
                            l1,
                            l2,
                            AngleKind::Other(Angle::from_radians(angle)),
                        ));
                        Constraint::Angle {
                            l1: e1,
                            l2: e2,
                            angle_rad: angle,
                        }
                    }
                }
            }
            "Tangent" if c.get("circle2").is_some() => {
                let (a, b) = (circle(&c["circle"])?, circle(&c["circle2"])?);
                let external = c["external"].as_bool().unwrap();
                let side = if external {
                    CircleSide::Exterior
                } else {
                    CircleSide::Interior
                };
                ez(Ez::CircleTangentToCircle(a, b, side));
                Constraint::CircleCircleTangent {
                    c1: entity(&c["circle"]),
                    c2: entity(&c["circle2"]),
                    external,
                }
            }
            // The side as drawn, for both.
            "Tangent" => {
                let round = circle(&c["circle"])?;
                ez(Ez::LineTangentToCircle(
                    line(&c["line"])?,
                    round,
                    LineSide::Undefined,
                ));
                Constraint::Tangent {
                    circle: entity(&c["circle"]),
                    line: entity(&c["line"]),
                }
            }
            "Unsupported" => {
                return Err(format!(
                    "unsupported {}",
                    c["variant"].as_str().unwrap_or("?")
                ))
            }
            other => return Err(format!("constraint {other}")),
        };
        sketch.add_constraint(gcs_constraint);
    }
    Ok(Built {
        sketch,
        requests,
        guesses,
        same,
    })
}

fn median(mut times: Vec<Duration>) -> Duration {
    times.sort();
    times[times.len() / 2]
}

/// What one solver made of a case.
#[derive(Default, Clone)]
struct Took {
    solved: bool,
    time: Duration,
    /// Which of the shared numbers it leaves free, when known.
    free: Option<Vec<bool>>,
}

fn by_gcs(built: &Built, repeats: usize) -> Took {
    let mut times = Vec::new();
    let mut solved = false;
    let mut last = None;
    for _ in 0..repeats {
        let mut sk = built.sketch.clone();
        let t = Instant::now();
        let r = sk.solve();
        times.push(t.elapsed());
        solved = r.converged;
        last = Some(sk);
    }
    let sk = last.unwrap();
    let mobile = sk.mobility();
    let free = built
        .same
        .iter()
        .zip(&mobile)
        .filter(|(id, _)| id.is_some())
        .map(|(_, &m)| m)
        .collect();
    Took {
        solved,
        time: median(times),
        free: Some(free),
    }
}

fn by_ezpz(built: &Built, repeats: usize, config: &Config) -> Took {
    let mut times = Vec::new();
    let mut solved = false;
    for _ in 0..repeats {
        let guesses = built.guesses.clone();
        let t = Instant::now();
        let out = ezpz::solve(&built.requests, guesses, config.clone());
        times.push(t.elapsed());
        solved = matches!(&out, Ok(o) if o.is_satisfied());
    }
    let free = ezpz::solve_analysis(&built.requests, built.guesses.clone(), config.clone())
        .ok()
        .map(|a| {
            let under = a.analysis.underconstrained();
            built
                .same
                .iter()
                .flatten()
                .map(|id| under.contains(id))
                .collect()
        });
    Took {
        solved,
        time: median(times),
        free,
    }
}

/// n × n points a distance of 1 apart along every edge, a corner and its two
/// neighbours held, drawn a little off (the gap analysis's probe).
fn grid(n: usize) -> Value {
    let mut entities = Vec::new();
    let mut constraints = Vec::new();
    for r in 0..n {
        for c in 0..n {
            let dx = 0.06 * ((r * 7 + c * 13) % 11) as f64 / 11.0 - 0.03;
            let dy = 0.06 * ((r * 5 + c * 3) % 13) as f64 / 13.0 - 0.03;
            entities.push(
                serde_json::json!({"kind": "point", "params": [c as f64 + dx, r as f64 + dy]}),
            );
        }
    }
    let p = |i: usize| serde_json::json!([i, 1]);
    for r in 0..n {
        for c in 0..n {
            let here = r * n + c;
            if c + 1 < n {
                constraints.push(serde_json::json!({"kind": "PointDistance", "p1": p(here), "p2": p(here + 1), "value": 1.0}));
            }
            if r + 1 < n {
                constraints.push(serde_json::json!({"kind": "PointDistance", "p1": p(here), "p2": p(here + n), "value": 1.0}));
            }
        }
    }
    constraints.push(serde_json::json!({"kind": "Fixed", "point": p(0), "x": 0.0, "y": 0.0}));
    constraints
        .push(serde_json::json!({"kind": "DistanceX", "p1": p(1), "p2": p(0), "value": 1.0}));
    constraints
        .push(serde_json::json!({"kind": "DistanceY", "p1": p(n), "p2": p(0), "value": 1.0}));
    serde_json::json!({"entities": entities, "constraints": constraints})
}

fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1e3
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let export = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| "../../tests/corpus/planegcs_export.json".into());
    let repeats: usize = args.get(2).map(|r| r.parse().unwrap()).unwrap_or(5);
    // `matched`: ezpz to gcs's tolerance and iterations (1e-10, 100), not its own (1e-8, 35).
    let matched = args.get(3).is_some_and(|a| a == "matched");
    let config = if matched {
        Config::default()
            .with_convergence_tolerance(1e-10)
            .with_max_iterations(100)
    } else {
        Config::default()
    };
    let corpus: Value =
        serde_json::from_str(&std::fs::read_to_string(&export).expect("the export")).unwrap();

    let mut skipped: BTreeMap<String, usize> = BTreeMap::new();
    // expect → [cases, both solved, gcs only, ezpz only, neither]
    let mut outcome: BTreeMap<String, [usize; 5]> = BTreeMap::new();
    // expect → [cases told, gcs says free, ezpz says free, same free numbers]
    let mut freedom: BTreeMap<String, [usize; 4]> = BTreeMap::new();
    let mut family_time: BTreeMap<String, (usize, f64, f64)> = BTreeMap::new();
    let mut ratios = Vec::new();
    let mut disagreements = Vec::new();
    for case in corpus["cases"].as_array().unwrap() {
        let id = case["id"].as_str().unwrap();
        let expect = case["expect"].as_str().unwrap().to_string();
        let built = match build(case) {
            Ok(b) => b,
            Err(why) => {
                *skipped.entry(why).or_default() += 1;
                continue;
            }
        };
        let (g, e) = (by_gcs(&built, repeats), by_ezpz(&built, repeats, &config));
        let row = outcome.entry(expect.clone()).or_default();
        row[0] += 1;
        row[match (g.solved, e.solved) {
            (true, true) => 1,
            (true, false) => 2,
            (false, true) => 3,
            (false, false) => 4,
        }] += 1;
        if g.solved != e.solved {
            let warned = match ezpz::solve(&built.requests, built.guesses.clone(), config.clone()) {
                Ok(o) => format!(
                    "{:?}",
                    o.warnings()
                        .iter()
                        .map(|w| format!("{:?}", w.content))
                        .collect::<Vec<_>>()
                ),
                Err(e) => format!("error {}", e.error),
            };
            disagreements.push(format!(
                "{id} ({expect}): gcs {} ezpz {} {warned}",
                g.solved, e.solved
            ));
        }
        if let (Some(gf), Some(ef)) = (&g.free, &e.free) {
            let f = freedom.entry(expect.clone()).or_default();
            f[0] += 1;
            f[1] += gf.iter().any(|&m| m) as usize;
            f[2] += ef.iter().any(|&m| m) as usize;
            f[3] += (gf == ef) as usize;
        }
        if g.solved && e.solved {
            let family = case["family"].as_str().unwrap().to_string();
            let t = family_time.entry(family).or_default();
            t.0 += 1;
            t.1 += ms(g.time);
            t.2 += ms(e.time);
            ratios.push(ms(e.time) / ms(g.time));
        }
    }

    println!(
        "gcs (path) and ezpz 0.2.29 on {export}, {repeats} repeats, the median; ezpz {}",
        if matched {
            "at 1e-10 and 100 iterations, as gcs"
        } else {
            "at its defaults (1e-8, 35)"
        }
    );
    println!("\nnot built for both: {}", skipped.values().sum::<usize>());
    for (why, n) in &skipped {
        println!("  {n:>4}  {why}");
    }
    println!("\nsolved (expect: cases | both | gcs only | ezpz only | neither)");
    for (expect, r) in &outcome {
        println!(
            "  {expect:<10} {:>4} | {:>4} | {:>4} | {:>4} | {:>4}",
            r[0], r[1], r[2], r[3], r[4]
        );
    }
    println!("\nfree numbers after the solve (expect: told | gcs some free | ezpz some free | the same ones)");
    for (expect, f) in &freedom {
        println!(
            "  {expect:<10} {:>4} | {:>4} | {:>4} | {:>4}",
            f[0], f[1], f[2], f[3]
        );
    }
    println!("\ncold solve, both solved (family: cases | gcs ms | ezpz ms, summed)");
    for (family, (n, g, e)) in &family_time {
        println!("  {family:<16} {n:>4} | {g:>9.3} | {e:>9.3}");
    }
    ratios.sort_by(f64::total_cmp);
    if !ratios.is_empty() {
        let geo = (ratios.iter().map(|r| r.ln()).sum::<f64>() / ratios.len() as f64).exp();
        println!(
            "  ezpz / gcs per case: geometric mean {geo:.2}, median {:.2}, from {:.2} to {:.2}",
            ratios[ratios.len() / 2],
            ratios[0],
            ratios[ratios.len() - 1]
        );
    }
    println!("\ndisagreements on solved: {}", disagreements.len());
    for d in &disagreements {
        println!("  {d}");
    }

    println!("\na tightly coupled grid (n: parameters | gcs ms solved? | ezpz ms solved?)");
    for n in [10usize, 20, 30, 40, 50] {
        let built = build(&grid(n)).unwrap();
        let (g, e) = (by_gcs(&built, repeats), by_ezpz(&built, repeats, &config));
        println!(
            "  {n:>3}: {:>5} | {:>8.2} {} | {:>8.2} {}",
            2 * n * n,
            ms(g.time),
            g.solved,
            ms(e.time),
            e.solved
        );
    }
}
