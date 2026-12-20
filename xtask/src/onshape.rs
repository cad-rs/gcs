//! An Onshape sketch, as SketchGraphs keeps it (the sketch feature's own
//! JSON), as a gcs sketch.
//!
//! **Entities.** Points, line segments, circles and arcs of circles, at the
//! geometry Onshape solved them to (metres): a segment from its line's point
//! and direction at the parameters of its ends, an arc from its circle's
//! centre, radius and X direction at the angles of its ends (counter-clockwise
//! for gcs; a clockwise arc of Onshape's has its ends the other way round).
//! Ellipses, splines, conics, text and images are not converted: a sketch
//! with a constraint on one is left out, and one is dropped where nothing
//! refers to it. A sketch with a line of no length or a circle of no radius
//! (a fillet or a trim leaves one) is left out: drawn off, such a piece has a
//! size, and the solve that takes it back to none is refused as a collapse,
//! so the sketch would not solve again from near where it was. (Onshape keeps
//! such a line's direction, which a line of gcs, from its ends, has not.)
//!
//! **References outside the sketch.** What is projected, intersected,
//! pierced or silhouetted is model geometry brought into the sketch, which the
//! sketch cannot move: it is held where it is (a projected end, the point; a
//! projected edge, the curve). The data has not the geometry outside the
//! sketch (the origin, a model edge), so a constraint on it holds what it is
//! on in the sketch where it is: more than the constraint does (a point on an
//! edge could slide along it), so such a sketch has fewer freedoms than it had
//! in Onshape. A point is held by its own numbers, an arc's end (which has
//! none) by `Fixed`.
//!
//! **Constraints.**
//!
//! - `COINCIDENT`: of two points, `Coincident`; of a point and a line or a
//!   circle, `PointOnLine`, `PointOnCircle`; of two lines, `Collinear`; of two
//!   circles, `Concentric` and `EqualRadius`;
//! - `HORIZONTAL`, `VERTICAL`: of a line, `Horizontal`, `Vertical`; of two
//!   points, `HorizontalPoints`, `VerticalPoints`;
//! - `PARALLEL`, `PERPENDICULAR`: of two lines;
//! - `TANGENT`: of a line and a circle, `Tangent`; of two circles,
//!   `CircleCircleTangent`, outside or inside as they are drawn (an arc in
//!   either, `ArcArcTangent`);
//! - `EQUAL`: of lines, `EqualLength`; of circles, `EqualRadius` (each to the
//!   first);
//! - `MIDPOINT`: a point and a line or an arc, `Midpoint`;
//! - `CONCENTRIC`: of two circles, `Concentric`; of a point and a circle, the
//!   point on its centre;
//! - `MIRROR`: two points, `Symmetric` about the line; two lines, their ends
//!   (each to the one the other's mirror image is nearer); two circles, their
//!   centres and `EqualRadius`;
//! - `FIX`: the point, or the entity, held where it is;
//! - `DISTANCE` (to the nearest, along X, along Y): of two points,
//!   `PointDistance` (`Coincident` where it is nothing), `DistanceX`,
//!   `DistanceY`; of a point and a line,
//!   `PointLineDistance`; of two lines, `Parallel` and the distance of the
//!   first's start from the second; of a point and a circle,
//!   `PointCircleDistance` (or `PointDistance` to its centre); of a line and
//!   a circle, `CircleLineDistance` on the side the centre is; of two
//!   circles, `CircleCircleDistance`, outside one another or one inside the
//!   other. Onshape measures to either side of a circle; which one is read
//!   from what the expression and the geometry agree on (the near one where
//!   none does), and a far one is the constraint's `far`;
//! - `LENGTH` of a line, `DIAMETER` and `RADIUS` of a circle, `ANGLE` of two
//!   lines.
//!
//! A dimension `driven` (for reference) is no constraint. The value of a
//! dimension is its expression where that is a number with a unit (metres,
//! radians); otherwise (a variable, arithmetic, no unit) what the geometry
//! measures. A signed one (a distance along an axis or from a line, an angle
//! from one line to another) has its sign, and an angle the side it is on,
//! from the geometry. Where the expression and the geometry disagree is
//! counted: that is a sketch Onshape did not leave solved, or a dimension
//! read otherwise than Onshape meant it.
//!
//! Other constraints (offsets, patterns, conics, …) leave the sketch out.
//!
//! **Vocabulary.** Whether gcs has what each constraint asks for, converted
//! here or not, is counted apart (`vocabulary`): the coverage of real
//! sketches' constraints that P6 asks for.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};

use gcs::constraint::Constraint as K;
use gcs::{EntityId, PointRef, Sketch};
use glam::DVec2;
use serde_json::Value;

/// A reference, resolved: a point, a line or a circle (or an arc's circle),
/// with where it is.
#[derive(Clone, Copy)]
enum R {
    P(PointRef, DVec2),
    L(EntityId, DVec2, DVec2),
    C(EntityId, DVec2, f64, bool),
}

/// What a reference is on, for the vocabulary (`vocabulary`): of every
/// entity, converted or not.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Geo {
    Point,
    Line,
    Circle,
    Arc,
    Ellipse,
    Spline,
    Conic,
    /// Text, an image.
    Other,
    /// Something outside the sketch.
    Outside,
    /// A reference to nothing of the sketch.
    Unknown,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Point,
    Line,
    Circle,
    Arc,
}

#[derive(Clone, Copy)]
struct Entity {
    id: EntityId,
    kind: Kind,
    /// A point's place; a line's start (and `b` its end); a circle's centre.
    a: DVec2,
    b: DVec2,
    radius: f64,
    /// An arc's ends as gcs has them (Onshape's start is gcs's end where it
    /// went clockwise).
    swapped: bool,
    starts: DVec2,
    ends: DVec2,
}

/// What became of a sketch.
#[derive(Default)]
pub struct Converted {
    pub sketch: Option<Sketch>,
    /// Why it was left out, where it was.
    pub left: Option<String>,
    /// What was done, counted: kinds of constraint converted, driven
    /// dimensions, values from the expression or the geometry, where they
    /// disagree, entities dropped.
    pub counts: BTreeMap<String, usize>,
    pub entities: usize,
    pub constraints: usize,
    /// How large it is: the largest distance of its points (ends, centres)
    /// from their middle, and at least a millimetre.
    pub size: f64,
}

struct Builder {
    sketch: Sketch,
    entities: HashMap<String, Entity>,
    /// What every entity is, converted or not.
    kinds: HashMap<String, Geo>,
    /// The derived points held by `Fixed` (`Builder::hold`).
    held: Vec<PointRef>,
    counts: BTreeMap<String, usize>,
    constraints: usize,
}

fn f(v: &Value, key: &str) -> f64 {
    v[key].as_f64().unwrap_or(f64::NAN)
}

/// A number with a unit, in metres or radians; none for anything else.
pub fn quantity(expression: &str, angle: bool) -> Option<f64> {
    let text = expression.trim();
    let split = text
        .find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E')))
        .unwrap_or(text.len());
    // "e" may begin a unit (none here does), and a bare number has no unit.
    let (number, unit) = text.split_at(split);
    let number: f64 = number.trim().parse().ok()?;
    let scale = match unit.trim() {
        "mm" | "millimeter" | "millimeters" => 1e-3,
        "cm" | "centimeter" | "centimeters" => 1e-2,
        "m" | "meter" | "meters" => 1.0,
        "in" | "inch" | "inches" => 0.0254,
        "ft" | "foot" | "feet" => 0.3048,
        "deg" | "degree" | "degrees" if angle => PI / 180.0,
        "rad" | "radian" | "radians" if angle => 1.0,
        _ => return None,
    };
    let lengthy = !matches!(
        unit.trim(),
        "deg" | "degree" | "degrees" | "rad" | "radian" | "radians"
    );
    (lengthy != angle).then_some(number * scale)
}

impl Builder {
    fn bump(&mut self, what: impl Into<String>) {
        *self.counts.entry(what.into()).or_default() += 1;
    }

    fn add(&mut self, c: K) {
        self.sketch.add_constraint(c);
        self.constraints += 1;
    }

    /// An entity of the sketch, from its JSON; false for one of no kind
    /// converted.
    fn entity(&mut self, e: &Value) -> bool {
        let m = &e["message"];
        let key = m["entityId"].as_str().unwrap_or("").to_string();
        let t = e["typeName"].as_str().unwrap_or("");
        let g = &m["geometry"]["message"];
        let gt = m["geometry"]["typeName"].as_str().unwrap_or("");
        let geo = match (t, gt) {
            ("BTMSketchPoint", _) => Geo::Point,
            (_, "BTCurveGeometryLine") => Geo::Line,
            ("BTMSketchCurve", "BTCurveGeometryCircle") => Geo::Circle,
            (_, "BTCurveGeometryCircle") => Geo::Arc,
            (_, "BTCurveGeometryEllipse") => Geo::Ellipse,
            (_, g) if g.contains("Spline") => Geo::Spline,
            (_, "BTCurveGeometryConic") => Geo::Conic,
            _ => Geo::Other,
        };
        self.kinds.insert(key.clone(), geo);
        let entity = match (t, gt) {
            ("BTMSketchPoint", _) => {
                let p = DVec2::new(f(m, "x"), f(m, "y"));
                let id = self.sketch.add_point(p.x, p.y);
                Entity::point(id, p)
            }
            ("BTMSketchCurveSegment", "BTCurveGeometryLine") => {
                let p = DVec2::new(f(g, "pntX"), f(g, "pntY"));
                let d = DVec2::new(f(g, "dirX"), f(g, "dirY")).normalize_or_zero();
                let (a, b) = (p + d * f(m, "startParam"), p + d * f(m, "endParam"));
                let id = self.sketch.add_line(a.x, a.y, b.x, b.y);
                Entity {
                    id,
                    kind: Kind::Line,
                    a,
                    b,
                    radius: 0.0,
                    swapped: false,
                    starts: a,
                    ends: b,
                }
            }
            ("BTMSketchCurve", "BTCurveGeometryCircle") => {
                let c = DVec2::new(f(g, "xCenter"), f(g, "yCenter"));
                let r = f(g, "radius");
                let id = self.sketch.add_circle(c.x, c.y, r);
                Entity {
                    id,
                    kind: Kind::Circle,
                    a: c,
                    b: c,
                    radius: r,
                    swapped: false,
                    starts: c,
                    ends: c,
                }
            }
            ("BTMSketchCurveSegment", "BTCurveGeometryCircle") => {
                let c = DVec2::new(f(g, "xCenter"), f(g, "yCenter"));
                let r = f(g, "radius");
                let x = f(g, "yDir").atan2(f(g, "xDir"));
                let (t0, t1) = (f(m, "startParam"), f(m, "endParam"));
                let clockwise = g["clockwise"].as_bool().unwrap_or(false);
                let (mut a0, mut a1) = if clockwise {
                    (x - t1, x - t0)
                } else {
                    (x + t0, x + t1)
                };
                while a1 <= a0 {
                    a1 += TAU;
                }
                while a1 - a0 > TAU {
                    a0 += TAU;
                }
                let id = self.sketch.add_arc(c.x, c.y, r, a0, a1);
                let at = |a: f64| c + r * DVec2::new(a.cos(), a.sin());
                Entity {
                    id,
                    kind: Kind::Arc,
                    a: c,
                    b: c,
                    radius: r,
                    swapped: clockwise,
                    starts: at(a0),
                    ends: at(a1),
                }
            }
            _ => return false,
        };
        if entity.a.is_finite() && entity.b.is_finite() && entity.radius.is_finite() {
            self.entities.insert(key, entity);
        }
        true
    }

    /// A reference by its id in the sketch: an entity, or a point of one.
    fn resolve(&self, reference: &str) -> Option<R> {
        if let Some(e) = self.entities.get(reference) {
            return Some(match e.kind {
                Kind::Point => R::P(PointRef::Point(e.id), e.a),
                Kind::Line => R::L(e.id, e.a, e.b),
                Kind::Circle => R::C(e.id, e.a, e.radius, false),
                Kind::Arc => R::C(e.id, e.a, e.radius, true),
            });
        }
        let (base, suffix) = reference.rsplit_once('.')?;
        let e = self.entities.get(base)?;
        let suffix = suffix.trim_end_matches(|c: char| c.is_ascii_digit());
        let suffix = suffix.strip_suffix("Snap").unwrap_or(suffix);
        Some(match (e.kind, suffix) {
            (Kind::Line, "start") => R::P(PointRef::LineStart(e.id), e.a),
            (Kind::Line, "end") => R::P(PointRef::LineEnd(e.id), e.b),
            (Kind::Circle | Kind::Arc, "center") => R::P(PointRef::Center(e.id), e.a),
            (Kind::Arc, "start") if e.swapped => R::P(PointRef::ArcEnd(e.id), e.ends),
            (Kind::Arc, "start") => R::P(PointRef::ArcStart(e.id), e.starts),
            (Kind::Arc, "end") if e.swapped => R::P(PointRef::ArcStart(e.id), e.starts),
            (Kind::Arc, "end") => R::P(PointRef::ArcEnd(e.id), e.ends),
            _ => return None,
        })
    }

    /// What a reference of the sketch is on: an entity's kind, or a point of
    /// one (an end, a centre, a spline's inner point `<id>.<k>.internal`; a
    /// part of text or of an image is of that).
    fn geo(&self, reference: &str) -> Geo {
        let mut base = reference;
        loop {
            if let Some(&g) = self.kinds.get(base) {
                return if base.len() == reference.len() || g == Geo::Other {
                    g
                } else {
                    Geo::Point
                };
            }
            match base.rsplit_once('.') {
                Some((shorter, _)) => base = shorter,
                None => return Geo::Unknown,
            }
        }
    }

    /// Holds what a reference is where it is: a point by its own numbers (an
    /// arc's end, which has none, by `Fixed`), a curve whole.
    fn hold(&mut self, r: R) {
        match r {
            R::P(p, at) => match p.stored(&self.sketch.entities) {
                Some((x, y)) => {
                    self.sketch.fix_param(x);
                    self.sketch.fix_param(y);
                }
                None if !self.held.contains(&p) => {
                    self.held.push(p);
                    self.add(K::Fixed {
                        point: p,
                        x: at.x,
                        y: at.y,
                    });
                }
                None => {}
            },
            R::L(id, ..) | R::C(id, ..) => {
                self.sketch.fix_entity(id);
            }
        }
    }

    /// Which of the distances `candidates` (what the geometry measures to one
    /// side or the other of each circle) the expression is, by magnitude; the
    /// first where it says no number, and where it is none of them (a sketch
    /// Onshape did not leave solved), counted.
    fn side(&mut self, expression: Option<&str>, candidates: &[f64]) -> usize {
        let Some(v) = expression.and_then(|x| quantity(x, false)) else {
            self.bump("DISTANCE to a circle: no number, the near side taken");
            return 0;
        };
        let near = |c: &f64| (c.abs() - v.abs()).abs() <= 1e-6 * v.abs().max(1e-3);
        match candidates.iter().position(near) {
            Some(k) => {
                if k > 0 && candidates.len() > 1 {
                    self.bump("DISTANCE to a circle: not the first side");
                }
                k
            }
            None => {
                self.bump(
                    "DISTANCE to a circle: no side is what the expression says, the first taken",
                );
                0
            }
        }
    }

    /// The value of a dimension: its expression where that says, else what
    /// the geometry measures (`measured`, which also gives the sign); counted
    /// either way, and where the two disagree.
    fn value(&mut self, kind: &str, expression: Option<&str>, measured: f64, angle: bool) -> f64 {
        let parsed = expression.and_then(|x| quantity(x, angle));
        match parsed {
            Some(v) => {
                self.bump("values from the expression");
                let tolerance = if angle {
                    1e-6
                } else {
                    1e-6 * measured.abs().max(1e-3)
                };
                if (v.abs() - measured.abs()).abs() > tolerance {
                    self.bump(format!(
                        "{kind}: the expression is not what the geometry measures"
                    ));
                }
                v.abs()
                    .copysign(if measured == 0.0 { 1.0 } else { measured })
            }
            None => {
                self.bump("values from the geometry");
                measured
            }
        }
    }

    /// One constraint; `Err` with why where the sketch is to be left out.
    fn constraint(&mut self, c: &Value) -> Result<(), String> {
        let m = &c["message"];
        let kind = m["constraintType"].as_str().unwrap_or("?").to_string();
        let mut locals: Vec<(String, String)> = Vec::new();
        let mut params: HashMap<String, Value> = HashMap::new();
        let mut external = false;
        for p in m["parameters"].as_array().into_iter().flatten() {
            let pm = &p["message"];
            let id = pm["parameterId"].as_str().unwrap_or("").to_string();
            if id.starts_with("external") {
                external = true;
            } else if id.starts_with("local") {
                if let Some(v) = pm["value"].as_str() {
                    locals.push((id.clone(), v.to_string()));
                }
            }
            params.insert(id, pm.clone());
        }
        if params.get("driven").and_then(|p| p["value"].as_bool()) == Some(true) {
            self.bump("driven dimensions (for reference)");
            return Ok(());
        }
        let direction = params
            .get("direction")
            .and_then(|p| p["value"].as_str())
            .unwrap_or("MINIMUM")
            .to_string();
        let mut on: Vec<Geo> = locals.iter().map(|(_, r)| self.geo(r)).collect();
        if external {
            on.push(Geo::Outside);
        }
        on.sort();
        on.dedup();
        match vocabulary(&kind, &on, &direction) {
            Ok(()) => self.bump("in gcs's vocabulary"),
            Err(why) => self.bump(format!("not in gcs's vocabulary: {kind} {why}")),
        }
        let brought = matches!(
            kind.as_str(),
            "PROJECTED" | "INTERSECTED" | "PIERCE" | "SILHOUETTED"
        );
        if brought || external {
            // What the sketch takes from outside itself is held where it is:
            // the data has not that geometry, and it moves with none of the
            // sketch's. The geometry of the sketch a constraint ties to it is
            // held too (more than the constraint holds it: a point on an edge
            // can slide along it).
            let mut resolved = Vec::new();
            for (_, r) in &locals {
                let what = (self.resolve(r))
                    .ok_or_else(|| format!("a {kind} on an entity of no kind converted"))?;
                resolved.push(what);
            }
            for r in resolved {
                self.hold(r);
            }
            if brought {
                self.bump(format!("{kind}: held where it is"));
            } else {
                self.bump(format!(
                    "{kind} on something outside the sketch: what it is on in the sketch held"
                ));
            }
            return Ok(());
        }
        let named = |name: &str| {
            locals
                .iter()
                .find(|(id, _)| id == name)
                .map(|(_, r)| r.as_str())
        };
        // A line Onshape has cut down to nothing (a fillet takes all of it)
        // still has its direction there; a line of gcs, from its ends, has
        // none. What asks for that direction cannot be converted.
        let no_length =
            |r: &str| matches!(self.resolve(r), Some(R::L(_, s, e)) if s.distance(e) <= 1e-9);
        if locals.iter().any(|(_, r)| no_length(r)) {
            return Err(format!(
                "a {kind} on a line of no length (its direction is Onshape's alone)"
            ));
        }
        let refs: Vec<R> = {
            let order = [
                "localFirst",
                "localSecond",
                "local0",
                "local1",
                "local2",
                "local3",
            ];
            let mut out = Vec::new();
            for name in order {
                if let Some(r) = named(name) {
                    out.push(
                        self.resolve(r)
                            .ok_or_else(|| format!("a {kind} on an entity of no kind converted"))?,
                    );
                }
            }
            out
        };
        let expression = |name: &str| {
            params
                .get(name)
                .and_then(|p| p["expression"].as_str())
                .map(str::to_string)
        };
        let unknown = || Err(format!("a {kind} of what it is not converted for"));
        use R::*;
        match (kind.as_str(), &refs[..]) {
            ("COINCIDENT", [a, rest @ ..]) if !rest.is_empty() => {
                for b in rest {
                    match (*a, *b) {
                        (P(p, _), P(q, _)) => self.add(K::Coincident(p, q)),
                        (P(p, _), L(l, ..)) | (L(l, ..), P(p, _)) => {
                            self.add(K::PointOnLine { point: p, line: l })
                        }
                        (P(p, _), C(c, ..)) | (C(c, ..), P(p, _)) => self.add(K::PointOnCircle {
                            point: p,
                            circle: c,
                        }),
                        (L(l1, ..), L(l2, ..)) => self.add(K::Collinear(l1, l2)),
                        (C(c1, ..), C(c2, ..)) => {
                            self.add(K::Concentric(c1, c2));
                            self.add(K::EqualRadius(c1, c2));
                        }
                        _ => return unknown(),
                    }
                }
            }
            ("HORIZONTAL", [L(l, ..)]) => self.add(K::Horizontal(*l)),
            ("VERTICAL", [L(l, ..)]) => self.add(K::Vertical(*l)),
            ("HORIZONTAL", [P(p, _), P(q, _)]) => self.add(K::HorizontalPoints(*p, *q)),
            ("VERTICAL", [P(p, _), P(q, _)]) => self.add(K::VerticalPoints(*p, *q)),
            ("PARALLEL", [L(a, ..), L(b, ..)]) => self.add(K::Parallel(*a, *b)),
            ("PERPENDICULAR", [L(a, ..), L(b, ..)]) => self.add(K::Perpendicular(*a, *b)),
            ("TANGENT", [L(l, ..), C(c, ..)]) | ("TANGENT", [C(c, ..), L(l, ..)]) => {
                self.add(K::Tangent {
                    circle: *c,
                    line: *l,
                })
            }
            ("TANGENT", [C(a, ca, ra, arc_a), C(b, cb, rb, arc_b)]) => {
                let d = ca.distance(*cb);
                let external = (d - (ra + rb)).abs() <= (d - (ra - rb).abs()).abs();
                if *arc_a || *arc_b {
                    self.add(K::ArcArcTangent {
                        a1: *a,
                        a2: *b,
                        external,
                    });
                } else {
                    self.add(K::CircleCircleTangent {
                        c1: *a,
                        c2: *b,
                        external,
                    });
                }
            }
            ("EQUAL", [first, rest @ ..]) if !rest.is_empty() => {
                for other in rest {
                    match (*first, *other) {
                        (L(a, ..), L(b, ..)) => self.add(K::EqualLength(a, b)),
                        (C(a, ..), C(b, ..)) => self.add(K::EqualRadius(a, b)),
                        _ => return unknown(),
                    }
                }
            }
            ("CONCENTRIC", [C(a, ..), C(b, ..)]) => self.add(K::Concentric(*a, *b)),
            ("CONCENTRIC", [P(p, _), C(c, ..)]) | ("CONCENTRIC", [C(c, ..), P(p, _)]) => {
                self.add(K::Coincident(*p, PointRef::Center(*c)))
            }
            ("MIDPOINT", _) => {
                let mut all = Vec::new();
                for name in ["localMidpoint", "localEntity1", "localEntity2"] {
                    if let Some(r) = named(name) {
                        all.push(self.resolve(r).ok_or_else(|| {
                            format!("a {kind} on an entity of no kind converted")
                        })?);
                    }
                }
                match all[..] {
                    [P(p, _), L(l, ..)] | [L(l, ..), P(p, _)] => {
                        self.add(K::Midpoint { point: p, line: l })
                    }
                    [P(p, _), C(c, .., true)] | [C(c, .., true), P(p, _)] => {
                        self.add(K::Midpoint { point: p, line: c })
                    }
                    [P(mid, _), P(a, _), P(b, _)] => self.add(K::SymmetricPoint {
                        p1: a,
                        p2: b,
                        about: mid,
                    }),
                    _ => return unknown(),
                }
            }
            ("MIRROR", [a, b]) => {
                let mirror = named("localMirror").and_then(|r| self.resolve(r));
                let Some(L(line, m0, m1)) = mirror else {
                    return unknown();
                };
                let reflect = |p: DVec2| {
                    let d = (m1 - m0).normalize_or_zero();
                    let v = p - m0;
                    m0 + 2.0 * d * v.dot(d) - v
                };
                match (*a, *b) {
                    (P(p, _), P(q, _)) => self.add(K::Symmetric { p1: p, p2: q, line }),
                    (L(l1, s1, e1), L(l2, s2, e2)) => {
                        let straight = reflect(s1).distance(s2) <= reflect(s1).distance(e2);
                        let _ = e1;
                        let (to_start, to_end) = if straight {
                            (PointRef::LineStart(l2), PointRef::LineEnd(l2))
                        } else {
                            (PointRef::LineEnd(l2), PointRef::LineStart(l2))
                        };
                        self.add(K::Symmetric {
                            p1: PointRef::LineStart(l1),
                            p2: to_start,
                            line,
                        });
                        self.add(K::Symmetric {
                            p1: PointRef::LineEnd(l1),
                            p2: to_end,
                            line,
                        });
                    }
                    (C(c1, ..), C(c2, ..)) => {
                        self.add(K::Symmetric {
                            p1: PointRef::Center(c1),
                            p2: PointRef::Center(c2),
                            line,
                        });
                        self.add(K::EqualRadius(c1, c2));
                    }
                    _ => return unknown(),
                }
            }
            ("FIX", [P(p, at)]) => self.add(K::Fixed {
                point: *p,
                x: at.x,
                y: at.y,
            }),
            ("FIX", [L(l, ..)]) | ("FIX", [C(l, ..)]) => {
                self.sketch.fix_entity(*l);
            }
            ("DISTANCE", [a, b]) => {
                let x = expression("length");
                match (direction.as_str(), *a, *b) {
                    ("MINIMUM", P(p, pa), P(q, qa)) => {
                        let d = self.value("DISTANCE", x.as_deref(), pa.distance(qa), false);
                        self.add(distance_or_coincident(p, q, d));
                    }
                    ("HORIZONTAL", P(p, pa), P(q, qa)) => {
                        let d = self.value("DISTANCE", x.as_deref(), pa.x - qa.x, false);
                        self.add(K::DistanceX {
                            p1: p,
                            p2: q,
                            distance: d,
                        });
                    }
                    ("VERTICAL", P(p, pa), P(q, qa)) => {
                        let d = self.value("DISTANCE", x.as_deref(), pa.y - qa.y, false);
                        self.add(K::DistanceY {
                            p1: p,
                            p2: q,
                            distance: d,
                        });
                    }
                    ("MINIMUM", P(p, pa), L(l, s, e)) | ("MINIMUM", L(l, s, e), P(p, pa)) => {
                        let d = self.value("DISTANCE", x.as_deref(), left(pa, s, e), false);
                        self.add(K::PointLineDistance {
                            point: p,
                            line: l,
                            distance: d,
                        });
                    }
                    ("MINIMUM", L(l1, s1, _), L(l2, s2, e2)) => {
                        let d = self.value("DISTANCE", x.as_deref(), left(s1, s2, e2), false);
                        self.add(K::Parallel(l1, l2));
                        self.add(K::PointLineDistance {
                            point: PointRef::LineStart(l1),
                            line: l2,
                            distance: d,
                        });
                    }
                    // Onshape measures to either side of a circle (its
                    // `halfSpace` parameters, which say it relative to the
                    // dimension, not read here): the side is the one the
                    // expression and the geometry agree on. gcs's distances
                    // are to the near or the far side of each circle, or to
                    // the centre. Where the expression says no number, every
                    // side agrees: the near one.
                    ("MINIMUM", P(p, pa), C(c, ca, r, _))
                    | ("MINIMUM", C(c, ca, r, _), P(p, pa)) => {
                        let centre = pa.distance(ca);
                        let sides = [centre, centre - r, centre + r];
                        match self.side(x.as_deref(), &sides) {
                            0 => {
                                let d = self.value("DISTANCE", x.as_deref(), centre, false);
                                self.add(distance_or_coincident(p, PointRef::Center(c), d));
                            }
                            k => {
                                let d = self.value("DISTANCE", x.as_deref(), sides[k], false);
                                self.add(K::PointCircleDistance {
                                    point: p,
                                    circle: c,
                                    distance: d,
                                    far: k == 2,
                                });
                            }
                        }
                    }
                    ("MINIMUM", L(l, s, e), C(c, ca, r, _))
                    | ("MINIMUM", C(c, ca, r, _), L(l, s, e)) => {
                        let off = left(ca, s, e);
                        let sides = [off.abs() - r, off.abs() + r];
                        let k = self.side(x.as_deref(), &sides);
                        let d = self.value("DISTANCE", x.as_deref(), sides[k], false);
                        self.add(K::CircleLineDistance {
                            circle: c,
                            line: l,
                            distance: d,
                            left: off > 0.0,
                            far: k == 1,
                        });
                    }
                    ("MINIMUM", C(c1, a1, r1, _), C(c2, a2, r2, _)) => {
                        let d = a1.distance(a2);
                        let apart = d >= r1.max(r2);
                        // The near sides either way (one inside the other
                        // is the near side too, as the signs have it), then
                        // the far sides as the circles are drawn.
                        let mut sides = vec![
                            (true, false, false, d - r1 - r2),
                            (false, false, false, (r1 - r2).abs() - d),
                        ];
                        for far in [[true, false], [false, true], [true, true]] {
                            let gap = circle_gap(apart, far, d, r1, r2);
                            sides.push((apart, far[0], far[1], gap));
                        }
                        // Where the expression says nothing, as they are drawn.
                        let which = match x.as_deref().and_then(|x| quantity(x, false)) {
                            Some(_) => {
                                let gaps: Vec<f64> = sides.iter().map(|s| s.3).collect();
                                self.side(x.as_deref(), &gaps)
                            }
                            None => usize::from(!apart),
                        };
                        let (external, far1, far2, gap) = sides[which];
                        let v = self.value("DISTANCE", x.as_deref(), gap, false);
                        self.add(K::CircleCircleDistance {
                            c1,
                            c2,
                            distance: v,
                            external,
                            far1,
                            far2,
                        });
                    }
                    _ => {
                        return Err(format!(
                            "a DISTANCE ({direction}) of what it is not converted for"
                        ))
                    }
                }
            }
            ("LENGTH", [L(l, s, e)]) => {
                let d = self.value(
                    "LENGTH",
                    expression("length").as_deref(),
                    s.distance(*e),
                    false,
                );
                self.add(K::LineLength {
                    line: *l,
                    length: d.abs(),
                });
            }
            ("DIAMETER", [C(c, _, r, _)]) => {
                let d = self.value("DIAMETER", expression("length").as_deref(), 2.0 * r, false);
                self.add(K::Diameter {
                    circle: *c,
                    diameter: d.abs(),
                });
            }
            ("RADIUS", [C(c, _, r, _)]) => {
                let d = self.value("RADIUS", expression("length").as_deref(), *r, false);
                self.add(K::Radius {
                    circle: *c,
                    radius: d.abs(),
                });
            }
            ("ANGLE", [L(l1, s1, e1), L(l2, s2, e2)]) => {
                let turn = |s: DVec2, e: DVec2| (e - s).y.atan2((e - s).x);
                // From the first to the second, as gcs reads it: modulo π.
                let measured = wrap(turn(*s2, *e2) - turn(*s1, *e1));
                let angle = match expression("angle")
                    .as_deref()
                    .and_then(|x| quantity(x, true))
                {
                    Some(v) => {
                        self.bump("values from the expression");
                        // The one of ±v (modulo π) nearest the geometry.
                        let best = [v, -v, PI - v, v - PI]
                            .into_iter()
                            .map(|c| (wrap(c - measured).abs(), c))
                            .fold((f64::INFINITY, v), |a, b| if b.0 < a.0 { b } else { a });
                        if best.0 > 1e-6 {
                            self.bump("ANGLE: the expression is not what the geometry measures");
                        }
                        measured + wrap(best.1 - measured)
                    }
                    None => {
                        self.bump("values from the geometry");
                        measured
                    }
                };
                self.add(K::Angle {
                    l1: *l1,
                    l2: *l2,
                    angle_rad: angle,
                });
            }
            _ => return unknown(),
        }
        self.bump(format!("{kind}: converted"));
        Ok(())
    }
}

/// Whether gcs's 2D vocabulary has what a constraint of Onshape's `kind`
/// on such geometry (`on`, each kind once) asks for, converted here or not:
/// the coverage of P6. Geometry outside the sketch is geometry gcs holds; a
/// conic (Onshape's, with its rho), text and an image are what gcs has not.
/// With what, by kind:
///
/// - held geometry (`fix_entity`, `Fixed`): what is projected, intersected,
///   pierced or silhouetted, and `FIX`;
/// - `Offset`; a `Copy` by `Turn`, `Move` or `Mirror`: offsets, circular
///   and linear patterns, mirrors;
/// - coincidence, tangency, a normal, equal curvature, concentricity, of
///   points, lines, circles, arcs, ellipses and splines (through a contact
///   where a curve is not a line or a circle), but two splines made one;
/// - horizontal, vertical, of lines and points (an ellipse's axis through
///   its major end); parallel, perpendicular and an angle of lines, an arc's
///   angle (`ArcAngle`);
/// - a midpoint of a line or an arc, or of two points (`SymmetricPoint`);
/// - equal lines, circles and arcs, ellipses (both radii);
/// - a distance between points, lines, circles and arcs (along X or Y,
///   between points), to the near side of a circle or its centre (one to
///   the far side, which gcs has not, is taken out where it is converted:
///   `Builder::side`); a length of a line or of a curve (`CurveLength`); a
///   diameter or a radius of a circle or an arc, an ellipse's major or minor
///   diameter;
/// - a centre line dimension (twice the distance from the centre line), a
///   quadrant (on the circle, level with its centre; an ellipse's major or
///   minor end).
fn vocabulary(kind: &str, on: &[Geo], direction: &str) -> Result<(), String> {
    use Geo::*;
    let all = |allowed: &[Geo]| on.iter().all(|g| allowed.contains(g));
    // An Onshape conic is a rational quadratic Bézier, which gcs has as a
    // spline of degree two whose middle weight is `rho / (1 − rho)`: a given
    // `rho` is that weight (a solve does not change it).
    let curves = [Point, Line, Circle, Arc, Ellipse, Spline, Conic, Outside];
    let ok = match kind {
        "PROJECTED" | "INTERSECTED" | "PIERCE" | "SILHOUETTED" | "FIX" => {
            all(&[Point, Line, Circle, Arc, Ellipse, Spline, Conic, Outside])
        }
        "OFFSET" | "CIRCULAR_PATTERN" | "LINEAR_PATTERN" | "MIRROR" => all(&curves),
        "COINCIDENT" => all(&curves) && on != [Spline] && on != [Conic],
        "TANGENT" | "NORMAL" | "EQUAL_CURVATURE" | "CONCENTRIC" => all(&curves),
        "HORIZONTAL" | "VERTICAL" => all(&[Point, Line, Ellipse, Outside]),
        "PARALLEL" | "PERPENDICULAR" => all(&[Line, Outside]),
        "ANGLE" => all(&[Line, Outside]) || on == [Arc],
        "MIDPOINT" => all(&[Point, Line, Arc, Outside]),
        "EQUAL" => all(&[Line, Circle, Arc, Ellipse, Outside]),
        "DISTANCE" if direction == "MINIMUM" => all(&[Point, Line, Circle, Arc, Outside]),
        "DISTANCE" => all(&[Point, Outside]),
        "LENGTH" => all(&[Line, Arc, Ellipse, Spline, Conic]),
        "RHO" => on == [Conic],
        "DIAMETER" | "RADIUS" => all(&[Circle, Arc]),
        "MAJOR_DIAMETER" | "MINOR_DIAMETER" => all(&[Ellipse]),
        "CENTERLINE_DIMENSION" => all(&[Point, Line, Outside]),
        "QUADRANT" => all(&[Point, Circle, Arc, Ellipse, Outside]),
        _ => false,
    };
    if ok {
        Ok(())
    } else {
        Err(format!("on {on:?}"))
    }
}

/// An angle modulo π, in (−π/2, π/2].
fn wrap(a: f64) -> f64 {
    let r = a.rem_euclid(PI);
    if r > PI / 2.0 {
        r - PI
    } else {
        r
    }
}

/// A distance `d` between the points `p` and `q`: a `Coincident` where it is
/// nothing (to 1e-12 m), which is what it says and which gcs solves as two
/// equations, not as the one of a distance, whose gap has no slope where it
/// closes (see `Constraint::PointDistance`).
fn distance_or_coincident(p: PointRef, q: PointRef, d: f64) -> K {
    if d.abs() <= 1e-12 {
        K::Coincident(p, q)
    } else {
        K::PointDistance {
            p1: p,
            p2: q,
            distance: d.abs(),
        }
    }
}

/// The gap `Constraint::CircleCircleDistance` measures to the far side of
/// either circle (`far`) of circles of radii `r1` and `r2` whose centres are
/// `d` apart, outside one another or not (as its documentation has it): of
/// each circle the point on the line of the centres, the near one turned
/// round where it is to the far side.
fn circle_gap(external: bool, far: [bool; 2], d: f64, r1: f64, r2: f64) -> f64 {
    let turn = |a: f64, far: bool| if far { -a } else { a };
    let ([a1, a2], sign) = if external {
        ([turn(1.0, far[0]), turn(-1.0, far[1])], 1.0)
    } else {
        let k = if r1 >= r2 { 1.0 } else { -1.0 };
        let outer_far = if k > 0.0 { far[0] } else { far[1] };
        let sign = if outer_far { 1.0 } else { -1.0 };
        ([turn(k, far[0]), turn(k, far[1])], sign)
    };
    sign * (d + a2 * r2 - a1 * r1)
}

/// How far `p` is on the left of the line from `s` to `e`.
fn left(p: DVec2, s: DVec2, e: DVec2) -> f64 {
    let d = (e - s).normalize_or_zero();
    d.perp_dot(p - s)
}

impl Entity {
    fn point(id: EntityId, p: DVec2) -> Self {
        Self {
            id,
            kind: Kind::Point,
            a: p,
            b: p,
            radius: 0.0,
            swapped: false,
            starts: p,
            ends: p,
        }
    }
}

/// A sketch feature of SketchGraphs as a gcs sketch, or why not.
pub fn convert(feature: &Value) -> Converted {
    let mut b = Builder {
        sketch: Sketch::new(),
        entities: HashMap::new(),
        kinds: HashMap::new(),
        held: Vec::new(),
        counts: BTreeMap::new(),
        constraints: 0,
    };
    let entities = feature["entities"].as_array().cloned().unwrap_or_default();
    let mut dropped = 0;
    for e in &entities {
        if !b.entity(e) {
            dropped += 1;
            let t = e["typeName"].as_str().unwrap_or("?");
            let g = e["message"]["geometry"]["typeName"].as_str().unwrap_or("");
            b.bump(
                format!("entities of no kind converted: {t} {g}")
                    .trim()
                    .to_string(),
            );
        }
    }
    // Every constraint is tried, so that each one not converted is counted.
    let mut left = None;
    for c in feature["constraints"].as_array().into_iter().flatten() {
        b.bump("constraints");
        if let Err(why) = b.constraint(c) {
            b.bump(format!("not converted: {why}"));
            left.get_or_insert(why);
        }
    }
    let _ = dropped;
    // A line of no length or a circle of no radius, as a fillet or a trim
    // leaves one: drawn off, it has a size, and the solve that takes it back
    // to none is refused as a collapse (`Sketch::reject_collapsed`), so that
    // the sketch does not solve again from near where it was.
    let none = (b.entities.values()).any(|e| match e.kind {
        Kind::Line => e.a.distance(e.b) <= 1e-9,
        Kind::Circle | Kind::Arc => e.radius.abs() <= 1e-9,
        Kind::Point => false,
    });
    if none && left.is_none() {
        b.bump("left out: a line of no length or a circle of no radius");
        left = Some("geometry of no size".into());
    }
    let constraints = b.constraints;
    let entities = b.entities.len();
    let points: Vec<DVec2> = (b.entities.values())
        .flat_map(|e| [e.a, e.b, e.starts, e.ends])
        .collect();
    let middle = points.iter().copied().sum::<DVec2>() / points.len().max(1) as f64;
    let size = points
        .iter()
        .map(|p| p.distance(middle))
        .fold(1e-3, f64::max);
    Converted {
        sketch: left.is_none().then_some(b.sketch),
        left,
        counts: b.counts,
        entities,
        constraints,
        size,
    }
}
