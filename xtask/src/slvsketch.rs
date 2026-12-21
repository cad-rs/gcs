//! A group of a SolveSpace model drawn in a workplane, as a gcs sketch in
//! that workplane's coordinates.
//!
//! **Geometry.** The group's lines, circles, arcs (counter-clockwise about
//! the workplane's normal, from their start to their end) and cubics (a
//! Bézier curve: a spline of degree three over its four points), and its
//! datum points, where SolveSpace solved them (`actPoint`, in 3D, taken into
//! the workplane). What a constraint names of earlier groups (the origin, a
//! point or an edge of an extrusion) is held where it is; an axis of the
//! workplane, where a symmetry is about one, is a line held along it.
//!
//! **Constraints.** `POINTS_COINCIDENT`, `PT_PT_DISTANCE` (`Coincident` where
//! it is nothing), `PT_LINE_DISTANCE` (signed in a workplane: its sign as
//! the geometry has it), `PT_ON_LINE`, `PT_ON_CIRCLE`, `EQUAL_LENGTH_LINES`,
//! `LENGTH_RATIO`, `EQUAL_RADIUS`, `DIAMETER`, `HORIZONTAL`, `VERTICAL` (of a
//! line or two points), `PARALLEL`, `PERPENDICULAR`, `ANGLE` (degrees, its
//! supplement where `other`; signed as the geometry is), `EQUAL_ANGLE`,
//! `AT_MIDPOINT`, `SYMMETRIC_LINE`, `SYMMETRIC_HORIZ` and `SYMMETRIC_VERT`
//! (about the workplane's axes), `ARC_LINE_TANGENT`, `CUBIC_LINE_TANGENT` and
//! `CURVE_CURVE_TANGENT` (at the ends `other` and `other2` name),
//! `WHERE_DRAGGED` (`Fixed`). The ones that tie two measures by a value
//! (`LENGTH_DIFFERENCE`, `EQUAL_LINE_ARC_LEN`, `EQ_LEN_PT_LINE_D`,
//! `EQ_PT_LN_DISTANCES`, the ratios and differences of arcs' lengths) go by
//! way of a variable: each measure a dimension whose expression is in it.
//! A constraint for reference, or a comment, is none. What is on a plane or
//! a face (`PT_IN_PLANE`, `PT_ON_FACE`, `PT_FACE_DISTANCE`,
//! `PT_PLANE_DISTANCE`, `SAME_ORIENTATION`, `SYMMETRIC` about a plane) and
//! `PROJ_PT_DISTANCE` leave the group out; so does a group with a
//! constraint free in 3D.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::TAU;

use gcs::constraint::Constraint as K;
use gcs::{EntityId, Expr, PointRef, Sketch};
use glam::{DVec2, DVec3};

use crate::solvespace::{constraint_name, entity_group, Record};

/// An entity of the model, as the file has it.
#[derive(Clone)]
pub struct Ent {
    pub kind: i64,
    pub points: [u32; 4],
    pub normal: u32,
    pub distance: u32,
    pub group: u32,
    pub at: DVec3,
    pub quat: [f64; 4],
    pub length: f64,
}

/// A constraint of the model.
#[derive(Clone)]
pub struct Con {
    pub kind: i64,
    pub group: u32,
    pub workplane: u32,
    pub value: f64,
    pub pt: [u32; 2],
    pub ent: [u32; 4],
    pub other: bool,
    pub other2: bool,
    pub reference: bool,
}

/// A model: its groups (handle, kind), entities and constraints.
pub struct Model {
    pub groups: Vec<(u32, i64)>,
    pub entities: HashMap<u32, Ent>,
    pub constraints: Vec<Con>,
}

pub fn model(records: &[Record]) -> Model {
    let mut request_groups = HashMap::new();
    let mut groups = Vec::new();
    for r in records {
        match r.kind.as_str() {
            "AddGroup" => groups.push((r.handle("Group.h.v"), r.int("Group.type"))),
            "AddRequest" => {
                request_groups.insert(r.handle("Request.h.v"), r.handle("Request.group.v"));
            }
            _ => {}
        }
    }
    let f = |r: &Record, k: &str| {
        (r.fields.get(k))
            .and_then(|v| v.trim().parse::<f64>().ok())
            .unwrap_or(0.0)
    };
    let mut entities = HashMap::new();
    let mut constraints = Vec::new();
    for r in records {
        match r.kind.as_str() {
            "AddEntity" => {
                let h = r.handle("Entity.h.v");
                let mut points = [0; 4];
                for (k, p) in points.iter_mut().enumerate() {
                    *p = r.handle(&format!("Entity.point[{k}].v"));
                }
                entities.insert(
                    h,
                    Ent {
                        kind: r.int("Entity.type"),
                        points,
                        normal: r.handle("Entity.normal.v"),
                        distance: r.handle("Entity.distance.v"),
                        group: entity_group(h, &request_groups),
                        at: DVec3::new(
                            f(r, "Entity.actPoint.x"),
                            f(r, "Entity.actPoint.y"),
                            f(r, "Entity.actPoint.z"),
                        ),
                        // A normal's quaternion: w is one where none is
                        // written.
                        quat: [
                            r.fields
                                .get("Entity.actNormal.w")
                                .and_then(|v| v.trim().parse().ok())
                                .unwrap_or(1.0),
                            f(r, "Entity.actNormal.vx"),
                            f(r, "Entity.actNormal.vy"),
                            f(r, "Entity.actNormal.vz"),
                        ],
                        length: f(r, "Entity.actDistance"),
                    },
                );
            }
            "AddConstraint" => constraints.push(Con {
                kind: r.int("Constraint.type"),
                group: r.handle("Constraint.group.v"),
                workplane: r.handle("Constraint.workplane.v"),
                value: f(r, "Constraint.valA"),
                pt: [r.handle("Constraint.ptA.v"), r.handle("Constraint.ptB.v")],
                ent: [
                    r.handle("Constraint.entityA.v"),
                    r.handle("Constraint.entityB.v"),
                    r.handle("Constraint.entityC.v"),
                    r.handle("Constraint.entityD.v"),
                ],
                other: r.int("Constraint.other") != 0,
                other2: r.int("Constraint.other2") != 0,
                reference: r.int("Constraint.reference") != 0,
            }),
            _ => {}
        }
    }
    Model {
        groups,
        entities,
        constraints,
    }
}

const POINT: [i64; 7] = [2000, 2001, 2010, 2011, 2012, 2013, 2014];

/// A workplane: its origin and the directions of its u and v.
struct Plane {
    origin: DVec3,
    u: DVec3,
    v: DVec3,
}

impl Plane {
    fn of(m: &Model, h: u32) -> Option<Plane> {
        let w = m.entities.get(&h)?;
        let origin = m.entities.get(&w.points[0])?.at;
        let [w0, x, y, z] = m.entities.get(&w.normal)?.quat;
        // SolveSpace's `Quaternion::RotationU` and `RotationV`.
        let u = DVec3::new(
            w0 * w0 + x * x - y * y - z * z,
            2.0 * (w0 * z + x * y),
            2.0 * (x * z - w0 * y),
        );
        let v = DVec3::new(
            2.0 * (x * y - w0 * z),
            w0 * w0 - x * x + y * y - z * z,
            2.0 * (w0 * x + y * z),
        );
        Some(Plane { origin, u, v })
    }
    fn uv(&self, p: DVec3) -> DVec2 {
        DVec2::new((p - self.origin).dot(self.u), (p - self.origin).dot(self.v))
    }
}

/// A curve of the sketch, converted.
#[derive(Clone, Copy, PartialEq)]
enum Ck {
    Line,
    Circle,
    Arc,
    Cubic,
}

#[derive(Clone, Copy)]
struct Curve {
    id: EntityId,
    kind: Ck,
    a: DVec2,
    b: DVec2,
    r: f64,
}

/// What became of a group.
#[derive(Default)]
pub struct Converted {
    pub sketch: Option<Sketch>,
    pub left: Option<String>,
    pub counts: BTreeMap<String, usize>,
    pub entities: usize,
    pub constraints: usize,
    pub size: f64,
}

type Why = &'static str;

struct Builder<'m> {
    m: &'m Model,
    plane: Plane,
    group: u32,
    sketch: Sketch,
    points: HashMap<u32, (PointRef, DVec2)>,
    curves: HashMap<u32, Curve>,
    axes: Option<(EntityId, EntityId)>,
    size: f64,
    constraints: usize,
    counts: BTreeMap<String, usize>,
}

impl Builder<'_> {
    fn bump(&mut self, what: impl Into<String>) {
        *self.counts.entry(what.into()).or_default() += 1;
    }

    fn add(&mut self, c: K) -> usize {
        self.constraints += 1;
        self.sketch.add_constraint(c)
    }

    fn uv(&self, h: u32) -> Option<DVec2> {
        Some(self.plane.uv(self.m.entities.get(&h)?.at))
    }

    /// The geometry of the group.
    fn geometry(&mut self) -> Result<(), String> {
        let mut hs: Vec<u32> = (self.m.entities.iter())
            .filter(|(_, e)| e.group == self.group)
            .map(|(h, _)| *h)
            .collect();
        hs.sort_unstable();
        for h in hs {
            let e = self.m.entities[&h].clone();
            let p = |k: usize| self.uv(e.points[k]).ok_or("a point missing");
            match e.kind {
                11000 => {
                    let (a, b) = (p(0)?, p(1)?);
                    let id = self.sketch.add_line(a.x, a.y, b.x, b.y);
                    self.points
                        .insert(e.points[0], (PointRef::LineStart(id), a));
                    self.points.insert(e.points[1], (PointRef::LineEnd(id), b));
                    self.curves.insert(
                        h,
                        Curve {
                            id,
                            kind: Ck::Line,
                            a,
                            b,
                            r: 0.0,
                        },
                    );
                }
                13000 => {
                    let c = p(0)?;
                    let r = self.m.entities.get(&e.distance).map_or(0.0, |d| d.length);
                    if r <= 0.0 {
                        return Err("a circle of no radius".into());
                    }
                    let id = self.sketch.add_circle(c.x, c.y, r);
                    self.points.insert(e.points[0], (PointRef::Center(id), c));
                    self.curves.insert(
                        h,
                        Curve {
                            id,
                            kind: Ck::Circle,
                            a: c,
                            b: c,
                            r,
                        },
                    );
                }
                14000 => {
                    let (c, s, t) = (p(0)?, p(1)?, p(2)?);
                    let r = (s - c).length();
                    if r <= 0.0 {
                        return Err("an arc of no radius".into());
                    }
                    let a0 = (s - c).y.atan2((s - c).x);
                    let mut a1 = (t - c).y.atan2((t - c).x);
                    while a1 <= a0 {
                        a1 += TAU;
                    }
                    let id = self.sketch.add_arc(c.x, c.y, r, a0, a1);
                    self.points.insert(e.points[0], (PointRef::Center(id), c));
                    self.points.insert(e.points[1], (PointRef::ArcStart(id), s));
                    self.points.insert(e.points[2], (PointRef::ArcEnd(id), t));
                    self.curves.insert(
                        h,
                        Curve {
                            id,
                            kind: Ck::Arc,
                            a: c,
                            b: c,
                            r,
                        },
                    );
                }
                12000 => {
                    let ps = [p(0)?, p(1)?, p(2)?, p(3)?];
                    let id = self.sketch.add_spline(3, &ps);
                    for (k, q) in ps.iter().enumerate() {
                        self.points.insert(
                            e.points[k],
                            (
                                PointRef::Control {
                                    spline: id,
                                    index: k,
                                },
                                *q,
                            ),
                        );
                    }
                    self.curves.insert(
                        h,
                        Curve {
                            id,
                            kind: Ck::Cubic,
                            a: ps[0],
                            b: ps[3],
                            r: 0.0,
                        },
                    );
                }
                k if POINT.contains(&k) && h & 0xffff == 0 => {
                    // A datum point: its request's own entity.
                    let q = self.plane.uv(e.at);
                    let id = self.sketch.add_point(q.x, q.y);
                    self.points.insert(h, (PointRef::Point(id), q));
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// A point a constraint names: of the group, or of an earlier one,
    /// held where it is.
    fn point(&mut self, h: u32) -> Result<(PointRef, DVec2), Why> {
        if let Some(p) = self.points.get(&h) {
            return Ok(*p);
        }
        let e = self.m.entities.get(&h).ok_or("a point that is not there")?;
        if !POINT.contains(&e.kind) {
            return Err("a point that is not one");
        }
        let q = self.plane.uv(e.at);
        let id = self.sketch.add_point(q.x, q.y);
        self.sketch.fix_entity(id);
        self.bump("held: a point of an earlier group");
        let p = (PointRef::Point(id), q);
        self.points.insert(h, p);
        Ok(p)
    }

    /// A curve a constraint names: of the group, or a line of an earlier
    /// one, held where it is.
    fn curve(&mut self, h: u32) -> Result<Curve, Why> {
        if let Some(c) = self.curves.get(&h) {
            return Ok(*c);
        }
        let e = self
            .m
            .entities
            .get(&h)
            .ok_or("a curve that is not there")?
            .clone();
        match e.kind {
            11000 => {
                let (a, b) = (
                    self.uv(e.points[0]).ok_or("a point missing")?,
                    self.uv(e.points[1]).ok_or("a point missing")?,
                );
                let id = self.sketch.add_line(a.x, a.y, b.x, b.y);
                self.sketch.fix_entity(id);
                self.bump("held: a line of an earlier group");
                let c = Curve {
                    id,
                    kind: Ck::Line,
                    a,
                    b,
                    r: 0.0,
                };
                self.curves.insert(h, c);
                Ok(c)
            }
            13000 | 14000 => {
                let center = self.uv(e.points[0]).ok_or("a point missing")?;
                let (r, id) = if e.kind == 13000 {
                    let r = self.m.entities.get(&e.distance).map_or(0.0, |d| d.length);
                    (r, self.sketch.add_circle(center.x, center.y, r))
                } else {
                    let s = self.uv(e.points[1]).ok_or("a point missing")?;
                    let t = self.uv(e.points[2]).ok_or("a point missing")?;
                    let (a0, mut a1) = (
                        (s - center).y.atan2((s - center).x),
                        (t - center).y.atan2((t - center).x),
                    );
                    while a1 <= a0 {
                        a1 += TAU;
                    }
                    let r = (s - center).length();
                    (r, self.sketch.add_arc(center.x, center.y, r, a0, a1))
                };
                self.sketch.fix_entity(id);
                self.bump("held: a circle of an earlier group");
                let kind = if e.kind == 13000 { Ck::Circle } else { Ck::Arc };
                let c = Curve {
                    id,
                    kind,
                    a: center,
                    b: center,
                    r,
                };
                self.curves.insert(h, c);
                Ok(c)
            }
            10000 | 3000..=3012 | 5000..=5006 => Err("on a plane or a face"),
            _ => Err("on a curve of an earlier group"),
        }
    }

    fn line(&mut self, h: u32) -> Result<Curve, Why> {
        let c = self.curve(h)?;
        if c.kind != Ck::Line {
            return Err("not a line");
        }
        Ok(c)
    }

    /// The workplane's u axis and v axis, held.
    fn axes(&mut self) -> (EntityId, EntityId) {
        if let Some(a) = self.axes {
            return a;
        }
        let l = self.size;
        let u = self.sketch.add_line(0.0, 0.0, l, 0.0);
        let v = self.sketch.add_line(0.0, 0.0, 0.0, l);
        self.sketch.fix_entity(u);
        self.sketch.fix_entity(v);
        self.axes = Some((u, v));
        (u, v)
    }

    /// A curve's end: `end` false its start, true its end.
    fn end(&self, c: Curve, end: bool) -> Result<PointRef, Why> {
        match c.kind {
            Ck::Arc => Ok(if end {
                PointRef::ArcEnd(c.id)
            } else {
                PointRef::ArcStart(c.id)
            }),
            Ck::Cubic => Ok(if end {
                PointRef::SplineEnd(c.id)
            } else {
                PointRef::SplineStart(c.id)
            }),
            Ck::Line => Ok(if end {
                PointRef::LineEnd(c.id)
            } else {
                PointRef::LineStart(c.id)
            }),
            Ck::Circle => Err("an end of a circle"),
        }
    }

    /// The end of line `l` nearer `p`.
    fn nearer(&self, l: Curve, p: DVec2) -> PointRef {
        if (l.a - p).length() <= (l.b - p).length() {
            PointRef::LineStart(l.id)
        } else {
            PointRef::LineEnd(l.id)
        }
    }

    /// Where a point of the sketch is now.
    fn at(&self, p: PointRef) -> DVec2 {
        self.sketch.point_coords(p)
    }

    /// The signed distance of `p` from line `l`, left of it positive.
    fn side(l: Curve, p: DVec2) -> f64 {
        let d = l.b - l.a;
        d.perp_dot(p - l.a) / d.length().max(1e-300)
    }

    /// Two measures tied through a variable `x` (starting at `start`): the
    /// first is `x`, the second `x · ratio + offset`, each a dimension whose
    /// expression it is.
    fn tie(&mut self, first: K, second: K, ratio: f64, offset: f64, start: f64) {
        let x = self.sketch.add_variable(start);
        let a = self.add(first);
        let b = self.add(second);
        self.sketch.set_constraint_expression(a, Some(Expr::var(x)));
        let e = Expr::var(x) * Expr::from(ratio) + Expr::from(offset);
        self.sketch.set_constraint_expression(b, Some(e));
    }

    fn constraint(&mut self, c: &Con) -> Result<(), Why> {
        let v = c.value;
        match c.kind {
            20 => {
                let (a, b) = (self.point(c.pt[0])?, self.point(c.pt[1])?);
                self.add(K::Coincident(a.0, b.0));
            }
            30 => {
                let (a, b) = (self.point(c.pt[0])?, self.point(c.pt[1])?);
                if v.abs() <= 1e-12 {
                    self.add(K::Coincident(a.0, b.0));
                } else {
                    self.add(K::PointDistance {
                        p1: a.0,
                        p2: b.0,
                        distance: v.abs(),
                    });
                }
            }
            32 => {
                let p = self.point(c.pt[0])?;
                let l = self.line(c.ent[0])?;
                let d = Self::side(l, p.1);
                let distance = v.abs().copysign(if d == 0.0 { v } else { d });
                self.add(K::PointLineDistance {
                    point: p.0,
                    line: l.id,
                    distance,
                });
            }
            42 => {
                let p = self.point(c.pt[0])?;
                let l = self.line(c.ent[0])?;
                self.add(K::PointOnLine {
                    point: p.0,
                    line: l.id,
                });
            }
            100 => {
                let p = self.point(c.pt[0])?;
                let k = self.curve(c.ent[0])?;
                if !matches!(k.kind, Ck::Circle | Ck::Arc) {
                    return Err("not a circle");
                }
                self.add(K::PointOnCircle {
                    point: p.0,
                    circle: k.id,
                });
            }
            50 => {
                let (a, b) = (self.line(c.ent[0])?, self.line(c.ent[1])?);
                self.add(K::EqualLength(a.id, b.id));
            }
            51 => {
                let (a, b) = (self.line(c.ent[0])?, self.line(c.ent[1])?);
                self.add(K::LengthRatio {
                    l1: a.id,
                    l2: b.id,
                    ratio: v,
                });
            }
            130 => {
                let (a, b) = (self.curve(c.ent[0])?, self.curve(c.ent[1])?);
                self.add(K::EqualRadius(a.id, b.id));
            }
            90 => {
                let k = self.curve(c.ent[0])?;
                if !matches!(k.kind, Ck::Circle | Ck::Arc) {
                    return Err("not a circle");
                }
                self.add(K::Diameter {
                    circle: k.id,
                    diameter: v,
                });
            }
            80 | 81 => {
                let horizontal = c.kind == 80;
                if c.ent[0] != 0 {
                    let l = self.line(c.ent[0])?;
                    self.add(if horizontal {
                        K::Horizontal(l.id)
                    } else {
                        K::Vertical(l.id)
                    });
                } else {
                    let (a, b) = (self.point(c.pt[0])?, self.point(c.pt[1])?);
                    self.add(if horizontal {
                        K::HorizontalPoints(a.0, b.0)
                    } else {
                        K::VerticalPoints(a.0, b.0)
                    });
                }
            }
            121 => {
                let (a, b) = (self.line(c.ent[0])?, self.line(c.ent[1])?);
                self.add(K::Parallel(a.id, b.id));
            }
            122 => {
                let (a, b) = (self.line(c.ent[0])?, self.line(c.ent[1])?);
                self.add(K::Perpendicular(a.id, b.id));
            }
            120 => {
                let (a, b) = (self.line(c.ent[0])?, self.line(c.ent[1])?);
                let (da, db) = (a.b - a.a, b.b - b.a);
                let theta = da.perp_dot(db).atan2(da.dot(db));
                let mut angle = v.to_radians();
                if c.other {
                    angle = std::f64::consts::PI - angle;
                }
                // The angle the lines make, of the size asked, its sign as
                // they are drawn.
                let angle = if (angle - theta).sin().abs() <= (angle + theta).sin().abs() {
                    angle
                } else {
                    -angle
                };
                self.add(K::Angle {
                    l1: a.id,
                    l2: b.id,
                    angle_rad: angle,
                });
            }
            54 => {
                let ls = [
                    self.line(c.ent[0])?,
                    self.line(c.ent[1])?,
                    self.line(c.ent[2])?,
                    self.line(c.ent[3])?,
                ];
                let ang = |x: Curve, y: Curve| {
                    let (dx, dy) = (x.b - x.a, y.b - y.a);
                    dx.perp_dot(dy).atan2(dx.dot(dy))
                };
                let (t1, t2) = (ang(ls[0], ls[1]), ang(ls[2], ls[3]));
                let (l3, l4) = if (t1 - t2).sin().abs() <= (t1 + t2).sin().abs() {
                    (ls[2].id, ls[3].id)
                } else {
                    (ls[3].id, ls[2].id)
                };
                self.add(K::EqualAngle {
                    l1: ls[0].id,
                    l2: ls[1].id,
                    l3,
                    l4,
                });
            }
            70 if c.pt[0] == 0 => return Err("on a plane or a face"),
            70 => {
                let p = self.point(c.pt[0])?;
                let l = self.line(c.ent[0])?;
                self.add(K::Midpoint {
                    point: p.0,
                    line: l.id,
                });
            }
            63 => {
                let (a, b) = (self.point(c.pt[0])?, self.point(c.pt[1])?);
                let l = self.line(c.ent[0])?;
                self.add(K::Symmetric {
                    p1: a.0,
                    p2: b.0,
                    line: l.id,
                });
            }
            61 | 62 => {
                let (a, b) = (self.point(c.pt[0])?, self.point(c.pt[1])?);
                let (u, w) = self.axes();
                // Horizontally: about the v axis; vertically: about the u.
                let line = if c.kind == 61 { w } else { u };
                self.add(K::Symmetric {
                    p1: a.0,
                    p2: b.0,
                    line,
                });
            }
            123 => {
                let arc = self.curve(c.ent[0])?;
                let l = self.line(c.ent[1])?;
                if arc.kind != Ck::Arc {
                    return Err("not an arc");
                }
                self.add(K::Tangent {
                    circle: arc.id,
                    line: l.id,
                });
            }
            124 => {
                let cubic = self.curve(c.ent[0])?;
                let l = self.line(c.ent[1])?;
                if cubic.kind != Ck::Cubic {
                    return Err("not a cubic");
                }
                let e = self.end(cubic, c.other)?;
                let b = self.nearer(l, self.at(e));
                self.add(K::TangentAt { a: e, b });
            }
            125 => {
                let (x, y) = (self.curve(c.ent[0])?, self.curve(c.ent[1])?);
                let (a, b) = (self.end(x, c.other)?, self.end(y, c.other2)?);
                self.add(K::TangentAt { a, b });
            }
            200 => {
                let p = self.point(c.pt[0])?;
                self.add(K::fix_point(p.0, p.1.x, p.1.y));
            }
            56 => {
                let (a, b) = (self.line(c.ent[0])?, self.line(c.ent[1])?);
                let lb = (b.b - b.a).length();
                self.tie(
                    K::LineLength {
                        line: b.id,
                        length: lb,
                    },
                    K::LineLength {
                        line: a.id,
                        length: lb + v,
                    },
                    1.0,
                    v,
                    lb,
                );
            }
            55 => {
                let l = self.line(c.ent[0])?;
                let arc = self.curve(c.ent[1])?;
                if arc.kind != Ck::Arc {
                    return Err("not an arc");
                }
                let len = (l.b - l.a).length();
                self.tie(
                    K::LineLength {
                        line: l.id,
                        length: len,
                    },
                    K::CurveLength {
                        from: PointRef::ArcStart(arc.id),
                        to: PointRef::ArcEnd(arc.id),
                        length: len,
                    },
                    1.0,
                    0.0,
                    len,
                );
            }
            52 => {
                let a = self.line(c.ent[0])?;
                let p = self.point(c.pt[0])?;
                let b = self.line(c.ent[1])?;
                let len = (a.b - a.a).length();
                let s = Self::side(b, p.1).signum();
                self.tie(
                    K::LineLength {
                        line: a.id,
                        length: len,
                    },
                    K::PointLineDistance {
                        point: p.0,
                        line: b.id,
                        distance: s * len,
                    },
                    s,
                    0.0,
                    len,
                );
            }
            53 => {
                let (pa, la) = (self.point(c.pt[0])?, self.line(c.ent[0])?);
                let (pb, lb) = (self.point(c.pt[1])?, self.line(c.ent[1])?);
                let (da, db) = (Self::side(la, pa.1), Self::side(lb, pb.1));
                self.tie(
                    K::PointLineDistance {
                        point: pa.0,
                        line: la.id,
                        distance: da,
                    },
                    K::PointLineDistance {
                        point: pb.0,
                        line: lb.id,
                        distance: db,
                    },
                    da.signum() * db.signum(),
                    0.0,
                    da,
                );
            }
            31 | 33 | 41 | 43 | 110 | 60 => return Err("on a plane or a face"),
            34 => return Err("a distance along a line's direction, which gcs has not"),
            210..=213 => return Err("of arcs' lengths, not converted"),
            _ => return Err("of a kind not converted"),
        }
        Ok(())
    }
}

/// Converts group `group` (drawn in workplane `workplane`) of a model.
pub fn convert(m: &Model, group: u32) -> Converted {
    let mut out = Converted::default();
    let cons: Vec<&Con> = m.constraints.iter().filter(|c| c.group == group).collect();
    let workplanes: Vec<u32> = cons.iter().map(|c| c.workplane).collect();
    // Free in 3D: what it asks for, counted, not converted (gcs's 3D
    // sketch has most of it).
    let free = |out: &mut Converted, why: &str| {
        for c in &cons {
            if c.kind != 1000 && !c.reference {
                let what = format!("free in 3D: {}", constraint_name(c.kind));
                *out.counts.entry(what).or_default() += 1;
            }
        }
        out.left = Some(why.into());
    };
    let Some(&workplane) = workplanes.iter().find(|&&w| w != 0) else {
        free(&mut out, "free in 3D");
        return out;
    };
    if workplanes.iter().any(|&w| w != workplane) {
        free(&mut out, "free in 3D, or in more than one workplane");
        return out;
    }
    let Some(plane) = Plane::of(m, workplane) else {
        out.left = Some("no workplane".into());
        return out;
    };
    let mut b = Builder {
        m,
        plane,
        group,
        sketch: Sketch::new(),
        points: HashMap::new(),
        curves: HashMap::new(),
        axes: None,
        size: 1.0,
        constraints: 0,
        counts: BTreeMap::new(),
    };
    if let Err(why) = b.geometry() {
        out.left = Some(format!("geometry: {why}"));
        return out;
    }
    let pts: Vec<DVec2> = b.points.values().map(|p| p.1).collect();
    let middle = pts.iter().copied().sum::<DVec2>() / pts.len().max(1) as f64;
    let reach = b
        .curves
        .values()
        .filter(|c| c.r > 0.0)
        .map(|c| (c.a - middle).length() + c.r);
    b.size = (pts.iter())
        .map(|p| (*p - middle).length())
        .chain(reach)
        .fold(1e-3, f64::max);
    for c in cons {
        let name = constraint_name(c.kind);
        if c.kind == 1000 {
            b.bump("a comment");
            continue;
        }
        if c.reference {
            b.bump("for reference");
            continue;
        }
        b.bump("constraints");
        match b.constraint(c) {
            Ok(()) => b.bump(format!("converted {name}")),
            Err(why) => {
                b.bump(format!("not converted {name}: {why}"));
                out.left
                    .get_or_insert(format!("not converted: {name} {why}"));
            }
        }
    }
    out.entities = b.curves.len() + b.points.len();
    out.constraints = b.constraints;
    out.size = b.size;
    out.counts = std::mem::take(&mut b.counts);
    if out.left.is_none() {
        out.sketch = Some(b.sketch);
    }
    out
}
