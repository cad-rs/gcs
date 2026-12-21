//! A FreeCAD sketch (`Sketcher::SketchObject`, as `Document.xml` keeps it)
//! as a gcs sketch.
//!
//! **Geometry.** Points, lines, circles, arcs of circles, ellipses and arcs
//! of them, arcs of hyperbolas and of parabolas, and B-splines (not a
//! periodic one), where FreeCAD solved them to (millimetres, in the sketch's
//! plane). An arc turned over (its normal down) runs clockwise: its start is
//! gcs's end. Geometry of another kind, or not drawn (a line of no length, a
//! circle of no radius), leaves the sketch out where a constraint is on it,
//! and is dropped where none is.
//!
//! **The axes and the origin** (geometry -1 and -2, and the start of -1)
//! are two lines of the sketch's size, held, made where something is on one.
//! **External geometry** (-3 down) is model geometry brought into the
//! sketch: where the document keeps it (`ExternalGeo`, from FreeCAD 1.0) it
//! is converted and held; where not, what of the sketch a constraint ties to
//! it is held where it is (a point by `Fixed`, a curve whole), which is more
//! than the constraint does.
//!
//! **Constraints** (FreeCAD's number, then what it becomes):
//!
//! - 1 `Coincident`: `Coincident`;
//! - 2, 3 `Horizontal`, `Vertical`: of a line, of two points;
//! - 4 `Parallel`; 10 `Perpendicular` and 5 `Tangent` of two lines,
//!   `Perpendicular` and `Collinear`; of a line and a circle,
//!   the line through the centre and `Tangent`; of two circles,
//!   `CircleCircleTangent` (`ArcArcTangent`), outside or inside as they are
//!   drawn; at an end on the other curve, that point on it as well; end to
//!   end, the ends `Coincident` as well; of other curves, `TangentAt`
//!   (`NormalAt`) at the point given, the end or a contact held to it;
//! - 6 `Distance`: of a line, `LineLength`; of an arc, `CurveLength`; of two
//!   points, `PointDistance` (`Coincident` where it is nothing); of a point
//!   and a line, `PointLineDistance` on the side the point is; of a point and
//!   a circle, `PointCircleDistance`; of two circles, `CircleCircleDistance`;
//!   of a circle and a line, `CircleLineDistance`; of two lines, `Parallel`
//!   and the distance of the first's start;
//! - 7, 8 `DistanceX`, `DistanceY`: of a line, of two points, of a point from
//!   the origin (FreeCAD's is the second less the first);
//! - 9 `Angle`: of a line, `LineAngle`; of an arc, `ArcAngle`; of two lines,
//!   `Angle`; of two curves at a point, `AngleAt` (of curves at their ends, which FreeCAD
//!   measures otherwise, not);
//! - 11 `Radius`, 18 `Diameter`; 12 `Equal`: `EqualLength`, `EqualRadius`,
//!   or both radii of ellipses;
//! - 13 `PointOnObject`: `PointOnLine`, `PointOnCircle`, a contact on any
//!   other curve;
//! - 14 `Symmetric`: about a line, `Symmetric`; about a point,
//!   `SymmetricPoint`;
//! - 15 `InternalAlignment`: an ellipse's diameters (the line's ends on the
//!   major or minor end and opposite it) and foci, a hyperbola's axes and
//!   focus, a parabola's focus and axis, a B-spline's pole (the point or the
//!   circle's centre on the control point, and a circle's radius the
//!   weight: gcs holds weights as data, so it is held) and knot (a point on
//!   the curve, its place along it held);
//! - 17 `Block`: the geometry held;
//! - 19 `Weight`: none (gcs holds weights as data).
//!
//! 16 `SnellsLaw` leaves the sketch out. A constraint not driving (for
//! reference) or switched off is no constraint. A value is FreeCAD's, as
//! the document keeps it (an expression's, where one sets it).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::TAU;

use gcs::constraint::Constraint as K;
use gcs::{EntityId, PointRef, Sketch, Spline};
use glam::DVec2;
use roxmltree::Node;

use crate::freecad::{child, properties};

/// FreeCAD's kinds of constraint, by number (`Sketcher::ConstraintType`).
pub const TYPES: [&str; 20] = [
    "None",
    "Coincident",
    "Horizontal",
    "Vertical",
    "Parallel",
    "Tangent",
    "Distance",
    "DistanceX",
    "DistanceY",
    "Angle",
    "Perpendicular",
    "Radius",
    "Equal",
    "PointOnObject",
    "Symmetric",
    "InternalAlignment",
    "SnellsLaw",
    "Block",
    "Diameter",
    "Weight",
];

/// No geometry (`GeoEnum::GeoUndef`).
pub const UNDEF: i64 = -2000;

/// A constraint's attributes, read.
pub struct Raw {
    pub kind: i64,
    pub value: f64,
    /// Up to three references: a geometry's index (the axes -1 and -2,
    /// external geometry from -3 down) and which point of it (0 the curve,
    /// 1 its start, 2 its end, 3 its centre).
    pub refs: Vec<(i64, i64)>,
    pub driving: bool,
    pub active: bool,
    pub alignment: i64,
    /// Which pole or knot of a B-spline (`InternalAlignment`).
    pub index: i64,
}

fn number<T: std::str::FromStr>(n: Node, name: &str) -> Option<T> {
    n.attribute(name)?.trim().parse().ok()
}

pub fn raw(c: Node) -> Raw {
    let mut refs = Vec::new();
    for (g, p) in [
        ("First", "FirstPos"),
        ("Second", "SecondPos"),
        ("Third", "ThirdPos"),
    ] {
        let geo = number(c, g).unwrap_or(UNDEF);
        if geo != UNDEF {
            refs.push((geo, number(c, p).unwrap_or(0)));
        }
    }
    Raw {
        kind: number(c, "Type").unwrap_or(-1),
        value: number(c, "Value").unwrap_or(f64::NAN),
        refs,
        driving: number::<i64>(c, "IsDriving").unwrap_or(1) != 0,
        active: number::<i64>(c, "IsActive").unwrap_or(1) != 0,
        alignment: number(c, "InternalAlignmentType").unwrap_or(0),
        index: number(c, "InternalAlignmentIndex").unwrap_or(-1),
    }
}

/// The geometry of a sketch: each one's kind (`LineSegment`, `Circle`, …)
/// and its element.
pub fn geometry<'a, 'i>(sketch: Node<'a, 'i>) -> Vec<(String, Option<Node<'a, 'i>>)> {
    list(sketch, "Geometry")
}

/// External geometry, where the document keeps it (`ExternalGeo`, from
/// FreeCAD 1.0: the two axes first, then what is linked, -3 down).
pub fn external<'a, 'i>(sketch: Node<'a, 'i>) -> Vec<(String, Option<Node<'a, 'i>>)> {
    list(sketch, "ExternalGeo")
}

fn list<'a, 'i>(sketch: Node<'a, 'i>, property: &str) -> Vec<(String, Option<Node<'a, 'i>>)> {
    let props = properties(sketch);
    let Some(p) = props.get(property) else {
        return Vec::new();
    };
    (child(*p, "GeometryList").into_iter())
        .flat_map(|l| l.children())
        .filter(|n| n.has_tag_name("Geometry"))
        .map(|g| {
            let kind = (g.attribute("type").unwrap_or("?"))
                .trim_start_matches("Part::Geom")
                .to_string();
            // The element named for the kind (`LineSegment`, `Circle`, …).
            let element = g
                .children()
                .find(|n| n.is_element() && n.has_tag_name(kind.as_str()))
                .or_else(|| {
                    g.children().find(|n| {
                        n.is_element()
                            && !matches!(n.tag_name().name(), "Construction" | "GeoExtensions")
                    })
                });
            (kind, element)
        })
        .collect()
}

pub fn constraints<'a, 'i>(sketch: Node<'a, 'i>) -> Vec<Node<'a, 'i>> {
    let props = properties(sketch);
    (props
        .get("Constraints")
        .and_then(|p| child(*p, "ConstraintList"))
        .into_iter())
    .flat_map(|l| l.children())
    .filter(|n| n.has_tag_name("Constrain"))
    .collect()
}

/// What a converted geometry is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Gk {
    Point,
    Line,
    Circle,
    Arc,
    Ellipse,
    EllipseArc,
    Hyperbola,
    Parabola,
    Spline,
}

impl Gk {
    /// A line, a circle or an arc of one: what the plain constraints of
    /// tangency and the like are of.
    fn plain(self) -> bool {
        matches!(self, Gk::Line | Gk::Circle | Gk::Arc)
    }
    fn round(self) -> bool {
        matches!(self, Gk::Circle | Gk::Arc)
    }
    fn curve(self) -> bool {
        self != Gk::Point
    }
}

/// A geometry of the sketch (or an axis, or external geometry kept), as
/// converted.
#[derive(Clone, Copy)]
struct G {
    id: EntityId,
    kind: Gk,
    /// A point's place; a line's start; a centre (a parabola's vertex).
    a: DVec2,
    /// A line's end; an ellipse's or a hyperbola's major end; a parabola's
    /// focus.
    b: DVec2,
    /// A radius; an ellipse's major radius.
    r: f64,
    /// FreeCAD's start and end of it, and which points of gcs they are.
    starts: DVec2,
    ends: DVec2,
    start: Option<PointRef>,
    end: Option<PointRef>,
}

fn at(n: Node, name: &str) -> f64 {
    n.attribute(name)
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(f64::NAN)
}

fn or(n: Node, name: &str, default: f64) -> f64 {
    n.attribute(name)
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(default)
}

struct Builder {
    sketch: Sketch,
    geometry: Vec<Option<G>>,
    /// What each geometry of the sketch is, as FreeCAD names it.
    kinds: Vec<String>,
    /// External geometry the document keeps, from -3 down.
    external: Vec<Option<G>>,
    /// Whether the document keeps its external geometry.
    keeps_external: bool,
    /// The axes, held: made where something is on one.
    axes: Option<(G, G)>,
    size: f64,
    /// Points held already.
    held: Vec<PointRef>,
    /// The weights of each B-spline's poles.
    weights: HashMap<EntityId, Vec<f64>>,
    counts: BTreeMap<String, usize>,
    constraints: usize,
}

/// Why a constraint is not converted.
type Why = &'static str;

impl Builder {
    fn bump(&mut self, what: impl Into<String>) {
        *self.counts.entry(what.into()).or_default() += 1;
    }

    fn add(&mut self, c: K) {
        self.sketch.add_constraint(c);
        self.constraints += 1;
    }

    /// A geometry, from its element; none for one of no kind converted, or
    /// not drawn as FreeCAD's sketcher draws it (in the plane, turning
    /// counter-clockwise).
    fn entity(&mut self, kind: &str, e: Node) -> Result<G, String> {
        let c = DVec2::new(at(e, "CenterX"), at(e, "CenterY"));
        let turned = or(e, "NormalZ", 1.0) < 0.0;
        let axis = or(e, "AngleXU", 0.0);
        let u = DVec2::new(axis.cos(), axis.sin());
        let s = &mut self.sketch;
        let g = match kind {
            "Point" => {
                let p = DVec2::new(at(e, "X"), at(e, "Y"));
                let id = s.add_point(p.x, p.y);
                let me = Some(PointRef::Point(id));
                G {
                    id,
                    kind: Gk::Point,
                    a: p,
                    b: p,
                    r: 0.0,
                    starts: p,
                    ends: p,
                    start: me,
                    end: me,
                }
            }
            "LineSegment" => {
                let a = DVec2::new(at(e, "StartX"), at(e, "StartY"));
                let b = DVec2::new(at(e, "EndX"), at(e, "EndY"));
                if (a - b).length() == 0.0 {
                    return Err("a line of no length".into());
                }
                let id = s.add_line(a.x, a.y, b.x, b.y);
                G {
                    id,
                    kind: Gk::Line,
                    a,
                    b,
                    r: 0.0,
                    starts: a,
                    ends: b,
                    start: Some(PointRef::LineStart(id)),
                    end: Some(PointRef::LineEnd(id)),
                }
            }
            "Circle" => {
                let r = at(e, "Radius");
                if r.is_nan() || r <= 0.0 {
                    return Err("a circle of no radius".into());
                }
                let id = s.add_circle(c.x, c.y, r);
                G {
                    id,
                    kind: Gk::Circle,
                    a: c,
                    b: c,
                    r,
                    starts: c,
                    ends: c,
                    start: None,
                    end: None,
                }
            }
            "ArcOfCircle" => {
                let r = at(e, "Radius");
                if r.is_nan() || r <= 0.0 {
                    return Err("an arc of no radius".into());
                }
                let (t0, t1) = (at(e, "StartAngle"), at(e, "EndAngle"));
                // Turned over, it runs clockwise: its start is gcs's end.
                let (mut a0, mut a1) = if turned {
                    (axis - t1, axis - t0)
                } else {
                    (axis + t0, axis + t1)
                };
                while a1 <= a0 {
                    a1 += TAU;
                }
                while a1 - a0 > TAU {
                    a0 += TAU;
                }
                let id = s.add_arc(c.x, c.y, r, a0, a1);
                let p = |t: f64| c + r * DVec2::new(t.cos(), t.sin());
                let (first, last) = (PointRef::ArcStart(id), PointRef::ArcEnd(id));
                let (start, end, starts, ends) = if turned {
                    (last, first, p(a1), p(a0))
                } else {
                    (first, last, p(a0), p(a1))
                };
                G {
                    id,
                    kind: Gk::Arc,
                    a: c,
                    b: c,
                    r,
                    starts,
                    ends,
                    start: Some(start),
                    end: Some(end),
                }
            }
            "Ellipse" | "ArcOfEllipse" | "ArcOfHyperbola" => {
                if turned {
                    return Err(format!("{kind} turned over"));
                }
                let (major, minor) = (at(e, "MajorRadius"), at(e, "MinorRadius"));
                if !(major > 0.0 && minor > 0.0) {
                    return Err(format!("{kind} of no radius"));
                }
                let m = c + major * u;
                let v = u.perp();
                let (id, gk, starts, ends) = match kind {
                    "Ellipse" => (s.add_ellipse(c, m, minor), Gk::Ellipse, c, c),
                    "ArcOfEllipse" => {
                        let (t0, mut t1) = (at(e, "StartAngle"), at(e, "EndAngle"));
                        while t1 <= t0 {
                            t1 += TAU;
                        }
                        let p = |t: f64| c + major * t.cos() * u + minor * t.sin() * v;
                        (
                            s.add_ellipse_arc(c, m, minor, t0, t1),
                            Gk::EllipseArc,
                            p(t0),
                            p(t1),
                        )
                    }
                    _ => {
                        let (t0, t1) = (at(e, "StartAngle"), at(e, "EndAngle"));
                        if t1.partial_cmp(&t0) != Some(std::cmp::Ordering::Greater) {
                            return Err("a hyperbola's arc the wrong way round".into());
                        }
                        let p = |t: f64| c + major * t.cosh() * u + minor * t.sinh() * v;
                        (
                            s.add_hyperbola_arc(c, m, minor, t0, t1),
                            Gk::Hyperbola,
                            p(t0),
                            p(t1),
                        )
                    }
                };
                let arc = gk != Gk::Ellipse;
                G {
                    id,
                    kind: gk,
                    a: c,
                    b: m,
                    r: major,
                    starts,
                    ends,
                    start: arc.then_some(PointRef::ArcStart(id)),
                    end: arc.then_some(PointRef::ArcEnd(id)),
                }
            }
            "ArcOfParabola" => {
                if turned {
                    return Err(format!("{kind} turned over"));
                }
                let f = at(e, "Focal");
                if f.is_nan() || f <= 0.0 {
                    return Err("a parabola of no focal length".into());
                }
                // FreeCAD's point at t is the vertex and t² / 4f along the
                // axis, t across it; gcs's at s, s² f and 2 s f: s = t / 2f.
                let (t0, t1) = (at(e, "StartAngle"), at(e, "EndAngle"));
                if t1.partial_cmp(&t0) != Some(std::cmp::Ordering::Greater) {
                    return Err("a parabola's arc the wrong way round".into());
                }
                let focus = c + f * u;
                let id = s.add_parabola_arc(c, focus, t0 / (2.0 * f), t1 / (2.0 * f));
                let p = |t: f64| c + t * t / (4.0 * f) * u + t * u.perp();
                G {
                    id,
                    kind: Gk::Parabola,
                    a: c,
                    b: focus,
                    r: f,
                    starts: p(t0),
                    ends: p(t1),
                    start: Some(PointRef::ArcStart(id)),
                    end: Some(PointRef::ArcEnd(id)),
                }
            }
            "BSplineCurve" => {
                if or(e, "IsPeriodic", 0.0) != 0.0 {
                    return Err("a periodic B-spline".into());
                }
                let degree = or(e, "Degree", 0.0) as usize;
                let poles: Vec<(DVec2, f64)> = (e.children())
                    .filter(|n| n.has_tag_name("Pole"))
                    .map(|p| (DVec2::new(at(p, "X"), at(p, "Y")), or(p, "Weight", 1.0)))
                    .collect();
                let mut knots = Vec::new();
                for k in e.children().filter(|n| n.has_tag_name("Knot")) {
                    let value = at(k, "Value");
                    for _ in 0..(or(k, "Mult", 1.0) as usize) {
                        knots.push(value);
                    }
                }
                let weights: Vec<f64> = poles.iter().map(|p| p.1).collect();
                let rational = weights
                    .iter()
                    .any(|w| (w - weights[0]).abs() > 1e-12 * w.abs());
                let spline = Spline {
                    degree,
                    knots,
                    weights: if rational { weights } else { Vec::new() },
                };
                let points: Vec<DVec2> = poles.iter().map(|p| p.0).collect();
                if !takes(&spline, points.len()) {
                    return Err("a B-spline not as gcs has them".into());
                }
                let id = s.add_nurbs(spline, &points);
                self.weights.insert(id, poles.iter().map(|p| p.1).collect());
                let starts = s.point_coords(PointRef::SplineStart(id));
                let ends = s.point_coords(PointRef::SplineEnd(id));
                G {
                    id,
                    kind: Gk::Spline,
                    a: points[0],
                    b: points[points.len() - 1],
                    r: 0.0,
                    starts,
                    ends,
                    start: Some(PointRef::SplineStart(id)),
                    end: Some(PointRef::SplineEnd(id)),
                }
            }
            other => return Err(format!("{other}, which gcs has not")),
        };
        if !(g.a.is_finite() && g.b.is_finite() && g.r.is_finite()) {
            return Err(format!("{kind} with numbers missing"));
        }
        Ok(g)
    }

    /// The axes, held, made the first time something is on one.
    fn axes(&mut self) -> (G, G) {
        if let Some(axes) = self.axes {
            return axes;
        }
        let l = self.size;
        let mut axis = |to: DVec2| {
            let id = self.sketch.add_line(0.0, 0.0, to.x, to.y);
            self.sketch.fix_entity(id);
            G {
                id,
                kind: Gk::Line,
                a: DVec2::ZERO,
                b: to,
                r: 0.0,
                starts: DVec2::ZERO,
                ends: to,
                start: Some(PointRef::LineStart(id)),
                end: Some(PointRef::LineEnd(id)),
            }
        };
        let axes = (axis(DVec2::new(l, 0.0)), axis(DVec2::new(0.0, l)));
        self.axes = Some(axes);
        axes
    }

    /// The geometry a reference is on.
    fn geo(&mut self, geo: i64) -> Result<G, Why> {
        match geo {
            -1 => Ok(self.axes().0),
            -2 => Ok(self.axes().1),
            g if g <= -3 => {
                let k = (-g - 3) as usize;
                match self.external.get(k) {
                    Some(Some(g)) => Ok(*g),
                    Some(None) => Err("on external geometry not converted"),
                    None if self.keeps_external => Err("on external geometry not kept"),
                    None => Err("external"),
                }
            }
            g => match self.geometry.get(g as usize) {
                Some(Some(g)) => Ok(*g),
                Some(None) => Err("on geometry not converted"),
                None => Err("on nothing"),
            },
        }
    }

    /// A point a reference is: an end (1, 2) or the centre (3) of a
    /// geometry, a point, the origin.
    fn point(&mut self, (geo, pos): (i64, i64)) -> Result<(PointRef, DVec2), Why> {
        let g = self.geo(geo)?;
        let p = match (g.kind, pos) {
            (Gk::Point, _) => Some((PointRef::Point(g.id), g.a)),
            (_, 1) => g.start.map(|p| (p, g.starts)),
            (_, 2) => g.end.map(|p| (p, g.ends)),
            (Gk::Circle | Gk::Arc | Gk::Ellipse | Gk::EllipseArc | Gk::Hyperbola, 3) => {
                Some((PointRef::Center(g.id), g.a))
            }
            (Gk::Parabola, 3) => Some((PointRef::Vertex(g.id), g.a)),
            _ => None,
        };
        p.ok_or("a point the geometry has not")
    }

    /// A curve a reference is (the whole of a geometry, `pos` 0).
    fn curve(&mut self, (geo, pos): (i64, i64)) -> Result<G, Why> {
        if pos != 0 {
            return Err("a point where a curve is wanted");
        }
        let g = self.geo(geo)?;
        if !g.kind.curve() {
            return Err("a point where a curve is wanted");
        }
        Ok(g)
    }

    /// A point of a curve where a point is: the curve's own (an end) where
    /// it is that, a contact on it held there otherwise.
    fn on(&mut self, curve: G, point: (PointRef, DVec2)) -> PointRef {
        if curve.start == Some(point.0) || curve.end == Some(point.0) {
            return point.0;
        }
        let contact = self.sketch.add_contact(curve.id, point.1);
        let on = PointRef::OnCurve(contact);
        self.add(K::Coincident(on, point.0));
        on
    }

    /// A point on a curve.
    fn put_on(&mut self, point: (PointRef, DVec2), curve: G) {
        match curve.kind {
            Gk::Line => self.add(K::PointOnLine {
                point: point.0,
                line: curve.id,
            }),
            Gk::Circle | Gk::Arc => self.add(K::PointOnCircle {
                point: point.0,
                circle: curve.id,
            }),
            _ => {
                self.on(curve, point);
            }
        }
    }

    /// Two curves tangent (or, `normal`, at right angles), at `at` where
    /// there is a point they meet at (an end of either, or one they are
    /// both on), anywhere otherwise.
    fn touch(
        &mut self,
        c1: G,
        c2: G,
        at: Option<(PointRef, DVec2)>,
        normal: bool,
    ) -> Result<(), Why> {
        use Gk::*;
        match (c1.kind, c2.kind, normal) {
            (Line, Line, false) => self.add(K::Parallel(c1.id, c2.id)),
            (Line, Line, true) => self.add(K::Perpendicular(c1.id, c2.id)),
            (Line, r, false) | (r, Line, false) if r.round() => {
                let (line, circle) = if c1.kind == Line { (c1, c2) } else { (c2, c1) };
                self.add(K::Tangent {
                    circle: circle.id,
                    line: line.id,
                });
            }
            (Line, r, true) | (r, Line, true) if r.round() => {
                let (line, circle) = if c1.kind == Line { (c1, c2) } else { (c2, c1) };
                self.add(K::PointOnLine {
                    point: PointRef::Center(circle.id),
                    line: line.id,
                });
            }
            (r1, r2, false) if r1.round() && r2.round() => {
                let d = (c1.a - c2.a).length();
                let external = (d - (c1.r + c2.r)).abs() <= (d - (c1.r - c2.r).abs()).abs();
                if r1 == Circle && r2 == Circle {
                    self.add(K::CircleCircleTangent {
                        c1: c1.id,
                        c2: c2.id,
                        external,
                    });
                } else {
                    self.add(K::ArcArcTangent {
                        a1: c1.id,
                        a2: c2.id,
                        external,
                    });
                }
            }
            _ => {
                let Some(at) = at else {
                    return Err("of curves with no point given");
                };
                let a = self.on(c1, at);
                let b = self.on(c2, at);
                self.add(if normal {
                    K::NormalAt { a, b }
                } else {
                    K::TangentAt { a, b }
                });
            }
        }
        Ok(())
    }

    /// Holds a reference where it is: a point by `Fixed`, a curve whole.
    fn hold(&mut self, (geo, pos): (i64, i64)) -> Result<(), Why> {
        if pos != 0 {
            let (p, at) = self.point((geo, pos))?;
            if !self.held.contains(&p) {
                self.held.push(p);
                self.add(K::fix_point(p, at.x, at.y));
            }
        } else {
            let g = self.geo(geo)?;
            self.sketch.fix_entity(g.id);
        }
        Ok(())
    }

    /// A constraint, converted; what it is, or why it is not.
    fn constraint(&mut self, c: &Raw) -> Result<(), Why> {
        use Gk::*;
        let refs = c.refs.clone();
        let value = c.value;
        // On external geometry the document does not keep: what of the
        // sketch it is on is held where it is.
        if refs.iter().any(|&(g, _)| g <= -3) && !self.keeps_external {
            for &r in refs.iter().filter(|r| r.0 > -3) {
                if r.0 >= 0 {
                    self.hold(r)?;
                }
            }
            self.bump("held: on external geometry");
            return Ok(());
        }
        let kind = TYPES.get(c.kind as usize).copied().unwrap_or("?");
        match (kind, &refs[..]) {
            ("Coincident", &[a, b]) => {
                let (p, q) = (self.point(a)?, self.point(b)?);
                self.add(K::Coincident(p.0, q.0));
            }
            ("Horizontal" | "Vertical", &[a]) => {
                let l = self.curve(a)?;
                if l.kind != Line {
                    return Err("not of a line");
                }
                self.add(if kind == "Horizontal" {
                    K::Horizontal(l.id)
                } else {
                    K::Vertical(l.id)
                });
            }
            ("Horizontal" | "Vertical", &[a, b]) => {
                let (p, q) = (self.point(a)?, self.point(b)?);
                self.add(if kind == "Horizontal" {
                    K::HorizontalPoints(p.0, q.0)
                } else {
                    K::VerticalPoints(p.0, q.0)
                });
            }
            ("Parallel", &[a, b]) => {
                let (l1, l2) = (self.curve(a)?, self.curve(b)?);
                if l1.kind != Line || l2.kind != Line {
                    return Err("not of lines");
                }
                self.add(K::Parallel(l1.id, l2.id));
            }
            ("Tangent" | "Perpendicular", refs) => {
                let normal = kind == "Perpendicular";
                match *refs {
                    // Edge to edge.
                    [a, b] if a.1 == 0 && b.1 == 0 => {
                        let (c1, c2) = (self.curve(a)?, self.curve(b)?);
                        if c1.kind == Line && c2.kind == Line && !normal {
                            self.add(K::Collinear(c1.id, c2.id));
                        } else {
                            self.touch(c1, c2, None, normal)?;
                        }
                    }
                    // A centre on an edge: FreeCAD's angle there is of no
                    // direction, and what holds is the point on the curve.
                    [a, b] if (a.1 == 0 && b.1 == 3) || (a.1 == 3 && b.1 == 0) => {
                        let (e, p) = if a.1 == 0 { (a, b) } else { (b, a) };
                        let curve = self.curve(e)?;
                        let point = self.point(p)?;
                        self.put_on(point, curve);
                        self.bump(format!("{kind} at a centre: the centre on the curve"));
                    }
                    // An end on an edge.
                    [a, b] if a.1 == 0 || b.1 == 0 => {
                        let (e, p) = if a.1 == 0 { (a, b) } else { (b, a) };
                        let curve = self.curve(e)?;
                        let point = self.point(p)?;
                        let own = self.geo(p.0)?;
                        if !own.kind.curve() {
                            return Err("of a point");
                        }
                        if own.kind.plain() && curve.kind.plain() {
                            self.put_on(point, curve);
                        }
                        self.touch(own, curve, Some(point), normal)?;
                    }
                    // End to end.
                    [a, b] => {
                        let (p, q) = (self.point(a)?, self.point(b)?);
                        let (c1, c2) = (self.geo(a.0)?, self.geo(b.0)?);
                        if !c1.kind.curve() || !c2.kind.curve() {
                            return Err("of a point");
                        }
                        self.add(K::Coincident(p.0, q.0));
                        if c1.kind.plain() && c2.kind.plain() {
                            self.touch(c1, c2, Some(p), normal)?;
                        } else {
                            self.add(if normal {
                                K::NormalAt { a: p.0, b: q.0 }
                            } else {
                                K::TangentAt { a: p.0, b: q.0 }
                            });
                        }
                    }
                    // By way of a point on both.
                    [a, b, v] => {
                        let (c1, c2) = (self.curve(a)?, self.curve(b)?);
                        let at = self.point(v)?;
                        if c1.kind.plain() && c2.kind.plain() {
                            self.touch(c1, c2, Some(at), normal)?;
                        } else {
                            let p = self.on(c1, at);
                            let q = self.on(c2, at);
                            self.add(if normal {
                                K::NormalAt { a: p, b: q }
                            } else {
                                K::TangentAt { a: p, b: q }
                            });
                        }
                    }
                    _ => return Err("of what it cannot be"),
                }
            }
            ("Distance", &[a]) => {
                let g = self.curve(a)?;
                match g.kind {
                    Line => self.add(K::LineLength {
                        line: g.id,
                        length: value,
                    }),
                    Arc => self.add(K::CurveLength {
                        from: PointRef::ArcStart(g.id),
                        to: PointRef::ArcEnd(g.id),
                        length: value,
                    }),
                    _ => return Err("of a curve with no length gcs measures"),
                }
            }
            ("Distance", &[a, b]) if a.1 != 0 && b.1 != 0 => {
                let (p, q) = (self.point(a)?, self.point(b)?);
                if value.abs() <= 1e-12 {
                    self.add(K::Coincident(p.0, q.0));
                } else {
                    self.add(K::PointDistance {
                        p1: p.0,
                        p2: q.0,
                        distance: value.abs(),
                    });
                }
            }
            ("Distance", &[a, b]) if a.1 != 0 || b.1 != 0 => {
                let (p, e) = if a.1 != 0 { (a, b) } else { (b, a) };
                let point = self.point(p)?;
                let g = self.curve(e)?;
                match g.kind {
                    Line => {
                        let d = g.b - g.a;
                        let side = d.perp_dot(point.1 - g.a);
                        self.add(K::PointLineDistance {
                            point: point.0,
                            line: g.id,
                            distance: value.abs().copysign(side),
                        });
                    }
                    Circle | Arc => self.add(K::PointCircleDistance {
                        point: point.0,
                        circle: g.id,
                        distance: value.abs(),
                        far: false,
                    }),
                    _ => return Err("from a point to a curve gcs measures not"),
                }
            }
            ("Distance", &[a, b]) => {
                let (g1, g2) = (self.curve(a)?, self.curve(b)?);
                match (g1.kind, g2.kind) {
                    (r1, r2) if r1.round() && r2.round() => {
                        let d = (g1.a - g2.a).length();
                        let v = value.abs();
                        let external =
                            (d - g1.r - g2.r - v).abs() <= ((g1.r - g2.r).abs() - d - v).abs();
                        self.add(K::CircleCircleDistance {
                            c1: g1.id,
                            c2: g2.id,
                            distance: value.abs(),
                            external,
                            far1: false,
                            far2: false,
                        });
                    }
                    (Line, r) | (r, Line) if r.round() => {
                        let (line, circle) = if g1.kind == Line { (g1, g2) } else { (g2, g1) };
                        let left = (line.b - line.a).perp_dot(circle.a - line.a) > 0.0;
                        self.add(K::CircleLineDistance {
                            circle: circle.id,
                            line: line.id,
                            left,
                            distance: value.abs(),
                            far: false,
                        });
                    }
                    (Line, Line) => {
                        self.add(K::Parallel(g1.id, g2.id));
                        let side = (g2.b - g2.a).perp_dot(g1.a - g2.a);
                        self.add(K::PointLineDistance {
                            point: PointRef::LineStart(g1.id),
                            line: g2.id,
                            distance: value.abs().copysign(side),
                        });
                    }
                    _ => return Err("between curves gcs measures not"),
                }
            }
            ("DistanceX" | "DistanceY", refs) => {
                let (p1, p2) = match *refs {
                    [a] if a.1 == 0 => {
                        let l = self.curve(a)?;
                        if l.kind != Line {
                            return Err("not of a line");
                        }
                        (PointRef::LineStart(l.id), PointRef::LineEnd(l.id))
                    }
                    [a] => {
                        let origin = self.axes().0.start.expect("an end");
                        (origin, self.point(a)?.0)
                    }
                    [a, b] => (self.point(a)?.0, self.point(b)?.0),
                    _ => return Err("of what it cannot be"),
                };
                // FreeCAD's is the second's less the first's; gcs's the
                // other way round.
                self.add(if kind == "DistanceX" {
                    K::DistanceX {
                        p1: p2,
                        p2: p1,
                        distance: value,
                    }
                } else {
                    K::DistanceY {
                        p1: p2,
                        p2: p1,
                        distance: value,
                    }
                });
            }
            ("Angle", &[a]) => {
                let g = self.curve(a)?;
                match g.kind {
                    Line => self.add(K::LineAngle {
                        line: g.id,
                        angle_rad: value,
                    }),
                    Arc => self.add(K::ArcAngle {
                        arc: g.id,
                        angle_rad: value,
                    }),
                    _ => return Err("of a curve with no angle gcs measures"),
                }
            }
            ("Angle", &[a, b]) => {
                let (l1, l2) = (self.geo(a.0)?, self.geo(b.0)?);
                if l1.kind != Line || l2.kind != Line {
                    return Err("not of lines");
                }
                // From an end, a line runs the other way: half a turn,
                // which the equation does not tell.
                self.add(K::Angle {
                    l1: l1.id,
                    l2: l2.id,
                    angle_rad: value,
                });
            }
            ("Angle", &[a, b, v]) => {
                let (c1, c2) = (self.curve(a)?, self.curve(b)?);
                let at = self.point(v)?;
                let p = self.on(c1, at);
                let q = self.on(c2, at);
                self.add(K::AngleAt {
                    a: p,
                    b: q,
                    angle_rad: value,
                });
            }
            ("Radius" | "Diameter", &[a]) => {
                let g = self.curve(a)?;
                if !g.kind.round() {
                    return Err("not of a circle");
                }
                self.add(if kind == "Radius" {
                    K::Radius {
                        circle: g.id,
                        radius: value,
                    }
                } else {
                    K::Diameter {
                        circle: g.id,
                        diameter: value,
                    }
                });
            }
            ("Equal", &[a, b]) => {
                let (g1, g2) = (self.curve(a)?, self.curve(b)?);
                match (g1.kind, g2.kind) {
                    (Line, Line) => self.add(K::EqualLength(g1.id, g2.id)),
                    (r1, r2) if r1.round() && r2.round() => self.add(K::EqualRadius(g1.id, g2.id)),
                    (Ellipse | EllipseArc, Ellipse | EllipseArc) | (Hyperbola, Hyperbola) => {
                        self.add(K::EqualMajorRadius(g1.id, g2.id));
                        self.add(K::EqualMinorRadius(g1.id, g2.id));
                    }
                    _ => return Err("of curves of other kinds"),
                }
            }
            ("PointOnObject", &[p, e]) => {
                let point = self.point(p)?;
                let curve = self.curve(e)?;
                self.put_on(point, curve);
            }
            ("Symmetric", &[a, b, x]) => {
                let (p, q) = (self.point(a)?, self.point(b)?);
                if x.1 == 0 {
                    let l = self.curve(x)?;
                    if l.kind != Line {
                        return Err("about a curve");
                    }
                    self.add(K::Symmetric {
                        p1: p.0,
                        p2: q.0,
                        line: l.id,
                    });
                } else {
                    let about = self.point(x)?;
                    self.add(K::SymmetricPoint {
                        p1: p.0,
                        p2: q.0,
                        about: about.0,
                    });
                }
            }
            ("Block", &[a]) => {
                let g = self.geo(a.0)?;
                self.sketch.fix_entity(g.id);
                self.constraints += 1;
            }
            ("Weight", _) => {
                // A weight is data in gcs: the circle that stands for it is
                // held at it with its pole (`InternalAlignment`).
                self.bump("a weight, which gcs holds as data");
                self.constraints += 1;
            }
            ("InternalAlignment", &[h, curve, ..]) => self.alignment(c, h, curve)?,
            ("SnellsLaw", _) => return Err("refraction, which gcs has not"),
            _ => return Err("of what it cannot be"),
        }
        Ok(())
    }

    /// A helper (a line, a point, a circle) held to what it stands for of a
    /// curve: an ellipse's diameters and foci, a pole of a B-spline.
    fn alignment(&mut self, c: &Raw, h: (i64, i64), curve: (i64, i64)) -> Result<(), Why> {
        use Gk::*;
        let g = self.geo(curve.0)?;
        let helper = self.geo(h.0)?;
        // A diameter or an axis: each end of the line where it is nearer.
        let line_to = |me: &mut Self, ends: [(PointRef, DVec2); 2]| -> Result<(), Why> {
            if helper.kind != Line {
                return Err("an alignment of a line, not one");
            }
            let (s, e) = (PointRef::LineStart(helper.id), PointRef::LineEnd(helper.id));
            let straight = (helper.a - ends[0].1).length() + (helper.b - ends[1].1).length()
                <= (helper.a - ends[1].1).length() + (helper.b - ends[0].1).length();
            let (to_s, to_e) = if straight {
                (ends[0].0, ends[1].0)
            } else {
                (ends[1].0, ends[0].0)
            };
            me.add(K::Coincident(s, to_s));
            me.add(K::Coincident(e, to_e));
            Ok(())
        };
        let point = |me: &mut Self| me.point((h.0, if helper.kind == Point { 1 } else { 3 }));
        match (c.alignment, g.kind) {
            // The major and the minor diameter of an ellipse.
            (1 | 2, Ellipse | EllipseArc) => {
                let end = if c.alignment == 1 {
                    PointRef::MajorEnd(g.id)
                } else {
                    PointRef::MinorEnd(g.id)
                };
                if helper.kind != Line {
                    return Err("an alignment of a line, not one");
                }
                let at = self.sketch.point_coords(end);
                let (s, e) = (PointRef::LineStart(helper.id), PointRef::LineEnd(helper.id));
                let (on, opposite) = if (helper.a - at).length() <= (helper.b - at).length() {
                    (s, e)
                } else {
                    (e, s)
                };
                self.add(K::Coincident(on, end));
                self.add(K::SymmetricPoint {
                    p1: opposite,
                    p2: end,
                    about: PointRef::Center(g.id),
                });
            }
            // Its foci.
            (3 | 4, Ellipse | EllipseArc) => {
                let p = point(self)?;
                let focus = self.sketch.point_coords(PointRef::Focus(g.id));
                let other = 2.0 * g.a - focus;
                if (p.1 - focus).length() <= (p.1 - other).length() {
                    self.add(K::Coincident(p.0, PointRef::Focus(g.id)));
                } else {
                    self.add(K::SymmetricPoint {
                        p1: p.0,
                        p2: PointRef::Focus(g.id),
                        about: PointRef::Center(g.id),
                    });
                }
            }
            // A hyperbola's major and minor axes, from its centre.
            (5 | 6, Hyperbola) => {
                let end = if c.alignment == 5 {
                    PointRef::MajorEnd(g.id)
                } else {
                    PointRef::MinorEnd(g.id)
                };
                let at = self.sketch.point_coords(end);
                line_to(self, [(PointRef::Center(g.id), g.a), (end, at)])?;
            }
            (7, Hyperbola) | (8, Parabola) => {
                let p = point(self)?;
                self.add(K::Coincident(p.0, PointRef::Focus(g.id)));
            }
            // A parabola's axis, from its vertex to its focus.
            (11, Parabola) => {
                line_to(
                    self,
                    [(PointRef::Vertex(g.id), g.a), (PointRef::Focus(g.id), g.b)],
                )?;
            }
            // A pole of a B-spline: a circle there (its radius the weight)
            // or a point.
            (9, Spline) => {
                let index = c.index as usize;
                let p = point(self)?;
                self.add(K::Coincident(
                    p.0,
                    PointRef::Control {
                        spline: g.id,
                        index,
                    },
                ));
                // From FreeCAD 0.20 the circle's radius is the pole's weight;
                // before, it was drawn as it was, and stays free.
                if helper.kind.round() {
                    let weight = (self.weights.get(&g.id))
                        .and_then(|w| w.get(index).copied())
                        .unwrap_or(1.0);
                    if (helper.r - weight).abs() <= 1e-9 * weight.abs().max(1.0) {
                        self.add(K::Radius {
                            circle: helper.id,
                            radius: weight,
                        });
                    } else {
                        self.bump("a pole's circle not its weight: its radius free");
                    }
                }
            }
            // A knot: a point on the curve where it is.
            (10, Spline) => {
                let p = point(self)?;
                let contact = self.sketch.add_contact(g.id, p.1);
                self.sketch.fix_entity(contact);
                self.add(K::Coincident(p.0, PointRef::OnCurve(contact)));
            }
            _ => return Err("an alignment gcs has not"),
        }
        Ok(())
    }
}

/// What a sketch holds, for `census`.
#[derive(Default)]
pub struct Census {
    pub geometry: Vec<String>,
    pub constraints: Vec<String>,
    pub attributes: BTreeMap<String, usize>,
    pub other: BTreeMap<String, usize>,
}

/// What a reference is on, in words.
fn on(geometry: &[(String, Option<Node>)], (geo, pos): (i64, i64)) -> String {
    let kind = match geo {
        -1 if pos == 1 => return "origin".into(),
        -1 => "H axis".to_string(),
        -2 => "V axis".to_string(),
        g if g <= -3 => "external".to_string(),
        g => (geometry.get(g as usize)).map_or("nothing".to_string(), |(k, _)| k.clone()),
    };
    match pos {
        0 => kind,
        1 => format!("{kind}.start"),
        2 => format!("{kind}.end"),
        3 => format!("{kind}.mid"),
        p => format!("{kind}.{p}"),
    }
}

const PLAIN: [&str; 14] = [
    "Name",
    "Type",
    "Value",
    "First",
    "FirstPos",
    "Second",
    "SecondPos",
    "Third",
    "ThirdPos",
    "LabelDistance",
    "LabelPosition",
    "IsDriving",
    "IsInVirtualSpace",
    "IsActive",
];

pub fn census(sketch: Node) -> Census {
    let mut out = Census::default();
    let geometry = geometry(sketch);
    out.geometry = geometry.iter().map(|(k, _)| k.clone()).collect();
    let bump = |map: &mut BTreeMap<String, usize>, k: String| *map.entry(k).or_default() += 1;
    for c in constraints(sketch) {
        let r = raw(c);
        let kind = TYPES.get(r.kind as usize).copied().unwrap_or("?");
        let refs: Vec<String> = r.refs.iter().map(|&x| on(&geometry, x)).collect();
        let mut label = format!("{kind} {}", refs.join(" "));
        if r.kind == 15 {
            label = format!("{kind}#{} {}", r.alignment, refs.join(" "));
        }
        out.constraints.push(label);
        for a in c.attributes() {
            if !PLAIN.contains(&a.name()) {
                bump(&mut out.attributes, a.name().to_string());
            }
        }
        if !r.driving {
            bump(&mut out.attributes, "IsDriving=0".into());
        }
        if !r.active {
            bump(&mut out.attributes, "IsActive=0".into());
        }
        if c.attribute("IsInVirtualSpace") == Some("1") {
            bump(&mut out.attributes, "IsInVirtualSpace=1".into());
        }
    }
    let props = properties(sketch);
    let links = (props.get("ExternalGeometry"))
        .and_then(|p| child(*p, "LinkSubList"))
        .and_then(|l| l.attribute("count")?.parse::<usize>().ok())
        .unwrap_or(0);
    if links > 0 {
        bump(&mut out.other, "sketches linking external geometry".into());
    }
    if props.contains_key("ExternalGeo") {
        bump(
            &mut out.other,
            "sketches keeping external geometry (ExternalGeo)".into(),
        );
    }
    let expressions = (props.get("ExpressionEngine"))
        .and_then(|p| child(*p, "ExpressionEngine"))
        .map(|e| {
            e.children()
                .filter(|n| n.has_tag_name("Expression"))
                .count()
        })
        .unwrap_or(0);
    if expressions > 0 {
        bump(&mut out.other, "sketches with expressions".into());
        *out.other.entry("expressions".into()).or_default() += expressions;
    }
    out
}

/// What became of a sketch.
#[derive(Default)]
pub struct Converted {
    pub sketch: Option<Sketch>,
    /// Why it was left out, where it was.
    pub left: Option<String>,
    pub counts: BTreeMap<String, usize>,
    pub entities: usize,
    pub constraints: usize,
    pub size: f64,
}

/// Whether gcs takes a spline over `count` control points (what
/// `Sketch::add_nurbs` would panic at).
fn takes(spline: &Spline, count: usize) -> bool {
    let (p, u) = (spline.degree, &spline.knots);
    p > 0
        && count > p
        && u.len() == count + p + 1
        && u.windows(2).all(|w| w[0] <= w[1])
        && u.iter().all(|k| k.is_finite())
        && (0..count).all(|i| u[i] < u[i + p + 1])
        && spline.weights.iter().all(|w| w.is_finite() && *w > 0.0)
}

pub fn convert(sketch: Node) -> Converted {
    let mut out = Converted::default();
    let geometry = geometry(sketch);
    let external = external(sketch);
    let raws: Vec<Raw> = constraints(sketch).into_iter().map(raw).collect();
    let used: HashSet<i64> = (raws.iter())
        .filter(|r| r.driving && r.active)
        .flat_map(|r| r.refs.iter().map(|x| x.0))
        .collect();
    let mut b = Builder {
        sketch: Sketch::new(),
        geometry: Vec::new(),
        kinds: geometry.iter().map(|(k, _)| k.clone()).collect(),
        external: Vec::new(),
        keeps_external: external.len() >= 2,
        axes: None,
        size: 1.0,
        held: Vec::new(),
        weights: HashMap::new(),
        counts: BTreeMap::new(),
        constraints: 0,
    };
    for (i, (kind, e)) in geometry.iter().enumerate() {
        let made = match e {
            Some(e) => b.entity(kind, *e),
            None => Err(format!("{kind} with nothing to it")),
        };
        match made {
            Ok(g) => b.geometry.push(Some(g)),
            Err(why) if used.contains(&(i as i64)) => {
                out.left.get_or_insert(format!("geometry: {why}"));
                b.geometry.push(None);
            }
            Err(why) => {
                b.bump(format!("geometry dropped: {why}"));
                b.geometry.push(None);
            }
        }
    }
    // What of it there is: the axes first, then external geometry.
    for (kind, e) in external.iter().skip(2) {
        let made = match e {
            Some(e) => b.entity(kind, *e).ok(),
            None => None,
        };
        if let Some(g) = made {
            b.sketch.fix_entity(g.id);
        }
        b.external.push(made);
    }
    let points: Vec<DVec2> = (b.geometry.iter().flatten())
        .flat_map(|g| [g.a, g.b, g.starts, g.ends])
        .collect();
    let n = points.len().max(1) as f64;
    let middle = points.iter().copied().sum::<DVec2>() / n;
    // How large it is: the farthest its points (ends, centres) and its
    // circles reach from their middle, and at least a thousandth of a
    // millimetre.
    let reach = (b.geometry.iter().flatten())
        .filter(|g| matches!(g.kind, Gk::Circle | Gk::Arc | Gk::Ellipse | Gk::EllipseArc))
        .map(|g| (g.a - middle).length() + g.r);
    b.size = (points.iter())
        .map(|p| (*p - middle).length())
        .chain(reach)
        .fold(1e-3, f64::max);
    for r in &raws {
        let kind = TYPES.get(r.kind as usize).copied().unwrap_or("?");
        if !r.active {
            b.bump("switched off");
            continue;
        }
        if !r.driving {
            b.bump("for reference");
            continue;
        }
        b.bump("constraints");
        match b.constraint(r) {
            Ok(()) => b.bump(format!("converted {kind}")),
            Err(why) => {
                b.bump(format!("not converted {kind}: {why}"));
                out.left
                    .get_or_insert(format!("not converted: {kind} {why}"));
            }
        }
    }
    let _ = &b.kinds;
    out.entities = b.geometry.iter().flatten().count();
    out.constraints = b.constraints;
    out.size = b.size;
    out.counts = std::mem::take(&mut b.counts);
    if out.left.is_none() {
        out.sketch = Some(b.sketch);
    }
    out
}
