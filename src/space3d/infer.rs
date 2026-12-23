//! Relations a rough 3D drawing nearly has, offered as constraints
//! ([`SpaceSketch::infer`]), as [`crate::infer`] has them of a 2D one.
//!
//! The candidates: points in one place; a line along X, Y or Z, a plane
//! across one; two lines, or two planes, parallel or square (where one of them
//! is not along an axis, which says it of the rest); two lines that meet of
//! one length; two spheres, or two circles, of one radius; a line in a plane,
//! square to it or parallel to it; a point on a plane, on a line (at its
//! middle, where that is near enough), on a sphere or on a cylinder. How near
//! places and sizes have to be goes with the size of what they are of, and
//! confidence with how near they come, as in 2D; what is offered is settled
//! the same way, so that, added all at once, it solves and repeats and
//! contradicts nothing; but one at a time, the newest first of those that
//! could go alone ([`crate::ConstraintStatus::Redundant`] and the like, not
//! every one with a dependent row: of a relation of two or three equations
//! one row may be implied and the rest not, as of a box's last edges, each
//! along its axis given the others), and only where the sketch still solves
//! from the drawing without it: under a little noise, a relation the rest
//! imply can be what takes a solve from where things are drawn to where they
//! are meant.
//!
//! The entities are those of the 3D sketch: the sketch on a workplane has
//! [`crate::Sketch::infer`] of its own.

use crate::portable::Portable;
use glam::DVec3;

use crate::infer::{Classes, Inference, Tolerances};
use crate::space3d::{SpaceConstraint, SpaceEntityId, SpaceEntityKind, SpacePointRef, SpaceSketch};

/// A point of an entity, where it is, and what it is.
#[derive(Clone, Copy)]
struct Spot {
    at: DVec3,
    point: SpacePointRef,
    /// Its entity.
    of: SpaceEntityId,
    /// The size of its entity (a line's length, a sphere's or a circle's
    /// diameter); for a point alone or an apex, that of what it is joined
    /// to, or none (infinite).
    scale: f64,
}

/// A line, from `a` to `b`.
struct Segment {
    id: SpaceEntityId,
    a: DVec3,
    b: DVec3,
}

/// A plane: its unit normal, and the point of it nearest the origin.
struct Flat {
    id: SpaceEntityId,
    normal: DVec3,
    foot: DVec3,
}

/// A round surface or curve: about `centre`, of radius `r`.
struct Ball {
    id: SpaceEntityId,
    centre: DVec3,
    r: f64,
}

/// A cylinder: a point of its axis, its unit axis, its radius.
struct Tube {
    id: SpaceEntityId,
    at: DVec3,
    axis: DVec3,
    r: f64,
}

/// A direction: a line's, a plane's normal, or an axis.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Direction {
    Line(SpaceEntityId),
    Normal(SpaceEntityId),
    Axis(usize),
}

/// What the sketch's own relations and those kept so far say in so many
/// words.
#[derive(Default)]
struct Joined {
    points: Classes<SpacePointRef>,
    directions: Classes<Direction>,
    /// The pairs of directions kept square to each other.
    square: Vec<(Direction, Direction)>,
    lengths: Classes<SpaceEntityId>,
    radii: Classes<SpaceEntityId>,
}

/// The axis `[x, y, z]` is along, of the three.
fn axis_of(x: f64, y: f64, z: f64) -> Option<usize> {
    let d = [x, y, z];
    let along: Vec<usize> = (0..3).filter(|&k| d[k] != 0.0).collect();
    (along.len() == 1).then(|| along[0])
}

impl Joined {
    /// Whether the relations kept say `c` already.
    fn says(&mut self, c: &SpaceConstraint) -> bool {
        use Direction::*;
        match *c {
            SpaceConstraint::Coincident(p, q) => self.points.same(p, q),
            SpaceConstraint::LineParallelToDir { line, dx, dy, dz } => {
                axis_of(dx, dy, dz).is_some_and(|k| self.directions.same(Line(line), Axis(k)))
            }
            SpaceConstraint::PlaneNormal { plane, nx, ny, nz } => {
                axis_of(nx, ny, nz).is_some_and(|k| self.directions.same(Normal(plane), Axis(k)))
            }
            SpaceConstraint::LineParallelLine(a, b) => self.directions.same(Line(a), Line(b)),
            SpaceConstraint::PlaneParallel(a, b) => self.directions.same(Normal(a), Normal(b)),
            SpaceConstraint::LinePerpendicularPlane { line, plane } => {
                self.directions.same(Line(line), Normal(plane))
            }
            SpaceConstraint::LinePerpendicularLine(a, b) => self.square(Line(a), Line(b)),
            SpaceConstraint::PlanePerpendicular(a, b) => self.square(Normal(a), Normal(b)),
            SpaceConstraint::EqualLineLength(a, b) => self.lengths.same(a, b),
            SpaceConstraint::EqualSphereRadius(a, b) | SpaceConstraint::EqualRadius(a, b) => {
                self.radii.same(a, b)
            }
            _ => false,
        }
    }

    /// Whether directions `a` and `b` are kept square to each other.
    fn square(&mut self, a: Direction, b: Direction) -> bool {
        let (a, b) = (self.directions.find(a), self.directions.find(b));
        let axes = [(0, 1), (0, 2), (1, 2)].map(|(i, j)| (Direction::Axis(i), Direction::Axis(j)));
        let mut pairs = self.square.clone();
        pairs.extend(axes);
        pairs.into_iter().any(|(x, y)| {
            let (x, y) = (self.directions.find(x), self.directions.find(y));
            (x, y) == (a, b) || (y, x) == (a, b)
        })
    }

    /// `c` is kept.
    fn join(&mut self, c: &SpaceConstraint) {
        use Direction::*;
        match *c {
            SpaceConstraint::Coincident(p, q) => self.points.join(p, q),
            SpaceConstraint::LineParallelToDir { line, dx, dy, dz } => {
                if let Some(k) = axis_of(dx, dy, dz) {
                    self.directions.join(Line(line), Axis(k));
                }
            }
            SpaceConstraint::PlaneNormal { plane, nx, ny, nz } => {
                if let Some(k) = axis_of(nx, ny, nz) {
                    self.directions.join(Normal(plane), Axis(k));
                }
            }
            SpaceConstraint::LineParallelLine(a, b) => self.directions.join(Line(a), Line(b)),
            SpaceConstraint::PlaneParallel(a, b) => self.directions.join(Normal(a), Normal(b)),
            SpaceConstraint::LinePerpendicularPlane { line, plane } => {
                self.directions.join(Line(line), Normal(plane))
            }
            SpaceConstraint::LinePerpendicularLine(a, b) => self.square.push((Line(a), Line(b))),
            SpaceConstraint::PlanePerpendicular(a, b) => self.square.push((Normal(a), Normal(b))),
            SpaceConstraint::EqualLineLength(a, b) => self.lengths.join(a, b),
            SpaceConstraint::EqualSphereRadius(a, b) | SpaceConstraint::EqualRadius(a, b) => {
                self.radii.join(a, b)
            }
            _ => {}
        }
    }
}

/// The order of kinds of relation, for candidates as confident as each other:
/// where things are before how they lie.
fn rank(c: &SpaceConstraint) -> u8 {
    match c {
        SpaceConstraint::Coincident(..) => 0,
        SpaceConstraint::LineInPlane { .. } => 2,
        SpaceConstraint::PointOnPlane { .. }
        | SpaceConstraint::PointOnLine { .. }
        | SpaceConstraint::PointOnSphere { .. }
        | SpaceConstraint::PointOnCylinder { .. } => 3,
        SpaceConstraint::LineParallelToDir { .. } | SpaceConstraint::PlaneNormal { .. } => 4,
        SpaceConstraint::LineParallelLine(..)
        | SpaceConstraint::LinePerpendicularLine(..)
        | SpaceConstraint::PlaneParallel(..)
        | SpaceConstraint::PlanePerpendicular(..)
        | SpaceConstraint::LinePerpendicularPlane { .. }
        | SpaceConstraint::LineParallelPlane { .. } => 5,
        SpaceConstraint::EqualLineLength(..)
        | SpaceConstraint::EqualSphereRadius(..)
        | SpaceConstraint::EqualRadius(..) => 6,
        SpaceConstraint::Midpoint { .. } => 7,
        _ => 8,
    }
}

impl SpaceSketch {
    /// The relations the drawing nearly has, as constraints to add (see
    /// [`crate::space3d::infer`] and [`crate::Sketch::infer`]): to within
    /// `tolerances`, the most confident first, such that the sketch, all of
    /// them added at once, solves from where it stands and none of them repeats
    /// or contradicts the rest there. Of the entities of the 3D sketch (a
    /// workplane's sketch has its own); nothing is added to the sketch.
    pub fn infer(&self, tolerances: Tolerances) -> Vec<Inference<SpaceConstraint>> {
        // What the sketch says (its own relations, active and required), and
        // then those kept before.
        let mut joined = Joined::default();
        for (index, c) in self.constraints.iter().enumerate() {
            let held = self.constraint_state(index) == crate::edit::ConstraintState::Active;
            if held && self.constraint_priority(index) == 0 {
                joined.join(c);
            }
        }
        let mut candidates = self.candidates(tolerances, &mut joined.points);
        candidates.sort_by(|a, b| {
            (b.confidence.total_cmp(&a.confidence))
                .then_with(|| rank(&a.constraint).cmp(&rank(&b.constraint)))
        });
        let kept: Vec<Inference<SpaceConstraint>> = (candidates.into_iter())
            .filter(|c| {
                let new = !joined.says(&c.constraint);
                if new {
                    joined.join(&c.constraint);
                }
                new
            })
            .collect();
        self.settled_inferences(kept)
    }

    /// Of `kept`, the most confident first, those that, added all at once,
    /// repeat and contradict nothing where the sketch is solved with them, as
    /// [`crate::Sketch::infer`] settles them, but one at a time, the newest
    /// first of those that could go alone, and each only where the sketch
    /// still solves without it from where it stands (kept, it is tried again
    /// once another has gone). A conflicting one goes as it is. If the sketch
    /// does not solve with them from where it stands, which it does without
    /// them, the longest run of them from the first that it solves with is
    /// settled.
    fn settled_inferences(
        &self,
        mut kept: Vec<Inference<SpaceConstraint>>,
    ) -> Vec<Inference<SpaceConstraint>> {
        // (What geometry that is no number measures is nothing to propose.)
        kept.retain(|k| self.check_constraint(&k.constraint).is_ok());
        if kept.is_empty() {
            return kept;
        }
        let own = self.constraints.len();
        let with = |kept: &[Inference<SpaceConstraint>]| {
            let mut sk = self.clone();
            for k in kept {
                sk.add_constraint(k.constraint.clone());
            }
            sk
        };
        // Takes out what could go, one at a time; whether it solves with what
        // is left.
        let settle = |kept: &mut Vec<Inference<SpaceConstraint>>| {
            use crate::ConstraintStatus::*;
            let mut needed = vec![false; kept.len()];
            loop {
                let mut solved = with(kept);
                if !solved.solve().converged {
                    return false;
                }
                let status = solved.status();
                let of = |k: usize| status.constraints[own + k];
                let conflicting = (0..kept.len()).rev().find(|&k| of(k) == Conflicting);
                let spare = (0..kept.len())
                    .rev()
                    .find(|&k| !needed[k] && matches!(of(k), Redundant | PartiallyRedundant));
                let Some(k) = conflicting.or(spare) else {
                    return true;
                };
                let mut fewer = kept.clone();
                fewer.remove(k);
                if conflicting.is_none() && !with(&fewer).solve().converged {
                    needed[k] = true;
                    continue;
                }
                *kept = fewer;
                // What the rest needed may not be needed now.
                needed = vec![false; kept.len()];
            }
        };
        if !settle(&mut kept) && self.clone().solve().converged {
            let solves = |n: usize| with(&kept[..n]).solve().converged;
            // It solves with the first `low`, and not with the first `high`.
            let (mut low, mut high) = (0, kept.len());
            while high - low > 1 {
                let middle = (low + high) / 2;
                if solves(middle) {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            kept.truncate(low);
            settle(&mut kept);
        }
        kept
    }

    /// Every relation the drawing has to within `tolerances`, with how near
    /// (a point alone, or an apex, of the size of what the sketch puts in one
    /// place with it, `together`, as [`crate::Sketch::infer`] has it).
    fn candidates(
        &self,
        tolerances: Tolerances,
        together: &mut Classes<SpacePointRef>,
    ) -> Vec<Inference<SpaceConstraint>> {
        let mut spots: Vec<Spot> = Vec::new();
        let mut segments: Vec<Segment> = Vec::new();
        let mut flats: Vec<Flat> = Vec::new();
        let (mut spheres, mut circles, mut tubes) = (Vec::new(), Vec::new(), Vec::new());
        for (id, e) in self.entities.iter().enumerate() {
            if self.is_entity_removed(id) {
                continue;
            }
            let p = &self.params[e.param_start..e.param_start + e.param_count()];
            let at = |k: usize| DVec3::new(p[k], p[k + 1], p[k + 2]);
            let mut spot = |point: SpacePointRef, at: DVec3, scale: f64| {
                spots.push(Spot {
                    at,
                    point,
                    of: id,
                    scale,
                })
            };
            match e.kind {
                SpaceEntityKind::SpacePoint => spot(SpacePointRef::Point(id), at(0), f64::INFINITY),
                SpaceEntityKind::SpaceLine => {
                    let (a, b) = (at(0), at(3));
                    let length = a.distance(b);
                    spot(SpacePointRef::LineStart(id), a, length);
                    spot(SpacePointRef::LineEnd(id), b, length);
                    segments.push(Segment { id, a, b });
                }
                SpaceEntityKind::Plane => {
                    let n = at(0);
                    let len = n.length();
                    if len > 0.0 {
                        let normal = n / len;
                        flats.push(Flat {
                            id,
                            normal,
                            foot: normal * (p[3] / len),
                        });
                    }
                }
                SpaceEntityKind::Sphere => {
                    spot(SpacePointRef::SphereCenter(id), at(0), 2.0 * p[3].abs());
                    spheres.push(Ball {
                        id,
                        centre: at(0),
                        r: p[3].abs(),
                    });
                }
                SpaceEntityKind::SpaceCircle | SpaceEntityKind::SpaceArc => {
                    let centre = if e.kind == SpaceEntityKind::SpaceCircle {
                        SpacePointRef::CircleCenter(id)
                    } else {
                        SpacePointRef::ArcCenter(id)
                    };
                    spot(centre, at(0), 2.0 * p[3].abs());
                    circles.push(Ball {
                        id,
                        centre: at(0),
                        r: p[3].abs(),
                    });
                }
                SpaceEntityKind::Cylinder => {
                    if let Some(axis) = at(3).try_normalize() {
                        tubes.push(Tube {
                            id,
                            at: at(0),
                            axis,
                            r: p[6].abs(),
                        });
                    }
                }
                SpaceEntityKind::Cone => spot(SpacePointRef::ConeApex(id), at(0), f64::INFINITY),
                SpaceEntityKind::Torus => {
                    let scale = 2.0 * (p[6].abs() + p[7].abs());
                    spot(SpacePointRef::TorusCenter(id), at(0), scale);
                }
                // (A workplane's frame is where its plane is: no geometry of
                // its own to read.)
                SpaceEntityKind::SpaceSpline
                | SpaceEntityKind::Surface
                | SpaceEntityKind::Variable
                | SpaceEntityKind::Frame => {}
            }
        }
        let mut sized: std::collections::HashMap<SpacePointRef, f64> =
            std::collections::HashMap::new();
        for s in spots
            .iter()
            .filter(|s| s.scale.is_finite() && s.scale > 0.0)
        {
            let least = sized.entry(together.find(s.point)).or_insert(s.scale);
            *least = least.min(s.scale);
        }
        for s in spots.iter_mut().filter(|s| s.scale.is_infinite()) {
            if let Some(&scale) = sized.get(&together.find(s.point)) {
                s.scale = scale;
            }
        }
        // The size of the drawing: the diagonal of the box about it.
        let mut low = DVec3::splat(f64::INFINITY);
        let mut high = DVec3::splat(f64::NEG_INFINITY);
        for s in &spots {
            low = low.min(s.at);
            high = high.max(s.at);
        }
        for b in spheres.iter().chain(&circles) {
            low = low.min(b.centre - b.r);
            high = high.max(b.centre + b.r);
        }
        let size = (high - low).length();
        if !size.is_finite() || size <= 0.0 {
            return Vec::new();
        }
        let near = |a: f64, b: f64| tolerances.near(a, b, size);
        let angle = tolerances.angle_rad;
        let mut out = Vec::new();
        let mut offer = |constraint: SpaceConstraint, off: f64, within: f64| {
            if off <= within && within > 0.0 {
                out.push(Inference {
                    constraint,
                    confidence: 1.0 - off / within,
                });
            }
        };
        // The angle between two directions, up to their sense; and how far
        // from square.
        let apart = |a: DVec3, b: DVec3| a.cross(b).length().min(1.0).arc_sine();
        let off_square = |a: DVec3, b: DVec3| a.dot(b).abs().min(1.0).arc_sine();
        let axes = [DVec3::X, DVec3::Y, DVec3::Z];
        let axial = |d: DVec3| axes.iter().any(|&a| apart(d, a) <= angle);

        // Where points are.
        for (i, s) in spots.iter().enumerate() {
            for t in &spots[i + 1..] {
                if s.of != t.of {
                    let within = near(s.scale, t.scale);
                    offer(
                        SpaceConstraint::Coincident(s.point, t.point),
                        s.at.distance(t.at),
                        within,
                    );
                }
            }
        }
        // How lines lie, alone and two at a time.
        let direction = |g: &Segment| (g.b - g.a).normalize_or_zero();
        let length = |g: &Segment| g.a.distance(g.b);
        for g in &segments {
            let d = direction(g);
            if d == DVec3::ZERO {
                continue;
            }
            for a in axes {
                let along = SpaceConstraint::LineParallelToDir {
                    line: g.id,
                    dx: a.x,
                    dy: a.y,
                    dz: a.z,
                };
                offer(along, apart(d, a), angle);
            }
        }
        for (i, g) in segments.iter().enumerate() {
            for h in &segments[i + 1..] {
                let (dg, dh) = (direction(g), direction(h));
                if dg == DVec3::ZERO || dh == DVec3::ZERO {
                    continue;
                }
                if !(axial(dg) && axial(dh)) {
                    offer(
                        SpaceConstraint::LineParallelLine(g.id, h.id),
                        apart(dg, dh),
                        angle,
                    );
                    let square = SpaceConstraint::LinePerpendicularLine(g.id, h.id);
                    offer(square, off_square(dg, dh), angle);
                }
                let (lg, lh) = (length(g), length(h));
                let within = near(lg, lh);
                let meet = [g.a, g.b]
                    .iter()
                    .any(|p| [h.a, h.b].iter().any(|q| p.distance(*q) <= within));
                if meet {
                    offer(
                        SpaceConstraint::EqualLineLength(g.id, h.id),
                        (lg - lh).abs(),
                        within,
                    );
                }
            }
        }
        // How planes lie, alone, two at a time and with lines.
        for f in &flats {
            for a in axes {
                let across = SpaceConstraint::PlaneNormal {
                    plane: f.id,
                    nx: a.x,
                    ny: a.y,
                    nz: a.z,
                };
                offer(across, apart(f.normal, a), angle);
            }
        }
        for (i, f) in flats.iter().enumerate() {
            for e in &flats[i + 1..] {
                if !(axial(f.normal) && axial(e.normal)) {
                    offer(
                        SpaceConstraint::PlaneParallel(f.id, e.id),
                        apart(f.normal, e.normal),
                        angle,
                    );
                    let square = SpaceConstraint::PlanePerpendicular(f.id, e.id);
                    offer(square, off_square(f.normal, e.normal), angle);
                }
            }
        }
        let height = |f: &Flat, p: DVec3| (p - f.foot).dot(f.normal).abs();
        for f in &flats {
            for g in &segments {
                let d = direction(g);
                if d == DVec3::ZERO {
                    continue;
                }
                let within = near(length(g), f64::INFINITY);
                let off = height(f, g.a).max(height(f, g.b));
                if off <= within {
                    offer(
                        SpaceConstraint::LineInPlane {
                            line: g.id,
                            plane: f.id,
                        },
                        off,
                        within,
                    );
                } else if !(axial(d) && axial(f.normal)) {
                    let square = SpaceConstraint::LinePerpendicularPlane {
                        line: g.id,
                        plane: f.id,
                    };
                    offer(square, apart(d, f.normal), angle);
                    let along = SpaceConstraint::LineParallelPlane {
                        line: g.id,
                        plane: f.id,
                    };
                    offer(along, off_square(d, f.normal), angle);
                }
            }
            for s in &spots {
                let on = SpaceConstraint::PointOnPlane {
                    point: s.point,
                    plane: f.id,
                };
                offer(on, height(f, s.at), near(s.scale, f64::INFINITY));
            }
        }
        // Points on lines (at the middle, where that is near enough: it says
        // more), on spheres and on cylinders.
        for s in &spots {
            for g in &segments {
                if s.of == g.id {
                    continue;
                }
                let along = g.b - g.a;
                let length = along.length();
                if length == 0.0 {
                    continue;
                }
                let within = near(s.scale, length);
                let t = (s.at - g.a).dot(along) / (length * length);
                let inside = within / length;
                if t <= inside || t >= 1.0 - inside {
                    continue;
                }
                let to_middle = s.at.distance((g.a + g.b) / 2.0);
                if to_middle <= within {
                    let middle = SpaceConstraint::Midpoint {
                        point: s.point,
                        line: g.id,
                    };
                    offer(middle, to_middle, within);
                } else {
                    let on = SpaceConstraint::PointOnLine {
                        point: s.point,
                        line: g.id,
                    };
                    offer(on, (s.at - g.a).cross(along).length() / length, within);
                }
            }
            for b in &spheres {
                if s.of != b.id {
                    let on = SpaceConstraint::PointOnSphere {
                        point: s.point,
                        sphere: b.id,
                    };
                    let within = near(s.scale, 2.0 * b.r);
                    offer(on, (s.at.distance(b.centre) - b.r).abs(), within);
                }
            }
            for c in &tubes {
                let from = s.at - c.at;
                let across = (from - c.axis * from.dot(c.axis)).length();
                let on = SpaceConstraint::PointOnCylinder {
                    point: s.point,
                    cylinder: c.id,
                };
                offer(on, (across - c.r).abs(), near(s.scale, 2.0 * c.r));
            }
        }
        // Rounds of one radius.
        for (i, b) in spheres.iter().enumerate() {
            for e in &spheres[i + 1..] {
                let within = near(2.0 * b.r, 2.0 * e.r);
                offer(
                    SpaceConstraint::EqualSphereRadius(b.id, e.id),
                    (b.r - e.r).abs(),
                    within,
                );
            }
        }
        for (i, b) in circles.iter().enumerate() {
            for e in &circles[i + 1..] {
                let within = near(2.0 * b.r, 2.0 * e.r);
                offer(
                    SpaceConstraint::EqualRadius(b.id, e.id),
                    (b.r - e.r).abs(),
                    within,
                );
            }
        }
        out
    }
}
