//! Relations a rough drawing nearly has, offered as constraints: what a host
//! that draws without snapping (a model writing a sketch, a scan read into
//! one) means and did not say ([`crate::Sketch::infer`];
//! [`crate::space3d::SpaceSketch::infer`] has the same of a 3D sketch).
//!
//! Every relation that the geometry has to within a tolerance is a candidate:
//! points in one place (a focus of a conic and a control point of a spline
//! among them), a line, the axis of an ellipse, a hyperbola or a parabola or
//! the first or last leg of a spline's control polygon level or upright, two
//! lines parallel or square
//! (where one of them is not level or upright), two lines that meet of one
//! length, two circles of one radius or about one centre, a line (or where it
//! goes on, as far again as it is long) or a circle touching a circle, a
//! point on a line (a spline's control point where it goes on, too) or a
//! circle or at the middle of a line, two points of two
//! entities of one kind and size mirrored in a construction line, two
//! centres or points
//! alone level or upright. How near places and sizes have to be goes with the
//! size of what they are of, or is a length of its own (the width of a pixel
//! of the view the drawing was made in: [`Tolerances::screen`]). How near it
//! comes is its confidence: one where it holds exactly, falling to nothing at
//! the tolerance.
//!
//! What is offered can be added all at once and solves, repeating and
//! contradicting nothing. The candidates go in from the most confident down,
//! less what those before say already in so many words (of every two level
//! lines, that they are parallel); the sketch is solved with them, and those
//! the diagnosis there names as redundant or conflicting go, the newest, so
//! the least confident, of each dependency, until it names none. If the sketch
//! does not solve from where the drawing stands with what is left, the longest
//! run of the most confident that it does solve with is offered. (Asking the
//! sketch of each candidate in turn whether it takes a freedom away, where the
//! drawing stands, came to the same or less, and cost several times as much:
//! relations independent there may depend on each other once solved, so the
//! diagnosis there had to be asked as well.)

use crate::portable::Portable;
use glam::DVec2;

use crate::constraint::Constraint;
use crate::edit::ConstraintState;
use crate::entity::{EntityId, EntityKind, PointRef};
use crate::Sketch;

/// How near a drawing has to come to a relation for it to be offered.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Tolerances {
    /// For directions: how far off level, upright, parallel or square a line
    /// may be, in radians.
    pub angle_rad: f64,
    /// For places and sizes: how far apart two points, two lengths or two
    /// radii may be, as a share of the size of what they are of (a line's
    /// length, a circle's diameter; the smaller of two). A point alone is of
    /// the size of what the sketch already puts in one place with it (the
    /// smallest), or of the drawing's if nothing.
    pub length: f64,
    /// How far apart two points, two lengths or two radii may be in the
    /// sketch's own units, whatever the size of what they are of, in place of
    /// `length`: the width of a pixel of the view the drawing was made in,
    /// say, so that a small feature of a large drawing is read as finely as
    /// a large one. None (the default): `length`.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub screen: Option<f64>,
}

impl Default for Tolerances {
    /// One degree, and one hundredth.
    fn default() -> Self {
        Self {
            angle_rad: 1f64.to_radians(),
            length: 0.01,
            screen: None,
        }
    }
}

impl Tolerances {
    /// How near two places or sizes of things of the sizes `a` and `b` have
    /// to be, in a drawing of the size `size`.
    pub(crate) fn near(&self, a: f64, b: f64, size: f64) -> f64 {
        match self.screen {
            Some(width) => width,
            None => self.length * a.min(b).min(size),
        }
    }
}

/// A constraint a drawing nearly has, and how nearly: of a 2D sketch
/// ([`Constraint`]) unless said, of a 3D one
/// ([`crate::space3d::SpaceConstraint`]).
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Inference<C = Constraint> {
    /// The constraint.
    pub constraint: C,
    /// One where the drawing has it exactly, down to nothing at the tolerance.
    pub confidence: f64,
}

/// A point of an entity, where it is, and what it is.
#[derive(Clone, Copy)]
struct Spot {
    at: DVec2,
    point: PointRef,
    /// Its entity.
    of: EntityId,
    /// A centre (of a circle or an arc).
    centre: bool,
    /// A point entity of its own.
    alone: bool,
    /// The size of its entity: a line's length, a circle's diameter;
    /// for a point alone, that of what it is joined to, or none (infinite).
    scale: f64,
}

/// A line, from where to where.
#[derive(Clone, Copy)]
struct Segment {
    id: EntityId,
    a: DVec2,
    b: DVec2,
}

/// A circle or an arc: its centre and radius, and, for an arc, from which
/// angle round to which.
#[derive(Clone, Copy)]
struct Round {
    id: EntityId,
    centre: DVec2,
    r: f64,
    arc: Option<(f64, f64)>,
}

impl Round {
    /// Whether the direction `angle` is on it.
    fn spans(&self, angle: f64) -> bool {
        match self.arc {
            None => true,
            Some((start, end)) => {
                let sweep = (end - start).rem_euclid(std::f64::consts::TAU);
                (angle - start).rem_euclid(std::f64::consts::TAU) <= sweep
            }
        }
    }
}

/// What the sketch's own relations and those kept so far say, in classes:
/// points in one place, at one height, one above the other; lines of one
/// direction (level and upright among them), of one length, circles of one
/// radius. A candidate whose two members are of one class says nothing new,
/// and is passed over without asking the sketch; there are many such (every
/// two level lines are parallel, every two points of a row level).
#[derive(Default)]
struct Joined {
    points: Classes<PointRef>,
    /// Points at one height.
    level: Classes<PointRef>,
    /// Points one above the other.
    plumb: Classes<PointRef>,
    /// Lines, and the two directions `LEVEL` and `UPRIGHT`.
    directions: Classes<Direction>,
    /// The pairs of lines kept square to each other.
    square: Vec<(Direction, Direction)>,
    lengths: Classes<EntityId>,
    radii: Classes<EntityId>,
}

/// A direction: a line's, or level, or upright.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Direction {
    Of(EntityId),
    Level,
    Upright,
}

impl Joined {
    /// Whether the relations kept say `c` already.
    fn says(&mut self, c: &Constraint) -> bool {
        use Direction::*;
        let ends = |l: EntityId| (PointRef::LineStart(l), PointRef::LineEnd(l));
        match *c {
            Constraint::Coincident(p, q) => self.same_place(p, q),
            Constraint::Concentric(a, b) => {
                self.same_place(PointRef::Center(a), PointRef::Center(b))
            }
            Constraint::HorizontalPoints(p, q) => self.level.same(p, q),
            Constraint::VerticalPoints(p, q) => self.plumb.same(p, q),
            Constraint::Horizontal(l) => {
                let (a, b) = ends(l);
                self.directions.same(Of(l), Level) || self.level.same(a, b)
            }
            Constraint::Vertical(l) => {
                let (a, b) = ends(l);
                self.directions.same(Of(l), Upright) || self.plumb.same(a, b)
            }
            Constraint::Parallel(a, b) => self.directions.same(Of(a), Of(b)),
            Constraint::Perpendicular(a, b) => {
                let (a, b) = (self.directions.find(Of(a)), self.directions.find(Of(b)));
                let mut pairs = self.square.clone();
                pairs.push((Level, Upright));
                pairs.into_iter().any(|(x, y)| {
                    let (x, y) = (self.directions.find(x), self.directions.find(y));
                    (x, y) == (a, b) || (y, x) == (a, b)
                })
            }
            Constraint::EqualLength(a, b) => self.lengths.same(a, b),
            Constraint::EqualRadius(a, b) => self.radii.same(a, b),
            _ => false,
        }
    }

    /// Whether `p` and `q` are said to be in one place: so, or level and
    /// one above the other.
    fn same_place(&mut self, p: PointRef, q: PointRef) -> bool {
        self.points.same(p, q) || (self.level.same(p, q) && self.plumb.same(p, q))
    }

    /// `c` is kept.
    fn join(&mut self, c: &Constraint) {
        use Direction::*;
        let ends = |l: EntityId| (PointRef::LineStart(l), PointRef::LineEnd(l));
        let mut together = |p: PointRef, q: PointRef| {
            self.points.join(p, q);
            self.level.join(p, q);
            self.plumb.join(p, q);
        };
        match *c {
            Constraint::Coincident(p, q) => together(p, q),
            Constraint::Concentric(a, b) => together(PointRef::Center(a), PointRef::Center(b)),
            Constraint::HorizontalPoints(p, q) => self.level.join(p, q),
            Constraint::VerticalPoints(p, q) => self.plumb.join(p, q),
            Constraint::Horizontal(l) => {
                self.directions.join(Of(l), Level);
                let (a, b) = ends(l);
                self.level.join(a, b);
            }
            Constraint::Vertical(l) => {
                self.directions.join(Of(l), Upright);
                let (a, b) = ends(l);
                self.plumb.join(a, b);
            }
            Constraint::Parallel(a, b) => self.directions.join(Of(a), Of(b)),
            Constraint::Perpendicular(a, b) => self.square.push((Of(a), Of(b))),
            Constraint::EqualLength(a, b) => self.lengths.join(a, b),
            Constraint::EqualRadius(a, b) => self.radii.join(a, b),
            _ => {}
        }
    }
}

/// Classes of things joined two at a time (a union–find).
pub(crate) struct Classes<T> {
    parent: std::collections::HashMap<T, T>,
}

impl<T> Default for Classes<T> {
    fn default() -> Self {
        Self {
            parent: std::collections::HashMap::new(),
        }
    }
}

impl<T: Copy + Eq + std::hash::Hash> Classes<T> {
    pub(crate) fn find(&mut self, x: T) -> T {
        let mut root = x;
        while let Some(&up) = self.parent.get(&root) {
            if up == root {
                break;
            }
            root = up;
        }
        // Each on the way straight to the root.
        let mut at = x;
        while at != root {
            let up = *self.parent.get(&at).unwrap_or(&root);
            self.parent.insert(at, root);
            at = up;
        }
        root
    }

    pub(crate) fn same(&mut self, a: T, b: T) -> bool {
        self.find(a) == self.find(b)
    }

    pub(crate) fn join(&mut self, a: T, b: T) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.parent.insert(a, b);
        }
    }
}

/// The order of kinds of relation, for candidates as confident as each other:
/// where things are before how they lie.
fn rank(c: &Constraint) -> u8 {
    match c {
        Constraint::Coincident(..) => 0,
        Constraint::Concentric(..) => 1,
        Constraint::Tangent { .. }
        | Constraint::CircleCircleTangent { .. }
        | Constraint::ArcArcTangent { .. } => 2,
        Constraint::PointOnLine { .. } | Constraint::PointOnCircle { .. } => 3,
        Constraint::Horizontal(_) | Constraint::Vertical(_) => 4,
        Constraint::Parallel(..) | Constraint::Perpendicular(..) => 5,
        Constraint::EqualLength(..) | Constraint::EqualRadius(..) => 6,
        Constraint::Midpoint { .. } | Constraint::Symmetric { .. } => 7,
        _ => 8,
    }
}

impl Sketch {
    /// The relations the drawing nearly has, as constraints to add (see
    /// [`crate::infer`]): to within `tolerances`, the most confident first,
    /// such that the sketch, all of them added at once, solves from where it
    /// stands and none of them repeats or contradicts the rest there. Nothing
    /// is added to the sketch.
    pub fn infer(&self, tolerances: Tolerances) -> Vec<Inference> {
        // What the sketch says (its own relations, active and required).
        let mut joined = Joined::default();
        for (index, c) in self.constraints.iter().enumerate() {
            let held = self.constraint_state(index) == ConstraintState::Active;
            if held && self.constraint_priority(index) == 0 {
                joined.join(c);
            }
        }
        let mut candidates = self.candidates(tolerances, &mut joined.points);
        candidates.sort_by(|a, b| {
            (b.confidence.total_cmp(&a.confidence))
                .then_with(|| rank(&a.constraint).cmp(&rank(&b.constraint)))
        });
        // What the sketch and those before say already goes, without asking
        // the sketch: of every two level lines, that they are parallel.
        let kept: Vec<Inference> = (candidates.into_iter())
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
    /// repeat and contradict nothing where the sketch is solved with them:
    /// the sketch is solved with them, and those the diagnosis names as
    /// redundant or conflicting there go (of each dependency it names the
    /// newest, which is the least confident); again, until it names none.
    /// And if the sketch does not solve with what is left from where it
    /// stands, which it does without them, the longest run of them from the
    /// first that it solves with is kept (and what the diagnosis names there
    /// goes too).
    fn settled_inferences(&self, mut kept: Vec<Inference>) -> Vec<Inference> {
        // (What geometry that is no number measures is nothing to propose.)
        kept.retain(|k| self.check_constraint(&k.constraint).is_ok());
        if kept.is_empty() {
            return kept;
        }
        let own = self.constraints.len();
        let with = |kept: &[Inference]| {
            let mut sk = self.clone();
            for k in kept {
                sk.add_constraint(k.constraint.clone());
            }
            sk
        };
        // Takes out what the diagnosis names where the sketch is solved with
        // `kept`; whether it solves with what is left.
        let named_out = |kept: &mut Vec<Inference>| {
            for _ in 0..8 {
                let mut solved = with(kept);
                let converged = solved.solve().converged;
                let d = solved.diagnose();
                let named: Vec<usize> = (d.redundant.iter().chain(&d.conflicting))
                    .filter(|&&c| c >= own)
                    .map(|&c| c - own)
                    .collect();
                if named.is_empty() {
                    return converged;
                }
                let mut index = 0;
                kept.retain(|_| {
                    index += 1;
                    !named.contains(&(index - 1))
                });
            }
            with(kept).solve().converged
        };
        if !named_out(&mut kept) && self.clone().solve().converged {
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
            named_out(&mut kept);
        }
        kept
    }

    /// Every relation the drawing has to within `tolerances`, with how near.
    ///
    /// How near two places or two sizes have to be goes with the size of the
    /// things they are of (a line's length, a circle's diameter), the smaller
    /// of the two: what is close for a part of a drawing is far for a detail
    /// of it. A point alone has no size: it takes that of the things the
    /// sketch puts in one place with it (`together`), the smallest, and if
    /// there are none, that of the drawing.
    fn candidates(
        &self,
        tolerances: Tolerances,
        together: &mut Classes<PointRef>,
    ) -> Vec<Inference> {
        let live = |id: &EntityId| !self.is_entity_removed(*id);
        let ids: Vec<EntityId> = (0..self.entities.len()).filter(live).collect();
        let mut spots: Vec<Spot> = Vec::new();
        let mut segments: Vec<Segment> = Vec::new();
        let mut rounds: Vec<Round> = Vec::new();
        // How far an ellipse reaches from its centre, for the size of the
        // drawing.
        let mut reaches: Vec<(DVec2, f64)> = Vec::new();
        // The axes of ellipses, hyperbolas and parabolas: from which of their
        // points to which, and which way.
        let mut axes: Vec<(PointRef, PointRef, DVec2)> = Vec::new();
        for &id in &ids {
            let p = self.entity_params(id);
            let spot = |point: PointRef, centre: bool, alone: bool, scale: f64| Spot {
                at: self.point_coords(point),
                point,
                of: id,
                centre,
                alone,
                scale,
            };
            match self.entities[id].kind {
                EntityKind::Point => {
                    spots.push(spot(PointRef::Point(id), false, true, f64::INFINITY))
                }
                EntityKind::Line => {
                    let (a, b) = (DVec2::new(p[0], p[1]), DVec2::new(p[2], p[3]));
                    let length = a.distance(b);
                    spots.push(spot(PointRef::LineStart(id), false, false, length));
                    spots.push(spot(PointRef::LineEnd(id), false, false, length));
                    segments.push(Segment { id, a, b });
                }
                EntityKind::Circle | EntityKind::Arc => {
                    let arc = self.entities[id].kind == EntityKind::Arc;
                    let diameter = 2.0 * p[2].abs();
                    spots.push(spot(PointRef::Center(id), true, false, diameter));
                    if arc {
                        spots.push(spot(PointRef::ArcStart(id), false, false, diameter));
                        spots.push(spot(PointRef::ArcEnd(id), false, false, diameter));
                    }
                    rounds.push(Round {
                        id,
                        centre: DVec2::new(p[0], p[1]),
                        r: p[2].abs(),
                        arc: arc.then(|| (p[3], p[4])),
                    });
                }
                EntityKind::Ellipse | EntityKind::EllipseArc => {
                    let axis = DVec2::new(p[2] - p[0], p[3] - p[1]);
                    let major = axis.length();
                    spots.push(spot(PointRef::Center(id), true, false, 2.0 * major));
                    spots.push(spot(PointRef::Focus(id), false, false, 2.0 * major));
                    axes.push((PointRef::Center(id), PointRef::MajorEnd(id), axis));
                    reaches.push((DVec2::new(p[0], p[1]), major));
                }
                // Its ends, as those of a line; a hyperbola's centre, as an
                // ellipse's; a parabola's vertex.
                EntityKind::HyperbolaArc | EntityKind::ParabolaArc => {
                    let ends = [PointRef::ArcStart(id), PointRef::ArcEnd(id)];
                    let [a, b] = ends.map(|end| self.point_coords(end));
                    let from = DVec2::new(p[0], p[1]);
                    let reach = from.distance(a).max(from.distance(b));
                    let size = a.distance(b);
                    for end in ends {
                        spots.push(spot(end, false, false, size));
                    }
                    let axis = DVec2::new(p[2] - p[0], p[3] - p[1]);
                    if self.entities[id].kind == EntityKind::HyperbolaArc {
                        let major = axis.length();
                        spots.push(spot(PointRef::Center(id), true, false, 2.0 * major));
                        axes.push((PointRef::Center(id), PointRef::MajorEnd(id), axis));
                    } else {
                        spots.push(spot(PointRef::Vertex(id), false, false, size));
                        axes.push((PointRef::Vertex(id), PointRef::Focus(id), axis));
                    }
                    spots.push(spot(PointRef::Focus(id), false, false, size));
                    reaches.push((from, reach));
                }
                // A point on a curve: alone, as far as its size goes.
                EntityKind::Contact => {
                    spots.push(spot(PointRef::OnCurve(id), false, true, f64::INFINITY))
                }
                // Its control points, and its ends where they are not its
                // first and last; the first and last legs of its control
                // polygon, which say how it leaves its ends, as lines. Of the
                // size of what its control points span.
                EntityKind::Spline => {
                    let count = (self.entities[id].spline.as_deref()).map_or(0, |s| s.count());
                    let control = |index| PointRef::Control { spline: id, index };
                    let at: Vec<DVec2> =
                        (0..count).map(|k| self.point_coords(control(k))).collect();
                    let low = at
                        .iter()
                        .fold(DVec2::splat(f64::INFINITY), |m, p| m.min(*p));
                    let high = at
                        .iter()
                        .fold(DVec2::splat(f64::NEG_INFINITY), |m, p| m.max(*p));
                    let extent = (high - low).length();
                    if count < 2 || !extent.is_finite() {
                        continue;
                    }
                    for k in 0..count {
                        spots.push(spot(control(k), false, false, extent));
                    }
                    let ends = [
                        (PointRef::SplineStart(id), at[0]),
                        (PointRef::SplineEnd(id), at[count - 1]),
                    ];
                    for (end, first) in ends {
                        if self.point_coords(end).distance(first) > 1e-9 * extent {
                            spots.push(spot(end, false, false, extent));
                        }
                    }
                    for (from, to) in [(0, 1), (count - 2, count - 1)] {
                        axes.push((control(from), control(to), at[to] - at[from]));
                    }
                    reaches.push(((low + high) / 2.0, extent / 2.0));
                }
                _ => {}
            }
        }
        // (Of a hundred rectangles in a row, each held by a point at its
        // corner, the drawing is four hundred long, and its hundredth is a
        // rectangle's width: every two points of corners next to each other
        // would be nearly in one place.)
        let mut sized: std::collections::HashMap<PointRef, f64> = std::collections::HashMap::new();
        for s in spots
            .iter()
            .filter(|s| s.scale.is_finite() && s.scale > 0.0)
        {
            let least = sized.entry(together.find(s.point)).or_insert(s.scale);
            *least = least.min(s.scale);
        }
        for s in spots.iter_mut().filter(|s| s.alone) {
            if let Some(&scale) = sized.get(&together.find(s.point)) {
                s.scale = scale;
            }
        }
        // The size of the drawing: the diagonal of the box about it.
        let mut low = DVec2::splat(f64::INFINITY);
        let mut high = DVec2::splat(f64::NEG_INFINITY);
        for s in &spots {
            low = low.min(s.at);
            high = high.max(s.at);
        }
        let reach = (rounds.iter().map(|r| (r.centre, r.r))).chain(reaches.iter().copied());
        for (centre, r) in reach {
            low = low.min(centre - r);
            high = high.max(centre + r);
        }
        let size = (high - low).length();
        if !size.is_finite() || size <= 0.0 {
            return Vec::new();
        }
        // How near, for things of the sizes `a` and `b`.
        let near = |a: f64, b: f64| tolerances.near(a, b, size);
        let angle = tolerances.angle_rad;
        let mut out = Vec::new();
        let mut offer = |constraint: Constraint, off: f64, within: f64| {
            if off <= within && within > 0.0 {
                out.push(Inference {
                    constraint,
                    confidence: 1.0 - off / within,
                });
            }
        };

        // Where points are.
        for (i, s) in spots.iter().enumerate() {
            for t in &spots[i + 1..] {
                if s.of == t.of {
                    continue;
                }
                let off = s.at.distance(t.at);
                let within = near(s.scale, t.scale);
                if s.centre && t.centre {
                    offer(Constraint::Concentric(s.of, t.of), off, within);
                } else {
                    offer(Constraint::Coincident(s.point, t.point), off, within);
                }
                if (s.alone || s.centre) && (t.alone || t.centre) && off > within {
                    let d = t.at - s.at;
                    let level = Constraint::HorizontalPoints(s.point, t.point);
                    offer(level, d.y.abs(), within);
                    let upright = Constraint::VerticalPoints(s.point, t.point);
                    offer(upright, d.x.abs(), within);
                }
            }
        }
        // How lines lie.
        let direction = |g: &Segment| (g.b - g.a).normalize_or_zero();
        let length = |g: &Segment| g.a.distance(g.b);
        for g in &segments {
            let d = direction(g);
            if d == DVec2::ZERO {
                continue;
            }
            offer(Constraint::Horizontal(g.id), d.y.abs().arc_sine(), angle);
            offer(Constraint::Vertical(g.id), d.x.abs().arc_sine(), angle);
        }
        // The axes of conics, as lines.
        for &(from, to, axis) in &axes {
            let d = axis.normalize_or_zero();
            if d == DVec2::ZERO {
                continue;
            }
            offer(
                Constraint::HorizontalPoints(from, to),
                d.y.abs().arc_sine(),
                angle,
            );
            offer(
                Constraint::VerticalPoints(from, to),
                d.x.abs().arc_sine(),
                angle,
            );
        }
        // Two lines: parallel or square where one of them is not level or
        // upright (which says it of the rest); of one length where they meet,
        // as the sides of a figure do (of every two lines, as many come out
        // of one length by chance as by design).
        let axial = |d: DVec2| d.x.abs().min(d.y.abs()).arc_sine() <= angle;
        for (i, g) in segments.iter().enumerate() {
            for h in &segments[i + 1..] {
                let (dg, dh) = (direction(g), direction(h));
                if dg == DVec2::ZERO || dh == DVec2::ZERO {
                    continue;
                }
                if !(axial(dg) && axial(dh)) {
                    let sine = dg.perp_dot(dh).abs().min(1.0);
                    offer(Constraint::Parallel(g.id, h.id), sine.arc_sine(), angle);
                    let cosine = dg.dot(dh).abs().min(1.0);
                    offer(
                        Constraint::Perpendicular(g.id, h.id),
                        cosine.arc_sine(),
                        angle,
                    );
                }
                let (lg, lh) = (length(g), length(h));
                let within = near(lg, lh);
                let meet = [g.a, g.b]
                    .iter()
                    .any(|p| [h.a, h.b].iter().any(|q| p.distance(*q) <= within));
                if meet {
                    offer(Constraint::EqualLength(g.id, h.id), (lg - lh).abs(), within);
                }
            }
        }
        // Circles, with each other and with lines.
        for (i, c) in rounds.iter().enumerate() {
            for e in &rounds[i + 1..] {
                let within = near(2.0 * c.r, 2.0 * e.r);
                offer(
                    Constraint::EqualRadius(c.id, e.id),
                    (c.r - e.r).abs(),
                    within,
                );
                let d = c.centre.distance(e.centre);
                if d <= within {
                    continue;
                }
                let toward = (e.centre - c.centre) / d;
                let heading = |v: DVec2| v.y.arc_tangent2(v.x);
                // Where they would touch, on each: outside each other, on the
                // sides that face; one inside the other, on the side of the
                // smaller one's centre, away from the bigger one's.
                let facing = c.spans(heading(toward)) && e.spans(heading(-toward));
                let inward = if c.r >= e.r { toward } else { -toward };
                let nested = c.spans(heading(inward)) && e.spans(heading(inward));
                let tangent = |external: bool| {
                    if c.arc.is_none() && e.arc.is_none() {
                        Constraint::CircleCircleTangent {
                            c1: c.id,
                            c2: e.id,
                            external,
                        }
                    } else {
                        Constraint::ArcArcTangent {
                            a1: c.id,
                            a2: e.id,
                            external,
                        }
                    }
                };
                if facing {
                    offer(tangent(true), (d - (c.r + e.r)).abs(), within);
                }
                if nested {
                    offer(tangent(false), (d - (c.r - e.r).abs()).abs(), within);
                }
            }
            for g in &segments {
                let along = g.b - g.a;
                let length2 = along.length_squared();
                if length2 == 0.0 {
                    continue;
                }
                // On the line, or where it goes on, as far again as it is
                // long (a line drawn up to a circle it is to touch).
                let t = (c.centre - g.a).dot(along) / length2;
                if !(-1.0..=2.0).contains(&t) {
                    continue;
                }
                let foot = g.a + t * along;
                let to_foot = foot - c.centre;
                if !c.spans(to_foot.y.arc_tangent2(to_foot.x)) {
                    continue;
                }
                let touching = Constraint::Tangent {
                    circle: c.id,
                    line: g.id,
                };
                let within = near(2.0 * c.r, length2.sqrt());
                offer(touching, (to_foot.length() - c.r).abs(), within);
            }
        }
        // Points on lines (at the middle, where that is near enough: it says
        // more) and on circles.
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
                let on_it = t > inside && t < 1.0 - inside;
                // A control point of a spline also where the line goes on,
                // as far again as it is long: the spline leaving the line the
                // way it runs. (Not at an end: that is a coincidence.)
                let beyond = matches!(s.point, PointRef::Control { .. })
                    && (-1.0..=2.0).contains(&t)
                    && s.at.distance(g.a) > within
                    && s.at.distance(g.b) > within;
                if !(on_it || beyond) {
                    continue;
                }
                let to_middle = s.at.distance((g.a + g.b) / 2.0);
                if on_it && to_middle <= within {
                    let middle = Constraint::Midpoint {
                        point: s.point,
                        line: g.id,
                    };
                    offer(middle, to_middle, within);
                } else {
                    let on = Constraint::PointOnLine {
                        point: s.point,
                        line: g.id,
                    };
                    offer(on, (s.at - g.a).perp_dot(along).abs() / length, within);
                }
            }
            for c in &rounds {
                if s.of == c.id || s.centre {
                    continue;
                }
                let from = s.at - c.centre;
                if !c.spans(from.y.arc_tangent2(from.x)) {
                    continue;
                }
                let on = Constraint::PointOnCircle {
                    point: s.point,
                    circle: c.id,
                };
                let within = near(s.scale, 2.0 * c.r);
                offer(on, (from.length() - c.r).abs(), within);
            }
        }
        // Points mirrored in an axis, a line drawn as construction (a centre
        // line): two points of two entities of one kind and size, alike (two
        // centres, two ends, two points alone), each where the axis would
        // mirror the other. How far the mirror of the one is from the other
        // is how far off. (In any line, rows of like features drawn evenly
        // are mirrored by chance in their own sides: a corpus roughened by a
        // thousandth of each entity gave back 86 relations in 100 rather than
        // 97, every chance symmetry fighting the rest.) The axes are looked
        // up by their direction, which is square to the way from the one to
        // the other.
        let half_turn = std::f64::consts::PI;
        let mut by_heading: Vec<(f64, usize)> = (segments.iter().enumerate())
            .filter(|(_, g)| direction(g) != DVec2::ZERO && self.is_construction(g.id))
            .map(|(k, g)| {
                let d = direction(g);
                (d.y.arc_tangent2(d.x).rem_euclid(half_turn), k)
            })
            .collect();
        by_heading.sort_by(|a, b| a.0.total_cmp(&b.0));
        let headings: Vec<f64> = by_heading.iter().map(|h| h.0).collect();
        let kind = |s: &Spot| self.entities[s.of].kind;
        for (i, s) in spots.iter().enumerate() {
            for t in &spots[i + 1..] {
                let end = |p: PointRef| matches!(p, PointRef::LineStart(_) | PointRef::LineEnd(_));
                let same_point = std::mem::discriminant(&s.point)
                    == std::mem::discriminant(&t.point)
                    || (end(s.point) && end(t.point));
                let alike = s.of != t.of
                    && s.centre == t.centre
                    && s.alone == t.alone
                    && kind(s) == kind(t)
                    && same_point;
                if !alike {
                    continue;
                }
                let within = near(s.scale, t.scale);
                let sized = s.scale.is_infinite() || (s.scale - t.scale).abs() <= within;
                let across = t.at - s.at;
                let apart = across.length();
                if !sized || apart <= within || within <= 0.0 {
                    continue;
                }
                let middle = (s.at + t.at) / 2.0;
                // The heading of the line they would be mirrored in, and how
                // far off it may be for the mirror to come within reach.
                let heading = (-across.x).arc_tangent2(across.y).rem_euclid(half_turn);
                let reach = (2.0 * within / apart).min(1.0).arc_sine();
                for k in around(&headings, heading, reach) {
                    let g = &segments[by_heading[k].1];
                    if g.id == s.of || g.id == t.of {
                        continue;
                    }
                    let d = direction(g);
                    let normal = d.perp();
                    let mirrored = s.at - 2.0 * (s.at - g.a).dot(normal) * normal;
                    let symmetric = Constraint::Symmetric {
                        p1: s.point,
                        p2: t.point,
                        line: g.id,
                    };
                    if (middle - g.a).perp_dot(d).abs() <= within {
                        offer(symmetric, mirrored.distance(t.at), within);
                    }
                }
            }
        }
        out
    }
}

/// The places in `headings` (sorted, from 0 up to a half turn, which is 0
/// again) within `reach` of `heading`.
fn around(headings: &[f64], heading: f64, reach: f64) -> Vec<usize> {
    let half_turn = std::f64::consts::PI;
    let between = |from: f64, to: f64| {
        let start = headings.partition_point(|&h| h < from);
        let end = headings.partition_point(|&h| h <= to);
        start..end.max(start)
    };
    let mut out: Vec<usize> = between(heading - reach, heading + reach).collect();
    if heading - reach < 0.0 {
        out.extend(between(heading - reach + half_turn, half_turn));
    }
    if heading + reach >= half_turn {
        out.extend(between(0.0, heading + reach - half_turn));
    }
    out.sort_unstable();
    out.dedup();
    out
}
