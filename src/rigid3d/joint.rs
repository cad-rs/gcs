//! Joints: how one body can still move against another.
//!
//! A joint is stated between two coordinate systems, a [`Frame`] on either
//! body, and is what is left free between them ([`Joint`]). Where it is
//! stands in its [`Coordinate`]s, which can be read
//! ([`super::ConstraintSystem::joint_coordinate`]) and driven
//! ([`super::ConstraintKind::Drive`]).
//!
//! The Z axes of the two run the **same way** in every joint that has an axis
//! or a plane. A condition that two directions are parallel, the vanishing of
//! the sine between them, is met by opposite ones as well, and a solve ends up
//! there from about a third of all starts. The rotation that takes the one
//! direction to the other is nothing only where they are the same and a half
//! turn where they are opposite, so that is what is made to vanish here.
//!
//! Angles are read modulo a whole turn and driven the short way round: there
//! is no angle at which a drive turns back.

use crate::portable::Portable;
use std::f64::consts::{PI, TAU};

use glam::{DQuat, DVec3};

use super::constraint::ComponentId;
use super::solver::{across, log_step, rotation_vector, turns, ResidualJacobian};
use super::Point3;
use crate::limits::Range;

/// A coordinate system on a body: where its origin is, and how it is turned,
/// both against the body's own.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    /// Where its origin is.
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
    pub origin: Point3,
    /// How it is turned.
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 4]"))]
    pub rotation: DQuat,
}

impl Frame {
    /// The frame as it is on a body `by` times as large (see
    /// [`crate::rigid3d::ConstraintSystem::set_component_scale`]): its origin
    /// `by` times as far from the body's, turned as it is.
    pub fn scaled(self, by: f64) -> Frame {
        Frame {
            origin: self.origin * by,
            rotation: self.rotation,
        }
    }

    /// The frame at `origin` turned by `rotation`.
    pub fn new(origin: Point3, rotation: DQuat) -> Self {
        Self { origin, rotation }
    }

    /// The frame at `origin` with its Z axis along `z` and its X axis as near
    /// to `x` as that leaves it; along some direction across `z` when `x` says
    /// nothing. `z` need not be a unit vector.
    pub fn from_axes(origin: Point3, z: DVec3, x: DVec3) -> Self {
        let z = z.normalize_or(DVec3::Z);
        let x = (x - z * x.dot(z)).try_normalize();
        let x = x.unwrap_or_else(|| z.any_orthonormal_vector());
        let axes = glam::DMat3::from_cols(x, z.cross(x), z);
        Self::new(origin, DQuat::from_mat3(&axes))
    }

    pub(crate) fn is_finite(&self) -> bool {
        self.origin.is_finite() && self.rotation.is_finite()
    }
}

/// What a joint leaves free between two frames, the second of them moving
/// against the first.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Joint {
    /// A turn about the Z axis they share: a hinge.
    Revolute,
    /// A slide along it, without a turn.
    Prismatic,
    /// Both: a shaft in a bore.
    Cylindrical,
    /// Any turn about the origin they share.
    Ball,
    /// A slide in the XY plane they share, and a turn in it: a face on a face.
    Planar,
    /// A turn about Z of the first frame and one about X of the second, which
    /// stay at right angles where the origins meet: the arms of the cross in a
    /// Hooke joint, each across the shaft it is on.
    Universal,
    /// A turn about the Z axis they share that goes with a slide along it,
    /// `pitch` for a whole turn: positive for a right-handed screw.
    Screw {
        /// How far it slides for a whole turn.
        pitch: f64,
    },
}

/// Where a joint is: one number for each way it can move.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Coordinate {
    /// The turn about Z of the first frame, in radians and between −π and π:
    /// of all joints but the prismatic and the ball joint.
    Angle,
    /// The turn about X of the second frame, after that one: of a universal
    /// joint.
    Bend,
    /// How far the second origin is from the first along X of the first frame:
    /// of a planar joint.
    X,
    /// The same along Y.
    Y,
    /// The same along Z: of a prismatic, a cylindrical and a screw joint.
    Z,
    /// How far the Z axis of the second frame is tilted from that of the
    /// first, in radians, from nothing to a half turn: of a ball joint, for a
    /// limit that keeps it in a cone about the first Z axis (`Limit` with
    /// `max` the cone's half angle), or a drive. It does not go round: at
    /// nothing, the tip of the cone, it has no slope, so a limit or a drive
    /// that ends there is held at a double root.
    Tilt,
}

impl Coordinate {
    /// Whether it is an angle that goes round, read a turn apart as the same.
    pub(crate) fn is_angle(self) -> bool {
        matches!(self, Coordinate::Angle | Coordinate::Bend)
    }

    /// Whether it is in radians.
    pub(crate) fn in_radians(self) -> bool {
        self.is_angle() || self == Coordinate::Tilt
    }

    /// How far the coordinate is from a value: for an angle the short way.
    pub(crate) fn from(self, value: f64, is: f64) -> f64 {
        if self.is_angle() {
            nearest(is - value, TAU)
        } else {
            is - value
        }
    }
}

/// `x` less the multiple of `period` that brings it nearest to nothing.
fn nearest(x: f64, period: f64) -> f64 {
    if period == 0.0 {
        x
    } else {
        x - period * (x / period).round()
    }
}

impl Joint {
    /// The coordinates it has, in the order a pose is made of them.
    pub fn coordinates(self) -> &'static [Coordinate] {
        use Coordinate::*;
        match self {
            Joint::Revolute => &[Angle],
            Joint::Prismatic => &[Z],
            Joint::Cylindrical | Joint::Screw { .. } => &[Angle, Z],
            Joint::Ball => &[],
            Joint::Planar => &[X, Y, Angle],
            Joint::Universal => &[Angle, Bend],
        }
    }

    /// Whether a drive or a limit can be of its coordinate `coordinate`: one
    /// of its [`Joint::coordinates`], or the tilt of a ball joint
    /// ([`Coordinate::Tilt`]), which no pose is made of but a cone limits.
    pub fn has_coordinate(self, coordinate: Coordinate) -> bool {
        self.coordinates().contains(&coordinate)
            || (self == Joint::Ball && coordinate == Coordinate::Tilt)
    }

    /// How many of the six freedoms between two bodies it takes.
    pub fn dof_removed(self) -> usize {
        match self {
            Joint::Revolute | Joint::Prismatic | Joint::Screw { .. } => 5,
            Joint::Cylindrical | Joint::Universal => 4,
            Joint::Ball | Joint::Planar => 3,
        }
    }

    pub(crate) fn is_finite(self) -> bool {
        match self {
            Joint::Screw { pitch } => pitch.is_finite(),
            _ => true,
        }
    }
}

/// The frames of a joint, and the bodies they are on.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Between {
    pub(crate) bodies: [ComponentId; 2],
    pub(crate) frames: [Frame; 2],
}

/// A number, and what it changes by with the translation and the rotation of
/// the two bodies.
#[derive(Clone, Copy)]
pub(crate) struct Moving {
    pub(crate) value: f64,
    by: [(DVec3, [f64; 3]); 2],
}

impl Moving {
    /// The derivative of something that is so much of `a` and so much of `b`,
    /// which comes to `value`.
    pub(crate) fn of(value: f64, a: (f64, Moving), b: (f64, Moving)) -> Self {
        let sum = |k: usize| {
            let ((p, a), (q, b)) = (a, b);
            let turn = std::array::from_fn(|j| p * a.by[k].1[j] + q * b.by[k].1[j]);
            (a.by[k].0 * p + b.by[k].0 * q, turn)
        };
        Self {
            value,
            by: [sum(0), sum(1)],
        }
    }

    /// The length of a vector across two axes. Of one that is nothing it is
    /// that along the first.
    pub(crate) fn size(x: Moving, y: Moving) -> Self {
        let size = x.value.hypotenuse(y.value);
        let (p, q) = if size > 0.0 {
            (x.value / size, y.value / size)
        } else {
            (1.0, 0.0)
        };
        Self::of(size, (p, x), (q, y))
    }

    /// What the two change by, multiplied out over every translation and
    /// rotation of those of the two bodies that are `free` and added up.
    pub(crate) fn inner(&self, other: &Moving, free: [bool; 2]) -> f64 {
        let by = |(t, r): &(DVec3, [f64; 3]), (u, s): &(DVec3, [f64; 3])| {
            t.dot(*u) + r.iter().zip(s).map(|(a, b)| a * b).sum::<f64>()
        };
        (0..2)
            .filter(|&k| free[k])
            .map(|k| by(&self.by[k], &other.by[k]))
            .sum()
    }

    /// The angle whose tangent is `s` over `c`.
    fn angle(s: Moving, c: Moving) -> Self {
        let square = s.value * s.value + c.value * c.value;
        // Turned by half a turn about an axis across, no angle is the one.
        let over = if square > 1.0e-24 { 1.0 / square } else { 0.0 };
        let value = s.value.arc_tangent2(c.value);
        Self::of(value, (c.value * over, s), (-s.value * over, c))
    }
}

/// The two frames of a joint, in the world.
pub(crate) struct Placed {
    rots: [DQuat; 2],
    /// From the origin of each body to that of its frame.
    arms: [DVec3; 2],
    /// From the first origin to the second.
    off: DVec3,
    /// The axes of either frame.
    axes: [[DVec3; 3]; 2],
    /// How each frame is turned.
    turned: [DQuat; 2],
}

impl Placed {
    /// The component of axis `k` of the second frame along axis `i` of the
    /// first.
    pub(crate) fn dot(&self, i: usize, k: usize) -> Moving {
        let (u, v) = (self.axes[0][i], self.axes[1][k]);
        let (value, by1, by2) = across(u, self.rots[0], v, self.rots[1]);
        Moving {
            value,
            by: [(DVec3::ZERO, by1), (DVec3::ZERO, by2)],
        }
    }

    /// How far the second origin is from the first along axis `i` of that.
    pub(crate) fn offset(&self, i: usize) -> Moving {
        let u = self.axes[0][i];
        // The first body turns the axis and moves the origin.
        let (turn, arm) = (turns(self.rots[0], u), turns(self.rots[0], self.arms[0]));
        let by1 = std::array::from_fn(|j| turn[j].dot(self.off) - u.dot(arm[j]));
        let by2 = turns(self.rots[1], self.arms[1]).map(|v| u.dot(v));
        Moving {
            value: u.dot(self.off),
            by: [(-u, by1), (u, by2)],
        }
    }

    /// The rotation that takes the one Z axis to the other, as its components
    /// along two directions across the first: `θ / sin θ` times those of the
    /// second axis.
    pub(crate) fn aligned(&self) -> [Moving; 2] {
        let (x, y, c) = (self.dot(0, 2), self.dot(1, 2), self.dot(2, 2));
        let s = x.value.hypotenuse(y.value);
        if s < OPPOSITE && c.value < 0.0 {
            // Any way round is the shortest: about Y.
            let still = Moving::of(0.0, (0.0, y), (0.0, y));
            return [Moving::of(PI, (-1.0, x), (0.0, x)), still];
        }
        let angle = s.arc_tangent2(c.value);
        let (by, slope) = if angle < 1.0e-3 {
            let square = angle * angle;
            (1.0 + square / 6.0, -(1.0 / 3.0 + 2.0 * square / 15.0))
        } else {
            (angle / s, -(s - angle * c.value) / (s * s * s))
        };
        [x, y].map(|of| Moving::of(by * of.value, (by, of), (slope * of.value, c)))
    }

    /// The angle between the two Z axes, up to a half turn.
    pub(crate) fn angle_between(&self) -> Moving {
        let [x, y] = self.aligned();
        Moving::size(x, y)
    }

    fn coordinate(&self, coordinate: Coordinate) -> Moving {
        match coordinate {
            // The twist about Z that is left when the swing of the Z axis is
            // taken out.
            Coordinate::Angle => {
                let (a, b) = (self.dot(1, 0), self.dot(0, 1));
                let s = Moving::of(a.value - b.value, (1.0, a), (-1.0, b));
                let (a, b) = (self.dot(0, 0), self.dot(1, 1));
                let c = Moving::of(a.value + b.value, (1.0, a), (1.0, b));
                Moving::angle(s, c)
            }
            Coordinate::Bend => Moving::angle(self.dot(2, 1), self.dot(2, 2)),
            Coordinate::Tilt => self.angle_between(),
            Coordinate::X => self.offset(0),
            Coordinate::Y => self.offset(1),
            Coordinate::Z => self.offset(2),
        }
    }
}

/// The sine between two opposite directions below which they are exactly that:
/// which way round to turn is a rounding's to say.
const OPPOSITE: f64 = 1.0e-7;

/// Two coordinates that go together: the second is `ratio` times the first, and
/// `phase`, give or take a whole number of times `period`.
///
/// An angle is read within a turn, and a turn more of the one is some part of a
/// turn of the other: which tooth is in which gap is not in the poses. So it is
/// taken from where a solve starts, the mesh that is nearest there, and the
/// angles are followed from one evaluation to the next, the short way
/// ([`Engaged`]). A solve takes steps short enough for that ([`FOLLOWED`]).
#[derive(Debug, Clone, Copy)]
pub(crate) struct Couple {
    pub(crate) one: (Between, Coordinate),
    pub(crate) two: (Between, Coordinate),
    pub(crate) ratio: f64,
    pub(crate) phase: f64,
    pub(crate) period: f64,
}

/// How far one step of a solve may turn a body that is geared to another about
/// each of its axes. Two bodies that turn against each other by that much about
/// all three have turned by less than a half turn.
pub(crate) const FOLLOWED: f64 = 0.5;

/// Where the two coordinates of a [`Couple`] were last, and how many periods
/// they are apart.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Engaged {
    at: [f64; 2],
    periods: f64,
}

impl Couple {
    /// The equation that they go together. `engaged` is what it was the last
    /// time, nothing the first.
    pub(crate) fn hold(
        &self,
        engaged: &mut Option<Engaged>,
        positions: &[DVec3],
        rots: &[DQuat],
        out: &mut ResidualJacobian,
    ) {
        out.clear(1, positions.len());
        let both = [self.one, self.two];
        let read = both.map(|(of, what)| of.placed(positions, rots).coordinate(what));
        let mut at = read.map(|is| is.value);
        if let Some(last) = engaged {
            for ((at, was), (_, what)) in at.iter_mut().zip(last.at).zip(both) {
                *at = was + what.from(was, *at);
            }
        }
        let off = at[1] - self.ratio * at[0] - self.phase;
        let periods = match engaged {
            Some(last) => last.periods,
            None if self.period == 0.0 => 0.0,
            None => (off / self.period).round(),
        };
        *engaged = Some(Engaged { at, periods });
        for ((of, _), (is, by)) in both
            .into_iter()
            .zip(read.into_iter().zip([-self.ratio, 1.0]))
        {
            of.add(0, is, by, out);
        }
        out.r[0] = off - periods * self.period;
    }
}

impl Between {
    pub(crate) fn placed(&self, positions: &[DVec3], rots: &[DQuat]) -> Placed {
        let each = |k: usize| {
            let (body, frame) = (self.bodies[k], &self.frames[k]);
            let turned = rots[body] * frame.rotation.normalize();
            let arm = rots[body] * frame.origin;
            (rots[body], arm, positions[body] + arm, turned)
        };
        let ((r1, arm1, at1, turned1), (r2, arm2, at2, turned2)) = (each(0), each(1));
        Placed {
            rots: [r1, r2],
            arms: [arm1, arm2],
            off: at2 - at1,
            axes: [turned1, turned2].map(|q| DVec3::AXES.map(|axis| q * axis)),
            turned: [turned1, turned2],
        }
    }

    /// What a coordinate is at these poses.
    pub(crate) fn coordinate(
        &self,
        coordinate: Coordinate,
        positions: &[DVec3],
        rots: &[DQuat],
    ) -> f64 {
        self.placed(positions, rots).coordinate(coordinate).value
    }

    /// The equation that a coordinate has a value.
    pub(crate) fn drive(
        &self,
        coordinate: Coordinate,
        value: f64,
        positions: &[DVec3],
        rots: &[DQuat],
        out: &mut ResidualJacobian,
    ) {
        out.clear(1, positions.len());
        let mut is = self.placed(positions, rots).coordinate(coordinate);
        is.value = coordinate.from(value, is.value);
        self.push(0, is, out);
        // Between two frames on one body it is what it is.
        if self.bodies[0] == self.bodies[1] {
            out.j[0].fill(0.0);
        }
    }

    /// The equation that a coordinate is at the end of `range` that it is past;
    /// nothing while it is inside.
    pub(crate) fn keep(
        &self,
        coordinate: Coordinate,
        range: &Range,
        positions: &[DVec3],
        rots: &[DQuat],
        out: &mut ResidualJacobian,
    ) {
        let is = self.coordinate(coordinate, positions, rots);
        match range.passed(is, coordinate.is_angle()) {
            Some(end) => self.drive(coordinate, end, positions, rots, out),
            None => out.clear(1, positions.len()),
        }
    }

    /// The equations of a joint.
    pub(crate) fn hold(
        &self,
        joint: Joint,
        positions: &[DVec3],
        rots: &[DQuat],
        out: &mut ResidualJacobian,
    ) {
        out.clear(joint.dof_removed(), positions.len());
        let placed = self.placed(positions, rots);
        let rows: Vec<Moving> = match joint {
            Joint::Revolute => [0, 1, 2]
                .map(|i| placed.offset(i))
                .into_iter()
                .chain(placed.aligned())
                .collect(),
            Joint::Cylindrical => [0, 1]
                .map(|i| placed.offset(i))
                .into_iter()
                .chain(placed.aligned())
                .collect(),
            Joint::Prismatic => {
                self.turned_alike(&placed, out);
                vec![placed.offset(0), placed.offset(1)]
            }
            Joint::Ball => [0, 1, 2].map(|i| placed.offset(i)).to_vec(),
            Joint::Planar => std::iter::once(placed.offset(2))
                .chain(placed.aligned())
                .collect(),
            Joint::Universal => [0, 1, 2]
                .map(|i| placed.offset(i))
                .into_iter()
                .chain([placed.dot(2, 0)])
                .collect(),
            Joint::Screw { pitch } => {
                // Any whole number of turns is on the same thread.
                let (z, angle) = (placed.offset(2), placed.coordinate(Coordinate::Angle));
                let lead = pitch / TAU;
                let off = nearest(z.value - lead * angle.value, pitch.abs());
                [placed.offset(0), placed.offset(1)]
                    .into_iter()
                    .chain(placed.aligned())
                    .chain([Moving::of(off, (1.0, z), (-lead, angle))])
                    .collect()
            }
        };
        for (row, moving) in rows.into_iter().enumerate() {
            self.push(row, moving, out);
        }
    }

    /// Rows 2 to 4: the second frame is turned as the first.
    fn turned_alike(&self, placed: &Placed, out: &mut ResidualJacobian) {
        let first = 2;
        // r = log(q1⁻¹ q2) = log(E). Turning the second body by δ2 gives
        // E·exp(F2⁻¹ δ2), and the first by δ1 exp(−F1⁻¹ δ1)·E, which is
        // E·exp(−E⁻¹ F1⁻¹ δ1).
        let error = placed.turned[0].inverse() * placed.turned[1];
        let r = rotation_vector(error);
        r.write_to_slice(&mut out.r[first..]);
        let (one, two) = (
            error.inverse() * self.frames[0].rotation.normalize().inverse(),
            self.frames[1].rotation.normalize().inverse(),
        );
        let by1 = DVec3::AXES.map(|axis| log_step(r, -(one * axis)));
        let by2 = DVec3::AXES.map(|axis| log_step(r, two * axis));
        for k in 0..3 {
            let [a, b] = self.bodies;
            out.add(first + k, a, DVec3::ZERO, by1.map(|v| v[k]));
            out.add(first + k, b, DVec3::ZERO, by2.map(|v| v[k]));
        }
    }

    pub(crate) fn push(&self, row: usize, moving: Moving, out: &mut ResidualJacobian) {
        out.r[row] = moving.value;
        self.add(row, moving, 1.0, out);
    }

    /// Adds `by` times what `moving` changes by.
    fn add(&self, row: usize, moving: Moving, by: f64, out: &mut ResidualJacobian) {
        for (body, (translation, rotation)) in self.bodies.into_iter().zip(moving.by) {
            out.add(row, body, translation * by, rotation.map(|v| v * by));
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::super::solver::apply_parameter_delta;
    use super::*;
    use crate::numerics::uniform;

    const JOINTS: [Joint; 7] = [
        Joint::Revolute,
        Joint::Prismatic,
        Joint::Cylindrical,
        Joint::Ball,
        Joint::Planar,
        Joint::Universal,
        Joint::Screw { pitch: -1.7 },
    ];

    /// Poses of two bodies and a frame on each, at random.
    fn fixture(seed: u64) -> (Between, Vec<DVec3>, Vec<DQuat>) {
        let mut next = uniform(seed);
        let mut vec = |by: f64| DVec3::from_array(std::array::from_fn(|_| (next() - 0.5) * by));
        let mut frame = || Frame::new(vec(3.0), DQuat::from_scaled_axis(vec(4.0)));
        let frames = [frame(), frame()];
        let positions = vec![vec(4.0), vec(4.0)];
        let rots = vec![
            DQuat::from_scaled_axis(vec(4.0)),
            DQuat::from_scaled_axis(vec(4.0)),
        ];
        let between = Between {
            bodies: [0, 1],
            frames,
        };
        (between, positions, rots)
    }

    pub(crate) fn check(
        what: &str,
        rows: impl Fn(&[DVec3], &[DQuat], &mut ResidualJacobian),
        positions: &[DVec3],
        rots: &[DQuat],
    ) {
        let mut at = ResidualJacobian::default();
        rows(positions, rots, &mut at);
        let h = 1.0e-6;
        for column in 0..6 * positions.len() {
            let moved = |by: f64| {
                let (mut positions, mut rots) = (positions.to_vec(), rots.to_vec());
                apply_parameter_delta(&mut positions, &mut rots, column, by);
                let mut out = ResidualJacobian::default();
                rows(&positions, &rots, &mut out);
                out.r
            };
            for (row, (up, down)) in moved(h).into_iter().zip(moved(-h)).enumerate() {
                let (fd, is) = ((up - down) / (2.0 * h), at.j[row][column]);
                assert!((fd - is).abs() < 1e-6, "{what} {row} {column}: {is}, {fd}");
            }
        }
    }

    #[test]
    fn the_derivatives_of_a_joint_are_those_of_its_equations() {
        for seed in 0..20 {
            let (between, positions, rots) = fixture(seed);
            for joint in JOINTS {
                let rows = |p: &[DVec3], q: &[DQuat], out: &mut ResidualJacobian| {
                    between.hold(joint, p, q, out);
                };
                check(&format!("{joint:?}, {seed}"), rows, &positions, &rots);
                // And where it holds, as far as that is said here: the axes
                // together, the one frame on the other.
                let (frames, mut positions, mut rots) =
                    (between.frames, positions.clone(), rots.clone());
                let turned = rots[0] * frames[0].rotation * DQuat::from_rotation_z(0.4);
                rots[1] = turned * frames[1].rotation.inverse();
                positions[1] =
                    positions[0] + rots[0] * frames[0].origin - rots[1] * frames[1].origin;
                check(&format!("{joint:?}, {seed}, held"), rows, &positions, &rots);
                let mut out = ResidualJacobian::default();
                rows(&positions, &rots, &mut out);
                if !matches!(joint, Joint::Prismatic | Joint::Screw { .. }) {
                    assert!(
                        out.r.iter().all(|r| r.abs() < 1e-14),
                        "{joint:?}: {:?}",
                        out.r
                    );
                }
            }
            use Coordinate::*;
            for coordinate in [Angle, Bend, X, Y, Z] {
                let rows = |p: &[DVec3], q: &[DQuat], out: &mut ResidualJacobian| {
                    between.drive(coordinate, 0.3, p, q, out);
                };
                check(&format!("{coordinate:?}, {seed}"), rows, &positions, &rots);
            }
        }
    }

    /// The residual of two axes is the angle between them, all the way to
    /// where they are opposite, and falls off from there.
    #[test]
    fn axes_that_run_opposite_ways_are_a_half_turn_apart() {
        let frames = [Frame::new(DVec3::ZERO, DQuat::IDENTITY); 2];
        let between = Between {
            bodies: [0, 1],
            frames,
        };
        let positions = [DVec3::ZERO; 2];
        for (angle, close) in [
            (1e-9, 1e-15),
            (5e-4, 1e-13),
            (2e-3, 1e-13),
            (1.0, 1e-14),
            (3.1, 1e-13),
            (PI, 1e-14),
        ] {
            for about in [DVec3::X, DVec3::new(0.6, -0.8, 0.0)] {
                let rots = [DQuat::IDENTITY, DQuat::from_axis_angle(about, angle)];
                let mut out = ResidualJacobian::default();
                between.hold(Joint::Planar, &positions, &rots, &mut out);
                let size = out.r[1].hypotenuse(out.r[2]);
                assert!((size - angle).abs() < close, "{angle}: {size}");
                assert!(out.j.iter().flatten().all(|v| v.is_finite()));
                // Turned back a little it is that much less.
                let way = DVec3::new(out.j[1][9], out.j[1][10], out.j[1][11]) * out.r[1]
                    + DVec3::new(out.j[2][9], out.j[2][10], out.j[2][11]) * out.r[2];
                assert!((way.length() / size - 1.0).abs() < 1e-6, "{angle}: {way}");
            }
        }
    }

    /// The coordinates are those a pose is made of.
    #[test]
    fn coordinates_are_what_the_second_frame_is_moved_by() {
        use Coordinate::*;
        for seed in 0..10 {
            let (between, mut positions, mut rots) = fixture(seed);
            let [f1, f2] = between.frames;
            let place = |positions: &mut [DVec3], rots: &mut [DQuat], off: DVec3, turn: DQuat| {
                let first = rots[0] * f1.rotation;
                rots[1] = first * turn * f2.rotation.inverse();
                positions[1] =
                    positions[0] + rots[0] * f1.origin + first * off - rots[1] * f2.origin;
            };
            for (angle, bend) in [
                (0.3, 0.0),
                (-2.9, 0.0),
                (3.1, 0.0),
                (1.2, -0.7),
                (-2.0, 1.3),
            ] {
                let off = DVec3::new(0.5, -1.5, 2.5);
                let turn = DQuat::from_rotation_z(angle) * DQuat::from_rotation_x(bend);
                place(&mut positions, &mut rots, off, turn);
                for (coordinate, want) in
                    [(Angle, angle), (Bend, bend), (X, 0.5), (Y, -1.5), (Z, 2.5)]
                {
                    let is = between.coordinate(coordinate, &positions, &rots);
                    assert!((is - want).abs() < 1e-13, "{coordinate:?}: {is} not {want}");
                }
            }
            // A screw holds on its thread, at any turn.
            for turns in [-1.3, 0.0, 0.2, 2.6] {
                let pitch = 0.8;
                let off = DVec3::Z * (pitch * turns);
                place(
                    &mut positions,
                    &mut rots,
                    off,
                    DQuat::from_rotation_z(TAU * turns),
                );
                let mut out = ResidualJacobian::default();
                between.hold(Joint::Screw { pitch }, &positions, &rots, &mut out);
                assert!(
                    out.r.iter().all(|r| r.abs() < 1e-13),
                    "{turns}: {:?}",
                    out.r
                );
            }
        }
    }

    /// What is between two frames of one body does not change as it moves.
    #[test]
    fn a_joint_of_a_body_with_itself_is_still() {
        let (between, positions, rots) = fixture(4);
        let own = Between {
            bodies: [0, 0],
            ..between
        };
        let [frame1, frame2] = own.frames;
        for joint in JOINTS {
            let kind = super::super::ConstraintKind::Joint {
                body1: 0,
                frame1,
                body2: 0,
                frame2,
                joint,
            };
            let mut out = ResidualJacobian::default();
            super::super::ConstraintSolver::evaluate(&kind, &positions[..1], &rots[..1], &mut out);
            assert!(out.r.iter().any(|r| r.abs() > 0.1), "{joint:?}");
            assert!(out.j.iter().flatten().all(|v| *v == 0.0), "{joint:?}");
        }
        let mut out = ResidualJacobian::default();
        own.drive(
            Coordinate::Angle,
            0.3,
            &positions[..1],
            &rots[..1],
            &mut out,
        );
        assert!(out.j[0].iter().all(|v| *v == 0.0));
    }

    /// A quaternion of any length is a rotation.
    #[test]
    fn the_rotation_of_a_frame_is_read_at_any_length() {
        let (between, positions, rots) = fixture(6);
        let mut long = between;
        for (frame, by) in long.frames.iter_mut().zip([2.0, -0.3]) {
            frame.rotation = frame.rotation * by;
        }
        for joint in JOINTS {
            let [a, b] = [between, long].map(|between| {
                let mut out = ResidualJacobian::default();
                between.hold(joint, &positions, &rots, &mut out);
                out
            });
            let pairs =
                (a.r.iter().zip(&b.r)).chain(a.j.iter().flatten().zip(b.j.iter().flatten()));
            for (a, b) in pairs {
                assert!((a - b).abs() < 1e-13, "{joint:?}: {a}, {b}");
            }
        }
    }

    #[test]
    fn a_frame_is_made_of_its_axes() {
        let origin = DVec3::new(1.0, 2.0, 3.0);
        for (z, x) in [
            (DVec3::new(0.0, 0.0, 2.0), DVec3::new(3.0, 0.0, 5.0)),
            (DVec3::new(1.0, 2.0, -2.0), DVec3::X),
            (DVec3::new(1.0, 2.0, -2.0), DVec3::new(-1.0, -2.0, 2.0)),
        ] {
            let f = Frame::from_axes(origin, z, x);
            assert_eq!(f.origin, origin);
            assert!((f.rotation * DVec3::Z - z.normalize()).length() < 1e-15);
            assert!((f.rotation * DVec3::X).dot(x) >= -1e-12, "{f:?}");
            assert!(((f.rotation * DVec3::Y).dot(x)).abs() < 1e-12, "{f:?}");
        }
    }
}
