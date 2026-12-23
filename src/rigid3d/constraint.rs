//! Constraint definitions for the rigid-pose solver family.

use crate::portable::Portable;
use std::f64::consts::TAU;

use glam::{DQuat, DVec3};

use super::joint::{Between, Coordinate, Couple, Frame, Joint};
use super::mate::{Face, Mated, Relation};
use super::mirror::Mirrored;
use super::Point3;
use crate::edit::ConstraintState;
use crate::limits::Range;
use crate::names::{NameError, Names};

/// Unique identifier for a component in the assembly.
pub type ComponentId = usize;

/// The kind of a constraint, without its data: the tag of a
/// [`ConstraintKind`]. Every kind has solver equations — placeholder kinds
/// without equations are deliberately not modeled (a host implements them
/// as combinations of these, or waits until they get real equations).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ConstraintType {
    /// Fix component in place (3 DOF removed, 6 with an orientation)
    Fixed,
    /// Coincident points (3 DOF removed)
    Coincident,
    /// Distance between points (1 DOF removed)
    Distance,
    /// Angle between vectors (1 DOF removed)
    Angle,
    /// Parallel vectors (2 DOF removed)
    Parallel,
    /// Perpendicular vectors (1 DOF removed)
    Perpendicular,
    /// Concentric axes: two body axes collinear (4 DOF removed)
    Concentric,
    /// A point lies on a plane (1 DOF removed)
    PointOnPlane,
    /// Lock the relative pose of two bodies (6 DOF removed)
    Lock,
    /// A joint between two frames ([`Joint::dof_removed`])
    Joint,
    /// The value of a coordinate of a joint (1 DOF removed)
    Drive,
    /// Two angles that go together by their teeth (1 DOF removed)
    Gear,
    /// An angle and a slide that go together (1 DOF removed)
    Rack,
    /// The range a coordinate of a joint stays in (none removed)
    Limit,
    /// A relation between two faces (one to four DOF removed)
    Mate,
    /// Two faces mirror images of each other in a plane (three or four DOF
    /// removed)
    Symmetric,
    /// Two coordinates of joints that go together by a ratio (1 DOF removed)
    Coupling,
    /// A roller or an edge on a curve of another body (1 DOF removed)
    Cam,
    /// A point along a curve of another body (2 DOF removed)
    Path,
}

/// What a constraint asks for, with exactly the data that takes.
///
/// Points and directions are in the local frame of the body they belong to;
/// the solver carries them to world space with the body's pose. Directions
/// need not be unit length: they are normalized where they are used.
// Each variant's documentation says what its fields are, which a line on
// each field would only say again.
#[allow(missing_docs)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ConstraintKind {
    /// The body's origin is at `position`, and, when `orientation` is
    /// given, the body is turned to it. With an orientation the body is
    /// pinned in full and the solver treats it as ground.
    Fixed {
        body: ComponentId,
        /// World position of the body origin.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        position: Point3,
        /// World orientation of the body (`None`: only the position is
        /// held).
        #[cfg_attr(feature = "schema", schemars(with = "Option<[f64; 4]>"))]
        orientation: Option<DQuat>,
    },
    /// `point1` on `body1` and `point2` on `body2` are the same world point.
    Coincident {
        body1: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point1: Point3,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point2: Point3,
    },
    /// `point1` on `body1` and `point2` on `body2` are `distance` apart.
    Distance {
        body1: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point1: Point3,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point2: Point3,
        distance: f64,
    },
    /// The directions `dir1` on `body1` and `dir2` on `body2` enclose
    /// `angle` (radians).
    Angle {
        body1: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir1: DVec3,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir2: DVec3,
        angle: f64,
    },
    /// The directions `dir1` on `body1` and `dir2` on `body2` are parallel
    /// (either way round).
    Parallel {
        body1: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir1: DVec3,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir2: DVec3,
    },
    /// The directions `dir1` on `body1` and `dir2` on `body2` are at right
    /// angles.
    Perpendicular {
        body1: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir1: DVec3,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir2: DVec3,
    },
    /// The axis through `point1` along `dir1` on `body1` and the axis
    /// through `point2` along `dir2` on `body2` are one line — the
    /// shaft-in-bore mate.
    Concentric {
        body1: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point1: Point3,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir1: DVec3,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point2: Point3,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        dir2: DVec3,
    },
    /// `point` on `body2` lies on the plane through `plane_point` with
    /// normal `plane_normal`, which rides on `body1`.
    PointOnPlane {
        body1: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        plane_point: Point3,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        plane_normal: DVec3,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point: Point3,
    },
    /// The pose of `body2` is the pose of `body1` composed with a fixed
    /// relative transform, `translation` and `rotation` both expressed in
    /// the frame of `body1`.
    Lock {
        body1: ComponentId,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        translation: DVec3,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 4]"))]
        rotation: DQuat,
    },
    /// `frame2` on `body2` moves against `frame1` on `body1` as the joint
    /// leaves it free to, and no other way: a hinge, a slide and the rest of
    /// [`Joint`]. The Z axes of the two run the same way.
    Joint {
        body1: ComponentId,
        frame1: Frame,
        body2: ComponentId,
        frame2: Frame,
        joint: Joint,
    },
    /// A coordinate of a joint has a value: an angle in radians, any number of
    /// turns further on the same, or a length.
    ///
    /// `joint` is the index of the joint in [`ConstraintSystem::constraints`].
    /// A drive goes with it: it is removed with the joint, and not enforced
    /// while that is not.
    Drive {
        joint: usize,
        coordinate: Coordinate,
        value: f64,
    },
    /// Two joints that turn together, as gears with so many teeth do: the
    /// second turns `teeth[0] / teeth[1]` times as far as the first, the other
    /// way round, or the same way if one is `internal`, a ring around the
    /// other. Both about the Z axes of their joints, of any kind that has an
    /// [`Coordinate::Angle`], and most often both against one body that
    /// carries them.
    ///
    /// The second is at `phase` where the first is at nothing, or any whole
    /// tooth from there. Which one it is is in no pose: a solve stays with the
    /// mesh that is nearest where it starts, however far it turns the two, and
    /// takes another only where there is no solution with that.
    ///
    /// `joint1` and `joint2` are indices in [`ConstraintSystem::constraints`],
    /// and the gear goes with the joints as a `Drive` does.
    Gear {
        joint1: usize,
        joint2: usize,
        teeth: [u32; 2],
        internal: bool,
        phase: f64,
    },
    /// A pinion and a rack: where the joint `slide` is along Z goes with the
    /// turn of the joint `pinion`, `travel` further for a whole turn, and is
    /// `phase` where that is at nothing, or any number of turns from there (as
    /// for `Gear`).
    Rack {
        pinion: usize,
        slide: usize,
        travel: f64,
        phase: f64,
    },
    /// A coordinate of a joint stays between `min` and `max`, both included;
    /// infinite for no end there.
    ///
    /// Inside it is no equation: it takes no freedom away and the diagnosis
    /// does not count it. A solve that comes out past an end goes on with the
    /// coordinate held to it as long as it is past, and has failed where that
    /// cannot be.
    ///
    /// An angle is inside at any number of turns from there, and past the end
    /// that it is nearer to. It is where the solve comes out that counts, not
    /// the way there: driven from one end to the other by more than a half
    /// turn it goes through what is left out.
    ///
    /// It goes with its joint as a `Drive` does.
    Limit {
        joint: usize,
        coordinate: Coordinate,
        #[cfg_attr(feature = "serde", serde(with = "crate::limits::open_end::min"))]
        #[cfg_attr(feature = "schema", schemars(with = "Option<f64>"))]
        min: f64,
        #[cfg_attr(feature = "serde", serde(with = "crate::limits::open_end::max"))]
        #[cfg_attr(feature = "schema", schemars(with = "Option<f64>"))]
        max: f64,
    },
    /// A face of `body1` lies to a face of `body2` as `relation` says:
    /// touching or a gap apart, about one axis or centre, at an angle.
    /// [`Relation`] has what `flipped` is for each.
    ///
    /// The gap and the angle are the value of the mate; one with a range in
    /// place of them (`TouchWithin`, `AngleWithin`) has none, and its range
    /// goes as a `Limit` does.
    Mate {
        body1: ComponentId,
        face1: Face,
        body2: ComponentId,
        face2: Face,
        relation: Relation,
        flipped: bool,
    },
    /// A face of `body1` and one of `body2` are mirror images of each other in
    /// the plane `mirror` of `mirror_body`: two centres of spheres (points, of
    /// no radius) one where the other is reflected to; two planes, the second
    /// the first reflected, its normal the first's reflected; two axes of
    /// cylinders (lines, of no radius), the second the first reflected, the
    /// same way. The radii are not compared. Three equations for points and
    /// planes, four for axes.
    ///
    /// Any of the three bodies may be the ground, and two of them may be one:
    /// a body's two faces mirrored in a plane of another centre it on that
    /// plane.
    Symmetric {
        body1: ComponentId,
        face1: Face,
        body2: ComponentId,
        face2: Face,
        mirror_body: ComponentId,
        mirror: Face,
    },
    /// Two coordinates of two joints go together: `coordinate2` of `joint2`
    /// is `ratio` times `coordinate1` of `joint1`, and `offset`. A belt round
    /// pulleys of diameters `d1` and `d2` turns the second `d1 / d2` times as
    /// far as the first, the same way (both `Angle`, `ratio` `d1 / d2`); a
    /// linear coupler moves one slide so many times as far as another (both
    /// `Z`); a lead screw moves its nut its lead a turn (`Angle` then `Z`,
    /// `ratio` the lead over a turn). `Gear` and `Rack` are this with teeth.
    ///
    /// An angle is read within a turn: from where a solve starts it is
    /// followed the short way, and a whole turn of the second (of the first,
    /// where only it is an angle: so many times the ratio) is as good as none.
    /// The offset is its value ([`ConstraintSystem::measure`] reads what it
    /// is at a pose). It goes with the joints as a `Drive` does.
    Coupling {
        joint1: usize,
        coordinate1: Coordinate,
        joint2: usize,
        coordinate2: Coordinate,
        ratio: f64,
        offset: f64,
    },
    /// A roller of `radius` whose centre is `point` of `body2` runs on the
    /// curve `profile` (one of [`ConstraintSystem::profiles`]) drawn in the
    /// XY plane of `frame` on `body1`: its centre is `radius` from the curve,
    /// in that plane, on whichever side it is. A radius of nothing is a knife
    /// edge on the curve. What keeps the follower in the plane is another
    /// constraint's to say (a slide, a hinge across the plane). One
    /// equation; the radius is its value.
    Cam {
        body1: ComponentId,
        frame: Frame,
        profile: usize,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point: Point3,
        radius: f64,
    },
    /// `point` of `body2` runs along the curve `profile` (one of
    /// [`ConstraintSystem::profiles`]) drawn in the XY plane of `frame` on
    /// `body1`: it is in that plane, and on the curve. A pin in a slot, a
    /// carriage on a track. Two equations.
    Path {
        body1: ComponentId,
        frame: Frame,
        profile: usize,
        body2: ComponentId,
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        point: Point3,
    },
}

impl ConstraintKind {
    /// The kind without its data.
    pub fn constraint_type(&self) -> ConstraintType {
        match self {
            ConstraintKind::Fixed { .. } => ConstraintType::Fixed,
            ConstraintKind::Coincident { .. } => ConstraintType::Coincident,
            ConstraintKind::Distance { .. } => ConstraintType::Distance,
            ConstraintKind::Angle { .. } => ConstraintType::Angle,
            ConstraintKind::Parallel { .. } => ConstraintType::Parallel,
            ConstraintKind::Perpendicular { .. } => ConstraintType::Perpendicular,
            ConstraintKind::Concentric { .. } => ConstraintType::Concentric,
            ConstraintKind::PointOnPlane { .. } => ConstraintType::PointOnPlane,
            ConstraintKind::Lock { .. } => ConstraintType::Lock,
            ConstraintKind::Joint { .. } => ConstraintType::Joint,
            ConstraintKind::Drive { .. } => ConstraintType::Drive,
            ConstraintKind::Gear { .. } => ConstraintType::Gear,
            ConstraintKind::Rack { .. } => ConstraintType::Rack,
            ConstraintKind::Limit { .. } => ConstraintType::Limit,
            ConstraintKind::Mate { .. } => ConstraintType::Mate,
            ConstraintKind::Symmetric { .. } => ConstraintType::Symmetric,
            ConstraintKind::Coupling { .. } => ConstraintType::Coupling,
            ConstraintKind::Cam { .. } => ConstraintType::Cam,
            ConstraintKind::Path { .. } => ConstraintType::Path,
        }
    }

    /// The bodies the constraint names: one for `Fixed`, two for the rest,
    /// and none for `Drive`, `Gear`, `Rack` and `Limit`, which name joints
    /// ([`ConstraintSystem::bodies_of`] has the bodies of those).
    pub fn bodies(&self) -> impl Iterator<Item = ComponentId> {
        if let ConstraintKind::Symmetric {
            body1,
            body2,
            mirror_body,
            ..
        } = *self
        {
            return [Some(body1), Some(body2), Some(mirror_body)]
                .into_iter()
                .flatten();
        }
        let (first, second) = match *self {
            ConstraintKind::Fixed { body, .. } => (Some(body), None),
            ConstraintKind::Coincident { body1, body2, .. }
            | ConstraintKind::Distance { body1, body2, .. }
            | ConstraintKind::Angle { body1, body2, .. }
            | ConstraintKind::Parallel { body1, body2, .. }
            | ConstraintKind::Perpendicular { body1, body2, .. }
            | ConstraintKind::Concentric { body1, body2, .. }
            | ConstraintKind::PointOnPlane { body1, body2, .. }
            | ConstraintKind::Lock { body1, body2, .. }
            | ConstraintKind::Joint { body1, body2, .. }
            | ConstraintKind::Mate { body1, body2, .. }
            | ConstraintKind::Cam { body1, body2, .. }
            | ConstraintKind::Path { body1, body2, .. } => (Some(body1), Some(body2)),
            ConstraintKind::Drive { .. }
            | ConstraintKind::Gear { .. }
            | ConstraintKind::Rack { .. }
            | ConstraintKind::Limit { .. }
            | ConstraintKind::Coupling { .. }
            | ConstraintKind::Symmetric { .. } => (None, None),
        };
        [first, second, None].into_iter().flatten()
    }

    /// The frames of a joint.
    pub(crate) fn between(&self) -> Option<Between> {
        match *self {
            ConstraintKind::Joint {
                body1,
                frame1,
                body2,
                frame2,
                ..
            } => Some(Between {
                bodies: [body1, body2],
                frames: [frame1, frame2],
            }),
            _ => None,
        }
    }

    /// The points it is about, in the coordinates of the bodies they are on.
    pub(crate) fn points(&self) -> impl Iterator<Item = (ComponentId, Point3)> {
        let [a, b] = match *self {
            ConstraintKind::Coincident {
                body1,
                point1,
                body2,
                point2,
            }
            | ConstraintKind::Distance {
                body1,
                point1,
                body2,
                point2,
                ..
            }
            | ConstraintKind::Concentric {
                body1,
                point1,
                body2,
                point2,
                ..
            }
            | ConstraintKind::PointOnPlane {
                body1,
                plane_point: point1,
                body2,
                point: point2,
                ..
            } => [Some((body1, point1)), Some((body2, point2))],
            ConstraintKind::Joint {
                body1,
                frame1,
                body2,
                frame2,
                ..
            } => [Some((body1, frame1.origin)), Some((body2, frame2.origin))],
            ConstraintKind::Mate {
                body1,
                face1,
                body2,
                face2,
                ..
            } => [Some((body1, face1.at())), Some((body2, face2.at()))],
            ConstraintKind::Lock {
                body1,
                body2,
                translation,
                ..
            } => [Some((body1, translation)), Some((body2, Point3::ZERO))],
            ConstraintKind::Cam {
                body1,
                frame,
                body2,
                point,
                ..
            }
            | ConstraintKind::Path {
                body1,
                frame,
                body2,
                point,
                ..
            } => [Some((body1, frame.origin)), Some((body2, point))],
            _ => [None, None],
        };
        a.into_iter().chain(b)
    }

    /// The joints it names, each with the coordinate it is about.
    pub(crate) fn joints(&self) -> impl Iterator<Item = (usize, Coordinate)> {
        use Coordinate::{Angle, Z};
        let named = match *self {
            ConstraintKind::Drive {
                joint, coordinate, ..
            }
            | ConstraintKind::Limit {
                joint, coordinate, ..
            } => [Some((joint, coordinate)), None],
            ConstraintKind::Gear { joint1, joint2, .. } => {
                [Some((joint1, Angle)), Some((joint2, Angle))]
            }
            ConstraintKind::Rack { pinion, slide, .. } => [Some((pinion, Angle)), Some((slide, Z))],
            ConstraintKind::Coupling {
                joint1,
                coordinate1,
                joint2,
                coordinate2,
                ..
            } => [Some((joint1, coordinate1)), Some((joint2, coordinate2))],
            _ => [None, None],
        };
        named.into_iter().flatten()
    }

    /// It with every constraint index it names (a joint) `f` of that (see
    /// [`ConstraintSystem::compact`]).
    pub(crate) fn renumber_joints(&mut self, f: &mut dyn FnMut(usize) -> usize) {
        match self {
            ConstraintKind::Drive { joint, .. } | ConstraintKind::Limit { joint, .. } => {
                *joint = f(*joint);
            }
            ConstraintKind::Gear { joint1, joint2, .. } => {
                (*joint1, *joint2) = (f(*joint1), f(*joint2))
            }
            ConstraintKind::Rack { pinion, slide, .. } => {
                (*pinion, *slide) = (f(*pinion), f(*slide))
            }
            ConstraintKind::Coupling { joint1, joint2, .. } => {
                (*joint1, *joint2) = (f(*joint1), f(*joint2))
            }
            _ => {}
        }
    }

    /// The range of a limit, or of a mate that has one, when its ends are
    /// those of one.
    pub(crate) fn range(&self) -> Option<Range> {
        match *self {
            ConstraintKind::Limit { min, max, .. }
            | ConstraintKind::Mate {
                relation: Relation::TouchWithin { min, max } | Relation::AngleWithin { min, max },
                ..
            } => Range::new(min, max),
            _ => None,
        }
    }

    /// How the two coordinates a gear or a rack is about go together.
    pub(crate) fn couple(&self, of: &[(Between, Coordinate)]) -> Option<Couple> {
        let &[one, two] = of else { return None };
        let (ratio, phase, period) = match *self {
            ConstraintKind::Gear {
                teeth,
                internal,
                phase,
                ..
            } => {
                let [first, second] = teeth.map(f64::from);
                let way = if internal { 1.0 } else { -1.0 };
                (way * first / second, phase, TAU / second)
            }
            ConstraintKind::Rack { travel, phase, .. } => (travel / TAU, phase, travel.abs()),
            // A turn of the second is none; where only the first is an angle,
            // a turn of it.
            ConstraintKind::Coupling {
                coordinate1,
                coordinate2,
                ratio,
                offset,
                ..
            } => {
                let period = if coordinate2.is_angle() {
                    TAU
                } else if coordinate1.is_angle() {
                    ratio.abs() * TAU
                } else {
                    0.0
                };
                (ratio, offset, period)
            }
            _ => return None,
        };
        Some(Couple {
            one,
            two,
            ratio,
            phase,
            period,
        })
    }

    /// The same constraint with every body id passed through `f`. (One that
    /// names joints stays as it is.)
    pub fn map_bodies(mut self, mut f: impl FnMut(ComponentId) -> ComponentId) -> Self {
        match &mut self {
            ConstraintKind::Fixed { body, .. } => *body = f(*body),
            ConstraintKind::Coincident { body1, body2, .. }
            | ConstraintKind::Distance { body1, body2, .. }
            | ConstraintKind::Angle { body1, body2, .. }
            | ConstraintKind::Parallel { body1, body2, .. }
            | ConstraintKind::Perpendicular { body1, body2, .. }
            | ConstraintKind::Concentric { body1, body2, .. }
            | ConstraintKind::PointOnPlane { body1, body2, .. }
            | ConstraintKind::Lock { body1, body2, .. }
            | ConstraintKind::Joint { body1, body2, .. }
            | ConstraintKind::Mate { body1, body2, .. }
            | ConstraintKind::Cam { body1, body2, .. }
            | ConstraintKind::Path { body1, body2, .. } => {
                *body1 = f(*body1);
                *body2 = f(*body2);
            }
            ConstraintKind::Symmetric {
                body1,
                body2,
                mirror_body,
                ..
            } => {
                *body1 = f(*body1);
                *body2 = f(*body2);
                *mirror_body = f(*mirror_body);
            }
            ConstraintKind::Drive { .. }
            | ConstraintKind::Gear { .. }
            | ConstraintKind::Rack { .. }
            | ConstraintKind::Coupling { .. }
            | ConstraintKind::Limit { .. } => {}
        }
        self
    }

    /// It with the profile it names `f` of that.
    pub(crate) fn renumber_profiles(&mut self, f: &mut dyn FnMut(usize) -> usize) {
        if let ConstraintKind::Cam { profile, .. } | ConstraintKind::Path { profile, .. } = self {
            *profile = f(*profile);
        }
    }

    /// The profile it names.
    pub(crate) fn profile(&self) -> Option<usize> {
        match *self {
            ConstraintKind::Cam { profile, .. } | ConstraintKind::Path { profile, .. } => {
                Some(profile)
            }
            _ => None,
        }
    }

    /// Number of degrees of freedom the constraint removes when nothing
    /// else interferes.
    pub fn dof_removed(&self) -> usize {
        match self {
            ConstraintKind::Fixed {
                orientation: Some(_),
                ..
            } => 6,
            ConstraintKind::Fixed { .. } => 3,
            ConstraintKind::Coincident { .. } => 3,
            ConstraintKind::Distance { .. } => 1,
            ConstraintKind::Angle { .. } => 1,
            ConstraintKind::Parallel { .. } => 2,
            ConstraintKind::Perpendicular { .. } => 1,
            ConstraintKind::Concentric { .. } => 4,
            ConstraintKind::PointOnPlane { .. } => 1,
            ConstraintKind::Lock { .. } => 6,
            ConstraintKind::Joint { joint, .. } => joint.dof_removed(),
            ConstraintKind::Drive { .. }
            | ConstraintKind::Gear { .. }
            | ConstraintKind::Rack { .. }
            | ConstraintKind::Coupling { .. }
            | ConstraintKind::Cam { .. } => 1,
            ConstraintKind::Path { .. } => 2,
            ConstraintKind::Limit { .. } => 0,
            ConstraintKind::Mate { .. } => self.mated().map_or(0, |mated| mated.equation_count()),
            ConstraintKind::Symmetric { .. } => self.mirrored().map_or(0, |m| m.equation_count()),
        }
    }

    /// The equations of a mate, if its relation says anything of its faces.
    /// A symmetric mate as equations; `None` for faces of two kinds, or a
    /// mirror that is no plane.
    pub(crate) fn mirrored(&self) -> Option<Mirrored> {
        match *self {
            ConstraintKind::Symmetric {
                body1,
                face1,
                body2,
                face2,
                mirror_body,
                mirror,
            } => Mirrored::new([body1, body2, mirror_body], [face1, face2], mirror),
            _ => None,
        }
    }

    pub(crate) fn mated(&self) -> Option<Mated> {
        match *self {
            ConstraintKind::Mate {
                body1,
                face1,
                body2,
                face2,
                relation,
                flipped,
            } => Mated::new([body1, body2], [face1, face2], relation, flipped),
            _ => None,
        }
    }

    /// The driving value of a dimensional constraint: the distance of a
    /// `Distance`, the angle (radians) of an `Angle`, the value of a `Drive`,
    /// the gap or the angle of a `Mate`. `None` for the kinds without a single
    /// scalar value.
    pub fn value(&self) -> Option<f64> {
        match *self {
            ConstraintKind::Distance { distance, .. } => Some(distance),
            ConstraintKind::Angle { angle, .. } => Some(angle),
            ConstraintKind::Drive { value, .. } => Some(value),
            ConstraintKind::Coupling { offset, .. } => Some(offset),
            ConstraintKind::Cam { radius, .. } => Some(radius),
            ConstraintKind::Mate { relation, .. } => match relation {
                Relation::Touch { gap } | Relation::Across { gap } => Some(gap),
                Relation::Angle { angle } => Some(angle),
                Relation::Concentric
                | Relation::TouchWithin { .. }
                | Relation::AngleWithin { .. } => None,
            },
            _ => None,
        }
    }

    /// Set the driving value of a dimensional constraint (see
    /// [`ConstraintKind::value`]). Returns `false`, changing nothing, for a
    /// kind that has none.
    pub fn set_value(&mut self, value: f64) -> bool {
        match self {
            ConstraintKind::Distance { distance, .. } => *distance = value,
            ConstraintKind::Angle { angle, .. } => *angle = value,
            ConstraintKind::Drive { value: own, .. } => *own = value,
            ConstraintKind::Coupling { offset, .. } => *offset = value,
            ConstraintKind::Cam { radius, .. } => *radius = value,
            ConstraintKind::Mate { relation, .. } => match relation {
                Relation::Touch { gap } | Relation::Across { gap } => *gap = value,
                Relation::Angle { angle } => *angle = value,
                Relation::Concentric
                | Relation::TouchWithin { .. }
                | Relation::AngleWithin { .. } => return false,
            },
            _ => return false,
        }
        true
    }

    /// What the residual of a dimensional constraint changes by with its value.
    pub(crate) fn value_slope(&self) -> Option<f64> {
        match *self {
            // The cosine less that of the value.
            ConstraintKind::Angle { angle, .. } => Some(angle.sine()),
            _ => self.value().map(|_| -1.0),
        }
    }

    /// What a dimensional constraint measures at the given poses: the value
    /// [`ConstraintKind::value`] would have to be for the constraint to
    /// hold as the bodies stand. `None` for the kinds without a value, and
    /// for a `Drive`, whose joint is in the system
    /// ([`ConstraintSystem::measure`] reads it).
    ///
    /// An angle is reported in `[0, π]`: the angle equation compares
    /// cosines, so that is all it distinguishes.
    pub fn measure(&self, positions: &[Point3], rotations: &[DQuat]) -> Option<f64> {
        match *self {
            ConstraintKind::Distance {
                body1,
                point1,
                body2,
                point2,
                ..
            } => {
                let w1 = positions[body1] + rotations[body1] * point1;
                let w2 = positions[body2] + rotations[body2] * point2;
                Some((w1 - w2).length())
            }
            ConstraintKind::Angle {
                body1,
                dir1,
                body2,
                dir2,
                ..
            } => {
                let d1 = (rotations[body1] * dir1).normalize_or_zero();
                let d2 = (rotations[body2] * dir2).normalize_or_zero();
                Some(d1.dot(d2).clamp(-1.0, 1.0).arc_cosine())
            }
            ConstraintKind::Mate { .. } => self.mated()?.measure(positions, rotations),
            _ => None,
        }
    }

    /// Whether every number the constraint carries is finite: points,
    /// directions, the distance or angle, the target pose.
    pub fn has_finite_values(&self) -> bool {
        match *self {
            ConstraintKind::Fixed {
                position,
                orientation,
                ..
            } => position.is_finite() && orientation.is_none_or(|q| q.is_finite()),
            ConstraintKind::Coincident { point1, point2, .. } => {
                point1.is_finite() && point2.is_finite()
            }
            ConstraintKind::Distance {
                point1,
                point2,
                distance,
                ..
            } => point1.is_finite() && point2.is_finite() && distance.is_finite(),
            ConstraintKind::Angle {
                dir1, dir2, angle, ..
            } => dir1.is_finite() && dir2.is_finite() && angle.is_finite(),
            ConstraintKind::Parallel { dir1, dir2, .. }
            | ConstraintKind::Perpendicular { dir1, dir2, .. } => {
                dir1.is_finite() && dir2.is_finite()
            }
            ConstraintKind::Concentric {
                point1,
                dir1,
                point2,
                dir2,
                ..
            } => point1.is_finite() && dir1.is_finite() && point2.is_finite() && dir2.is_finite(),
            ConstraintKind::PointOnPlane {
                plane_point,
                plane_normal,
                point,
                ..
            } => plane_point.is_finite() && plane_normal.is_finite() && point.is_finite(),
            ConstraintKind::Lock {
                translation,
                rotation,
                ..
            } => translation.is_finite() && rotation.is_finite(),
            ConstraintKind::Joint {
                frame1,
                frame2,
                joint,
                ..
            } => frame1.is_finite() && frame2.is_finite() && joint.is_finite(),
            ConstraintKind::Drive { value, .. } => value.is_finite(),
            ConstraintKind::Gear { phase, .. } => phase.is_finite(),
            ConstraintKind::Rack { travel, phase, .. } => travel.is_finite() && phase.is_finite(),
            ConstraintKind::Mate { face1, face2, .. } => {
                let value = self.value().unwrap_or(0.0);
                face1.is_finite() && face2.is_finite() && value.is_finite()
            }
            ConstraintKind::Symmetric {
                face1,
                face2,
                mirror,
                ..
            } => [face1, face2, mirror].iter().all(Face::is_finite),
            ConstraintKind::Coupling { ratio, offset, .. } => {
                ratio.is_finite() && offset.is_finite()
            }
            ConstraintKind::Cam {
                frame,
                point,
                radius,
                ..
            } => frame.is_finite() && point.is_finite() && radius.is_finite(),
            ConstraintKind::Path { frame, point, .. } => frame.is_finite() && point.is_finite(),
            // Its ends need not be: see `ConstraintKind::range`.
            ConstraintKind::Limit { .. } => true,
        }
    }

    /// Whether every direction and rotation the constraint carries has a
    /// length: a zero direction does not say which way, and a zero
    /// quaternion is no rotation.
    pub fn has_usable_directions(&self) -> bool {
        const TINY: f64 = 1.0e-14;
        let direction = |v: DVec3| v.length() > TINY;
        let rotation = |q: DQuat| q.length() > TINY;
        match *self {
            ConstraintKind::Fixed { orientation, .. } => orientation.is_none_or(rotation),
            ConstraintKind::Angle { dir1, dir2, .. }
            | ConstraintKind::Parallel { dir1, dir2, .. }
            | ConstraintKind::Perpendicular { dir1, dir2, .. }
            | ConstraintKind::Concentric { dir1, dir2, .. } => direction(dir1) && direction(dir2),
            ConstraintKind::PointOnPlane { plane_normal, .. } => direction(plane_normal),
            ConstraintKind::Lock { rotation: q, .. } => rotation(q),
            ConstraintKind::Joint { frame1, frame2, .. } => {
                rotation(frame1.rotation) && rotation(frame2.rotation)
            }
            ConstraintKind::Cam { frame, .. } | ConstraintKind::Path { frame, .. } => {
                rotation(frame.rotation)
            }
            ConstraintKind::Mate { face1, face2, .. } => {
                let directions = [face1, face2].map(|face| face.direction());
                directions.into_iter().flatten().all(direction)
            }
            ConstraintKind::Symmetric {
                face1,
                face2,
                mirror,
                ..
            } => {
                let directions = [face1, face2, mirror].map(|face| face.direction());
                directions.into_iter().flatten().all(direction)
            }
            ConstraintKind::Coincident { .. }
            | ConstraintKind::Distance { .. }
            | ConstraintKind::Drive { .. }
            | ConstraintKind::Gear { .. }
            | ConstraintKind::Rack { .. }
            | ConstraintKind::Coupling { .. }
            | ConstraintKind::Limit { .. } => true,
        }
    }
}

/// A constraint of an assembly: what it asks for. A host that knows it by a
/// word of its own names it ([`ConstraintSystem::set_constraint_name`]).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Constraint {
    /// What the constraint asks for.
    pub kind: ConstraintKind,
}

impl Constraint {
    /// A constraint of the given kind.
    pub fn new(kind: ConstraintKind) -> Self {
        Self { kind }
    }

    /// Hold a component's origin at `point` (its orientation stays free).
    pub fn fixed(component: ComponentId, point: Point3) -> Self {
        Self::new(ConstraintKind::Fixed {
            body: component,
            position: point,
            orientation: None,
        })
    }

    /// Ground a component at a pose (position + world orientation quaternion).
    pub fn fixed_with_orientation(
        component: ComponentId,
        position: Point3,
        orientation: DQuat,
    ) -> Self {
        Self::new(ConstraintKind::Fixed {
            body: component,
            position,
            orientation: Some(orientation.normalize()),
        })
    }

    /// Create a coincident constraint.
    pub fn coincident(comp1: ComponentId, pt1: Point3, comp2: ComponentId, pt2: Point3) -> Self {
        Self::new(ConstraintKind::Coincident {
            body1: comp1,
            point1: pt1,
            body2: comp2,
            point2: pt2,
        })
    }

    /// Create a distance constraint.
    pub fn distance(
        comp1: ComponentId,
        pt1: Point3,
        comp2: ComponentId,
        pt2: Point3,
        dist: f64,
    ) -> Self {
        Self::new(ConstraintKind::Distance {
            body1: comp1,
            point1: pt1,
            body2: comp2,
            point2: pt2,
            distance: dist,
        })
    }

    /// Create an angle constraint between two directions (in component
    /// space).
    pub fn angle(
        comp1: ComponentId,
        dir1: DVec3,
        comp2: ComponentId,
        dir2: DVec3,
        ang: f64,
    ) -> Self {
        Self::new(ConstraintKind::Angle {
            body1: comp1,
            dir1,
            body2: comp2,
            dir2,
            angle: ang,
        })
    }

    /// Create a parallel constraint between two directions (in component
    /// space).
    pub fn parallel(comp1: ComponentId, dir1: DVec3, comp2: ComponentId, dir2: DVec3) -> Self {
        Self::new(ConstraintKind::Parallel {
            body1: comp1,
            dir1,
            body2: comp2,
            dir2,
        })
    }

    /// Create a perpendicular constraint between two directions (in
    /// component space).
    pub fn perpendicular(comp1: ComponentId, dir1: DVec3, comp2: ComponentId, dir2: DVec3) -> Self {
        Self::new(ConstraintKind::Perpendicular {
            body1: comp1,
            dir1,
            body2: comp2,
            dir2,
        })
    }

    /// Create a concentric-axes constraint: the two body axes (a point on
    /// the axis plus the axis direction, both in component space) must be
    /// collinear — the shaft/bore mate (4 DOF removed).
    pub fn concentric(
        comp1: ComponentId,
        axis_point1: Point3,
        axis_dir1: DVec3,
        comp2: ComponentId,
        axis_point2: Point3,
        axis_dir2: DVec3,
    ) -> Self {
        Self::new(ConstraintKind::Concentric {
            body1: comp1,
            point1: axis_point1,
            dir1: axis_dir1,
            body2: comp2,
            point2: axis_point2,
            dir2: axis_dir2,
        })
    }

    /// Create a point-on-plane constraint: the plane is carried by the
    /// FIRST body (`plane_point` + `plane_normal`), the point is `point` on
    /// the SECOND body. One DOF removed.
    pub fn point_on_plane(
        comp1: ComponentId,
        plane_point: Point3,
        plane_normal: DVec3,
        comp2: ComponentId,
        point: Point3,
    ) -> Self {
        Self::new(ConstraintKind::PointOnPlane {
            body1: comp1,
            plane_point,
            plane_normal,
            body2: comp2,
            point,
        })
    }

    /// Create a relative-pose lock: the second body's pose equals the first
    /// body's pose composed with `lock_translation` / `lock_rotation`
    /// (both expressed in the FIRST body's frame). Six DOF removed.
    pub fn lock(
        comp1: ComponentId,
        comp2: ComponentId,
        lock_translation: DVec3,
        lock_rotation: DQuat,
    ) -> Self {
        Self::new(ConstraintKind::Lock {
            body1: comp1,
            body2: comp2,
            translation: lock_translation,
            rotation: lock_rotation.normalize(),
        })
    }

    /// Create a joint between a frame on the first component and one on the
    /// second.
    pub fn joint(
        comp1: ComponentId,
        frame1: Frame,
        comp2: ComponentId,
        frame2: Frame,
        joint: Joint,
    ) -> Self {
        Self::new(ConstraintKind::Joint {
            body1: comp1,
            frame1,
            body2: comp2,
            frame2,
            joint,
        })
    }

    /// Give a coordinate of the joint at index `joint` a value.
    pub fn drive(joint: usize, coordinate: Coordinate, value: f64) -> Self {
        Self::new(ConstraintKind::Drive {
            joint,
            coordinate,
            value,
        })
    }

    /// Gear the joints at two indices to each other, with so many teeth: an
    /// external pair, at a phase of nothing ([`ConstraintKind::Gear`] has the
    /// rest).
    pub fn gear(joint1: usize, joint2: usize, teeth: [u32; 2]) -> Self {
        Self::new(ConstraintKind::Gear {
            joint1,
            joint2,
            teeth,
            internal: false,
            phase: 0.0,
        })
    }

    /// Let the joint at index `slide` go `travel` along for each turn of the
    /// one at `pinion`.
    pub fn rack(pinion: usize, slide: usize, travel: f64) -> Self {
        Self::new(ConstraintKind::Rack {
            pinion,
            slide,
            travel,
            phase: 0.0,
        })
    }

    /// Keep a coordinate of the joint at index `joint` between two values.
    pub fn limit(joint: usize, coordinate: Coordinate, min: f64, max: f64) -> Self {
        Self::new(ConstraintKind::Limit {
            joint,
            coordinate,
            min,
            max,
        })
    }

    /// Mate a face of the first component with one of the second. (For a
    /// `flipped` mate: [`ConstraintKind::Mate`].)
    pub fn mate(
        comp1: ComponentId,
        face1: Face,
        comp2: ComponentId,
        face2: Face,
        relation: Relation,
    ) -> Self {
        Self::new(ConstraintKind::Mate {
            body1: comp1,
            face1,
            body2: comp2,
            face2,
            relation,
            flipped: false,
        })
    }

    /// A face of the first component tangent to one of the second: a mate
    /// that has them [`Relation::Touch`], with no gap. The radii are those of
    /// the faces, so the tangent is where they say:
    ///
    /// | faces | where they touch |
    /// |---|---|
    /// | plane, cylinder | the cylinder along the plane, its axis its radius from it |
    /// | plane, sphere | the centre the radius from the plane |
    /// | plane, cone or torus | the cone on it by a side; the torus resting on it |
    /// | cylinder, cylinder | side by side, the axes parallel and the sum of the radii apart |
    /// | sphere, and a sphere, cylinder, cone or torus | outside of it, its centre its radius from the other's surface |
    ///
    /// A cylinder of a radius of nothing is a line, a sphere a point, a torus
    /// with a tube of nothing a round edge. The other ways round are
    /// [`ConstraintKind::Mate`] with `flipped` (a shaft against the wall of its
    /// bore, a ball in its seat) and a `gap`; two cylinders that cross touch
    /// by [`Relation::Across`], and a roller on a curve is a
    /// [`Constraint::cam`]. A tangent of faces that do not touch (two cones
    /// that do not open as wide, a cone or a torus and a cylinder) is no
    /// constraint: [`ConstraintSystem::check_constraint`] says so.
    ///
    /// ```
    /// use gcs::rigid3d::{Constraint, ConstraintSolver, ConstraintSystem, Face};
    /// use glam::{DQuat, DVec3};
    ///
    /// // A shaft of radius 0.5 laid on the floor: its axis 0.5 above it.
    /// let mut s = ConstraintSystem::with_components(2);
    /// s.add_constraint(Constraint::fixed_with_orientation(0, DVec3::ZERO, DQuat::IDENTITY));
    /// let floor = Face::Plane { origin: DVec3::ZERO, normal: DVec3::Z };
    /// let shaft = Face::Cylinder { origin: DVec3::ZERO, axis: DVec3::X, radius: 0.5 };
    /// s.add_constraint(Constraint::tangent(0, floor, 1, shaft));
    /// let r = ConstraintSolver::new().solve_from(
    ///     &s,
    ///     vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 2.0)],
    ///     vec![DQuat::IDENTITY; 2],
    /// );
    /// assert!(r.converged);
    /// assert!((r.positions[1].z - 0.5).abs() < 1e-9);
    /// ```
    pub fn tangent(comp1: ComponentId, face1: Face, comp2: ComponentId, face2: Face) -> Self {
        Self::mate(comp1, face1, comp2, face2, Relation::Touch { gap: 0.0 })
    }

    /// `coordinate2` of `joint2` `ratio` times `coordinate1` of `joint1`, and
    /// `offset`: see [`ConstraintKind::Coupling`].
    pub fn coupling(
        joint1: usize,
        coordinate1: Coordinate,
        joint2: usize,
        coordinate2: Coordinate,
        ratio: f64,
        offset: f64,
    ) -> Self {
        Self::new(ConstraintKind::Coupling {
            joint1,
            coordinate1,
            joint2,
            coordinate2,
            ratio,
            offset,
        })
    }

    /// A roller of `radius` at `point` of the second component on the curve
    /// `profile` in the XY plane of `frame` of the first: see
    /// [`ConstraintKind::Cam`].
    pub fn cam(
        comp1: ComponentId,
        frame: Frame,
        profile: usize,
        comp2: ComponentId,
        point: Point3,
        radius: f64,
    ) -> Self {
        Self::new(ConstraintKind::Cam {
            body1: comp1,
            frame,
            profile,
            body2: comp2,
            point,
            radius,
        })
    }

    /// `point` of the second component along the curve `profile` in the XY
    /// plane of `frame` of the first: see [`ConstraintKind::Path`].
    pub fn path(
        comp1: ComponentId,
        frame: Frame,
        profile: usize,
        comp2: ComponentId,
        point: Point3,
    ) -> Self {
        Self::new(ConstraintKind::Path {
            body1: comp1,
            frame,
            profile,
            body2: comp2,
            point,
        })
    }

    /// Two faces, of the first component and the second, mirror images of
    /// each other in the plane `mirror` of the third: see
    /// [`ConstraintKind::Symmetric`].
    pub fn symmetric(
        comp1: ComponentId,
        face1: Face,
        comp2: ComponentId,
        face2: Face,
        mirror_comp: ComponentId,
        mirror: Face,
    ) -> Self {
        Self::new(ConstraintKind::Symmetric {
            body1: comp1,
            face1,
            body2: comp2,
            face2,
            mirror_body: mirror_comp,
            mirror,
        })
    }

    /// The kind of the constraint, without its data.
    pub fn constraint_type(&self) -> ConstraintType {
        self.kind.constraint_type()
    }

    /// The first (or only) component the constraint names (`None` for one
    /// that names joints).
    pub fn component1(&self) -> Option<ComponentId> {
        self.kind.bodies().next()
    }

    /// The second component the constraint names (`None` for `Fixed` and for
    /// one that names joints).
    pub fn component2(&self) -> Option<ComponentId> {
        self.kind.bodies().nth(1)
    }

    /// Get the number of DOF removed by this constraint.
    pub fn dof_removed(&self) -> usize {
        self.kind.dof_removed()
    }

    /// The number of scalar equations the constraint contributes to the
    /// diagnosis (the rows [`crate::rigid3d::diagnose_assembly`] factors).
    pub fn equation_count(&self) -> usize {
        self.kind.dof_removed()
    }
}

/// A defect found by [`ConstraintSystem::validate`]. `constraint` is the
/// index of the constraint in [`ConstraintSystem::constraints`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AssemblyError {
    /// A constraint refers to a component the system does not have.
    ComponentOutOfRange {
        /// Index of the constraint.
        constraint: usize,
        /// The component it refers to.
        component: ComponentId,
    },
    /// A constraint refers to a component that has been removed.
    ComponentRemoved {
        /// Index of the constraint.
        constraint: usize,
        /// The removed component.
        component: ComponentId,
    },
    /// A drive, a gear, a rack or a limit names a constraint that is not
    /// there, has been removed or is no joint, or one without the coordinate it
    /// is about.
    NoSuchCoordinate {
        /// Index of the constraint.
        constraint: usize,
        /// The constraint it names as its joint.
        joint: usize,
    },
    /// A gear without teeth.
    NoTeeth {
        /// Index of the constraint.
        constraint: usize,
    },
    /// A limit whose ends are the wrong way round, or no numbers.
    NoRange {
        /// Index of the constraint.
        constraint: usize,
    },
    /// A mate of two faces that its relation says nothing of: concentric with a
    /// plane, at an angle to a sphere; or of one with a radius below nothing.
    NoSuchMate {
        /// Index of the constraint.
        constraint: usize,
    },
    /// A point, direction, distance, angle or rotation is NaN or infinite.
    NonFiniteValue {
        /// Index of the constraint.
        constraint: usize,
    },
    /// A direction or a rotation of zero length.
    ZeroLength {
        /// Index of the constraint.
        constraint: usize,
    },
    /// Both sides of the constraint are on one component, so moving the
    /// component cannot change whether it holds.
    SameComponent {
        /// Index of the constraint.
        constraint: usize,
        /// The component both sides are on.
        component: ComponentId,
    },
    /// A constraint is to be replaced in a slot that is not there.
    ConstraintOutOfRange {
        /// The slot.
        constraint: usize,
    },
    /// A cam or a path names a curve the system does not have.
    NoSuchProfile {
        /// Index of the constraint.
        constraint: usize,
        /// The curve it names.
        profile: usize,
    },
    /// A cam's roller has a radius less than nothing.
    NegativeRadius {
        /// Index of the constraint.
        constraint: usize,
    },
    /// A `Fixed` without an orientation holds the origin of a body of a
    /// rigid group whose origin of another body another one holds already:
    /// a group is carried on one body (see [`crate::rigid3d::group`]).
    OriginHeldInGroup {
        /// Index of the constraint.
        constraint: usize,
        /// The constraint that holds the other origin.
        other: usize,
    },
}

impl std::fmt::Display for AssemblyError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            AssemblyError::ComponentOutOfRange {
                constraint,
                component,
            } => write!(
                f,
                "constraint {constraint} refers to component {component}, which does not exist"
            ),
            AssemblyError::ComponentRemoved {
                constraint,
                component,
            } => write!(
                f,
                "constraint {constraint} refers to component {component}, which has been removed"
            ),
            AssemblyError::NoSuchCoordinate { constraint, joint } => write!(
                f,
                "constraint {constraint} is about a coordinate that constraint {joint} does not have"
            ),
            AssemblyError::NoTeeth { constraint } => {
                write!(f, "constraint {constraint} is a gear without teeth")
            }
            AssemblyError::NoRange { constraint } => {
                write!(f, "constraint {constraint} is a limit without a range")
            }
            AssemblyError::ConstraintOutOfRange { constraint } => {
                write!(f, "there is no constraint {constraint}")
            }
            AssemblyError::NoSuchProfile {
                constraint,
                profile,
            } => write!(f, "constraint {constraint} is on curve {profile}, which there is not"),
            AssemblyError::NegativeRadius { constraint } => {
                write!(f, "constraint {constraint} is a roller of a radius less than nothing")
            }
            AssemblyError::OriginHeldInGroup { constraint, other } => write!(
                f,
                "constraint {constraint} holds the origin of a body of a rigid group \
                 whose other body's origin constraint {other} holds"
            ),
            AssemblyError::NoSuchMate { constraint } => {
                write!(f, "constraint {constraint} is no mate of two such faces")
            }
            AssemblyError::NonFiniteValue { constraint } => {
                write!(f, "constraint {constraint} has a value that is not finite")
            }
            AssemblyError::ZeroLength { constraint } => write!(
                f,
                "constraint {constraint} has a direction or rotation of zero length"
            ),
            AssemblyError::SameComponent {
                constraint,
                component,
            } => write!(
                f,
                "constraint {constraint} has component {component} on both sides"
            ),
        }
    }
}

impl std::error::Error for AssemblyError {}

/// A system of constraints.
///
/// Constraints are addressed by their position in
/// [`ConstraintSystem::constraints`], and components by their id; both stay
/// put when something is removed (the slot is left behind, marked). Edit
/// through the methods: pushing into or deleting from the public list
/// directly goes unnoticed by [`ConstraintSystem::topology_revision`], and
/// deleting from it shifts indices.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ConstraintSystem {
    /// Constraint slots, including suppressed and removed ones (see
    /// [`ConstraintSystem::constraint_state`]).
    pub constraints: Vec<Constraint>,
    /// Number of component slots, removed ones included.
    pub num_components: usize,
    /// The state of each constraint slot (a missing entry means active).
    #[cfg_attr(feature = "serde", serde(default))]
    pub(super) states: Vec<ConstraintState>,
    /// Per component: removed (a missing entry means present).
    #[cfg_attr(feature = "serde", serde(default))]
    pub(super) removed: Vec<bool>,
    /// See [`ConstraintSystem::topology_revision`].
    #[cfg_attr(feature = "serde", serde(default))]
    pub(super) revision: u64,
    /// What the host calls its bodies and constraints (see
    /// [`ConstraintSystem::set_component_name`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Names::is_empty")
    )]
    pub(super) names: Names,
    /// The rigid groups, by number: the bodies of each with their poses in
    /// its frame; empty for one taken apart (see
    /// [`ConstraintSystem::add_rigid_group`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub(super) rigid_groups: Vec<Vec<super::group::Member>>,
    /// The sub-assemblies put in (see [`ConstraintSystem::add_subassembly`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub(super) subassemblies: Vec<super::group::SubAssembly>,
    /// The curves cams and paths run on, in the planes of the bodies they
    /// are drawn on (see [`ConstraintSystem::add_profile`]).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    #[cfg_attr(feature = "schema", schemars(with = "Vec<crate::curves::CurveSchema>"))]
    pub(super) profiles: Vec<crate::curves::Curve>,
    /// Per component, how many times as large as drawn it is (see
    /// [`ConstraintSystem::set_component_scale`]); a missing entry means 1.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub(super) scales: Vec<f64>,
    /// Per component, the convex shapes it carries, in its own coordinates
    /// (see [`ConstraintSystem::set_shapes`]); a missing entry means none.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub(super) shapes: Vec<Vec<super::collide::Shape>>,
    /// In the system as it is solved: per profile, how many times as large
    /// as it was drawn it is read (a copy of the curve of a cam or a path on
    /// a scaled body); a missing entry means 1.
    #[cfg_attr(feature = "serde", serde(skip))]
    #[cfg_attr(feature = "schema", schemars(skip))]
    pub(super) profile_scales: Vec<f64>,
    /// In the system as it is solved ([`ConstraintSystem::solved_form`]):
    /// per component, carried by another of its rigid group, so no unknown.
    #[cfg_attr(feature = "serde", serde(skip))]
    #[cfg_attr(feature = "schema", schemars(skip))]
    pub(super) riding: Vec<bool>,
    /// What the last solve kept of the structure (see
    /// [`ConstraintSystem::kept_plans`]).
    #[cfg_attr(feature = "serde", serde(skip))]
    plans: crate::system::SharedPlanCache,
}

impl ConstraintSystem {
    /// Create an empty system.
    pub fn new() -> Self {
        Self::default()
    }

    /// Create a system with given number of components.
    pub fn with_components(num_components: usize) -> Self {
        Self {
            num_components,
            ..Self::default()
        }
    }

    /// Makes component `id` `scale` times as large as what the constraints
    /// on it draw: a scaled instance of a part or of a sub-assembly. Where a
    /// point drawn at `p` in its coordinates is is then its position plus its
    /// rotation of `scale · p`; the radii of its faces, the origins of its
    /// frames, the curves of cams and paths drawn on it and its grips in a
    /// drag go with it, and its directions and angles stay as they are. What
    /// is no drawing does not: a dimension, a gap, a drive, the position a
    /// `Fixed` holds it at, a `Lock` (which holds poses). So a part drawn once
    /// is put in at any size with its constraints as they are, and its mass,
    /// if the host has one, is the host's to scale. `false`, changing
    /// nothing, for a component that is not there, or a scale that is not a
    /// finite number above nothing. Changes no structure: the topology
    /// revision stays.
    pub fn set_component_scale(&mut self, id: ComponentId, scale: f64) -> bool {
        if id >= self.num_components || self.is_component_removed(id) {
            return false;
        }
        if !(scale.is_finite() && scale > 0.0) {
            return false;
        }
        if scale != 1.0 || id < self.scales.len() {
            self.scales
                .resize(self.num_components.max(self.scales.len()), 1.0);
            self.scales[id] = scale;
        }
        if self.scales.iter().all(|&s| s == 1.0) {
            self.scales.clear();
        }
        true
    }

    /// Gives component `id` the convex shapes it carries, in its own
    /// coordinates (they move with it, and grow with its scale), for
    /// [`crate::rigid3d::interference`], [`crate::rigid3d::clearance`] and a
    /// motion that stops where bodies touch
    /// ([`crate::rigid3d::Motion::stop_at_contact`]); none takes them away.
    /// `false`, changing nothing, for a component that is not there or a
    /// shape that is not right ([`crate::rigid3d::Shape::defect`]). Changes
    /// no structure: what is solved is as it was.
    ///
    /// ```
    /// use gcs::rigid3d::{clearance, ConstraintSystem, Shape};
    /// use glam::{DQuat, DVec3};
    ///
    /// let mut system = ConstraintSystem::with_components(2);
    /// let ball = |radius| vec![Shape::Sphere { center: DVec3::ZERO, radius }];
    /// assert!(system.set_shapes(0, ball(1.0)));
    /// assert!(system.set_shapes(1, ball(0.5)));
    /// let positions = [DVec3::ZERO, DVec3::new(3.0, 0.0, 0.0)];
    /// let gap = clearance(&system, &positions, &[DQuat::IDENTITY; 2], 0, 1).unwrap();
    /// assert!((gap.distance - 1.5).abs() < 1e-12);
    /// ```
    pub fn set_shapes(&mut self, id: ComponentId, shapes: Vec<super::collide::Shape>) -> bool {
        if id >= self.num_components || self.is_component_removed(id) {
            return false;
        }
        if shapes.iter().any(|s| s.defect().is_some()) {
            return false;
        }
        if !shapes.is_empty() || id < self.shapes.len() {
            self.shapes
                .resize(self.num_components.max(self.shapes.len()), Vec::new());
            self.shapes[id] = shapes;
        }
        while self.shapes.last().is_some_and(Vec::is_empty) {
            self.shapes.pop();
        }
        true
    }

    /// The shapes component `id` carries ([`ConstraintSystem::set_shapes`]).
    pub fn shapes(&self, id: ComponentId) -> &[super::collide::Shape] {
        self.shapes.get(id).map_or(&[], Vec::as_slice)
    }

    /// How many times as large as drawn component `id` is: 1 unless
    /// [`ConstraintSystem::set_component_scale`] says otherwise.
    pub fn component_scale(&self, id: ComponentId) -> f64 {
        self.scales.get(id).copied().unwrap_or(1.0)
    }

    /// Whether some component is scaled.
    pub(crate) fn is_scaled(&self) -> bool {
        self.scales.iter().any(|&s| s != 1.0)
    }

    /// How many times as large as drawn profile `profile` is read: of a copy
    /// on a scaled body in the system as it is solved.
    pub(crate) fn profile_scale(&self, profile: usize) -> f64 {
        self.profile_scales.get(profile).copied().unwrap_or(1.0)
    }

    /// Add a component. Returns its id.
    pub fn add_component(&mut self) -> ComponentId {
        self.num_components += 1;
        self.revision += 1;
        self.num_components - 1
    }

    /// Add a constraint. Returns its index, which stays valid for the life
    /// of the system: removing other constraints does not shift it.
    ///
    /// # Panics
    ///
    /// If `constraint` does not fit the system
    /// ([`ConstraintSystem::check_constraint`]), which would make a solve or
    /// a query panic later or answer nonsense;
    /// [`ConstraintSystem::try_add_constraint`] says what is wrong instead.
    pub fn add_constraint(&mut self, constraint: Constraint) -> usize {
        match self.try_add_constraint(constraint) {
            Ok(index) => index,
            Err(errors) => panic!("{}", crate::edit::listed(&errors)),
        }
    }

    /// [`ConstraintSystem::add_constraint`], or what is wrong with
    /// `constraint` ([`ConstraintSystem::check_constraint`]), adding nothing.
    pub fn try_add_constraint(
        &mut self,
        constraint: Constraint,
    ) -> Result<usize, Vec<AssemblyError>> {
        self.check_constraint(&constraint)?;
        self.constraints.push(constraint);
        self.states
            .resize(self.constraints.len(), ConstraintState::Active);
        self.revision += 1;
        Ok(self.constraints.len() - 1)
    }

    /// Checks `constraint` as [`ConstraintSystem::validate`] would once it
    /// were added, and adds nothing: the components it names are there and not
    /// removed, the joints it names are there with the coordinates it is
    /// about, and its numbers are finite and its directions of some length.
    /// The errors name it by the index it would have.
    pub fn check_constraint(&self, constraint: &Constraint) -> Result<(), Vec<AssemblyError>> {
        let mut errors = Vec::new();
        self.constraint_defects(self.constraints.len(), constraint, &mut errors);
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// Whether constraint `index` is enforced, suppressed or removed; one
    /// that is not there is as good as removed.
    pub fn constraint_state(&self, index: usize) -> ConstraintState {
        if index >= self.constraints.len() {
            return ConstraintState::Removed;
        }
        self.states.get(index).copied().unwrap_or_default()
    }

    /// Panics unless there are `positions` and `rotations` for every
    /// component slot (see the `# Panics` of what takes poses).
    pub(crate) fn assert_poses(&self, positions: usize, rotations: usize) {
        let count = self.num_components;
        assert!(
            positions == count && rotations == count,
            "{positions} positions and {rotations} rotations for {count} components"
        );
    }

    /// Whether constraint `index` is enforced: active itself, and so is every
    /// joint it names.
    pub fn is_active(&self, index: usize) -> bool {
        let active = |index| self.constraint_state(index) == ConstraintState::Active;
        active(index)
            && self.constraints[index]
                .kind
                .joints()
                .all(|(joint, _)| active(joint))
    }

    /// The plans of the grounded equations `eqs` of this system (see
    /// [`crate::system::PlanCache`]), made at `params` unless they are kept for
    /// the system as it stands: for its topology revision and a digest of what
    /// the structure is read from besides, which a host may edit directly (per
    /// constraint slot: how many equations it has, the bodies it is of, and
    /// whether it grounds one).
    pub(crate) fn kept_plans(
        &self,
        eqs: &super::equations::RigidEquations<'_>,
        params: &[f64],
    ) -> std::sync::Arc<crate::system::Plans> {
        use crate::system::Equations as _;
        let mut digest = crate::system::Digest::new();
        digest.mix(self.num_components as u64);
        digest.mix(self.constraints.len() as u64);
        digest.mix(self.states.len() as u64);
        digest.mix(self.removed.len() as u64);
        for (index, constraint) in self.constraints.iter().enumerate() {
            digest.mix(eqs.equation_count(index) as u64);
            let grounds = matches!(
                constraint.kind,
                ConstraintKind::Fixed {
                    orientation: Some(_),
                    ..
                }
            );
            digest.mix(u64::from(grounds));
            for body in self.bodies_of(index) {
                digest.mix(body as u64);
            }
        }
        let key = (self.revision, digest.value());
        self.plans
            .get(key, || crate::system::Plans::new(eqs, params))
    }

    /// The components constraint `index` acts on: those it names, and those
    /// that the joints it names are between. One can be there twice. None
    /// for a constraint that is not there.
    pub fn bodies_of(&self, index: usize) -> impl Iterator<Item = ComponentId> + '_ {
        let own = self.constraints.get(index).map(|c| &c.kind);
        let joints = (own.into_iter())
            .flat_map(|own| own.joints())
            .filter_map(|(joint, _)| self.constraints.get(joint));
        (own.into_iter().flat_map(|own| own.bodies()))
            .chain(joints.flat_map(|joint| joint.kind.bodies()))
    }

    /// The joint at `index`, if it is one and has this coordinate.
    fn joint_with(&self, index: usize, coordinate: Coordinate) -> Option<Between> {
        let kind = self.constraints.get(index)?.kind;
        let ConstraintKind::Joint { joint, .. } = kind else {
            return None;
        };
        kind.between().filter(|_| joint.has_coordinate(coordinate))
    }

    /// The joints that a drive, a gear or a rack names, with the coordinates it
    /// is about: `None` unless all of them have those.
    pub(crate) fn coordinates_of(&self, index: usize) -> Option<Vec<(Between, Coordinate)>> {
        let named = self.constraints[index].kind.joints();
        named
            .map(|(joint, what)| Some((self.joint_with(joint, what)?, what)))
            .collect()
    }

    /// Where a joint stands at the given poses: the coordinate of the joint at
    /// `index`. `None` for a constraint that is no joint, and for a coordinate
    /// that joint does not have.
    pub fn joint_coordinate(
        &self,
        index: usize,
        coordinate: Coordinate,
        positions: &[Point3],
        rotations: &[DQuat],
    ) -> Option<f64> {
        if self.is_scaled() {
            // Of the frames as large as their bodies.
            let scaled = self.scaled_form();
            return scaled.joint_coordinate(index, coordinate, positions, rotations);
        }
        let between = self.joint_with(index, coordinate)?;
        let count = self.num_components;
        if positions.len() != count || rotations.len() != count {
            return None;
        }
        Some(between.coordinate(coordinate, positions, rotations))
    }

    /// The enforced constraints, each with its index.
    pub fn active_constraints(&self) -> impl Iterator<Item = (usize, &Constraint)> {
        self.constraints
            .iter()
            .enumerate()
            .filter(|(index, _)| self.is_active(*index))
    }

    /// Delete constraint `index`, and with a joint what names it. Its slot
    /// stays (so other indices do not shift) but it is never enforced again.
    /// Returns `false` if it was already removed.
    pub fn remove_constraint(&mut self, index: usize) -> bool {
        let removed = self.set_state(index, ConstraintState::Removed);
        for other in 0..self.constraints.len() {
            let mut named = self.constraints[other].kind.joints();
            if named.any(|(joint, _)| joint == index) {
                self.set_state(other, ConstraintState::Removed);
            }
        }
        removed
    }

    /// Enforce constraint `index` (`true`) or keep it without enforcing it
    /// (`false`). A suppressed dimension is a reference dimension: nothing
    /// drives it, and [`ConstraintSystem::measure`] reads what it currently
    /// is. Returns `false`, changing nothing, for a removed constraint.
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> bool {
        if self.constraint_state(index) == ConstraintState::Removed {
            return false;
        }
        self.set_state(
            index,
            if enabled {
                ConstraintState::Active
            } else {
                ConstraintState::Suppressed
            },
        );
        true
    }

    /// Put a different constraint in slot `index` and make it active.
    ///
    /// # Panics
    ///
    /// If there is no slot `index`, `constraint` does not fit the system (as
    /// [`ConstraintSystem::add_constraint`] panics), or a drive, a gear or a
    /// limit on the joint there would no longer fit;
    /// [`ConstraintSystem::try_replace_constraint`] says what is wrong
    /// instead.
    pub fn replace_constraint(&mut self, index: usize, constraint: Constraint) {
        if let Err(errors) = self.try_replace_constraint(index, constraint) {
            panic!("{}", crate::edit::listed(&errors));
        }
    }

    /// [`ConstraintSystem::replace_constraint`], or what is wrong, changing
    /// nothing: [`AssemblyError::ConstraintOutOfRange`] for a slot that is
    /// not there, what [`ConstraintSystem::check_constraint`] finds in
    /// `constraint` (named by `index`), or in what names the joint there and
    /// would no longer find its coordinate.
    pub fn try_replace_constraint(
        &mut self,
        index: usize,
        constraint: Constraint,
    ) -> Result<(), Vec<AssemblyError>> {
        if index >= self.constraints.len() {
            return Err(vec![AssemblyError::ConstraintOutOfRange {
                constraint: index,
            }]);
        }
        let mut errors = Vec::new();
        self.constraint_defects(index, &constraint, &mut errors);
        if !errors.is_empty() {
            return Err(errors);
        }
        let was = std::mem::replace(&mut self.constraints[index], constraint);
        let naming = (0..self.constraints.len()).filter(|&other| {
            self.constraint_state(other) != ConstraintState::Removed
                && self.constraints[other]
                    .kind
                    .joints()
                    .any(|(joint, _)| joint == index)
        });
        for other in naming.collect::<Vec<_>>() {
            self.constraint_defects(other, &self.constraints[other], &mut errors);
        }
        if !errors.is_empty() {
            self.constraints[index] = was;
            return Err(errors);
        }
        self.states
            .resize(self.constraints.len(), ConstraintState::Active);
        self.states[index] = ConstraintState::Active;
        self.revision += 1;
        Ok(())
    }

    /// The driving value of dimensional constraint `index` (see
    /// [`ConstraintKind::value`]); `None` also for one that is not there.
    pub fn constraint_value(&self, index: usize) -> Option<f64> {
        self.constraints.get(index)?.kind.value()
    }

    /// Change the driving value of dimensional constraint `index` in place.
    /// Nothing moves until the next solve; solving from the poses of the
    /// last one ([`ConstraintSolver::solve_from`][crate::rigid3d::ConstraintSolver::solve_from])
    /// continues from where the assembly stands. Returns `false` for a
    /// constraint without a scalar value, for one that is not there, and for
    /// a value that is not finite.
    ///
    /// This does not change which bodies any constraint joins, so
    /// [`ConstraintSystem::topology_revision`] stays the same.
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> bool {
        let there = self.constraints.get_mut(index);
        value.is_finite() && there.is_some_and(|c| c.kind.set_value(value))
    }

    /// What dimensional constraint `index` measures at the given poses,
    /// whatever its state (see [`ConstraintKind::measure`]); of a drive or a
    /// limit, the coordinate of its joint. `None` also for one that is not
    /// there.
    ///
    /// # Panics
    ///
    /// Unless there is one position and one rotation per component slot (the
    /// removed ones included: [`ConstraintSystem::num_components`]).
    pub fn measure(&self, index: usize, positions: &[Point3], rotations: &[DQuat]) -> Option<f64> {
        self.assert_poses(positions.len(), rotations.len());
        if self.is_scaled() {
            // Of what is drawn as large as its body.
            return self.scaled_form().measure(index, positions, rotations);
        }
        match self.constraints.get(index)?.kind {
            ConstraintKind::Drive {
                joint, coordinate, ..
            }
            | ConstraintKind::Limit {
                joint, coordinate, ..
            } => self.joint_coordinate(joint, coordinate, positions, rotations),
            // The offset as the coordinates are, within a period.
            kind @ ConstraintKind::Coupling {
                joint1,
                coordinate1,
                joint2,
                coordinate2,
                ratio,
                ..
            } => {
                let one = self.joint_coordinate(joint1, coordinate1, positions, rotations)?;
                let two = self.joint_coordinate(joint2, coordinate2, positions, rotations)?;
                let of = self.coordinates_of(index)?;
                let period = kind.couple(&of)?.period;
                let offset = two - ratio * one;
                Some(if period > 0.0 {
                    offset - (offset / period).round() * period
                } else {
                    offset
                })
            }
            kind @ ConstraintKind::Cam { profile, .. } => {
                let curve = self.profiles.get(profile)?;
                let by = self.profile_scale(profile);
                Some(super::profile::measure(
                    &kind, curve, by, positions, rotations,
                ))
            }
            kind => kind.measure(positions, rotations),
        }
    }

    fn set_state(&mut self, index: usize, state: ConstraintState) -> bool {
        if index >= self.constraints.len() {
            return false;
        }
        self.states
            .resize(self.constraints.len(), ConstraintState::Active);
        if self.states[index] == state {
            return false;
        }
        self.states[index] = state;
        if state == ConstraintState::Removed {
            self.names.forget_constraint(index);
            for sub in &mut self.subassemblies {
                for c in &mut sub.constraints {
                    if *c == Some(index) {
                        *c = None;
                    }
                }
            }
        }
        self.revision += 1;
        true
    }

    /// Delete a component together with every constraint that refers to
    /// it. Returns the indices of the constraints removed with it (none for
    /// a component that is not there or was removed already).
    ///
    /// The component's slot stays (so other ids do not shift, and the pose
    /// arrays keep their length); it is no longer solved for and no longer
    /// counts as six freedoms.
    pub fn remove_component(&mut self, id: ComponentId) -> Vec<usize> {
        self.removed.resize(self.num_components, false);
        if self.removed.get(id) != Some(&false) {
            return Vec::new();
        }
        self.removed[id] = true;
        self.names.forget_entity(id);
        for members in &mut self.rigid_groups {
            members.retain(|m| m.body != id);
        }
        for sub in &mut self.subassemblies {
            for b in &mut sub.bodies {
                if *b == Some(id) {
                    *b = None;
                }
            }
        }
        self.revision += 1;

        let dependents: Vec<usize> = (0..self.constraints.len())
            .filter(|&index| self.constraint_state(index) != ConstraintState::Removed)
            .filter(|&index| self.bodies_of(index).any(|body| body == id))
            .collect();
        for &index in &dependents {
            self.set_state(index, ConstraintState::Removed);
        }
        dependents
    }

    /// What of how it is stored does not fit together, in words, as
    /// [`crate::Sketch`] has it.
    #[cfg(feature = "serde")]
    pub(crate) fn malformed(&self) -> Vec<String> {
        let longer = crate::edit::longer;
        let (constraints, components) = (self.constraints.len(), self.num_components);
        [
            longer(
                "constraint states",
                self.states.len(),
                "constraints",
                constraints,
            ),
            longer("removals", self.removed.len(), "components", components),
            longer("scales", self.scales.len(), "components", components),
            longer("shapes", self.shapes.len(), "components", components),
        ]
        .into_iter()
        .flatten()
        .chain((self.shapes.iter().enumerate()).flat_map(|(b, shapes)| {
            (shapes.iter().enumerate()).filter_map(move |(k, s)| {
                s.defect()
                    .map(|why| format!("shape {k} of component {b} {why}"))
            })
        }))
        .chain(
            (self.scales.iter().enumerate())
                .filter(|(_, s)| !(s.is_finite() && **s > 0.0))
                .map(|(b, s)| format!("component {b} is {s} times as large as drawn")),
        )
        .chain(
            (self.rigid_groups.iter().enumerate()).flat_map(|(g, members)| {
                (members.iter().filter(move |m| m.body >= components)).map(move |m| {
                    format!("rigid group {g} has component {}, of {components}", m.body)
                })
            }),
        )
        .chain(self.names.misfits(
            |body| body < components && !self.is_component_removed(body),
            |index| index < constraints && self.constraint_state(index) != ConstraintState::Removed,
        ))
        .collect()
    }

    /// Whether component `id` has been removed.
    pub fn is_component_removed(&self, id: ComponentId) -> bool {
        self.removed.get(id).copied().unwrap_or(false)
    }

    /// Names body `id` `name`, as [`crate::Sketch::set_entity_name`] names an
    /// entity: the bodies are the entities of an assembly's names.
    pub fn set_component_name(
        &mut self,
        id: ComponentId,
        name: impl Into<String>,
    ) -> Result<(), NameError> {
        if id >= self.num_components || self.is_component_removed(id) {
            return Err(NameError::NoSuch);
        }
        self.names.set_entity(id, name.into())
    }

    /// Names constraint `index` `name` (see
    /// [`ConstraintSystem::set_component_name`]).
    pub fn set_constraint_name(
        &mut self,
        index: usize,
        name: impl Into<String>,
    ) -> Result<(), NameError> {
        if index >= self.constraints.len()
            || self.constraint_state(index) == ConstraintState::Removed
        {
            return Err(NameError::NoSuch);
        }
        self.names.set_constraint(index, name.into())
    }

    /// The names of the bodies (as its entities) and the constraints.
    pub fn names(&self) -> &Names {
        &self.names
    }

    /// Takes out the slots of the components (bodies) and constraints that
    /// were removed, and numbers what is left anew, in the order it was (see
    /// [`crate::Sketch::compact`]): the `entities` of the result are the
    /// bodies. The poses are the host's to renumber:
    /// [`Renumbering::kept`](crate::Renumbering::kept) takes those of the
    /// bodies that are left out of a list of old ones. A constraint left on a
    /// body that is not there, or naming a joint that is not, goes too. The
    /// topology revision moves.
    pub fn compact(&mut self) -> crate::edit::Renumbering {
        let mut body_of: Vec<Option<ComponentId>> = vec![None; self.num_components];
        let mut bodies = 0;
        for (body, new) in body_of.iter_mut().enumerate() {
            if !self.is_component_removed(body) {
                *new = Some(bodies);
                bodies += 1;
            }
        }
        let there = |b: ComponentId| body_of.get(b).copied().flatten().is_some();
        let count = self.constraints.len();
        let mut kept: Vec<bool> = (0..count)
            .map(|index| {
                self.constraint_state(index) != ConstraintState::Removed
                    && self.bodies_of(index).all(there)
            })
            .collect();
        // (A joint names no joint: one pass sees every one that is kept.)
        for index in 0..count {
            let mut named = self.constraints[index].kind.joints();
            if named.any(|(joint, _)| !kept.get(joint).copied().unwrap_or(false)) {
                kept[index] = false;
            }
        }
        let mut constraint_of: Vec<Option<usize>> = vec![None; count];
        let mut next = 0;
        for (index, new) in constraint_of.iter_mut().enumerate() {
            if kept[index] {
                *new = Some(next);
                next += 1;
            }
        }
        let (mut constraints, mut states) = (Vec::new(), Vec::new());
        for (index, c) in self.constraints.iter().enumerate() {
            if !kept[index] {
                continue;
            }
            let mut kind = c
                .kind
                .map_bodies(|b| body_of[b].expect("its bodies are there"));
            kind.renumber_joints(&mut |j| constraint_of[j].expect("its joints are there"));
            constraints.push(Constraint { kind });
            states.push(self.constraint_state(index));
        }
        (self.constraints, self.states) = (constraints, states);
        if self.is_scaled() {
            let kept = (body_of.iter().enumerate()).filter(|(_, new)| new.is_some());
            self.scales = kept.map(|(b, _)| self.component_scale(b)).collect();
        } else {
            self.scales.clear();
        }
        if !self.shapes.is_empty() {
            let kept = (body_of.iter().enumerate()).filter(|(_, new)| new.is_some());
            self.shapes = kept.map(|(b, _)| self.shapes(b).to_vec()).collect();
            while self.shapes.last().is_some_and(Vec::is_empty) {
                self.shapes.pop();
            }
        }
        self.num_components = bodies;
        self.removed.clear();
        self.riding.clear();
        for members in &mut self.rigid_groups {
            members.retain(|m| body_of.get(m.body).copied().flatten().is_some());
            for m in members.iter_mut() {
                m.body = body_of[m.body].expect("kept");
            }
        }
        for sub in &mut self.subassemblies {
            for b in &mut sub.bodies {
                *b = b.and_then(|b| body_of.get(b).copied().flatten());
            }
            for c in &mut sub.constraints {
                *c = c.and_then(|c| constraint_of.get(c).copied().flatten());
            }
        }
        self.revision += 1;
        let renumbering = crate::edit::Renumbering {
            entities: body_of,
            constraints: constraint_of,
        };
        self.names.renumber(&renumbering);
        renumbering
    }

    /// A counter that changes whenever the structure of the system does: a
    /// component or constraint added or removed, a constraint enabled,
    /// suppressed or replaced. Changing a dimension value leaves it alone,
    /// so anything derived from the structure alone (the clusters, for one)
    /// can be kept while it holds.
    pub fn topology_revision(&self) -> u64 {
        self.revision
    }

    /// Check the model for defects that would make a solve meaningless or
    /// panic: constraints referring to components that do not exist or
    /// were removed, drives and gears of what is no joint, non-finite numbers, directions or rotations of zero
    /// length, and constraints with one component on both sides. Removed
    /// constraints are not checked.
    pub fn validate(&self) -> Result<(), Vec<AssemblyError>> {
        let mut errors = Vec::new();
        for (constraint, c) in self.constraints.iter().enumerate() {
            if self.constraint_state(constraint) == ConstraintState::Removed {
                continue;
            }
            self.constraint_defects(constraint, c, &mut errors);
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// What is wrong with `c` as constraint `constraint`, onto `errors` (see
    /// [`ConstraintSystem::validate`]).
    fn constraint_defects(
        &self,
        constraint: usize,
        c: &Constraint,
        errors: &mut Vec<AssemblyError>,
    ) {
        for component in c.kind.bodies() {
            if component >= self.num_components {
                errors.push(AssemblyError::ComponentOutOfRange {
                    constraint,
                    component,
                });
            } else if self.is_component_removed(component) {
                errors.push(AssemblyError::ComponentRemoved {
                    constraint,
                    component,
                });
            }
        }
        // (Two of a symmetric mate's three may be one: a body's two faces
        // mirrored in a plane of another centre it on that plane.)
        let mut bodies = c.kind.bodies();
        if let (Some(first), Some(second)) = (bodies.next(), bodies.next()) {
            if first == second && bodies.all(|third| third == first) {
                errors.push(AssemblyError::SameComponent {
                    constraint,
                    component: first,
                });
            }
        }
        for (joint, coordinate) in c.kind.joints() {
            let gone = self.constraint_state(joint) == ConstraintState::Removed;
            if gone || self.joint_with(joint, coordinate).is_none() {
                errors.push(AssemblyError::NoSuchCoordinate { constraint, joint });
            }
        }
        if matches!(c.kind, ConstraintKind::Gear { teeth, .. } if teeth.contains(&0)) {
            errors.push(AssemblyError::NoTeeth { constraint });
        }
        let ranged = matches!(
            c.kind,
            ConstraintKind::Limit { .. }
                | ConstraintKind::Mate {
                    relation: Relation::TouchWithin { .. } | Relation::AngleWithin { .. },
                    ..
                }
        );
        let no_range = ranged && c.kind.range().is_none();
        if no_range {
            errors.push(AssemblyError::NoRange { constraint });
        }
        if let Some(profile) = c.kind.profile() {
            if profile >= self.profiles.len() {
                errors.push(AssemblyError::NoSuchProfile {
                    constraint,
                    profile,
                });
            }
        }
        if matches!(c.kind, ConstraintKind::Cam { radius, .. } if radius < 0.0) {
            errors.push(AssemblyError::NegativeRadius { constraint });
        }
        // A group is carried on one body: the origin of one of its bodies
        // may be held without its orientation.
        if let ConstraintKind::Fixed {
            body,
            orientation: None,
            ..
        } = c.kind
        {
            let group = self.rigid_group_of(body).map(|g| self.rigid_group(g));
            let other = (self.active_constraints()).find(|&(index, other)| {
                index != constraint
                    && matches!(other.kind, ConstraintKind::Fixed { body: b, orientation: None, .. }
                        if b != body && group.is_some_and(|g| g.iter().any(|m| m.body == b)))
            });
            if let Some((other, _)) = other {
                errors.push(AssemblyError::OriginHeldInGroup { constraint, other });
            }
        }
        let finite = c.kind.has_finite_values();
        let mate = matches!(c.kind, ConstraintKind::Mate { .. });
        let mirror = matches!(c.kind, ConstraintKind::Symmetric { .. });
        let unmade = (mate && c.kind.mated().is_none()) || (mirror && c.kind.mirrored().is_none());
        if finite && !no_range && unmade {
            errors.push(AssemblyError::NoSuchMate { constraint });
        }
        if !finite {
            errors.push(AssemblyError::NonFiniteValue { constraint });
        } else if !c.kind.has_usable_directions() {
            errors.push(AssemblyError::ZeroLength { constraint });
        }
    }

    /// Get the maximum possible DOF (6 per component that has not been
    /// removed).
    pub fn max_dof(&self) -> usize {
        self.live_components() * 6
    }

    /// Number of components that have not been removed.
    pub fn live_components(&self) -> usize {
        (0..self.num_components)
            .filter(|&id| !self.is_component_removed(id))
            .count()
    }

    /// Per column of the pose parameterization (six per component slot):
    /// held, because its component has been removed, or (in the system as it
    /// is solved) another of its rigid group carries it.
    pub(crate) fn held_columns(&self) -> Vec<bool> {
        (0..self.num_components)
            .flat_map(|id| {
                let riding = self.riding.get(id).copied().unwrap_or(false);
                [self.is_component_removed(id) || riding; 6]
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fixed_constraint() {
        let c = Constraint::fixed(1, DVec3::ZERO);
        assert_eq!(c.constraint_type(), ConstraintType::Fixed);
        assert_eq!(c.dof_removed(), 3);
        assert_eq!((c.component1(), c.component2()), (Some(1), None));
    }

    #[test]
    fn test_fixed_with_orientation_dof() {
        let c = Constraint::fixed_with_orientation(0, DVec3::ZERO, DQuat::IDENTITY);
        assert_eq!(c.dof_removed(), 6);
        assert!(matches!(
            c.kind,
            ConstraintKind::Fixed {
                orientation: Some(_),
                ..
            }
        ));
    }

    #[test]
    fn test_coincident_constraint() {
        let c = Constraint::coincident(1, DVec3::ZERO, 2, DVec3::new(1.0, 0.0, 0.0));
        assert_eq!(c.constraint_type(), ConstraintType::Coincident);
        assert_eq!(c.dof_removed(), 3);
        assert_eq!((c.component1(), c.component2()), (Some(1), Some(2)));
    }

    #[test]
    fn test_constraint_system() {
        let mut system = ConstraintSystem::with_components(3);
        system.add_constraint(Constraint::fixed(1, DVec3::ZERO));
        system.add_constraint(Constraint::coincident(
            1,
            DVec3::ZERO,
            2,
            DVec3::new(1.0, 0.0, 0.0),
        ));

        assert_eq!(system.constraints.len(), 2);
        assert_eq!(system.max_dof(), 18);
        // A body that is not there is refused, and nothing is added.
        let past = Constraint::coincident(1, DVec3::ZERO, 3, DVec3::ZERO);
        assert_eq!(
            system.try_add_constraint(past),
            Err(vec![AssemblyError::ComponentOutOfRange {
                constraint: 2,
                component: 3
            }])
        );
        assert_eq!(system.constraints.len(), 2);
    }

    /// Every kind names its bodies, and renumbering reaches all of them.
    #[test]
    fn bodies_are_named_and_renumbered() {
        let d = DVec3::X;
        let frame = Frame::new(d, DQuat::IDENTITY);
        let kinds = [
            Constraint::fixed(3, d).kind,
            Constraint::fixed_with_orientation(3, d, DQuat::IDENTITY).kind,
            Constraint::coincident(3, d, 5, d).kind,
            Constraint::distance(3, d, 5, d, 1.0).kind,
            Constraint::angle(3, d, 5, d, 1.0).kind,
            Constraint::parallel(3, d, 5, d).kind,
            Constraint::perpendicular(3, d, 5, d).kind,
            Constraint::concentric(3, d, d, 5, d, d).kind,
            Constraint::point_on_plane(3, d, d, 5, d).kind,
            Constraint::lock(3, 5, d, DQuat::IDENTITY).kind,
            Constraint::joint(3, frame, 5, frame, Joint::Ball).kind,
            Constraint::drive(3, Coordinate::Angle, 1.0).kind,
        ];
        for kind in kinds {
            let named: Vec<ComponentId> = kind.bodies().collect();
            let want: &[ComponentId] = match kind.constraint_type() {
                ConstraintType::Fixed => &[3],
                ConstraintType::Drive => &[],
                _ => &[3, 5],
            };
            assert_eq!(named, want, "{kind:?}");
            let moved = kind.map_bodies(|body| body + 10);
            let want: Vec<ComponentId> = want.iter().map(|body| body + 10).collect();
            assert_eq!(moved.bodies().collect::<Vec<_>>(), want, "{kind:?}");
            assert_eq!(moved.constraint_type(), kind.constraint_type());
            assert_eq!(moved.dof_removed(), kind.dof_removed());
        }
    }
}
