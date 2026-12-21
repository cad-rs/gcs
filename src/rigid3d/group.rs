//! Rigid groups and sub-assemblies.
//!
//! A **rigid group** is bodies that move as one: each keeps the pose it has
//! in the group's frame, which is where it stood against the others when the
//! group was made ([`ConstraintSystem::add_rigid_group`]). The bodies stay
//! bodies of the system, with their ids, their names and their poses, and
//! the constraints on them stay as they were added; a solve and a diagnosis
//! take the group as one body. One of its bodies stands for it (the one
//! whose origin a `Fixed` without an orientation holds, else the first):
//! every constraint on another body of the group is carried onto that one,
//! its points, directions, frames and faces put in that body's frame, and
//! the others are no unknowns. After a solve each of them is put where the
//! group has it ([`ConstraintSystem::place_members`]). So a group of fifty
//! bodies is six unknowns, not three hundred, and its own constraints are
//! not solved again.
//!
//! A constraint between two bodies of one group is then a constraint of a
//! body with itself: it holds or it does not, whatever the group does, and
//! the diagnosis reads it as redundant where it holds.
//!
//! A **sub-assembly** is another system put into this one
//! ([`ConstraintSystem::add_subassembly`]): its bodies become bodies of this
//! one, placed by a frame, and its constraints constraints of this one, with
//! its names under its own name (`arm/hinge`). Put in rigid, its bodies are
//! one rigid group and its constraints come in suppressed: it is solved as
//! it stands. Put in flexible, its constraints are enforced, and it moves as
//! they let it. Either way it comes in free: what it grounds holds its
//! bodies to each other, not to this system's world (the bodies it pins in
//! full are a rigid group, its base), and the constraints of this system
//! place it. [`ConstraintSystem::subassemblies`] says what each of its bodies
//! and constraints became, and [`ConstraintSystem::subassembly_of_body`] and
//! [`ConstraintSystem::subassembly_of_constraint`] read a report of this
//! system back into it.

use std::borrow::Cow;

use glam::{DQuat, DVec3};

use super::constraint::{AssemblyError, ComponentId, Constraint, ConstraintKind, ConstraintSystem};
use super::joint::Frame;
use super::mate::Face;
use super::Point3;
use crate::edit::ConstraintState;
use crate::names::NameError;

/// A body of a rigid group, and its pose in the group's frame.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Member {
    /// The body.
    pub body: ComponentId,
    /// Where its origin is in the group's frame.
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
    pub position: Point3,
    /// How it is turned in the group's frame.
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 4]"))]
    pub rotation: DQuat,
}

/// What a sub-assembly put in with [`ConstraintSystem::add_subassembly`]
/// became.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct SubAssembly {
    /// Its name; the names of its bodies and constraints are under it.
    pub name: String,
    /// Whether it came in rigid.
    pub rigid: bool,
    /// Per body of it, by its id there: the body it became (`None` for one
    /// that was removed there, or has been here since).
    pub bodies: Vec<Option<ComponentId>>,
    /// Per constraint of it, by its slot there: the constraint it became
    /// (`None` for one that was removed there, or has been here since).
    pub constraints: Vec<Option<usize>>,
    /// The rigid group it is (rigid), or its base is (flexible): `None` for a
    /// flexible one that grounds fewer than two bodies.
    pub group: Option<usize>,
}

/// What [`ConstraintSystem::add_subassembly`] did: the sub-assembly's place
/// in [`ConstraintSystem::subassemblies`], and the poses of the bodies it
/// added, in the order of their ids (they come after every body there was).
#[derive(Debug, Clone, PartialEq)]
pub struct Inserted {
    /// The sub-assembly's place in [`ConstraintSystem::subassemblies`].
    pub subassembly: usize,
    /// Where each body it added is.
    pub positions: Vec<Point3>,
    /// How each body it added is turned.
    pub rotations: Vec<DQuat>,
}

/// Why a rigid group or a sub-assembly was not made.
#[derive(Debug, Clone, PartialEq)]
pub enum GroupError {
    /// There is no such body, or it was removed.
    NoSuchComponent(ComponentId),
    /// A body is in a rigid group already.
    InGroup {
        /// The body.
        component: ComponentId,
        /// Its group.
        group: usize,
    },
    /// A group needs two bodies at least.
    TooFew,
    /// The origins of two of the bodies are held, each by a `Fixed` without
    /// an orientation (these constraints): a group can stand on one.
    OriginsHeld([usize; 2]),
    /// A pose given is not finite, or a rotation has no length.
    BadPose(ComponentId),
    /// The sub-assembly does not fit together (see
    /// [`ConstraintSystem::validate`]).
    Invalid(Vec<AssemblyError>),
    /// A name of the sub-assembly's, under its own name, cannot be given:
    /// the name and why.
    Name(String, NameError),
}

impl std::fmt::Display for GroupError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            GroupError::NoSuchComponent(c) => write!(f, "there is no component {c}"),
            GroupError::InGroup { component, group } => {
                write!(f, "component {component} is in rigid group {group} already")
            }
            GroupError::TooFew => write!(f, "a rigid group needs two components at least"),
            GroupError::OriginsHeld([a, b]) => write!(
                f,
                "constraints {a} and {b} each hold the origin of a component of the group"
            ),
            GroupError::BadPose(c) => write!(f, "the pose of component {c} is not finite"),
            GroupError::Invalid(errors) => write!(f, "{}", crate::edit::listed(errors)),
            GroupError::Name(name, why) => write!(f, "{name}: {why}"),
        }
    }
}

impl std::error::Error for GroupError {}

/// A pose: a rotation, then a translation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Pose {
    pub(crate) t: DVec3,
    pub(crate) q: DQuat,
}

impl Pose {
    const IDENTITY: Pose = Pose {
        t: DVec3::ZERO,
        q: DQuat::IDENTITY,
    };

    fn of(member: &Member) -> Self {
        Pose {
            t: member.position,
            q: member.rotation,
        }
    }

    /// This, then `other` in its frame.
    fn then(self, other: Pose) -> Pose {
        Pose {
            t: self.t + self.q * other.t,
            q: (self.q * other.q).normalize(),
        }
    }

    fn inverse(self) -> Pose {
        let q = self.q.inverse();
        Pose {
            t: -(q * self.t),
            q,
        }
    }

    pub(crate) fn point(self, p: Point3) -> Point3 {
        self.t + self.q * p
    }

    fn dir(self, d: DVec3) -> DVec3 {
        self.q * d
    }

    fn frame(self, f: Frame) -> Frame {
        Frame {
            origin: self.point(f.origin),
            rotation: (self.q * f.rotation).normalize(),
        }
    }

    fn face(self, f: Face) -> Face {
        match f {
            Face::Plane { origin, normal } => Face::Plane {
                origin: self.point(origin),
                normal: self.dir(normal),
            },
            Face::Cylinder {
                origin,
                axis,
                radius,
            } => Face::Cylinder {
                origin: self.point(origin),
                axis: self.dir(axis),
                radius,
            },
            Face::Sphere { center, radius } => Face::Sphere {
                center: self.point(center),
                radius,
            },
            Face::Cone {
                origin,
                axis,
                radius,
                angle,
            } => Face::Cone {
                origin: self.point(origin),
                axis: self.dir(axis),
                radius,
                angle,
            },
            Face::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => Face::Torus {
                center: self.point(center),
                axis: self.dir(axis),
                major_radius,
                minor_radius,
            },
        }
    }
}

/// Per body, the body of its group that it is carried onto and its pose in
/// that body's frame; `None` for one that is in no group, or stands for its
/// own.
pub(crate) type Carriers = Vec<Option<(ComponentId, Pose)>>;

/// Where what is drawn on a body goes in the system as it is solved: `scale`
/// times as far from the body's origin (its scale, see
/// [`ConstraintSystem::set_component_scale`]), then carried by `pose` onto
/// the body that stands for its group.
#[derive(Debug, Clone, Copy)]
struct Local {
    pose: Pose,
    scale: f64,
}

impl Local {
    fn point(self, p: Point3) -> Point3 {
        self.pose.point(p * self.scale)
    }

    fn dir(self, d: DVec3) -> DVec3 {
        self.pose.dir(d)
    }

    fn frame(self, f: Frame) -> Frame {
        self.pose.frame(f.scaled(self.scale))
    }

    fn face(self, f: Face) -> Face {
        self.pose.face(f.scaled(self.scale))
    }
}

/// `kind` with what it says of each body `scale` times as large (its scale),
/// and each body that `carry` moves carried onto the one it names: what the
/// constraint says of it, in that body's frame. (The curve of a cam or a path
/// is scaled apart: see [`ConstraintSystem::solved_form`].)
fn carried(
    kind: ConstraintKind,
    carry: &dyn Fn(ComponentId) -> Option<(ComponentId, Pose)>,
    scale: &dyn Fn(ComponentId) -> f64,
) -> ConstraintKind {
    use ConstraintKind as K;
    let on = |b: ComponentId| {
        let (r, pose) = carry(b).unwrap_or((b, Pose::IDENTITY));
        let scale = scale(b);
        (r, Local { pose, scale })
    };
    match kind {
        K::Fixed {
            body,
            position,
            orientation: Some(q),
        } => {
            let (r, o) = on(body);
            // The body there is the one it rides on there, then its pose on it.
            let at = Pose { t: position, q }.then(o.pose.inverse());
            K::Fixed {
                body: r,
                position: at.t,
                orientation: Some(at.q),
            }
        }
        // (Only the body that stands for its group has its origin held so.)
        K::Fixed { .. }
        | K::Drive { .. }
        | K::Gear { .. }
        | K::Rack { .. }
        | K::Limit { .. }
        | K::Coupling { .. } => kind,
        K::Cam {
            body1,
            frame,
            profile,
            body2,
            point,
            radius,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Cam {
                body1: b1,
                frame: o1.frame(frame),
                profile,
                body2: b2,
                point: o2.point(point),
                // (The roller is the second body's.)
                radius: radius * o2.scale,
            }
        }
        K::Path {
            body1,
            frame,
            profile,
            body2,
            point,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Path {
                body1: b1,
                frame: o1.frame(frame),
                profile,
                body2: b2,
                point: o2.point(point),
            }
        }
        K::Coincident {
            body1,
            point1,
            body2,
            point2,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Coincident {
                body1: b1,
                point1: o1.point(point1),
                body2: b2,
                point2: o2.point(point2),
            }
        }
        K::Distance {
            body1,
            point1,
            body2,
            point2,
            distance,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Distance {
                body1: b1,
                point1: o1.point(point1),
                body2: b2,
                point2: o2.point(point2),
                distance,
            }
        }
        K::Angle {
            body1,
            dir1,
            body2,
            dir2,
            angle,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Angle {
                body1: b1,
                dir1: o1.dir(dir1),
                body2: b2,
                dir2: o2.dir(dir2),
                angle,
            }
        }
        K::Parallel {
            body1,
            dir1,
            body2,
            dir2,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Parallel {
                body1: b1,
                dir1: o1.dir(dir1),
                body2: b2,
                dir2: o2.dir(dir2),
            }
        }
        K::Perpendicular {
            body1,
            dir1,
            body2,
            dir2,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Perpendicular {
                body1: b1,
                dir1: o1.dir(dir1),
                body2: b2,
                dir2: o2.dir(dir2),
            }
        }
        K::Concentric {
            body1,
            point1,
            dir1,
            body2,
            point2,
            dir2,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Concentric {
                body1: b1,
                point1: o1.point(point1),
                dir1: o1.dir(dir1),
                body2: b2,
                point2: o2.point(point2),
                dir2: o2.dir(dir2),
            }
        }
        K::PointOnPlane {
            body1,
            plane_point,
            plane_normal,
            body2,
            point,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::PointOnPlane {
                body1: b1,
                plane_point: o1.point(plane_point),
                plane_normal: o1.dir(plane_normal),
                body2: b2,
                point: o2.point(point),
            }
        }
        K::Lock {
            body1,
            body2,
            translation,
            rotation,
        } => {
            // pose2 = pose1 · lock; pose_k = pose_rk · o_k. (A lock holds
            // poses, not what is drawn on the bodies: no scale.)
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            let lock = Pose {
                t: translation,
                q: rotation,
            };
            let lock = o1.pose.then(lock).then(o2.pose.inverse());
            K::Lock {
                body1: b1,
                body2: b2,
                translation: lock.t,
                rotation: lock.q,
            }
        }
        K::Joint {
            body1,
            frame1,
            body2,
            frame2,
            joint,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Joint {
                body1: b1,
                frame1: o1.frame(frame1),
                body2: b2,
                frame2: o2.frame(frame2),
                joint,
            }
        }
        K::Mate {
            body1,
            face1,
            body2,
            face2,
            relation,
            flipped,
        } => {
            let ((b1, o1), (b2, o2)) = (on(body1), on(body2));
            K::Mate {
                body1: b1,
                face1: o1.face(face1),
                body2: b2,
                face2: o2.face(face2),
                relation,
                flipped,
            }
        }
        K::Symmetric {
            body1,
            face1,
            body2,
            face2,
            mirror_body,
            mirror,
        } => {
            let ((b1, o1), (b2, o2), (bm, om)) = (on(body1), on(body2), on(mirror_body));
            K::Symmetric {
                body1: b1,
                face1: o1.face(face1),
                body2: b2,
                face2: o2.face(face2),
                mirror_body: bm,
                mirror: om.face(mirror),
            }
        }
    }
}

/// Whether `kind` holds the origin of a body, and no orientation: of which.
fn holds_origin(kind: &ConstraintKind) -> Option<ComponentId> {
    match *kind {
        ConstraintKind::Fixed {
            body,
            orientation: None,
            ..
        } => Some(body),
        _ => None,
    }
}

impl ConstraintSystem {
    /// Makes the bodies `bodies` one rigid body (see the
    /// [module docs](crate::rigid3d::group)): from now on each keeps the pose
    /// it has against the others at `positions` and `rotations` (one per
    /// component slot, as a solve takes them), whatever they are solved with.
    /// Returns the group's number, which stays its own.
    ///
    /// # Errors
    ///
    /// A body that is not there or is in a group already, fewer than two
    /// bodies, poses that are not finite, and two bodies whose origins are
    /// held (by a `Fixed` without an orientation each: the group is carried
    /// on one of them); nothing is changed then.
    ///
    /// # Panics
    ///
    /// Unless there is one position and one rotation per component slot.
    pub fn add_rigid_group(
        &mut self,
        bodies: &[ComponentId],
        positions: &[Point3],
        rotations: &[DQuat],
    ) -> Result<usize, GroupError> {
        self.assert_poses(positions.len(), rotations.len());
        let mut seen: Vec<ComponentId> = Vec::new();
        for &b in bodies {
            if b >= self.num_components || self.is_component_removed(b) {
                return Err(GroupError::NoSuchComponent(b));
            }
            if let Some(group) = self.rigid_group_of(b) {
                return Err(GroupError::InGroup {
                    component: b,
                    group,
                });
            }
            let pose = positions[b]
                .to_array()
                .into_iter()
                .chain(rotations[b].to_array());
            if !pose.clone().all(f64::is_finite) || rotations[b].length() == 0.0 {
                return Err(GroupError::BadPose(b));
            }
            if !seen.contains(&b) {
                seen.push(b);
            }
        }
        if seen.len() < 2 {
            return Err(GroupError::TooFew);
        }
        let held: Vec<(usize, ComponentId)> = (self.active_constraints())
            .filter_map(|(index, c)| Some((index, holds_origin(&c.kind)?)))
            .filter(|(_, b)| seen.contains(b))
            .collect();
        if let Some(&(a, first)) = held.first() {
            if let Some(&(b, _)) = held.iter().find(|(_, other)| *other != first) {
                return Err(GroupError::OriginsHeld([a, b]));
            }
        }
        // The group's frame is the first body's pose.
        let frame = Pose {
            t: positions[seen[0]],
            q: rotations[seen[0]].normalize(),
        }
        .inverse();
        let members = seen
            .iter()
            .map(|&b| {
                let at = frame.then(Pose {
                    t: positions[b],
                    q: rotations[b].normalize(),
                });
                Member {
                    body: b,
                    position: at.t,
                    rotation: at.q,
                }
            })
            .collect();
        self.rigid_groups.push(members);
        self.revision += 1;
        Ok(self.rigid_groups.len() - 1)
    }

    /// Lets the bodies of rigid group `group` move apart again. `false` for
    /// a group that is not there or was taken apart already.
    pub fn remove_rigid_group(&mut self, group: usize) -> bool {
        match self.rigid_groups.get_mut(group) {
            Some(members) if !members.is_empty() => {
                members.clear();
                self.revision += 1;
                true
            }
            _ => false,
        }
    }

    /// The bodies of rigid group `group` with their poses in its frame: none
    /// for a group that is not there or was taken apart. A body removed
    /// from the system leaves its group.
    pub fn rigid_group(&self, group: usize) -> &[Member] {
        self.rigid_groups.get(group).map_or(&[], Vec::as_slice)
    }

    /// How many rigid group numbers there are, those taken apart included.
    pub fn rigid_group_count(&self) -> usize {
        self.rigid_groups.len()
    }

    /// The rigid group body `body` is in.
    pub fn rigid_group_of(&self, body: ComponentId) -> Option<usize> {
        (self.rigid_groups.iter()).position(|members| members.iter().any(|m| m.body == body))
    }

    /// The sub-assemblies put in, in order (see
    /// [`ConstraintSystem::add_subassembly`]).
    pub fn subassemblies(&self) -> &[SubAssembly] {
        &self.subassemblies
    }

    /// The sub-assembly body `body` came from, and its id there.
    pub fn subassembly_of_body(&self, body: ComponentId) -> Option<(usize, ComponentId)> {
        self.subassemblies.iter().enumerate().find_map(|(s, sub)| {
            let id = sub.bodies.iter().position(|&b| b == Some(body))?;
            Some((s, id))
        })
    }

    /// The sub-assembly constraint `index` came from, and its slot there.
    pub fn subassembly_of_constraint(&self, index: usize) -> Option<(usize, usize)> {
        self.subassemblies.iter().enumerate().find_map(|(s, sub)| {
            let slot = sub.constraints.iter().position(|&c| c == Some(index))?;
            Some((s, slot))
        })
    }

    /// Per body, what of its group it is carried onto (see [`Carriers`]).
    pub(crate) fn carriers(&self) -> Carriers {
        let mut out: Carriers = vec![None; self.num_components];
        if self.rigid_groups.iter().all(|g| g.len() < 2) {
            return out;
        }
        let mut origin_held = vec![false; self.num_components];
        for (_, c) in self.active_constraints() {
            if let Some(b) = holds_origin(&c.kind).filter(|&b| b < self.num_components) {
                origin_held[b] = true;
            }
        }
        for members in &self.rigid_groups {
            let live: Vec<&Member> = (members.iter())
                .filter(|m| m.body < self.num_components && !self.is_component_removed(m.body))
                .collect();
            if live.len() < 2 {
                continue;
            }
            let stands = live
                .iter()
                .find(|m| origin_held[m.body])
                .unwrap_or(&live[0]);
            let to = Pose::of(stands).inverse();
            for m in &live {
                if m.body != stands.body {
                    out[m.body] = Some((stands.body, to.then(Pose::of(m))));
                }
            }
        }
        out
    }

    /// The system as a solve and a diagnosis take it: what is drawn on each
    /// body as large as the body is ([`ConstraintSystem::set_component_scale`]),
    /// every constraint on a body of a rigid group carried onto the body that
    /// stands for the group, and the other bodies of groups no unknowns (see
    /// the [module docs](crate::rigid3d::group)). The same slots, the same
    /// ids. Itself when it has no group and no body is scaled.
    pub(crate) fn solved_form(&self) -> Cow<'_, ConstraintSystem> {
        self.transformed(true)
    }

    /// The system with what is drawn on each body as large as the body is,
    /// and nothing carried: what the bodies' own poses are read against.
    /// Itself when no body is scaled.
    pub(crate) fn scaled_form(&self) -> Cow<'_, ConstraintSystem> {
        self.transformed(false)
    }

    fn transformed(&self, with_groups: bool) -> Cow<'_, ConstraintSystem> {
        let carriers = if with_groups {
            self.carriers()
        } else {
            Vec::new()
        };
        let scaled = self.is_scaled();
        if carriers.iter().all(Option::is_none) && !scaled {
            return Cow::Borrowed(self);
        }
        let mut s = self.clone();
        s.scales.clear();
        if scaled {
            // The curve of a cam or a path on a scaled body is as large as
            // the body: a copy of it, read so.
            s.profile_scales.resize(s.profiles.len(), 1.0);
            for c in 0..s.constraints.len() {
                let (ConstraintKind::Cam { body1, profile, .. }
                | ConstraintKind::Path { body1, profile, .. }) = &mut s.constraints[c].kind
                else {
                    continue;
                };
                let by = self.component_scale(*body1);
                let Some(curve) = (by != 1.0).then(|| self.profiles.get(*profile)).flatten() else {
                    continue;
                };
                *profile = s.profiles.len();
                s.profiles.push(curve.clone());
                s.profile_scales.push(by);
            }
        }
        let carry = |b: ComponentId| carriers.get(b).copied().flatten();
        let scale = |b: ComponentId| self.component_scale(b);
        for c in &mut s.constraints {
            c.kind = carried(c.kind, &carry, &scale);
        }
        if with_groups {
            s.rigid_groups.clear();
            s.riding = carriers.iter().map(Option::is_some).collect();
        }
        Cow::Owned(s)
    }

    /// [`ConstraintSystem::solved_form`] with the bodies of groups unknowns
    /// again, each locked to the body that stands for its group by a `Lock`
    /// after every constraint there is: the view of what each body can do.
    /// Read it at poses where every body is where its group has it
    /// ([`ConstraintSystem::place_members`]).
    pub(crate) fn locked_form(&self) -> Cow<'_, ConstraintSystem> {
        let carriers = self.carriers();
        if carriers.iter().all(Option::is_none) {
            return self.solved_form();
        }
        let mut s = self.solved_form().into_owned();
        s.riding.clear();
        for (body, carrier) in carriers.iter().enumerate() {
            if let Some((stands, at)) = carrier {
                s.constraints.push(Constraint::new(ConstraintKind::Lock {
                    body1: *stands,
                    body2: body,
                    translation: at.t,
                    rotation: at.q,
                }));
            }
        }
        s.states
            .resize(s.constraints.len(), ConstraintState::Active);
        Cow::Owned(s)
    }

    /// Adds `constraint` to `solved`, this system's
    /// [`ConstraintSystem::solved_form`] (or a copy of it), as that has it:
    /// scaled and carried, the curve of a cam or a path on a scaled body a
    /// copy of its own. Returns its slot there.
    pub(crate) fn add_carried(
        &self,
        solved: &mut ConstraintSystem,
        constraint: &Constraint,
    ) -> usize {
        let mut kind = constraint.kind;
        if let ConstraintKind::Cam { body1, profile, .. }
        | ConstraintKind::Path { body1, profile, .. } = &mut kind
        {
            let by = self.component_scale(*body1);
            if let Some(curve) = (by != 1.0).then(|| self.profiles.get(*profile)).flatten() {
                solved.profile_scales.resize(solved.profiles.len(), 1.0);
                *profile = solved.profiles.len();
                solved.profiles.push(curve.clone());
                solved.profile_scales.push(by);
            }
        }
        let carriers = self.carriers();
        let carry = |b: ComponentId| carriers.get(b).copied().flatten();
        let scale = |b: ComponentId| self.component_scale(b);
        solved.add_constraint(Constraint::new(carried(kind, &carry, &scale)))
    }

    /// Puts every body of a rigid group where the group has it: at its pose
    /// in the group's frame, with the group where the body that stands for
    /// it is (the one whose origin a `Fixed` without an orientation holds,
    /// else the first). A solve does this itself.
    ///
    /// # Panics
    ///
    /// Unless there is one position and one rotation per component slot.
    pub fn place_members(&self, positions: &mut [Point3], rotations: &mut [DQuat]) {
        self.assert_poses(positions.len(), rotations.len());
        for (body, carrier) in self.carriers().into_iter().enumerate() {
            if let Some((stands, at)) = carrier {
                let there = Pose {
                    t: positions[stands],
                    q: rotations[stands],
                }
                .then(at);
                positions[body] = there.t;
                rotations[body] = there.q;
            }
        }
    }

    /// Whether, in the system as it is solved, another body of its rigid group
    /// carries body `body`.
    pub(crate) fn rides(&self, body: ComponentId) -> bool {
        self.riding.get(body).copied().unwrap_or(false)
    }

    /// The bodies the bodies of groups are carried onto, for reading a body's
    /// report off the one it rides on: per body, that one.
    pub(crate) fn stands_for(&self) -> Vec<Option<ComponentId>> {
        self.carriers()
            .into_iter()
            .map(|c| c.map(|(stands, _)| stands))
            .collect()
    }

    /// Puts the system `sub`, at the poses `positions` and `rotations` (one
    /// per component slot of it), into this one as a sub-assembly named
    /// `name`, placed by `at` (its world is that frame here), rigid or not
    /// (see the [module docs](crate::rigid3d::group)). Each body of it, but
    /// those removed there, is a new body here, after every one there is;
    /// each constraint of it, but those removed, a new constraint after every
    /// one there is, on those bodies, its joints renumbered alike; its names
    /// are under `name` (`name/hinge`), and so are its rigid groups.
    ///
    /// Rigid, its bodies are one rigid group, as they stand at the poses
    /// given, and its constraints come in suppressed. Flexible, they are
    /// enforced; but what it grounds does not hold anything here to the
    /// world: its bodies pinned in full (a `Fixed` with an orientation) are a
    /// rigid group (its base, as they stand) and those constraints come in
    /// suppressed; a body's origin held without an orientation is held to
    /// the base by a `Coincident` in that slot, or not held where there is
    /// no base (the slot is suppressed). A group of its own that shares a
    /// body with the base is part of the base.
    ///
    /// Returns where it is in [`ConstraintSystem::subassemblies`] and the
    /// poses of the bodies added, which the host appends to its own.
    ///
    /// # Errors
    ///
    /// A system that does not fit together ([`ConstraintSystem::validate`]),
    /// a pose that is not finite, and a name taken here (`name` itself among
    /// the sub-assemblies, or one of `sub`'s under it); nothing is changed
    /// then.
    ///
    /// # Panics
    ///
    /// Unless there is one position and one rotation per component slot of
    /// `sub`.
    pub fn add_subassembly(
        &mut self,
        name: &str,
        sub: &ConstraintSystem,
        positions: &[Point3],
        rotations: &[DQuat],
        at: Frame,
        rigid: bool,
    ) -> Result<Inserted, GroupError> {
        sub.assert_poses(positions.len(), rotations.len());
        sub.validate().map_err(GroupError::Invalid)?;
        if name.is_empty() {
            return Err(GroupError::Name(name.to_string(), NameError::Empty));
        }
        if let Some(taken) = self.subassemblies.iter().position(|s| s.name == name) {
            return Err(GroupError::Name(name.to_string(), NameError::Taken(taken)));
        }
        let under = |own: &str| format!("{name}/{own}");
        for (_, own) in sub.names.entities() {
            if let Some(by) = self.names.entity_named(&under(own)) {
                return Err(GroupError::Name(under(own), NameError::Taken(by)));
            }
        }
        for (_, own) in sub.names.constraints() {
            if let Some(by) = self.names.constraint_named(&under(own)) {
                return Err(GroupError::Name(under(own), NameError::Taken(by)));
            }
        }
        let place = Pose {
            t: at.origin,
            q: at.rotation.normalize(),
        };
        // The bodies.
        let mut body_of: Vec<Option<ComponentId>> = vec![None; sub.num_components];
        let (mut new_positions, mut new_rotations) = (Vec::new(), Vec::new());
        for b in 0..sub.num_components {
            if sub.is_component_removed(b) {
                continue;
            }
            let pose = positions[b]
                .to_array()
                .into_iter()
                .chain(rotations[b].to_array());
            if !pose.clone().all(f64::is_finite) || rotations[b].length() == 0.0 {
                return Err(GroupError::BadPose(b));
            }
            let there = place.then(Pose {
                t: positions[b],
                q: rotations[b].normalize(),
            });
            body_of[b] = Some(self.num_components + new_positions.len());
            new_positions.push(there.t);
            new_rotations.push(there.q);
        }
        let first_new = self.num_components;
        let first_profile = self.profiles.len();
        // The constraints, in order, those removed there left out.
        let count = sub.constraints.len();
        let mut constraint_of: Vec<Option<usize>> = vec![None; count];
        let mut next = self.constraints.len();
        for (index, new) in constraint_of.iter_mut().enumerate() {
            if sub.constraint_state(index) != ConstraintState::Removed {
                *new = Some(next);
                next += 1;
            }
        }
        // What it grounds in full: its base.
        let mut base: Vec<ComponentId> = Vec::new();
        if !rigid {
            for (_, c) in sub.active_constraints() {
                if let ConstraintKind::Fixed {
                    body,
                    orientation: Some(_),
                    ..
                } = c.kind
                {
                    if !base.contains(&body) {
                        base.push(body);
                    }
                }
            }
        }
        // All of it here: then the base, the groups, the names.
        self.profiles.extend(sub.profiles.iter().cloned());
        self.num_components += new_positions.len();
        self.removed.resize(self.num_components, false);
        // Each body as large as it is there.
        for (b, new) in body_of.iter().enumerate() {
            if let Some(new) = *new {
                let by = sub.component_scale(b);
                if by != 1.0 {
                    self.scales.resize(self.num_components, 1.0);
                    self.scales[new] = by;
                }
            }
        }
        if !self.riding.is_empty() {
            self.riding.resize(self.num_components, false);
        }
        let new_body = |b: ComponentId| body_of[b].expect("a constraint there is on a body there");
        let base_pose = |b: ComponentId| {
            let k = new_body(b) - first_new;
            Pose {
                t: new_positions[k],
                q: new_rotations[k],
            }
        };
        for (index, c) in sub.constraints.iter().enumerate() {
            if constraint_of[index].is_none() {
                continue;
            }
            let state = sub.constraint_state(index);
            let mut kind = c.kind.map_bodies(new_body);
            kind.renumber_joints(&mut |j| constraint_of[j].expect("its joints are there"));
            kind.renumber_profiles(&mut |p| first_profile + p);
            let mut state = if rigid {
                ConstraintState::Suppressed
            } else {
                state
            };
            if !rigid {
                match c.kind {
                    ConstraintKind::Fixed {
                        orientation: Some(_),
                        ..
                    } => state = ConstraintState::Suppressed,
                    ConstraintKind::Fixed {
                        body,
                        position,
                        orientation: None,
                    } => match base.first() {
                        // Held to the base where the base has it.
                        Some(&b0) => {
                            let world = place.point(position);
                            let on_base = base_pose(b0).inverse().point(world);
                            kind = ConstraintKind::Coincident {
                                body1: new_body(body),
                                point1: Point3::ZERO,
                                body2: new_body(b0),
                                point2: on_base,
                            };
                        }
                        None => state = ConstraintState::Suppressed,
                    },
                    _ => {}
                }
            }
            self.constraints.push(Constraint::new(kind));
            self.states
                .resize(self.constraints.len(), ConstraintState::Active);
            let last = self.constraints.len() - 1;
            self.states[last] = state;
        }
        // The groups: of a rigid one, all of it; of a flexible one, its base
        // with its own groups that share a body with it, and its other groups.
        let mut sets: Vec<Vec<ComponentId>> = Vec::new();
        if rigid {
            sets.push(
                (0..sub.num_components)
                    .filter(|&b| body_of[b].is_some())
                    .collect(),
            );
        } else {
            let mut base_set = base.clone();
            let mut rest: Vec<Vec<ComponentId>> = Vec::new();
            for members in &sub.rigid_groups {
                let own: Vec<ComponentId> = (members.iter())
                    .map(|m| m.body)
                    .filter(|&b| b < sub.num_components && body_of[b].is_some())
                    .collect();
                if own.iter().any(|b| base_set.contains(b)) {
                    base_set.extend(own.into_iter().filter(|b| !base.contains(b)));
                } else if own.len() >= 2 {
                    rest.push(own);
                }
            }
            base_set.dedup();
            if base_set.len() >= 2 {
                sets.push(base_set);
            }
            sets.extend(rest);
        }
        let mut group = None;
        for (k, set) in sets.iter().enumerate() {
            let frame = base_pose(set[0]).inverse();
            let members: Vec<Member> = (set.iter())
                .map(|&b| {
                    let there = frame.then(base_pose(b));
                    Member {
                        body: new_body(b),
                        position: there.t,
                        rotation: there.q,
                    }
                })
                .collect();
            self.rigid_groups.push(members);
            if k == 0 && (rigid || !base.is_empty()) {
                group = Some(self.rigid_groups.len() - 1);
            }
        }
        // The names, under its own.
        for (id, own) in sub.names.entities() {
            if let Some(b) = body_of.get(id).copied().flatten() {
                (self.names.set_entity(b, under(own))).expect("checked to be free");
            }
        }
        for (index, own) in sub.names.constraints() {
            if let Some(c) = constraint_of.get(index).copied().flatten() {
                (self.names.set_constraint(c, under(own))).expect("checked to be free");
            }
        }
        self.subassemblies.push(SubAssembly {
            name: name.to_string(),
            rigid,
            bodies: body_of,
            constraints: constraint_of,
            group,
        });
        self.revision += 1;
        Ok(Inserted {
            subassembly: self.subassemblies.len() - 1,
            positions: new_positions,
            rotations: new_rotations,
        })
    }
}
