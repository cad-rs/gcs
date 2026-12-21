//! The rigid-pose family as the shared pipeline's [`Equations`].
//!
//! A body is stored as seven numbers — translation `(x, y, z)` and
//! orientation quaternion `(x, y, z, w)` — and has six columns: translation
//! and a body-frame rotation vector. A step in those columns is applied by
//! [`PoseSpace`]: the translation adds, the orientation is rotated by the
//! step and renormalised. Counting in columns is what makes the degrees of
//! freedom come out right without any gauge bookkeeping.

/// The cache slot of one constraint: a lock where components may be solved
/// on several threads (feature `rayon`), a `RefCell` otherwise.
#[cfg(feature = "rayon")]
type Slot<T> = std::sync::Mutex<T>;
#[cfg(not(feature = "rayon"))]
type Slot<T> = std::cell::RefCell<T>;

#[cfg(feature = "rayon")]
fn open<T>(slot: &Slot<T>) -> std::sync::MutexGuard<'_, T> {
    slot.lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}
#[cfg(not(feature = "rayon"))]
fn open<T>(slot: &Slot<T>) -> std::cell::RefMut<'_, T> {
    slot.borrow_mut()
}

use glam::{DQuat, DVec3};

use super::constraint::{ConstraintKind, ConstraintSystem};
use super::joint::{Between, Coordinate, Couple, Engaged, FOLLOWED};
use super::mate::{Mated, Relation};
use super::solver::{ConstraintSolver, ResidualJacobian};
use crate::limits::Range;
use crate::numerics::StepSpace;
use crate::system::{Equations, SparseRow};

/// Stored numbers per body: translation (3) + quaternion `(x, y, z, w)` (4).
pub(crate) const STORED_PER_BODY: usize = 7;
/// Columns per body: translation (3) + body-frame rotation vector (3).
pub(crate) const COLUMNS_PER_BODY: usize = 6;

/// What is left of a coordinate that comes to nothing. Every iteration squares it, and
/// after a few solves of an assembly that lies in a plane it is too small a number to
/// be one a processor is fast with: a hundred times slower, measured, than nothing.
const NOTHING: f64 = 1.0e-100;

/// `v`, or nothing where it is as good as that.
pub(crate) fn cleared(v: f64) -> f64 {
    if v.abs() < NOTHING {
        0.0
    } else {
        v
    }
}

/// Flatten poses into the pipeline's parameter vector.
pub(crate) fn pack(positions: &[DVec3], rots: &[DQuat]) -> Vec<f64> {
    let mut params = Vec::with_capacity(positions.len() * STORED_PER_BODY);
    for (t, q) in positions.iter().zip(rots) {
        params.extend_from_slice(&[t.x, t.y, t.z, q.x, q.y, q.z, q.w]);
    }
    params
}

/// The poses held in a parameter vector written by [`pack`].
pub(crate) fn unpack(params: &[f64]) -> (Vec<DVec3>, Vec<DQuat>) {
    let bodies = params.len() / STORED_PER_BODY;
    (
        (0..bodies).map(|b| position(params, b)).collect(),
        (0..bodies).map(|b| rotation(params, b)).collect(),
    )
}

pub(crate) fn position(params: &[f64], body: usize) -> DVec3 {
    let s = &params[body * STORED_PER_BODY..];
    DVec3::new(s[0], s[1], s[2])
}

pub(crate) fn rotation(params: &[f64], body: usize) -> DQuat {
    let s = &params[body * STORED_PER_BODY..];
    DQuat::from_xyzw(s[3], s[4], s[5], s[6])
}

/// An assembly's constraints as the pipeline's [`Equations`].
pub(crate) struct RigidEquations<'a> {
    system: std::borrow::Cow<'a, ConstraintSystem>,
    /// Per body: grounded, so not an unknown (see [`RigidEquations::grounded`]).
    held: Vec<bool>,
    /// Per constraint: the `Fixed` that defines a grounded body.
    definition: Vec<bool>,
    /// Per constraint: the constraint over just its own bodies.
    alone: Vec<Alone>,
    /// Per constraint, its last evaluation. The Newton loop asks for the
    /// residuals and then the Jacobian at the same poses, and a constraint
    /// evaluation yields both, so the second request is served from here.
    /// The buffers are reused. One slot per constraint: components share
    /// no constraint, so with feature `rayon` they can be solved on
    /// different threads.
    last: Vec<Slot<Evaluation>>,
    /// The rotations of the bodies that gears and racks are between, and how
    /// far one step may take them ([`FOLLOWED`]).
    followed: Vec<(usize, f64)>,
    /// Whether gears and racks are left out.
    ungeared: bool,
    /// Whether limits are in: an equation each while it is passed.
    limited: bool,
    /// Where the coordinates of each gear, rack and coupling were when they
    /// were last evaluated, by whichever equations remember them (see
    /// [`RigidEquations::remembering`]).
    turns: Option<Turns>,
}

/// Where the coordinates of each gear, rack and coupling of a system were
/// last, unwrapped, kept from one solve to the next (a frame of a
/// [`super::Motion`] to the next): an angle is read within a turn, and of a
/// coupling whose ratio is no whole number a turn of the first is not a turn
/// of the second, so only where it was says where it is.
pub(crate) type Turns = std::sync::Arc<std::sync::Mutex<Vec<Option<Engaged>>>>;

/// How many bodies a constraint acts on at most: two joints' worth.
const MOST_BODIES: usize = 4;

/// What a constraint says of its own bodies, those renumbered from `0` on.
enum Rule {
    Own(Box<ConstraintKind>),
    /// A drive, with the frames of its joint.
    Drive(Box<(Between, Coordinate, f64)>),
    /// A gear or a rack, with those of both.
    Couple(Box<Couple>),
    /// A limit, with those of its joint.
    Limit(Box<(Between, Coordinate, Range)>),
    Mate(Box<Mated>),
    /// A cam or a path, with its curve and how many times as large it is read.
    Profile(Box<(ConstraintKind, crate::curves::Curve, f64)>),
}

/// Where the angles of a gear are, at the last evaluation and at the first, and
/// the bodies at that: a solve that starts again starts there.
struct Meshed {
    last: Option<Engaged>,
    first: Option<(Engaged, Vec<[f64; STORED_PER_BODY]>)>,
}

impl Rule {
    /// That of a mate, and of a constraint which names joints, when it has
    /// those; `local` renumbers its bodies.
    fn of(system: &ConstraintSystem, index: usize, local: &dyn Fn(usize) -> usize) -> Option<Self> {
        let kind = &system.constraints[index].kind;
        if let ConstraintKind::Mate { .. } = kind {
            return Some(Rule::Mate(Box::new(kind.map_bodies(local).mated()?)));
        }
        if let Some(profile) = kind.profile() {
            let curve = system.profiles.get(profile)?.clone();
            let scale = system.profile_scale(profile);
            return Some(Rule::Profile(Box::new((
                kind.map_bodies(local),
                curve,
                scale,
            ))));
        }
        kind.joints().next()?;
        let mut of = system.coordinates_of(index)?;
        for (joint, _) in &mut of {
            joint.bodies = joint.bodies.map(local);
        }
        Some(match (kind, of[..].first()) {
            (ConstraintKind::Drive { value, .. }, Some(&(joint, coordinate))) => {
                Rule::Drive(Box::new((joint, coordinate, *value)))
            }
            (ConstraintKind::Limit { .. }, Some(&(joint, coordinate))) => {
                Rule::Limit(Box::new((joint, coordinate, kind.range()?)))
            }
            _ => Rule::Couple(Box::new(kind.couple(&of)?)),
        })
    }
}

/// One constraint over its own bodies.
struct Alone {
    rule: Rule,
    /// The constraint's bodies in the full system, ascending.
    bodies: [usize; MOST_BODIES],
    /// How many bodies there are.
    count: usize,
}

/// One constraint evaluated at particular poses of its own bodies.
struct Evaluation {
    /// Whether anything has been evaluated yet.
    filled: bool,
    /// Whether it was evaluated with the limits in: a mate with a range has
    /// a row more then ([`RigidEquations::with_limits`], which a clone of the
    /// same cache takes).
    limited: bool,
    /// The stored parameters of the constraint's bodies it was evaluated at.
    inputs: [[f64; STORED_PER_BODY]; MOST_BODIES],
    /// Of a gear or a rack.
    meshed: Meshed,
    /// Residuals, and the Jacobian over the columns of the constraint's
    /// bodies.
    rj: ResidualJacobian,
}

impl<'a> RigidEquations<'a> {
    /// Every body is an unknown and every constraint an equation — the
    /// view the diagnosis takes.
    pub(crate) fn new(system: &'a ConstraintSystem) -> Self {
        Self::of(std::borrow::Cow::Borrowed(system))
    }

    /// [`RigidEquations::new`] of a system it may own.
    pub(crate) fn of(system: std::borrow::Cow<'a, ConstraintSystem>) -> Self {
        let alone: Vec<Alone> = system
            .constraints
            .iter()
            .enumerate()
            .map(|(index, constraint)| {
                let (mut bodies, mut count) = ([0; MOST_BODIES], 0);
                for body in system.bodies_of(index) {
                    if !bodies[..count].contains(&body) {
                        bodies[count] = body;
                        count += 1;
                        bodies[..count].sort_unstable();
                    }
                }
                // (A drive of what is no joint acts on nothing.)
                let count = count.max(1);
                let local = |body: usize| bodies[..count].iter().position(|b| *b == body);
                let local = |body: usize| local(body).unwrap_or(0);
                let rule = Rule::of(&system, index, &local)
                    .unwrap_or_else(|| Rule::Own(Box::new(constraint.kind.map_bodies(local))));
                Alone {
                    rule,
                    bodies,
                    count,
                }
            })
            .collect();
        let last = (0..system.constraints.len())
            .map(|_| {
                Slot::new(Evaluation {
                    filled: false,
                    limited: false,
                    inputs: [[0.0; STORED_PER_BODY]; MOST_BODIES],
                    meshed: Meshed {
                        last: None,
                        first: None,
                    },
                    rj: ResidualJacobian::default(),
                })
            })
            .collect();
        let geared = |alone: &&Alone| matches!(alone.rule, Rule::Couple(_));
        // (By the numbers of the quaternion that turn with them.)
        let columns = |body: usize| (3..6).map(move |d| (body * STORED_PER_BODY + d, FOLLOWED));
        let mut followed: Vec<(usize, f64)> = (alone.iter().filter(geared))
            .flat_map(|alone| alone.bodies[..alone.count].iter().copied())
            .flat_map(columns)
            .collect();
        followed.sort_unstable_by_key(|&(column, _)| column);
        followed.dedup_by_key(|&mut (column, _)| column);
        Self {
            held: vec![false; system.num_components],
            definition: vec![false; system.constraints.len()],
            system,
            alone,
            last,
            followed,
            ungeared: false,
            limited: false,
            turns: None,
        }
    }

    /// The same, the coordinates of its gears, racks and couplings followed
    /// from where `turns` has them, and left there.
    pub(crate) fn remembering(mut self, turns: &Turns) -> Self {
        self.turns = Some(turns.clone());
        self
    }

    /// The view the solve takes: a body that a `Fixed` constraint pins in
    /// full (position and orientation) is grounded. Its pose is known, so
    /// it is not an unknown: its columns are left out, and the constraint
    /// that defines it contributes no equation (it holds by construction
    /// once [`RigidEquations::snap_grounded`] has placed the body). Mates
    /// to a grounded body then couple nothing — the clusters hanging off
    /// the ground separate.
    ///
    /// The first full `Fixed` of a body is its definition. A second one, or
    /// any other constraint between grounded bodies only, stays an
    /// equation with nothing left to move: it holds or the solve fails.
    pub(crate) fn grounded(system: &'a ConstraintSystem) -> Self {
        let mut equations = Self::new(system);
        for (index, constraint) in system.active_constraints() {
            if let ConstraintKind::Fixed {
                body,
                orientation: Some(_),
                ..
            } = constraint.kind
            {
                if !equations.held[body] {
                    equations.held[body] = true;
                    equations.definition[index] = true;
                }
            }
        }
        equations
    }

    /// The same without gears and racks.
    pub(crate) fn without_gears(mut self) -> Self {
        self.ungeared = true;
        self
    }

    /// The same with the limits in.
    pub(crate) fn with_limits(mut self) -> Self {
        self.limited = true;
        self
    }

    pub(crate) fn system(&self) -> &ConstraintSystem {
        &self.system
    }

    /// Whether a body is grounded.
    pub(crate) fn is_held(&self, body: usize) -> bool {
        self.held[body]
    }

    /// Whether constraint `index` is a limit.
    fn is_limit(&self, index: usize) -> bool {
        matches!(
            self.system.constraints[index].kind,
            ConstraintKind::Limit { .. }
        )
    }

    /// The mate of constraint `index`, over the bodies of the system, if it
    /// has a range.
    fn ranged(&self, index: usize) -> Option<Mated> {
        let mated = self.system.constraints[index].kind.mated()?;
        mated.is_ranged().then_some(mated)
    }

    /// The limits that are enforced, each with how far it is passed: those on
    /// joints, and the ranges of mates.
    pub(crate) fn limits(&self, params: &[f64]) -> Vec<(usize, f64)> {
        let (positions, rotations) = unpack(params);
        let passed = |index| {
            if self.is_limit(index) {
                let first = |rj: &ResidualJacobian, _: &Alone| rj.r.first().copied().unwrap_or(0.0);
                return Some(self.with_evaluation(index, params, first));
            }
            Some(self.ranged(index)?.passed_by(&positions, &rotations))
        };
        (0..self.system.constraints.len())
            .filter(|&index| self.system.is_active(index))
            .filter_map(|index| Some((index, passed(index)?)))
            .collect()
    }

    /// The drive that holds a limit to the end it is past; for a mate with a
    /// range, the mate with that end for its value.
    pub(crate) fn held_at_its_end(&self, index: usize, params: &[f64]) -> Option<ConstraintKind> {
        if let Some(mated) = self.ranged(index) {
            let (positions, rotations) = unpack(params);
            let end = mated.passed(&positions, &rotations)?;
            let mut kind = self.system.constraints[index].kind;
            if let ConstraintKind::Mate { relation, .. } = &mut kind {
                *relation = match *relation {
                    Relation::AngleWithin { .. } => Relation::Angle { angle: end },
                    _ => Relation::Touch { gap: end },
                };
            }
            return Some(kind);
        }
        let ConstraintKind::Limit {
            joint, coordinate, ..
        } = self.system.constraints[index].kind
        else {
            return None;
        };
        let range = self.system.constraints[index].kind.range()?;
        let (positions, rotations) = unpack(params);
        let is = (self.system).joint_coordinate(joint, coordinate, &positions, &rotations)?;
        let value = range.passed(is, coordinate.is_angle())?;
        Some(ConstraintKind::Drive {
            joint,
            coordinate,
            value,
        })
    }

    /// The bodies of the constraints `group`, if none of them is on the ground.
    pub(crate) fn adrift(&self, group: &[usize]) -> Option<Vec<usize>> {
        let of = |index: &usize| self.system.constraints[*index].kind;
        let fixed = |index: &usize| matches!(of(index), ConstraintKind::Fixed { .. });
        let mut bodies = group.iter().flat_map(|&index| self.system.bodies_of(index));
        let grounded = group.iter().any(fixed) || bodies.any(|b| self.held[b]);
        (!grounded).then(|| self.free_bodies(group))
    }

    /// Whether there is a gear or a rack among the constraints `group`.
    pub(crate) fn is_geared(&self, group: &[usize]) -> bool {
        let geared = |&index: &usize| matches!(self.alone[index].rule, Rule::Couple(_));
        group.iter().any(geared)
    }

    /// The bodies the constraints `group` are on that are not held, ascending.
    pub(crate) fn free_bodies(&self, group: &[usize]) -> Vec<usize> {
        let of = (group.iter()).flat_map(|&index| self.system.bodies_of(index));
        let mut bodies: Vec<usize> = of.filter(|&b| !self.held[b]).collect();
        bodies.sort_unstable();
        bodies.dedup();
        bodies
    }

    /// The constraints of `group` that join its bodies, and the ground, to each
    /// other without a loop: all there are between the two of each pair that is
    /// joined, those with the most equations first, and what is on one body
    /// alone. What is on the bodies of several joints (a gear) is left out.
    pub(crate) fn tree(&self, group: &[usize]) -> Vec<usize> {
        // The ground is one, however many bodies are held.
        let ground = self.held.len();
        let mut pairs: Vec<([usize; 2], usize, Vec<usize>)> = Vec::new();
        let mut tree = Vec::new();
        for &index in group {
            let of = self.system.bodies_of(index);
            let mut of: Vec<usize> = of.map(|b| if self.held[b] { ground } else { b }).collect();
            of.sort_unstable();
            of.dedup();
            let equations = self.equation_count(index);
            match of[..] {
                [_] => tree.push(index),
                [a, b] => match pairs.iter_mut().find(|(pair, ..)| *pair == [a, b]) {
                    Some((_, all, between)) => {
                        *all += equations;
                        between.push(index);
                    }
                    None => pairs.push(([a, b], equations, vec![index])),
                },
                _ => {}
            }
        }
        pairs.sort_by_key(|&(_, equations, _)| std::cmp::Reverse(equations));
        // The body that stands for all that one is joined to so far.
        let mut joined: Vec<usize> = (0..=ground).collect();
        let first = |joined: &[usize], mut b: usize| {
            while joined[b] != b {
                b = joined[b];
            }
            b
        };
        for ([a, b], _, between) in pairs {
            let (a, b) = (first(&joined, a), first(&joined, b));
            if a != b {
                joined[a] = b;
                tree.extend(between);
            }
        }
        tree.sort_unstable();
        tree
    }

    /// Whether constraint `index` is enforced, and not left out here.
    fn is_in(&self, index: usize) -> bool {
        self.system.is_active(index)
            && !(self.ungeared && self.is_geared(&[index]))
            && (self.limited || !self.is_limit(index))
    }

    /// Place the grounded bodies that the constraints `group` define at
    /// their fixed pose.
    pub(crate) fn snap_grounded(&self, group: &[usize], params: &mut [f64]) {
        for &index in group {
            if !self.definition[index] {
                continue;
            }
            let ConstraintKind::Fixed {
                body,
                position: t,
                orientation: Some(orientation),
            } = self.system.constraints[index].kind
            else {
                continue;
            };
            let q = orientation.normalize();
            let base = body * STORED_PER_BODY;
            params[base..base + STORED_PER_BODY]
                .copy_from_slice(&[t.x, t.y, t.z, q.x, q.y, q.z, q.w]);
        }
    }

    /// RMS of the residuals of every constraint at `params`, the
    /// grounding definitions included: the error of the system as authored,
    /// whichever view this is.
    pub(crate) fn residual_of_every_constraint(&self, params: &[f64]) -> f64 {
        let (mut sum, mut count) = (0.0_f64, 0usize);
        for (index, _) in self.system.active_constraints() {
            self.with_evaluation(index, params, |rj, _| {
                sum += rj.r.iter().map(|r| r * r).sum::<f64>();
                count += rj.r.len();
            });
        }
        (sum / count.max(1) as f64).sqrt()
    }

    /// Run `read` on the evaluation of constraint `index` at `params`:
    /// residuals and Jacobian over the columns of its own bodies only.
    fn with_evaluation<R>(
        &self,
        index: usize,
        params: &[f64],
        read: impl FnOnce(&ResidualJacobian, &Alone) -> R,
    ) -> R {
        let alone = &self.alone[index];
        let count = alone.count;
        let stored = |body: usize| &params[body * STORED_PER_BODY..(body + 1) * STORED_PER_BODY];

        let mut seen = open(&self.last[index]);
        let seen = &mut *seen;
        // Bitwise comparison: the same poses give the same numbers.
        let mut same = seen.filled && seen.limited == self.limited;
        for (was, &body) in seen.inputs.iter_mut().zip(&alone.bodies[..count]) {
            let is = stored(body);
            same &= was.iter().zip(is).all(|(a, b)| a.to_bits() == b.to_bits());
            was.copy_from_slice(is);
        }
        if !same {
            let mut positions = [DVec3::ZERO; MOST_BODIES];
            let mut rots = [DQuat::IDENTITY; MOST_BODIES];
            for (k, &body) in alone.bodies[..count].iter().enumerate() {
                (positions[k], rots[k]) = (position(params, body), rotation(params, body));
            }
            let (positions, rots) = (&positions[..count], &rots[..count]);
            match &alone.rule {
                Rule::Own(kind) => {
                    ConstraintSolver::evaluate(kind, positions, rots, &mut seen.rj);
                }
                Rule::Drive(drive) => {
                    let (between, coordinate, value) = **drive;
                    between.drive(coordinate, value, positions, rots, &mut seen.rj);
                }
                Rule::Limit(limit) => {
                    let (between, coordinate, range) = &**limit;
                    between.keep(*coordinate, range, positions, rots, &mut seen.rj);
                }
                Rule::Mate(mated) => {
                    let free = |body: usize| !self.held[alone.bodies[body]];
                    mated.hold(positions, rots, self.limited, free, &mut seen.rj);
                    // Between two faces of one body it is what it is.
                    if count == 1 {
                        seen.rj.j.iter_mut().for_each(|row| row.fill(0.0));
                    }
                }
                Rule::Profile(profiled) => {
                    let (kind, curve, scale) = &**profiled;
                    super::profile::hold(kind, (curve, *scale), positions, rots, &mut seen.rj);
                }
                Rule::Couple(couple) => {
                    let inputs = &seen.inputs[..count];
                    let Meshed { last, first } = &mut seen.meshed;
                    let kept = self
                        .turns
                        .as_ref()
                        .map(|turns| turns.lock().unwrap_or_else(|e| e.into_inner()));
                    if let (None, Some(kept)) = (&*last, &kept) {
                        *last = kept.get(index).copied().flatten();
                    }
                    if let Some((engaged, _)) = first.as_ref().filter(|(_, at)| at == inputs) {
                        *last = Some(*engaged);
                    }
                    couple.hold(last, positions, rots, &mut seen.rj);
                    if let (None, Some(engaged)) = (&first, *last) {
                        *first = Some((engaged, inputs.to_vec()));
                    }
                    if let Some(mut kept) = kept {
                        kept.resize(self.system.constraints.len(), None);
                        kept[index] = *last;
                    }
                }
            }
            seen.filled = true;
            seen.limited = self.limited;
        }
        read(&seen.rj, alone)
    }
}

impl Equations for RigidEquations<'_> {
    fn constraint_count(&self) -> usize {
        self.system.constraints.len()
    }

    /// The size of a component: the larger side of the box around the points
    /// of its constraints, where their bodies stand, and around the bodies'
    /// own origins (a turn moves a point by its distance from its body's
    /// origin: a joint at one point is that far across, not nothing).
    fn length_scale(&self, group: &[usize], params: &[f64], enough: f64) -> Option<f64> {
        let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        let mut size = f64::NEG_INFINITY;
        for &index in group {
            if !self.is_in(index) {
                continue;
            }
            for (body, local) in self.system.constraints[index].kind.points() {
                let origin = position(params, body);
                let at = origin + rotation(params, body) * local;
                (lo, hi) = (lo.min(at).min(origin), hi.max(at).max(origin));
            }
            size = (hi - lo).max_element();
            if size >= enough {
                break;
            }
        }
        size.is_finite().then_some(size)
    }

    /// Of a component smaller than a unit: its size for an equation that
    /// moves with a body's slide (a length: a coincidence, a distance, a
    /// joint's origin, a slide's coordinate), one for the others (pure
    /// numbers: an angle, an alignment, a turn's coordinate, a gear).
    fn row_units(&self, group: &[usize], params: &[f64]) -> Option<Vec<f64>> {
        let unit = crate::system::equation_unit(self, group, params);
        if unit >= 1.0 {
            return None;
        }
        let mut units = Vec::new();
        let mut scratch = Vec::new();
        for &index in group {
            for row in crate::system::jacobian_rows(self, index, params, &mut scratch) {
                let slides = row
                    .iter()
                    .any(|&(c, v)| c % COLUMNS_PER_BODY < 3 && v != 0.0);
                units.push(if slides { unit } else { 1.0 });
            }
        }
        Some(units)
    }

    /// A suppressed or removed constraint has no equation.
    fn equation_count(&self, index: usize) -> usize {
        if self.is_in(index) {
            let limit = match &self.alone[index].rule {
                Rule::Limit(_) => true,
                Rule::Mate(mated) => self.limited && mated.is_ranged(),
                _ => false,
            };
            usize::from(limit) + self.system.constraints[index].equation_count()
        } else {
            0
        }
    }

    fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]) {
        if self.definition[index] || !self.is_in(index) {
            out.fill(0.0);
            return;
        }
        self.with_evaluation(index, params, |rj, _| out.copy_from_slice(&rj.r));
    }

    fn branch_witnesses(&self, index: usize, params: &[f64], out: &mut Vec<f64>) {
        if self.definition[index] || !self.is_in(index) {
            return;
        }
        // A mate that holds "either way round" has two branches a body can
        // be assembled on, half a turn apart: the cosine between the two
        // mated directions says which, and is scale-free already.
        let aligned = |body1: usize, dir1: DVec3, body2: usize, dir2: DVec3| {
            let a = (rotation(params, body1) * dir1).normalize_or_zero();
            let b = (rotation(params, body2) * dir2).normalize_or_zero();
            a.dot(b)
        };
        match self.system.constraints[index].kind {
            ConstraintKind::Parallel {
                body1,
                dir1,
                body2,
                dir2,
            } => out.push(aligned(body1, dir1, body2, dir2)),
            ConstraintKind::Concentric {
                body1,
                dir1,
                body2,
                dir2,
                ..
            } => out.push(aligned(body1, dir1, body2, dir2)),
            // The rest hold on one connected set of poses: a fixed body, a
            // coincidence, a distance, a point on a plane, a joint; a mate of two
            // cylinders side by side can be either way round; and an angle
            // between two directions in space has no sense to turn over, there
            // being no third direction to measure it against.
            _ => {}
        }
    }

    fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]) {
        if self.definition[index] || !self.is_in(index) {
            return;
        }
        self.with_evaluation(index, params, |rj, alone| {
            for (row, entries) in rj.j.iter().zip(out.iter_mut()) {
                for (k, &body) in alone.bodies[..alone.count].iter().enumerate() {
                    if self.held[body] {
                        continue;
                    }
                    for d in 0..COLUMNS_PER_BODY {
                        entries.push((body * COLUMNS_PER_BODY + d, row[k * COLUMNS_PER_BODY + d]));
                    }
                }
            }
        });
    }

    fn column_count(&self, _params: &[f64]) -> usize {
        self.system.num_components * COLUMNS_PER_BODY
    }

    fn step_space(&self, free: &[usize]) -> Box<dyn StepSpace + '_> {
        Box::new(PoseSpace::new(free))
    }

    fn step_limits(&self) -> &[(usize, f64)] {
        &self.followed
    }

    /// Orientation columns step by a rotation of the stored quaternion. (The
    /// family has a test of its own of its Jacobian against differences.)
    fn steps_are_additive(&self) -> bool {
        false
    }

    /// A translation column steps a coordinate of the body's position. A
    /// rotation column steps an angle, of order one: its Jacobian entries
    /// are lever arms, and a rounding of the orientation moves a point by
    /// about `ε` times its lever arm.
    fn column_magnitude(&self, column: usize, params: &[f64]) -> f64 {
        let (body, coordinate) = (column / COLUMNS_PER_BODY, column % COLUMNS_PER_BODY);
        if coordinate < 3 {
            params[body * STORED_PER_BODY + coordinate].abs()
        } else {
            1.0
        }
    }
}

/// The step space of rigid poses: translations add, orientations rotate.
pub(crate) struct PoseSpace {
    /// Bodies with at least one free column, ascending.
    bodies: Vec<usize>,
    /// For each of those bodies, where each of its six columns sits in the
    /// step vector (`None`: the column is held).
    slots: Vec<[Option<usize>; COLUMNS_PER_BODY]>,
    /// The stored parameters of those bodies.
    storage: Vec<usize>,
    dim: usize,
}

impl PoseSpace {
    /// `free` lists the free columns in ascending order.
    pub(crate) fn new(free: &[usize]) -> Self {
        let mut bodies: Vec<usize> = Vec::new();
        let mut slots: Vec<[Option<usize>; COLUMNS_PER_BODY]> = Vec::new();
        for (k, &col) in free.iter().enumerate() {
            let body = col / COLUMNS_PER_BODY;
            if bodies.last() != Some(&body) {
                bodies.push(body);
                slots.push([None; COLUMNS_PER_BODY]);
            }
            if let Some(last) = slots.last_mut() {
                last[col % COLUMNS_PER_BODY] = Some(k);
            }
        }
        let storage = bodies
            .iter()
            .flat_map(|&b| b * STORED_PER_BODY..(b + 1) * STORED_PER_BODY)
            .collect();
        Self {
            bodies,
            slots,
            storage,
            dim: free.len(),
        }
    }

    /// The bodies, and what a step along the columns is for each: its slide and its turn.
    pub(crate) fn moved<'s>(
        &'s self,
        step: &'s [f64],
    ) -> impl Iterator<Item = (usize, [DVec3; 2])> + 's {
        let along = |slots: &[Option<usize>]| {
            DVec3::from_array(std::array::from_fn(|d| slots[d].map_or(0.0, |k| step[k])))
        };
        let each = self.bodies.iter().zip(&self.slots);
        each.map(move |(&body, slots)| (body, [along(&slots[..3]), along(&slots[3..])]))
    }
}

impl StepSpace for PoseSpace {
    fn dim(&self) -> usize {
        self.dim
    }

    fn storage(&self) -> &[usize] {
        &self.storage
    }

    fn coordinate(&self, at: usize) -> Option<usize> {
        let slots = &self.slots[at / STORED_PER_BODY];
        slots.get(at % STORED_PER_BODY).copied().flatten()
    }

    fn apply(&self, params: &mut [f64], saved: &[f64], step: &[f64]) {
        for ((body, [slide, turn]), from) in self.moved(step).zip(saved.as_chunks().0) {
            let [t @ .., qx, qy, qz, qw]: [f64; STORED_PER_BODY] = *from;
            let stored = &mut params[body * STORED_PER_BODY..][..STORED_PER_BODY];

            // Translation: add. One that does not move keeps its value exactly.
            for (d, by) in slide.to_array().into_iter().enumerate() {
                stored[d] = if by != 0.0 { cleared(t[d] + by) } else { t[d] };
            }

            // Orientation: rotate by the body-frame rotation vector and
            // renormalise. No rotation leaves the quaternion bit for bit.
            let mut q = [qx, qy, qz, qw];
            if turn != DVec3::ZERO {
                let turned = DQuat::from_array(q) * DQuat::from_scaled_axis(turn);
                q = turned.normalize().to_array().map(cleared);
            }
            stored[3..].copy_from_slice(&q);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pack_and_unpack_round_trip_bitwise() {
        let positions = vec![DVec3::new(1.0, -2.5, 0.125), DVec3::new(0.0, 7.0, -3.0)];
        let rots = vec![
            DQuat::from_axis_angle(DVec3::new(1.0, 2.0, 3.0).normalize(), 0.7),
            DQuat::IDENTITY,
        ];
        let (p, r) = unpack(&pack(&positions, &rots));
        assert_eq!(p, positions);
        assert_eq!(r, rots);
    }

    #[test]
    fn a_step_translates_and_rotates_one_body() {
        let positions = vec![DVec3::ZERO, DVec3::new(1.0, 2.0, 3.0)];
        let rots = vec![DQuat::IDENTITY, DQuat::IDENTITY];
        let mut params = pack(&positions, &rots);

        // Body 1 only: all six of its columns free.
        let free: Vec<usize> = (6..12).collect();
        let space = PoseSpace::new(&free);
        assert_eq!(space.dim(), 6);
        assert_eq!(space.storage(), (7..14).collect::<Vec<_>>().as_slice());

        let saved: Vec<f64> = space.storage().iter().map(|&i| params[i]).collect();
        let quarter_turn = std::f64::consts::FRAC_PI_2;
        space.apply(
            &mut params,
            &saved,
            &[0.5, 0.0, -1.0, 0.0, 0.0, quarter_turn],
        );

        let (p, r) = unpack(&params);
        assert_eq!(p[0], DVec3::ZERO, "body 0 is not part of the space");
        assert_eq!(r[0], DQuat::IDENTITY);
        assert_eq!(p[1], DVec3::new(1.5, 2.0, 2.0));
        let x_axis = r[1].mul_vec3(DVec3::X);
        assert!(
            (x_axis - DVec3::Y).length() < 1e-12,
            "a quarter turn about z"
        );
        assert!((r[1].length() - 1.0).abs() < 1e-15);
    }

    #[test]
    fn a_zero_step_leaves_the_pose_bit_for_bit() {
        // A quaternion that is unit only to rounding: renormalising it
        // would move the last bits.
        let q = DQuat::from_xyzw(0.1, 0.2, 0.3, 0.927_361_849_549_570_4);
        let mut params = pack(&[DVec3::new(-0.0, 1.0, 2.0)], &[q]);
        let before = params.clone();
        let space = PoseSpace::new(&[0, 1, 2, 3, 4, 5]);
        let saved: Vec<f64> = space.storage().iter().map(|&i| params[i]).collect();

        // Held columns and a zero rotation: only the y translation moves.
        let space_y = PoseSpace::new(&[1]);
        let saved_y: Vec<f64> = space_y.storage().iter().map(|&i| params[i]).collect();
        space_y.apply(&mut params, &saved_y, &[0.0]);
        assert_eq!(
            params.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            before.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
        );

        // And the full space reproduces the saved state when asked to.
        space.apply(&mut params, &saved, &[1.0, 1.0, 1.0, 0.3, 0.0, 0.0]);
        for (&i, &v) in space.storage().iter().zip(&saved) {
            params[i] = v;
        }
        assert_eq!(params, before);
    }

    #[cfg(feature = "rayon")]
    #[test]
    fn parallel_components_solve_bitwise_as_in_turn_rigid() {
        use crate::rigid3d::{Constraint as Mate, ConstraintSolver, ConstraintSystem};
        use crate::system::parallel_tests::assert_paths_agree;
        use crate::system::{components, components_of};

        // Bodies pinned to a grounded body 0 one by one: each is a cluster.
        let mut system = ConstraintSystem::with_components(1);
        system.add_constraint(Mate::fixed_with_orientation(
            0,
            DVec3::ZERO,
            DQuat::IDENTITY,
        ));
        for i in 0..8 {
            let body = system.num_components;
            system.num_components += 1;
            let t = DVec3::new(i as f64 * 4.0, 1.0, 0.5);
            for local in [DVec3::ZERO, DVec3::X * 2.0, DVec3::new(0.0, 3.0, 1.0)] {
                system.add_constraint(Mate::coincident(0, t + local, body, local));
            }
        }
        let eqs = RigidEquations::grounded(&system);
        let (positions, rots) = ConstraintSolver::seed_fixed(&system);
        let mut params = pack(&positions, &rots);
        let mut clusters: Vec<Vec<usize>> = Vec::new();
        for group in components(&eqs, &params) {
            eqs.snap_grounded(&group, &mut params);
            clusters.extend(components_of(&eqs, &group, &params));
        }
        let groups: Vec<&[usize]> = clusters.iter().map(Vec::as_slice).collect();
        assert!(groups.len() >= 8, "{} clusters", groups.len());
        assert_paths_agree(&eqs, &params, &system.held_columns(), &groups);
    }

    /// A gear stays in the mesh it was in first, however far it is off it and
    /// however far round, and is back in it where it was then.
    #[test]
    fn a_gear_keeps_its_mesh_and_counts_its_turns() {
        use crate::rigid3d::{Constraint, Frame, Joint};
        let mut system = ConstraintSystem::with_components(3);
        let frame = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
        for body in [1, 2] {
            system.add_constraint(Constraint::joint(0, frame, body, frame, Joint::Revolute));
        }
        let gear = system.add_constraint(Constraint::gear(0, 1, [10, 40]));
        let eqs = RigidEquations::new(&system);
        let off = |first: f64, second: f64| {
            let turned = [0.0, first, second].map(DQuat::from_rotation_z);
            let mut out = [0.0];
            eqs.residuals(gear, &pack(&[DVec3::ZERO; 3], &turned), &mut out);
            out[0]
        };
        let close = |is: f64, want: f64| assert!((is - want).abs() < 1e-12, "{is} not {want}");
        let pitch = std::f64::consts::TAU / 40.0;
        // Two teeth on from where both are at nothing, and a little.
        let start = || off(0.0, 2.0 * pitch + 0.01);
        close(start(), 0.01);
        close(off(0.0, 2.7 * pitch), 0.7 * pitch);
        close(off(0.0, 4.0 * pitch), 2.0 * pitch);
        // Three times round, two radians at a time.
        for k in 0..=10 {
            let turned = 2.0 * f64::from(k);
            close(off(turned, 2.0 * pitch - 0.25 * turned), 0.0);
        }
        // Back at once, by more than a half turn.
        close(start(), 0.01);
        close(off(0.4, 2.0 * pitch), 0.1);
    }
}

#[cfg(test)]
mod tree_tests {
    use super::*;
    use crate::rigid3d::{Constraint, Frame, Joint};

    /// The bodies 0 and 5 are held, and one ground. Of every loop the pair with
    /// the fewest equations is left out; all there are between two bodies go
    /// together; and a gear joins nobody.
    #[test]
    fn a_tree_has_all_that_forms_no_loop() {
        let (o, x) = (DVec3::ZERO, DVec3::X);
        let at = Frame::new(o, DQuat::IDENTITY);
        let mut s = ConstraintSystem::with_components(6);
        let mut add = |c: Constraint| s.add_constraint(c);
        let ground = add(Constraint::fixed_with_orientation(0, o, DQuat::IDENTITY));
        add(Constraint::fixed_with_orientation(5, x, DQuat::IDENTITY));
        let hinge = |a, b| Constraint::joint(a, at, b, at, Joint::Revolute);
        let one = add(hinge(0, 1));
        let far = add(Constraint::distance(2, o, 5, o, 1.0));
        let two = add(hinge(1, 2));
        // Three and two are one more than the hinge of three to four.
        let point = add(Constraint::coincident(2, o, 3, o));
        let way = add(Constraint::parallel(3, x, 2, x));
        let ball = add(Constraint::coincident(3, o, 4, o));
        let last = add(hinge(4, 0));
        let turn = add(Constraint::drive(two, Coordinate::Angle, 0.1));
        let gear = add(Constraint::gear(one, two, [10, 20]));
        let alone = add(Constraint::fixed(3, x));
        let eqs = RigidEquations::grounded(&s);
        let group: Vec<usize> = (ground + 1..s.constraints.len()).collect();
        let tree = eqs.tree(&group);
        for (c, in_it) in [
            (one, true),
            (two, true),
            (turn, true),
            (point, true),
            (way, true),
            (last, true),
            (alone, true),
            (far, false),
            (ball, false),
            (gear, false),
        ] {
            assert_eq!(tree.contains(&c), in_it, "{c}");
        }
        assert_eq!(eqs.free_bodies(&group), [1, 2, 3, 4]);
    }
}
