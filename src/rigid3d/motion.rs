//! Moving an assembly: driving it, and dragging its parts ([`Motion`]).

use glam::{DQuat, DVec3};

use super::centred::{Centred, Extents, Grips};
use super::constraint::{ComponentId, ConstraintKind, ConstraintSystem};
use super::equations::{pack, unpack, RigidEquations, Turns, COLUMNS_PER_BODY, STORED_PER_BODY};
use super::mate::Relation;
use super::solver::PoseSolveOptions;
use super::Point3;
use crate::cholesky::Symbolic;
use crate::drag::{self, Aim, DragFrame, Session};
use crate::follow::{self, Change, Linear, Place, LEAP, LONGER};
use crate::numerics::{self, dot, CoreOptions, SolveResult, SolveStatus};
use crate::portable::Portable;
use crate::system::{self, Equations, Parts, Plans, SparseRow};

/// How far one step may turn what is driven: an angle is met at any turn.
const TURN: f64 = std::f64::consts::FRAC_PI_8;

/// How much the constraints are to change in a step (see [`Linear::leads_to`]): the
/// next is made as long as that takes, but no more than [`LONGER`] times as long as
/// the last.
const CHANGE: f64 = 0.25;

/// How far a step over a place where two branches may cross may come out from
/// where it was going to, over how far it went.
const STRAIGHT: f64 = 0.1;

/// The shortest step, in radians or of the size of what is moved.
const LEAST: f64 = 1.0e-7;

/// How far an assembly may go in a step, of its size, from where nothing says which
/// way it goes on.
const ELSEWHERE: f64 = 0.1;

/// How many iterations a step may take: one that needs more is too long.
const ITERATIONS: usize = 12;

/// How many steps one call may take: a motor driven [`TURN`] a step goes 256 turns
/// round in that many, and one asked for more stops there (see
/// [`Motion::drive_to`]).
const MOST_STEPS: usize = 4096;

/// What the constraints are met to, if the options ask for no more. Near a fold
/// what is left is worth its root.
const TOLERANCE: f64 = 1.0e-10;

/// What came of [`Motion::drive_to`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, PartialEq)]
pub struct DriveFrame {
    /// Whether the values are those that were asked for. If not, the assembly goes
    /// no further than this, or than a limit of one of its joints.
    pub reached: bool,
    /// The values as they are, in the order they were asked for.
    pub values: Vec<f64>,
    /// How the last step ended that was tried: [`SolveStatus::Converged`] when all
    /// was reached.
    pub status: SolveStatus,
    /// The RMS of what is left of the constraints of all that was moved.
    pub residual: f64,
    /// How many iterations it took, over all the steps.
    pub iterations: usize,
    /// Told to stop where bodies touch ([`Motion::stop_at_contact`]): the
    /// pairs of those it watches that touch where it is, within a
    /// millionth of the size of what moves, the lower body first; empty
    /// otherwise. Stopped by them, it is not `reached`.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub touching: Vec<(ComponentId, ComponentId)>,
}

/// A point of a body that is taken hold of, in the body's own coordinates.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grip {
    /// The body.
    pub body: ComponentId,
    /// The point, in the body's coordinates.
    #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
    pub point: Point3,
}

/// Where a [`Grip`] is to go.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Cursor {
    /// To a point.
    At(#[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))] Point3),
    /// Anywhere on the line through `origin` along `direction`, which is what is
    /// under a pixel of the screen. How far away the grip is is then up to the
    /// assembly, and it is seen to be under the cursor even where its way leads
    /// towards the viewer or away.
    On {
        /// A point of the line.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        origin: Point3,
        /// Its direction.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        direction: DVec3,
    },
}

/// An assembly on the move.
///
/// [`ConstraintSolver`](super::ConstraintSolver) finds poses that meet the
/// constraints, the ones nearest to where it starts as a rule. A `Motion` goes from
/// pose to pose the way the assembly itself would. It takes steps that are short
/// enough to tell that the constraints have changed bit by bit from the one to the
/// other (`crate::follow`), so it stays with the way the assembly is put together,
/// and when it stops short of where it was to go, that is how far it goes.
///
/// A parallelogram that is pressed flat can go on as a parallelogram or with its
/// coupler turning the other way. Both are ways to move, and what there is to choose
/// by is how it got there: it goes straight on. The same is done where the two are
/// so near to each other, a ten-thousandth of the size of it, that they are as good
/// as one; where they are not, the linkage turns and keeps to its own.
///
/// It has its own copy of the constraints and of the poses, and is kept for as long
/// as the motion goes on: how it came to where it is says how to go on from there.
/// A host that changes the assembly itself starts another.
///
/// ```
/// use glam::{DQuat, DVec3};
/// use gcs::rigid3d::{
///     Constraint, ConstraintSystem, Coordinate, Cursor, Frame, Grip, Joint, Motion,
/// };
///
/// // An arm, hinged to the ground.
/// let mut system = ConstraintSystem::with_components(2);
/// let ground = Constraint::fixed_with_orientation(0, DVec3::ZERO, DQuat::IDENTITY);
/// system.add_constraint(ground);
/// let frame = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
/// let hinge = system.add_constraint(Constraint::joint(0, frame, 1, frame, Joint::Revolute));
/// let poses = (vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
///
/// // By its tip.
/// let mut motion = Motion::new(&system, poses.0.clone(), poses.1.clone());
/// let tip = Grip { body: 1, point: DVec3::X * 2.0 };
/// let to = DQuat::from_rotation_z(0.5) * tip.point;
/// assert!(motion.drag_to(&[(tip, Cursor::At(to))]).reached);
///
/// // By a motor, one and a half times round.
/// let drive = system.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 0.0));
/// let mut motion = Motion::new(&system, poses.0, poses.1);
/// let half = std::f64::consts::PI;
/// assert!(motion.drive_to(&[(drive, 3.0 * half)]).reached);
/// let (_, rotations) = motion.poses();
/// assert!((rotations[1] * DVec3::X + DVec3::X).length() < 1e-9);
/// ```
pub struct Motion {
    /// The system as the host gave it.
    system: ConstraintSystem,
    /// As it is solved: a rigid group one body (see [`crate::rigid3d::group`]).
    solved: ConstraintSystem,
    /// Where its gears, racks and couplings have turned to.
    turns: Turns,
    options: CoreOptions,
    fixed: Vec<bool>,
    /// The constraints of each part that moves on its own, the limits with them.
    clusters: Vec<Vec<usize>>,
    params: Vec<f64>,
    /// Where it was before this, when it was driven here: the last place that is as
    /// far back as [`LEAP`].
    passed: Option<Passed>,
    /// Whether the last drive ended before it was where it was to go.
    ended: bool,
    /// The analysis of what was driven last.
    symbolic: Option<Symbolic>,
    hold: Option<(Hold, Session)>,
    /// The pairs of bodies a drive is not to take further into each other:
    /// none watched, or these (empty: every two bodies with shapes).
    contact: Option<Vec<(ComponentId, ComponentId)>>,
}

/// A place a drive was at, and the values there.
struct Passed {
    at: Vec<(usize, f64)>,
    params: Vec<f64>,
}

/// What is kept while the same grips are dragged.
struct Hold {
    grips: Vec<Grip>,
    extents: Extents,
    loose: Vec<ComponentId>,
    plans: Plans,
}

/// The way of some values from what they are to others.
struct Course<'a> {
    to: &'a [(usize, f64)],
    from: Vec<f64>,
    /// What is one for each: a radian, or the size of what moves.
    units: Vec<f64>,
    /// The clusters they are in, and all of the constraints of those.
    clusters: &'a [Vec<usize>],
    group: &'a [usize],
    extents: &'a Extents,
    /// The size of what moves.
    size: f64,
}

impl Course<'_> {
    /// The values when so much of the way is done.
    fn at(&self, done: f64) -> Vec<(usize, f64)> {
        let each = self.to.iter().zip(&self.from);
        let value = |to: f64, from: f64| {
            if done < 1.0 {
                from + (to - from) * done
            } else {
                to
            }
        };
        each.map(|(&(index, to), &from)| (index, value(to, from)))
            .collect()
    }

    /// How far it is from some values to others.
    fn between(&self, a: &[(usize, f64)], b: &[(usize, f64)]) -> f64 {
        let pairs = a.iter().zip(b).zip(&self.units);
        pairs.fold(0.0, |m, ((a, b), unit)| m.max(((a.1 - b.1) / unit).abs()))
    }
}

/// Whether two lists of values are of the same constraints.
fn alike(a: &[(usize, f64)], b: &[(usize, f64)]) -> bool {
    a.iter().map(|of| of.0).eq(b.iter().map(|of| of.0))
}

impl Motion {
    /// The assembly `system` at these poses, which are to meet its constraints, or
    /// nearly: they are brought to first.
    pub fn new(system: &ConstraintSystem, positions: Vec<Point3>, rotations: Vec<DQuat>) -> Self {
        Self::with_options(system, positions, rotations, &PoseSolveOptions::default())
    }

    /// The same with options for the solve of each step. A tolerance above `1e-10`
    /// and more than 12 iterations are of no use to one, and neither is another
    /// start: those count as if they were not given.
    pub fn with_options(
        system: &ConstraintSystem,
        positions: Vec<Point3>,
        rotations: Vec<DQuat>,
        options: &PoseSolveOptions,
    ) -> Self {
        system.assert_poses(positions.len(), rotations.len());
        let given = system.clone();
        let solved = system.solved_form().into_owned();
        let system = &solved;
        let mut params = pack(&positions, &rotations);
        let eqs = RigidEquations::grounded(system).with_limits();
        let all = system::all_indices(&eqs);
        eqs.snap_grounded(&all, &mut params);
        let clusters = system::components_of(&eqs, &all, &params);
        let fixed = system.held_columns();
        let core = options.core();
        Self {
            options: CoreOptions {
                tolerance: core.tolerance.min(TOLERANCE),
                max_iterations: core.max_iterations.min(ITERATIONS),
                on_failure: Default::default(),
                // A step that runs out of iterations is too long: it is
                // shortened, not tried again another way. So is one that
                // comes to rest with what it asks disagreeing a little with
                // a limit.
                damped_retry: false,
                rest_converges: false,
                left: None,
                ..core
            },
            fixed,
            clusters,
            params,
            passed: None,
            ended: false,
            symbolic: None,
            hold: None,
            solved,
            system: given,
            turns: Turns::default(),
            contact: None,
        }
    }

    /// Whether a drive ([`Motion::drive_to`]) or a drag ([`Motion::drag_to`])
    /// stops where bodies touch: with `pairs` (an empty list: every two
    /// bodies that carry shapes, [`ConstraintSystem::set_shapes`]) it takes
    /// no step that would take two of them further into each other than
    /// they were, and so stops where they come to touch, as it does at a
    /// limit; `None` for it to go through. Two that are into each other when
    /// it starts may come apart, and go no deeper. A drive's frame names what
    /// touches where it stopped ([`DriveFrame::touching`]); so does
    /// [`Motion::touching`], after a drag or at any time.
    ///
    /// ```
    /// use gcs::rigid3d::{
    ///     Constraint, ConstraintKind, ConstraintSystem, Coordinate, Frame, Joint, Motion, Shape,
    /// };
    /// use glam::{DQuat, DVec3};
    ///
    /// // A ball on a slider along x, towards a wall at x = 5.
    /// let mut system = ConstraintSystem::with_components(2);
    /// system.add_constraint(Constraint::new(ConstraintKind::Fixed {
    ///     body: 0,
    ///     position: DVec3::ZERO,
    ///     orientation: Some(DQuat::IDENTITY),
    /// }));
    /// // A prismatic joint slides along Z of its frames: here turned onto x.
    /// let along_x = Frame::new(DVec3::ZERO, DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2));
    /// let slider = system.add_constraint(Constraint::joint(0, along_x, 1, along_x, Joint::Prismatic));
    /// let drive = system.add_constraint(Constraint::drive(slider, Coordinate::Z, 0.0));
    /// let wall = Shape::Cuboid {
    ///     center: DVec3::new(5.5, 0.0, 0.0),
    ///     half: DVec3::new(0.5, 2.0, 2.0),
    ///     rotation: DQuat::IDENTITY,
    /// };
    /// system.set_shapes(0, vec![wall]);
    /// system.set_shapes(1, vec![Shape::Sphere { center: DVec3::ZERO, radius: 1.0 }]);
    /// let mut motion = Motion::new(&system, vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
    /// motion.stop_at_contact(Some(Vec::new()));
    /// let frame = motion.drive_to(&[(drive, 10.0)]);
    /// // It stops with the ball against the wall, 4 along.
    /// assert!(!frame.reached);
    /// assert!((frame.values[0] - 4.0).abs() < 1e-6);
    /// assert_eq!(frame.touching, vec![(0, 1)]);
    /// ```
    pub fn stop_at_contact(&mut self, pairs: Option<Vec<(ComponentId, ComponentId)>>) {
        self.contact = pairs;
    }

    /// The poses at `params`, the members of rigid groups placed.
    fn poses_at(&self, params: &[f64]) -> (Vec<Point3>, Vec<DQuat>) {
        let (mut positions, mut rotations) = unpack(params);
        self.system.place_members(&mut positions, &mut rotations);
        (positions, rotations)
    }

    /// Of the pairs watched for contact, each with how far apart it is at
    /// `params` (below nothing: how far into each other), those within
    /// `gap`.
    fn watched(&self, params: &[f64], gap: f64) -> Vec<((ComponentId, ComponentId), f64)> {
        let Some(pairs) = &self.contact else {
            return Vec::new();
        };
        let (positions, rotations) = self.poses_at(params);
        if pairs.is_empty() {
            let found =
                super::collide::interference(&self.system, &positions, &rotations, gap.max(0.0));
            return (found.into_iter())
                .filter(|i| i.clearance.distance <= gap)
                .map(|i| ((i.a, i.b), i.clearance.distance))
                .collect();
        }
        (pairs.iter())
            .filter_map(|&(a, b)| {
                let c = super::collide::clearance(&self.system, &positions, &rotations, a, b)?;
                (c.distance <= gap).then_some(((a.min(b), a.max(b)), c.distance))
            })
            .collect()
    }

    /// The bodies watched for contact.
    fn watched_bodies(&self) -> Vec<ComponentId> {
        let Some(pairs) = &self.contact else {
            return Vec::new();
        };
        let mut bodies: Vec<ComponentId> = if pairs.is_empty() {
            (0..self.system.num_components)
                .filter(|&b| !self.system.shapes(b).is_empty())
                .collect()
        } else {
            pairs.iter().flat_map(|&(a, b)| [a, b]).collect()
        };
        bodies.sort_unstable();
        bodies.dedup();
        bodies
    }

    /// Whether going from `from` to `to` moves a watched body further than a
    /// quarter of the least size of the shapes watched, at any of its points
    /// (its origin's way and its turn times how far its shapes reach): a
    /// step that does could go past what it should have met.
    fn too_far(&self, from: &[f64], to: &[f64]) -> bool {
        let bodies = self.watched_bodies();
        let extents: Vec<(f64, f64)> = (bodies.iter())
            .map(|&b| super::collide::extent(&self.system, b))
            .collect();
        let least = (extents.iter())
            .map(|e| e.1)
            .filter(|&e| e > 0.0)
            .fold(f64::INFINITY, f64::min);
        if !least.is_finite() {
            return false;
        }
        let ((p0, q0), (p1, q1)) = (self.poses_at(from), self.poses_at(to));
        (bodies.iter().zip(&extents)).any(|(&b, &(reach, _))| {
            let turn = (q1[b] * q0[b].inverse()).normalize();
            let angle = 2.0 * turn.xyz().length().arc_tangent2(turn.w.abs());
            (p1[b] - p0[b]).length() + angle * reach > 0.25 * least
        })
    }

    /// Whether going from `from` to `to` takes two watched bodies further
    /// into each other, by more than a billionth of `size`.
    fn goes_into(&self, from: &[f64], to: &[f64], size: f64) -> bool {
        if self.contact.is_none() {
            return false;
        }
        let slack = 1.0e-9 * size;
        let before = self.watched(from, 0.0);
        (self.watched(to, 0.0).into_iter()).any(|(pair, distance)| {
            let was = before
                .iter()
                .find(|(p, _)| *p == pair)
                .map_or(0.0, |(_, d)| d.min(0.0));
            distance < was - slack
        })
    }

    /// The poses as they are: positions and orientations.
    pub fn poses(&self) -> (Vec<Point3>, Vec<DQuat>) {
        let (mut positions, mut rotations) = unpack(&self.params);
        self.system.place_members(&mut positions, &mut rotations);
        (positions, rotations)
    }

    /// The constraints, with the values as they are.
    pub fn system(&self) -> &ConstraintSystem {
        &self.system
    }

    /// Takes the values of some constraints to others, together and evenly, and the
    /// assembly along: by [`ConstraintKind::Drive`] a joint, and as well whatever
    /// else has a value ([`ConstraintKind::value`]), such as a distance.
    ///
    /// All that is between is gone through, by steps as short as it takes. An angle
    /// of more than a turn is that many turns, and one that was at 6.2 and is to be
    /// at 0.1 goes back all the way: to go on it has to be told 6.4.
    ///
    /// Where the assembly goes no further, it stops, to within `1e-7` of a radian or
    /// of its own size; and so it does at a limit that its joints cannot all keep.
    /// It stops too after 4096 steps (a motor 256 turns round), not there yet: a host
    /// that asks for more calls again; and when it is told to stop
    /// ([`crate::Stop`]), as [`SolveStatus::Interrupted`].
    ///
    /// Nothing moves when one of them has no value, or is not enforced, or is to go
    /// to what is no number.
    pub fn drive_to(&mut self, to: &[(usize, f64)]) -> DriveFrame {
        let is = |&(index, to): &(usize, f64)| {
            let there = index < self.solved.constraints.len() && self.solved.is_active(index);
            let value = there.then(|| self.solved.constraint_value(index)).flatten();
            value.filter(|_| to.is_finite())
        };
        let from: Vec<f64> = to.iter().map(|one| is(one).unwrap_or(f64::NAN)).collect();
        let mut frame = DriveFrame {
            reached: false,
            values: from.clone(),
            status: SolveStatus::Stalled,
            residual: 0.0,
            iterations: 0,
            touching: Vec::new(),
        };
        if to.is_empty() {
            return DriveFrame {
                reached: true,
                status: SolveStatus::Converged,
                ..frame
            };
        }
        let driven = |group: &&Vec<usize>| to.iter().any(|(index, _)| group.contains(index));
        let clusters: Vec<Vec<usize>> = self.clusters.iter().filter(driven).cloned().collect();
        let group = clusters.concat();
        if from.iter().all(|v| v.is_finite()) {
            let extents = Extents::of(&self.solved, &self.params, &[]);
            let size = extents.size_of(&self.solved, &group, &self.params);
            let unit = |&(index, _): &(usize, f64)| if self.is_angle(index) { 1.0 } else { size };
            let course = Course {
                to,
                from,
                units: to.iter().map(unit).collect(),
                clusters: &clusters,
                group: &group,
                extents: &extents,
                size,
            };
            let done = self.follow(&course, 1.0, &mut frame);
            let values = course.at(done);
            self.set(&values);
            frame.values = values.into_iter().map(|(_, value)| value).collect();
            frame.reached = done >= 1.0;
            self.ended = !frame.reached;
            if frame.reached {
                frame.status = SolveStatus::Converged;
            }
            self.hold = None;
            if self.contact.is_some() {
                let gap = 1.0e-6 * size;
                frame.touching = (self.watched(&self.params, gap).into_iter())
                    .map(|(pair, _)| pair)
                    .collect();
            }
        }
        let eqs = self.grounded();
        frame.residual = numerics::rms(&system::eval_residuals(&eqs, &group, &self.params));
        frame
    }

    /// Goes along `course` until so much of it is done, or as far as it leads: how
    /// much is.
    fn follow(&mut self, course: &Course, until: f64, frame: &mut DriveFrame) -> f64 {
        let way = course.between(&course.at(0.0), &course.at(1.0));
        let turns = (course.to.iter().zip(&course.from))
            .filter(|((index, _), _)| self.is_angle(*index))
            .fold(0.0_f64, |m, ((_, to), from)| m.max((to - from).abs()));
        let most = if turns > TURN { TURN / turns } else { 1.0 };

        let here = self.params.clone();
        let Some(here) = self.settle(course, 0.0, here, frame) else {
            return 0.0;
        };
        let mut here = self.place(course, here);
        self.params.clone_from(&here.params);
        // The first step is for the way it goes. Where it has come to an end it is, as
        // likely as not, to go further still.
        let is_new = self.onward(course, [0.0, 1.0]).is_none();
        let first = match (self.ended, is_new) {
            (true, _) => 10.0 * LEAST / way,
            (false, true) => LEAP / way,
            (false, false) => most,
        };
        let (mut done, mut step) = (0.0_f64, most.min(first));
        // Whether a place where branches cross has been looked for from here, and
        // whether to leap over one.
        let (mut looked, mut leapt) = (false, false);
        // Whether a step was refused for taking bodies into each other: from
        // then on nothing is leapt over.
        let mut touched = false;
        let mut steps = 0;
        while done < until {
            steps += 1;
            if steps > MOST_STEPS {
                break;
            }
            if numerics::interrupted() {
                frame.status = SolveStatus::Interrupted;
                break;
            }
            let goal = if done + step < until - 1.0e-12 {
                done + step
            } else {
                until
            };
            let mut change = None;
            let from = self.onward(course, [done, goal]);
            let from = from.unwrap_or_else(|| self.params.clone());
            if let Some(there) = self.settle(course, goal, from, frame) {
                let there = self.place(course, there);
                change = match here.linear.leads_to(&there.linear, &mut self.symbolic) {
                    Change::Small(by) => Some(by),
                    Change::Turned if !looked => {
                        looked = true;
                        let over = self.goes_over(course, [done, goal], &here, &there, frame);
                        over.then_some(CHANGE)
                    }
                    _ => None,
                };
                let into = change.is_some()
                    && (self.too_far(&here.params, &there.params)
                        || self.goes_into(&here.params, &there.params, course.size));
                if into {
                    change = None;
                    touched = true;
                }
                if change.is_some() {
                    self.go_on(course, [done, goal], there.params.clone());
                    (done, here, looked, leapt) = (goal, there, false, false);
                } else if !into {
                    frame.status = SolveStatus::BranchFlip;
                }
            }
            step = match change {
                Some(_) if step == first && is_new => most,
                Some(change) => (step * (CHANGE / change).min(LONGER)).min(most),
                None => 0.5 * step.min(until - done),
            };
            if step >= until - done {
                continue;
            }
            // So short a step is the sign of a place where it folds, or ends.
            if step * way < LEAP && !leapt && !touched && self.contact.is_none() {
                leapt = true;
                let goal = (done + LEAP / way).min(until);
                if let Some(there) = self.leap(course, [done, goal], frame) {
                    here = self.place(course, there);
                    self.go_on(course, [done, goal], here.params.clone());
                    (done, step, looked, leapt) = (goal, (LEAP / way).min(most), false, false);
                }
            }
            if step * way < LEAST {
                break;
            }
        }
        done
    }

    /// Where the constraints are met when so much of `course` is done, from `params`
    /// on: with the limits in, if that comes out past one.
    fn settle(
        &mut self,
        course: &Course,
        done: f64,
        mut params: Vec<f64>,
        frame: &mut DriveFrame,
    ) -> Option<Vec<f64>> {
        self.set(&course.at(done));
        let solved = self.solve(&mut params, course.clusters);
        frame.iterations += solved.iterations;
        frame.status = solved.status;
        solved.converged.then_some(params)
    }

    /// The assembly at `there`, where `goal` of `course` is done, gone to from where
    /// `done` was.
    fn go_on(&mut self, course: &Course, [done, goal]: [f64; 2], there: Vec<f64>) {
        let (at, next) = (course.at(done), course.at(goal));
        let params = std::mem::replace(&mut self.params, there);
        let same = self
            .passed
            .as_ref()
            .is_some_and(|passed| alike(&passed.at, &at));
        if !same || course.between(&at, &next) >= LEAP {
            self.passed = Some(Passed { at, params });
        }
    }

    /// Whether the step from `here`, where `done` of `course` is, to `there`, where
    /// `goal` is, goes over a place where two branches cross.
    fn goes_over(
        &mut self,
        course: &Course,
        [done, goal]: [f64; 2],
        here: &Place,
        there: &Place,
        frame: &mut DriveFrame,
    ) -> bool {
        let apart = |a: &[f64], b: &[f64]| course.extents.apart(a, b);
        let near = LEAP * course.size;
        let mut symbolic = self.symbolic.take();
        let goes = follow::crosses(&apart, here, there, near, &mut symbolic, &mut |by| {
            let part = done + by * (goal - done);
            let from = self.onward(course, [done, part]);
            let from = from.unwrap_or_else(|| here.params.clone());
            let at = self.settle(course, part, from, frame)?;
            Some(self.place(course, at))
        });
        self.symbolic = symbolic;
        goes
    }

    /// Where it would be at `goal` of `course`, going on from where `done` is the way it
    /// came here. `None` where it did not come by these values, or not along this way.
    fn onward(&self, course: &Course, [done, goal]: [f64; 2]) -> Option<Vec<f64>> {
        let (here, next) = (course.at(done), course.at(goal));
        let passed = self.passed.as_ref()?;
        let by = |a: &[(usize, f64)], b: &[(usize, f64)]| -> Vec<f64> {
            a.iter().zip(b).map(|(a, b)| b.1 - a.1).collect()
        };
        let (was, is) = (by(&passed.at, &here), by(&here, &next));
        let times = dot(&was, &is) / dot(&was, &was);
        let off: Vec<f64> = was
            .iter()
            .zip(&is)
            .map(|(was, is)| is - times * was)
            .collect();
        let same = alike(&passed.at, &here) && numerics::norm(&off) <= 0.01 * numerics::norm(&is);
        same.then(|| course.extents.onward(&passed.params, &self.params, times))
    }

    /// Where it is when it goes straight on from `done` of `course` to `goal`, if it
    /// can.
    fn leap(
        &mut self,
        course: &Course,
        [done, goal]: [f64; 2],
        frame: &mut DriveFrame,
    ) -> Option<Vec<f64>> {
        self.look_back(course, &course.at(done), frame);
        let on = self.onward(course, [done, goal]);
        let from = on.as_ref().unwrap_or(&self.params).clone();
        let there = self.settle(course, goal, from, frame)?;
        let apart = |a: &[f64]| course.extents.apart(a, &there);
        let is_near = match &on {
            Some(on) => apart(on) <= STRAIGHT * course.extents.apart(on, &self.params),
            // Nothing says which way it goes on: either will do.
            None => apart(&self.params) <= ELSEWHERE * course.size,
        };
        is_near.then_some(there)
    }

    /// Where it was just before it came here, where the values are `here`: from the
    /// last place it was at, if that is further back, all the way again but for a
    /// [`LEAP`].
    fn look_back(&mut self, course: &Course, here: &[(usize, f64)], frame: &mut DriveFrame) {
        let far = |passed: &Passed| course.between(&passed.at, here);
        let is_far = |passed: &Passed| alike(&passed.at, here) && far(passed) > 2.0 * LEAP;
        let Some(last) = self.passed.take_if(|passed| is_far(passed)) else {
            return;
        };
        let again = Course {
            to: here,
            from: last.at.iter().map(|(_, value)| *value).collect(),
            units: course.units.clone(),
            ..*course
        };
        let until = 1.0 - LEAP / far(&last);
        let params = std::mem::replace(&mut self.params, last.params);
        let done = self.follow(&again, until, frame);
        let before = std::mem::replace(&mut self.params, params);
        self.passed = (done >= until).then(|| Passed {
            at: again.at(done),
            params: before,
        });
    }

    /// Takes each grip to its cursor, or as near to it as the assembly goes, and the
    /// rest along as little as that takes.
    ///
    /// Every constraint is kept, a drive like any other: a joint with a motor on it
    /// does not give way. Parts that no constraint holds trail behind the grip, as
    /// what is pulled over a table does; several grips on one part turn it at will.
    /// For how it goes, what it does where the assembly goes no further, and what
    /// the result says, see [`crate::drag`].
    ///
    /// Told to stop where bodies touch ([`Motion::stop_at_contact`]), it goes
    /// from where the grips are towards the cursors by pieces, none of which
    /// takes two watched bodies further into each other or moves one further
    /// than a quarter of the least shape, the last cut down to where they
    /// touch; the frame has not reached, and [`Motion::touching`] names them.
    ///
    /// One frame after the other, with the same grips as long as the mouse is down.
    /// Nothing moves when a body is none, or a number is not finite.
    pub fn drag_to(&mut self, drags: &[(Grip, Cursor)]) -> DragFrame {
        // A body of a rigid group is dragged by the one that stands for it;
        // a grip on a scaled body is as far out as the body is large.
        let carriers = self.system.carriers();
        let carried = |grip: &Grip| {
            let point = grip.point * self.system.component_scale(grip.body);
            match carriers.get(grip.body).copied().flatten() {
                Some((stands, at)) => Grip {
                    body: stands,
                    point: at.point(point),
                },
                None => Grip { point, ..*grip },
            }
        };
        let drags: Vec<(Grip, Cursor)> = (drags.iter())
            .map(|(grip, cursor)| (carried(grip), *cursor))
            .collect();
        let drags = &drags[..];
        let grips: Vec<Grip> = drags.iter().map(|(grip, _)| *grip).collect();
        let is_there = |(grip, cursor): &(Grip, Cursor)| {
            let cursor = match *cursor {
                Cursor::At(at) => at.is_finite(),
                Cursor::On { origin, direction } => {
                    origin.is_finite() && direction.is_finite() && direction != DVec3::ZERO
                }
            };
            let live = grip.body < self.solved.num_components
                && !self.solved.is_component_removed(grip.body);
            live && grip.point.is_finite() && cursor
        };
        let nowhere = |motion: &Self, status, iterations| DragFrame {
            status,
            residual: system::residual_rms(&motion.grounded(), &motion.params),
            iterations,
            tracking_error: f64::INFINITY,
            reached: false,
        };
        if !drags.iter().all(is_there) {
            return nowhere(self, SolveStatus::Stalled, 0);
        }
        (self.passed, self.ended) = (None, false);
        let mut iterations = 0;
        if self
            .hold
            .as_ref()
            .is_none_or(|(hold, _)| hold.grips != grips)
        {
            let gripped = |group: &&Vec<usize>| {
                let mut bodies = group.iter().flat_map(|&index| self.solved.bodies_of(index));
                bodies.any(|body| grips.iter().any(|grip| grip.body == body))
            };
            let clusters: Vec<Vec<usize>> = self.clusters.iter().filter(gripped).cloned().collect();
            let mut here = self.params.clone();
            let solved = self.solve(&mut here, &clusters);
            if !solved.converged {
                return nowhere(self, solved.status, solved.iterations);
            }
            (self.params, iterations) = (here, solved.iterations);
            self.hold = Some(Hold::new(&self.solved, &self.params, &self.fixed, grips));
        }
        let (hold, mut session) = self.hold.take().expect("made above");
        let at: Vec<f64> = (drags.iter())
            .flat_map(|(_, cursor)| match cursor {
                Cursor::At(at) => at.to_array(),
                Cursor::On { origin, .. } => origin.to_array(),
            })
            .collect();
        let seen = |(n, (_, cursor)): (usize, &(Grip, Cursor))| -> Vec<SparseRow> {
            let along = match cursor {
                Cursor::At(_) => DVec3::AXES.to_vec(),
                Cursor::On { direction, .. } => {
                    let (x, y) = direction.normalize().any_orthonormal_pair();
                    vec![x, y]
                }
            };
            let row = |axis: DVec3| (0..3).map(|k| (3 * n + k, axis[k])).collect();
            along.into_iter().map(row).collect()
        };
        let seen: Vec<Vec<SparseRow>> = drags.iter().enumerate().map(seen).collect();
        let aim = Aim {
            at: &at,
            seen: Some(&seen),
        };
        let mut frame = self.drag(&hold, &mut session, &aim);
        self.hold = Some((hold, session));
        frame.iterations += iterations;
        frame
    }

    /// One frame of it: told to stop where bodies touch
    /// ([`Motion::stop_at_contact`]), by pieces of the cursors' way from where
    /// the grips are, none that takes two watched bodies further into each
    /// other or moves one further than a quarter of the least shape, the
    /// last cut down to where they touch.
    fn drag(&mut self, hold: &Hold, session: &mut Session, aim: &Aim) -> DragFrame {
        if self.contact.is_none() {
            return self.drag_once(hold, session, aim);
        }
        let (positions, rotations) = unpack(&self.params);
        let from: Vec<f64> = (hold.grips.iter())
            .flat_map(|g| (positions[g.body] + rotations[g.body] * g.point).to_array())
            .collect();
        let to = aim.at;
        let way = (from.chunks(3).zip(to.chunks(3)))
            .map(|(a, b)| DVec3::from_slice(a).distance(DVec3::from_slice(b)))
            .fold(0.0_f64, f64::max);
        let size = hold.extents.size;
        let (mut done, mut step, mut iterations) = (0.0_f64, 1.0_f64, 0);
        let mut last: Option<DragFrame> = None;
        while done < 1.0 {
            let goal = (done + step).min(1.0);
            let at: Vec<f64> = (from.iter().zip(to))
                .map(|(a, b)| a + (b - a) * goal)
                .collect();
            let here = Aim {
                at: &at,
                seen: aim.seen,
            };
            let (params, kept) = (self.params.clone(), session.clone());
            let frame = self.drag_once(hold, session, &here);
            iterations += frame.iterations;
            let refused =
                self.too_far(&params, &self.params) || self.goes_into(&params, &self.params, size);
            if refused {
                let went = std::mem::replace(&mut self.params, params);
                *session = kept;
                if !self.too_far(&self.params, &went) {
                    // Short enough a way to go straight: as far along it as
                    // nothing goes into anything.
                    let (cut, took) = self.cut_at_contact(&went, size);
                    (self.params, iterations) = (cut, iterations + took);
                    break;
                }
                if step * way <= LEAST * size {
                    break;
                }
                step *= 0.5;
                continue;
            }
            done = goal;
            last = Some(frame);
            step = (2.0 * step).min(1.0 - done);
        }
        let eqs = hold.over(&self.solved, &self.turns);
        let handles = hold.handles(&eqs);
        let mut frame = last.unwrap_or_else(|| DragFrame {
            status: SolveStatus::Converged,
            residual: system::residual_rms(&self.grounded(), &self.params),
            iterations: 0,
            tracking_error: 0.0,
            reached: false,
        });
        frame.iterations = iterations;
        if done < 1.0 {
            frame.reached = false;
            frame.tracking_error = drag::distance_to(&handles, aim, &self.params);
        }
        frame
    }

    /// From where the assembly is towards `to`, a configuration a short way off
    /// that takes watched bodies into each other: as far as it goes before they
    /// do, each place on the way the poses blended and solved again; and the
    /// iterations that took.
    fn cut_at_contact(&self, to: &[f64], size: f64) -> (Vec<f64>, usize) {
        let from = self.params.clone();
        let ((p0, q0), (p1, q1)) = (unpack(&from), unpack(to));
        let span = (p0.iter().zip(&p1).zip(q0.iter().zip(&q1)))
            // The turn by its chord, 2 sin(angle / 2): no platform trigonometry.
            .map(|((a, b), (r, s))| a.distance(*b) + size * 2.0 * (r.inverse() * *s).xyz().length())
            .fold(0.0_f64, f64::max);
        let blend = |t: f64| {
            let positions: Vec<DVec3> = p0.iter().zip(&p1).map(|(a, b)| a.lerp(*b, t)).collect();
            let rotations: Vec<DQuat> = (q0.iter().zip(&q1))
                .map(|(a, b)| {
                    let b = if a.dot(*b) < 0.0 { -*b } else { *b };
                    a.lerp(b, t).normalize()
                })
                .collect();
            pack(&positions, &rotations)
        };
        let (mut lo, mut hi, mut best, mut iterations) = (0.0, 1.0, from.clone(), 0);
        while (hi - lo) * span > LEAST * size {
            let t = 0.5 * (lo + hi);
            let mut there = blend(t);
            let solved = self.solve(&mut there, &self.clusters);
            iterations += solved.iterations;
            if solved.converged && !self.goes_into(&from, &there, size) {
                (lo, best) = (t, there);
            } else {
                hi = t;
            }
        }
        (best, iterations)
    }

    /// The pairs of bodies watched for contact ([`Motion::stop_at_contact`])
    /// that touch where the assembly is, within a millionth of the reach of
    /// their shapes from the origin, the lower body first; none when nothing
    /// is watched.
    pub fn touching(&self) -> Vec<(ComponentId, ComponentId)> {
        if self.contact.is_none() {
            return Vec::new();
        }
        let (positions, _) = self.poses_at(&self.params);
        let reach = (self.watched_bodies().into_iter())
            .map(|b| positions[b].length() + super::collide::extent(&self.system, b).0)
            .fold(0.0_f64, f64::max);
        (self.watched(&self.params, 1.0e-6 * reach).into_iter())
            .map(|(pair, _)| pair)
            .collect()
    }

    /// One frame of a drag, whatever it takes bodies into.
    fn drag_once(&mut self, hold: &Hold, session: &mut Session, aim: &Aim) -> DragFrame {
        let limited = {
            let limits = self.grounded().limits(&self.params);
            (!limits.is_empty()).then(|| (limits, self.params.clone(), session.clone()))
        };
        self.carry(hold, aim);
        let eqs = hold.over(&self.solved, &self.turns);
        let handles = hold.handles(&eqs);
        let (params, fixed) = (&mut self.params, &self.fixed);
        let plans = &hold.plans;
        let (one, options) = (&|_| 1.0, &self.options);
        let mut frame = drag::frame(
            &eqs, params, fixed, plans, session, 0, &handles, aim, one, options, None,
        );
        let Some((was, start, before)) = limited else {
            return frame;
        };
        // What passes a limit is held to its end and starts again, the worst first
        // (see `crate::drag`).
        let mut system = self.solved.clone();
        for _ in 0..drag::STOPS {
            let eqs = RigidEquations::grounded(&system).remembering(&self.turns);
            let passed = |(index, is): (usize, f64)| {
                let unit = if self.is_angle(index) {
                    1.0
                } else {
                    hold.extents.size
                };
                let new = is.abs() > self.options.tolerance && !was.contains(&(index, is));
                new.then_some((index, is.abs() / unit))
            };
            let passed = eqs.limits(&self.params).into_iter().filter_map(passed);
            let Some((limit, _)) = passed.max_by(|a, b| a.1.total_cmp(&b.1)) else {
                return frame;
            };
            let Some(held) = eqs.held_at_its_end(limit, &self.params) else {
                break;
            };
            system.constraints[limit].kind = held;
            self.params.copy_from_slice(&start);
            *session = before.clone();
            let eqs = hold.over(&system, &self.turns);
            let handles = hold.handles(&eqs);
            let plans = Plans::new(&eqs, &self.params);
            let iterations = frame.iterations;
            let (params, fixed) = (&mut self.params, &self.fixed);
            frame = drag::frame_held(&eqs, params, fixed, &plans, &handles, aim, one, options);
            frame.iterations += iterations;
        }
        // Held by more than it can be: it stays where it was.
        self.params = start;
        let eqs = hold.over(&self.solved, &self.turns);
        frame.tracking_error = drag::distance_to(&hold.handles(&eqs), aim, &self.params);
        frame.reached = false;
        frame
    }

    /// Slides what hangs on nothing to within its own size of where it is dragged to.
    fn carry(&mut self, hold: &Hold, aim: &Aim) {
        let eqs = hold.over(&self.solved, &self.turns);
        let errors = drag::errors_at(&hold.handles(&eqs), aim, &self.params);
        let mut moved = Vec::new();
        for group in hold.plans.components() {
            let Some(bodies) = eqs.adrift(group) else {
                continue;
            };
            let of: Vec<DVec3> = (hold.grips.iter().zip(&errors))
                .filter(|(grip, _)| bodies.contains(&grip.body))
                .map(|(_, error)| DVec3::from_slice(error))
                .collect();
            let far = of.iter().sum::<DVec3>() / of.len().max(1) as f64;
            let size = eqs.drag_scale(group, &self.params);
            if far.length() > size {
                moved.push((bodies, far * (1.0 - size / far.length())));
            }
        }
        for (bodies, by) in moved {
            for body in bodies {
                let at = &mut self.params[body * STORED_PER_BODY..][..3];
                at.iter_mut()
                    .zip(by.to_array())
                    .for_each(|(at, by)| *at += by);
            }
        }
    }

    /// Its equations as a solve takes them, its gears, racks and couplings
    /// followed from where they were.
    fn grounded(&self) -> RigidEquations<'_> {
        RigidEquations::grounded(&self.solved).remembering(&self.turns)
    }

    /// Whether the value of a constraint, or what a limit is on, is an angle.
    fn is_angle(&self, index: usize) -> bool {
        match self.solved.constraints[index].kind {
            ConstraintKind::Drive { coordinate, .. } | ConstraintKind::Limit { coordinate, .. } => {
                coordinate.in_radians()
            }
            ConstraintKind::Angle { .. } => true,
            ConstraintKind::Mate { relation, .. } => {
                matches!(
                    relation,
                    Relation::Angle { .. } | Relation::AngleWithin { .. }
                )
            }
            _ => false,
        }
    }

    fn set(&mut self, to: &[(usize, f64)]) {
        for &(index, value) in to {
            self.solved.set_constraint_value(index, value);
            self.system.set_constraint_value(index, value);
        }
    }

    /// Solves `clusters` from `params`, with the limits in if it comes out past one.
    fn solve(&self, params: &mut [f64], clusters: &[Vec<usize>]) -> SolveResult {
        let solve = |eqs: &RigidEquations, params: &mut [f64]| {
            let (fixed, options) = (&self.fixed, &self.options);
            system::solve_components(
                eqs,
                params,
                fixed,
                Parts::Given(clusters),
                None,
                options,
                |_, _| {},
            )
        };
        let eqs = self.grounded();
        let mut solved = solve(&eqs, params);
        let passed = eqs
            .limits(params)
            .into_iter()
            .any(|(index, by)| by != 0.0 && clusters.iter().any(|group| group.contains(&index)));
        if solved.converged && passed {
            let limited = solve(&eqs.with_limits(), params);
            solved.iterations += limited.iterations;
            (solved.converged, solved.status) = (limited.converged, limited.status);
        }
        solved
    }

    /// The constraints of `course` at `params`, the limits left out.
    fn place(&self, course: &Course, params: Vec<f64>) -> Place {
        let eqs = self.grounded();
        Place {
            linear: Linear::of(&eqs, course.group, &params, &self.fixed),
            params,
        }
    }
}

impl Hold {
    /// The constraints of `system` over the columns that are dragged by.
    fn over<'a>(&'a self, system: &'a ConstraintSystem, turns: &Turns) -> Centred<'a> {
        let eqs = RigidEquations::grounded(system).remembering(turns);
        Centred::new(eqs, &self.extents, &self.loose)
    }

    /// The grips over those.
    fn handles<'a>(&'a self, eqs: &'a Centred<'a>) -> Grips<'a> {
        Grips {
            grips: &self.grips,
            eqs,
        }
    }

    /// A hold of `grips` on an assembly whose constraints are met at `params`.
    fn new(
        system: &ConstraintSystem,
        params: &[f64],
        fixed: &[bool],
        grips: Vec<Grip>,
    ) -> (Self, Session) {
        let extents = Extents::of(system, params, &grips);
        let eqs = RigidEquations::grounded(system);
        let touched = system::touched_params(&eqs, &system::all_indices(&eqs), params);
        let is_loose = |body: &ComponentId| {
            let column = body * COLUMNS_PER_BODY;
            !eqs.is_held(*body) && touched.binary_search(&column).is_err()
        };
        let mut loose: Vec<ComponentId> = grips.iter().map(|grip| grip.body).collect();
        loose.retain(is_loose);
        loose.sort_unstable();
        loose.dedup();
        let eqs = Centred::new(eqs, &extents, &loose);
        let plans = Plans::new(&eqs, params);
        let handles = Grips {
            grips: &grips,
            eqs: &eqs,
        };
        let session = Session::new(0, &handles, 0, &eqs, params, fixed, &plans, &|_| 1.0);
        let hold = Self {
            grips,
            extents,
            loose,
            plans,
        };
        (hold, session)
    }
}
