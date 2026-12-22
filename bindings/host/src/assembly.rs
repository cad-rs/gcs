//! An assembly held between the calls of a host: rigid bodies, where each is
//! and how it is turned, and the constraints between them, built, solved,
//! diagnosed and moved a call at a time, every call checked first, as
//! [`crate::Sketch`] is of a 2D sketch. It moves the way it is put together
//! by a [`Motion`]: drives stepped, bodies dragged.
//!
//! What the typed calls do not have (rigid groups, sub-assemblies, profiles
//! for cams and paths, advice, …) [`Assembly::edit`] and [`Assembly::query`]
//! make and answer, one edit or query as a request of the family `assembly`
//! has it (see [`crate::agent`]).

use std::sync::atomic::{AtomicU64, Ordering};

use glam::{DQuat, DVec3};
use serde::Serialize;
use serde_json::Value;

use gcs::interchange::Model;
use gcs::rigid3d::{
    Constraint, ConstraintKind, ConstraintSolver, ConstraintSystem, Cursor, DriveFrame, Grip,
    PoseSolveOptions,
};
use gcs::{Addition, Conflict, ConstraintState, Diagnosis, DragFrame, SolveStatus, Status};

use crate::{checked, finite, Error, Result};

/// An assembly held between the calls of a host (see the [module
/// docs](self)). Its bodies and constraints are numbered as
/// [`ConstraintSystem`] numbers them, and keep their numbers when others are
/// removed.
#[derive(Debug, Clone)]
pub struct Assembly {
    pub(crate) system: ConstraintSystem,
    /// Where each body is, by its id.
    pub(crate) positions: Vec<DVec3>,
    /// How each body is turned.
    pub(crate) rotations: Vec<DQuat>,
    /// Which state of which assembly it is: no other has had the number (a
    /// copy has it until either changes). A [`Motion`] goes on only from the
    /// state it left.
    stamp: u64,
}

/// The stamp of the next state of an assembly.
static STAMPS: AtomicU64 = AtomicU64::new(1);

fn new_stamp() -> u64 {
    STAMPS.fetch_add(1, Ordering::Relaxed)
}

impl Default for Assembly {
    fn default() -> Self {
        Assembly::of(ConstraintSystem::default(), Vec::new(), Vec::new())
    }
}

/// Where a body is and how it is turned: the quaternion `[x, y, z, w]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Pose {
    /// Where its origin is.
    pub position: [f64; 3],
    /// How it is turned.
    pub rotation: [f64; 4],
}

/// What a solve of an assembly came to: what [`gcs::SolveResult`] says of a
/// sketch, under the same names.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Solved {
    /// Whether it converged.
    pub converged: bool,
    /// Why it ended.
    pub status: SolveStatus,
    /// How many iterations it took, over its parts.
    pub iterations: usize,
    /// The RMS of what is left of the constraints.
    pub residual: f64,
}

/// An assembly on the move ([`gcs::rigid3d::Motion`]): what
/// [`Assembly::begin_motion`] gives and [`Assembly::drive_to`] and
/// [`Assembly::drag_to`] take, frame after frame, how it came to where it
/// is saying how it goes on. A change to the assembly by anything else ends
/// it: a frame asked for then is an error, and another is begun.
pub struct Motion {
    motion: gcs::rigid3d::Motion,
    /// The state of the assembly it left.
    stamp: u64,
}

impl std::fmt::Debug for Motion {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Motion")
            .field("stamp", &self.stamp)
            .finish()
    }
}

/// The rotation the quaternion `[x, y, z, w]` is: finite and of some length,
/// made of length 1.
pub(crate) fn turn(q: [f64; 4]) -> Result<DQuat> {
    finite("a rotation", &q)?;
    let q = DQuat::from_array(q);
    if q.length() <= 1.0e-12 {
        return Err(Error::new("a rotation of no length"));
    }
    Ok(q.normalize())
}

impl Assembly {
    /// An empty assembly.
    pub fn new() -> Self {
        Self::default()
    }

    /// The assembly of `system` with its bodies at `positions`, turned by
    /// `rotations`, one of each per body.
    pub(crate) fn of(
        system: ConstraintSystem,
        positions: Vec<DVec3>,
        rotations: Vec<DQuat>,
    ) -> Self {
        Assembly {
            system,
            positions,
            rotations,
            stamp: new_stamp(),
        }
    }

    /// The assembly of a document of [`gcs::interchange`] (checked as
    /// reading one is); a document of another family is an error.
    pub fn from_json(text: &str) -> Result<Self> {
        match Model::from_json(text).map_err(|e| Error::new(e.to_string()))? {
            Model::Assembly {
                system,
                positions,
                rotations,
            } => Ok(Assembly::of(*system, positions, rotations)),
            other => Err(Error::new(format!(
                "a document of the {} family, not of an assembly",
                other.family()
            ))),
        }
    }

    /// It as a document of [`gcs::interchange`].
    pub fn to_json(&self) -> Result<String> {
        self.model()
            .to_json()
            .map_err(|e| Error::new(e.to_string()))
    }

    /// It as a model of [`gcs::interchange`].
    pub(crate) fn model(&self) -> Model {
        Model::Assembly {
            system: Box::new(self.system.clone()),
            positions: self.positions.clone(),
            rotations: self.rotations.clone(),
        }
    }

    /// Its constraints.
    pub fn system(&self) -> &ConstraintSystem {
        &self.system
    }

    /// It is not as it was: a motion begun before goes on no more.
    pub(crate) fn changed(&mut self) {
        self.stamp = new_stamp();
    }

    // ── Bodies ──────────────────────────────────────────────────────────────

    /// Adds a body at `position`, turned by `rotation` (the quaternion `[x, y,
    /// z, w]`), `scale` times as large as the constraints on it draw it; its
    /// id.
    pub fn add_body(
        &mut self,
        position: [f64; 3],
        rotation: [f64; 4],
        scale: f64,
    ) -> Result<usize> {
        finite("a position", &position)?;
        let rotation = turn(rotation)?;
        if !(scale.is_finite() && scale > 0.0) {
            return Err(Error::new(format!("a body {scale} times as large")));
        }
        self.changed();
        let id = self.system.add_component();
        self.system.set_component_scale(id, scale);
        self.positions.push(position.into());
        self.rotations.push(rotation);
        Ok(id)
    }

    /// How many body slots there are (the removed ones too: ids do not
    /// shift).
    pub fn body_count(&self) -> usize {
        self.system.num_components
    }

    /// Where body `id` is and how it is turned.
    pub fn pose(&self, id: usize) -> Result<Pose> {
        self.body(id)?;
        Ok(Pose {
            position: self.positions[id].to_array(),
            rotation: self.rotations[id].to_array(),
        })
    }

    /// Puts body `id` at `position`, turned by `rotation` (what is not given
    /// stays as it is): where the next solve starts from.
    pub fn place(
        &mut self,
        id: usize,
        position: Option<[f64; 3]>,
        rotation: Option<[f64; 4]>,
    ) -> Result<()> {
        self.body(id)?;
        if let Some(position) = position {
            finite("a position", &position)?;
        }
        let rotation = rotation.map(turn).transpose()?;
        self.changed();
        if let Some(position) = position {
            self.positions[id] = position.into();
        }
        if let Some(rotation) = rotation {
            self.rotations[id] = rotation;
        }
        Ok(())
    }

    /// Makes body `id` `scale` times as large as the constraints on it draw
    /// it: a scaled instance of a part.
    pub fn set_body_scale(&mut self, id: usize, scale: f64) -> Result<()> {
        self.body(id)?;
        if !(scale.is_finite() && scale > 0.0) {
            return Err(Error::new(format!("a body {scale} times as large")));
        }
        self.changed();
        self.system.set_component_scale(id, scale);
        Ok(())
    }

    /// Holds body `id` where it is, turned as it is: the index of the `Fixed`
    /// constraint that does.
    pub fn ground(&mut self, id: usize) -> Result<usize> {
        self.body(id)?;
        let c = Constraint::new(ConstraintKind::Fixed {
            body: id,
            position: self.positions[id],
            orientation: Some(self.rotations[id]),
        });
        self.fits(&c)?;
        self.changed();
        Ok(self.system.add_constraint(c))
    }

    /// Removes body `id` and every constraint on it; the indices of those.
    pub fn remove_body(&mut self, id: usize) -> Result<Vec<usize>> {
        self.body(id)?;
        self.changed();
        Ok(self.system.remove_component(id))
    }

    /// Names body `id` `name`: no other body's name, kept through `compact`,
    /// gone with the body.
    pub fn set_body_name(&mut self, id: usize, name: &str) -> Result<()> {
        self.body(id)?;
        let named = self.system.set_component_name(id, name.to_owned());
        named.map_err(|e| Error::new(format!("body {id} cannot be named {name:?}: {e}")))
    }

    /// The name of body `id`, if it has one.
    pub fn body_name(&self, id: usize) -> Option<String> {
        self.system.names().entity(id).map(str::to_owned)
    }

    /// The body named `name`, if one is.
    pub fn body_named(&self, name: &str) -> Option<usize> {
        self.system.names().entity_named(name)
    }

    /// Takes out what was removed and numbers the rest anew (names stay): the
    /// new number of every old body and constraint.
    pub fn compact(&mut self) -> gcs::Renumbering {
        self.changed();
        let r = self.system.compact();
        let kept = |b: &usize| r.entity(*b).is_some();
        let bodies: Vec<usize> = (0..r.entities.len()).filter(kept).collect();
        self.positions = bodies.iter().map(|&b| self.positions[b]).collect();
        self.rotations = bodies.iter().map(|&b| self.rotations[b]).collect();
        r
    }

    // ── Constraints ─────────────────────────────────────────────────────────

    /// Adds the constraint `kind` (`{"Joint": {…}}`, `{"Distance": {…}}`, …)
    /// once it is checked against the assembly; its index.
    pub fn add_constraint(&mut self, kind: ConstraintKind) -> Result<usize> {
        let c = Constraint::new(kind);
        self.fits(&c)?;
        self.changed();
        Ok(self.system.add_constraint(c))
    }

    /// How many constraint slots there are (the removed ones too: indices do
    /// not shift).
    pub fn constraint_count(&self) -> usize {
        self.system.constraints.len()
    }

    /// Constraint `index`.
    pub fn constraint(&self, index: usize) -> Result<ConstraintKind> {
        self.constraint_slot(index)?;
        Ok(self.system.constraints[index].kind)
    }

    /// Removes constraint `index` (its slot stays).
    pub fn remove_constraint(&mut self, index: usize) -> Result<()> {
        self.constraint_slot(index)?;
        self.changed();
        self.system.remove_constraint(index);
        Ok(())
    }

    /// Enforces constraint `index` (`true`) or keeps it without enforcing it.
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> Result<()> {
        self.constraint_slot(index)?;
        self.changed();
        self.system.set_constraint_enabled(index, enabled);
        Ok(())
    }

    /// The value of dimension or drive `index`; none for a constraint
    /// without one.
    pub fn constraint_value(&self, index: usize) -> Result<Option<f64>> {
        self.constraint_slot(index)?;
        Ok(self.system.constraint_value(index))
    }

    /// Sets the value of dimension or drive `index` (a distance, an angle in
    /// radians, a joint's coordinate), met by the next solve.
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> Result<()> {
        self.constraint_slot(index)?;
        finite("a value", &[value])?;
        if !self.system.set_constraint_value(index, value) {
            return Err(Error::new(format!(
                "constraint {index} has no value to set"
            )));
        }
        self.changed();
        Ok(())
    }

    /// What constraint `index` measures where the bodies are; none for one
    /// without a value.
    pub fn measure(&self, index: usize) -> Result<Option<f64>> {
        self.constraint_slot(index)?;
        Ok(self.system.measure(index, &self.positions, &self.rotations))
    }

    /// Names constraint `index` `name`, as `set_body_name` a body.
    pub fn set_constraint_name(&mut self, index: usize, name: &str) -> Result<()> {
        self.constraint_slot(index)?;
        let named = self.system.set_constraint_name(index, name.to_owned());
        named.map_err(|e| Error::new(format!("constraint {index} cannot be named {name:?}: {e}")))
    }

    /// The name of constraint `index`, if it has one.
    pub fn constraint_name(&self, index: usize) -> Option<String> {
        self.system.names().constraint(index).map(str::to_owned)
    }

    /// The constraint named `name`, if one is.
    pub fn constraint_named(&self, name: &str) -> Option<usize> {
        self.system.names().constraint_named(name)
    }

    // ── Solving and diagnosing ──────────────────────────────────────────────

    /// The assembly, validated.
    fn valid(&self) -> Result<(&ConstraintSystem, &[DVec3], &[DQuat])> {
        checked(self.system.validate())?;
        Ok((&self.system, &self.positions, &self.rotations))
    }

    /// Solves it from where its bodies are, with `options` or the default
    /// ones.
    pub fn solve(&mut self, options: Option<PoseSolveOptions>) -> Result<Solved> {
        let options = options.unwrap_or_default();
        finite("a tolerance", &[options.tolerance])?;
        self.valid()?;
        self.changed();
        Ok(self.solve_with(options))
    }

    /// Solves it with `options`, checked.
    pub(crate) fn solve_with(&mut self, options: PoseSolveOptions) -> Solved {
        let solver = ConstraintSolver::with_options(options);
        let components = ConstraintSolver::components(&self.system);
        let (positions, rotations) = (self.positions.clone(), self.rotations.clone());
        let r = solver.solve_components_from(&self.system, &components, None, positions, rotations);
        (self.positions, self.rotations) = (r.positions, r.rotations);
        Solved {
            converged: r.converged,
            status: r.status,
            iterations: r.iterations,
            residual: r.residual,
        }
    }

    /// What is defined, free, redundant and conflicting.
    pub fn diagnose(&self) -> Result<Diagnosis> {
        let (sys, at, turned) = self.valid()?;
        Ok(gcs::rigid3d::diagnose_assembly(sys, at, turned))
    }

    /// How each body and constraint stands.
    pub fn status(&self) -> Result<Status> {
        let (sys, at, turned) = self.valid()?;
        Ok(gcs::rigid3d::assembly_status(sys, at, turned))
    }

    /// The sets of constraints that conflict.
    pub fn conflicts(&self) -> Result<Vec<Conflict>> {
        let (sys, at, turned) = self.valid()?;
        Ok(gcs::rigid3d::assembly_conflicts(sys, at, turned))
    }

    /// The degrees of freedom left.
    pub fn dof(&self) -> Result<i64> {
        Ok(self.diagnose()?.dof)
    }

    /// What adding the constraint `kind` would come to, without adding it.
    pub fn would_add(&self, kind: ConstraintKind) -> Result<Addition> {
        let c = Constraint::new(kind);
        self.fits(&c)?;
        let (sys, at, turned) = self.valid()?;
        Ok(gcs::rigid3d::assembly_what_if(sys, at, turned).would_add(&c))
    }

    // ── Moving ──────────────────────────────────────────────────────────────

    /// Begins moving it the way it is put together, from where its bodies
    /// are.
    pub fn begin_motion(&self) -> Result<Motion> {
        let (sys, at, turned) = self.valid()?;
        let motion = gcs::rigid3d::Motion::new(sys, at.to_vec(), turned.to_vec());
        Ok(Motion {
            motion,
            stamp: self.stamp,
        })
    }

    /// That `motion` goes on from where the assembly is.
    fn going_on(&self, motion: &Motion) -> Result<()> {
        if motion.stamp != self.stamp {
            return Err(Error::new(
                "the motion is not of the assembly as it stands (it changed since): begin another",
            ));
        }
        Ok(())
    }

    /// The bodies where `motion` has them, and it of the state that leaves.
    fn moved_by(&mut self, motion: &mut Motion) {
        (self.positions, self.rotations) = motion.motion.poses();
        self.changed();
        motion.stamp = self.stamp;
    }

    /// That constraint `index` can be driven to `value`: enforced, with a
    /// value, and `value` a number.
    pub(crate) fn drivable(&self, index: usize, value: f64) -> Result<()> {
        self.constraint_slot(index)?;
        finite("a value", &[value])?;
        let has = self.system.is_active(index) && self.system.constraint_value(index).is_some();
        if !has {
            return Err(Error::new(format!(
                "constraint {index} is no enforced constraint with a value to drive"
            )));
        }
        Ok(())
    }

    /// One frame of `motion`, by drives: the values of the constraints `to`
    /// names (drives, or any with a value) taken to theirs, together and
    /// evenly, the bodies following; where it goes no further, it stops there.
    /// What is driven keeps the value it came to.
    pub fn drive_to(&mut self, motion: &mut Motion, to: &[(usize, f64)]) -> Result<DriveFrame> {
        self.going_on(motion)?;
        for (k, &(index, value)) in to.iter().enumerate() {
            self.drivable(index, value)?;
            if to[..k].iter().any(|&(other, _)| other == index) {
                return Err(Error::new(format!(
                    "constraint {index} is driven twice in a frame"
                )));
            }
        }
        let frame = motion.motion.drive_to(to);
        for &(index, _) in to {
            if let Some(value) = motion.motion.system().constraint_value(index) {
                self.system.set_constraint_value(index, value);
            }
        }
        self.moved_by(motion);
        Ok(frame)
    }

    /// One frame of `motion`, by grips: each body taken hold of at a point of
    /// it (in its own coordinates) as near its cursor as the constraints let
    /// it.
    pub fn drag_to(&mut self, motion: &mut Motion, drags: &[(Grip, Cursor)]) -> Result<DragFrame> {
        self.going_on(motion)?;
        if drags.is_empty() {
            return Err(Error::new("a drag of no grip"));
        }
        for (grip, cursor) in drags {
            self.body(grip.body)?;
            finite("a grip", &grip.point.to_array())?;
            crate::agent::cursor_fits(cursor)?;
        }
        let frame = motion.motion.drag_to(drags);
        self.moved_by(motion);
        Ok(frame)
    }

    // ── Edits and queries by name ───────────────────────────────────────────

    /// Makes `edit`, an edit as a request of the family `assembly` takes it
    /// (`{"edit": "add_body", "name": "arm", "position": [1, 0, 0]}`): what it
    /// came to. An edit that cannot be made makes nothing.
    pub fn edit(&mut self, edit: Value) -> Result<Value> {
        let made = crate::agent::edit_assembly(self, edit);
        if made.is_ok() {
            self.changed();
        }
        made
    }

    /// The answer to `query`, a query as a request of the family `assembly`
    /// asks it (`{"query": "advise"}`).
    pub fn query(&self, query: Value) -> Result<Value> {
        crate::agent::query_assembly(self, query)
    }

    // ── Checks ──────────────────────────────────────────────────────────────

    /// Body `id` is there and not removed.
    pub(crate) fn body(&self, id: usize) -> Result<()> {
        let count = self.system.num_components;
        if id >= count {
            return Err(Error::new(format!(
                "there is no body {id}: there are {count}"
            )));
        }
        if self.system.is_component_removed(id) {
            return Err(Error::new(format!("body {id} has been removed")));
        }
        Ok(())
    }

    /// Constraint `index` is there and not removed.
    pub(crate) fn constraint_slot(&self, index: usize) -> Result<()> {
        let count = self.system.constraints.len();
        if index >= count {
            return Err(Error::new(format!(
                "there is no constraint {index}: there are {count}"
            )));
        }
        if self.system.constraint_state(index) == ConstraintState::Removed {
            return Err(Error::new(format!("constraint {index} has been removed")));
        }
        Ok(())
    }

    /// That `c` fits the assembly: added, the model would pass its check.
    pub(crate) fn fits(&self, c: &Constraint) -> Result<()> {
        self.system.check_constraint(c).map_err(crate::agent::unfit)
    }
}
