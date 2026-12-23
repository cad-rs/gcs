//! A 3D sketch held between the calls of a host, with the 2D sketches on its
//! workplanes: built, solved, diagnosed and dragged a call at a time, every
//! call checked first, as [`crate::Sketch`] is of a 2D one.
//!
//! What the typed calls do not have (copies by name, expressions, inference,
//! advice, the edits of a workplane's sketch, …) [`SpaceSketch::edit`] and
//! [`SpaceSketch::query`] make and answer, one edit or query as a request of
//! the family `space` has it (see [`crate::agent`]).

use serde::Serialize;
use serde_json::Value;

use gcs::interchange::Model;
use gcs::rigid3d::Cursor;
use gcs::space3d::{
    SpaceBy, SpaceConstraint, SpaceDrag, SpaceEntityKind, SpacePointRef, SpaceRenumbering,
};
use gcs::{Addition, Conflict, ConstraintState, Diagnosis, DragFrame, SolveOptions, SolveResult};

use crate::{checked, finite, Error, Result};

/// A 3D sketch held between the calls of a host (see the [module docs](self)).
///
/// Its entities and constraints are numbered as [`gcs::space3d::SpaceSketch`]
/// numbers them, and keep their numbers when others are removed. What a
/// diagnosis, a status or a conflict reports numbers the constraints of the
/// sketches on the workplanes after the 3D sketch's own, workplane by
/// workplane (and the entities the same way): constraint `c` of workplane
/// `w` is the 3D sketch's count, then the counts of the workplanes before,
/// then `c`.
#[derive(Debug, Clone, Default)]
pub struct SpaceSketch {
    pub(crate) sketch: gcs::space3d::SpaceSketch,
}

/// Where a workplane is: its origin and the directions of the x and the y of
/// its sketch; for one that moves, the entity of its frame; and its name.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct WorkplaneAt {
    /// Where `(0, 0)` of its sketch is.
    pub origin: [f64; 3],
    /// The directions of the x and the y of its sketch.
    pub axes: [[f64; 3]; 2],
    /// The entity that says where it is, for a workplane that moves.
    pub frame: Option<usize>,
    /// Its name, if it has one.
    pub name: Option<String>,
}

/// That the direction `d` has a length.
fn direction(what: &str, d: [f64; 3]) -> Result<()> {
    if d == [0.0; 3] {
        return Err(Error::new(format!("{what} along no direction")));
    }
    Ok(())
}

impl SpaceSketch {
    /// An empty 3D sketch.
    pub fn new() -> Self {
        Self::default()
    }

    /// The 3D sketch of a document of [`gcs::interchange`] (checked as
    /// reading one is); a document of another family is an error.
    pub fn from_json(text: &str) -> Result<Self> {
        match Model::from_json(text).map_err(|e| Error::new(e.to_string()))? {
            Model::Space { sketch } => Ok(SpaceSketch { sketch: *sketch }),
            other => Err(Error::new(format!(
                "a document of the {} family, not of a 3D sketch",
                other.family()
            ))),
        }
    }

    /// It as a document of [`gcs::interchange`].
    pub fn to_json(&self) -> Result<String> {
        let model = Model::Space {
            sketch: Box::new(self.sketch.clone()),
        };
        model.to_json().map_err(|e| Error::new(e.to_string()))
    }

    /// The 3D sketch itself.
    pub fn sketch(&self) -> &gcs::space3d::SpaceSketch {
        &self.sketch
    }

    // ── Entities ────────────────────────────────────────────────────────────

    /// Adds a point at `at`; its id.
    pub fn add_point(&mut self, at: [f64; 3]) -> Result<usize> {
        finite("a point", &at)?;
        Ok(self.sketch.add_point(at[0], at[1], at[2]))
    }

    /// Adds a line from `from` to `to`; its id.
    pub fn add_line(&mut self, from: [f64; 3], to: [f64; 3]) -> Result<usize> {
        finite("a line", &[from, to].concat())?;
        let ([x1, y1, z1], [x2, y2, z2]) = (from, to);
        Ok(self.sketch.add_line(x1, y1, z1, x2, y2, z2))
    }

    /// Adds the plane through `through` across `normal`; its id. Its
    /// parameters are its normal, made of length 1, and its distance from
    /// the origin along it.
    pub fn add_plane(&mut self, through: [f64; 3], normal: [f64; 3]) -> Result<usize> {
        finite("a plane", &[through, normal].concat())?;
        direction("a plane across a normal", normal)?;
        let [nx, ny, nz] = normal;
        let d = nx * through[0] + ny * through[1] + nz * through[2];
        Ok(self.sketch.add_plane(nx, ny, nz, d))
    }

    /// Adds a sphere about `center` of radius `r`; its id.
    pub fn add_sphere(&mut self, center: [f64; 3], r: f64) -> Result<usize> {
        finite("a sphere", &[&center[..], &[r]].concat())?;
        Ok(self.sketch.add_sphere(center[0], center[1], center[2], r))
    }

    /// Adds a cylinder of radius `r` about the axis through `through` along
    /// `axis`; its id.
    pub fn add_cylinder(&mut self, through: [f64; 3], axis: [f64; 3], r: f64) -> Result<usize> {
        finite("a cylinder", &[&through[..], &axis, &[r]].concat())?;
        direction("a cylinder", axis)?;
        let ([cx, cy, cz], [ax, ay, az]) = (through, axis);
        Ok(self.sketch.add_cylinder(cx, cy, cz, ax, ay, az, r))
    }

    /// Adds a cone: its apex, the direction of its axis into it, and the
    /// angle between the axis and its side, in radians; its id.
    pub fn add_cone(&mut self, apex: [f64; 3], axis: [f64; 3], angle: f64) -> Result<usize> {
        finite("a cone", &[&apex[..], &axis, &[angle]].concat())?;
        direction("a cone", axis)?;
        Ok(self.sketch.add_cone(apex, axis, angle))
    }

    /// Adds a torus about `center` and the direction `axis`: `major` the
    /// radius of the circle the middle of its tube goes round, `minor` that
    /// of the tube; its id.
    pub fn add_torus(
        &mut self,
        center: [f64; 3],
        axis: [f64; 3],
        major: f64,
        minor: f64,
    ) -> Result<usize> {
        finite("a torus", &[&center[..], &axis, &[major, minor]].concat())?;
        direction("a torus", axis)?;
        Ok(self.sketch.add_torus(center, axis, major, minor))
    }

    /// Adds a circle about `center` of radius `r`, in the plane across
    /// `normal`; its id.
    pub fn add_circle(&mut self, center: [f64; 3], r: f64, normal: [f64; 3]) -> Result<usize> {
        finite("a circle", &[&center[..], &normal, &[r]].concat())?;
        // Any x along the circle: the frame picks one.
        let frame =
            gcs::space3d::SpaceFrame3::sanitized(normal.into(), glam::DVec3::ZERO, 0.0, 0.0);
        let [cx, cy, cz] = center;
        Ok(self.sketch.add_circle(cx, cy, cz, r, frame))
    }

    /// Adds an arc about `center` of radius `r`, in the plane across
    /// `normal`: counter-clockwise about the normal from the angle `start` to
    /// `end`, in radians, measured from `x_axis` (as near to it as is in the
    /// plane); its id.
    pub fn add_arc(
        &mut self,
        center: [f64; 3],
        r: f64,
        normal: [f64; 3],
        x_axis: [f64; 3],
        start: f64,
        end: f64,
    ) -> Result<usize> {
        let numbers = [&center[..], &normal, &x_axis, &[r, start, end]].concat();
        finite("an arc", &numbers)?;
        let frame = gcs::space3d::SpaceFrame3::sanitized(normal.into(), x_axis.into(), start, end);
        let [cx, cy, cz] = center;
        Ok(self.sketch.add_arc(cx, cy, cz, r, frame))
    }

    /// Adds a Bézier spline of `control_points`, four or more; its id.
    pub fn add_spline(&mut self, control_points: &[[f64; 3]]) -> Result<usize> {
        if control_points.len() < 4 {
            let n = control_points.len();
            return Err(Error::new(format!(
                "a spline of {n} control points: four or more"
            )));
        }
        finite("a spline", &control_points.concat())?;
        let points: Vec<(f64, f64, f64)> =
            control_points.iter().map(|&[x, y, z]| (x, y, z)).collect();
        Ok(self.sketch.add_spline(&points))
    }

    /// Adds a B-spline curve of `control_points` over the knots, degree and
    /// weights of `basis` (see [`gcs::space3d::SpaceSketch::add_nurbs_spline`]);
    /// its id.
    pub fn add_nurbs_spline(
        &mut self,
        control_points: &[[f64; 3]],
        basis: gcs::Spline,
    ) -> Result<usize> {
        let n = control_points.len();
        if let Some(defect) = basis.defect(n) {
            return Err(Error::new(format!(
                "the spline of {n} control points {defect}"
            )));
        }
        finite("a spline", &control_points.concat())?;
        let points: Vec<(f64, f64, f64)> =
            control_points.iter().map(|&[x, y, z]| (x, y, z)).collect();
        Ok(self.sketch.add_nurbs_spline(&points, basis))
    }

    /// Adds a Bézier surface patch of `rows` rows of `cols` control points
    /// each, given row after row: two or more of each; its id.
    pub fn add_surface(
        &mut self,
        rows: usize,
        cols: usize,
        control_points: &[[f64; 3]],
    ) -> Result<usize> {
        if rows < 2 || cols < 2 || control_points.len() != rows * cols {
            return Err(Error::new(format!(
                "a surface of {rows} by {cols} with {} control points: two or more rows of two \
                 or more, each given once",
                control_points.len()
            )));
        }
        finite("a surface", &control_points.concat())?;
        let points: Vec<(f64, f64, f64)> =
            control_points.iter().map(|&[x, y, z]| (x, y, z)).collect();
        Ok(self.sketch.add_surface(rows, cols, &points))
    }

    /// Adds a B-spline surface of `rows` rows of `cols` control points each,
    /// given row after row, over the knots, degrees and weights of `basis`
    /// (see [`gcs::space3d::SpaceSketch::add_nurbs_surface`]); its id.
    pub fn add_nurbs_surface(
        &mut self,
        rows: usize,
        cols: usize,
        control_points: &[[f64; 3]],
        basis: gcs::space3d::SurfaceBasis,
    ) -> Result<usize> {
        if rows < 2 || cols < 2 || control_points.len() != rows * cols {
            return Err(Error::new(format!(
                "a surface of {rows} by {cols} with {} control points: two or more rows of two \
                 or more, each given once",
                control_points.len()
            )));
        }
        if let Some(defect) = basis.defect(rows, cols) {
            return Err(Error::new(format!(
                "the surface of {rows} by {cols} {defect}"
            )));
        }
        finite("a surface", &control_points.concat())?;
        let points: Vec<(f64, f64, f64)> =
            control_points.iter().map(|&[x, y, z]| (x, y, z)).collect();
        Ok(self.sketch.add_nurbs_surface(rows, cols, &points, basis))
    }

    /// Adds a variable of the value `value`, a number that 3D dimensions can
    /// be worked out from; its id.
    pub fn add_variable(&mut self, value: f64) -> Result<usize> {
        finite("a variable", &[value])?;
        Ok(self.sketch.add_variable(value))
    }

    /// Adds a copy of entity `of` that lies to it as `by` says, and the
    /// constraint that keeps it so: the copy's id and the constraint's
    /// index.
    pub fn add_copy(&mut self, of: usize, by: SpaceBy) -> Result<(usize, usize)> {
        self.entity(of)?;
        self.sketch
            .try_add_copy(of, by)
            .map_err(crate::agent::unfit)
    }

    /// Adds a workplane: the plane through `origin` across `normal`, held
    /// where it is, with an empty 2D sketch on it, whose x is along `x_axis`
    /// (as near to it as is across the normal; any, if none); its number.
    /// Workplanes are not removed, and keep their numbers.
    pub fn add_workplane(
        &mut self,
        origin: [f64; 3],
        normal: [f64; 3],
        x_axis: Option<[f64; 3]>,
    ) -> Result<usize> {
        // None: across the normal, any (the workplane picks one).
        let x_axis = x_axis.unwrap_or([0.0; 3]);
        finite("a workplane", &[origin, normal, x_axis].concat())?;
        direction("a workplane across a normal", normal)?;
        Ok(self.sketch.add_workplane(origin, normal, x_axis))
    }

    /// Lets workplane `w` move: where it is becomes six unknowns a solve
    /// finds with the rest, its sketch going with it. The entity of its frame,
    /// whose point (`{"Point": frame}`) is the plane's origin; the one it
    /// has, for a workplane that moves already.
    pub fn free_workplane(&mut self, w: usize) -> Result<usize> {
        self.workplane(w)?;
        Ok(self.sketch.free_workplane(w))
    }

    /// How many workplanes there are.
    pub fn workplane_count(&self) -> usize {
        self.sketch.workplanes().len()
    }

    /// Where workplane `w` is.
    pub fn workplane_at(&self, w: usize) -> Result<WorkplaneAt> {
        self.workplane(w)?;
        let pose = self.sketch.workplane_pose(w);
        Ok(WorkplaneAt {
            origin: pose.origin.to_array(),
            axes: [pose.axes[0].to_array(), pose.axes[1].to_array()],
            frame: self.sketch.workplanes()[w].frame(),
            name: self.sketch.workplane_name(w).map(str::to_owned),
        })
    }

    /// Names workplane `w` `name`: no other workplane's, written with the
    /// sketch.
    pub fn set_workplane_name(&mut self, w: usize, name: &str) -> Result<()> {
        self.workplane(w)?;
        let named = self.sketch.set_workplane_name(w, name);
        named.map_err(|e| Error::new(format!("workplane {w} cannot be named {name:?}: {e}")))
    }

    /// The name of workplane `w`, if it has one.
    pub fn workplane_name(&self, w: usize) -> Option<String> {
        self.sketch.workplane_name(w).map(str::to_owned)
    }

    /// The workplane named `name`, if one is.
    pub fn workplane_named(&self, name: &str) -> Option<usize> {
        self.sketch.workplane_named(name)
    }

    /// A copy of the 2D sketch on workplane `w`, to read (its edits are made
    /// by [`SpaceSketch::edit`]).
    pub fn workplane_sketch(&self, w: usize) -> Result<crate::Sketch> {
        let sketch = self.workplane(w)?.clone();
        Ok(crate::Sketch { sketch })
    }

    /// Removes entity `id` and every constraint on it; the indices of those.
    pub fn remove_entity(&mut self, id: usize) -> Result<Vec<usize>> {
        self.entity(id)?;
        Ok(self.sketch.remove_entity(id))
    }

    /// Holds every parameter of entity `id` where it is.
    pub fn fix_entity(&mut self, id: usize) -> Result<()> {
        self.entity(id)?;
        self.sketch.fix_entity(id);
        Ok(())
    }

    /// Lets every parameter of entity `id` move again.
    pub fn unfix_entity(&mut self, id: usize) -> Result<()> {
        self.entity(id)?;
        self.sketch.unfix_entity(id);
        Ok(())
    }

    /// Takes out what was removed, of the 3D sketch and of each workplane's,
    /// and numbers the rest anew (names stay): the new number of every old
    /// one.
    pub fn compact(&mut self) -> SpaceRenumbering {
        self.sketch.compact()
    }

    /// Names entity `id` `name`: no other entity's name, kept through
    /// `compact`, gone with the entity.
    pub fn set_entity_name(&mut self, id: usize, name: &str) -> Result<()> {
        self.entity(id)?;
        let named = self.sketch.set_entity_name(id, name);
        named.map_err(|e| Error::new(format!("entity {id} cannot be named {name:?}: {e}")))
    }

    /// The name of entity `id`, if it has one.
    pub fn entity_name(&self, id: usize) -> Option<String> {
        self.sketch.names().entity(id).map(str::to_owned)
    }

    /// The entity named `name`, if one is.
    pub fn entity_named(&self, name: &str) -> Option<usize> {
        self.sketch.names().entity_named(name)
    }

    /// Names constraint `index` `name`, as `set_entity_name` an entity.
    pub fn set_constraint_name(&mut self, index: usize, name: &str) -> Result<()> {
        self.constraint_slot(index)?;
        let named = self.sketch.set_constraint_name(index, name.to_owned());
        named.map_err(|e| Error::new(format!("constraint {index} cannot be named {name:?}: {e}")))
    }

    /// The name of constraint `index`, if it has one.
    pub fn constraint_name(&self, index: usize) -> Option<String> {
        self.sketch.names().constraint(index).map(str::to_owned)
    }

    /// The constraint named `name`, if one is.
    pub fn constraint_named(&self, name: &str) -> Option<usize> {
        self.sketch.names().constraint_named(name)
    }

    /// How many entity slots there are (the removed ones too: ids do not
    /// shift).
    pub fn entity_count(&self) -> usize {
        self.sketch.entities.len()
    }

    /// The kind of entity `id`.
    pub fn entity_kind(&self, id: usize) -> Result<SpaceEntityKind> {
        self.entity(id)
    }

    /// The parameters of entity `id`.
    pub fn entity_params(&self, id: usize) -> Result<Vec<f64>> {
        self.entity(id)?;
        let e = &self.sketch.entities[id];
        Ok(self.sketch.params[e.param_start..e.param_start + e.param_count()].to_vec())
    }

    /// Every parameter of the 3D sketch, in order (not those of its
    /// workplanes' sketches).
    pub fn params(&self) -> Vec<f64> {
        self.sketch.params.clone()
    }

    /// Where point `p` is, in space: a point of the 3D sketch, or of the
    /// sketch on a workplane (`{"OnWorkplane": {"workplane": 0, "point":
    /// …}}`).
    pub fn point_coords(&self, p: SpacePointRef) -> Result<[f64; 3]> {
        self.check_point(p)?;
        let (x, y, z) = self.sketch.point_position(p).expect("checked");
        Ok([x, y, z])
    }

    /// That `p` is a point of the 3D sketch or of a workplane's: its entity
    /// there, not removed, of a kind that has it.
    pub fn check_point(&self, p: SpacePointRef) -> Result<()> {
        if let Some((w, at)) = p.workplane() {
            self.workplane(w)?;
            if self.sketch.point_position(p).is_none() {
                return Err(Error::new(format!(
                    "{at:?} is no point of the sketch on workplane {w}"
                )));
            }
            return Ok(());
        }
        let kind = self.entity(p.entity())?;
        if !p.expected_kinds().contains(&kind) {
            return Err(Error::new(format!(
                "{p:?}: entity {} is a {kind:?}",
                p.entity()
            )));
        }
        if self.sketch.point_position(p).is_none() {
            return Err(Error::new(format!("{p:?}: no such point of it")));
        }
        Ok(())
    }

    // ── Constraints ─────────────────────────────────────────────────────────

    /// Adds constraint `c` once it is checked against the sketch
    /// ([`gcs::space3d::SpaceSketch::check_constraint`]); its index.
    pub fn add_constraint(&mut self, c: SpaceConstraint) -> Result<usize> {
        self.fits(&c)?;
        Ok(self.sketch.add_constraint(c))
    }

    /// How many constraint slots the 3D sketch has (the removed ones too:
    /// indices do not shift).
    pub fn constraint_count(&self) -> usize {
        self.sketch.constraints.len()
    }

    /// Constraint `index`.
    pub fn constraint(&self, index: usize) -> Result<SpaceConstraint> {
        self.constraint_slot(index)?;
        Ok(self.sketch.constraints[index].clone())
    }

    /// Removes constraint `index` (its slot stays).
    pub fn remove_constraint(&mut self, index: usize) -> Result<()> {
        self.constraint_slot(index)?;
        self.sketch.remove_constraint(index);
        Ok(())
    }

    /// Enforces constraint `index` (`true`) or keeps it without enforcing it.
    pub fn set_constraint_enabled(&mut self, index: usize, enabled: bool) -> Result<()> {
        self.constraint_slot(index)?;
        self.sketch.set_constraint_enabled(index, enabled);
        Ok(())
    }

    /// The value of dimension `index`; none for a constraint without one.
    pub fn constraint_value(&self, index: usize) -> Result<Option<f64>> {
        self.constraint_slot(index)?;
        Ok(self.sketch.constraints[index].value())
    }

    /// Sets the value of dimension `index` (a length, a distance, an angle in
    /// radians), met by the next solve.
    pub fn set_constraint_value(&mut self, index: usize, value: f64) -> Result<()> {
        self.constraint_slot(index)?;
        finite("a value", &[value])?;
        if self.sketch.set_constraint_value(index, value) {
            Ok(())
        } else {
            Err(Error::new(format!(
                "constraint {index} has no value to set (or an expression gives it)"
            )))
        }
    }

    /// What dimension `index` measures as the geometry stands; none for a
    /// constraint without a value.
    pub fn measure(&self, index: usize) -> Result<Option<f64>> {
        self.constraint_slot(index)?;
        Ok(self.valid()?.measure(index))
    }

    /// How hard constraint `index` is to be met: 0 (the default) is to be, a
    /// higher level gives way to each lower one.
    pub fn set_constraint_priority(&mut self, index: usize, level: u16) -> Result<()> {
        self.constraint_slot(index)?;
        self.sketch.set_constraint_priority(index, level);
        Ok(())
    }

    /// Makes dimension `index` a limit, what it measures to stay between
    /// `min` and `max` (an infinite end is none), or with `None` an equation
    /// again.
    pub fn set_constraint_limits(
        &mut self,
        index: usize,
        limits: Option<(f64, f64)>,
    ) -> Result<()> {
        self.constraint_slot(index)?;
        if let Some((min, max)) = limits {
            if min.is_nan() || max.is_nan() || min > max {
                return Err(Error::new(format!(
                    "limits from {min} to {max}: two numbers, the first not above the second"
                )));
            }
        }
        if self.sketch.set_constraint_limits(index, limits) {
            Ok(())
        } else {
            Err(Error::new(format!(
                "constraint {index} is no dimension to limit (or has an expression)"
            )))
        }
    }

    // ── Solving and diagnosing ──────────────────────────────────────────────

    /// The sketch, validated.
    fn valid(&self) -> Result<&gcs::space3d::SpaceSketch> {
        checked(self.sketch.validate())?;
        Ok(&self.sketch)
    }

    /// Solves it, with the sketches on its workplanes, with `options` or the
    /// default ones.
    pub fn solve(&mut self, options: Option<SolveOptions>) -> Result<SolveResult> {
        let options = options.unwrap_or_default();
        finite("a tolerance", &[options.tolerance])?;
        self.valid()?;
        Ok(self.sketch.solve_with(&options))
    }

    /// What is defined, free, redundant and conflicting (the constraints of
    /// the workplanes after the 3D sketch's: see [`SpaceSketch`]).
    pub fn diagnose(&self) -> Result<Diagnosis> {
        Ok(self.valid()?.diagnose())
    }

    /// How each entity and constraint stands.
    pub fn status(&self) -> Result<gcs::Status> {
        Ok(self.valid()?.status())
    }

    /// The sets of constraints that conflict.
    pub fn conflicts(&self) -> Result<Vec<Conflict>> {
        Ok(self.valid()?.conflicts())
    }

    /// The degrees of freedom left.
    pub fn dof(&self) -> Result<i64> {
        Ok(self.valid()?.dof())
    }

    /// What adding `c` would come to, without adding it.
    pub fn would_add(&self, c: &SpaceConstraint) -> Result<Addition> {
        self.fits(c)?;
        Ok(self.valid()?.what_if().would_add(c))
    }

    /// Puts constraint `index` on its other side (a line parallel to another
    /// run the other way) and solves; none for one that has no side.
    pub fn flip(&mut self, index: usize) -> Result<Option<SolveResult>> {
        self.constraint_slot(index)?;
        self.valid()?;
        Ok(self.sketch.flip(index))
    }

    // ── Dragging ────────────────────────────────────────────────────────────

    /// Begins dragging the points `handles`: of the 3D sketch, or of the
    /// sketch on a workplane (its cursor in space); with `budget`, each frame
    /// spends at most about that many Newton iterations.
    pub fn begin_drag(
        &mut self,
        handles: &[SpacePointRef],
        budget: Option<usize>,
    ) -> Result<SpaceDrag> {
        if handles.is_empty() {
            return Err(Error::new("a drag of no point"));
        }
        for &handle in handles {
            self.check_point(handle)?;
        }
        self.valid()?;
        let drag = self.sketch.begin_drag(handles);
        Ok(match budget {
            Some(iterations) => drag.within(iterations),
            None => drag,
        })
    }

    /// One frame of `drag`: `cursors[i]` is where its `i`-th handle is to
    /// go, a point or the line under a pixel of a view.
    pub fn drag_to(&mut self, drag: &SpaceDrag, cursors: &[Cursor]) -> Result<DragFrame> {
        let handles = drag.handles().len();
        if cursors.len() != handles {
            return Err(Error::new(format!(
                "{} cursors for {handles} handles: one each",
                cursors.len()
            )));
        }
        cursors.iter().try_for_each(crate::agent::cursor_fits)?;
        for &handle in drag.handles() {
            self.check_point(handle)?;
        }
        self.valid()?;
        Ok(self.sketch.drag_to(drag, cursors))
    }

    /// Ends `drag` with a solve of the whole sketch.
    pub fn end_drag(&mut self, drag: SpaceDrag) -> Result<SolveResult> {
        self.valid()?;
        Ok(self.sketch.end_drag(drag))
    }

    // ── Edits and queries by name ───────────────────────────────────────────

    /// Makes `edit`, an edit as a request of the family `space` takes it
    /// (`{"edit": "add_line", "name": "edge", "from": [0, 0, 0], "to": [4,
    /// 0, 1]}`): what it came to. An edit that cannot be made makes nothing.
    pub fn edit(&mut self, edit: Value) -> Result<Value> {
        crate::agent::edit_space(self, edit)
    }

    /// The answer to `query`, a query as a request of the family `space`
    /// asks it (`{"query": "advise"}`).
    pub fn query(&self, query: Value) -> Result<Value> {
        crate::agent::query_space(self, query)
    }

    // ── Checks ──────────────────────────────────────────────────────────────

    /// Entity `id` of the 3D sketch is there and not removed; its kind.
    pub(crate) fn entity(&self, id: usize) -> Result<SpaceEntityKind> {
        let count = self.sketch.entities.len();
        let Some(e) = self.sketch.entities.get(id) else {
            return Err(Error::new(format!(
                "there is no entity {id}: there are {count}"
            )));
        };
        if self.sketch.is_entity_removed(id) {
            return Err(Error::new(format!("entity {id} has been removed")));
        }
        Ok(e.kind)
    }

    /// Constraint `index` of the 3D sketch is there and not removed.
    pub(crate) fn constraint_slot(&self, index: usize) -> Result<()> {
        let count = self.sketch.constraints.len();
        if index >= count {
            return Err(Error::new(format!(
                "there is no constraint {index}: there are {count}"
            )));
        }
        if self.sketch.constraint_state(index) == ConstraintState::Removed {
            return Err(Error::new(format!("constraint {index} has been removed")));
        }
        Ok(())
    }

    /// The sketch on workplane `w`, there.
    pub(crate) fn workplane(&self, w: usize) -> Result<&gcs::Sketch> {
        let count = self.sketch.workplanes().len();
        if w >= count {
            return Err(Error::new(format!(
                "there is no workplane {w}: there are {count}"
            )));
        }
        Ok(self.sketch.workplane(w))
    }

    /// That `c` fits the sketch: added, the model would pass its check.
    pub(crate) fn fits(&self, c: &SpaceConstraint) -> Result<()> {
        self.sketch.check_constraint(c).map_err(crate::agent::unfit)
    }
}
