//! The bodies of an assembly as a hand moves them.
//!
//! A drag takes the shortest motion that follows the cursor, so how far a body
//! goes has to be measured alike whether it slides or turns, and wherever its own
//! origin happens to be. Here the columns of a body are the slide of its middle
//! and its turn times its radius: the square of a step is, about, the mean square
//! of how far its points go. A free body that is pulled at one end then trails
//! behind, as one does that is dragged over a table.

use glam::{DQuat, DVec3};

use super::constraint::{ComponentId, ConstraintSystem};
use super::equations::{
    cleared, pack, position, rotation, PoseSpace, RigidEquations, COLUMNS_PER_BODY, STORED_PER_BODY,
};
use super::motion::Grip;
use super::solver::{rotation_vector, turns};
use super::Point3;
use crate::drag::Pulled;
use crate::numerics::StepSpace;
use crate::system::{Equations, SparseRow};

/// The radius of a body of which no size is known, over the size of all there is; and
/// what that is no size any more.
const LEAST_RADIUS: f64 = 0.02;
const POINT: f64 = 1.0e-6;

/// Where the middle of each body is, in its own coordinates, and its radius: those
/// of the points that constraints and grips are at.
pub(crate) struct Extents {
    middles: Vec<DVec3>,
    radii: Vec<f64>,
    grips: Vec<Grip>,
    /// The size of all of it.
    pub(crate) size: f64,
}

/// The size of what is between some points, or one when that is nothing.
fn size_between(points: impl Iterator<Item = DVec3>) -> f64 {
    let (lo, hi) = points.fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(lo, hi), p| {
        (lo.min(p), hi.max(p))
    });
    let size = (hi - lo).length();
    if size > 0.0 && size.is_finite() {
        size
    } else {
        1.0
    }
}

impl Extents {
    pub(crate) fn of(system: &ConstraintSystem, params: &[f64], grips: &[Grip]) -> Self {
        let bodies = system.num_components;
        let mut points: Vec<Vec<DVec3>> = vec![Vec::new(); bodies];
        for (_, constraint) in system.active_constraints() {
            constraint
                .kind
                .points()
                .for_each(|(b, p)| points[b].push(p));
        }
        grips
            .iter()
            .for_each(|grip| points[grip.body].push(grip.point));
        for points in &mut points {
            // One point says nothing of a size: its own origin is another.
            if points.iter().all(|p| *p == points[0]) {
                points.push(DVec3::ZERO);
            }
        }
        let live = (0..bodies).filter(|&b| !system.is_component_removed(b));
        let size = size_between(live.flat_map(|b| {
            let at = move |p: &DVec3| position(params, b) + rotation(params, b) * *p;
            points[b].iter().map(at)
        }));
        let middle = |points: &Vec<DVec3>| points.iter().sum::<DVec3>() / points.len() as f64;
        let middles: Vec<DVec3> = points.iter().map(middle).collect();
        let radius = |(points, middle): (&Vec<DVec3>, &DVec3)| {
            let squares = points.iter().map(|p| p.distance_squared(*middle));
            let mean = (squares.sum::<f64>() / points.len() as f64).sqrt();
            if mean > POINT * size {
                mean
            } else {
                LEAST_RADIUS * size
            }
        };
        let radii = points.iter().zip(&middles).map(radius).collect();
        Self {
            middles,
            radii,
            grips: grips.to_vec(),
            size,
        }
    }

    /// The size of what the constraints `group` and the grips on their bodies are at.
    pub(crate) fn size_of(
        &self,
        system: &ConstraintSystem,
        group: &[usize],
        params: &[f64],
    ) -> f64 {
        let of = group
            .iter()
            .flat_map(|&index| system.constraints[index].kind.points());
        let gripped = self.grips.iter().filter(|grip| {
            let mut bodies = group.iter().flat_map(|&index| system.bodies_of(index));
            bodies.any(|body| body == grip.body)
        });
        let points = of.chain(gripped.map(|grip| (grip.body, grip.point)));
        size_between(points.map(|(b, p)| position(params, b) + rotation(params, b) * p))
    }

    /// Where the middle of a body is.
    fn middle(&self, params: &[f64], body: usize) -> DVec3 {
        position(params, body) + rotation(params, body) * self.middles[body]
    }

    /// How far the body that moved the furthest is between two configurations.
    pub(crate) fn apart(&self, a: &[f64], b: &[f64]) -> f64 {
        let each = |body: usize| {
            let turned = rotation(a, body).inverse() * rotation(b, body);
            let turned = self.radii[body] * rotation_vector(turned).length();
            turned.max(self.middle(a, body).distance(self.middle(b, body)))
        };
        (0..self.radii.len()).map(each).fold(0.0, f64::max)
    }

    /// The configuration that is `times` as far on from `to` as that is from `from`.
    pub(crate) fn onward(&self, from: &[f64], to: &[f64], times: f64) -> Vec<f64> {
        let pose = |body: usize| {
            let (was, is) = (rotation(from, body), rotation(to, body));
            if was == is && position(from, body) == position(to, body) {
                return (position(to, body), is);
            }
            let turn = rotation_vector(was.inverse() * is) * times;
            let turned = (is * DQuat::from_scaled_axis(turn)).normalize();
            let (before, now) = (self.middle(from, body), self.middle(to, body));
            let middle = now + (now - before) * times;
            (middle - turned * self.middles[body], turned)
        };
        let (positions, rotations): (Vec<_>, Vec<_>) = (0..self.radii.len()).map(pose).unzip();
        pack(&positions, &rotations)
    }
}

/// An assembly's constraints over those columns.
pub(crate) struct Centred<'a> {
    pub(crate) eqs: RigidEquations<'a>,
    extents: &'a Extents,
    /// The bodies that are dragged and no constraint is on: each has one that says
    /// nothing, so that it is there to be moved.
    loose: &'a [ComponentId],
    limits: Vec<(usize, f64)>,
}

impl<'a> Centred<'a> {
    pub(crate) fn new(
        eqs: RigidEquations<'a>,
        extents: &'a Extents,
        loose: &'a [ComponentId],
    ) -> Self {
        let limits = eqs.step_limits().iter();
        let limits = limits.map(|&(at, by)| (at, by * extents.radii[at / STORED_PER_BODY]));
        Self {
            limits: limits.collect(),
            eqs,
            extents,
            loose,
        }
    }

    /// The bodies of a component that hangs on nothing.
    pub(crate) fn adrift(&self, group: &[usize]) -> Option<Vec<ComponentId>> {
        match group {
            &[index] if index >= self.eqs.constraint_count() => {
                Some(vec![self.loose[index - self.eqs.constraint_count()]])
            }
            _ => self.eqs.adrift(group),
        }
    }

    /// What a point that body `body` carries moves by with its columns.
    fn moves(&self, body: usize, point: DVec3, rot: DQuat) -> [DVec3; 3] {
        let arm = rot * (point - self.extents.middles[body]);
        turns(rot, arm).map(|v| v / self.extents.radii[body])
    }
}

impl Equations for Centred<'_> {
    fn constraint_count(&self) -> usize {
        self.eqs.constraint_count() + self.loose.len()
    }

    fn equation_count(&self, index: usize) -> usize {
        if index < self.eqs.constraint_count() {
            self.eqs.equation_count(index)
        } else {
            1
        }
    }

    fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]) {
        if index < self.eqs.constraint_count() {
            self.eqs.residuals(index, params, out);
        } else {
            out.fill(0.0);
        }
    }

    fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]) {
        let constraints = self.eqs.constraint_count();
        if index >= constraints {
            let body = self.loose[index - constraints];
            let columns = body * COLUMNS_PER_BODY..(body + 1) * COLUMNS_PER_BODY;
            out[0].extend(columns.map(|c| (c, 0.0)));
            return;
        }
        self.eqs.jacobian(index, params, out);
        for row in out {
            // (Six of a body one after the other, as they are written.)
            for of in row.as_chunks_mut::<COLUMNS_PER_BODY>().0 {
                let body = of[0].0 / COLUMNS_PER_BODY;
                let slide = DVec3::new(of[0].1, of[1].1, of[2].1);
                let rot = rotation(params, body);
                let moved = turns(rot, rot * self.extents.middles[body]);
                for (k, moved) in moved.into_iter().enumerate() {
                    of[3 + k].1 = (of[3 + k].1 - slide.dot(moved)) / self.extents.radii[body];
                }
            }
        }
    }

    fn column_count(&self, params: &[f64]) -> usize {
        self.eqs.column_count(params)
    }

    fn step_space(&self, free: &[usize]) -> Box<dyn StepSpace + '_> {
        Box::new(CentredSpace {
            poses: PoseSpace::new(free),
            extents: self.extents,
        })
    }

    fn step_limits(&self) -> &[(usize, f64)] {
        &self.limits
    }

    fn steps_are_additive(&self) -> bool {
        false
    }

    fn column_magnitude(&self, column: usize, params: &[f64]) -> f64 {
        let of = if column % COLUMNS_PER_BODY < 3 {
            1.0
        } else {
            self.extents.radii[column / COLUMNS_PER_BODY]
        };
        of * self.eqs.column_magnitude(column, params)
    }

    fn branch_witnesses(&self, index: usize, params: &[f64], out: &mut Vec<f64>) {
        if index < self.eqs.constraint_count() {
            self.eqs.branch_witnesses(index, params, out);
        }
    }

    fn drag_scale(&self, group: &[usize], params: &[f64]) -> f64 {
        let constraints = self.eqs.constraint_count();
        let own: Vec<usize> = group.iter().copied().filter(|&c| c < constraints).collect();
        let loose = group
            .iter()
            .filter_map(|&c| self.loose.get(c.checked_sub(constraints)?));
        let loose = loose
            .map(|&b| 2.0 * self.extents.radii[b])
            .fold(0.0, f64::max);
        if own.is_empty() {
            loose
        } else {
            loose.max(self.extents.size_of(self.eqs.system(), &own, params))
        }
    }

    fn is_followed(&self) -> bool {
        true
    }

    fn apart(&self, a: &[f64], b: &[f64]) -> f64 {
        self.extents.apart(a, b)
    }
}

/// The step space of those columns.
struct CentredSpace<'a> {
    /// What is free of them.
    poses: PoseSpace,
    extents: &'a Extents,
}

impl StepSpace for CentredSpace<'_> {
    fn dim(&self) -> usize {
        self.poses.dim()
    }

    fn storage(&self) -> &[usize] {
        self.poses.storage()
    }

    fn coordinate(&self, at: usize) -> Option<usize> {
        self.poses.coordinate(at)
    }

    /// The middle slides, and the body turns about it.
    fn apply(&self, params: &mut [f64], saved: &[f64], step: &[f64]) {
        for ((body, [slide, turn]), from) in self.poses.moved(step).zip(saved.as_chunks().0) {
            let [x, y, z, qx, qy, qz, qw]: [f64; STORED_PER_BODY] = *from;
            let start = DQuat::from_xyzw(qx, qy, qz, qw);
            let (mut at, mut turned) = (DVec3::new(x, y, z) + slide, start);
            if turn != DVec3::ZERO {
                let turn = DQuat::from_scaled_axis(turn / self.extents.radii[body]);
                turned = (start * turn).normalize();
                let middle = self.extents.middles[body];
                at += start * middle - turned * middle;
            }
            let pose = at.to_array().into_iter().chain(turned.to_array());
            let stored = &mut params[body * STORED_PER_BODY..];
            stored
                .iter_mut()
                .zip(pose)
                .for_each(|(stored, v)| *stored = cleared(v));
        }
    }
}

/// Grips on bodies over those columns, three coordinates each.
pub(crate) struct Grips<'a> {
    pub(crate) grips: &'a [Grip],
    pub(crate) eqs: &'a Centred<'a>,
}

impl Pulled for Grips<'_> {
    const EACH: usize = 3;

    fn values(&self, params: &[f64]) -> Vec<f64> {
        let at = |grip: &Grip| -> Point3 {
            position(params, grip.body) + rotation(params, grip.body) * grip.point
        };
        self.grips
            .iter()
            .flat_map(|grip| at(grip).to_array())
            .collect()
    }

    fn rows(&self, params: &[f64]) -> Vec<SparseRow> {
        let mut rows = Vec::with_capacity(3 * self.grips.len());
        for grip in self.grips {
            let moves = self
                .eqs
                .moves(grip.body, grip.point, rotation(params, grip.body));
            let first = grip.body * COLUMNS_PER_BODY;
            for (k, axis) in DVec3::AXES.into_iter().enumerate() {
                if self.eqs.eqs.is_held(grip.body) {
                    rows.push(Vec::new());
                    continue;
                }
                let entries = axis.to_array().into_iter().chain(moves.map(|v| v[k]));
                rows.push(entries.enumerate().map(|(c, v)| (first + c, v)).collect());
            }
        }
        rows
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numerics::{save, uniform};
    use crate::rigid3d::{Constraint, Frame, Joint};

    fn v(x: f64, y: f64, z: f64) -> DVec3 {
        DVec3::new(x, y, z)
    }

    /// Two bodies in space, hinged to each other and held at a distance from the
    /// ground, and a third that nothing is on.
    fn assembly() -> (ConstraintSystem, Vec<f64>, Vec<Grip>) {
        let mut s = ConstraintSystem::with_components(4);
        let ground = Constraint::fixed_with_orientation(0, 0, DVec3::ZERO, DQuat::IDENTITY);
        s.add_constraint(ground);
        let frame = |p| Frame::new(p, DQuat::from_scaled_axis(v(0.4, -0.2, 0.9)));
        let (p, q) = (v(3.0, 1.0, 0.5), v(-2.0, 0.3, 0.1));
        s.add_constraint(Constraint::joint(
            1,
            1,
            frame(p),
            2,
            frame(q),
            Joint::Revolute,
        ));
        let (p, q) = (v(0.0, 1.0, 0.0), v(7.0, 8.0, 9.0));
        s.add_constraint(Constraint::distance(2, 0, p, 1, q, 4.0));
        let mut next = uniform(5);
        let mut vec = |by: f64| DVec3::from_array(std::array::from_fn(|_| by * (next() - 0.5)));
        let positions: Vec<DVec3> = (0..4).map(|_| vec(6.0)).collect();
        let rotations: Vec<DQuat> = (0..4).map(|_| DQuat::from_scaled_axis(vec(4.0))).collect();
        let grip = |body, point| Grip { body, point };
        let grips = vec![grip(2, v(1.0, 2.0, -1.0)), grip(3, v(0.5, 0.0, 0.0))];
        (s, pack(&positions, &rotations), grips)
    }

    /// What a step along each column does to the equations and to the grips is what
    /// their derivatives say.
    #[test]
    fn the_derivatives_are_those_of_the_steps() {
        let (s, params, grips) = assembly();
        let extents = Extents::of(&s, &params, &grips);
        let eqs = Centred::new(RigidEquations::grounded(&s), &extents, &[3]);
        let handles = Grips {
            grips: &grips,
            eqs: &eqs,
        };
        let columns: Vec<usize> = (6..24).collect();
        let space = eqs.step_space(&columns);
        let group = [1, 2, 3];
        let rows = crate::system::sparse_jacobian(&eqs, &group, &params, &columns);
        let pulled = handles.rows(&params);
        let h = 1e-6;
        let after = |k: usize, by: f64| {
            let mut step = vec![0.0; columns.len()];
            step[k] = by;
            let mut at = params.clone();
            space.apply(&mut at, &save(&params, space.storage()), &step);
            (
                crate::system::eval_residuals(&eqs, &group, &at),
                handles.values(&at),
            )
        };
        let at = |row: &SparseRow, c: usize| {
            let entry = row.iter().find(|(column, _)| *column == c);
            entry.map_or(0.0, |(_, v)| *v)
        };
        for k in 0..columns.len() {
            let ((f1, p1), (f0, p0)) = (after(k, h), after(k, -h));
            for (r, row) in rows.iter().enumerate() {
                let slope = (f1[r] - f0[r]) / (2.0 * h);
                assert!((at(row, k) - slope).abs() < 1e-7, "row {r}, column {k}");
            }
            for (r, row) in pulled.iter().enumerate() {
                let slope = (p1[r] - p0[r]) / (2.0 * h);
                assert!(
                    (at(row, columns[k]) - slope).abs() < 1e-7,
                    "grip {r}, column {k}"
                );
            }
        }
    }

    /// A step is as long as the middle of a body slides, and as what is at its radius
    /// turns, wherever its own origin is.
    #[test]
    fn a_step_is_as_long_as_a_body_goes() {
        let (s, params, grips) = assembly();
        let extents = Extents::of(&s, &params, &grips);
        let points = [v(-2.0, 0.3, 0.1), v(1.0, 2.0, -1.0)];
        let middle = (points[0] + points[1]) / 2.0;
        assert!((extents.middles[2] - middle).length() < 1e-12);
        let radius = points[0].distance(points[1]) / 2.0;
        assert!((extents.radii[2] - radius).abs() < 1e-12);
        // Its own origin is the second point of one that has a single one.
        assert!((extents.middles[3] - v(0.25, 0.0, 0.0)).length() < 1e-12);

        let eqs = Centred::new(RigidEquations::grounded(&s), &extents, &[3]);
        let columns: Vec<usize> = (12..18).collect();
        let space = eqs.step_space(&columns);
        let moved = |step: &[f64]| {
            let mut at = params.clone();
            space.apply(&mut at, &save(&params, space.storage()), step);
            at
        };
        let step = [0.0, 0.0, 0.0, 1e-3, -2e-3, 2e-3];
        let at = moved(&step);
        assert!((extents.middle(&at, 2) - extents.middle(&params, 2)).length() < 1e-12);
        assert!((extents.apart(&params, &at) - 3e-3).abs() < 1e-9);
        let step = [0.03, 0.0, 0.04, 0.0, 0.0, 0.0];
        let at = moved(&step);
        assert!((extents.apart(&params, &at) - 0.05).abs() < 1e-12);
        assert_eq!(rotation(&at, 2), rotation(&params, 2));
        assert_eq!(at[..14], params[..14]);
        assert_eq!(at[21..], params[21..]);
    }

    /// Going on is the same again, or so much of it: a slide of the middle, and a turn.
    /// What did not move stays to the bit.
    #[test]
    fn going_on_is_the_same_again() {
        let (s, params, grips) = assembly();
        let extents = Extents::of(&s, &params, &grips);
        let eqs = Centred::new(RigidEquations::grounded(&s), &extents, &[]);
        let columns: Vec<usize> = (6..18).collect();
        let space = eqs.step_space(&columns);
        let step: Vec<f64> = (0..12).map(|k| 0.1 * f64::from(k % 5) - 0.2).collect();
        let moved = |from: &[f64], by: f64| {
            let mut at = from.to_vec();
            let step: Vec<f64> = step.iter().map(|v| by * v).collect();
            space.apply(&mut at, &save(from, space.storage()), &step);
            at
        };
        let to = moved(&params, 1.0);
        for times in [1.0, 2.5, -1.0, 0.0] {
            let on = extents.onward(&params, &to, times);
            assert!(extents.apart(&on, &moved(&to, times)) < 1e-12, "{times}");
            assert_eq!(on[..7], params[..7]);
            assert_eq!(on[21..], params[21..]);
        }
    }
}
