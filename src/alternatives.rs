//! Other solutions of a sketch or an assembly its dimensions define, the
//! nearest first ([`crate::Sketch::alternatives`],
//! [`crate::space3d::SpaceSketch::alternatives`],
//! [`crate::rigid3d::assembly_alternatives`]): the other ways a mechanism goes
//! together, a figure turned over, an arc on the other side of its line.
//!
//! A sketch with no freedom left has its solutions apart from each other, but
//! so many of them that listing them all says nothing: every line of a
//! rectangle can point the other way, every tangency touch from either side,
//! and they combine (in the 2D corpus, sixty-four tries found up to 43 for one
//! case, and more tries more). What is worth having is the few nearest what the
//! sketch is. They are looked for from two kinds of start: each constraint with
//! a side put on its other one ([`crate::Sketch::flip`]), and the sketch moved
//! off where it stands by a tenth of its size, three tenths, its whole size,
//! three times it, again and again, the same way each time. Every start is
//! solved (without restarts); what converges and is not one found already is
//! an alternative; the nearest come first. A sketch that can still move has its
//! solutions in a continuum, and none is offered. Nor is what reaches a
//! thousand times as far out as the sketch, its points on curves included: a
//! solve that gets there has run off along a curve with no end, towards where
//! it meets another only at infinity (a line parallel to an asymptote of a
//! hyperbola touches it there), and stopped where the numbers ran out.
//!
//! Two solutions are told apart by what they are, not by how they are stored:
//! in 3D a plane whose normal points the other way is the same plane, a
//! cylinder or a torus whose axis does, or whose axis point slid along it, the
//! same; in an assembly a rotation and its negative are the same turn. An
//! assembly has no flips (the side a mate is on is part of it, `flipped`): its
//! bodies are moved off as a sketch's points are, and turned by the same
//! shares of a radian.
//!
//! What it costs is a solve of the whole model for each start: one for each
//! constraint with a side, and `tries` more. With `(8, 32)`, measured on the
//! fixtures of the benchmarks (`benches/BASELINE.md`, "The queries on large
//! models"; release): 84 ms for a 2D chain of 198 parameters and 64 s for one
//! of 1800, 7.7 s for a 3D truss of 780, 5.6 s for an assembly chain of 500
//! bodies. A host that cannot wait so long gives it a time:
//! [`crate::Stop::during`] (the agent requests' `seconds`) stops it where it is,
//! and nothing is answered.

use glam::{DQuat, DVec3};

use crate::entity::{EntityKind, PointRef};
use crate::numerics::{extent, uniform};
use crate::rigid3d::{ConstraintSolver, ConstraintSystem};
use crate::space3d::{SpaceEntityKind, SpaceSketch};
use crate::{Sketch, SolveOptions};

/// A solution of a sketch or an assembly other than the one it stands at
/// ([`Sketch::alternatives`]).
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Alternative {
    /// Every parameter: of a 2D sketch as [`Sketch::params_snapshot`] has
    /// them; of a 3D sketch its own and then each workplane's sketch's; of an
    /// assembly, per body `x y z` of its position and then `x y z w` of its
    /// rotation (as [`crate::interchange::Model::numbers`] has them).
    pub params: Vec<f64>,
    /// How far it is from where the model stands: the length of the change of
    /// its parameters (of what they stand for: a plane, an axis, a turn,
    /// whichever way it is stored).
    pub distance: f64,
}

/// The shares of its size a sketch is moved off by, in turn.
const SCALES: [f64; 4] = [0.1, 0.3, 1.0, 3.0];

/// The seed of the starts.
const SEED: u64 = 0x616c_7465_726e;

/// How many times as far out as the sketch where it stands a solution of a 2D
/// sketch may reach and still be one (see the [module docs](self)).
const FAR: f64 = 1.0e3;

/// How far a 2D sketch reaches: the span of its parameters and of the points
/// of its contacts.
fn reach(sk: &Sketch) -> f64 {
    let mut values = sk.params.clone();
    for (id, e) in sk.entities.iter().enumerate() {
        if e.kind == EntityKind::Contact && e.on.is_some() && !sk.is_entity_removed(id) {
            let (x, y) = PointRef::OnCurve(id).point_coords(&sk.params, &sk.entities);
            values.extend([x, y]);
        }
    }
    extent(&values)
}

/// The solutions found, each with its shape (what it is, as numbers to
/// compare), kept when apart from where the model stands and from each other.
struct Found {
    here: Vec<f64>,
    apart_by: f64,
    found: Vec<(Vec<f64>, Vec<f64>)>,
}

impl Found {
    /// None yet, of a model whose shape where it stands is `here`.
    fn new(here: Vec<f64>) -> Self {
        let size = extent(&here).max(f64::MIN_POSITIVE);
        Self {
            here,
            apart_by: 1e-6 * size,
            found: Vec::new(),
        }
    }

    fn apart(&self, a: &[f64], b: &[f64]) -> bool {
        let most = a.iter().zip(b).map(|(x, y)| (x - y).abs());
        most.fold(0.0_f64, f64::max) > self.apart_by
    }

    /// The solution `params`, of the shape `shape`, if it is a new one.
    fn keep(&mut self, params: Vec<f64>, shape: Vec<f64>) {
        if self.apart(&shape, &self.here) && self.found.iter().all(|(_, s)| self.apart(s, &shape)) {
            self.found.push((params, shape));
        }
    }

    /// Up to `count` of them, the nearest first.
    fn nearest(self, count: usize) -> Vec<Alternative> {
        let distance = |s: &[f64]| {
            let squares = s.iter().zip(&self.here).map(|(x, y)| (x - y) * (x - y));
            squares.sum::<f64>().sqrt()
        };
        let mut out: Vec<Alternative> = (self.found.iter())
            .map(|(params, shape)| Alternative {
                params: params.clone(),
                distance: distance(shape),
            })
            .collect();
        out.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        out.truncate(count);
        out
    }
}

/// `base` moved off by `scale` where not `held`, from `next`.
fn moved_off(base: &[f64], held: &[bool], scale: f64, next: &mut impl FnMut() -> f64) -> Vec<f64> {
    let mut start = base.to_vec();
    for (value, &held) in start.iter_mut().zip(held) {
        if !held {
            *value += scale * (2.0 * next() - 1.0);
        }
    }
    start
}

impl Sketch {
    /// Up to `count` solutions of the sketch other than the one it stands at,
    /// the nearest first, from its flips and `tries` starts around it (see
    /// [`crate::alternatives`]); the same every time. Empty for a sketch that
    /// does not solve where it stands, or can still move. The sketch is not
    /// touched.
    pub fn alternatives(&self, count: usize, tries: usize) -> Vec<Alternative> {
        let options = crate::sketch::once(&SolveOptions::default());
        let mut here = self.clone();
        if !here.solve_with(&options).converged || here.dof() != 0 {
            return Vec::new();
        }
        let mut found = Found::new(here.params.clone());
        let within = FAR * reach(&here);
        for c in (0..here.constraints.len()).take_while(|_| !crate::numerics::interrupted()) {
            let mut flipped = here.clone();
            let solved = flipped.flip_with(c, &options).is_some_and(|r| r.converged);
            if solved && reach(&flipped) <= within {
                found.keep(flipped.params.clone(), flipped.params);
            }
        }
        let size = extent(&here.params).max(f64::MIN_POSITIVE);
        let mut next = uniform(SEED);
        for k in (0..tries).take_while(|_| !crate::numerics::interrupted()) {
            let scale = SCALES[k % SCALES.len()] * size;
            let mut moved = here.clone();
            moved.params = moved_off(&here.params, &here.fixed, scale, &mut next);
            if moved.solve_with(&options).converged && reach(&moved) <= within {
                found.keep(moved.params.clone(), moved.params);
            }
        }
        found.nearest(count)
    }
}

impl SpaceSketch {
    /// Up to `count` solutions of the sketch other than the one it stands at,
    /// the nearest first, from its flips and `tries` starts around it, as
    /// [`Sketch::alternatives`] has them of a 2D sketch (see
    /// [`crate::alternatives`]); the same every time. Each is the parameters of
    /// the 3D sketch and then of each workplane's sketch. Empty for a sketch
    /// that does not solve where it stands, or can still move. The sketch is
    /// not touched.
    pub fn alternatives(&self, count: usize, tries: usize) -> Vec<Alternative> {
        let options = SolveOptions::default();
        let mut here = self.clone();
        if !here.solve_with(&options).converged || here.dof() != 0 {
            return Vec::new();
        }
        let mut found = Found::new(here.shape());
        for c in (0..here.constraints.len()).take_while(|_| !crate::numerics::interrupted()) {
            let mut flipped = here.clone();
            if flipped.flip_with(c, &options).is_some_and(|r| r.converged) {
                found.keep(flipped.plain_params(), flipped.shape());
            }
        }
        let base = here.plain_params();
        let mut held = here.fixed.clone();
        for w in &here.workplanes {
            held.extend_from_slice(&w.sketch.fixed);
        }
        let size = extent(&base).max(f64::MIN_POSITIVE);
        let mut next = uniform(SEED);
        for k in (0..tries).take_while(|_| !crate::numerics::interrupted()) {
            let scale = SCALES[k % SCALES.len()] * size;
            let mut moved = here.clone();
            moved.set_plain_params(&moved_off(&base, &held, scale, &mut next));
            if moved.solve_with(&options).converged {
                found.keep(moved.plain_params(), moved.shape());
            }
        }
        found.nearest(count)
    }

    /// What the sketch is, as numbers to compare, whichever way it is stored:
    /// per entity not removed its points, and of a plane the point of it
    /// nearest the origin and `n nᵀ` of its unit normal, of a cylinder or a
    /// torus the point of its axis nearest the origin (of a torus, its centre)
    /// and `a aᵀ` of its unit axis; then the workplanes' sketches' parameters.
    fn shape(&self) -> Vec<f64> {
        let mut out = Vec::with_capacity(self.params.len());
        let unit = |v: DVec3| v.try_normalize().unwrap_or(v);
        let outer = |a: DVec3| {
            [
                a.x * a.x,
                a.y * a.y,
                a.z * a.z,
                a.x * a.y,
                a.x * a.z,
                a.y * a.z,
            ]
        };
        for (id, e) in self.entities.iter().enumerate() {
            if self.is_entity_removed(id) {
                continue;
            }
            let p = &self.params[e.param_start..e.param_start + e.param_count()];
            let at = |k: usize| DVec3::new(p[k], p[k + 1], p[k + 2]);
            match e.kind {
                SpaceEntityKind::Plane => {
                    let n = at(0);
                    let len = n.length().max(f64::MIN_POSITIVE);
                    out.extend((n * (p[3] / (len * len))).to_array());
                    out.extend(outer(unit(n)));
                }
                SpaceEntityKind::Cylinder => {
                    let a = unit(at(3));
                    out.extend((at(0) - a * at(0).dot(a)).to_array());
                    out.extend(outer(a));
                    out.push(p[6]);
                }
                SpaceEntityKind::Cone => {
                    out.extend(at(0).to_array());
                    out.extend(unit(at(3)).to_array());
                    out.push(p[6]);
                }
                SpaceEntityKind::Torus => {
                    out.extend(at(0).to_array());
                    out.extend(outer(unit(at(3))));
                    out.extend_from_slice(&p[6..8]);
                }
                _ => out.extend_from_slice(p),
            }
        }
        for w in &self.workplanes {
            out.extend_from_slice(&w.sketch.params);
        }
        out
    }
}

/// Up to `count` poses of an assembly other than the one a solve from
/// `positions` and `rotations` gives it, the nearest first, from `tries`
/// starts around it (see [`crate::alternatives`]); the same every time. Each
/// is per body `x y z` of its position and then `x y z w` of its rotation.
/// Empty for an assembly that does not solve from there, or can still move.
pub fn assembly_alternatives(
    system: &ConstraintSystem,
    positions: &[DVec3],
    rotations: &[DQuat],
    count: usize,
    tries: usize,
) -> Vec<Alternative> {
    let solver = ConstraintSolver::default();
    let here = solver.solve_from(system, positions.to_vec(), rotations.to_vec());
    let at = (&here.positions, &here.rotations);
    if !here.converged || crate::rigid3d::diagnose_assembly(system, at.0, at.1).dof != 0 {
        return Vec::new();
    }
    // A rotation is the same turn as its negative: each taken on the side of
    // the one it is near where the assembly stands.
    let shape = |pos: &[DVec3], rot: &[DQuat]| {
        let near = rot
            .iter()
            .zip(at.1)
            .map(|(q, h)| if q.dot(*h) < 0.0 { -*q } else { *q });
        crate::rigid3d::pack_poses(pos, &near.collect::<Vec<_>>())
    };
    let mut found = Found::new(shape(at.0, at.1));
    let coordinates: Vec<f64> = at.0.iter().flat_map(|p| p.to_array()).collect();
    let size = extent(&coordinates).max(f64::MIN_POSITIVE);
    let mut next = uniform(SEED);
    let mut off =
        |scale: f64| DVec3::new(next(), next(), next()) * (2.0 * scale) - DVec3::splat(scale);
    for k in (0..tries).take_while(|_| !crate::numerics::interrupted()) {
        let share = SCALES[k % SCALES.len()];
        let mut pos = at.0.clone();
        let mut rot = at.1.clone();
        for b in (0..pos.len()).filter(|&b| !system.is_component_removed(b)) {
            pos[b] += off(share * size);
            rot[b] = (rot[b] * DQuat::from_scaled_axis(off(share))).normalize();
        }
        let r = solver.solve_from(system, pos, rot);
        if r.converged {
            let s = shape(&r.positions, &r.rotations);
            found.keep(crate::rigid3d::pack_poses(&r.positions, &r.rotations), s);
        }
    }
    found.nearest(count)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The shape of a 3D sketch is what it is, not how it is stored: a plane
    /// with its normal the other way (and scaled), a cylinder with its axis
    /// point slid along its axis and its axis the other way, a torus with its
    /// axis the other way are the same; a cone with its axis the other way is
    /// another cone.
    #[test]
    fn a_shape_is_what_is_there_whichever_way_it_is_stored() {
        let mut sk = SpaceSketch::new();
        let plane = sk.add_plane(0.3, -0.2, 0.9, 1.5);
        let cylinder = sk.add_cylinder(1.0, 2.0, 3.0, 0.2, 0.1, 1.0, 0.7);
        let torus = sk.add_torus([1.0, 0.0, 2.0], [0.0, 0.6, 0.8], 3.0, 0.5);
        let cone = sk.add_cone([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 0.4);
        let shape = sk.shape();
        let start = |e: usize| sk.entities[e].param_start;
        let close = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12);

        let mut other = sk.clone();
        let p = start(plane);
        for k in 0..4 {
            other.params[p + k] *= -2.0;
        }
        let c = start(cylinder);
        let axis = DVec3::new(0.2, 0.1, 1.0);
        for k in 0..3 {
            other.params[c + k] += 2.5 * axis[k];
            other.params[c + 3 + k] = -axis[k];
        }
        let t = start(torus);
        for k in 3..6 {
            other.params[t + k] = -other.params[t + k];
        }
        assert!(close(&other.shape(), &shape));

        let k = start(cone);
        other.params[k + 5] = -1.0;
        assert!(!close(&other.shape(), &shape));
    }
}
