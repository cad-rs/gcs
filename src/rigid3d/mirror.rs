//! Symmetric mates: two faces that are mirror images of each other in a plane
//! of a third body ([`super::ConstraintKind::Symmetric`]).
//!
//! The image of the first face is reflected through the plane, and the second
//! is held to it as a mate holds one face to another: a point to the image of
//! a point, a plane to the image of a plane, an axis to the image of an axis,
//! each the same way round. Three bodies take part, so what each row changes
//! by is carried forward through the reflection ([`Num`]) instead of being
//! written out between two frames.

use crate::portable::Portable;
use std::f64::consts::PI;

use glam::{DQuat, DVec3};

use super::mate::Face;
use super::solver::ResidualJacobian;

/// The sine between two opposite directions below which they are exactly
/// that (as for the mates: see `joint::OPPOSITE`).
const OPPOSITE: f64 = 1.0e-7;

/// A number, and what it changes by with the translation and the rotation of
/// each of the three bodies: the first face's, the second's, the mirror's.
#[derive(Clone, Copy)]
struct Num {
    value: f64,
    by: [[f64; 6]; 3],
}

impl Num {
    fn constant(value: f64) -> Self {
        Self {
            value,
            by: [[0.0; 6]; 3],
        }
    }

    /// `value`, which is so much of `a` and so much of `b` as they change.
    fn of(value: f64, (p, a): (f64, Num), (q, b): (f64, Num)) -> Self {
        let by = std::array::from_fn(|k| std::array::from_fn(|c| p * a.by[k][c] + q * b.by[k][c]));
        Self { value, by }
    }

    fn plus(self, other: Num) -> Num {
        Num::of(self.value + other.value, (1.0, self), (1.0, other))
    }

    fn times(self, other: Num) -> Num {
        let value = self.value * other.value;
        Num::of(value, (other.value, self), (self.value, other))
    }

    fn scaled(self, k: f64) -> Num {
        Num::of(k * self.value, (k, self), (0.0, self))
    }
}

/// A vector of them.
#[derive(Clone, Copy)]
struct Vector([Num; 3]);

impl Vector {
    /// A point at `local` in the frame of a body, `role` among the three.
    fn point(role: usize, position: DVec3, rot: DQuat, local: DVec3) -> Self {
        let arm = rot * local;
        Self::carried(role, rot, position + arm, arm, true)
    }

    /// A direction `local` in the frame of a body.
    fn direction(role: usize, rot: DQuat, local: DVec3) -> Self {
        let along = rot * local;
        Self::carried(role, rot, along, along, false)
    }

    /// What a body carries: it moves with the body's translation if `moves`,
    /// and turns with its rotation, about the body's own axes, about where the
    /// body is (`arm` from there).
    fn carried(role: usize, rot: DQuat, value: DVec3, arm: DVec3, moves: bool) -> Self {
        let turns = DVec3::AXES.map(|axis| (rot * axis).cross(arm));
        Self(std::array::from_fn(|k| {
            let mut n = Num::constant(value[k]);
            if moves {
                n.by[role][k] = 1.0;
            }
            for (i, turn) in turns.iter().enumerate() {
                n.by[role][3 + i] = turn[k];
            }
            n
        }))
    }

    fn dot(&self, other: &Vector) -> Num {
        let [a, b, c] = std::array::from_fn(|k| self.0[k].times(other.0[k]));
        a.plus(b).plus(c)
    }

    fn minus(&self, other: &Vector) -> Vector {
        Vector(std::array::from_fn(|k| {
            self.0[k].plus(other.0[k].scaled(-1.0))
        }))
    }

    /// This, less `along` taken `times` times.
    fn less(&self, times: Num, along: &Vector) -> Vector {
        Vector(std::array::from_fn(|k| {
            self.0[k].plus(times.times(along.0[k]).scaled(-1.0))
        }))
    }
}

/// What is mirrored.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    /// Centres of spheres: points, a sphere of no radius.
    Points,
    Planes,
    /// Axes of cylinders: lines, a cylinder of no radius.
    Axes,
}

/// A symmetric mate as equations over three bodies.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Mirrored {
    /// The bodies of the first face, of the second and of the mirror.
    bodies: [usize; 3],
    faces: [Face; 2],
    kind: Kind,
    /// The plane they are mirrored in, where it is and its normal.
    mirror: (DVec3, DVec3),
}

impl Mirrored {
    /// `None` for faces of two kinds, or a mirror that is no plane.
    pub(crate) fn new(bodies: [usize; 3], faces: [Face; 2], mirror: Face) -> Option<Self> {
        let Face::Plane { origin, normal } = mirror else {
            return None;
        };
        let kind = match faces {
            [Face::Sphere { .. }, Face::Sphere { .. }] => Kind::Points,
            [Face::Plane { .. }, Face::Plane { .. }] => Kind::Planes,
            [Face::Cylinder { .. }, Face::Cylinder { .. }] => Kind::Axes,
            _ => return None,
        };
        Some(Self {
            bodies,
            faces,
            kind,
            mirror: (origin, normal),
        })
    }

    pub(crate) fn equation_count(&self) -> usize {
        match self.kind {
            Kind::Points | Kind::Planes => 3,
            Kind::Axes => 4,
        }
    }

    pub(crate) fn hold(&self, positions: &[DVec3], rots: &[DQuat], out: &mut ResidualJacobian) {
        out.clear(self.equation_count(), positions.len());
        let [b1, b2, b3] = self.bodies;
        let (origin, normal) = self.mirror;
        let at = Vector::point(2, positions[b3], rots[b3], origin);
        let n = Vector::direction(2, rots[b3], normal.normalize_or_zero());
        let image = |p: &Vector| p.less(n.dot(&p.minus(&at)).scaled(2.0), &n);
        let turned = |d: &Vector| d.less(n.dot(d).scaled(2.0), &n);
        let (first, second) = (self.faces[0].at(), self.faces[1].at());
        let p1 = Vector::point(0, positions[b1], rots[b1], first);
        let p2 = Vector::point(1, positions[b2], rots[b2], second);
        let off = p2.minus(&image(&p1));
        let rows: Vec<Num> = match self.kind {
            // The one is where the other is reflected to where what runs from
            // the one to the other is along the mirror's normal, and halfway
            // is on the mirror: in the mirror's own frame, which turns as the
            // mirror does and not twice as fast as an image does.
            Kind::Points => {
                let across = normal.normalize_or_zero().any_orthonormal_vector();
                let [x, y] = [across, normal.normalize_or_zero().cross(across)]
                    .map(|d| Vector::direction(2, rots[b3], d));
                let apart = p2.minus(&p1);
                let half = p1.minus(&at).less(Num::constant(-0.5), &apart);
                vec![x.dot(&apart), y.dot(&apart), n.dot(&half)]
            }
            Kind::Planes | Kind::Axes => {
                let along = |face: &Face| face.direction().unwrap_or(DVec3::Z).normalize_or_zero();
                // A frame on a face, Z along it, reflected.
                let frame = |role: usize, rot: DQuat| {
                    let z = along(&self.faces[role]);
                    let x = z.any_orthonormal_vector();
                    [x, z.cross(x), z].map(|d| turned(&Vector::direction(role, rot, d)))
                };
                let [x, y, z] = frame(0, rots[b1]);
                let [d1, w] = [(0, b1), (1, b2)].map(|(role, body)| {
                    Vector::direction(role, rots[body], along(&self.faces[role]))
                });
                // The image of a direction is that direction, whichever way the
                // mirror turns about it, where the direction lies along the
                // mirror: there a turn of the mirror moves it to first order
                // only one way, and a solve that comes there stays. The first
                // is the image of the second as much as the other way round,
                // and the angle between the one and the image of the other is
                // the same, so the one further from lying along the mirror is
                // reflected.
                let mut rows = if n.dot(&d1).value.abs() >= n.dot(&w).value.abs() {
                    aligned(x.dot(&w), y.dot(&w), z.dot(&w)).to_vec()
                } else {
                    let [x, y, z] = frame(1, rots[b2]);
                    aligned(x.dot(&d1), y.dot(&d1), z.dot(&d1)).to_vec()
                };
                if self.kind == Kind::Planes {
                    rows.push(off.dot(&z));
                } else {
                    rows.extend([off.dot(&x), off.dot(&y)]);
                }
                rows
            }
        };
        for (row, num) in rows.into_iter().enumerate() {
            out.r[row] = num.value;
            for (role, by) in num.by.iter().enumerate() {
                let body = self.bodies[role];
                for (column, v) in by.iter().enumerate() {
                    out.j[row][6 * body + column] += v;
                }
            }
        }
    }
}

/// The rotation that takes a Z axis to a direction, as its components along
/// two directions across Z: `θ / sin θ` times the components `x` and `y` of
/// the direction, `c` along Z (as `Placed::aligned` for two frames).
fn aligned(x: Num, y: Num, c: Num) -> [Num; 2] {
    let s = x.value.hypotenuse(y.value);
    if s < OPPOSITE && c.value < 0.0 {
        // Any way round is the shortest: about Y.
        return [Num::of(PI, (-1.0, x), (0.0, x)), Num::constant(0.0)];
    }
    let angle = s.arc_tangent2(c.value);
    let (by, slope) = if angle < 1.0e-3 {
        let square = angle * angle;
        (1.0 + square / 6.0, -(1.0 / 3.0 + 2.0 * square / 15.0))
    } else {
        (angle / s, -(s - angle * c.value) / (s * s * s))
    };
    [x, y].map(|of| Num::of(by * of.value, (by, of), (slope * of.value, c)))
}

#[cfg(test)]
mod tests {
    use super::super::joint::tests::check;
    use super::*;
    use crate::numerics::uniform;

    /// The derivatives of every symmetric mate there is are those of its
    /// equations, with the three bodies apart and with two of them one.
    #[test]
    fn the_derivatives_of_a_symmetric_mate_are_those_of_its_equations() {
        for seed in 0..20 {
            let mut next = uniform(seed);
            let mut vec = || DVec3::from_array(std::array::from_fn(|_| 3.0 * next() - 1.5));
            let positions: Vec<DVec3> = (0..3).map(|_| vec()).collect();
            let rots: Vec<DQuat> = (0..3)
                .map(|_| DQuat::from_scaled_axis(vec()).normalize())
                .collect();
            let mirror = Face::Plane {
                origin: vec(),
                normal: vec(),
            };
            let pairs = [
                [vec(), vec()].map(|center| Face::Sphere {
                    center,
                    radius: 0.3,
                }),
                [(vec(), vec()), (vec(), vec())]
                    .map(|(origin, normal)| Face::Plane { origin, normal }),
                [(vec(), vec()), (vec(), vec())].map(|(origin, axis)| Face::Cylinder {
                    origin,
                    axis,
                    radius: 0.2,
                }),
            ];
            for faces in pairs {
                for bodies in [[0, 1, 2], [0, 1, 0], [2, 1, 1]] {
                    let mirrored = Mirrored::new(bodies, faces, mirror).unwrap();
                    let what = format!("{:?} {bodies:?} {seed}", mirrored.kind);
                    let rows = |p: &[DVec3], q: &[DQuat], out: &mut ResidualJacobian| {
                        mirrored.hold(p, q, out);
                    };
                    check(&what, rows, &positions, &rots);
                }
            }
        }
    }
}
