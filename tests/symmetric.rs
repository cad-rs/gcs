//! Symmetric mates: two faces mirror images of each other in a plane of a
//! third body.
//!
//! Whether one holds is read from the faces in the world: the image of the
//! first in the mirror, and how far the second is from it.

use std::f64::consts::PI;

use gcs::rigid3d::{
    diagnose_assembly, AssemblyError, Constraint, ConstraintSolver, ConstraintSystem, Face,
    PoseSolveResult,
};
use gcs::SolveStatus;
use glam::{DQuat, DVec3};

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;

/// Numbers spread evenly over ±`by`, the same on every run.
struct Spread(u64);

impl Spread {
    fn within(&mut self, by: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
        by * ((x >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
    }

    fn vec(&mut self, by: f64) -> DVec3 {
        DVec3::from_array(std::array::from_fn(|_| self.within(by)))
    }

    fn turn(&mut self, by: f64) -> DQuat {
        let axis = (self.vec(1.0) + DVec3::splat(1e-3)).normalize();
        DQuat::from_axis_angle(axis, self.within(by))
    }

    /// A face of a kind: 0 a point, 1 a plane, 2 an axis.
    fn face(&mut self, kind: usize) -> Face {
        let (at, along) = (self.vec(2.0), self.vec(1.0) + DVec3::splat(0.1));
        match kind {
            0 => Face::Sphere {
                center: at,
                radius: 0.3,
            },
            1 => Face::Plane {
                origin: at,
                normal: along,
            },
            _ => Face::Cylinder {
                origin: at,
                axis: along,
                radius: 0.2,
            },
        }
    }
}

/// A face in the world: where it is and its unit direction, if it has one.
fn placed(face: Face, r: &PoseSolveResult, body: usize) -> (DVec3, Option<DVec3>) {
    let (pos, rot) = (r.positions[body], r.rotations[body]);
    let (at, along) = match face {
        Face::Plane { origin, normal } => (origin, Some(normal)),
        Face::Cylinder { origin, axis, .. } | Face::Cone { origin, axis, .. } => {
            (origin, Some(axis))
        }
        Face::Torus { center, axis, .. } => (center, Some(axis)),
        Face::Sphere { center, .. } => (center, None),
    };
    let along = along.map(|d| (rot * d).normalize());
    (pos + rot * at, along)
}

/// How far the second face is from the image of the first, the bodies of the
/// first, the second and the mirror being `bodies`.
fn off(faces: [Face; 3], bodies: [usize; 3], r: &PoseSolveResult) -> f64 {
    let [(p1, d1), (p2, d2), (m, n)] = [0, 1, 2].map(|k| placed(faces[k], r, bodies[k]));
    let n = n.unwrap();
    let image = |p: DVec3| p - 2.0 * n * n.dot(p - m);
    let turned = |d: DVec3| d - 2.0 * n * n.dot(d);
    let apart = p2 - image(p1);
    match (d1, d2) {
        (None, None) => apart.length(),
        (Some(d1), Some(d2)) => {
            let a = turned(d1);
            let across = match faces[0] {
                Face::Plane { .. } => a.dot(apart).abs(),
                _ => (apart - a * a.dot(apart)).length(),
            };
            (d2 - a).length() + across
        }
        _ => unreachable!(),
    }
}

/// The ground, a body held where `held` is, and a free body: a symmetric mate
/// over the three, the faces on bodies `bodies`.
fn system(faces: [Face; 3], bodies: [usize; 3], held: (DVec3, DQuat)) -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(3);
    s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
    s.add_constraint(Constraint::fixed_with_orientation(1, held.0, held.1));
    let [a, b, c] = bodies;
    // As asked, whether it is a mate or not: what is none `validate` names
    // (and `add_constraint` refuses).
    let mate = Constraint::symmetric(a, faces[0], b, faces[1], c, faces[2]);
    s.constraints.push(mate);
    s
}

/// Every symmetric mate, from any pose, whichever of the three bodies is the
/// free one: it holds, the second the same way round as the image of the
/// first, and takes as many freedoms as it says.
#[test]
fn a_face_goes_to_the_image_of_a_face_from_anywhere() {
    let mut g = Spread(3);
    let (mut checked, mut most) = (0, 0);
    // The free body is 2; the others are held.
    let roles = [
        [0, 2, 1],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
        [0, 1, 2],
        [1, 0, 2],
    ];
    for kind in 0..3 {
        for bodies in roles {
            // Two lines are the images of each other in no plane of most.
            if kind == 2 && bodies[2] == 2 {
                continue;
            }
            for _ in 0..30 {
                let faces = [g.face(kind), g.face(kind), g.face(1)];
                let held = (g.vec(2.0), g.turn(PI));
                let s = system(faces, bodies, held);
                assert_eq!(s.validate(), Ok(()));
                let count = s.constraints[2].dof_removed() as i64;
                let positions = vec![O, held.0, g.vec(4.0)];
                let rotations = vec![DQuat::IDENTITY, held.1, g.turn(PI)];
                let r = ConstraintSolver::new().solve_from(&s, positions, rotations);
                let what = format!("{kind} {bodies:?} {faces:?}");
                assert_eq!(r.status, SolveStatus::Converged, "{what}");
                most = most.max(r.iterations);
                let miss = off(faces, bodies, &r);
                assert!(miss < 1e-6, "{what}: {miss}");
                let d = diagnose_assembly(&s, &r.positions, &r.rotations);
                assert_eq!(d.dof, 6 - count, "{what}");
                assert!(d.conflicting.is_empty() && d.redundant.is_empty(), "{what}");
                checked += 1;
            }
        }
    }
    println!("{checked} symmetric mates, {most} iterations at most");
    assert_eq!(checked, 30 * (6 * 3 - 2));
}

/// A body's two sides mirrored in a plane of the ground centre it there: its
/// sides square to the plane's normal and as far from it on either side.
#[test]
fn a_body_is_centred_on_a_plane() {
    let sides = [
        Face::Plane {
            origin: -X,
            normal: -X,
        },
        Face::Plane {
            origin: X,
            normal: X,
        },
    ];
    let middle = Face::Plane {
        origin: X * 3.0,
        normal: X,
    };
    let mut s = ConstraintSystem::with_components(2);
    s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
    s.add_constraint(Constraint::symmetric(1, sides[0], 1, sides[1], 0, middle));
    let turn = DQuat::from_rotation_z(0.7) * DQuat::from_rotation_x(0.4);
    let r = ConstraintSolver::new().solve_from(
        &s,
        vec![O, DVec3::new(0.5, 1.0, 2.0)],
        vec![DQuat::IDENTITY, turn],
    );
    assert_eq!(r.status, SolveStatus::Converged);
    let along = r.rotations[1] * X;
    assert!(along.cross(X).length() < 1e-9, "{along}");
    assert!((r.positions[1].x - 3.0).abs() < 1e-9, "{}", r.positions[1]);
    // Along the plane, and about its normal, it is free.
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 3);
}

/// Faces of two kinds, or a mirror that is no plane, are no symmetric mate;
/// and one is stored and read back.
#[test]
fn the_model_check_knows_what_is_no_symmetric_mate() {
    let (point, flat) = (
        Face::Sphere {
            center: O,
            radius: 0.0,
        },
        Face::Plane {
            origin: O,
            normal: X,
        },
    );
    let check = |faces: [Face; 3]| system(faces, [0, 2, 1], (X, DQuat::IDENTITY)).validate();
    let constraint = 2;
    let none = Err(vec![AssemblyError::NoSuchMate { constraint }]);
    assert_eq!(check([point, point, flat]), Ok(()));
    assert_eq!(check([point, flat, flat]), none);
    assert_eq!(check([point, point, point]), none);
    #[cfg(feature = "serde")]
    {
        let s = system([point, point, flat], [0, 2, 1], (X, DQuat::IDENTITY));
        let json = serde_json::to_string(&s).unwrap();
        let back: ConstraintSystem = serde_json::from_str(&json).unwrap();
        assert_eq!(back, s);
    }
}
