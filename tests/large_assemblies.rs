//! Assemblies of hundreds of bodies (P7.4).
//!
//! That they are solved at all in the time of a test is what is tested, with
//! what they come to: by dense factorisations the largest of these took a
//! minute and a half, in a release build.

use glam::{DQuat, DVec3};
use rcad_gcs::rigid3d::{Constraint, ConstraintSolver, ConstraintSystem, Coordinate, Frame, Joint};
use rcad_gcs::SolveStatus;

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;
const Y: DVec3 = DVec3::Y;
const Z: DVec3 = DVec3::Z;

/// Numbers spread evenly over ±`by`, the same on every run.
struct Spread(u64);

impl Spread {
    fn vec(&mut self, by: f64) -> DVec3 {
        DVec3::from_array(std::array::from_fn(|_| {
            let next = self.0.wrapping_mul(6364136223846793005);
            self.0 = next.wrapping_add(1442695040888963407);
            let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
            by * ((x >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
        }))
    }
}

fn at(p: DVec3) -> Frame {
    Frame::new(p, DQuat::IDENTITY)
}

fn grounded(bodies: usize) -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(bodies);
    s.add_constraint(Constraint::fixed_with_orientation(0, 0, O, DQuat::IDENTITY));
    s
}

/// A wavy chain of links of a length of one, each turned against the last.
struct Chain {
    s: ConstraintSystem,
    hinges: Vec<usize>,
    turns: Vec<f64>,
    pos: Vec<DVec3>,
    rot: Vec<DQuat>,
}

fn chain(n: usize) -> Chain {
    let mut c = Chain {
        s: grounded(n),
        hinges: Vec::new(),
        turns: Vec::new(),
        pos: vec![O],
        rot: vec![DQuat::IDENTITY],
    };
    for k in 1..n {
        let hinge = Constraint::joint(1, k - 1, at(X), k, at(O), Joint::Revolute);
        c.hinges.push(c.s.add_constraint(hinge));
        let turn = 0.25 * (k as f64 * 0.7).sin();
        c.turns.push(turn);
        c.pos.push(c.pos[k - 1] + c.rot[k - 1] * X);
        c.rot.push(c.rot[k - 1] * DQuat::from_rotation_z(turn));
    }
    c
}

/// The poses a little off.
fn nudged(pos: &[DVec3], rot: &[DQuat], by: f64) -> (Vec<DVec3>, Vec<DQuat>) {
    let mut g = Spread(1);
    let free = |k: usize| if k > 0 { by } else { 0.0 };
    let pos = pos.iter().enumerate().map(|(k, p)| *p + g.vec(free(k)));
    let pos = pos.collect();
    let rot = rot.iter().enumerate();
    let rot = rot.map(|(k, q)| *q * DQuat::from_scaled_axis(g.vec(free(k))));
    (pos, rot.collect())
}

#[test]
fn a_chain_of_hundreds_goes_where_its_angles_say() {
    let n = if cfg!(debug_assertions) { 200 } else { 1000 };
    let mut c = chain(n);
    for (&hinge, &turn) in c.hinges.iter().zip(&c.turns) {
        c.s.add_constraint(Constraint::drive(2, hinge, Coordinate::Angle, turn));
    }
    let (pos, rot) = nudged(&c.pos, &c.rot, 0.02);
    for (pos, rot) in [(pos, rot), (vec![O; n], vec![DQuat::IDENTITY; n])] {
        let r = ConstraintSolver::new().solve_from(&c.s, pos, rot);
        assert_eq!(r.status, SolveStatus::Converged);
        assert!(r.iterations <= 6, "{}", r.iterations);
        let off = r
            .positions
            .iter()
            .zip(&c.pos)
            .map(|(a, b)| (*a - *b).length());
        let off = off.fold(0.0, f64::max);
        assert!(off < 1e-7, "{off}");
    }
}

/// With nothing to say how it lies it stays near where it was.
#[test]
fn a_free_chain_of_hundreds_closes_up_where_it_is() {
    let n = if cfg!(debug_assertions) { 200 } else { 1000 };
    let c = chain(n);
    let (pos, rot) = nudged(&c.pos, &c.rot, 0.02);
    let r = ConstraintSolver::new().solve_from(&c.s, pos.clone(), rot);
    assert_eq!(r.status, SolveStatus::Converged);
    for k in 1..n {
        let end = r.positions[k - 1] + r.rotations[k - 1] * X;
        assert!((end - r.positions[k]).length() < 1e-8);
        assert!((r.rotations[k] * Z).dot(r.rotations[k - 1] * Z) > 1.0 - 1e-12);
        assert!((r.positions[k] - pos[k]).length() < 0.2, "{k}");
    }
}

/// Parallelograms one on the other: each has a hinge that says what the other
/// three do, which a pose that is off contradicts.
#[test]
fn a_tower_of_redundant_loops_stands() {
    let levels = if cfg!(debug_assertions) { 50 } else { 166 };
    let n = 1 + 3 * levels;
    let mut s = grounded(n);
    let (mut pos, mut rot) = (vec![O], vec![DQuat::IDENTITY]);
    for k in 0..levels {
        let [left, right, rung] = [1, 2, 3].map(|i| 3 * k + i);
        let below = 3 * k;
        let x = X * k as f64;
        pos.extend([x, x + Y * 2.0, x + X]);
        rot.extend([DQuat::IDENTITY; 3]);
        for (a, p, b, q) in [
            (below, O, left, O),
            (below, Y * 2.0, right, O),
            (left, X, rung, O),
            (right, X, rung, Y * 2.0),
        ] {
            s.add_constraint(Constraint::joint(1, a, at(p), b, at(q), Joint::Revolute));
        }
    }
    let (pos, rot) = nudged(&pos, &rot, 0.02);
    let r = ConstraintSolver::new().solve_from(&s, pos, rot);
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(r.error < 1e-9, "{}", r.error);
    for k in 1..levels {
        // Every rung lies as the first.
        let way = r.rotations[3 * k + 3] * Y;
        assert!((way - r.rotations[0] * Y).length() < 1e-6, "{k}");
    }
}
