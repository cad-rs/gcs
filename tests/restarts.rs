//! Assemblies with loops that are put together from anywhere
//! (`PoseSolveOptions::restarts`).

use gcs::rigid3d::{
    Constraint, ConstraintSolver, ConstraintSystem, Frame, Joint, PoseSolveOptions, PoseSolveResult,
};
use gcs::{FailurePolicy, SolveStatus};
use glam::{DQuat, DVec3};

/// Numbers spread evenly over ±1, the same on every run.
struct Spread(u64);

impl Spread {
    fn next(&mut self) -> f64 {
        let next = self.0.wrapping_mul(6364136223846793005);
        self.0 = next.wrapping_add(1442695040888963407);
        let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
        (x >> 11) as f64 / (1u64 << 52) as f64 - 1.0
    }

    fn vec(&mut self) -> DVec3 {
        DVec3::from_array(std::array::from_fn(|_| self.next()))
    }

    fn turn(&mut self) -> DQuat {
        DQuat::from_scaled_axis(3.0 * self.vec())
    }

    fn frame(&mut self) -> Frame {
        Frame::new(self.vec(), self.turn())
    }
}

/// Where a linkage that needs another start is among the first few.
const FIRST: u64 = 14;

fn solver(restarts: usize) -> ConstraintSolver {
    ConstraintSolver::with_options(PoseSolveOptions {
        restarts,
        ..Default::default()
    })
}

/// A chain of seven links, each hinged to the one before somewhere, the first to
/// the ground (body 0); and balls that tie two of them back, where they are in
/// one pose of it.
fn linkage(g: &mut Spread) -> ConstraintSystem {
    let n = 8;
    let mut s = ConstraintSystem::with_components(n);
    let home = (DVec3::new(1.0, 2.0, 3.0), DQuat::from_rotation_y(0.4));
    s.add_constraint(Constraint::fixed_with_orientation(0, home.0, home.1));
    let mut poses = vec![home];
    for b in 1..n {
        let (on, of) = (g.frame(), g.frame());
        let (p, q) = poses[b - 1];
        let turn = q * on.rotation * DQuat::from_rotation_z(3.0 * g.next());
        let q_b = turn * of.rotation.inverse();
        poses.push((p + q * on.origin - q_b * of.origin, q_b));
        s.add_constraint(Constraint::joint(b - 1, on, b, of, Joint::Revolute));
    }
    for (a, b) in [(0, 4), (3, 7)] {
        let on = g.vec();
        let at = poses[a].0 + poses[a].1 * on;
        let of = poses[b].1.inverse() * (at - poses[b].0);
        s.add_constraint(Constraint::coincident(a, on, b, of));
    }
    s
}

fn bits(r: &PoseSolveResult) -> Vec<u64> {
    let p = r.positions.iter().flat_map(|p| p.to_array());
    let q = r.rotations.iter().flat_map(|q| q.to_array());
    p.chain(q).map(f64::to_bits).collect()
}

#[test]
fn linkages_with_loops_come_together_from_anywhere() {
    let (mut once, mut twice) = (0, 0);
    let cases = if cfg!(debug_assertions) { 8 } else { 30 };
    for seed in 0..cases {
        let mut g = Spread(FIRST + seed);
        let s = linkage(&mut g);
        let bodies = s.num_components;
        let (p, q): (Vec<_>, Vec<_>) = match seed % 2 {
            0 => (vec![DVec3::ZERO; bodies], vec![DQuat::IDENTITY; bodies]),
            _ => (0..bodies).map(|_| (3.0 * g.vec(), g.turn())).unzip(),
        };
        let from = |restarts, on_failure| {
            let options = PoseSolveOptions {
                restarts,
                on_failure,
                ..Default::default()
            };
            ConstraintSolver::with_options(options).solve_from(&s, p.clone(), q.clone())
        };
        let plain = from(0, FailurePolicy::Restore);
        let r = from(30, FailurePolicy::Restore);
        assert!(r.converged && r.status <= SolveStatus::BranchFlip, "{seed}");
        assert!(r.residual < 1e-6, "{seed}");
        assert!((r.positions[0] - DVec3::new(1.0, 2.0, 3.0)).length() < 1e-12);
        once += usize::from(plain.converged);
        twice += usize::from(from(1, FailurePolicy::Restore).converged);
        if plain.converged {
            // What needs no other start has none.
            assert_eq!(bits(&plain), bits(&r), "{seed}");
            assert_eq!(plain.iterations, r.iterations);
        } else {
            assert!(r.iterations > plain.iterations);
            // The same on every run, and whatever a failure leaves behind.
            assert_eq!(bits(&r), bits(&from(30, FailurePolicy::KeepLast)), "{seed}");
        }
    }
    // The joints alone first is worth something by itself.
    assert!(once < twice && twice <= cases as usize, "{once} {twice}");
}

/// Linkages whose dogleg runs out of iterations, from the origin or from
/// anywhere, are put together without a restart by the damped steps that start
/// over.
#[test]
fn a_linkage_the_dogleg_does_not_close_is_closed_by_damped_steps() {
    for seed in [8, 10, 11] {
        let mut g = Spread(seed);
        let s = linkage(&mut g);
        let bodies = s.num_components;
        let (p, q): (Vec<_>, Vec<_>) = match seed % 2 {
            0 => (vec![DVec3::ZERO; bodies], vec![DQuat::IDENTITY; bodies]),
            _ => (0..bodies).map(|_| (3.0 * g.vec(), g.turn())).unzip(),
        };
        let r = solver(0).solve_from(&s, p, q);
        assert!(r.converged && r.residual < 1e-9, "{seed}: {:?}", r.status);
        assert!(
            r.iterations > gcs::numerics::MAX_ITER,
            "{seed}: {}",
            r.iterations
        );
    }
}

/// A bar of three between two pins that are four apart, and a pair of links that
/// do reach.
fn out_of_reach() -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(5);
    let (o, x) = (DVec3::ZERO, DVec3::X);
    let at = |p: DVec3| Frame::new(p, DQuat::IDENTITY);
    s.add_constraint(Constraint::fixed_with_orientation(0, o, DQuat::IDENTITY));
    for (a, p, b, q) in [
        (0, o, 1, o),
        (1, x, 2, o),
        (2, 2.0 * x, 0, 4.0 * x),
        (0, o, 3, o),
        (3, x, 4, o),
        (4, 2.0 * x, 0, 2.0 * x),
    ] {
        s.add_constraint(Constraint::joint(a, at(p), b, at(q), Joint::Revolute));
    }
    s
}

/// What has no solution has none from elsewhere either, and is left where it
/// was, or at the last it came to; what has one beside it is solved.
#[test]
fn what_cannot_be_is_given_back() {
    let s = out_of_reach();
    let p: Vec<DVec3> = (0..5)
        .map(|b| DVec3::new(0.1, 0.2, 0.3) * b as f64)
        .collect();
    let q = vec![DQuat::from_rotation_z(0.1); 5];
    let once = solver(0).solve_from(&s, p.clone(), q.clone());
    let r = solver(4).solve_from(&s, p.clone(), q.clone());
    assert!(!r.converged && r.status == once.status);
    assert!(r.iterations > 3 * once.iterations);
    assert_eq!(bits(&r), bits(&once));
    assert_eq!((r.positions[1], r.positions[2]), (p[1], p[2]));
    assert!((r.positions[4] + r.rotations[4] * (2.0 * DVec3::X) - 2.0 * DVec3::X).length() < 1e-6);

    let keep = |restarts| {
        let options = PoseSolveOptions {
            restarts,
            on_failure: FailurePolicy::KeepLast,
            ..Default::default()
        };
        ConstraintSolver::with_options(options).solve_from(&s, p.clone(), q.clone())
    };
    assert_eq!(bits(&keep(4)), bits(&keep(0)));
    assert_ne!(bits(&keep(4)), bits(&once));
}
