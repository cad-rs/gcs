//! Assemblies of hundreds of bodies (P7.4).
//!
//! That they are solved and diagnosed at all in the time of a test is what is
//! tested, with what comes of it: by dense factorisations the largest of these
//! took minutes, in a release build.

use glam::{DQuat, DVec3};
use rcad_gcs::freedom::Motion3;
use rcad_gcs::rigid3d::{
    assembly_freedoms, assembly_mobility, assembly_sensitivities, assembly_status,
    assembly_what_if, diagnose_assembly, Constraint, ConstraintSolver, ConstraintSystem,
    Coordinate, Frame, Joint,
};
use rcad_gcs::{ConstraintStatus, EntityStatus, SolveStatus, Verdict};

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
        let hinge = Constraint::joint(k, k - 1, at(X), k, at(O), Joint::Revolute);
        c.hinges.push(c.s.add_constraint(hinge));
        let turn = 0.25 * (k as f64 * 0.7).sin();
        c.turns.push(turn);
        c.pos.push(c.pos[k - 1] + c.rot[k - 1] * X);
        c.rot.push(c.rot[k - 1] * DQuat::from_rotation_z(turn));
    }
    c
}

impl Chain {
    /// The first `count` hinges held where they are.
    fn drive(&mut self, count: usize) {
        for k in 0..count {
            let id = self.s.constraints.len();
            let drive = Constraint::drive(id, self.hinges[k], Coordinate::Angle, self.turns[k]);
            self.s.add_constraint(drive);
        }
    }

    /// How far the middle of link `a` is from that of link `b`, more by `more`.
    fn apart(&self, a: usize, b: usize, more: f64) -> Constraint {
        let middle = |k: usize| self.pos[k] + self.rot[k] * (X * 0.5);
        let distance = (middle(a) - middle(b)).length() + more;
        Constraint::distance(self.s.constraints.len(), a, X * 0.5, b, X * 0.5, distance)
    }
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
    c.drive(n - 1);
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
/// three do.
fn tower(levels: usize) -> (ConstraintSystem, Vec<DVec3>, Vec<DQuat>) {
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
            let id = s.constraints.len();
            s.add_constraint(Constraint::joint(id, a, at(p), b, at(q), Joint::Revolute));
        }
    }
    (s, pos, rot)
}

/// A pose that is off contradicts what is said twice.
#[test]
fn a_tower_of_redundant_loops_stands() {
    let levels = if cfg!(debug_assertions) { 50 } else { 166 };
    let (s, pos, rot) = tower(levels);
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

/// Every loop has one freedom, and says three things twice: that its links turn
/// about the same direction (twice), and that they lie in one plane.
#[test]
fn a_tower_is_free_once_a_level_and_at_one_with_itself() {
    let levels = if cfg!(debug_assertions) { 50 } else { 166 };
    let (s, pos, rot) = tower(levels);
    let d = diagnose_assembly(&s, &pos, &rot);
    assert_eq!(d.dof, levels as i64);
    assert_eq!(d.rank, 6 * pos.len() - levels);
    assert!(d.conflicting.is_empty() && d.partially_redundant.is_empty());
    assert!(!d.redundant.is_empty());
    // None of the hinges could go for all that.
    let status = assembly_status(&s, &pos, &rot);
    assert!(status
        .constraints
        .iter()
        .all(|c| *c == ConstraintStatus::Met));
    assert_eq!(status.entities[0], Some(EntityStatus::WellDefined));
    let moves = |e: &Option<EntityStatus>| *e == Some(EntityStatus::UnderDefined);
    assert!(status.entities[1..].iter().all(moves));

    // One hinge of a loop in the middle has its pin 0.1 off, across.
    let mut s = s;
    let (slot, below) = (3 + 4 * (levels / 2), 3 * (levels / 2));
    let [left, rung] = [below + 1, below + 3];
    let off = Constraint::joint(slot, left, at(X + Z * 0.1), rung, at(O), Joint::Revolute);
    s.replace_constraint(slot, off);
    let d = diagnose_assembly(&s, &pos, &rot);
    assert_eq!(d.dof, levels as i64);
    assert_eq!(d.conflicting.len(), 1);
    let status = assembly_status(&s, &pos, &rot);
    // With what it does not agree with: the loop it is in, and no other.
    let of_loop = slot - 2..=slot + 1;
    for (c, &state) in status.constraints.iter().enumerate() {
        let conflicts = state == ConstraintStatus::Conflicting;
        assert_eq!(conflicts, of_loop.contains(&c), "{c}: {state:?}");
    }
}

/// What is said once more at the end of a long chain is what is named, with all
/// that it repeats, and as a conflict where it does not agree.
#[test]
fn a_distance_along_a_driven_chain_is_said_twice() {
    let n = if cfg!(debug_assertions) { 100 } else { 500 };
    let (a, b) = (n / 5, n - n / 5);
    let mut c = chain(n);
    c.drive(n - 1);
    let drive_of = |k: usize| n - 1 + k;
    for (more, conflict) in [(0.0, false), (0.1, true)] {
        let mut s = c.s.clone();
        let again = s.add_constraint(c.apart(a, b, more));
        let d = diagnose_assembly(&s, &c.pos, &c.rot);
        assert_eq!(d.dof, 0);
        let (named, not) = match conflict {
            true => (&d.conflicting, &d.redundant),
            false => (&d.redundant, &d.conflicting),
        };
        assert_eq!((named, not), (&vec![again], &vec![]));
        assert_eq!(d.dependency_groups.len(), 1);
        let group = &d.dependency_groups[0];
        // The hinges and the drives between the two.
        for k in a + 1..=b {
            assert!(group.contains(&k) && group.contains(&drive_of(k)), "{k}");
        }
        assert!(!group.contains(&a) && !group.contains(&drive_of(b + 1)));

        let status = assembly_status(&s, &c.pos, &c.rot);
        let drive = match conflict {
            true => ConstraintStatus::Conflicting,
            false => ConstraintStatus::Redundant,
        };
        assert_eq!(status.constraints[again], drive);
        for k in 1..n {
            let of = status.constraints[drive_of(k)];
            let between = (a + 1..=b).contains(&k);
            assert_eq!(
                of,
                if between {
                    drive
                } else {
                    ConstraintStatus::Met
                },
                "{k}"
            );
        }
    }
}

/// Half of a chain is held, and the other half swings.
#[test]
fn a_chain_is_held_as_far_as_it_is_driven() {
    let n = if cfg!(debug_assertions) { 100 } else { 500 };
    let held = n / 2;
    let mut c = chain(n);
    c.drive(held);
    let (s, pos, rot) = (&c.s, &c.pos, &c.rot);
    assert_eq!(diagnose_assembly(s, pos, rot).dof, (n - 1 - held) as i64);
    let status = assembly_status(s, pos, rot);
    let mobility = assembly_mobility(s, pos, rot);
    let freedoms = assembly_freedoms(s, pos, rot);
    for k in 0..n {
        let moves = k > held;
        let want = match moves {
            true => EntityStatus::UnderDefined,
            false => EntityStatus::WellDefined,
        };
        assert_eq!(status.entities[k], Some(want), "{k}");
        assert_eq!(mobility[k].contains(&true), moves, "{k}");
        // It slides in the plane of the chain and turns in it.
        let freedom = freedoms[k].as_ref().unwrap();
        let count = if moves { (k - held).min(3) } else { 0 };
        assert_eq!(freedom.motions.len(), count, "{k}: {:?}", freedom.motions);
        assert!(freedom.own.is_empty() || k == n - 1, "{k}");
    }
    // The last is held by its one hinge.
    let last = &freedoms[n - 1].as_ref().unwrap().own;
    assert!(matches!(last[..], [Motion3::Rotate { point, axis }]
        if axis.dot(Z).abs() > 1.0 - 1e-9 && (point - pos[n - 1]).cross(Z).length() < 1e-9));

    let drive = |k: usize, more: f64| {
        let turn = c.turns[k - 1] + more;
        Constraint::drive(9999, c.hinges[k - 1], Coordinate::Angle, turn)
    };
    let what_if = assembly_what_if(s, pos, rot);
    for (candidate, verdict, removes) in [
        (drive(held, 0.0), Verdict::Redundant, 0),
        (drive(held, 0.2), Verdict::Conflicting, 0),
        (drive(held + 1, 0.0), Verdict::Independent, 1),
        (c.apart(3, held, 0.0), Verdict::Redundant, 0),
        (c.apart(3, n - 1, 0.0), Verdict::Independent, 1),
    ] {
        let added = what_if.would_add(&candidate);
        assert_eq!((added.verdict, added.removes), (verdict, removes));
    }
}

/// How far the ends are from each other goes with every angle by the lever of
/// its hinge about them.
#[test]
fn the_span_of_a_chain_goes_with_every_angle() {
    let n = if cfg!(debug_assertions) { 100 } else { 500 };
    let mut c = chain(n);
    c.drive(n - 1);
    let span = c.apart(0, n - 1, 0.0);
    let found = assembly_sensitivities(&c.s, &c.pos, &c.rot, &span).expect("determined");
    let end = c.pos[n - 1] + c.rot[n - 1] * (X * 0.5);
    let along = (end - X * 0.5).normalize();
    for k in 1..n {
        let want = along.dot(Z.cross(end - c.pos[k]));
        let slot = n - 1 + k;
        let got = found.iter().find(|(c, _)| *c == slot).map_or(0.0, |f| f.1);
        assert!((got - want).abs() < 1e-8, "{k}: {got} {want}");
    }
    // And is not known where one of them is not.
    c.s.remove_constraint(n + 5);
    assert_eq!(assembly_sensitivities(&c.s, &c.pos, &c.rot, &span), None);
}
