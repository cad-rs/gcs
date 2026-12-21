//! Rigid groups and sub-assemblies (C-19): bodies that move as one, and an
//! assembly put into another, rigid or flexible.

use gcs::rigid3d::{
    assembly_conflicts, assembly_derivatives, assembly_freedoms, assembly_mobility,
    assembly_status, assembly_what_if, diagnose_assembly, AssemblyError, Constraint,
    ConstraintSolver, ConstraintSystem, Coordinate, Cursor, Frame, Grip, GroupError, Joint, Motion,
};
use gcs::{ConstraintState, EntityStatus};
use glam::{DQuat, DVec3};

/// Poses of `n` bodies, each off the origin and turned its own way.
fn scattered(n: usize, seed: u64) -> (Vec<DVec3>, Vec<DQuat>) {
    let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    let mut positions = Vec::new();
    let mut rotations = Vec::new();
    for _ in 0..n {
        positions.push(DVec3::new(next(), next(), next()) * 3.0);
        rotations.push(DQuat::from_scaled_axis(DVec3::new(next(), next(), next())).normalize());
    }
    (positions, rotations)
}

/// The pose of `b` in the frame of `a`.
fn relative(p: &[DVec3], q: &[DQuat], a: usize, b: usize) -> (DVec3, DQuat) {
    let qa = q[a].inverse();
    (qa * (p[b] - p[a]), qa * q[b])
}

fn same_pose(x: (DVec3, DQuat), y: (DVec3, DQuat), tol: f64) -> bool {
    (x.0 - y.0).length() < tol && (x.1.dot(y.1).abs() - 1.0).abs() < tol
}

/// A ground, and three bodies: 1 and 2 to be a rigid group, 3 hinged to 2.
/// Body 2 is held to the ground in full by a lock; the hinge's angle is
/// driven.
fn grounded_group(lock_on: usize) -> (ConstraintSystem, usize) {
    let mut s = ConstraintSystem::with_components(4);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    s.add_constraint(Constraint::lock(
        0,
        lock_on,
        DVec3::new(1.0, 2.0, 0.5),
        DQuat::from_rotation_z(0.4),
    ));
    let hinge = s.add_constraint(Constraint::joint(
        2,
        Frame::new(DVec3::new(0.0, 1.0, 0.0), DQuat::IDENTITY),
        3,
        Frame::new(DVec3::ZERO, DQuat::IDENTITY),
        Joint::Revolute,
    ));
    s.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 0.7));
    (s, hinge)
}

/// A rigid group is one body: a lock on one of its bodies places the other
/// where the group has it, as a lock between the two would, and the
/// diagnosis counts six freedoms for the two, none left.
#[test]
fn a_rigid_group_moves_as_one_body() {
    let (p0, q0) = scattered(4, 1);
    for lock_on in [1, 2] {
        let (mut grouped, _) = grounded_group(lock_on);
        let mut flat = grouped.clone();
        grouped.add_rigid_group(&[1, 2], &p0, &q0).unwrap();
        let (t, q) = relative(&p0, &q0, 1, 2);
        flat.add_constraint(Constraint::lock(1, 2, t, q));

        let solver = ConstraintSolver::default();
        let (p, q) = scattered(4, 7);
        let a = solver.solve_from(&grouped, p.clone(), q.clone());
        let b = solver.solve_from(&flat, p, q);
        assert!(a.converged && b.converged, "{a:?} {b:?}");
        for body in 0..4 {
            let x = (a.positions[body], a.rotations[body]);
            let y = (b.positions[body], b.rotations[body]);
            assert!(same_pose(x, y, 1e-9), "lock on {lock_on}, body {body}");
        }
        // The group as it was made.
        let kept = relative(&a.positions, &a.rotations, 1, 2);
        assert!(same_pose(kept, relative(&p0, &q0, 1, 2), 1e-12));

        let d = diagnose_assembly(&grouped, &a.positions, &a.rotations);
        assert_eq!(d.dof, 0, "{d:?}");
        assert!(d.redundant.is_empty() && d.conflicting.is_empty(), "{d:?}");
        let status = assembly_status(&grouped, &a.positions, &a.rotations);
        assert!(
            (1..4).all(|b| status.entities[b] == Some(EntityStatus::WellDefined)),
            "{status:?}"
        );
    }
}

/// Fewer unknowns: of a group, only the body that stands for it is solved
/// for, and the others are put where the group has them.
#[test]
fn a_group_left_free_moves_its_bodies_together() {
    let (p0, q0) = scattered(3, 2);
    let mut s = ConstraintSystem::with_components(3);
    s.add_rigid_group(&[1, 2], &p0, &q0).unwrap();
    // Body 2's point at body 0's, which is held: the group turns about it.
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    s.add_constraint(Constraint::coincident(
        2,
        DVec3::new(0.5, 0.0, 0.0),
        0,
        DVec3::new(0.0, 0.0, 1.0),
    ));
    let r = ConstraintSolver::default().solve_from(&s, p0.clone(), q0.clone());
    assert!(r.converged, "{r:?}");
    let kept = relative(&r.positions, &r.rotations, 1, 2);
    assert!(same_pose(kept, relative(&p0, &q0, 1, 2), 1e-12));
    let d = diagnose_assembly(&s, &r.positions, &r.rotations);
    // Six for the group, less three for the point: three turns about it.
    assert_eq!(d.dof, 3, "{d:?}");
    let mobility = assembly_mobility(&s, &r.positions, &r.rotations);
    assert!(mobility[1].iter().any(|&m| m) && mobility[2][3..].iter().any(|&m| m));
    let freedoms = assembly_freedoms(&s, &r.positions, &r.rotations);
    assert!(freedoms[1].as_ref().is_some_and(|f| !f.motions.is_empty()));
    assert!(freedoms[2].as_ref().is_some_and(|f| !f.motions.is_empty()));
}

/// A mate between two bodies of one group holds or not whatever the group
/// does: where it holds it is redundant, and where it does not, a conflict.
#[test]
fn a_mate_inside_a_group_is_redundant_or_a_conflict() {
    let p0 = vec![
        DVec3::ZERO,
        DVec3::new(1.0, 0.0, 0.0),
        DVec3::new(3.0, 0.0, 0.0),
    ];
    let q0 = vec![DQuat::IDENTITY; 3];
    let mut s = ConstraintSystem::with_components(3);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    s.add_constraint(Constraint::lock(0, 1, DVec3::X, DQuat::IDENTITY));
    s.add_rigid_group(&[1, 2], &p0, &q0).unwrap();
    // Two apart, as the group has them.
    let holds = s.add_constraint(Constraint::distance(1, DVec3::ZERO, 2, DVec3::ZERO, 2.0));
    let r = ConstraintSolver::default().solve_from(&s, p0.clone(), q0.clone());
    assert!(r.converged, "{r:?}");
    let d = diagnose_assembly(&s, &r.positions, &r.rotations);
    assert_eq!((d.dof, d.redundant.clone()), (0, vec![holds]), "{d:?}");

    s.set_constraint_value(holds, 2.5);
    let r = ConstraintSolver::default().solve_from(&s, p0.clone(), q0.clone());
    assert!(!r.converged, "{r:?}");
    let found = assembly_conflicts(&s, &p0, &q0);
    assert!(
        found.iter().any(|k| k.constraints.contains(&holds)),
        "{found:?}"
    );
}

/// What one more mate would do, asked of a group's body.
#[test]
fn a_what_if_reads_a_group_as_one_body() {
    let (p0, q0) = scattered(4, 3);
    let (mut s, _) = grounded_group(2);
    s.add_rigid_group(&[1, 2], &p0, &q0).unwrap();
    let r = ConstraintSolver::default().solve_from(&s, p0, q0);
    assert!(r.converged);
    let probe = assembly_what_if(&s, &r.positions, &r.rotations);
    // Body 1 to the ground: the group is held already.
    let more = Constraint::coincident(1, DVec3::ZERO, 0, r.positions[1]);
    assert_eq!(probe.would_add(&more).verdict, gcs::Verdict::Redundant);
    // Every body is determined, the group's other body too.
    let derivatives = assembly_derivatives(&s, &r.positions, &r.rotations);
    assert_eq!(derivatives.len(), 4 * 6);
    assert!(derivatives.iter().all(Option::is_some), "{derivatives:?}");
}

/// A body of a group dragged: the group comes along, as one.
#[test]
fn a_body_of_a_group_is_dragged_with_it() {
    let (p0, q0) = scattered(3, 4);
    let mut s = ConstraintSystem::with_components(3);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    // Body 1 hinged on the ground about Z.
    s.add_constraint(Constraint::joint(
        0,
        Frame::new(DVec3::ZERO, DQuat::IDENTITY),
        1,
        Frame::new(DVec3::ZERO, DQuat::IDENTITY),
        Joint::Revolute,
    ));
    let r = ConstraintSolver::default().solve_from(&s, p0.clone(), q0.clone());
    assert!(r.converged);
    s.add_rigid_group(&[1, 2], &r.positions, &r.rotations)
        .unwrap();
    let before = relative(&r.positions, &r.rotations, 1, 2);
    let mut motion = Motion::new(&s, r.positions.clone(), r.rotations.clone());
    let grip = Grip {
        body: 2,
        point: DVec3::ZERO,
    };
    let (p, q) = motion.poses();
    let at = p[2];
    let target = DQuat::from_rotation_z(0.5) * at;
    let frame = motion.drag_to(&[(grip, Cursor::At(target))]);
    assert_eq!(frame.status, gcs::SolveStatus::Converged, "{frame:?}");
    let (p, q2) = motion.poses();
    assert!(
        (p[2] - target).length() < 1e-6 * at.length().max(1.0),
        "{} {}",
        p[2],
        target
    );
    assert!(same_pose(relative(&p, &q2, 1, 2), before, 1e-9));
    let _ = q;
}

/// A sub-assembly: a base, an arm locked to it and a pin locked to the arm,
/// the base grounded, with names.
fn sub() -> (ConstraintSystem, Vec<DVec3>, Vec<DQuat>) {
    let mut s = ConstraintSystem::with_components(3);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::new(1.0, 0.0, 0.0),
        DQuat::IDENTITY,
    ));
    let hinge = s.add_constraint(Constraint::joint(
        0,
        Frame::new(DVec3::new(0.0, 0.0, 1.0), DQuat::IDENTITY),
        1,
        Frame::new(DVec3::ZERO, DQuat::IDENTITY),
        Joint::Revolute,
    ));
    let turn = s.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 0.3));
    s.add_constraint(Constraint::lock(
        1,
        2,
        DVec3::new(2.0, 0.0, 0.0),
        DQuat::IDENTITY,
    ));
    s.set_component_name(0, "base").unwrap();
    s.set_component_name(1, "arm").unwrap();
    s.set_component_name(2, "pin").unwrap();
    s.set_constraint_name(hinge, "hinge").unwrap();
    s.set_constraint_name(turn, "turn").unwrap();
    let r = ConstraintSolver::default().solve(&s);
    assert!(r.converged);
    (s, r.positions, r.rotations)
}

/// Put in rigid: one group, its constraints suppressed, its names under
/// its own, placed by its frame; the parent's mates on any of its bodies
/// place the whole as it stands.
#[test]
fn a_rigid_subassembly_comes_in_as_it_stands() {
    let (sub, sp, sq) = sub();
    let mut s = ConstraintSystem::with_components(1);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let at = Frame::new(DVec3::new(0.0, 5.0, 0.0), DQuat::from_rotation_x(0.2));
    let inserted = s
        .add_subassembly("crank", &sub, &sp, &sq, at, true)
        .unwrap();
    let info = &s.subassemblies()[inserted.subassembly];
    assert_eq!(info.bodies, vec![Some(1), Some(2), Some(3)]);
    assert!(info.rigid && info.group.is_some());
    assert_eq!(s.names().entity_named("crank/pin"), Some(3));
    let hinge = s.names().constraint_named("crank/hinge").unwrap();
    assert_eq!(s.constraint_state(hinge), ConstraintState::Suppressed);
    assert_eq!(s.subassembly_of_constraint(hinge), Some((0, 1)));
    assert_eq!(s.subassembly_of_body(3), Some((0, 2)));
    // The pin held where it is, turned as it is: the whole is held.
    let (mut p, mut q) = (vec![DVec3::ZERO], vec![DQuat::IDENTITY]);
    p.extend(&inserted.positions);
    q.extend(&inserted.rotations);
    s.add_constraint(Constraint::fixed_with_orientation(3, p[3], q[3]));
    let (sp2, sq2) = scattered(4, 9);
    let r = ConstraintSolver::default().solve_from(&s, sp2, sq2);
    assert!(r.converged, "{r:?}");
    for (a, b) in [(1, 2), (2, 3), (1, 3)] {
        let was = relative(&sp, &sq, a - 1, b - 1);
        assert!(same_pose(
            relative(&r.positions, &r.rotations, a, b),
            was,
            1e-9
        ));
    }
    assert!(same_pose(
        (r.positions[3], r.rotations[3]),
        (p[3], q[3]),
        1e-9
    ));
    let d = diagnose_assembly(&s, &r.positions, &r.rotations);
    assert_eq!(d.dof, 0, "{d:?}");
}

/// Put in flexible: its joints work in the parent. Its base, which it
/// grounds, is free there and held by the parent's mate; the hinge it
/// drives turns when the parent drives it.
#[test]
fn a_flexible_subassembly_moves_as_its_joints_let_it() {
    let (sub, sp, sq) = sub();
    let mut s = ConstraintSystem::with_components(1);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let at = Frame::new(DVec3::new(0.0, 5.0, 0.0), DQuat::IDENTITY);
    let inserted = s
        .add_subassembly("crank", &sub, &sp, &sq, at, false)
        .unwrap();
    let info = s.subassemblies()[inserted.subassembly].clone();
    // One body grounded there: no group of it.
    assert_eq!(info.group, None);
    let grounding = info.constraints[0].unwrap();
    assert_eq!(s.constraint_state(grounding), ConstraintState::Suppressed);
    let turn = s.names().constraint_named("crank/turn").unwrap();
    assert_eq!(s.constraint_state(turn), ConstraintState::Active);
    let (mut p, mut q) = (vec![DVec3::ZERO], vec![DQuat::IDENTITY]);
    p.extend(&inserted.positions);
    q.extend(&inserted.rotations);
    // Not held yet: the whole floats.
    let d = diagnose_assembly(&s, &p, &q);
    assert_eq!(d.dof, 6, "{d:?}");
    s.add_constraint(Constraint::lock(0, 1, p[1], q[1]));
    let d = diagnose_assembly(&s, &p, &q);
    assert_eq!(d.dof, 0, "{d:?}");
    // Driven from here, the pin swings.
    let mut motion = Motion::new(&s, p.clone(), q.clone());
    assert!(motion.drive_to(&[(turn, 1.2)]).reached);
    let (p2, q2) = motion.poses();
    let hinge = info.constraints[1].unwrap();
    let angle = s
        .joint_coordinate(hinge, Coordinate::Angle, &p2, &q2)
        .unwrap();
    assert!((angle - 1.2).abs() < 1e-9, "{angle}");
    assert!(same_pose(
        relative(&p2, &q2, 2, 3),
        relative(&p, &q, 2, 3),
        1e-9
    ));
}

/// A conflict in a flexible sub-assembly is found among its constraints
/// in the parent, and read back into it.
#[test]
fn a_conflict_in_a_subassembly_is_read_back_into_it() {
    let (mut inner, sp, sq) = sub();
    // The pin as far from the base as it cannot be.
    let wrong = inner.add_constraint(Constraint::distance(0, DVec3::ZERO, 2, DVec3::ZERO, 50.0));
    inner.set_constraint_name(wrong, "reach").unwrap();
    let mut s = ConstraintSystem::with_components(1);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let inserted = s
        .add_subassembly(
            "crank",
            &inner,
            &sp,
            &sq,
            Frame::new(DVec3::ZERO, DQuat::IDENTITY),
            false,
        )
        .unwrap();
    let (mut p, mut q) = (vec![DVec3::ZERO], vec![DQuat::IDENTITY]);
    p.extend(&inserted.positions);
    q.extend(&inserted.rotations);
    s.add_constraint(Constraint::lock(0, 1, p[1], q[1]));
    let found = assembly_conflicts(&s, &p, &q);
    let reach = s.names().constraint_named("crank/reach").unwrap();
    assert!(
        found.iter().any(|k| k.constraints.contains(&reach)),
        "{found:?}"
    );
    assert_eq!(s.subassembly_of_constraint(reach), Some((0, wrong)));
}

/// What a group or a sub-assembly will not take.
#[test]
fn groups_refuse_what_cannot_be() {
    let (p, q) = scattered(4, 5);
    let mut s = ConstraintSystem::with_components(4);
    assert_eq!(s.add_rigid_group(&[1], &p, &q), Err(GroupError::TooFew));
    assert_eq!(
        s.add_rigid_group(&[1, 9], &p, &q),
        Err(GroupError::NoSuchComponent(9))
    );
    let g = s.add_rigid_group(&[1, 2], &p, &q).unwrap();
    assert_eq!(
        s.add_rigid_group(&[2, 3], &p, &q),
        Err(GroupError::InGroup {
            component: 2,
            group: g
        })
    );
    // One origin held: the group stands on it; a second is refused.
    let first = s.add_constraint(Constraint::fixed(1, DVec3::ZERO));
    let second = Constraint::fixed(2, DVec3::X);
    assert_eq!(
        s.check_constraint(&second),
        Err(vec![AssemblyError::OriginHeldInGroup {
            constraint: s.constraints.len(),
            other: first
        }])
    );
    assert!(s.remove_rigid_group(g));
    assert!(s.check_constraint(&second).is_ok());
    assert!(s.rigid_group(g).is_empty());
    let (sub, sp, sq) = sub();
    let origin = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    s.add_subassembly("crank", &sub, &sp, &sq, origin, true)
        .unwrap();
    assert!(matches!(
        s.add_subassembly("crank", &sub, &sp, &sq, origin, true),
        Err(GroupError::Name(..))
    ));
}

/// A body removed leaves its group; compacted, the groups and what each
/// sub-assembly became are numbered anew.
#[test]
fn groups_follow_removal_and_compaction() {
    let (sub, sp, sq) = sub();
    let mut s = ConstraintSystem::with_components(1);
    let origin = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    let inserted = s
        .add_subassembly("crank", &sub, &sp, &sq, origin, true)
        .unwrap();
    let group = s.subassemblies()[inserted.subassembly].group.unwrap();
    assert_eq!(s.rigid_group(group).len(), 3);
    // The arm, and with it the hinge (its drive too) and the lock to the pin.
    let gone = s.remove_component(2);
    assert_eq!(gone.len(), 3, "{gone:?}");
    assert_eq!(s.rigid_group(group).len(), 2);
    assert_eq!(s.subassemblies()[0].bodies, vec![Some(1), None, Some(3)]);
    assert_eq!(
        s.subassemblies()[0].constraints,
        vec![Some(0), None, None, None]
    );
    s.compact();
    let bodies: Vec<usize> = s.rigid_group(group).iter().map(|m| m.body).collect();
    assert_eq!(bodies, vec![1, 2]);
    assert_eq!(s.subassemblies()[0].bodies, vec![Some(1), None, Some(2)]);
}

/// Written and read back, groups and sub-assemblies are as they were.
#[cfg(feature = "serde")]
#[test]
fn groups_are_written_and_read_back() {
    let (sub, sp, sq) = sub();
    let mut s = ConstraintSystem::with_components(1);
    let origin = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    s.add_subassembly("crank", &sub, &sp, &sq, origin, false)
        .unwrap();
    let (p, q) = scattered(4, 6);
    s.add_rigid_group(&[0, 1], &p, &q).unwrap();
    let text = serde_json::to_string(&s).unwrap();
    let back: ConstraintSystem = serde_json::from_str(&text).unwrap();
    assert_eq!(back.subassemblies(), s.subassemblies());
    assert_eq!(back.rigid_group(1), s.rigid_group(1));
}

/// A sub-assembly of `n` bodies: a base it grounds and a chain of bodies
/// each hinged on the one before, a step along X, the hinge driven to a
/// turn of its own; solved.
fn chain(n: usize) -> (ConstraintSystem, Vec<DVec3>, Vec<DQuat>) {
    let mut s = ConstraintSystem::with_components(n);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    for k in 1..n {
        let hinge = s.add_constraint(Constraint::joint(
            k - 1,
            Frame::new(DVec3::X, DQuat::from_rotation_x(0.3)),
            k,
            Frame::new(DVec3::ZERO, DQuat::IDENTITY),
            Joint::Revolute,
        ));
        let turn = 0.1 + 0.05 * (k % 7) as f64;
        s.add_constraint(Constraint::drive(hinge, Coordinate::Angle, turn));
    }
    // From a start a step apart along X, unturned.
    let positions: Vec<DVec3> = (0..n).map(|k| DVec3::X * k as f64).collect();
    let rotations = vec![DQuat::IDENTITY; n];
    let r = ConstraintSolver::default().solve_from(&s, positions, rotations);
    assert!(r.converged, "{r:?}");
    (s, r.positions, r.rotations)
}

/// An assembly of a ground and `subs` sub-assemblies of `n` bodies each
/// ([`chain`]), each put in rigid or flexible a step apart along Y, its base
/// locked to the ground where it is put; with the poses, every body moved
/// off by up to `off` and turned by up to `off` radians.
fn of_subassemblies(
    subs: usize,
    n: usize,
    rigid: bool,
    off: f64,
) -> (ConstraintSystem, Vec<DVec3>, Vec<DQuat>) {
    let (sub, sp, sq) = chain(n);
    let mut s = ConstraintSystem::with_components(1);
    s.add_constraint(Constraint::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let (mut p, mut q) = (vec![DVec3::ZERO], vec![DQuat::IDENTITY]);
    for k in 0..subs {
        let at = Frame::new(
            DVec3::Y * (3.0 * k as f64),
            DQuat::from_rotation_z(0.1 * k as f64),
        );
        let inserted = s
            .add_subassembly(&format!("chain{k}"), &sub, &sp, &sq, at, rigid)
            .unwrap();
        let base = p.len();
        p.extend(&inserted.positions);
        q.extend(&inserted.rotations);
        s.add_constraint(Constraint::lock(0, base, p[base], q[base]));
    }
    let (dp, dq) = scattered(p.len(), 11);
    for b in 1..p.len() {
        p[b] += dp[b] / 3.0 * off;
        q[b] = (DQuat::from_scaled_axis(dq[b].to_scaled_axis() * off) * q[b]).normalize();
    }
    (s, p, q)
}

/// Times a solve and a diagnosis of 10 sub-assemblies of 50 bodies each, rigid
/// and flexible (the bodies and constraints of each solved as they are, the
/// assembly as if laid out flat), from the same start. A measurement:
///
/// ```text
/// cargo test --release --test subassembly -- --ignored --nocapture
/// ```
#[test]
#[ignore]
fn report_rigid_subassemblies() {
    use std::time::Instant;
    let median = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    for off in [0.01, 0.1] {
        for rigid in [true, false] {
            let (s, p, q) = of_subassemblies(10, 50, rigid, off);
            let solver = ConstraintSolver::default();
            let (mut solves, mut diagnoses) = (Vec::new(), Vec::new());
            let mut last = None;
            for _ in 0..7 {
                let t = Instant::now();
                let r = solver.solve_from(&s, p.clone(), q.clone());
                solves.push(t.elapsed().as_secs_f64() * 1e3);
                let t = Instant::now();
                let d = diagnose_assembly(&s, &r.positions, &r.rotations);
                diagnoses.push(t.elapsed().as_secs_f64() * 1e3);
                last = Some((r, d));
            }
            let (r, d) = last.unwrap();
            println!(
                "{} bodies, off {off}, {}: solve {:.2} ms ({:?}, {} iterations), diagnosis {:.2} ms (dof {})",
                s.num_components,
                if rigid { "rigid" } else { "flexible" },
                median(solves),
                r.status,
                r.iterations,
                median(diagnoses),
                d.dof
            );
        }
    }
}
