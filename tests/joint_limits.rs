//! Limits on the coordinates of joints (P7.3).

use std::f64::consts::{PI, TAU};

use gcs::rigid3d::{
    assembly_conflicts, assembly_status, assembly_what_if, diagnose_assembly, AssemblyError,
    Constraint, ConstraintSolver, ConstraintSystem, Coordinate, Frame, Joint, PoseSolveResult,
};
use gcs::{ConstraintStatus, SolveStatus};
use glam::{DQuat, DVec3};

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;
const Z: DVec3 = DVec3::Z;

fn at(origin: DVec3) -> Frame {
    Frame::new(origin, DQuat::IDENTITY)
}

/// Numbers spread evenly over ±`by`, the same on every run.
struct Spread(u64);

impl Spread {
    fn within(&mut self, by: f64) -> f64 {
        let next = self.0.wrapping_mul(6364136223846793005);
        self.0 = next.wrapping_add(1442695040888963407);
        let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
        by * ((x >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
    }
}

fn grounded(bodies: usize) -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(1 + bodies);
    s.add_constraint(Constraint::fixed_with_orientation(0, 0, O, DQuat::IDENTITY));
    s
}

fn solve(s: &ConstraintSystem, pos: &[DVec3], rot: &[DQuat]) -> PoseSolveResult {
    ConstraintSolver::new().solve_from(s, pos.to_vec(), rot.to_vec())
}

/// One body on the ground by a joint with one coordinate limited.
fn limited(joint: Joint, what: Coordinate, min: f64, max: f64) -> (ConstraintSystem, usize) {
    let mut s = grounded(1);
    let joint = s.add_constraint(Constraint::joint(1, 0, at(O), 1, at(O), joint));
    let limit = s.add_constraint(Constraint::limit(2, joint, what, min, max));
    (s, limit)
}

/// What is inside stays, what is past an end goes to that end and no further,
/// and the rest stays as free as it was.
#[test]
fn a_coordinate_stays_in_its_range() {
    const INF: f64 = f64::INFINITY;
    // A slide: both ends, one, and none.
    for (min, max) in [
        (-1.0, 2.0),
        (0.5, INF),
        (-INF, 0.5),
        (-INF, INF),
        (1.5, 1.5),
    ] {
        let (s, limit) = limited(Joint::Cylindrical, Coordinate::Z, min, max);
        for z in [-4.0, -1.0, 0.0, 0.7, 2.0, 2.1, 30.0_f64] {
            let turned = DQuat::from_rotation_z(0.8);
            let r = solve(&s, &[O, Z * z], &[DQuat::IDENTITY, turned]);
            assert_eq!(r.status, SolveStatus::Converged, "{min} {max} {z}");
            let want = z.max(min).min(max);
            let is = s.measure(limit, &r.positions, &r.rotations).unwrap();
            assert!((is - want).abs() < 1e-9, "{min} {max} {z}: {is}");
            assert!(want != z || r.iterations == 0);
            assert!(r.rotations[1].dot(turned).abs() > 1.0 - 1e-12);
            let d = diagnose_assembly(&s, &r.positions, &r.rotations);
            assert_eq!((d.dof, d.redundant.len(), d.conflicting.len()), (2, 0, 0));
            let status = assembly_status(&s, &r.positions, &r.rotations);
            assert_eq!(status.constraints[limit], ConstraintStatus::Met);
        }
    }
    // A turn, also over the half turn where what is read jumps.
    for (min, max) in [
        (-0.5, 1.0),
        (2.5, 4.0),
        (2.5 - TAU, 4.0 - TAU),
        (-PI, PI),
        (0.0, 9.0),
    ] {
        let (s, limit) = limited(Joint::Revolute, Coordinate::Angle, min, max);
        for k in 0..24 {
            let angle = TAU * f64::from(k) / 24.0 + 0.01;
            let turned = DQuat::from_rotation_z(angle);
            let r = solve(&s, &[O, O], &[DQuat::IDENTITY, turned]);
            assert_eq!(r.status, SolveStatus::Converged, "{min} {max} {angle}");
            let is = s.measure(limit, &r.positions, &r.rotations).unwrap();
            let past = |angle: f64| (angle - min).rem_euclid(TAU) - (max - min);
            let want = if past(angle) <= 0.0 {
                angle
            } else if past(angle) < TAU - (angle - min).rem_euclid(TAU) {
                max
            } else {
                min
            };
            let off = (is - want + PI).rem_euclid(TAU) - PI;
            assert!(off.abs() < 1e-9, "{min} {max} {angle}: {is} not {want}");
        }
    }
}

/// A drive goes as far as the limit lets it. Past it the two disagree: the
/// solve fails, and leaves everything where it was.
#[test]
fn a_drive_stops_at_a_limit() {
    let (mut s, limit) = limited(Joint::Revolute, Coordinate::Angle, -1.0, 2.0);
    let joint = limit - 1;
    let drive = s.add_constraint(Constraint::drive(3, joint, Coordinate::Angle, 0.0));
    let mut r = solve(&s, &[O, O], &[DQuat::IDENTITY; 2]);
    for value in [1.0, 2.0, -1.0, 0.5] {
        s.set_constraint_value(drive, value);
        r = solve(&s, &r.positions, &r.rotations);
        assert!(r.converged, "{value}");
        let is = s.measure(drive, &r.positions, &r.rotations).unwrap();
        assert!((is - value).abs() < 1e-9);
    }
    for value in [2.1, -1.1, 3.1] {
        s.set_constraint_value(drive, value);
        let failed = solve(&s, &r.positions, &r.rotations);
        assert!(!failed.converged, "{value}");
        assert_eq!(
            (&failed.positions, &failed.rotations),
            (&r.positions, &r.rotations)
        );
        let conflicts = assembly_conflicts(&s, &r.positions, &r.rotations);
        assert_eq!(conflicts.len(), 1);
        assert_eq!(conflicts[0].constraints, [drive, limit, joint]);
        // Without the limit it goes there, and then the limit is not met.
        let mut free = s.clone();
        free.set_constraint_enabled(limit, false);
        let there = solve(&free, &r.positions, &r.rotations);
        assert!(there.converged);
        let status = assembly_status(&s, &there.positions, &there.rotations);
        assert_eq!(status.constraints[limit], ConstraintStatus::Unmet);
    }
}

/// A crank that can turn goes back as far as its slider may go.
#[test]
fn a_limit_is_kept_by_what_is_free() {
    let mut s = grounded(3);
    let hinge = |a, p, b| Constraint::joint(1, a, at(p), b, at(O), Joint::Revolute);
    let crank = s.add_constraint(hinge(0, O, 1));
    s.add_constraint(hinge(1, X * 2.0, 2));
    s.add_constraint(hinge(2, X * 5.0, 3));
    let along = Frame::from_axes(O, X, DVec3::Y);
    let slide = Constraint::joint(4, 0, along, 3, along, Joint::Prismatic);
    let slide = s.add_constraint(slide);
    let limit = s.add_constraint(Constraint::limit(5, slide, Coordinate::Z, 4.0, 5.5));
    let slid = |angle: f64| 2.0 * angle.cos() + (25.0 - 4.0 * angle.sin().powi(2)).sqrt();
    for k in 1..24 {
        let angle = TAU * f64::from(k) / 24.0 + 0.02;
        let x = slid(angle);
        let tip = DQuat::from_rotation_z(angle) * X * 2.0;
        let rod = DQuat::from_rotation_z((-tip.y).atan2(x - tip.x));
        let turned = DQuat::from_rotation_z(angle);
        let pos = [O, O, tip, X * x];
        let rot = [DQuat::IDENTITY, turned, rod, DQuat::IDENTITY];
        let r = solve(&s, &pos, &rot);
        assert!(r.converged, "{angle}: {:?}", r.status);
        let is = s.measure(limit, &r.positions, &r.rotations).unwrap();
        // (The last step turns the crank a little too far, and is inside.)
        assert!((is - x.clamp(4.0, 5.5)).abs() < 0.1, "{angle}: {is}, {x}");
        assert!(is > 4.0 - 1e-8 && is < 5.5 + 1e-8, "{angle}: {is}");
        // The crank is where that takes it, on the side it was on.
        let angle_now = s.joint_coordinate(crank, Coordinate::Angle, &r.positions, &r.rotations);
        let angle_now = angle_now.unwrap();
        assert!((slid(angle_now) - is).abs() < 1e-8);
        assert!(angle_now.sin() * angle.sin() > 0.0, "{angle}: {angle_now}");
        assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 1);
    }
}

/// An arm of four hinges, each with a range, reaches what it can reach: a point
/// that it has been at with every hinge in its range.
#[test]
fn an_arm_reaches_with_its_hinges_in_range() {
    let mut g = Spread(17);
    let (mut reached, runs) = (0, 200);
    for _ in 0..runs {
        let mut s = grounded(4);
        let hinges: Vec<usize> = (1..=4)
            .map(|k| {
                let p = if k == 1 { O } else { X * 2.0 };
                let hinge = Constraint::joint(k, k - 1, at(p), k, at(O), Joint::Revolute);
                s.add_constraint(hinge)
            })
            .collect();
        let ranges: Vec<[f64; 2]> = (0..4)
            .map(|_| {
                let (middle, half) = (g.within(1.2), 0.5 + g.within(0.3));
                [middle - half, middle + half]
            })
            .collect();
        let limits: Vec<usize> = (hinges.iter().zip(&ranges))
            .map(|(&hinge, &[min, max])| {
                s.add_constraint(Constraint::limit(9, hinge, Coordinate::Angle, min, max))
            })
            .collect();
        let mut pose = || {
            let (mut pos, mut rot) = (vec![O], vec![DQuat::IDENTITY]);
            let mut turned = DQuat::IDENTITY;
            let mut p = O;
            for &[min, max] in &ranges {
                let angle = 0.5 * (min + max) + g.within(0.5 * (max - min));
                turned *= DQuat::from_rotation_z(angle);
                pos.push(p);
                rot.push(turned);
                p += turned * X * 2.0;
            }
            (pos, rot, p)
        };
        let (_, _, target) = pose();
        let (pos, rot, _) = pose();
        s.add_constraint(Constraint::coincident(10, 0, target, 4, X * 2.0));
        let r = solve(&s, &pos, &rot);
        if !r.converged {
            continue;
        }
        reached += 1;
        let tip = r.positions[4] + r.rotations[4] * X * 2.0;
        assert!((tip - target).length() < 1e-6);
        for (&limit, &[min, max]) in limits.iter().zip(&ranges) {
            let is = s.measure(limit, &r.positions, &r.rotations).unwrap();
            assert!(is > min - 1e-6 && is < max + 1e-6, "{is} in {min}..{max}");
        }
    }
    println!("{reached} of {runs} reached");
    assert!(reached >= 180, "{reached} of {runs}");
}

/// A solve of some of the assembly keeps the limits on that, and leaves the
/// rest where it is.
#[test]
fn a_localized_solve_keeps_its_own_limits() {
    // (Two bodies that are grounded on their own: the ground joins nothing.)
    let mut s = ConstraintSystem::with_components(4);
    for body in [0, 2] {
        let ground = Constraint::fixed_with_orientation(body, body, O, DQuat::IDENTITY);
        s.add_constraint(ground);
        let slide = Constraint::joint(4, body, at(O), body + 1, at(O), Joint::Prismatic);
        let slide = s.add_constraint(slide);
        s.add_constraint(Constraint::limit(5, slide, Coordinate::Z, 0.0, 1.0));
    }
    let pos = vec![O, Z * 3.0, O, Z * 4.0];
    let components = ConstraintSolver::components(&s);
    assert_eq!(components.len(), 2);
    for (only, want) in [
        (vec![0], [1.0, 4.0]),
        (vec![1], [3.0, 1.0]),
        (vec![0, 1], [1.0, 1.0]),
    ] {
        let r = ConstraintSolver::new().solve_components_from(
            &s,
            &components,
            Some(&only),
            pos.clone(),
            vec![DQuat::IDENTITY; 4],
        );
        assert!(r.converged, "{only:?}");
        for (body, want) in [1, 3].into_iter().zip(want) {
            assert!(
                (r.positions[body].z - want).abs() < 1e-9,
                "{only:?}: {:?}",
                r.positions
            );
        }
    }
}

/// A gear takes a limit on to the other side.
#[test]
fn a_geared_wheel_is_stopped_with_its_pinion() {
    let mut s = grounded(2);
    let hinge = |p, body| Constraint::joint(1, 0, at(p), body, at(O), Joint::Revolute);
    let pinion = s.add_constraint(hinge(O, 1));
    let wheel = s.add_constraint(hinge(X * 3.0, 2));
    s.add_constraint(Constraint::gear(2, pinion, wheel, [20, 40]));
    s.add_constraint(Constraint::limit(3, wheel, Coordinate::Angle, -2.0, 2.0));
    let drive = s.add_constraint(Constraint::drive(4, pinion, Coordinate::Angle, 0.0));
    let mut r = solve(&s, &[O, O, X * 3.0], &[DQuat::IDENTITY; 3]);
    // The wheel is at its end after more than a half turn of the pinion.
    for k in 1..=10 {
        let turned = 0.45 * f64::from(k);
        s.set_constraint_value(drive, turned);
        let next = solve(&s, &r.positions, &r.rotations);
        assert_eq!(next.converged, turned <= 4.0, "{turned}");
        r = next;
        let is = s.joint_coordinate(wheel, Coordinate::Angle, &r.positions, &r.rotations);
        let want = -0.5 * turned.min(3.6);
        assert!((is.unwrap() - want).abs() < 1e-6, "{turned}: {is:?}");
    }
}

#[test]
fn a_limit_goes_with_its_joint() {
    let (s, limit) = limited(Joint::Cylindrical, Coordinate::Z, 0.0, 1.0);
    let joint = limit - 1;
    assert_eq!(s.validate(), Ok(()));
    assert_eq!(s.bodies_of(limit).collect::<Vec<_>>(), [0, 1]);
    let (pos, rot) = ([O, Z * 5.0], [DQuat::IDENTITY; 2]);
    assert!(solve(&s, &pos, &rot).positions[1].z < 1.1);
    let mut off = s.clone();
    off.set_constraint_enabled(joint, false);
    assert_eq!(solve(&off, &pos, &rot).positions, pos);
    assert!(off.remove_constraint(joint));
    let removed = gcs::ConstraintState::Removed;
    assert_eq!(off.constraint_state(limit), removed);
    // One more takes no freedom.
    let probe = assembly_what_if(&s, &pos, &rot);
    let other = Constraint::limit(3, joint, Coordinate::Angle, 0.0, 1.0);
    assert_eq!(probe.would_add(&other).removes, 0);
    // What is no range, and what is not limited by one.
    let error = |c: Constraint| {
        let mut s = s.clone();
        s.add_constraint(c);
        solve(&s, &pos, &rot);
        s.validate().err()
    };
    let constraint = limit + 1;
    let none = Some(vec![AssemblyError::NoRange { constraint }]);
    let angle = Coordinate::Angle;
    assert_eq!(error(Constraint::limit(3, joint, angle, 2.0, 1.0)), none);
    assert_eq!(
        error(Constraint::limit(3, joint, angle, f64::NAN, 1.0)),
        none
    );
    assert_eq!(
        error(Constraint::limit(3, joint, angle, 1.0, f64::INFINITY)),
        None
    );
    let no_such = |joint| Some(vec![AssemblyError::NoSuchCoordinate { constraint, joint }]);
    let x = Coordinate::X;
    assert_eq!(
        error(Constraint::limit(3, joint, x, 0.0, 1.0)),
        no_such(joint)
    );
    assert_eq!(error(Constraint::limit(3, 0, angle, 0.0, 1.0)), no_such(0));
}

#[cfg(feature = "serde")]
#[test]
fn limits_are_stored_and_read_back() {
    let (s, limit) = limited(Joint::Cylindrical, Coordinate::Z, 0.0, 1.0);
    let json = serde_json::to_string(&s).unwrap();
    let back: ConstraintSystem = serde_json::from_str(&json).unwrap();
    assert_eq!(back, s);
    let r = solve(&back, &[O, Z * 5.0], &[DQuat::IDENTITY; 2]);
    let is = back.measure(limit, &r.positions, &r.rotations);
    assert!((is.unwrap() - 1.0).abs() < 1e-9);
}

/// A limit with an open end is stored and read back: JSON has no infinity.
#[cfg(feature = "serde")]
#[test]
fn a_limit_with_an_open_end_is_stored_and_read_back() {
    let mut s = ConstraintSystem::with_components(2);
    let hinge = Constraint::joint(0, 0, at(O), 1, at(O), Joint::Revolute);
    let joint = s.add_constraint(hinge);
    for (id, (min, max)) in [(1, (1.0, f64::INFINITY)), (2, (f64::NEG_INFINITY, -1.0))] {
        s.add_constraint(Constraint::limit(id, joint, Coordinate::Angle, min, max));
    }
    let json = serde_json::to_string(&s).unwrap();
    let back: ConstraintSystem = serde_json::from_str(&json).unwrap();
    assert_eq!(back, s);
}
