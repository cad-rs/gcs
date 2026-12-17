//! Joints of assemblies and what drives them (P7.3).
//!
//! What a joint leaves free is checked by the poses it is solved to from
//! anywhere, and mechanisms by the formulas they are known by.

use std::f64::consts::{PI, TAU};

use gcs::rigid3d::{
    assembly_conflicts, assembly_freedoms, assembly_mobility, assembly_sensitivities,
    assembly_status, assembly_what_if, diagnose_assembly, AssemblyError, Constraint,
    ConstraintSolver, ConstraintSystem, Coordinate, Frame, Joint, PoseSolveResult,
};
use gcs::{EntityStatus, Motion3, SolveStatus, Verdict};
use glam::{DQuat, DVec3};

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;
const Y: DVec3 = DVec3::Y;
const Z: DVec3 = DVec3::Z;

const JOINTS: [Joint; 7] = [
    Joint::Revolute,
    Joint::Prismatic,
    Joint::Cylindrical,
    Joint::Ball,
    Joint::Planar,
    Joint::Universal,
    Joint::Screw { pitch: 0.7 },
];

/// Numbers spread evenly over ±`by`, the same on every run.
struct Spread(u64);

impl Spread {
    fn within(&mut self, by: f64) -> f64 {
        let next = self.0.wrapping_mul(6364136223846793005);
        self.0 = next.wrapping_add(1442695040888963407);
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
}

/// The ground and as many bodies as asked for.
fn grounded(bodies: usize) -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(1 + bodies);
    let ground = Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY);
    s.add_constraint(ground);
    s
}

fn at(origin: DVec3) -> Frame {
    Frame::new(origin, DQuat::IDENTITY)
}

fn solve(s: &ConstraintSystem, pos: &[DVec3], rot: &[DQuat]) -> PoseSolveResult {
    ConstraintSolver::new().solve_from(s, pos.to_vec(), rot.to_vec())
}

/// Where the second frame of a joint is in the first.
fn relative(f1: Frame, f2: Frame, r: &PoseSolveResult) -> (DVec3, DQuat) {
    let place = |body: usize, f: Frame| {
        let turned = r.rotations[body] * f.rotation;
        (r.positions[body] + r.rotations[body] * f.origin, turned)
    };
    let ((p1, q1), (p2, q2)) = (place(0, f1), place(1, f2));
    (q1.inverse() * (p2 - p1), q1.inverse() * q2)
}

/// From anywhere a body ends up in its joint, and the right way round.
#[test]
fn a_body_goes_into_its_joint_from_anywhere() {
    let mut g = Spread(5);
    for joint in JOINTS {
        for _ in 0..300 {
            let (f1, f2) = (
                Frame::new(g.vec(2.0), g.turn(PI)),
                Frame::new(g.vec(2.0), g.turn(PI)),
            );
            let mut s = grounded(1);
            let c = s.add_constraint(Constraint::joint(0, f1, 1, f2, joint));
            let r = solve(&s, &[O, g.vec(3.0)], &[DQuat::IDENTITY, g.turn(PI)]);
            assert_eq!(r.status, SolveStatus::Converged, "{joint:?}");
            assert!(r.iterations <= 10, "{joint:?}: {}", r.iterations);
            let (off, turn) = relative(f1, f2, &r);
            let close = |v: f64| v.abs() < 1e-6;
            let level = (turn * Z - Z).length() < 1e-6;
            let in_place = close(off.x) && close(off.y) && close(off.z);
            let holds = match joint {
                Joint::Revolute => in_place && level,
                Joint::Prismatic => close(off.x) && close(off.y) && (turn * X - X).length() < 1e-6,
                Joint::Cylindrical => close(off.x) && close(off.y) && level,
                Joint::Ball => in_place,
                Joint::Planar => close(off.z) && level,
                Joint::Universal => in_place && close((turn * X).z),
                Joint::Screw { pitch } => {
                    let x = turn * X;
                    let turns = off.z / pitch - x.y.atan2(x.x) / TAU;
                    level && close(off.x) && close(off.y) && close(turns - turns.round())
                }
            };
            assert!(holds, "{joint:?}: {off} {turn}");
            let d = diagnose_assembly(&s, &r.positions, &r.rotations);
            let free = 6 - joint.dof_removed() as i64;
            assert_eq!((d.dof, d.redundant.len()), (free, 0), "{joint:?}");
            assert!(d.partially_redundant.is_empty() && d.conflicting.is_empty());
            // It reads as what it is made of, whatever is asked of it.
            let read = |coordinate| s.joint_coordinate(c, coordinate, &r.positions, &r.rotations);
            let want = match joint {
                Joint::Universal => {
                    DQuat::from_rotation_z(read(Coordinate::Angle).unwrap())
                        * DQuat::from_rotation_x(read(Coordinate::Bend).unwrap())
                }
                Joint::Ball => turn,
                _ => DQuat::from_rotation_z(read(Coordinate::Angle).unwrap_or(0.0)),
            };
            assert!((want * X - turn * X).length() < 1e-5, "{joint:?}");
            assert!((want * Z - turn * Z).length() < 1e-5, "{joint:?}");
            let along = [Coordinate::X, Coordinate::Y, Coordinate::Z].map(read);
            for (is, want) in along.into_iter().zip(off.to_array()) {
                assert!(close(is.unwrap_or(want) - want), "{joint:?}");
            }
        }
    }
}

/// A part put in exactly upside down turns over.
#[test]
fn a_part_that_is_upside_down_is_turned_over() {
    for joint in JOINTS {
        let mut s = grounded(1);
        s.add_constraint(Constraint::joint(0, at(O), 1, at(O), joint));
        for about in [X, Y, DVec3::new(0.6, -0.8, 0.0)] {
            let turned = DQuat::from_axis_angle(about, PI);
            let r = solve(&s, &[O, X], &[DQuat::IDENTITY, turned]);
            assert_eq!(r.status, SolveStatus::Converged, "{joint:?}");
            let up = (r.rotations[1] * Z).z;
            let any = matches!(joint, Joint::Ball | Joint::Universal);
            assert!(any || up > 1.0 - 1e-9, "{joint:?}: {up}");
        }
    }
}

/// Every coordinate goes to any value, and an angle on past a half turn, as
/// often as it is asked to and by any step.
#[test]
fn a_coordinate_is_driven_to_any_value() {
    use Coordinate::*;
    let screw = Joint::Screw { pitch: 0.7 };
    let on_body = at(DVec3::Y);
    for (joint, coordinate) in [
        (Joint::Revolute, Angle),
        (Joint::Cylindrical, Angle),
        (Joint::Cylindrical, Z),
        (Joint::Planar, Angle),
        (Joint::Planar, X),
        (Joint::Planar, Y),
        (Joint::Prismatic, Z),
        (Joint::Universal, Angle),
        (screw, Angle),
        (screw, Z),
    ] {
        for step in [0.2, 1.0, 3.0] {
            let mut s = grounded(1);
            let c = s.add_constraint(Constraint::joint(0, at(O), 1, on_body, joint));
            let drive = s.add_constraint(Constraint::drive(c, coordinate, 0.0));
            let mut r = solve(&s, &[O, -DVec3::Y], &[DQuat::IDENTITY; 2]);
            for k in 1..=20 {
                let value = step * f64::from(k);
                assert!(s.set_constraint_value(drive, value));
                let turned = r.rotations.clone();
                r = solve(&s, &r.positions, &turned);
                assert!(
                    r.converged,
                    "{joint:?} {coordinate:?} {value}: {:?}",
                    r.status
                );
                let is = s.measure(drive, &r.positions, &r.rotations).unwrap();
                let off = if matches!(coordinate, Angle) {
                    (is - value + PI).rem_euclid(TAU) - PI
                } else {
                    is - value
                };
                assert!(off.abs() < 1e-6, "{joint:?} {coordinate:?}: {is}, {value}");
                // The short way round, and the way it is asked to.
                let moved = (turned[1].inverse() * r.rotations[1]).normalize();
                let angle = 2.0 * moved.z.atan2(moved.w);
                let angle = (angle + PI).rem_euclid(TAU) - PI;
                assert!(
                    coordinate != Angle || (angle - step).abs() < 1e-5,
                    "{angle}"
                );
            }
        }
    }
}

/// A crank, a rod and a slider, the crank driven.
struct Slider {
    s: ConstraintSystem,
    drive: usize,
    slide: usize,
    pos: Vec<DVec3>,
    rot: Vec<DQuat>,
}

fn slider() -> Slider {
    let mut s = grounded(3);
    let hinge = |a, p, b| Constraint::joint(a, at(p), b, at(O), Joint::Revolute);
    let crank = s.add_constraint(hinge(0, O, 1));
    s.add_constraint(hinge(1, X * 2.0, 2));
    s.add_constraint(hinge(2, X * 5.0, 3));
    let along = Frame::from_axes(O, X, Y);
    let slide = Constraint::joint(0, along, 3, along, Joint::Prismatic);
    let slide = s.add_constraint(slide);
    let drive = s.add_constraint(Constraint::drive(crank, Coordinate::Angle, 0.0));
    Slider {
        s,
        drive,
        slide,
        pos: vec![O, O, X * 2.0, X * 7.0],
        rot: vec![DQuat::IDENTITY; 4],
    }
}

fn slid(angle: f64) -> f64 {
    2.0 * angle.cos() + (25.0 - 4.0 * angle.sin().powi(2)).sqrt()
}

#[test]
fn a_crank_goes_round_and_round() {
    let Slider {
        mut s,
        drive,
        slide,
        mut pos,
        mut rot,
    } = slider();
    for k in 1..=108 {
        let angle = TAU * f64::from(k) / 36.0;
        s.set_constraint_value(drive, angle);
        let r = solve(&s, &pos, &rot);
        assert_eq!(r.status, SolveStatus::Converged, "{angle}");
        (pos, rot) = (r.positions, r.rotations);
        let is = s.joint_coordinate(slide, Coordinate::Z, &pos, &rot);
        assert!((is.unwrap() - slid(angle)).abs() < 1e-9, "{angle}: {is:?}");
        assert!((pos[3].x - slid(angle)).abs() < 1e-9);
    }
    // How the slider follows the crank is the derivative of that.
    for angle in [0.4_f64, 2.0, -1.0] {
        s.set_constraint_value(drive, angle);
        // (By way of the middle: the rod stays on its side.)
        let r = solve(&s, &pos, &rot);
        assert!(r.converged);
        let driven = Constraint::drive(slide, Coordinate::Z, 0.0);
        let by = assembly_sensitivities(&s, &r.positions, &r.rotations, &driven).unwrap();
        let h = 1e-6;
        let want = (slid(angle + h) - slid(angle - h)) / (2.0 * h);
        assert_eq!(by.len(), 1);
        assert_eq!(by[0].0, drive);
        assert!((by[0].1 - want).abs() < 1e-7, "{by:?} not {want}");
    }
}

/// Four hinges with parallel axes say three things more than it takes, and
/// agree.
#[test]
fn a_loop_of_hinges_closes_from_anywhere() {
    let links = [4.0, 2.0, 5.0, 4.0];
    let mut s = grounded(3);
    for k in 0..4 {
        let j = (k + 1) % 4;
        let p = if k == 0 { O } else { X * links[k] };
        let q = if j == 0 { X * links[0] } else { O };
        s.add_constraint(Constraint::joint(k, at(p), j, at(q), Joint::Revolute));
    }
    let mut g = Spread(3);
    for _ in 0..100 {
        let pos: Vec<DVec3> = (0..4).map(|_| g.vec(5.0)).collect();
        let rot: Vec<DQuat> = (0..4).map(|_| g.turn(PI)).collect();
        let r = solve(&s, &pos, &rot);
        assert_eq!(r.status, SolveStatus::Converged);
        assert!(r.rotations.iter().all(|q| (*q * Z).z > 1.0 - 1e-9));
        let d = diagnose_assembly(&s, &r.positions, &r.rotations);
        assert_eq!((d.dof, d.conflicting.len()), (1, 0));
        let crank = s.joint_coordinate(1, Coordinate::Angle, &r.positions, &r.rotations);
        let status = assembly_status(&s, &r.positions, &r.rotations);
        assert_eq!(status.entities[1], Some(EntityStatus::UnderDefined));
        // Held at what it is, it is a structure.
        let mut held = s.clone();
        let angle = Constraint::drive(1, Coordinate::Angle, crank.unwrap());
        held.add_constraint(angle);
        assert_eq!(diagnose_assembly(&held, &r.positions, &r.rotations).dof, 0);
    }
}

/// Two universal joints with the middle shaft between them turn the last shaft
/// as the first, where one alone does not.
#[test]
fn two_universal_joints_make_up_for_each_other() {
    let bend = 0.6_f64;
    let tilted = DQuat::from_rotation_x(bend);
    // The first shaft along Z, the middle one tilted, the last along Z again.
    let mut s = grounded(3);
    let first = s.add_constraint(Constraint::joint(0, at(O), 1, at(O), Joint::Revolute));
    // The arms of either cross lie across the shafts they are on, and those
    // of the middle one the same way at both its ends.
    // (Z of the frame on the outer shafts, X of the one on the middle one.)
    let arms = |p| Frame::from_axes(p, X, Y);
    let [one, two] = [(1, Z, O), (3, O, Z * 3.0)].map(|(shaft, p, q)| {
        let cross = Joint::Universal;
        Constraint::joint(shaft, arms(p), 2, arms(q), cross)
    });
    s.add_constraint(one);
    s.add_constraint(two);
    let far = Z + tilted * Z * 3.0;
    let last = s.add_constraint(Constraint::joint(0, at(far), 3, at(O), Joint::Revolute));
    let drive = s.add_constraint(Constraint::drive(first, Coordinate::Angle, 0.0));
    let mut pos = vec![O, O, Z, far];
    let mut rot = vec![DQuat::IDENTITY, DQuat::IDENTITY, tilted, DQuat::IDENTITY];
    let mut uneven = 0.0_f64;
    let mut start = None;
    for k in 0..=24 {
        let angle = TAU * f64::from(k) / 24.0;
        s.set_constraint_value(drive, angle);
        let r = solve(&s, &pos, &rot);
        assert_eq!(r.status, SolveStatus::Converged, "{angle}");
        (pos, rot) = (r.positions, r.rotations);
        let turned = s.joint_coordinate(last, Coordinate::Angle, &pos, &rot);
        let off = (turned.unwrap() - angle + PI).rem_euclid(TAU) - PI;
        let start = *start.get_or_insert(off);
        let drift = (off - start + PI).rem_euclid(TAU) - PI;
        assert!(drift.abs() < 1e-6, "{angle}: {drift}");
        // The middle shaft about its own axis.
        let own = tilted.inverse() * rot[2];
        let own = 2.0 * own.z.atan2(own.w);
        let lag = (own - angle + PI).rem_euclid(TAU) - PI;
        uneven = uneven.max(lag.abs());
    }
    assert!(uneven > 0.05, "{uneven}");
}

/// A screw that does not move on as it turns is a hinge.
#[test]
fn a_screw_without_a_pitch_stays_where_it_is() {
    let mut s = grounded(1);
    let screw = Joint::Screw { pitch: 0.0 };
    let c = s.add_constraint(Constraint::joint(0, at(O), 1, at(O), screw));
    s.add_constraint(Constraint::drive(c, Coordinate::Angle, 2.0));
    let r = solve(&s, &[O, Z * 3.0 + X], &[DQuat::IDENTITY; 2]);
    assert!(r.converged);
    assert!(r.positions[1].length() < 1e-9, "{}", r.positions[1]);
}

/// Read where the joint has none, a coordinate is none; and what an angle
/// between two directions does to it has the sign of the side it is on.
#[test]
fn what_a_joint_reads() {
    let mut s = grounded(1);
    let hinge = s.add_constraint(Constraint::joint(0, at(O), 1, at(O), Joint::Revolute));
    let between = s.add_constraint(Constraint::angle(0, X, 1, X, 0.7));
    let off = s.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 9.0));
    s.set_constraint_enabled(off, false);
    for side in [1.0, -1.0] {
        let turned = DQuat::from_rotation_z(0.5 * side);
        let r = solve(&s, &[O, O], &[DQuat::IDENTITY, turned]);
        let read = |c, coordinate| s.joint_coordinate(c, coordinate, &r.positions, &r.rotations);
        assert!((read(hinge, Coordinate::Angle).unwrap() - 0.7 * side).abs() < 1e-6);
        for coordinate in [Coordinate::Bend, Coordinate::X, Coordinate::Z] {
            assert_eq!(read(hinge, coordinate), None);
        }
        assert_eq!(read(between, Coordinate::Angle), None);
        assert_eq!(read(99, Coordinate::Angle), None);
        let driven = Constraint::drive(hinge, Coordinate::Angle, 0.0);
        let by = assembly_sensitivities(&s, &r.positions, &r.rotations, &driven).unwrap();
        assert_eq!(by.len(), 1);
        assert!(
            by[0].0 == between && (by[0].1 - side).abs() < 1e-6,
            "{by:?}"
        );
    }
}

/// A drive is of its joint: it goes with it, and says nothing without it.
#[test]
fn a_drive_goes_with_its_joint() {
    let Slider {
        s, drive, pos, rot, ..
    } = slider();
    assert_eq!(s.validate(), Ok(()));
    assert_eq!(s.bodies_of(drive).collect::<Vec<_>>(), [0, 1]);
    let dof = |s: &ConstraintSystem| diagnose_assembly(s, &pos, &rot).dof;
    assert_eq!(dof(&s), 0);
    let mut off = s.clone();
    off.set_constraint_enabled(drive, false);
    assert_eq!(dof(&off), 1);
    assert_eq!(off.measure(drive, &pos, &rot), Some(0.0));
    let mut off = s.clone();
    off.set_constraint_enabled(1, false);
    assert!(!off.is_active(drive));
    assert_eq!(off.constraint_state(drive), gcs::ConstraintState::Active);
    // The rod and the crank hang on the slider, each by a hinge.
    assert_eq!(dof(&off), 3);
    assert_eq!(off.validate(), Ok(()));
    let mut gone = s.clone();
    assert!(gone.remove_constraint(1));
    let removed = gcs::ConstraintState::Removed;
    assert_eq!(gone.constraint_state(drive), removed);
    assert_eq!((dof(&gone), gone.validate()), (3, Ok(())));
    // With a body goes its joint, and with that the drive.
    let mut gone = s.clone();
    assert_eq!(gone.remove_component(1), [1, 2, drive]);
    assert_eq!(gone.validate(), Ok(()));
}

#[test]
fn the_model_check_knows_what_is_no_joint() {
    let mut s = grounded(1);
    let joint = s.add_constraint(Constraint::joint(0, at(O), 1, at(O), Joint::Revolute));
    let error = |c: Constraint| {
        let mut s = s.clone();
        assert_eq!(
            s.check_constraint(&c).err(),
            s.clone().try_add_constraint(c).err()
        );
        // As one read from a file can have it: `add_constraint` refuses
        // what `validate` names.
        s.constraints.push(c);
        // It is no reason to panic.
        solve(&s, &[O, X], &[DQuat::IDENTITY; 2]);
        s.validate().err()
    };
    let drive = |joint, coordinate| error(Constraint::drive(joint, coordinate, 1.0));
    let constraint = 2;
    let none = |joint| Some(vec![AssemblyError::NoSuchCoordinate { constraint, joint }]);
    assert_eq!(drive(joint, Coordinate::Angle), None);
    assert_eq!(drive(joint, Coordinate::Z), none(joint));
    assert_eq!(drive(0, Coordinate::Angle), none(0));
    assert_eq!(drive(2, Coordinate::Angle), none(2));
    assert_eq!(drive(7, Coordinate::Angle), none(7));
    let infinite = Some(vec![AssemblyError::NonFiniteValue { constraint }]);
    assert_eq!(
        error(Constraint::drive(joint, Coordinate::Angle, f64::NAN)),
        infinite
    );
    let with = |frame, joint| error(Constraint::joint(0, at(O), 1, frame, joint));
    assert_eq!(with(at(X * f64::INFINITY), Joint::Ball), infinite);
    assert_eq!(with(at(X), Joint::Screw { pitch: f64::NAN }), infinite);
    let flat = Frame::new(O, DQuat::from_xyzw(0.0, 0.0, 0.0, 0.0));
    let zero = Some(vec![AssemblyError::ZeroLength { constraint }]);
    assert_eq!(with(flat, Joint::Ball), zero);
    let same = Constraint::joint(1, at(O), 1, at(X), Joint::Ball);
    let component = 1;
    let same_body = AssemblyError::SameComponent {
        constraint,
        component,
    };
    assert_eq!(error(same), Some(vec![same_body]));
}

/// What asks about an assembly knows joints: how a body can move, what one
/// more mate does, which drives disagree.
#[test]
fn a_joint_is_what_it_leaves_free() {
    let f1 = Frame::from_axes(DVec3::new(1.0, 2.0, 3.0), DVec3::new(0.0, 1.0, 1.0), X);
    let mut s = grounded(1);
    let joint = Constraint::joint(0, f1, 1, at(Y), Joint::Cylindrical);
    let joint = s.add_constraint(joint);
    let r = solve(&s, &[O, O], &[DQuat::IDENTITY; 2]);
    assert!(r.converged);
    let (pos, rot) = (r.positions, r.rotations);
    let axis = DVec3::new(0.0, 1.0, 1.0).normalize();
    let motions = assembly_freedoms(&s, &pos, &rot)[1]
        .clone()
        .unwrap()
        .motions;
    assert_eq!(motions.len(), 2, "{motions:?}");
    for motion in motions {
        match motion {
            Motion3::Translate { direction } => {
                assert!(direction.cross(axis).length() < 1e-6, "{direction}");
            }
            Motion3::Rotate { point, axis: about } => {
                assert!(about.cross(axis).length() < 1e-6, "{about}");
                assert!((point - f1.origin).cross(axis).length() < 1e-5, "{point}");
            }
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(assembly_mobility(&s, &pos, &rot)[0], [false; 6]);
    let added = |c: &Constraint| assembly_what_if(&s, &pos, &rot).would_add(c).verdict;
    let angle = Constraint::drive(joint, Coordinate::Angle, 0.4);
    assert_eq!(added(&angle), Verdict::Independent);
    s.add_constraint(angle);
    let other = s.add_constraint(Constraint::drive(joint, Coordinate::Angle, 1.4));
    let r = solve(&s, &pos, &rot);
    assert!(!r.converged);
    let conflicts = assembly_conflicts(&s, &pos, &rot);
    assert_eq!(conflicts.len(), 1);
    assert_eq!(conflicts[0].constraints, [other, other - 1, joint]);
    // A whole turn further on is the same.
    s.set_constraint_value(other, 0.4 - 3.0 * TAU);
    let r = solve(&s, &pos, &rot);
    assert!(r.converged);
    let d = diagnose_assembly(&s, &r.positions, &r.rotations);
    assert_eq!((d.redundant, d.conflicting), (vec![3], vec![]));
}

#[cfg(feature = "serde")]
#[test]
fn joints_are_stored_and_read_back() {
    let Slider { s, pos, rot, .. } = slider();
    let mut s = s;
    let body = s.add_component();
    let screw = Joint::Screw { pitch: 0.5 };
    s.add_constraint(Constraint::joint(3, at(X), body, at(O), screw));
    let json = serde_json::to_string(&s).unwrap();
    let back: ConstraintSystem = serde_json::from_str(&json).unwrap();
    assert_eq!(back, s);
    let (mut pos, mut rot) = (pos, rot);
    pos.push(O);
    rot.push(DQuat::IDENTITY);
    assert!(solve(&back, &pos, &rot).converged);
}
