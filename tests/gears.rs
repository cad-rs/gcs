//! Gears and racks between joints (P7.3), against how far each has really
//! turned: a pose has an angle within a turn and no count of them.

use std::f64::consts::{PI, TAU};

use glam::{DQuat, DVec3};
use rcad_gcs::rigid3d::{
    assembly_conflicts, assembly_sensitivities, assembly_what_if, diagnose_assembly, AssemblyError,
    Constraint, ConstraintKind, ConstraintSolver, ConstraintSystem, Coordinate, Frame, Joint,
};
use rcad_gcs::{SolveStatus, Verdict};

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;

fn at(origin: DVec3) -> Frame {
    Frame::new(origin, DQuat::IDENTITY)
}

/// An angle less another, the short way.
fn apart(a: f64, b: f64) -> f64 {
    (a - b + PI).rem_euclid(TAU) - PI
}

/// An assembly and where it stands.
struct Train {
    s: ConstraintSystem,
    pos: Vec<DVec3>,
    rot: Vec<DQuat>,
}

impl Train {
    /// The ground and `bodies` bodies.
    fn new(bodies: usize) -> Self {
        let mut s = ConstraintSystem::with_components(1 + bodies);
        s.add_constraint(Constraint::fixed_with_orientation(0, 0, O, DQuat::IDENTITY));
        Self {
            s,
            pos: vec![O; 1 + bodies],
            rot: vec![DQuat::IDENTITY; 1 + bodies],
        }
    }

    fn add(&mut self, c: Constraint) -> usize {
        self.s.add_constraint(c)
    }

    /// A hinge of `body` at `p` of the body that carries it, and both there.
    fn hinge(&mut self, carrier: usize, p: DVec3, body: usize) -> usize {
        self.pos[body] = self.pos[carrier] + p;
        let hinge = Constraint::joint(1, carrier, at(p), body, at(O), Joint::Revolute);
        self.add(hinge)
    }

    /// Solves from where it stands. Returns how many iterations that took.
    fn solve(&mut self) -> usize {
        let solver = ConstraintSolver::new();
        let r = solver.solve_from(&self.s, self.pos.clone(), self.rot.clone());
        assert_eq!(r.status, SolveStatus::Converged, "{}", r.error);
        (self.pos, self.rot) = (r.positions, r.rotations);
        r.iterations
    }

    fn read(&self, joint: usize, coordinate: Coordinate) -> f64 {
        let read = (self.s).joint_coordinate(joint, coordinate, &self.pos, &self.rot);
        read.unwrap()
    }

    fn angle(&self, joint: usize) -> f64 {
        self.read(joint, Coordinate::Angle)
    }

    fn dof(&self) -> i64 {
        diagnose_assembly(&self.s, &self.pos, &self.rot).dof
    }
}

/// Two gears on the ground, with the first driven or the second.
fn pair(teeth: [u32; 2], internal: bool, phase: f64, driven: usize) -> (Train, [usize; 2], usize) {
    let mut t = Train::new(2);
    let joints = [t.hinge(0, O, 1), t.hinge(0, X * 3.0, 2)];
    t.add(Constraint::new(
        2,
        ConstraintKind::Gear {
            joint1: joints[0],
            joint2: joints[1],
            teeth,
            internal,
            phase,
        },
    ));
    assert_eq!(t.dof(), 1);
    let drive = Constraint::drive(3, joints[driven], Coordinate::Angle, 0.0);
    let drive = t.add(drive);
    assert_eq!(t.dof(), 0);
    (t, joints, drive)
}

/// Whichever is driven, however far at a time and however often round, the
/// other is where it has really turned to.
#[test]
fn gears_turn_by_their_teeth() {
    for teeth in [[20, 20], [40, 20], [20, 40], [17, 31], [12, 60], [60, 12]] {
        for (internal, way) in [(false, -1.0), (true, 1.0)] {
            for driven in 0..2 {
                for step in [3.0_f64, 45.0, 100.0, 170.0] {
                    let (mut t, joints, drive) = pair(teeth, internal, 0.0, driven);
                    let [first, second] = teeth.map(f64::from);
                    let ratio = way * first / second;
                    let ratio = if driven == 0 { ratio } else { ratio.recip() };
                    t.solve();
                    let turns = if step < 10.0 { 2.0 } else { 6.0 };
                    for k in 1..=(turns * 360.0 / step) as i32 {
                        let turned = f64::from(k) * step.to_radians();
                        t.s.set_constraint_value(drive, turned);
                        t.solve();
                        let own = apart(t.angle(joints[driven]), turned);
                        let other = apart(t.angle(joints[1 - driven]), ratio * turned);
                        let what = format!("{teeth:?} {internal} {driven} {step}: {k}");
                        assert!(own.abs() < 1e-5, "{what}: {own}");
                        assert!(other.abs() < 1e-5, "{what}: {other}");
                    }
                }
            }
        }
    }
}

/// From any pose the teeth that are nearest go into each other, and the phase
/// is where they say it is.
#[test]
fn gears_mesh_where_they_are() {
    for phase in [0.0, 0.05] {
        let (mut t, joints, drive) = pair([20, 40], false, phase, 0);
        let pitch = TAU / 40.0;
        for (first, second) in [(0.0, 0.3), (2.0, -1.0), (-3.0, 3.1)] {
            t.rot[1] = DQuat::from_rotation_z(first);
            t.rot[2] = DQuat::from_rotation_z(second);
            t.s.set_constraint_value(drive, first);
            t.solve();
            let (a, b) = (t.angle(joints[0]), t.angle(joints[1]));
            assert!(apart(a, first).abs() < 1e-6);
            assert!(apart(b, second).abs() < 0.5 * pitch + 1e-6, "{b}");
            let teeth = (b + 0.5 * a - phase) / pitch;
            assert!((teeth - teeth.round()).abs() < 1e-5, "{teeth}");
            // Solved it stays.
            assert_eq!(t.solve(), 0);
        }
    }
}

/// Both of them driven to where they mesh, they go there, whichever teeth were
/// next to each other at the start; and not to where they do not.
#[test]
fn gears_go_into_the_gaps_that_are_asked_for() {
    let pitch = TAU / 40.0;
    for teeth in [1.0, -7.0, 15.0] {
        let (mut t, joints, drive) = pair([20, 40], false, 0.0, 0);
        t.s.set_constraint_value(drive, 0.6);
        let other = -0.3 + teeth * pitch;
        let other = t.add(Constraint::drive(4, joints[1], Coordinate::Angle, other));
        t.solve();
        assert!(apart(t.angle(joints[0]), 0.6).abs() < 1e-6);
        assert!(apart(t.angle(joints[1]), -0.3 + teeth * pitch).abs() < 1e-6);
        let was = (t.pos.clone(), t.rot.clone());
        t.s.set_constraint_value(other, -0.3 + (teeth + 0.4) * pitch);
        let solver = ConstraintSolver::new();
        let r = solver.solve_from(&t.s, t.pos.clone(), t.rot.clone());
        assert!(!r.success);
        assert_eq!((r.positions, r.rotations), was);
    }
}

/// A sun, a planet on a carrier and a ring that stands still: the carrier turns
/// with the sun by the teeth of the sun over those of both.
#[test]
fn a_planet_gear_goes_round_its_sun() {
    let (sun, planet, ring) = (24_u32, 18_u32, 60_u32);
    let mut t = Train::new(3);
    // The sun and the carrier on the ground, the planet on the carrier, and
    // the ring, which is the ground, seen from the carrier.
    let on_ground = [t.hinge(0, O, 1), t.hinge(0, O, 2)];
    let planets = t.hinge(2, X * 2.1, 3);
    let still = t.add(Constraint::joint(4, 2, at(O), 0, at(O), Joint::Revolute));
    let seen = t.add(Constraint::joint(5, 2, at(O), 1, at(O), Joint::Revolute));
    t.add(Constraint::gear(6, seen, planets, [sun, planet]));
    t.add(Constraint::new(
        7,
        ConstraintKind::Gear {
            joint1: planets,
            joint2: still,
            teeth: [planet, ring],
            internal: true,
            phase: 0.0,
        },
    ));
    let drive = t.add(Constraint::drive(8, on_ground[0], Coordinate::Angle, 0.0));
    t.solve();
    assert_eq!(t.dof(), 0);
    let by = f64::from(sun) / f64::from(sun + ring);
    for k in 1..=60 {
        let turned = f64::from(k) * 1.1;
        t.s.set_constraint_value(drive, turned);
        t.solve();
        let carried = t.angle(on_ground[1]);
        assert!(apart(carried, by * turned).abs() < 1e-5, "{k}: {carried}");
        // The planet against the carrier, as the sun is against it.
        let own = -(turned - by * turned) * f64::from(sun) / f64::from(planet);
        assert!(apart(t.angle(planets), own).abs() < 1e-5, "{k}");
    }
    let driven = Constraint::drive(9, on_ground[1], Coordinate::Angle, 0.0);
    let follows = assembly_sensitivities(&t.s, &t.pos, &t.rot, &driven).unwrap();
    assert_eq!(follows.len(), 1);
    assert!(follows[0].0 == drive && (follows[0].1 - by).abs() < 1e-9);
}

/// A pinion runs along its rack for as many turns as there are, driven by
/// either of the two.
#[test]
fn a_rack_goes_with_its_pinion() {
    for travel in [6.0, -2.5] {
        for push in [false, true] {
            let mut t = Train::new(2);
            let pinion = t.hinge(0, O, 1);
            let along = Frame::from_axes(O, X, DVec3::Y);
            let slide = Constraint::joint(2, 0, along, 2, along, Joint::Prismatic);
            let slide = t.add(slide);
            let rack = t.add(Constraint::rack(3, pinion, slide, travel));
            assert_eq!(t.s.bodies_of(rack).collect::<Vec<_>>(), [0, 1, 0, 2]);
            assert_eq!(t.dof(), 1);
            let (driven, what) = if push {
                (slide, Coordinate::Z)
            } else {
                (pinion, Coordinate::Angle)
            };
            let drive = t.add(Constraint::drive(4, driven, what, 0.0));
            for k in 1..=40 {
                let turned = 1.9 * f64::from(k);
                let gone = travel * turned / TAU;
                t.s.set_constraint_value(drive, if push { gone } else { turned });
                t.solve();
                let is = t.read(slide, Coordinate::Z);
                assert!((is - gone).abs() < 1e-5, "{travel} {push} {k}: {is}");
                assert!(apart(t.angle(pinion), turned).abs() < 1e-5, "{k}");
            }
        }
    }
}

/// A rack that does not move as its pinion turns holds its slide.
#[test]
fn a_rack_without_travel_stands_still() {
    let mut t = Train::new(2);
    let pinion = t.hinge(0, O, 1);
    let slide = t.add(Constraint::joint(2, 0, at(O), 2, at(O), Joint::Prismatic));
    t.add(Constraint::rack(3, pinion, slide, 0.0));
    let drive = t.add(Constraint::drive(4, pinion, Coordinate::Angle, 0.0));
    t.pos[2] = DVec3::Z * 3.0;
    for turned in [0.0, 1.0, 4.0] {
        t.s.set_constraint_value(drive, turned);
        t.solve();
        assert!(t.read(slide, Coordinate::Z).abs() < 1e-9);
        assert!(apart(t.angle(pinion), turned).abs() < 1e-6);
    }
}

/// A gear is of two joints: it goes with either, and says nothing while either
/// is off. Two that disagree on how far to turn conflict.
#[test]
fn a_gear_goes_with_its_joints() {
    let (t, joints, drive) = pair([20, 40], false, 0.0, 0);
    let gear = drive - 1;
    assert_eq!(t.s.validate(), Ok(()));
    for joint in joints {
        let mut s = t.s.clone();
        s.set_constraint_enabled(joint, false);
        assert!(!s.is_active(gear));
        s.set_constraint_enabled(joint, true);
        assert!(s.is_active(gear));
        s.remove_constraint(joint);
        let removed = rcad_gcs::ConstraintState::Removed;
        assert_eq!(s.constraint_state(gear), removed);
        assert_eq!(s.validate(), Ok(()));
    }
    let mut s = t.s.clone();
    assert_eq!(s.remove_component(2), [joints[1], gear]);
    // The second is held by the gear: what it is driven to is said already.
    let added = |value| {
        let c = Constraint::drive(9, joints[1], Coordinate::Angle, value);
        let probe = assembly_what_if(&t.s, &t.pos, &t.rot);
        probe.would_add(&c).verdict
    };
    assert_eq!(added(0.0), Verdict::Redundant);
    assert_eq!(added(0.05), Verdict::Conflicting);
    let mut s = t.s.clone();
    let other = s.add_constraint(Constraint::drive(9, joints[1], Coordinate::Angle, 0.05));
    let conflicts = assembly_conflicts(&s, &t.pos, &t.rot);
    assert_eq!(conflicts.len(), 1);
    let mut all = vec![other, drive, gear, joints[1], joints[0]];
    all.sort_unstable();
    let mut found = conflicts[0].constraints.clone();
    found.sort_unstable();
    assert_eq!(found, all);
}

#[test]
fn the_model_check_knows_what_is_no_gear() {
    let mut t = Train::new(2);
    let hinge = t.hinge(0, O, 1);
    let slide = t.add(Constraint::joint(2, 0, at(O), 2, at(X), Joint::Prismatic));
    let constraint = slide + 1;
    let error = |c: Constraint| {
        let mut s = t.s.clone();
        s.add_constraint(c);
        // It is no reason to panic.
        ConstraintSolver::new().solve_from(&s, t.pos.clone(), t.rot.clone());
        s.validate().err()
    };
    let none = |joint| Some(vec![AssemblyError::NoSuchCoordinate { constraint, joint }]);
    assert_eq!(error(Constraint::rack(3, hinge, slide, 2.0)), None);
    assert_eq!(error(Constraint::rack(3, hinge, slide, 0.0)), None);
    assert_eq!(error(Constraint::rack(3, slide, slide, 2.0)), none(slide));
    assert_eq!(error(Constraint::rack(3, hinge, hinge, 2.0)), none(hinge));
    assert_eq!(
        error(Constraint::gear(3, hinge, slide, [1, 2])),
        none(slide)
    );
    assert_eq!(error(Constraint::gear(3, 0, hinge, [1, 2])), none(0));
    assert_eq!(error(Constraint::gear(3, hinge, 77, [1, 2])), none(77));
    let bare = Some(vec![AssemblyError::NoTeeth { constraint }]);
    assert_eq!(error(Constraint::gear(3, hinge, hinge, [20, 0])), bare);
    assert_eq!(error(Constraint::gear(3, hinge, hinge, [0, 20])), bare);
    let infinite = Some(vec![AssemblyError::NonFiniteValue { constraint }]);
    assert_eq!(error(Constraint::rack(3, hinge, slide, f64::NAN)), infinite);
}

#[cfg(feature = "serde")]
#[test]
fn gears_are_stored_and_read_back() {
    let (mut t, joints, drive) = pair([17, 31], true, 0.01, 0);
    let body = t.s.add_component();
    t.pos.push(O);
    t.rot.push(DQuat::IDENTITY);
    let slide = t.add(Constraint::joint(
        5,
        0,
        at(O),
        body,
        at(O),
        Joint::Prismatic,
    ));
    t.add(Constraint::rack(6, joints[0], slide, 3.0));
    let json = serde_json::to_string(&t.s).unwrap();
    let back: ConstraintSystem = serde_json::from_str(&json).unwrap();
    assert_eq!(back, t.s);
    t.s = back;
    t.s.set_constraint_value(drive, 1.0);
    t.solve();
    assert!((t.read(slide, Coordinate::Z) - 3.0 / TAU).abs() < 1e-6);
}
