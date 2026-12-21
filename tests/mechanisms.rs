//! The standard mechanisms (P7.6): how many freedoms each has against the count of
//! its joints, how many of its equations say again what others do, and where it
//! is as it moves against the formulas it is known by.
//!
//! Each is put together where its bodies are, every joint given where it is in
//! the world, so its loops close by construction and every coordinate of a joint
//! is nothing there: a drive goes by how far from there. The diagnosis is read there;
//! then it is knocked a little off and solved back, and driven.

use std::f64::consts::{PI, TAU};

use gcs::rigid3d::{
    assembly_status, diagnose_assembly, Constraint, ConstraintKind, ConstraintSolver,
    ConstraintSystem, Coordinate, Frame, Joint, Motion,
};
use gcs::ConstraintStatus;
use glam::{DAffine3, DMat3, DQuat, DVec3};

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;
const Y: DVec3 = DVec3::Y;
const Z: DVec3 = DVec3::Z;

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

/// An angle less another, the short way.
fn apart(a: f64, b: f64) -> f64 {
    (a - b + PI).rem_euclid(TAU) - PI
}

/// A mechanism and where its bodies are.
struct Mechanism {
    s: ConstraintSystem,
    pos: Vec<DVec3>,
    rot: Vec<DQuat>,
}

impl Mechanism {
    /// The ground alone.
    fn new() -> Self {
        let mut s = ConstraintSystem::with_components(1);
        s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
        Self {
            s,
            pos: vec![O],
            rot: vec![DQuat::IDENTITY],
        }
    }

    /// A body more, there.
    fn body(&mut self, at: DVec3, turned: DQuat) -> usize {
        self.pos.push(at);
        self.rot.push(turned);
        self.s.add_component()
    }

    /// A joint between two bodies, at `at` in the world as they are.
    fn join(&mut self, a: usize, b: usize, at: Frame, joint: Joint) -> usize {
        let on = |body: usize| {
            let turned = self.rot[body].inverse();
            Frame::new(turned * (at.origin - self.pos[body]), turned * at.rotation)
        };
        self.s
            .add_constraint(Constraint::joint(a, on(a), b, on(b), joint))
    }

    /// A hinge about `axis` through `at`.
    fn hinge(&mut self, a: usize, b: usize, at: DVec3, axis: DVec3) -> usize {
        let frame = Frame::from_axes(at, axis, axis.any_orthonormal_vector());
        self.join(a, b, frame, Joint::Revolute)
    }

    /// A slide along `along` through `at`.
    fn slide(&mut self, a: usize, b: usize, at: DVec3, along: DVec3) -> usize {
        let frame = Frame::from_axes(at, along, along.any_orthonormal_vector());
        self.join(a, b, frame, Joint::Prismatic)
    }

    fn add(&mut self, kind: ConstraintKind) -> usize {
        self.s.add_constraint(Constraint::new(kind))
    }

    fn drive(&mut self, joint: usize, coordinate: Coordinate) -> usize {
        let value = self.coordinate(joint, coordinate, &self.pos, &self.rot);
        self.add(ConstraintKind::Drive {
            joint,
            coordinate,
            value,
        })
    }

    fn coordinate(&self, joint: usize, of: Coordinate, pos: &[DVec3], rot: &[DQuat]) -> f64 {
        self.s.joint_coordinate(joint, of, pos, rot).unwrap()
    }

    /// The freedoms the diagnosis finds where it stands, and how many of its
    /// equations depend on others. None of them is in conflict, and the status says
    /// the same.
    fn count(&self) -> (i64, usize) {
        let d = diagnose_assembly(&self.s, &self.pos, &self.rot);
        assert!(d.conflicting.is_empty(), "{d:?}");
        let status = assembly_status(&self.s, &self.pos, &self.rot);
        let conflicting = |c: &ConstraintStatus| *c == ConstraintStatus::Conflicting;
        assert!(!status.constraints.iter().any(conflicting), "{status:?}");
        let active = self.s.active_constraints();
        let equations: usize = active.map(|(_, c)| c.equation_count()).sum();
        (d.dof, equations - d.rank)
    }

    /// Where it is solved back to from a little off. Those that a constraint holds
    /// fast stay where they are.
    fn knocked_back(&self, by: f64) -> (Vec<DVec3>, Vec<DQuat>) {
        let mut seed = 7_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 2.0 * by
        };
        let (mut pos, mut rot) = (self.pos.clone(), self.rot.clone());
        for (p, q) in pos.iter_mut().zip(&mut rot).skip(1) {
            *p += v(next(), next(), next());
            *q = (*q * DQuat::from_scaled_axis(v(next(), next(), next()))).normalize();
        }
        let r = ConstraintSolver::new().solve_from(&self.s, pos, rot);
        assert!(r.converged, "{:?}", r.status);
        (r.positions, r.rotations)
    }

    fn moving(&self) -> Motion {
        Motion::new(&self.s, self.pos.clone(), self.rot.clone())
    }
}

/// How far a body is turned about Z.
fn turned(q: DQuat) -> f64 {
    let x = q * X;
    x.y.atan2(x.x)
}

/// What the Kutzbach count gives in a plane: three for each body that moves, less
/// two for each hinge or slide.
fn planar(bodies: i64, joints: i64) -> i64 {
    3 * bodies - 2 * joints
}

/// Where the coupler and the rocker of a four-bar of these lengths are turned to with
/// the crank at `angle`, the elbow on the left of the diagonal.
fn four_bar_at([ground, crank, coupler, rocker]: [f64; 4], angle: f64) -> [f64; 2] {
    let tip = v(angle.cos(), angle.sin(), 0.0) * crank;
    let along = X * ground - tip;
    let d = along.length();
    let x = (d * d + coupler * coupler - rocker * rocker) / (2.0 * d);
    let elbow = tip + (along * x + Z.cross(along) * (coupler * coupler - x * x).sqrt()) / d;
    [turned_to(elbow - tip), turned_to(elbow - X * ground)]
}

fn turned_to(d: DVec3) -> f64 {
    d.y.atan2(d.x)
}

/// A four-bar: one freedom, and the three of its equations out of the plane say
/// again what the others do. Its coupler and rocker are where Freudenstein has them,
/// all the way round and back.
#[test]
fn a_four_bar_goes_round() {
    let long = [4.0, 1.0, 3.5, 2.0];
    let [g, a, b, c] = long;
    let start = 0.9;
    let [coupler, rocker] = four_bar_at(long, start);
    let mut m = Mechanism::new();
    let tip = v(start.cos(), start.sin(), 0.0) * a;
    let crank = m.body(O, DQuat::from_rotation_z(start));
    let link = m.body(tip, DQuat::from_rotation_z(coupler));
    let arm = m.body(X * g, DQuat::from_rotation_z(rocker));
    let shaft = m.hinge(0, crank, O, Z);
    m.hinge(crank, link, tip, Z);
    let elbow = tip + DQuat::from_rotation_z(coupler) * X * b;
    m.hinge(link, arm, elbow, Z);
    m.hinge(arm, 0, X * g, Z);
    assert_eq!(m.count(), (planar(3, 4), 3));
    assert!(((m.rot[3] * X * c) - (elbow - X * g)).length() < 1e-12);

    let drive = m.drive(shaft, Coordinate::Angle);
    assert_eq!(m.count(), (0, 3));
    let (_, rot) = m.knocked_back(0.02);
    assert!(apart(turned(rot[2]), coupler).abs() < 1e-9);
    let mut motion = m.moving();
    for k in (1..=72).chain((0..72).rev()) {
        let angle = start + TAU * f64::from(k) / 36.0;
        assert!(motion.drive_to(&[(drive, angle - start)]).reached, "{k}");
        let (_, rot) = motion.poses();
        let want = four_bar_at(long, angle);
        let off = apart(turned(rot[2]), want[0]).abs();
        assert!(off.max(apart(turned(rot[3]), want[1]).abs()) < 1e-9, "{k}");
    }
}

/// A crank with a slider off its axis, and the slider where the formula has it.
#[test]
fn a_slider_crank_goes_round() {
    let (r, l, e) = (1.0_f64, 3.0, 0.5);
    let at = |angle: f64| r * angle.cos() + (l * l - (r * angle.sin() - e).powi(2)).sqrt();
    let start = 1.0_f64;
    let pin = v(start.cos(), start.sin(), 0.0) * r;
    let end = v(at(start), e, 0.0);
    let mut m = Mechanism::new();
    let crank = m.body(O, DQuat::IDENTITY);
    let rod = m.body(pin, DQuat::from_rotation_z(turned_to(end - pin)));
    let slider = m.body(end, DQuat::IDENTITY);
    let shaft = m.hinge(0, crank, O, Z);
    m.hinge(crank, rod, pin, Z);
    m.hinge(rod, slider, end, Z);
    let guide = m.slide(0, slider, end, X);
    assert_eq!(m.count(), (planar(3, 4), 3));
    let drive = m.drive(shaft, Coordinate::Angle);
    let travel =
        |m: &Mechanism, pos: &[DVec3], rot: &[DQuat]| m.coordinate(guide, Coordinate::Z, pos, rot);
    let (pos, rot) = m.knocked_back(0.02);
    assert!(travel(&m, &pos, &rot).abs() < 1e-9);
    let mut motion = m.moving();
    for k in 1..=48 {
        let angle = start + TAU * f64::from(k) / 24.0;
        assert!(motion.drive_to(&[(drive, angle - start)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        let off = travel(&m, &pos, &rot) - (at(angle) - at(start));
        assert!(off.abs() < 1e-9, "{k}: {off}");
    }
}

/// A crank that slides a block along a rocker, which swings to and fro: the quick
/// return of a shaper.
#[test]
fn an_oscillating_slider_swings() {
    let (r, d) = (1.0_f64, 2.0);
    let swing = |angle: f64| (r * angle.sin()).atan2(d + r * angle.cos());
    let start = 0.5_f64;
    let pin = v(start.cos(), start.sin(), 0.0) * r;
    let along = (pin + X * d).normalize();
    let mut m = Mechanism::new();
    let crank = m.body(O, DQuat::IDENTITY);
    let block = m.body(pin, DQuat::IDENTITY);
    let rocker = m.body(-X * d, DQuat::IDENTITY);
    let shaft = m.hinge(0, crank, O, Z);
    m.hinge(crank, block, pin, Z);
    m.slide(block, rocker, pin, along);
    m.hinge(rocker, 0, -X * d, Z);
    assert_eq!(m.count(), (planar(3, 4), 3));
    let drive = m.drive(shaft, Coordinate::Angle);
    m.knocked_back(0.02);
    let mut motion = m.moving();
    for k in 1..=40 {
        let angle = start + TAU * f64::from(k) / 20.0;
        assert!(motion.drive_to(&[(drive, angle - start)]).reached, "{k}");
        let off = apart(turned(motion.poses().1[3]), swing(angle) - swing(start));
        assert!(off.abs() < 1e-9, "{k}: {off}");
    }
}

/// A Scotch yoke: the yoke goes as the cosine of the crank.
#[test]
fn a_scotch_yoke_goes_as_the_cosine() {
    let start = 0.3_f64;
    let pin = v(start.cos(), start.sin(), 0.0);
    let mut m = Mechanism::new();
    let crank = m.body(O, DQuat::IDENTITY);
    let block = m.body(pin, DQuat::IDENTITY);
    let yoke = m.body(v(pin.x, 0.0, 0.0), DQuat::IDENTITY);
    let shaft = m.hinge(0, crank, O, Z);
    m.hinge(crank, block, pin, Z);
    m.slide(yoke, block, pin, Y);
    m.slide(0, yoke, v(pin.x, 0.0, 0.0), X);
    assert_eq!(m.count(), (planar(3, 4), 3));
    let drive = m.drive(shaft, Coordinate::Angle);
    let mut motion = m.moving();
    for k in 1..=24 {
        let angle = start + TAU * f64::from(k) / 12.0;
        assert!(motion.drive_to(&[(drive, angle - start)]).reached, "{k}");
        let off = motion.poses().0[3].x - angle.cos();
        assert!(off.abs() < 1e-9, "{k}: {off}");
    }
}

/// The six-bars of Watt (the two ternary links next to each other) and of
/// Stephenson (apart): one freedom each, three equations again for each loop. They go
/// as far as they go, and back to where they were.
#[test]
fn six_bars_go_and_come_back() {
    let points = [
        v(0.0, 0.0, 0.0),
        v(0.8, 1.2, 0.0),
        v(3.0, 2.0, 0.0),
        v(4.0, 0.0, 0.0),
        v(2.2, 3.4, 0.0),
        v(4.4, 3.8, 0.0),
        v(5.3, 1.6, 0.0),
    ];
    let [a, b, c, d, e, f, g] = points;
    for watt in [true, false] {
        let mut m = Mechanism::new();
        let bodies: Vec<usize> = (0..5).map(|_| m.body(O, DQuat::IDENTITY)).collect();
        let [crank, coupler, rocker, fourth, fifth] = bodies[..] else {
            unreachable!()
        };
        let shaft = m.hinge(0, crank, a, Z);
        m.hinge(crank, coupler, b, Z);
        m.hinge(coupler, rocker, c, Z);
        m.hinge(rocker, 0, d, Z);
        m.hinge(coupler, fourth, e, Z);
        m.hinge(fourth, fifth, f, Z);
        // Watt's last bar is on the rocker, Stephenson's on the ground.
        let last = if watt { rocker } else { 0 };
        m.hinge(fifth, last, g, Z);
        assert_eq!(m.count(), (planar(5, 7), 6), "{watt}");
        let drive = m.drive(shaft, Coordinate::Angle);
        let (pos, rot) = m.knocked_back(0.02);
        for (k, (p, q)) in pos.iter().zip(&rot).enumerate() {
            let off = (*p - m.pos[k]).length() + q.angle_between(m.rot[k]);
            assert!(off < 1e-8, "{watt}, {k}: {off}");
        }
        let mut motion = m.moving();
        let mut went = 0.0;
        for k in 1..=40 {
            let frame = motion.drive_to(&[(drive, 0.05 * f64::from(k))]);
            went = frame.values[0];
            if !frame.reached {
                break;
            }
        }
        assert!(went > 0.3, "{watt}: {went}");
        assert!(motion.drive_to(&[(drive, 0.0)]).reached);
        let (pos, rot) = motion.poses();
        for (k, (p, q)) in pos.iter().zip(&rot).enumerate() {
            let off = (*p - m.pos[k]).length() + q.angle_between(m.rot[k]);
            assert!(off < 1e-8, "{watt}, {k}: {off}");
        }
    }
}

/// A five-bar with two cranks has two freedoms, and with both driven its tip is where
/// the two circles about the ends of the cranks meet.
#[test]
fn a_five_bar_has_two() {
    let (crank, link, wide) = (1.5_f64, 2.5, 3.0);
    let tip = |one: f64, two: f64| {
        let (b, d) = (
            v(one.cos(), one.sin(), 0.0) * crank,
            X * wide + v(two.cos(), two.sin(), 0.0) * crank,
        );
        let half = (d - b) / 2.0;
        let up = (link * link - half.length_squared()).sqrt();
        b + half + Z.cross(half.normalize()) * up
    };
    let (one, two) = (1.2_f64, 1.9_f64);
    let c = tip(one, two);
    let (b, d) = (
        v(one.cos(), one.sin(), 0.0) * crank,
        X * wide + v(two.cos(), two.sin(), 0.0) * crank,
    );
    let mut m = Mechanism::new();
    let left = m.body(O, DQuat::from_rotation_z(one));
    let right = m.body(X * wide, DQuat::from_rotation_z(two));
    let up_left = m.body(b, DQuat::IDENTITY);
    let up_right = m.body(d, DQuat::IDENTITY);
    let first = m.hinge(0, left, O, Z);
    let second = m.hinge(0, right, X * wide, Z);
    m.hinge(left, up_left, b, Z);
    m.hinge(right, up_right, d, Z);
    m.hinge(up_left, up_right, c, Z);
    assert_eq!(m.count(), (planar(4, 5), 3));
    let drives = [
        m.drive(first, Coordinate::Angle),
        m.drive(second, Coordinate::Angle),
    ];
    assert_eq!(m.count(), (0, 3));
    let mut motion = m.moving();
    for k in 1..=20 {
        let (to_one, to_two) = (one + 0.03 * f64::from(k), two - 0.02 * f64::from(k));
        let frame = motion.drive_to(&[(drives[0], to_one - one), (drives[1], to_two - two)]);
        assert!(frame.reached, "{k}");
        let (pos, rot) = motion.poses();
        let at = pos[3] + rot[3] * (c - b);
        assert!((at - tip(to_one, to_two)).length() < 1e-9, "{k}");
    }
}

/// The boom of a digger, lifted by a cylinder between the ground and the boom; the
/// stroke of the cylinder has its ends.
#[test]
fn a_cylinder_lifts_a_boom() {
    let (q, on_boom) = (v(1.0, -0.5, 0.0), 2.0);
    let angle_at = |long: f64| {
        let (r, psi) = (q.length(), turned_to(q));
        psi + ((on_boom * on_boom + r * r - long * long) / (2.0 * on_boom * r)).acos()
    };
    let start = 0.6_f64;
    let p = v(start.cos(), start.sin(), 0.0) * on_boom;
    let along = (p - q).normalize();
    let mut m = Mechanism::new();
    let boom = m.body(O, DQuat::from_rotation_z(start));
    let barrel = m.body(q, DQuat::IDENTITY);
    let rod = m.body(p, DQuat::IDENTITY);
    m.hinge(0, boom, O, Z);
    m.hinge(0, barrel, q, Z);
    let piston = m.slide(barrel, rod, q, along);
    m.hinge(rod, boom, p, Z);
    assert_eq!(m.count(), (planar(3, 4), 3));
    let stroke = Constraint::limit(piston, Coordinate::Z, -0.7, 0.8);
    m.s.add_constraint(stroke);
    let drive = m.drive(piston, Coordinate::Z);
    let long = (p - q).length();
    let mut motion = m.moving();
    for (to, end) in [(0.5, 0.5), (2.0, 0.8), (-0.6, -0.6), (-3.0, -0.7)] {
        let frame = motion.drive_to(&[(drive, to)]);
        assert_eq!(frame.reached, to == end);
        assert!((frame.values[0] - end).abs() < 1e-6, "{to}: {frame:?}");
        let off = turned(motion.poses().1[1]) - angle_at(long + frame.values[0]);
        assert!(off.abs() < 1e-6, "{to}: {off}");
    }
}

/// A Hooke joint between two shafts at an angle: one freedom, three equations again,
/// and the output turns as `tan θ₂ = cos β tan θ₁`.
#[test]
fn a_hooke_joint_turns_unevenly() {
    let beta = 0.5_f64;
    let axis = v(beta.cos(), beta.sin(), 0.0);
    let mut m = Mechanism::new();
    let input = m.body(O, DQuat::IDENTITY);
    let output = m.body(O, DQuat::IDENTITY);
    let first = m.hinge(0, input, O, X);
    let second = m.hinge(0, output, O, axis);
    // The arms of the cross, at right angles: one across the input shaft (Z of the
    // frame), the other across the output shaft (X).
    m.join(
        input,
        output,
        Frame::from_axes(O, Z, axis.cross(Z)),
        Joint::Universal,
    );
    assert_eq!(m.count(), (1, 3));
    let drive = m.drive(first, Coordinate::Angle);
    let mut motion = m.moving();
    for k in 1..=72 {
        let angle = TAU * f64::from(k) / 36.0;
        assert!(motion.drive_to(&[(drive, angle)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        let out = m.coordinate(second, Coordinate::Angle, &pos, &rot);
        let want = (beta.cos() * angle.sin()).atan2(angle.cos());
        assert!(apart(out, want).abs() < 1e-9, "{k}: {out} for {want}");
    }
}

/// Two Hooke joints with the yokes of the shaft between them in one plane, and the
/// two outer shafts parallel: the output turns as the input does.
#[test]
fn a_double_cardan_turns_evenly() {
    let beta = 0.4_f64;
    let axis = v(beta.cos(), beta.sin(), 0.0);
    let far = axis * 3.0;
    let arm = axis.cross(Z);
    let mut m = Mechanism::new();
    let input = m.body(O, DQuat::IDENTITY);
    let middle = m.body(O, DQuat::IDENTITY);
    let output = m.body(far, DQuat::IDENTITY);
    let first = m.hinge(0, input, O, X);
    m.hinge(0, middle, O, axis);
    let last = m.hinge(0, output, far, X);
    // The arms of the shaft between are both across it and Z, in one plane.
    m.join(input, middle, Frame::from_axes(O, Z, arm), Joint::Universal);
    m.join(
        middle,
        output,
        Frame::from_axes(far, arm, Z),
        Joint::Universal,
    );
    assert_eq!(m.count(), (1, 6));
    let drive = m.drive(first, Coordinate::Angle);
    let mut motion = m.moving();
    for k in 1..=36 {
        let angle = TAU * f64::from(k) / 18.0;
        assert!(motion.drive_to(&[(drive, angle)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        let out = m.coordinate(last, Coordinate::Angle, &pos, &rot);
        assert!(apart(out, angle).abs() < 1e-9, "{k}: {out}");
    }
}

/// The link of a Denavit–Hartenberg chain: a turn about Z, so far along X, and a
/// twist about it.
fn link(turn: f64, long: f64, twist: f64) -> DAffine3 {
    DAffine3::from_rotation_z(turn)
        * DAffine3::from_translation(X * long)
        * DAffine3::from_rotation_x(twist)
}

fn pose(t: DAffine3) -> (DVec3, DQuat) {
    (t.translation, DQuat::from_mat3(&t.matrix3).normalize())
}

fn frame(t: DAffine3) -> Frame {
    let (at, turned) = pose(t);
    Frame::new(at, turned)
}

/// Bennett's linkage: four hinges in space, which the count says cannot move at all,
/// and it moves, by `tan(θ₁/2) tan(θ₂/2) = sin((β+α)/2) / sin((β−α)/2)`.
#[test]
fn bennetts_linkage_moves_against_the_count() {
    let (a, alpha, beta) = (1.0_f64, 0.6_f64, 1.1_f64);
    let b = a * beta.sin() / alpha.sin();
    let k = ((beta + alpha) / 2.0).sin() / ((beta - alpha) / 2.0).sin();
    let second = |first: f64| 2.0 * (k / (first / 2.0).tan()).atan();
    let start = 1.0;
    let turns = [start, second(start), -start];
    let mut m = Mechanism::new();
    let mut at = DAffine3::IDENTITY;
    let mut hinges = Vec::new();
    let mut body = 0;
    for (&turn, (long, twist)) in turns.iter().zip([(a, alpha), (b, beta), (a, alpha)]) {
        // The next body turns about the hinge at `at`, as far as `turn`.
        let next = at * DAffine3::from_rotation_z(turn);
        let (p, q) = pose(next);
        let made = m.body(p, q);
        let hinge = Constraint::joint(
            body,
            frame(pose_in(&m, body, at)),
            made,
            Frame::new(O, DQuat::IDENTITY),
            Joint::Revolute,
        );
        hinges.push(m.s.add_constraint(hinge));
        at = next * DAffine3::from_translation(X * long) * DAffine3::from_rotation_x(twist);
        body = made;
    }
    // The last hinge closes the loop on the ground where the first link began.
    let closing = DAffine3::from_translation(X * b) * DAffine3::from_rotation_x(beta);
    let hinge = Constraint::joint(
        body,
        frame(pose_in(&m, body, at)),
        0,
        frame(closing.inverse()),
        Joint::Revolute,
    );
    m.s.add_constraint(hinge);
    let closed = link(start, a, alpha) * link(turns[1], b, beta) * link(-start, a, alpha);
    let closed = closed * link(-turns[1], b, beta);
    assert!((closed.matrix3 - DMat3::IDENTITY).abs_diff_eq(DMat3::ZERO, 1e-12));
    assert!(closed.translation.length() < 1e-12);

    assert_eq!(m.count(), (1, 3));
    let drive = m.drive(hinges[0], Coordinate::Angle);
    let mut motion = m.moving();
    for k in 1..=24 {
        let first = start + 2.5 * f64::from(k) / 24.0;
        assert!(motion.drive_to(&[(drive, first)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        let is = m.coordinate(hinges[1], Coordinate::Angle, &pos, &rot);
        assert!(apart(is, second(first)).abs() < 1e-8, "{k}: {is}");
        let third = m.coordinate(hinges[2], Coordinate::Angle, &pos, &rot);
        assert!(apart(third, -first).abs() < 1e-8, "{k}: {third}");
    }
}

/// Where `at`, a frame in the world, is on `body` as it stands.
fn pose_in(m: &Mechanism, body: usize, at: DAffine3) -> DAffine3 {
    let of = DAffine3::from_rotation_translation(m.rot[body], m.pos[body]);
    of.inverse() * at
}

/// Sarrus' linkage: two legs of three hinges each, the hinges of one leg across those
/// of the other. The count says it cannot move; its top goes straight up and down.
#[test]
fn sarrus_linkage_goes_straight() {
    let (long, high) = (1.0_f64, 1.2_f64);
    let out = (long * long - high * high / 4.0).sqrt();
    let mut m = Mechanism::new();
    let top = m.body(Z * high, DQuat::IDENTITY);
    let mut legs = Vec::new();
    // One leg out along -Y with its hinges along X, the other out along +X with its
    // hinges along Y.
    for (foot, outward, axis) in [(-Y, -Y, X), (X, X, Y)] {
        let knee = foot + outward * out + Z * high / 2.0;
        let lower = m.body(foot, DQuat::IDENTITY);
        let upper = m.body(knee, DQuat::IDENTITY);
        legs.push(m.hinge(0, lower, foot, axis));
        m.hinge(lower, upper, knee, axis);
        m.hinge(upper, top, foot + Z * high, axis);
    }
    assert_eq!(m.count(), (1, 1));
    let drive = m.drive(legs[0], Coordinate::Angle);
    let lean = m.coordinate(legs[0], Coordinate::Angle, &m.pos, &m.rot);
    let mut motion = m.moving();
    for k in 1..=10 {
        let to = lean + 0.05 * f64::from(k);
        assert!(motion.drive_to(&[(drive, to)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        assert!(rot[1].angle_between(DQuat::IDENTITY) < 1e-9);
        assert!(pos[1].truncate().length() < 1e-9, "{k}: {}", pos[1]);
        assert!((pos[1].z - high).abs() > 1e-3, "{k}");
    }
}

/// A crank and a rocker in space with a rod between two balls (RSSR): the crank
/// about Z, the rocker about X three away, the rod as long as they are apart. One
/// freedom, and the rod turns about itself as it will, one more. The rocker is at
/// `sin φ = 1.5 sin ψ / (sin ψ − 3)` with the crank at ψ.
#[test]
fn a_crank_and_rocker_in_space() {
    let rocker_at = |crank: f64| (1.5 * crank.sin() / (crank.sin() - 3.0)).asin();
    let mut m = Mechanism::new();
    let crank = m.body(O, DQuat::IDENTITY);
    let rod = m.body(X, DQuat::IDENTITY);
    let rocker = m.body(Y * 3.0, DQuat::IDENTITY);
    let shaft = m.hinge(0, crank, O, Z);
    m.join(crank, rod, Frame::new(X, DQuat::IDENTITY), Joint::Ball);
    m.join(
        rod,
        rocker,
        Frame::new(v(0.0, 3.0, 2.0), DQuat::IDENTITY),
        Joint::Ball,
    );
    m.hinge(rocker, 0, Y * 3.0, X);
    assert_eq!(m.count(), (2, 0));
    let drive = m.drive(shaft, Coordinate::Angle);
    assert_eq!(m.count(), (1, 0));
    m.knocked_back(0.02);
    let mut motion = m.moving();
    for k in (1..=48).chain((0..48).rev()) {
        let angle = TAU * f64::from(k) / 24.0;
        assert!(motion.drive_to(&[(drive, angle)]).reached, "{k}");
        let q = motion.poses().1[3];
        let is = 2.0 * q.x.atan2(q.w);
        assert!(apart(is, rocker_at(angle)).abs() < 1e-9, "{k}: {is}");
    }
}

/// A Stewart platform: six legs, each a universal joint on the ground, a slide and a
/// ball under the platform. Six freedoms; driven by its legs, none, and the platform
/// goes where the lengths of the legs put it.
#[test]
fn a_stewart_platform_goes_where_its_legs_put_it() {
    let around = |radius: f64, at: f64, z: f64| v(at.cos() * radius, at.sin() * radius, z);
    let side = 0.25;
    let feet: Vec<DVec3> = (0..6)
        .map(|k| {
            around(
                2.0,
                TAU / 3.0 * f64::from(k / 2) + if k % 2 == 0 { -side } else { side },
                0.0,
            )
        })
        .collect();
    let height = 2.0;
    let under: Vec<DVec3> = (0..6)
        .map(|k| {
            let at = TAU / 3.0 * f64::from((k + 1) % 6 / 2) + PI / 3.0;
            around(
                1.0,
                at + if k % 2 == 0 { side } else { -side } - PI / 3.0,
                0.0,
            )
        })
        .collect();
    let mut m = Mechanism::new();
    let platform = m.body(Z * height, DQuat::IDENTITY);
    let mut slides = Vec::new();
    for (foot, under) in feet.iter().zip(&under) {
        let head = Z * height + *under;
        let along = (head - *foot).normalize();
        let across = along.cross(Z).normalize();
        let lower = m.body(*foot, DQuat::IDENTITY);
        let upper = m.body(head, DQuat::IDENTITY);
        let cross = Frame::from_axes(*foot, across, along);
        let arm = Frame::from_axes(*foot, along, across.cross(along));
        let on = |body: usize, f: Frame| Frame::new(f.origin - m.pos[body], f.rotation);
        let universal = Constraint::joint(0, on(0, cross), lower, on(lower, arm), Joint::Universal);
        m.s.add_constraint(universal);
        slides.push(m.slide(lower, upper, (*foot + head) / 2.0, along));
        m.join(
            upper,
            platform,
            Frame::new(head, DQuat::IDENTITY),
            Joint::Ball,
        );
    }
    assert_eq!(m.count(), (6, 0));
    let drives: Vec<usize> = slides.iter().map(|&s| m.drive(s, Coordinate::Z)).collect();
    assert_eq!(m.count(), (0, 0));
    m.knocked_back(0.02);
    let mut motion = m.moving();
    for (slide, turn) in [
        (v(0.1, -0.2, 0.15), v(0.1, 0.2, -0.15)),
        (v(-0.3, 0.1, -0.4), v(-0.2, 0.0, 0.3)),
        (O, O),
    ] {
        let turn = DQuat::from_scaled_axis(turn);
        let to: Vec<(usize, f64)> = (0..6)
            .map(|k| {
                let head = Z * height + slide + turn * under[k];
                let was = (Z * height + under[k] - feet[k]).length();
                (drives[k], (head - feet[k]).length() - was)
            })
            .collect();
        assert!(motion.drive_to(&to).reached);
        let (pos, rot) = motion.poses();
        assert!(
            (pos[1] - (Z * height + slide)).length() < 1e-9,
            "{}",
            pos[1]
        );
        assert!(rot[1].angle_between(turn) < 1e-9);
    }
}

/// A planetary train: the sun and the ring on the shaft of the carrier, three planets
/// on the carrier between them. Two freedoms; the planets beyond the first say again
/// what it does. The ring turns as Willis has it: `(θr − θc) / (θs − θc) = −Zs / Zr`.
#[test]
fn a_planetary_train_turns_as_willis_has_it() {
    let (sun, planet, ring) = (20_u32, 16, 52);
    let module = 0.1;
    let mut m = Mechanism::new();
    let s = m.body(O, DQuat::IDENTITY);
    let r = m.body(O, DQuat::IDENTITY);
    let carrier = m.body(O, DQuat::IDENTITY);
    let sun_shaft = m.hinge(0, s, O, Z);
    let ring_shaft = m.hinge(0, r, O, Z);
    let carrier_shaft = m.hinge(0, carrier, O, Z);
    // Gears go by the turns of their joints against the carrier.
    let sun_on = m.hinge(carrier, s, O, Z);
    let ring_on = m.hinge(carrier, r, O, Z);
    let centre = module * f64::from(sun + planet) / 2.0;
    for k in 0..3 {
        let at = DQuat::from_rotation_z(TAU / 3.0 * f64::from(k)) * X * centre;
        let p = m.body(at, DQuat::IDENTITY);
        let on = m.hinge(carrier, p, at, Z);
        m.add(ConstraintKind::Gear {
            joint1: sun_on,
            joint2: on,
            teeth: [sun, planet],
            internal: false,
            phase: 0.0,
        });
        m.add(ConstraintKind::Gear {
            joint1: on,
            joint2: ring_on,
            teeth: [planet, ring],
            internal: true,
            phase: 0.0,
        });
    }
    // Eight hinges and six gears on six bodies: 46 equations for two freedoms.
    assert_eq!(m.count(), (2, 46 - 34));
    let drives = [
        m.drive(sun_shaft, Coordinate::Angle),
        m.drive(carrier_shaft, Coordinate::Angle),
    ];
    assert_eq!(m.count(), (0, 48 - 36));
    let willis = |sun_turn: f64, carrier_turn: f64| {
        carrier_turn - (sun_turn - carrier_turn) * f64::from(sun) / f64::from(ring)
    };
    let mut motion = m.moving();
    for (to_sun, to_carrier) in [(1.0, 0.0), (10.0, 3.0), (-4.0, 6.0), (0.0, 0.0)] {
        let frame = motion.drive_to(&[(drives[0], to_sun), (drives[1], to_carrier)]);
        assert!(frame.reached, "{frame:?}");
        let (pos, rot) = motion.poses();
        let is = m.coordinate(ring_shaft, Coordinate::Angle, &pos, &rot);
        let off = apart(is, willis(to_sun, to_carrier));
        assert!(off.abs() < 1e-8, "{to_sun}, {to_carrier}: {off}");
    }
}

/// A pinion and a rack: the rack goes so far for a turn, either way, however far.
#[test]
fn a_rack_goes_with_its_pinion() {
    let travel = 0.6;
    let mut m = Mechanism::new();
    let pinion = m.body(O, DQuat::IDENTITY);
    let rack = m.body(Y, DQuat::IDENTITY);
    let shaft = m.hinge(0, pinion, O, Z);
    let guide = m.slide(0, rack, Y, X);
    m.s.add_constraint(Constraint::rack(shaft, guide, travel));
    assert_eq!(m.count(), (1, 0));
    let drive = m.drive(shaft, Coordinate::Angle);
    let mut motion = m.moving();
    for to in [1.0, 20.0, -5.0] {
        assert!(motion.drive_to(&[(drive, to)]).reached);
        let off = motion.poses().0[2].x - travel * to / TAU;
        assert!(off.abs() < 1e-9, "{to}: {off}");
    }
}

/// What cannot be put together is a conflict, and only that: a four-bar whose links
/// are too short to close, and planets one of which is half a tooth out with the
/// others.
#[test]
fn what_cannot_be_put_together_is_a_conflict() {
    let solve = |m: &Mechanism| {
        let keep = gcs::rigid3d::PoseSolveOptions {
            on_failure: gcs::FailurePolicy::KeepLast,
            ..Default::default()
        };
        let r = ConstraintSolver::with_options(keep).solve_from(&m.s, m.pos.clone(), m.rot.clone());
        assert!(!r.converged);
        diagnose_assembly(&m.s, &r.positions, &r.rotations)
    };

    let mut m = Mechanism::new();
    let crank = m.body(O, DQuat::IDENTITY);
    let link = m.body(X, DQuat::IDENTITY);
    let arm = m.body(X * 4.0, DQuat::IDENTITY);
    m.hinge(0, crank, O, Z);
    m.hinge(crank, link, X, Z);
    m.hinge(link, arm, X * 2.5, Z);
    let last = m.hinge(arm, 0, X * 4.0, Z);
    // The rocker is made far shorter than the gap it has to close.
    let ConstraintKind::Joint { frame1, .. } = &mut m.s.constraints[last].kind else {
        unreachable!()
    };
    frame1.origin = X * 0.5;
    let d = solve(&m);
    assert!(!d.conflicting.is_empty(), "{d:?}");

    let (sun, planet, ring) = (20_u32, 16, 52);
    let mut m = Mechanism::new();
    let s = m.body(O, DQuat::IDENTITY);
    let r = m.body(O, DQuat::IDENTITY);
    let carrier = m.body(O, DQuat::IDENTITY);
    m.hinge(0, s, O, Z);
    m.hinge(0, r, O, Z);
    m.hinge(0, carrier, O, Z);
    let sun_on = m.hinge(carrier, s, O, Z);
    let ring_on = m.hinge(carrier, r, O, Z);
    for k in 0..3 {
        let at = DQuat::from_rotation_z(TAU / 3.0 * f64::from(k)) * X * 1.8;
        let p = m.body(at, DQuat::IDENTITY);
        let on = m.hinge(carrier, p, at, Z);
        let half = if k == 2 { PI / f64::from(ring) } else { 0.0 };
        m.add(ConstraintKind::Gear {
            joint1: sun_on,
            joint2: on,
            teeth: [sun, planet],
            internal: false,
            phase: 0.0,
        });
        m.add(ConstraintKind::Gear {
            joint1: on,
            joint2: ring_on,
            teeth: [planet, ring],
            internal: true,
            phase: half,
        });
    }
    let d = solve(&m);
    assert!(!d.conflicting.is_empty(), "{d:?}");
}

/// A belt round two pulleys turns the second as many times further as the
/// first is the larger, the same way (C-18): a coupling of their hinges.
#[test]
fn a_belt_turns_the_second_pulley_the_same_way() {
    let (d1, d2) = (3.0_f64, 1.2_f64);
    let mut m = Mechanism::new();
    let a = m.body(O, DQuat::IDENTITY);
    let b = m.body(X * 5.0, DQuat::IDENTITY);
    let first = m.hinge(0, a, O, Z);
    let second = m.hinge(0, b, X * 5.0, Z);
    let belt = m.add(ConstraintKind::Coupling {
        joint1: first,
        coordinate1: Coordinate::Angle,
        joint2: second,
        coordinate2: Coordinate::Angle,
        ratio: d1 / d2,
        offset: 0.0,
    });
    assert_eq!(m.count(), (1, 0));
    assert!(m.s.measure(belt, &m.pos, &m.rot).unwrap().abs() < 1e-12);
    let drive = m.drive(first, Coordinate::Angle);
    m.knocked_back(0.02);
    let mut motion = m.moving();
    for k in 1..=24 {
        let angle = TAU * f64::from(k) / 12.0;
        assert!(motion.drive_to(&[(drive, angle)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        let off = apart(
            m.coordinate(second, Coordinate::Angle, &pos, &rot),
            angle * d1 / d2,
        );
        assert!(off.abs() < 1e-9, "{k}: {off}");
    }
}

/// A linear coupler takes one slide half as far as the other, from an offset;
/// a lead screw takes its nut its lead a turn, turn after turn (C-18).
#[test]
fn a_coupler_and_a_lead_screw_go_by_their_ratios() {
    let mut m = Mechanism::new();
    let a = m.body(O, DQuat::IDENTITY);
    let b = m.body(Y * 2.0, DQuat::IDENTITY);
    let one = m.slide(0, a, O, X);
    let two = m.slide(0, b, Y * 2.0, X);
    let offset = 0.25;
    m.add(ConstraintKind::Coupling {
        joint1: one,
        coordinate1: Coordinate::Z,
        joint2: two,
        coordinate2: Coordinate::Z,
        ratio: 0.5,
        offset,
    });
    let drive = m.drive(one, Coordinate::Z);
    // Coupled where the second is not yet: the solve takes it there.
    let r = ConstraintSolver::new().solve_from(&m.s, m.pos.clone(), m.rot.clone());
    assert!(r.converged, "{r:?}");
    let travel = m.coordinate(two, Coordinate::Z, &r.positions, &r.rotations);
    assert!((travel - offset).abs() < 1e-9, "{travel}");
    let mut motion = Motion::new(&m.s, r.positions, r.rotations);
    for s in [0.5, 1.5, -2.0] {
        assert!(motion.drive_to(&[(drive, s)]).reached);
        let (pos, rot) = motion.poses();
        let off = m.coordinate(two, Coordinate::Z, &pos, &rot) - (0.5 * s + offset);
        assert!(off.abs() < 1e-9, "{s}: {off}");
    }

    let lead = 0.2_f64;
    let mut m = Mechanism::new();
    let screw = m.body(O, DQuat::IDENTITY);
    let nut = m.body(O, DQuat::IDENTITY);
    let turn = m.hinge(0, screw, O, Z);
    let slide = m.slide(0, nut, O, Z);
    m.add(ConstraintKind::Coupling {
        joint1: turn,
        coordinate1: Coordinate::Angle,
        joint2: slide,
        coordinate2: Coordinate::Z,
        ratio: lead / TAU,
        offset: 0.0,
    });
    assert_eq!(m.count(), (1, 0));
    let drive = m.drive(turn, Coordinate::Angle);
    let mut motion = m.moving();
    for k in 1..=30 {
        let angle = TAU * f64::from(k) / 10.0;
        assert!(motion.drive_to(&[(drive, angle)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        let off = m.coordinate(slide, Coordinate::Z, &pos, &rot) - lead * angle / TAU;
        assert!(off.abs() < 1e-9, "{k}: {off}");
    }
}

/// A rod laid across another, on a slide that lets it down onto it, rests the
/// sum of their radii above its axis, whatever the angle it crosses at; given
/// a gap, that much more (C-18).
#[test]
fn a_rod_laid_across_another_rests_on_it() {
    use gcs::rigid3d::{Face, Relation};
    let (r1, r2) = (0.4, 0.25);
    for crossing in [0.3_f64, 1.2, 2.5] {
        let mut m = Mechanism::new();
        let rod = m.body(v(0.3, -0.2, 2.0), DQuat::from_rotation_z(crossing));
        let slide = m.slide(0, rod, v(0.3, -0.2, 2.0), Z);
        let lower = Face::Cylinder {
            origin: O,
            axis: X,
            radius: r1,
        };
        let upper = Face::Cylinder {
            origin: O,
            axis: X,
            radius: r2,
        };
        let gap = 0.1;
        let rests = m.add(ConstraintKind::Mate {
            body1: 0,
            face1: lower,
            body2: rod,
            face2: upper,
            relation: Relation::Across { gap },
            flipped: false,
        });
        let r = ConstraintSolver::new().solve_from(&m.s, m.pos.clone(), m.rot.clone());
        assert!(r.converged, "{r:?}");
        let height = r.positions[rod].z;
        assert!(
            (height - (r1 + r2 + gap)).abs() < 1e-9,
            "{crossing}: {height}"
        );
        let d = diagnose_assembly(&m.s, &r.positions, &r.rotations);
        assert_eq!(d.dof, 0, "{d:?}");
        let measured = m.s.measure(rests, &r.positions, &r.rotations).unwrap();
        assert!((measured - gap).abs() < 1e-9);
        let _ = slide;
    }
}

/// A disc cam: a circle off the shaft, turning; a roller on a slide across
/// the shaft rides on it where the formula has it, and a knife edge rides an
/// elliptical one so (C-18).
#[test]
fn a_cam_lifts_its_follower_as_the_formula_says() {
    let (e, big, roller) = (0.4_f64, 1.5_f64, 0.3_f64);
    let lift = |angle: f64| {
        let reach = big + roller;
        e * angle.sin() + (reach * reach - (e * angle.cos()).powi(2)).sqrt()
    };
    let mut sk = gcs::Sketch::new();
    let circle = sk.add_circle(e, 0.0, big);
    let ellipse = sk.add_ellipse((0.0, 0.0), (1.6, 0.0), 0.9);
    let ellipse_at = |angle: f64| {
        let (a, b) = (1.6_f64, 0.9_f64);
        1.0 / ((angle.sin() / a).powi(2) + (angle.cos() / b).powi(2)).sqrt()
    };
    for (profile, radius, at) in [
        (
            sk.curve(circle).unwrap(),
            roller,
            &lift as &dyn Fn(f64) -> f64,
        ),
        (sk.curve(ellipse).unwrap(), 0.0, &ellipse_at),
    ] {
        let mut m = Mechanism::new();
        let cam = m.body(O, DQuat::IDENTITY);
        let follower = m.body(Y * at(0.0), DQuat::IDENTITY);
        let shaft = m.hinge(0, cam, O, Z);
        let guide = m.slide(0, follower, Y * at(0.0), Y);
        let curve = m.s.add_profile(profile);
        let frame = Frame::new(O, DQuat::IDENTITY);
        m.add(ConstraintKind::Cam {
            body1: cam,
            frame,
            profile: curve,
            body2: follower,
            point: O,
            radius,
        });
        assert_eq!(m.count(), (1, 0));
        let drive = m.drive(shaft, Coordinate::Angle);
        m.knocked_back(0.01);
        let mut motion = m.moving();
        for k in 1..=36 {
            let angle = TAU * f64::from(k) / 18.0;
            assert!(motion.drive_to(&[(drive, angle)]).reached, "{k}");
            let (pos, rot) = motion.poses();
            let off = m.coordinate(guide, Coordinate::Z, &pos, &rot) - (at(angle) - at(0.0));
            assert!(off.abs() < 1e-9, "{radius} {k}: {off}");
        }
    }
}

/// A rocker whose pin runs in a circular slot on a carriage: as the carriage
/// slides, the rocker swings where the triangle of its arm, the slot's radius
/// and the distance to the slot's centre has it (C-18). The hinges keep the pin
/// in the slot's plane, so of the path's two equations that one says again what
/// they do.
#[test]
fn a_pin_runs_in_a_slot_on_a_moving_carriage() {
    let (arm, slot, from) = (2.0_f64, 1.5_f64, 3.0_f64);
    let swing = |c: f64| ((arm * arm + c * c - slot * slot) / (2.0 * arm * c)).acos();
    let mut m = Mechanism::new();
    let rocker = m.body(O, DQuat::from_rotation_z(swing(from)));
    let carriage = m.body(X * from, DQuat::IDENTITY);
    let pivot = m.hinge(0, rocker, O, Z);
    let rail = m.slide(0, carriage, X * from, X);
    let mut sk = gcs::Sketch::new();
    let circle = sk.add_circle(0.0, 0.0, slot);
    let curve = m.s.add_profile(sk.curve(circle).unwrap());
    m.add(ConstraintKind::Path {
        body1: carriage,
        frame: Frame::new(O, DQuat::IDENTITY),
        profile: curve,
        body2: rocker,
        point: X * arm,
    });
    assert_eq!(m.count(), (1, 1));
    let drive = m.drive(rail, Coordinate::Z);
    m.knocked_back(0.01);
    let mut motion = m.moving();
    // (At 3.5 the arm and the slot's radius are in a line: the end.)
    for k in 1..=9 {
        let c = from + 0.05 * f64::from(k);
        assert!(motion.drive_to(&[(drive, c - from)]).reached, "{k}");
        let (pos, rot) = motion.poses();
        let off = apart(
            m.coordinate(pivot, Coordinate::Angle, &pos, &rot),
            swing(c) - swing(from),
        );
        assert!(off.abs() < 1e-9, "{k}: {off}");
    }
}
