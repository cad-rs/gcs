//! Assemblies on the move (P7.5): driven, and dragged by their parts.
//!
//! Where a mechanism has to be is known by its own formulas, and which of its
//! ways of being put together it is in by how it was when it started.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use gcs::rigid3d::{
    Constraint, ConstraintSystem, Coordinate, Cursor, Face, Frame, Grip, Joint, Motion, Relation,
};
use gcs::SolveStatus;
use glam::{DQuat, DVec3};

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;
const Y: DVec3 = DVec3::Y;
const Z: DVec3 = DVec3::Z;

fn at(origin: DVec3) -> Frame {
    Frame::new(origin, DQuat::IDENTITY)
}

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

/// How far a body is turned about Z.
fn turned(q: DQuat) -> f64 {
    let x = q * X;
    x.y.atan2(x.x)
}

/// An angle less another, the short way.
fn apart(a: f64, b: f64) -> f64 {
    (a - b + PI).rem_euclid(TAU) - PI
}

/// An assembly and where it stands.
struct Stood {
    s: ConstraintSystem,
    pos: Vec<DVec3>,
    rot: Vec<DQuat>,
}

impl Stood {
    /// The ground and `bodies` bodies at its origin.
    fn new(bodies: usize) -> Self {
        let mut s = ConstraintSystem::with_components(1 + bodies);
        s.add_constraint(Constraint::fixed_with_orientation(0, 0, O, DQuat::IDENTITY));
        Self {
            s,
            pos: vec![O; 1 + bodies],
            rot: vec![DQuat::IDENTITY; 1 + bodies],
        }
    }

    fn hinge(&mut self, a: usize, p: DVec3, b: usize, q: DVec3) -> usize {
        let hinge = Constraint::joint(1, a, at(p), b, at(q), Joint::Revolute);
        self.s.add_constraint(hinge)
    }

    fn drive(&mut self, joint: usize, coordinate: Coordinate, value: f64) -> usize {
        let drive = Constraint::drive(2, joint, coordinate, value);
        self.s.add_constraint(drive)
    }

    fn moving(&self) -> Motion {
        Motion::new(&self.s, self.pos.clone(), self.rot.clone())
    }
}

/// A linkage of four bars in the plane: the ground, a crank, a coupler and a rocker,
/// so long each, with the crank at `angle`, and which side the elbow is on.
struct FourBar {
    of: Stood,
    crank: usize,
    long: [f64; 4],
}

/// Where the crank, the coupler and the rocker are turned to with the crank at `angle`.
fn four_bar_at([ground, crank, coupler, rocker]: [f64; 4], angle: f64, side: f64) -> [f64; 3] {
    let tip = v(angle.cos(), angle.sin(), 0.0) * crank;
    let far = X * ground;
    let along = far - tip;
    let d = along.length();
    let x = (d * d + coupler * coupler - rocker * rocker) / (2.0 * d);
    let y = side * (coupler * coupler - x * x).max(0.0).sqrt();
    let elbow = tip + (along * x + Z.cross(along) * y) / d;
    let way = |v: DVec3| v.y.atan2(v.x);
    [angle, way(elbow - tip), way(elbow - far)]
}

impl FourBar {
    /// With `copies` of the coupler and the rocker on the one crank.
    fn new(long: [f64; 4], angle: f64, copies: usize) -> Self {
        let [ground, crank, coupler, rocker] = long;
        let mut of = Stood::new(1 + 2 * copies);
        let turns = four_bar_at(long, angle, 1.0);
        let shaft = of.hinge(0, O, 1, O);
        of.rot[1] = DQuat::from_rotation_z(angle);
        for k in 0..copies {
            let (b, c) = (2 + 2 * k, 3 + 2 * k);
            of.hinge(1, X * crank, b, O);
            of.hinge(b, X * coupler, c, X * rocker);
            of.hinge(0, X * ground, c, O);
            of.pos[b] = of.rot[1] * X * crank;
            of.pos[c] = X * ground;
            of.rot[b] = DQuat::from_rotation_z(turns[1]);
            of.rot[c] = DQuat::from_rotation_z(turns[2]);
        }
        Self {
            of,
            crank: shaft,
            long,
        }
    }

    /// How far it is from where it is with the crank at `angle`, put together as it
    /// was first.
    fn off(&self, motion: &Motion, angle: f64) -> f64 {
        let (_, rot) = motion.poses();
        let want = four_bar_at(self.long, angle, 1.0);
        let off = |(body, q): (usize, &DQuat)| match body {
            0 => 0.0,
            1 => apart(turned(*q), want[0]).abs(),
            _ => apart(turned(*q), want[1 + body % 2]).abs(),
        };
        rot.iter().enumerate().map(off).fold(0.0, f64::max)
    }
}

/// A crank goes round as often as it is told to, and what hangs on it is where its
/// formula has it, in however many steps.
#[test]
fn a_crank_is_driven_round_and_round() {
    for steps in [1, 3, 8, 36, 360] {
        let mut bars = FourBar::new([4.0, 1.0, 3.5, 2.0], 0.9, 1);
        let drive = bars.of.drive(bars.crank, Coordinate::Angle, 0.9);
        let mut motion = bars.of.moving();
        for k in 1..=2 * steps {
            let angle = 0.9 + TAU * k as f64 / steps as f64;
            let frame = motion.drive_to(&[(drive, angle)]);
            assert!(frame.reached, "{steps}: {frame:?}");
            assert_eq!(frame.status, SolveStatus::Converged);
            assert_eq!(frame.values, [angle]);
            assert!(frame.residual < 1e-9, "{steps}: {}", frame.residual);
            let off = bars.off(&motion, angle);
            assert!(off < 1e-8, "{steps}, at {angle}: {off}");
        }
        assert_eq!(
            motion.system().constraint_value(drive),
            Some(0.9 + 2.0 * TAU)
        );
        // And back all the way.
        assert!(motion.drive_to(&[(drive, 0.9)]).reached);
        assert!(bars.off(&motion, 0.9) < 1e-8);
    }
}

/// A linkage that all but folds flat once a turn, where another way of putting it
/// together is near, stays with its own in however long steps; and so do two of them
/// on one shaft, which would turn over together.
#[test]
fn what_all_but_folds_stays_as_it_was_put_together() {
    for gap in [1e-1, 1e-2, 1e-3, 1e-4, 1e-5] {
        for copies in [1, 2] {
            for steps in [1, 4, 8, 16, 36, 100] {
                let mut bars = FourBar::new([4.0, 1.0, 3.0 + gap, 2.0], 0.9, copies);
                let drive = bars.of.drive(bars.crank, Coordinate::Angle, 0.9);
                let mut motion = bars.of.moving();
                for k in 1..=steps {
                    let angle = 0.9 + TAU * k as f64 / steps as f64;
                    let frame = motion.drive_to(&[(drive, angle)]);
                    assert!(frame.reached, "{gap}, {copies}, {steps}: {frame:?}");
                    let off = bars.off(&motion, angle);
                    assert!(off < 1e-5, "{gap}, {copies}, {steps}, at {angle}: {off}");
                }
            }
        }
    }
}

/// A parallelogram goes through where it is flat as a parallelogram, also when that is
/// where it stops, and back.
#[test]
fn a_parallelogram_goes_straight_on_where_it_is_flat() {
    for start in [0.9, PI / 4.0] {
        for steps in [1, 4, 8, 16, 36, 360] {
            let mut bars = FourBar::new([4.0, 1.0, 4.0, 1.0], start, 1);
            let drive = bars.of.drive(bars.crank, Coordinate::Angle, start);
            let mut motion = bars.of.moving();
            let there = 1..=2 * steps;
            for k in there.clone().chain(there.rev()) {
                let angle = start + TAU * f64::from(k) / f64::from(steps);
                let frame = motion.drive_to(&[(drive, angle)]);
                assert!(frame.reached, "{start}, {steps}, {k}: {frame:?}");
                let (_, rot) = motion.poses();
                let off = apart(turned(rot[3]), angle).abs().max(turned(rot[2]).abs());
                // Flat, the bars are in line and the equations singular: a
                // residual there pins the pose to its square root only
                // (measured 7e-6 at an L2 tolerance of 1e-6, 1.4e-5 at an RMS
                // one of 1e-10).
                let flat = apart(angle, 0.0).abs().min(apart(angle, PI).abs()) < 1e-9;
                let most = if flat { 1e-4 } else { 1e-5 };
                assert!(off < most, "{start}, {steps}, {k}: {off}");
            }
        }
    }
}

/// What goes no further stops there, to within what it says, and says so again as
/// often as it is asked; and it goes back the way it came.
#[test]
fn it_says_how_far_it_goes() {
    // The crank is stopped by the other two pulled straight.
    let long = [4.0_f64, 3.0, 2.0, 2.5];
    let [g, a, b, c] = long;
    let end = ((a * a + g * g - (b + c) * (b + c)) / (2.0 * a * g)).acos();
    for steps in [1, 8, 100] {
        let mut bars = FourBar::new(long, 0.9, 1);
        let drive = bars.of.drive(bars.crank, Coordinate::Angle, 0.9);
        let mut motion = bars.of.moving();
        let angle = |k: i32| 0.9 + 2.0 * f64::from(k) / f64::from(steps);
        let mut frames = (1..=steps).map(|k| (angle(k), motion.drive_to(&[(drive, angle(k))])));
        let (asked, stopped) = frames.find(|(_, frame)| !frame.reached).unwrap();
        drop(frames);
        assert!(asked > end);
        let short = end - stopped.values[0];
        assert!((-1e-9..1e-6).contains(&short), "{steps}: {short}");
        assert_ne!(stopped.status, SolveStatus::Converged);
        assert!(stopped.residual < 1e-9);
        assert_eq!(
            motion.system().constraint_value(drive),
            Some(stopped.values[0])
        );
        for _ in 0..3 {
            let again = motion.drive_to(&[(drive, 2.9)]);
            let short = end - again.values[0];
            assert!(!again.reached && (-1e-9..1e-6).contains(&short), "{short}");
            assert!(again.iterations < 200, "{}", again.iterations);
        }
        assert!(motion.drive_to(&[(drive, 0.7)]).reached);
        let off = bars.off(&motion, 0.7);
        assert!(off < 1e-8, "{steps}: {off}");
    }
}

/// A limit stops what is driven, its own joint or another's.
#[test]
fn a_limit_stops_a_drive() {
    let mut arm = Stood::new(1);
    let hinge = arm.hinge(0, O, 1, O);
    let drive = arm.drive(hinge, Coordinate::Angle, 0.2);
    let limit = Constraint::limit(3, hinge, Coordinate::Angle, -0.5, 1.2);
    arm.s.add_constraint(limit);
    arm.rot[1] = DQuat::from_rotation_z(0.2);
    let mut motion = arm.moving();
    // (Further than the limit leaves out, it would be inside again.)
    for (to, end) in [(3.0, 1.2), (6.1, 1.2), (-1.0, -0.5), (0.4, 0.4), (6.1, 1.2)] {
        let frame = motion.drive_to(&[(drive, to)]);
        assert_eq!(frame.reached, to == end);
        assert!((frame.values[0] - end).abs() < 1e-6, "{to}: {:?}", frame);
        let is = turned(motion.poses().1[1]);
        assert!((is - end).abs() < 1e-6, "{to}: {is}");
    }

    // The rocker of a linkage is not to go beyond so much.
    let long = [4.0, 1.0, 3.5, 2.0];
    let mut bars = FourBar::new(long, 0.9, 1);
    let rocker = |angle: f64| four_bar_at(long, angle, 1.0)[2];
    let drive = bars.of.drive(bars.crank, Coordinate::Angle, 0.9);
    let most = rocker(1.7);
    let limit = Constraint::limit(
        3,
        4,
        Coordinate::Angle,
        rocker(0.9).min(most),
        rocker(0.9).max(most),
    );
    bars.of.s.add_constraint(limit);
    let mut motion = bars.of.moving();
    let frame = motion.drive_to(&[(drive, 2.5)]);
    assert!(
        !frame.reached && (frame.values[0] - 1.7).abs() < 1e-6,
        "{frame:?}"
    );
}

/// Whatever has a value is driven, and where it has no more to give it ends: the
/// distance between the ends of two bars, and the gap between two faces.
#[test]
fn a_dimension_is_driven_as_well() {
    let mut arms = Stood::new(2);
    arms.hinge(0, O, 1, O);
    arms.hinge(1, X * 3.0, 2, O);
    let reach = Constraint::distance(3, 0, O, 2, X * 2.0, 13.0_f64.sqrt());
    let reach = arms.s.add_constraint(reach);
    arms.pos[2] = X * 3.0;
    arms.rot[2] = DQuat::from_rotation_z(FRAC_PI_2);
    let mut motion = arms.moving();
    for (to, want) in [(4.5, 4.5), (9.0, 5.0), (3.0, 3.0), (0.2, 1.0), (2.0, 2.0)] {
        let frame = motion.drive_to(&[(reach, to)]);
        assert_eq!(frame.reached, to == want);
        assert!((frame.values[0] - want).abs() < 2e-6, "{to}: {frame:?}");
        // The elbow is on the side it was on.
        let (_, rot) = motion.poses();
        let bend = apart(turned(rot[2]), turned(rot[1]));
        let cosine = (want * want - 13.0) / 12.0;
        assert!(
            (bend - cosine.clamp(-1.0, 1.0).acos()).abs() < 5e-3,
            "{to}: {bend}"
        );
    }

    let plane = |normal| Face::Plane { origin: O, normal };
    let mut lift = Stood::new(1);
    let touch = Relation::Touch { gap: 1.0 };
    let gap = lift
        .s
        .add_constraint(Constraint::mate(4, 0, plane(Z), 1, plane(-Z), touch));
    lift.pos[1] = Z;
    let mut motion = lift.moving();
    assert!(motion.drive_to(&[(gap, -70.0)]).reached);
    assert!((motion.poses().0[1].z + 70.0).abs() < 1e-9);
}

/// An angle between two directions that is more than a half turn is the rest of a
/// turn, and what goes there goes on turning the way it did.
#[test]
fn an_angle_goes_through_a_half_turn() {
    for steps in [1, 5, 12] {
        let mut arm = Stood::new(1);
        arm.hinge(0, O, 1, O);
        let angle = arm.s.add_constraint(Constraint::angle(3, 0, X, 1, X, 1.0));
        arm.rot[1] = DQuat::from_rotation_z(1.0);
        let mut motion = arm.moving();
        for k in 1..=steps {
            let to = 1.0 + 8.0 * f64::from(k) / f64::from(steps);
            let frame = motion.drive_to(&[(angle, to)]);
            assert!(frame.reached, "{steps}: {frame:?}");
            let off = apart(turned(motion.poses().1[1]), to);
            assert!(off.abs() < 1e-6, "{steps}, at {to}: {off}");
        }
    }
}

/// From where it is nothing says which way an angle at almost a half turn goes on,
/// but how it goes there: a step over it with nothing before goes on as well.
#[test]
fn an_angle_goes_on_over_a_half_turn_from_the_first() {
    for (from, to) in [(3.0, 3.5), (3.1, 4.5), (-3.0, -3.6), (0.1, -0.3)] {
        let mut arm = Stood::new(1);
        arm.hinge(0, O, 1, O);
        let angle = arm.s.add_constraint(Constraint::angle(3, 0, X, 1, X, from));
        arm.rot[1] = DQuat::from_rotation_z(from);
        let mut motion = arm.moving();
        assert!(motion.drive_to(&[(angle, to)]).reached);
        let off = apart(turned(motion.poses().1[1]), to);
        assert!(off.abs() < 1e-6, "{from} to {to}: {off}");
    }
}

/// Several go together, and what stops one stops all of them.
#[test]
fn several_are_driven_at_once() {
    let mut arms = Stood::new(2);
    let (first, second) = (arms.hinge(0, O, 1, O), arms.hinge(1, X * 2.0, 2, O));
    arms.pos[2] = X * 2.0;
    let one = arms.drive(first, Coordinate::Angle, 0.0);
    let two = arms.drive(second, Coordinate::Angle, 0.0);
    let limit = Constraint::limit(3, second, Coordinate::Angle, -1.0, 1.0);
    arms.s.add_constraint(limit);
    let mut motion = arms.moving();
    assert!(motion.drive_to(&[(one, 5.0), (two, -0.5)]).reached);
    let (_, rot) = motion.poses();
    assert!(apart(turned(rot[1]), 5.0).abs() < 1e-9);
    assert!(apart(turned(rot[2]), 4.5).abs() < 1e-9);
    let frame = motion.drive_to(&[(one, 7.0), (two, 2.5)]);
    assert!(!frame.reached);
    assert!((frame.values[0] - 6.0).abs() < 2e-6, "{frame:?}");
    assert!((frame.values[1] - 1.0).abs() < 2e-6, "{frame:?}");
}

/// Gears keep their teeth, however far they are driven at once.
#[test]
fn gears_keep_their_teeth() {
    let mut train = Stood::new(2);
    let (first, second) = (train.hinge(0, O, 1, O), train.hinge(0, X * 5.0, 2, O));
    train.pos[2] = X * 5.0;
    let gear = Constraint::gear(3, first, second, [10, 40]);
    train.s.add_constraint(gear);
    let drive = train.drive(first, Coordinate::Angle, 0.0);
    let mut motion = train.moving();
    for to in [0.3, 20.0, 100.0, -7.0] {
        assert!(motion.drive_to(&[(drive, to)]).reached);
        let (_, rot) = motion.poses();
        let off = apart(turned(rot[2]), -to / 4.0);
        assert!(off.abs() < 1e-8, "{to}: {off}");
    }
}

/// What is no value to drive, or none to drive to, moves nothing; and so does what
/// does not meet its constraints where it starts, and cannot.
#[test]
fn what_cannot_be_driven_is_left_alone() {
    let mut arm = Stood::new(2);
    let hinge = arm.hinge(0, O, 1, O);
    let drive = arm.drive(hinge, Coordinate::Angle, 0.0);
    let far = arm
        .s
        .add_constraint(Constraint::distance(3, 0, O, 2, O, 0.0));
    let off = arm
        .s
        .add_constraint(Constraint::distance(4, 0, O, 2, X, 1.0));
    arm.s.set_constraint_enabled(off, false);
    let mut motion = arm.moving();
    for to in [
        vec![(hinge, 1.0)],
        vec![(99, 1.0)],
        vec![(off, 2.0)],
        vec![(drive, f64::NAN)],
        vec![(drive, 1.0), (hinge, 1.0)],
    ] {
        let frame = motion.drive_to(&to);
        assert!(!frame.reached, "{to:?}");
        assert_eq!(frame.status, SolveStatus::Stalled);
        assert_eq!(motion.poses().1[1], DQuat::IDENTITY);
    }
    // No constraint at all is there at once.
    assert!(motion.drive_to(&[]).reached);

    arm.s.set_constraint_enabled(off, true);
    arm.s.set_constraint_value(far, 5.0);
    let impossible = Constraint::distance(5, 0, O, 2, O, 1.0);
    arm.s.add_constraint(impossible);
    let mut motion = arm.moving();
    let frame = motion.drive_to(&[(far, 6.0)]);
    assert!(!frame.reached);
    assert_eq!(frame.values, [5.0]);
    assert_eq!(motion.poses().0[2], O);
}

/// A pose that is a little off is brought to first.
#[test]
fn it_starts_from_where_the_constraints_hold() {
    let mut bars = FourBar::new([4.0, 1.0, 3.5, 2.0], 0.9, 1);
    let drive = bars.of.drive(bars.crank, Coordinate::Angle, 0.9);
    for (p, q) in bars.of.pos.iter_mut().zip(&mut bars.of.rot).skip(1) {
        *p += v(0.02, -0.01, 0.03);
        *q *= DQuat::from_scaled_axis(v(0.02, 0.03, -0.02));
    }
    let mut motion = bars.of.moving();
    assert!(motion.drive_to(&[(drive, 1.0)]).reached);
    assert!(bars.off(&motion, 1.0) < 1e-8);
    let mut motion = bars.of.moving();
    let grip = Grip { body: 2, point: O };
    let tip = v(1.1_f64.cos(), 1.1_f64.sin(), 0.0);
    bars.of.s.set_constraint_enabled(drive, false);
    assert!(
        !motion.drag_to(&[(grip, Cursor::At(tip))]).reached,
        "the drive holds it"
    );
    assert!(bars.off(&motion, 0.9) < 1e-8);
    let mut motion = bars.of.moving();
    assert!(motion.drag_to(&[(grip, Cursor::At(tip))]).reached);
    assert!(bars.off(&motion, 1.1) < 1e-7);
}

/// A part that nothing holds comes along and turns after the hand that has it by an
/// end, as what is pulled over a table does: the way it points is the curve of
/// pursuit, for a body that is dragged by the mean square of how far its points go.
#[test]
fn a_loose_part_trails_behind() {
    let loose = Stood::new(1);
    let grip = Grip {
        body: 1,
        point: X * 2.0,
    };
    let mut motion = loose.moving();
    let frames = 400;
    for k in 1..=frames {
        let to = v(2.0, 6.0 * f64::from(k) / f64::from(frames), 0.0);
        let frame = motion.drag_to(&[(grip, Cursor::At(to))]);
        assert!(frame.reached, "{frame:?}");
        assert_eq!(frame.status, SolveStatus::Converged);
        let (pos, rot) = motion.poses();
        assert!((pos[1] + rot[1] * X * 2.0 - to).length() < 1e-8);
    }
    // Between the origin and the grip, the middle is one from the grip, and that is the
    // radius as well: with the grip pulled along Y the angle to Y goes down by half of
    // its sine for each unit.
    let (_, rot) = motion.poses();
    let angle = 2.0 * ((-3.0_f64).exp()).atan();
    let is = FRAC_PI_2 - turned(rot[1]);
    assert!((is - angle).abs() < 2e-3, "{is} for {angle}");

    // Its own way it does not turn at all.
    let mut motion = loose.moving();
    assert!(motion.drag_to(&[(grip, Cursor::At(X * 3.0))]).reached);
    assert!(motion.poses().1[1].angle_between(DQuat::IDENTITY) < 1e-12);
    // And it is there at once, however far it is.
    assert!(
        motion
            .drag_to(&[(grip, Cursor::At(v(3000.0, -4000.0, 7.0)))])
            .reached
    );
}

/// Parts that are put together and hang on nothing come along together.
#[test]
fn what_hangs_on_nothing_comes_along() {
    let mut pair = Stood::new(2);
    pair.hinge(1, X, 2, -X);
    pair.pos[1] = -X;
    pair.pos[2] = X;
    let mut motion = pair.moving();
    let grip = Grip { body: 2, point: X };
    for to in [v(50.0, 1.0, 3.0), v(-700.0, 0.0, 0.0), X * 2.0] {
        let frame = motion.drag_to(&[(grip, Cursor::At(to))]);
        assert!(frame.reached, "{frame:?}");
        let (pos, rot) = motion.poses();
        assert!((pos[1] + rot[1] * X - (pos[2] - rot[2] * X)).length() < 1e-8);
    }
}

/// On a table a part stays on it, and is under the cursor as it is seen, or where the
/// cursor is above it.
#[test]
fn a_part_on_a_table_stays_on_it() {
    let plane = |normal| Face::Plane { origin: O, normal };
    let mut table = Stood::new(1);
    let touch = Relation::Touch { gap: 0.0 };
    table
        .s
        .add_constraint(Constraint::mate(1, 0, plane(Z), 1, plane(-Z), touch));
    let grip = Grip {
        body: 1,
        point: v(1.0, 1.0, 0.5),
    };
    for seen in [None, Some(v(0.3, -0.5, -0.8))] {
        let mut motion = table.moving();
        for k in 1..=40 {
            let to = v(1.0 + 0.2 * f64::from(k), 1.0 - 0.1 * f64::from(k), 0.5);
            let cursor = match seen {
                None => Cursor::At(to + Z * 0.1 * f64::from(k)),
                Some(direction) => Cursor::On {
                    origin: to - direction * 9.0,
                    direction,
                },
            };
            let frame = motion.drag_to(&[(grip, cursor)]);
            assert_eq!(frame.reached, seen.is_some());
            assert_eq!(frame.status, SolveStatus::Converged);
            let (pos, rot) = motion.poses();
            assert!((rot[1] * Z - Z).length() < 1e-9 && pos[1].z.abs() < 1e-9);
            let off = (pos[1] + rot[1] * grip.point - to).length();
            // (Where the cursor is out of reach, the last of the way is not worth it.)
            let near = if seen.is_some() {
                1e-6
            } else {
                1e-3 * f64::from(k)
            };
            assert!(off < near, "{seen:?}, {k}: {off}");
        }
        // Pulled by a corner it has turned.
        assert!(turned(motion.poses().1[1]).abs() > 0.3);
    }
}

/// With several grips a part is turned at will: three points of it are where they are
/// to be, and so is all of it.
#[test]
fn several_grips_turn_a_part() {
    let loose = Stood::new(1);
    let mut motion = loose.moving();
    let points = [X, Y, v(-0.5, -0.5, 0.7)];
    for k in 1..=20 {
        let by = f64::from(k) / 20.0;
        let turn = DQuat::from_scaled_axis(v(1.0, -0.5, 2.0) * by);
        let slide = v(3.0, 1.0, -2.0) * by;
        let drags = points.map(|point| {
            let to = Cursor::At(slide + turn * point);
            (Grip { body: 1, point }, to)
        });
        let frame = motion.drag_to(&drags);
        assert!(frame.reached, "{k}: {frame:?}");
        let (pos, rot) = motion.poses();
        assert!(rot[1].angle_between(turn) < 1e-7);
        assert!((pos[1] - slide).length() < 1e-7);
    }
}

/// A linkage follows its coupler round, whichever side of what is all but a fold it
/// goes by, and a parallelogram straight through one.
#[test]
fn a_linkage_follows_its_coupler() {
    for long in [
        [4.0, 1.0, 3.5, 2.0],
        [4.0, 1.0, 3.05, 2.0],
        [4.0, 1.0, 4.0, 1.0],
    ] {
        for steps in [30, 120] {
            let bars = FourBar::new(long, 1.0, 1);
            let grip = Grip {
                body: 2,
                point: v(1.5, 1.0, 0.0),
            };
            let mut motion = bars.of.moving();
            let mut missed = 0;
            for k in 1..=2 * steps {
                let angle = 1.0 + TAU * f64::from(k) / f64::from(steps);
                // (A parallelogram that has been flat is on the other side of itself.)
                let turns = four_bar_at(long, angle, 1.0);
                let coupler = if long[0] == long[2] { 0.0 } else { turns[1] };
                let tip = v(angle.cos(), angle.sin(), 0.0) * long[1];
                let to = tip + DQuat::from_rotation_z(coupler) * grip.point;
                let frame = motion.drag_to(&[(grip, Cursor::At(to))]);
                missed += usize::from(!frame.reached);
                assert!(
                    frame.tracking_error < 1e-5,
                    "{long:?}, {steps}, {k}: {frame:?}"
                );
                let (_, rot) = motion.poses();
                let off = apart(turned(rot[1]), angle).abs();
                let off = off.max(apart(turned(rot[2]), coupler).abs());
                assert!(off < 1e-4, "{long:?}, {steps}, {k}: {off}");
            }
            assert!(missed <= 4, "{long:?}, {steps}: {missed}");
        }
    }
}

/// A piston cannot push its crank over the dead point: it stops short of it, stays there
/// while it is pulled on, and goes back the way it came.
#[test]
fn a_piston_stops_at_its_dead_point() {
    let mut engine = Stood::new(3);
    engine.hinge(0, O, 1, O);
    engine.hinge(1, X, 2, O);
    engine.hinge(2, X * 3.0, 3, O);
    let along = Frame::from_axes(O, X, Y);
    let slide = Constraint::joint(1, 0, along, 3, along, Joint::Prismatic);
    engine.s.add_constraint(slide);
    let place = |angle: f64| {
        let lean = -(angle.sin() / 3.0).asin();
        (lean, angle.cos() + 3.0 * lean.cos())
    };
    let (lean, far) = place(1.2);
    engine.rot[1] = DQuat::from_rotation_z(1.2);
    engine.rot[2] = DQuat::from_rotation_z(lean);
    engine.pos[2] = engine.rot[1] * X;
    engine.pos[3] = X * far;
    let grip = Grip { body: 3, point: O };
    let mut motion = engine.moving();
    for k in 0..200 {
        let to = 3.0 + 1.8 * (f64::from(k) * 0.1).sin();
        let frame = motion.drag_to(&[(grip, Cursor::At(X * to))]);
        let (pos, rot) = motion.poses();
        let is = pos[3].x;
        let want = to.clamp(2.0, 4.0);
        assert!((is - want).abs() < 2e-3, "{k}: {is} for {want}, {frame:?}");
        let within = frame.tracking_error < 1e-4;
        assert!(within || (is - 3.0).abs() > 0.99, "{k}: {is} for {to}");
        let crank = turned(rot[1]);
        assert!(
            (0.0..PI).contains(&crank),
            "{k}: over the dead point, {crank}"
        );
    }
}

/// A grip stops at a limit, slides along it when there is a way to, and is let go of at
/// once.
#[test]
fn a_limit_stops_a_drag() {
    let mut arms = Stood::new(2);
    let shoulder = arms.hinge(0, O, 1, O);
    let elbow = arms.hinge(1, X * 2.0, 2, O);
    arms.rot[2] = DQuat::from_rotation_z(0.8);
    arms.pos[2] = X * 2.0;
    let limit = Constraint::limit(3, elbow, Coordinate::Angle, 0.5, 1.5);
    arms.s.add_constraint(limit);
    let tip = Grip {
        body: 2,
        point: X * 2.0,
    };
    let bend = |motion: &Motion| {
        let (pos, rot) = motion.poses();
        let elbow = arms
            .s
            .joint_coordinate(elbow, Coordinate::Angle, &pos, &rot);
        let shoulder = arms
            .s
            .joint_coordinate(shoulder, Coordinate::Angle, &pos, &rot);
        (shoulder.unwrap(), elbow.unwrap())
    };
    let mut motion = arms.moving();
    // Out of reach, and round: the elbow is as straight as it may be.
    for k in 0..=60 {
        let a = 0.3 + f64::from(k) * 0.03;
        let to = v(a.cos(), a.sin(), 0.0) * 6.0;
        let frame = motion.drag_to(&[(tip, Cursor::At(to))]);
        assert!(!frame.reached, "{k}");
        let (_, elbow) = bend(&motion);
        assert!(elbow > 0.5 - 1e-7, "{k}: {elbow}");
        if k > 10 {
            assert!(elbow < 0.5 + 1e-4, "{k}: {elbow}");
            let far = 4.0 * 0.25_f64.cos();
            assert!(
                (frame.tracking_error - (6.0 - far)).abs() < 1e-3,
                "{k}: {frame:?}"
            );
        }
    }
    // Back inside it bends at once.
    let (shoulder, _) = bend(&motion);
    let want = DQuat::from_rotation_z(shoulder) * (X + DQuat::from_rotation_z(1.0) * X) * 2.0;
    for _ in 0..3 {
        motion.drag_to(&[(tip, Cursor::At(want))]);
    }
    assert!((bend(&motion).1 - 1.0).abs() < 1e-6, "{:?}", bend(&motion));
}

/// What is held does not move: the ground, a motor, and what is not there.
#[test]
fn what_is_held_is_not_dragged() {
    let mut arm = Stood::new(2);
    let hinge = arm.hinge(0, O, 1, O);
    arm.drive(hinge, Coordinate::Angle, 0.4);
    arm.rot[1] = DQuat::from_rotation_z(0.4);
    arm.s.remove_component(2);
    let mut motion = arm.moving();
    let before = motion.poses();
    let to = Cursor::At(Y * 3.0);
    for body in [0, 1] {
        let frame = motion.drag_to(&[(Grip { body, point: X }, to)]);
        assert!(!frame.reached && frame.tracking_error > 1.0, "{frame:?}");
        let after = motion.poses();
        assert!((after.1[1]).angle_between(before.1[1]) < 1e-9);
        assert_eq!(after.0[0], O);
    }
    let on = |direction| Cursor::On {
        origin: O,
        direction,
    };
    for (body, point, cursor) in [
        (2, X, to),
        (7, X, to),
        (1, v(0.0, f64::NAN, 0.0), to),
        (1, X, Cursor::At(DVec3::INFINITY)),
        (1, X, on(O)),
    ] {
        let frame = motion.drag_to(&[(Grip { body, point }, cursor)]);
        assert!(!frame.reached);
        assert_eq!(frame.status, SolveStatus::Stalled);
        assert_eq!(frame.iterations, 0);
    }
    assert!(motion.drag_to(&[]).reached);
}

/// Driven and dragged in turn, it goes on from where it is each time.
#[test]
fn driving_and_dragging_take_turns() {
    let mut arms = Stood::new(2);
    let shoulder = arms.hinge(0, O, 1, O);
    arms.hinge(1, X * 2.0, 2, O);
    arms.pos[2] = X * 2.0;
    let drive = arms.drive(shoulder, Coordinate::Angle, 0.0);
    let tip = Grip {
        body: 2,
        point: X * 2.0,
    };
    let mut motion = arms.moving();
    for k in 1..=6 {
        let (one, two) = (0.5 * f64::from(k), 0.7 * f64::from(k));
        assert!(motion.drive_to(&[(drive, one)]).reached);
        let upper = DQuat::from_rotation_z(one) * X * 2.0;
        let to = upper + DQuat::from_rotation_z(two) * X * 2.0;
        for _ in 0..3 {
            motion.drag_to(&[(tip, Cursor::At(to))]);
        }
        let (pos, rot) = motion.poses();
        assert!((pos[2] - upper).length() < 1e-8);
        assert!((pos[2] + rot[2] * tip.point - to).length() < 1e-6, "{k}");
    }
}

/// The size of an assembly does not matter, nor where it is.
#[test]
fn size_and_place_do_not_matter() {
    for (size, place) in [(1e-3, 0.0), (1.0, 100.0), (1e3, 1e4), (1e4, 0.0)] {
        let long = [4.0, 1.0, 3.001, 2.0].map(|v| v * size);
        let mut bars = FourBar::new(long, 0.9, 1);
        let drive = bars.of.drive(bars.crank, Coordinate::Angle, 0.9);
        // The ground is there, and all the rest with it.
        let there = v(place, -place, 0.5 * place);
        bars.of.s.constraints[0] = Constraint::fixed_with_orientation(0, 0, there, DQuat::IDENTITY);
        bars.of.pos.iter_mut().for_each(|p| *p += there);
        let mut motion = bars.of.moving();
        for k in 1..=12 {
            let angle = 0.9 + TAU * f64::from(k) / 12.0;
            let frame = motion.drive_to(&[(drive, angle)]);
            assert!(frame.reached, "{size}, {place}: {frame:?}");
            let off = bars.off(&motion, angle);
            assert!(off < 1e-5, "{size}, {place}, at {angle}: {off}");
        }
        bars.of.s.set_constraint_enabled(drive, false);
        let grip = Grip {
            body: 2,
            point: v(1.5, 1.0, 0.0) * size,
        };
        let mut motion = bars.of.moving();
        for k in 1..=60 {
            let angle = 0.9 + TAU * f64::from(k) / 60.0;
            let turns = four_bar_at(long, angle, 1.0);
            let tip = v(angle.cos(), angle.sin(), 0.0) * size;
            let to = there + tip + DQuat::from_rotation_z(turns[1]) * grip.point;
            motion.drag_to(&[(grip, Cursor::At(to))]);
            let off = bars.off(&motion, angle);
            assert!(off < 1e-2, "{size}, {place}, at {angle}: {off}");
        }
    }
}

/// Numbers spread evenly over ±1, the same on every run.
struct Spread(u64);

impl Spread {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005);
        self.0 = self.0.wrapping_add(1442695040888963407);
        let x = (self.0 ^ (self.0 >> 29)).wrapping_mul(0xBF58476D1CE4E5B9);
        2.0 * ((x >> 11) as f64 / (1u64 << 53) as f64) - 1.0
    }

    fn vec(&mut self, by: f64) -> DVec3 {
        DVec3::from_array(std::array::from_fn(|_| by * self.next()))
    }
}

/// A loop in space of a crank, a rod and a rocker, hinged to the ground and to each
/// other by balls (RSSR), put together at random where the bodies are; and the drive
/// of the crank.
fn loop_in_space(seed: u64) -> (Stood, usize) {
    let mut next = Spread(seed * 7919 + 13);
    let mut of = Stood::new(3);
    for body in 1..4 {
        of.pos[body] = next.vec(3.0);
        of.rot[body] = DQuat::from_scaled_axis(next.vec(2.0));
    }
    let mut joint = |of: &mut Stood, a: usize, b: usize, joint: Joint| {
        let (at, turned) = (next.vec(3.0), DQuat::from_scaled_axis(next.vec(2.0)));
        let on = |b: usize| {
            let q = of.rot[b].inverse();
            Frame::new(q * (at - of.pos[b]), q * turned)
        };
        of.s.add_constraint(Constraint::joint(1, a, on(a), b, on(b), joint))
    };
    let crank = joint(&mut of, 0, 1, Joint::Revolute);
    joint(&mut of, 1, 2, Joint::Ball);
    joint(&mut of, 2, 3, Joint::Ball);
    joint(&mut of, 3, 0, Joint::Revolute);
    let drive = of.drive(crank, Coordinate::Angle, 0.0);
    (of, drive)
}

/// Loops in space dragged by a point of their crank, in long frames along the way a
/// drive takes it, are where the drive has them. (Unless the constraints are followed
/// over every substep, these three come out put together another way.)
#[test]
fn loops_in_space_dragged_far_at_once_stay_as_they_were() {
    for seed in [3, 40, 43] {
        let (mut of, drive) = loop_in_space(seed);
        let mut driven = of.moving();
        of.s.set_constraint_enabled(drive, false);
        let mut dragged = of.moving();
        let grip = Grip {
            body: 1,
            point: v(0.7, 0.4, 0.3),
        };
        for k in 1..=31 {
            if !driven.drive_to(&[(drive, 0.2 * f64::from(k))]).reached {
                break;
            }
            let (pos, rot) = driven.poses();
            let to = pos[1] + rot[1] * grip.point;
            let frame = dragged.drag_to(&[(grip, Cursor::At(to))]);
            let (at, turned) = dragged.poses();
            // (The rod between two balls turns about itself as it will.)
            for body in [1, 3] {
                let off = (at[body] - pos[body])
                    .length()
                    .max(turned[body].angle_between(rot[body]));
                assert!(
                    frame.tracking_error > 1e-6 || off < 1e-4,
                    "{seed}, {k}: {off}"
                );
            }
        }
    }
}
