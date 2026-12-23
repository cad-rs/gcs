//! Interference and clearance of the bodies of an assembly (C-22): the
//! distance of two convex shapes, or how far they go into each other, against
//! what their own geometry says; on random convex hulls, against a
//! certificate (the two points are on their shapes and a plane between them
//! holds each to its side, so nothing is nearer); which bodies of a system go
//! into each other, as it is edited and renumbered.

use gcs::rigid3d::{clearance, interference, ConstraintSystem, Shape};
use glam::{DQuat, DVec3};

/// A system of two bodies with a shape each, the second at `at` turned by
/// `turn`; their clearance.
fn pair(a: Shape, b: Shape, at: DVec3, turn: DQuat) -> gcs::rigid3d::Clearance {
    let mut system = ConstraintSystem::with_components(2);
    assert!(system.set_shapes(0, vec![a]));
    assert!(system.set_shapes(1, vec![b]));
    clearance(&system, &[DVec3::ZERO, at], &[DQuat::IDENTITY, turn], 0, 1).unwrap()
}

fn ball(radius: f64) -> Shape {
    Shape::Sphere {
        center: DVec3::ZERO,
        radius,
    }
}

fn cube(half: f64) -> Shape {
    Shape::Cuboid {
        center: DVec3::ZERO,
        half: DVec3::splat(half),
        rotation: DQuat::IDENTITY,
    }
}

fn close(a: f64, b: f64, what: &str) {
    assert!(
        (a - b).abs() < 1e-9 * b.abs().max(1.0),
        "{what}: {a} against {b}"
    );
}

#[test]
fn balls_are_as_far_apart_as_their_centres_less_their_radii() {
    for (x, want) in [(5.0, 2.0), (2.5, -0.5), (0.5, -2.5)] {
        let c = pair(
            ball(1.0),
            ball(2.0),
            DVec3::new(x, 0.0, 0.0),
            DQuat::IDENTITY,
        );
        close(c.distance, want, &format!("at {x}"));
        // Measured along the line of centres, between their surfaces.
        close(c.on_a.x, 1.0, "on the first");
        close(c.on_b.x, x - 2.0, "on the second");
    }
}

#[test]
fn a_ball_and_a_box_are_as_far_apart_as_the_box_says() {
    let near_face = pair(
        cube(1.0),
        ball(0.5),
        DVec3::new(3.0, 0.2, -0.3),
        DQuat::IDENTITY,
    );
    close(near_face.distance, 1.5, "off a face");
    let near_corner = pair(
        cube(1.0),
        ball(0.5),
        DVec3::new(3.0, 3.0, 3.0),
        DQuat::IDENTITY,
    );
    close(
        near_corner.distance,
        (3.0f64 * 4.0).sqrt() - 0.5,
        "off a corner",
    );
    // Its centre in the box: it goes in by its radius and as far as the
    // nearest face.
    let inside = pair(
        cube(1.0),
        ball(0.5),
        DVec3::new(0.7, 0.1, 0.0),
        DQuat::IDENTITY,
    );
    close(inside.distance, -(0.5 + 0.3), "inside");
    // The box turned an eighth of a turn about z: its edge is √2 out.
    let turned = pair(
        ball(0.5),
        cube(1.0),
        DVec3::new(3.0, 0.0, 0.0),
        DQuat::from_rotation_z(std::f64::consts::FRAC_PI_4),
    );
    close(turned.distance, 3.0 - 2f64.sqrt() - 0.5, "to a turned box");
}

#[test]
fn boxes_go_into_each_other_by_their_least_overlap() {
    let apart = pair(
        cube(1.0),
        cube(1.0),
        DVec3::new(3.0, 0.5, 0.0),
        DQuat::IDENTITY,
    );
    close(apart.distance, 1.0, "apart along x");
    let corner = pair(
        cube(1.0),
        cube(1.0),
        DVec3::new(3.0, 4.0, 0.0),
        DQuat::IDENTITY,
    );
    close(corner.distance, (1.0f64 + 4.0).sqrt(), "corner to corner");
    let into = pair(
        cube(1.0),
        cube(1.0),
        DVec3::new(1.7, 0.4, 1.2),
        DQuat::IDENTITY,
    );
    // Overlaps of 0.3, 1.6 and 0.8: the least is along x.
    close(into.distance, -0.3, "into each other");
}

#[test]
fn capsules_and_cylinders_are_as_far_as_their_axes_say() {
    let rod = |a: DVec3, b: DVec3| Shape::Capsule { a, b, radius: 0.25 };
    // Two crossing rods, one two above the other.
    let crossed = pair(
        rod(DVec3::new(-1.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 0.0)),
        rod(DVec3::new(0.0, -1.0, 0.0), DVec3::new(0.0, 1.0, 0.0)),
        DVec3::new(0.3, 0.1, 2.0),
        DQuat::IDENTITY,
    );
    close(crossed.distance, 1.5, "crossed rods");
    let drum = Shape::Cylinder {
        a: DVec3::ZERO,
        b: DVec3::new(0.0, 0.0, 2.0),
        radius: 1.0,
    };
    let past_the_end = pair(
        drum.clone(),
        ball(0.5),
        DVec3::new(0.3, 0.2, 3.0),
        DQuat::IDENTITY,
    );
    close(past_the_end.distance, 0.5, "past its end");
    let beside = pair(
        drum.clone(),
        ball(0.5),
        DVec3::new(3.0, 0.0, 1.0),
        DQuat::IDENTITY,
    );
    close(beside.distance, 1.5, "beside it");
    let off_the_rim = pair(drum, ball(0.5), DVec3::new(2.0, 0.0, 3.0), DQuat::IDENTITY);
    close(off_the_rim.distance, 2f64.sqrt() - 0.5, "off its rim");
}

#[test]
fn a_scaled_body_carries_its_shapes_scaled() {
    let mut system = ConstraintSystem::with_components(2);
    system.set_shapes(0, vec![ball(1.0)]);
    system.set_shapes(1, vec![ball(1.0)]);
    assert!(system.set_component_scale(1, 2.0));
    let c = clearance(
        &system,
        &[DVec3::ZERO, DVec3::new(5.0, 0.0, 0.0)],
        &[DQuat::IDENTITY; 2],
        0,
        1,
    )
    .unwrap();
    close(c.distance, 2.0, "a ball twice as large");
}

/// A stream of numbers of its own, the same every run.
struct Stream(u64);

impl Stream {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn point(&mut self, scale: f64) -> DVec3 {
        DVec3::new(self.next() - 0.5, self.next() - 0.5, self.next() - 0.5) * (2.0 * scale)
    }
}

/// The furthest of `points` along `d`.
fn reach(points: &[DVec3], d: DVec3) -> f64 {
    points
        .iter()
        .map(|p| p.dot(d))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// Directions spread over the sphere (a Fibonacci lattice).
fn directions(n: usize) -> Vec<DVec3> {
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    (0..n)
        .map(|k| {
            let z = 1.0 - 2.0 * (k as f64 + 0.5) / n as f64;
            let r = (1.0 - z * z).sqrt();
            let a = golden * k as f64;
            DVec3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect()
}

/// Where `f` is least on the sphere, walked down from `d`: steps across it,
/// shorter each time none goes lower.
fn least_from(d: DVec3, f: &dyn Fn(DVec3) -> f64) -> f64 {
    let (mut d, mut best) = (d, f(d));
    let mut step = 0.05;
    while step > 1e-9 {
        let (u, v) = d.any_orthonormal_pair();
        let lower = [u, -u, v, -v, (u + v) * 0.5, -(u + v) * 0.5]
            .into_iter()
            .map(|t| (d + t * step).normalize())
            .map(|e| (f(e), e))
            .min_by(|x, y| x.0.total_cmp(&y.0))
            .filter(|&(value, _)| value < best);
        match lower {
            Some((value, e)) => (best, d) = (value, e),
            None => step *= 0.5,
        }
    }
    best
}

/// Random convex hulls, apart and overlapping, against what bounds them.
#[test]
fn random_hulls_are_as_far_apart_as_their_certificate_says() {
    let mut rng = Stream(0x9E37_79B9_7F4A_7C15);
    let spread = directions(4000);
    let (mut apart, mut into) = (0, 0);
    for case in 0..60 {
        let a: Vec<DVec3> = (0..12).map(|_| rng.point(1.0)).collect();
        let b: Vec<DVec3> = (0..10).map(|_| rng.point(0.8)).collect();
        let at = rng.point(2.2);
        let c = pair(
            Shape::Hull { points: a.clone() },
            Shape::Hull { points: b.clone() },
            at,
            DQuat::IDENTITY,
        );
        let b_there: Vec<DVec3> = b.iter().map(|p| *p + at).collect();
        // Each point on its shape: no direction leaves it outside.
        for d in &spread {
            assert!(
                d.dot(c.on_a) <= reach(&a, *d) + 1e-9,
                "{case}: the first point is off its hull"
            );
            assert!(
                d.dot(c.on_b) <= reach(&b_there, *d) + 1e-9,
                "{case}: the second point is off its hull"
            );
        }
        if c.distance > 1e-9 {
            apart += 1;
            let way = (c.on_b - c.on_a).normalize();
            close(
                (c.on_b - c.on_a).length(),
                c.distance,
                &format!("{case}: the distance is between its points"),
            );
            // The plane through each point, across the way between them, has
            // its hull on its side: nothing is nearer.
            assert!(
                reach(&a, way) <= way.dot(c.on_a) + 1e-9,
                "{case}: the first hull crosses its plane"
            );
            assert!(
                reach(&b_there, -way) <= -way.dot(c.on_b) + 1e-9,
                "{case}: the second crosses its plane"
            );
        } else if c.distance < -1e-9 {
            into += 1;
            let depth = -c.distance;
            // How far they go in is the least the difference reaches over all
            // directions: it reaches the depth along the way between the two
            // points, so they go in no further; and along no direction it is
            // sampled in, or walked down to from the twenty best, does it
            // reach less.
            let overlap = |d: DVec3| reach(&a, d) + reach(&b_there, -d);
            let way = (c.on_a - c.on_b).normalize();
            close(
                overlap(way),
                depth,
                &format!("{case}: the overlap along its own way"),
            );
            let mut sampled: Vec<(f64, DVec3)> = spread.iter().map(|d| (overlap(*d), *d)).collect();
            sampled.sort_by(|x, y| x.0.total_cmp(&y.0));
            let least = (sampled.iter().take(20))
                .map(|&(_, d)| least_from(d, &overlap))
                .fold(f64::INFINITY, f64::min);
            assert!(depth <= least + 1e-9, "{case}: {depth} deeper than {least}");
            // Moved by the way between the points, the second no longer goes in.
            let out = c.on_a - c.on_b;
            close(
                out.length(),
                depth,
                &format!("{case}: the depth is between its points"),
            );
            let moved = pair(
                Shape::Hull { points: a.clone() },
                Shape::Hull { points: b.clone() },
                at + out * (1.0 + 1e-6),
                DQuat::IDENTITY,
            );
            assert!(
                moved.distance > -1e-9,
                "{case}: moved out, {}",
                moved.distance
            );
        }
    }
    assert!(
        apart >= 10 && into >= 10,
        "{apart} apart, {into} into each other"
    );
}

/// Which bodies go into each other, or come nearer than a gap; each pair
/// once, in order; a body taken away is not there, and the shapes follow
/// their bodies when the system is renumbered.
#[test]
fn the_bodies_that_go_into_each_other_are_named() {
    let mut system = ConstraintSystem::with_components(5);
    for id in 0..5 {
        assert!(system.set_shapes(id, vec![ball(1.0)]));
    }
    let positions = [
        DVec3::ZERO,
        DVec3::new(1.5, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(12.5, 0.0, 0.0),
        DVec3::new(0.0, 1.8, 0.0),
    ];
    let turns = [DQuat::IDENTITY; 5];
    let found = interference(&system, &positions, &turns, 0.0);
    let pairs: Vec<(usize, usize)> = found.iter().map(|i| (i.a, i.b)).collect();
    assert_eq!(pairs, vec![(0, 1), (0, 4)]);
    close(found[0].clearance.distance, -0.5, "0 and 1");
    // Within a gap of 0.6, also the two 0.34 apart and the two 0.5 apart.
    let near: Vec<(usize, usize)> = (interference(&system, &positions, &turns, 0.6).iter())
        .map(|i| (i.a, i.b))
        .collect();
    assert_eq!(near, vec![(0, 1), (0, 4), (1, 4), (2, 3)]);
    // Body 1 taken away; then renumbered, its shapes gone with it.
    system.remove_component(1);
    let pairs: Vec<(usize, usize)> = (interference(&system, &positions, &turns, 0.0).iter())
        .map(|i| (i.a, i.b))
        .collect();
    assert_eq!(pairs, vec![(0, 4)]);
    system.compact();
    let kept = [positions[0], positions[2], positions[3], positions[4]];
    let pairs: Vec<(usize, usize)> = (interference(&system, &kept, &[DQuat::IDENTITY; 4], 0.0)
        .iter())
    .map(|i| (i.a, i.b))
    .collect();
    assert_eq!(pairs, vec![(0, 3)]);
    assert_eq!(system.shapes(3).len(), 1);
}

#[test]
fn a_shape_that_is_not_right_is_refused() {
    let mut system = ConstraintSystem::with_components(1);
    for bad in [
        ball(0.0),
        ball(f64::NAN),
        Shape::Cylinder {
            a: DVec3::ZERO,
            b: DVec3::ZERO,
            radius: 1.0,
        },
        Shape::Cuboid {
            center: DVec3::ZERO,
            half: DVec3::new(1.0, 0.0, 1.0),
            rotation: DQuat::IDENTITY,
        },
        Shape::Hull { points: Vec::new() },
    ] {
        assert!(bad.defect().is_some(), "{bad:?}");
        assert!(!system.set_shapes(0, vec![bad]));
    }
    assert!(system.shapes(0).is_empty());
    assert!(!system.set_shapes(1, vec![ball(1.0)]));
    // A document with a shape that is not right is no model.
    #[cfg(feature = "serde")]
    {
        system.set_shapes(0, vec![ball(1.0)]);
        let doc = gcs::interchange::Model::Assembly {
            system: Box::new(system.clone()),
            positions: vec![DVec3::ZERO],
            rotations: vec![DQuat::IDENTITY],
        };
        let text = doc.to_json().unwrap();
        assert!(gcs::interchange::Model::from_json(&text).is_ok(), "{text}");
        let broken = text.replace("\"radius\": 1.0", "\"radius\": -1.0");
        assert!(gcs::interchange::Model::from_json(&broken).is_err());
    }
}

/// A ball on a slider along x and a wall at x = 5 to 6, held: the system,
/// and the slider's drive.
fn slider_and_wall(start: f64) -> (ConstraintSystem, usize, gcs::rigid3d::Motion) {
    use gcs::rigid3d::{Constraint, ConstraintKind, Coordinate, Frame, Joint, Motion};
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Constraint::new(ConstraintKind::Fixed {
        body: 0,
        position: DVec3::ZERO,
        orientation: Some(DQuat::IDENTITY),
    }));
    let along_x = Frame::new(
        DVec3::ZERO,
        DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2),
    );
    let slider = system.add_constraint(Constraint::joint(0, along_x, 1, along_x, Joint::Prismatic));
    let drive = system.add_constraint(Constraint::drive(slider, Coordinate::Z, start));
    let wall = Shape::Cuboid {
        center: DVec3::new(5.5, 0.0, 0.0),
        half: DVec3::new(0.5, 2.0, 2.0),
        rotation: DQuat::IDENTITY,
    };
    system.set_shapes(0, vec![wall]);
    system.set_shapes(1, vec![ball(1.0)]);
    let positions = vec![DVec3::ZERO, DVec3::new(start, 0.0, 0.0)];
    let motion = Motion::new(&system, positions, vec![DQuat::IDENTITY; 2]);
    (system, drive, motion)
}

/// Driven at the wall it stops against it, wherever it starts and however
/// far it is told to go; driven back it goes; told nothing, or to watch
/// another pair, it goes through.
#[test]
fn a_drive_stops_where_bodies_touch() {
    for (start, to) in [(0.0, 10.0), (-3.0, 4.5), (3.5, 100.0)] {
        let (_, drive, mut motion) = slider_and_wall(start);
        motion.stop_at_contact(Some(Vec::new()));
        let frame = motion.drive_to(&[(drive, to)]);
        assert!(!frame.reached, "from {start}: {frame:?}");
        assert!(
            (frame.values[0] - 4.0).abs() < 1e-6,
            "from {start}: {frame:?}"
        );
        assert_eq!(frame.touching, vec![(0, 1)]);
        let back = motion.drive_to(&[(drive, 1.0)]);
        assert!(
            back.reached && back.touching.is_empty(),
            "back from {start}: {back:?}"
        );
    }
    let (_, drive, mut motion) = slider_and_wall(0.0);
    let through = motion.drive_to(&[(drive, 10.0)]);
    assert!(through.reached, "unwatched: {through:?}");
    let (_, drive, mut motion) = slider_and_wall(0.0);
    motion.stop_at_contact(Some(vec![(1, 1)]));
    assert!(
        motion.drive_to(&[(drive, 10.0)]).reached,
        "another pair watched"
    );
}

/// Into the wall when it starts, it can come out, and goes no deeper.
#[test]
fn bodies_into_each_other_at_the_start_may_part_and_go_no_deeper() {
    let (_, drive, mut motion) = slider_and_wall(4.4);
    motion.stop_at_contact(Some(vec![(0, 1)]));
    let deeper = motion.drive_to(&[(drive, 6.0)]);
    assert!(
        !deeper.reached && (deeper.values[0] - 4.4).abs() < 1e-6,
        "{deeper:?}"
    );
    let out = motion.drive_to(&[(drive, 2.0)]);
    assert!(out.reached && out.touching.is_empty(), "{out:?}");
}

/// An arm on a hinge, turned at a block: it stops where its end touches it.
#[test]
fn a_turning_arm_stops_at_a_block() {
    use gcs::rigid3d::{Constraint, ConstraintKind, Coordinate, Frame, Joint, Motion};
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Constraint::new(ConstraintKind::Fixed {
        body: 0,
        position: DVec3::ZERO,
        orientation: Some(DQuat::IDENTITY),
    }));
    let at = Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    let hinge = system.add_constraint(Constraint::joint(0, at, 1, at, Joint::Revolute));
    let drive = system.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 0.0));
    // The arm: a rod along x, 4 long, 0.2 thick. The block: from y = 1 up,
    // at x from 2 to 3.
    let rod = Shape::Capsule {
        a: DVec3::new(0.5, 0.0, 0.0),
        b: DVec3::new(4.0, 0.0, 0.0),
        radius: 0.1,
    };
    let block = Shape::Cuboid {
        center: DVec3::new(2.5, 2.0, 0.0),
        half: DVec3::new(0.5, 1.0, 1.0),
        rotation: DQuat::IDENTITY,
    };
    system.set_shapes(0, vec![block]);
    system.set_shapes(1, vec![rod]);
    let mut motion = Motion::new(&system, vec![DVec3::ZERO; 2], vec![DQuat::IDENTITY; 2]);
    motion.stop_at_contact(Some(Vec::new()));
    let frame = motion.drive_to(&[(drive, 1.5)]);
    assert!(!frame.reached, "{frame:?}");
    // Where it stops, the rod's surface meets the block's lower face: they
    // touch, and the arm has turned between a fifth and a half of a radian.
    let (positions, rotations) = motion.poses();
    let c = clearance(motion.system(), &positions, &rotations, 0, 1).unwrap();
    assert!(c.distance.abs() < 1e-5, "{}", c.distance);
    assert!(frame.values[0] > 0.2 && frame.values[0] < 0.5, "{frame:?}");
    assert_eq!(frame.touching, vec![(0, 1)]);
}

/// A ball on a slider along x, nothing driving it, and a wall at x = 5 to 6:
/// the motion, the ball at `start`.
fn free_slider(start: f64) -> gcs::rigid3d::Motion {
    use gcs::rigid3d::{Constraint, ConstraintKind, Frame, Joint, Motion};
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Constraint::new(ConstraintKind::Fixed {
        body: 0,
        position: DVec3::ZERO,
        orientation: Some(DQuat::IDENTITY),
    }));
    let along_x = Frame::new(
        DVec3::ZERO,
        DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2),
    );
    system.add_constraint(Constraint::joint(0, along_x, 1, along_x, Joint::Prismatic));
    let wall = Shape::Cuboid {
        center: DVec3::new(5.5, 0.0, 0.0),
        half: DVec3::new(0.5, 2.0, 2.0),
        rotation: DQuat::IDENTITY,
    };
    system.set_shapes(0, vec![wall]);
    system.set_shapes(1, vec![ball(1.0)]);
    let positions = vec![DVec3::ZERO, DVec3::new(start, 0.0, 0.0)];
    Motion::new(&system, positions, vec![DQuat::IDENTITY; 2])
}

/// Dragged at the wall, by one jump far past it or by small steps, the ball
/// stops against it, and says so; dragged back it goes; told nothing, it goes
/// through.
#[test]
fn a_drag_stops_where_bodies_touch() {
    use gcs::rigid3d::{Cursor, Grip};
    let grip = Grip {
        body: 1,
        point: DVec3::ZERO,
    };
    let x = |motion: &gcs::rigid3d::Motion| motion.poses().0[1].x;
    // One jump: through the wall's place and out the far side.
    let mut motion = free_slider(0.0);
    motion.stop_at_contact(Some(Vec::new()));
    let frame = motion.drag_to(&[(grip, Cursor::At(DVec3::new(20.0, 0.0, 0.0)))]);
    assert!(!frame.reached, "{frame:?}");
    assert!((x(&motion) - 4.0).abs() < 1e-6, "{}", x(&motion));
    assert!((frame.tracking_error - 16.0).abs() < 1e-6, "{frame:?}");
    assert_eq!(motion.touching(), vec![(0, 1)]);
    // Back: free again.
    let back = motion.drag_to(&[(grip, Cursor::At(DVec3::new(1.0, 0.0, 0.0)))]);
    assert!(back.reached && (x(&motion) - 1.0).abs() < 1e-9, "{back:?}");
    assert!(motion.touching().is_empty());
    // Small steps up to it and on.
    let mut motion = free_slider(0.0);
    motion.stop_at_contact(Some(vec![(0, 1)]));
    for k in 1..=30 {
        motion.drag_to(&[(grip, Cursor::At(DVec3::new(0.25 * f64::from(k), 0.0, 0.0)))]);
        assert!(x(&motion) <= 4.0 + 1e-9, "step {k}: {}", x(&motion));
    }
    assert!((x(&motion) - 4.0).abs() < 1e-6, "{}", x(&motion));
    // Not watched, it goes where it is dragged (a far cursor in a few
    // frames, as a drag goes).
    let mut motion = free_slider(0.0);
    let reached = (0..20).any(|_| {
        motion
            .drag_to(&[(grip, Cursor::At(DVec3::new(20.0, 0.0, 0.0)))])
            .reached
    });
    assert!(
        reached && (x(&motion) - 20.0).abs() < 1e-9,
        "{}",
        x(&motion)
    );
    assert!(motion.touching().is_empty());
}
