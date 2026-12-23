//! Interference and clearance of the bodies of an assembly (C-22): the
//! distance of two convex shapes, or how far they go into each other, against
//! what their own geometry says; on random convex hulls, against a
//! certificate (the two points are on their shapes and a plane between them
//! holds each to its side, so nothing is nearer); which bodies of a system go
//! into each other, as it is edited and renumbered.

use gcs::rigid3d::{clearance, interference, ConstraintSystem, Mesh, Shape};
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

/// A random convex hull of eight points within `scale` of its origin.
fn random_hull(rng: &mut Stream, scale: f64) -> Shape {
    Shape::Hull {
        points: (0..8).map(|_| rng.point(scale)).collect(),
    }
}

/// A random turn.
fn random_turn(rng: &mut Stream) -> DQuat {
    let q = DQuat::from_xyzw(
        rng.next() - 0.5,
        rng.next() - 0.5,
        rng.next() - 0.5,
        rng.next() - 0.5,
    );
    q.normalize()
}

/// A box as a mesh: twelve triangles, counter-clockwise seen from outside.
fn box_mesh(least: DVec3, most: DVec3) -> Mesh {
    let corner = |i: usize| {
        let pick = |bit: usize, k: usize| if i & bit == 0 { least[k] } else { most[k] };
        DVec3::new(pick(1, 0), pick(2, 1), pick(4, 2))
    };
    let quads = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let triangles = (quads.iter())
        .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
        .collect();
    Mesh::new((0..8).map(corner).collect(), triangles).unwrap()
}

/// A polygon (counter-clockwise, with the triangles it is cut into) drawn up
/// from z = 0 to `height`.
fn extruded(polygon: &[[f64; 2]], cut: &[[usize; 3]], height: f64) -> Mesh {
    let n = polygon.len();
    let points = (0..2 * n)
        .map(|i| {
            let [x, y] = polygon[i % n];
            DVec3::new(x, y, if i < n { 0.0 } else { height })
        })
        .collect();
    let mut triangles = Vec::new();
    for &[a, b, c] in cut {
        triangles.push([n + a, n + b, n + c]);
        triangles.push([a, c, b]);
    }
    for i in 0..n {
        let j = (i + 1) % n;
        triangles.push([i, j, n + j]);
        triangles.push([i, n + j, n + i]);
    }
    Mesh::new(points, triangles).unwrap()
}

/// A U, one high, its notch x 1 to 2 and y 1 to 2, open at y = 2.
fn u_mesh() -> Mesh {
    let polygon = [
        [0.0, 0.0],
        [3.0, 0.0],
        [3.0, 1.0],
        [3.0, 2.0],
        [2.0, 2.0],
        [2.0, 1.0],
        [1.0, 1.0],
        [1.0, 2.0],
        [0.0, 2.0],
        [0.0, 1.0],
    ];
    let cut = [
        [0, 1, 2],
        [0, 2, 5],
        [0, 5, 6],
        [0, 6, 9],
        [2, 3, 4],
        [2, 4, 5],
        [9, 6, 7],
        [9, 7, 8],
    ];
    extruded(&polygon, &cut, 1.0)
}

/// Two bodies, the first carrying `a` and the second `b`, the second at
/// `at` turned by `turn`: their clearance.
fn apart(a: Vec<Shape>, b: Vec<Shape>, at: DVec3, turn: DQuat) -> gcs::rigid3d::Clearance {
    let mut system = ConstraintSystem::with_components(2);
    assert!(system.set_shapes(0, a));
    assert!(system.set_shapes(1, b));
    clearance(&system, &[DVec3::ZERO, at], &[DQuat::IDENTITY, turn], 0, 1).unwrap()
}

/// A box given as a mesh is as far from things, and as far into them face
/// on, as the box itself; a ball inside it is as deep as it is in the box.
#[test]
fn a_box_as_a_mesh_is_where_the_box_is() {
    let (least, most) = (DVec3::new(-1.0, -0.5, -2.0), DVec3::new(1.0, 0.5, 2.0));
    let mesh = vec![Shape::Mesh(box_mesh(least, most))];
    let cuboid = vec![Shape::Cuboid {
        center: DVec3::ZERO,
        half: DVec3::new(1.0, 0.5, 2.0),
        rotation: DQuat::IDENTITY,
    }];
    let mut rng = Stream(0x2545_F491_4F6C_DD1D);
    let mut checked = 0;
    for _ in 0..300 {
        let other = vec![random_hull(&mut rng, 0.8)];
        let at = DVec3::new(
            rng.next() * 8.0 - 4.0,
            rng.next() * 8.0 - 4.0,
            rng.next() * 10.0 - 5.0,
        );
        let turn = random_turn(&mut rng);
        let by_box = apart(cuboid.clone(), other.clone(), at, turn);
        let by_mesh = apart(mesh.clone(), other, at, turn);
        if by_box.distance > 1e-6 {
            checked += 1;
            assert!(
                (by_box.distance - by_mesh.distance).abs() < 1e-9,
                "{at}: {by_box:?} {by_mesh:?}"
            );
        } else if by_box.distance < -1e-6 {
            assert!(by_mesh.distance < 0.0, "{at}: {by_box:?} {by_mesh:?}");
        }
    }
    assert!(checked > 150, "{checked}");
    // A ball pressed 0.1 into the top face, and a box 0.25 into the side.
    let pressed = apart(
        mesh.clone(),
        vec![ball(0.5)],
        DVec3::new(0.2, 0.1, 2.4),
        DQuat::IDENTITY,
    );
    assert!((pressed.distance + 0.1).abs() < 1e-9, "{pressed:?}");
    let small = vec![Shape::Mesh(box_mesh(DVec3::splat(-0.3), DVec3::splat(0.3)))];
    let side = apart(
        mesh.clone(),
        small,
        DVec3::new(1.05, 0.0, 0.0),
        DQuat::IDENTITY,
    );
    assert!((side.distance + 0.25).abs() < 1e-9, "{side:?}");
    // A ball within, its centre 0.5 from the nearest face: that deep (no
    // point of it is deeper; to part them takes 0.8).
    let small_ball = vec![gcs::rigid3d::Shape::Sphere {
        center: DVec3::ZERO,
        radius: 0.3,
    }];
    let inside = apart(
        mesh.clone(),
        small_ball,
        DVec3::new(0.1, 0.0, 1.0),
        DQuat::IDENTITY,
    );
    assert!((inside.distance + 0.5).abs() < 1e-9, "{inside:?}");
    // Near the top only, its centre 0.2 below it: its far side, 0.15
    // further, is deepest.
    let near_top = apart(
        mesh.clone(),
        vec![ball(0.15)],
        DVec3::new(0.0, 0.0, 1.8),
        DQuat::IDENTITY,
    );
    assert!((near_top.distance + 0.35).abs() < 1e-9, "{near_top:?}");
}

/// A ball in the notch of a U is as far from it as from the notch's sides,
/// where the U's hull would have it inside; a bar through the notch is
/// clear of it, and one through its arm is as far into it as the arm's
/// corner is into the bar.
#[test]
fn a_part_that_is_not_convex_is_where_it_is() {
    let u = vec![Shape::Mesh(u_mesh())];
    let hull = vec![Shape::Hull {
        points: u_mesh().points().to_vec(),
    }];
    let at = DVec3::new(1.5, 1.6, 0.5);
    let notch = apart(u.clone(), vec![ball(0.3)], at, DQuat::IDENTITY);
    assert!((notch.distance - 0.2).abs() < 1e-9, "{notch:?}");
    let by_hull = apart(hull, vec![ball(0.3)], at, DQuat::IDENTITY);
    assert!(by_hull.distance < 0.0, "{by_hull:?}");
    let bar = |x0: f64, x1: f64| {
        vec![Shape::Mesh(box_mesh(
            DVec3::new(x0, 1.2, -1.0),
            DVec3::new(x1, 3.0, 2.0),
        ))]
    };
    let through = apart(u.clone(), bar(1.2, 1.8), DVec3::ZERO, DQuat::IDENTITY);
    assert!((through.distance - 0.2).abs() < 1e-9, "{through:?}");
    let into = apart(u.clone(), bar(0.9, 1.5), DVec3::ZERO, DQuat::IDENTITY);
    assert!((into.distance + 0.1).abs() < 1e-9, "{into:?}");
}

/// Against random hulls about it, the mesh's tree finds the triangle a
/// search of every triangle finds; a hull clear of every triangle and
/// inside is found inside.
#[test]
fn a_mesh_is_as_far_as_its_nearest_triangle() {
    let u = u_mesh();
    let each: Vec<Shape> = (u.triangles().iter())
        .map(|t| Shape::Hull {
            points: t.iter().map(|&i| u.points()[i]).collect(),
        })
        .collect();
    let mesh = vec![Shape::Mesh(u)];
    let mut rng = Stream(0x5851_F42D_4C95_7F2D);
    let (mut checked, mut inside) = (0, 0);
    // The U is three boxes: its foot and two arms.
    let in_u = |p: DVec3| {
        let in_box = |x0: f64, x1: f64, y0: f64, y1: f64| {
            (x0..=x1).contains(&p.x) && (y0..=y1).contains(&p.y) && (0.0..=1.0).contains(&p.z)
        };
        in_box(0.0, 3.0, 0.0, 1.0) || in_box(0.0, 1.0, 1.0, 2.0) || in_box(2.0, 3.0, 1.0, 2.0)
    };
    for _ in 0..400 {
        let other = vec![random_hull(&mut rng, 0.4)];
        let at = DVec3::new(
            rng.next() * 5.0 - 1.0,
            rng.next() * 4.0 - 1.0,
            rng.next() * 3.0 - 1.0,
        );
        let turn = random_turn(&mut rng);
        let every = apart(each.clone(), other.clone(), at, turn);
        if every.distance > 1e-6 {
            let by_tree = apart(mesh.clone(), other.clone(), at, turn);
            // Clear of every triangle: outside, as far as the nearest; or
            // inside, all of it.
            let Shape::Hull { points } = &other[0] else {
                unreachable!()
            };
            if in_u(at + turn * points[0]) {
                inside += 1;
                assert!(by_tree.distance < 0.0, "{at}: {every:?} {by_tree:?}");
            } else {
                checked += 1;
                assert!(
                    (every.distance - by_tree.distance).abs() < 1e-9,
                    "{at}: {every:?} {by_tree:?}"
                );
            }
        }
    }
    assert!(inside > 0, "{inside}");
    assert!(checked > 200, "{checked}");
}

/// What is not a closed surface wound alike, enclosing a volume, is
/// refused, and so is a shape that has it.
#[test]
fn a_mesh_that_is_not_right_is_refused() {
    let good = box_mesh(DVec3::ZERO, DVec3::ONE);
    let (points, triangles) = (good.points().to_vec(), good.triangles().to_vec());
    let open = triangles[1..].to_vec();
    assert!(Mesh::new(points.clone(), open)
        .unwrap_err()
        .contains("closed"));
    let inside_out: Vec<[usize; 3]> = triangles.iter().map(|&[a, b, c]| [a, c, b]).collect();
    assert!(Mesh::new(points.clone(), inside_out)
        .unwrap_err()
        .contains("counter-clockwise"));
    let mut far = triangles.clone();
    far[0][0] = 8;
    assert!(Mesh::new(points.clone(), far)
        .unwrap_err()
        .contains("does not have"));
    let mut twice = triangles.clone();
    twice[0][1] = twice[0][0];
    assert!(Mesh::new(points.clone(), twice).is_err());
    assert!(Mesh::new(Vec::new(), triangles.clone()).is_err());
    let mut nan = points.clone();
    nan[3].y = f64::NAN;
    assert!(Mesh::new(nan, triangles).is_err());
}

/// A ball on a slider down the U's notch stops on the notch's floor, where
/// the U's hull would not let it move at all.
#[test]
fn a_drag_stops_in_the_notch() {
    use gcs::rigid3d::{Constraint, ConstraintKind, Cursor, Frame, Grip, Joint, Motion};
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Constraint::new(ConstraintKind::Fixed {
        body: 0,
        position: DVec3::ZERO,
        orientation: Some(DQuat::IDENTITY),
    }));
    // A prismatic joint slides along Z of its frames: here turned onto y.
    let onto_y = DQuat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
    let line = Frame::new(DVec3::new(1.5, 0.0, 0.5), onto_y);
    let ball_frame = Frame::new(DVec3::ZERO, onto_y);
    system.add_constraint(Constraint::joint(0, line, 1, ball_frame, Joint::Prismatic));
    system.set_shapes(0, vec![Shape::Mesh(u_mesh())]);
    system.set_shapes(1, vec![ball(0.3)]);
    let start = vec![DVec3::ZERO, DVec3::new(1.5, 1.6, 0.5)];
    let mut motion = Motion::new(&system, start, vec![DQuat::IDENTITY; 2]);
    motion.stop_at_contact(Some(Vec::new()));
    let grip = Grip {
        body: 1,
        point: DVec3::ZERO,
    };
    let frame = motion.drag_to(&[(grip, Cursor::At(DVec3::new(1.5, -5.0, 0.5)))]);
    assert!(!frame.reached, "{frame:?}");
    let y = motion.poses().0[1].y;
    assert!((y - 1.3).abs() < 1e-6, "{y}");
    assert_eq!(motion.touching(), vec![(0, 1)]);
}

/// A ball of radius one as a mesh: an icosahedron, each triangle cut in four
/// `levels` times, its corners put out onto the sphere.
fn icosphere(levels: usize) -> Mesh {
    let t = (1.0 + 5f64.sqrt()) / 2.0;
    let mut points: Vec<DVec3> = [
        [-1.0, t, 0.0],
        [1.0, t, 0.0],
        [-1.0, -t, 0.0],
        [1.0, -t, 0.0],
        [0.0, -1.0, t],
        [0.0, 1.0, t],
        [0.0, -1.0, -t],
        [0.0, 1.0, -t],
        [t, 0.0, -1.0],
        [t, 0.0, 1.0],
        [-t, 0.0, -1.0],
        [-t, 0.0, 1.0],
    ]
    .iter()
    .map(|&p| DVec3::from(p).normalize())
    .collect();
    let mut triangles: Vec<[usize; 3]> = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    for _ in 0..levels {
        let mut middles = std::collections::HashMap::new();
        let mut middle = |a: usize, b: usize, points: &mut Vec<DVec3>| {
            *middles.entry((a.min(b), a.max(b))).or_insert_with(|| {
                points.push(((points[a] + points[b]) * 0.5).normalize());
                points.len() - 1
            })
        };
        let mut finer = Vec::new();
        for [a, b, c] in triangles {
            let ab = middle(a, b, &mut points);
            let bc = middle(b, c, &mut points);
            let ca = middle(c, a, &mut points);
            finer.extend([[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]);
        }
        triangles = finer;
    }
    Mesh::new(points, triangles).unwrap()
}

/// Two fine balls as meshes, 0.0967 into each other as balls: the deepest
/// corner of one in the other is nearly that deep, and not deeper; apart,
/// they are as far as balls less what their facets cut off.
#[test]
fn two_meshes_go_into_each_other_by_their_deepest_corner() {
    let sphere = vec![Shape::Mesh(icosphere(3))];
    let at = DVec3::new(1.9, 0.1, 0.05);
    let into = apart(sphere.clone(), sphere.clone(), at, DQuat::IDENTITY);
    let as_balls = 2.0 - at.length();
    assert!(
        -into.distance > 0.9 * as_balls && -into.distance <= as_balls,
        "{into:?} {as_balls}"
    );
    let away = DVec3::new(2.5, 0.1, 0.05);
    let clear = apart(sphere.clone(), sphere, away, DQuat::IDENTITY);
    let as_balls = away.length() - 2.0;
    assert!(
        clear.distance >= as_balls && clear.distance < as_balls + 0.01,
        "{clear:?} {as_balls}"
    );
}
