//! The fixtures of the benchmarks (`benches/solve.rs`), shared with the gate
//! on the work they take (`tests/work.rs`).
#![allow(dead_code)]

use gcs::constraint::Constraint;
use gcs::entity::{EntityId, PointRef};
use gcs::rigid3d::{Constraint as Mate, ConstraintSystem, Coordinate, Frame, Joint};
use gcs::space3d::constraint::SpaceConstraint;
use gcs::space3d::SpaceSketch;
use gcs::Sketch;
use glam::{DQuat, DVec3};

pub const WIDTH: f64 = 4.0;
pub const HEIGHT: f64 = 3.0;

/// Where a rectangle's origin corner is held.
pub enum Anchor {
    /// Pinned at its authored position.
    Fixed,
    /// Coincident with a point of an earlier rectangle.
    At(PointRef),
}

/// Add one rectangle with its origin corner at `(ox, oy)`; returns the id
/// of its bottom line.
pub fn push_rectangle(sk: &mut Sketch, ox: f64, oy: f64, anchor: Anchor) -> EntityId {
    let origin = sk.add_point(ox, oy);
    let bottom = sk.add_line(ox, oy, ox + WIDTH, oy);
    let right = sk.add_line(ox + WIDTH, oy, ox + WIDTH, oy + HEIGHT);
    let top = sk.add_line(ox + WIDTH, oy + HEIGHT, ox, oy + HEIGHT);
    let left = sk.add_line(ox, oy + HEIGHT, ox, oy);

    let anchored = match anchor {
        Anchor::Fixed => Constraint::fix_point(origin, ox, oy),
        Anchor::At(point) => Constraint::coincident(PointRef::Point(origin), point),
    };
    sk.add_constraint(anchored);
    sk.add_constraint(Constraint::coincident(
        PointRef::LineStart(bottom),
        PointRef::Point(origin),
    ));
    for (end, start) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
        sk.add_constraint(Constraint::coincident(
            PointRef::LineEnd(end),
            PointRef::LineStart(start),
        ));
    }
    sk.add_constraint(Constraint::Horizontal(bottom));
    sk.add_constraint(Constraint::Horizontal(top));
    sk.add_constraint(Constraint::Vertical(right));
    sk.add_constraint(Constraint::Vertical(left));
    sk.add_constraint(Constraint::LineLength {
        line: bottom,
        length: WIDTH,
    });
    sk.add_constraint(Constraint::LineLength {
        line: right,
        length: HEIGHT,
    });
    bottom
}

/// `count` rectangles in one connected component, authored at the solution.
pub fn rectangle_chain(count: usize) -> Sketch {
    let mut sk = Sketch::new();
    let mut previous: Option<EntityId> = None;
    for i in 0..count {
        let anchor = match previous {
            None => Anchor::Fixed,
            Some(bottom) => Anchor::At(PointRef::LineEnd(bottom)),
        };
        previous = Some(push_rectangle(&mut sk, i as f64 * WIDTH, 0.0, anchor));
    }
    sk
}

/// `count` independent rectangles, authored at the solution.
pub fn rectangle_field(count: usize) -> Sketch {
    let mut sk = Sketch::new();
    for i in 0..count {
        let (col, row) = ((i % 20) as f64, (i / 20) as f64);
        push_rectangle(&mut sk, col * 10.0, row * 10.0, Anchor::Fixed);
    }
    sk
}

/// `count` rectangles in one component for a drag: the first one's corner
/// fixed at the origin, each next one hanging off the previous one's
/// bottom-right corner, sides horizontal and vertical, and no dimension —
/// or, `braced`, each rectangle's diagonal held at its length. Returns the
/// sketch and its far top-right corner.
pub fn drag_chain(count: usize, braced: bool) -> (Sketch, PointRef) {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Point(origin), 0.0, 0.0));
    let mut corner = PointRef::Point(origin);
    let mut far = corner;
    for i in 0..count {
        let x = i as f64 * WIDTH;
        let bottom = sk.add_line(x, 0.0, x + WIDTH, 0.0);
        let right = sk.add_line(x + WIDTH, 0.0, x + WIDTH, HEIGHT);
        let top = sk.add_line(x + WIDTH, HEIGHT, x, HEIGHT);
        let left = sk.add_line(x, HEIGHT, x, 0.0);
        sk.add_constraint(Constraint::Coincident(PointRef::LineStart(bottom), corner));
        for (end, start) in [(bottom, right), (right, top), (top, left), (left, bottom)] {
            sk.add_constraint(Constraint::Coincident(
                PointRef::LineEnd(end),
                PointRef::LineStart(start),
            ));
        }
        sk.add_constraint(Constraint::Horizontal(bottom));
        sk.add_constraint(Constraint::Horizontal(top));
        sk.add_constraint(Constraint::Vertical(right));
        sk.add_constraint(Constraint::Vertical(left));
        if braced {
            sk.add_constraint(Constraint::point_distance(
                PointRef::LineStart(bottom),
                PointRef::LineEnd(right),
                WIDTH.hypot(HEIGHT),
            ));
        }
        corner = PointRef::LineEnd(bottom);
        far = PointRef::LineEnd(right);
    }
    (sk, far)
}

/// The fixture knocked off its solution by `amp` (deterministic).
pub fn drifted(mut sk: Sketch, amp: f64) -> Sketch {
    sk.drift_free_params(amp, 7);
    sk
}

pub fn parameter_count(sk: &Sketch) -> usize {
    sk.params_snapshot().len()
}

/// Earlier points each truss point is tied to by a distance: its three
/// predecessors, which make it rigid, plus one brace further back.
///
/// The brace is a redundant (consistent) equation and it is there on
/// purpose. Without it the truss is a serial chain in which every point
/// hangs off the three before it, and errors amplify along the chain: from
/// a 0.05 perturbation the solver needs 5 iterations at 20 points, 17 at
/// 120, and does not converge within 100 at 160 or 260. That is a
/// conditioning case for the step control to win later, not a stable
/// timing fixture. With the brace every size converges in 4–5 iterations.
pub const TRUSS_TIES: [usize; 4] = [1, 2, 3, 5];

/// A braced 3D truss of points tied together by distances (see
/// [`TRUSS_TIES`]), its first five points fixed. One connected component of
/// `3 * points` parameters, authored at the solution.
pub fn truss(points: usize) -> SpaceSketch {
    // A helix keeps consecutive points well apart and never coplanar.
    let position = |i: usize| {
        let t = i as f64 * 0.9;
        DVec3::new(2.0 * t.cos(), 2.0 * t.sin(), 0.7 * i as f64)
    };
    let mut sk = SpaceSketch::new();
    let ids: Vec<usize> = (0..points)
        .map(|i| {
            let p = position(i);
            sk.add_point(p.x, p.y, p.z)
        })
        .collect();
    let anchored = TRUSS_TIES.into_iter().max().unwrap_or(0);
    for &id in &ids[..anchored] {
        sk.fix_entity(id);
    }
    for i in anchored..points {
        for back in TRUSS_TIES {
            let distance = (position(i) - position(i - back)).length();
            sk.add_constraint(SpaceConstraint::point_distance(
                ids[i],
                ids[i - back],
                distance,
            ));
        }
    }
    sk
}

/// A system holding only the grounded body 0.
pub fn ground() -> ConstraintSystem {
    let mut system = ConstraintSystem::with_components(1);
    system.add_constraint(Mate::fixed_with_orientation(
        0,
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    system
}

/// Ground plus `bodies` rigid bodies, each mated to the previous one by two
/// coincident pairs and one angle (six equations for its six freedoms).
pub fn assembly_chain(bodies: usize) -> ConstraintSystem {
    let mut system = ground();
    for i in 0..bodies {
        let base = system.num_components - 1;
        let body = system.num_components;
        system.num_components += 1;
        let id = 10 + i * 10;
        system.add_constraint(Mate::coincident(
            id,
            base,
            DVec3::new(3.0, 0.0, 0.0),
            body,
            DVec3::ZERO,
        ));
        system.add_constraint(Mate::coincident(
            id + 1,
            base,
            DVec3::new(5.0, 0.0, 0.0),
            body,
            DVec3::new(2.0, 0.0, 0.0),
        ));
        system.add_constraint(Mate::angle(
            id + 2,
            base,
            DVec3::new(0.0, 1.0, 0.0),
            body,
            DVec3::new(0.0, 0.0, 1.0),
            std::f64::consts::FRAC_PI_2,
        ));
    }
    system
}

/// Ground plus `bodies` rigid bodies, each pinned to the ground by three
/// coincident pairs (nine consistent equations for its six freedoms).
pub fn assembly_star(bodies: usize) -> ConstraintSystem {
    let mut system = ground();
    for i in 0..bodies {
        let body = system.num_components;
        system.num_components += 1;
        let t = DVec3::new((i % 5) as f64 * 8.0, (i / 5) as f64 * 6.0, 1.0);
        let id = 10 + i * 10;
        let pairs = [
            (t, DVec3::ZERO),
            (t + DVec3::new(2.0, 0.0, 0.0), DVec3::new(2.0, 0.0, 0.0)),
            (t + DVec3::new(0.0, 3.0, 1.0), DVec3::new(0.0, 3.0, 1.0)),
        ];
        for (k, (world, local)) in pairs.into_iter().enumerate() {
            system.add_constraint(Mate::coincident(id + k, 0, world, body, local));
        }
    }
    system
}

/// Ground plus three bodies a storey, two arms and what they carry, all arms turned
/// to `angle`: the system, where the bodies are, and the drive of the first arm.
pub fn assembly_tower(
    storeys: usize,
    angle: f64,
) -> (ConstraintSystem, Vec<DVec3>, Vec<DQuat>, usize) {
    let (x, y) = (DVec3::X, DVec3::Y * 2.0);
    let turned = DQuat::from_rotation_z(angle);
    let at = |p| Frame::new(p, DQuat::IDENTITY);
    let mut system = ground();
    let (mut positions, mut rotations) = (vec![DVec3::ZERO], vec![DQuat::IDENTITY]);
    let hinge = |a, p, b, q| Mate::joint(1, a, at(p), b, at(q), Joint::Revolute);
    let first = system.add_constraint(hinge(0, DVec3::ZERO, 1, DVec3::ZERO));
    for storey in 0..storeys {
        let (left, right, rung) = (3 * storey + 1, 3 * storey + 2, 3 * storey + 3);
        let below = if storey == 0 { 0 } else { left - 1 };
        let base = turned * x * storey as f64;
        positions.extend([base, base + y, base + turned * x]);
        rotations.extend([turned, turned, DQuat::IDENTITY]);
        system.num_components += 3;
        if storey > 0 {
            system.add_constraint(hinge(below, DVec3::ZERO, left, DVec3::ZERO));
            system.add_constraint(Mate::parallel(2, left - 3, x, left, x));
        }
        system.add_constraint(hinge(below, y, right, DVec3::ZERO));
        system.add_constraint(hinge(left, x, rung, DVec3::ZERO));
        system.add_constraint(hinge(right, x, rung, y));
    }
    let drive = system.add_constraint(Mate::drive(3, first, Coordinate::Angle, angle));
    (system, positions, rotations, drive)
}
