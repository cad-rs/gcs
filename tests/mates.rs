//! Mates between faces (P7.2).
//!
//! Whether a mate holds is read from the two faces in the world: how far their
//! planes, axes and centres are from each other, and which way they run.

use std::f64::consts::PI;

use gcs::rigid3d::{
    assembly_conflicts, assembly_freedoms, assembly_sensitivities, assembly_what_if,
    diagnose_assembly, AssemblyError, Constraint, ConstraintKind, ConstraintSolver,
    ConstraintSystem, Face, PoseSolveResult, Relation,
};
use gcs::{Motion3, SolveStatus, Verdict};
use glam::{DQuat, DVec3};

const O: DVec3 = DVec3::ZERO;
const X: DVec3 = DVec3::X;
const Z: DVec3 = DVec3::Z;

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

    /// A face of each kind somewhere on a body, the round ones of these radii.
    fn faces(&mut self, radius: f64) -> [Face; 3] {
        let (normal, axis) = (self.vec(1.0), self.vec(1.0));
        [
            plane(self.vec(2.0), normal),
            cylinder(self.vec(2.0), axis, radius),
            sphere(self.vec(2.0), radius),
        ]
    }
}

fn plane(origin: DVec3, normal: DVec3) -> Face {
    Face::Plane { origin, normal }
}

fn cylinder(origin: DVec3, axis: DVec3, radius: f64) -> Face {
    Face::Cylinder {
        origin,
        axis,
        radius,
    }
}

fn sphere(center: DVec3, radius: f64) -> Face {
    Face::Sphere { center, radius }
}

/// The ground and a body, with mates between them.
fn mated(mates: &[(Face, Face, Relation, bool)]) -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(2);
    s.add_constraint(Constraint::fixed_with_orientation(0, 0, O, DQuat::IDENTITY));
    for (k, &(face1, face2, relation, flipped)) in mates.iter().enumerate() {
        let kind = ConstraintKind::Mate {
            body1: 0,
            face1,
            body2: 1,
            face2,
            relation,
            flipped,
        };
        s.add_constraint(Constraint::new(1 + k, kind));
    }
    s
}

fn solve(s: &ConstraintSystem, pos: DVec3, rot: DQuat) -> PoseSolveResult {
    ConstraintSolver::new().solve_from(s, vec![O, pos], vec![DQuat::IDENTITY, rot])
}

/// A face in the world: its kind, where it is, its direction, its radius.
fn placed(face: Face, r: &PoseSolveResult, body: usize) -> (usize, DVec3, DVec3, f64) {
    let at = |p: DVec3| r.positions[body] + r.rotations[body] * p;
    let along = |d: DVec3| (r.rotations[body] * d).normalize();
    match face {
        Face::Plane { origin, normal } => (0, at(origin), along(normal), 0.0),
        Face::Cylinder {
            origin,
            axis,
            radius,
        } => (1, at(origin), along(axis), radius),
        Face::Sphere { center, radius } => (2, at(center), O, radius),
    }
}

/// How far the mate is from holding.
fn off(a: Face, b: Face, relation: Relation, flipped: bool, r: &PoseSolveResult) -> f64 {
    let (mut a, mut b) = (placed(a, r, 0), placed(b, r, 1));
    let asked = (a.0, b.0);
    if a.0 > b.0 {
        (a, b) = (b, a);
    }
    let ((i, p, u, ra), (k, q, v, rb)) = (a, b);
    let across = |d: DVec3| (d - u * u.dot(d)).length();
    let side = if flipped { -1.0 } else { 1.0 };
    // Outside of each other, or the smaller inside.
    let round = |far: f64, gap: f64| {
        if flipped {
            (far - ((ra - rb).abs() - gap)).abs()
        } else {
            (far - (ra + rb + gap)).abs()
        }
    };
    match (relation, i, k) {
        (Relation::Touch { gap }, 0, 0) => {
            assert_eq!(asked, (0, 0));
            (u.dot(q - p) - gap).abs() + (u + v * side).length()
        }
        (Relation::Touch { gap }, 0, 1) => (side * u.dot(q - p) - rb - gap).abs() + u.dot(v).abs(),
        (Relation::Touch { gap }, 0, _) => (side * u.dot(q - p) - rb - gap).abs(),
        (Relation::Touch { gap }, 1, 1) => round(across(q - p), gap) + u.cross(v).length(),
        (Relation::Touch { gap }, 1, _) => round(across(q - p), gap),
        (Relation::Touch { gap }, _, _) => round((q - p).length(), gap),
        (Relation::Concentric, 1, 1) => across(q - p) + (u - v * side).length(),
        (Relation::Concentric, 1, _) => across(q - p),
        (Relation::Concentric, _, _) => (q - p).length(),
        (Relation::Angle { angle }, _, _) => {
            let v = v * side;
            (u.cross(v).length().atan2(u.dot(v)) - angle).abs()
        }
    }
}

/// Every mate there is, from any pose, with the faces in either order.
#[test]
fn a_face_goes_to_a_face_from_anywhere() {
    let mut g = Spread(5);
    let relations = [
        Relation::Touch { gap: 0.0 },
        Relation::Touch { gap: 0.2 },
        Relation::Concentric,
        Relation::Angle { angle: 0.0 },
        Relation::Angle { angle: 0.7 },
        Relation::Angle { angle: PI },
    ];
    let (mut checked, mut most, mut all) = (0, 0, 0);
    for relation in relations {
        for (i, k) in (0..3).flat_map(|i| (0..3).map(move |k| (i, k))) {
            for flipped in [false, true] {
                for _ in 0..40 {
                    let (a, b) = (g.faces(0.5)[i], g.faces(1.3)[k]);
                    let mates = [(a, b, relation, flipped)];
                    let s = mated(&mates);
                    let count = s.constraints[1].dof_removed();
                    if count == 0 {
                        assert!(s.validate().is_err());
                        continue;
                    }
                    let r = solve(&s, g.vec(4.0), g.turn(PI));
                    let what = format!("{relation:?} {flipped} {a:?} {b:?}");
                    assert!(r.success, "{what}: {:?}", r.status);
                    assert_eq!(r.status, SolveStatus::Converged, "{what}");
                    most = most.max(r.iterations);
                    all += r.iterations;
                    let off = off(a, b, relation, flipped, &r);
                    assert!(off < 2e-6, "{what}: {off}");
                    let d = diagnose_assembly(&s, &r.positions, &r.rotations);
                    assert_eq!(d.dof, 6 - count as i64, "{what}");
                    assert!(d.conflicting.is_empty() && d.redundant.is_empty(), "{what}");
                    checked += 1;
                }
            }
        }
    }
    println!("{checked} mates, {most} iterations at most, {all} in all");
    assert!(checked == 2720 && most <= 40 && all <= 4 * checked);
}

/// A gap and an angle are dimensions: read, and changed from where things are.
#[test]
fn a_gap_and_an_angle_are_driven() {
    let up = plane(O, Z);
    let cases = [
        (up, plane(O, -Z), false),
        (up, plane(O, Z), true),
        (up, cylinder(O, X, 0.5), false),
        (up, cylinder(O, X, 0.5), true),
        (up, sphere(O, 0.5), false),
        (cylinder(O, Z, 1.0), cylinder(O, Z, 0.5), false),
        (cylinder(O, Z, 1.0), cylinder(O, Z, 0.2), true),
        (cylinder(O, Z, 1.0), sphere(O, 0.2), true),
        (sphere(O, 1.0), sphere(O, 0.2), false),
    ];
    for (a, b, flipped) in cases {
        let mut s = mated(&[(a, b, Relation::Touch { gap: 0.1 }, flipped)]);
        let mut r = solve(&s, DVec3::new(0.5, 0.4, 0.3), DQuat::IDENTITY);
        for gap in [0.1, 0.5, 0.0, -0.1, 0.3] {
            assert!(s.set_constraint_value(1, gap));
            r = solve(&s, r.positions[1], r.rotations[1]);
            assert!(r.success, "{a:?} {b:?} {gap}");
            let is = s.measure(1, &r.positions, &r.rotations).unwrap();
            assert!((is - gap).abs() < 1e-9, "{a:?} {b:?}: {is} not {gap}");
            let off = off(a, b, Relation::Touch { gap }, flipped, &r);
            assert!(off < 1e-6, "{a:?} {b:?} {gap}: {off}");
        }
    }
    let mut s = mated(&[(up, up, Relation::Angle { angle: 0.0 }, false)]);
    let mut r = solve(&s, O, DQuat::from_rotation_x(0.3));
    for degrees in [0.0_f64, 0.1, 1.0, 90.0, 179.0, 180.0, 179.9, 45.0, 0.0] {
        let angle = degrees.to_radians();
        s.set_constraint_value(1, angle);
        r = solve(&s, r.positions[1], r.rotations[1]);
        assert!(
            r.success && r.iterations <= 4,
            "{degrees}: {}",
            r.iterations
        );
        let z = r.rotations[1] * Z;
        let is = z.truncate().length().atan2(z.z);
        assert!((is - angle).abs() < 1e-7, "{degrees}: {}", is.to_degrees());
    }
    let mut s = mated(&[(
        cylinder(O, Z, 1.0),
        cylinder(O, Z, 0.5),
        Relation::Concentric,
        false,
    )]);
    assert!(!s.set_constraint_value(1, 1.0));
    assert_eq!(s.constraint_value(1), None);
}

/// A block goes into a corner by three of its faces, and a shaft into a bore.
#[test]
fn mates_add_up_to_a_place() {
    let touch = Relation::Touch { gap: 0.0 };
    // The corner is of the planes X, Y and Z; the block is 2 by 3 by 4.
    let [x, y, z] = DVec3::AXES;
    let corner = [(x, 2.0), (y, 3.0), (z, 4.0)].map(|(axis, side): (DVec3, f64)| {
        (
            plane(O, axis),
            plane(axis * -0.5 * side, -axis),
            touch,
            false,
        )
    });
    let s = mated(&corner);
    let mut g = Spread(8);
    for _ in 0..100 {
        let r = solve(&s, g.vec(5.0), g.turn(1.5));
        assert!(r.success);
        assert!((r.positions[1] - DVec3::new(1.0, 1.5, 2.0)).length() < 1e-6);
        assert!(r.rotations[1].dot(DQuat::IDENTITY).abs() > 1.0 - 1e-9);
        let d = diagnose_assembly(&s, &r.positions, &r.rotations);
        assert_eq!((d.dof, d.conflicting.len()), (0, 0));
    }
    // A shaft in its bore up to its collar turns about its axis.
    let axis = DVec3::new(0.0, 0.6, 0.8);
    let p = DVec3::new(1.0, 2.0, 3.0);
    let s = mated(&[
        (
            cylinder(p, axis, 1.0),
            cylinder(O, X, 1.0),
            Relation::Concentric,
            false,
        ),
        (plane(p, axis), plane(X * 2.0, -X), touch, false),
    ]);
    for _ in 0..100 {
        let r = solve(&s, g.vec(5.0), g.turn(PI));
        assert!(r.success);
        assert!((r.rotations[1] * X - axis).length() < 1e-6);
        assert!((r.positions[1] + axis * 2.0 - p).length() < 1e-5);
        let motions = assembly_freedoms(&s, &r.positions, &r.rotations)[1].clone();
        match &motions.unwrap().motions[..] {
            [Motion3::Rotate { point, axis: about }] => {
                assert!(about.cross(axis).length() < 1e-6);
                assert!((*point - p).cross(axis).length() < 1e-5);
            }
            other => panic!("{other:?}"),
        }
    }
}

/// What asks about an assembly knows mates.
#[test]
fn a_mate_is_a_constraint_like_any_other() {
    let gap = Relation::Touch { gap: 1.0 };
    let s = mated(&[(plane(O, Z), plane(O, -Z), gap, false)]);
    let r = solve(&s, Z * 0.3, DQuat::IDENTITY);
    let (pos, rot) = (r.positions, r.rotations);
    let far = |gap| {
        Constraint::mate(
            5,
            0,
            plane(Z * -1.0, Z),
            1,
            plane(O, -Z),
            Relation::Touch { gap },
        )
    };
    let probe = assembly_what_if(&s, &pos, &rot);
    assert_eq!(probe.would_add(&far(2.0)).verdict, Verdict::Redundant);
    assert_eq!(probe.would_add(&far(2.5)).verdict, Verdict::Conflicting);
    let along = assembly_sensitivities(&s, &pos, &rot, &far(0.0)).unwrap();
    assert!(along.len() == 1 && along[0].0 == 1 && (along[0].1 - 1.0).abs() < 1e-9);
    // Of a ball out to the side of the body the height is also how it is
    // tilted, which the mate says too, but not by its gap.
    let ball = sphere(DVec3::new(1.0, 2.0, 0.5), 0.0);
    let over = Constraint::mate(5, 0, plane(O, Z), 1, ball, Relation::Touch { gap: 0.0 });
    let by = assembly_sensitivities(&s, &pos, &rot, &over).unwrap();
    assert!(by.len() == 1 && (by[0].1 - 1.0).abs() < 1e-9, "{by:?}");
    // A bar that lies on a face can roll, and take the ball up.
    let bar = cylinder(O, X, 0.5);
    let gap = Relation::Touch { gap: 0.2 };
    let lying = mated(&[(plane(O, Z), bar, gap, false)]);
    let l = solve(&lying, Z, DQuat::from_rotation_z(0.3));
    let height = Constraint::mate(5, 0, plane(O, Z), 1, bar, Relation::Touch { gap: 0.0 });
    let by = assembly_sensitivities(&lying, &l.positions, &l.rotations, &height).unwrap();
    assert!(by.len() == 1 && (by[0].1 - 1.0).abs() < 1e-9, "{by:?}");
    let by = assembly_sensitivities(&lying, &l.positions, &l.rotations, &over);
    assert_eq!(by, None);
    let mut both = s.clone();
    let other = both.add_constraint(far(2.5));
    assert!(!solve(&both, pos[1], rot[1]).success);
    assert_eq!(
        assembly_conflicts(&both, &pos, &rot)[0].constraints,
        [other, 1]
    );
    // Cylinders side by side stay the way round they are.
    let side = (
        cylinder(O, Z, 1.0),
        cylinder(O, Z, 0.5),
        Relation::Touch { gap: 0.0 },
        false,
    );
    let s = mated(&[side]);
    for (angle, up) in [(0.5, 1.0), (PI - 0.5, -1.0)] {
        let r = solve(&s, X * 2.0, DQuat::from_rotation_x(angle));
        assert_eq!(r.status, SolveStatus::Converged);
        assert!(((r.rotations[1] * Z).z - up).abs() < 1e-9);
    }
}

/// Two faces of one body lie to each other as they do, wherever it is: a mate
/// between them takes no freedom.
#[test]
fn a_body_is_not_mated_with_itself() {
    let mut g = Spread(11);
    for relation in [Relation::Touch { gap: 0.1 }, Relation::Concentric] {
        for k in 1..3 {
            let mut s = mated(&[]);
            let (a, b) = (g.faces(0.5)[k], g.faces(0.7)[k]);
            let mate = s.add_constraint(Constraint::mate(1, 1, a, 1, b, relation));
            let component = 1;
            let own = AssemblyError::SameComponent {
                constraint: mate,
                component,
            };
            assert_eq!(s.validate(), Err(vec![own]));
            let (pos, rot) = ([O, g.vec(9.0)], [DQuat::IDENTITY, g.turn(PI)]);
            assert_eq!(diagnose_assembly(&s, &pos, &rot).dof, 6, "{relation:?} {k}");
        }
    }
}

#[test]
fn the_model_check_knows_what_is_no_mate() {
    let error = |a: Face, b: Face, relation| {
        let s = mated(&[(a, b, relation, false)]);
        // It is no reason to panic.
        solve(&s, X, DQuat::IDENTITY);
        s.validate().err()
    };
    let (flat, bar, ball) = (plane(O, Z), cylinder(O, Z, 1.0), sphere(O, 1.0));
    let touch = Relation::Touch { gap: 0.0 };
    let constraint = 1;
    let none = Some(vec![AssemblyError::NoSuchMate { constraint }]);
    assert_eq!(error(flat, flat, touch), None);
    for (a, b) in [(flat, flat), (flat, bar), (ball, flat)] {
        assert_eq!(error(a, b, Relation::Concentric), none, "{a:?} {b:?}");
    }
    for (a, b) in [(flat, ball), (ball, bar), (ball, ball)] {
        assert_eq!(
            error(a, b, Relation::Angle { angle: 1.0 }),
            none,
            "{a:?} {b:?}"
        );
    }
    assert_eq!(error(flat, sphere(O, -1.0), touch), none);
    let infinite = Some(vec![AssemblyError::NonFiniteValue { constraint }]);
    assert_eq!(error(flat, sphere(O, f64::NAN), touch), infinite);
    assert_eq!(error(flat, plane(X * f64::INFINITY, Z), touch), infinite);
    assert_eq!(
        error(flat, flat, Relation::Touch { gap: f64::NAN }),
        infinite
    );
    let zero = Some(vec![AssemblyError::ZeroLength { constraint }]);
    assert_eq!(error(flat, plane(O, O), touch), zero);
    assert_eq!(error(cylinder(O, O, 1.0), bar, Relation::Concentric), zero);
}

#[cfg(feature = "serde")]
#[test]
fn mates_are_stored_and_read_back() {
    let s = mated(&[
        (
            plane(O, Z),
            cylinder(X, X, 0.5),
            Relation::Touch { gap: 0.1 },
            true,
        ),
        (
            cylinder(O, Z, 1.0),
            sphere(X, 0.5),
            Relation::Concentric,
            false,
        ),
        (
            plane(O, Z),
            plane(X, Z),
            Relation::Angle { angle: 0.5 },
            false,
        ),
    ]);
    let json = serde_json::to_string(&s).unwrap();
    let back: ConstraintSystem = serde_json::from_str(&json).unwrap();
    assert_eq!(back, s);
}

/// A width mate: a tab of width 1 centred in a groove from x = 1 to x = 3 of
/// the ground, the middle of its sides mated to the middle of the walls.
#[test]
fn a_tab_is_centred_in_a_groove() {
    let walls = (
        plane(DVec3::new(1.0, 0.0, 0.0), X),
        plane(DVec3::new(3.0, 0.0, 0.0), -X),
    );
    let sides = (
        plane(DVec3::new(-0.5, 0.0, 0.0), -X),
        plane(DVec3::new(0.5, 0.0, 0.0), X),
    );
    let groove = Face::middle(walls.0, walls.1).expect("parallel walls");
    let tab = Face::middle(sides.0, sides.1).expect("parallel sides");
    let s = mated(&[(groove, tab, Relation::Touch { gap: 0.0 }, false)]);
    let r = solve(&s, DVec3::new(0.3, 1.0, -2.0), DQuat::from_rotation_z(0.4));
    assert_eq!(r.status, SolveStatus::Converged);
    // Centred: each side as far from its wall, the sides square to x.
    let (_, left, n, _) = placed(sides.0, &r, 1);
    let (_, right, _, _) = placed(sides.1, &r, 1);
    assert!(
        (left.x - 1.5).abs() < 1e-9 && (right.x - 2.5).abs() < 1e-9,
        "{left} {right}"
    );
    assert!(n.cross(X).length() < 1e-9, "{n}");
    // The width mate takes the move across and the two turns off x.
    let d = diagnose_assembly(&s, &r.positions, &r.rotations);
    assert_eq!(d.dof, 3);
    // Not parallel, or not of a kind: no middle.
    assert_eq!(Face::middle(walls.0, plane(O, Z)), None);
    assert_eq!(Face::middle(walls.0, cylinder(O, Z, 1.0)), None);
}

/// An edge is a cylinder of no radius, a vertex a sphere of none: an edge
/// lies on a face, a vertex on an edge.
#[test]
fn an_edge_and_a_vertex_mate_as_faces() {
    let edge = cylinder(DVec3::new(0.0, 1.0, 0.0), X, 0.0);
    let s = mated(&[(plane(O, Z), edge, Relation::Touch { gap: 0.0 }, false)]);
    let r = solve(&s, DVec3::new(0.2, 0.3, 1.5), DQuat::from_rotation_y(0.5));
    assert_eq!(r.status, SolveStatus::Converged);
    let (_, at, along, _) = placed(edge, &r, 1);
    assert!(at.z.abs() < 1e-9 && along.z.abs() < 1e-9, "{at} {along}");
    let vertex = sphere(DVec3::new(1.0, 2.0, 0.5), 0.0);
    let s = mated(&[(
        cylinder(O, DVec3::Y, 0.0),
        vertex,
        Relation::Touch { gap: 0.0 },
        false,
    )]);
    let r = solve(&s, DVec3::new(0.7, -0.4, 0.9), DQuat::from_rotation_x(0.3));
    assert_eq!(r.status, SolveStatus::Converged);
    let (_, at, _, _) = placed(vertex, &r, 1);
    assert!(at.x.abs() < 1e-9 && at.z.abs() < 1e-9, "{at}");
}
