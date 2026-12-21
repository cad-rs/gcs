//! Mates between faces (P7.2).
//!
//! Whether a mate holds is read from the two faces in the world: how far their
//! planes, axes and centres are from each other, and which way they run.

use std::f64::consts::PI;

use gcs::rigid3d::{
    assembly_conflicts, assembly_freedoms, assembly_sensitivities, assembly_what_if,
    diagnose_assembly, AssemblyError, Constraint, ConstraintKind, ConstraintSolver,
    ConstraintSystem, Cursor, Face, Grip, Motion, PoseSolveResult, Relation,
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

    /// Faces of every kind, a cone and a torus between the cylinder and the
    /// sphere, of sizes that go with `radius`.
    fn all_faces(&mut self, radius: f64) -> [Face; 5] {
        let [flat, bar, ball] = self.faces(radius);
        let (cone, torus) = (self.vec(1.0), self.vec(1.0));
        [
            flat,
            bar,
            Face::Cone {
                origin: self.vec(2.0),
                axis: cone,
                radius,
                angle: 0.5,
            },
            Face::Torus {
                center: self.vec(2.0),
                axis: torus,
                major_radius: radius + 1.5,
                minor_radius: 0.8 * radius,
            },
            ball,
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

fn cone(origin: DVec3, axis: DVec3, radius: f64, angle: f64) -> Face {
    Face::Cone {
        origin,
        axis,
        radius,
        angle,
    }
}

fn torus(center: DVec3, axis: DVec3, major_radius: f64, minor_radius: f64) -> Face {
    Face::Torus {
        center,
        axis,
        major_radius,
        minor_radius,
    }
}

/// The ground and a body, with mates between them.
fn mated(mates: &[(Face, Face, Relation, bool)]) -> ConstraintSystem {
    let mut s = ConstraintSystem::with_components(2);
    s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
    for &(face1, face2, relation, flipped) in mates {
        let kind = ConstraintKind::Mate {
            body1: 0,
            face1,
            body2: 1,
            face2,
            relation,
            flipped,
        };
        // As asked, whether it is a mate or not: what is none `validate`
        // names (and `add_constraint` refuses).
        s.constraints.push(Constraint::new(kind));
    }
    s
}

fn solve(s: &ConstraintSystem, pos: DVec3, rot: DQuat) -> PoseSolveResult {
    ConstraintSolver::new().solve_from(s, vec![O, pos], vec![DQuat::IDENTITY, rot])
}

/// A face in the world: its kind, where it is, its direction, its radius and,
/// for a cone its angle, for a torus the radius of its tube.
fn placed(face: Face, r: &PoseSolveResult, body: usize) -> (usize, DVec3, DVec3, [f64; 2]) {
    let at = |p: DVec3| r.positions[body] + r.rotations[body] * p;
    let along = |d: DVec3| (r.rotations[body] * d).normalize();
    match face {
        Face::Plane { origin, normal } => (0, at(origin), along(normal), [0.0; 2]),
        Face::Cylinder {
            origin,
            axis,
            radius,
        } => (1, at(origin), along(axis), [radius, 0.0]),
        Face::Cone {
            origin,
            axis,
            radius,
            angle,
        } => (2, at(origin), along(axis), [radius, angle]),
        Face::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => (3, at(center), along(axis), [major_radius, minor_radius]),
        Face::Sphere { center, radius } => (4, at(center), O, [radius, 0.0]),
    }
}

/// How far the mate is from holding.
fn off(a: Face, b: Face, relation: Relation, flipped: bool, r: &PoseSolveResult) -> f64 {
    // With a range: what the mate with a value is off by is how far the gap or
    // the angle is from it, and the rest; asked far below and far above, that
    // gives both, and how far outside the range the gap or the angle is.
    type WithValue = fn(f64) -> Relation;
    let ranged: Option<(f64, f64, WithValue)> = match relation {
        Relation::TouchWithin { min, max } => Some((min, max, |gap| Relation::Touch { gap })),
        Relation::AngleWithin { min, max } => Some((min, max, |angle| Relation::Angle { angle })),
        _ => None,
    };
    if let Some((min, max, with)) = ranged {
        let far = 1.0e3;
        let (below, above) = (
            off(a, b, with(-far), flipped, r),
            off(a, b, with(far), flipped, r),
        );
        let (is, rest) = ((below - above) / 2.0, (below + above) / 2.0 - far);
        return (min - is).max(is - max).max(0.0) + rest;
    }
    let (mut a, mut b) = (placed(a, r, 0), placed(b, r, 1));
    let asked = (a.0, b.0);
    if a.0 > b.0 {
        (a, b) = (b, a);
    }
    let ((i, p, u, [ra, sa]), (k, q, v, [rb, sb])) = (a, b);
    let w = q - p;
    let across = |d: DVec3| (d - u * u.dot(d)).length();
    let side = if flipped { -1.0 } else { 1.0 };
    // Outside of each other, or the smaller inside.
    let round = |far: f64, ra: f64, gap: f64| {
        if flipped {
            (far - ((ra - rb).abs() - gap)).abs()
        } else {
            (far - (ra + rb + gap)).abs()
        }
    };
    // Across an axis, the way most against a direction.
    let against = |d: DVec3, axis: DVec3| (axis * axis.dot(d) - d).normalize();
    match (relation, i, k) {
        (Relation::Touch { gap }, 0, 0) => {
            assert_eq!(asked, (0, 0));
            (u.dot(w) - gap).abs() + (u + v * side).length()
        }
        (Relation::Touch { gap }, 0, 1) => (side * u.dot(w) - rb - gap).abs() + u.dot(v).abs(),
        // The side of the cone nearest the plane runs along it, `gap` from it.
        (Relation::Touch { gap }, 0, 2) => {
            let e = against(u * side, v);
            let along = v * sb.cos() + e * sb.sin();
            (side * u.dot(w + e * rb) - gap).abs() + u.dot(along).abs()
        }
        // As does the nearest of the circle in the tube.
        (Relation::Touch { gap }, 0, 3) => {
            let e = against(u * side, v);
            (side * u.dot(w + e * rb) - sb - gap).abs()
        }
        (Relation::Touch { gap }, 0, 4) => (side * u.dot(w) - rb - gap).abs(),
        (Relation::Touch { gap }, 1, 1) => round(across(w), ra, gap) + u.cross(v).length(),
        (Relation::Touch { gap }, 1, 4) => round(across(w), ra, gap),
        // How far the one is outside of the other, square to their sides.
        (Relation::Touch { gap }, 2, 2) => {
            let apart = (rb - ra) * sa.cos() - u.dot(w) * sa.sin();
            across(w) + (u - v).length() + (apart - side * gap).abs()
        }
        // How far the centre is outside of the side nearest it.
        (Relation::Touch { gap }, 2, 4) => {
            let e = -against(w, u);
            let out = e * sa.cos() - u * sa.sin();
            (side * (w - e * ra).dot(out) - rb - gap).abs()
        }
        (Relation::Touch { gap }, 3, 4) => {
            let far = (across(w) - ra).hypot(u.dot(w));
            round(far, sa, gap)
        }
        (Relation::Touch { gap }, 4, 4) => round(w.length(), ra, gap),
        (Relation::Concentric, 1..=3, 1..=3) => across(w) + (u - v * side).length(),
        (Relation::Concentric, 1 | 2, 4) => across(w),
        (Relation::Concentric, 3, 4) => (across(w) - ra).abs() + u.dot(w).abs(),
        (Relation::Concentric, 4, 4) => w.length(),
        (Relation::Angle { angle }, _, _) => {
            let v = v * side;
            (u.cross(v).length().atan2(u.dot(v)) - angle).abs()
        }
        _ => unreachable!("{relation:?} {i} {k}"),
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
                    assert!(r.converged, "{what}: {:?}", r.status);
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

/// Every mate of a cone or a torus, from any pose, with the faces in either
/// order: with each other, and with planes, cylinders and spheres. Across the
/// axis of a cone from a ball, and from a torus lying flat on a plane, the
/// nearest of the face jumps, and a solve that went there would stay.
#[test]
fn a_cone_or_a_torus_goes_to_a_face_from_anywhere() {
    let mut g = Spread(7);
    let relations = [
        Relation::Touch { gap: 0.0 },
        Relation::Touch { gap: 0.2 },
        Relation::Concentric,
        Relation::Angle { angle: 0.7 },
    ];
    let (mut checked, mut most, mut all) = (0, 0, 0);
    for relation in relations {
        for (i, k) in (0..5).flat_map(|i| (0..5).map(move |k| (i, k))) {
            // Cones and tori, with whatever.
            if ![i, k].iter().any(|kind| (2..=3).contains(kind)) {
                continue;
            }
            for flipped in [false, true] {
                for _ in 0..40 {
                    let (a, b) = (g.all_faces(0.5)[i], g.all_faces(1.3)[k]);
                    let mates = [(a, b, relation, flipped)];
                    let s = mated(&mates);
                    let count = s.constraints[1].dof_removed();
                    if count == 0 {
                        assert!(s.validate().is_err());
                        continue;
                    }
                    let r = solve(&s, g.vec(4.0), g.turn(PI));
                    let what = format!("{relation:?} {flipped} {a:?} {b:?}");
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
    assert!(checked == 3360 && most <= 40 && all <= 4 * checked);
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
            assert!(r.converged, "{a:?} {b:?} {gap}");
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
            r.converged && r.iterations <= 4,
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
        assert!(r.converged);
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
        assert!(r.converged);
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
    let over = Constraint::mate(0, plane(O, Z), 1, ball, Relation::Touch { gap: 0.0 });
    let by = assembly_sensitivities(&s, &pos, &rot, &over).unwrap();
    assert!(by.len() == 1 && (by[0].1 - 1.0).abs() < 1e-9, "{by:?}");
    // A bar that lies on a face can roll, and take the ball up.
    let bar = cylinder(O, X, 0.5);
    let gap = Relation::Touch { gap: 0.2 };
    let lying = mated(&[(plane(O, Z), bar, gap, false)]);
    let l = solve(&lying, Z, DQuat::from_rotation_z(0.3));
    let height = Constraint::mate(0, plane(O, Z), 1, bar, Relation::Touch { gap: 0.0 });
    let by = assembly_sensitivities(&lying, &l.positions, &l.rotations, &height).unwrap();
    assert!(by.len() == 1 && (by[0].1 - 1.0).abs() < 1e-9, "{by:?}");
    let by = assembly_sensitivities(&lying, &l.positions, &l.rotations, &over);
    assert_eq!(by, None);
    let mut both = s.clone();
    let other = both.add_constraint(far(2.5));
    assert!(!solve(&both, pos[1], rot[1]).converged);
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
            // (A mate of a body with itself `add_constraint` refuses; one
            // read from a file `validate` names, and it takes no freedom.)
            s.constraints.push(Constraint::mate(1, a, 1, b, relation));
            let mate = s.constraints.len() - 1;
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
    // A cone opens by less than a quarter turn, a torus is round a circle; and
    // they touch only planes, spheres, and a cone another as wide.
    let (taper, ring) = (cone(O, Z, 1.0, 0.3), torus(O, Z, 2.0, 0.5));
    assert_eq!(error(flat, taper, touch), None);
    assert_eq!(error(flat, ring, touch), None);
    for bad in [
        cone(O, Z, 1.0, 0.0),
        cone(O, Z, 1.0, PI / 2.0),
        cone(O, Z, -1.0, 0.3),
        torus(O, Z, 0.0, 0.5),
        torus(O, Z, 2.0, -0.5),
    ] {
        assert_eq!(error(flat, bad, touch), none, "{bad:?}");
    }
    for (a, b) in [(taper, bar), (ring, bar), (taper, ring), (ring, ring)] {
        assert_eq!(error(a, b, touch), none, "{a:?} {b:?}");
    }
    assert_eq!(error(taper, cone(O, Z, 1.0, 0.4), touch), none);
    assert_eq!(error(taper, ball, Relation::Angle { angle: 1.0 }), none);
    assert_eq!(error(flat, ring, Relation::Concentric), none);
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
        (
            plane(O, Z),
            plane(X, -Z),
            Relation::TouchWithin {
                min: 0.5,
                max: f64::INFINITY,
            },
            false,
        ),
        (
            plane(O, Z),
            plane(X, Z),
            Relation::AngleWithin { min: 0.1, max: 0.4 },
            false,
        ),
        (
            cone(O, Z, 1.0, 0.1),
            sphere(X, 0.5),
            Relation::Touch { gap: 0.0 },
            true,
        ),
        (
            torus(O, Z, 2.0, 0.5),
            cylinder(X, Z, 0.5),
            Relation::Concentric,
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

/// A ball in a conical seat: held to the axis, as high as it touches the
/// sides, free only to turn; let go of the axis, it leans on a side.
#[test]
fn a_ball_sits_in_a_conical_seat() {
    let seat = cone(O, Z, 0.0, PI / 4.0);
    let ball = sphere(O, 1.0);
    let inside = (seat, ball, Relation::Touch { gap: 0.0 }, true);
    let s = mated(&[inside, (seat, ball, Relation::Concentric, false)]);
    let r = solve(&s, DVec3::new(0.3, -0.2, 3.0), DQuat::from_rotation_x(0.4));
    assert_eq!(r.status, SolveStatus::Converged);
    // As far from the sides as its radius: √2 above the apex.
    let at = r.positions[1];
    assert!((at - Z * 2f64.sqrt()).length() < 1e-9, "{at}");
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 3);
    let s = mated(&[inside]);
    let r = solve(&s, DVec3::new(0.5, 0.2, 3.0), DQuat::IDENTITY);
    assert_eq!(r.status, SolveStatus::Converged);
    let at = r.positions[1];
    let leaning = (at.z - at.truncate().length()) / 2f64.sqrt();
    assert!((leaning - 1.0).abs() < 1e-9, "{at}");
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 5);
}

/// A taper in its socket: on its axis, as deep in as the socket is as wide,
/// free only to turn about it. Cones that open as wide only lie on each other.
#[test]
fn a_taper_seats_in_its_socket() {
    let angle = 0.05;
    let socket = cone(O, Z, 1.0, angle);
    let taper = cone(O, Z, 0.9, angle);
    let seated = |gap| mated(&[(socket, taper, Relation::Touch { gap }, true)]);
    let s = seated(0.0);
    let r = solve(&s, DVec3::new(0.2, 0.1, 0.5), DQuat::from_rotation_y(0.2));
    assert_eq!(r.status, SolveStatus::Converged);
    let deep = -0.1 / angle.tan();
    assert!(
        (r.positions[1] - Z * deep).length() < 1e-9,
        "{}",
        r.positions[1]
    );
    let along = r.rotations[1] * Z;
    assert!((along - Z).length() < 1e-9, "{along}");
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 1);
    // With room all round, it stops short by as much over the sine.
    let r = solve(&seated(0.01), Z, DQuat::IDENTITY);
    assert_eq!(r.status, SolveStatus::Converged);
    let short = r.positions[1].z - deep;
    assert!((short - 0.01 / angle.sin()).abs() < 1e-9, "{short}");
    let other = cone(O, Z, 0.9, 0.06);
    let s = mated(&[(socket, other, Relation::Touch { gap: 0.0 }, true)]);
    assert_eq!(
        s.validate(),
        Err(vec![AssemblyError::NoSuchMate { constraint: 1 }])
    );
}

/// A ball in the groove of a race, a torus about the race's axis: inside the
/// tube, against its wall; of the groove's own size, on the circle in the
/// middle of the tube.
#[test]
fn a_ball_runs_in_the_groove_of_a_race() {
    let groove = torus(O, Z, 3.0, 0.52);
    let in_tube = |ball: DVec3| (ball.truncate().length() - 3.0).hypot(ball.z);
    let s = mated(&[(groove, sphere(O, 0.5), Relation::Touch { gap: 0.0 }, true)]);
    let r = solve(&s, DVec3::new(2.5, 0.8, 0.3), DQuat::IDENTITY);
    assert_eq!(r.status, SolveStatus::Converged);
    let off = in_tube(r.positions[1]);
    assert!((off - 0.02).abs() < 1e-9, "{off}");
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 5);
    let s = mated(&[(groove, sphere(O, 0.52), Relation::Concentric, false)]);
    let r = solve(&s, DVec3::new(-1.0, 2.5, 0.4), DQuat::IDENTITY);
    assert_eq!(r.status, SolveStatus::Converged);
    assert!(in_tube(r.positions[1]) < 1e-9, "{}", r.positions[1]);
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 4);
}

/// Round things on the ground: a wheel upright on its tyre, a coin leaning on
/// its edge (a torus with a tube of nothing), a cone lying on its side.
#[test]
fn a_wheel_a_coin_and_a_cone_stand_on_the_ground() {
    let ground = plane(O, Z);
    let on = |face| (ground, face, Relation::Touch { gap: 0.0 }, false);
    let at = |face, angle| (ground, face, Relation::Angle { angle }, false);
    let tyre = torus(O, X, 2.0, 0.5);
    let s = mated(&[on(tyre), at(tyre, PI / 2.0)]);
    let r = solve(&s, DVec3::new(0.4, 0.3, 3.0), DQuat::from_rotation_y(0.3));
    assert_eq!(r.status, SolveStatus::Converged);
    assert!((r.positions[1].z - 2.5).abs() < 1e-9, "{}", r.positions[1]);
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 4);
    let coin = torus(O, Z, 1.0, 0.0);
    let s = mated(&[on(coin), at(coin, 0.5)]);
    let r = solve(&s, DVec3::new(0.1, 0.2, 1.0), DQuat::from_rotation_x(0.8));
    assert_eq!(r.status, SolveStatus::Converged);
    let up = r.positions[1].z - 0.5f64.sin();
    assert!(up.abs() < 1e-9, "{}", r.positions[1]);
    let spike = cone(O, X, 0.0, 0.3);
    let s = mated(&[on(spike)]);
    let r = solve(&s, DVec3::new(0.2, 0.1, 0.7), DQuat::from_rotation_z(0.5));
    assert_eq!(r.status, SolveStatus::Converged);
    // The apex on the ground, the axis rising at the cone's angle.
    let rising = (r.rotations[1] * X).z;
    assert!(r.positions[1].z.abs() < 1e-9 && (rising - 0.3f64.sin()).abs() < 1e-9);
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 4);
}

/// The gap of two planes with a range: it stays where it is inside, and what
/// would pass an end is held at it; the planes face each other wherever.
#[test]
fn a_gap_with_a_range_holds_at_the_end_it_would_pass() {
    let (floor, under) = (plane(O, Z), plane(O, -Z));
    let within = Relation::TouchWithin { min: 1.0, max: 2.0 };
    let s = mated(&[(floor, under, within, false)]);
    for (from, to) in [(3.0, 2.0), (1.5, 1.5), (0.2, 1.0), (-0.5, 1.0), (1.0, 1.0)] {
        let tilt = DQuat::from_rotation_x(0.3) * DQuat::from_rotation_y(-0.2);
        let r = solve(&s, DVec3::new(0.4, -0.7, from), tilt);
        assert_eq!(r.status, SolveStatus::Converged, "{from}");
        let (_, at, n, _) = placed(under, &r, 1);
        assert!((at.z - to).abs() < 1e-9, "{from}: gap {}", at.z);
        assert!((n + Z).length() < 1e-9, "{from}: {n}");
        // Nothing that it need not: across, and what is inside.
        assert!(
            (at.x - 0.4).abs() < 1e-9 && (at.y + 0.7).abs() < 1e-9,
            "{from}: {at}"
        );
    }
    // The range takes no freedom; the planes facing each other take two.
    let r = solve(&s, Z * 1.5, DQuat::IDENTITY);
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 4);
    // It has no value to drive, and no range is none.
    let mut kind = s.constraints[1].kind;
    assert_eq!(kind.value(), None);
    assert!(!kind.set_value(1.0));
    let wrong = mated(&[(
        floor,
        under,
        Relation::TouchWithin { min: 2.0, max: 1.0 },
        false,
    )]);
    let constraint = 1;
    assert_eq!(
        wrong.validate(),
        Err(vec![AssemblyError::NoRange { constraint }])
    );
}

/// A ball kept above a floor, with nothing else: below, it comes up to touch
/// it; above, it stays where it is.
#[test]
fn a_ball_is_kept_above_a_floor() {
    let ball = sphere(O, 0.5);
    let above = Relation::TouchWithin {
        min: 0.0,
        max: f64::INFINITY,
    };
    let s = mated(&[(plane(O, Z), ball, above, false)]);
    for (from, to) in [(-1.0, 0.5), (0.2, 0.5), (3.0, 3.0)] {
        let r = solve(&s, DVec3::new(1.0, 2.0, from), DQuat::IDENTITY);
        assert_eq!(r.status, SolveStatus::Converged, "{from}");
        let (_, at, _, _) = placed(ball, &r, 1);
        assert!(
            (at - DVec3::new(1.0, 2.0, to)).length() < 1e-9,
            "{from}: {at}"
        );
    }
}

/// The angle between two planes with a range.
#[test]
fn an_angle_with_a_range_holds_at_the_end_it_would_pass() {
    let (wall, side) = (plane(O, X), plane(O, X));
    let within = Relation::AngleWithin { min: 0.2, max: 0.6 };
    let s = mated(&[(wall, side, within, false)]);
    for (from, to) in [(1.0, 0.6), (0.4, 0.4), (0.05, 0.2), (-1.3, 0.6)] {
        let r = solve(&s, DVec3::new(0.5, 0.5, 0.5), DQuat::from_rotation_z(from));
        assert_eq!(r.status, SolveStatus::Converged, "{from}");
        let (_, _, n, _) = placed(side, &r, 1);
        assert!((n.dot(X).acos() - to).abs() < 1e-9, "{from}: {n}");
    }
    let r = solve(&s, O, DQuat::from_rotation_z(0.4));
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 6);
}

/// Every mate with a range, from any pose, with the faces in either order:
/// what it says besides holds, the gap or the angle comes out in the range,
/// and the range takes no freedom.
#[test]
fn a_mate_with_a_range_holds_from_anywhere() {
    let mut g = Spread(11);
    let relations = [
        Relation::TouchWithin { min: 0.1, max: 0.4 },
        Relation::TouchWithin {
            min: f64::NEG_INFINITY,
            max: -0.2,
        },
        Relation::AngleWithin { min: 0.3, max: 1.0 },
    ];
    let (mut checked, mut held, mut most) = (0, 0, 0);
    for relation in relations {
        for (i, k) in (0..3).flat_map(|i| (0..3).map(move |k| (i, k))) {
            for flipped in [false, true] {
                for _ in 0..40 {
                    let (a, b) = (g.faces(0.5)[i], g.faces(1.3)[k]);
                    let s = mated(&[(a, b, relation, flipped)]);
                    if s.validate().is_err() {
                        continue;
                    }
                    let count = s.constraints[1].dof_removed();
                    let r = solve(&s, g.vec(4.0), g.turn(PI));
                    let what = format!("{relation:?} {flipped} {a:?} {b:?}");
                    assert_eq!(r.status, SolveStatus::Converged, "{what}");
                    most = most.max(r.iterations);
                    let miss = off(a, b, relation, flipped, &r);
                    assert!(miss < 2e-6, "{what}: {miss}");
                    let d = diagnose_assembly(&s, &r.positions, &r.rotations);
                    assert_eq!(d.dof, 6 - count as i64, "{what}");
                    assert!(d.conflicting.is_empty() && d.redundant.is_empty(), "{what}");
                    checked += 1;
                    // Whether it came out at an end.
                    let at_end = |relation| off(a, b, relation, flipped, &r) < 2e-6;
                    held += usize::from(match relation {
                        Relation::TouchWithin { min, max } => {
                            at_end(Relation::Touch { gap: min })
                                || at_end(Relation::Touch { gap: max })
                        }
                        Relation::AngleWithin { min, max } => {
                            at_end(Relation::Angle { angle: min })
                                || at_end(Relation::Angle { angle: max })
                        }
                        _ => false,
                    });
                }
            }
        }
    }
    println!("{checked} mates with a range, {held} held at an end, {most} iterations at most");
    // Measured: 1760 of them, 779 held at an end.
    assert!(checked == 1760 && held >= 700, "{checked} {held}");
}

/// A drag stops where a gap would pass the end of its range, slides along it,
/// and goes on at once inside.
#[test]
fn a_drag_stops_at_the_end_of_a_gap() {
    let (floor, under) = (plane(O, Z), plane(O, -Z));
    let within = Relation::TouchWithin { min: 1.0, max: 2.0 };
    let s = mated(&[(floor, under, within, false)]);
    let mut motion = Motion::new(&s, vec![O, Z * 1.5], vec![DQuat::IDENTITY; 2]);
    let grip = Grip { body: 1, point: O };
    let frame = motion.drag_to(&[(grip, Cursor::At(DVec3::new(0.5, 0.0, 4.0)))]);
    assert!(!frame.reached, "{frame:?}");
    let (pos, _) = motion.poses();
    assert!(
        (pos[1] - DVec3::new(0.5, 0.0, 2.0)).length() < 1e-6,
        "{}",
        pos[1]
    );
    assert!((frame.tracking_error - 2.0).abs() < 1e-6, "{frame:?}");
    let frame = motion.drag_to(&[(grip, Cursor::At(DVec3::new(0.0, 0.3, 1.2)))]);
    assert!(frame.reached, "{frame:?}");
    let (pos, _) = motion.poses();
    assert!(
        (pos[1] - DVec3::new(0.0, 0.3, 1.2)).length() < 1e-7,
        "{}",
        pos[1]
    );
}

/// A slot mate is two mates: the pin's axis on the middle of the slot's walls,
/// and its distance from the end of the slot within the slot's length.
#[test]
fn a_pin_slides_in_a_slot() {
    let y = DVec3::Y;
    let walls = (plane(-y * 0.5, y), plane(y * 0.5, -y));
    let middle = Face::middle(walls.0, walls.1).expect("parallel walls");
    let (end, axis) = (plane(O, X), cylinder(O, Z, 0.0));
    let along = Relation::TouchWithin { min: 0.0, max: 4.0 };
    let s = mated(&[
        (middle, axis, Relation::Touch { gap: 0.0 }, false),
        (end, axis, along, false),
    ]);
    for (from, to) in [(5.0, 4.0), (2.0, 2.0), (-1.0, 0.0)] {
        let tilt = DQuat::from_rotation_x(0.2) * DQuat::from_rotation_y(0.3);
        let r = solve(&s, DVec3::new(from, 0.3, 0.7), tilt);
        assert_eq!(r.status, SolveStatus::Converged, "{from}");
        let (_, at, dir, _) = placed(axis, &r, 1);
        assert!(
            at.y.abs() < 1e-9 && (at.x - to).abs() < 1e-9,
            "{from}: {at}"
        );
        assert!(dir.cross(Z).length() < 1e-9, "{from}: {dir}");
    }
    // It slides along the slot and along its own axis, and turns about it.
    let r = solve(&s, DVec3::new(2.0, 0.0, 0.0), DQuat::IDENTITY);
    assert_eq!(diagnose_assembly(&s, &r.positions, &r.rotations).dof, 3);
}

/// A tangent keeps the radii of its faces (issue #8): a shaft on a plane has
/// its axis its radius from it, a ball its centre, and two shafts side by
/// side their axes the sum of their radii apart, from anywhere.
#[test]
fn a_tangent_keeps_the_radii() {
    let mut spread = Spread(8);
    let floor = plane(O, Z);
    let shaft = |radius| cylinder(O, X, radius);
    for other in [floor, shaft(0.3)] {
        for _ in 0..8 {
            let (radius, at, turn) = (0.5, spread.vec(3.0), spread.turn(2.5));
            let mut s = ConstraintSystem::with_components(2);
            s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
            s.add_constraint(Constraint::tangent(0, other, 1, shaft(radius)));
            let r = solve(&s, at, turn);
            assert!(r.converged, "{r:?}");
            let axis = r.rotations[1] * X;
            let to = r.positions[1];
            match other {
                Face::Plane { .. } => {
                    assert!((to.z.abs() - radius).abs() < 1e-9, "{to}");
                    assert!(axis.z.abs() < 1e-9, "{axis}");
                }
                _ => {
                    // The axes parallel, 0.3 + 0.5 apart.
                    assert!(axis.cross(X).length() < 1e-9, "{axis}");
                    assert!((to.y.hypot(to.z) - 0.8).abs() < 1e-9, "{to}");
                }
            }
        }
    }
    let ball = sphere(O, 0.7);
    for _ in 0..8 {
        let mut s = ConstraintSystem::with_components(2);
        s.add_constraint(Constraint::fixed_with_orientation(0, O, DQuat::IDENTITY));
        s.add_constraint(Constraint::tangent(0, floor, 1, ball));
        let r = solve(&s, spread.vec(3.0), spread.turn(2.5));
        assert!(r.converged, "{r:?}");
        assert!((r.positions[1].z.abs() - 0.7).abs() < 1e-9);
    }
    // The same as the mate it is.
    assert_eq!(
        Constraint::tangent(0, floor, 1, ball).kind,
        ConstraintKind::Mate {
            body1: 0,
            face1: floor,
            body2: 1,
            face2: ball,
            relation: Relation::Touch { gap: 0.0 },
            flipped: false,
        }
    );
}
