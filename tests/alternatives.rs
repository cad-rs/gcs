//! Other solutions of a sketch its dimensions define, the nearest first
//! (`Sketch::alternatives`): a triangle turned over, the other way a
//! four-bar goes together; each a solution, apart from the rest, the same
//! every time; none for a sketch that can still move.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Alternative, Sketch};

/// Whether `params` are a solution of `sk`: solved from there, it does not
/// move.
fn is_solution(sk: &Sketch, params: &[f64]) -> bool {
    let mut at = sk.clone();
    at.set_params(params.to_vec());
    let r = at.solve();
    r.converged && r.iterations == 0
}

/// Every alternative a solution, apart from where the sketch is and from
/// each other, the nearest first; the same when asked again.
fn sound(sk: &Sketch, found: &[Alternative]) {
    let here = sk.params_snapshot();
    for (k, a) in found.iter().enumerate() {
        assert!(is_solution(sk, &a.params), "alternative {k}");
        assert!(a.distance > 1e-6);
        if k > 0 {
            assert!(found[k - 1].distance <= a.distance);
        }
        let d: f64 = (a.params.iter().zip(&here))
            .map(|(x, y)| (x - y).powi(2))
            .sum();
        assert!((d.sqrt() - a.distance).abs() < 1e-9);
    }
    assert_eq!(
        found,
        sk.alternatives(found.len(), 32).as_slice(),
        "the same again"
    );
}

/// A triangle on a level base from the origin, its three sides given: turned
/// over, its apex below the base, is the nearest other solution.
#[test]
fn a_triangle_turned_over() {
    let mut sk = Sketch::new();
    let base = sk.add_line(0.0, 0.0, 5.0, 0.0);
    let right = sk.add_line(5.0, 0.0, 2.0, 3.0);
    let left = sk.add_line(2.0, 3.0, 0.0, 0.0);
    for (a, b) in [(base, right), (right, left), (left, base)] {
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(a),
            PointRef::LineStart(b),
        ));
    }
    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(base), 0.0, 0.0));
    sk.add_constraint(Constraint::Horizontal(base));
    for (line, length) in [(base, 5.0), (right, 4.0), (left, 3.0)] {
        sk.add_constraint(Constraint::LineLength { line, length });
    }
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    let apex = |params: &[f64]| {
        let mut at = sk.clone();
        at.set_params(params.to_vec());
        at.point_coords(PointRef::LineEnd(right))
    };
    let here = apex(&sk.params_snapshot());
    let found = sk.alternatives(8, 32);
    assert!(!found.is_empty());
    sound(&sk, &found);
    let turned = found
        .iter()
        .map(|a| apex(&a.params))
        .find(|p| (p.x - here.x).abs() < 1e-9 && (p.y + here.y).abs() < 1e-9);
    assert!(
        turned.is_some(),
        "the apex below: {:?}",
        found.iter().map(|a| apex(&a.params)).collect::<Vec<_>>()
    );
}

/// A four-bar with its ground and crank held: the coupler and the rocker meet
/// above the ground or below it, and each finds the other.
#[test]
fn the_other_way_a_four_bar_goes_together() {
    let mut sk = Sketch::new();
    let (a, d) = (sk.add_point(0.0, 0.0), sk.add_point(4.0, 0.0));
    let (b, c) = (sk.add_point(0.6, 0.8), sk.add_point(3.0, 2.0));
    sk.fix_entity(a);
    sk.fix_entity(d);
    sk.fix_entity(b);
    sk.add_constraint(Constraint::point_distance(b, c, 3.5));
    sk.add_constraint(Constraint::point_distance(c, d, 2.5));
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    let above = sk.point_coords(PointRef::Point(c));
    assert!(above.y > 0.0);
    let found = sk.alternatives(4, 32);
    assert_eq!(found.len(), 1, "two ways in all: {found:?}");
    sound(&sk, &found);
    let mut other = sk.clone();
    other.set_params(found[0].params.clone());
    let below = other.point_coords(PointRef::Point(c));
    // The reflection of C in the line through B and D.
    let (pb, pd) = (
        sk.point_coords(PointRef::Point(b)),
        sk.point_coords(PointRef::Point(d)),
    );
    let along = (pd - pb).normalize();
    let foot = pb + along * (above - pb).dot(along);
    assert!((below - (2.0 * foot - above)).length() < 1e-9, "{below}");
}

/// A sketch that can still move has its solutions in a continuum: none.
#[test]
fn none_for_what_can_move() {
    let mut sk = Sketch::new();
    let (p, q) = (sk.add_point(0.0, 0.0), sk.add_point(3.0, 4.0));
    sk.fix_entity(p);
    sk.add_constraint(Constraint::point_distance(p, q, 5.0));
    assert!(sk.solve().converged);
    assert!(sk.alternatives(8, 32).is_empty());
}

/// A point above a held triangle in space at given distances from its three
/// corners is where it is or mirrored through the triangle's plane: one
/// alternative, the mirror, a solution; and a plane through the triangle's
/// corners has none, though it can come out with its normal the other way
/// (the same plane, stored otherwise).
#[test]
fn a_point_in_space_mirrored_and_a_plane_that_is_one() {
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    let mut sk = SpaceSketch::new();
    let corners = [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 3.0, 0.0]].map(|[x, y, z]| {
        let p = sk.add_point(x, y, z);
        sk.fix_entity(p);
        p
    });
    let plane = sk.add_plane(0.1, -0.05, 1.0, 0.2);
    for &c in &corners {
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(c),
            plane,
        });
    }
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    assert_eq!(sk.alternatives(8, 64), Vec::new(), "the same plane");

    let apex = sk.add_point(1.2, 0.9, 2.1);
    for (&c, d) in corners.iter().zip([3.0, 4.0, 3.5]) {
        sk.add_constraint(SpaceConstraint::point_distance(
            SpacePointRef::Point(c),
            SpacePointRef::Point(apex),
            d,
        ));
    }
    assert!(sk.solve().converged);
    assert_eq!(sk.dof(), 0);
    let found = sk.alternatives(8, 64);
    assert_eq!(found.len(), 1, "{found:?}");
    let mut at = sk.clone();
    at.set_params(found[0].params.clone());
    let r = at.solve();
    assert!(r.converged && r.iterations == 0);
    let (z, mirrored) = (
        sk.point_coords(apex).unwrap().2,
        at.point_coords(apex).unwrap().2,
    );
    assert!(
        (z + mirrored).abs() < 1e-9 && z.abs() > 1.0,
        "{z} {mirrored}"
    );
}

/// A four-bar of rigid bodies on hinges, its crank driven: the other way it
/// goes together, the coupler and the rocker on the other side of the line
/// from the crank's tip to the rocker's pivot, and no copy of where it is with
/// a rotation stored as its negative.
#[test]
fn the_other_way_an_assembled_four_bar_goes_together() {
    use gcs::rigid3d::{
        assembly_alternatives, Constraint as Mate, ConstraintSolver, ConstraintSystem, Coordinate,
        Frame, Joint,
    };
    use glam::{DQuat, DVec3};
    let (ground, crank, coupler, rocker) = (4.0, 1.0, 3.5, 2.0);
    let mut system = ConstraintSystem::new();
    let base = system.add_component();
    let bodies = [(); 3].map(|_| system.add_component());
    system.add_constraint(Mate::fixed_with_orientation(
        base,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    // Each link along its own x from its first hinge; hinges about z.
    let at = |x: f64| Frame::new(DVec3::new(x, 0.0, 0.0), DQuat::IDENTITY);
    let shaft = system.add_constraint(Mate::joint(
        base,
        at(0.0),
        bodies[0],
        at(0.0),
        Joint::Revolute,
    ));
    system.add_constraint(Mate::joint(
        bodies[0],
        at(crank),
        bodies[1],
        at(0.0),
        Joint::Revolute,
    ));
    system.add_constraint(Mate::joint(
        bodies[1],
        at(coupler),
        bodies[2],
        at(rocker),
        Joint::Revolute,
    ));
    system.add_constraint(Mate::joint(
        bodies[2],
        at(0.0),
        base,
        at(ground),
        Joint::Revolute,
    ));
    system.add_constraint(Mate::drive(shaft, Coordinate::Angle, 0.9));
    // Drawn near the elbow-up way.
    let pos = vec![
        DVec3::ZERO,
        DVec3::ZERO,
        DVec3::new(0.62, 0.78, 0.0),
        DVec3::new(4.0, 0.0, 0.0),
    ];
    let rot = vec![
        DQuat::IDENTITY,
        DQuat::from_rotation_z(0.9),
        DQuat::from_rotation_z(0.3),
        DQuat::from_rotation_z(2.0),
    ];
    let here = ConstraintSolver::default().solve_from(&system, pos.clone(), rot.clone());
    assert!(here.converged);
    let found = assembly_alternatives(&system, &pos, &rot, 8, 64);
    assert_eq!(found.len(), 1, "{found:?}");
    let b = &found[0].params[7 * bodies[2]..7 * bodies[2] + 7];
    let turned = |q: DQuat| (q * DVec3::X).y.atan2((q * DVec3::X).x);
    let other = turned(DQuat::from_xyzw(b[3], b[4], b[5], b[6]));
    let mine = turned(here.rotations[bodies[2]]);
    assert!((other - mine).abs() > 0.5, "{mine} {other}");
}

/// A post upright at the end of a level beam on a workplane: the other way
/// it goes is the post pointing down, and the parameters of an alternative are
/// the 3D sketch's and then the workplane's, a solution of both.
#[test]
fn a_space_sketch_with_a_workplane_has_its_other_way() {
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    let mut sk = SpaceSketch::new();
    let w = sk.add_workplane([0.0, 0.0, 0.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]);
    let plane = sk.workplane_mut(w);
    let beam = plane.add_line(0.0, 0.0, 2.9, 0.2);
    plane.add_constraint(Constraint::fix_point(PointRef::LineStart(beam), 0.0, 0.0));
    plane.add_constraint(Constraint::Horizontal(beam));
    plane.add_constraint(Constraint::LineLength {
        line: beam,
        length: 3.0,
    });
    let post = sk.add_line(3.1, 0.1, 0.0, 3.0, 0.0, 1.9);
    sk.add_constraint(SpaceConstraint::coincident(
        SpacePointRef::LineStart(post),
        SpacePointRef::on(w, PointRef::LineEnd(beam)),
    ));
    sk.add_constraint(SpaceConstraint::LineParallelToDir {
        line: post,
        dx: 0.0,
        dy: 0.0,
        dz: 1.0,
    });
    sk.add_constraint(SpaceConstraint::LineLength {
        line: post,
        length: 2.0,
    });
    assert!(sk.solve().converged);
    let found = sk.alternatives(8, 32);
    let own = sk.params.len();
    let down = found.iter().find(|a| a.params[5] < -1.0);
    let down = down.unwrap_or_else(|| panic!("{found:?}"));
    for a in &found {
        let mut at = sk.clone();
        at.set_params(a.params[..own].to_vec());
        at.workplane_mut(w).set_params(a.params[own..].to_vec());
        let r = at.solve();
        assert!(r.converged && r.iterations == 0, "{a:?}");
    }
    assert!((down.params[5] + 2.0).abs() < 1e-9, "{down:?}");
}
