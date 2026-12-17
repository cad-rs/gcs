//! What a solve keeps of the structure between solves: of a 2D sketch (P3.4),
//! and of a 3D sketch and an assembly (C-05).
//!
//! A sketch keeps its components and, per component, what its solve needs
//! that depends on the structure alone, while the topology revision and the
//! entity list stay the same. Every test here compares a sketch that was
//! solved before the edit (and so may reuse what it kept) with one built
//! directly in the edited state and never solved: the two must agree bit
//! for bit.

use gcs::constraint::Constraint;
use gcs::constraint::Constraint::*;
use gcs::entity::PointRef;
use gcs::Sketch;

fn bits(sk: &Sketch) -> Vec<u64> {
    sk.params_snapshot().iter().map(|v| v.to_bits()).collect()
}

/// Two rectangles, one fixed at the origin and one hanging on its corner;
/// `width` is the bottom length of the first.
fn rectangles(width: f64) -> Sketch {
    let mut sk = Sketch::new();
    let mut anchor: Option<PointRef> = None;
    for i in 0..2 {
        let x = i as f64 * 7.0;
        let origin = sk.add_point(x, 0.0);
        let b = sk.add_line(x, 0.0, x + 6.0, 0.1);
        let r = sk.add_line(x + 6.0, 0.0, x + 6.2, 4.0);
        let t = sk.add_line(x + 6.0, 4.0, x, 4.1);
        let l = sk.add_line(x, 4.0, x, 0.0);
        sk.add_constraint(match anchor {
            None => Constraint::fix_point(origin, 0.0, 0.0),
            Some(at) => Coincident(PointRef::Point(origin), at),
        });
        sk.add_constraint(Coincident(PointRef::LineStart(b), PointRef::Point(origin)));
        for (a, z) in [(b, r), (r, t), (t, l), (l, b)] {
            sk.add_constraint(Coincident(PointRef::LineEnd(a), PointRef::LineStart(z)));
        }
        sk.add_constraint(Horizontal(b));
        sk.add_constraint(Horizontal(t));
        sk.add_constraint(Vertical(r));
        sk.add_constraint(Vertical(l));
        sk.add_constraint(LineLength {
            line: b,
            length: if i == 0 { width } else { 5.0 },
        });
        sk.add_constraint(LineLength {
            line: r,
            length: 4.0,
        });
        anchor = Some(PointRef::LineEnd(b));
    }
    sk
}

#[test]
fn a_dimension_edit_resolves_as_a_fresh_sketch_would() {
    let mut kept = rectangles(6.0);
    assert!(kept.solve().converged);
    let start = kept.params_snapshot();
    // The first rectangle's width is constraint 10.
    assert!(kept.set_constraint_value(10, 8.5));
    assert!(kept.solve().converged);

    let mut fresh = rectangles(8.5);
    fresh.set_params(start);
    assert!(fresh.solve().converged);
    assert_eq!(bits(&kept), bits(&fresh));
}

#[test]
fn structural_edits_after_a_solve_are_seen() {
    // Each edit, made after a solve, against the same edit made before any.
    type Edit = fn(&mut Sketch);
    let edits: [(&str, Edit); 4] = [
        ("suppress a length", |sk| {
            sk.set_constraint_enabled(11, false);
        }),
        ("add a distance", |sk| {
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(0),
                PointRef::LineEnd(6),
                9.0,
            ));
        }),
        ("fix a coordinate", |sk| {
            let x = sk.entity_param_range(7).start;
            sk.fix_param(x);
        }),
        ("remove a constraint", |sk| {
            sk.remove_constraint(9);
        }),
    ];
    for (name, edit) in edits {
        let mut kept = rectangles(6.0);
        assert!(kept.solve().converged, "{name}");
        let start = kept.params_snapshot();
        edit(&mut kept);
        let a = kept.solve();

        let mut fresh = rectangles(6.0);
        fresh.set_params(start);
        edit(&mut fresh);
        let b = fresh.solve();
        assert_eq!(a.status, b.status, "{name}");
        assert_eq!(a.iterations, b.iterations, "{name}");
        assert_eq!(bits(&kept), bits(&fresh), "{name}");
    }
}

#[test]
fn entities_edited_directly_are_seen() {
    // The entity list is public: swapping two points re-points the
    // constraints at the other's parameters without any revision change.
    let build = || {
        let mut sk = Sketch::new();
        let p = sk.add_point(0.3, 0.2);
        let q = sk.add_point(4.0, 5.5);
        let r = sk.add_point(1.0, 1.0);
        sk.add_constraint(Constraint::fix_point(p, 0.0, 0.0));
        sk.add_constraint(Constraint::point_distance(p, r, 2.0));
        sk.add_constraint(Constraint::fix_point(q, 5.0, 5.0));
        sk
    };
    let mut kept = build();
    assert!(kept.solve().converged);
    let start = kept.params_snapshot();
    kept.entities.swap(0, 1);
    let a = kept.solve();

    let mut fresh = build();
    fresh.set_params(start);
    fresh.entities.swap(0, 1);
    let b = fresh.solve();
    assert!(b.converged, "{b:?}");
    assert_eq!(a.status, b.status);
    assert_eq!(bits(&kept), bits(&fresh));
}

#[test]
fn a_clone_edited_on_its_own_does_not_disturb_the_original() {
    let mut original = rectangles(6.0);
    assert!(original.solve().converged);
    let mut copy = original.clone();
    copy.replace_constraint(
        10,
        LineLength {
            line: 1,
            length: 3.0,
        },
    );
    assert!(copy.solve().converged);

    let start = original.params_snapshot();
    assert!(original.set_constraint_value(11, 4.5));
    assert!(original.solve().converged);
    let mut fresh = rectangles(6.0);
    fresh.set_params(start);
    assert!(fresh.set_constraint_value(11, 4.5));
    assert!(fresh.solve().converged);
    assert_eq!(bits(&original), bits(&fresh));
}

/// The same of a 3D sketch (C-05): it keeps its components and their plans,
/// as a 2D sketch does.
mod space {
    use gcs::space3d::{SpaceConstraint, SpaceSketch};
    use glam::DVec3;

    fn bits(sk: &SpaceSketch) -> Vec<u64> {
        sk.params_snapshot().iter().map(|v| v.to_bits()).collect()
    }

    /// Two frames of points, each point after the first three tied to the
    /// three before it, the first three of each held where they are; a line
    /// between two points of the second. `first` is the length of the first
    /// tie (constraint 3).
    fn frames(first: f64) -> SpaceSketch {
        let mut sk = SpaceSketch::new();
        let mut ends = Vec::new();
        for frame in 0..2 {
            let at = |i: usize| {
                let t = i as f64 * 0.9;
                DVec3::new(
                    20.0 * frame as f64 + 2.0 * t.cos(),
                    2.0 * t.sin(),
                    0.7 * i as f64,
                )
            };
            // Drawn a little off where the ties put them.
            let off = |i: usize| at(i) + DVec3::new(0.02, -0.01, 0.015) * (i % 3) as f64;
            let points: Vec<usize> = (0..8)
                .map(|i| {
                    let p = off(i);
                    sk.add_point(p.x, p.y, p.z)
                })
                .collect();
            for &p in &points[..3] {
                let q = off(p - points[0]);
                sk.add_constraint(SpaceConstraint::fix_point(p, q.x, q.y, q.z));
            }
            for i in 3..8 {
                for back in 1..=3 {
                    let mut length = (at(i) - at(i - back)).length();
                    if frame == 0 && i == 3 && back == 1 {
                        length = first;
                    }
                    sk.add_constraint(SpaceConstraint::point_distance(
                        points[i],
                        points[i - back],
                        length,
                    ));
                }
            }
            ends.push((points[5], points[7]));
        }
        let (a, b) = ends[1];
        let line = sk.add_line(20.0, 0.0, 0.0, 21.0, 1.0, 3.0);
        sk.add_constraint(SpaceConstraint::coincident(
            gcs::space3d::SpacePointRef::LineStart(line),
            a,
        ));
        sk.add_constraint(SpaceConstraint::coincident(
            gcs::space3d::SpacePointRef::LineEnd(line),
            b,
        ));
        sk
    }

    /// The length of the first tie as the frames are drawn.
    fn natural() -> f64 {
        let at = |i: f64| DVec3::new(2.0 * (0.9 * i).cos(), 2.0 * (0.9 * i).sin(), 0.7 * i);
        (at(3.0) - at(2.0)).length()
    }

    #[test]
    fn a_dimension_edit_resolves_as_a_fresh_sketch_would() {
        let first = natural();
        let mut kept = frames(first);
        assert!(kept.solve().converged);
        let start = kept.params_snapshot();
        assert!(kept.set_constraint_value(3, first + 0.05));
        let a = kept.solve();
        assert!(a.converged, "{a:?}");

        let mut fresh = frames(first + 0.05);
        fresh.set_params(start);
        let b = fresh.solve();
        assert_eq!((a.status, a.iterations), (b.status, b.iterations));
        assert_eq!(bits(&kept), bits(&fresh));
    }

    #[test]
    fn structural_edits_after_a_solve_are_seen() {
        type Edit = fn(&mut SpaceSketch);
        let edits: [(&str, Edit); 5] = [
            ("suppress a tie", |sk| {
                sk.set_constraint_enabled(7, false);
            }),
            ("add a point on a tie", |sk| {
                let p = sk.add_point(1.0, 2.0, 3.0);
                sk.add_constraint(SpaceConstraint::point_distance(p, 4, 1.5));
            }),
            ("fix a coordinate", |sk| {
                let x = sk.entities[6].param_start;
                sk.fix_param(x);
            }),
            ("remove a constraint", |sk| {
                sk.remove_constraint(9);
            }),
            ("make a tie a limit", |sk| {
                sk.set_constraint_limits(5, Some((0.0, 10.0)));
            }),
        ];
        for (name, edit) in edits {
            let mut kept = frames(natural());
            assert!(kept.solve().converged, "{name}");
            let start = kept.params_snapshot();
            edit(&mut kept);
            let a = kept.solve();

            let mut fresh = frames(natural());
            fresh.set_params(start);
            edit(&mut fresh);
            let b = fresh.solve();
            assert_eq!(a.status, b.status, "{name}");
            assert_eq!(a.iterations, b.iterations, "{name}");
            assert_eq!(bits(&kept), bits(&fresh), "{name}");
        }
    }

    #[test]
    fn entities_edited_directly_are_seen() {
        let build = || {
            let mut sk = SpaceSketch::new();
            let p = sk.add_point(0.3, 0.2, 0.1);
            let q = sk.add_point(4.0, 5.5, 5.0);
            let r = sk.add_point(1.0, 1.0, 1.0);
            sk.add_constraint(SpaceConstraint::fix_point(p, 0.0, 0.0, 0.0));
            sk.add_constraint(SpaceConstraint::point_distance(p, r, 2.0));
            sk.add_constraint(SpaceConstraint::fix_point(q, 5.0, 5.0, 5.0));
            sk
        };
        let mut kept = build();
        assert!(kept.solve().converged);
        let start = kept.params_snapshot();
        kept.entities.swap(0, 1);
        let a = kept.solve();

        let mut fresh = build();
        fresh.set_params(start);
        fresh.entities.swap(0, 1);
        let b = fresh.solve();
        assert!(b.converged, "{b:?}");
        assert_eq!(a.status, b.status);
        assert_eq!(bits(&kept), bits(&fresh));
    }

    #[test]
    fn a_clone_edited_on_its_own_does_not_disturb_the_original() {
        let mut original = frames(natural());
        assert!(original.solve().converged);
        let mut copy = original.clone();
        copy.set_constraint_enabled(4, false);
        assert!(copy.solve().converged);

        let start = original.params_snapshot();
        assert!(original.set_constraint_value(3, natural() + 0.05));
        assert!(original.solve().converged);
        let mut fresh = frames(natural());
        fresh.set_params(start);
        assert!(fresh.set_constraint_value(3, natural() + 0.05));
        assert!(fresh.solve().converged);
        assert_eq!(bits(&original), bits(&fresh));
    }
}

/// The same of an assembly (C-05): solved through a shared reference, it
/// keeps its plans behind a lock.
mod assembly {
    use gcs::rigid3d::{Constraint, ConstraintSolver, ConstraintSystem, PoseSolveResult};
    use glam::{DQuat, DVec3};

    fn bits(r: &PoseSolveResult) -> Vec<u64> {
        let p = r.positions.iter().flat_map(|p| p.to_array());
        let q = r.rotations.iter().flat_map(|q| q.to_array());
        p.chain(q).map(f64::to_bits).collect()
    }

    /// Ground and two chains of four bodies hanging off it, each body put on
    /// the one before by two coincident pairs and an angle; `angle` is that of
    /// the second body of the first chain (constraint 6).
    fn chains(angle: f64) -> ConstraintSystem {
        let mut system = ConstraintSystem::with_components(9);
        system.add_constraint(Constraint::fixed_with_orientation(
            0,
            DVec3::ZERO,
            DQuat::IDENTITY,
        ));
        for chain in 0..2 {
            let mut base = 0;
            for k in 0..4 {
                let body = 1 + 4 * chain + k;
                let shift = if k == 0 {
                    DVec3::Z * 4.0 * chain as f64
                } else {
                    DVec3::ZERO
                };
                system.add_constraint(Constraint::coincident(
                    base,
                    DVec3::new(3.0, 0.0, 0.0) + shift,
                    body,
                    DVec3::ZERO,
                ));
                system.add_constraint(Constraint::coincident(
                    base,
                    DVec3::new(5.0, 0.0, 0.0) + shift,
                    body,
                    DVec3::new(2.0, 0.0, 0.0),
                ));
                let value = if chain == 0 && k == 1 { angle } else { 1.2 };
                system.add_constraint(Constraint::angle(base, DVec3::Y, body, DVec3::Z, value));
                base = body;
            }
        }
        system
    }

    /// Where the bodies start: roughly along X, a little off.
    fn start(count: usize) -> (Vec<DVec3>, Vec<DQuat>) {
        let positions = (0..count)
            .map(|b| DVec3::new(3.0 * b as f64, 0.1, 0.05 * b as f64))
            .collect();
        let rotations = (0..count)
            .map(|b| DQuat::from_rotation_x(0.3 * b as f64))
            .collect();
        (positions, rotations)
    }

    #[test]
    fn a_dimension_edit_resolves_as_a_fresh_assembly_would() {
        let solver = ConstraintSolver::new();
        let mut kept = chains(1.2);
        let (p, q) = start(kept.num_components);
        let first = solver.solve_from(&kept, p, q);
        assert!(first.converged, "{:?}", first.status);
        assert!(kept.set_constraint_value(6, 1.0));
        let a = solver.solve_from(&kept, first.positions.clone(), first.rotations.clone());
        assert!(a.converged, "{:?}", a.status);

        let fresh = chains(1.0);
        let b = solver.solve_from(&fresh, first.positions, first.rotations);
        assert_eq!((a.status, a.iterations), (b.status, b.iterations));
        assert_eq!(bits(&a), bits(&b));
    }

    #[test]
    fn structural_edits_after_a_solve_are_seen() {
        type Edit = fn(&mut ConstraintSystem);
        let edits: [(&str, Edit); 5] = [
            ("suppress an angle", |s| {
                s.set_constraint_enabled(9, false);
            }),
            ("add a body", |s| {
                let body = s.add_component();
                s.add_constraint(Constraint::coincident(8, DVec3::X, body, DVec3::ZERO));
            }),
            ("remove a constraint", |s| {
                s.remove_constraint(4);
            }),
            ("ground a body in place of an angle", |s| {
                s.replace_constraint(
                    12,
                    Constraint::fixed_with_orientation(4, DVec3::ZERO, DQuat::IDENTITY),
                );
            }),
            ("join the chains", |s| {
                s.add_constraint(Constraint::distance(4, DVec3::ZERO, 8, DVec3::ZERO, 4.0));
            }),
        ];
        let solver = ConstraintSolver::new();
        for (name, edit) in edits {
            let mut kept = chains(1.2);
            let (p, q) = start(kept.num_components);
            let first = solver.solve_from(&kept, p, q);
            assert!(first.converged, "{name}");
            edit(&mut kept);
            let (mut p, mut q) = (first.positions.clone(), first.rotations.clone());
            p.resize(kept.num_components, DVec3::ZERO);
            q.resize(kept.num_components, DQuat::IDENTITY);
            let a = solver.solve_from(&kept, p.clone(), q.clone());

            let mut fresh = chains(1.2);
            edit(&mut fresh);
            let b = solver.solve_from(&fresh, p, q);
            assert_eq!(a.status, b.status, "{name}");
            assert_eq!(a.iterations, b.iterations, "{name}");
            assert_eq!(bits(&a), bits(&b), "{name}");
        }
    }

    #[test]
    fn constraints_edited_directly_are_seen() {
        // The constraint list is public: a mate put in place of another goes
        // unnoticed by the revision. One of as many equations between other
        // bodies (the first of the second chain's on two of the first's), and
        // one that grounds a body.
        type Edit = fn(&mut ConstraintSystem);
        let edits: [(&str, Edit); 2] = [
            ("between other bodies", |s| {
                s.constraints[13] = Constraint::coincident(2, DVec3::X, 7, DVec3::ZERO);
            }),
            ("grounding", |s| {
                s.constraints[12] =
                    Constraint::fixed_with_orientation(4, DVec3::ZERO, DQuat::IDENTITY);
            }),
        ];
        for (name, edit) in edits {
            let solver = ConstraintSolver::new();
            let mut kept = chains(1.2);
            let (p, q) = start(kept.num_components);
            let first = solver.solve_from(&kept, p, q);
            assert!(first.converged, "{name}");
            edit(&mut kept);
            let a = solver.solve_from(&kept, first.positions.clone(), first.rotations.clone());

            let mut fresh = chains(1.2);
            edit(&mut fresh);
            let b = solver.solve_from(&fresh, first.positions, first.rotations);
            assert_eq!((a.status, a.iterations), (b.status, b.iterations), "{name}");
            assert_eq!(bits(&a), bits(&b), "{name}");
        }
    }

    #[test]
    fn a_clone_edited_on_its_own_does_not_disturb_the_original() {
        let solver = ConstraintSolver::new();
        let mut original = chains(1.2);
        let (p, q) = start(original.num_components);
        let first = solver.solve_from(&original, p, q);
        assert!(first.converged);
        let mut copy = original.clone();
        copy.set_constraint_enabled(5, false);
        let r = solver.solve_from(&copy, first.positions.clone(), first.rotations.clone());
        assert!(r.converged);

        assert!(original.set_constraint_value(6, 1.4));
        let a = solver.solve_from(&original, first.positions.clone(), first.rotations.clone());
        let fresh = chains(1.4);
        let b = solver.solve_from(&fresh, first.positions, first.rotations);
        assert!(a.converged);
        assert_eq!(bits(&a), bits(&b));
    }

    #[test]
    fn a_selection_of_components_resolves_as_a_fresh_assembly_would() {
        // Grounded, the two chains are two clusters of one component; a
        // grouping of the host's own that cuts one is solved as it says.
        let solver = ConstraintSolver::new();
        let mut kept = chains(1.2);
        let (p, q) = start(kept.num_components);
        let first = solver.solve_from(&kept, p, q);
        assert!(first.converged);
        assert!(kept.set_constraint_value(6, 0.9));
        let fresh = chains(0.9);
        let whole = ConstraintSolver::components(&kept);
        let cut: Vec<Vec<usize>> = vec![(0..7).collect(), (7..kept.constraints.len()).collect()];
        for groups in [whole, cut] {
            for only in [None, Some(&[0][..])] {
                let (p, q) = (first.positions.clone(), first.rotations.clone());
                let a = solver.solve_components_from(&kept, &groups, only, p.clone(), q.clone());
                let b = solver.solve_components_from(&fresh, &groups, only, p, q);
                assert_eq!((a.status, a.iterations), (b.status, b.iterations));
                assert_eq!(bits(&a), bits(&b));
            }
        }
    }
}
