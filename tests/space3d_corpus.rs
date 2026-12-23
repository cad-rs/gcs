//! 3D GCS corpus (solver 3D-0 acceptance).
//!
//! Convergence, conflict detection, redundancy diagnosis, determinism,
//! incremental re-solve, and plane parameterization hardening over the
//! [`SpaceSketch`] API. The corpus mirrors the 2D solver's discipline: every
//! case asserts on the solver/diagnosis answer, not on intermediate trace
//! output.

use std::time::Instant;

#[cfg(feature = "schema")]
#[path = "support/schema.rs"]
mod schema;

use gcs::entity::PointRef;
use gcs::space3d::constraint::SpaceConstraint;
use gcs::space3d::entity::SpacePointRef;
use gcs::space3d::{SpaceBy, SpaceSketch};
use gcs::{EntityStatus, Expr, SolveStatus};
use glam::DVec3;

// ── helpers ──────────────────────────────────────────────────────────────────

fn dist(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    let (dx, dy, dz) = (a.0 - b.0, a.1 - b.1, a.2 - b.2);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn solve(sk: &mut SpaceSketch) {
    let r = sk.solve();
    assert!(
        r.converged,
        "solve did not converge: residual={}, iterations={}",
        r.residual, r.iterations
    );
}

fn assert_near(a: f64, b: f64, tol: f64, label: &str) {
    assert!((a - b).abs() < tol, "{label}: expected {b}, got {a}");
}

fn plane_normal(sk: &SpaceSketch, plane: usize) -> (f64, f64, f64) {
    let e = &sk.entities[plane];
    (
        sk.params[e.param(0)],
        sk.params[e.param(1)],
        sk.params[e.param(2)],
    )
}

fn point3(sk: &SpaceSketch, id: usize) -> (f64, f64, f64) {
    sk.point_coords(id).unwrap()
}

// ── convergence corpus ───────────────────────────────────────────────────────

#[test]
fn convergence_corpus() {
    // 1. Distance chain between three free points anchored at one fixed point.
    {
        let mut sk = SpaceSketch::new();
        let p0 = sk.add_point(0.0, 0.0, 0.0);
        let p1 = sk.add_point(2.0, 1.0, 0.0);
        let p2 = sk.add_point(4.0, 3.0, 1.0);
        sk.add_constraint(SpaceConstraint::fix_point(p0, 0.0, 0.0, 0.0));
        sk.add_constraint(SpaceConstraint::point_distance(p0, p1, 3.0));
        sk.add_constraint(SpaceConstraint::point_distance(p1, p2, 4.0));
        solve(&mut sk);
        assert_near(
            dist(point3(&sk, p0), point3(&sk, p1)),
            3.0,
            1e-8,
            "chain d01",
        );
        assert_near(
            dist(point3(&sk, p1), point3(&sk, p2)),
            4.0,
            1e-8,
            "chain d12",
        );
    }

    // 2. Driven line: fixed start, prescribed length and axial direction.
    {
        let mut sk = SpaceSketch::new();
        let l = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineStart(l),
            0.0,
            0.0,
            0.0,
        ));
        sk.add_constraint(SpaceConstraint::LineLength {
            line: l,
            length: 5.0,
        });
        sk.add_constraint(SpaceConstraint::LineParallelToDir {
            line: l,
            dx: 0.0,
            dy: 0.0,
            dz: 1.0,
        });
        solve(&mut sk);
        let (_, _, _, x2, y2, z2) = sk.line_endpoints(l).unwrap();
        assert_near(
            (x2 * x2 + y2 * y2 + z2 * z2).sqrt(),
            5.0,
            1e-8,
            "line length",
        );
        assert_near(x2, 0.0, 1e-8, "line dx");
        assert_near(y2, 0.0, 1e-8, "line dy");
    }

    // 3. Point pulled onto a sphere surface (non-equatorial start).
    {
        let mut sk = SpaceSketch::new();
        let p = sk.add_point(1.0, 2.0, 1.0);
        let s = sk.add_sphere(0.0, 0.0, 0.0, 3.0);
        sk.fix_entity(s);
        let start = sk.entities[p].param_start;
        sk.fix_param(start);
        sk.fix_param(start + 1);
        sk.add_constraint(SpaceConstraint::PointOnSphere {
            point: SpacePointRef::Point(p),
            sphere: s,
        });
        solve(&mut sk);
        assert_near(
            dist(point3(&sk, p), (0.0, 0.0, 0.0)),
            3.0,
            1e-8,
            "point on sphere",
        );
    }

    // 4. Point pulled onto a cylinder surface.
    {
        let mut sk = SpaceSketch::new();
        let p = sk.add_point(1.0, 1.0, 0.0);
        let c = sk.add_cylinder(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 2.0);
        sk.fix_entity(c);
        let start = sk.entities[p].param_start;
        sk.fix_param(start);
        sk.fix_param(start + 2);
        sk.add_constraint(SpaceConstraint::PointOnCylinder {
            point: SpacePointRef::Point(p),
            cylinder: c,
        });
        solve(&mut sk);
        let q = point3(&sk, p);
        let perp = (q.0 * q.0 + q.1 * q.1).sqrt();
        assert_near(perp, 2.0, 1e-8, "point on cylinder");
    }

    // 5. Line made perpendicular to a fixed plane.
    {
        let mut sk = SpaceSketch::new();
        let l = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        let plane = sk.add_plane(0.0, 0.0, 1.0, 0.0);
        sk.fix_entity(plane);
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineStart(l),
            0.0,
            0.0,
            0.0,
        ));
        sk.add_constraint(SpaceConstraint::LinePerpendicularPlane { line: l, plane });
        solve(&mut sk);
        let (_, _, _, x2, y2, z2) = sk.line_endpoints(l).unwrap();
        assert_near(x2, 0.0, 1e-8, "perp-plane dx");
        assert_near(y2, 0.0, 1e-8, "perp-plane dy");
        assert!(z2.abs() > 0.5, "line should keep a z direction, got {z2}");
    }

    // 6. Angle between two lines driven to 90 degrees.
    {
        let mut sk = SpaceSketch::new();
        let l1 = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        sk.fix_entity(l1);
        let l2 = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineStart(l2),
            0.0,
            0.0,
            0.0,
        ));
        sk.add_constraint(SpaceConstraint::AngleLineLine {
            l1,
            l2,
            angle_rad: std::f64::consts::FRAC_PI_2,
        });
        solve(&mut sk);
        let (_, _, _, x2, y2, z2) = sk.line_endpoints(l2).unwrap();
        assert!(x2.abs() < 1e-8, "perpendicular x: {x2}");
        let _ = (y2, z2);
    }

    // 7. Free plane fully determined by a normal target and a fixed point.
    {
        let mut sk = SpaceSketch::new();
        let plane = sk.add_plane(0.3, -0.4, 0.5, 1.2);
        let p = sk.add_point(0.0, 0.0, 5.0);
        sk.fix_entity(p);
        sk.add_constraint(SpaceConstraint::PlaneNormal {
            plane,
            nx: 0.0,
            ny: 0.0,
            nz: 1.0,
        });
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(p),
            plane,
        });
        solve(&mut sk);
        let n = plane_normal(&sk, plane);
        assert_near(n.0, 0.0, 1e-8, "plane nx");
        assert_near(n.1, 0.0, 1e-8, "plane ny");
        assert_near(n.2, 1.0, 1e-8, "plane nz");
        let e = &sk.entities[plane];
        assert_near(sk.params[e.param(3)], 5.0, 1e-8, "plane d");
        assert_eq!(
            sk.diagnose().dof,
            0,
            "determined plane is fully constrained"
        );
    }

    // 8. Externally tangent spheres with one free center coordinate.
    {
        let mut sk = SpaceSketch::new();
        let s1 = sk.add_sphere(0.0, 0.0, 0.0, 2.0);
        sk.fix_entity(s1);
        let s2 = sk.add_sphere(5.0, 0.0, 0.0, 1.0);
        let start = sk.entities[s2].param_start;
        for k in [1usize, 2, 3] {
            sk.fix_param(start + k);
        }
        sk.add_constraint(SpaceConstraint::SphereTangent {
            s1,
            s2,
            external: true,
        });
        solve(&mut sk);
        let e = &sk.entities[s2];
        let cx = sk.params[e.param(0)];
        assert_near(cx, 3.0, 1e-8, "sphere tangent center x");
    }

    // 9. Tangent cylinders with one free axis-distance coordinate.
    {
        let mut sk = SpaceSketch::new();
        let c1 = sk.add_cylinder(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0);
        sk.fix_entity(c1);
        let c2 = sk.add_cylinder(5.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.5);
        let start = sk.entities[c2].param_start;
        for k in [1usize, 2, 3, 4, 5, 6] {
            sk.fix_param(start + k);
        }
        sk.add_constraint(SpaceConstraint::CylinderTangent {
            c1,
            c2,
            external: true,
        });
        solve(&mut sk);
        let e = &sk.entities[c2];
        assert_near(
            sk.params[e.param(0)],
            2.5,
            1e-8,
            "cylinder tangent center x",
        );
    }

    // 10. Plane tangent to a sphere with a free offset.
    {
        let mut sk = SpaceSketch::new();
        let sphere = sk.add_sphere(0.0, 0.0, 0.0, 3.0);
        sk.fix_entity(sphere);
        let plane = sk.add_plane(0.0, 0.0, 1.0, 1.0);
        let start = sk.entities[plane].param_start;
        for k in [0usize, 1, 2] {
            sk.fix_param(start + k);
        }
        sk.add_constraint(SpaceConstraint::PlaneTangentToSphere { plane, sphere });
        solve(&mut sk);
        let e = &sk.entities[plane];
        assert_near(sk.params[e.param(3)], 3.0, 1e-8, "tangent plane offset");
    }

    // 11. Line pulled into a fixed plane.
    {
        let mut sk = SpaceSketch::new();
        let plane = sk.add_plane(0.0, 0.0, 1.0, 2.0);
        sk.fix_entity(plane);
        let l = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 0.0);
        let start = sk.entities[l].param_start;
        for k in [0usize, 1, 3, 4] {
            sk.fix_param(start + k);
        }
        sk.add_constraint(SpaceConstraint::LineInPlane { line: l, plane });
        solve(&mut sk);
        assert_near(sk.params[start + 2], 2.0, 1e-8, "line start z");
        assert_near(sk.params[start + 5], 2.0, 1e-8, "line end z");
    }

    // 12. Concentric spheres.
    {
        let mut sk = SpaceSketch::new();
        let s1 = sk.add_sphere(1.0, 2.0, 3.0, 1.0);
        sk.fix_entity(s1);
        let s2 = sk.add_sphere(5.0, 5.0, 5.0, 2.0);
        let start = sk.entities[s2].param_start;
        sk.fix_param(start + 3);
        sk.add_constraint(SpaceConstraint::Concentric3D(s1, s2));
        solve(&mut sk);
        let e = &sk.entities[s2];
        let c = (
            sk.params[e.param(0)],
            sk.params[e.param(1)],
            sk.params[e.param(2)],
        );
        assert_near(dist(c, (1.0, 2.0, 3.0)), 0.0, 1e-8, "concentric centers");
    }

    // 13. Parallel lines.
    {
        let mut sk = SpaceSketch::new();
        let l1 = sk.add_line(0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
        sk.fix_entity(l1);
        let l2 = sk.add_line(2.0, 0.0, 0.0, 3.0, 1.0, 1.0);
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineStart(l2),
            2.0,
            0.0,
            0.0,
        ));
        sk.add_constraint(SpaceConstraint::LineParallelLine(l1, l2));
        solve(&mut sk);
        let (_, _, _, x2, y2, z2) = sk.line_endpoints(l2).unwrap();
        assert_near(x2 - 2.0, 0.0, 1e-8, "parallel dx");
        assert_near(z2, 0.0, 1e-8, "parallel dz");
        let _ = y2;
    }
}

/// Every constraint of these cases takes part in the conflict: one minimal
/// set, newest first, and with its newest member off the sketch solves.
fn assert_conflict(sk: &SpaceSketch, want: &[usize]) {
    let found = sk.conflicts();
    assert_eq!(
        found,
        vec![gcs::Conflict {
            constraints: want.to_vec()
        }]
    );
    let mut fixed = sk.clone();
    fixed.set_constraint_enabled(found[0].suggested(), false);
    assert!(fixed.solve().converged);
}

// ── conflict corpus ──────────────────────────────────────────────────────────

#[test]
fn conflict_double_fixed_point() {
    let mut sk = SpaceSketch::new();
    let p = sk.add_point(0.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(p, 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::fix_point(p, 1.0, 1.0, 1.0));
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    assert_conflict(&sk, &[1, 0]);
}

#[test]
fn conflict_distance_beyond_pinned_span() {
    let mut sk = SpaceSketch::new();
    let p0 = sk.add_point(0.0, 0.0, 0.0);
    let p1 = sk.add_point(1.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(p0, 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::fix_point(p1, 1.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::point_distance(p0, p1, 5.0));
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    assert_conflict(&sk, &[2, 1, 0]);
}

#[test]
fn conflict_line_length_vs_pinned_ends() {
    let mut sk = SpaceSketch::new();
    let l = sk.add_line(0.0, 0.0, 0.0, 3.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(l),
        0.0,
        0.0,
        0.0,
    ));
    sk.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineEnd(l),
        3.0,
        0.0,
        0.0,
    ));
    sk.add_constraint(SpaceConstraint::LineLength {
        line: l,
        length: 7.0,
    });
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    assert_conflict(&sk, &[2, 1, 0]);
}

#[test]
fn conflict_parallel_and_perpendicular() {
    let mut sk = SpaceSketch::new();
    let l1 = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    let l2 = sk.add_line(0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    sk.fix_entity(l1);
    sk.fix_entity(l2);
    sk.add_constraint(SpaceConstraint::LineParallelLine(l1, l2));
    sk.add_constraint(SpaceConstraint::LinePerpendicularLine(l1, l2));
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    // Both lines are held, at right angles: being parallel fails alone.
    assert_conflict(&sk, &[0]);
}

#[test]
fn conflict_plane_normals() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(0.3, -0.4, 0.5, 1.2);
    sk.add_constraint(SpaceConstraint::PlaneNormal {
        plane,
        nx: 0.0,
        ny: 0.0,
        nz: 1.0,
    });
    sk.add_constraint(SpaceConstraint::PlaneNormal {
        plane,
        nx: 1.0,
        ny: 0.0,
        nz: 0.0,
    });
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    assert_conflict(&sk, &[1, 0]);
}

#[test]
fn conflict_sphere_radius() {
    let mut sk = SpaceSketch::new();
    let s = sk.add_sphere(0.0, 0.0, 0.0, 2.0);
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: s,
        radius: 2.0,
    });
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: s,
        radius: 3.0,
    });
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    assert_conflict(&sk, &[1, 0]);
}

#[test]
fn conflict_cylinder_radius() {
    let mut sk = SpaceSketch::new();
    let c = sk.add_cylinder(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0);
    sk.add_constraint(SpaceConstraint::CylinderRadius {
        cylinder: c,
        radius: 1.0,
    });
    sk.add_constraint(SpaceConstraint::CylinderRadius {
        cylinder: c,
        radius: 2.0,
    });
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    assert_conflict(&sk, &[1, 0]);
}

#[test]
fn conflict_point_pinned_off_plane() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(0.0, 0.0, 1.0, 0.0);
    sk.fix_entity(plane);
    let p = sk.add_point(0.0, 0.0, 5.0);
    sk.fix_entity(p);
    sk.add_constraint(SpaceConstraint::PointOnPlane {
        point: SpacePointRef::Point(p),
        plane,
    });
    let d = sk.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert_every_entity(&sk, EntityStatus::Conflicting);
    assert_conflict(&sk, &[0]);
}

/// A line drawn with no length is no constraint's doing: the search counts
/// only what a solve collapses, as the solve itself does, and no longer
/// panics on such a sketch.
#[test]
fn conflict_next_to_a_line_drawn_with_no_length() {
    let mut sk = SpaceSketch::new();
    sk.add_line(1.0, 1.0, 1.0, 1.0, 1.0, 1.0);
    let p = sk.add_point(0.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(p, 2.0, 0.0, 0.0));
    assert_eq!(sk.conflicts(), Vec::new());
    sk.add_constraint(SpaceConstraint::fix_point(p, 3.0, 0.0, 0.0));
    assert_conflict(&sk, &[1, 0]);
}

/// Two coincident points given a distance stall where they stand (no
/// slope), but nothing disagrees: from a nudged start the distance is met,
/// so the search names no conflict (as in 2D, `tests/conflicts.rs`).
#[test]
fn coincident_points_given_a_distance_are_no_conflict() {
    let mut sk = SpaceSketch::new();
    let a = sk.add_point(0.0, 0.0, 0.0);
    let b = sk.add_point(0.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(a, 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::point_distance(a, b, 2.0));
    assert_eq!(sk.clone().solve().status, SolveStatus::Stalled);
    assert_eq!(sk.conflicts(), Vec::new());
}

// ── redundancy corpus ────────────────────────────────────────────────────────

fn assert_redundant(sk: &SpaceSketch, label: &str) {
    let d = sk.diagnose();
    assert!(
        !d.redundant.is_empty(),
        "{label}: expected a redundant row, got {d:?}"
    );
    assert!(
        d.conflicting.is_empty(),
        "{label}: misclassified as conflicting: {d:?}"
    );
    // Every entity of these cases carries the duplicated constraint;
    // solved, that is all there is to say about it (as authored it is
    // also unsolved, which outranks over-defined).
    let mut solved = sk.clone();
    assert!(solved.solve().converged, "{label}");
    assert_every_entity(&solved, EntityStatus::OverDefined);
}

/// Every entity of `sk` reports `state` (P4.1).
fn assert_every_entity(sk: &SpaceSketch, state: EntityStatus) {
    let status = sk.status();
    for (e, got) in status.entities.iter().enumerate() {
        assert_eq!(*got, Some(state), "entity {e}: {status:?}");
    }
}

#[test]
fn redundancy_corpus() {
    // 1. Duplicate fixed.
    {
        let mut sk = SpaceSketch::new();
        let p = sk.add_point(0.0, 0.0, 0.0);
        sk.add_constraint(SpaceConstraint::fix_point(p, 3.0, 4.0, 5.0));
        sk.add_constraint(SpaceConstraint::fix_point(p, 3.0, 4.0, 5.0));
        assert_redundant(&sk, "duplicate fixed");
    }

    // 2. Duplicate coincident.
    {
        let mut sk = SpaceSketch::new();
        let p1 = sk.add_point(0.0, 0.0, 0.0);
        let p2 = sk.add_point(5.0, 5.0, 5.0);
        sk.add_constraint(SpaceConstraint::coincident(p1, p2));
        sk.add_constraint(SpaceConstraint::coincident(p1, p2));
        assert_redundant(&sk, "duplicate coincident");
    }

    // 3. Duplicate point-on-plane.
    {
        let mut sk = SpaceSketch::new();
        let p = sk.add_point(0.0, 0.0, 0.0);
        let plane = sk.add_plane(0.0, 0.0, 1.0, 1.0);
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(p),
            plane,
        });
        sk.add_constraint(SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(p),
            plane,
        });
        assert_redundant(&sk, "duplicate point-on-plane");
    }

    // 4. Duplicate sphere radius.
    {
        let mut sk = SpaceSketch::new();
        let s = sk.add_sphere(0.0, 0.0, 0.0, 2.0);
        sk.add_constraint(SpaceConstraint::SphereRadius {
            sphere: s,
            radius: 2.0,
        });
        sk.add_constraint(SpaceConstraint::SphereRadius {
            sphere: s,
            radius: 2.0,
        });
        assert_redundant(&sk, "duplicate sphere radius");
    }

    // 5. Duplicate cylinder radius.
    {
        let mut sk = SpaceSketch::new();
        let c = sk.add_cylinder(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0);
        sk.add_constraint(SpaceConstraint::CylinderRadius {
            cylinder: c,
            radius: 2.0,
        });
        sk.add_constraint(SpaceConstraint::CylinderRadius {
            cylinder: c,
            radius: 2.0,
        });
        assert_redundant(&sk, "duplicate cylinder radius");
    }

    // 6. Duplicate line length.
    {
        let mut sk = SpaceSketch::new();
        let l = sk.add_line(0.0, 0.0, 0.0, 3.0, 4.0, 0.0);
        sk.add_constraint(SpaceConstraint::LineLength {
            line: l,
            length: 5.0,
        });
        sk.add_constraint(SpaceConstraint::LineLength {
            line: l,
            length: 5.0,
        });
        assert_redundant(&sk, "duplicate line length");
    }

    // 7. Duplicate perpendicular.
    {
        let mut sk = SpaceSketch::new();
        let l1 = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        let l2 = sk.add_line(0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
        sk.add_constraint(SpaceConstraint::LinePerpendicularLine(l1, l2));
        sk.add_constraint(SpaceConstraint::LinePerpendicularLine(l1, l2));
        assert_redundant(&sk, "duplicate perpendicular");
    }

    // 8. Duplicate point distance.
    {
        let mut sk = SpaceSketch::new();
        let p1 = sk.add_point(0.0, 0.0, 0.0);
        let p2 = sk.add_point(3.0, 4.0, 0.0);
        sk.add_constraint(SpaceConstraint::point_distance(p1, p2, 5.0));
        sk.add_constraint(SpaceConstraint::point_distance(p1, p2, 5.0));
        assert_redundant(&sk, "duplicate point distance");
    }
}

#[test]
fn dependency_group_names_the_whole_relation() {
    let mut sk = SpaceSketch::new();
    let s = sk.add_sphere(0.0, 0.0, 0.0, 2.0);
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: s,
        radius: 2.0,
    });
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: s,
        radius: 2.0,
    });
    let d = sk.diagnose();
    assert!(
        d.dependency_groups.iter().any(|g| g == &vec![0, 1]),
        "duplicate rows form one dependency group: {d:?}"
    );
}

// ── DOF (rank-based) corpus ──────────────────────────────────────────────────

#[test]
fn rank_based_dof_corpus() {
    let mut sk = SpaceSketch::new();
    let p = sk.add_point(1.0, 2.0, 3.0);
    assert_eq!(sk.diagnose().dof, 3, "free point has three DOF");
    assert_every_entity(&sk, EntityStatus::UnderDefined);
    sk.add_constraint(SpaceConstraint::fix_point(p, 1.0, 2.0, 3.0));
    assert_eq!(sk.diagnose().dof, 0, "fixed point has zero DOF");
    assert_eq!(sk.diagnose().rank, 3, "fixed point has rank three");
    assert_every_entity(&sk, EntityStatus::WellDefined);

    let mut sk = SpaceSketch::new();
    let a = sk.add_point(0.0, 0.0, 0.0);
    let b = sk.add_point(1.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::point_distance(a, b, 2.0));
    let d = sk.diagnose();
    assert_eq!(
        (d.rank, d.dof),
        (1, 5),
        "one distance removes one of six DOF: {d:?}"
    );

    let mut sk = SpaceSketch::new();
    sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    assert_eq!(sk.diagnose().dof, 6, "free line has six DOF");
    assert_every_entity(&sk, EntityStatus::UnderDefined);

    let mut sk = SpaceSketch::new();
    sk.add_sphere(0.0, 0.0, 0.0, 1.0);
    assert_eq!(sk.diagnose().dof, 4, "free sphere has four DOF");
    assert_every_entity(&sk, EntityStatus::UnderDefined);

    // A free plane has four storage coordinates but only three physical
    // DOF: the (normal, offset) scale direction is gauge.
    let mut sk = SpaceSketch::new();
    sk.add_plane(0.3, -0.4, 0.5, 1.2);
    assert_eq!(sk.diagnose().dof, 3, "free plane has three DOF");
    assert_every_entity(&sk, EntityStatus::UnderDefined);

    // Plane with a fixed offset: the gauge orbit is unavailable, the normal's
    // three coordinates are all physical.
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(0.3, -0.4, 0.5, 1.2);
    let start = sk.entities[plane].param_start;
    sk.fix_param(start + 3);
    assert_eq!(
        sk.diagnose().dof,
        3,
        "offset-fixed plane keeps three normal DOF"
    );
    assert_every_entity(&sk, EntityStatus::UnderDefined);
}

// ── determinism ──────────────────────────────────────────────────────────────

fn deterministic_system() -> SpaceSketch {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(0.3, -0.4, 0.5, 1.2);
    let p = sk.add_point(0.0, 0.0, 4.0);
    sk.fix_entity(p);
    sk.add_constraint(SpaceConstraint::PlaneNormal {
        plane,
        nx: 0.0,
        ny: 0.0,
        nz: 1.0,
    });
    sk.add_constraint(SpaceConstraint::PointOnPlane {
        point: SpacePointRef::Point(p),
        plane,
    });
    sk
}

#[test]
fn repeated_solve_is_bitwise_deterministic() {
    let mut a = deterministic_system();
    let mut b = deterministic_system();
    solve(&mut a);
    solve(&mut b);
    assert_eq!(
        a.params_snapshot(),
        b.params_snapshot(),
        "same input must give identical bits"
    );
}

#[test]
fn re_solve_at_the_solution_is_bitwise_stable() {
    let mut sk = deterministic_system();
    solve(&mut sk);
    let first = sk.params_snapshot();
    solve(&mut sk);
    assert_eq!(
        sk.params_snapshot(),
        first,
        "warm start at the solution must not move"
    );
}

#[test]
fn per_component_solve_matches_all_at_once() {
    fn build() -> SpaceSketch {
        let mut sk = SpaceSketch::new();
        let pa = sk.add_point(0.0, 0.0, 0.0);
        let pb = sk.add_point(4.0, 0.0, 0.0);
        sk.add_constraint(SpaceConstraint::fix_point(pa, 0.0, 0.0, 0.0));
        sk.add_constraint(SpaceConstraint::point_distance(pa, pb, 5.0));
        let s = sk.add_sphere(9.0, 9.0, 9.0, 2.0);
        sk.add_constraint(SpaceConstraint::SphereRadius {
            sphere: s,
            radius: 2.5,
        });
        sk
    }

    let mut all = build();
    solve(&mut all);

    let mut piecewise = build();
    let comps = piecewise.components();
    assert_eq!(comps.len(), 2, "two independent groups: {comps:?}");
    for c in 0..comps.len() {
        let r = piecewise.solve_selected(Some(&[c]));
        assert!(r.converged, "component {c}: residual {}", r.residual);
    }
    for (a, b) in all.params.iter().zip(piecewise.params.iter()) {
        assert!(
            (a - b).abs() < 1e-12,
            "per-component params diverge: {a} vs {b}"
        );
    }
}

#[test]
fn warm_start_from_drift_converges_to_the_same_fixed_point() {
    let mut clean = deterministic_system();
    solve(&mut clean);
    let target = clean.params_snapshot();

    let mut drifted = deterministic_system();
    drifted.drift_free_params(0.35, 0x5EED);
    solve(&mut drifted);
    for (i, (a, b)) in target.iter().zip(drifted.params.iter()).enumerate() {
        assert!(
            (a - b).abs() < 1e-8,
            "warm start changed the fixed point at param {i}: {a} vs {b}"
        );
    }
}

// ── incremental (component-local) solve ─────────────────────────────────────

fn incremental_system() -> SpaceSketch {
    let mut sk = SpaceSketch::new();
    let pa = sk.add_point(0.0, 0.0, 0.0);
    let pb = sk.add_point(4.0, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::fix_point(pa, 0.0, 0.0, 0.0));
    sk.add_constraint(SpaceConstraint::point_distance(pa, pb, 5.0));
    let s = sk.add_sphere(9.0, 9.0, 9.0, 2.0);
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: s,
        radius: 2.5,
    });
    sk
}

#[test]
fn incremental_resolve_leaves_other_components_bitwise_untouched() {
    let mut sk = incremental_system();
    solve(&mut sk);
    let sphere_start = sk.entities[2].param_start;
    let before_sphere: Vec<f64> = sk.params[sphere_start..sphere_start + 4].to_vec();

    // Drift group A's point and retarget its driving distance (constraint 1).
    let pb_start = sk.entities[1].param_start;
    sk.params[pb_start] += 0.8;
    sk.params[pb_start + 1] += 0.5;
    sk.constraints[1] = SpaceConstraint::PointDistance {
        p1: SpacePointRef::Point(0),
        p2: SpacePointRef::Point(1),
        distance: 3.0,
    };

    let r = sk.solve_incremental(&[1]);
    assert!(r.converged, "incremental residual {}", r.residual);

    // Group B (sphere) parameters are bitwise unchanged.
    for (k, before) in before_sphere.iter().enumerate() {
        assert_eq!(
            sk.params[sphere_start + k],
            *before,
            "untouched component param {} moved",
            sphere_start + k
        );
    }
    // Group A actually reached the new distance.
    let p0 = point3(&sk, 0);
    let p1 = point3(&sk, 1);
    assert_near(dist(p0, p1), 3.0, 1e-8, "incremental group A distance");
}

#[test]
fn incremental_selection_matches_a_full_solve() {
    let mut incremental = incremental_system();
    solve(&mut incremental);
    let mut full = incremental.clone();

    let pb_start = incremental.entities[1].param_start;
    for sk in [&mut incremental, &mut full] {
        sk.params[pb_start] += 0.8;
        sk.params[pb_start + 1] += 0.5;
        sk.constraints[1] = SpaceConstraint::PointDistance {
            p1: SpacePointRef::Point(0),
            p2: SpacePointRef::Point(1),
            distance: 3.0,
        };
    }
    let r_inc = incremental.solve_incremental(&[1]);
    assert!(r_inc.converged, "incremental residual {}", r_inc.residual);
    let r_full = full.solve();
    assert!(r_full.converged, "full residual {}", r_full.residual);

    for (a, b) in incremental.params.iter().zip(full.params.iter()) {
        assert!((a - b).abs() < 1e-12, "incremental vs full: {a} vs {b}");
    }
}

#[test]
fn empty_incremental_selection_does_not_move() {
    let mut sk = incremental_system();
    solve(&mut sk);
    let before = sk.params_snapshot();
    let r = sk.solve_incremental(&[]);
    assert!(r.converged, "settled system should report converged: {r:?}");
    assert_eq!(
        sk.params_snapshot(),
        before,
        "empty selection must not move params"
    );
}

#[test]
fn solve_selected_leaves_unselected_components_bitwise_untouched() {
    let mut sk = incremental_system();
    solve(&mut sk);
    let sphere_start = sk.entities[2].param_start;
    let before: Vec<f64> = sk.params[sphere_start..sphere_start + 4].to_vec();

    let pb_start = sk.entities[1].param_start;
    sk.params[pb_start] += 0.7;
    let comps = sk.components();
    let a_ord = comps.iter().position(|g| g.contains(&1)).expect("group A");
    let r = sk.solve_selected(Some(&[a_ord]));
    assert!(r.converged, "residual {}", r.residual);
    for (k, v) in before.iter().enumerate() {
        assert_eq!(
            sk.params[sphere_start + k],
            *v,
            "sphere param {} moved",
            sphere_start + k
        );
    }
}

// ── plane parameterization hardening ────────────────────────────────────────

#[test]
fn plane_insertion_pins_the_unit_normal_representation() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(3.0, 4.0, 0.0, 10.0);
    let e = &sk.entities[plane];
    assert_near(sk.params[e.param(0)], 0.6, 1e-15, "nx");
    assert_near(sk.params[e.param(1)], 0.8, 1e-15, "ny");
    assert_near(sk.params[e.param(2)], 0.0, 1e-15, "nz");
    assert_near(sk.params[e.param(3)], 2.0, 1e-15, "d");
}

#[test]
fn equivalent_plane_scalings_produce_identical_systems() {
    let mut a = SpaceSketch::new();
    let pa = a.add_plane(0.0, 0.0, 1.0, 10.0);
    let mut b = SpaceSketch::new();
    let pb = b.add_plane(0.0, 0.0, 5.0, 50.0);
    assert_eq!(
        a.params, b.params,
        "scaled representations must normalize identically"
    );
    let _ = (pa, pb);
    assert_eq!(
        a.diagnose(),
        b.diagnose(),
        "diagnosis must be scale invariant"
    );
}

#[test]
fn fixed_plane_parameters_are_not_renormalized() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(0.0, 0.0, 1.0, 2.0);
    let start = sk.entities[plane].param_start;
    // Deliberately de-normalize, then mask one coordinate: the gauge fix
    // must leave the whole plane alone (normalization would move a masked
    // value).
    sk.params[start] = 2.0;
    sk.params[start + 3] = 8.0;
    sk.fix_param(start);
    let before = sk.params_snapshot();
    sk.normalize_planes();
    assert_eq!(
        sk.params_snapshot(),
        before,
        "masked plane was renormalized"
    );
}

#[test]
fn solve_keeps_free_planes_unit_normal() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(6.0, -3.0, 0.0, 2.0);
    let p = sk.add_point(0.0, 0.0, 0.0);
    sk.fix_entity(p);
    sk.add_constraint(SpaceConstraint::PointOnPlane {
        point: SpacePointRef::Point(p),
        plane,
    });
    solve(&mut sk);
    let n = plane_normal(&sk, plane);
    let len = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
    assert_near(len, 1.0, 1e-12, "plane normal unit length after solve");
    let d = sk.params[sk.entities[plane].param(3)];
    assert_near(d, 0.0, 1e-8, "point at origin lies on the plane");
}

// ── performance evidence (ignored by default) ───────────────────────────────

/// System-level timing on a 150-point chain (~450 parameters): diagnosis,
/// full solve, and the no-op incremental path. Run it with:
/// `cargo test -p gcs --test space3d_corpus -- --ignored --nocapture space3d_system_bench`
#[test]
#[ignore]
fn space3d_system_bench() {
    let n = 150usize;
    let mut sk = SpaceSketch::new();
    for i in 0..n {
        sk.add_point(i as f64, (i % 7) as f64 * 0.1, 0.0);
    }
    sk.add_constraint(SpaceConstraint::fix_point(0, 0.0, 0.0, 0.0));
    for i in 0..n - 1 {
        sk.add_constraint(SpaceConstraint::point_distance(i, i + 1, 1.0));
    }

    let t0 = Instant::now();
    let d = sk.diagnose();
    let diagnose_us = t0.elapsed().as_secs_f64() * 1e6;
    println!(
        "diagnose (analytic assembly + QR): {diagnose_us:.0} us, rank {}, dof {}",
        d.rank, d.dof
    );

    let t1 = Instant::now();
    let r = sk.solve();
    let full_us = t1.elapsed().as_secs_f64() * 1e6;
    println!(
        "full solve: {full_us:.0} us (converged {}, iterations {})",
        r.converged, r.iterations
    );

    let t2 = Instant::now();
    let _ = sk.solve_incremental(&[]);
    let incremental_us = t2.elapsed().as_secs_f64() * 1e6;
    println!("empty incremental selection: {incremental_us:.0} us");
}

/// Two plane normals that cannot both hold are not "met" by a plane with
/// no normal at all: every relation between directions is a cross
/// product, which the zero vector satisfies, and a solve used to end
/// there in one iteration at a residual of zero. Now the component is put
/// back and the solve says it is stalled.
#[test]
fn a_solve_does_not_collapse_a_plane_normal() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(0.3, -0.4, 0.5, 1.2);
    for (nx, ny, nz) in [(0.0, 0.0, 1.0), (1.0, 0.0, 0.0)] {
        sk.add_constraint(SpaceConstraint::PlaneNormal { plane, nx, ny, nz });
    }
    let authored = plane_normal(&sk, plane);
    let result = sk.solve();
    assert!(
        !result.converged,
        "contradictory normals cannot be solved: {:?} {:.3e}",
        result.status, result.residual
    );
    assert_eq!(result.status, SolveStatus::Stalled);
    assert!(
        result.residual > 1e-3,
        "the reported residual is the one left behind: {:.3e}",
        result.residual
    );
    let now = plane_normal(&sk, plane);
    assert_eq!(
        now, authored,
        "a failed solve puts the plane back where it was"
    );
    // And the conflict is still found, as it was.
    assert!(!sk.diagnose().conflicting.is_empty());
}

/// A plane that was authored with no normal at all is left as it is: this
/// solve did not break it, and a host that built it that way keeps what it
/// had.
#[test]
fn a_plane_authored_without_a_normal_is_left_alone() {
    let mut sk = SpaceSketch::new();
    let plane = sk.add_plane(0.0, 0.0, 0.0, 0.0);
    let point = sk.add_point(1.0, 2.0, 3.0);
    sk.add_constraint(SpaceConstraint::Fixed {
        point: SpacePointRef::Point(point),
        x: 1.0,
        y: 2.0,
        z: 3.0,
    });
    let result = sk.solve();
    assert!(
        result.converged,
        "the point's own constraint is satisfiable: {:?}",
        result.status
    );
    assert_eq!(plane_normal(&sk, plane), (0.0, 0.0, 0.0));
}

/// Two spheres tangent on the inside have `|r1 − r2|` against the
/// distance between their centres for a residual, which has a corner
/// where the radii are equal: an implementation differentiates one side
/// of it, which is a derivative it is entitled to take, while a central
/// difference across the corner resolves to neither side. The debug-build
/// cross-check of the analytic Jacobian used to call that a wrong entry
/// and panic.
///
/// The configuration is doubly degenerate — equal radii force the centres
/// together, and the distance between coincident points has a corner of
/// its own — so Newton has nowhere to step and the solve says so. Failing
/// is the honest answer here; panicking in a debug build was not.
#[test]
fn a_solve_on_the_corner_of_an_internal_tangency_fails_instead_of_panicking() {
    let mut sk = SpaceSketch::new();
    let big = sk.add_sphere(0.0, 0.0, 0.0, 2.0);
    let small = sk.add_sphere(0.0, 0.0, 0.0, 2.0);
    sk.add_constraint(SpaceConstraint::Fixed {
        point: SpacePointRef::SphereCenter(big),
        x: 0.0,
        y: 0.0,
        z: 0.0,
    });
    for (dy, dz) in [(1.0, 0.0), (0.0, 1.0)] {
        sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
            p1: SpacePointRef::SphereCenter(big),
            p2: SpacePointRef::SphereCenter(small),
            dx: 0.0,
            dy,
            dz,
            distance: 0.0,
        });
    }
    sk.add_constraint(SpaceConstraint::SphereTangent {
        s1: big,
        s2: small,
        external: false,
    });
    // One radius asked to leave the corner, the other held where it is.
    let radius = sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: big,
        radius: 1.0,
    });
    sk.add_constraint(SpaceConstraint::SphereRadius {
        sphere: small,
        radius: 2.0,
    });

    let result = sk.solve();
    assert!(
        !result.converged,
        "there is no step away from the corner: {:?}",
        result.status
    );
    assert_eq!(result.status, SolveStatus::Stalled);
    assert_eq!(
        sk.constraint_value(radius),
        Some(1.0),
        "the value the host asked for is still the value"
    );
}

// ── a corpus drawn by families, with labels and gates on rates ────────────────

/// What a case of the generated corpus is, by how it is built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Expect {
    /// Converges, nothing left free, no conflict.
    Solve,
    /// Converges, something left free, no conflict.
    Under,
    /// The diagnosis names a conflict before any solve.
    Conflict,
    /// Converges, a redundant constraint named, no conflict.
    Redundant,
}

impl Expect {
    fn as_str(self) -> &'static str {
        match self {
            Expect::Solve => "solve",
            Expect::Under => "under",
            Expect::Conflict => "conflict",
            Expect::Redundant => "redundant",
        }
    }
}

struct Case {
    id: String,
    family: &'static str,
    expect: Expect,
    build: Box<dyn Fn() -> SpaceSketch>,
}

/// Each family in its four labels, at three sizes; the free geometry drawn
/// off its solution.
fn generate() -> Vec<Case> {
    use Expect::*;
    let mut cases: Vec<Case> = Vec::new();
    let mut push =
        |family: &'static str, expect: Expect, k: usize, build: Box<dyn Fn() -> SpaceSketch>| {
            cases.push(Case {
                id: format!("{}-{family}-{k}", expect.as_str()),
                family,
                expect,
                build,
            });
        };
    for k in 0..3usize {
        let s = 1.0 + 0.5 * k as f64;

        // A tetrahedron: a fixed base triangle and an apex held by its
        // distances to the base's corners.
        let base = [
            (0.0, 0.0, 0.0),
            (3.0 * s, 0.0, 0.0),
            (1.0 * s, 2.5 * s, 0.0),
        ];
        let apex = (1.2 * s, 0.9 * s, 2.0 * s);
        let tetra = move |ties: usize| {
            let mut sk = SpaceSketch::new();
            let corners: Vec<usize> = base
                .iter()
                .map(|&(x, y, z)| sk.add_point(x, y, z))
                .collect();
            for &c in &corners {
                sk.fix_entity(c);
            }
            let p = sk.add_point(apex.0 + 0.3, apex.1 - 0.2, apex.2 + 0.4);
            for (&c, &at) in corners.iter().zip(&base).take(ties) {
                sk.add_constraint(SpaceConstraint::point_distance(p, c, dist(apex, at)));
            }
            (sk, p, corners)
        };
        push("tetra", Solve, k, Box::new(move || tetra(3).0));
        push("tetra", Under, k, Box::new(move || tetra(2).0));
        push(
            "tetra",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p, corners) = tetra(3);
                sk.add_constraint(SpaceConstraint::point_distance(
                    p,
                    corners[0],
                    dist(apex, base[0]) + 1.0,
                ));
                sk
            }),
        );
        // A fourth distance, to a fixed point off the base, that the apex
        // already has: consistent, and a dependency only on the solution.
        push(
            "tetra",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p, _) = tetra(3);
                let far = (2.0 * s, 2.0 * s, -s);
                let q = sk.add_point(far.0, far.1, far.2);
                sk.fix_entity(q);
                sk.add_constraint(SpaceConstraint::point_distance(p, q, dist(apex, far)));
                sk
            }),
        );

        // A line from a fixed start, along a direction, of a length.
        let dir = [(1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (1.0, 2.0, 2.0)][k];
        let line_dir = move |length: bool| {
            let mut sk = SpaceSketch::new();
            let line = sk.add_line(1.0, 1.0, 1.0, 2.5, 2.0, 1.5);
            sk.add_constraint(SpaceConstraint::fix_point(
                SpacePointRef::LineStart(line),
                1.0,
                1.0,
                1.0,
            ));
            sk.add_constraint(SpaceConstraint::LineParallelToDir {
                line,
                dx: dir.0,
                dy: dir.1,
                dz: dir.2,
            });
            if length {
                sk.add_constraint(SpaceConstraint::LineLength {
                    line,
                    length: 2.0 * s,
                });
            }
            (sk, line)
        };
        push("line-dir", Solve, k, Box::new(move || line_dir(true).0));
        push("line-dir", Under, k, Box::new(move || line_dir(false).0));
        push(
            "line-dir",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, line) = line_dir(true);
                sk.add_constraint(SpaceConstraint::LineParallelToDir {
                    line,
                    dx: dir.1,
                    dy: -dir.0,
                    dz: 0.5,
                });
                sk
            }),
        );
        push(
            "line-dir",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, line) = line_dir(true);
                sk.add_constraint(SpaceConstraint::LineParallelToDir {
                    line,
                    dx: -dir.0,
                    dy: -dir.1,
                    dz: -dir.2,
                });
                sk
            }),
        );

        // A point on a fixed plane z = h, put by its offsets from a fixed
        // point of the plane along x and y.
        let h = 0.5 * k as f64;
        let plane_point = move |both: bool| {
            let mut sk = SpaceSketch::new();
            let plane = sk.add_plane(0.0, 0.0, 1.0, h);
            sk.fix_entity(plane);
            let o = sk.add_point(0.0, 0.0, h);
            sk.fix_entity(o);
            let p = sk.add_point(1.0 * s, 0.5, h + 0.3);
            sk.add_constraint(SpaceConstraint::PointOnPlane {
                point: p.into(),
                plane,
            });
            sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
                p1: p.into(),
                p2: o.into(),
                dx: 1.0,
                dy: 0.0,
                dz: 0.0,
                distance: 2.0 * s,
            });
            if both {
                sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
                    p1: p.into(),
                    p2: o.into(),
                    dx: 0.0,
                    dy: 1.0,
                    dz: 0.0,
                    distance: 1.0,
                });
            }
            (sk, p, plane)
        };
        push(
            "plane-point",
            Solve,
            k,
            Box::new(move || plane_point(true).0),
        );
        push(
            "plane-point",
            Under,
            k,
            Box::new(move || plane_point(false).0),
        );
        push(
            "plane-point",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p, plane) = plane_point(true);
                sk.add_constraint(SpaceConstraint::PointPlaneDistance {
                    point: p.into(),
                    plane,
                    distance: 2.0,
                });
                sk
            }),
        );
        push(
            "plane-point",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p, plane) = plane_point(true);
                sk.add_constraint(SpaceConstraint::PointOnPlane {
                    point: p.into(),
                    plane,
                });
                sk
            }),
        );

        // A sphere: its centre fixed and its radius.
        let sphere = move |radius: bool| {
            let mut sk = SpaceSketch::new();
            let ball = sk.add_sphere(1.0, -1.0, 0.5 * k as f64, 1.3 * s);
            sk.add_constraint(SpaceConstraint::fix_point(
                SpacePointRef::SphereCenter(ball),
                1.0,
                -1.0,
                2.0,
            ));
            if radius {
                sk.add_constraint(SpaceConstraint::SphereRadius {
                    sphere: ball,
                    radius: s,
                });
            }
            (sk, ball)
        };
        push("sphere", Solve, k, Box::new(move || sphere(true).0));
        push("sphere", Under, k, Box::new(move || sphere(false).0));
        push(
            "sphere",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, ball) = sphere(true);
                sk.add_constraint(SpaceConstraint::SphereRadius {
                    sphere: ball,
                    radius: s + 0.5,
                });
                sk
            }),
        );
        push(
            "sphere",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, ball) = sphere(true);
                sk.add_constraint(SpaceConstraint::SphereRadius {
                    sphere: ball,
                    radius: s,
                });
                sk
            }),
        );

        // Two lines from a fixed point at an angle, the second held to the
        // fixed plane z = 0 that the first lies in.
        let theta = [0.6, 1.1, 2.0][k];
        let angle = move |in_plane: bool| {
            let mut sk = SpaceSketch::new();
            let first = sk.add_line(0.0, 0.0, 0.0, 3.0, 0.0, 0.0);
            sk.fix_entity(first);
            let second = sk.add_line(0.0, 0.0, 0.0, 1.0, 1.6, 0.4);
            sk.add_constraint(SpaceConstraint::fix_point(
                SpacePointRef::LineStart(second),
                0.0,
                0.0,
                0.0,
            ));
            sk.add_constraint(SpaceConstraint::LineLength {
                line: second,
                length: 2.0 * s,
            });
            sk.add_constraint(SpaceConstraint::AngleLineLine {
                l1: first,
                l2: second,
                angle_rad: theta,
            });
            if in_plane {
                let plane = sk.add_plane(0.0, 0.0, 1.0, 0.0);
                sk.fix_entity(plane);
                sk.add_constraint(SpaceConstraint::PointOnPlane {
                    point: SpacePointRef::LineEnd(second),
                    plane,
                });
            }
            (sk, first, second)
        };
        push("angle", Solve, k, Box::new(move || angle(true).0));
        push("angle", Under, k, Box::new(move || angle(false).0));
        push(
            "angle",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, first, second) = angle(true);
                sk.add_constraint(SpaceConstraint::AngleLineLine {
                    l1: first,
                    l2: second,
                    angle_rad: theta + 0.3,
                });
                sk
            }),
        );
        push(
            "angle",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, first, second) = angle(true);
                sk.add_constraint(SpaceConstraint::AngleLineLine {
                    l1: first,
                    l2: second,
                    angle_rad: theta,
                });
                sk
            }),
        );

        // A point and its mirror image in the fixed plane x = c.
        let c = 0.5 + 0.5 * k as f64;
        let original = (c + 1.0 * s, 0.7, -0.4);
        let mirror = move |held: bool| {
            let mut sk = SpaceSketch::new();
            let plane = sk.add_plane(1.0, 0.0, 0.0, c);
            sk.fix_entity(plane);
            let p = sk.add_point(original.0, original.1, original.2);
            let q = sk.add_point(c - 0.6 * s, 0.9, -0.1);
            if held {
                sk.add_constraint(SpaceConstraint::fix_point(
                    p, original.0, original.1, original.2,
                ));
            }
            sk.add_constraint(SpaceConstraint::SymmetricPlane {
                p1: p.into(),
                p2: q.into(),
                plane,
            });
            (sk, q)
        };
        let image = (2.0 * c - original.0, original.1, original.2);
        push("mirror", Solve, k, Box::new(move || mirror(true).0));
        push("mirror", Under, k, Box::new(move || mirror(false).0));
        push(
            "mirror",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, q) = mirror(true);
                sk.add_constraint(SpaceConstraint::fix_point(
                    q,
                    image.0 + 0.5,
                    image.1,
                    image.2,
                ));
                sk
            }),
        );
        push(
            "mirror",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, q) = mirror(true);
                sk.add_constraint(SpaceConstraint::fix_point(q, image.0, image.1, image.2));
                sk
            }),
        );

        // The tetrahedron with the apex's distance to a fixed point off the
        // base kept in a range around what it is at the solution (a limit):
        // narrow, so that the apex as drawn is out of it when it is free to
        // go round.
        let far = (2.0 * s, -1.5 * s, 1.0 * s);
        let narrow = [0.05, 0.1, 0.2][k] * s;
        let ranged = move |ties: usize, width: f64| {
            let (mut sk, p, corners) = tetra(ties);
            let q = sk.add_point(far.0, far.1, far.2);
            sk.fix_entity(q);
            let d = dist(apex, far);
            let link = sk.add_constraint(SpaceConstraint::point_distance(p, q, d + 1.0));
            assert!(sk.set_constraint_limits(link, Some((d - width, d + width))));
            (sk, p, corners)
        };
        push("range", Solve, k, Box::new(move || ranged(3, narrow).0));
        push("range", Under, k, Box::new(move || ranged(2, narrow).0));
        // The limit about and kept, no part of the conflict: wide enough for
        // the apex wherever taking out one of what conflicts puts it.
        push(
            "range",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p, corners) = ranged(3, 2.0 * s);
                sk.add_constraint(SpaceConstraint::point_distance(
                    p,
                    corners[1],
                    dist(apex, base[1]) + 0.5,
                ));
                sk
            }),
        );
        push(
            "range",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p, _) = ranged(3, narrow);
                let other = (-s, 2.0 * s, 0.5 * s);
                let q = sk.add_point(other.0, other.1, other.2);
                sk.fix_entity(q);
                sk.add_constraint(SpaceConstraint::point_distance(p, q, dist(apex, other)));
                sk
            }),
        );

        // A point on the fixed plane z = h, put by its offsets from a fixed
        // point of the plane, those soft (priority above zero): what can be
        // met is, level by level.
        let soft = move |both: bool| {
            let (mut sk, p, plane) = plane_point(both);
            let count = sk.constraints.len();
            for (level, c) in (1..).zip(1..count) {
                sk.set_constraint_priority(c, level);
            }
            (sk, p, plane)
        };
        push("soft", Solve, k, Box::new(move || soft(true).0));
        push("soft", Under, k, Box::new(move || soft(false).0));
        // Soft or not, a conflict is one to the diagnosis (a solve meets the
        // levels below it and leaves it out).
        push(
            "soft",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p, plane) = soft(true);
                let c = sk.add_constraint(SpaceConstraint::PointPlaneDistance {
                    point: p.into(),
                    plane,
                    distance: 2.0,
                });
                sk.set_constraint_priority(c, 7);
                sk
            }),
        );
        push(
            "soft",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p, plane) = soft(true);
                let c = sk.add_constraint(SpaceConstraint::PointOnPlane {
                    point: p.into(),
                    plane,
                });
                sk.set_constraint_priority(c, 2);
                sk
            }),
        );

        // The tetrahedron with its distances worked out from two variables:
        // the first given, the second given as a multiple of the first.
        let worked = move |ties: usize| {
            let (mut sk, ..) = tetra(ties);
            let d: Vec<f64> = base.iter().map(|&at| dist(apex, at)).collect();
            let (a, b) = (sk.add_variable(1.0), sk.add_variable(1.0));
            let value = |variable, value| SpaceConstraint::VariableValue { variable, value };
            sk.add_constraint(value(a, d[0]));
            let of_b = sk.add_constraint(value(b, 0.0));
            let ratio = (d[2] / d[0]) * Expr::var(a);
            assert!(sk.set_constraint_expression(of_b, Some(ratio)));
            let lengths = [Expr::var(a), Expr::var(a) + (d[1] - d[0]), Expr::var(b)];
            for (c, length) in lengths.into_iter().enumerate().take(ties) {
                assert!(sk.set_constraint_expression(c, Some(length)));
            }
            (sk, a, d[0])
        };
        push("expression", Solve, k, Box::new(move || worked(3).0));
        push("expression", Under, k, Box::new(move || worked(2).0));
        // The first variable given twice, another value the second time.
        push(
            "expression",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, a, d) = worked(3);
                sk.add_constraint(SpaceConstraint::VariableValue {
                    variable: a,
                    value: d + 0.5,
                });
                sk
            }),
        );
        push(
            "expression",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, a, d) = worked(3);
                sk.add_constraint(SpaceConstraint::VariableValue {
                    variable: a,
                    value: d,
                });
                sk
            }),
        );

        // A line held at its start, and at its end or by its length, and a
        // copy of it: turned about a held axis, mirrored in a held plane, or
        // moved by twice the way between two held points, by size.
        let (start, end) = ((1.0 * s, 0.5, 0.0), (2.0 * s, 1.5, 1.0 * s));
        let copied = move |held: bool| {
            let mut sk = SpaceSketch::new();
            let line = sk.add_line(
                start.0 + 0.2,
                start.1 - 0.1,
                start.2 + 0.1,
                end.0 - 0.3,
                end.1 + 0.2,
                end.2,
            );
            let by = match k {
                0 => {
                    let axis = sk.add_line(0.0, 0.0, 0.0, 0.3, 0.2, 1.0);
                    sk.fix_entity(axis);
                    SpaceBy::Turn {
                        axis,
                        angle_rad: 1.0,
                    }
                }
                1 => {
                    let plane = sk.add_plane(1.0, 0.2, 0.0, 3.0 * s);
                    sk.fix_entity(plane);
                    SpaceBy::Mirror(plane)
                }
                _ => {
                    let (a, b) = (sk.add_point(0.0, 0.0, 0.0), sk.add_point(1.0, -0.5, 0.5));
                    sk.fix_entity(a);
                    sk.fix_entity(b);
                    SpaceBy::Move {
                        from: a.into(),
                        to: b.into(),
                        times: 2.0,
                    }
                }
            };
            let at = |p: (f64, f64, f64)| (p.0, p.1, p.2);
            let (sx, sy, sz) = at(start);
            sk.add_constraint(SpaceConstraint::fix_point(
                SpacePointRef::LineStart(line),
                sx,
                sy,
                sz,
            ));
            if held {
                let (ex, ey, ez) = at(end);
                sk.add_constraint(SpaceConstraint::fix_point(
                    SpacePointRef::LineEnd(line),
                    ex,
                    ey,
                    ez,
                ));
            } else {
                sk.add_constraint(SpaceConstraint::LineLength {
                    line,
                    length: dist(start, end),
                });
            }
            let (copy, _) = sk.add_copy(line, by);
            (sk, line, copy)
        };
        push("copy", Solve, k, Box::new(move || copied(true).0));
        push("copy", Under, k, Box::new(move || copied(false).0));
        // The original's end held at two places.
        push(
            "copy",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, line, _) = copied(true);
                sk.add_constraint(SpaceConstraint::fix_point(
                    SpacePointRef::LineEnd(line),
                    end.0 + 0.5,
                    end.1,
                    end.2,
                ));
                sk
            }),
        );
        // The copy's end held where it is to be anyway.
        push(
            "copy",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, _, copy) = copied(true);
                let mut solved = sk.clone();
                assert!(solved.solve().converged);
                let end = SpacePointRef::LineEnd(copy);
                let (x, y, z) = solved.point_position(end).unwrap();
                sk.add_constraint(SpaceConstraint::fix_point(end, x, y, z));
                sk
            }),
        );

        // ── C-50: the shapes, splines and planes that move ──────────────────
        // A frame across a unit axis: two unit directions square to it and to
        // each other.
        let across = |u: DVec3| {
            let e1 = u.any_orthonormal_vector();
            (e1, u.cross(e1))
        };
        let v3 = |p: DVec3| (p.x, p.y, p.z);

        // A point on a held cylinder, on the plane square to its axis at a
        // height, and at a distance from a held point beside the cylinder: of
        // the two places the circle there meets the sphere round that point,
        // the one it is drawn near.
        let u = [
            DVec3::Z,
            DVec3::new(0.0, 1.0, 1.0),
            DVec3::new(1.0, 2.0, 2.0),
        ][k]
            .normalize();
        let (e1, e2) = across(u);
        let centre = DVec3::new(0.5, -0.5, 0.25) * s;
        let (rho, h) = (1.5 * s, 1.0 * s);
        let foot = centre + u * h;
        let target = foot + (e1 * 1.0_f64.cos() + e2 * 1.0_f64.sin()) * rho;
        let beside = foot + e1 * (2.0 * rho);
        let cylinder = move |far: bool| {
            let mut sk = SpaceSketch::new();
            let c = (centre.x, centre.y, centre.z);
            let cyl = sk.add_cylinder(c.0, c.1, c.2, u.x, u.y, u.z, rho);
            sk.fix_entity(cyl);
            let level = sk.add_plane(u.x, u.y, u.z, u.dot(foot));
            sk.fix_entity(level);
            let q = sk.add_point(beside.x, beside.y, beside.z);
            sk.fix_entity(q);
            let start = target + DVec3::new(0.3, -0.2, 0.25);
            let p = sk.add_point(start.x, start.y, start.z);
            sk.add_constraint(SpaceConstraint::PointOnCylinder {
                point: SpacePointRef::Point(p),
                cylinder: cyl,
            });
            sk.add_constraint(SpaceConstraint::PointOnPlane {
                point: SpacePointRef::Point(p),
                plane: level,
            });
            if far {
                let d = (target - beside).length();
                sk.add_constraint(SpaceConstraint::point_distance(p, q, d));
            }
            (sk, p)
        };
        push("cylinder", Solve, k, Box::new(move || cylinder(true).0));
        push("cylinder", Under, k, Box::new(move || cylinder(false).0));
        // On a second plane, a unit above the first.
        push(
            "cylinder",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p) = cylinder(true);
                let above = sk.add_plane(u.x, u.y, u.z, u.dot(foot) + 1.0);
                sk.fix_entity(above);
                sk.add_constraint(SpaceConstraint::PointOnPlane {
                    point: SpacePointRef::Point(p),
                    plane: above,
                });
                sk
            }),
        );
        // Its distance from the axis, which being on the cylinder is.
        push(
            "cylinder",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p) = cylinder(true);
                let (a, b) = (centre, centre + u);
                let axis = sk.add_line(a.x, a.y, a.z, b.x, b.y, b.z);
                sk.fix_entity(axis);
                sk.add_constraint(SpaceConstraint::PointLineDistance {
                    point: SpacePointRef::Point(p),
                    line: axis,
                    distance: rho,
                });
                sk
            }),
        );

        // A cone of a given angle from a held apex, turned so that two held
        // points are on it: of the two ways its axis can be, the one it is
        // drawn near.
        let alpha: f64 = [0.5, 0.6, 0.7][k];
        let apex = DVec3::new(0.2, 0.1, -0.3) * s;
        let axis = [
            DVec3::new(0.2, 0.3, 1.0),
            DVec3::new(1.0, 0.2, 0.4),
            DVec3::new(-0.3, 1.0, 0.5),
        ][k]
            .normalize();
        let (f1, f2) = across(axis);
        let on_cone = move |t: f64, phi: f64| {
            apex + (axis * alpha.cos() + (f1 * phi.cos() + f2 * phi.sin()) * alpha.sin()) * t
        };
        let cone = move |points: &[(f64, f64)]| {
            let mut sk = SpaceSketch::new();
            let tilt = (axis + f1 * 0.08 - f2 * 0.05).normalize() * 2.0;
            let at = apex + DVec3::new(0.05, -0.04, 0.03);
            let cone = sk.add_cone(at.to_array(), tilt.to_array(), alpha + 0.05);
            let (x, y, z) = v3(apex);
            sk.add_constraint(SpaceConstraint::fix_point(
                SpacePointRef::ConeApex(cone),
                x,
                y,
                z,
            ));
            sk.add_constraint(SpaceConstraint::ConeAngle { cone, angle: alpha });
            for &(t, phi) in points {
                let p = on_cone(t * s, phi);
                let p = sk.add_point(p.x, p.y, p.z);
                sk.fix_entity(p);
                sk.add_constraint(SpaceConstraint::PointOnCone {
                    point: SpacePointRef::Point(p),
                    cone,
                });
            }
            sk
        };
        let two = [(2.0, 0.3), (1.5, 2.0)];
        push("cone", Solve, k, Box::new(move || cone(&two)));
        push("cone", Under, k, Box::new(move || cone(&two[..1])));
        // A third point, off the cone: between the two, near enough that a
        // cone of the angle goes through it and either of them.
        push(
            "cone",
            Conflict,
            k,
            Box::new(move || {
                let mut sk = cone(&two);
                let way = f1 * 1.15_f64.cos() + f2 * 1.15_f64.sin();
                let off = on_cone(1.8 * s, 1.15) + way * 0.2;
                let p = sk.add_point(off.x, off.y, off.z);
                sk.fix_entity(p);
                let cone = 0;
                sk.add_constraint(SpaceConstraint::PointOnCone {
                    point: SpacePointRef::Point(p),
                    cone,
                });
                sk
            }),
        );
        // A third point on it.
        push(
            "cone",
            Redundant,
            k,
            Box::new(move || cone(&[(2.0, 0.3), (1.5, 2.0), (1.8, 4.0)])),
        );

        // A torus of given radii round a held centre, turned so that two held
        // points are on it.
        let (major, minor) = (2.0 * s, 0.6 * s);
        let middle = DVec3::new(-0.4, 0.3, 0.2) * s;
        let normal = [
            DVec3::new(0.1, 0.2, 1.0),
            DVec3::new(0.3, 1.0, 0.2),
            DVec3::new(1.0, -0.4, 0.3),
        ][k]
            .normalize();
        let (g1, g2) = across(normal);
        let on_torus = move |phi: f64, psi: f64| {
            let out = g1 * phi.cos() + g2 * phi.sin();
            middle + out * (major + minor * psi.cos()) + normal * (minor * psi.sin())
        };
        let torus = move |points: &[(f64, f64)]| {
            let mut sk = SpaceSketch::new();
            let tilt = (normal + g1 * 0.07 + g2 * 0.04).normalize();
            let at = middle + DVec3::new(-0.04, 0.05, 0.03);
            let torus = sk.add_torus(at.to_array(), tilt.to_array(), major + 0.1, minor - 0.05);
            let (x, y, z) = v3(middle);
            sk.add_constraint(SpaceConstraint::fix_point(
                SpacePointRef::TorusCenter(torus),
                x,
                y,
                z,
            ));
            sk.add_constraint(SpaceConstraint::TorusMajorRadius {
                torus,
                radius: major,
            });
            sk.add_constraint(SpaceConstraint::TorusMinorRadius {
                torus,
                radius: minor,
            });
            for &(phi, psi) in points {
                let p = on_torus(phi, psi);
                let p = sk.add_point(p.x, p.y, p.z);
                sk.fix_entity(p);
                sk.add_constraint(SpaceConstraint::PointOnTorus {
                    point: SpacePointRef::Point(p),
                    torus,
                });
            }
            sk
        };
        let pair = [(0.4, 0.8), (2.3, -1.1)];
        push("torus", Solve, k, Box::new(move || torus(&pair)));
        push("torus", Under, k, Box::new(move || torus(&pair[..1])));
        // A third point, off the torus.
        push(
            "torus",
            Conflict,
            k,
            Box::new(move || {
                let mut sk = torus(&pair);
                let off = on_torus(4.0, 0.5) + normal * 0.4;
                let p = sk.add_point(off.x, off.y, off.z);
                sk.fix_entity(p);
                sk.add_constraint(SpaceConstraint::PointOnTorus {
                    point: SpacePointRef::Point(p),
                    torus: 0,
                });
                sk
            }),
        );
        // A third point on it.
        push(
            "torus",
            Redundant,
            k,
            Box::new(move || torus(&[(0.4, 0.8), (2.3, -1.1), (4.0, 0.5)])),
        );

        // A cubic from a held point to another, through three held points
        // on the way: its two inner control points found.
        let control = [
            DVec3::ZERO,
            DVec3::new(1.0, 2.0, 0.5) * s,
            DVec3::new(3.0, -1.0, 1.0) * s,
            DVec3::new(4.0, 1.0, 0.0) * s,
        ];
        let bezier = move |t: f64| {
            let b = [
                (1.0 - t).powi(3),
                3.0 * (1.0 - t).powi(2) * t,
                3.0 * (1.0 - t) * t * t,
                t.powi(3),
            ];
            control.iter().zip(b).map(|(c, b)| *c * b).sum::<DVec3>()
        };
        let spline = move |through: &[f64]| {
            let mut sk = SpaceSketch::new();
            let drawn: Vec<(f64, f64, f64)> = control
                .iter()
                .enumerate()
                .map(|(i, c)| {
                    let off = if i == 0 || i == 3 {
                        DVec3::ZERO
                    } else {
                        DVec3::new(0.3, -0.25, 0.2)
                    };
                    v3(*c + off)
                })
                .collect();
            let spline = sk.add_spline(&drawn);
            for (at_start, c) in [(true, control[0]), (false, control[3])] {
                let p = sk.add_point(c.x, c.y, c.z);
                sk.fix_entity(p);
                sk.add_constraint(SpaceConstraint::SplineEndpoint {
                    point: SpacePointRef::Point(p),
                    spline,
                    at_start,
                });
            }
            for &t in through {
                let q = bezier(t);
                let q = sk.add_point(q.x, q.y, q.z);
                sk.fix_entity(q);
                sk.add_constraint(SpaceConstraint::PointOnSpline {
                    point: SpacePointRef::Point(q),
                    spline,
                });
            }
            sk
        };
        let three = [0.25, 0.5, 0.75];
        push("spline", Solve, k, Box::new(move || spline(&three)));
        push("spline", Under, k, Box::new(move || spline(&three[..2])));
        // Its start held at a second place too.
        push(
            "spline",
            Conflict,
            k,
            Box::new(move || {
                let mut sk = spline(&three);
                let p = sk.add_point(0.4, -0.3, 0.2);
                sk.fix_entity(p);
                sk.add_constraint(SpaceConstraint::SplineEndpoint {
                    point: SpacePointRef::Point(p),
                    spline: 0,
                    at_start: true,
                });
                sk
            }),
        );
        // A fourth point it goes through.
        push(
            "spline",
            Redundant,
            k,
            Box::new(move || spline(&[0.25, 0.5, 0.75, 0.6])),
        );

        // A workplane that moves, held by its origin at a point, a point of
        // its sketch on a line and another on a plane: the plane is turned
        // into place, its sketch with it.
        let turn = [(0.4, -0.7, 1.1), (-0.3, 0.5, 0.2), (1.0, 0.3, -0.6)][k];
        let turn = glam::DQuat::from_euler(glam::EulerRot::XYZ, turn.0, turn.1, turn.2);
        let origin = DVec3::new(1.0, -2.0, 3.0) * s;
        let (wb, wc) = ((3.0 * s, 0.0), (0.0, 4.0 * s));
        let b = origin + turn * DVec3::new(wb.0, wb.1, 0.0);
        let c = origin + turn * DVec3::new(wc.0, wc.1, 0.0);
        let flat_normal = DVec3::new(0.3, 0.9, -0.2).normalize();
        let plane = move |held: bool| {
            let mut sk = SpaceSketch::new();
            let w = sk.add_workplane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
            let frame = sk.free_workplane(w);
            let near = turn * glam::DQuat::from_scaled_axis(DVec3::new(0.05, -0.03, 0.04));
            sk.place_workplane(w, origin + DVec3::splat(0.1), near);
            let on = sk.workplane_mut(w);
            let pb = on.add_point(wb.0, wb.1);
            let pc = on.add_point(wc.0, wc.1);
            on.add_constraint(gcs::constraint::Constraint::fix_point(
                PointRef::Point(pb),
                wb.0,
                wb.1,
            ));
            on.add_constraint(gcs::constraint::Constraint::fix_point(
                PointRef::Point(pc),
                wc.0,
                wc.1,
            ));
            let o = sk.add_point(origin.x, origin.y, origin.z);
            sk.fix_entity(o);
            sk.add_constraint(SpaceConstraint::Coincident(
                SpacePointRef::Point(frame),
                SpacePointRef::Point(o),
            ));
            let along = sk.add_line(b.x, b.y, b.z, b.x + 1.0, b.y + 2.0, b.z - 1.0);
            sk.fix_entity(along);
            sk.add_constraint(SpaceConstraint::PointOnLine {
                point: SpacePointRef::on(w, PointRef::Point(pb)),
                line: along,
            });
            if held {
                let n = flat_normal;
                let flat = sk.add_plane(n.x, n.y, n.z, n.dot(c));
                sk.fix_entity(flat);
                sk.add_constraint(SpaceConstraint::PointOnPlane {
                    point: SpacePointRef::on(w, PointRef::Point(pc)),
                    plane: flat,
                });
            }
            (sk, w, pb, pc)
        };
        push("workplane", Solve, k, Box::new(move || plane(true).0));
        push("workplane", Under, k, Box::new(move || plane(false).0));
        // Its origin held at a second point too.
        push(
            "workplane",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, w, _, _) = plane(true);
                let frame = sk.workplanes()[w].frame().expect("it moves");
                let o = origin + DVec3::new(0.3, 0.2, -0.1);
                let o = sk.add_point(o.x, o.y, o.z);
                sk.fix_entity(o);
                sk.add_constraint(SpaceConstraint::Coincident(
                    SpacePointRef::Point(frame),
                    SpacePointRef::Point(o),
                ));
                sk
            }),
        );
        // The first point on a plane through where it is to be.
        push(
            "workplane",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, w, pb, _) = plane(true);
                let n = DVec3::new(0.7, -0.2, 0.5).normalize();
                let through = sk.add_plane(n.x, n.y, n.z, n.dot(b));
                sk.fix_entity(through);
                sk.add_constraint(SpaceConstraint::PointOnPlane {
                    point: SpacePointRef::on(w, PointRef::Point(pb)),
                    plane: through,
                });
                sk
            }),
        );

        // A point 0.4 off a held torus, on the X axis (C-21): its distance
        // from the surface, signed, outside.
        let tube = 0.6 * s;
        let off_a_torus = move |on_axis: bool| {
            let mut sk = SpaceSketch::new();
            let torus = sk.add_torus([0.0; 3], [0.0, 0.0, 1.0], 2.5 * s, tube);
            sk.fix_entity(torus);
            let p = sk.add_point(2.5 * s + tube + 0.5, 0.2, 0.3);
            if on_axis {
                let axis = sk.add_line(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
                sk.fix_entity(axis);
                sk.add_constraint(SpaceConstraint::PointOnLine {
                    point: p.into(),
                    line: axis,
                });
            }
            let off = move |distance| SpaceConstraint::PointSurfaceDistance {
                point: p.into(),
                surface: torus,
                distance,
            };
            sk.add_constraint(off(0.4));
            (sk, off)
        };
        push(
            "surface-distance",
            Solve,
            k,
            Box::new(move || off_a_torus(true).0),
        );
        push(
            "surface-distance",
            Under,
            k,
            Box::new(move || off_a_torus(false).0),
        );
        push(
            "surface-distance",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, off) = off_a_torus(true);
                sk.add_constraint(off(0.9));
                sk
            }),
        );
        push(
            "surface-distance",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, off) = off_a_torus(true);
                sk.add_constraint(off(0.4));
                sk
            }),
        );

        // A point on a held Bézier dome, over a place a held origin puts it.
        let dome = move |over: usize| {
            let mut sk = SpaceSketch::new();
            let mut net = Vec::new();
            for i in 0..3 {
                for j in 0..3 {
                    let z = if (i, j) == (1, 1) { 4.0 * s } else { 0.0 };
                    net.push((2.0 * s * i as f64, 2.0 * s * j as f64, z));
                }
            }
            let patch = sk.add_surface(3, 3, &net);
            sk.fix_entity(patch);
            let origin = sk.add_point(0.0, 0.0, 0.0);
            sk.fix_entity(origin);
            let p = sk.add_point(1.3 * s, 2.1 * s, 2.0 * s);
            sk.add_constraint(SpaceConstraint::PointOnSurface {
                point: p.into(),
                surface: patch,
            });
            let place = [(DVec3::X, 1.2 * s), (DVec3::Y, 2.3 * s)];
            for (axis, distance) in place.into_iter().take(over) {
                sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
                    p1: p.into(),
                    p2: origin.into(),
                    dx: axis.x,
                    dy: axis.y,
                    dz: axis.z,
                    distance,
                });
            }
            (sk, p, patch)
        };
        push("patch", Solve, k, Box::new(move || dome(2).0));
        push("patch", Under, k, Box::new(move || dome(1).0));
        push(
            "patch",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p, _) = dome(2);
                sk.add_constraint(SpaceConstraint::fix_point(p, 1.2 * s, 2.3 * s, 5.0 * s));
                sk
            }),
        );
        push(
            "patch",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p, patch) = dome(2);
                sk.add_constraint(SpaceConstraint::PointSurfaceDistance {
                    point: p.into(),
                    surface: patch,
                    distance: 0.0,
                });
                sk
            }),
        );

        // A point on a held quarter of a cylinder drawn exactly as a NURBS
        // surface (the commercial gaps): its height and its x put it there.
        let wall = move |over: usize| {
            let mut sk = SpaceSketch::new();
            let h = std::f64::consts::FRAC_1_SQRT_2;
            let ring = [(2.0 * s, 0.0), (2.0 * s, 2.0 * s), (0.0, 2.0 * s)];
            let net: Vec<(f64, f64, f64)> = (ring.iter())
                .flat_map(|&(x, y)| [(x, y, 0.0), (x, y, 3.0 * s)])
                .collect();
            let basis = gcs::space3d::SurfaceBasis {
                u: gcs::Spline::clamped(2, 3),
                v: gcs::Spline::clamped(1, 2),
                weights: vec![1.0, 1.0, h, h, 1.0, 1.0],
            };
            let surface = sk.add_nurbs_surface(3, 2, &net, basis);
            sk.fix_entity(surface);
            let origin = sk.add_point(0.0, 0.0, 0.0);
            sk.fix_entity(origin);
            let p = sk.add_point(1.0 * s, 1.3 * s, 1.0 * s);
            sk.add_constraint(SpaceConstraint::PointOnSurface {
                point: p.into(),
                surface,
            });
            let place = [(DVec3::Z, 1.5 * s), (DVec3::X, 1.2 * s)];
            for (axis, distance) in place.into_iter().take(over) {
                sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
                    p1: p.into(),
                    p2: origin.into(),
                    dx: axis.x,
                    dy: axis.y,
                    dz: axis.z,
                    distance,
                });
            }
            (sk, p, surface)
        };
        push("nurbs", Solve, k, Box::new(move || wall(2).0));
        push("nurbs", Under, k, Box::new(move || wall(1).0));
        // Held 2.5 from the axis, where the wall is not.
        push(
            "nurbs",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p, _) = wall(2);
                sk.add_constraint(SpaceConstraint::fix_point(p, 1.2 * s, 2.2 * s, 1.5 * s));
                sk
            }),
        );
        push(
            "nurbs",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p, surface) = wall(2);
                sk.add_constraint(SpaceConstraint::PointSurfaceDistance {
                    point: p.into(),
                    surface,
                    distance: 0.0,
                });
                sk
            }),
        );

        // A point on a held whole circle drawn exactly as a NURBS curve (a
        // rational quadratic of four pieces): its x puts it there.
        let ring = move |over: usize| {
            let mut sk = SpaceSketch::new();
            let h = std::f64::consts::FRAC_1_SQRT_2;
            let square = [
                (1.0, 0.0),
                (1.0, 1.0),
                (0.0, 1.0),
                (-1.0, 1.0),
                (-1.0, 0.0),
                (-1.0, -1.0),
                (0.0, -1.0),
                (1.0, -1.0),
                (1.0, 0.0),
            ];
            let cp: Vec<(f64, f64, f64)> = (square.iter())
                .map(|&(x, y)| (2.0 * s * x, 2.0 * s * y, s))
                .collect();
            let basis = gcs::Spline {
                degree: 2,
                knots: vec![
                    0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
                ],
                weights: vec![1.0, h, 1.0, h, 1.0, h, 1.0, h, 1.0],
            };
            let spline = sk.add_nurbs_spline(&cp, basis);
            sk.fix_entity(spline);
            let origin = sk.add_point(0.0, 0.0, 0.0);
            sk.fix_entity(origin);
            let p = sk.add_point(1.1 * s, 1.5 * s, 1.2 * s);
            sk.add_constraint(SpaceConstraint::PointOnSpline {
                point: p.into(),
                spline,
            });
            if over > 0 {
                sk.add_constraint(SpaceConstraint::PointDistanceAlongDir {
                    p1: p.into(),
                    p2: origin.into(),
                    dx: 1.0,
                    dy: 0.0,
                    dz: 0.0,
                    distance: 1.2 * s,
                });
            }
            (sk, p, spline)
        };
        push("nurbs-curve", Solve, k, Box::new(move || ring(1).0));
        push("nurbs-curve", Under, k, Box::new(move || ring(0).0));
        // Held 2.2 from the centre, where the circle is not.
        push(
            "nurbs-curve",
            Conflict,
            k,
            Box::new(move || {
                let (mut sk, p, _) = ring(1);
                sk.add_constraint(SpaceConstraint::fix_point(p, 1.2 * s, 1.84 * s, s));
                sk
            }),
        );
        push(
            "nurbs-curve",
            Redundant,
            k,
            Box::new(move || {
                let (mut sk, p, spline) = ring(1);
                sk.add_constraint(SpaceConstraint::PointOnSpline {
                    point: p.into(),
                    spline,
                });
                sk
            }),
        );
    }
    cases
}

/// The parameters of `sk`, the axis of a cone or a torus as a unit: the
/// length it is stored at is no shape's, and a solve leaves it as it finds it.
fn shape_of(sk: &SpaceSketch) -> Vec<f64> {
    use gcs::space3d::SpaceEntityKind::{Cone, Torus};
    let mut params = sk.params.clone();
    for e in &sk.entities {
        if matches!(e.kind, Cone | Torus) {
            let at = e.param_start + 3;
            let axis = DVec3::from_slice(&params[at..at + 3]).normalize();
            params[at..at + 3].copy_from_slice(&axis.to_array());
        }
    }
    params
}

/// The limits of `sk` that it is out of, as it stands.
fn passed_limits(sk: &SpaceSketch) -> Vec<usize> {
    (0..sk.constraints.len())
        .filter(|&c| sk.constraint_state(c) == gcs::ConstraintState::Active)
        .filter(|&c| {
            sk.constraint_limits(c).is_some_and(|(min, max)| {
                let m = sk.measure(c).expect("a dimension");
                !(min - 1e-9..=max + 1e-9).contains(&m)
            })
        })
        .collect()
}

/// The highest priority level an active constraint of `sk` has.
fn top_level(sk: &SpaceSketch) -> u16 {
    (0..sk.constraints.len())
        .filter(|&c| sk.constraint_state(c) == gcs::ConstraintState::Active)
        .map(|c| sk.constraint_priority(c))
        .max()
        .unwrap_or(0)
}

fn manifest() -> serde_json::Value {
    let cases: Vec<serde_json::Value> = generate()
        .iter()
        .map(|c| serde_json::json!({ "id": c.id, "family": c.family, "expect": c.expect.as_str() }))
        .collect();
    serde_json::json!({ "cases": cases })
}

fn manifest_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/space3d_corpus/manifest.json")
}

#[test]
#[ignore]
fn write_space3d_corpus_manifest() {
    let text = serde_json::to_string_pretty(&manifest()).expect("written");
    std::fs::create_dir_all(manifest_path().parent().unwrap()).expect("folder");
    std::fs::write(manifest_path(), text + "\n").expect("manifest");
}

#[test]
fn space3d_manifest_matches_generated() {
    let text =
        std::fs::read_to_string(manifest_path()).expect("tests/space3d_corpus/manifest.json");
    let recorded: serde_json::Value = serde_json::from_str(&text).expect("a manifest");
    assert_eq!(
        recorded,
        manifest(),
        "regenerate with write_space3d_corpus_manifest"
    );
}

/// Every case of the generated corpus as labelled, the rates exact: the
/// diagnosis before any solve names a conflict exactly in the conflict cases,
/// what can be solved is, what is redundant is named, what is left free has
/// freedoms and what is not has none, and a fully held case drawn a little off
/// its solution comes back to it.
#[test]
fn space3d_corpus_metrics_within_thresholds() {
    let cases = generate();
    let (mut n_conflict, mut flagged, mut false_conflicts) = (0, 0, 0);
    let (mut solvable, mut converged, mut wrong_dof, mut missed_redundant) = (0, 0, 0, 0);
    let (mut round_trips, mut drifted_away) = (0, 0);
    let (mut limits_passed, mut levels_missed) = (0, 0);
    for case in &cases {
        let mut sk = (case.build)();
        let before = sk.diagnose();
        let named = !before.conflicting.is_empty();
        if case.expect == Expect::Conflict {
            n_conflict += 1;
            if named {
                flagged += 1;
            } else {
                println!("MISSED CONFLICT {}: {before:?}", case.id);
            }
            continue;
        }
        if named {
            false_conflicts += 1;
            println!("FALSE CONFLICT {}: {:?}", case.id, before.conflicting);
        }
        solvable += 1;
        let r = sk.solve();
        if r.converged {
            converged += 1;
        } else {
            println!("NOT CONVERGED {}: {r:?}", case.id);
            continue;
        }
        // Every limit kept, and every level met (each family's can be).
        let passed = passed_limits(&sk);
        if !passed.is_empty() {
            limits_passed += 1;
            println!("LIMITS PASSED {}: {passed:?}", case.id);
        }
        if r.satisfied_level != top_level(&sk) {
            levels_missed += 1;
            println!(
                "LEVEL {} of {} on {}",
                r.satisfied_level,
                top_level(&sk),
                case.id
            );
        }
        let after = sk.diagnose();
        let dof_right = match case.expect {
            Expect::Under => after.dof > 0,
            _ => after.dof == 0,
        };
        if !dof_right {
            wrong_dof += 1;
            println!("DOF {} on {}", after.dof, case.id);
        }
        if case.expect == Expect::Redundant && after.redundant.is_empty() {
            missed_redundant += 1;
            println!("REDUNDANT MISSED {}: {after:?}", case.id);
        }
        if matches!(case.expect, Expect::Solve | Expect::Redundant) {
            let solved = shape_of(&sk);
            sk.drift_free_params(0.05, 0x5EED ^ case.id.len() as u64);
            round_trips += 1;
            let back = sk.solve();
            let off = (shape_of(&sk).iter().zip(&solved))
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            if !back.converged || off > 1e-9 {
                drifted_away += 1;
                println!("ROUND TRIP {}: {back:?}, {off:e} off", case.id);
            }
        }
    }
    println!(
        "space3d corpus: {} cases | conflicts named {flagged}/{n_conflict}, false {false_conflicts} | converged {converged}/{solvable} | wrong dof {wrong_dof} | redundant missed {missed_redundant} | round trips {round_trips}, drifted away {drifted_away} | limits passed {limits_passed}, levels missed {levels_missed}",
        cases.len()
    );
    assert_eq!(limits_passed, 0, "a solve left a limit passed");
    assert_eq!(levels_missed, 0, "a level that can be met was not");
    assert_eq!(flagged, n_conflict, "a conflict escaped the diagnosis");
    assert_eq!(false_conflicts, 0, "a conflict named where there is none");
    assert_eq!(converged, solvable, "a solvable case did not converge");
    assert_eq!(wrong_dof, 0, "freedoms not as built");
    assert_eq!(missed_redundant, 0, "a redundant constraint not named");
    assert_eq!(drifted_away, 0, "a held case did not come back");
}

/// A point of `sk` that can still move, to drag: the first that the status
/// says is not defined, a point, the end of a line, or a point of the sketch
/// of a workplane; none where nothing that moves is a point.
fn handle(sk: &mut SpaceSketch) -> Option<SpacePointRef> {
    use gcs::space3d::{Slot, SpaceEntityKind};
    let status = sk.status();
    for (index, state) in status.entities.iter().enumerate() {
        if *state != Some(EntityStatus::UnderDefined) {
            continue;
        }
        match sk.entity_slot(index)? {
            Slot::Space(e) => match sk.entities[e].kind {
                SpaceEntityKind::SpacePoint => return Some(SpacePointRef::Point(e)),
                SpaceEntityKind::SpaceLine => return Some(SpacePointRef::LineEnd(e)),
                // (Its first inner control point: the ends are where it is held.)
                SpaceEntityKind::SpaceSpline => {
                    return Some(SpacePointRef::Control {
                        spline: e,
                        index: 1,
                    })
                }
                _ => {}
            },
            Slot::Workplane { workplane, index } => {
                let kind = sk.workplane_mut(workplane).entities[index].kind;
                if kind == gcs::entity::EntityKind::Point {
                    return Some(SpacePointRef::on(workplane, PointRef::Point(index)));
                }
            }
        }
    }
    None
}

/// Every case that is left free, dragged by a point of it that can move a
/// little way out and back (C-50): every frame converges, none comes out on
/// another side of a constraint, the drag ends solved, and back at its cursor's
/// start the case is where it was. A case where nothing that moves is a point
/// (a sphere's radius, a cone or a torus turning about its held apex or centre)
/// is counted, not dragged; a spline is dragged by its first inner control
/// point. Rates exact.
#[test]
fn every_free_case_is_dragged_out_and_back() {
    let (mut dragged, mut frames, mut failed, mut flipped) = (0, 0, 0, 0);
    let (mut unended, mut away, mut worst) = (0, 0, 0.0_f64);
    let mut no_handle = Vec::new();
    for case in generate() {
        if case.expect != Expect::Under {
            continue;
        }
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{}", case.id);
        let Some(h) = handle(&mut sk) else {
            no_handle.push(case.id.clone());
            continue;
        };
        dragged += 1;
        let (n, bad, said, ended, off) = out_and_back(&mut sk, h);
        frames += n;
        failed += bad;
        flipped += usize::from(said);
        unended += usize::from(!ended);
        worst = worst.max(off);
        away += usize::from(off > 1e-6);
        if bad > 0 || said || !ended || off > 1e-6 {
            println!(
                "DRAG {}: {bad} failed, flipped {said}, ended {ended}, {off:e} away",
                case.id
            );
        }
    }
    println!(
        "space3d drags: {dragged} cases, {frames} frames | failed {failed}, flipped {flipped}, not ended {unended} | back where they were but {away} (worst {worst:.1e}) | no point to drag: {no_handle:?}"
    );
    assert_eq!((failed, flipped, unended, away), (0, 0, 0, 0));
    let families: std::collections::BTreeSet<&str> = no_handle
        .iter()
        .map(|id| id.split('-').nth(1).unwrap())
        .collect();
    assert_eq!(
        (
            dragged,
            no_handle.len(),
            families.into_iter().collect::<Vec<_>>()
        ),
        (48, 9, vec!["cone", "sphere", "torus"])
    );
}

/// The limits and levels of the corpus where they cannot be met. A "range"
/// case held by all its distances, its range moved off what the apex can be:
/// the solve fails, puts the geometry back, and the conflict named is the
/// limit and the three distances; soft, the limit gives way and the solve
/// meets level 0 where the plain tetrahedron is. A "soft" conflict case
/// solved: every level is met but the one that cannot be. Rates exact.
#[test]
fn limits_that_cannot_be_kept_are_named_and_soft_ones_give_way() {
    let cases = generate();
    let (mut ranges, mut named, mut gave_way) = (0, 0, 0);
    let (mut soft, mut levels_met) = (0, 0);
    for case in &cases {
        let mut sk = (case.build)();
        match (case.family, case.expect) {
            ("range", Expect::Solve) => {
                ranges += 1;
                let link = (0..sk.constraints.len())
                    .find(|&c| sk.constraint_limits(c).is_some())
                    .expect("the case has a limit");
                let (_, max) = sk.constraint_limits(link).unwrap();
                assert!(sk.set_constraint_limits(link, Some((max + 0.3, max + 0.6))));
                let before = sk.params.clone();
                let r = sk.solve();
                let conflicts = sk.conflicts();
                let all = |k: &gcs::conflict::Conflict| {
                    let mut c = k.constraints.clone();
                    c.sort_unstable();
                    c == [0, 1, 2, link]
                };
                if !r.converged && sk.params == before && conflicts.iter().any(all) {
                    named += 1;
                } else {
                    println!("NOT NAMED {}: {r:?} {conflicts:?}", case.id);
                }
                let mut plain = (case.build)();
                plain.set_constraint_enabled(link, false);
                assert!(plain.solve().converged);
                sk.set_constraint_priority(link, 1);
                let r = sk.solve();
                let off = (sk.params.iter().zip(&plain.params))
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0, f64::max);
                if r.converged && r.satisfied_level == 0 && off < 1e-9 {
                    gave_way += 1;
                } else {
                    println!("NOT GIVEN WAY {}: {r:?}, {off:e} off", case.id);
                }
            }
            ("soft", Expect::Conflict) => {
                soft += 1;
                let r = sk.solve();
                if r.converged && r.satisfied_level == 2 {
                    levels_met += 1;
                } else {
                    println!("LEVELS {}: {r:?}", case.id);
                }
            }
            _ => {}
        }
    }
    assert_eq!((ranges, soft), (3, 3));
    assert_eq!(named, ranges, "a limit that cannot be kept was not named");
    assert_eq!(gave_way, ranges, "a soft limit did not give way");
    assert_eq!(levels_met, soft, "a level below a conflict was not met");
}

/// The "expression" family next to the "tetra" one it is worked out from, at
/// each size: given, its variables put the apex where typing the numbers in
/// does; with what gives the first variable taken out, the variables are found
/// with the geometry, and the apex can move one way more. Rates exact.
#[test]
fn what_is_given_is_as_good_as_typed_and_what_is_not_is_found() {
    let cases = generate();
    let build = |family: &str, k: usize| {
        let id = format!("solve-{family}-{k}");
        let case = cases.iter().find(|c| c.id == id).expect("the case");
        (case.build)()
    };
    let (mut same, mut found) = (0, 0);
    for k in 0..3 {
        let (mut typed, mut worked) = (build("tetra", k), build("expression", k));
        assert!(typed.solve().converged && worked.solve().converged);
        // The apex is the fourth point of both.
        let off = dist(point3(&typed, 3), point3(&worked, 3));
        if off < 1e-9 {
            same += 1;
        } else {
            println!("NOT AS TYPED {k}: {off:e}");
        }
        let mut open = build("expression", k);
        let giver = (0..open.constraints.len())
            .find(|&c| matches!(open.constraints[c], SpaceConstraint::VariableValue { .. }))
            .expect("what gives the first variable");
        open.remove_constraint(giver);
        let r = open.solve();
        if r.converged && open.dof() == 1 {
            found += 1;
        } else {
            println!("NOT FOUND {k}: {r:?}, {} free", open.dof());
        }
    }
    assert_eq!(same, 3, "what is given is not as good as typed");
    assert_eq!(found, 3, "what is not given is not found with the geometry");
}

/// The "copy" family at each size: the original put elsewhere, the copy
/// follows it there; the free case without its copy has the freedoms it has
/// with it; and the turned copy (the first size) turned further, as a
/// dimension, is turned so. Rates exact.
#[test]
fn a_copy_follows_its_original_and_takes_no_freedom() {
    let cases = generate();
    let build = |label: &str, k: usize| {
        let id = format!("{label}-copy-{k}");
        let case = cases.iter().find(|c| c.id == id).expect("the case");
        (case.build)()
    };
    let copy_of = |sk: &SpaceSketch| {
        (0..sk.constraints.len())
            .find(|&c| matches!(sk.constraints[c], SpaceConstraint::Copy { .. }))
            .expect("a copy")
    };
    let holds = |sk: &SpaceSketch, c: usize| {
        let mut f = vec![1.0; sk.constraints[c].equation_count(&sk.entities)];
        sk.constraints[c].residuals(&sk.params, &sk.entities, &mut f);
        f.iter().all(|r| r.abs() < 1e-9)
    };
    let (mut followed, mut free_alike, mut turned) = (0, 0, 0);
    for k in 0..3 {
        let mut sk = build("solve", k);
        let c = copy_of(&sk);
        // The original's start held elsewhere.
        let SpaceConstraint::Fixed { point, x, y, z } = sk.constraints[0] else {
            panic!("the hold of the start");
        };
        sk.replace_constraint(0, SpaceConstraint::fix_point(point, x - 1.0, y + 2.0, z));
        if sk.solve().converged && holds(&sk, c) {
            followed += 1;
        }
        let with = build("under", k);
        let mut without = with.clone();
        without.remove_constraint(copy_of(&with));
        let copy = without.entities.len() - 1;
        without.remove_entity(copy);
        if with.dof() == without.dof() {
            free_alike += 1;
        }
        if k == 0 {
            assert!(sk.set_constraint_value(c, 2.5));
            let r = sk.solve();
            if r.converged && (sk.measure(c).unwrap() - 2.5).abs() < 1e-9 {
                turned += 1;
            }
        }
    }
    assert_eq!(followed, 3, "a copy did not follow its original");
    assert_eq!(free_alike, 3, "a copy took a freedom or gave one");
    assert_eq!(turned, 1, "a turned copy did not turn with its angle");
}

/// Every case, written out as a document, meets the schema of one.
#[cfg(feature = "schema")]
#[test]
fn every_case_meets_the_schema_of_a_document() {
    use gcs::interchange::{Model, Schema};
    for case in generate() {
        let model = Model::Space {
            sketch: Box::new((case.build)()),
        };
        let text = model.to_json().expect("written");
        schema::assert_meets(Schema::Document, &text, &case.id);
    }
}

/// The corpus as a benchmark: with `GCS_BENCHMARK` set to a directory, every
/// case as drawn to `<dir>/space/<id>.json` and the labels to
/// `<dir>/space/manifest.json` (see the 2D corpus's `export_benchmark`).
#[cfg(feature = "serde")]
#[test]
#[ignore]
fn export_benchmark() {
    let Some(dir) = std::env::var_os("GCS_BENCHMARK") else {
        return;
    };
    let dir = std::path::Path::new(&dir).join("space");
    std::fs::create_dir_all(&dir).expect("a directory");
    let cases = generate();
    for case in &cases {
        let model = gcs::interchange::Model::Space {
            sketch: Box::new((case.build)()),
        };
        let text = model.to_json().expect("written");
        std::fs::write(dir.join(format!("{}.json", case.id)), text).expect("written");
    }
    let manifest = serde_json::to_string_pretty(&manifest()).expect("written");
    std::fs::write(dir.join("manifest.json"), manifest + "\n").expect("written");
    println!("benchmark: {} cases to {dir:?}", cases.len());
}

/// What `SpaceSketch::advise` offers mends every case that needs it: each fix
/// of a conflict (a value for one of its dimensions, or taking one of its
/// members out) leaves the case without a conflict; the dimensions offered for
/// a case that can still move each take a freedom and repeat nothing.
#[test]
fn advice_mends_every_case() {
    use gcs::{Fix, Problem, Verdict};
    let (mut conflicts, mut values, mut dimensions) = (0, 0, 0);
    let (mut free, mut defined, mut given_way) = (0, 0, 0);
    let mut undefined = Vec::new();
    for case in generate() {
        let sk = (case.build)();
        match case.expect {
            // A soft constraint in conflict gives way, and the sketch solves:
            // nothing to mend (as in 2D).
            Expect::Conflict if case.family == "soft" => {
                let advice = sk.advise();
                assert!(
                    !(advice.iter()).any(|a| matches!(a.problem, Problem::Conflict { .. })),
                    "{}: {advice:?}",
                    case.id
                );
                given_way += 1;
            }
            Expect::Conflict => {
                let advice = sk.advise();
                let conflict = (advice.iter())
                    .find(|a| matches!(a.problem, Problem::Conflict { .. }))
                    .unwrap_or_else(|| panic!("{}: {advice:?}", case.id));
                let Problem::Conflict { constraints } = &conflict.problem else {
                    unreachable!()
                };
                dimensions += (constraints.iter())
                    .filter(|&&c| sk.constraint_value(c).is_some())
                    .count();
                for fix in &conflict.fixes {
                    let mut mended = sk.clone();
                    match fix {
                        Fix::SetValue {
                            constraint, value, ..
                        } => {
                            assert!(mended.set_constraint_value(*constraint, *value));
                            values += 1;
                        }
                        Fix::Remove { constraint } => {
                            assert!(mended.remove_constraint(*constraint));
                        }
                        Fix::Add { .. } => panic!("{}: {fix:?}", case.id),
                    }
                    assert_eq!(mended.conflicts(), Vec::new(), "{}: {fix:?}", case.id);
                }
                conflicts += 1;
            }
            Expect::Under => {
                let advice = sk.advise();
                let under = (advice.iter())
                    .find(|a| matches!(a.problem, Problem::UnderDefined { .. }))
                    .unwrap_or_else(|| panic!("{}: {advice:?}", case.id));
                let mut with = sk.clone();
                for fix in &under.fixes {
                    let Fix::Add { constraint } = fix else {
                        panic!("{}: {fix:?}", case.id);
                    };
                    let adding = with.what_if().would_add(constraint);
                    assert_eq!(adding.verdict, Verdict::Independent, "{}", case.id);
                    with.add_constraint(constraint.clone());
                }
                free += 1;
                if with.dof() == 0 {
                    defined += 1;
                } else {
                    undefined.push(case.family);
                }
            }
            _ => {}
        }
    }
    eprintln!(
        "space advice: {conflicts} conflicts mended; {values} values for the \
         {dimensions} dimensions in them; {defined} of {free} free cases defined"
    );
    assert_eq!((conflicts, given_way, free), (54, 3, 57));
    assert_eq!(
        values, dimensions,
        "every dimension of a conflict has a value that mends it"
    );
    // (Of the shapes their axes, of splines their control points, of planes
    // that move the points of their sketches: C-75.)
    undefined.sort_unstable();
    undefined.dedup();
    assert!(
        undefined.is_empty(),
        "the dimensions offered define every free case: {undefined:?}"
    );
    assert_eq!(defined, free);
}

/// How each parameter follows each dimension (`SpaceSketch::derivatives`),
/// against central differences of solves, over every case that solves: each
/// determined parameter's derivative with respect to each active dimension.
#[test]
fn derivatives_match_differences_of_solves() {
    let (mut pairs, mut worst, mut undetermined) = (0usize, 0.0f64, 0usize);
    for case in generate() {
        if !matches!(case.expect, Expect::Solve | Expect::Under) {
            continue;
        }
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{}", case.id);
        let d = sk.derivatives();
        assert_eq!(d.len(), sk.all_params().len(), "{}", case.id);
        undetermined += d.iter().filter(|p| p.is_none()).count();
        for c in 0..sk.constraints.len() {
            // (A dimension with an expression drives nothing: what gives its
            // variables does.)
            let Some(value) = sk.constraint_value(c) else {
                continue;
            };
            if sk.constraint_expression(c).is_some() {
                continue;
            }
            let h = 1e-6 * value.abs().max(1.0);
            let at = |v: f64| {
                let mut moved = sk.clone();
                assert!(moved.set_constraint_value(c, v));
                assert!(moved.solve().converged, "{} {c}", case.id);
                moved.all_params()
            };
            let (up, down) = (at(value + h), at(value - h));
            for (p, by) in d.iter().enumerate() {
                let Some(by) = by else { continue };
                let analytic = by.iter().find(|&&(k, _)| k == c).map_or(0.0, |&(_, s)| s);
                let differed = (up[p] - down[p]) / (2.0 * h);
                let off = (analytic - differed).abs() / (1.0 + differed.abs());
                assert!(
                    off < 1e-5,
                    "{} p{p} by {c}: {analytic} vs {differed}",
                    case.id
                );
                worst = worst.max(off);
                pairs += 1;
            }
        }
    }
    eprintln!("space derivatives: {pairs} pairs against differences, worst {worst:.1e}; {undetermined} parameters undetermined");
    assert!(pairs > 0);
}

/// Every alternative `SpaceSketch::alternatives` offers for a case its
/// dimensions define is a solution of it, apart from it and from the others,
/// the nearest first, and the same when asked again.
#[test]
fn alternatives_are_other_solutions() {
    let (mut cases, mut offered, mut with_some) = (0, 0, 0);
    for case in generate() {
        if !matches!(case.expect, Expect::Solve) {
            continue;
        }
        let mut sk = (case.build)();
        if !sk.solve().converged || sk.dof() != 0 {
            continue;
        }
        cases += 1;
        let found = sk.alternatives(8, 16);
        offered += found.len();
        with_some += usize::from(!found.is_empty());
        for (k, a) in found.iter().enumerate() {
            let mut at = sk.clone();
            at.set_all_params(&a.params);
            let r = at.solve();
            assert!(
                r.converged && r.iterations == 0,
                "{}: alternative {k}: {r:?}",
                case.id
            );
            assert!(a.distance > 0.0, "{}", case.id);
            assert!(k == 0 || found[k - 1].distance <= a.distance, "{}", case.id);
        }
        assert_eq!(found, sk.alternatives(8, 16), "{}: the same again", case.id);
    }
    eprintln!("space alternatives: {cases} defined cases, {with_some} with some, {offered} in all");
    // (The mirror image of a "range" case's apex is out of its range; an
    // "expression" case's is as much a solution as a "tetra" one's; a "copy"
    // case's copy is where its original puts it. A cone's axis and a
    // cylinder's point have one other place each, a torus's axis three, a
    // plane that moves one to three turns; a spline's inner control points
    // none near.)
    assert_eq!((cases, with_some, offered), (57, 32, 41));
}

/// Every case that solves, moved far by its holds (each `Fixed` held 1000,
/// −500, 300 further): from where it was drawn, roughly, it comes out where
/// the solution moved with its holds is, every side as it was; one whose holds
/// do not agree as it is drawn is solved from where it is, and may come out
/// on another side, but says so (`BranchFlip`). A case whose solution is not
/// moved with its holds (a plane in it, a point held another way) is counted,
/// not compared.
#[test]
fn moved_far_by_their_holds_every_case_keeps_its_sides() {
    let by = [1000.0, -500.0, 300.0];
    let moved = |sk: &mut SpaceSketch| {
        for c in 0..sk.constraints.len() {
            if let SpaceConstraint::Fixed { point, x, y, z } = sk.constraints[c] {
                let to = SpaceConstraint::Fixed {
                    point,
                    x: x + by[0],
                    y: y + by[1],
                    z: z + by[2],
                };
                sk.replace_constraint(c, to);
            }
        }
    };
    // Whether its holds are all as far from their points as each other.
    let agree = |sk: &SpaceSketch| {
        let offsets: Vec<glam::DVec3> = (0..sk.constraints.len())
            .filter_map(|c| match sk.constraints[c] {
                SpaceConstraint::Fixed { point, x, y, z } => {
                    let (px, py, pz) = point.point_coords(&sk.params, &sk.entities);
                    Some(glam::DVec3::new(x - px, y - py, z - pz))
                }
                _ => None,
            })
            .collect();
        let near = |a: &glam::DVec3| (*a - offsets[0]).length() <= 1e-9 * (1.0 + a.length());
        offsets.iter().all(near)
    };
    let (mut compared, mut not_moved, mut said) = (0, 0, 0);
    let mut astray = Vec::new();
    for case in generate() {
        if case.expect == Expect::Conflict {
            continue;
        }
        let mut solved = (case.build)();
        if !solved.solve().converged {
            continue;
        }
        moved(&mut solved);
        let r = solved.solve();
        if !(r.converged && r.iterations == 0) {
            not_moved += 1;
            continue;
        }
        let mut rough = (case.build)();
        moved(&mut rough);
        let together = agree(&rough);
        let r = rough.solve();
        compared += 1;
        let off = (rough.params.iter().zip(&solved.params))
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        if r.converged && off <= 1e-4 {
            continue;
        }
        if !together && r.status == SolveStatus::BranchFlip {
            said += 1;
            continue;
        }
        astray.push(format!("{} ({r:?}, {off:e} off)", case.id));
    }
    println!(
        "moved far: {compared} compared, {said} of them turned and said so, \
         {not_moved} not moved with their holds"
    );
    assert!(compared > 20, "{compared}");
    assert!(astray.is_empty(), "{} astray: {astray:#?}", astray.len());
}

/// Every case that solves, a point of it that can still move dragged round a
/// small circle and back: every frame converges and none turns the case over
/// onto another branch, and the drag ends solved. A case with nothing left to
/// move has its last dimension set aside first, so that something can; one
/// with still nothing is counted, not dragged.
#[test]
fn a_scripted_drag_keeps_every_case_on_its_branch() {
    use gcs::rigid3d::Cursor;
    use gcs::space3d::entity::SpaceEntityKind;
    use glam::DVec3;

    let (mut dragged, mut still, mut frames) = (0, 0, 0);
    let mut astray = Vec::new();
    for case in generate() {
        if case.expect == Expect::Conflict {
            continue;
        }
        let mut sk = (case.build)();
        if !sk.solve().converged {
            continue;
        }
        let handle_of = |sk: &SpaceSketch| {
            let movable = sk.mobility();
            (0..sk.entities.len()).find_map(|id| {
                let points: &[SpacePointRef] = match sk.entities[id].kind {
                    SpaceEntityKind::SpacePoint => &[SpacePointRef::Point(id)],
                    SpaceEntityKind::SpaceLine => {
                        &[SpacePointRef::LineStart(id), SpacePointRef::LineEnd(id)]
                    }
                    SpaceEntityKind::Sphere => &[SpacePointRef::SphereCenter(id)],
                    SpaceEntityKind::SpaceCircle => &[SpacePointRef::CircleCenter(id)],
                    SpaceEntityKind::SpaceArc => &[SpacePointRef::ArcCenter(id)],
                    SpaceEntityKind::Cone => &[SpacePointRef::ConeApex(id)],
                    SpaceEntityKind::Torus => &[SpacePointRef::TorusCenter(id)],
                    _ => &[],
                };
                points.iter().copied().find(|point| {
                    let (x, y, z) = point.param_indices(&sk.entities);
                    movable[x] || movable[y] || movable[z]
                })
            })
        };
        // What can move, or, setting dimensions aside from the last, what then can.
        let mut handle = handle_of(&sk);
        let aside: Vec<usize> = (0..sk.constraints.len())
            .rev()
            .filter(|&c| sk.constraints[c].value().is_some())
            .collect();
        let mut aside = aside.into_iter();
        while handle.is_none() {
            let Some(c) = aside.next() else { break };
            sk.set_constraint_enabled(c, false);
            handle = handle_of(&sk);
        }
        let Some(handle) = handle else {
            still += 1;
            continue;
        };
        dragged += 1;
        let (x, y, z) = handle.point_coords(&sk.params, &sk.entities);
        let centre = DVec3::new(x, y, z);
        let size = sk.params.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
        let drag = sk.begin_drag(&[handle]);
        for k in 0..=16 {
            let angle = std::f64::consts::TAU * k as f64 / 16.0;
            let to = centre + 0.05 * size * DVec3::new(angle.cos() - 1.0, angle.sin(), 0.0);
            let frame = sk.drag_to(&drag, &[Cursor::At(to)]);
            frames += 1;
            if frame.status != SolveStatus::Converged {
                astray.push(format!("{} frame {k}: {frame:?}", case.id));
            }
        }
        let end = sk.end_drag(drag);
        if !end.converged || end.status == SolveStatus::BranchFlip {
            astray.push(format!("{} end: {end:?}", case.id));
        }
    }
    println!("scripted drags: {dragged} cases, {frames} frames, {still} with nothing to move");
    assert!(dragged > 30, "{dragged}");
    assert!(astray.is_empty(), "{} astray: {astray:#?}", astray.len());
}

/// What a change did to the cases it was tried on (C-51; as the 2D corpus
/// counts it): how many, how many turned over and said so, how many ended
/// elsewhere without saying.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct Flips {
    tried: usize,
    said: usize,
    silent: usize,
}

impl Flips {
    fn count(&mut self, said: bool, elsewhere: bool) {
        self.tried += 1;
        self.said += usize::from(said);
        self.silent += usize::from(elsewhere && !said);
    }
}

/// `sk` dragged by `h` 0.4 out along a slant and back, twelve frames each way:
/// the frames, those that did not converge, whether one came out on another
/// side (`BranchFlip`), whether the drag ended solved, and how far the case
/// is from where it was.
fn out_and_back(sk: &mut SpaceSketch, h: SpacePointRef) -> (usize, usize, bool, bool, f64) {
    use gcs::rigid3d::Cursor;
    let converges = |s: SolveStatus| {
        matches!(
            s,
            SolveStatus::Converged
                | SolveStatus::ConvergedToPrecision
                | SolveStatus::ConvergedRedundant
                | SolveStatus::BranchFlip
        )
    };
    let out = DVec3::new(0.48, 0.6, 0.64) * 0.4;
    let before = shape_of(sk);
    let from = DVec3::from(sk.point_position(h).expect("a point"));
    let drag = sk.begin_drag(&[h]);
    let (mut frames, mut failed, mut said) = (0, 0, false);
    for k in (1..=12).chain((0..12).rev()) {
        let t = f64::from(k) / 12.0;
        let frame = sk.drag_to(&drag, &[Cursor::At(from + out * t)]);
        frames += 1;
        failed += usize::from(!converges(frame.status));
        said |= frame.status == SolveStatus::BranchFlip;
    }
    let ended = sk.end_drag(drag).converged;
    let off = (shape_of(sk).iter().zip(&before))
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    (frames, failed, said, ended, off)
}

/// Branch stability (C-51), as the 2D corpus measures it: every dimension of
/// a case its dimensions determine (of the 3D sketch and of its workplanes)
/// jumped to ten times and to a tenth of its value and back; every case with
/// nothing left free moved far by its holds (1000, −500, 300) and solved from
/// where it is drawn; every case left free dragged by a free point 0.4 out and
/// back. A trip turns over when a solve or a frame says so (`BranchFlip`), or
/// when it ends elsewhere without saying (further than 1e-9 back at its value,
/// 1e-4 from its moved solution, a frame or the drag's end not converging; how
/// far a drag is back from where it was is reported). Rates exact.
#[test]
fn branch_stability() {
    let (mut jumps, mut far, mut drags) = (Flips::default(), Flips::default(), Flips::default());
    let (mut reached, mut frames, mut worst_drag) = (0usize, 0usize, 0.0_f64);
    let by = [1000.0, -500.0, 300.0];
    let moved = |sk: &mut SpaceSketch| {
        for c in 0..sk.constraints.len() {
            if let SpaceConstraint::Fixed { point, x, y, z } = sk.constraints[c] {
                let to = SpaceConstraint::Fixed {
                    point,
                    x: x + by[0],
                    y: y + by[1],
                    z: z + by[2],
                };
                sk.replace_constraint(c, to);
            }
        }
    };
    let off = |a: &[f64], b: &[f64]| {
        (a.iter().zip(b))
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max)
    };
    for case in generate() {
        if case.expect == Expect::Conflict {
            continue;
        }
        let mut solved = (case.build)();
        if !solved.solve().converged {
            continue;
        }
        let start = shape_of(&solved);
        if case.expect == Expect::Solve {
            // The dimensions: of the 3D sketch, then of each workplane.
            let mut dimensions: Vec<(Option<usize>, usize, f64)> = (0..solved.constraints.len())
                .filter(|&c| {
                    solved.constraint_expression(c).is_none()
                        && solved.constraint_limits(c).is_none()
                })
                .filter_map(|c| Some((None, c, solved.constraint_value(c).filter(|v| *v != 0.0)?)))
                .collect();
            for w in 0..solved.workplanes().len() {
                let on = solved.workplane_mut(w);
                for c in 0..on.constraints_len() {
                    if let Some(v) = on.constraint_value(c).filter(|v| *v != 0.0) {
                        dimensions.push((Some(w), c, v));
                    }
                }
            }
            for &(w, c, value) in &dimensions {
                for f in [10.0, 0.1] {
                    let mut sk = solved.clone();
                    let set = |sk: &mut SpaceSketch, v: f64| match w {
                        None => assert!(sk.set_constraint_value(c, v)),
                        Some(w) => assert!(sk.workplane_mut(w).set_constraint_value(c, v)),
                    };
                    set(&mut sk, value * f);
                    let there = sk.solve();
                    reached += usize::from(there.converged);
                    set(&mut sk, value);
                    let back = sk.solve();
                    let said = [there.status, back.status].contains(&SolveStatus::BranchFlip);
                    let drift = off(&shape_of(&sk), &start);
                    let elsewhere = !back.converged || drift > 1e-9;
                    if said || elsewhere {
                        println!(
                            "JUMP {} {w:?} {c} ×{f}: {:?} {:?} {drift:e}",
                            case.id, there.status, back.status
                        );
                    }
                    jumps.count(said, elsewhere);
                }
            }
        }
        let mut there = solved.clone();
        moved(&mut there);
        let r = there.solve();
        if solved.dof() == 0 && r.converged && r.iterations == 0 {
            let mut rough = (case.build)();
            moved(&mut rough);
            let r = rough.solve();
            let drift = off(&shape_of(&rough), &shape_of(&there));
            let said = r.status == SolveStatus::BranchFlip;
            let elsewhere = !r.converged || drift > 1e-4;
            if said || elsewhere {
                println!("FAR {}: {r:?} {drift:e}", case.id);
            }
            far.count(said, elsewhere);
        }
        if case.expect == Expect::Under {
            let Some(h) = handle(&mut solved) else {
                continue;
            };
            let (n, failed, said, ended, drift) = out_and_back(&mut solved, h);
            frames += n;
            worst_drag = worst_drag.max(drift);
            let elsewhere = failed > 0 || !ended;
            if said || elsewhere {
                println!(
                    "DRAG {}: {failed} failed, ended {ended}, {drift:e}",
                    case.id
                );
            }
            drags.count(said, elsewhere);
        }
    }
    println!(
        "branch stability 3D: jumps {} ({reached} reached) flipped {}+{} | far {} flipped {}+{} | drags {} ({frames} frames) flipped {}+{}, back within {worst_drag:.1e}",
        jumps.tried, jumps.said, jumps.silent, far.tried, far.said, far.silent, drags.tried, drags.said, drags.silent
    );
    // (Nothing turns over.)
    let want = (
        Flips {
            tried: 152,
            said: 0,
            silent: 0,
        },
        89,
        Flips {
            tried: 84,
            said: 0,
            silent: 0,
        },
        Flips {
            tried: 48,
            said: 0,
            silent: 0,
        },
        1152,
    );
    assert_eq!((jumps, reached, far, drags, frames), want);
}
