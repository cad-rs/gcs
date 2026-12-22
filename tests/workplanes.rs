//! Workplanes (P7.1): 2D sketches on planes of a 3D sketch, solved with it, and
//! reported on in one numbering.

use gcs::constraint::Constraint;
use gcs::entity::{EntityId, PointRef};
use gcs::space3d::constraint::SpaceConstraint;
use gcs::space3d::entity::SpacePointRef::{self, LineEnd, LineStart, Point};
use gcs::space3d::{Slot, SpaceSketch};
use gcs::{ConstraintStatus, Motion3, Sketch, SketchError, SolveStatus, Verdict};
use glam::DVec3;

/// `c` put in as one read from a file can have it: `add_constraint` refuses
/// what `validate` names.
fn pushed(sk: &mut SpaceSketch, c: SpaceConstraint) -> usize {
    sk.constraints.push(c);
    sk.constraints.len() - 1
}

fn at(s: &SpaceSketch, p: SpacePointRef) -> DVec3 {
    let (x, y, z) = s.point_position(p).unwrap();
    DVec3::new(x, y, z)
}

fn solved(s: &mut SpaceSketch) {
    let r = s.solve();
    assert!(r.converged, "{r:?}");
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
    let d = s.diagnose();
    assert!(d.conflicting.is_empty(), "{d:?}");
}

/// A rectangle with horizontal and vertical sides, its width driven by a signed
/// x distance, so that asking for the other sign asks for it inside out (as in
/// `tests/jump.rs`). Returns the sketch, the corner across from the origin and
/// the width dimension.
fn driven_rectangle(width: f64, height: f64) -> (Sketch, PointRef, usize) {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    let bottom = sk.add_line(0.0, 0.0, width, 0.0);
    let right = sk.add_line(width, 0.0, width, height);
    let top = sk.add_line(width, height, 0.0, height);
    let left = sk.add_line(0.0, height, 0.0, 0.0);
    sk.add_constraint(Constraint::fix_point(origin, 0.0, 0.0));
    sk.add_constraint(Constraint::Coincident(
        PointRef::LineStart(bottom),
        PointRef::Point(origin),
    ));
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
    sk.add_constraint(Constraint::distance_y(
        PointRef::LineEnd(right),
        PointRef::LineStart(right),
        height,
    ));
    let width_dim = sk.add_constraint(Constraint::distance_x(
        PointRef::LineEnd(bottom),
        PointRef::Point(origin),
        width,
    ));
    (sk, PointRef::LineEnd(right), width_dim)
}

/// A line in space from a held point to a point on a circle on a plane: the
/// end is where the plane has the point, and the circle and the point on it
/// keep their freedoms.
#[test]
fn a_line_ends_on_a_circle_on_a_plane() {
    for (origin, normal, x_axis) in [
        ([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        // Leaning, its x asked for off the plane.
        ([1.0, -0.5, 0.3], [0.3, 1.0, 1.0], [1.0, 0.0, 0.4]),
    ] {
        let mut s = SpaceSketch::new();
        let wp = s.add_workplane(origin, normal, x_axis);
        let frame = &s.workplanes()[wp];
        let n = DVec3::from(normal).normalize();
        assert!((frame.normal() - n).length() < 1e-12);
        let [x, y] = frame.axes();
        assert!(x.dot(y).abs() < 1e-15 && x.dot(n).abs() < 1e-15);
        assert!((x.cross(y) - n).length() < 1e-12, "right-handed");

        let plane = s.workplane_mut(wp);
        let circle = plane.add_circle(0.5, 0.0, 1.0);
        let on = plane.add_point(1.2, 0.8);
        plane.add_constraint(Constraint::PointOnCircle {
            point: PointRef::Point(on),
            circle,
        });
        let line = s.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        s.add_constraint(SpaceConstraint::fix_point(LineStart(line), 0.0, 0.0, 0.0));
        let point = SpacePointRef::on(wp, PointRef::Point(on));
        s.add_constraint(SpaceConstraint::Coincident(LineEnd(line), point));
        // 6 + 3 + 2 parameters, 3 + 3 + 1 equations.
        assert_eq!(s.dof(), 4);
        assert_eq!(s.structural_dof_estimate(), 4);
        solved(&mut s);

        let end = at(&s, LineEnd(line));
        assert!((end - at(&s, point)).length() < 1e-9);
        let frame = &s.workplanes()[wp];
        assert!((end - frame.origin()).dot(n).abs() < 1e-9, "on the plane");
        let centre = s.workplane(wp).point_coords(PointRef::Center(circle));
        let r = s.workplane(wp).params_snapshot()[s.workplane(wp).entity_param_range(circle)][2];
        assert!(((end - frame.to_space(centre)).length() - r).abs() < 1e-9);
        assert_eq!(s.dof(), 4);
    }
}

/// A workplane no 3D constraint names a point of is solved by its own sketch,
/// to the last bit: a jump through zero walked, as it is in 2D.
#[test]
fn a_plane_on_its_own_is_solved_as_its_sketch_is() {
    let (rectangle, corner, width) = driven_rectangle(4.0, 3.0);
    let mut alone = rectangle.clone();
    assert!(alone.solve().converged);
    alone.set_constraint_value(width, -4.0);
    let by_itself = alone.solve();
    assert_eq!(by_itself.status, SolveStatus::Converged, "walked, as in 2D");

    let mut s = SpaceSketch::new();
    let p = s.add_point(1.0, 2.0, 3.0);
    s.add_constraint(SpaceConstraint::fix_point(p, 0.0, 0.0, 0.0));
    let wp = s.add_workplane([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]);
    *s.workplane_mut(wp) = rectangle;
    assert!(s.solve().converged);
    s.workplane_mut(wp).set_constraint_value(width, -4.0);
    let r = s.solve();
    assert!(r.converged, "{r:?}");
    assert_eq!(r.status, SolveStatus::Converged);
    assert_eq!(s.workplane(wp).params_snapshot(), alone.params_snapshot());
    assert!((s.workplane(wp).point_coords(corner).x + 4.0).abs() < 1e-9);
    assert_eq!(at(&s, Point(p)), DVec3::ZERO);
}

/// The same jump, on a plane a 3D constraint names a point of, is walked
/// together with the 3D sketch; a localized solve does not walk it.
#[test]
fn a_jump_on_a_joined_plane_is_walked() {
    let (rectangle, corner, width) = driven_rectangle(4.0, 3.0);
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    *s.workplane_mut(wp) = rectangle;
    // A post standing on the corner.
    let post = s.add_line(4.0, 3.0, 1.0, 4.0, 3.0, 3.0);
    let on = SpacePointRef::on(wp, corner);
    s.add_constraint(SpaceConstraint::Coincident(LineStart(post), on));
    s.add_constraint(SpaceConstraint::LineParallelToDir {
        line: post,
        dx: 0.0,
        dy: 0.0,
        dz: 1.0,
    });
    s.add_constraint(SpaceConstraint::LineLength {
        line: post,
        length: 2.0,
    });
    assert_eq!(s.dof(), 0);
    solved(&mut s);

    let mut local = s.clone();
    s.workplane_mut(wp).set_constraint_value(width, -4.0);
    let r = s.solve();
    assert_eq!(r.status, SolveStatus::Converged, "{r:?}");
    assert!((at(&s, LineStart(post)) - DVec3::new(-4.0, 3.0, 1.0)).length() < 1e-9);
    assert!((at(&s, LineEnd(post)) - DVec3::new(-4.0, 3.0, 3.0)).length() < 1e-9);

    local.workplane_mut(wp).set_constraint_value(width, -4.0);
    let r = local.solve_selected(None);
    assert_eq!(r.status, SolveStatus::BranchFlip, "{r:?}");
}

/// On a plane joined to the 3D sketch the priorities of its constraints still
/// hold: a level that cannot be met is left out, the one below kept.
#[test]
fn a_joined_plane_keeps_its_priorities() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = s.workplane_mut(wp);
    let q = plane.add_point(0.5, 0.5);
    let r = plane.add_point(0.0, 0.0);
    let toward = plane.add_constraint(Constraint::fix_point(r, 3.0, 3.0));
    let onto = plane.add_constraint(Constraint::Coincident(
        PointRef::Point(r),
        PointRef::Point(q),
    ));
    plane.set_constraint_priority(toward, 1);
    plane.set_constraint_priority(onto, 2);
    s.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::on(wp, PointRef::Point(q)),
        1.0,
        0.0,
        2.0,
    ));
    let result = s.solve();
    assert!(result.converged, "{result:?}");
    assert_eq!(result.satisfied_level, 1);
    let r_at = at(&s, SpacePointRef::on(wp, PointRef::Point(r)));
    assert!((r_at - DVec3::new(3.0, 3.0, 2.0)).length() < 1e-9, "{r_at}");
    let q_at = at(&s, SpacePointRef::on(wp, PointRef::Point(q)));
    assert!((q_at - DVec3::new(1.0, 0.0, 2.0)).length() < 1e-9, "{q_at}");
}

/// On a plane joined to the 3D sketch a limit still holds: a point a 3D line
/// pulls along it stops where the distance it is limited to ends.
#[test]
fn a_joined_plane_keeps_its_limits() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = s.workplane_mut(wp);
    let a = plane.add_point(0.0, 0.0);
    let b = plane.add_point(3.0, 1.5);
    plane.add_constraint(Constraint::fix_point(a, 0.0, 0.0));
    let link = plane.add_constraint(Constraint::point_distance(a, b, 1.5));
    assert!(plane.set_constraint_limits(link, Some((1.5, 2.0))));
    let rail = s.add_line(-5.0, 1.5, 0.0, 5.0, 1.5, 0.0);
    s.fix_entity(rail);
    s.add_constraint(SpaceConstraint::PointOnLine {
        point: SpacePointRef::on(wp, PointRef::Point(b)),
        line: rail,
    });
    let result = s.solve();
    assert!(result.converged, "{result:?}");
    let b_at = s.workplane(wp).point_coords(PointRef::Point(b));
    assert!((b_at.y - 1.5).abs() < 1e-9, "on the rail: {b_at}");
    assert!(b_at.length() < 2.0 + 1e-9, "within the limit: {b_at}");
    assert!(b_at.length() > 1.5 - 1e-9, "within the limit: {b_at}");
}

/// The reports number the constraints of the 3D sketch first and then those of
/// each workplane, the entities the same way; what is said twice across them is
/// named in that numbering, and a 3D constraint that would take a point of a
/// plane off it conflicts with the plane.
#[test]
fn the_reports_number_the_planes_after_the_space() {
    let mut s = SpaceSketch::new();
    let free = s.add_point(5.0, 5.0, 5.0);
    let one = s.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let two = s.add_workplane([0.0, 0.0, 4.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let q = s.workplane_mut(one).add_point(1.0, 0.0);
    let held = s
        .workplane_mut(one)
        .add_constraint(Constraint::fix_point(q, 1.0, 0.0));
    let line = s.workplane_mut(two).add_line(0.0, 0.0, 1.0, 1.0);
    s.workplane_mut(two)
        .add_constraint(Constraint::Horizontal(line));
    s.workplane_mut(two)
        .add_constraint(Constraint::LineLength { line, length: 2.0 });
    let again = s.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::on(one, PointRef::Point(q)),
        1.0,
        0.0,
        0.0,
    ));
    // The numbering: one 3D constraint, then one of the first plane, then two
    // of the second.
    assert_eq!(s.constraint_slot(0), Some(Slot::Space(again)));
    assert_eq!(
        s.constraint_slot(1),
        Some(Slot::Workplane {
            workplane: one,
            index: held
        })
    );
    assert_eq!(
        s.constraint_slot(3),
        Some(Slot::Workplane {
            workplane: two,
            index: 1
        })
    );
    assert_eq!(s.constraint_slot(4), None);
    assert_eq!(s.entity_slot(0), Some(Slot::Space(free)));
    assert_eq!(
        s.entity_slot(2),
        Some(Slot::Workplane {
            workplane: two,
            index: line
        })
    );
    assert_eq!(s.entity_slot(3), None);

    // Said twice, where it is: the later of the two is named, and that the
    // point is on its plane the plane said first.
    solved(&mut s);
    let d = s.diagnose();
    assert_eq!(d.redundant, [0, 1], "{d:?}");
    assert!(d.conflicting.is_empty(), "{d:?}");
    assert_eq!(d.dependency_groups, [vec![0], vec![0, 1]], "{d:?}");
    // The free point 3, the line on the second plane 4 − 2.
    assert_eq!(d.dof, 3 + 2);
    let account = s.dof_analysis();
    assert_eq!(
        (account.free_params, account.equations),
        (3 + 2 + 4, 3 + 2 + 2)
    );
    assert_eq!(account.rank, 4, "{account:?}");
    assert_eq!(account.dof, 5);
    let status = s.status();
    assert_eq!(status.constraints.len(), 4);
    assert_eq!(status.constraints[0], ConstraintStatus::Redundant);
    assert_eq!(status.constraints[1], ConstraintStatus::Redundant);
    assert_eq!(status.constraints[2], ConstraintStatus::Met);
    use gcs::EntityStatus::{OverDefined, UnderDefined};
    assert_eq!(
        status.entities,
        [Some(UnderDefined), Some(OverDefined), Some(UnderDefined)]
    );
    assert_eq!(s.components(), [vec![0, 1], vec![2, 3]]);

    // Off the plane.
    s.replace_constraint(
        again,
        SpaceConstraint::fix_point(SpacePointRef::on(one, PointRef::Point(q)), 1.0, 0.0, 0.5),
    );
    let d = s.diagnose();
    assert_eq!(d.conflicting, [0], "{d:?}");
    assert_eq!(s.status().constraints[0], ConstraintStatus::Conflicting);
    assert!(!s.solve().converged);
    let conflicts = s.conflicts();
    assert_eq!(conflicts.len(), 1, "{conflicts:?}");
    assert_eq!(conflicts[0].constraints, [0]);
}

/// What a dimension across the 3D sketch and a plane follows, what an addition
/// would do, and what a reference dimension measures.
#[test]
fn what_follows_and_what_would_be_added() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = s.workplane_mut(wp);
    let circle = plane.add_circle(0.0, 0.0, 1.0);
    let q = plane.add_point(0.9, 0.1);
    plane.add_constraint(Constraint::fix_point(PointRef::Center(circle), 0.0, 0.0));
    let radius = plane.add_constraint(Constraint::Radius {
        circle,
        radius: 1.0,
    });
    plane.add_constraint(Constraint::PointOnCircle {
        point: PointRef::Point(q),
        circle,
    });
    plane.add_constraint(Constraint::distance_y(
        PointRef::Point(q),
        PointRef::Center(circle),
        0.0,
    ));
    let o = s.add_point(0.0, 0.0, 0.0);
    s.add_constraint(SpaceConstraint::fix_point(o, 0.0, 0.0, 0.0));
    let on = SpacePointRef::on(wp, PointRef::Point(q));
    let reach = s.add_constraint(SpaceConstraint::PointDistance {
        p1: Point(o),
        p2: on,
        distance: 1.0,
    });
    s.set_constraint_enabled(reach, false);
    solved(&mut s);
    assert_eq!(s.dof(), 0);

    // A reference dimension measures across.
    assert!((s.measure(reach).unwrap() - 5f64.sqrt()).abs() < 1e-9);
    let unlisted = SpaceConstraint::PointDistance {
        p1: Point(o),
        p2: on,
        distance: 0.0,
    };
    assert!((s.measure_constraint(&unlisted).unwrap() - 5f64.sqrt()).abs() < 1e-9);

    // It follows the radius on the plane: d √(r² + 4) / dr = r / √(r² + 4).
    let by = s.sensitivities(&unlisted).unwrap();
    let radius_slot = s.constraints.len() + radius;
    for &(c, d) in &by {
        let want = if c == radius_slot {
            1.0 / 5f64.sqrt()
        } else {
            0.0
        };
        assert!((d - want).abs() < 1e-6, "{by:?}");
    }
    assert!(by.iter().any(|&(c, _)| c == radius_slot), "{by:?}");

    // Holding it again is redundant; more than that conflicts.
    let again = s
        .what_if()
        .would_add(&SpaceConstraint::fix_point(on, 1.0, 0.0, 2.0));
    assert_eq!(again.verdict, Verdict::Redundant);
    assert_eq!(again.removes, 0);
    let off = s
        .what_if()
        .would_add(&SpaceConstraint::fix_point(on, 1.0, 0.0, 2.5));
    assert_eq!(off.verdict, Verdict::Conflicting);
    // A free point of the plane, held in space where it is: two freedoms go,
    // the third equation is the plane's own.
    let free = s.workplane_mut(wp).add_point(3.0, 1.0);
    let at_free = SpacePointRef::on(wp, PointRef::Point(free));
    let hold = s
        .what_if()
        .would_add(&SpaceConstraint::fix_point(at_free, 3.0, 1.0, 2.0));
    assert_eq!(hold.verdict, Verdict::Redundant);
    assert_eq!(hold.removes, 2);
    assert_eq!(s.dof(), 2);
}

/// The freedoms of an entity of a plane are in space: it slides along the
/// plane and turns about its normal.
#[test]
fn the_freedoms_of_a_plane_are_in_space() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([1.0, 2.0, 3.0], [0.0, 1.0, 1.0], [1.0, 0.0, 0.0]);
    let line = s.workplane_mut(wp).add_line(0.0, 0.0, 2.0, 0.0);
    s.workplane_mut(wp)
        .add_constraint(Constraint::LineLength { line, length: 2.0 });
    let n = s.workplanes()[wp].normal();
    let freedoms = s.freedoms();
    assert_eq!(freedoms.len(), 1);
    let of = freedoms[0].as_ref().unwrap();
    assert_eq!(of.motions.len(), 3, "{of:?}");
    let mut turns = 0;
    for m in &of.motions {
        match m {
            Motion3::Translate { direction } => assert!(direction.dot(n).abs() < 1e-12),
            Motion3::Rotate { axis, point } => {
                turns += 1;
                assert!((axis.cross(n)).length() < 1e-12);
                let mid = s.workplanes()[wp].to_space(glam::DVec2::new(1.0, 0.0));
                assert!((*point - mid).length() < 1e-9, "{point}");
            }
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(turns, 1);
}

/// What a 2D sketch says of its contacts and its limits, it says on a plane:
/// a contact slides along its curve, a limit is kept or it is not.
#[test]
fn contacts_and_limits_on_a_plane_are_as_in_2d() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = s.workplane_mut(wp);
    let circle = plane.add_circle(0.0, 0.0, 2.0);
    plane.fix_entity(circle);
    let contact = plane.add_contact(circle, [2.0, 0.0]);
    let (a, b) = (plane.add_point(5.0, 0.0), plane.add_point(6.0, 0.0));
    plane.add_constraint(Constraint::fix_point(a, 5.0, 0.0));
    let link = plane.add_constraint(Constraint::point_distance(a, b, 1.0));
    assert!(plane.set_constraint_limits(link, Some((0.5, 2.0))));
    let alone = s.workplane(wp).clone();

    // The contact's freedom, as the 2D sketch has it, in space.
    let flat = alone.freedoms()[contact].clone().unwrap();
    let freedoms = s.freedoms();
    let of = freedoms[contact].as_ref().unwrap();
    assert_eq!(of.motions.len(), flat.motions.len(), "{of:?}");
    for (m, f) in of.motions.iter().zip(&flat.motions) {
        match (m, f) {
            (Motion3::Translate { direction }, gcs::Motion2::Translate { direction: d }) => {
                assert!((*direction - DVec3::new(d.x, d.y, 0.0)).length() < 1e-12)
            }
            other => panic!("{other:?}"),
        }
    }

    // The limit is kept: met, as in 2D; passed, unmet.
    let at = s.constraints.len() + link;
    assert_eq!(alone.status().constraints[link], ConstraintStatus::Met);
    assert_eq!(s.status().constraints[at], ConstraintStatus::Met);
    let mut out = s.clone();
    let mut moved = out.workplane(wp).params_snapshot();
    moved[out.workplane(wp).entity_param_range(b).start] = 9.0;
    out.workplane_mut(wp).set_params(moved);
    assert_eq!(out.status().constraints[at], ConstraintStatus::Unmet);
}

/// What the 3D sketch still needs dimensioned, when a point of a plane holds
/// one end of a line: the other end alone.
#[test]
fn auto_dimensions_know_what_a_plane_holds() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let q = s.workplane_mut(wp).add_point(1.0, 1.0);
    s.workplane_mut(wp)
        .add_constraint(Constraint::fix_point(q, 1.0, 1.0));
    let line = s.add_line(1.0, 1.0, 0.0, 2.0, 3.0, 4.0);
    s.add_constraint(SpaceConstraint::Coincident(
        LineStart(line),
        SpacePointRef::on(wp, PointRef::Point(q)),
    ));
    assert_eq!(s.dof(), 3);
    let offered = s.auto_dimensions(None);
    assert_eq!(offered.len(), 3, "{offered:?}");
    for c in offered {
        s.add_constraint(c);
    }
    assert_eq!(s.dof(), 0);
    solved(&mut s);
}

/// A localized solve and an incremental one of a sketch with workplanes go by
/// the components of the whole, in the numbering of reports.
#[test]
fn localized_solves_go_by_the_whole() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let circle = s.workplane_mut(wp).add_circle(0.0, 0.0, 1.0);
    s.workplane_mut(wp)
        .add_constraint(Constraint::fix_point(PointRef::Center(circle), 0.0, 0.0));
    let radius = s.workplane_mut(wp).add_constraint(Constraint::Radius {
        circle,
        radius: 1.0,
    });
    let q = s.workplane_mut(wp).add_point(1.0, 0.0);
    s.workplane_mut(wp)
        .add_constraint(Constraint::PointOnCircle {
            point: PointRef::Point(q),
            circle,
        });
    let p = s.add_point(1.0, 0.0, 0.0);
    s.add_constraint(SpaceConstraint::Coincident(
        Point(p),
        SpacePointRef::on(wp, PointRef::Point(q)),
    ));
    let elsewhere = s.add_point(7.0, 7.0, 7.0);
    let pinned = s.add_constraint(SpaceConstraint::fix_point(elsewhere, 7.0, 7.0, 7.0));
    solved(&mut s);
    assert_eq!(s.components().len(), 2, "{:?}", s.components());

    let radius_slot = s.constraints.len() + radius;
    s.workplane_mut(wp).set_constraint_value(radius, 2.0);
    s.replace_constraint(pinned, SpaceConstraint::fix_point(elsewhere, 8.0, 7.0, 7.0));
    let r = s.solve_incremental(&[radius_slot]);
    assert!(r.converged, "{r:?}");
    assert!((at(&s, Point(p)).length() - 2.0).abs() < 1e-9);
    assert_eq!(at(&s, Point(elsewhere)), DVec3::splat(7.0), "not solved");
    let ordinal = s
        .components()
        .iter()
        .position(|g| g.contains(&pinned))
        .unwrap();
    assert!(s.solve_selected(Some(&[ordinal])).converged);
    assert_eq!(at(&s, Point(elsewhere)), DVec3::new(8.0, 7.0, 7.0));
}

/// A point of a workplane that is not there is a defect of the model; an
/// entity of a plane removed takes the 3D constraints on it along.
#[test]
fn points_of_planes_that_are_not_there() {
    let mut s = SpaceSketch::new();
    let p = s.add_point(0.0, 0.0, 0.0);
    let wp = s.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let q: EntityId = s.workplane_mut(wp).add_point(1.0, 0.0);
    let r = s.workplane_mut(wp).add_point(2.0, 0.0);
    let on_r = s
        .workplane_mut(wp)
        .add_constraint(Constraint::fix_point(r, 2.0, 0.0));
    let good = s.add_constraint(SpaceConstraint::Coincident(
        Point(p),
        SpacePointRef::on(wp, PointRef::Point(q)),
    ));
    let far = pushed(
        &mut s,
        SpaceConstraint::Coincident(Point(p), SpacePointRef::on(wp + 1, PointRef::Point(q))),
    );
    let wrong = pushed(
        &mut s,
        SpaceConstraint::PointDistance {
            p1: Point(p),
            p2: SpacePointRef::on(wp, PointRef::LineEnd(q)),
            distance: 1.0,
        },
    );
    let errors = s.validate().unwrap_err();
    let named: Vec<usize> = (errors.iter())
        .map(|e| match e {
            SketchError::Misfit { constraint, .. } => *constraint,
            other => panic!("{other:?}"),
        })
        .collect();
    assert_eq!(named, [far, wrong]);
    s.remove_constraint(far);
    s.remove_constraint(wrong);
    assert!(s.validate().is_ok());

    let at_r = s.add_constraint(SpaceConstraint::PointDistance {
        p1: Point(p),
        p2: SpacePointRef::on(wp, PointRef::Point(r)),
        distance: 1.0,
    });
    let removed = s.remove_workplane_entity(wp, r);
    assert_eq!(removed, [at_r, s.constraints.len() + on_r]);
    assert!(s.validate().is_ok());
    assert_eq!(s.constraint_state(good), gcs::ConstraintState::Active);
}

/// A sketch with workplanes is stored and read back whole.
#[cfg(feature = "serde")]
#[test]
fn a_sketch_with_workplanes_is_stored() {
    let mut s = SpaceSketch::new();
    let wp = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let circle = s.workplane_mut(wp).add_circle(0.0, 0.0, 1.0);
    let q = s.workplane_mut(wp).add_point(0.5, 0.5);
    s.workplane_mut(wp)
        .add_constraint(Constraint::PointOnCircle {
            point: PointRef::Point(q),
            circle,
        });
    let p = s.add_point(0.0, 0.0, 0.0);
    s.add_constraint(SpaceConstraint::Coincident(
        Point(p),
        SpacePointRef::on(wp, PointRef::Point(q)),
    ));
    let text = serde_json::to_string(&s).unwrap();
    let mut back: SpaceSketch = serde_json::from_str(&text).unwrap();
    assert_eq!(back.workplanes().len(), 1);
    assert!(s.solve().converged);
    assert!(back.solve().converged);
    assert_eq!(back.params_snapshot(), s.params_snapshot());
    assert_eq!(
        back.workplane(wp).params_snapshot(),
        s.workplane(wp).params_snapshot()
    );
    // A sketch stored before there were workplanes has none.
    let mut old: serde_json::Value = serde_json::to_value(SpaceSketch::new()).unwrap();
    old.as_object_mut().unwrap().remove("workplanes");
    let old: SpaceSketch = serde_json::from_value(old).unwrap();
    assert!(old.workplanes().is_empty());
}

/// A workplane that moves (C-15): its origin held to a point, a point of its
/// sketch on a line and another on a plane, all in space and held; the
/// plane's origin and normal are unknowns, and the solve puts it where that
/// takes it, its sketch with it.
#[test]
fn a_workplane_moves_where_the_3d_constraints_take_it() {
    // Where it is to come: turned anyhow, its origin at `p`.
    let turn = glam::DQuat::from_euler(glam::EulerRot::XYZ, 0.4, -0.7, 1.1);
    let p = DVec3::new(1.0, -2.0, 3.0);
    let (x, y) = (turn * DVec3::X, turn * DVec3::Y);
    let (b, c) = (p + x * 3.0, p + y * 4.0);
    let mut s = SpaceSketch::new();
    let plane = s.add_workplane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let frame = s.free_workplane(plane);
    // A start near where it is to be, as a host draws it.
    let near = turn * glam::DQuat::from_scaled_axis(DVec3::new(0.05, -0.03, 0.04));
    s.place_workplane(plane, p + DVec3::splat(0.1), near);
    let w = s.workplane_mut(plane);
    let pb = w.add_point(3.0, 0.0);
    let pc = w.add_point(0.0, 4.0);
    w.add_constraint(Constraint::fix_point(PointRef::Point(pb), 3.0, 0.0));
    w.add_constraint(Constraint::fix_point(PointRef::Point(pc), 0.0, 4.0));
    let origin = s.add_point(p.x, p.y, p.z);
    s.add_constraint(SpaceConstraint::fix_point(origin, p.x, p.y, p.z));
    let along = s.add_line(b.x, b.y, b.z, b.x + 1.0, b.y + 2.0, b.z - 1.0);
    s.fix_entity(along);
    let n = DVec3::new(0.3, 0.9, -0.2).normalize();
    let flat = s.add_plane(n.x, n.y, n.z, n.dot(c));
    s.fix_entity(flat);
    s.add_constraint(SpaceConstraint::Coincident(Point(frame), Point(origin)));
    s.add_constraint(SpaceConstraint::PointOnLine {
        point: SpacePointRef::on(plane, PointRef::Point(pb)),
        line: along,
    });
    s.add_constraint(SpaceConstraint::PointOnPlane {
        point: SpacePointRef::on(plane, PointRef::Point(pc)),
        plane: flat,
    });
    solved(&mut s);
    let pose = s.workplane_pose(plane);
    assert!((pose.origin - p).length() < 1e-9, "{:?}", pose.origin);
    assert!(
        (pose.normal() - turn * DVec3::Z).length() < 1e-9,
        "{:?}",
        pose.normal()
    );
    assert!((at(&s, SpacePointRef::on(plane, PointRef::Point(pb))) - b).length() < 1e-9);
    assert!((at(&s, SpacePointRef::on(plane, PointRef::Point(pc))) - c).length() < 1e-9);
    assert_eq!(s.dof(), 0);
    let d = s.diagnose();
    assert!(d.redundant.is_empty() && d.conflicting.is_empty(), "{d:?}");
    // Held, it does not move: the constraints conflict where it stands.
    let mut held = s.clone();
    held.place_workplane(plane, DVec3::ZERO, glam::DQuat::IDENTITY);
    held.fix_entity(frame);
    assert!(!held.solve().converged);
}

/// A drag on a workplane's sketch follows the 3D constraints on its points
/// (C-15): a point of the plane z = 2, held 3 from the origin by a line in
/// space, dragged toward cursors in the plane, goes round the circle that
/// leaves it, the line's end with it.
#[test]
fn a_drag_on_a_plane_follows_the_3d_constraints() {
    use gcs::rigid3d::Cursor;
    let mut s = SpaceSketch::new();
    let top = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let q = s.workplane_mut(top).add_point(2.0, 1.0);
    let on = SpacePointRef::on(top, PointRef::Point(q));
    let line = s.add_line(0.0, 0.0, 0.0, 2.0, 1.0, 2.0);
    s.add_constraint(SpaceConstraint::fix_point(LineStart(line), 0.0, 0.0, 0.0));
    s.add_constraint(SpaceConstraint::Coincident(LineEnd(line), on));
    s.add_constraint(SpaceConstraint::LineLength { line, length: 3.0 });
    solved(&mut s);
    let drag = s.begin_drag(&[on]);
    let rim = 5.0_f64.sqrt();
    for k in 1..=24 {
        let angle = std::f64::consts::TAU * f64::from(k) / 24.0;
        let cursor = DVec3::new(angle.cos() * rim, angle.sin() * rim, 2.0);
        let frame = s.drag_to(&drag, &[Cursor::At(cursor)]);
        assert_eq!(frame.status, SolveStatus::Converged, "{k}: {frame:?}");
        let p = at(&s, on);
        assert!((p - cursor).length() < 1e-6, "{k}: {p} {cursor}");
        assert!((at(&s, LineEnd(line)) - p).length() < 1e-9, "{k}");
        assert!((p.length() - 3.0).abs() < 1e-9, "{k}: {}", p.length());
    }
    // Pulled out of reach, it stays on its circle, toward the cursor.
    let frame = s.drag_to(&drag, &[Cursor::At(DVec3::new(10.0, 0.0, 2.0))]);
    assert!(!frame.reached);
    let p = at(&s, on);
    assert!((p - DVec3::new(rim, 0.0, 2.0)).length() < 1e-6, "{p}");
    assert!(s.end_drag(drag).converged);
}

/// A workplane that moves turns about its held origin as a point of its
/// sketch is dragged (C-15): the triangle drawn on it goes round as one.
#[test]
fn a_dragged_point_of_a_moving_plane_turns_the_plane() {
    use gcs::rigid3d::Cursor;
    let mut s = SpaceSketch::new();
    let plane = s.add_workplane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let frame = s.free_workplane(plane);
    s.add_constraint(SpaceConstraint::fix_point(Point(frame), 0.0, 0.0, 0.0));
    let w = s.workplane_mut(plane);
    let b = w.add_point(3.0, 0.0);
    let c = w.add_point(0.0, 4.0);
    w.add_constraint(Constraint::fix_point(PointRef::Point(b), 3.0, 0.0));
    w.add_constraint(Constraint::fix_point(PointRef::Point(c), 0.0, 4.0));
    let (on_b, on_c) = (
        SpacePointRef::on(plane, PointRef::Point(b)),
        SpacePointRef::on(plane, PointRef::Point(c)),
    );
    let drag = s.begin_drag(&[on_b]);
    for k in 1..=12 {
        // Up out of the plane it was in, a step at a time.
        let tilt = 0.08 * f64::from(k);
        let cursor = DVec3::new(tilt.cos(), 0.0, tilt.sin()) * 3.0;
        let f = s.drag_to(&drag, &[Cursor::At(cursor)]);
        assert_eq!(f.status, SolveStatus::Converged, "{k}: {f:?}");
        assert!((at(&s, on_b) - cursor).length() < 1e-6, "{k}");
        // The triangle as drawn: c still 4 from the origin, square to b.
        let (pb, pc) = (at(&s, on_b), at(&s, on_c));
        assert!(
            (pc.length() - 4.0).abs() < 1e-9 && pb.dot(pc).abs() < 1e-9,
            "{k}"
        );
    }
    s.end_drag(drag);
    let pose = s.workplane_pose(plane);
    assert!(pose.origin.length() < 1e-9);
    assert!((pose.axes[0] - DVec3::new(0.96_f64.cos(), 0.0, 0.96_f64.sin())).length() < 1e-6);
}

/// A workplane let move numbers as before (C-15): its frame is an entity of
/// the 3D sketch, numbered with them, and the entities and constraints of its
/// sketch come after all of those, plane by plane. Written and read back, it
/// still moves, from where it was.
#[test]
fn a_moving_plane_keeps_the_numbering_and_is_written() {
    let mut s = SpaceSketch::new();
    let a = s.add_point(1.0, 2.0, 3.0);
    let first = s.add_workplane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let second = s.add_workplane([0.0, 0.0, 5.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]);
    let q = s.workplane_mut(second).add_point(0.5, 0.5);
    s.workplane_mut(first).add_point(1.0, 1.0);
    let frame = s.free_workplane(second);
    assert_eq!(s.free_workplane(second), frame);
    s.add_constraint(SpaceConstraint::fix_point(a, 1.0, 2.0, 3.0));
    s.add_constraint(SpaceConstraint::Coincident(
        Point(a),
        SpacePointRef::on(second, PointRef::Point(q)),
    ));
    let own = s.entities.len();
    assert_eq!((a, frame), (0, 1));
    assert_eq!(s.entity_slot(frame), Some(Slot::Space(frame)));
    assert_eq!(
        s.entity_slot(own + 1),
        Some(Slot::Workplane {
            workplane: second,
            index: q
        })
    );
    // Free: the plane goes to the held point, turned no more than a half
    // turn; of its six and its point's two, three are taken, and the other
    // plane's point has its two.
    solved(&mut s);
    assert!(
        (at(&s, SpacePointRef::on(second, PointRef::Point(q))) - DVec3::new(1.0, 2.0, 3.0))
            .length()
            < 1e-9
    );
    assert_eq!(s.dof(), 6 + 2 - 3 + 2);
    let w = s.entities[frame].param_start;
    let turned = DVec3::new(s.params[w + 3], s.params[w + 4], s.params[w + 5]);
    assert!(turned.length() <= std::f64::consts::PI + 1e-12, "{turned}");
    #[cfg(feature = "serde")]
    {
        let text = gcs::interchange::Model::Space {
            sketch: Box::new(s.clone()),
        }
        .to_json()
        .unwrap();
        let Ok(gcs::interchange::Model::Space { sketch }) =
            gcs::interchange::Model::from_json(&text)
        else {
            panic!("a 3D sketch")
        };
        assert_eq!(sketch.workplanes()[second].frame(), Some(frame));
        assert_eq!(sketch.workplane_pose(second), s.workplane_pose(second));
        // A file whose plane is where a point says, or where another's frame
        // says, is not read.
        for (to, said) in [(0, "which is no frame"), (7, "which is no frame")] {
            let wrong = text.replacen(
                &format!("\"frame\": {frame}"),
                &format!("\"frame\": {to}"),
                1,
            );
            assert_ne!(wrong, text);
            let read = gcs::interchange::Model::from_json(&wrong);
            assert!(read.is_err_and(|e| e.to_string().contains(said)), "{to}");
        }
        let mut twice = s.clone();
        let again = twice.free_workplane(first);
        assert_ne!(again, frame);
        let text = gcs::interchange::Model::Space {
            sketch: Box::new(twice),
        }
        .to_json()
        .unwrap();
        let wrong = text.replacen(
            &format!("\"frame\": {again}"),
            &format!("\"frame\": {frame}"),
            1,
        );
        let read = gcs::interchange::Model::from_json(&wrong);
        assert!(read.is_err_and(|e| e.to_string().contains("as another one is")));
    }
}

/// A workplane whose frame is taken out is held where it stands, and one that
/// still moves keeps its frame through a compact, renumbered (C-15).
#[test]
fn a_plane_whose_frame_goes_is_held_where_it_stands() {
    let mut s = SpaceSketch::new();
    let gone = s.add_point(9.0, 9.0, 9.0);
    let first = s.add_workplane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let second = s.add_workplane([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let (one, two) = (s.free_workplane(first), s.free_workplane(second));
    // Turned more than a half turn about z, and moved.
    let turn = glam::DQuat::from_rotation_z(4.0);
    assert!(s.place_workplane(first, DVec3::new(1.0, 2.0, 3.0), turn));
    assert!(s.place_workplane(second, DVec3::new(-1.0, 0.0, 0.0), glam::DQuat::IDENTITY));
    let q = s.workplane_mut(first).add_point(1.0, 0.0);
    let on = SpacePointRef::on(first, PointRef::Point(q));
    let target = DVec3::new(1.0, 2.0, 3.0) + turn * DVec3::X;
    s.add_constraint(SpaceConstraint::fix_point(Point(one), 1.0, 2.0, 3.0));
    let pin = s.add_point(target.x, target.y, target.z);
    s.fix_entity(pin);
    s.add_constraint(SpaceConstraint::Coincident(on, Point(pin)));
    solved(&mut s);
    // The same turn, by less than a half turn.
    let w = s.entities[one].param_start;
    let turned = DVec3::new(s.params[w + 3], s.params[w + 4], s.params[w + 5]);
    assert!(turned.length() <= std::f64::consts::PI + 1e-12, "{turned}");
    let pose = s.workplane_pose(first);
    assert!((pose.to_space(glam::DVec2::new(1.0, 0.0)) - target).length() < 1e-9);

    s.remove_entity(gone);
    let renumbered = s.compact();
    assert_eq!(renumbered.sketch.entities[one], Some(one - 1));
    assert_eq!(s.workplanes()[first].frame(), Some(one - 1));
    assert_eq!(s.workplanes()[second].frame(), Some(two - 1));
    assert_eq!(s.workplane_pose(first), pose);

    // The frame taken out, with the hold on it: the plane stays put.
    let removed = s.remove_entity(one - 1);
    assert_eq!(removed.len(), 1);
    assert_eq!(s.workplanes()[first].frame(), None);
    assert!((s.workplane_pose(first).origin - pose.origin).length() < 1e-12);
    assert!((s.workplane_pose(first).normal() - pose.normal()).length() < 1e-12);
    solved(&mut s);
    assert!((at(&s, on) - target).length() < 1e-9);
    assert_eq!(s.workplane_pose(second).origin, DVec3::new(-1.0, 0.0, 0.0));
}

/// A drag on a workplane lets go its weak dimensions, as a drag of a 2D
/// sketch does, and its end keeps what the drag made of them (C-15): a line of
/// the plane, its length of priority 1, stretched by its end, bound in space
/// to the end of a 3D line that turns about its held start.
#[test]
fn a_drag_on_a_plane_lets_its_weak_dimensions_go() {
    use gcs::rigid3d::Cursor;
    let mut s = SpaceSketch::new();
    let top = s.add_workplane([0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let w = s.workplane_mut(top);
    let bar = w.add_line(0.0, 0.0, 2.0, 0.0);
    w.add_constraint(Constraint::fix_point(PointRef::LineStart(bar), 0.0, 0.0));
    let length = w.add_constraint(Constraint::LineLength {
        line: bar,
        length: 2.0,
    });
    assert!(w.set_constraint_priority(length, 1));
    let end = SpacePointRef::on(top, PointRef::LineEnd(bar));
    let rod = s.add_line(2.0, 0.0, 0.0, 2.0, 0.0, 1.0);
    s.add_constraint(SpaceConstraint::fix_point(LineStart(rod), 2.0, 0.0, 0.0));
    s.add_constraint(SpaceConstraint::Coincident(LineEnd(rod), end));
    solved(&mut s);
    let drag = s.begin_drag(&[end]);
    let f = s.drag_to(&drag, &[Cursor::At(DVec3::new(2.5, 0.0, 1.0))]);
    assert_eq!(f.status, SolveStatus::Converged, "{f:?}");
    assert!((at(&s, end) - DVec3::new(2.5, 0.0, 1.0)).length() < 1e-6);
    assert!((at(&s, LineEnd(rod)) - DVec3::new(2.5, 0.0, 1.0)).length() < 1e-9);
    assert!(s.end_drag(drag).converged);
    let kept = s.workplane(top).constraints()[length].value().unwrap();
    assert!((kept - 2.5).abs() < 1e-6, "{kept}");
}

/// What is drawn on a plane that moves goes with it (C-76): a plane held at its
/// origin and by a point of it on a line turns about the line from the origin
/// to that point, which a point of it off that line goes round and the point
/// on it does not; held by a second point on a plane too, nothing moves.
#[test]
fn what_is_drawn_on_a_plane_that_turns_turns_with_it() {
    use gcs::EntityStatus::{UnderDefined, WellDefined};
    let mut s = SpaceSketch::new();
    let w = s.add_workplane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let frame = s.free_workplane(w);
    let on = s.workplane_mut(w);
    let (pb, pc) = (on.add_point(3.0, 0.0), on.add_point(0.0, 4.0));
    on.add_constraint(Constraint::fix_point(PointRef::Point(pb), 3.0, 0.0));
    on.add_constraint(Constraint::fix_point(PointRef::Point(pc), 0.0, 4.0));
    let o = s.add_point(0.0, 0.0, 0.0);
    s.fix_entity(o);
    s.add_constraint(SpaceConstraint::Coincident(Point(frame), Point(o)));
    let along = s.add_line(3.0, 0.0, 0.0, 4.0, 1.0, 0.0);
    s.fix_entity(along);
    s.add_constraint(SpaceConstraint::PointOnLine {
        point: SpacePointRef::on(w, PointRef::Point(pb)),
        line: along,
    });
    solved(&mut s);
    assert_eq!(s.dof(), 1);
    // The plane's entities come after the 3D sketch's three.
    let status = s.status();
    assert_eq!(
        status.entities[3..],
        [Some(WellDefined), Some(UnderDefined)]
    );
    let freedoms = s.freedoms();
    assert!(freedoms[3].as_ref().unwrap().motions.is_empty());
    let turns = &freedoms[4].as_ref().unwrap().motions;
    assert_eq!(turns.len(), 1, "{turns:?}");
    let Motion3::Rotate { axis, point } = turns[0] else {
        panic!("{turns:?}");
    };
    assert!(axis.cross(DVec3::X).length() < 1e-9 && point.cross(DVec3::X).length() < 1e-9);
    // Held by its second point on a plane, it is where it is.
    let flat = s.add_plane(0.0, 0.6, 0.8, 2.4);
    s.fix_entity(flat);
    s.add_constraint(SpaceConstraint::PointOnPlane {
        point: SpacePointRef::on(w, PointRef::Point(pc)),
        plane: flat,
    });
    solved(&mut s);
    assert_eq!(s.dof(), 0);
    // (The plane is a fourth entity of the 3D sketch.)
    assert_eq!(
        s.status().entities[4..],
        [Some(WellDefined), Some(WellDefined)]
    );
}
