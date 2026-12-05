//! A 3D sketch with a workplane: a 2D sketch on a plane in space, and 3D
//! constraints on its points, solved together and reported on in one numbering.
//!
//! `cargo run --example workplane`

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};

fn main() {
    let mut s = SpaceSketch::new();
    // The plane z = 2, its x along the world's x.
    let top = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = s.workplane_mut(top);
    let circle = plane.add_circle(0.0, 0.0, 1.0);
    plane.fix_entity(circle);
    let on = plane.add_point(0.8, 0.5);
    plane.add_constraint(Constraint::PointOnCircle {
        point: PointRef::Point(on),
        circle,
    });

    // A post from the origin to that point, the point also on the plane y = 0.
    let post = s.add_line(0.0, 0.0, 0.0, 1.0, 1.0, 2.0);
    s.add_constraint(SpaceConstraint::fix_point(
        SpacePointRef::LineStart(post),
        0.0,
        0.0,
        0.0,
    ));
    s.add_constraint(SpaceConstraint::Coincident(
        SpacePointRef::LineEnd(post),
        SpacePointRef::on(top, PointRef::Point(on)),
    ));
    let upright = s.add_plane(0.0, 1.0, 0.0, 0.0);
    s.fix_entity(upright);
    s.add_constraint(SpaceConstraint::PointOnPlane {
        point: SpacePointRef::LineEnd(post),
        plane: upright,
    });

    let result = s.solve();
    println!("{:?} in {} iterations", result.status, result.iterations);
    println!(
        "the post ends at {:?}",
        s.point_position(SpacePointRef::LineEnd(post))
    );

    // One numbering: the 3D constraints first, then the plane's.
    let status = s.status();
    for (i, state) in status.constraints.iter().enumerate() {
        println!(
            "constraint {i} ({:?}): {state:?}",
            s.constraint_slot(i).unwrap()
        );
    }
    println!("{} degrees of freedom", status.dof);
}
