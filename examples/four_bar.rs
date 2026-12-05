//! A four-bar linkage as an assembly: four bodies joined by hinges, its crank
//! driven round a whole turn, the rocker swinging back and forth.
//!
//! `cargo run --example four_bar`

use std::f64::consts::TAU;

use gcs::rigid3d::{Constraint, ConstraintSystem, Coordinate, Frame, Joint, Motion};
use glam::{DQuat, DVec3};

fn main() {
    // Ground 4 long, crank 1, coupler 3.5, rocker 3: the crank turns all the way.
    let (ground, crank, coupler, rocker) = (4.0, 1.0, 3.5, 3.0);
    let at = |x: f64| Frame::new(DVec3::X * x, DQuat::IDENTITY);
    let mut system = ConstraintSystem::with_components(4);
    system.add_constraint(Constraint::fixed_with_orientation(
        0,
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    let shaft = system.add_constraint(Constraint::joint(
        1,
        0,
        at(0.0),
        1,
        at(0.0),
        Joint::Revolute,
    ));
    system.add_constraint(Constraint::joint(
        2,
        1,
        at(crank),
        2,
        at(0.0),
        Joint::Revolute,
    ));
    system.add_constraint(Constraint::joint(
        3,
        2,
        at(coupler),
        3,
        at(rocker),
        Joint::Revolute,
    ));
    system.add_constraint(Constraint::joint(
        4,
        0,
        at(ground),
        3,
        at(0.0),
        Joint::Revolute,
    ));
    let drive = system.add_constraint(Constraint::drive(5, shaft, Coordinate::Angle, 0.0));

    // Where the parts are to start: roughly put together, with the crank along x.
    let positions = vec![
        DVec3::ZERO,
        DVec3::ZERO,
        DVec3::X * crank,
        DVec3::X * ground,
    ];
    let rotations = vec![
        DQuat::IDENTITY,
        DQuat::IDENTITY,
        DQuat::from_rotation_z(1.2),
        DQuat::from_rotation_z(1.9),
    ];
    let mut motion = Motion::new(&system, positions, rotations);

    for step in 0..=12 {
        let angle = step as f64 * TAU / 12.0;
        let frame = motion.drive_to(&[(drive, angle)]);
        let (_, rotations) = motion.poses();
        let swing = rotations[3].to_euler(glam::EulerRot::XYZ).2;
        println!(
            "crank {:6.1}°  rocker {:6.1}°  {:?}",
            angle.to_degrees(),
            swing.to_degrees(),
            frame.status
        );
        if !frame.reached {
            println!("it goes no further");
            break;
        }
    }
}
