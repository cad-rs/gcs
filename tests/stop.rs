//! A solve told to stop (`SolveOptions::stop`, `gcs::Stop`): by its time, or
//! called off from another thread, it ends `Interrupted`, what it had not
//! solved put back; it is not restarted, nor walked on; and one that is never
//! told goes as it always did. In every family. And a call given a time
//! (`Stop::during`), a query among them.

#[path = "../benches/common/mod.rs"]
mod common;

use std::time::Duration;

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::rigid3d::{Constraint as Mate, ConstraintSolver, ConstraintSystem, PoseSolveOptions};
use gcs::space3d::{SpaceConstraint, SpaceSketch};
use gcs::{Sketch, SolveOptions, SolveStatus, Stop};
use glam::{DQuat, DVec3};

/// A rectangle with a corner held and its sides given, drawn well off them.
fn rectangle() -> (Sketch, usize) {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (5.0, 1.0), (6.0, 5.0), (-1.0, 3.0)];
    let sides = [0, 1, 2, 3].map(|i| {
        let ((ax, ay), (bx, by)) = (corners[i], corners[(i + 1) % 4]);
        sk.add_line(ax, ay, bx, by)
    });
    for i in 0..4 {
        sk.add_constraint(Constraint::Coincident(
            PointRef::LineEnd(sides[i]),
            PointRef::LineStart(sides[(i + 1) % 4]),
        ));
    }
    sk.add_constraint(Constraint::Horizontal(sides[0]));
    sk.add_constraint(Constraint::Vertical(sides[1]));
    sk.add_constraint(Constraint::Horizontal(sides[2]));
    sk.add_constraint(Constraint::Vertical(sides[3]));
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(sides[0]),
        0.0,
        0.0,
    ));
    let width = sk.add_constraint(Constraint::LineLength {
        line: sides[0],
        length: 4.0,
    });
    sk.add_constraint(Constraint::LineLength {
        line: sides[1],
        length: 3.0,
    });
    (sk, width)
}

fn with(stop: Stop) -> SolveOptions {
    SolveOptions {
        stop,
        ..SolveOptions::default()
    }
}

/// Called off before it starts, or with no time, a solve stops at once: it
/// is not converged, says it was interrupted, and leaves the drawing as it
/// was. Not told, or with time enough, it solves as it does without.
#[test]
fn a_solve_told_to_stop_stops_and_puts_back() {
    let (sk, _) = rectangle();
    let called_off = Stop::new();
    called_off.stop();
    for stop in [called_off, Stop::after(Duration::ZERO)] {
        let mut stopped = sk.clone();
        let r = stopped.solve_with(&with(stop));
        assert!(!r.converged, "{r:?}");
        assert_eq!(r.status, SolveStatus::Interrupted);
        assert_eq!(stopped.params_snapshot(), sk.params_snapshot());
    }
    let mut plain = sk.clone();
    let expected = plain.solve();
    assert!(expected.converged);
    for stop in [
        Stop::default(),
        Stop::new(),
        Stop::after(Duration::from_secs(3600)),
    ] {
        let mut told = sk.clone();
        let r = told.solve_with(&with(stop));
        assert_eq!((r.converged, r.iterations), (true, expected.iterations));
        assert_eq!(
            told.params_snapshot(),
            plain.params_snapshot(),
            "to the last bit"
        );
    }
}

/// Called off from another thread, on a clone of the stop the solve was
/// given, the solve stops; a solve that was stopped is not started again
/// elsewhere, however many restarts it is allowed.
#[test]
fn called_off_from_another_thread_and_not_restarted() {
    let (mut sk, _) = rectangle();
    let stop = Stop::new();
    let caller = stop.clone();
    std::thread::spawn(move || caller.stop()).join().unwrap();
    assert!(stop.is_stopped());
    let options = SolveOptions {
        restarts: 5,
        ..with(stop)
    };
    let r = sk.solve_with(&options);
    assert_eq!((r.status, r.iterations), (SolveStatus::Interrupted, 0));
}

/// A dimension changed by more than a solve can follow is walked there, but
/// not by a solve that is told to stop: the value stays the host's, the
/// drawing where it was.
#[test]
fn a_stopped_solve_is_not_walked_on() {
    let (mut sk, width) = rectangle();
    assert!(sk.solve().converged);
    let solved = sk.params_snapshot();
    assert!(sk.set_constraint_value(width, 40.0));
    let r = sk.solve_with(&with(Stop::after(Duration::ZERO)));
    assert_eq!(r.status, SolveStatus::Interrupted);
    assert_eq!(sk.params_snapshot(), solved);
    assert_eq!(sk.constraint_value(width), Some(40.0));
    // And then, not told to stop, it is walked there.
    assert!(sk.solve().converged);
}

/// The 3D sketch and the assembly stop the same way.
#[test]
fn every_family_stops() {
    let mut space = SpaceSketch::new();
    let (a, b) = (
        space.add_point(0.0, 0.0, 0.0),
        space.add_point(1.0, 2.0, 2.5),
    );
    space.add_constraint(SpaceConstraint::fix_point(a, 0.0, 0.0, 0.0));
    space.add_constraint(SpaceConstraint::point_distance(a, b, 7.0));
    let before = space.params_snapshot();
    let r = space.solve_with(&with(Stop::after(Duration::ZERO)));
    assert_eq!(r.status, SolveStatus::Interrupted);
    assert_eq!(space.params_snapshot(), before);
    assert!(space.solve().converged);

    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Mate::fixed(0, DVec3::ZERO));
    system.add_constraint(Mate::distance(0, DVec3::ZERO, 1, DVec3::ZERO, 5.0));
    let poses = (
        vec![DVec3::ZERO, DVec3::new(1.0, 1.0, 0.0)],
        vec![DQuat::IDENTITY; 2],
    );
    let stopped = PoseSolveOptions {
        stop: Stop::after(Duration::ZERO),
        ..PoseSolveOptions::default()
    };
    let r = ConstraintSolver::with_options(stopped).solve_from(
        &system,
        poses.0.clone(),
        poses.1.clone(),
    );
    assert_eq!((r.converged, r.status), (false, SolveStatus::Interrupted));
    assert_eq!(r.positions, poses.0, "put back");
    let r = ConstraintSolver::new().solve_from(&system, poses.0, poses.1);
    assert!(r.converged);
}

/// A call given a time (`Stop::during`): every solve in it stops when it
/// does, and so do the long queries between their solves; it is not
/// answered. A query of a few dozen whole solves is stopped soon after its
/// time, not when it is done; one called off before it starts is not answered
/// at all, and one never stopped is answered as without.
#[test]
fn a_call_is_stopped_where_it_is() {
    let mut chain = common::rectangle_chain(20);
    chain.solve();
    let started = std::time::Instant::now();
    let found = Stop::after(Duration::from_millis(50)).during(|| chain.alternatives(8, 1000));
    assert!(found.is_none());
    // A thousand tries take minutes unoptimised, and its flips, before them,
    // seconds; stopped, a moment.
    assert!(
        started.elapsed() < Duration::from_secs(2),
        "{:?}",
        started.elapsed()
    );

    // A solve in it is stopped, whatever its own options say.
    let (mut sk, width) = rectangle();
    assert!(sk.set_constraint_value(width, 9.0));
    let mut status = None;
    let stop = Stop::after(Duration::ZERO);
    assert_eq!(stop.during(|| status = Some(sk.solve().status)), None);
    assert_eq!(status, Some(SolveStatus::Interrupted));

    let mut truss = common::truss(30);
    truss.solve();
    let called_off = Stop::new();
    called_off.stop();
    assert!(called_off.during(|| truss.derivatives()).is_none());
    assert_eq!(
        Stop::new().during(|| truss.derivatives()),
        Some(truss.derivatives())
    );

    // Stopped by the call it is made in, an inner one is not finished either.
    let outer = Stop::new();
    outer.stop();
    let mut inner = None;
    let outermost = outer.during(|| inner = Some(Stop::new().during(|| chain.alternatives(2, 4))));
    assert_eq!((outermost, inner), (None, Some(None)));
    let inner = Stop::new().during(|| outer.during(|| 1));
    assert_eq!(inner, Some(None));
}
