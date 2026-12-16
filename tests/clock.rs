//! A clock the host gives (`Stop::set_clock`) keeps a solve's time in place
//! of the standard library's, as the WebAssembly binding's does where there is
//! none: here, one that moves only when it is told to. (A test of its own: the
//! clock, once given, is every solve's.)

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::Duration;

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Sketch, SolveOptions, SolveStatus, Stop};

/// The time, in seconds: the bits of an `f64`.
static NOW: AtomicU64 = AtomicU64::new(0);

fn now() -> f64 {
    f64::from_bits(NOW.load(Relaxed))
}

fn set(seconds: f64) {
    NOW.store(seconds.to_bits(), Relaxed);
}

#[test]
fn a_clock_given_keeps_the_time() {
    assert!(Stop::set_clock(now));
    assert!(
        !Stop::set_clock(|| f64::INFINITY),
        "the first one given is kept"
    );

    let stop = Stop::after(Duration::from_secs(2));
    assert!(!stop.is_stopped());
    set(1.5);
    assert!(!stop.is_stopped(), "at 1.5 s of 2");
    set(2.0);
    assert!(stop.is_stopped(), "at 2 s of 2");

    // A solve keeps it: one with time left, never moving on, is solved; one
    // whose time is up when it starts stops.
    let mut sk = Sketch::new();
    let p = sk.add_point(0.0, 0.0);
    let q = sk.add_point(3.0, 1.0);
    sk.add_constraint(Constraint::Fixed {
        point: PointRef::Point(p),
        x: 0.0,
        y: 0.0,
    });
    let d = sk.add_constraint(Constraint::PointDistance {
        p1: PointRef::Point(p),
        p2: PointRef::Point(q),
        distance: 5.0,
    });
    let timed = |seconds| SolveOptions {
        stop: Stop::after(Duration::from_secs(seconds)),
        ..SolveOptions::default()
    };
    assert_eq!(sk.solve_with(&timed(1)).status, SolveStatus::Converged);
    assert!(sk.set_constraint_value(d, 7.0));
    assert_eq!(sk.solve_with(&timed(0)).status, SolveStatus::Interrupted);
}
