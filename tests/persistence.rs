//! Dimension round trips: a value taken back takes the sketch back.
//!
//! DCM's headline public design goal (ASME JCISE) is that returning prior
//! dimension values recovers the original configuration. Here that is
//! asked of one sketch edited in place — `set_constraint_value` and a
//! solve that starts from where the last one left the geometry — which is
//! how a host drives a dimension, rather than of a sketch rebuilt from
//! scratch at every value (which is the same computation each time, and
//! could not drift if it tried).
//!
//! For a sketch whose dimensions determine it (no degree of freedom left,
//! up to the mirror images a solve chooses between), the promise is:
//!
//! - the round trip comes back to the configuration it started from,
//!   within [`CONTRACT_TOL`] — Newton stops on a residual threshold, so
//!   the last iterate could in principle depend on the path at that
//!   scale;
//! - it comes back on the same branch (no mirrored or rotated solution);
//! - for a value driven up to ten times and down to a tenth of where it
//!   started (as far as the geometry exists there), in one jump or a
//!   step at a time.
//!
//! Measured (2026-12-01): the rectangle, the margin pattern and the bore
//! come back bit for bit, the triangle to a few rounding units. The 2D
//! corpus does the same for every dimension of every case
//! (`a_dimension_taken_back_takes_the_sketch_back` in `tests/corpus.rs`).
//!
//! A sketch with a degree of freedom left has nothing to come back to: a
//! solve moves its free motions as little as it can from where they are,
//! so where they end up depends on the path (the SSS triangle below,
//! turned about its fixed corner). What it keeps is its branch, and a
//! drift no larger than the excursion of the value.

use rcad_gcs::constraint::Constraint::*;
use rcad_gcs::entity::{EntityId, PointRef};
use rcad_gcs::Sketch;

const CONTRACT_TOL: f64 = 1e-9;

/// A fixture: the sketch at a value of its driving dimension, and that
/// dimension's index.
type Build = fn(f64) -> (Sketch, usize);

/// The sign of every parameter: a mirrored or rotated branch changes at
/// least one, numeric noise below the tolerance none.
fn signs(sk: &Sketch) -> Vec<i8> {
    sk.params_snapshot()
        .iter()
        .map(|v| {
            if *v > 0.0 {
                1
            } else if *v < 0.0 {
                -1
            } else {
                0
            }
        })
        .collect()
}

/// `steps` values from `from` to `to` on a geometric scale, `to` included
/// and `from` not.
fn sweep(from: f64, to: f64, steps: usize) -> Vec<f64> {
    (1..=steps)
        .map(|i| from * (to / from).powf(i as f64 / steps as f64))
        .collect()
}

/// The paths a dimension that starts at `drive` is taken along: one jump
/// by `factor`, one jump to each end of `[low, high]`, nine steps to each
/// end and back, and the whole range in one sweep and back.
fn paths(drive: f64, factor: f64, low: f64, high: f64) -> Vec<(String, Vec<f64>)> {
    let there_and_back = |end: f64| {
        let mut path = sweep(drive, end, 9);
        path.extend(sweep(end, drive, 9).into_iter().take(8));
        path
    };
    let mut whole = sweep(drive, high, 9);
    whole.extend(sweep(high, low, 18));
    whole.extend(sweep(low, drive, 9).into_iter().take(8));
    vec![
        (format!("x{factor}"), vec![drive * factor]),
        (format!("jump to {high}"), vec![high]),
        (format!("jump to {low}"), vec![low]),
        (format!("nine steps to {high}"), there_and_back(high)),
        (format!("nine steps to {low}"), there_and_back(low)),
        (format!("{low}..{high}"), whole),
    ]
}

/// Take the dimension of `build` along `path` and back to `drive`, a
/// solve at every value; returns the largest parameter difference from
/// where the sketch started and whether it is on the branch it started
/// on.
fn round_trip(name: &str, build: Build, drive: f64, path: &[f64]) -> (f64, bool) {
    let (mut sk, dimension) = build(drive);
    let first = sk.solve();
    assert!(first.converged, "{name}: residual {}", first.residual);
    let start = sk.params_snapshot();
    let branch = signs(&sk);
    for &value in path.iter().chain([&drive]) {
        assert!(sk.set_constraint_value(dimension, value), "{name}");
        let r = sk.solve();
        assert!(
            r.converged,
            "{name}: at {value}, residual {} ({:?})",
            r.residual, r.status
        );
    }
    let drift = start
        .iter()
        .zip(sk.params_snapshot().iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    (drift, signs(&sk) == branch)
}

/// Every path of [`paths`] comes back within the contract, on its branch.
fn assert_round_trips(name: &str, build: Build, drive: f64, factor: f64, low: f64, high: f64) {
    assert_eq!(
        build(drive).0.diagnose().dof,
        0,
        "{name} must be determined"
    );
    for (label, path) in paths(drive, factor, low, high) {
        let (drift, same_branch) = round_trip(name, build, drive, &path);
        println!("{name}, {label}: round-trip drift {drift:.3e}");
        assert!(
            drift <= CONTRACT_TOL,
            "{name}, {label}: round-trip drift {drift:.3e} exceeds the contract ({CONTRACT_TOL:.0e})"
        );
        assert!(same_branch, "{name}, {label}: the configuration flipped");
    }
}

/// A rectangle with its corner fixed and both sides driven: the bottom
/// side's length is the one taken round.
fn rectangle(len: f64) -> (Sketch, usize) {
    let mut sk = Sketch::new();
    let origin = sk.add_point(0.0, 0.0);
    let b = sk.add_line(0.0, 0.0, len, 0.0);
    let r = sk.add_line(len, 0.0, len, 6.0);
    let t = sk.add_line(len, 6.0, 0.0, 6.0);
    let l = sk.add_line(0.0, 6.0, 0.0, 0.0);
    sk.add_constraint(Fixed {
        point: PointRef::Point(origin),
        x: 0.0,
        y: 0.0,
    });
    sk.add_constraint(Coincident(PointRef::LineStart(b), PointRef::Point(origin)));
    for line in [b, t] {
        sk.add_constraint(Horizontal(line));
    }
    for line in [r, l] {
        sk.add_constraint(Vertical(line));
    }
    sk.add_constraint(Coincident(PointRef::LineEnd(b), PointRef::LineStart(r)));
    sk.add_constraint(Coincident(PointRef::LineEnd(r), PointRef::LineStart(t)));
    sk.add_constraint(Coincident(PointRef::LineEnd(t), PointRef::LineStart(l)));
    sk.add_constraint(Coincident(PointRef::LineEnd(l), PointRef::LineStart(b)));
    let driven = sk.add_constraint(LineLength {
        line: b,
        length: len,
    });
    sk.add_constraint(LineLength {
        line: r,
        length: 6.0,
    });
    (sk, driven)
}

/// The axis-aligned margin pattern: a hole held at fixed margins from the
/// end of a line whose length is driven.
fn margin_pattern(len: f64) -> (Sketch, usize) {
    let mut sk = Sketch::new();
    let anchor = sk.add_point(0.0, 0.0);
    let line = sk.add_line(0.0, 0.0, len, 0.0);
    sk.add_constraint(Fixed {
        point: PointRef::Point(anchor),
        x: 0.0,
        y: 0.0,
    });
    sk.add_constraint(Coincident(
        PointRef::LineStart(line),
        PointRef::Point(anchor),
    ));
    sk.add_constraint(Horizontal(line));
    let driven = sk.add_constraint(DistanceX {
        p1: PointRef::LineEnd(line),
        p2: PointRef::LineStart(line),
        distance: len,
    });
    let hole = sk.add_circle(len - 2.0, 3.0, 1.5);
    sk.add_constraint(Radius {
        circle: hole,
        radius: 1.5,
    });
    sk.add_constraint(DistanceX {
        p1: PointRef::LineEnd(line),
        p2: PointRef::Center(hole),
        distance: 2.0,
    });
    sk.add_constraint(DistanceY {
        p1: PointRef::Center(hole),
        p2: PointRef::LineStart(line),
        distance: 3.0,
    });
    (sk, driven)
}

/// A triangle with its three sides driven (SSS) and one corner fixed —
/// which leaves it free to turn about that corner. Also returns the base
/// line.
fn sss(base: f64) -> (Sketch, usize, EntityId) {
    let mut sk = Sketch::new();
    let p0 = sk.add_point(0.0, 0.0);
    let p1 = sk.add_point(base, 0.0);
    let p2 = sk.add_point(base * 0.4, 2.5);
    let l01 = sk.add_line(0.0, 0.0, base, 0.0);
    let l12 = sk.add_line(base, 0.0, base * 0.4, 2.5);
    let l20 = sk.add_line(base * 0.4, 2.5, 0.0, 0.0);
    sk.add_constraint(Fixed {
        point: PointRef::Point(p0),
        x: 0.0,
        y: 0.0,
    });
    sk.add_constraint(Coincident(PointRef::LineStart(l01), PointRef::Point(p0)));
    sk.add_constraint(Coincident(PointRef::LineEnd(l01), PointRef::Point(p1)));
    sk.add_constraint(Coincident(PointRef::LineStart(l12), PointRef::Point(p1)));
    sk.add_constraint(Coincident(PointRef::LineEnd(l12), PointRef::Point(p2)));
    sk.add_constraint(Coincident(PointRef::LineStart(l20), PointRef::Point(p2)));
    sk.add_constraint(Coincident(PointRef::LineEnd(l20), PointRef::Point(p0)));
    let driven = sk.add_constraint(LineLength {
        line: l01,
        length: base,
    });
    sk.add_constraint(LineLength {
        line: l12,
        length: 4.0,
    });
    sk.add_constraint(LineLength {
        line: l20,
        length: 3.5,
    });
    (sk, driven, l01)
}

/// The SSS triangle, free to turn about its fixed corner.
fn free_triangle(base: f64) -> (Sketch, usize) {
    let (sk, driven, _) = sss(base);
    (sk, driven)
}

/// The SSS triangle with its base held horizontal: determined up to its
/// mirror image across the base.
fn triangle(base: f64) -> (Sketch, usize) {
    let (mut sk, driven, base_line) = sss(base);
    sk.add_constraint(Horizontal(base_line));
    (sk, driven)
}

/// A bore held symmetric to a driven reference about a fixed point.
fn symmetric_bore(span: f64) -> (Sketch, usize) {
    let mut sk = Sketch::new();
    let a = sk.add_point(0.0, 0.0);
    let b = sk.add_point(span, 0.0);
    let bore = sk.add_circle(span * 0.5, 2.0, 1.0);
    sk.add_constraint(Fixed {
        point: PointRef::Point(a),
        x: 0.0,
        y: 0.0,
    });
    let driven = sk.add_constraint(DistanceX {
        p1: PointRef::Point(b),
        p2: PointRef::Point(a),
        distance: span,
    });
    sk.add_constraint(DistanceY {
        p1: PointRef::Point(b),
        p2: PointRef::Point(a),
        distance: 0.0,
    });
    sk.add_constraint(SymmetricPoint {
        p1: PointRef::Center(bore),
        p2: PointRef::Point(b),
        about: PointRef::Point(a),
    });
    sk.add_constraint(Radius {
        circle: bore,
        radius: 1.0,
    });
    (sk, driven)
}

#[test]
fn rectangle_length_round_trip() {
    assert_round_trips("rectangle", rectangle, 10.0, 1.4, 1.0, 100.0);
}

#[test]
fn margin_pattern_round_trip() {
    assert_round_trips("margin-pattern", margin_pattern, 10.0, 1.6, 1.0, 100.0);
}

/// Round-tripping one side recovers the exact triangle, not the mirrored
/// one — over the whole range the other two sides allow (the base between
/// 0.5 and 7.5), close to where the triangle goes flat at either end.
#[test]
fn triangle_sss_round_trip() {
    assert_round_trips("triangle-sss", triangle, 5.0, 1.3, 0.6, 7.4);
}

#[test]
fn symmetric_bore_round_trip() {
    assert_round_trips("symmetric-bore", symmetric_bore, 10.0, 1.5, 1.0, 100.0);
}

/// With its base not held, the SSS triangle can turn about its fixed
/// corner, and a round trip leaves it turned by however much the path
/// turned it (measured: 4.8e-3 after ×1.3 and back, 0.66 after a jump to
/// 0.6 and back). What it keeps is its branch, and a drift no larger than
/// the farthest the value went from where it started.
#[test]
fn an_under_defined_round_trip_keeps_its_branch() {
    let (drive, low, high) = (5.0, 0.6, 7.4);
    assert_eq!(free_triangle(drive).0.diagnose().dof, 1);
    let mut moved = 0.0_f64;
    for (label, path) in paths(drive, 1.3, low, high) {
        let (drift, same_branch) = round_trip("free triangle", free_triangle, drive, &path);
        let excursion = path
            .iter()
            .map(|v| (v - drive).abs())
            .fold(0.0_f64, f64::max);
        println!("free triangle, {label}: round-trip drift {drift:.3e}, excursion {excursion}");
        assert!(
            same_branch,
            "free triangle, {label}: the configuration flipped"
        );
        assert!(
            drift <= excursion,
            "free triangle, {label}: drift {drift:.3e} over an excursion of {excursion}"
        );
        moved = moved.max(drift);
    }
    assert!(
        moved > CONTRACT_TOL,
        "the free triangle came back every time: it is no longer the under-defined case"
    );
}
