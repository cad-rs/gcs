//! Degenerate geometry: zero-length lines, zero radii, coincident points,
//! and numbers that are not numbers.
//!
//! `report_degenerate` prints what a solve and a diagnosis do on each case;
//! it is a measurement and ignored by default:
//!
//! ```text
//! cargo test --test degenerate -- --ignored --nocapture
//! ```

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Sketch, SolveStatus};
use std::panic::{catch_unwind, AssertUnwindSafe};

/// A named way to build a degenerate sketch.
type Case = (&'static str, fn() -> Sketch);

/// A line from the origin to `(x, y)` whose start is held.
fn line_from_origin(sk: &mut Sketch, x: f64, y: f64) -> usize {
    let line = sk.add_line(0.0, 0.0, x, y);
    let start = sk.entities[line].param_start;
    sk.fix_param(start);
    sk.fix_param(start + 1);
    line
}

fn cases() -> Vec<Case> {
    vec![
        ("length of a zero-length line", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 0.0, 0.0);
            sk.add_constraint(Constraint::LineLength {
                line: l,
                length: 2.0,
            });
            sk
        }),
        ("point on a zero-length line", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 0.0, 0.0);
            let p = sk.add_point(1.0, 1.0);
            sk.add_constraint(Constraint::PointOnLine {
                point: PointRef::Point(p),
                line: l,
            });
            sk
        }),
        ("circle tangent to a zero-length line", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 0.0, 0.0);
            let c = sk.add_circle(1.0, 1.0, 0.5);
            sk.add_constraint(Constraint::Tangent { circle: c, line: l });
            sk
        }),
        ("parallel to a zero-length line", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 0.0, 0.0);
            let m = sk.add_line(1.0, 0.0, 2.0, 1.0);
            sk.add_constraint(Constraint::Parallel(m, l));
            sk
        }),
        ("angle with a zero-length line", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 0.0, 0.0);
            let m = sk.add_line(1.0, 0.0, 2.0, 1.0);
            sk.add_constraint(Constraint::Angle {
                l1: m,
                l2: l,
                angle_rad: 0.5,
            });
            sk
        }),
        ("equal length with a zero-length line", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 0.0, 0.0);
            let m = sk.add_line(1.0, 0.0, 2.0, 1.0);
            sk.fix_entity(m);
            sk.add_constraint(Constraint::EqualLength(m, l));
            sk
        }),
        ("symmetric about a zero-length line", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 0.0, 0.0);
            let a = sk.add_point(1.0, 0.0);
            let b = sk.add_point(-1.0, 0.5);
            sk.add_constraint(Constraint::Symmetric {
                p1: PointRef::Point(a),
                p2: PointRef::Point(b),
                line: l,
            });
            sk
        }),
        ("distance between coincident points", || {
            let mut sk = Sketch::new();
            let a = sk.add_point(0.0, 0.0);
            sk.fix_entity(a);
            let b = sk.add_point(0.0, 0.0);
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(a),
                PointRef::Point(b),
                1.0,
            ));
            sk
        }),
        ("point on a circle, at its centre", || {
            let mut sk = Sketch::new();
            let c = sk.add_circle(0.0, 0.0, 1.0);
            sk.fix_entity(c);
            let p = sk.add_point(0.0, 0.0);
            sk.add_constraint(Constraint::PointOnCircle {
                point: PointRef::Point(p),
                circle: c,
            });
            sk
        }),
        ("tangent circles, concentric", || {
            let mut sk = Sketch::new();
            let a = sk.add_circle(0.0, 0.0, 1.0);
            sk.fix_entity(a);
            let b = sk.add_circle(0.0, 0.0, 0.5);
            sk.add_constraint(Constraint::CircleCircleTangent {
                c1: a,
                c2: b,
                external: true,
            });
            sk
        }),
        ("point on a circle of zero radius", || {
            let mut sk = Sketch::new();
            let c = sk.add_circle(0.0, 0.0, 0.0);
            let p = sk.add_point(1.0, 0.0);
            sk.fix_entity(p);
            sk.add_constraint(Constraint::PointOnCircle {
                point: PointRef::Point(p),
                circle: c,
            });
            sk.add_constraint(Constraint::fix_point(PointRef::Center(c), 0.0, 0.0));
            sk
        }),
        ("arc of zero radius, its end held", || {
            let mut sk = Sketch::new();
            let a = sk.add_arc(0.0, 0.0, 0.0, 0.0, 1.0);
            sk.add_constraint(Constraint::fix_point(PointRef::Center(a), 0.0, 0.0));
            sk.add_constraint(Constraint::fix_point(PointRef::ArcEnd(a), 0.0, 2.0));
            sk
        }),
        ("a coordinate that is NaN", || {
            let mut sk = Sketch::new();
            let p = sk.add_point(f64::NAN, 0.0);
            sk.add_constraint(Constraint::fix_point(PointRef::Point(p), 1.0, 1.0));
            sk
        }),
        ("a coordinate that is infinite", || {
            let mut sk = Sketch::new();
            let p = sk.add_point(f64::INFINITY, 0.0);
            sk.add_constraint(Constraint::fix_point(PointRef::Point(p), 1.0, 1.0));
            sk
        }),
        ("a dimension that is NaN, refused", || {
            let mut sk = Sketch::new();
            let l = line_from_origin(&mut sk, 1.0, 0.0);
            let nan = Constraint::LineLength {
                line: l,
                length: f64::NAN,
            };
            assert!(sk.try_add_constraint(nan).is_err());
            let length = sk.add_constraint(Constraint::LineLength {
                line: l,
                length: 2.0,
            });
            assert!(!sk.set_constraint_value(length, f64::NAN));
            sk
        }),
        ("a held coordinate that is NaN", || {
            let mut sk = Sketch::new();
            let a = sk.add_point(f64::NAN, 0.0);
            sk.fix_entity(a);
            let b = sk.add_point(1.0, 0.0);
            sk.add_constraint(Constraint::point_distance(
                PointRef::Point(a),
                PointRef::Point(b),
                1.0,
            ));
            sk
        }),
    ]
}

fn finite(sk: &Sketch) -> bool {
    sk.params_snapshot().iter().all(|v| v.is_finite())
}

#[test]
#[ignore]
fn report_degenerate() {
    for (name, build) in cases() {
        let sk = build();
        let start = sk.params_snapshot();
        let started_finite = finite(&sk);
        let solved = catch_unwind(AssertUnwindSafe(|| {
            let mut sk = build();
            let r = sk.solve();
            let after = sk.params_snapshot();
            (r, finite(&sk), after)
        }));
        let diagnosed = catch_unwind(AssertUnwindSafe(|| build().diagnose()));
        match solved {
            Ok((r, finite_after, after)) => println!(
                "{name}: {:?} converged {} residual {:e} it {} | params finite {} -> {} | moved {}",
                r.status,
                r.converged,
                r.residual,
                r.iterations,
                started_finite,
                finite_after,
                after
                    .iter()
                    .zip(&start)
                    .any(|(a, b)| a.to_bits() != b.to_bits())
            ),
            Err(_) => println!("{name}: solve PANICKED"),
        }
        match diagnosed {
            Ok(d) => println!(
                "    diagnose: dof {} rank {} conflicting {:?} redundant {:?} partially {:?}",
                d.dof, d.rank, d.conflicting, d.redundant, d.partially_redundant
            ),
            Err(_) => println!("    diagnose PANICKED"),
        }
    }
}

// ── gates ───────────────────────────────────────────────────────────────────

/// No case panics, and none leaves a parameter that is not a number: a
/// solve that cannot proceed says why and puts the geometry back.
#[test]
fn no_degenerate_case_panics_or_leaves_nan() {
    for (name, build) in cases() {
        let mut sk = build();
        let start = sk.params_snapshot();
        let r = sk.solve();
        if !r.converged {
            assert_eq!(
                sk.params_snapshot()
                    .iter()
                    .map(|v| v.to_bits())
                    .collect::<Vec<_>>(),
                start.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                "{name}: a failed solve moved the geometry"
            );
        } else {
            assert!(finite(&sk), "{name}: converged to a non-finite state");
        }
        let _ = sk.diagnose();
    }
}

/// A line of zero length has no direction, so its length has no gradient
/// there: the solve cannot start, and says so as it does for a distance
/// between coincident points. It used to divide zero by zero and report
/// `Diverged`, which is for numbers that are not numbers.
#[test]
fn a_zero_length_line_stalls_like_coincident_points() {
    let mut line = cases()[0].1();
    let mut points = cases()
        .into_iter()
        .find(|(name, _)| *name == "distance between coincident points")
        .unwrap()
        .1();
    let (a, b) = (line.solve(), points.solve());
    assert_eq!(b.status, gcs::SolveStatus::Stalled);
    assert_eq!(a.status, b.status, "{a:?}");
}

/// The other two families on the same footing: a coordinate that is not a
/// number, and a 3D line of zero length given a length, end in a status
/// and leave the geometry as it was.
#[test]
fn the_3d_and_rigid_families_survive_degenerate_input() {
    use gcs::rigid3d::{Constraint as Mate, ConstraintSolver, ConstraintSystem};
    use gcs::space3d::constraint::SpaceConstraint;
    use gcs::space3d::SpaceSketch;
    use gcs::SolveStatus;
    use glam::{DQuat, DVec3};

    // 3D: a NaN coordinate, held to a point.
    let mut sk = SpaceSketch::new();
    let p = sk.add_point(f64::NAN, 0.0, 0.0);
    sk.add_constraint(SpaceConstraint::Fixed {
        point: gcs::space3d::entity::SpacePointRef::Point(p),
        x: 1.0,
        y: 1.0,
        z: 1.0,
    });
    let r = sk.solve();
    assert_eq!(r.status, SolveStatus::Diverged, "{r:?}");
    assert!(sk.params_snapshot()[0].is_nan());
    let _ = sk.diagnose();

    // 3D: a line of zero length given a length.
    let mut sk = SpaceSketch::new();
    let l = sk.add_line(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for k in 0..3 {
        sk.fix_param(sk.entities[l].param_start + k);
    }
    sk.add_constraint(SpaceConstraint::LineLength {
        line: l,
        length: 2.0,
    });
    let before = sk.params_snapshot();
    let r = sk.solve();
    assert!(!r.converged, "{r:?}");
    assert_ne!(r.status, SolveStatus::Diverged, "{r:?}");
    assert_eq!(sk.params_snapshot(), before);
    let _ = sk.diagnose();

    // Rigid: a part whose start position is NaN.
    let mut system = ConstraintSystem::with_components(2);
    system.add_constraint(Mate::fixed_with_orientation(
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    system.add_constraint(Mate::coincident(0, DVec3::X, 1, DVec3::ZERO));
    let result = ConstraintSolver::new().solve_from(
        &system,
        vec![DVec3::ZERO, DVec3::new(f64::NAN, 0.0, 0.0)],
        vec![DQuat::IDENTITY, DQuat::IDENTITY],
    );
    assert!(!result.converged);
    assert_eq!(result.status, SolveStatus::Diverged, "{:?}", result.status);
}

/// Two concentric circles held tangent from outside: no circle that is drawn
/// meets that, and the solve that meets the equations makes a radius
/// negative (−1): a circle turned inside out, touching from inside, another
/// branch than the one drawn. It says so (`BranchFlip`, not `Converged`), as
/// a sphere, a cylinder or a circle driven inside out in 3D does
/// (`tests/branch.rs`). An arc drawn with no radius, its end held away from
/// its held centre, is no conflict and solves (it was once diagnosed
/// conflicting).
#[test]
fn a_radius_turned_negative_says_so_and_an_arc_of_no_radius_solves() {
    for centre_held in [false, true] {
        let mut sk = Sketch::new();
        let a = sk.add_circle(0.0, 0.0, 1.0);
        sk.fix_entity(a);
        let b = sk.add_circle(0.0, 0.0, 0.5);
        if centre_held {
            sk.add_constraint(Constraint::fix_point(PointRef::Center(b), 0.0, 0.0));
        }
        sk.add_constraint(Constraint::CircleCircleTangent {
            c1: a,
            c2: b,
            external: true,
        });
        let r = sk.solve();
        assert_eq!(r.status, SolveStatus::BranchFlip, "{centre_held}: {r:?}");
        assert!(sk.entity_params(b)[2] < 0.0, "inside out");
    }

    let mut sk = Sketch::new();
    let arc = sk.add_arc(0.0, 0.0, 0.0, 0.0, 1.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(arc), 0.0, 0.0));
    sk.add_constraint(Constraint::fix_point(PointRef::ArcEnd(arc), 0.0, 2.0));
    assert!(sk.diagnose().conflicting.is_empty());
    assert!(sk.conflicts().is_empty());
    assert!(sk.solve().converged);
    assert!((sk.entity_params(arc)[2] - 2.0).abs() < 1e-9);
}

/// A centre-point rectangle as Onshape draws one, from a SketchGraphs
/// sketch (C-66), in metres: its opposite corners symmetric about the
/// centre, so its opposite sides are parallel twice over, by the symmetry
/// and by a constraint of their own. From starts a hundredth of its size
/// off, the first Gauss–Newton step met that redundant parallel by taking
/// the whole rectangle to its centre; the collapse was refused and the solve
/// said it had stalled, from every start. Solved again by damped steps from
/// where it started, it is a rectangle of about the size it was.
#[test]
fn a_redundant_parallel_does_not_collapse_a_centre_rectangle() {
    use gcs::entity::PointRef::{LineEnd, LineStart, Point};
    let (x0, x1) = (0.004_526_465_199_887_753, 0.007_929_533_720_016_48);
    let (y0, y1) = (-0.003_948_410_041_630_268, 0.015_193_857_252_597_809);
    let mut sk = Sketch::new();
    let top = sk.add_line(x1, y1, x0, y1);
    let bottom = sk.add_line(x1, y0, x0, y0);
    let right = sk.add_line(x1, y1, x1, y0);
    let left = sk.add_line(x0, y1, x0, y0);
    let centre = sk.add_point((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    for c in [
        Constraint::SymmetricPoint {
            p1: LineStart(bottom),
            p2: LineEnd(top),
            about: Point(centre),
        },
        Constraint::SymmetricPoint {
            p1: LineEnd(bottom),
            p2: LineStart(top),
            about: Point(centre),
        },
        Constraint::Perpendicular(bottom, right),
        Constraint::Parallel(top, bottom),
        Constraint::Parallel(right, left),
        Constraint::Horizontal(bottom),
        Constraint::Coincident(LineStart(top), LineStart(right)),
        Constraint::Coincident(LineEnd(top), LineStart(left)),
        Constraint::Coincident(LineStart(bottom), LineEnd(right)),
        Constraint::Coincident(LineEnd(bottom), LineEnd(left)),
    ] {
        sk.add_constraint(c);
    }
    let length = |sk: &Sketch, line: usize| {
        let p = sk.params_snapshot();
        let k = sk.entities[line].param_start;
        (p[k + 2] - p[k]).hypot(p[k + 3] - p[k + 1])
    };
    let size = (x1 - x0).hypot(y1 - y0) / 2.0;
    for amount in [0.01, 0.1] {
        for seed in 0..8 {
            let mut again = sk.clone();
            again.drift_free_params(amount * size, seed);
            let r = again.solve();
            assert_eq!(
                r.status,
                SolveStatus::Converged,
                "{amount} off, seed {seed}: {r:?}"
            );
            for line in [top, bottom, right, left] {
                let (was, is) = (length(&sk, line), length(&again, line));
                assert!(
                    is > 0.5 * was,
                    "{amount} off, seed {seed}: line {line} {was} to {is}"
                );
            }
        }
    }
}

/// A half disc with a radius drawn from its centre to the top of its arc,
/// its centre held (C-67). The radius line's end is put on the circle twice
/// over, by a point-on-circle and by being where the arc ends: a redundancy
/// that the numbers show and the layout of the equations does not, which
/// leaves the radius free. Solved block by block, the blocks settled the
/// arc's ends first and left the vertical diameter only a radius of nothing
/// to meet; so did the damped solve made again after the collapse (C-66),
/// also block by block. Solved again whole, it is a half disc of about the
/// radius it started with.
#[test]
fn a_half_disc_with_a_radius_is_not_solved_to_a_point() {
    use gcs::entity::PointRef::{ArcEnd, ArcStart, Center, LineEnd, LineStart};
    use std::f64::consts::FRAC_PI_2;
    let r = 8.0;
    let mut sk = Sketch::new();
    let arc = sk.add_arc(0.0, 60.0, r, -FRAC_PI_2, FRAC_PI_2);
    let radius = sk.add_line(0.0, 60.0, 0.0, 60.0 + r);
    let diameter = sk.add_line(0.0, 60.0 + r, 0.0, 60.0 - r);
    let centre = sk.entities[arc].param_start;
    assert!(sk.fix_param(centre) && sk.fix_param(centre + 1));
    for c in [
        Constraint::Coincident(LineStart(radius), Center(arc)),
        Constraint::Vertical(radius),
        Constraint::PointOnCircle {
            point: LineEnd(radius),
            circle: arc,
        },
        Constraint::Coincident(LineStart(diameter), LineEnd(radius)),
        Constraint::Vertical(diameter),
        Constraint::Coincident(ArcStart(arc), LineEnd(diameter)),
        Constraint::Coincident(ArcEnd(arc), LineStart(diameter)),
    ] {
        sk.add_constraint(c);
    }
    for amount in [0.01, 0.1] {
        for seed in 0..16 {
            let mut again = sk.clone();
            again.drift_free_params(amount * r, seed);
            let res = again.solve();
            assert!(res.converged, "{amount} off, seed {seed}: {res:?}");
            let is = again.entity_params(arc)[2];
            assert!(
                (is - r).abs() < 0.5 * r,
                "{amount} off, seed {seed}: radius {is}"
            );
        }
    }
}

/// A small rectangle with no dimensions, one corner on a held point, solved
/// from starts off by about as much as its sides are long (C-67): such a
/// start says little of where a side goes, and the solve took one side, or
/// two, to nothing, which is refused, from damped steps too. Solved once
/// more with what collapsed held at the length it started with, it is a
/// rectangle; its sides are free, so the holds are met with the rest.
#[test]
fn a_free_rectangle_from_a_start_off_by_its_size_keeps_its_sides() {
    use gcs::entity::PointRef::{LineEnd, LineStart, Point};
    let mut sk = Sketch::new();
    let corner = sk.add_point(0.0, 0.0);
    let at = sk.entities[corner].param_start;
    assert!(sk.fix_param(at) && sk.fix_param(at + 1));
    let top = sk.add_line(0.0, 0.0, 0.6, 0.0);
    let bottom = sk.add_line(0.0, -0.7, 0.6, -0.7);
    let left = sk.add_line(0.0, 0.0, 0.0, -0.7);
    let right = sk.add_line(0.6, 0.0, 0.6, -0.7);
    for c in [
        Constraint::Coincident(LineStart(top), Point(corner)),
        Constraint::Perpendicular(bottom, left),
        Constraint::Parallel(top, bottom),
        Constraint::Parallel(left, right),
        Constraint::Horizontal(bottom),
        Constraint::Coincident(LineStart(top), LineStart(left)),
        Constraint::Coincident(LineEnd(top), LineStart(right)),
        Constraint::Coincident(LineStart(bottom), LineEnd(left)),
        Constraint::Coincident(LineEnd(bottom), LineEnd(right)),
    ] {
        sk.add_constraint(c);
    }
    let length = |sk: &Sketch, line: usize| {
        let p = sk.entity_params(line);
        (p[2] - p[0]).hypot(p[3] - p[1])
    };
    // (Before the holds, the start of seed 28 was refused: `Stalled`.)
    for seed in 0..32 {
        let mut again = sk.clone();
        again.drift_free_params(0.5, seed);
        let res = again.solve();
        assert!(res.converged, "seed {seed}: {res:?}");
        for line in [top, bottom, left, right] {
            assert!(length(&again, line) > 1e-3, "seed {seed}: line {line}");
        }
    }
}

/// A fillet's corner as a drawing has it (self-made, after real sketches):
/// two held lines meeting at a corner, a circle of given radius tangent to
/// both through their held ends, and a short line from a held point on one
/// of them, at a given angle to it, tangent to the circle with its end on
/// it. From some starts off by a third of its size the solve does not
/// converge and the short line comes to nothing; held at the length it
/// started with, it is solved (C-67). That is so whether a failed solve
/// keeps what it came to or puts it back, and the solve then says it
/// converged: before C-69, one that put it back never looked at what had
/// collapsed, and one that kept it said it had stalled.
#[test]
fn a_collapse_where_a_solve_failed_is_solved_again_whatever_a_failure_leaves() {
    use gcs::entity::PointRef::{LineEnd, LineStart};
    use gcs::{FailurePolicy, SolveOptions};
    let r = 0.004;
    let mut sk = Sketch::new();
    let a = sk.add_line(r, 0.0, 0.0, 0.0);
    let b = sk.add_line(0.0, 0.0, 0.0, r);
    let circle = sk.add_circle(r, r, r);
    // From (0.7 r, 0) the other tangent to the circle is at twice the angle
    // of the way to its centre, and as long as that point is from (r, 0).
    let from = 0.7 * r;
    let turn = 2.0 * r.atan2(r - from);
    let short = sk.add_line(
        from,
        0.0,
        from + (r - from) * turn.cos(),
        (r - from) * turn.sin(),
    );
    for line in [a, b] {
        let at = sk.entities[line].param_start;
        assert!((0..4).all(|k| sk.fix_param(at + k)));
    }
    let at = sk.entities[short].param_start;
    assert!(sk.fix_param(at) && sk.fix_param(at + 1));
    for c in [
        Constraint::Coincident(LineStart(b), LineEnd(a)),
        Constraint::Tangent { line: a, circle },
        Constraint::Tangent { line: b, circle },
        Constraint::PointOnCircle {
            point: LineEnd(b),
            circle,
        },
        Constraint::PointOnCircle {
            point: LineStart(a),
            circle,
        },
        Constraint::Diameter {
            circle,
            diameter: 2.0 * r,
        },
        Constraint::Tangent {
            line: short,
            circle,
        },
        Constraint::PointOnCircle {
            point: LineEnd(short),
            circle,
        },
        // From `a`, which runs toward the corner (−x), to the short line.
        Constraint::Angle {
            l1: a,
            l2: short,
            angle_rad: turn - std::f64::consts::PI,
        },
    ] {
        sk.add_constraint(c);
    }
    assert!(sk.clone().solve().converged);
    // (Seeds that stalled before C-69 with either policy.)
    for seed in [229, 237, 265, 281] {
        for on_failure in [FailurePolicy::Restore, FailurePolicy::KeepLast] {
            let mut again = sk.clone();
            again.drift_free_params(0.3 * r, seed);
            let options = SolveOptions {
                on_failure,
                ..SolveOptions::default()
            };
            let res = again.solve_with(&options);
            assert!(res.converged, "seed {seed}, {on_failure:?}: {res:?}");
            let p = again.entity_params(short);
            let length = (p[2] - p[0]).hypot(p[3] - p[1]);
            assert!(length > 0.1 * r, "seed {seed}, {on_failure:?}: {length}");
        }
    }
}

/// A slot as a sketcher draws one (self-made, after real sketches): two half
/// circles and two lines between them, each line tangent to the arc it
/// starts from and ending where the other arc starts, the centres one above
/// the other, and nothing dimensioned. Drawn off by half its radius, its
/// arcs' ends slid along them by as much, the solve took both radii to
/// nothing in metres (C-74): a turn of an arc's end was weighed as a length
/// of the drawing's size rather than of the arc's, so the steps that meet
/// the equations turned the ends little and shrank the radii instead. Now
/// alike in millimetres and in metres.
#[test]
fn a_slot_drawn_off_by_half_its_radius_keeps_its_radii() {
    use gcs::entity::PointRef::{ArcEnd, ArcStart, Center, LineEnd, LineStart};
    use std::f64::consts::PI;
    for k in [1.0, 0.001] {
        let (r, h) = (9.0 * k, 97.0 * k);
        let mut sk = Sketch::new();
        let low = sk.add_arc(0.0, 0.0, r, -PI, 0.0);
        let right = sk.add_line(r, 0.0, r, h);
        let high = sk.add_arc(0.0, h, r, 0.0, PI);
        let left = sk.add_line(-r, h, -r, 0.0);
        for c in [
            Constraint::Vertical(right),
            Constraint::Vertical(left),
            Constraint::Tangent {
                circle: low,
                line: right,
            },
            Constraint::Tangent {
                circle: high,
                line: left,
            },
            Constraint::Coincident(ArcEnd(low), LineStart(right)),
            Constraint::Coincident(LineEnd(right), ArcStart(high)),
            Constraint::Coincident(ArcEnd(high), LineStart(left)),
            Constraint::Coincident(LineEnd(left), ArcStart(low)),
            Constraint::VerticalPoints(Center(low), Center(high)),
        ] {
            sk.add_constraint(c);
        }
        for seed in 0..32 {
            let mut again = sk.clone();
            again.drift_free_params(0.45 * r, seed);
            let res = again.solve();
            assert!(res.converged, "{k}, seed {seed}: {res:?}");
            for arc in [low, high] {
                let is = again.entity_params(arc)[2].abs();
                assert!(is > 0.5 * r, "{k}, seed {seed}: radius {is}");
            }
        }
    }
}

/// A solve that holds a size to keep an entity from collapsing, and meets the
/// tolerance with the hold counted among its equations, meets it without:
/// what it reports converged is within the tolerance.
#[test]
fn a_solve_held_from_collapsing_meets_the_tolerance_without_the_hold() {
    let p = [
        0.08791263054577586,
        2.7263727602249537,
        0.0,
        -4.341837998926597,
        -5.668332337108909,
        9.077976158638215,
        1.606504206778839,
        -6.039349211361487,
        -5.2054031489964805,
        -5.204237627364144,
        2.7295726505880027,
    ];
    let mut sk = Sketch::new();
    let l0 = sk.add_line(p[0], p[1], p[2], p[3]);
    let l1 = sk.add_line(p[4], p[5], p[6], p[7]);
    let c = sk.add_circle(p[8], p[9], p[10]);
    sk.add_constraint(Constraint::Vertical(l0));
    sk.add_constraint(Constraint::Perpendicular(l1, l0));
    sk.add_constraint(Constraint::PointOnLine {
        point: PointRef::LineEnd(l0),
        line: l1,
    });
    sk.add_constraint(Constraint::PointOnCircle {
        point: PointRef::LineStart(l1),
        circle: c,
    });
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::Converged);
    assert!(
        result.residual < gcs::SolveOptions::default().tolerance,
        "{result:?}"
    );
}
