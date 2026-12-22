//! The kinds of relation inference reads that the corpus has few of (C-33):
//! points mirrored in a centre line, a spline's control points (where it
//! starts, how it leaves its ends), a circle touching where a line goes on,
//! and a tolerance in the sketch's own units (a pixel). Each is drawn many
//! times, its relations taken out and the drawing roughened; what is inferred
//! is to give them back as often as it gives back the corpus's relations
//! (exactly drawn, all but a few in a thousand; roughened by a thousandth of
//! each entity, 97 in 100).

use glam::DVec2;

use gcs::constraint::Constraint;
use gcs::entity::{EntityKind, PointRef};
use gcs::{Sketch, Tolerances, Verdict};

/// A number from -1 to 1, the next of `seed`'s.
fn next(seed: &mut u64) -> f64 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    (*seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
}

/// A design, and which of its constraints are the relations to read back.
type Design = (Sketch, Vec<usize>);

/// Of `count` designs `build` draws, how many relations were taken out, and
/// how many of them what is inferred from the drawing roughened by `noise`
/// of each entity's own size implies once solved; with `tolerances`.
fn given_back(
    build: impl Fn(&mut u64) -> Design,
    count: usize,
    noise: f64,
    tolerances: Tolerances,
) -> (usize, usize) {
    let (mut taken, mut back) = (0, 0);
    let mut seed = 0x2545f4914f6cdd1du64;
    for _ in 0..count {
        let (mut design, relations) = build(&mut seed);
        assert!(design.solve().converged);
        let mut rough = design.clone();
        for &c in &relations {
            rough.remove_constraint(c);
        }
        let mut params = rough.params_snapshot();
        for (id, e) in rough.entities.iter().enumerate() {
            let p = rough.entity_params(id);
            let scale = match e.kind {
                EntityKind::Line => DVec2::new(p[2] - p[0], p[3] - p[1]).length(),
                EntityKind::Circle | EntityKind::Arc => 2.0 * p[2].abs(),
                _ => 10.0,
            };
            for i in e.param_start..e.param_start + e.param_count() {
                if !rough.is_param_fixed(i) {
                    params[i] += noise * scale * next(&mut seed);
                }
            }
        }
        rough.set_params(params);
        let mut with = rough.clone();
        for i in rough.infer(tolerances) {
            with.add_constraint(i.constraint);
        }
        assert!(with.solve().converged);
        for &c in &relations {
            let r = &design.constraints()[c];
            taken += 1;
            back += usize::from(with.what_if().would_add(r).verdict == Verdict::Redundant);
        }
    }
    (taken, back)
}

/// That `build`'s relations come back as often as the corpus's do: exactly
/// drawn and roughened by a thousandth.
fn as_the_corpus_does(what: &str, build: impl Fn(&mut u64) -> Design + Copy) {
    for (noise, least) in [(0.0, 0.998), (0.001, 0.97)] {
        let (taken, back) = given_back(build, 60, noise, Tolerances::default());
        eprintln!("{what} at {noise}: {back}/{taken} given back");
        assert!(
            back as f64 >= least * taken as f64,
            "{what} at {noise}: {back}/{taken}"
        );
    }
}

/// A centre line through the origin at some angle, held, and a circle and a
/// line on one side of it, held, with their mirror images: a circle of the
/// same radius and a line, mirrored by `Symmetric` (the relations).
fn mirrored(seed: &mut u64) -> Design {
    let mut sk = Sketch::new();
    let turn = next(seed) * 1.5;
    let along = DVec2::from_angle(turn);
    let axis = sk.add_line(
        -along.x * 20.0,
        -along.y * 20.0,
        along.x * 20.0,
        along.y * 20.0,
    );
    sk.fix_entity(axis);
    sk.set_construction(axis, true);
    let side = along.perp();
    let mirror = |p: DVec2| p - 2.0 * p.dot(side) * side;
    let at = |a: f64, b: f64| along * a + side * b;
    let (c, r) = (
        at(next(seed) * 6.0, 4.0 + 2.0 * next(seed)),
        1.0 + 0.5 * next(seed),
    );
    let one = sk.add_circle(c.x, c.y, r);
    sk.fix_entity(one);
    let m = mirror(c);
    let other = sk.add_circle(m.x, m.y, r);
    sk.add_constraint(Constraint::Radius {
        circle: other,
        radius: r,
    });
    let (a, b) = (
        at(-5.0 + next(seed), 2.0),
        at(3.0 + next(seed), 3.0 + next(seed)),
    );
    let line = sk.add_line(a.x, a.y, b.x, b.y);
    sk.fix_entity(line);
    let (ma, mb) = (mirror(a), mirror(b));
    let image = sk.add_line(ma.x, ma.y, mb.x, mb.y);
    let relations = [
        (PointRef::Center(one), PointRef::Center(other)),
        (PointRef::LineStart(line), PointRef::LineStart(image)),
        (PointRef::LineEnd(line), PointRef::LineEnd(image)),
    ]
    .map(|(p1, p2)| sk.add_constraint(Constraint::Symmetric { p1, p2, line: axis }));
    (sk, relations.to_vec())
}

/// A held line and a cubic spline that goes on from its end the way it runs
/// (its first control point at the end, its second on the line) and leaves
/// level (its last two control points level): the relations.
fn spline_from_a_line(seed: &mut u64) -> Design {
    let mut sk = Sketch::new();
    let turn = next(seed) * 0.6;
    let d = DVec2::from_angle(turn);
    let end = DVec2::new(4.0, 1.0) + d * 3.0;
    let line = sk.add_line(4.0, 1.0, end.x, end.y);
    sk.fix_entity(line);
    let rise = 3.0 + next(seed);
    let points = [
        end,
        end + d * (2.0 + next(seed)),
        end + DVec2::new(5.0, rise + 1.0),
        end + DVec2::new(8.0 + next(seed), rise + 1.0),
    ];
    let spline = sk.add_spline(3, &points);
    let control = |index| PointRef::Control { spline, index };
    let relations = vec![
        sk.add_constraint(Constraint::Coincident(PointRef::LineEnd(line), control(0))),
        sk.add_constraint(Constraint::PointOnLine {
            point: control(1),
            line,
        }),
        sk.add_constraint(Constraint::HorizontalPoints(control(2), control(3))),
    ];
    // The rest of it held where it is.
    sk.add_constraint(Constraint::fix_point(control(3), points[3].x, points[3].y));
    sk.add_constraint(Constraint::PointDistance {
        p1: control(0),
        p2: control(1),
        distance: points[0].distance(points[1]),
    });
    sk.add_constraint(Constraint::DistanceX {
        p1: control(3),
        p2: control(2),
        distance: points[3].x - points[2].x,
    });
    (sk, relations)
}

/// A held circle, and a line that runs toward it and stops short of where
/// it would touch it, at a held start: touching it is the relation.
fn short_of_a_circle(seed: &mut u64) -> Design {
    let mut sk = Sketch::new();
    let r = 2.0 + next(seed);
    let circle = sk.add_circle(0.0, 0.0, r);
    sk.fix_entity(circle);
    let turn = next(seed) * 3.0;
    let touch = DVec2::from_angle(turn) * r;
    let d = DVec2::from_angle(turn).perp();
    let length = 4.0 + next(seed);
    // It ends a share of its length before the point it would touch at.
    let start = touch - d * length * (1.3 + 0.4 * next(seed).abs());
    let end = start + d * length;
    let line = sk.add_line(start.x, start.y, end.x, end.y);
    sk.add_constraint(Constraint::fix_point(
        PointRef::LineStart(line),
        start.x,
        start.y,
    ));
    sk.add_constraint(Constraint::LineLength { line, length });
    let relations = vec![sk.add_constraint(Constraint::Tangent { circle, line })];
    (sk, relations)
}

#[test]
fn points_mirrored_in_a_centre_line() {
    as_the_corpus_does("symmetric", mirrored);
}

#[test]
fn where_a_spline_starts_and_how_it_leaves_its_ends() {
    as_the_corpus_does("spline", spline_from_a_line);
}

#[test]
fn a_circle_touching_where_a_line_goes_on() {
    as_the_corpus_does("tangent on the extension", short_of_a_circle);
}

/// Small features of a large drawing: ten unit squares a hundred apart,
/// their corners joined, roughened by two hundred-thousandths of the whole
/// drawing (a hundredth of a square: a drawing made at a coarser zoom than
/// its details). The default tolerance, a hundredth of what is joined, gives
/// back three joints in four; a tolerance of a pixel in the sketch's units (a
/// tenth: the drawing 5000 pixels across), nineteen in twenty. (What it does
/// not give back is a joint of a square whose equal sides, read too, close
/// it once solved: of such a loop the least confident goes, at times a
/// joint, and the square solves open.)
#[test]
fn a_pixel_wide_tolerance_reads_small_features_of_a_large_drawing() {
    let squares = || {
        let mut sk = Sketch::new();
        let mut relations = Vec::new();
        for k in 0..10 {
            let (x, y) = (100.0 * (k % 5) as f64, 100.0 * (k / 5) as f64);
            let at = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
            let sides = [0, 1, 2, 3].map(|s| {
                let (a, b) = (at[s], at[(s + 1) % 4]);
                sk.add_line(x + a.0, y + a.1, x + b.0, y + b.1)
            });
            for s in 0..4 {
                let joint = Constraint::Coincident(
                    PointRef::LineEnd(sides[s]),
                    PointRef::LineStart(sides[(s + 1) % 4]),
                );
                relations.push(sk.add_constraint(joint));
            }
        }
        (sk, relations)
    };
    // Each coordinate off by up to 0.01 of a drawing 500 across.
    let rough = |tolerances| {
        let (mut taken, mut back) = (0, 0);
        let mut seed = 7u64;
        for _ in 0..5 {
            let (mut design, relations) = squares();
            assert!(design.solve().converged);
            let mut sk = design.clone();
            for &c in &relations {
                sk.remove_constraint(c);
            }
            let params: Vec<f64> = (sk.params_snapshot().iter())
                .map(|v| v + 0.01 * next(&mut seed))
                .collect();
            sk.set_params(params);
            let mut with = sk.clone();
            for i in sk.infer(tolerances) {
                with.add_constraint(i.constraint);
            }
            with.solve();
            for &c in &relations {
                taken += 1;
                let r = &design.constraints()[c];
                back += usize::from(with.what_if().would_add(r).verdict == Verdict::Redundant);
            }
        }
        (taken, back)
    };
    let (taken, by_share) = rough(Tolerances::default());
    let pixel = Tolerances {
        screen: Some(0.1),
        ..Tolerances::default()
    };
    let (_, by_pixel) = rough(pixel);
    eprintln!("small squares: {by_share}/{taken} by a share, {by_pixel}/{taken} by a pixel");
    assert!(by_share as f64 <= 0.8 * taken as f64, "{by_share}/{taken}");
    assert!(by_pixel as f64 >= 0.95 * taken as f64, "{by_pixel}/{taken}");
}
