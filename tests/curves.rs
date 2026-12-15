//! Curves taken out of a sketch (`Sketch::curve`, `gcs::curves`): owned,
//! evaluated by the code the solver evaluates them by, with the range they
//! run over, the point nearest to a point and where they run across a
//! direction. What a host that is no solver (a cam in a multibody crate)
//! needs of every kind of curve the sketch has.

use std::f64::consts::TAU;

use gcs::curves::Curve;
use gcs::entity::{EntityId, EntityKind, PointRef};
use gcs::Sketch;
use glam::DVec2;

/// One curve of every kind, and two offsets, in one sketch.
fn every_kind() -> (Sketch, Vec<(EntityId, &'static str)>) {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 3.0);
    let circle = sk.add_circle(1.0, 2.0, 1.5);
    let arc = sk.add_arc(0.0, 0.0, 2.0, 0.3, 2.5);
    let ellipse = sk.add_ellipse((1.0, 1.0), (4.0, 2.0), 1.2);
    let ellipse_arc = sk.add_ellipse_arc((0.0, 0.0), (3.0, 0.0), 2.0, -0.5, 2.0);
    let wave = [
        (0.0, 0.0),
        (1.0, 2.0),
        (3.0, -1.0),
        (4.0, 1.5),
        (6.0, 0.0),
        (7.0, 2.0),
    ];
    let spline = sk.add_spline(3, &wave);
    // One piece of degree nine, wiggling: many places close together where
    // it runs across a direction, and many hollows.
    let zigzag: Vec<(f64, f64)> = (0..10)
        .map(|i| (i as f64, if i % 2 == 0 { 0.0 } else { 3.0 }))
        .collect();
    let bezier = sk.add_spline(9, &zigzag);
    let band = sk.add_offset_curve(ellipse, -0.4);
    let along = sk.add_offset_curve(spline, 0.3);
    let kinds = vec![
        (line, "line"),
        (circle, "circle"),
        (arc, "arc"),
        (ellipse, "ellipse"),
        (ellipse_arc, "ellipse arc"),
        (spline, "spline"),
        (band, "offset of an ellipse"),
        (along, "offset of a spline"),
        (bezier, "a piece of degree nine"),
    ];
    (sk, kinds)
}

/// `count` parameters spread over `curve`'s range, its ends among them.
fn spread(curve: &Curve, count: usize) -> Vec<f64> {
    let (start, end) = curve.range();
    (0..=count)
        .map(|k| start + (end - start) * k as f64 / count as f64)
        .collect()
}

#[test]
fn a_curve_is_where_a_point_of_the_sketch_on_it_is() {
    let (sk, kinds) = every_kind();
    for &(id, what) in &kinds {
        let curve = sk.curve(id).unwrap();
        let mut on = sk.clone();
        let contact = on.add_contact(id, (0.0, 0.0));
        let place = on.entities[contact].param(0);
        for t in spread(&curve, 40) {
            let mut params = on.params_snapshot();
            params[place] = t;
            on.set_params(params);
            let there = on.point_coords(PointRef::OnCurve(contact));
            let at = curve.at(t);
            assert!((at.point - there).length() < 1e-12, "{what} at {t}");
            // Its derivatives, by differences.
            let h = 1e-5;
            let (up, down) = (curve.at(t + h), curve.at(t - h));
            let d1 = (up.point - down.point) / (2.0 * h);
            let d2 = (up.d1 - down.d1) / (2.0 * h);
            assert!(
                (d1 - at.d1).length() < 1e-6 * (1.0 + at.d1.length()),
                "{what} C' at {t}"
            );
            assert!(
                (d2 - at.d2).length() < 1e-5 * (1.0 + at.d2.length()),
                "{what} C'' at {t}"
            );
        }
    }
}

#[test]
fn a_curve_says_what_it_runs_over_and_whether_it_closes() {
    let (mut sk, kinds) = every_kind();
    let range = |sk: &Sketch, id: EntityId| sk.curve(id).unwrap().range();
    let closed = |sk: &Sketch, id: EntityId| sk.curve(id).unwrap().is_closed();
    let [line, circle, arc, ellipse, ellipse_arc, spline, band, along] = kinds
        .iter()
        .map(|k| k.0)
        .take(8)
        .collect::<Vec<_>>()
        .try_into()
        .unwrap();
    assert_eq!(range(&sk, line), (0.0, 1.0));
    assert!(!closed(&sk, line));
    assert_eq!(range(&sk, circle), (0.0, TAU));
    assert!(closed(&sk, circle));
    assert_eq!(range(&sk, arc), (0.3, 2.5));
    assert!(!closed(&sk, arc));
    assert_eq!(range(&sk, ellipse), (0.0, TAU));
    assert!(closed(&sk, ellipse));
    assert_eq!(range(&sk, ellipse_arc), (-0.5, 2.0));
    assert!(!closed(&sk, ellipse_arc));
    assert_eq!(range(&sk, spline), (0.0, 1.0));
    assert!(!closed(&sk, spline));
    // An offset runs over what it is drawn between, of the curve it is of.
    let (start, end) = range(&sk, band);
    assert!((end - start - TAU).abs() < 1e-12, "{start} {end}");
    assert!(closed(&sk, band));
    assert_eq!(range(&sk, along), (0.0, 1.0));
    assert!(!closed(&sk, along));
    // A spline whose ends are in one place closes; an arc of a whole turn
    // does too.
    let ring = sk.add_spline(
        3,
        &[(0.0, 0.0), (2.0, 2.0), (4.0, 0.0), (2.0, -2.0), (0.0, 0.0)],
    );
    assert!(closed(&sk, ring));
    let round = sk.add_arc(0.0, 0.0, 1.0, 0.5, 0.5 + TAU);
    assert!(closed(&sk, round));
    // Its pieces meet at the knots of a spline; anything else is one piece.
    let breaks = sk.curve(spline).unwrap().breaks();
    assert_eq!(breaks, [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0]);
    assert_eq!(sk.curve(arc).unwrap().breaks(), [0.3, 2.5]);
}

/// The parameter of `curve`'s point nearest to `at`, by looking everywhere.
fn nearest_by_looking(curve: &Curve, at: DVec2) -> f64 {
    spread(curve, 5_000)
        .into_iter()
        .min_by(|&a, &b| {
            let d = |t: f64| (curve.at(t).point - at).length();
            d(a).total_cmp(&d(b))
        })
        .unwrap()
}

#[test]
fn the_nearest_point_is_the_nearest_of_all_within_the_range() {
    let (sk, kinds) = every_kind();
    let queries: Vec<DVec2> = (0..7)
        .flat_map(|i| (0..6).map(move |j| DVec2::new(-3.0 + 1.6 * i as f64, -3.0 + 1.3 * j as f64)))
        .collect();
    for &(id, what) in &kinds {
        let curve = sk.curve(id).unwrap();
        let (start, end) = curve.range();
        for &at in &queries {
            let t = curve.nearest(at);
            assert!((start..=end).contains(&t), "{what} from {at}: {t}");
            let found = (curve.at(t).point - at).length();
            let best = (curve.at(nearest_by_looking(&curve, at)).point - at).length();
            // Looking everywhere is as good to within its spacing.
            assert!(found <= best + 1e-7, "{what} from {at}: {found} for {best}");
        }
    }
    // Beyond the end of a line, its end.
    let line = sk.curve(kinds[0].0).unwrap();
    assert_eq!(line.nearest(DVec2::new(8.0, 6.0)), 1.0);
    assert_eq!(line.nearest(DVec2::new(-4.0, -3.0)), 0.0);
    // From the middle of an ellipse, an end of its minor axis: two of them as
    // near, and the major axis ends nearer still from beyond them.
    let mut sk = Sketch::new();
    let flat = sk.add_ellipse((0.0, 0.0), (3.0, 0.0), 1.0);
    let flat = sk.curve(flat).unwrap();
    let t = flat.nearest(DVec2::new(0.0, 0.1));
    assert!((flat.at(t).point - DVec2::new(0.0, 1.0)).length() < 1e-9);
    let t = flat.nearest(DVec2::new(5.0, 0.0));
    assert!((flat.at(t).point - DVec2::new(3.0, 0.0)).length() < 1e-9);
}

#[test]
fn the_extremes_are_where_it_runs_across_a_direction() {
    let (sk, kinds) = every_kind();
    for &(id, what) in &kinds {
        let curve = sk.curve(id).unwrap();
        for k in 0..8 {
            let n = DVec2::from_angle(0.4 + k as f64 * 0.7);
            let found = curve.extremes(n);
            for &t in &found {
                let d1 = curve.at(t).d1;
                assert!(
                    d1.dot(n).abs() <= 1e-9 * d1.length(),
                    "{what} along {n}: {t}"
                );
            }
            assert!(found.windows(2).all(|w| w[0] < w[1]), "{what}: {found:?}");
            // As many as there are changes of sign, looking everywhere.
            let across: Vec<f64> = spread(&curve, 8_000)
                .into_iter()
                .map(|t| curve.at(t).d1.dot(n))
                .collect();
            let changes = across
                .windows(2)
                .filter(|w| (w[0] < 0.0) != (w[1] < 0.0))
                .count();
            if curve.kind() == EntityKind::Line {
                assert!(found.is_empty());
            } else {
                assert_eq!(found.len(), changes, "{what} along {n}: {found:?}");
            }
        }
    }
    // A circle runs across a direction at its two ends along it, once each:
    // across x at its start, which is its end too, and half a turn on.
    let circle = sk.curve(kinds[1].0).unwrap();
    let across_x = circle.extremes(DVec2::X);
    assert_eq!(across_x.len(), 2, "{across_x:?}");
    assert!(across_x[0].abs() < 1e-12 && (across_x[1] - std::f64::consts::PI).abs() < 1e-12);
    // The same of whole turns that start elsewhere, across the way they start:
    // where they end, which is where they start, is said once, whichever way
    // what it is there rounds.
    let mut turns = Sketch::new();
    for k in 0..20 {
        let a = 0.1 + 0.37 * k as f64;
        let turn = turns.add_arc(0.0, 0.0, 1.0, a, a + TAU);
        let found = turns.curve(turn).unwrap().extremes(DVec2::from_angle(a));
        assert_eq!(found.len(), 2, "from {a}: {found:?}");
        assert_eq!(found[0], a);
    }
    let n = DVec2::from_angle(1.0);
    let ends: Vec<DVec2> = circle
        .extremes(n)
        .iter()
        .map(|&t| circle.at(t).point)
        .collect();
    let centre = DVec2::new(1.0, 2.0);
    for p in &ends {
        assert!(
            ((*p - centre).normalize().dot(n).abs() - 1.0).abs() < 1e-12,
            "{p}"
        );
    }
}

#[test]
fn a_curve_is_its_own_and_says_what_it_is() {
    let (mut sk, kinds) = every_kind();
    let (spline, band) = (kinds[5].0, kinds[6].0);
    let curve = sk.curve(spline).unwrap();
    assert_eq!(curve.kind(), EntityKind::Spline);
    assert_eq!(curve.spline().unwrap().degree, 3);
    assert_eq!(curve.params(), sk.entity_params(spline));
    let offset = sk.curve(band).unwrap();
    let (distance, of) = offset.offset().unwrap();
    assert_eq!((offset.kind(), distance), (EntityKind::Offset, -0.4));
    assert_eq!(of, sk.curve(kinds[3].0).unwrap());
    assert!(curve.offset().is_none());
    // The sketch changed, the curve taken out of it is not.
    let was = curve.at(0.4);
    let mut params = sk.params_snapshot();
    params.iter_mut().for_each(|v| *v += 1.0);
    sk.set_params(params);
    assert_eq!(curve.at(0.4), was);
    // What is no curve has none.
    let point = sk.add_point(0.0, 0.0);
    assert!(sk.curve(point).is_none());
    sk.remove_entity(kinds[0].0);
    assert!(sk.curve(kinds[0].0).is_none());
}

#[cfg(feature = "serde")]
#[test]
fn a_curve_is_written_and_read_back_and_nothing_else_is() {
    let (sk, kinds) = every_kind();
    for &(id, what) in &kinds {
        let curve = sk.curve(id).unwrap();
        let text = serde_json::to_string(&curve).unwrap();
        let back: Curve = serde_json::from_str(&text).unwrap();
        assert_eq!(back, curve, "{what}");
        assert_eq!(back.at(0.25), curve.at(0.25), "{what}");
    }
    // A parameter short, a point, an offset not after its curve, a spline
    // whose knots do not fit: refused when read.
    let line = serde_json::to_value(sk.curve(kinds[0].0).unwrap()).unwrap();
    let mut short = line.clone();
    short["params"].as_array_mut().unwrap().pop();
    assert!(serde_json::from_value::<Curve>(short).is_err());
    let mut point = line.clone();
    point["entities"][0]["kind"] = "Point".into();
    point["params"] = serde_json::json!([0.0, 0.0]);
    assert!(serde_json::from_value::<Curve>(point).is_err());
    let mut swapped = serde_json::to_value(sk.curve(kinds[6].0).unwrap()).unwrap();
    swapped["entities"].as_array_mut().unwrap().reverse();
    assert!(serde_json::from_value::<Curve>(swapped).is_err());
    let mut knots = serde_json::to_value(sk.curve(kinds[5].0).unwrap()).unwrap();
    knots["entities"][0]["spline"]["knots"][4] = 9.0.into();
    assert!(serde_json::from_value::<Curve>(knots).is_err());
}
