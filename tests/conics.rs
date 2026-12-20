//! Hyperbolas, parabolas, the foci of conics and weighted means: what
//! planegcs has beside the ellipse (tracking item C-13).
//!
//! What is asked of them: they are stored by points a host can hold and
//! drag; a point on one, a line tangent to one, are the contact and the
//! relations at a point every curve has; a focus is a point like any other,
//! so that a conic is drawn through its foci; and the rest of the crate —
//! freedoms, dimensions, copies, the model check, files — knows them.

use gcs::constraint::Constraint::*;
use gcs::entity::{EntityId, EntityKind, PointRef};
use gcs::{By, Constraint, ConstraintStatus, Measure, Motion2, Sketch, SketchError, SolveStatus};
use glam::DVec2;

fn near(a: DVec2, b: DVec2, tol: f64, what: &str) {
    assert!((a - b).length() <= tol, "{what}: {a} not {b}");
}

/// A hyperbola as a drawing has it: centre, radii, the angle of its axis.
#[derive(Clone, Copy, Debug)]
struct Hyperbola {
    centre: DVec2,
    a: f64,
    b: f64,
    angle: f64,
}

impl Hyperbola {
    fn new(x: f64, y: f64, a: f64, b: f64, angle: f64) -> Self {
        Self {
            centre: DVec2::new(x, y),
            a,
            b,
            angle,
        }
    }

    fn axis(&self) -> DVec2 {
        DVec2::from_angle(self.angle)
    }

    fn vertex(&self) -> DVec2 {
        self.centre + self.axis() * self.a
    }

    fn at(&self, t: f64) -> DVec2 {
        let u = self.axis();
        self.centre + u * (self.a * t.cosh()) + u.perp() * (self.b * t.sinh())
    }

    fn focus(&self) -> DVec2 {
        self.centre + self.axis() * self.a.hypot(self.b)
    }

    /// The equation of the hyperbola at `p`: zero on it.
    fn equation(&self, p: DVec2) -> f64 {
        let d = DVec2::from_angle(-self.angle).rotate(p - self.centre);
        (d.x / self.a).powi(2) - (d.y / self.b).powi(2) - 1.0
    }

    fn add(&self, sk: &mut Sketch, start: f64, end: f64) -> EntityId {
        sk.add_hyperbola_arc(self.centre, self.vertex(), self.b, start, end)
    }

    fn of(sk: &Sketch, h: EntityId) -> Self {
        let p = sk.entity_params(h);
        let axis = DVec2::new(p[2] - p[0], p[3] - p[1]);
        Self::new(p[0], p[1], axis.length(), p[4], axis.to_angle())
    }
}

/// The point of the parabola with vertex `v` and focus `f` at `t`.
fn parabola_at(v: DVec2, f: DVec2, t: f64) -> DVec2 {
    let d = f - v;
    v + d * (t * t) + d.perp() * (2.0 * t)
}

#[test]
fn a_hyperbola_is_stored_by_its_centre_its_vertex_and_its_minor_radius() {
    let shape = Hyperbola::new(1.0, -2.0, 3.0, 2.0, 0.4);
    let mut sk = Sketch::new();
    let h = shape.add(&mut sk, -0.5, 1.5);
    assert_eq!(sk.entities[h].kind, EntityKind::HyperbolaArc);
    assert_eq!(sk.entity_params(h).len(), 7);
    assert_eq!(sk.entity_params(h)[4..], [2.0, -0.5, 1.5]);
    let u = shape.axis();
    for (point, want) in [
        (PointRef::Center(h), shape.centre),
        (PointRef::MajorEnd(h), shape.vertex()),
        (PointRef::ArcStart(h), shape.at(-0.5)),
        (PointRef::ArcEnd(h), shape.at(1.5)),
        // Off the curve: where its asymptotes cross the tangent at the vertex.
        (PointRef::MinorEnd(h), shape.centre + u.perp() * 2.0),
        (PointRef::Focus(h), shape.focus()),
    ] {
        near(sk.point_coords(point), want, 1e-14, &format!("{point:?}"));
    }
    assert!(shape.equation(sk.point_coords(PointRef::ArcEnd(h))).abs() < 1e-14);
    assert!(sk.validate().is_ok());
    // A contact starts at the nearest point, whichever side of the vertex.
    for t in [-2.2, -0.3, 0.0, 0.7, 3.1] {
        let away = shape.at(t) + u * 0.05;
        let c = sk.add_contact(h, away);
        let stored = sk.entity_params(c)[0];
        let on = sk.point_coords(PointRef::OnCurve(c));
        assert!(shape.equation(on).abs() < 1e-12, "{t}");
        assert!((stored - t).abs() < 0.1, "{stored} for {t}");
        assert_eq!(
            sk.is_contact_between_ends(c),
            (-0.5..=1.5).contains(&stored)
        );
    }
}

#[test]
fn a_parabola_is_stored_by_its_vertex_and_its_focus() {
    let (v, f) = (DVec2::new(1.0, 2.0), DVec2::new(1.6, 2.8));
    let mut sk = Sketch::new();
    let p = sk.add_parabola_arc(v, f, -1.5, 2.0);
    assert_eq!(sk.entities[p].kind, EntityKind::ParabolaArc);
    assert_eq!(sk.entity_params(p), [1.0, 2.0, 1.6, 2.8, -1.5, 2.0]);
    near(sk.point_coords(PointRef::Vertex(p)), v, 0.0, "vertex");
    near(sk.point_coords(PointRef::Focus(p)), f, 0.0, "focus");
    near(
        sk.point_coords(PointRef::ArcStart(p)),
        parabola_at(v, f, -1.5),
        1e-14,
        "start",
    );
    // Every point of it is as far from the focus as from the directrix,
    // the line across its axis as far behind the vertex as the focus is in
    // front.
    let (d, behind) = ((f - v).normalize(), v - (f - v));
    for t in [-3.0, -1.0, 0.0, 0.4, 2.0, 5.0] {
        let at = parabola_at(v, f, t);
        let from_focus = (at - f).length();
        let from_directrix = (at - behind).dot(d);
        assert!((from_focus - from_directrix).abs() < 1e-12, "{t}");
    }
    // Level with the focus at ±1.
    for t in [-1.0, 1.0] {
        let at = parabola_at(v, f, t);
        assert!((at - f).dot(d).abs() < 1e-14);
    }
    for t in [-2.5, 0.0, 0.3, 1.9] {
        let c = sk.add_contact(p, parabola_at(v, f, t) + (f - v).perp() * 0.02);
        assert!((sk.entity_params(c)[0] - t).abs() < 0.05, "{t}");
    }
    assert!(sk.validate().is_ok());
}

#[test]
fn the_focus_of_an_ellipse_is_on_its_longer_axis() {
    let mut sk = Sketch::new();
    // Major radius 5, minor 3: four from the centre, towards the major end.
    let e = sk.add_ellipse((1.0, 1.0), (1.0, 6.0), 3.0);
    near(
        sk.point_coords(PointRef::Focus(e)),
        DVec2::new(1.0, 5.0),
        1e-14,
        "focus",
    );
    // The minor radius the larger: on the side of the minor end, which is
    // to the left of the major axis, or, of a minor radius below nought,
    // to its right.
    for (b, want) in [(5.0, -3.0), (-5.0, 5.0)] {
        let tall = sk.add_ellipse((1.0, 1.0), (1.0, 4.0), b);
        let focus = sk.point_coords(PointRef::Focus(tall));
        near(focus, DVec2::new(want, 1.0), 1e-14, &format!("{b}"));
    }
    let arc = sk.add_ellipse_arc((0.0, 0.0), (5.0, 0.0), 3.0, 0.0, 1.0);
    near(
        sk.point_coords(PointRef::Focus(arc)),
        DVec2::new(4.0, 0.0),
        1e-14,
        "arc",
    );
}

/// The gardener's ellipse: two pins and a string.
#[test]
fn an_ellipse_is_drawn_through_its_foci_and_a_point() {
    let mut sk = Sketch::new();
    let e = sk.add_ellipse((0.3, 0.1), (4.5, 0.6), 2.5);
    let (f1, f2) = (sk.add_point(-4.0, 0.0), sk.add_point(4.0, 0.0));
    sk.fix_entity(f1);
    sk.fix_entity(f2);
    sk.add_constraint(Constraint::coincident(PointRef::Focus(e), f2));
    sk.add_constraint(SymmetricPoint {
        p1: PointRef::Point(f1),
        p2: PointRef::Point(f2),
        about: PointRef::Center(e),
    });
    let c = sk.add_contact(e, (0.2, 2.8));
    sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), 0.0, 3.0));
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::Converged, "{result:?}");
    assert_eq!(sk.diagnose().dof, 0);
    let measured = |c: Constraint| c.measure(&sk.params_snapshot(), &sk.entities).unwrap();
    let (a, b) = (
        measured(MajorRadius {
            ellipse: e,
            radius: 0.0,
        }),
        measured(MinorRadius {
            ellipse: e,
            radius: 0.0,
        }),
    );
    // Half the string, five; and three across.
    assert!(
        (a - 5.0).abs() < 1e-9 && (b.abs() - 3.0).abs() < 1e-9,
        "{a} {b}"
    );
    near(
        sk.point_coords(PointRef::Center(e)),
        DVec2::ZERO,
        1e-9,
        "centre",
    );
}

#[test]
fn a_hyperbola_is_drawn_through_its_foci_and_a_point() {
    let want = Hyperbola::new(0.0, 0.0, 3.0, 4.0, 0.0);
    let mut sk = Sketch::new();
    let h = Hyperbola::new(0.3, 0.2, 2.4, 3.0, 0.1).add(&mut sk, -1.0, 1.0);
    let (f1, f2) = (sk.add_point(-5.0, 0.0), sk.add_point(5.0, 0.0));
    sk.fix_entity(f1);
    sk.fix_entity(f2);
    sk.add_constraint(Constraint::coincident(PointRef::Focus(h), f2));
    sk.add_constraint(SymmetricPoint {
        p1: PointRef::Point(f1),
        p2: PointRef::Point(f2),
        about: PointRef::Center(h),
    });
    let through = want.at(0.8);
    let c = sk.add_contact(h, through + DVec2::new(0.1, -0.2));
    sk.add_constraint(Constraint::fix_point(
        PointRef::OnCurve(c),
        through.x,
        through.y,
    ));
    let result = sk.solve();
    assert_eq!(result.status, SolveStatus::Converged, "{result:?}");
    let got = Hyperbola::of(&sk, h);
    assert!(
        (got.a - 3.0).abs() < 1e-9 && (got.b.abs() - 4.0).abs() < 1e-9,
        "{got:?}"
    );
    assert!(got.angle.abs() < 1e-9, "{got:?}");
    // The difference of the distances to the foci is the major axis.
    let difference =
        (through - DVec2::new(-5.0, 0.0)).length() - (through - DVec2::X * 5.0).length();
    assert!((difference - 6.0).abs() < 1e-9);
    // Where its piece starts and ends is all that is left.
    assert_eq!(sk.diagnose().dof, 2);
}

/// A dish: a ray along its axis is reflected to the focus, as the tangent
/// makes the same angle with both.
#[test]
fn a_line_tangent_to_a_parabola_reflects_its_axis_to_the_focus() {
    let mut sk = Sketch::new();
    let p = sk.add_parabola_arc((0.0, 0.0), (0.2, 1.3), -2.0, 2.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Vertex(p), 0.0, 0.0));
    sk.add_constraint(VerticalPoints(PointRef::Vertex(p), PointRef::Focus(p)));
    let touch = sk.add_contact(p, (4.0, 2.0));
    sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(touch), 4.0, 2.0));
    let line = sk.add_line(3.0, 1.2, 5.0, 3.1);
    sk.add_constraint(Constraint::coincident(
        PointRef::OnCurve(touch),
        PointRef::LineStart(line),
    ));
    sk.add_constraint(TangentAt {
        a: PointRef::OnCurve(touch),
        b: PointRef::LineStart(line),
    });
    sk.add_constraint(LineLength { line, length: 2.0 });
    assert!(sk.solve().converged);
    // Where the piece of it starts and ends is all that is left.
    assert_eq!(sk.diagnose().dof, 2);
    // y = x² / 8: the focus two above the vertex, the slope one at x = 4.
    near(
        sk.point_coords(PointRef::Focus(p)),
        DVec2::new(0.0, 2.0),
        1e-9,
        "focus",
    );
    let q = sk.entity_params(line);
    let way = DVec2::new(q[2] - q[0], q[3] - q[1]).normalize();
    assert!((way.x - way.y).abs() < 1e-9, "{way}");
    let to_focus = (DVec2::new(0.0, 2.0) - DVec2::new(4.0, 2.0)).normalize();
    assert!((way.dot(DVec2::Y).abs() - way.dot(to_focus).abs()).abs() < 1e-9);
}

#[test]
fn two_parabolas_have_equal_focal_lengths() {
    let mut sk = Sketch::new();
    let one = sk.add_parabola_arc((0.0, 0.0), (0.0, 1.5), -1.0, 1.0);
    sk.fix_entity(one);
    let other = sk.add_parabola_arc((3.0, 0.0), (3.2, 2.5), -1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Vertex(other), 3.0, 0.0));
    sk.add_constraint(VerticalPoints(
        PointRef::Vertex(other),
        PointRef::Focus(other),
    ));
    sk.add_constraint(EqualFocalLength(one, other));
    assert!(sk.solve().converged);
    near(
        sk.point_coords(PointRef::Focus(other)),
        DVec2::new(3.0, 1.5),
        1e-9,
        "focus",
    );
    // The same of the focal length as a distance.
    let length = Constraint::point_distance(PointRef::Vertex(other), PointRef::Focus(other), 0.0);
    let measured = length.measure(&sk.params_snapshot(), &sk.entities);
    assert!((measured.unwrap() - 1.5).abs() < 1e-9);
}

#[test]
fn hyperbolas_and_ellipses_share_radii_and_centres() {
    let mut sk = Sketch::new();
    let e = sk.add_ellipse((1.0, 1.0), (4.0, 1.0), 2.0);
    sk.fix_entity(e);
    let h = Hyperbola::new(1.3, 0.8, 2.4, 1.5, 0.3).add(&mut sk, -1.0, 1.0);
    sk.add_constraint(Concentric(e, h));
    sk.add_constraint(EqualMajorRadius(e, h));
    sk.add_constraint(EqualMinorRadius(h, e));
    sk.add_constraint(HorizontalPoints(PointRef::Center(h), PointRef::MajorEnd(h)));
    assert!(sk.solve().converged);
    let got = Hyperbola::of(&sk, h);
    assert!(
        (got.a - 3.0).abs() < 1e-9 && (got.b - 2.0).abs() < 1e-9,
        "{got:?}"
    );
    // Their foci are √5 and √13 from the shared centre.
    let from_centre = |p: PointRef| (sk.point_coords(p) - DVec2::new(1.0, 1.0)).length();
    assert!((from_centre(PointRef::Focus(e)) - 5f64.sqrt()).abs() < 1e-9);
    assert!((from_centre(PointRef::Focus(h)) - 13f64.sqrt()).abs() < 1e-9);
}

#[test]
fn a_point_is_the_weighted_mean_of_others() {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (6.0, 0.0), (0.0, 3.0)].map(|(x, y)| sk.add_point(x, y));
    for &c in &corners {
        sk.fix_entity(c);
    }
    let of: Vec<PointRef> = corners.iter().map(|&c| PointRef::Point(c)).collect();
    let centroid = sk.add_point(1.0, 1.5);
    sk.add_constraint(Centroid {
        point: PointRef::Point(centroid),
        of: of.clone(),
        weights: Vec::new(),
    });
    let weighted = sk.add_point(1.0, 1.5);
    sk.add_constraint(Centroid {
        point: PointRef::Point(weighted),
        of: of.clone(),
        weights: vec![1.0, 1.0, 2.0],
    });
    assert!(sk.solve().converged);
    assert_eq!(sk.diagnose().dof, 0);
    near(
        sk.point_coords(PointRef::Point(centroid)),
        DVec2::new(2.0, 1.0),
        1e-12,
        "centroid",
    );
    near(
        sk.point_coords(PointRef::Point(weighted)),
        DVec2::new(1.5, 1.5),
        1e-12,
        "weighted",
    );
    // Of two points, their midpoint; the other way round, the mean holds
    // where one of them may be.
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 4.0, 2.0);
    sk.fix_entity(line);
    let free = sk.add_point(9.0, 9.0);
    let mean = sk.add_point(3.0, 2.0);
    sk.fix_entity(mean);
    sk.add_constraint(Centroid {
        point: PointRef::Point(mean),
        of: vec![PointRef::LineEnd(line), PointRef::Point(free)],
        weights: Vec::new(),
    });
    assert!(sk.solve().converged);
    near(
        sk.point_coords(PointRef::Point(free)),
        DVec2::new(2.0, 2.0),
        1e-12,
        "free",
    );

    // What is no mean.
    let mut sk = Sketch::new();
    let [a, b] = [sk.add_point(0.0, 0.0), sk.add_point(1.0, 0.0)];
    for (weights, of) in [
        (vec![1.0], vec![PointRef::Point(a), PointRef::Point(b)]),
        (
            vec![1.0, -1.0],
            vec![PointRef::Point(a), PointRef::Point(b)],
        ),
        (Vec::new(), Vec::new()),
    ] {
        let at = sk.constraints_len();
        let errors = sk
            .try_add_constraint(Centroid {
                point: PointRef::Point(a),
                of,
                weights,
            })
            .unwrap_err();
        assert!(
            matches!(errors[..], [SketchError::Misfit { constraint, .. }] if constraint == at),
            "{errors:?}"
        );
    }
    // A point of it removed takes the mean with it; numbered anew, it
    // keeps its points.
    let c = sk.add_point(2.0, 2.0);
    let held = sk.add_constraint(Centroid {
        point: PointRef::Point(c),
        of: vec![PointRef::Point(a), PointRef::Point(b)],
        weights: Vec::new(),
    });
    let gone = sk.add_point(5.0, 5.0);
    let other = sk.add_constraint(Centroid {
        point: PointRef::Point(gone),
        of: vec![PointRef::Point(b)],
        weights: Vec::new(),
    });
    assert_eq!(sk.remove_entity(a), [held]);
    let renumbered = sk.compact();
    let kept = renumbered.constraints[other].expect("kept");
    let Centroid { of, .. } = &sk.constraints()[kept] else {
        panic!("{:?}", sk.constraints()[kept]);
    };
    assert_eq!(of[..], [PointRef::Point(renumbered.entities[b].unwrap())]);
}

#[test]
fn a_mirrored_hyperbola_or_parabola_is_the_mirror_image() {
    let mut sk = Sketch::new();
    let axis = sk.add_line(0.0, -5.0, 0.0, 5.0);
    sk.fix_entity(axis);
    let h = Hyperbola::new(2.0, 1.0, 1.5, 1.0, 0.5).add(&mut sk, -0.4, 1.2);
    let p = sk.add_parabola_arc((3.0, -1.0), (3.5, -0.2), -0.8, 1.5);
    let mirror = |q: DVec2| DVec2::new(-q.x, q.y);
    for curve in [h, p] {
        let (image, _) = sk.add_copy(curve, By::Mirror(axis));
        assert!(sk.solve().converged);
        // Each end the image of the other: it still runs the way its
        // parameter grows.
        for (own, of) in [
            (PointRef::ArcStart(image), PointRef::ArcEnd(curve)),
            (PointRef::ArcEnd(image), PointRef::ArcStart(curve)),
            (PointRef::Focus(image), PointRef::Focus(curve)),
        ] {
            let want = mirror(sk.point_coords(of));
            near(sk.point_coords(own), want, 1e-12, &format!("{own:?}"));
        }
    }
    // Turned, the ends stay where they were along it.
    let (turned, _) = sk.add_copy(
        p,
        By::Turn {
            about: PointRef::Vertex(p),
            angle_rad: 1.0,
        },
    );
    assert!(sk.solve().converged);
    assert_eq!(sk.entity_params(turned)[4..], sk.entity_params(p)[4..]);
}

#[test]
fn the_freedoms_of_a_hyperbola_and_a_parabola_are_named() {
    let moves = |sk: &Sketch, e: EntityId| sk.freedoms()[e].clone().unwrap().motions;
    let resize = |what| Motion2::Resize { what };
    let mut sk = Sketch::new();
    let h = Hyperbola::new(1.0, 2.0, 3.0, 2.0, 0.5).add(&mut sk, -1.0, 1.0);
    let p = sk.add_parabola_arc((-4.0, 0.0), (-4.5, 1.0), -1.0, 2.0);
    for (id, sizes) in [
        (
            h,
            &[
                Measure::MajorRadius,
                Measure::MinorRadius,
                Measure::Start,
                Measure::End,
            ][..],
        ),
        (p, &[Measure::FocalLength, Measure::Start, Measure::End][..]),
    ] {
        let found = moves(&sk, id);
        assert_eq!(found.len(), 3 + sizes.len(), "{found:?}");
        assert!(matches!(found[2], Motion2::Rotate { .. }), "{found:?}");
        let named: Vec<Motion2> = sizes.iter().map(|&what| resize(what)).collect();
        assert_eq!(found[3..], named);
    }
    // The vertex of the parabola held: it turns about it, and opens wider
    // or narrower.
    sk.add_constraint(Constraint::fix_point(PointRef::Vertex(p), -4.0, 0.0));
    let found = moves(&sk, p);
    let Motion2::Rotate { center } = found[0] else {
        panic!("{found:?}");
    };
    near(center, DVec2::new(-4.0, 0.0), 1e-9, "turns about");
    assert_eq!(found[1], resize(Measure::FocalLength));
}

#[test]
fn hyperbolas_and_parabolas_are_dimensioned() {
    let mut sk = Sketch::new();
    let datum = sk.add_point(0.0, 0.0);
    let h = Hyperbola::new(1.0, 2.0, 3.0, 2.0, 0.5).add(&mut sk, -1.0, 1.0);
    let p = sk.add_parabola_arc((-4.0, 0.0), (-4.5, 1.0), -1.0, 2.0);
    let suggested = sk.auto_dimensions(None);
    for c in &suggested {
        sk.add_constraint(c.clone());
    }
    assert_eq!(sk.diagnose().dof, 0);
    assert!(sk
        .status()
        .constraints
        .iter()
        .all(|&state| state == ConstraintStatus::Met));
    let on = |id: EntityId| {
        let first = |c: &&Constraint| c.references()[0].0 == id;
        suggested.iter().filter(first).count()
    };
    assert_eq!([on(datum), on(h), on(p)], [1, 7, 6], "{suggested:?}");
    assert!(suggested.iter().any(|c| matches!(
        c,
        PointDistance { p1: PointRef::Vertex(v), p2: PointRef::Focus(f), .. } if *v == p && *f == p
    )));
}

#[test]
fn the_focus_of_a_parabola_and_the_vertex_of_a_hyperbola_are_dragged() {
    let mut sk = Sketch::new();
    let p = sk.add_parabola_arc((0.0, 0.0), (0.0, 1.0), -1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Vertex(p), 0.0, 0.0));
    let drag = sk.begin_drag(&[PointRef::Focus(p)]);
    for k in 1..=20 {
        let cursor = DVec2::new(0.05 * k as f64, 1.0 + 0.1 * k as f64);
        let frame = sk.drag_to(&drag, &[cursor.into()]);
        assert_eq!(frame.status, SolveStatus::Converged, "frame {k}");
        assert!(frame.reached, "frame {k}: {}", frame.tracking_error);
    }
    assert!(sk.end_drag(drag).converged);
    near(
        sk.point_coords(PointRef::Focus(p)),
        DVec2::new(1.0, 3.0),
        1e-9,
        "focus",
    );

    let mut sk = Sketch::new();
    let h = Hyperbola::new(0.0, 0.0, 2.0, 1.0, 0.0).add(&mut sk, -1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(PointRef::Center(h), 0.0, 0.0));
    sk.add_constraint(MinorRadius {
        ellipse: h,
        radius: 1.0,
    });
    let drag = sk.begin_drag(&[PointRef::MajorEnd(h)]);
    for k in 1..=20 {
        let cursor = DVec2::from_angle(0.05 * k as f64) * (2.0 + 0.05 * k as f64);
        let frame = sk.drag_to(&drag, &[cursor.into()]);
        assert!(frame.reached, "frame {k}: {}", frame.tracking_error);
    }
    assert!(sk.end_drag(drag).converged);
    let got = Hyperbola::of(&sk, h);
    assert!(
        (got.angle - 1.0).abs() < 1e-6 && (got.a - 3.0).abs() < 1e-6,
        "{got:?}"
    );
    assert!((got.b - 1.0).abs() < 1e-12, "{got:?}");
}

/// A focus on a workplane is a point in space like any other point of its
/// sketch: a 3D constraint on it moves the ellipse.
#[test]
fn a_focus_on_a_workplane_is_held_in_space() {
    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    let mut sk = SpaceSketch::new();
    let w = sk.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let plane = sk.workplane_mut(w);
    let e = plane.add_ellipse((0.0, 0.0), (5.0, 0.3), 3.0);
    plane.add_constraint(Constraint::fix_point(PointRef::Center(e), 0.0, 0.0));
    plane.add_constraint(MinorRadius {
        ellipse: e,
        radius: 3.0,
    });
    let target = sk.add_point(0.0, 4.0, 2.0);
    sk.fix_entity(target);
    sk.add_constraint(SpaceConstraint::coincident(
        SpacePointRef::on(w, PointRef::Focus(e)),
        SpacePointRef::Point(target),
    ));
    assert!(sk.solve().converged);
    // Its focus four up: its major end five up.
    let end = sk.workplane(w).point_coords(PointRef::MajorEnd(e));
    near(end, DVec2::new(0.0, 5.0), 1e-9, "major end");
    assert_eq!(sk.diagnose().dof, 0);
}

/// Taken out of the sketch, either is the curve the solver sees.
#[test]
fn a_hyperbola_and_a_parabola_are_taken_out_of_the_sketch() {
    let shape = Hyperbola::new(1.0, -2.0, 3.0, 2.0, 0.4);
    let mut sk = Sketch::new();
    let h = shape.add(&mut sk, -0.5, 1.5);
    let p = sk.add_parabola_arc((1.0, 2.0), (1.6, 2.8), -1.5, 2.0);
    let (hyperbola, parabola) = (sk.curve(h).unwrap(), sk.curve(p).unwrap());
    assert_eq!(hyperbola.range(), (-0.5, 1.5));
    assert_eq!(parabola.range(), (-1.5, 2.0));
    assert!(!hyperbola.is_closed() && !parabola.is_closed());
    for t in [-0.5, 0.2, 1.5] {
        near(hyperbola.at(t).point, shape.at(t), 1e-14, "hyperbola");
        let at = parabola_at(DVec2::new(1.0, 2.0), DVec2::new(1.6, 2.8), t);
        near(parabola.at(t).point, at, 1e-14, "parabola");
        assert!((hyperbola.nearest(shape.at(t)) - t).abs() < 1e-9, "{t}");
        assert!((parabola.nearest(at) - t).abs() < 1e-9, "{t}");
    }
}

/// The length along a parabola from its vertex, against the formula:
/// `p (t √(t² + 1) + asinh t)` for the focal length `p`.
#[test]
fn a_parabola_is_as_long_as_the_formula_has_it() {
    let mut sk = Sketch::new();
    let p = sk.add_parabola_arc((1.0, -1.0), (1.6, -0.2), -1.0, 2.5);
    let focal = 1.0;
    let length = CurveLength {
        from: PointRef::Vertex(p),
        to: PointRef::ArcEnd(p),
        length: 0.0,
    };
    let measured = length.measure(&sk.params_snapshot(), &sk.entities).unwrap();
    let t: f64 = 2.5;
    let want = focal * (t * (t * t + 1.0).sqrt() + t.asinh());
    assert!((measured - want).abs() < 1e-12, "{measured} {want}");
}

#[test]
fn the_model_check_knows_hyperbolas_parabolas_and_foci() {
    let mut sk = Sketch::new();
    let h = Hyperbola::new(0.0, 0.0, 3.0, 2.0, 0.0).add(&mut sk, -1.0, 1.0);
    let p = sk.add_parabola_arc((5.0, 0.0), (5.0, 1.0), -1.0, 1.0);
    let e = sk.add_ellipse((0.0, 5.0), (3.0, 5.0), 2.0);
    let circle = sk.add_circle(0.0, 0.0, 1.0);
    let line = sk.add_line(0.0, 0.0, 1.0, 0.0);
    let q = sk.add_point(1.0, 1.0);
    let wrong = [
        // A hyperbola has no one radius, and its vertex is its major end.
        (
            Radius {
                circle: h,
                radius: 1.0,
            },
            h,
        ),
        (Constraint::coincident(PointRef::Vertex(h), q), h),
        // A parabola has neither radius, nor a centre.
        (
            MinorRadius {
                ellipse: p,
                radius: 1.0,
            },
            p,
        ),
        (Constraint::coincident(PointRef::Center(p), q), p),
        (EqualFocalLength(p, h), h),
        // A circle has no focus apart from its centre.
        (Constraint::coincident(PointRef::Focus(circle), q), circle),
        // A focus and the minor end of a hyperbola are on no curve, so have
        // no direction.
        (
            TangentAt {
                a: PointRef::Focus(e),
                b: PointRef::LineStart(line),
            },
            e,
        ),
        (
            TangentAt {
                a: PointRef::MinorEnd(h),
                b: PointRef::LineStart(line),
            },
            h,
        ),
        (
            Centroid {
                point: PointRef::Point(q),
                of: vec![PointRef::MajorEnd(circle)],
                weights: Vec::new(),
            },
            circle,
        ),
    ];
    for (c, named) in wrong {
        let at = sk.constraints_len();
        let errors = sk.try_add_constraint(c.clone()).unwrap_err();
        assert_eq!(errors.len(), 1, "{c:?}: {errors:?}");
        assert!(
            matches!(errors[0], SketchError::WrongEntityKind { constraint, entity, .. }
                if constraint == at && entity == named),
            "{c:?}: {errors:?}"
        );
    }
    // The minor end of an ellipse is on it, and has a direction.
    assert!(sk
        .try_add_constraint(TangentAt {
            a: PointRef::MinorEnd(e),
            b: PointRef::LineStart(line),
        })
        .is_ok());
    assert!(sk.validate().is_ok());
}

#[cfg(feature = "serde")]
#[test]
fn hyperbolas_parabolas_and_means_are_stored_and_read_back() {
    let mut sk = Sketch::new();
    let h = Hyperbola::new(0.0, 0.0, 3.0, 2.0, 0.2).add(&mut sk, -1.0, 1.0);
    let p = sk.add_parabola_arc((5.0, 0.0), (5.2, 1.0), -1.0, 1.0);
    let other = sk.add_parabola_arc((8.0, 0.0), (8.0, 1.4), -1.0, 1.0);
    let m = sk.add_point(3.0, 3.0);
    sk.add_constraint(EqualFocalLength(p, other));
    sk.add_constraint(Centroid {
        point: PointRef::Point(m),
        of: vec![PointRef::Focus(h), PointRef::Focus(p), PointRef::ArcEnd(h)],
        weights: vec![1.0, 2.0, 1.0],
    });
    sk.add_constraint(MajorRadius {
        ellipse: h,
        radius: 2.5,
    });
    let text = serde_json::to_string(&sk).unwrap();
    let mut back: Sketch = serde_json::from_str(&text).unwrap();
    assert!(sk.solve().converged && back.solve().converged);
    assert_eq!(sk.params_snapshot(), back.params_snapshot());
    // No weights need not be written.
    let unweighted = serde_json::json!({ "Centroid": {
        "point": { "Point": m }, "of": [{ "Vertex": p }, { "Focus": p }]
    } });
    let read: Constraint = serde_json::from_value(unweighted).unwrap();
    assert!(matches!(read, Centroid { ref weights, .. } if weights.is_empty()));
}

/// An Onshape conic (C-68) is a rational quadratic Bézier: its ends, the
/// point its end tangents meet at, and `rho`, which is the middle weight
/// `rho / (1 − rho)` with the others one. A spline of degree two with those
/// weights is that curve: below a half an ellipse (here a quarter circle,
/// whose `rho` is `√2 − 1`), at a half a parabola. A point on it and a line
/// tangent to it are what they are on any spline; a given `rho` is the
/// weight, which a solve does not change.
#[test]
fn an_onshape_conic_is_a_rational_quadratic_spline() {
    use gcs::Spline;
    let conic = |sk: &mut Sketch, ends: [DVec2; 3], rho: f64| {
        let mut shape = Spline::clamped(2, 3);
        shape.weights = vec![1.0, rho / (1.0 - rho), 1.0];
        sk.add_nurbs(shape, &ends)
    };
    let mut sk = Sketch::new();
    let rho = std::f64::consts::SQRT_2 - 1.0;
    let quarter = conic(
        &mut sk,
        [
            DVec2::new(1.0, 0.0),
            DVec2::new(1.0, 1.0),
            DVec2::new(0.0, 1.0),
        ],
        rho,
    );
    let parabola = conic(
        &mut sk,
        [
            DVec2::new(-1.0, 1.0),
            DVec2::new(0.0, -1.0),
            DVec2::new(1.0, 1.0),
        ],
        0.5,
    );
    for k in 1..10 {
        let t = f64::from(k) / 10.0;
        let on = sk.add_contact(quarter, DVec2::from_angle(t * std::f64::consts::FRAC_PI_2));
        let p = sk.point_coords(PointRef::OnCurve(on));
        assert!((p.length() - 1.0).abs() < 1e-12, "{p}");
        let on = sk.add_contact(parabola, DVec2::new(2.0 * t - 1.0, 0.0));
        let p = sk.point_coords(PointRef::OnCurve(on));
        assert!((p.y - p.x * p.x).abs() < 1e-12, "{p}");
    }
    // A line tangent to the quarter at a point on it is as far from the
    // centre of the circle as its radius.
    let mut sk = Sketch::new();
    let quarter = conic(
        &mut sk,
        [
            DVec2::new(1.0, 0.0),
            DVec2::new(1.0, 1.0),
            DVec2::new(0.0, 1.0),
        ],
        rho,
    );
    sk.fix_entity(quarter);
    let line = sk.add_line(0.5, 1.2, 1.4, 0.4);
    let touch = sk.add_contact(quarter, (0.7, 0.7));
    sk.add_constraint(Coincident(
        PointRef::OnCurve(touch),
        PointRef::LineStart(line),
    ));
    sk.add_constraint(TangentAt {
        a: PointRef::OnCurve(touch),
        b: PointRef::LineStart(line),
    });
    assert!(sk.solve().converged);
    let (s, e) = (
        sk.point_coords(PointRef::LineStart(line)),
        sk.point_coords(PointRef::LineEnd(line)),
    );
    let reach = (e - s).perp_dot(-s).abs() / (e - s).length();
    assert!((reach - 1.0).abs() < 1e-9, "{reach}");
}
