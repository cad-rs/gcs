//! Relations a rough drawing nearly has, offered as constraints
//! (`Sketch::infer`): what is meant is found, what is not is not, and what is
//! offered can be added all at once, repeating and contradicting nothing.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
use gcs::{Sketch, Tolerances};

/// The kinds of `constraints`, sorted, as their debug names.
fn kinds(constraints: &[Constraint]) -> Vec<String> {
    let mut out: Vec<String> = (constraints.iter())
        .map(|c| {
            format!("{c:?}")
                .split(['(', ' ', '{'])
                .next()
                .unwrap()
                .to_owned()
        })
        .collect();
    out.sort();
    out
}

fn inferred(sk: &Sketch) -> Vec<Constraint> {
    (sk.infer(Tolerances::default()).into_iter())
        .map(|i| i.constraint)
        .collect()
}

/// `sk` with `constraints` added and solved: it converges, and nothing in it
/// is redundant or conflicting.
fn with(sk: &Sketch, constraints: &[Constraint]) -> Sketch {
    let mut out = sk.clone();
    for c in constraints {
        out.add_constraint(c.clone());
    }
    assert!(out.solve().converged);
    let d = out.diagnose();
    assert!(d.redundant.is_empty() && d.conflicting.is_empty(), "{d:?}");
    out
}

/// A rectangle drawn by hand, its corners a little apart and its sides a
/// little off level and upright: its four corners are joined and its sides
/// set level and upright, and nothing else; solved, it is a rectangle that
/// can still move and change its width and height.
#[test]
fn a_rough_rectangle_is_made_one() {
    let mut sk = Sketch::new();
    let corners = [(0.0, 0.0), (40.0, 0.1), (40.1, 30.0), (0.05, 29.9)];
    for i in 0..4 {
        let ((ax, ay), (bx, by)) = (corners[i], corners[(i + 1) % 4]);
        let gap = 0.03 * i as f64;
        sk.add_line(ax + gap, ay, bx, by + gap);
    }
    let found = inferred(&sk);
    assert_eq!(
        kinds(&found),
        [
            "Coincident",
            "Coincident",
            "Coincident",
            "Coincident",
            "Horizontal",
            "Horizontal",
            "Vertical",
            "Vertical"
        ],
        "{found:?}"
    );
    let made = with(&sk, &found);
    assert_eq!(made.dof(), 4, "where it is, and its width and height");
    let (start, end) = (
        made.point_coords(PointRef::LineStart(0)),
        made.point_coords(PointRef::LineEnd(0)),
    );
    assert!((start.y - end.y).abs() < 1e-9);
}

/// A circle nearly touching a line, a smaller one nearly about the same
/// centre, and a point near the middle of the line: a tangency, one centre,
/// and the middle (not merely on the line).
#[test]
fn touching_centred_and_halfway() {
    let mut sk = Sketch::new();
    let line = sk.add_line(-20.0, 0.0, 20.0, 0.02);
    let big = sk.add_circle(0.3, 10.05, 10.0);
    let small = sk.add_circle(0.32, 10.04, 4.0);
    let p = sk.add_point(0.02, 0.05);
    let found = inferred(&sk);
    let said = |c: &str| found.iter().any(|f| format!("{f:?}") == c);
    assert!(
        said(&format!("{:?}", Constraint::Tangent { circle: big, line })),
        "{found:?}"
    );
    assert!(
        said(&format!("{:?}", Constraint::Concentric(big, small))),
        "{found:?}"
    );
    assert!(
        said(&format!(
            "{:?}",
            Constraint::Midpoint {
                point: PointRef::Point(p),
                line
            }
        )),
        "{found:?}"
    );
    assert!(
        !found
            .iter()
            .any(|f| matches!(f, Constraint::PointOnLine { .. })),
        "{found:?}"
    );
    with(&sk, &found);
}

/// What is not nearly so is not offered: a triangle of no special angles, and
/// two lines whose ends are a little more than the tolerance apart.
#[test]
fn what_is_not_nearly_so_is_not_offered() {
    let mut sk = Sketch::new();
    sk.add_line(0.0, 0.0, 30.0, 7.0);
    sk.add_line(30.0, 7.0, 11.0, 25.0);
    sk.add_line(11.0, 25.0, 0.0, 0.0);
    let found = inferred(&sk);
    assert_eq!(
        kinds(&found),
        ["Coincident", "Coincident", "Coincident"],
        "{found:?}"
    );

    let mut apart = Sketch::new();
    let a = apart.add_line(0.0, 0.0, 10.0, 3.0);
    // The shorter is 6.66 long: 1% of it is 0.067, and 0.12 apart is too far;
    // 2% is 0.133, near enough, 0.12 of it close to the edge.
    let b = apart.add_line(10.12, 3.0, 13.0, 9.0);
    let found = inferred(&apart);
    assert!(found.is_empty(), "{found:?}");
    let looser = Tolerances {
        length: 0.02,
        ..Tolerances::default()
    };
    let found = apart.infer(looser);
    let joined = Constraint::Coincident(PointRef::LineEnd(a), PointRef::LineStart(b));
    assert_eq!(found.len(), 1);
    assert_eq!(format!("{:?}", found[0].constraint), format!("{joined:?}"));
    assert!(
        (found[0].confidence - (1.0 - 0.12 / (0.02 * 6.66))).abs() < 1e-3,
        "{}",
        found[0].confidence
    );
}

/// What the drawing has exactly is offered with all confidence, and what
/// constraints already say is not offered again.
#[test]
fn what_is_said_already_is_not_offered() {
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 10.0, 0.0);
    let found = sk.infer(Tolerances::default());
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].confidence, 1.0);
    sk.add_constraint(Constraint::Horizontal(line));
    assert!(inferred(&sk).is_empty());
}

/// Two ellipses nearly about one centre are concentric (an ellipse reaches
/// as far as its major axis, for the size of the drawing).
#[test]
fn ellipses_nearly_about_one_centre() {
    let mut sk = Sketch::new();
    let a = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 2.0);
    let b = sk.add_ellipse((0.01, 0.0), (3.0, 1.0), 1.0);
    let found = inferred(&sk);
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(
        format!("{:?}", found[0]),
        format!("{:?}", Constraint::Concentric(a, b))
    );
}
