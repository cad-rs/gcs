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

/// A point the sketch puts at the end of a line is of the line's size, as
/// the end is, not the drawing's: two short lines 3 apart, each with a point
/// held at its start, in a drawing 1000 long (whose hundredth is 10) are not
/// nearly in one place (they were), only at one height. (The lines are
/// drawn parallel.)
#[test]
fn a_point_is_of_the_size_of_what_it_is_held_to() {
    let mut sk = Sketch::new();
    sk.add_line(0.0, 500.0, 600.0, 1300.0);
    for x in [0.0, 3.0] {
        let point = sk.add_point(x, 0.0);
        let line = sk.add_line(x, 0.0, x + 1.0, 2.0);
        sk.add_constraint(Constraint::coincident(
            PointRef::Point(point),
            PointRef::LineStart(line),
        ));
    }
    let found = inferred(&sk);
    let points = (PointRef::Point(1), PointRef::Point(3));
    let want = [
        Constraint::Parallel(2, 4),
        Constraint::HorizontalPoints(points.0, points.1),
    ];
    assert_eq!(format!("{found:?}"), format!("{want:?}"));
}

/// Two ellipses nearly about one centre are concentric (an ellipse reaches
/// as far as its major axis, for the size of the drawing); the first, its
/// axis drawn level, is level.
#[test]
fn ellipses_nearly_about_one_centre() {
    let mut sk = Sketch::new();
    let a = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 2.0);
    let b = sk.add_ellipse((0.01, 0.0), (3.0, 1.0), 1.0);
    let found = inferred(&sk);
    let want = [
        Constraint::HorizontalPoints(PointRef::Center(a), PointRef::MajorEnd(a)),
        Constraint::Concentric(a, b),
    ];
    assert_eq!(format!("{found:?}"), format!("{want:?}"));
}

/// The axis of an ellipse, a hyperbola or a parabola nearly level or upright
/// is, as a line's; a point nearly at a focus is there.
#[test]
fn the_axes_and_foci_of_conics() {
    let mut sk = Sketch::new();
    // Turned by thirty degrees: its focus four along from its centre.
    let e = sk.add_ellipse((0.0, 0.0), (4.33, 2.5), 3.0);
    let upright = sk.add_ellipse((30.0, 13.0), (30.002, 18.0), 3.0);
    let h = sk.add_hyperbola_arc((10.0, 7.0), (13.0, 7.03), 4.0, -1.0, 1.0);
    let p = sk.add_parabola_arc((20.0, -5.0), (20.01, -4.0), -1.0, 1.0);
    let focus = sk.add_point(3.47, 2.01);
    let found = inferred(&sk);
    let want = [
        Constraint::Coincident(PointRef::Focus(e), PointRef::Point(focus)),
        Constraint::VerticalPoints(PointRef::Center(upright), PointRef::MajorEnd(upright)),
        Constraint::HorizontalPoints(PointRef::Center(h), PointRef::MajorEnd(h)),
        Constraint::VerticalPoints(PointRef::Vertex(p), PointRef::Focus(p)),
    ];
    assert_eq!(kinds(&found), kinds(&want), "{found:?}");
    for c in &want {
        let same = format!("{c:?}");
        assert!(
            found.iter().any(|f| format!("{f:?}") == same),
            "{c:?} in {found:?}"
        );
    }
    with(&sk, &found);
}

mod space {
    //! The same of a 3D sketch (`SpaceSketch::infer`).

    use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
    use gcs::{ConstraintStatus, Tolerances, Verdict};
    use glam::{DQuat, DVec3};

    /// A box of `size` at `at` turned by `turn`, its twelve edges lines: the
    /// sketch drawn exactly, and which of its constraints are relations (the
    /// corners joined; the edges along the axes, or, turned, those of a
    /// direction parallel and the directions square). Its dimensions: a corner
    /// held, an edge of each direction long.
    fn frame(size: [f64; 3], at: DVec3, turn: DQuat) -> (SpaceSketch, Vec<usize>) {
        let mut sk = SpaceSketch::new();
        let corner = |i: usize, j: usize, k: usize| {
            at + turn * DVec3::new(i as f64 * size[0], j as f64 * size[1], k as f64 * size[2])
        };
        // Per direction, its four edges, each from the corner with 0 in it.
        let mut edges: Vec<Vec<(usize, [usize; 3])>> = vec![Vec::new(); 3];
        for (d, edges) in edges.iter_mut().enumerate() {
            for u in 0..2 {
                for v in 0..2 {
                    let mut from = [0; 3];
                    let others: Vec<usize> = (0..3).filter(|&k| k != d).collect();
                    from[others[0]] = u;
                    from[others[1]] = v;
                    let mut to = from;
                    to[d] = 1;
                    let (a, b) = (
                        corner(from[0], from[1], from[2]),
                        corner(to[0], to[1], to[2]),
                    );
                    let line = sk.add_line(a.x, a.y, a.z, b.x, b.y, b.z);
                    edges.push((line, from));
                }
            }
        }
        let mut relations = Vec::new();
        // The ends that meet at each corner, joined to the first there.
        let mut at_corner: Vec<Vec<SpacePointRef>> = vec![Vec::new(); 8];
        for (d, edges) in edges.iter().enumerate() {
            for &(line, from) in edges {
                let mut to = from;
                to[d] = 1;
                let index = |c: [usize; 3]| c[0] + 2 * c[1] + 4 * c[2];
                at_corner[index(from)].push(SpacePointRef::LineStart(line));
                at_corner[index(to)].push(SpacePointRef::LineEnd(line));
            }
        }
        for ends in &at_corner {
            for &e in &ends[1..] {
                relations.push(sk.add_constraint(SpaceConstraint::coincident(ends[0], e)));
            }
        }
        let axial = turn == DQuat::IDENTITY;
        for (d, edges) in edges.iter().enumerate() {
            if axial {
                let a = DVec3::AXES[d];
                for &(line, _) in edges {
                    relations.push(sk.add_constraint(SpaceConstraint::LineParallelToDir {
                        line,
                        dx: a.x,
                        dy: a.y,
                        dz: a.z,
                    }));
                }
            } else {
                for &(line, _) in &edges[1..] {
                    let parallel = SpaceConstraint::LineParallelLine(edges[0].0, line);
                    relations.push(sk.add_constraint(parallel));
                }
            }
        }
        if !axial {
            for (d, e) in [(0, 1), (0, 2), (1, 2)] {
                let square = SpaceConstraint::LinePerpendicularLine(edges[d][0].0, edges[e][0].0);
                relations.push(sk.add_constraint(square));
            }
        }
        let first = edges[0][0].0;
        sk.add_constraint(SpaceConstraint::fix_point(
            SpacePointRef::LineStart(first),
            at.x,
            at.y,
            at.z,
        ));
        for (d, edges) in edges.iter().enumerate() {
            sk.add_constraint(SpaceConstraint::LineLength {
                line: edges[0].0,
                length: size[d],
            });
        }
        (sk, relations)
    }

    /// What inference makes of the boxes, their relations taken out and their
    /// drawing roughened by `noise` of each edge's length: the relations
    /// taken and given back (implied by what is inferred, once solved), the
    /// relations offered and holding in the design, the cases that solve,
    /// and what is inferred that could go alone once solved.
    fn boxes(noise: f64) -> [usize; 6] {
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        let turns = [
            DQuat::IDENTITY,
            DQuat::from_scaled_axis(DVec3::new(0.3, 0.5, 0.7)),
            DQuat::from_scaled_axis(DVec3::new(-0.9, 0.2, 0.4)),
        ];
        let sizes = [[1.0, 2.0, 3.0], [5.0, 1.0, 0.5], [10.0, 10.0, 10.0]];
        // (In a debug build, the cube alone: the nine take half a minute there.
        // Of one length all round, it is where a relation can depend on the
        // rest and on nothing once it is gone.)
        let sizes = if cfg!(debug_assertions) {
            &sizes[2..]
        } else {
            &sizes[..]
        };
        let mut m = [0usize; 6];
        for (s, size) in sizes.iter().enumerate() {
            for turn in turns {
                let at = DVec3::new(s as f64, -2.0 * s as f64, 0.5);
                let (design, relations) = frame(*size, at, turn);
                let mut rough = design.clone();
                for &c in &relations {
                    rough.remove_constraint(c);
                }
                for e in 0..rough.entities.len() {
                    let start = rough.entities[e].param_start;
                    let p = &rough.params[start..start + 6];
                    let length = DVec3::new(p[3] - p[0], p[4] - p[1], p[5] - p[2]).length();
                    for k in 0..6 {
                        rough.params[start + k] += noise * length * next();
                    }
                }
                let inferred = rough.infer(Tolerances::default());
                if std::env::var_os("SHOWSETTLE").is_some() {
                    eprintln!("CASE s{s} {turn:?} noise {noise}");
                }
                let mut with = rough.clone();
                for i in &inferred {
                    with.add_constraint(i.constraint.clone());
                }
                m[4] += usize::from(with.solve().converged);
                // What could go, the box held as fast without it: of a relation
                // of two equations one row may be implied and the other not,
                // and where the box is special (a cube) one may depend on the
                // rest there only.
                let status = with.status();
                let own = rough.constraints.len();
                let going = |c: &ConstraintStatus| {
                    use ConstraintStatus::*;
                    matches!(c, Redundant | PartiallyRedundant | Conflicting)
                };
                for (k, _) in
                    (status.constraints[own..].iter().enumerate()).filter(|(_, c)| going(c))
                {
                    let mut without = rough.clone();
                    for (j, i) in inferred.iter().enumerate() {
                        if j != k {
                            without.add_constraint(i.constraint.clone());
                        }
                    }
                    let held = without.solve().converged && without.dof() <= status.dof;
                    m[5] += usize::from(held);
                }
                for &c in &relations {
                    let r = &design.constraints[c];
                    m[0] += 1;
                    let back = with.what_if().would_add(r).verdict == Verdict::Redundant;
                    m[1] += usize::from(back);
                }
                for i in &inferred {
                    let mut at = design.clone();
                    at.add_constraint(i.constraint.clone());
                    let r = at.solve();
                    m[2] += 1;
                    m[3] += usize::from(r.converged && r.iterations == 0);
                }
            }
        }
        m
    }

    /// Boxes drawn exactly or a little off, their corners and directions
    /// taken out: inference gives back what was taken, offers what holds in
    /// the design, and the boxes solve with it, nothing repeated.
    #[test]
    fn a_rough_box_is_made_one() {
        for noise in [0.0, 0.001] {
            let [taken, back, offered, holding, solved, repeating] = boxes(noise);
            let cases = if cfg!(debug_assertions) { 3 } else { 9 };
            eprintln!(
                "space inference at {noise}: {back}/{taken} given back, \
                 {holding}/{offered} offered hold, {solved}/{cases} solve, {repeating} repeating"
            );
            assert_eq!(back, taken, "{noise}");
            assert_eq!(holding, offered, "{noise}");
            assert_eq!((solved, repeating), (cases, 0), "{noise}");
        }
    }

    /// A table drawn roughly on a held floor: its legs' feet on the floor,
    /// its legs upright, its top's corners on the legs' tops and its top's
    /// sides level: so it is made, and it solves with what is inferred.
    #[test]
    fn a_rough_table_stands_on_its_floor() {
        let mut sk = SpaceSketch::new();
        let floor = sk.add_plane(0.0, 0.0, 1.0, 0.0);
        sk.fix_entity(floor);
        let at = [[0.0, 0.0], [4.0, 0.03], [4.02, 2.0], [-0.01, 2.01]];
        let wobble = [
            [0.01, -0.02, 0.01],
            [-0.02, 0.01, 0.02],
            [0.02, 0.0, -0.01],
            [0.0, 0.02, 0.02],
        ];
        let legs: Vec<usize> = (0..4)
            .map(|k| {
                let [x, y] = at[k];
                let [a, b, c] = wobble[k];
                sk.add_line(x, y, c, x + a, y + b, 3.0 + c)
            })
            .collect();
        // Each side of the top from a leg's top to a little off the next's.
        let tops: Vec<[f64; 3]> = (0..4)
            .map(|k| {
                let ([x, y], [a, b, c]) = (at[k], wobble[k]);
                [x + a, y + b, 3.0 + c]
            })
            .collect();
        let top: Vec<usize> = (0..4)
            .map(|k| {
                let (from, to) = (tops[k], tops[(k + 1) % 4]);
                let (x, y, z) = (to[0] + 0.004, to[1] - 0.003, to[2] + 0.002);
                sk.add_line(from[0], from[1], from[2], x, y, z)
            })
            .collect();
        let found = sk.infer(Tolerances::default());
        let kinds = |name: &str| {
            (found.iter())
                .filter(|i| format!("{:?}", i.constraint).starts_with(name))
                .count()
        };
        assert_eq!(kinds("PointOnPlane"), 4, "{found:?}");
        assert_eq!(kinds("Coincident"), 8, "{found:?}");
        let mut with = sk.clone();
        for i in &found {
            with.add_constraint(i.constraint.clone());
        }
        assert!(with.solve().converged);
        for &leg in &legs {
            let (x1, y1, z1, x2, y2, _) = with.line_endpoints(leg).unwrap();
            assert!(z1.abs() < 1e-9, "a foot on the floor");
            assert!((x2 - x1).abs() < 1e-9 && (y2 - y1).abs() < 1e-9, "upright");
        }
        for &side in &top {
            let (_, _, z1, _, _, z2) = with.line_endpoints(side).unwrap();
            assert!((z2 - z1).abs() < 1e-9, "the top level");
        }
    }

    /// What is not nearly so is not offered: a line and a plane ten degrees
    /// off their axes, two lines far apart for their size, a point well off
    /// the plane.
    #[test]
    fn what_is_not_nearly_so_in_space_is_not_offered() {
        let mut sk = SpaceSketch::new();
        let turned = 10f64.to_radians();
        sk.add_line(0.0, 0.0, 0.0, 5.0 * turned.cos(), 5.0 * turned.sin(), 0.7);
        sk.add_line(5.2, 1.3, 0.9, 7.0, 3.0, 2.5);
        sk.add_plane(0.0, turned.sin(), turned.cos(), -1.0);
        sk.add_point(3.0, 3.0, 0.5);
        let found = sk.infer(Tolerances::default());
        assert_eq!(found.len(), 0, "{found:?}");
    }

    /// A point the sketch puts at the end of a line is of the line's size,
    /// not the drawing's (as of a 2D sketch): of a row of 150 short lines
    /// along x, 3 apart, each with a point held at its start, no two points
    /// are nearly in one place.
    #[test]
    fn a_point_in_space_is_of_the_size_of_what_it_is_held_to() {
        let mut sk = SpaceSketch::new();
        for i in 0..150 {
            let x = 3.0 * i as f64;
            let point = sk.add_point(x, 0.0, 0.0);
            let line = sk.add_line(x, 0.0, 0.0, x + 2.0, 0.0, 0.0);
            sk.add_constraint(SpaceConstraint::Coincident(
                SpacePointRef::Point(point),
                SpacePointRef::LineStart(line),
            ));
        }
        let found = sk.infer(Tolerances::default());
        let joined = |i: &gcs::Inference<SpaceConstraint>| {
            matches!(i.constraint, SpaceConstraint::Coincident(..))
        };
        assert!(!found.iter().any(joined), "{found:?}");
        assert!(!found.is_empty());
    }
}
