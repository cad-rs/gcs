//! Properties of every solve (P8.4), on systems drawn at random: what a solve
//! that converges leaves meets the constraints, a solved system solved again
//! stays where it is, the same solve twice comes out the same to the last bit,
//! a constraint the diagnosis calls redundant can go without the solution
//! moving, and what is degenerate (points on each other, lines of no length)
//! is reported, never a panic.
//!
//! The systems are small, of a few entities and a few constraints of the
//! common kinds, so that a failure shrinks to something that can be read.

use gcs::constraint::Constraint;
use gcs::entity::{EntityId, PointRef};
use gcs::rigid3d::{Constraint as Mate, ConstraintSolver, ConstraintSystem};
use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
use gcs::{ConstraintState, Sketch, SolveOptions, SolveResult, SolveStatus};
use glam::{DQuat, DVec3};
use proptest::prelude::*;
use proptest::test_runner::{FileFailurePersistence, RngSeed};

/// `cases` cases, the same on every run (so that a gate does not pass one day
/// and fail the next). `GCS_PROPTEST_SEED=<number>` explores others, twenty
/// times as many. A failure is shrunk, shown, and stored in
/// `tests/properties.proptest-regressions`, which every run replays first:
/// commit it with the fix, and the case found exploring stays a test.
fn config(cases: u32) -> ProptestConfig {
    let explore: Option<u64> = std::env::var("GCS_PROPTEST_SEED")
        .ok()
        .and_then(|s| s.parse().ok());
    ProptestConfig {
        cases: if explore.is_some() { 20 * cases } else { cases },
        rng_seed: RngSeed::Fixed(explore.unwrap_or(0x6C5_2026)),
        failure_persistence: Some(Box::new(FileFailurePersistence::WithSource(
            "proptest-regressions",
        ))),
        ..ProptestConfig::default()
    }
}

// ── 2D ───────────────────────────────────────────────────────────────────────

/// An entity to draw.
#[derive(Debug, Clone)]
enum Item {
    Point(f64, f64),
    Line(f64, f64, f64, f64),
    Circle(f64, f64, f64),
}

/// A constraint to put on what was drawn: the numbers pick among the points,
/// lines or circles there are (modulo how many).
#[derive(Debug, Clone)]
enum Rule {
    Fix(usize),
    Coincident(usize, usize),
    Distance(usize, usize, f64),
    Horizontal(usize),
    Vertical(usize),
    Length(usize, f64),
    Parallel(usize, usize),
    Perpendicular(usize, usize),
    Radius(usize, f64),
    OnCircle(usize, usize),
    OnLine(usize, usize),
    Tangent(usize, usize),
}

fn item(coordinate: impl Strategy<Value = f64> + Clone) -> impl Strategy<Value = Item> {
    let c = coordinate;
    prop_oneof![
        (c.clone(), c.clone()).prop_map(|(x, y)| Item::Point(x, y)),
        (c.clone(), c.clone(), c.clone(), c.clone())
            .prop_map(|(a, b, x, y)| Item::Line(a, b, x, y)),
        (c.clone(), c, 0.5..5.0).prop_map(|(x, y, r)| Item::Circle(x, y, r)),
    ]
}

fn rule() -> impl Strategy<Value = Rule> {
    let i = 0..8usize;
    let size = 0.5..8.0f64;
    prop_oneof![
        i.clone().prop_map(Rule::Fix),
        (i.clone(), i.clone()).prop_map(|(a, b)| Rule::Coincident(a, b)),
        (i.clone(), i.clone(), size.clone()).prop_map(|(a, b, d)| Rule::Distance(a, b, d)),
        i.clone().prop_map(Rule::Horizontal),
        i.clone().prop_map(Rule::Vertical),
        (i.clone(), size.clone()).prop_map(|(a, d)| Rule::Length(a, d)),
        (i.clone(), i.clone()).prop_map(|(a, b)| Rule::Parallel(a, b)),
        (i.clone(), i.clone()).prop_map(|(a, b)| Rule::Perpendicular(a, b)),
        (i.clone(), size).prop_map(|(a, r)| Rule::Radius(a, r)),
        (i.clone(), i.clone()).prop_map(|(a, b)| Rule::OnCircle(a, b)),
        (i.clone(), i.clone()).prop_map(|(a, b)| Rule::OnLine(a, b)),
        (i.clone(), i).prop_map(|(a, b)| Rule::Tangent(a, b)),
    ]
}

/// The sketch of `items` with what of `rules` can be put on it.
fn sketch(items: &[Item], rules: &[Rule]) -> Sketch {
    let mut sk = Sketch::new();
    let (mut points, mut lines, mut circles): (Vec<PointRef>, Vec<EntityId>, Vec<EntityId>) =
        Default::default();
    for item in items {
        match *item {
            Item::Point(x, y) => points.push(PointRef::Point(sk.add_point(x, y))),
            Item::Line(a, b, x, y) => {
                let line = sk.add_line(a, b, x, y);
                points.extend([PointRef::LineStart(line), PointRef::LineEnd(line)]);
                lines.push(line);
            }
            Item::Circle(x, y, r) => {
                let circle = sk.add_circle(x, y, r);
                points.push(PointRef::Center(circle));
                circles.push(circle);
            }
        }
    }
    let pick = |list: &[usize], k: usize| (!list.is_empty()).then(|| list[k % list.len()]);
    let point = |k: usize| (!points.is_empty()).then(|| points[k % points.len()]);
    for rule in rules {
        let c = match *rule {
            Rule::Fix(a) => point(a).map(|p| {
                let at = sk.point_coords(p);
                Constraint::fix_point(p, at.x, at.y)
            }),
            Rule::Coincident(a, b) => point(a)
                .zip(point(b))
                .filter(|(p, q)| p != q)
                .map(|(p, q)| Constraint::Coincident(p, q)),
            Rule::Distance(a, b, d) => point(a)
                .zip(point(b))
                .filter(|(p, q)| p != q)
                .map(|(p, q)| Constraint::point_distance(p, q, d)),
            Rule::Horizontal(a) => pick(&lines, a).map(Constraint::Horizontal),
            Rule::Vertical(a) => pick(&lines, a).map(Constraint::Vertical),
            Rule::Length(a, d) => {
                pick(&lines, a).map(|line| Constraint::LineLength { line, length: d })
            }
            Rule::Parallel(a, b) => pick(&lines, a)
                .zip(pick(&lines, b))
                .filter(|(l, m)| l != m)
                .map(|(l, m)| Constraint::Parallel(l, m)),
            Rule::Perpendicular(a, b) => pick(&lines, a)
                .zip(pick(&lines, b))
                .filter(|(l, m)| l != m)
                .map(|(l, m)| Constraint::Perpendicular(l, m)),
            Rule::Radius(a, r) => {
                pick(&circles, a).map(|circle| Constraint::Radius { circle, radius: r })
            }
            Rule::OnCircle(a, b) => point(a)
                .zip(pick(&circles, b))
                .filter(|(p, circle)| *p != PointRef::Center(*circle))
                .map(|(point, circle)| Constraint::PointOnCircle { point, circle }),
            Rule::OnLine(a, b) => point(a)
                .zip(pick(&lines, b))
                .filter(|(p, line)| p.entity() != *line)
                .map(|(point, line)| Constraint::PointOnLine { point, line }),
            Rule::Tangent(a, b) => pick(&circles, a)
                .zip(pick(&lines, b))
                .map(|(circle, line)| Constraint::Tangent { circle, line }),
        };
        if let Some(c) = c {
            sk.add_constraint(c);
        }
    }
    sk
}

fn bits(v: &[f64]) -> Vec<u64> {
    v.iter().map(|x| x.to_bits()).collect()
}

/// Whether the residual of `result` is within the tolerance, of a solve that
/// converged: unless it did as far as the numbers allow, which is its own
/// status, or came out on another branch, which says so in place of that.
fn within(result: &SolveResult) -> bool {
    matches!(
        result.status,
        SolveStatus::ConvergedToPrecision | SolveStatus::BranchFlip
    ) || result.residual < SolveOptions::default().tolerance
}

/// How large the geometry is: what "nothing moved" is measured against.
fn size(params: &[f64]) -> f64 {
    params.iter().fold(1.0_f64, |m, v| m.max(v.abs()))
}

fn sketches() -> impl Strategy<Value = Sketch> {
    let items = prop::collection::vec(item(-10.0..10.0f64), 1..6);
    let rules = prop::collection::vec(rule(), 0..9);
    (items, rules).prop_map(|(items, rules)| sketch(&items, &rules))
}

/// Coordinates that are often the same: points on each other, lines of no
/// length, circles through their own centres.
fn degenerate_sketches() -> impl Strategy<Value = Sketch> {
    let c = prop_oneof![Just(0.0), Just(1.0), Just(-1.0), Just(1.0e-9), Just(1.0e6)];
    let items = prop::collection::vec(item(c), 1..6);
    let rules = prop::collection::vec(rule(), 0..9);
    (items, rules).prop_map(|(items, rules)| sketch(&items, &rules))
}

proptest! {
    #![proptest_config(config(96))]

    /// What converges meets every dimension, and stays where it is when solved
    /// again; the same solve twice is the same.
    #[test]
    fn a_two_d_solve_that_converges_is_a_solution(sk in sketches()) {
        let mut once = sk.clone();
        let result = once.solve();
        let mut twice = sk.clone();
        let again = twice.solve();
        prop_assert_eq!(bits(&once.params_snapshot()), bits(&twice.params_snapshot()));
        prop_assert_eq!((result.status, result.iterations), (again.status, again.iterations));
        if !result.converged {
            return Ok(());
        }
        prop_assert!(within(&result), "{result:?}");
        let scale = size(&once.params_snapshot());
        for (i, c) in once.constraints().iter().enumerate() {
            if let (Some(want), Some(is)) = (c.value(), once.measure(i)) {
                prop_assert!((want - is).abs() <= 1.0e-6 * scale, "{c:?}: {is}");
            }
        }
        let before = once.params_snapshot();
        let still = once.solve();
        prop_assert!(still.converged, "{still:?}");
        let moved = before.iter().zip(once.params_snapshot()).map(|(a, b)| (a - b).abs());
        prop_assert!(moved.fold(0.0, f64::max) <= 1.0e-9 * scale);
    }

    /// A constraint the status calls redundant can go: the sketch stays solved
    /// where it is, with as many freedoms. (The diagnosis names a constraint
    /// one of whose equations repeats others; the status, one that can go.)
    #[test]
    fn a_redundant_constraint_can_go(sk in sketches()) {
        let mut sk = sk;
        if !sk.solve().converged {
            return Ok(());
        }
        let d = sk.diagnose();
        let redundant = sk.status().constraints_in(gcs::ConstraintStatus::Redundant);
        let Some(&spare) = redundant.first() else {
            return Ok(());
        };
        let before = sk.params_snapshot();
        sk.set_constraint_enabled(spare, false);
        prop_assert_eq!(sk.constraint_state(spare), ConstraintState::Suppressed);
        let result = sk.solve();
        prop_assert!(result.converged, "{result:?}");
        let scale = size(&before);
        let moved = before.iter().zip(sk.params_snapshot()).map(|(a, b)| (a - b).abs());
        prop_assert!(moved.fold(0.0, f64::max) <= 1.0e-9 * scale);
        prop_assert_eq!(sk.diagnose().dof, d.dof);
    }

    /// Degenerate geometry is solved or reported, never a panic; the reports
    /// are made of it as of any other.
    #[test]
    fn degenerate_geometry_is_reported(sk in degenerate_sketches()) {
        let mut sk = sk;
        let start = sk.params_snapshot();
        let _ = (sk.diagnose(), sk.status(), sk.freedoms(), sk.validate());
        let result = sk.solve();
        // The status says whether it converged.
        let solved = matches!(result.status, SolveStatus::Converged | SolveStatus::ConvergedToPrecision | SolveStatus::BranchFlip);
        prop_assert_eq!(result.converged, solved, "{:?}", result);
        if result.converged {
            prop_assert!(within(&result), "{result:?}");
        }
        prop_assert_eq!(sk.params_snapshot().len(), start.len());
        let _ = (sk.diagnose(), sk.conflicts());
    }
}

// ── 3D ───────────────────────────────────────────────────────────────────────

/// A 3D sketch: points, lines, a sphere and a held plane, with constraints
/// picked by number among them.
fn space_sketch(
    points: &[[f64; 3]],
    lines: &[[f64; 6]],
    picks: &[(u8, usize, usize, f64)],
) -> SpaceSketch {
    let mut s = SpaceSketch::new();
    let plane = s.add_plane(0.0, 0.0, 1.0, 0.0);
    s.fix_entity(plane);
    let sphere = s.add_sphere(0.0, 0.0, 0.0, 3.0);
    let mut at: Vec<SpacePointRef> = points
        .iter()
        .map(|&[x, y, z]| SpacePointRef::Point(s.add_point(x, y, z)))
        .collect();
    let mut ls = Vec::new();
    for &[a, b, c, x, y, z] in lines {
        let line = s.add_line(a, b, c, x, y, z);
        at.extend([SpacePointRef::LineStart(line), SpacePointRef::LineEnd(line)]);
        ls.push(line);
    }
    for &(kind, a, b, d) in picks {
        let p = at[a % at.len()];
        let q = at[b % at.len()];
        let line = |k: usize| (!ls.is_empty()).then(|| ls[k % ls.len()]);
        let c = match kind % 6 {
            0 => {
                let (x, y, z) = s.point_position(p).unwrap();
                Some(SpaceConstraint::fix_point(p, x, y, z))
            }
            1 => (p != q).then(|| SpaceConstraint::point_distance(p, q, d)),
            2 => Some(SpaceConstraint::PointOnPlane { point: p, plane }),
            3 => Some(SpaceConstraint::PointOnSphere { point: p, sphere }),
            4 => line(a).map(|line| SpaceConstraint::LineLength { line, length: d }),
            _ => line(a)
                .zip(line(b))
                .filter(|(l, m)| l != m)
                .map(|(l, m)| SpaceConstraint::LineParallelLine(l, m)),
        };
        if let Some(c) = c {
            s.add_constraint(c);
        }
    }
    s
}

fn space_sketches() -> impl Strategy<Value = SpaceSketch> {
    let c = -5.0..5.0f64;
    let points = prop::collection::vec([c.clone(), c.clone(), c.clone()], 1..4);
    let lines = prop::collection::vec(
        [c.clone(), c.clone(), c.clone(), c.clone(), c.clone(), c],
        0..3,
    );
    let picks = prop::collection::vec((any::<u8>(), 0..10usize, 0..10usize, 0.5..6.0f64), 0..7);
    (points, lines, picks).prop_map(|(p, l, k)| space_sketch(&p, &l, &k))
}

proptest! {
    #![proptest_config(config(64))]

    /// What converges is a solution and stays where it is; the same solve twice
    /// is the same.
    #[test]
    fn a_three_d_solve_that_converges_is_a_solution(s in space_sketches()) {
        let mut once = s.clone();
        let result = once.solve();
        let mut twice = s;
        let again = twice.solve();
        prop_assert_eq!(bits(&once.params_snapshot()), bits(&twice.params_snapshot()));
        prop_assert_eq!((result.status, result.iterations), (again.status, again.iterations));
        if !result.converged {
            return Ok(());
        }
        prop_assert!(within(&result), "{result:?}");
        let scale = size(&once.params_snapshot());
        for i in 0..once.constraints.len() {
            if let (Some(want), Some(is)) = (once.constraint_value(i), once.measure(i)) {
                prop_assert!((want - is).abs() <= 1.0e-6 * scale, "{:?}: {is}", once.constraints[i]);
            }
        }
        let before = once.params_snapshot();
        prop_assert!(once.solve().converged);
        let moved = before.iter().zip(once.params_snapshot()).map(|(a, b)| (a - b).abs());
        prop_assert!(moved.fold(0.0, f64::max) <= 1.0e-9 * scale);
    }
}

// ── Assemblies ───────────────────────────────────────────────────────────────

/// A grounded chain of bodies, each held to the one before by a distance or a
/// coincidence between points of them, started from poses drawn at random.
fn assembly(links: &[(bool, [f64; 3], [f64; 3], f64)]) -> ConstraintSystem {
    let mut system = ConstraintSystem::with_components(links.len() + 1);
    system.add_constraint(Mate::fixed_with_orientation(
        0,
        0,
        DVec3::ZERO,
        DQuat::IDENTITY,
    ));
    for (k, &(coincident, a, b, d)) in links.iter().enumerate() {
        let (a, b) = (DVec3::from(a), DVec3::from(b));
        let id = k + 1;
        system.add_constraint(if coincident {
            Mate::coincident(id, k, a, k + 1, b)
        } else {
            Mate::distance(id, k, a, k + 1, b, d)
        });
    }
    system
}

proptest! {
    #![proptest_config(config(48))]

    /// What succeeds is within the tolerance, and the same solve twice is the
    /// same.
    #[test]
    fn an_assembly_solve_that_succeeds_is_a_solution(
        links in prop::collection::vec(
            (any::<bool>(), [-2.0..2.0f64, -2.0..2.0, -2.0..2.0], [-2.0..2.0f64, -2.0..2.0, -2.0..2.0], 0.5..4.0f64),
            1..5,
        ),
        start in prop::collection::vec([-3.0..3.0f64, -3.0..3.0, -3.0..3.0], 6),
    ) {
        let system = assembly(&links);
        let n = system.num_components;
        let positions: Vec<DVec3> = (0..n).map(|k| if k == 0 { DVec3::ZERO } else { DVec3::from(start[k % start.len()]) }).collect();
        let rotations = vec![DQuat::IDENTITY; n];
        let solver = ConstraintSolver::new();
        let one = solver.solve_from(&system, positions.clone(), rotations.clone());
        let two = solver.solve_from(&system, positions, rotations);
        let poses = |r: &gcs::rigid3d::PoseSolveResult| {
            let each = r.positions.iter().zip(&r.rotations);
            let flat: Vec<f64> = each.flat_map(|(p, q)| p.to_array().into_iter().chain(q.to_array())).collect();
            bits(&flat)
        };
        prop_assert_eq!(poses(&one), poses(&two));
        prop_assert_eq!((one.status, one.iterations), (two.status, two.iterations));
        if one.status == SolveStatus::Converged {
            prop_assert!(one.residual < gcs::rigid3d::PoseSolveOptions::default().tolerance, "{}", one.residual);
        }
    }
}
