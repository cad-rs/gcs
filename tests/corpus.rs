//! The generated benchmark corpus (solver roadmap M5).
//!
//! Three pieces in one file:
//!
//! 1. **Generator** — a fixed-seed, fully deterministic corpus of 300+
//!    constraint systems across every constraint family: healthy
//!    (fully-constrained solvable), under-constrained, conflicting,
//!    redundant, degenerate-adjacent (exact tangency), and scale runs
//!    (multi-component sketches up to hundreds of parameters).
//!    Rebuilding is reproducible: same seed, same cases, every run.
//! 2. **Metrics gate** (`corpus_metrics_within_thresholds`, runs in CI) —
//!    every case is diagnosed and solved; exact red-lines on convergence
//!    rate, conflict recall/precision, redundant detection, and the M4
//!    no-hysteresis round trip; a JSON report lands in the target tmp
//!    dir.
//! 3. **Manifest** (`write_corpus_manifest`, `#[ignore]`) — regenerates
//!    `tests/corpus/manifest.json`; `corpus_manifest_matches_generated`
//!    fails if the generator drifts without the manifest being refreshed.
//!
//! This is the "修一个崩一个" guard: every solver change runs against the
//! whole corpus, not just the case that motivated it.

#[cfg(feature = "schema")]
#[path = "support/schema.rs"]
mod schema;

use gcs::constraint::Constraint;
use gcs::constraint::Constraint::*;
use gcs::entity::PointRef;
use gcs::sketch::Sketch;
use gcs::{By, EntityKind, EntityStatus, Expr, Measure, Motion2, SolveStatus};
use serde_json::json;

const CONTRACT_TOL: f64 = 1e-9;
const MIN_CORPUS_SIZE: usize = 300;

/// Per-family no-hysteresis round-trip tolerance. 1e-9 everywhere except
/// the exact-tangency family: at exact tangency the Jacobian is
/// first-order RANK-DEFICIENT (analytically, the Tangent row equals
/// DX-row + DY-row there, so the end-x direction is constrained only at
/// second order) — parameters recover to ~1e-4 (measured worst 1.5e-4
/// for the jittered-authoring cases at amp 0.05) while the tangency
/// system, not of the solver; every CAD solver with a tangency constraint
/// shares it, which is why CAD editors snap tangency instead of trusting
/// numerics alone.
fn round_trip_tol(family: &str) -> f64 {
    match family {
        "tangent" => 1.0e-3,
        _ => CONTRACT_TOL,
    }
}

// ── deterministic PRNG (xorshift64*) ────────────────────────────────────────

struct Lcg(u64);
impl Lcg {
    fn new(seed: u64) -> Self {
        Lcg(seed ^ 0x9E3779B97F4A7C15)
    }
    fn next_f64(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let x = self.0 ^ (self.0 >> 29);
        let x = x.wrapping_mul(0xBF58476D1CE4E5B9);
        (x >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next_f64()
    }
}

// ── corpus model ────────────────────────────────────────────────────────────

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Expect {
    /// Must converge; no conflicting rows; rigid (dof 0).
    Solve,
    /// Must converge; true DOF > 0; no conflicting rows.
    Under,
    /// Diagnosis must name a non-empty conflicting set before solving.
    Conflict,
    /// Must converge; a redundant (dependent, consistent) set is reported;
    /// no conflicting rows.
    Redundant,
    /// Solvable but FIRST-ORDER SINGULAR at the authored state (exact
    /// tangency: the Tangent row equals DX+DY there, so dof 1 is the
    /// correct diagnosis). Converges, no conflicts; the round trip runs
    /// at the relaxed per-family tolerance.
    Singular,
}

impl Expect {
    fn as_str(self) -> &'static str {
        match self {
            Expect::Solve => "solve",
            Expect::Singular => "singular",
            Expect::Under => "under",
            Expect::Conflict => "conflict",
            Expect::Redundant => "redundant",
        }
    }
}

struct Case {
    id: String,
    family: &'static str,
    expect: Expect,
    build: Build,
}

impl Case {
    fn metadata(&self) -> serde_json::Value {
        json!({
            "id": self.id,
            "family": self.family,
            "expect": self.expect.as_str(),
        })
    }
}

// ── shared builders ─────────────────────────────────────────────────────────

type Build = Box<dyn Fn() -> Sketch>;

/// Adds a case to `cases`: its id, its family, what is expected of it and how
/// it is drawn.
fn pusher(cases: &mut Vec<Case>) -> impl FnMut(String, &'static str, Expect, Build) + '_ {
    |id, family, expect, build| {
        cases.push(Case {
            id,
            family,
            expect,
            build,
        })
    }
}

/// One fully-constrained rectangle (18 params / 18 equations): fixed
/// corner point, chained coincidences, H/V pair, two driven lengths.
fn push_rectangle(sk: &mut Sketch, ox: f64, oy: f64, w: f64, h: f64, drift: &mut Lcg) {
    let origin = sk.add_point(ox, oy);
    let j = |d: &mut Lcg| d.range(-0.05, 0.05);
    let b = sk.add_line(ox, oy, ox + w + j(drift), oy + j(drift));
    let r = sk.add_line(ox + w, oy, ox + w, oy + h);
    let t = sk.add_line(ox + w, oy + h, ox, oy + h);
    let l = sk.add_line(ox, oy + h, ox, oy);
    sk.add_constraint(Fixed {
        point: PointRef::Point(origin),
        x: ox,
        y: oy,
    });
    sk.add_constraint(Coincident(PointRef::LineStart(b), PointRef::Point(origin)));
    for pair in [
        (PointRef::LineEnd(b), PointRef::LineStart(r)),
        (PointRef::LineEnd(r), PointRef::LineStart(t)),
        (PointRef::LineEnd(t), PointRef::LineStart(l)),
        (PointRef::LineEnd(l), PointRef::LineStart(b)),
    ] {
        sk.add_constraint(Coincident(pair.0, pair.1));
    }
    sk.add_constraint(Horizontal(b));
    sk.add_constraint(Horizontal(t));
    sk.add_constraint(Vertical(r));
    sk.add_constraint(Vertical(l));
    sk.add_constraint(LineLength { line: b, length: w });
    sk.add_constraint(LineLength { line: r, length: h });
}

/// The axis-aligned margin pattern (skeleton + corner hole + centered
/// bore).
fn push_margin(sk: &mut Sketch, len: f64, margin: f64, hole_d: f64, bore_d: f64) {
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
    sk.add_constraint(DistanceX {
        p1: PointRef::LineEnd(line),
        p2: PointRef::LineStart(line),
        distance: len,
    });
    let hole = sk.add_circle(len - margin, margin, hole_d / 2.0);
    sk.add_constraint(Radius {
        circle: hole,
        radius: hole_d / 2.0,
    });
    sk.add_constraint(DistanceX {
        p1: PointRef::LineEnd(line),
        p2: PointRef::Center(hole),
        distance: margin,
    });
    sk.add_constraint(DistanceY {
        p1: PointRef::Center(hole),
        p2: PointRef::Point(anchor),
        distance: margin,
    });
    let mid = sk.add_point(len * 0.5, 0.0);
    sk.add_constraint(Midpoint {
        point: PointRef::Point(mid),
        line,
    });
    let bore = sk.add_circle(len * 0.5, margin, bore_d / 2.0);
    sk.add_constraint(DistanceX {
        p1: PointRef::Point(mid),
        p2: PointRef::Center(bore),
        distance: 0.0,
    });
    sk.add_constraint(DistanceY {
        p1: PointRef::Center(bore),
        p2: PointRef::Point(anchor),
        distance: margin,
    });
    sk.add_constraint(Diameter {
        circle: bore,
        diameter: bore_d,
    });
}

// ── the generator ───────────────────────────────────────────────────────────

fn generate() -> Vec<Case> {
    let mut cases: Vec<Case> = Vec::new();

    // ── rect family: k independent rectangles (a multi-component scale
    //    run; k=30 is 540 params / 30 components), drift levels 0-2.
    for k in 1..=40usize {
        for drift in 0..3usize {
            let id = format!("rect-k{k}-d{drift}");
            cases.push(Case {
                id: id.clone(),
                family: "rect",
                expect: Expect::Solve,
                build: Box::new(move || {
                    let mut rng = Lcg::new(1000 + k as u64 * 10 + drift as u64);
                    let mut sk = Sketch::new();
                    for i in 0..k {
                        push_rectangle(
                            &mut sk,
                            (i % 5) as f64 * 20.0,
                            (i / 5) as f64 * 12.0,
                            6.0 + i as f64 * 0.25,
                            4.0,
                            &mut rng,
                        );
                    }
                    sk
                }),
            });
        }
    }

    // ── margin family: the mounting-plate pattern, parameter grid × drift.
    for len in [8.0, 10.0, 12.0, 16.0, 20.0] {
        for margin in [1.5, 2.0, 3.0] {
            for hole in [6.0, 8.0] {
                for drift in 0..3usize {
                    let id = format!("margin-l{len}-m{margin}-h{hole}-d{drift}");
                    cases.push(Case {
                        id: id.clone(),
                        family: "margin",
                        expect: Expect::Solve,
                        build: Box::new(move || {
                            let mut sk = Sketch::new();
                            push_margin(&mut sk, len, margin, hole, (len * 0.5).min(10.0));
                            let _ = drift;
                            sk
                        }),
                    });
                }
            }
        }
    }

    // ── tangent family: start pinned on the circle, tangent, driven
    //    length — exact tangency included (degenerate-adjacent).
    for r in [1.0, 2.0, 3.0, 4.0, 5.0] {
        for len_mult in [2.0, 3.0] {
            for (jx, jy) in [(0.0, 0.0), (0.1, -0.05), (-0.1, 0.05)] {
                // j = 0 authors the state exactly AT the singular point:
                // first-order rank deficiency, dof 1 is the correct
                // diagnosis (Expect::Singular).
                let id = format!("tangent-r{r}-l{len_mult}-j{}x{}", jx * 100.0, jy * 100.0);
                cases.push(Case {
                    id: id.clone(),
                    family: "tangent",
                    expect: if jx == 0.0 {
                        Expect::Singular
                    } else {
                        Expect::Solve
                    },
                    build: Box::new(move || {
                        let mut sk = Sketch::new();
                        let c = sk.add_circle(0.0, 0.0, r);
                        sk.fix_entity(c);
                        // Authored SATISFYING the signed tangent: the
                        // line goes DOWN from the on-circle start (the
                        // signed distance convention picks this branch).
                        let l = sk.add_line(r + jx, jy, r + jx, jy - len_mult * r);
                        // Start pinned ON the circle at angle 0 via directed
                        // distances (PointOnCircle would leave the line one
                        // DOF short — it slides along its own tangent; that
                        // variant lives in the under family).
                        sk.add_constraint(DistanceX {
                            p1: PointRef::LineStart(l),
                            p2: PointRef::Center(c),
                            distance: r,
                        });
                        sk.add_constraint(DistanceY {
                            p1: PointRef::LineStart(l),
                            p2: PointRef::Center(c),
                            distance: 0.0,
                        });
                        sk.add_constraint(Tangent { circle: c, line: l });
                        sk.add_constraint(LineLength {
                            line: l,
                            length: len_mult * r,
                        });
                        sk
                    }),
                });
            }
        }
    }

    // ── symmetric family: driven span, point-symmetric bore.
    for span in [6.0, 10.0, 14.0] {
        for offset in [0.0, 2.0, 4.0] {
            let id = format!("symmetric-s{span}-o{offset}");
            cases.push(Case {
                id: id.clone(),
                family: "symmetric",
                expect: Expect::Solve,
                build: Box::new(move || {
                    let mut sk = Sketch::new();
                    let a = sk.add_point(0.0, 0.0);
                    let b = sk.add_point(span, offset);
                    let bore = sk.add_circle(span * 0.5, offset * 0.5, 1.0);
                    sk.add_constraint(Fixed {
                        point: PointRef::Point(a),
                        x: 0.0,
                        y: 0.0,
                    });
                    sk.add_constraint(DistanceX {
                        p1: PointRef::Point(b),
                        p2: PointRef::Point(a),
                        distance: span,
                    });
                    sk.add_constraint(DistanceY {
                        p1: PointRef::Point(b),
                        p2: PointRef::Point(a),
                        distance: offset,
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
                    sk
                }),
            });
        }
    }

    // ── angle family: driven angle + length on a pinned second line.
    for deg in [15.0_f64, 45.0, 90.0, 135.0, 200.0] {
        for len in [3.0, 7.0] {
            let id = format!("angle-{deg}-{len}");
            cases.push(Case {
                id: id.clone(),
                family: "angle",
                expect: Expect::Solve,
                build: Box::new(move || {
                    let mut sk = Sketch::new();
                    let l1 = sk.add_line(0.0, 0.0, 5.0, 0.0);
                    sk.fix_entity(l1);
                    let l2 = sk.add_line(0.0, 0.0, len, deg.to_radians() * 0.4);
                    let ps = sk.entities[l2].param_start;
                    sk.fix_param(ps);
                    sk.fix_param(ps + 1); // pin l2's start
                    sk.add_constraint(Angle {
                        l1,
                        l2,
                        angle_rad: deg.to_radians(),
                    });
                    sk.add_constraint(LineLength {
                        line: l2,
                        length: len,
                    });
                    sk
                }),
            });
        }
    }

    // ── circle-chain family: externally tangent chain, colinear centers.
    for k in 2..=8usize {
        let id = format!("circle-chain-k{k}");
        cases.push(Case {
            id: id.clone(),
            family: "circle-chain",
            expect: Expect::Solve,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let mut prev = sk.add_circle(0.0, 0.0, 1.0);
                sk.fix_entity(prev);
                for i in 1..k {
                    let r = 0.5 + i as f64 * 0.25;
                    let x = i as f64 * 1.75;
                    let ci = sk.add_circle(x, 0.0, r);
                    sk.add_constraint(CircleCircleTangent {
                        c1: prev,
                        c2: ci,
                        external: true,
                    });
                    sk.add_constraint(DistanceY {
                        p1: PointRef::Center(ci),
                        p2: PointRef::Center(prev),
                        distance: 0.0,
                    });
                    sk.add_constraint(Radius {
                        circle: ci,
                        radius: r,
                    });
                    prev = ci;
                }
                sk
            }),
        });
    }

    cases
}

// ── under / conflict / redundant families (the labeled fault sets) ─────────

fn push_fault_families(cases: &mut Vec<Case>) {
    // under: the margin pattern missing one constraint kind.
    for len in [8.0, 12.0, 20.0] {
        for drop in 0..4usize {
            let id = format!("under-margin-l{len}-drop{drop}");
            cases.push(Case {
                id: id.clone(),
                family: "under",
                expect: Expect::Under,
                build: Box::new(move || {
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
                    sk.add_constraint(DistanceX {
                        p1: PointRef::LineEnd(line),
                        p2: PointRef::LineStart(line),
                        distance: len,
                    });
                    let hole = sk.add_circle(len - 2.0, 2.0, 4.0);
                    if drop != 0 {
                        sk.add_constraint(Radius {
                            circle: hole,
                            radius: 2.0,
                        });
                    }
                    if drop != 1 {
                        sk.add_constraint(DistanceX {
                            p1: PointRef::LineEnd(line),
                            p2: PointRef::Center(hole),
                            distance: 2.0,
                        });
                    }
                    if drop != 2 {
                        sk.add_constraint(DistanceY {
                            p1: PointRef::Center(hole),
                            p2: PointRef::Point(anchor),
                            distance: 2.0,
                        });
                    }
                    // The bore circle is ALWAYS present; drop 3 removes
                    // only its constraint, leaving 3 unconstrained
                    // parameters (the under-constrainedness under test).
                    let bore = sk.add_circle(len * 0.5, 2.0, 10.0);
                    if drop != 3 {
                        sk.add_constraint(DistanceX {
                            p1: PointRef::Point(anchor),
                            p2: PointRef::Center(bore),
                            distance: len * 0.5,
                        });
                    }
                    sk
                }),
            });
        }
    }
    // under: the tangent line with a PointOnCircle start — the line can
    // slide along its own tangent (1 DOF), the classic mis-constrained
    // tangency.
    for r in [1.0, 2.0, 3.0] {
        let id = format!("under-tangent-pointoncircle-r{r}");
        cases.push(Case {
            id: id.clone(),
            family: "under",
            expect: Expect::Under,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let c = sk.add_circle(0.0, 0.0, r);
                sk.fix_entity(c);
                let l = sk.add_line(r, 0.0, r + 2.0 * r, 0.0);
                sk.add_constraint(PointOnCircle {
                    point: PointRef::LineStart(l),
                    circle: c,
                });
                sk.add_constraint(Tangent { circle: c, line: l });
                sk.add_constraint(LineLength {
                    line: l,
                    length: 2.0 * r,
                });
                sk
            }),
        });
    }
    // under: open distance chains (bend/rotation left free).
    for n in 3..=12usize {
        let id = format!("under-chain-n{n}");
        cases.push(Case {
            id: id.clone(),
            family: "under",
            expect: Expect::Under,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let p0 = sk.add_point(0.0, 0.0);
                sk.add_constraint(Fixed {
                    point: PointRef::Point(p0),
                    x: 0.0,
                    y: 0.0,
                });
                let mut prev = p0;
                for i in 1..n {
                    let p = sk.add_point(i as f64, 0.3 * i as f64);
                    sk.add_constraint(Constraint::point_distance(
                        PointRef::Point(prev),
                        PointRef::Point(p),
                        1.0,
                    ));
                    prev = p;
                }
                sk
            }),
        });
    }

    // conflict: radius vs disagreeing diameter.
    for k in [1.2, 2.0, 5.0] {
        let id = format!("conflict-radius-vs-diameter-k{k}");
        cases.push(Case {
            id: id.clone(),
            family: "conflict",
            expect: Expect::Conflict,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let c = sk.add_circle(1.0, 1.0, 3.0);
                sk.add_constraint(Radius {
                    circle: c,
                    radius: 2.0,
                });
                sk.add_constraint(Diameter {
                    circle: c,
                    diameter: 4.0 * k,
                });
                sk
            }),
        });
    }
    // conflict: one point demanded at two places.
    for (dx, dy) in [(0.5, 0.5), (1.0, 1.0), (3.0, 0.0), (0.0, 2.0)] {
        let id = format!("conflict-double-fixed-{dx}-{dy}");
        cases.push(Case {
            id: id.clone(),
            family: "conflict",
            expect: Expect::Conflict,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let p = sk.add_point(0.0, 0.0);
                sk.add_constraint(Fixed {
                    point: PointRef::Point(p),
                    x: 1.0,
                    y: 1.0,
                });
                sk.add_constraint(Fixed {
                    point: PointRef::Point(p),
                    x: 1.0 + dx,
                    y: 1.0 + dy,
                });
                sk
            }),
        });
    }
    // conflict: demanded distance beyond the pinned span.
    for span in [1.0, 3.0] {
        for gap in [2.0, 5.0] {
            let id = format!("conflict-distance-beyond-span-{span}-{gap}");
            cases.push(Case {
                id: id.clone(),
                family: "conflict",
                expect: Expect::Conflict,
                build: Box::new(move || {
                    let mut sk = Sketch::new();
                    let p1 = sk.add_point(0.0, 0.0);
                    let p2 = sk.add_point(span, 0.0);
                    sk.add_constraint(Fixed {
                        point: PointRef::Point(p1),
                        x: 0.0,
                        y: 0.0,
                    });
                    sk.add_constraint(Fixed {
                        point: PointRef::Point(p2),
                        x: span,
                        y: 0.0,
                    });
                    sk.add_constraint(Constraint::point_distance(p1, p2, span + gap));
                    sk
                }),
            });
        }
    }
    // conflict: contradictory margins (m1 + m2 > len).
    for len in [8.0, 12.0] {
        // Strictly contradictory pairs only: m1 + m2 == len is CONSISTENT
        // (the second margin is redundant, not conflicting).
        let pairs: Vec<(f64, f64)> = [(6.0, 6.0), (5.0, 7.0), (7.0, 8.0), (9.0, 4.0)]
            .into_iter()
            .filter(|&(m1, m2)| m1 + m2 > len)
            .collect();
        for (m1, m2) in pairs {
            let id = format!("conflict-margins-l{len}-{m1}-{m2}");
            cases.push(Case {
                id: id.clone(),
                family: "conflict",
                expect: Expect::Conflict,
                build: Box::new(move || {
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
                    sk.add_constraint(LineLength { line, length: len });
                    // BOTH margins land on the SAME circle: its center is
                    // demanded at x = m1 (from the anchor) and at
                    // x = len − m2 (from the driven end) — a genuine
                    // linear conflict when m1 + m2 != len.
                    let hole = sk.add_circle(m1, 2.0, 1.0);
                    sk.add_constraint(DistanceX {
                        p1: PointRef::Center(hole),
                        p2: PointRef::Point(anchor),
                        distance: m1,
                    });
                    sk.add_constraint(DistanceX {
                        p1: PointRef::LineEnd(line),
                        p2: PointRef::Center(hole),
                        distance: m2,
                    });
                    sk
                }),
            });
        }
    }
    // conflict: parallel + perpendicular on the same pair (generic pose).
    for g in 0..3usize {
        let id = format!("conflict-parallel-perpendicular-{g}");
        cases.push(Case {
            id: id.clone(),
            family: "conflict",
            expect: Expect::Conflict,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let l1 = sk.add_line(0.0, 0.0, 3.0 + g as f64, 4.0);
                sk.fix_entity(l1);
                let l2 = sk.add_line(0.0, 5.0, 1.0, 8.0);
                sk.add_constraint(Fixed {
                    point: PointRef::LineStart(l2),
                    x: 0.0,
                    y: 5.0,
                });
                let y_param = sk.entities[l2].param_start + 3; // l2's end y
                sk.fix_param(y_param);
                sk.add_constraint(Parallel(l1, l2));

                sk.add_constraint(Perpendicular(l1, l2));
                sk
            }),
        });
    }

    // redundant: consistent duplicates and implications.
    for t in 0..3usize {
        let off = t as f64;
        let id = format!("redundant-duplicate-coincident-{t}");
        cases.push(Case {
            id: id.clone(),
            family: "redundant",
            expect: Expect::Redundant,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let p1 = sk.add_point(1.0 + off, 1.0);
                let p2 = sk.add_point(4.0 + off, 1.0);
                sk.add_constraint(Fixed {
                    point: PointRef::Point(p1),
                    x: 1.0 + off,
                    y: 1.0,
                });
                sk.add_constraint(Coincident(PointRef::Point(p1), PointRef::Point(p2)));
                sk.add_constraint(Coincident(PointRef::Point(p1), PointRef::Point(p2)));
                sk
            }),
        });
        let id = format!("redundant-consistent-radius-diameter-{t}");
        cases.push(Case {
            id: id.clone(),
            family: "redundant",
            expect: Expect::Redundant,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let c = sk.add_circle(0.0, 0.0, 5.0 + off);
                sk.add_constraint(Radius {
                    circle: c,
                    radius: 5.0 + off,
                });
                sk.add_constraint(Diameter {
                    circle: c,
                    diameter: 10.0 + 2.0 * off,
                });
                sk
            }),
        });
        let id = format!("redundant-distance-implied-{t}");
        cases.push(Case {
            id: id.clone(),
            family: "redundant",
            expect: Expect::Redundant,
            build: Box::new(move || {
                let mut sk = Sketch::new();
                let p1 = sk.add_point(0.0, 0.0);
                let p2 = sk.add_point(3.0, 4.0);
                sk.add_constraint(Fixed {
                    point: PointRef::Point(p1),
                    x: 0.0,
                    y: 0.0,
                });
                sk.add_constraint(Constraint::point_distance(p1, p2, 5.0));
                sk.add_constraint(DistanceX {
                    p1: PointRef::Point(p2),
                    p2: PointRef::Point(p1),
                    distance: 3.0,
                });
                sk.add_constraint(DistanceY {
                    p1: PointRef::Point(p2),
                    p2: PointRef::Point(p1),
                    distance: 4.0,
                });
                sk
            }),
        });
    }
}

// ── curves at a point: ends joined smoothly, contacts ───────────────────────

/// The end of a line of length `len` that leaves `at` at `angle`, drawn off
/// by `j`.
fn drawn_end(at: glam::DVec2, angle: f64, len: f64, j: f64) -> glam::DVec2 {
    at + glam::DVec2::from_angle(angle) * len + glam::DVec2::new(j, -0.5 * j)
}

fn push_contact_families(cases: &mut Vec<Case>) {
    use glam::DVec2;
    use std::f64::consts::{FRAC_PI_2, PI};
    let mut push = pusher(cases);

    // joint: the rounded corner of a profile. Nothing but the ends of the
    // line and the arc is needed to make it smooth.
    for w in [5.0, 8.0] {
        for r in [1.0, 2.0, 3.0] {
            for j in [0.0, 0.1] {
                let build = move || {
                    let mut sk = Sketch::new();
                    let bottom = sk.add_line(0.0, 0.0, w + j, j);
                    let arc = sk.add_arc(w - j, r + j, r, -FRAC_PI_2 + 0.5 * j, -0.3 * j);
                    let side = sk.add_line(w + r + j, r - j, w + r, r + 4.0);
                    sk.add_constraint(Fixed {
                        point: PointRef::LineStart(bottom),
                        x: 0.0,
                        y: 0.0,
                    });
                    sk.add_constraint(Horizontal(bottom));
                    sk.add_constraint(Vertical(side));
                    sk.add_constraint(LineLength {
                        line: bottom,
                        length: w,
                    });
                    sk.add_constraint(LineLength {
                        line: side,
                        length: 4.0,
                    });
                    sk.add_constraint(Radius {
                        circle: arc,
                        radius: r,
                    });
                    for (a, b) in [
                        (PointRef::LineEnd(bottom), PointRef::ArcStart(arc)),
                        (PointRef::ArcEnd(arc), PointRef::LineStart(side)),
                    ] {
                        sk.add_constraint(Coincident(a, b));
                        sk.add_constraint(TangentAt { a, b });
                    }
                    sk
                };
                let id = format!("joint-fillet-w{w}-r{r}-j{}", j * 100.0);
                push(id, "joint", Expect::Solve, Box::new(build));
            }
        }
    }

    // joint: two arcs end to end, the centres on either side of the joint
    // (an S) or on the same side (a C).
    for outside in [true, false] {
        for r in [1.5, 3.0] {
            let build = move || {
                let mut sk = Sketch::new();
                let first = sk.add_arc(0.0, 0.0, 2.0, 0.0, 1.0);
                sk.fix_entity(first);
                let (apart, start) = if outside {
                    (2.0 + r, 1.0 + PI)
                } else {
                    (2.0 - r, 1.0)
                };
                let centre = DVec2::from_angle(1.0) * apart;
                let second = sk.add_arc(
                    centre.x + 0.03,
                    centre.y - 0.02,
                    r + 0.05,
                    start + 0.02,
                    start + 1.3,
                );
                sk.fix_param(sk.entities[second].param(4));
                let (a, b) = (PointRef::ArcEnd(first), PointRef::ArcStart(second));
                sk.add_constraint(Coincident(a, b));
                sk.add_constraint(TangentAt { a, b });
                sk.add_constraint(Radius {
                    circle: second,
                    radius: r,
                });
                sk
            };
            let id = format!("joint-arcs-{}-r{r}", if outside { "s" } else { "c" });
            push(id, "joint", Expect::Solve, Box::new(build));
        }
    }

    // contact: a line of given length from a fixed point, touching a held
    // circle wherever it does.
    for far in [5.0, 9.0] {
        for r in [1.0, 2.0] {
            for side in [1.0, -1.0] {
                let build = move || {
                    let mut sk = Sketch::new();
                    let circle = sk.add_circle(far, 0.0, r);
                    sk.fix_entity(circle);
                    let angle = side * (r / far).asin();
                    let end = drawn_end(DVec2::ZERO, angle, far + 3.0, 0.1);
                    let line = sk.add_line(0.0, 0.0, end.x, end.y);
                    let touch = DVec2::from_angle(angle) * far * angle.cos();
                    let c = sk.add_contact(circle, touch + DVec2::new(0.1, 0.0));
                    sk.add_constraint(Fixed {
                        point: PointRef::LineStart(line),
                        x: 0.0,
                        y: 0.0,
                    });
                    sk.add_constraint(LineLength {
                        line,
                        length: far + 3.0,
                    });
                    sk.add_constraint(PointOnLine {
                        point: PointRef::OnCurve(c),
                        line,
                    });
                    sk.add_constraint(TangentAt {
                        a: PointRef::OnCurve(c),
                        b: PointRef::LineStart(line),
                    });
                    sk
                };
                let id = format!(
                    "contact-tangent-f{far}-r{r}-{}",
                    if side > 0.0 { "above" } else { "below" }
                );
                push(id, "contact", Expect::Solve, Box::new(build));
            }
        }
    }

    // contact: a line of given length out of a held circle at a given
    // height, at an angle to the tangent there (none: normal to it).
    for r in [2.0, 5.0] {
        for degrees in [None, Some(30.0), Some(-70.0), Some(-120.0)] {
            let build = move || {
                let mut sk = Sketch::new();
                let circle = sk.add_circle(1.0, -1.0, r);
                sk.fix_entity(circle);
                let round = 0.5_f64.asin();
                let at = DVec2::new(1.0, -1.0) + DVec2::from_angle(round) * r;
                let c = sk.add_contact(circle, at + DVec2::new(0.0, 0.1));
                let turn = degrees.map_or(-FRAC_PI_2, f64::to_radians);
                let end = drawn_end(at, round + FRAC_PI_2 + turn, 4.0, 0.1);
                let line = sk.add_line(at.x - 0.05, at.y, end.x, end.y);
                let (a, b) = (PointRef::OnCurve(c), PointRef::LineStart(line));
                sk.add_constraint(Coincident(a, b));
                sk.add_constraint(DistanceY {
                    p1: a,
                    p2: PointRef::Center(circle),
                    distance: 0.5 * r,
                });
                sk.add_constraint(match degrees {
                    None => NormalAt { a, b },
                    Some(_) => AngleAt {
                        a,
                        b,
                        angle_rad: turn,
                    },
                });
                sk.add_constraint(LineLength { line, length: 4.0 });
                sk
            };
            let id = match degrees {
                None => format!("contact-normal-r{r}"),
                Some(d) => format!("contact-angle-r{r}-a{d}"),
            };
            push(id, "contact", Expect::Solve, Box::new(build));
        }
    }

    // under: a point on a held curve by way of a contact, free to slide
    // along it. Drawn where the contact is, so that is where it stays.
    for degrees in [20.0, 65.0, 200.0] {
        let build = move || {
            let mut sk = Sketch::new();
            let circle = sk.add_circle(1.0, 2.0, 3.0);
            sk.fix_entity(circle);
            let at = DVec2::new(1.0, 2.0) + DVec2::from_angle(f64::to_radians(degrees)) * 3.0;
            let c = sk.add_contact(circle, at);
            let p = sk.add_point(at.x, at.y);
            sk.add_constraint(Coincident(PointRef::OnCurve(c), PointRef::Point(p)));
            sk
        };
        let id = format!("under-contact-circle-a{degrees}");
        push(id, "under", Expect::Under, Box::new(build));
    }
    {
        let build = || {
            let mut sk = Sketch::new();
            let line = sk.add_line(0.0, 0.0, 4.0, 2.0);
            sk.fix_entity(line);
            let c = sk.add_contact(line, (2.0, 1.0));
            let p = sk.add_point(2.0, 1.0);
            sk.add_constraint(Coincident(PointRef::OnCurve(c), PointRef::Point(p)));
            sk
        };
        push(
            "under-contact-line".into(),
            "under",
            Expect::Under,
            Box::new(build),
        );
    }

    // A line out of a held contact on a held circle, with the height of its
    // end held: the angle at the contact is what is left to give.
    let spoke = |k: usize| {
        let mut sk = Sketch::new();
        let circle = sk.add_circle(0.0, 0.0, 2.0);
        let round = 0.4 + 0.3 * k as f64;
        let at = DVec2::from_angle(round) * 2.0;
        let c = sk.add_contact(circle, at);
        sk.fix_entity(circle);
        sk.fix_entity(c);
        // Clockwise along the tangent: the circle is on its right.
        let end = drawn_end(at, round - FRAC_PI_2, 3.0, 0.0);
        let line = sk.add_line(at.x, at.y, end.x, end.y);
        sk.fix_param(sk.entities[line].param(3));
        let (a, b) = (PointRef::OnCurve(c), PointRef::LineStart(line));
        sk.add_constraint(Coincident(a, b));
        sk.add_constraint(TangentAt { a, b });
        (sk, circle, line, a, b)
    };
    for k in 0..3usize {
        // conflict: tangent and normal at the same point.
        let build = move || {
            let (mut sk, _, _, a, b) = spoke(k);
            sk.add_constraint(NormalAt { a, b });
            sk
        };
        let id = format!("conflict-tangent-normal-{k}");
        push(id, "conflict", Expect::Conflict, Box::new(build));
        // redundant: tangent at the contact, and tangent by the distance
        // of a line that the contact holds to the circle.
        let build = move || {
            let (mut sk, circle, line, _, _) = spoke(k);
            sk.add_constraint(Tangent { circle, line });
            sk
        };
        let id = format!("redundant-tangent-twice-{k}");
        push(id, "redundant", Expect::Redundant, Box::new(build));
    }
}

// ── ellipses ────────────────────────────────────────────────────────────────

/// An ellipse of centre `c`, radii `a` and `b` and its major axis at `angle`.
fn add_ellipse(sk: &mut Sketch, c: (f64, f64), a: f64, b: f64, angle: f64) -> usize {
    let (sin, cos) = angle.sin_cos();
    sk.add_ellipse(c, (c.0 + a * cos, c.1 + a * sin), b)
}

/// How far the major end of ellipse `e` is above its centre: the dimension
/// the corpus turns ellipses by.
fn tilt(e: usize, height: f64) -> Constraint {
    DistanceY {
        p1: PointRef::MajorEnd(e),
        p2: PointRef::Center(e),
        distance: height,
    }
}

fn push_ellipse_families(cases: &mut Vec<Case>) {
    use glam::DVec2;
    let mut push = pusher(cases);

    // sized: the centre held, both radii and the tilt given. The minor
    // radius is the smaller, the same and the larger.
    for a in [5.0, 8.0] {
        for flat in [0.4, 1.0, 1.6] {
            for j in [0.0, 0.1] {
                let build = move || {
                    let mut sk = Sketch::new();
                    let drawn = (a * (1.0 + j), a * flat * (1.0 - j), 0.4 - j);
                    let e = add_ellipse(&mut sk, (1.0 + j, -2.0), drawn.0, drawn.1, drawn.2);
                    sk.add_constraint(Constraint::fix_point(PointRef::Center(e), 1.0, -2.0));
                    sk.add_constraint(MajorRadius {
                        ellipse: e,
                        radius: a,
                    });
                    sk.add_constraint(MinorRadius {
                        ellipse: e,
                        radius: a * flat,
                    });
                    sk.add_constraint(tilt(e, a * 0.4f64.sin()));
                    sk
                };
                let id = format!("ellipse-sized-a{a}-f{flat}-j{}", j * 100.0);
                push(id, "ellipse", Expect::Solve, Box::new(build));
            }
        }
    }

    // rest: given radii and tilt, resting on a held level line at a given
    // distance along it.
    for degrees in [10.0, 25.0, -25.0] {
        for b in [1.5, 4.0] {
            let build = move || {
                let mut sk = Sketch::new();
                let ground = sk.add_line(-8.0, -1.0, 8.0, -1.0);
                sk.fix_entity(ground);
                let angle = f64::to_radians(degrees);
                let height = (5.0 * angle.sin()).hypot(b * angle.cos());
                let centre = (2.1, height - 0.9);
                let e = add_ellipse(&mut sk, centre, 5.2, b + 0.1, angle + 0.05);
                let c = sk.add_contact(e, (2.0, -1.5));
                sk.add_constraint(MajorRadius {
                    ellipse: e,
                    radius: 5.0,
                });
                sk.add_constraint(MinorRadius {
                    ellipse: e,
                    radius: b,
                });
                sk.add_constraint(tilt(e, 5.0 * angle.sin()));
                sk.add_constraint(PointOnLine {
                    point: PointRef::OnCurve(c),
                    line: ground,
                });
                sk.add_constraint(TangentAt {
                    a: PointRef::OnCurve(c),
                    b: PointRef::LineStart(ground),
                });
                sk.add_constraint(Constraint::distance_x(
                    PointRef::Center(e),
                    PointRef::LineStart(ground),
                    10.0,
                ));
                sk
            };
            let id = format!("ellipse-rest-a{degrees}-b{b}");
            push(id, "ellipse", Expect::Solve, Box::new(build));
        }
    }

    // through: the one ellipse through five given points.
    for (k, b) in [1.5, 2.5, 3.5, 4.5].into_iter().enumerate() {
        let build = move || {
            let mut sk = Sketch::new();
            let angle = 0.3 + 0.5 * k as f64;
            let e = add_ellipse(&mut sk, (1.1, 1.9), 5.2, b * 0.97, angle + 0.04);
            let u = DVec2::from_angle(angle);
            for i in 0..5 {
                let t = 0.4 + 0.2 * k as f64 + i as f64 * std::f64::consts::TAU / 5.0;
                let out = u * (5.0 * t.cos()) + u.perp() * (b * t.sin());
                let at = DVec2::new(1.0, 2.0) + out;
                let c = sk.add_contact(e, at);
                sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), at.x, at.y));
            }
            sk
        };
        let id = format!("ellipse-through-five-b{b}");
        push(id, "ellipse", Expect::Solve, Box::new(build));
    }

    // pair: one with the radii and the centre of another. (Twice the tilt
    // is still one it can have.)
    for degrees in [20.0, 28.0] {
        let build = move || {
            let mut sk = Sketch::new();
            let one = add_ellipse(&mut sk, (0.5, 1.0), 4.0, 2.5, 0.2);
            sk.fix_entity(one);
            let angle = f64::to_radians(degrees);
            let other = add_ellipse(&mut sk, (0.6, 0.9), 4.3, 2.2, angle + 0.1);
            sk.add_constraint(EqualMajorRadius(one, other));
            sk.add_constraint(EqualMinorRadius(one, other));
            sk.add_constraint(Concentric(one, other));
            sk.add_constraint(tilt(other, 4.0 * angle.sin()));
            sk
        };
        let id = format!("ellipse-pair-a{degrees}");
        push(id, "ellipse", Expect::Solve, Box::new(build));
    }

    // joint: the rounded end of a slot, an elliptical arc with a line
    // leaving it smoothly at either end.
    for b in [2.0, 3.0] {
        for j in [0.0, 0.1] {
            let build = move || {
                let mut sk = Sketch::new();
                let arc = sk.add_ellipse_arc(
                    (1.0 + j, 1.0 - j),
                    (5.0 + j, 1.0 + j),
                    b - j,
                    -std::f64::consts::FRAC_PI_2 + j,
                    std::f64::consts::FRAC_PI_2 - j,
                );
                let top = sk.add_line(1.0 + j, 1.0 + b + j, -5.0, 1.0 + b);
                let bottom = sk.add_line(1.0 - j, 1.0 - b, -5.0 + j, 1.0 - b - j);
                sk.add_constraint(Constraint::fix_point(PointRef::Center(arc), 1.0, 1.0));
                sk.add_constraint(MajorRadius {
                    ellipse: arc,
                    radius: 4.0,
                });
                sk.add_constraint(MinorRadius {
                    ellipse: arc,
                    radius: b,
                });
                for (line, end) in [
                    (top, PointRef::ArcEnd(arc)),
                    (bottom, PointRef::ArcStart(arc)),
                ] {
                    let (a, b) = (end, PointRef::LineStart(line));
                    sk.add_constraint(Coincident(a, b));
                    sk.add_constraint(TangentAt { a, b });
                    sk.add_constraint(Horizontal(line));
                    sk.add_constraint(LineLength { line, length: 6.0 });
                }
                sk.add_constraint(tilt(arc, 0.0));
                sk
            };
            let id = format!("joint-ellipse-b{b}-j{}", j * 100.0);
            push(id, "joint", Expect::Solve, Box::new(build));
        }
    }

    // under: a point that slides along a held ellipse, and an ellipse that
    // has everything but its tilt.
    for degrees in [20.0, 200.0] {
        let build = move || {
            let mut sk = Sketch::new();
            let e = add_ellipse(&mut sk, (1.0, 2.0), 5.0, 3.0, 0.3);
            sk.fix_entity(e);
            let (sin, cos) = f64::to_radians(degrees).sin_cos();
            let u = DVec2::from_angle(0.3);
            let at = DVec2::new(1.0, 2.0) + u * (5.0 * cos) + u.perp() * (3.0 * sin);
            let c = sk.add_contact(e, at);
            let p = sk.add_point(at.x, at.y);
            sk.add_constraint(Coincident(PointRef::OnCurve(c), PointRef::Point(p)));
            sk
        };
        let id = format!("under-contact-ellipse-a{degrees}");
        push(id, "under", Expect::Under, Box::new(build));
    }
    for k in 0..3usize {
        let sized = move || {
            let mut sk = Sketch::new();
            let (a, b) = (3.0 + k as f64, 2.0 + 1.5 * k as f64);
            let e = add_ellipse(&mut sk, (1.0, 2.0), a, b, 0.5);
            sk.add_constraint(MajorRadius {
                ellipse: e,
                radius: a,
            });
            (sk, e, a, b)
        };
        let build = move || {
            let (mut sk, e, _, b) = sized();
            sk.add_constraint(MinorRadius {
                ellipse: e,
                radius: b,
            });
            sk.add_constraint(Constraint::fix_point(PointRef::Center(e), 1.0, 2.0));
            sk
        };
        push(
            format!("under-ellipse-turns-{k}"),
            "under",
            Expect::Under,
            Box::new(build),
        );
        // conflict / redundant: the major radius, and the distance between
        // the two points it is the distance of.
        for (kind, off, expect) in [
            ("conflict", 1.0, Expect::Conflict),
            ("redundant", 0.0, Expect::Redundant),
        ] {
            let build = move || {
                let (mut sk, e, a, _) = sized();
                sk.add_constraint(Constraint::point_distance(
                    PointRef::Center(e),
                    PointRef::MajorEnd(e),
                    a + off,
                ));
                sk
            };
            push(
                format!("{kind}-major-radius-distance-{k}"),
                kind,
                expect,
                Box::new(build),
            );
        }
    }
}

// ── lengths along a curve ───────────────────────────────────────────────────

fn arc_length(arc: usize, length: f64) -> Constraint {
    CurveLength {
        from: PointRef::ArcStart(arc),
        to: PointRef::ArcEnd(arc),
        length,
    }
}

fn push_length_families(cases: &mut Vec<Case>) {
    use glam::DVec2;
    use std::f64::consts::{FRAC_PI_2, PI};
    let mut push = pusher(cases);

    // span: an arc over two held points, as long as given.
    for degrees in [60.0, 150.0, 240.0] {
        for j in [0.0, 0.1] {
            let build = move || {
                let mut sk = Sketch::new();
                let half = 0.5 * f64::to_radians(degrees);
                let radius = 2.0 / half.sin();
                let arc = sk.add_arc(
                    1.0 + j,
                    1.0 - radius * half.cos(),
                    radius + j,
                    FRAC_PI_2 - half + j,
                    FRAC_PI_2 + half,
                );
                sk.add_constraint(Constraint::fix_point(PointRef::ArcStart(arc), 3.0, 1.0));
                sk.add_constraint(Constraint::fix_point(PointRef::ArcEnd(arc), -1.0, 1.0));
                sk.add_constraint(arc_length(arc, 2.0 * half * radius));
                sk
            };
            let id = format!("length-span-a{degrees}-j{}", j * 100.0);
            push(id, "length", Expect::Solve, Box::new(build));
        }
    }

    // fillet: between two sides that stay where they are, given by its
    // length instead of its radius.
    for length in [2.0, 4.0] {
        let build = move || {
            let mut sk = Sketch::new();
            let r = length / FRAC_PI_2;
            let bottom = sk.add_line(0.0, 0.0, 8.0 - r + 0.1, 0.0);
            let side = sk.add_line(8.0, r - 0.1, 8.0, 9.0);
            let arc = sk.add_arc(8.0 - r, r + 0.1, r, -FRAC_PI_2, 0.05);
            sk.add_constraint(Constraint::fix_point(PointRef::LineStart(bottom), 0.0, 0.0));
            sk.add_constraint(Constraint::fix_point(PointRef::LineEnd(side), 8.0, 9.0));
            sk.add_constraint(Horizontal(bottom));
            sk.add_constraint(Vertical(side));
            for (a, b) in [
                (PointRef::LineEnd(bottom), PointRef::ArcStart(arc)),
                (PointRef::ArcEnd(arc), PointRef::LineStart(side)),
            ] {
                sk.add_constraint(Coincident(a, b));
                sk.add_constraint(TangentAt { a, b });
            }
            sk.add_constraint(arc_length(arc, length));
            sk
        };
        let id = format!("length-fillet-l{length}");
        push(id, "length", Expect::Solve, Box::new(build));
    }

    // place: a point on a held curve, so far along it from its start.
    for (name, length) in [
        ("circle", 2.0),
        ("circle", 5.0),
        ("ellipse", 3.0),
        ("ellipse", 8.0),
    ] {
        let build = move || {
            let mut sk = Sketch::new();
            let centre = DVec2::new(1.0, 2.0);
            let (curve, start) = if name == "circle" {
                let arc = sk.add_arc(1.0, 2.0, 4.0, 0.3, 4.0);
                (arc, PointRef::ArcStart(arc))
            } else {
                let e = add_ellipse(&mut sk, (1.0, 2.0), 5.0, 3.0, 0.3);
                (e, PointRef::MajorEnd(e))
            };
            sk.fix_entity(curve);
            let at = centre + DVec2::from_angle(0.3 + length / 4.0 + 0.2) * 4.0;
            let c = PointRef::OnCurve(sk.add_contact(curve, at));
            let p = sk.add_point(at.x, at.y);
            sk.add_constraint(Coincident(c, PointRef::Point(p)));
            sk.add_constraint(CurveLength {
                from: start,
                to: c,
                length,
            });
            sk
        };
        let id = format!("length-place-{name}-l{length}");
        push(id, "length", Expect::Solve, Box::new(build));
    }

    // An arc about a held centre with its radius and length given, which
    // turns about it; and with its sweep given as well, the same or not.
    for k in 0..2usize {
        let turning = move || {
            let mut sk = Sketch::new();
            let (radius, sweep) = (2.0 + k as f64, 1.0 + 1.1 * k as f64);
            let arc = sk.add_arc(1.0, 2.0, radius, 0.4, 0.4 + sweep);
            sk.add_constraint(Constraint::fix_point(PointRef::Center(arc), 1.0, 2.0));
            sk.add_constraint(Radius {
                circle: arc,
                radius,
            });
            sk.add_constraint(arc_length(arc, radius * sweep));
            (sk, arc, sweep)
        };
        push(
            format!("under-arc-length-turns-{k}"),
            "under",
            Expect::Under,
            Box::new(move || turning().0),
        );
        for (kind, off, expect) in [
            ("conflict", 0.3, Expect::Conflict),
            ("redundant", 0.0, Expect::Redundant),
        ] {
            let build = move || {
                let (mut sk, arc, sweep) = turning();
                sk.add_constraint(AngleAt {
                    a: PointRef::ArcStart(arc),
                    b: PointRef::ArcEnd(arc),
                    angle_rad: sweep + off,
                });
                debug_assert!(sweep + off < PI);
                sk
            };
            push(
                format!("{kind}-arc-length-sweep-{k}"),
                kind,
                expect,
                Box::new(build),
            );
        }
    }
}

// ── distances from lines and circles, alignment, ratios, equal angles ───────

fn push_vocabulary_families(cases: &mut Vec<Case>) {
    use glam::DVec2;
    let mut push = pusher(cases);
    /// A held line from (1, 1), ten long, and the unit vectors along it and to
    /// its left.
    fn base(sk: &mut Sketch) -> (usize, DVec2, DVec2) {
        let line = sk.add_line(1.0, 1.0, 9.0, 7.0);
        sk.fix_entity(line);
        (line, DVec2::new(0.8, 0.6), DVec2::new(-0.6, 0.8))
    }

    for side in [1.0, -1.0] {
        let name = if side > 0.0 { "left" } else { "right" };
        for j in [0.0, 0.1] {
            // A point so far from a line, and so far from its start.
            let build = move || {
                let mut sk = Sketch::new();
                let (line, along, left) = base(&mut sk);
                let at = DVec2::ONE + along * (5.0 + j) + left * (side * 2.0 - j);
                let p = sk.add_point(at.x, at.y);
                sk.add_constraint(PointLineDistance {
                    point: PointRef::Point(p),
                    line,
                    distance: side * 2.0,
                });
                sk.add_constraint(Constraint::point_distance(
                    PointRef::LineStart(line),
                    p,
                    29f64.sqrt(),
                ));
                sk
            };
            let id = format!("distance-point-line-{name}-j{}", j * 100.0);
            push(id, "distance", Expect::Solve, Box::new(build));

            // A circle with its gap, the x of its centre given.
            let build = move || {
                let mut sk = Sketch::new();
                let (line, along, left) = base(&mut sk);
                let centre = DVec2::ONE + along * 5.0 + left * (side * 2.5);
                let circle = sk.add_circle(centre.x + j, centre.y - j, 1.0 + j);
                sk.add_constraint(Radius {
                    circle,
                    radius: 1.0,
                });
                sk.add_constraint(CircleLineDistance {
                    circle,
                    line,
                    left: side > 0.0,
                    distance: 1.5,
                    far: false,
                });
                sk.add_constraint(Constraint::distance_x(
                    PointRef::Center(circle),
                    PointRef::LineStart(line),
                    centre.x - 1.0,
                ));
                sk
            };
            let id = format!("distance-circle-line-{name}-j{}", j * 100.0);
            push(id, "distance", Expect::Solve, Box::new(build));
        }

        // A line parallel to the held one, a distance off and six long, its
        // start level with a given height.
        let build = move || {
            let mut sk = Sketch::new();
            let (line, along, left) = base(&mut sk);
            let start = DVec2::ONE + along * 2.0 + left * (side * 1.5);
            let end = start + along * 6.1 + left * 0.1;
            let other = sk.add_line(start.x, start.y + 0.1, end.x, end.y);
            sk.add_constraint(Parallel(line, other));
            sk.add_constraint(PointLineDistance {
                point: PointRef::LineStart(other),
                line,
                distance: side * 1.5,
            });
            sk.add_constraint(LineLength {
                line: other,
                length: 6.0,
            });
            let mark = sk.add_point(-4.0, start.y);
            sk.fix_entity(mark);
            sk.add_constraint(HorizontalPoints(
                PointRef::LineStart(other),
                PointRef::Point(mark),
            ));
            sk
        };
        let id = format!("distance-parallel-{name}");
        push(id, "distance", Expect::Solve, Box::new(build));

        // A point outside or inside a held circle, level with its centre.
        let build = move || {
            let mut sk = Sketch::new();
            let circle = sk.add_circle(1.0, -1.0, 5.0);
            sk.fix_entity(circle);
            let p = sk.add_point(6.1 + side * 1.2, -0.8);
            sk.add_constraint(PointCircleDistance {
                point: PointRef::Point(p),
                circle,
                distance: side * 1.2,
                far: false,
            });
            sk.add_constraint(HorizontalPoints(
                PointRef::Point(p),
                PointRef::Center(circle),
            ));
            sk
        };
        let id = format!("distance-point-circle-{name}");
        push(id, "distance", Expect::Solve, Box::new(build));

        // A circle outside or inside a held one, straight above its centre.
        let build = move || {
            let mut sk = Sketch::new();
            let one = sk.add_circle(1.0, -1.0, 6.0);
            sk.fix_entity(one);
            let off = if side > 0.0 { 9.0 } else { 3.0 };
            let other = sk.add_circle(1.1, -1.0 + off - 0.1, 2.05);
            sk.add_constraint(Radius {
                circle: other,
                radius: 2.0,
            });
            sk.add_constraint(CircleCircleDistance {
                c1: one,
                c2: other,
                external: side > 0.0,
                distance: 1.0,
                far1: false,
                far2: false,
            });
            sk.add_constraint(VerticalPoints(
                PointRef::Center(one),
                PointRef::Center(other),
            ));
            sk
        };
        let id = format!(
            "distance-circles-{}",
            if side > 0.0 { "outside" } else { "inside" }
        );
        push(id, "distance", Expect::Solve, Box::new(build));
    }

    // survey: a chain of lines, each given by its bearing and its length.
    for n in [2usize, 5] {
        for j in [0.0, 0.1] {
            let build = move || {
                let mut sk = Sketch::new();
                let mut at = DVec2::new(1.0, 2.0);
                let mut last: Option<usize> = None;
                for k in 0..n {
                    let (angle, length) = (0.3 + 0.35 * k as f64, 2.0 + 0.5 * k as f64);
                    let end = at + DVec2::from_angle(angle) * length;
                    let line = sk.add_line(at.x + j, at.y - j, end.x - j, end.y + j);
                    let start = PointRef::LineStart(line);
                    sk.add_constraint(match last {
                        None => Constraint::fix_point(start, 1.0, 2.0),
                        Some(before) => Coincident(PointRef::LineEnd(before), start),
                    });
                    sk.add_constraint(LineAngle {
                        line,
                        angle_rad: angle,
                    });
                    sk.add_constraint(LineLength { line, length });
                    (at, last) = (end, Some(line));
                }
                sk
            };
            let id = format!("bearing-chain-n{n}-j{}", j * 100.0);
            push(id, "bearing", Expect::Solve, Box::new(build));
        }
    }

    // bisector: of a held line and one at a given angle to it, its length a
    // multiple of that one's.
    for angle in [0.8, 1.3] {
        for ratio in [0.5, 1.5] {
            let build = move || {
                let mut sk = Sketch::new();
                let (line, ..) = base(&mut sk);
                let bearing = 0.75f64.atan();
                let mut ray = |turn: f64, length: f64| {
                    let end = DVec2::ONE + DVec2::from_angle(bearing + turn) * length;
                    let ray = sk.add_line(1.0, 1.0, end.x, end.y);
                    sk.fix_param(sk.entities[ray].param(0));
                    sk.fix_param(sk.entities[ray].param(1));
                    ray
                };
                let side = ray(angle + 0.05, 4.1);
                let middle = ray(0.5 * angle - 0.05, 4.0 * ratio + 0.1);
                sk.add_constraint(Angle {
                    l1: line,
                    l2: side,
                    angle_rad: angle,
                });
                sk.add_constraint(LineLength {
                    line: side,
                    length: 4.0,
                });
                sk.add_constraint(EqualAngle {
                    l1: line,
                    l2: middle,
                    l3: middle,
                    l4: side,
                });
                sk.add_constraint(LengthRatio {
                    l1: middle,
                    l2: side,
                    ratio,
                });
                sk
            };
            let id = format!("bisector-a{angle}-k{ratio}");
            push(id, "bisector", Expect::Solve, Box::new(build));
        }
    }

    // middle: an arc over two held points, its middle at a given height.
    for height in [1.0, 2.0] {
        let build = move || {
            let mut sk = Sketch::new();
            let radius: f64 = (4.0 + height * height) / (2.0 * height);
            let half = (2.0 / radius).asin();
            let up = std::f64::consts::FRAC_PI_2;
            let y = 1.0 + height - radius;
            let arc = sk.add_arc(1.1, y, radius + 0.1, up - half, up + half - 0.1);
            sk.add_constraint(Constraint::fix_point(PointRef::ArcStart(arc), 3.0, 1.0));
            sk.add_constraint(Constraint::fix_point(PointRef::ArcEnd(arc), -1.0, 1.0));
            let top = sk.add_point(1.0, 1.1 + height);
            sk.add_constraint(Midpoint {
                point: PointRef::Point(top),
                line: arc,
            });
            sk.add_constraint(Constraint::distance_y(top, PointRef::ArcEnd(arc), height));
            sk
        };
        let id = format!("middle-arc-h{height}");
        push(id, "middle", Expect::Solve, Box::new(build));
    }

    for k in 0..2usize {
        // under: a line of given length on a held one, sliding along it.
        let build = move || {
            let mut sk = Sketch::new();
            let (line, along, _) = base(&mut sk);
            let way = if k == 0 { 1.0 } else { -1.0 };
            let start = DVec2::ONE + along * 12.0;
            let end = start + along * (3.0 * way);
            let other = sk.add_line(start.x, start.y, end.x, end.y);
            sk.add_constraint(Collinear(line, other));
            sk.add_constraint(LineLength {
                line: other,
                length: 3.0,
            });
            sk
        };
        push(
            format!("under-collinear-slides-{k}"),
            "under",
            Expect::Under,
            Box::new(build),
        );
        // conflict: on a line and off it.
        let build = move || {
            let mut sk = Sketch::new();
            let (line, along, _) = base(&mut sk);
            let at = DVec2::ONE + along * 4.0;
            let p = PointRef::Point(sk.add_point(at.x, at.y));
            sk.add_constraint(PointOnLine { point: p, line });
            sk.add_constraint(PointLineDistance {
                point: p,
                line,
                distance: 1.0 + k as f64,
            });
            sk
        };
        push(
            format!("conflict-on-and-off-line-{k}"),
            "conflict",
            Expect::Conflict,
            Box::new(build),
        );
        // redundant: level, and at no angle to the x axis. (With a length:
        // a line free to shrink to nothing is at any angle.)
        let build = move || {
            let mut sk = Sketch::new();
            let (angle, end) = if k == 0 {
                (0.0, (5.0, 2.0))
            } else {
                (std::f64::consts::FRAC_PI_2, (1.0, 7.0))
            };
            let line = sk.add_line(1.0, 2.0, end.0, end.1);
            sk.add_constraint(if k == 0 {
                Horizontal(line)
            } else {
                Vertical(line)
            });
            sk.add_constraint(LineAngle {
                line,
                angle_rad: angle,
            });
            sk.add_constraint(LineLength {
                line,
                length: 4.0 + k as f64,
            });
            sk
        };
        push(
            format!("redundant-level-angle-{k}"),
            "redundant",
            Expect::Redundant,
            Box::new(build),
        );
    }
}

// ── splines ─────────────────────────────────────────────────────────────────

const ARCH: [(f64, f64); 4] = [(0.0, 0.0), (1.0, 3.0), (4.0, 3.5), (6.0, 1.0)];

/// Where the cubic over [`ARCH`] is at `t`, and which way it runs there.
fn on_arch(t: f64) -> (glam::DVec2, glam::DVec2) {
    let [a, b, c, d] = ARCH.map(glam::DVec2::from);
    let u = 1.0 - t;
    (
        a * (u * u * u) + b * (3.0 * u * u * t) + c * (3.0 * u * t * t) + d * (t * t * t),
        (b - a) * (3.0 * u * u) + (c - b) * (6.0 * u * t) + (d - c) * (3.0 * t * t),
    )
}

fn push_spline_families(cases: &mut Vec<Case>) {
    use glam::DVec2;
    let mut push = pusher(cases);
    let control = |spline, index| PointRef::Control { spline, index };

    // through: given points at given parameters, as many as it has control
    // points.
    for n in [4usize, 7] {
        for degree in [2usize, 3] {
            let build = move || {
                let mut sk = Sketch::new();
                let at = |k: usize| DVec2::new(1.5 * k as f64, (1.7 * k as f64).sin() + 1.0);
                let drawn: Vec<DVec2> = (0..n).map(|k| at(k) + DVec2::splat(0.1)).collect();
                let s = sk.add_spline(degree, &drawn);
                for k in 0..n {
                    let c = sk.add_contact(s, (0.0, 0.0));
                    let mut params = sk.params_snapshot();
                    params[sk.entities[c].param(0)] = k as f64 / (n - 1) as f64;
                    sk.set_params(params);
                    sk.fix_entity(c);
                    sk.add_constraint(Constraint::fix_point(
                        PointRef::OnCurve(c),
                        at(k).x,
                        at(k).y,
                    ));
                }
                sk
            };
            let id = format!("spline-through-n{n}-p{degree}");
            push(id, "spline", Expect::Solve, Box::new(build));
        }
    }

    // blend: a cubic from one held line into another, smooth at both, its
    // first and last legs as long as given.
    for leg in [1.0, 2.0] {
        for j in [0.0, 0.1] {
            let build = move || {
                let mut sk = Sketch::new();
                let one = sk.add_line(-4.0, 0.0, 0.0, 0.0);
                let other = sk.add_line(6.0, 4.0, 6.0, 9.0);
                sk.fix_entity(one);
                sk.fix_entity(other);
                let s = sk.add_spline(
                    3,
                    &[
                        (j, -j),
                        (leg, 2.0 * j),
                        (6.0 - j, 4.0 - leg),
                        (6.0 + j, 4.0),
                    ],
                );
                for (a, b) in [
                    (PointRef::LineEnd(one), PointRef::SplineStart(s)),
                    (PointRef::SplineEnd(s), PointRef::LineStart(other)),
                ] {
                    sk.add_constraint(Coincident(a, b));
                    sk.add_constraint(TangentAt { a, b });
                }
                for k in [0, 2] {
                    let legs = (control(s, k), control(s, k + 1));
                    sk.add_constraint(Constraint::point_distance(legs.0, legs.1, leg));
                }
                sk
            };
            let id = format!("spline-blend-l{leg}-j{}", j * 100.0);
            push(id, "spline", Expect::Solve, Box::new(build));
        }
    }

    // curvature: out of a held arc with no jump in curvature, two legs as
    // long as given and the rest held. One of them is drawn bending away.
    for (k, rise) in [0.3, 0.0, -0.3].into_iter().enumerate() {
        let build = move || {
            let mut sk = Sketch::new();
            let arc = sk.add_arc(0.0, 4.0, 4.0, -2.5, -std::f64::consts::FRAC_PI_2);
            sk.fix_entity(arc);
            let s = sk.add_spline(
                3,
                &[(0.0, 0.0), (0.5, 0.05), (2.0, rise), (4.0, 1.0), (6.0, 0.5)],
            );
            for k in 6..10 {
                sk.fix_param(sk.entities[s].param(k));
            }
            let (a, b) = (PointRef::ArcEnd(arc), PointRef::SplineStart(s));
            sk.add_constraint(Coincident(a, b));
            sk.add_constraint(TangentAt { a, b });
            sk.add_constraint(EqualCurvatureAt { a, b });
            for (k, leg) in [0.5, 1.5].into_iter().enumerate() {
                let legs = (control(s, k), control(s, k + 1));
                sk.add_constraint(Constraint::point_distance(legs.0, legs.1, leg));
            }
            sk
        };
        push(
            format!("spline-curvature-{k}"),
            "spline",
            Expect::Solve,
            Box::new(build),
        );
    }

    // length: a parabola between two held points, its control point above a
    // third, as long as given.
    for length in [5.0, 7.0] {
        let build = move || {
            let mut sk = Sketch::new();
            let s = sk.add_spline(2, &[(0.0, 0.0), (1.1, 2.0), (4.0, 0.0)]);
            let mark = sk.add_point(1.0, -1.0);
            sk.fix_entity(mark);
            sk.add_constraint(Constraint::fix_point(PointRef::SplineStart(s), 0.0, 0.0));
            sk.add_constraint(Constraint::fix_point(PointRef::SplineEnd(s), 4.0, 0.0));
            sk.add_constraint(VerticalPoints(control(s, 1), PointRef::Point(mark)));
            sk.add_constraint(CurveLength {
                from: PointRef::SplineStart(s),
                to: PointRef::SplineEnd(s),
                length,
            });
            sk
        };
        push(
            format!("spline-length-l{length}"),
            "spline",
            Expect::Solve,
            Box::new(build),
        );
    }

    // under: a point sliding along a held spline.
    for percent in [30, 80] {
        let build = move || {
            let mut sk = Sketch::new();
            let s = sk.add_spline(3, &ARCH);
            sk.fix_entity(s);
            let (at, _) = on_arch(f64::from(percent) / 100.0);
            let c = sk.add_contact(s, at);
            let p = sk.add_point(at.x, at.y);
            sk.add_constraint(Coincident(PointRef::OnCurve(c), PointRef::Point(p)));
            sk
        };
        push(
            format!("under-contact-spline-t{percent}"),
            "under",
            Expect::Under,
            Box::new(build),
        );
    }

    // conflict / redundant: where it starts, and its first control point.
    for (kind, off, expect) in [
        ("conflict", 1.0, Expect::Conflict),
        ("redundant", 0.0, Expect::Redundant),
    ] {
        for k in 0..2usize {
            let build = move || {
                let mut sk = Sketch::new();
                let s = sk.add_spline(3, &ARCH);
                let (end, index) = if k == 0 {
                    (PointRef::SplineStart(s), 0)
                } else {
                    (PointRef::SplineEnd(s), 3)
                };
                for i in (0..4).filter(|&i| i != index) {
                    sk.fix_param(sk.entities[s].param(2 * i));
                    sk.fix_param(sk.entities[s].param(2 * i + 1));
                }
                let (x, y) = ARCH[index];
                sk.add_constraint(Constraint::fix_point(end, x, y));
                sk.add_constraint(Constraint::fix_point(control(s, index), x + off, y));
                sk
            };
            push(
                format!("{kind}-spline-end-control-{k}"),
                kind,
                expect,
                Box::new(build),
            );
        }
    }
}

// ── limits that are kept ────────────────────────────────────────────────────

fn push_limit_families(cases: &mut Vec<Case>) {
    let mut push = pusher(cases);
    let mut push = |id, build| push(id, "limit", Expect::Solve, build);
    for k in 0..2usize {
        // The triangle of three distances, the third corner kept on the left
        // of the base and so far from its middle.
        let build = move || {
            let mut sk = Sketch::new();
            let base = sk.add_line(0.0, 0.0, 6.0, 1.0);
            sk.fix_entity(base);
            let p = sk.add_point(2.0 + k as f64, 4.0);
            let middle = sk.add_point(3.0, 0.5);
            sk.fix_entity(middle);
            for (end, distance) in [
                (PointRef::LineStart(base), 4.5),
                (PointRef::LineEnd(base), 5.0 + 0.2 * k as f64),
            ] {
                sk.add_constraint(Constraint::point_distance(p, end, distance));
            }
            let side = sk.add_constraint(PointLineDistance {
                point: PointRef::Point(p),
                line: base,
                distance: 1.0,
            });
            assert!(sk.set_constraint_limits(side, Some((0.0, f64::INFINITY))));
            let reach = sk.add_constraint(Constraint::point_distance(p, middle, 1.0));
            assert!(sk.set_constraint_limits(reach, Some((1.0, 20.0))));
            sk
        };
        push(format!("limit-triangle-{k}"), Box::new(build));
        // A line from a held point that touches an arc where there is one.
        let build = move || {
            let mut sk = Sketch::new();
            let (far, r) = (7.0, 1.0 + k as f64);
            let arc = sk.add_arc(far, 0.0, r, 1.0, 2.8);
            sk.fix_entity(arc);
            let angle = (r / far).asin();
            let end = drawn_end(glam::DVec2::ZERO, angle, far + 3.0, 0.1);
            let line = sk.add_line(0.0, 0.0, end.x, end.y);
            let touch = glam::DVec2::from_angle(angle) * far * angle.cos();
            let c = sk.add_contact(arc, touch);
            sk.add_constraint(Constraint::fix_point(PointRef::LineStart(line), 0.0, 0.0));
            sk.add_constraint(LineLength {
                line,
                length: far + 3.0,
            });
            sk.add_constraint(PointOnLine {
                point: PointRef::OnCurve(c),
                line,
            });
            sk.add_constraint(TangentAt {
                a: PointRef::OnCurve(c),
                b: PointRef::LineStart(line),
            });
            sk.add_constraint(BetweenEnds(c));
            sk
        };
        push(format!("limit-tangent-{k}"), Box::new(build));
    }
}

/// A dimension of `sk` with the value `e`, which it is drawn at `value` of.
fn bound(sk: &mut Sketch, mut c: Constraint, value: f64, e: Expr) {
    c.set_value(value);
    let c = sk.add_constraint(c);
    assert!(sk.set_constraint_expression(c, Some(e)));
}

fn push_variable_families(cases: &mut Vec<Case>) {
    let mut push = pusher(cases);
    let var = Expr::var;
    let worth = |variable, value| VariableValue { variable, value };
    /// A rectangle from the origin, its sides held to the axes, drawn off by
    /// `j`: the points whose distances along them are its width and height.
    fn frame(sk: &mut Sketch, w: f64, h: f64, j: f64) -> [PointRef; 3] {
        let bottom = sk.add_line(0.0, 0.0, w + j, j);
        let side = sk.add_line(w, -j, w - j, h + j);
        let start = PointRef::LineStart(bottom);
        sk.add_constraint(Constraint::fix_point(start, 0.0, 0.0));
        sk.add_constraint(Coincident(
            PointRef::LineEnd(bottom),
            PointRef::LineStart(side),
        ));
        sk.add_constraint(Horizontal(bottom));
        sk.add_constraint(Vertical(side));
        [start, PointRef::LineEnd(bottom), PointRef::LineEnd(side)]
    }
    for w in [6.0, 9.0] {
        for j in [0.0, 0.1] {
            // given: a width, the height half of it, a bore that follows both.
            let given = move || {
                let mut sk = Sketch::new();
                let [start, right, top] = frame(&mut sk, w, w / 2.0, j);
                let (width, height) = (sk.add_variable(w), sk.add_variable(j));
                let bore = sk.add_circle(1.0 + j, 1.0, 0.4);
                sk.add_constraint(Constraint::fix_point(PointRef::Center(bore), 1.0, 1.0));
                bound(&mut sk, worth(height, 0.0), w / 2.0, var(width) / 2.0);
                let across = Constraint::distance_x(right, start, 0.0);
                bound(&mut sk, across, w, var(width));
                bound(
                    &mut sk,
                    Constraint::distance_y(top, right, 0.0),
                    w / 2.0,
                    var(height),
                );
                let radius = Radius {
                    circle: bore,
                    radius: 0.0,
                };
                let half = (var(width) - var(height)) / 6.0;
                bound(&mut sk, radius, w / 12.0, half);
                sk.add_constraint(worth(width, w));
                sk
            };
            let id = format!("variable-given-w{w}-j{}", j * 100.0);
            push(id, "variable", Expect::Solve, Box::new(given));
            // area: the sides from what they make together and how they
            // compare.
            let area = move || {
                let mut sk = Sketch::new();
                let [start, right, top] = frame(&mut sk, w, w / 2.0, j);
                let (width, height) = (sk.add_variable(w + j), sk.add_variable(w / 2.0));
                let area = sk.add_variable(0.0);
                sk.add_constraint(worth(area, w * w / 2.0));
                bound(&mut sk, worth(area, 0.0), 0.0, var(width) * var(height));
                bound(&mut sk, worth(width, 0.0), w, var(height) * 2.0);
                let across = Constraint::distance_x(right, start, 0.0);
                bound(&mut sk, across, w, var(width));
                bound(
                    &mut sk,
                    Constraint::distance_y(top, right, 0.0),
                    w / 2.0,
                    var(height),
                );
                sk
            };
            let id = format!("variable-area-w{w}-j{}", j * 100.0);
            push(id, "variable", Expect::Solve, Box::new(area));
            // round: a triangle on a level base by its circumference and what
            // its sides are of each other.
            let round = move || {
                let mut sk = Sketch::new();
                let base = sk.add_line(0.0, 0.0, w + j, 0.0);
                let (left, right) = (PointRef::LineStart(base), PointRef::LineEnd(base));
                sk.add_constraint(Constraint::fix_point(left, 0.0, 0.0));
                sk.add_constraint(Horizontal(base));
                let top = sk.add_point(0.6 * w - j, 0.6 * w + j);
                let [a, b, c, around] = [w, 0.5, 0.0, 0.0].map(|v| sk.add_variable(v));
                let across = Constraint::distance_x(right, left, 0.0);
                bound(&mut sk, across, w, var(a));
                bound(
                    &mut sk,
                    Constraint::point_distance(left, top, 0.0),
                    0.8 * w,
                    var(b),
                );
                bound(
                    &mut sk,
                    Constraint::point_distance(right, top, 0.0),
                    0.7 * w,
                    var(c),
                );
                bound(&mut sk, worth(b, 0.0), 0.8 * w, var(a) * 0.8);
                bound(&mut sk, worth(c, 0.0), 0.7 * w, var(a) * 0.7);
                let rest = var(around) - var(a) - var(b);
                bound(&mut sk, worth(c, 0.0), 0.7 * w, rest);
                sk.add_constraint(worth(around, 2.5 * w));
                sk
            };
            let id = format!("variable-round-w{w}-j{}", j * 100.0);
            push(id, "variable", Expect::Solve, Box::new(round));
        }
    }
    for (id, family, expect, values) in [
        ("under-variable", "under", Expect::Under, vec![]),
        (
            "redundant-variable-twice",
            "redundant",
            Expect::Redundant,
            vec![3.0, 3.0],
        ),
        (
            "conflict-variable-twice",
            "conflict",
            Expect::Conflict,
            vec![3.0, 4.0],
        ),
    ] {
        let build = move || {
            let mut sk = Sketch::new();
            let v = sk.add_variable(3.0);
            for &value in &values {
                sk.add_constraint(worth(v, value));
            }
            sk
        };
        push(id.to_string(), family, expect, Box::new(build));
    }
}

fn push_copy_families(cases: &mut Vec<Case>) {
    let mut push = pusher(cases);
    let full = std::f64::consts::TAU;
    for j in [0.0, 0.1] {
        let tag = format!("j{}", j * 100.0);
        for n in [3usize, 8] {
            // round: holes round a centre, the last of them placed and sized,
            // as far apart as a variable says.
            let build = move || {
                let mut sk = Sketch::new();
                let centre = sk.add_point(1.0, 2.0);
                sk.fix_entity(centre);
                let about = PointRef::Point(centre);
                let seed = sk.add_circle(9.0 + j, 2.0, 1.0);
                let step = sk.add_variable(full / n as f64);
                sk.add_constraint(VariableValue {
                    variable: step,
                    value: full / n as f64,
                });
                let mut last = seed;
                for k in 1..n {
                    let angle_rad = full * k as f64 / n as f64;
                    let (hole, c) = sk.add_copy(seed, By::Turn { about, angle_rad });
                    sk.set_constraint_expression(c, Some(Expr::var(step) * k as f64));
                    last = hole;
                }
                let at = glam::DVec2::new(1.0, 2.0)
                    + glam::DVec2::from_angle(-full / n as f64) * (8.0 + 2.0 * j);
                let held = PointRef::Center(last);
                sk.add_constraint(Constraint::fix_point(held, at.x, at.y));
                sk.add_constraint(Radius {
                    circle: last,
                    radius: 1.0 + j,
                });
                sk
            };
            let id = format!("copy-round-n{n}-{tag}");
            push(id, "copy", Expect::Solve, Box::new(build));
            // row: lines as far apart as a part of a guide that has a length
            // and a slope.
            let build = move || {
                let mut sk = Sketch::new();
                let guide = sk.add_line(0.0, -1.0, 6.0 + j, -1.0);
                let (from, to) = (PointRef::LineStart(guide), PointRef::LineEnd(guide));
                sk.add_constraint(Constraint::fix_point(from, 0.0, -1.0));
                sk.add_constraint(LineLength {
                    line: guide,
                    length: 6.0,
                });
                sk.add_constraint(LineAngle {
                    line: guide,
                    angle_rad: 0.2,
                });
                let seed = sk.add_line(0.0, 0.0, 0.5, 2.0 + j);
                for k in 1..n {
                    let times = k as f64 / (n - 1) as f64;
                    sk.add_copy(seed, By::Move { from, to, times });
                }
                let end = PointRef::LineEnd(seed + n - 1);
                let start = PointRef::LineStart(seed);
                sk.add_constraint(Constraint::fix_point(start, 0.0, 0.0));
                sk.add_constraint(Constraint::fix_point(end, 6.5, 3.2));
                sk
            };
            let id = format!("copy-row-n{n}-{tag}");
            push(id, "copy", Expect::Solve, Box::new(build));
        }
        // mirror: half a profile, a line into an arc, and the other half.
        let build = move || {
            let mut sk = Sketch::new();
            let axis = sk.add_line(0.0, 0.0, 0.0, 5.0);
            sk.fix_entity(axis);
            let line = sk.add_line(0.0, 0.0, 3.0 + j, j);
            let arc = sk.add_arc(3.0, 1.0 + j, 1.0, -0.5 * std::f64::consts::PI, 0.5 + j);
            sk.add_constraint(PointOnLine {
                point: PointRef::LineStart(line),
                line: axis,
            });
            sk.add_constraint(Horizontal(line));
            sk.add_constraint(Coincident(PointRef::LineEnd(line), PointRef::ArcStart(arc)));
            sk.add_constraint(TangentAt {
                a: PointRef::LineEnd(line),
                b: PointRef::ArcStart(arc),
            });
            let [other, back] = [line, arc].map(|e| sk.add_copy(e, By::Mirror(axis)).0);
            // The width is given across both, the radius on the other.
            let ends = (PointRef::LineEnd(line), PointRef::LineEnd(other));
            sk.add_constraint(Constraint::distance_x(ends.0, ends.1, 6.0));
            sk.add_constraint(Radius {
                circle: back,
                radius: 1.0,
            });
            let (end, centre) = (PointRef::ArcStart(back), PointRef::Center(back));
            sk.add_constraint(Constraint::distance_y(end, centre, 0.5_f64.sin()));
            let low = (PointRef::LineEnd(other), PointRef::LineStart(axis));
            sk.add_constraint(Constraint::distance_y(low.0, low.1, 0.2));
            sk
        };
        push(
            format!("copy-mirror-{tag}"),
            "copy",
            Expect::Solve,
            Box::new(build),
        );
        // rigid: two groups, one on the other, each held by what a body is.
        let build = move || {
            let mut sk = Sketch::new();
            let a = [
                sk.add_line(0.0, 0.0, 4.0, 1.0),
                sk.add_line(4.0, 1.0, 2.0, 2.5),
                sk.add_circle(2.0, 1.2, 0.3),
            ];
            let b = [
                sk.add_line(4.0, 1.0, 7.0, 1.5),
                sk.add_arc(6.0, 2.0, 0.8, 0.4, 2.6),
            ];
            sk.add_rigid(&a);
            sk.add_rigid(&b);
            let start = PointRef::LineStart(a[0]);
            sk.add_constraint(Constraint::fix_point(start, j, 0.0));
            sk.add_constraint(LineAngle {
                line: a[0],
                angle_rad: 0.3 + j,
            });
            sk.add_constraint(Coincident(
                PointRef::LineEnd(a[0]),
                PointRef::LineStart(b[0]),
            ));
            sk.add_constraint(Angle {
                l1: a[0],
                l2: b[0],
                angle_rad: 0.4 - j,
            });
            sk
        };
        push(
            format!("copy-rigid-{tag}"),
            "copy",
            Expect::Solve,
            Box::new(build),
        );
    }
    for (id, family, expect, apart) in [
        ("under-rigid", "under", Expect::Under, None),
        (
            "redundant-rigid-distance",
            "redundant",
            Expect::Redundant,
            Some(0.0),
        ),
        (
            "conflict-rigid-distance",
            "conflict",
            Expect::Conflict,
            Some(1.0),
        ),
    ] {
        let build = move || {
            let mut sk = Sketch::new();
            let a = sk.add_line(0.0, 0.0, 3.0, 1.0);
            let b = sk.add_line(1.0, 2.0, 4.0, 4.0);
            sk.add_rigid(&[a, b]);
            if let Some(off) = apart {
                let (p, q) = (PointRef::LineStart(a), PointRef::LineEnd(b));
                let distance = 32.0_f64.sqrt() + off;
                sk.add_constraint(Constraint::point_distance(p, q, distance));
            }
            sk
        };
        push(id.to_string(), family, expect, Box::new(build));
    }
}

fn push_offset_families(cases: &mut Vec<Case>) {
    let mut push = pusher(cases);
    // A box and what is a wall inside of it.
    let walled = |j: f64, round: f64| {
        move || {
            let mut sk = Sketch::new();
            let (w, h, r) = (10.0, 6.0, round);
            let sides = [
                sk.add_line(r, 0.0, w - r + j, j),
                sk.add_line(w, r, w + j, h - r),
                sk.add_line(w - r, h + j, r, h),
                sk.add_line(0.0, h - r, j, r),
            ];
            let mut outline = Vec::new();
            for k in 0..4 {
                let next = PointRef::LineStart(sides[(k + 1) % 4]);
                let end = PointRef::LineEnd(sides[k]);
                outline.push(sides[k]);
                if round == 0.0 {
                    sk.add_constraint(Coincident(end, next));
                    continue;
                }
                let at = [(w - r, r), (w - r, h - r), (r, h - r), (r, r)][k];
                let turn = 0.5 * std::f64::consts::PI;
                let start = (k as f64 - 1.0) * turn;
                let arc = sk.add_arc(at.0, at.1, r, start, start + turn);
                for (p, q) in [
                    (end, PointRef::ArcStart(arc)),
                    (PointRef::ArcEnd(arc), next),
                ] {
                    sk.add_constraint(Coincident(p, q));
                    sk.add_constraint(TangentAt { a: p, b: q });
                }
                if k > 0 {
                    sk.add_constraint(EqualRadius(outline[1], arc));
                }
                outline.push(arc);
            }
            for (k, side) in sides.into_iter().enumerate() {
                sk.add_constraint([Horizontal(side), Vertical(side)][k % 2].clone());
            }
            let is = sk.add_offset(&outline, 1.0);
            let start = PointRef::LineStart(sides[0]);
            sk.add_constraint(Constraint::fix_point(start, r, 0.0));
            // Across the inside, and round the corners of it.
            let per_side = outline.len() / 4;
            let inner = |k: usize| is[k * per_side].0;
            for (k, across) in [(1, w - 2.0), (2, h - 2.0)] {
                sk.add_constraint(PointLineDistance {
                    point: PointRef::LineStart(inner(k + 1)),
                    line: inner(k - 1),
                    distance: if k == 1 { h - 2.0 } else { across + w - h },
                });
            }
            if round > 0.0 {
                sk.add_constraint(Radius {
                    circle: is[1].0,
                    radius: r - 1.0,
                });
            }
            sk
        }
    };
    for j in [0.0, 0.1] {
        let tag = format!("j{}", j * 100.0);
        push(
            format!("offset-sharp-{tag}"),
            "offset",
            Expect::Solve,
            Box::new(walled(j, 0.0)),
        );
        push(
            format!("offset-round-{tag}"),
            "offset",
            Expect::Solve,
            Box::new(walled(j, 2.0)),
        );
        // An arc between two lines, at corners, and what is outside of it.
        let build = move || {
            let mut sk = Sketch::new();
            let a = sk.add_line(-6.0, 1.0, -3.0, 4.0);
            let arc = sk.add_arc(0.0, 0.0, 5.0, 0.9, 2.2 + j);
            let b = sk.add_line(3.0, 4.0, 6.0, 1.0 - j);
            let joints = [
                (PointRef::LineEnd(a), PointRef::ArcEnd(arc)),
                (PointRef::ArcStart(arc), PointRef::LineStart(b)),
            ];
            for (p, q) in joints {
                sk.add_constraint(Coincident(p, q));
            }
            let fixed = [
                (PointRef::LineStart(a), (-6.0, 1.0)),
                (PointRef::LineEnd(a), (-3.0, 4.0)),
                (PointRef::LineStart(b), (3.0, 4.0)),
                (PointRef::LineEnd(b), (6.0, 1.0)),
            ];
            let by = sk.add_variable(1.0);
            let is = sk.add_offset(&[a, arc, b], Expr::var(by));
            for (p, (x, y)) in fixed {
                sk.add_constraint(Constraint::fix_point(p, x, y));
            }
            sk.add_constraint(Radius {
                circle: is[1].0,
                radius: 6.0,
            });
            sk.add_constraint(VariableValue {
                variable: by,
                value: 1.0,
            });
            sk
        };
        push(
            format!("offset-corners-{tag}"),
            "offset",
            Expect::Solve,
            Box::new(build),
        );
    }
    for j in [0.0, 0.1] {
        let tag = format!("j{}", j * 100.0);
        // A band round an ellipse as thick as it takes to touch a line.
        let build = move || {
            let mut sk = Sketch::new();
            let ellipse = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 3.0);
            let line = sk.add_line(-9.0, 4.0, 9.0, 4.0);
            sk.fix_entity(ellipse);
            sk.fix_entity(line);
            let by = sk.add_variable(0.7 + j);
            let band = sk.add_offset(&[ellipse], -Expr::var(by))[0].0;
            let touch = sk.add_contact(band, (0.3 + j, 4.0));
            let touch = PointRef::OnCurve(touch);
            sk.add_constraint(PointOnLine { point: touch, line });
            sk.add_constraint(TangentAt {
                a: touch,
                b: PointRef::LineStart(line),
            });
            sk
        };
        push(
            format!("offset-band-{tag}"),
            "offset",
            Expect::Solve,
            Box::new(build),
        );
        // Inside of a line, a bend, a spline and a line back.
        let build = move || {
            let mut sk = Sketch::new();
            let line = sk.add_line(-4.0, 0.0, 0.0, 0.0);
            let turn = -0.5 * std::f64::consts::PI;
            let bend = sk.add_ellipse_arc((0.0, 3.0), (5.0, 3.0), 3.0, turn, 0.0);
            let controls = [(5.0, 3.0), (4.0, 6.0), (0.0, 4.0), (-2.0, 8.0), (-4.0, 5.0)];
            let top = sk.add_spline(3, &controls);
            let back = sk.add_line(-4.0, 5.0, -4.0, 0.0);
            let outline = [line, bend, top, back];
            outline.iter().for_each(|&e| {
                sk.fix_entity(e);
            });
            let by = sk.add_variable(0.3);
            sk.add_offset(&outline, Expr::var(by));
            sk.add_constraint(VariableValue {
                variable: by,
                value: 0.3 + 2.0 * j,
            });
            sk
        };
        push(
            format!("offset-mixed-{tag}"),
            "offset",
            Expect::Solve,
            Box::new(build),
        );
    }
    // Both radii and what is between them.
    for (id, family, expect, off) in [
        ("redundant-offset", "redundant", Expect::Redundant, 0.0),
        ("conflict-offset", "conflict", Expect::Conflict, 0.5),
    ] {
        let build = move || {
            let mut sk = Sketch::new();
            let circle = sk.add_circle(1.0, 2.0, 5.0);
            let is = sk.add_offset(&[circle], 1.0)[0].0;
            let centre = PointRef::Center(circle);
            for (circle, radius) in [(circle, 5.0), (is, 4.0 + off)] {
                sk.add_constraint(Radius { circle, radius });
            }
            sk.add_constraint(Constraint::fix_point(centre, 1.0, 2.0));
            sk
        };
        push(id.to_string(), family, expect, Box::new(build));
    }
}

// ── the full corpus ─────────────────────────────────────────────────────────

fn generate_all() -> Vec<Case> {
    let mut cases = generate();
    push_fault_families(&mut cases);
    push_contact_families(&mut cases);
    push_ellipse_families(&mut cases);
    push_length_families(&mut cases);
    push_vocabulary_families(&mut cases);
    push_spline_families(&mut cases);
    push_limit_families(&mut cases);
    push_variable_families(&mut cases);
    push_copy_families(&mut cases);
    push_offset_families(&mut cases);
    push_conic_families(&mut cases);
    push_line_distance_families(&mut cases);
    cases
}

/// Distances between lines (C-23): `Constraint::line_distance`, an offset of
/// a line with its ends free, signed to the left of the first.
fn push_line_distance_families(cases: &mut Vec<Case>) {
    let mut push = pusher(cases);
    for j in [0.0, 0.1] {
        let tag = format!("j{}", j * 100.0);
        // A ladder of four rungs, each so far above the one below.
        let build = move || {
            let mut sk = Sketch::new();
            let mut rungs = Vec::new();
            let mut y = 0.0;
            for (k, gap) in [0.0, 1.5, 2.0, 2.5].into_iter().enumerate() {
                y += gap;
                let tilt = j * (k as f64 - 1.5);
                let rung = sk.add_line(j * k as f64, y + j, 6.0 - j, y + tilt);
                if let Some(&below) = rungs.last() {
                    sk.add_constraint(Constraint::line_distance(below, rung, gap));
                    sk.add_constraint(Constraint::distance_x(
                        PointRef::LineStart(rung),
                        PointRef::LineStart(below),
                        0.0,
                    ));
                }
                sk.add_constraint(Constraint::LineLength {
                    line: rung,
                    length: 6.0,
                });
                rungs.push(rung);
            }
            sk.add_constraint(Constraint::fix_point(
                PointRef::LineStart(rungs[0]),
                0.0,
                0.0,
            ));
            sk.add_constraint(Constraint::Horizontal(rungs[0]));
            sk
        };
        push(
            format!("line-distance-ladder-{tag}"),
            "line-distance",
            Expect::Solve,
            Box::new(build),
        );
        // A tilted rectangle whose long sides are 3 apart, the second to the
        // right of the first.
        let build = move || {
            let mut sk = Sketch::new();
            let (c, s) = (30.0_f64.to_radians().cos(), 30.0_f64.to_radians().sin());
            let at = |x: f64, y: f64| (x * c - y * s, x * s + y * c);
            let ((x0, y0), (x1, y1)) = (at(0.0, 0.0), at(8.0, 0.0));
            let ((x2, y2), (x3, y3)) = (at(j, -3.0 + j), at(8.0 - j, -3.0));
            let a = sk.add_line(x0, y0, x1, y1);
            let b = sk.add_line(x2, y2, x3, y3);
            let start = sk.add_line(x0, y0, x2 + j, y2);
            let end = sk.add_line(x1, y1 - j, x3, y3);
            sk.add_constraint(Constraint::fix_point(PointRef::LineStart(a), 0.0, 0.0));
            sk.add_constraint(Constraint::LineAngle {
                line: a,
                angle_rad: 30.0_f64.to_radians(),
            });
            sk.add_constraint(Constraint::LineLength {
                line: a,
                length: 8.0,
            });
            sk.add_constraint(Constraint::line_distance(a, b, -3.0));
            for (cap, from, to) in [
                (start, PointRef::LineStart(a), PointRef::LineStart(b)),
                (end, PointRef::LineEnd(a), PointRef::LineEnd(b)),
            ] {
                sk.add_constraint(Constraint::coincident(PointRef::LineStart(cap), from));
                sk.add_constraint(Constraint::coincident(PointRef::LineEnd(cap), to));
                sk.add_constraint(Constraint::Perpendicular(a, cap));
            }
            sk
        };
        push(
            format!("line-distance-rectangle-{tag}"),
            "line-distance",
            Expect::Solve,
            Box::new(build),
        );
    }
    // Lines a distance apart, and parallel again; and a point of the second
    // as far from the first as something else.
    for (id, family, expect) in [
        ("redundant-line-distance", "redundant", Expect::Redundant),
        ("conflict-line-distance", "conflict", Expect::Conflict),
    ] {
        let conflict = expect == Expect::Conflict;
        let build = move || {
            let mut sk = Sketch::new();
            let a = sk.add_line(0.0, 0.0, 5.0, 0.5);
            let b = sk.add_line(0.5, 2.0, 4.0, 2.6);
            sk.add_constraint(Constraint::line_distance(a, b, 2.0));
            if conflict {
                sk.add_constraint(PointLineDistance {
                    point: PointRef::LineEnd(b),
                    line: a,
                    distance: 2.5,
                });
            } else {
                sk.add_constraint(Constraint::Parallel(a, b));
            }
            // Both held, but for what is in question.
            sk.add_constraint(Constraint::fix_point(PointRef::LineStart(a), 0.0, 0.0));
            sk.add_constraint(Constraint::fix_point(PointRef::LineEnd(a), 5.0, 0.5));
            sk.add_constraint(Constraint::LineLength {
                line: b,
                length: 3.5,
            });
            sk.add_constraint(Constraint::distance_x(
                PointRef::LineStart(b),
                PointRef::LineStart(a),
                0.5,
            ));
            sk
        };
        push(id.to_string(), family, expect, Box::new(build));
    }
}

// ── hyperbolas, parabolas, foci, means ──────────────────────────────────────

/// A piece of the hyperbola of centre `c`, radii `a` and `b` and its axis at
/// `angle`, from `start` to `end`.
fn add_hyperbola(
    sk: &mut Sketch,
    c: (f64, f64),
    (a, b): (f64, f64),
    angle: f64,
    (start, end): (f64, f64),
) -> usize {
    let (sin, cos) = angle.sin_cos();
    sk.add_hyperbola_arc(c, (c.0 + a * cos, c.1 + a * sin), b, start, end)
}

/// The point at `t` of that hyperbola, from its centre.
fn hyperbola_at((a, b): (f64, f64), angle: f64, t: f64) -> glam::DVec2 {
    let u = glam::DVec2::from_angle(angle);
    u * (a * t.cosh()) + u.perp() * (b * t.sinh())
}

/// The point at `t` of the parabola of vertex `v` and focus `f`.
fn parabola_at(v: glam::DVec2, f: glam::DVec2, t: f64) -> glam::DVec2 {
    let d = f - v;
    v + d * (t * t) + d.perp() * (2.0 * t)
}

/// Where the piece of a curve starts and ends, by how far each is beside
/// (`DistanceX`) or above (`DistanceY`) a point: as far as it is from `at`
/// to the points `start` and `end`.
fn hold_ends(
    sk: &mut Sketch,
    curve: usize,
    at: PointRef,
    (start, end): (glam::DVec2, glam::DVec2),
    beside: bool,
) {
    let from = sk.point_coords(at);
    for (end, to) in [
        (PointRef::ArcStart(curve), start),
        (PointRef::ArcEnd(curve), end),
    ] {
        sk.add_constraint(if beside {
            Constraint::distance_x(end, at, to.x - from.x)
        } else {
            Constraint::distance_y(end, at, to.y - from.y)
        });
    }
}

/// Where the piece of `curve` starts and ends, by how long it is along it
/// to either from `middle`, a point of it between them: as long as on
/// `exact`, which has the curve as entity `curve` too. (A length along it can
/// be anything, as a distance beside or above a point cannot: a dimension
/// doubled is still one it can have.)
fn hold_lengths(sk: &mut Sketch, exact: &Sketch, curve: usize, middle: PointRef) {
    let params = exact.params_snapshot();
    for (from, to) in [
        (PointRef::ArcStart(curve), middle),
        (middle, PointRef::ArcEnd(curve)),
    ] {
        let length = CurveLength {
            from,
            to,
            length: 0.0,
        };
        let length = length.measure(&params, &exact.entities).expect("a length");
        sk.add_constraint(CurveLength { from, to, length });
    }
}

fn push_conic_families(cases: &mut Vec<Case>) {
    use glam::DVec2;
    let mut push = pusher(cases);

    // sized: the centre held, both radii, the tilt and how long it is to
    // either end from its vertex given.
    for a in [2.0, 5.0] {
        for flat in [0.5, 1.5] {
            for j in [0.0, 0.1] {
                let build = move || {
                    let mut sk = Sketch::new();
                    let (radii, angle, ends) = ((a, a * flat), 0.3, (-0.6, 0.9));
                    let mut exact = Sketch::new();
                    add_hyperbola(&mut exact, (1.0, -2.0), radii, angle, ends);
                    let drawn = (a * (1.0 + j), a * flat * (1.0 - j));
                    let h = add_hyperbola(&mut sk, (1.0, -2.0), drawn, angle - j, (-0.5, 1.0));
                    sk.add_constraint(Constraint::fix_point(PointRef::Center(h), 1.0, -2.0));
                    sk.add_constraint(MajorRadius {
                        ellipse: h,
                        radius: a,
                    });
                    sk.add_constraint(MinorRadius {
                        ellipse: h,
                        radius: a * flat,
                    });
                    sk.add_constraint(tilt(h, a * angle.sin()));
                    hold_lengths(&mut sk, &exact, h, PointRef::MajorEnd(h));
                    sk
                };
                let id = format!("hyperbola-sized-a{a}-f{flat}-j{}", j * 100.0);
                push(id, "hyperbola", Expect::Solve, Box::new(build));
            }
        }
    }

    // foci: drawn through its two foci and a point.
    for (a, b) in [(2.0, 1.5), (2.0, 4.0), (3.0, 1.5), (3.0, 4.0)] {
        let build = move || {
            let mut sk = Sketch::new();
            let focal = f64::hypot(a, b);
            let h = add_hyperbola(&mut sk, (0.3, 0.2), (a * 0.8, b * 1.2), 0.1, (-1.0, 1.0));
            let (f1, f2) = (sk.add_point(-focal, 0.0), sk.add_point(focal, 0.0));
            sk.fix_entity(f1);
            sk.fix_entity(f2);
            sk.add_constraint(Constraint::coincident(PointRef::Focus(h), f2));
            sk.add_constraint(SymmetricPoint {
                p1: PointRef::Point(f1),
                p2: PointRef::Point(f2),
                about: PointRef::Center(h),
            });
            let through = hyperbola_at((a, b), 0.0, 0.8);
            let c = sk.add_contact(h, through + DVec2::new(0.1, -0.1));
            sk.add_constraint(Constraint::fix_point(
                PointRef::OnCurve(c),
                through.x,
                through.y,
            ));
            let ends = [-0.5, 1.2].map(|t| hyperbola_at((a, b), 0.0, t));
            hold_ends(&mut sk, h, PointRef::Point(f1), (ends[0], ends[1]), false);
            sk
        };
        push(
            format!("hyperbola-foci-a{a}-b{b}"),
            "hyperbola",
            Expect::Solve,
            Box::new(build),
        );
    }

    // tangent: a level one of a given major radius touching a held line,
    // which gives it its minor radius.
    for (b, t) in [(1.5, 0.7), (3.5, 1.3)] {
        let build = move || {
            let mut sk = Sketch::new();
            let a = 2.0;
            let (touch, way) = (
                hyperbola_at((a, b), 0.0, t),
                DVec2::new(a * t.sinh(), b * t.cosh()),
            );
            // (Touching it off its middle, which is a stronger relation.)
            let (from, to) = (touch - way * 0.6, touch + way * 1.4);
            let line = sk.add_line(from.x, from.y, to.x, to.y);
            sk.fix_entity(line);
            let h = add_hyperbola(&mut sk, (0.0, 0.0), (a, b * 0.8), 0.0, (-0.4, t + 0.5));
            sk.add_constraint(Constraint::fix_point(PointRef::Center(h), 0.0, 0.0));
            sk.add_constraint(HorizontalPoints(PointRef::Center(h), PointRef::MajorEnd(h)));
            sk.add_constraint(MajorRadius {
                ellipse: h,
                radius: a,
            });
            let c = sk.add_contact(h, touch);
            sk.add_constraint(PointOnLine {
                point: PointRef::OnCurve(c),
                line,
            });
            sk.add_constraint(TangentAt {
                a: PointRef::OnCurve(c),
                b: PointRef::LineStart(line),
            });
            let ends = [-0.4, t + 0.5].map(|t| hyperbola_at((a, b), 0.0, t));
            hold_ends(&mut sk, h, PointRef::Center(h), (ends[0], ends[1]), false);
            sk
        };
        push(
            format!("hyperbola-tangent-b{b}"),
            "hyperbola",
            Expect::Solve,
            Box::new(build),
        );
    }

    // sized: the vertex held, the focal length, the tilt and how long it is
    // to either end from the vertex given.
    for focal in [0.5, 2.0] {
        for degrees in [10.0, -20.0] {
            for j in [0.0, 0.1] {
                let build = move || {
                    let mut sk = Sketch::new();
                    let v = DVec2::new(-1.0, 2.0);
                    let axis = DVec2::from_angle(f64::to_radians(90.0 + degrees));
                    let f = v + axis * focal;
                    let mut exact = Sketch::new();
                    exact.add_parabola_arc(v, f, -1.0, 0.7);
                    let drawn = v + DVec2::from_angle(f64::to_radians(90.0 + degrees) + j)
                        * focal
                        * (1.0 + j);
                    let p = sk.add_parabola_arc(v, drawn, -1.2, 0.8);
                    sk.add_constraint(Constraint::fix_point(PointRef::Vertex(p), v.x, v.y));
                    sk.add_constraint(Constraint::point_distance(
                        PointRef::Vertex(p),
                        PointRef::Focus(p),
                        focal,
                    ));
                    sk.add_constraint(Constraint::distance_x(
                        PointRef::Focus(p),
                        PointRef::Vertex(p),
                        f.x - v.x,
                    ));
                    hold_lengths(&mut sk, &exact, p, PointRef::Vertex(p));
                    sk
                };
                let id = format!("parabola-sized-f{focal}-a{degrees}-j{}", j * 100.0);
                push(id, "parabola", Expect::Solve, Box::new(build));
            }
        }
    }

    // through: its vertex held, through two held points.
    for (k, focal) in [0.6, 1.0, 1.8].into_iter().enumerate() {
        let build = move || {
            let mut sk = Sketch::new();
            let v = DVec2::new(1.0, 1.0);
            let f = v + DVec2::from_angle(1.2 + 0.3 * k as f64) * focal;
            let mut exact = Sketch::new();
            exact.add_parabola_arc(v, f, -1.5, 1.5);
            let p = sk.add_parabola_arc(v, v + (f - v) * 1.15, -1.4, 1.6);
            sk.add_constraint(Constraint::fix_point(PointRef::Vertex(p), v.x, v.y));
            for t in [-1.0, 1.4] {
                let at = parabola_at(v, f, t);
                let c = sk.add_contact(p, at + DVec2::new(0.05, 0.05));
                sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(c), at.x, at.y));
            }
            hold_lengths(&mut sk, &exact, p, PointRef::Vertex(p));
            sk
        };
        push(
            format!("parabola-through-f{focal}"),
            "parabola",
            Expect::Solve,
            Box::new(build),
        );
    }

    // dish: its axis upright, through a held point, a line of a given length
    // leaving it there along it; and one with the focal length of another.
    for x in [2.0, 5.0] {
        let build = move || {
            let mut sk = Sketch::new();
            let p = sk.add_parabola_arc((0.0, 0.0), (0.2, 1.3), -2.0, 2.0);
            sk.add_constraint(Constraint::fix_point(PointRef::Vertex(p), 0.0, 0.0));
            sk.add_constraint(VerticalPoints(PointRef::Vertex(p), PointRef::Focus(p)));
            let y = x * x / 8.0;
            let touch = sk.add_contact(p, (x, y));
            sk.add_constraint(Constraint::fix_point(PointRef::OnCurve(touch), x, y));
            let line = sk.add_line(x - 0.2, y + 0.1, x + 1.0, y + 0.9);
            let (a, b) = (PointRef::OnCurve(touch), PointRef::LineStart(line));
            sk.add_constraint(Coincident(a, b));
            sk.add_constraint(TangentAt { a, b });
            sk.add_constraint(LineLength { line, length: 2.0 });
            let f = DVec2::new(0.0, 2.0);
            let ends = (
                parabola_at(DVec2::ZERO, f, 1.0),
                parabola_at(DVec2::ZERO, f, -1.5),
            );
            hold_ends(&mut sk, p, PointRef::Vertex(p), ends, true);
            sk
        };
        push(
            format!("parabola-dish-x{x}"),
            "parabola",
            Expect::Solve,
            Box::new(build),
        );
        let build = move || {
            let mut sk = Sketch::new();
            let one = sk.add_parabola_arc((0.0, 0.0), (0.0, x / 2.0), -1.0, 1.0);
            sk.fix_entity(one);
            let v = DVec2::new(4.0, 1.0);
            let other = sk.add_parabola_arc(v, (4.3, 1.0 - x / 2.2), -1.0, 1.0);
            sk.add_constraint(Constraint::fix_point(PointRef::Vertex(other), v.x, v.y));
            sk.add_constraint(VerticalPoints(
                PointRef::Vertex(other),
                PointRef::Focus(other),
            ));
            sk.add_constraint(EqualFocalLength(one, other));
            let f = v - DVec2::Y * (x / 2.0);
            let ends = (parabola_at(v, f, -0.8), parabola_at(v, f, 1.1));
            hold_ends(&mut sk, other, PointRef::Vertex(other), ends, true);
            sk
        };
        push(
            format!("parabola-equal-x{x}"),
            "parabola",
            Expect::Solve,
            Box::new(build),
        );
    }

    // gardener: an ellipse through its two foci and a point.
    for (c, through) in [(4.0, (0.0, 3.0)), (3.0, (2.0, 2.5)), (1.0, (-1.5, -1.2))] {
        let build = move || {
            let mut sk = Sketch::new();
            let e = sk.add_ellipse((0.3, 0.1), (c + 0.8, 0.6), 1.2);
            let (f1, f2) = (sk.add_point(-c, 0.0), sk.add_point(c, 0.0));
            sk.fix_entity(f1);
            sk.fix_entity(f2);
            sk.add_constraint(Constraint::coincident(PointRef::Focus(e), f2));
            sk.add_constraint(SymmetricPoint {
                p1: PointRef::Point(f1),
                p2: PointRef::Point(f2),
                about: PointRef::Center(e),
            });
            let near = DVec2::from(through) * 1.05;
            let on = sk.add_contact(e, near);
            sk.add_constraint(Constraint::fix_point(
                PointRef::OnCurve(on),
                through.0,
                through.1,
            ));
            sk
        };
        push(
            format!("focus-gardener-c{c}"),
            "focus",
            Expect::Solve,
            Box::new(build),
        );
    }

    // mean: the corner of a triangle on a held base that puts its centre of
    // gravity where it is to be, of equal weights and of others.
    for (k, weights) in [vec![], vec![1.0, 1.0, 2.0], vec![3.0, 1.0, 0.5]]
        .into_iter()
        .enumerate()
    {
        let build = move || {
            let mut sk = Sketch::new();
            let base = sk.add_line(0.0, 0.0, 6.0, 0.0);
            sk.fix_entity(base);
            let top = sk.add_point(2.0 + k as f64, 4.0);
            let mean = sk.add_point(2.4, 1.5);
            sk.fix_entity(mean);
            sk.add_constraint(Centroid {
                point: PointRef::Point(mean),
                of: vec![
                    PointRef::LineStart(base),
                    PointRef::LineEnd(base),
                    PointRef::Point(top),
                ],
                weights: weights.clone(),
            });
            sk
        };
        push(
            format!("centroid-triangle-{k}"),
            "centroid",
            Expect::Solve,
            Box::new(build),
        );
    }

    // under: a point that slides along a held hyperbola, and a parabola that
    // has everything but its turn and its ends.
    for t in [-0.8, 1.1] {
        let build = move || {
            let mut sk = Sketch::new();
            let h = add_hyperbola(&mut sk, (1.0, 2.0), (2.0, 1.5), 0.3, (-1.0, 1.0));
            sk.fix_entity(h);
            let at = DVec2::new(1.0, 2.0) + hyperbola_at((2.0, 1.5), 0.3, t);
            let c = sk.add_contact(h, at);
            let p = sk.add_point(at.x, at.y);
            sk.add_constraint(Coincident(PointRef::OnCurve(c), PointRef::Point(p)));
            sk
        };
        push(
            format!("under-contact-hyperbola-t{t}"),
            "under",
            Expect::Under,
            Box::new(build),
        );
    }
    let build = || {
        let mut sk = Sketch::new();
        let p = sk.add_parabola_arc((1.0, 1.0), (1.5, 2.0), -1.0, 1.0);
        sk.add_constraint(Constraint::fix_point(PointRef::Vertex(p), 1.0, 1.0));
        sk.add_constraint(Constraint::point_distance(
            PointRef::Vertex(p),
            PointRef::Focus(p),
            1.2,
        ));
        sk
    };
    push(
        "under-parabola-turns".into(),
        "under",
        Expect::Under,
        Box::new(build),
    );

    // conflict / redundant: the focal length of a parabola given twice, by a
    // distance and as that of another; the major radius of a hyperbola and
    // the distance it is; a mean of two points and the middle of the line
    // between them, a held line.
    for (kind, off, expect) in [
        ("conflict", 1.0, Expect::Conflict),
        ("redundant", 0.0, Expect::Redundant),
    ] {
        let build = move || {
            let mut sk = Sketch::new();
            let one = sk.add_parabola_arc((0.0, 0.0), (0.0, 1.5), -1.0, 1.0);
            sk.fix_entity(one);
            let other = sk.add_parabola_arc((3.0, 0.0), (3.1, 1.4), -1.0, 1.0);
            sk.add_constraint(EqualFocalLength(one, other));
            sk.add_constraint(Constraint::point_distance(
                PointRef::Vertex(other),
                PointRef::Focus(other),
                1.5 + off,
            ));
            sk
        };
        push(
            format!("{kind}-focal-length"),
            kind,
            expect,
            Box::new(build),
        );
        let build = move || {
            let mut sk = Sketch::new();
            let h = add_hyperbola(&mut sk, (0.0, 0.0), (2.0, 1.0), 0.2, (-1.0, 1.0));
            sk.add_constraint(MajorRadius {
                ellipse: h,
                radius: 2.0,
            });
            sk.add_constraint(Constraint::point_distance(
                PointRef::Center(h),
                PointRef::MajorEnd(h),
                2.0 + off,
            ));
            sk
        };
        push(
            format!("{kind}-hyperbola-major-radius"),
            kind,
            expect,
            Box::new(build),
        );
        let build = move || {
            let mut sk = Sketch::new();
            let line = sk.add_line(0.0, 0.0, 4.0, 2.0);
            sk.fix_entity(line);
            let m = sk.add_point(2.0, 1.0);
            sk.add_constraint(Midpoint {
                point: PointRef::Point(m),
                line,
            });
            sk.add_constraint(Centroid {
                point: PointRef::Point(m),
                of: vec![PointRef::LineStart(line), PointRef::LineEnd(line)],
                weights: vec![1.0, 1.0 + off],
            });
            sk
        };
        push(
            format!("{kind}-centroid-midpoint"),
            kind,
            expect,
            Box::new(build),
        );
    }
}

// ── manifest ────────────────────────────────────────────────────────────────

fn manifest_json(cases: &[Case]) -> serde_json::Value {
    json!({
        "generator": "gcs corpus v1 (fixed-seed, deterministic)",
        "count": cases.len(),
        "cases": cases.iter().map(|c| c.metadata()).collect::<Vec<_>>(),
    })
}

fn manifest_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/corpus/manifest.json")
}

/// Regenerate and overwrite `tests/corpus/manifest.json` (run explicitly
/// after changing the generator):
/// `cargo test -p gcs --test corpus -- --ignored --nocapture write_corpus_manifest`
#[test]
#[ignore]
fn write_corpus_manifest() {
    let cases = generate_all();
    let json = serde_json::to_string_pretty(&manifest_json(&cases)).expect("manifest json");
    std::fs::create_dir_all(manifest_path().parent().unwrap()).expect("mkdir");
    std::fs::write(manifest_path(), json.clone() + "\n").expect("write manifest");
    println!("wrote {} cases to {:?}", cases.len(), manifest_path());
}

/// The committed manifest must equal what the generator produces today —
/// generator drift without a manifest refresh is a review-visible diff.
#[test]
fn corpus_manifest_matches_generated() {
    let cases = generate_all();
    assert!(
        cases.len() >= MIN_CORPUS_SIZE,
        "corpus shrank to {} cases (need >= {MIN_CORPUS_SIZE})",
        cases.len()
    );
    let committed = std::fs::read_to_string(manifest_path())
        .expect("tests/corpus/manifest.json missing — run the ignored write_corpus_manifest test");
    // Compare modulo line endings: a checkout that predates `.gitattributes`
    // (or overrides it) can carry CRLF.
    let committed = committed.replace("\r\n", "\n");
    let expected = serde_json::to_string_pretty(&manifest_json(&cases)).expect("json") + "\n";
    assert_eq!(committed, expected, "manifest drifted from the generator");
}

// ── the planegcs comparison export (roadmap M5.3) ───────────────────────────

fn planegcs_export_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/corpus/planegcs_export.json")
}

/// Solver-neutral point reference: `[entity_id, pos]` with FreeCAD's
/// point-position convention (1 = start, 2 = end, 3 = center; a Point
/// entity is pos 1).
fn point_ref_json(p: &PointRef) -> serde_json::Value {
    use PointRef::*;
    match p {
        Point(id) => serde_json::json!([id, 1]),
        LineStart(id) => serde_json::json!([id, 1]),
        LineEnd(id) => serde_json::json!([id, 2]),
        Center(id) => serde_json::json!([id, 3]),
        ArcStart(id) => serde_json::json!([id, 4]),
        ArcEnd(id) => serde_json::json!([id, 5]),
        MajorEnd(_)
        | MinorEnd(_)
        | Vertex(_)
        | Focus(_)
        | Control { .. }
        | SplineStart(_)
        | SplineEnd(_)
        | OnCurve(_) => {
            unreachable!("a constraint on {p:?} is not exported")
        }
    }
}

/// One constraint in the neutral export schema. Only the kinds the corpus
/// actually generates are mapped; anything else exports as `Unsupported`
/// (the comparison driver skips and counts those cases), and so does any
/// constraint on a contact, an axis end of an ellipse or a point of a spline,
/// which the neutral schema has no point for.
fn constraint_json(c: &Constraint) -> serde_json::Value {
    use serde_json::json;
    use Constraint::*;
    let unsupported = || {
        let variant = format!("{c:?}");
        let variant = variant.split(['(', ' ', '{']).next().unwrap_or("Unknown");
        json!({"kind": "Unsupported", "variant": variant})
    };
    let no_point = |(_, kinds): &(usize, &[EntityKind])| {
        let first = kinds.first();
        [
            EntityKind::Contact,
            EntityKind::Ellipse,
            EntityKind::ParabolaArc,
            EntityKind::Spline,
        ]
        .iter()
        .any(|kind| first == Some(kind))
    };
    if c.references().iter().any(no_point) {
        return unsupported();
    }
    match c {
        Fixed { point, x, y } => {
            json!({"kind": "Fixed", "point": point_ref_json(point), "x": x, "y": y})
        }
        Coincident(p1, p2) => {
            json!({"kind": "Coincident", "p1": point_ref_json(p1), "p2": point_ref_json(p2)})
        }
        Horizontal(l) => json!({"kind": "Horizontal", "line": l}),
        Vertical(l) => json!({"kind": "Vertical", "line": l}),
        LineLength { line, length } => json!({"kind": "LineLength", "line": line, "value": length}),
        DistanceX { p1, p2, distance } => {
            json!({"kind": "DistanceX", "p1": point_ref_json(p1), "p2": point_ref_json(p2), "value": distance})
        }
        DistanceY { p1, p2, distance } => {
            json!({"kind": "DistanceY", "p1": point_ref_json(p1), "p2": point_ref_json(p2), "value": distance})
        }
        Radius { circle, radius } => json!({"kind": "Radius", "circle": circle, "value": radius}),
        Diameter { circle, diameter } => {
            json!({"kind": "Diameter", "circle": circle, "value": diameter})
        }
        Midpoint { point, line } => {
            json!({"kind": "Midpoint", "point": point_ref_json(point), "line": line})
        }
        Tangent { circle, line } => json!({"kind": "Tangent", "circle": circle, "line": line}),
        PointOnCircle { point, circle } => {
            json!({"kind": "PointOnCircle", "point": point_ref_json(point), "circle": circle})
        }
        SymmetricPoint { p1, p2, about } => {
            json!({"kind": "SymmetricPoint", "p1": point_ref_json(p1), "p2": point_ref_json(p2), "about": point_ref_json(about)})
        }
        Parallel(l1, l2) => json!({"kind": "Parallel", "l1": l1, "l2": l2}),
        Perpendicular(l1, l2) => json!({"kind": "Perpendicular", "l1": l1, "l2": l2}),
        Angle { l1, l2, angle_rad } => {
            json!({"kind": "Angle", "l1": l1, "l2": l2, "angle": angle_rad})
        }
        // planegcs picks the nearest tangency branch from the authored
        // geometry, so the external/internal hint rides along for the
        // report but the solve does not need it.
        CircleCircleTangent { c1, c2, external } => {
            json!({"kind": "Tangent", "circle": c1, "circle2": c2, "external": external})
        }
        PointDistance { p1, p2, distance } => {
            json!({"kind": "PointDistance", "p1": point_ref_json(p1), "p2": point_ref_json(p2), "value": distance})
        }
        _ => unsupported(),
    }
}

/// Export the whole corpus to `tests/corpus/planegcs_export.json`, in
/// terms no solver owns, for comparisons with other solvers:
/// `tools/vs-planegcs/compare.py` rebuilds every case it can on planegcs,
/// `tools/vs-ezpz` on ezpz (see `benches/BASELINE.md`). Each entity has its
/// parameters, and which of them are held where any is (`fixed`). Run
/// explicitly:
/// `cargo test -p gcs --test corpus -- --ignored --nocapture write_planegcs_export`
#[test]
#[ignore]
fn write_planegcs_export() {
    let cases = generate_all();
    let mut exported = Vec::with_capacity(cases.len());
    for case in &cases {
        let sk = (case.build)();
        let entities: Vec<serde_json::Value> = sk
            .entities
            .iter()
            .enumerate()
            .map(|(id, e)| {
                let mut entity = serde_json::json!({
                    "id": id,
                    "kind": format!("{:?}", e.kind).to_lowercase(),
                    "params": sk.entity_params(id),
                });
                // Which of its parameters are held (`fix_entity`,
                // `fix_param`), where any is: those are no unknowns.
                let held: Vec<bool> = (e.param_start..e.param_start + e.param_count())
                    .map(|k| sk.is_param_fixed(k))
                    .collect();
                if held.contains(&true) {
                    entity["fixed"] = held.into();
                }
                entity
            })
            .collect();
        let expression = serde_json::json!({"kind": "Unsupported", "variant": "Expression"});
        let constraints: Vec<serde_json::Value> = (0..sk.constraints_len())
            .map(|c| match sk.constraint_expression(c) {
                Some(_) => expression.clone(),
                None => constraint_json(&sk.constraints()[c]),
            })
            .collect();
        exported.push(serde_json::json!({
            "id": case.id,
            "family": case.family,
            "expect": case.expect.as_str(),
            "entities": entities,
            "constraints": constraints,
        }));
    }
    let json = serde_json::to_string_pretty(&serde_json::json!({
        "generator": "gcs corpus planegcs export v2 (fixed-seed, deterministic; held parameters as `fixed`)",
        "count": exported.len(),
        "cases": exported,
    }))
    .expect("export json");
    std::fs::write(planegcs_export_path(), json + "\n").expect("write export");
    println!(
        "wrote {} cases to {:?}",
        exported.len(),
        planegcs_export_path()
    );
}

// ── the metrics gate ────────────────────────────────────────────────────────

/// Run every corpus case through diagnose + solve (+ the M4-style
/// drift-and-recover round trip) and enforce the red-lines: convergence
/// 100%, conflict recall 1.0 / precision 1.0, redundant detection 1.0,
/// under-DOF detection 1.0, no-hysteresis violations 0. A JSON report
/// lands in the target tmp dir.
#[test]
fn corpus_metrics_within_thresholds() {
    let t_start = std::time::Instant::now();
    let cases = generate_all();
    assert!(
        cases.len() >= MIN_CORPUS_SIZE,
        "corpus shrank to {} cases",
        cases.len()
    );

    let (mut n_solve, mut n_under, mut n_conflict, mut n_redundant, mut n_singular) =
        (0, 0, 0, 0, 0);
    let mut singular_flagged = 0usize;
    let mut singular_surfaced = 0usize;
    let (mut converged, mut conflicts_flagged, mut false_conflicts) = (0, 0, 0);
    let (mut redundant_flagged, mut under_flagged) = (0, 0);
    let mut solve_dof_violations = 0usize;
    let (mut round_trips, mut hysteresis_violations, mut branch_flips) = (0usize, 0usize, 0usize);
    let (mut worst_drift, mut worst_hard_drift) = (0.0_f64, 0.0_f64);
    let mut slowest_ms: (f64, String) = (0.0, String::new());

    for case in &cases {
        let t0 = std::time::Instant::now();
        let mut sk = (case.build)();
        let d = sk.diagnose();
        let has_conflict = !d.conflicting.is_empty();

        match case.expect {
            Expect::Conflict => {
                n_conflict += 1;
                if has_conflict {
                    conflicts_flagged += 1;
                } else {
                    println!("MISSED CONFLICT on {}: {:?}", case.id, d);
                }
                // The solve may thrash — the sketcher fail-fasts before it.
            }
            Expect::Solve => {
                n_solve += 1;
                if has_conflict {
                    false_conflicts += 1;
                    println!("FALSE CONFLICT on {}: {:?}", case.id, d.conflicting);
                }
                if d.dof != 0 {
                    solve_dof_violations += 1;
                    println!("SOLVE CASE WITH DOF {} on {}", d.dof, case.id);
                }
                let r = sk.solve();
                if r.converged {
                    converged += 1;
                } else {
                    println!("NOT CONVERGED on {}: residual {}", case.id, r.residual);
                }
                // Soft probe: red-line. Hard probe: report-only signal.
                // Both need a rigid (dof 0) system to be well-posed.
                if d.dof == 0 {
                    drift_recover_check(
                        case,
                        &mut sk,
                        0.05,
                        &mut round_trips,
                        &mut hysteresis_violations,
                        &mut worst_drift,
                    );
                    drift_recover_check(
                        case,
                        &mut sk,
                        3.0,
                        &mut round_trips,
                        &mut branch_flips,
                        &mut worst_hard_drift,
                    );
                }
            }
            Expect::Under => {
                n_under += 1;
                if has_conflict {
                    false_conflicts += 1;
                    println!("FALSE CONFLICT on {}: {:?}", case.id, d.conflicting);
                }
                if d.dof > 0 {
                    under_flagged += 1;
                } else {
                    println!("NO DOF on under-constrained {}: {:?}", case.id, d);
                }
                let r = sk.solve();
                if r.converged {
                    converged += 1;
                } else {
                    println!("NOT CONVERGED on {}: residual {}", case.id, r.residual);
                }
            }
            Expect::Singular => {
                n_singular += 1;
                if has_conflict {
                    false_conflicts += 1;
                    println!("FALSE CONFLICT on {}: {:?}", case.id, d.conflicting);
                }
                if d.dof != 0 {
                    singular_flagged += 1;
                }
                let r = sk.solve();
                if r.converged {
                    converged += 1;
                } else {
                    println!("NOT CONVERGED on {}: residual {}", case.id, r.residual);
                }
                // The tolerate-and-warn channel: at the SOLVED configuration
                // the rank-deficient rows must surface as dependent-but-
                // consistent (the sketch_singular warning's raw signal),
                // and the v2 dependency groups must name the whole
                // relation.
                let post = sk.diagnose();
                if (!post.redundant.is_empty() || !post.partially_redundant.is_empty())
                    && !post.dependency_groups.is_empty()
                {
                    singular_surfaced += 1;
                } else {
                    println!(
                        "SINGULAR NOT SURFACED on {}: groups {:?} redundant {:?}",
                        case.id, post.dependency_groups, post.redundant
                    );
                }
            }
            Expect::Redundant => {
                n_redundant += 1;
                if !d.redundant.is_empty() && !has_conflict {
                    redundant_flagged += 1;
                } else {
                    println!("REDUNDANT MISS on {}: {:?}", case.id, d);
                }
                if has_conflict {
                    false_conflicts += 1;
                }
                let r = sk.solve();
                if r.converged {
                    converged += 1;
                } else {
                    println!("NOT CONVERGED on {}: residual {}", case.id, r.residual);
                }
            }
        }
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        if ms > slowest_ms.0 {
            slowest_ms = (ms, case.id.clone());
        }
    }

    let solvable = n_solve + n_under + n_redundant + n_singular;
    let convergence_rate = converged as f64 / solvable as f64;
    let conflict_recall = conflicts_flagged as f64 / n_conflict as f64;
    let conflict_precision = 1.0 - false_conflicts as f64 / (cases.len() - n_conflict) as f64;
    let redundant_rate = redundant_flagged as f64 / n_redundant as f64;
    let under_dof_rate = under_flagged as f64 / n_under as f64;
    let hysteresis_rate = 1.0 - hysteresis_violations as f64 / round_trips.max(1) as f64;

    println!(
        "corpus: {} cases in {:.1?} (slowest {} {:.0} ms)",
        cases.len(),
        t_start.elapsed(),
        slowest_ms.1,
        slowest_ms.0
    );
    println!(
        "convergence {convergence_rate:.4} | conflict recall {conflict_recall:.4} precision {conflict_precision:.4} | redundant {redundant_rate:.4} | under-dof {under_dof_rate:.4} | singular surfaced {singular_surfaced}/{n_singular} | no-hysteresis {hysteresis_rate:.4} (round trips {round_trips}, worst drift {worst_drift:.2e})"
    );

    // Red-lines (exact — the corpus and the solver are deterministic).
    assert_eq!(convergence_rate, 1.0, "convergence rate below 1.0");
    assert_eq!(conflict_recall, 1.0, "a conflict escaped diagnosis");
    assert_eq!(conflict_precision, 1.0, "false conflicts flagged");
    assert_eq!(redundant_rate, 1.0, "redundant rows missed");
    assert_eq!(under_dof_rate, 1.0, "under-constrained cases without DOF");
    assert_eq!(solve_dof_violations, 0, "Solve-labeled cases must be rigid");
    assert_eq!(
        singular_flagged, n_singular,
        "every exact-tangency case must diagnose its rank deficiency"
    );
    assert_eq!(
        singular_surfaced, n_singular,
        "every exact-tangency case must surface the singular set at the solved pose"
    );
    assert_eq!(
        hysteresis_violations, 0,
        "no-hysteresis round trips regressed"
    );
    assert!(
        t_start.elapsed().as_secs() < 120,
        "corpus run took {:?} — performance regression?",
        t_start.elapsed()
    );

    let report = json!({
        "cases": cases.len(),
        "convergence_rate": convergence_rate,
        "conflict_recall": conflict_recall,
        "conflict_precision": conflict_precision,
        "redundant_detection_rate": redundant_rate,
        "under_dof_rate": under_dof_rate,
        "singular_surfaced": singular_surfaced,
        "singular_cases": n_singular,
        "round_trips": round_trips,
        "hysteresis_violations": hysteresis_violations,
        "worst_round_trip_drift_soft": worst_drift,
        "worst_round_trip_drift_hard": worst_hard_drift,
        "hard_branch_flips": branch_flips,
        "slowest_case_ms": slowest_ms.0,
        "slowest_case": slowest_ms.1,
        "total_seconds": t_start.elapsed().as_secs_f64(),
    });
    // Cargo sets this for integration tests at compile time only.
    if let Some(dir) = option_env!("CARGO_TARGET_TMPDIR") {
        let path = std::path::Path::new(dir).join("gcs_corpus_report.json");
        let _ = std::fs::write(&path, serde_json::to_string_pretty(&report).unwrap());
        println!("report: {:?}", path);
    }
}

/// The M4 no-hysteresis probe, corpus-wide: drift every parameter hard,
/// re-solve, and the case must return to its configuration within the
/// contract tolerance.
/// The M4 no-hysteresis probe, corpus-wide. Two amplitudes:
///
/// - **soft** (`amp` 0.05, red-line): a perturbation inside the solution
///   basin — re-solve MUST return to the same configuration within the
///   contract tolerance. This is the robustness half of the M4 contract.
/// - **hard** (`amp` 3.0, report-only): an arbitrary excursion that may
///   legitimately cross branch boundaries of multi-solution systems
///   (mirrored rectangles etc.). Measured as the branch-stability rate —
///   a signal, not a contract: DCM's persistence promise covers dimension
///   round trips (enforced in tests/persistence.rs), not arbitrary
///   re-entry from anywhere in parameter space.
fn drift_recover_check(
    case: &Case,
    sk: &mut Sketch,
    amp: f64,
    round_trips: &mut usize,
    violations: &mut usize,
    worst_drift: &mut f64,
) {
    let before = sk.params_snapshot();
    // Mask-aware drift: fixed parameters (e.g. a pinned circle center)
    // must NOT move — set_params would silently re-position fixed
    // geometry and the "recovered" state would legitimately follow it.
    sk.drift_free_params(amp, 0x5EED ^ (before.len() as u64).wrapping_mul(31));
    let r1 = sk.solve();
    if !r1.converged {
        *violations += 1;
        println!(
            "{}: re-solve after drift(amp={amp}) did not converge",
            case.id
        );
        sk.set_params(before);
        return;
    }
    let worst = before
        .iter()
        .zip(sk.params_snapshot().iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    // Restore the base state so the next probe (hard amplitude) starts
    // from the same configuration.
    sk.set_params(before);
    *round_trips += 1;
    *worst_drift = worst_drift.max(worst);
    let tol = round_trip_tol(case.family);
    if worst > tol {
        *violations += 1;
        println!(
            "{}: round-trip drift {worst:.3e} (amp={amp}, tol {tol:.0e})",
            case.id
        );
    }
}

/// What each entity of a case should report (P4.1), from how its family
/// is built rather than from what the solver says: after the solve for
/// every case but the conflicting ones, which are looked at as authored.
fn expected_entity_status(case: &Case, sk: &Sketch) -> Vec<Option<EntityStatus>> {
    use EntityStatus::*;
    let n = sk.entities.len();
    let all = |state| vec![Some(state); n];
    let id = case.id.as_str();
    if let Some(drop) = id
        .strip_prefix("under-margin-")
        .and_then(|rest| rest.rsplit_once("-drop"))
        .map(|(_, d)| d.parse::<usize>().expect("drop index"))
    {
        // Anchor and line are pinned; the hole lacks its radius, x or y
        // unless only the bore's constraint was dropped; the bore keeps its
        // y and radius free in every variant.
        let hole = if drop == 3 { WellDefined } else { UnderDefined };
        return vec![
            Some(WellDefined),
            Some(WellDefined),
            Some(hole),
            Some(UnderDefined),
        ];
    }
    if id.starts_with("under-tangent-") {
        // The circle is held; the line slides along its tangent.
        return vec![Some(WellDefined), Some(UnderDefined)];
    }
    if id.starts_with("under-chain-") {
        // The anchor is fixed; every point after it swings.
        let mut v = all(UnderDefined);
        v[0] = Some(WellDefined);
        return v;
    }
    if id.starts_with("under-contact-") {
        // The curve is held; the contact and the point slide along it.
        return vec![Some(WellDefined), Some(UnderDefined), Some(UnderDefined)];
    }
    if id.starts_with("under-collinear-slides-") {
        return vec![Some(WellDefined), Some(UnderDefined)];
    }
    if id.starts_with("under-ellipse-turns-")
        || id.starts_with("under-arc-length-turns-")
        || id == "under-parabola-turns"
        || id == "under-variable"
        || id == "under-rigid"
    {
        return all(UnderDefined);
    }
    match case.expect {
        // Every entity of these takes part in the conflict (or the
        // redundancy), as the builders put them together.
        Expect::Conflict => all(Conflicting),
        Expect::Redundant => all(OverDefined),
        // At the exact tangency the tangent row depends on the axis
        // distances to first order, and only there: at a witness the
        // relations are independent. Circle and line carry it.
        Expect::Singular => all(Singular),
        Expect::Solve => all(WellDefined),
        Expect::Under => panic!("{id}: an under-constrained case without a label"),
    }
}

#[test]
fn entity_statuses_match_the_labels() {
    let (mut total, mut right) = (0usize, 0usize);
    for case in generate_all() {
        let mut sk = (case.build)();
        if !matches!(case.expect, Expect::Conflict) {
            assert!(sk.solve().converged, "{}", case.id);
        }
        let expected = expected_entity_status(&case, &sk);
        let got = sk.status().entities;
        assert_eq!(got.len(), expected.len(), "{}", case.id);
        for (e, (g, x)) in got.iter().zip(&expected).enumerate() {
            total += 1;
            if g == x {
                right += 1;
            } else {
                println!("{} entity {e}: {g:?}, expected {x:?}", case.id);
            }
        }
    }
    println!(
        "entity status: {right}/{total} as labelled ({:.4})",
        right as f64 / total as f64
    );
    assert_eq!(right, total, "entity statuses that differ from the labels");
}

/// One motion an entity of the corpus should report (P4.2), from how its
/// case is built.
#[derive(Debug)]
enum Moves {
    /// Slides along this direction (either sign).
    Along(f64, f64),
    /// Turns rigidly about this centre (`None`: not checked).
    About(Option<(f64, f64)>),
    /// This measure changes.
    Resizes(Measure),
}

/// What each entity of a case should report as its motions with the rest
/// moving along — and with the rest held, which is the same but for what
/// [`held_by_each_other`] says — after the solve, conflicting cases as
/// authored.
fn expected_motions(case: &Case, sk: &Sketch) -> Vec<Vec<Moves>> {
    use Moves::*;
    let none = || {
        (0..sk.entities.len())
            .map(|_| Vec::new())
            .collect::<Vec<_>>()
    };
    let id = case.id.as_str();
    let mut v = none();
    if let Some(drop) = id
        .strip_prefix("under-margin-")
        .and_then(|rest| rest.rsplit_once("-drop"))
        .map(|(_, d)| d.parse::<usize>().expect("drop index"))
    {
        // The hole lacks its radius, x or y; the bore its y and radius,
        // and its x too when its one constraint is dropped.
        v[2] = match drop {
            0 => vec![Resizes(Measure::Radius)],
            1 => vec![Along(1.0, 0.0)],
            2 => vec![Along(0.0, 1.0)],
            _ => Vec::new(),
        };
        v[3] = if drop == 3 {
            vec![Along(1.0, 0.0), Along(0.0, 1.0), Resizes(Measure::Radius)]
        } else {
            vec![Along(0.0, 1.0), Resizes(Measure::Radius)]
        };
    } else if id.starts_with("under-tangent-") {
        // Start on the circle, tangent, length: one rigid motion of the
        // line (it rolls round the circle). The tangency is only met to
        // about √tolerance, and the first-order turn at a near-singular
        // configuration is not where the finite one is: centre unchecked.
        v[1] = vec![About(None)];
    } else if id.starts_with("under-chain-") {
        // A straight chain from a fixed anchor: every other point swings
        // across the chain (1, 0.3), first order, with or without the
        // others held.
        for moves in v.iter_mut().skip(1) {
            *moves = vec![Along(-0.3, 1.0)];
        }
    } else if id.starts_with("tangent-") && matches!(case.expect, Expect::Singular) {
        // Exactly at the tangency the line turns about its start, at
        // (r, 0), to first order.
        let r: f64 = id["tangent-r".len()..]
            .split('-')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        v[1] = vec![About(Some((r, 0.0)))];
    } else if id.starts_with("conflict-radius-vs-diameter-")
        || id.starts_with("redundant-consistent-radius-diameter-")
    {
        // Only the radius is constrained: the centre is free.
        v[0] = vec![Along(1.0, 0.0), Along(0.0, 1.0)];
    } else if id.starts_with("conflict-margins-") {
        // Both margins hold the hole's x; its y and radius are free.
        v[2] = vec![Along(0.0, 1.0), Resizes(Measure::Radius)];
    } else if let Some(degrees) = id.strip_prefix("under-contact-circle-a") {
        // The contact and the point on it, along the tangent where they
        // were drawn.
        let (y, x) = degrees.parse::<f64>().unwrap().to_radians().sin_cos();
        v[1] = vec![Along(-y, x)];
        v[2] = vec![Along(-y, x)];
    } else if let Some(degrees) = id.strip_prefix("under-contact-ellipse-a") {
        let (sin, cos) = degrees.parse::<f64>().unwrap().to_radians().sin_cos();
        let u = glam::DVec2::from_angle(0.3);
        let along = u.perp() * (3.0 * cos) - u * (5.0 * sin);
        v[1] = vec![Along(along.x, along.y)];
        v[2] = vec![Along(along.x, along.y)];
    } else if let Some(t) = id.strip_prefix("under-contact-hyperbola-t") {
        let t: f64 = t.parse().unwrap();
        let u = glam::DVec2::from_angle(0.3);
        let along = u * (2.0 * t.sinh()) + u.perp() * (1.5 * t.cosh());
        v[1] = vec![Along(along.x, along.y)];
        v[2] = vec![Along(along.x, along.y)];
    } else if id == "under-parabola-turns" {
        // About its held vertex, and its ends along it.
        v[0] = vec![
            About(Some((1.0, 1.0))),
            Resizes(Measure::Start),
            Resizes(Measure::End),
        ];
    } else if id.ends_with("-focal-length") {
        // Nothing but its focal length is constrained.
        v[1] = vec![
            Along(1.0, 0.0),
            Along(0.0, 1.0),
            About(None),
            Resizes(Measure::Start),
            Resizes(Measure::End),
        ];
    } else if id.ends_with("-hyperbola-major-radius") {
        v[0] = vec![
            Along(1.0, 0.0),
            Along(0.0, 1.0),
            About(Some((0.0, 0.0))),
            Resizes(Measure::MinorRadius),
            Resizes(Measure::Start),
            Resizes(Measure::End),
        ];
    } else if let Some(percent) = id.strip_prefix("under-contact-spline-t") {
        let (_, along) = on_arch(percent.parse::<f64>().unwrap() / 100.0);
        v[1] = vec![Along(along.x, along.y)];
        v[2] = vec![Along(along.x, along.y)];
    } else if id.starts_with("under-ellipse-turns-") || id.contains("-arc-length-") {
        v[0] = vec![About(Some((1.0, 2.0)))];
    } else if id.contains("-major-radius-distance-") {
        // Nothing but the major radius is constrained.
        v[0] = vec![
            Along(1.0, 0.0),
            Along(0.0, 1.0),
            About(Some((1.0, 2.0))),
            Resizes(Measure::MinorRadius),
        ];
    } else if id.starts_with("under-collinear-slides-")
        || id.starts_with("conflict-on-and-off-line-")
    {
        // Along the held line.
        v[1] = vec![Along(0.8, 0.6)];
    } else if id.starts_with("redundant-level-angle-") {
        v[0] = vec![Along(1.0, 0.0), Along(0.0, 1.0)];
    } else if id.contains("-rigid") && !id.starts_with("copy-") {
        // As a body.
        v.fill_with(|| vec![Along(1.0, 0.0), Along(0.0, 1.0), About(None)]);
    } else if id == "under-variable" {
        v[0] = vec![Resizes(Measure::Value)];
    } else if id == "under-contact-line" {
        v[1] = vec![Along(2.0, 1.0)];
        v[2] = vec![Along(2.0, 1.0)];
    }
    v
}

/// Whether the entities of a case that can move only do so together: a
/// contact and the point coincident with it, each of which the other holds.
fn held_by_each_other(id: &str) -> bool {
    id.starts_with("under-contact-") || id.contains("-rigid")
}

fn motion_matches(got: &Motion2, want: &Moves) -> bool {
    match (got, want) {
        (Motion2::Translate { direction }, Moves::Along(x, y)) => {
            let w = glam::DVec2::new(*x, *y).normalize();
            (direction.length() - 1.0).abs() < 1e-9 && direction.dot(w).abs() > 1.0 - 1e-6
        }
        (Motion2::Rotate { center }, Moves::About(at)) => {
            at.is_none_or(|(x, y)| (center.x - x).abs() < 1e-6 && (center.y - y).abs() < 1e-6)
        }
        (Motion2::Resize { what }, Moves::Resizes(m)) => what == m,
        _ => false,
    }
}

#[test]
fn entity_freedoms_match_the_labels() {
    let (mut total, mut right) = (0usize, 0usize);
    for case in generate_all() {
        let mut sk = (case.build)();
        if !matches!(case.expect, Expect::Conflict) {
            assert!(sk.solve().converged, "{}", case.id);
        }
        let expected = expected_motions(&case, &sk);
        let freedoms = sk.freedoms();
        let status = sk.status().entities;
        assert_eq!(freedoms.len(), expected.len(), "{}", case.id);
        for (e, (got, want)) in freedoms.iter().zip(&expected).enumerate() {
            total += 1;
            let got = got.as_ref().expect("no entity is removed");
            let fits = |motions: &[Motion2]| {
                motions.len() == want.len()
                    && motions.iter().zip(want).all(|(g, w)| motion_matches(g, w))
            };
            // The motions agree with the status: an under-defined entity
            // has some, a well-defined one none.
            let consistent = match status[e] {
                Some(EntityStatus::UnderDefined) => !got.motions.is_empty(),
                Some(EntityStatus::WellDefined) => got.motions.is_empty(),
                _ => true,
            };
            let own = if held_by_each_other(&case.id) {
                got.own.is_empty()
            } else {
                fits(&got.own)
            };
            if fits(&got.motions) && own && consistent {
                right += 1;
            } else {
                println!(
                    "{} entity {e}: motions {:?}, own {:?}, status {:?}; expected {want:?}",
                    case.id, got.motions, got.own, status[e]
                );
            }
        }
    }
    println!(
        "entity freedoms: {right}/{total} as labelled ({:.4})",
        right as f64 / total as f64
    );
    assert_eq!(right, total, "entity freedoms that differ from the labels");
}

#[test]
fn only_the_exact_tangencies_are_singular() {
    // A constraint is singular (dependent only where the geometry stands)
    // in exactly the cases authored at an exact tangency, and there no
    // constraint is redundant; the redundant cases keep their redundancy
    // (it holds at a witness too).
    use gcs::ConstraintStatus;
    let mut singular_cases = 0;
    for case in generate_all() {
        let mut sk = (case.build)();
        if !matches!(case.expect, Expect::Conflict) {
            assert!(sk.solve().converged, "{}", case.id);
        }
        let status = sk.status();
        let singular = status.constraints_in(ConstraintStatus::Singular);
        let redundant = status.constraints_in(ConstraintStatus::Redundant);
        if matches!(case.expect, Expect::Singular) {
            singular_cases += 1;
            assert!(!singular.is_empty(), "{}: {status:?}", case.id);
            assert!(redundant.is_empty(), "{}: {status:?}", case.id);
        } else {
            assert!(singular.is_empty(), "{}: {status:?}", case.id);
        }
        if matches!(case.expect, Expect::Redundant) {
            assert!(!redundant.is_empty(), "{}: {status:?}", case.id);
        }
    }
    assert_eq!(singular_cases, 10);
}

/// The minimal conflicting set each conflicting case should report (P4.4),
/// newest first, from how it is built.
fn expected_conflict(id: &str) -> Vec<usize> {
    if id.starts_with("conflict-radius-vs-diameter-")
        || id.starts_with("conflict-double-fixed-")
        || id.starts_with("conflict-major-radius-distance-")
        || id.starts_with("conflict-on-and-off-line-")
        || id.starts_with("conflict-spline-end-control-")
        || id == "conflict-variable-twice"
        || id == "conflict-rigid-distance"
        || id == "conflict-focal-length"
        || id == "conflict-hyperbola-major-radius"
        || id == "conflict-centroid-midpoint"
    {
        // The two that disagree.
        vec![1, 0]
    } else if id.starts_with("conflict-distance-beyond-span-") {
        // Both pins and the distance: any one off, the rest can hold.
        vec![2, 1, 0]
    } else if id.starts_with("conflict-margins-") {
        // The line's start on the anchor (1), its length (3) and the two
        // margins (4, 5): the anchor's pin (0) and the line being
        // horizontal (2) take no part — free or tilted, the chain of x
        // distances still disagrees.
        vec![5, 4, 3, 1]
    } else if id.starts_with("conflict-parallel-perpendicular-") {
        // Parallel and perpendicular. Without the pin of the second line's
        // start (0) only a line shrunk to nothing would meet both, and a
        // solve that collapses geometry does not count.
        vec![2, 1]
    } else if id.starts_with("conflict-tangent-normal-") {
        // The same at a contact: without the line's start being there (0),
        // again only a line of no length would do.
        vec![2, 1]
    } else if id.starts_with("conflict-arc-length-sweep-") {
        // Radius, length and sweep; where the centre is held does not matter.
        vec![3, 2, 1]
    } else if id == "conflict-offset" {
        // Both radii and the distance.
        vec![2, 1, 0]
    } else if id == "conflict-line-distance" {
        // The distance between the lines and that of the second's end.
        vec![1, 0]
    } else {
        panic!("{id}: no conflict label")
    }
}

#[test]
fn conflicts_match_the_labels() {
    use gcs::Conflict;
    let mut checked = 0;
    for case in generate_all() {
        let mut sk = (case.build)();
        if matches!(case.expect, Expect::Conflict) {
            let before = sk.params_snapshot();
            let found = sk.conflicts();
            assert_eq!(
                found,
                vec![Conflict {
                    constraints: expected_conflict(&case.id)
                }],
                "{}",
                case.id
            );
            assert_eq!(sk.params_snapshot(), before, "{}: geometry moved", case.id);
            // Taking out the suggestion lets the sketch solve.
            sk.set_constraint_enabled(found[0].suggested(), false);
            assert!(sk.solve().converged, "{}", case.id);
            checked += 1;
        } else {
            assert!(sk.solve().converged, "{}", case.id);
            assert_eq!(sk.conflicts(), Vec::new(), "{}", case.id);
        }
    }
    assert_eq!(checked, 39);
}

/// Every case drawn off its solution, by three sizes of drift: the
/// diagnosis names a conflict, and the status calls a constraint
/// conflicting, exactly in the cases that are conflicts. A dependency that
/// only holds on the solution (a distance of 5 with Δx 3 and Δy 4, a
/// tangency held twice, an arc's sweep and its length) disagrees to first
/// order anywhere else; read where the geometry stands, eight of these
/// cases were named conflicting, and every one solved.
#[test]
fn off_the_solution_only_the_conflicts_conflict() {
    use gcs::ConstraintStatus;
    let cases = generate_all();
    for amp in [0.05, 0.3, 1.0] {
        for case in &cases {
            let mut sk = (case.build)();
            sk.drift_free_params(amp, 0xD4A7 ^ case.id.len() as u64);
            let conflict = matches!(case.expect, Expect::Conflict);
            let d = sk.diagnose();
            assert_eq!(
                !d.conflicting.is_empty(),
                conflict,
                "{} at {amp}: {d:?}",
                case.id
            );
            let status = sk.status();
            let named = status.constraints.contains(&ConstraintStatus::Conflicting);
            assert_eq!(
                named, conflict,
                "{} at {amp}: {:?}",
                case.id, status.constraints
            );
        }
    }
}

/// Every constraint of every solved case that has a side, flipped (P9.2):
/// a flip that gets there moves the geometry and a solve after it stays; one
/// that does not (it would turn another constraint over) leaves the sketch
/// as it was; and where nothing is left free, a second flip brings the
/// sketch back (an arc's angle may come back a whole turn on). The
/// rectangle families repeat themselves: the smallest of each are enough.
#[test]
fn every_flip_is_undone_by_another() {
    use std::collections::BTreeMap;
    use std::f64::consts::TAU;
    let mut arrived: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let apart = |a: &[f64], b: &[f64]| {
        let turns = |d: f64| (d - (d / TAU).round() * TAU).abs();
        a.iter()
            .zip(b)
            .map(|(a, b)| turns(a - b))
            .fold(0.0, f64::max)
    };
    for case in generate_all() {
        let repeated = case.id.starts_with("rect-k") && !case.id.starts_with("rect-k1-");
        if matches!(case.expect, Expect::Conflict) || repeated {
            continue;
        }
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{}", case.id);
        let (start, tol) = (sk.params_snapshot(), round_trip_tol(case.family));
        let fixed = sk.diagnose().dof == 0;
        for c in 0..sk.constraints().len() {
            let mut f = sk.clone();
            let Some(r) = f.flip(c) else { continue };
            let kind = format!("{:?}", sk.constraints()[c]);
            let kind = kind.split([' ', '(', '{']).next().unwrap().to_string();
            let count = arrived.entry(kind).or_default();
            count.0 += 1;
            if r.status != gcs::SolveStatus::Converged {
                assert_eq!(f.params_snapshot(), start, "{} c{c}: failed", case.id);
                continue;
            }
            count.1 += 1;
            let flipped = f.params_snapshot();
            assert!(
                apart(&flipped, &start) > 1e-6,
                "{} c{c}: nothing moved",
                case.id
            );
            let mut again = f.clone();
            let status = again.solve().status;
            assert_eq!(status, gcs::SolveStatus::Converged, "{} c{c}", case.id);
            let on = apart(&again.params_snapshot(), &flipped);
            assert!(on <= tol, "{} c{c}: moved on {on:e}", case.id);
            if fixed {
                let back = f.flip(c).expect("a side to flip back");
                let status = back.status;
                assert_eq!(status, gcs::SolveStatus::Converged, "{} c{c}", case.id);
                let off = apart(&f.params_snapshot(), &start);
                assert!(off <= tol, "{} c{c}: flipped back {off:e} off", case.id);
            }
        }
    }
    println!("flips (tried, arrived): {arrived:?}");
    // Each kind of the corpus with a side gets somewhere.
    let kinds = [
        "Angle",
        "AngleAt",
        "Horizontal",
        "LineAngle",
        "Tangent",
        "TangentAt",
    ];
    for kind in kinds
        .into_iter()
        .chain(["Vertical", "NormalAt", "Parallel"])
    {
        let some = arrived.get(kind).is_some_and(|&(_, a)| a > 0);
        assert!(some, "{kind}: {arrived:?}");
    }
}

/// Every case drawn off its solution by a drift as large as itself and
/// solved again: where that comes out with a constraint on another side
/// than the solved case had, putting the sides back gets there, every side
/// a flip turns as it was (P9.4). Most such solves come out on the case's
/// own sides already, the drift having turned something over first that the
/// solve turned back. One, `offset-round-j0`, which only the damped retry
/// solves, comes out with two arcs through a radius of nothing as well,
/// which no flip turns back.
#[test]
fn a_rough_solve_is_put_back_to_the_sides_it_was_meant_to_have() {
    let (mut turned, mut put_back, mut inside_out) = (0, 0, 0);
    for case in generate_all() {
        if matches!(case.expect, Expect::Conflict) {
            continue;
        }
        let mut sk = (case.build)();
        if !sk.solve().converged {
            continue;
        }
        let meant = sk.sides();
        sk.drift_free_params(3.0, 0x5EED ^ case.id.len() as u64);
        if sk.solve().status != gcs::SolveStatus::BranchFlip {
            continue;
        }
        turned += 1;
        let before = sk.params_snapshot();
        match sk.restore_sides(&meant) {
            None => assert_eq!(sk.params_snapshot(), before, "{}", case.id),
            Some(r) => {
                assert_eq!(r.status, gcs::SolveStatus::Converged, "{}: {r:?}", case.id);
                if sk.sides() != meant {
                    // Nothing that a flip turns is left to put back.
                    assert!(sk.restore_sides(&meant).is_none(), "{}", case.id);
                    inside_out += 1;
                }
                put_back += 1;
            }
        }
    }
    println!(
        "rough solves that turned over: {turned}, put back: {put_back}, inside out: {inside_out}"
    );
    assert!(
        turned > 100 && put_back > 0 && inside_out <= 1,
        "{turned} {put_back} {inside_out}"
    );
}

/// Candidate constraints on the first few points, lines and circles of a
/// sketch, of every kind, each dimension at what it measures and off it.
fn what_if_candidates(sk: &Sketch) -> Vec<Constraint> {
    let (mut points, mut lines, mut circles) = (Vec::new(), Vec::new(), Vec::new());
    let (mut ellipses, mut variables) = (Vec::new(), Vec::new());
    // Points with a direction, where there is more than lines to have one.
    let mut directed = Vec::new();
    for e in (0..sk.entities.len()).filter(|&e| !sk.is_entity_removed(e)) {
        match sk.entities[e].kind {
            EntityKind::Point => points.push(PointRef::Point(e)),
            EntityKind::Line => {
                points.push(PointRef::LineStart(e));
                points.push(PointRef::LineEnd(e));
                lines.push(e);
            }
            EntityKind::Circle => {
                points.push(PointRef::Center(e));
                circles.push(e);
            }
            EntityKind::Arc => {
                points.push(PointRef::Center(e));
                directed.extend([PointRef::ArcStart(e), PointRef::ArcEnd(e)]);
            }
            EntityKind::Ellipse => {
                points.extend([PointRef::Center(e), PointRef::MajorEnd(e)]);
                directed.push(PointRef::MinorEnd(e));
                ellipses.push(e);
            }
            EntityKind::EllipseArc | EntityKind::HyperbolaArc => {
                points.push(PointRef::Center(e));
                directed.extend([PointRef::ArcStart(e), PointRef::ArcEnd(e)]);
                ellipses.push(e);
            }
            EntityKind::ParabolaArc => {
                points.extend([PointRef::Vertex(e), PointRef::Focus(e)]);
                directed.extend([PointRef::ArcStart(e), PointRef::ArcEnd(e)]);
            }
            EntityKind::Spline => {
                points.push(PointRef::Control {
                    spline: e,
                    index: 1,
                });
                points.push(PointRef::SplineEnd(e));
                directed.extend([PointRef::SplineStart(e), PointRef::SplineEnd(e)]);
            }
            EntityKind::Offset => {
                directed.extend([PointRef::ArcStart(e), PointRef::ArcEnd(e)]);
            }
            EntityKind::Contact => {
                points.insert(0, PointRef::OnCurve(e));
                directed.push(PointRef::OnCurve(e));
            }
            EntityKind::Variable => variables.push(e),
            // (Where the host has it: no point of its own.)
            EntityKind::HostCurve => {}
        }
    }
    if !directed.is_empty() {
        directed.extend(lines.iter().map(|&l| PointRef::LineStart(l)));
        directed.truncate(4);
    }
    points.truncate(4);
    lines.truncate(3);
    circles.truncate(2);
    let params = sk.params_snapshot();
    let measured = |c: &Constraint| c.measure(&params, &sk.entities).expect("a dimension");
    let with = |mut c: Constraint, off: f64| {
        let m = measured(&c);
        c.set_value(m + off);
        c
    };
    let mut out = Vec::new();
    for &p in &points {
        let at = sk.point_coords(p);
        out.push(Fixed {
            point: p,
            x: at.x,
            y: at.y,
        });
        out.push(Fixed {
            point: p,
            x: at.x + 0.5,
            y: at.y,
        });
    }
    for &variable in &variables {
        for off in [0.0, 0.5] {
            out.push(with(
                VariableValue {
                    variable,
                    value: 0.0,
                },
                off,
            ));
        }
    }
    for (i, &a) in points.iter().enumerate() {
        for &b in &points[i + 1..] {
            out.push(Coincident(a, b));
            out.push(HorizontalPoints(a, b));
            out.push(VerticalPoints(a, b));
            for off in [0.0, 0.7] {
                out.push(with(Constraint::point_distance(a, b, 1.0), off));
                out.push(with(
                    DistanceX {
                        p1: a,
                        p2: b,
                        distance: 0.0,
                    },
                    off * 0.4,
                ));
            }
            out.push(with(
                DistanceY {
                    p1: a,
                    p2: b,
                    distance: 0.0,
                },
                0.0,
            ));
        }
    }
    for (i, &l) in lines.iter().enumerate() {
        out.push(Horizontal(l));
        out.push(Vertical(l));
        for off in [0.0, 1.0] {
            out.push(with(
                LineLength {
                    line: l,
                    length: 1.0,
                },
                off,
            ));
        }
        for off in [0.0, 0.2] {
            let angle_rad = 0.0;
            out.push(with(LineAngle { line: l, angle_rad }, off));
            for &p in points.iter().take(2) {
                let distance = 0.0;
                out.push(with(
                    PointLineDistance {
                        point: p,
                        line: l,
                        distance,
                    },
                    off,
                ));
            }
        }
        for &m in &lines[i + 1..] {
            out.push(Parallel(l, m));
            out.push(Perpendicular(l, m));
            out.push(Collinear(l, m));
            if let Some(&n) = lines.iter().find(|&&n| n != l && n != m) {
                out.push(EqualAngle {
                    l1: l,
                    l2: m,
                    l3: m,
                    l4: n,
                });
            }
            for off in [0.0, 0.2] {
                out.push(with(
                    LengthRatio {
                        l1: l,
                        l2: m,
                        ratio: 1.0,
                    },
                    off,
                ));
                out.push(with(
                    Angle {
                        l1: l,
                        l2: m,
                        angle_rad: 0.0,
                    },
                    off,
                ));
            }
        }
    }
    for (i, &c) in circles.iter().enumerate() {
        for off in [0.0, 0.5] {
            out.push(with(
                Radius {
                    circle: c,
                    radius: 1.0,
                },
                off,
            ));
        }
        for &p in points.iter().take(2) {
            out.push(PointOnCircle {
                point: p,
                circle: c,
            });
        }
        for &l in lines.iter().take(2) {
            out.push(Tangent { circle: c, line: l });
            for left in [true, false] {
                let distance = 0.0;
                let circle = c;
                out.push(with(
                    CircleLineDistance {
                        circle,
                        line: l,
                        left,
                        distance,
                        far: false,
                    },
                    0.0,
                ));
            }
        }
        for &p in points.iter().take(2) {
            let distance = 0.0;
            let circle = c;
            out.push(with(
                PointCircleDistance {
                    point: p,
                    circle,
                    distance,
                    far: false,
                },
                0.4,
            ));
        }
        for &d in &circles[i + 1..] {
            out.push(EqualRadius(c, d));
            // The inner gap only where one is inside the other. (Between
            // two equal circles it has a kink.)
            let (p, q) = (sk.entity_params(c), sk.entity_params(d));
            let external = (p[0] - q[0]).hypot(p[1] - q[1]) >= (p[2] - q[2]).abs();
            let distance = 0.0;
            out.push(with(
                CircleCircleDistance {
                    c1: c,
                    c2: d,
                    external,
                    distance,
                    far1: false,
                    far2: false,
                },
                0.0,
            ));
        }
    }
    for (i, &e) in ellipses.iter().enumerate() {
        for off in [0.0, 0.5] {
            for c in [
                MajorRadius {
                    ellipse: e,
                    radius: 1.0,
                },
                MinorRadius {
                    ellipse: e,
                    radius: 1.0,
                },
            ] {
                out.push(with(c, off));
            }
        }
        for &f in &ellipses[i + 1..] {
            out.push(EqualMajorRadius(e, f));
            out.push(EqualMinorRadius(e, f));
            out.push(Concentric(e, f));
        }
    }
    for (i, &a) in directed.iter().enumerate() {
        for &b in &directed[i + 1..] {
            let curve = |p: PointRef| sk.entities[p.entity()].on.unwrap_or(p.entity());
            if curve(a) == curve(b) {
                for off in [0.0, 0.3] {
                    let length = 0.0;
                    let c = CurveLength {
                        from: a,
                        to: b,
                        length,
                    };
                    out.push(with(c, off));
                }
            }
            out.push(TangentAt { a, b });
            out.push(NormalAt { a, b });
            out.push(EqualCurvatureAt { a, b });
            for off in [0.0, 0.2] {
                out.push(with(
                    AngleAt {
                        a,
                        b,
                        angle_rad: 0.0,
                    },
                    off,
                ));
            }
        }
    }
    // (Only what fits: a length along a curve is of two points of one.)
    out.retain(|c| sk.check_constraint(c).is_ok());
    out
}

/// What the diagnosis says about adding `c` to `sk` (diagnosis `before`):
/// independent when the rank grows by its equations; else conflicting or
/// partially redundant when it names a constraint so that it did not;
/// else redundant.
fn diagnosed_addition(sk: &Sketch, before: &gcs::Diagnosis, c: &Constraint) -> gcs::Addition {
    use gcs::{Addition, Verdict};
    let mut with = sk.clone();
    with.add_constraint(c.clone());
    let after = with.diagnose();
    let grew = |now: &[usize], then: &[usize]| now.iter().any(|x| !then.contains(x));
    let verdict = if after.rank as i64 - before.rank as i64 == c.equation_count(&sk.entities) as i64
    {
        Verdict::Independent
    } else if grew(&after.conflicting, &before.conflicting) {
        Verdict::Conflicting
    } else if grew(&after.partially_redundant, &before.partially_redundant) {
        Verdict::PartiallyRedundant
    } else {
        Verdict::Redundant
    };
    Addition {
        verdict,
        removes: (before.dof - after.dof).max(0) as usize,
    }
}

/// (28 118 candidates, each conflicting one checked by a solve, twice — by
/// the probe and by the diagnosis it is compared with: five minutes in a
/// debug build, nine seconds optimised. The gate and CI run it with
/// `cargo test --release --test corpus`.)
#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "slow unoptimised: cargo test --release --test corpus"
)]
fn would_add_matches_the_diagnosis() {
    use std::collections::BTreeMap;
    use std::time::{Duration, Instant};
    let (mut total, mut right) = (0usize, 0usize);
    let mut by_verdict: BTreeMap<String, usize> = BTreeMap::new();
    let (mut probe_time, mut full_time) = (Duration::ZERO, Duration::ZERO);
    for case in generate_all() {
        // The rectangle family repeats itself; a few are enough.
        if let Some(k) = case.id.strip_prefix("rect-k") {
            let k: usize = k.split('-').next().unwrap().parse().unwrap();
            if k > 4 {
                continue;
            }
        }
        let mut sk = (case.build)();
        if !matches!(case.expect, Expect::Conflict) {
            assert!(sk.solve().converged, "{}", case.id);
        }
        let before = sk.diagnose();
        let t = Instant::now();
        let probe = sk.what_if();
        let candidates = what_if_candidates(&sk);
        let answers: Vec<_> = candidates.iter().map(|c| probe.would_add(c)).collect();
        probe_time += t.elapsed();
        for (c, got) in candidates.iter().zip(answers) {
            let t = Instant::now();
            let want = diagnosed_addition(&sk, &before, c);
            full_time += t.elapsed();
            total += 1;
            *by_verdict.entry(format!("{:?}", want.verdict)).or_default() += 1;
            if got == want {
                right += 1;
            } else {
                println!("{}: {c:?}: would_add {got:?}, diagnosis {want:?}", case.id);
            }
        }
    }
    println!(
        "would_add: {right}/{total} as the diagnosis {by_verdict:?}; probe {:.1} ms, diagnosis {:.1} ms",
        probe_time.as_secs_f64() * 1e3,
        full_time.as_secs_f64() * 1e3
    );
    assert_eq!(
        right, total,
        "what-if answers that differ from the diagnosis"
    );
}

/// The dimensions each under-constrained case should be offered (P4.6),
/// from how it is built; `None` for the cases only checked to come out
/// fully defined.
fn expected_dimensions(id: &str, sk: &Sketch) -> Option<Vec<Constraint>> {
    let params = sk.params_snapshot();
    let measured = |mut c: Constraint| {
        let m = c.measure(&params, &sk.entities).expect("a dimension");
        c.set_value(m);
        c
    };
    let dx = |p: PointRef, datum: PointRef| {
        measured(DistanceX {
            p1: p,
            p2: datum,
            distance: 0.0,
        })
    };
    let dy = |p: PointRef, datum: PointRef| {
        measured(DistanceY {
            p1: p,
            p2: datum,
            distance: 0.0,
        })
    };
    let radius = |c: usize| {
        measured(Radius {
            circle: c,
            radius: 0.0,
        })
    };
    let anchor = PointRef::Point(0);
    if let Some(drop) = id
        .strip_prefix("under-margin-")
        .and_then(|rest| rest.rsplit_once("-drop"))
        .map(|(_, d)| d.parse::<usize>().expect("drop index"))
    {
        // The hole gets what it lacks; the bore its radius and y (and x
        // when its one constraint is dropped). Positions from the anchor.
        let (hole, bore) = (PointRef::Center(2), PointRef::Center(3));
        let mut v = match drop {
            0 => vec![radius(2)],
            1 => vec![dx(hole, anchor)],
            2 => vec![dy(hole, anchor)],
            _ => Vec::new(),
        };
        v.push(radius(3));
        if drop == 3 {
            v.push(dx(bore, anchor));
        }
        v.push(dy(bore, anchor));
        return Some(v);
    }
    if id.starts_with("under-tangent-") {
        // The held circle's centre is the datum; the line's start, which
        // rolls round it, gets its x.
        return Some(vec![dx(PointRef::LineStart(1), PointRef::Center(0))]);
    }
    if id.starts_with("under-chain-") {
        // Every point after the anchor swings across the chain: its x.
        return Some(
            (1..sk.entities.len())
                .map(|i| dx(PointRef::Point(i), anchor))
                .collect(),
        );
    }
    if id.starts_with("under-contact-") {
        // One dimension, on the contact, which comes first: from the held
        // circle's centre or the held line's start.
        let datum = match sk.entities[0].kind {
            EntityKind::Line => PointRef::LineStart(0),
            EntityKind::Spline => PointRef::Control {
                spline: 0,
                index: 0,
            },
            _ => PointRef::Center(0),
        };
        return Some(vec![dx(PointRef::OnCurve(1), datum)]);
    }
    if id.starts_with("under-collinear-slides-") {
        return Some(vec![dx(PointRef::LineStart(1), PointRef::LineStart(0))]);
    }
    if id.starts_with("under-ellipse-turns-") {
        return Some(vec![dx(PointRef::MajorEnd(0), PointRef::Center(0))]);
    }
    if id.starts_with("under-arc-length-turns-") {
        return Some(vec![dx(PointRef::ArcStart(0), PointRef::Center(0))]);
    }
    None
}

#[test]
fn auto_dimensions_define_every_case() {
    use gcs::ConstraintStatus;
    let mut offered = 0usize;
    for case in generate_all() {
        if matches!(case.expect, Expect::Conflict) {
            continue;
        }
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{}", case.id);
        let dof = sk.diagnose().dof;
        let suggestions = sk.auto_dimensions(None);
        if let Some(want) = expected_dimensions(&case.id, &sk) {
            assert_eq!(
                format!("{suggestions:?}"),
                format!("{want:?}"),
                "{}",
                case.id
            );
        }
        let equations: usize = suggestions
            .iter()
            .map(|c| c.equation_count(&sk.entities))
            .sum();
        assert_eq!(equations as i64, dof, "{}: {suggestions:?}", case.id);
        offered += suggestions.len();
        let mut defined = sk.clone();
        let first = defined.constraints_len();
        for c in &suggestions {
            defined.add_constraint(c.clone());
        }
        assert_eq!(defined.diagnose().dof, 0, "{}", case.id);
        let status = defined.status();
        for c in first..defined.constraints_len() {
            assert_eq!(
                status.constraints[c],
                ConstraintStatus::Met,
                "{}: {:?}",
                case.id,
                defined.constraints()[c]
            );
        }
        // Met where the geometry stands (above), so a solve has nothing to
        // undo.
        assert!(defined.solve().converged, "{}", case.id);
    }
    println!("auto dimensions: {offered} offered");
}

#[test]
fn sensitivities_match_finite_differences() {
    use gcs::Verdict;
    let (mut determined, mut free, mut checked, mut skipped) = (0usize, 0usize, 0usize, 0usize);
    let mut worst = 0.0_f64;
    for case in generate_all() {
        if let Some(k) = case.id.strip_prefix("rect-k") {
            if k.split('-').next().unwrap().parse::<usize>().unwrap() > 2 {
                continue;
            }
        }
        if matches!(case.expect, Expect::Conflict) {
            continue;
        }
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{}", case.id);
        // Single-valued dimensions at their measured values.
        let driven: Vec<Constraint> = what_if_candidates(&sk)
            .into_iter()
            .filter(|c| c.value().is_some() && c.equation_count(&sk.entities) == 1)
            .filter(|c| (c.value().unwrap() - sk.measure_constraint(c).unwrap()).abs() < 1e-12)
            .collect();
        let probe = sk.what_if();
        let answers: Vec<Option<Vec<(usize, f64)>>> =
            driven.iter().map(|d| sk.sensitivities(d)).collect();
        for (d, s) in driven.iter().zip(&answers) {
            // Not determined exactly when adding it would be independent.
            let independent = probe.would_add(d).verdict == Verdict::Independent;
            assert_eq!(s.is_none(), independent, "{}: {d:?}: {s:?}", case.id);
            if s.is_some() {
                determined += 1;
            } else {
                free += 1;
            }
        }
        drop(probe);
        // The tangent family solves to the exact tangency (its start is put
        // at (r, 0)), met only to about √tolerance: a near-singular
        // configuration where moving a dimension by h moves the solution by
        // about √h, so finite differences say nothing there.
        if case.id.starts_with("tangent-") {
            continue;
        }
        // Central differences: each driving dimension moved, re-solved.
        for j in 0..sk.constraints_len() {
            let Some(v) = sk.constraint_value(j) else {
                continue;
            };
            let h = 1e-5 * v.abs().max(1.0);
            let moved = |dv: f64| {
                let mut t = sk.clone();
                t.set_constraint_value(j, v + dv);
                t.solve().converged.then_some(t)
            };
            let (Some(up), Some(down)) = (moved(h), moved(-h)) else {
                skipped += 1;
                continue;
            };
            for (d, s) in driven.iter().zip(&answers) {
                let Some(s) = s else { continue };
                let mut change =
                    up.measure_constraint(d).unwrap() - down.measure_constraint(d).unwrap();
                if matches!(d, Angle { .. } | AngleAt { .. } | LineAngle { .. }) {
                    // Read in (−π, π]: two ends that run opposite ways are
                    // at either end of that.
                    change -= std::f64::consts::TAU * (change / std::f64::consts::TAU).round();
                }
                let fd = change / (2.0 * h);
                let want = s.iter().find(|(c, _)| *c == j).map_or(0.0, |&(_, x)| x);
                let err = (fd - want).abs() / want.abs().max(1.0);
                worst = worst.max(err);
                checked += 1;
                assert!(
                    err < 1e-4,
                    "{}: {d:?} by {j}: {want} vs finite difference {fd}",
                    case.id
                );
            }
        }
    }
    println!(
        "sensitivities: {determined} determined, {free} not; {checked} derivatives against finite differences (worst {worst:.1e}), {skipped} driving dimensions that do not move alone"
    );
}

/// Every dimension of every case changed and changed back, on the sketch
/// it was solved on (P5.7; the contract is in `tests/persistence.rs`):
/// one jump to twice its value, and for the first dimension of each case
/// a sweep there in steps of a quarter of the value and back in one of a
/// half, a solve at every value. (Every dimension swept took 86 s
/// unoptimised and found nothing the jumps did not.) The step back is the
/// one that found an angle of 200°, taken from 400° to 300° at once,
/// landing on its line reversed — the angle's equation holds at θ and
/// θ + π alike — before the branch guard read an angle's side against
/// its value (`tests/branch.rs`). A case its dimensions determine comes
/// back within its round-trip tolerance (exact tangency:
/// [`round_trip_tol`]) on the branch it started on; an under-defined one
/// keeps its branch and drifts no further than the value went. Redundant
/// cases are left out: changing one of two consistent dimensions makes
/// them disagree. A value of zero is left alone too (a coincidence spelt
/// as a distance has nowhere to scale to). A value that would shrink a line
/// or a circle the sketch has to nothing is refused (the solve fails, the
/// sketch as far as it got): such a trip is counted apart.
#[test]
fn a_dimension_taken_back_takes_the_sketch_back() {
    // Whether solving `sk` straight to its values (no walk) would shrink one
    // of its lines or circles to nothing: what the solve refuses.
    let collapses = |sk: &Sketch| {
        let mut t = sk.clone();
        let keep = gcs::SolveOptions {
            on_failure: gcs::FailurePolicy::KeepLast,
            ..gcs::SolveOptions::default()
        };
        t.solve_selected_with(None, &keep);
        let p = t.params_snapshot();
        let tiny = 1.0e-6 * p.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
        (0..t.entities.len()).any(|e| {
            let q = t.entity_params(e);
            match t.entities[e].kind {
                EntityKind::Line => (q[2] - q[0]).hypot(q[3] - q[1]) < tiny,
                EntityKind::Circle | EntityKind::Arc => q[2].abs() < tiny,
                _ => false,
            }
        })
    };
    let mut refused = 0usize;
    // A parameter that is zero to rounding has no sign to keep (the end
    // angle of an arc that stops at the x axis).
    let sign_of = |sk: &Sketch| -> Vec<i8> {
        sk.params_snapshot()
            .iter()
            .map(|v| {
                if *v > CONTRACT_TOL {
                    1
                } else if *v < -CONTRACT_TOL {
                    -1
                } else {
                    0
                }
            })
            .collect()
    };
    let jump: &[f64] = &[2.0];
    let sweep: &[f64] = &[1.25, 1.5, 1.75, 2.0, 1.5];
    let mut trips = 0usize;
    let mut failures: Vec<String> = Vec::new();
    // The worst drift of a determined case off the tangent family, of the
    // tangent family, and of an under-defined case.
    let (mut determined, mut tangent, mut under) = (0.0_f64, 0.0_f64, 0.0_f64);
    for case in generate_all() {
        if !matches!(
            case.expect,
            Expect::Solve | Expect::Singular | Expect::Under
        ) {
            continue;
        }
        let mut solved = (case.build)();
        assert!(solved.solve().converged, "{} does not solve", case.id);
        let start = solved.params_snapshot();
        let branch = sign_of(&solved);
        let dimensions: Vec<(usize, f64)> = (0..solved.constraints().len())
            .filter_map(|j| {
                let value = solved.constraint_value(j).filter(|v| *v != 0.0)?;
                Some((j, value))
            })
            .collect();
        for (k, &(j, value)) in dimensions.iter().enumerate() {
            let paths: &[&[f64]] = if k == 0 { &[jump, sweep] } else { &[jump] };
            for &factors in paths {
                trips += 1;
                let mut sk = solved.clone();
                let (mut converged, mut refusal) = (true, false);
                for &f in factors.iter().chain([&1.0]) {
                    sk.set_constraint_value(j, value * f);
                    let result = sk.solve();
                    if !result.converged && collapses(&sk) {
                        refusal = true;
                        break;
                    }
                    converged &= result.converged;
                }
                if refusal {
                    refused += 1;
                    continue;
                }
                let trip = format!("{} constraint {j} via {factors:?}", case.id);
                if !converged {
                    failures.push(format!("{trip}: a solve did not converge"));
                    continue;
                }
                if sign_of(&sk) != branch {
                    failures.push(format!("{trip}: the configuration flipped"));
                }
                let drift = start
                    .iter()
                    .zip(sk.params_snapshot().iter())
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0_f64, f64::max);
                let allowed = if case.expect == Expect::Under {
                    under = under.max(drift);
                    factors
                        .iter()
                        .map(|f| (value * f - value).abs())
                        .fold(0.0_f64, f64::max)
                } else {
                    if case.family == "tangent" {
                        tangent = tangent.max(drift);
                    } else {
                        determined = determined.max(drift);
                    }
                    round_trip_tol(case.family)
                };
                if drift > allowed {
                    failures.push(format!("{trip}: drift {drift:.3e} over {allowed:.0e}"));
                }
            }
        }
    }
    println!(
        "dimension round trips: {trips} ({refused} refused: a line or circle to nothing), \
         worst drift determined {determined:.2e}, exact tangency {tangent:.2e}, \
         under-defined {under:.2e}"
    );
    assert!(trips > 1000, "only {trips} round trips");
    assert!(
        failures.is_empty(),
        "{} of {trips} round trips failed, first: {:?}",
        failures.len(),
        &failures[..failures.len().min(8)]
    );
}

/// Every case, logged as it is solved, written out and read back, is solved
/// again the same to the last bit; and so is the solve after a dimension is
/// changed, which has a jump to walk (P8.1). Each log written meets the schema
/// of one.
#[cfg(feature = "serde")]
#[test]
fn every_case_replays_from_its_log() {
    use gcs::interchange::{Call, SolveLog};
    let replayed = |log: &SolveLog, id: &str| {
        let text = log.to_json().expect("written");
        #[cfg(feature = "schema")]
        schema::assert_meets(gcs::interchange::Schema::Log, &text, id);
        let read = SolveLog::from_json(&text).expect("read back");
        let (again, _) = read.replay().expect("replayed");
        let differences = log.outcome.differences(&again);
        assert!(differences.is_empty(), "{id}: {differences:?}");
    };
    let options = gcs::SolveOptions::default();
    let cases = generate_all();
    for case in &cases {
        let mut sk = (case.build)();
        let (_, log) = SolveLog::sketch(&mut sk, Call::solve(options.clone()));
        replayed(&log, &case.id);
        let dimension =
            (0..sk.constraints().len()).find(|&c| sk.constraints()[c].value().is_some());
        if let Some(c) = dimension {
            let value = sk.constraints()[c].value().unwrap();
            sk.set_constraint_value(c, value * 1.5 + 0.25);
            let (_, log) = SolveLog::sketch(&mut sk, Call::solve(options.clone()));
            replayed(&log, &case.id);
        }
    }
}

/// A start drawn far off that does not converge is solved by restarts
/// (`SolveOptions::restarts`). Of the solvable cases drawn off by 3 (three
/// seeds each, 1560 starts; an arc's ends slid along it, C-73) four do not
/// converge, stalling or running out of iterations and then out of damped
/// ones; with five restarts these three do (`length-span-a240-j10` from seed
/// 2 stalls in every restart). (Before an arc's ends were slid, they were
/// turned by 3 radians, and the ones that failed were others; before a turn
/// of an arc's end was weighed as the length of arc it sweeps, C-74, six
/// failed, `offset-round-j10` from seeds 1 and 2 too, which damped steps
/// now solve.)
#[test]
fn a_far_start_that_fails_is_solved_by_restarts() {
    let failing = [
        ("length-span-a60-j0", 0u64),
        ("offset-round-j0", 1),
        ("offset-mixed-j10", 2),
    ];
    let cases = generate_all();
    for (id, seed) in failing {
        let case = cases.iter().find(|c| c.id == id).expect(id);
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{id}");
        sk.drift_free_params(3.0, 0xA11 ^ seed.wrapping_mul(7919) ^ id.len() as u64);
        let first = sk.solve();
        assert!(!first.converged, "{id} seed {seed}: {first:?}");
        let again = sk.solve_with(&gcs::SolveOptions {
            restarts: 5,
            ..Default::default()
        });
        assert!(again.converged, "{id} seed {seed}: {again:?}");
        assert!(again.residual < 1e-9, "{id}: {again:?}");
        assert!(again.iterations > first.iterations, "{id}: {again:?}");
    }
}

/// A start drawn far off whose dogleg runs out of iterations is solved without
/// a restart by the damped steps that start over: of the 1560 starts above,
/// these two converge past the dogleg's iterations (and `offset-round-j10`
/// from seeds 1 and 2, on the other branch of a tangency).
#[test]
fn a_far_start_the_dogleg_does_not_finish_is_solved_by_damped_steps() {
    let cases = generate_all();
    for (id, seed) in [("offset-mixed-j0", 2u64), ("focus-gardener-c1", 2)] {
        let case = cases.iter().find(|c| c.id == id).expect(id);
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{id}");
        sk.drift_free_params(3.0, 0xA11 ^ seed.wrapping_mul(7919) ^ id.len() as u64);
        let r = sk.solve();
        assert!(r.converged && r.residual < 1e-9, "{id} seed {seed}: {r:?}");
        assert!(
            r.iterations > gcs::numerics::MAX_ITER,
            "{id} seed {seed}: {r:?}"
        );
    }
}

/// What `Sketch::advise` offers mends every case that needs it: each fix of a
/// conflict (a value for one of its dimensions, or taking one of its members
/// out) leaves the case without a conflict; the dimensions offered for a case
/// that can still move each take a freedom and repeat nothing, and together
/// define it.
#[test]
fn advice_mends_every_case() {
    use gcs::{Fix, Problem, Verdict};
    let (mut conflicts, mut values, mut free) = (0, 0, 0);
    let (mut with_value, mut dimensions) = (0, 0);
    for case in generate_all() {
        let sk = (case.build)();
        match case.expect {
            Expect::Conflict => {
                let advice = sk.advise();
                let conflict = (advice.iter())
                    .find(|a| matches!(a.problem, Problem::Conflict { .. }))
                    .unwrap_or_else(|| panic!("{}: {advice:?}", case.id));
                let Problem::Conflict { constraints } = &conflict.problem else {
                    unreachable!()
                };
                // A member of the conflict is mended with it, not as redundant.
                let redundant = advice.iter().filter_map(|a| match a.problem {
                    Problem::Redundant { constraint } => Some(constraint),
                    _ => None,
                });
                for c in redundant {
                    assert!(!constraints.contains(&c), "{}: {c} redundant too", case.id);
                }
                dimensions += (constraints.iter())
                    .filter(|&&c| sk.constraint_value(c).is_some())
                    .count();
                with_value +=
                    usize::from((conflict.fixes.iter()).any(|f| matches!(f, Fix::SetValue { .. })));
                for fix in &conflict.fixes {
                    let mut mended = sk.clone();
                    match fix {
                        Fix::SetValue {
                            constraint, value, ..
                        } => {
                            assert!(mended.set_constraint_value(*constraint, *value));
                            values += 1;
                        }
                        Fix::Remove { constraint } => {
                            assert!(mended.remove_constraint(*constraint));
                        }
                        Fix::Add { .. } => panic!("{}: {fix:?}", case.id),
                    }
                    assert_eq!(mended.conflicts(), Vec::new(), "{}: {fix:?}", case.id);
                }
                conflicts += 1;
            }
            Expect::Under => {
                let advice = sk.advise();
                let under = (advice.iter())
                    .find(|a| matches!(a.problem, Problem::UnderDefined { .. }))
                    .unwrap_or_else(|| panic!("{}: {advice:?}", case.id));
                let mut defined = sk.clone();
                for fix in &under.fixes {
                    let Fix::Add { constraint } = fix else {
                        panic!("{}: {fix:?}", case.id);
                    };
                    let adding = defined.what_if().would_add(constraint);
                    assert_eq!(adding.verdict, Verdict::Independent, "{}", case.id);
                    defined.add_constraint(constraint.clone());
                }
                assert_eq!(defined.dof(), 0, "{}", case.id);
                free += 1;
            }
            _ => {}
        }
    }
    eprintln!(
        "corpus advice: {conflicts} conflicts mended, {with_value} of them by a value \
         too; {values} values for the {dimensions} dimensions in them; {free} free \
         cases defined"
    );
    assert_eq!(conflicts, 39);
    assert_eq!(
        values, dimensions,
        "every dimension of a conflict has a value that mends it"
    );
    assert!(free > 0);
}

/// Whether `c` is a relation (what `Sketch::infer` offers), not a dimension.
fn is_relation(c: &Constraint) -> bool {
    matches!(
        c,
        Coincident(..)
            | Horizontal(_)
            | Vertical(_)
            | HorizontalPoints(..)
            | VerticalPoints(..)
            | Parallel(..)
            | Perpendicular(..)
            | EqualLength(..)
            | EqualRadius(..)
            | Concentric(..)
            | Tangent { .. }
            | CircleCircleTangent { .. }
            | ArcArcTangent { .. }
            | PointOnLine { .. }
            | PointOnCircle { .. }
            | Midpoint { .. }
    )
}

/// What `Sketch::infer` makes of the corpus with its relations taken out and
/// its drawing roughened by `noise`: of the whole drawing (its largest
/// coordinate), or, with `own`, of each line's length and each circle's
/// diameter.
struct Inferred {
    cases: usize,
    /// The relations taken out, and how many of them what is inferred
    /// implies once solved; by kind.
    taken: usize,
    given_back: usize,
    by_kind: std::collections::BTreeMap<String, [usize; 2]>,
    /// The relations inferred, and how many of them hold in the design.
    offered: usize,
    holding: usize,
    /// The cases that solve with what is inferred, from the rough drawing.
    solved: usize,
    /// Of what is inferred, how much the diagnosis names redundant or
    /// conflicting once solved.
    repeating: usize,
}

fn inferred_on_the_corpus(own: bool, noise: f64) -> Inferred {
    let mut seed = 0x9e3779b97f4a7c15u64;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    let mut out = Inferred {
        cases: 0,
        taken: 0,
        given_back: 0,
        by_kind: Default::default(),
        offered: 0,
        holding: 0,
        solved: 0,
        repeating: 0,
    };
    for case in generate_all() {
        if !matches!(case.expect, Expect::Solve | Expect::Under) {
            continue;
        }
        let mut design = (case.build)();
        if !design.solve().converged {
            continue;
        }
        let relations: Vec<usize> = (0..design.constraints_len())
            .filter(|&c| is_relation(&design.constraints()[c]))
            .collect();
        if relations.is_empty() {
            continue;
        }
        out.cases += 1;
        let mut rough = design.clone();
        for &c in &relations {
            rough.remove_constraint(c);
        }
        let size = (design.params_snapshot().iter())
            .fold(0f64, |m, v| m.max(v.abs()))
            .max(1.0);
        let mut params = rough.params_snapshot();
        for (id, e) in rough.entities.iter().enumerate() {
            let p = rough.entity_params(id);
            let scale = match (own, e.kind) {
                (false, _) => size,
                (true, EntityKind::Line) => ((p[2] - p[0]).powi(2) + (p[3] - p[1]).powi(2)).sqrt(),
                (true, EntityKind::Circle | EntityKind::Arc) => 2.0 * p[2].abs(),
                (true, _) => size,
            };
            for i in e.param_start..e.param_start + e.param_count() {
                if !rough.is_param_fixed(i) {
                    params[i] += noise * scale * next();
                }
            }
        }
        rough.set_params(params);
        let inferred = rough.infer(gcs::Tolerances::default());
        let mut with = rough.clone();
        for i in &inferred {
            with.add_constraint(i.constraint.clone());
        }
        out.solved += usize::from(with.solve().converged);
        let d = with.diagnose();
        let own = rough.constraints_len();
        out.repeating += (d.redundant.iter().chain(&d.conflicting))
            .filter(|&&c| c >= own)
            .count();
        for &c in &relations {
            let r = &design.constraints()[c];
            let kind = format!("{r:?}")
                .split(['(', ' ', '{'])
                .next()
                .unwrap()
                .to_owned();
            let back = with.what_if().would_add(r).verdict == gcs::Verdict::Redundant;
            out.taken += 1;
            out.given_back += usize::from(back);
            let e = out.by_kind.entry(kind).or_default();
            e[0] += 1;
            e[1] += usize::from(back);
        }
        let at = design.params_snapshot();
        for i in &inferred {
            let mut residual = vec![0.0; i.constraint.equation_count(&design.entities)];
            i.constraint.residuals(&at, &design.entities, &mut residual);
            out.offered += 1;
            out.holding += usize::from(residual.iter().all(|v| v.abs() <= 1e-6 * size));
        }
    }
    out
}

/// Inference on the corpus with its relations taken out (the AI road, step
/// two, item 5): drawn exactly, nearly every relation comes back; roughened
/// by a thousandth of each entity's size, 97 in 100 do; what is offered holds in
/// the design 999 times in 1000; and every case solves with it, from the rough
/// drawing. (Optimised builds only: a run takes about 15 s there.)
#[test]
fn inference_gives_back_what_was_taken() {
    if cfg!(debug_assertions) {
        return;
    }
    for (own, noise, back) in [(false, 0.0, 0.998), (true, 0.001, 0.97)] {
        let m = inferred_on_the_corpus(own, noise);
        eprintln!(
            "inference at {noise} ({}): {}/{} given back, {}/{} offered hold, {}/{} solve",
            if own { "each entity" } else { "the drawing" },
            m.given_back,
            m.taken,
            m.holding,
            m.offered,
            m.solved,
            m.cases
        );
        assert_eq!(m.cases, 378);
        assert!(m.given_back as f64 >= back * m.taken as f64, "{noise}");
        assert!(m.holding as f64 >= 0.999 * m.offered as f64, "{noise}");
        assert_eq!(m.solved, m.cases, "{noise}");
        assert_eq!(m.repeating, 0, "{noise}");
    }
}

/// The same, at more levels of noise, by kind (`--ignored --nocapture`).
#[test]
#[ignore]
fn report_inference() {
    let runs = [
        (false, 0.0),
        (false, 0.0005),
        (false, 0.001),
        (true, 0.001),
        (true, 0.003),
        (true, 0.005),
    ];
    for (own, noise) in runs {
        let clock = std::time::Instant::now();
        let m = inferred_on_the_corpus(own, noise);
        eprintln!(
            "REPORT noise {noise} of {}: {} cases, {}/{} given back, {}/{} offered hold, \
             {} solve, {} repeating, {:?}",
            if own { "each entity" } else { "the drawing" },
            m.cases,
            m.given_back,
            m.taken,
            m.holding,
            m.offered,
            m.solved,
            m.repeating,
            clock.elapsed()
        );
        eprintln!("REPORT   by kind (taken, given back): {:?}", m.by_kind);
    }
}

/// Every parameter's derivative with respect to every dimension
/// (`Sketch::derivatives`, the AI road's item 7) is what central differences of
/// solves give, where it is determined; a case its dimensions define has every
/// free parameter determined. (The exact tangencies and the larger rectangle
/// chains are left out, as for `sensitivities_match_finite_differences`.)
#[test]
fn derivatives_match_finite_differences() {
    let (mut cases, mut checked, mut undetermined, mut skipped) = (0, 0, 0, 0);
    let mut worst = 0.0_f64;
    for case in generate_all() {
        if let Some(k) = case.id.strip_prefix("rect-k") {
            if k.split('-').next().unwrap().parse::<usize>().unwrap() > 2 {
                continue;
            }
        }
        if matches!(case.expect, Expect::Conflict) || case.id.starts_with("tangent-") {
            continue;
        }
        let mut sk = (case.build)();
        assert!(sk.solve().converged, "{}", case.id);
        cases += 1;
        let d = sk.derivatives();
        let free: Vec<usize> = (0..d.len()).filter(|&p| !sk.is_param_fixed(p)).collect();
        undetermined += free.iter().filter(|&&p| d[p].is_none()).count();
        if matches!(case.expect, Expect::Solve) {
            assert!(
                free.iter().all(|&p| d[p].is_some()),
                "{}: all determined",
                case.id
            );
        }
        for j in 0..sk.constraints_len() {
            let Some(v) = sk.constraint_value(j) else {
                continue;
            };
            if sk.constraint_state(j) != gcs::ConstraintState::Active {
                continue;
            }
            let h = 1e-5 * v.abs().max(1.0);
            let moved = |dv: f64| {
                let mut t = sk.clone();
                t.set_constraint_value(j, v + dv);
                t.solve().converged.then(|| t.params_snapshot())
            };
            let (Some(up), Some(down)) = (moved(h), moved(-h)) else {
                skipped += 1;
                continue;
            };
            for &p in &free {
                let Some(by) = &d[p] else { continue };
                let fd = (up[p] - down[p]) / (2.0 * h);
                let want = by.iter().find(|&&(c, _)| c == j).map_or(0.0, |&(_, x)| x);
                let err = (fd - want).abs() / want.abs().max(1.0);
                worst = worst.max(err);
                checked += 1;
                assert!(
                    err < 1e-4,
                    "{}: parameter {p} by {j}: {want} vs {fd}",
                    case.id
                );
            }
        }
    }
    println!(
        "derivatives: {cases} cases, {checked} against finite differences (worst {worst:.1e}), \
         {undetermined} parameters not determined, {skipped} dimensions that do not move alone"
    );
}

/// Every alternative `Sketch::alternatives` offers for a case its dimensions
/// define (the AI road's item 8) is a solution of it, apart from it and from
/// the others, the nearest first, and the same when asked again.
#[test]
fn alternatives_are_other_solutions() {
    let (mut cases, mut offered, mut with_some) = (0, 0, 0);
    for case in generate_all() {
        if !matches!(case.expect, Expect::Solve) || case.id.starts_with("rect-k") {
            continue;
        }
        let mut sk = (case.build)();
        if !sk.solve().converged || sk.dof() != 0 {
            continue;
        }
        cases += 1;
        let found = sk.alternatives(8, 16);
        offered += found.len();
        with_some += usize::from(!found.is_empty());
        let here = sk.params_snapshot();
        for (k, a) in found.iter().enumerate() {
            let mut at = sk.clone();
            at.set_params(a.params.clone());
            let r = at.solve();
            assert!(
                r.converged && r.iterations == 0,
                "{}: alternative {k}: {r:?}",
                case.id
            );
            assert!(a.params != here);
            assert!(k == 0 || found[k - 1].distance <= a.distance, "{}", case.id);
        }
        assert_eq!(found, sk.alternatives(8, 16), "{}: the same again", case.id);
    }
    println!("alternatives: {cases} defined cases, {with_some} with some, {offered} in all");
    // As many as measured (without the flips: 683, of 163 cases).
    assert!(
        offered >= 694 && with_some >= 164,
        "{offered} of {with_some}"
    );
}

/// The corpus as a benchmark (the AI road's item 9): with `GCS_BENCHMARK` set to
/// a directory, every case as drawn (not solved) is written to
/// `<dir>/sketch/<id>.json`, a document of `gcs::interchange`, and the labels
/// to `<dir>/sketch/manifest.json`:
/// `GCS_BENCHMARK=out cargo test --release --all-features --test corpus export_benchmark -- --ignored`.
#[cfg(feature = "serde")]
#[test]
#[ignore]
fn export_benchmark() {
    let Some(dir) = std::env::var_os("GCS_BENCHMARK") else {
        return;
    };
    let dir = std::path::Path::new(&dir).join("sketch");
    std::fs::create_dir_all(&dir).expect("a directory");
    let cases = generate_all();
    for case in &cases {
        let model = gcs::interchange::Model::Sketch {
            sketch: Box::new((case.build)()),
        };
        let text = model.to_json().expect("written");
        std::fs::write(dir.join(format!("{}.json", case.id)), text).expect("written");
    }
    let manifest = serde_json::to_string_pretty(&manifest_json(&cases)).expect("written");
    std::fs::write(dir.join("manifest.json"), manifest + "\n").expect("written");
    println!("benchmark: {} cases to {dir:?}", cases.len());
}

/// Every case that solves, moved far by its holds (each `Fixed` held 1000 and
/// −500 further): from where it was drawn, roughly, it comes out where the
/// solution moved with its holds is, every side as it was, as the 3D corpus
/// has it; one whose holds do not agree as it is drawn (a held point drawn
/// elsewhere) is solved from where it is, and may come out on another side,
/// but says so (`BranchFlip`). A case whose solution is not moved with its
/// holds (a point held another way) is counted, not compared. (Every eighth
/// unoptimised.)
#[test]
fn moved_far_by_their_holds_every_case_keeps_its_sides() {
    let by = (1000.0, -500.0);
    let moved = |sk: &mut Sketch| {
        for c in 0..sk.constraints_len() {
            if let Constraint::Fixed { point, x, y } = sk.constraints()[c] {
                sk.replace_constraint(c, Constraint::fix_point(point, x + by.0, y + by.1));
            }
        }
    };
    // Whether its holds are all as far from their points as each other.
    let agree = |sk: &Sketch| {
        let offsets: Vec<glam::DVec2> = (0..sk.constraints_len())
            .filter_map(|c| match sk.constraints()[c] {
                Constraint::Fixed { point, x, y } => {
                    Some(glam::DVec2::new(x, y) - sk.point_coords(point))
                }
                _ => None,
            })
            .collect();
        let near = |a: &glam::DVec2| (*a - offsets[0]).length() <= 1e-9 * (1.0 + a.length());
        offsets.iter().all(near)
    };
    let every = if cfg!(debug_assertions) { 8 } else { 1 };
    let (mut compared, mut not_moved, mut said) = (0, 0, 0);
    let mut astray = Vec::new();
    for case in generate_all().into_iter().step_by(every) {
        if case.expect == Expect::Conflict {
            continue;
        }
        let mut solved = (case.build)();
        if !solved.solve().converged {
            continue;
        }
        moved(&mut solved);
        let r = solved.solve();
        if !(r.converged && r.iterations == 0) {
            not_moved += 1;
            continue;
        }
        let mut rough = (case.build)();
        moved(&mut rough);
        let together = agree(&rough);
        let r = rough.solve();
        compared += 1;
        let off = (rough
            .params_snapshot()
            .iter()
            .zip(&solved.params_snapshot()))
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
        if r.converged && off <= 1e-4 {
            continue;
        }
        if !together && r.status == SolveStatus::BranchFlip {
            said += 1;
            continue;
        }
        astray.push(format!("{} ({r:?}, {off:e} off)", case.id));
    }
    println!(
        "moved far: {compared} compared, {said} of them turned and said so, \
         {not_moved} not moved with their holds"
    );
    assert!(compared > 40, "{compared}");
    assert!(astray.is_empty(), "{} astray: {astray:#?}", astray.len());
}

/// What a change did to the cases it was tried on (C-51): how many it was
/// tried on, how many of those turned over and said so (a solve or a frame
/// reported [`SolveStatus::BranchFlip`]) and how many ended elsewhere without
/// saying so.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct Flips {
    tried: usize,
    said: usize,
    silent: usize,
}

impl Flips {
    fn count(&mut self, said: bool, elsewhere: bool) {
        self.tried += 1;
        self.said += usize::from(said);
        self.silent += usize::from(elsewhere && !said);
    }
}

/// The free point of `sk` a drag takes: the first entity the status says is
/// not defined, by its point, the end of a line, or the centre of what is
/// round.
fn drag_handle(sk: &Sketch) -> Option<PointRef> {
    let status = sk.status();
    status.entities.iter().enumerate().find_map(|(e, state)| {
        if *state != Some(EntityStatus::UnderDefined) {
            return None;
        }
        match sk.entities[e].kind {
            EntityKind::Point => Some(PointRef::Point(e)),
            EntityKind::Line => Some(PointRef::LineEnd(e)),
            EntityKind::Circle | EntityKind::Arc | EntityKind::Ellipse => Some(PointRef::Center(e)),
            _ => None,
        }
    })
}

/// Branch stability, the number users of every sketcher feel (C-51): how
/// often a change turns a case of the corpus over. Three changes: every
/// dimension of a case its dimensions determine jumped to ten times its value
/// and to a tenth of it, solved, and set back and solved again (a value out of
/// reach is no flip, and is counted); every case with nothing left free moved
/// far by its holds (1000, −500) and solved from where it is drawn, against its
/// solution moved with them; every case left free dragged by a free point of it
/// 0.4 out and back, twelve frames each way. A trip turns over when a solve or
/// a frame says so (`BranchFlip`), or when it ends elsewhere without saying:
/// back at its value further than the round-trip tolerance from where it was,
/// 1e-4 from its moved solution, a drag with a constraint on another side
/// ([`Sketch::sides`]) or a frame that does not converge. (Back at its cursor's
/// start a case left free is where the path took its free motions: how far is
/// reported, and is no flip.) Every eighth case unoptimised.
/// `cargo test --release --test corpus --test space3d_corpus --test
/// assembly_corpus branch_stability -- --nocapture` reports the three families
/// together.
#[test]
fn branch_stability() {
    let every = if cfg!(debug_assertions) { 8 } else { 1 };
    let (mut jumps, mut far, mut drags) = (Flips::default(), Flips::default(), Flips::default());
    let (mut reached, mut frames, mut worst_drag) = (0usize, 0usize, 0.0_f64);
    let by = (1000.0, -500.0);
    let moved = |sk: &mut Sketch| {
        for c in 0..sk.constraints_len() {
            if let Constraint::Fixed { point, x, y } = sk.constraints()[c] {
                sk.replace_constraint(c, Constraint::fix_point(point, x + by.0, y + by.1));
            }
        }
    };
    let off = |a: &[f64], b: &[f64]| {
        (a.iter().zip(b))
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max)
    };
    for case in generate_all().into_iter().step_by(every) {
        if case.expect == Expect::Conflict {
            continue;
        }
        let mut solved = (case.build)();
        if !solved.solve().converged {
            continue;
        }
        let start = solved.params_snapshot();
        if case.expect == Expect::Solve {
            for j in 0..solved.constraints_len() {
                let Some(value) = solved.constraint_value(j).filter(|v| *v != 0.0) else {
                    continue;
                };
                if solved.constraint_expression(j).is_some()
                    || solved.constraint_limits(j).is_some()
                {
                    continue;
                }
                for f in [10.0, 0.1] {
                    let mut sk = solved.clone();
                    sk.set_constraint_value(j, value * f);
                    let there = sk.solve();
                    reached += usize::from(there.converged);
                    sk.set_constraint_value(j, value);
                    let back = sk.solve();
                    let said = [there.status, back.status].contains(&SolveStatus::BranchFlip);
                    let drift = off(&sk.params_snapshot(), &start);
                    let elsewhere = !back.converged || drift > round_trip_tol(case.family);
                    if said || elsewhere {
                        println!(
                            "JUMP {} {j} ×{f}: {:?} {:?} {drift:e}",
                            case.id, there.status, back.status
                        );
                    }
                    jumps.count(said, elsewhere);
                }
            }
        }
        // Far, from where it is drawn, against where the solution goes with
        // its holds (a case whose solution does not go with them is not
        // compared).
        let mut there = solved.clone();
        moved(&mut there);
        let r = there.solve();
        if solved.dof() == 0 && r.converged && r.iterations == 0 {
            let mut rough = (case.build)();
            moved(&mut rough);
            let r = rough.solve();
            let drift = off(&rough.params_snapshot(), &there.params_snapshot());
            let said = r.status == SolveStatus::BranchFlip;
            let elsewhere = !r.converged || drift > 1e-4;
            if said || elsewhere {
                println!("FAR {}: {r:?} {drift:e}", case.id);
            }
            far.count(said, elsewhere);
        }
        if case.expect == Expect::Under {
            let Some(h) = drag_handle(&solved) else {
                continue;
            };
            let mut sk = solved.clone();
            let sides = sk.sides();
            let from = sk.point_coords(h);
            let drag = sk.begin_drag(&[h]);
            let (mut said, mut converged) = (false, true);
            for k in (1..=12).chain((0..12).rev()) {
                let t = f64::from(k) / 12.0;
                let frame = sk.drag_to(&drag, &[(from.x + 0.24 * t, from.y + 0.32 * t)]);
                frames += 1;
                said |= frame.status == SolveStatus::BranchFlip;
                converged &= matches!(
                    frame.status,
                    SolveStatus::Converged
                        | SolveStatus::ConvergedToPrecision
                        | SolveStatus::ConvergedRedundant
                        | SolveStatus::BranchFlip
                );
            }
            let ended = sk.end_drag(drag).converged && converged;
            // (Back at its cursor's start a sketch left free keeps its sides,
            // but its free motions are where the path took them.)
            let drift = off(&sk.params_snapshot(), &start);
            worst_drag = worst_drag.max(drift);
            let elsewhere = !ended || sk.sides() != sides;
            if said || elsewhere {
                println!("DRAG {}: ended {ended} {drift:e}", case.id);
            }
            drags.count(said, elsewhere);
        }
    }
    println!(
        "branch stability 2D: jumps {} ({reached} reached) flipped {}+{} | far {} flipped {}+{} | drags {} ({frames} frames) flipped {}+{}, back within {worst_drag:.1e}",
        jumps.tried, jumps.said, jumps.silent, far.tried, far.said, far.silent, drags.tried, drags.said, drags.silent
    );
    // (Said: a fillet, an inner circle, a round offset driven past where their
    // sides hold, and copies and a dish drawn with their holds apart. None
    // silent: a jump that turns back is walked, C-77.)
    let want = if cfg!(debug_assertions) {
        (
            Flips {
                tried: 1442,
                said: 2,
                silent: 0,
            },
            1427,
            Flips {
                tried: 54,
                said: 2,
                silent: 0,
            },
            Flips {
                tried: 6,
                said: 0,
                silent: 0,
            },
            144,
        )
    } else {
        (
            Flips {
                tried: 12056,
                said: 13,
                silent: 0,
            },
            11907,
            Flips {
                tried: 430,
                said: 6,
                silent: 0,
            },
            Flips {
                tried: 43,
                said: 0,
                silent: 0,
            },
            1032,
        )
    };
    assert_eq!((jumps, reached, far, drags, frames), want);
}

#[cfg(feature = "serde")]
/// Where the WebAssembly binding's agreement with a native build is kept
/// (C-39): `node bindings/wasm/agreement.mjs` solves the same documents and
/// compares, to the last bit.
fn agreement_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("bindings/wasm/agreement.json")
}

#[cfg(feature = "serde")]
/// The platform a native build runs on, as the agreement records it.
fn platform() -> String {
    let env = if cfg!(target_env = "msvc") {
        "msvc"
    } else if cfg!(target_env = "gnu") {
        "gnu"
    } else {
        "other"
    };
    format!("{}-{}-{env}", std::env::consts::ARCH, std::env::consts::OS)
}

#[cfg(feature = "serde")]
/// Every sixth case that is no conflict and is written in less than 6000
/// characters, written as a document and read back as the binding reads it,
/// and solved with the default options: the document, what the solve says,
/// and where everything is.
fn agreement() -> serde_json::Value {
    let document_of = |case: &Case| {
        gcs::interchange::Model::Sketch {
            sketch: Box::new((case.build)()),
        }
        .to_json()
        .expect("written")
    };
    let cases: Vec<serde_json::Value> = generate_all()
        .into_iter()
        .filter(|case| case.expect != Expect::Conflict)
        .map(|case| (document_of(&case), case))
        .filter(|(document, _)| document.len() < 6000)
        .step_by(6)
        .map(|(document, case)| {
            let gcs::interchange::Model::Sketch { sketch } =
                gcs::interchange::Model::from_json(&document).expect("read")
            else {
                unreachable!("a sketch")
            };
            let mut sk = *sketch;
            let r = sk.solve_with(&gcs::SolveOptions::default());
            json!({
                "id": case.id,
                "document": document,
                "converged": r.converged,
                "status": r.status,
                "iterations": r.iterations,
                "residual": r.residual,
                "params": sk.params_snapshot(),
            })
        })
        .collect();
    json!({ "made_on": platform(), "cases": cases })
}

#[cfg(feature = "serde")]
#[test]
#[ignore]
fn write_wasm_agreement() {
    let text = serde_json::to_string(&agreement()).expect("written");
    std::fs::write(agreement_path(), text + "\n").expect("written");
}

#[cfg(feature = "serde")]
/// The agreement as this build solves it: to the last bit on the platform
/// it was made on (a change of the solver that moves a bit is a change to
/// write it again for). Elsewhere what differs is counted and printed, not
/// failed: it should be nothing there too, the functions a platform's C
/// library rounds its own way being the `libm` crate's (`src/portable.rs`),
/// and the WebAssembly binding is held to it (`bindings/wasm/agreement.mjs`).
#[test]
fn the_wasm_agreement_is_what_this_build_solves() {
    let text = std::fs::read_to_string(agreement_path()).expect("bindings/wasm/agreement.json");
    let recorded: serde_json::Value = serde_json::from_str(&text).expect("an agreement");
    let now = agreement();
    let bits = |v: &serde_json::Value| -> Vec<u64> {
        v.as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_f64().unwrap().to_bits())
            .collect()
    };
    let (mut same, mut differ) = (0usize, Vec::new());
    let here = recorded["made_on"] == platform();
    // (Elsewhere the corpus is drawn with the platform's own sines, which the
    // solver does not use: a case drawn a bit otherwise is counted apart.)
    let mut drawn_otherwise = Vec::new();
    for (r, n) in recorded["cases"]
        .as_array()
        .unwrap()
        .iter()
        .zip(now["cases"].as_array().unwrap())
    {
        assert_eq!(r["id"], n["id"], "regenerate with write_wasm_agreement");
        if here {
            assert_eq!(
                r["document"], n["document"],
                "{}: regenerate with write_wasm_agreement",
                n["id"]
            );
        } else if r["document"] != n["document"] {
            drawn_otherwise.push(n["id"].as_str().unwrap().to_string());
            continue;
        }
        let agrees = r["status"] == n["status"]
            && r["iterations"] == n["iterations"]
            && r["residual"].as_f64().map(f64::to_bits) == n["residual"].as_f64().map(f64::to_bits)
            && bits(&r["params"]) == bits(&n["params"]);
        if agrees {
            same += 1;
        } else {
            differ.push(n["id"].as_str().unwrap().to_string());
        }
    }
    println!(
        "wasm agreement: {same} of {} cases as recorded on {} (here {}); differ: {differ:?}; \
         drawn otherwise here: {drawn_otherwise:?}",
        same + differ.len(),
        recorded["made_on"],
        platform()
    );
    if here {
        assert!(
            differ.is_empty(),
            "regenerate with write_wasm_agreement: {differ:?}"
        );
    }
}

/// The corpus as drawn, block by block as a solve takes it (C-12): how many
/// cases are built point by point and unknown by unknown, as with ruler and
/// compass, how many points are put where two lines or circles meet, and how
/// many parts are solved otherwise (offsets, copies, angles at curves, points
/// on curves, the free part of what is left free).
#[test]
fn the_corpus_is_built_by_construction_as_far_as_it_is() {
    let mut by: std::collections::BTreeMap<String, [usize; 4]> = Default::default();
    for case in generate_all() {
        let built = (case.build)().construction();
        let row = by.entry(format!("{:?}", case.expect)).or_default();
        row[0] += 1;
        row[1] += usize::from(built.complete);
        row[2] += (built.steps.iter())
            .filter(|s| matches!(s, gcs::ConstructionStep::Point { .. }))
            .count();
        row[3] += (built.steps.iter())
            .filter(|s| matches!(s, gcs::ConstructionStep::Numeric { .. }))
            .count();
    }
    for (expect, [cases, complete, points, otherwise]) in &by {
        println!("construction {expect}: {cases} cases, {complete} built, {points} points placed, {otherwise} parts solved otherwise");
    }
    // (cases, built by construction, points placed, parts solved otherwise)
    assert_eq!(by["Solve"], [442, 294, 141, 218]);
    assert_eq!(by["Under"], [45, 13, 0, 32]);
    assert_eq!(by["Redundant"], [28, 13, 0, 15]);
    assert_eq!(by["Conflict"], [39, 24, 0, 15]);
    assert_eq!(by["Singular"], [10, 0, 0, 10]);
}
