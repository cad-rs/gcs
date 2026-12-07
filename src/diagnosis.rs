//! Rank-revealing diagnosis of a constraint system (solver roadmap M1/M2).
//!
//! Before (or instead of) iterating, the constraint Jacobian is analyzed by
//! a sparse elimination of its rows: those that are kept are linearly
//! independent, and one that is left with nothing is a combination of them.
//! Each such dependent row is then classified by whether its residual is the
//! same combination of theirs:
//!
//! - **redundant** — dependent and consistent (adds no information; the
//!   solve can proceed and the row can be removed without changing the
//!   solution);
//! - **conflicting** — dependent and inconsistent (no solution satisfies
//!   the whole system at this linearization; the solve would thrash, so
//!   callers fail fast);
//! - **partially_redundant** — dependent with a weakly inconsistent
//!   residual (the gray band: reported but not fatal).
//!
//! `dof` is the true degrees of freedom: free parameters minus the
//! Jacobian rank (redundant rows consume none).
//!
//! The Jacobian is the analytic one (exact up to floating-point roundoff
//! ~1e-14), so the thresholds are tight: true dependencies drop to roundoff,
//! independent directions sit orders of magnitude above.
//!
//! # Geometry that has not been solved yet
//!
//! Whether a dependent row agrees is a first-order question, and it is only
//! sure on a solution. A dependency that holds there and nowhere else — a
//! distance of 5 with a horizontal 3 and a vertical 4, a tangency held by two
//! constraints, an arc's sweep and its length — disagrees wherever else the
//! geometry is drawn, just as a contradiction does. So the diagnosis of a
//! system ([`crate::Sketch::diagnose`], [`crate::Sketch::status`],
//! [`crate::Sketch::what_if`] and those of the other families) does not take
//! a disagreement for a conflict until a solve has tried: every connected
//! component that reads as conflicting where it stands is solved, on a copy,
//! by the family's own solve of those components alone, and the diagnosis is
//! read where that solve leaves it. A component that solves is read at its
//! solution (the 3-4-5 triangle is redundant there); one that does not is
//! given its starting geometry back by the solve and still reads as
//! conflicting, so a conflict is named before the host solves, for the cost
//! of a failed solve of its component. The host's geometry is not moved, and
//! whether a constraint is met is read where it stands: a sketch drawn off
//! its solution has its constraints
//! [`Unmet`](crate::ConstraintStatus::Unmet), not conflicting. Drawn off
//! their solution by a fixed drift, 8 of the 479 cases of the 2D corpus that
//! are not conflicts read as conflicting where they stood, and up to 300 of
//! the 373 of the assembly corpus; none does now.
//!
//! The functions of this module take the parameters as they are given and
//! solve nothing: theirs is the first-order answer at that point.

use crate::constraint::Constraint;
use crate::entity::Entity;
use crate::solver::SketchEquations;
use crate::system::{self, NoGauge};

/// Rank threshold, relative to the longest row of the (row-equilibrated)
/// Jacobian. With analytic derivatives an exact dependency is left with
/// floating-point roundoff (~1e-14 relative), so 1e-9 sits comfortably above it.
pub const RANK_REL_TOL: f64 = 1.0e-9;

/// Dependent-row consistency threshold (relative to the residual scale):
/// at or below this the row agrees with the independent rows — redundant.
pub const CONSIST_TOL: f64 = 1.0e-9;

/// Upper end of the gray band between redundant and conflicting
/// (relative). Rows in between are reported as partially redundant.
pub const PARTIAL_TOL: f64 = 1.0e-6;

/// Structured diagnosis of a constraint system.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Diagnosis {
    /// True degrees of freedom: free parameters − Jacobian rank.
    pub dof: i64,
    /// Rank of the constraint Jacobian over the free parameters, from the
    /// same factorisation that decides `dof` (`rank = free − dof`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub rank: usize,
    /// Constraints that are dependent but consistent — removable without
    /// changing the solution. Of several that repeat each other it names one,
    /// rather one that was added later.
    pub redundant: Vec<usize>,
    /// Constraints whose demands are inconsistent with the rest: dependent on
    /// them and disagreeing with them where the geometry stands, in a
    /// component that a solve does not meet (see the [module docs](self)).
    pub conflicting: Vec<usize>,
    /// Dependent rows in the gray band (weakly inconsistent; possibly FD
    /// noise, possibly genuine nonlinearity). Informational.
    pub partially_redundant: Vec<usize>,
    /// Mutually-dependent constraint groups (sketch_singular v2): each
    /// group is the full support of one linear dependency among rows,
    /// read off the factorisation — the flip-free answer
    /// to "which constraints are redundant together" (a single
    /// representative would depend on pivot tie-breaking).
    #[cfg_attr(feature = "serde", serde(default))]
    pub dependency_groups: Vec<Vec<usize>>,
}

/// Diagnose a constraint system at the parameters `params`, to first order
/// and with no solve: a dependency that only holds on the solution reads as
/// conflicting off it ([`crate::Sketch::diagnose`] solves such a component
/// first; see the [module docs](self)).
///
/// Constraint indices are the positions in `constraints` (equations stack
/// in order, 1 or 2 rows per constraint). The analysis runs per component of
/// the constraint graph: rows of different components share no parameter, so
/// dependencies only occur inside one, and what is found in the components is
/// what there is in the whole. The reported
/// indices are global.
pub fn diagnose(
    params: &[f64],
    fixed: &[bool],
    entities: &[Entity],
    constraints: &[Constraint],
) -> Diagnosis {
    system::diagnose(
        &SketchEquations::new(entities, constraints),
        params,
        fixed,
        &NoGauge,
    )
}

/// Rank of the constraint Jacobian over the free parameters at `params`.
///
/// Thin convenience wrapper over [`diagnose`]: the same elimination per
/// component, at the same linearization point (the current parameters). Callers that also need the redundant/conflicting
/// classification should call [`diagnose`] directly.
pub fn rank(
    params: &[f64],
    fixed: &[bool],
    entities: &[Entity],
    constraints: &[Constraint],
) -> usize {
    diagnose(params, fixed, entities, constraints).rank
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{EntityId, PointRef};
    use crate::sketch::Sketch;

    /// v2 dependency groups: the 3-4-5 directional family's whole
    /// mutually-dependent set — DistanceX + DistanceY + Length — lands in
    /// ONE group, not a pivot-chosen single member (the member the flat
    /// `redundant` set names flips with pivot tie-breaking; the group
    /// does not).
    #[test]
    fn dependency_groups_name_the_whole_relation() {
        let mut sk = Sketch::new();
        let line = sk.add_line(0.0, 0.0, 3.0, 4.0);
        sk.add_constraint(crate::constraint::Constraint::DistanceX {
            p1: PointRef::LineEnd(line),
            p2: PointRef::LineStart(line),
            distance: 3.0,
        });
        sk.add_constraint(crate::constraint::Constraint::DistanceY {
            p1: PointRef::LineEnd(line),
            p2: PointRef::LineStart(line),
            distance: 4.0,
        });
        sk.add_constraint(crate::constraint::Constraint::LineLength { line, length: 5.0 });
        // Pin the start point through the solver mask.
        sk.fix_param(0);
        sk.fix_param(1);

        let d = crate::diagnosis::diagnose(
            &sk.params_snapshot(),
            &sk.fixed,
            &sk.entities,
            sk.constraints(),
        );
        assert_eq!(d.dof, 0, "fully constrained: {:?}", d);
        assert_eq!(
            d.dependency_groups,
            [vec![0, 1, 2]],
            "the whole DX/DY/Length relation is one group: {:?}",
            d.dependency_groups
        );
        assert!(!d.redundant.is_empty(), "a dependent row is classified");
    }

    /// Rank API (M3.2): the rank is free parameters − dof, and counting a
    /// candidate row at the current pose shows the increment directly. A
    /// row whose support is already determined (masked entity) adds none.
    #[test]
    fn rank_reports_free_minus_dof_and_candidate_increments() {
        let mut sk = Sketch::new();
        let line = sk.add_line(0.0, 0.0, 3.0, 4.0);

        let d0 = sk.diagnose();
        assert_eq!((d0.rank, d0.dof), (0, 4), "{d0:?}");
        assert_eq!(d0.rank as i64, 4 - d0.dof, "rank = free − dof");

        sk.add_constraint(Constraint::LineLength { line, length: 5.0 });
        let d1 = sk.diagnose();
        assert_eq!((d1.rank, d1.dof), (1, 3), "{d1:?}");

        sk.add_constraint(Constraint::DistanceX {
            p1: PointRef::LineEnd(line),
            p2: PointRef::LineStart(line),
            distance: 3.0,
        });
        let d2 = sk.diagnose();
        assert_eq!((d2.rank, d2.dof), (2, 2), "{d2:?}");

        // The y separation is linearly dependent on Length + DistanceX at
        // this pose (the 3-4-5 family spans two directions only).
        sk.add_constraint(Constraint::DistanceY {
            p1: PointRef::LineEnd(line),
            p2: PointRef::LineStart(line),
            distance: 4.0,
        });
        let d3 = sk.diagnose();
        assert_eq!(d3.rank, 2, "dependent row adds no rank: {d3:?}");
        assert!(!d3.redundant.is_empty(), "{d3:?}");

        // A fully masked entity gives a zero free-parameter row space.
        let locked = sk.add_line(10.0, 0.0, 14.0, 0.0);
        sk.fix_entity(locked);
        let before = sk.diagnose().rank;
        sk.add_constraint(Constraint::LineLength {
            line: locked,
            length: 4.0,
        });
        let after = sk.diagnose().rank;
        assert_eq!(after, before, "a masked row adds no rank");
    }

    // 10 conflicting / 10 redundant / 10 under-constrained, each visible in
    // the initial linearization (the honest M1 scope — later-manifesting
    // nonlinear conflicts are the M5 corpus's looser targets).

    type Build = Box<dyn FnOnce(&mut Sketch)>;

    fn point(sk: &mut Sketch, x: f64, y: f64) -> EntityId {
        sk.add_point(x, y)
    }

    fn fixed(sk: &mut Sketch, id: EntityId, x: f64, y: f64) {
        sk.add_constraint(Constraint::fix_point(PointRef::Point(id), x, y));
    }

    #[test]
    fn seed_fault_set_classification() {
        let conflicting: Vec<Build> = vec![
            // C1: one point demanded at two places.
            Box::new(|sk: &mut Sketch| {
                let p = point(sk, 0.0, 0.0);
                fixed(sk, p, 0.0, 0.0);
                fixed(sk, p, 1.0, 1.0);
            }),
            // C2: radius and diameter disagreeing on the same parameter.
            Box::new(|sk: &mut Sketch| {
                let c = sk.add_circle(0.0, 0.0, 10.0);
                sk.add_constraint(Constraint::Radius {
                    circle: c,
                    radius: 3.0,
                });
                sk.add_constraint(Constraint::Diameter {
                    circle: c,
                    diameter: 50.0,
                });
            }),
            // C3: fixed points further apart than the demanded distance.
            Box::new(|sk: &mut Sketch| {
                let p1 = point(sk, 0.0, 0.0);
                let p2 = point(sk, 1.0, 1.0);
                fixed(sk, p1, 0.0, 0.0);
                fixed(sk, p2, 1.0, 1.0);
                sk.add_constraint(Constraint::point_distance(p1, p2, 5.0));
            }),
            // C4: directed x-distance against two fixed points.
            Box::new(|sk: &mut Sketch| {
                let p1 = point(sk, 0.0, 0.0);
                let p2 = point(sk, 1.0, 1.0);
                fixed(sk, p1, 0.0, 0.0);
                fixed(sk, p2, 1.0, 1.0);
                sk.add_constraint(Constraint::distance_x(p2, p1, 5.0));
            }),
            // C5: a line whose endpoints are pinned at a different length.
            Box::new(|sk: &mut Sketch| {
                let l = sk.add_line(0.0, 0.0, 3.0, 0.0);
                sk.add_constraint(Constraint::fix_point(PointRef::LineStart(l), 0.0, 0.0));
                sk.add_constraint(Constraint::fix_point(PointRef::LineEnd(l), 3.0, 0.0));
                sk.add_constraint(Constraint::LineLength {
                    line: l,
                    length: 7.0,
                });
            }),
            // C6: concentric circles whose centers are pinned apart.
            Box::new(|sk: &mut Sketch| {
                let c1 = sk.add_circle(0.0, 0.0, 1.0);
                let c2 = sk.add_circle(4.0, 0.0, 1.0);
                sk.add_constraint(Constraint::fix_point(PointRef::Center(c1), 0.0, 0.0));
                sk.add_constraint(Constraint::fix_point(PointRef::Center(c2), 4.0, 0.0));
                sk.add_constraint(Constraint::Concentric(c1, c2));
            }),
            // C7: midpoint of a pinned line demanded at a different point.
            Box::new(|sk: &mut Sketch| {
                let l = sk.add_line(0.0, 0.0, 4.0, 0.0);
                sk.fix_entity(l);
                let p = point(sk, 9.0, 9.0);
                fixed(sk, p, 9.0, 9.0);
                sk.add_constraint(Constraint::Midpoint {
                    point: PointRef::Point(p),
                    line: l,
                });
            }),
            // C8: equal lengths on two pinned lines of different lengths.
            Box::new(|sk: &mut Sketch| {
                let l1 = sk.add_line(0.0, 0.0, 1.0, 0.0);
                let l2 = sk.add_line(5.0, 5.0, 9.0, 5.0);
                sk.fix_entity(l1);
                sk.fix_entity(l2);
                sk.add_constraint(Constraint::EqualLength(l1, l2));
            }),
            // C9: parallel and perpendicular demanded of the same pair —
            // generic (non-axis-aligned) position so both demands load the
            // single free parameter (l2's end x).
            Box::new(|sk: &mut Sketch| {
                let l1 = sk.add_line(0.0, 0.0, 3.0, 4.0);
                let l2 = sk.add_line(0.0, 5.0, 1.0, 8.0);
                sk.fix_entity(l1);
                sk.add_constraint(Constraint::fix_point(PointRef::LineStart(l2), 0.0, 5.0));
                let y_param = sk.entities[l2].param_start + 3; // l2's end y
                sk.fix_param(y_param);
                sk.add_constraint(Constraint::Parallel(l1, l2));
                sk.add_constraint(Constraint::Perpendicular(l1, l2));
            }),
            // C10: distance whose components disagree (a²+b² ≠ d²).
            Box::new(|sk: &mut Sketch| {
                let p1 = point(sk, 0.0, 0.0);
                let p2 = point(sk, 3.0, 4.0);
                fixed(sk, p1, 0.0, 0.0);
                sk.add_constraint(Constraint::point_distance(p1, p2, 10.0));
                sk.add_constraint(Constraint::distance_x(p2, p1, 3.0));
                sk.add_constraint(Constraint::distance_y(p2, p1, 4.0));
            }),
        ];

        let redundant: Vec<Build> = vec![
            // R1: duplicate fixed.
            Box::new(|sk: &mut Sketch| {
                let p = point(sk, 0.0, 0.0);
                fixed(sk, p, 3.0, 4.0);
                fixed(sk, p, 3.0, 4.0);
            }),
            // R2: duplicate coincident.
            Box::new(|sk: &mut Sketch| {
                let p1 = point(sk, 0.0, 0.0);
                let p2 = point(sk, 5.0, 5.0);
                fixed(sk, p1, 1.0, 1.0);
                sk.add_constraint(Constraint::coincident(p1, p2));
                sk.add_constraint(Constraint::coincident(p1, p2));
            }),
            // R3: distance fully implied by consistent components.
            Box::new(|sk: &mut Sketch| {
                let p1 = point(sk, 0.0, 0.0);
                let p2 = point(sk, 3.0, 4.0);
                fixed(sk, p1, 0.0, 0.0);
                sk.add_constraint(Constraint::point_distance(p1, p2, 5.0));
                sk.add_constraint(Constraint::distance_x(p2, p1, 3.0));
                sk.add_constraint(Constraint::distance_y(p2, p1, 4.0));
            }),
            // R4: consistent radius + diameter (same demand).
            Box::new(|sk: &mut Sketch| {
                let c = sk.add_circle(1.0, 1.0, 5.0);
                sk.add_constraint(Constraint::Radius {
                    circle: c,
                    radius: 5.0,
                });
                sk.add_constraint(Constraint::Diameter {
                    circle: c,
                    diameter: 10.0,
                });
            }),
            // R5: point already at the pinned line's midpoint.
            Box::new(|sk: &mut Sketch| {
                let l = sk.add_line(0.0, 0.0, 4.0, 0.0);
                sk.fix_entity(l);
                let p = point(sk, 2.0, 0.0);
                fixed(sk, p, 2.0, 0.0);
                sk.add_constraint(Constraint::Midpoint {
                    point: PointRef::Point(p),
                    line: l,
                });
            }),
            // R6: duplicate horizontal.
            Box::new(|sk: &mut Sketch| {
                let l = sk.add_line(0.0, 0.0, 5.0, 0.0);
                sk.add_constraint(Constraint::fix_point(PointRef::LineStart(l), 0.0, 0.0));
                sk.add_constraint(Constraint::Horizontal(l));
                sk.add_constraint(Constraint::Horizontal(l));
            }),
            // R7: concentric circles whose centers are both already pinned
            // at the same spot (c1 by the fixed mask, c2 by constraints).
            Box::new(|sk: &mut Sketch| {
                let c1 = sk.add_circle(0.0, 0.0, 1.0);
                let c2 = sk.add_circle(0.0, 0.0, 2.0);
                sk.fix_entity(c1);
                sk.add_constraint(Constraint::fix_point(PointRef::Center(c2), 0.0, 0.0));
                sk.add_constraint(Constraint::Concentric(c1, c2));
            }),
            // R8: both points already pinned symmetric about a pinned line —
            // the Symmetric row is fully implied.
            Box::new(|sk: &mut Sketch| {
                let l = sk.add_line(0.0, 0.0, 0.0, 8.0);
                sk.fix_entity(l);
                let p1 = point(sk, 3.0, 2.0);
                let p2 = point(sk, -3.0, 2.0);
                fixed(sk, p1, 3.0, 2.0);
                fixed(sk, p2, -3.0, 2.0);
                sk.add_constraint(Constraint::Symmetric {
                    p1: PointRef::Point(p1),
                    p2: PointRef::Point(p2),
                    line: l,
                });
            }),
            // R9: directed x-distance duplicating a fixed displacement.
            Box::new(|sk: &mut Sketch| {
                let p1 = point(sk, 0.0, 0.0);
                let p2 = point(sk, 4.0, 7.0);
                fixed(sk, p1, 0.0, 0.0);
                fixed(sk, p2, 4.0, 7.0);
                sk.add_constraint(Constraint::distance_x(p2, p1, 4.0));
            }),
            // R10: duplicate point-on-line.
            Box::new(|sk: &mut Sketch| {
                let l = sk.add_line(0.0, 0.0, 6.0, 0.0);
                sk.fix_entity(l);
                let p = point(sk, 2.0, 0.0);
                sk.add_constraint(Constraint::PointOnLine {
                    point: PointRef::Point(p),
                    line: l,
                });
                sk.add_constraint(Constraint::PointOnLine {
                    point: PointRef::Point(p),
                    line: l,
                });
            }),
        ];

        let under: Vec<(&str, Build)> = vec![
            (
                "no constraints",
                Box::new(|sk: &mut Sketch| {
                    point(sk, 1.0, 2.0);
                }),
            ),
            (
                "line with fixed start",
                Box::new(|sk: &mut Sketch| {
                    let l = sk.add_line(0.0, 0.0, 3.0, 4.0);
                    sk.add_constraint(Constraint::fix_point(PointRef::LineStart(l), 0.0, 0.0));
                }),
            ),
            (
                "circle with radius only",
                Box::new(|sk: &mut Sketch| {
                    let c = sk.add_circle(1.0, 1.0, 2.0);
                    sk.add_constraint(Constraint::Radius {
                        circle: c,
                        radius: 2.0,
                    });
                }),
            ),
            (
                "coincident pair",
                Box::new(|sk: &mut Sketch| {
                    let p1 = point(sk, 0.0, 0.0);
                    let p2 = point(sk, 5.0, 5.0);
                    sk.add_constraint(Constraint::coincident(p1, p2));
                }),
            ),
            (
                "horizontal line",
                Box::new(|sk: &mut Sketch| {
                    let l = sk.add_line(0.0, 0.0, 5.0, 1.0);
                    sk.add_constraint(Constraint::Horizontal(l));
                }),
            ),
            (
                "single distance",
                Box::new(|sk: &mut Sketch| {
                    let p1 = point(sk, 0.0, 0.0);
                    let p2 = point(sk, 3.0, 4.0);
                    sk.add_constraint(Constraint::point_distance(p1, p2, 5.0));
                }),
            ),
            (
                "midpoint of free line",
                Box::new(|sk: &mut Sketch| {
                    let l = sk.add_line(0.0, 0.0, 4.0, 0.0);
                    let p = point(sk, 2.0, 0.0);
                    sk.add_constraint(Constraint::Midpoint {
                        point: PointRef::Point(p),
                        line: l,
                    });
                }),
            ),
            (
                "equal lengths of free lines",
                Box::new(|sk: &mut Sketch| {
                    let l1 = sk.add_line(0.0, 0.0, 1.0, 0.0);
                    let l2 = sk.add_line(5.0, 5.0, 8.0, 5.0);
                    sk.add_constraint(Constraint::EqualLength(l1, l2));
                }),
            ),
            (
                "point on free circle",
                Box::new(|sk: &mut Sketch| {
                    let c = sk.add_circle(0.0, 0.0, 3.0);
                    let p = point(sk, 3.0, 0.0);
                    sk.add_constraint(Constraint::PointOnCircle {
                        point: PointRef::Point(p),
                        circle: c,
                    });
                }),
            ),
            (
                "free symmetric pair",
                Box::new(|sk: &mut Sketch| {
                    let l = sk.add_line(0.0, 0.0, 0.0, 8.0);
                    let p1 = point(sk, 3.0, 2.0);
                    let p2 = point(sk, -3.0, 2.0);
                    sk.add_constraint(Constraint::Symmetric {
                        p1: PointRef::Point(p1),
                        p2: PointRef::Point(p2),
                        line: l,
                    });
                }),
            ),
        ];

        let conflict_names = [
            "C1 point-demanded-twice",
            "C2 radius-vs-diameter",
            "C3 distance-beyond-fixed-span",
            "C4 distance_x-vs-fixed",
            "C5 line-length-vs-pinned-ends",
            "C6 concentric-vs-pinned-centers",
            "C7 midpoint-vs-pinned",
            "C8 equal-length-vs-pinned",
            "C9 parallel+perpendicular",
            "C10 distance-vs-components",
        ];
        let mut conflicts_flagged = 0usize;
        for (name, build) in conflict_names.into_iter().zip(conflicting) {
            let mut sk = Sketch::new();
            build(&mut sk);
            let d = sk.diagnose();
            assert!(
                !d.conflicting.is_empty(),
                "{name}: expected a conflict, got {d:?}"
            );
            conflicts_flagged += 1;
        }
        assert_eq!(conflicts_flagged, 10, "conflict recall target is 1.0");

        let redundant_names = [
            "R1 duplicate-fixed",
            "R2 duplicate-coincident",
            "R3 distance-implied",
            "R4 consistent-radius-diameter",
            "R5 point-at-pinned-midpoint",
            "R6 duplicate-horizontal",
            "R7 concentric-on-pinned",
            "R8 symmetric-satisfied",
            "R9 distance_x-duplicating",
            "R10 duplicate-point-on-line",
        ];
        for (name, build) in redundant_names.into_iter().zip(redundant) {
            let mut sk = Sketch::new();
            build(&mut sk);
            let d = sk.diagnose();
            assert!(
                !d.redundant.is_empty(),
                "{name}: expected a redundant row, got {d:?}"
            );
            assert!(
                d.conflicting.is_empty(),
                "redundant case misclassified as conflicting: {d:?}"
            );
        }

        for (name, build) in under {
            let mut sk = Sketch::new();
            build(&mut sk);
            let d = sk.diagnose();
            assert!(
                d.dof > 0 && d.conflicting.is_empty(),
                "{name}: expected under-constrained, got {d:?}"
            );
        }
    }
}

#[cfg(test)]
mod degenerate_families {
    use crate::constraint::Constraint;
    use crate::entity::PointRef;
    use crate::sketch::Sketch;

    /// Degenerate family (M2.3 acceptance): rank judgment must be jitter-
    /// free at exact degeneracies — tangency, collinearity, zero margins —
    /// and stay stable under small perturbations of the same configuration.
    #[test]
    fn degenerate_families_rank_stable() {
        // Exactly tangent circle-line, point exactly on the line, duplicate
        // coincident rows: the dependent structure must be reported
        // identically at the exact point and at nearby perturbations.
        let build = |jitter: f64| {
            let mut sk = Sketch::new();
            let l = sk.add_line(0.0, 0.0, 6.0, 0.0);
            sk.fix_entity(l);
            let c = sk.add_circle(3.0, 1.0 + jitter, 1.0);
            sk.add_constraint(Constraint::Tangent { circle: c, line: l });
            let p = sk.add_point(2.0 + jitter, 0.0);
            sk.add_constraint(Constraint::PointOnLine {
                point: PointRef::Point(p),
                line: l,
            });
            let q = sk.add_point(4.0, jitter);
            sk.add_constraint(Constraint::PointOnLine {
                point: PointRef::Point(q),
                line: l,
            });
            sk.add_constraint(Constraint::PointOnLine {
                point: PointRef::Point(q),
                line: l,
            });
            sk.diagnose()
        };
        let exact = build(0.0);
        for eps in [1e-10, 1e-8, 1e-6] {
            let perturbed = build(eps);
            assert_eq!(
                exact.dof, perturbed.dof,
                "dof jitters at eps={eps}: {exact:?} vs {perturbed:?}"
            );
            assert_eq!(
                exact.conflicting, perturbed.conflicting,
                "conflicting set jitters at eps={eps}"
            );
            assert_eq!(
                exact.redundant.len(),
                perturbed.redundant.len(),
                "redundant count jitters at eps={eps}"
            );
        }
        // The duplicate PointOnLine must be seen as redundant, never as a
        // conflict.
        assert!(exact.conflicting.is_empty(), "{exact:?}");
        assert!(!exact.redundant.is_empty(), "{exact:?}");
    }
}

#[cfg(test)]
mod decomposition_acceptance {
    use crate::constraint::Constraint;
    use crate::entity::PointRef;
    use crate::sketch::Sketch;

    /// Two self-contained groups (anchored driven line + anchored driven
    /// circle), built twice: solved ALL at once vs solved per component.
    /// The per-component path must land on the same parameters — the
    /// two-pass construction is what makes incremental re-solve
    /// result-identical by construction.
    fn build() -> Sketch {
        let mut sk = Sketch::new();
        // Group A: fixed point, coincident line start, driven length.
        // Entities: point id 0 (params 0-1), line id 1 (params 2-5).
        let pa = sk.add_point(0.0, 0.0);
        let la = sk.add_line(0.0, 0.0, 5.0, 0.0);
        sk.add_constraint(Constraint::fix_point(PointRef::Point(pa), 0.0, 0.0));
        sk.add_constraint(Constraint::coincident(PointRef::LineStart(la), pa));
        sk.add_constraint(Constraint::Horizontal(la));
        sk.add_constraint(Constraint::LineLength {
            line: la,
            length: 5.0,
        });
        // Group B: pinned circle center + driven radius.
        // Entity: circle id 2 (params 6-8). Constraints 4-5.
        let cb = sk.add_circle(9.0, 9.0, 2.0);
        sk.add_constraint(Constraint::fix_point(PointRef::Center(cb), 9.0, 9.0));
        sk.add_constraint(Constraint::Radius {
            circle: cb,
            radius: 2.0,
        });
        sk
    }

    #[test]
    fn per_component_solve_matches_all_at_once() {
        let mut all = build();
        let r_all = all.solve();
        assert!(r_all.converged, "residual {}", r_all.residual);

        let mut piecewise = build();
        let comps = piecewise.components();
        // Three components: group A (constraints 0-3), the circle's center pin
        // (4) and its radius (5) share no parameters — genuinely independent.
        assert_eq!(comps.len(), 3, "{comps:?}");
        for c in 0..comps.len() {
            let r = crate::solver::solve_components(
                &mut piecewise.params,
                &piecewise.fixed,
                &piecewise.entities,
                &piecewise.constraints,
                &comps,
                Some(&[c]),
            );
            assert!(r.converged, "component {c}: residual {}", r.residual);
        }
        for (a, b) in all.params.iter().zip(piecewise.params.iter()) {
            assert!(
                (a - b).abs() < 1e-12,
                "per-component params diverge: {a} vs {b}"
            );
        }
    }

    /// Localized solving (M3.2): re-solving ONLY group A's component
    /// leaves group B's parameters bitwise untouched, even after group A
    /// was drifted away from its solution and its driving length edited.
    #[test]
    fn untouched_component_params_bitwise_stable() {
        let mut sk = build();
        assert_eq!(sk.components().len(), 3);
        assert!(sk.solve().converged);
        let before = sk.params.clone();

        // Drift group A's line and shrink its driving length (constraint
        // index 3, line entity id 1).
        sk.params[2] += 0.8;
        sk.params[4] += 1.5;
        sk.constraints[3] = Constraint::LineLength {
            line: 1,
            length: 3.0,
        };

        let comps = sk.components();
        let a_component = comps
            .iter()
            .position(|g| g.contains(&3))
            .expect("edited constraint's component");
        let r = crate::solver::solve_components(
            &mut sk.params,
            &sk.fixed,
            &sk.entities,
            &sk.constraints,
            &comps,
            Some(&[a_component]),
        );
        assert!(r.converged, "residual {}", r.residual);

        // Group B's params (circle id 2 → params 6-8) are bitwise unchanged.
        let circle_start = sk.entities[2].param_start;
        for (i, p) in sk.params.iter().enumerate().skip(circle_start) {
            assert_eq!(*p, before[i], "group B param {i} moved");
        }
        // And group A actually re-solved to its new length.
        let dx = sk.params[4] - sk.params[2];
        let dy = sk.params[5] - sk.params[3];
        assert!(
            ((dx * dx + dy * dy).sqrt() - 3.0).abs() < 1e-9,
            "group A re-solved to length 3, got {}",
            (dx * dx + dy * dy).sqrt()
        );
    }

    /// A conflict inside one component is reported with that component's
    /// global indices only; the healthy component contributes no rows and
    /// the DOF is the sum over components (never lost, never negative).
    #[test]
    fn conflict_isolated_to_its_component() {
        let mut sk = build();
        // Sabotage group B: a second, disagreeing radius (constraint 6).
        sk.add_constraint(Constraint::Radius {
            circle: 2,
            radius: 7.0,
        });
        let d = sk.diagnose();
        assert_eq!(d.conflicting, vec![6], "{d:?}");
        assert!(d.redundant.is_empty(), "{d:?}");
        assert!(d.dof >= 0, "{d:?}");
    }
}
