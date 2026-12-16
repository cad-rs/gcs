//! Per-parameter mobility from the linearized constraint system.
//!
//! A parameter is **movable** when it has a non-negligible component in at
//! least one null-space vector of the Jacobian at the current configuration:
//! there is an infinitesimal motion satisfying every constraint that changes
//! it. Masked parameters (`fixed[i] == true`) and parameters pinned by their
//! own independent rows are not movable.
//!
//! The analysis runs per connected component of the constraint graph, so the
//! cost scales with component size. It is a commit/solve-time signal (the
//! sketcher caches it after a converged solve), not a per-frame full-system
//! QR.
//!
//! This is deliberately stronger than "the component has DOF": in
//! `x = 5, y + z = 7` the system has one DOF, but `x` is pinned — only `y`
//! and `z` are movable. The null-space support distinguishes them.
//!
//! The motions come from a sparse elimination of the Jacobian (each constraint
//! touches only a few parameters) in an order that keeps it sparse.

use crate::constraint::Constraint;
use crate::diagnosis::RANK_REL_TOL;
use crate::entity::Entity;
use crate::solver::SketchEquations;
use crate::system::{self, Eliminated, Equations, NoGauge};

/// Marks every parameter that can move at the current configuration.
///
/// Returns one flag per entry of `params`. Masked parameters are never
/// movable; free parameters that no constraint touches are movable (nothing
/// holds them).
pub fn mobility(
    params: &[f64],
    fixed: &[bool],
    entities: &[Entity],
    constraints: &[Constraint],
) -> Vec<bool> {
    mobility_of(&SketchEquations::new(entities, constraints), params, fixed)
}

/// [`mobility`] of any set of equations over plain (additively stepped)
/// parameters.
pub(crate) fn mobility_of<E: Equations + ?Sized>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
) -> Vec<bool> {
    mobility_with(eqs, params, fixed, &NoGauge)
}

/// [`mobility_of`] with a gauge: the directions of `gauge` are ways the
/// parameters are stored, not motions (a 3D plane's normal along itself), and
/// move none of them.
pub(crate) fn mobility_with<E: Equations + ?Sized, G: crate::system::Gauge>(
    eqs: &E,
    params: &[f64],
    fixed: &[bool],
    gauge: &G,
) -> Vec<bool> {
    let mut movable: Vec<bool> = fixed.iter().map(|fixed| !fixed).collect();
    if params.is_empty() {
        return movable;
    }

    for group in system::components(eqs, params) {
        // Touched free parameters of this component, in ascending index
        // order (the Jacobian touch set includes structural zeros).
        let mut touched = system::touched_params(eqs, &group, params);
        touched.retain(|&param| !fixed[param]);
        touched.iter().for_each(|&param| movable[param] = false);

        let eliminated = Eliminated::of(eqs, &group, params, fixed, gauge, touched.clone());
        // What a motion moves by more than rounding, next to what it moves most.
        for motion in eliminated.by.motions() {
            let most = crate::elimination::largest(&motion);
            for (c, v) in motion {
                movable[touched[c]] |= v.abs() > RANK_REL_TOL * most;
            }
        }
    }
    movable
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::PointRef;
    use crate::sketch::Sketch;

    #[test]
    fn fully_constrained_point_is_locked_and_free_point_is_movable() {
        let mut sk = Sketch::new();
        let anchor = sk.add_point(0.0, 0.0);
        let _free = sk.add_point(5.0, 7.0);
        sk.add_constraint(Constraint::fix_point(PointRef::Point(anchor), 0.0, 0.0));

        let m = mobility(&sk.params, &sk.fixed, &sk.entities, &sk.constraints);
        assert_eq!(&m[0..2], &[false, false], "the anchored point is locked");
        assert_eq!(
            &m[2..4],
            &[true, true],
            "the untouched point is fully movable"
        );
    }

    #[test]
    fn an_x_driven_point_is_locked_only_along_x() {
        let mut sk = Sketch::new();
        let anchor = sk.add_point(0.0, 0.0);
        let driven = sk.add_point(5.0, 7.0);
        sk.add_constraint(Constraint::fix_point(PointRef::Point(anchor), 0.0, 0.0));
        sk.add_constraint(Constraint::distance_x(
            PointRef::Point(driven),
            PointRef::Point(anchor),
            5.0,
        ));

        let m = mobility(&sk.params, &sk.fixed, &sk.entities, &sk.constraints);
        assert_eq!(
            &m[0..2],
            &[false, false],
            "the anchor is pinned in both axes"
        );
        assert!(!m[2], "x is fixed by the DistanceX row");
        assert!(m[3], "y remains free");
    }

    #[test]
    fn an_anchor_stays_locked_under_an_open_chain() {
        // The anchor's rows hold one column each; the pivot column chosen
        // first is a chain point's, which the anchor's row does not
        // contain. Eliminating with it used to mark the anchor's y movable.
        let mut sk = Sketch::new();
        let anchor = sk.add_point(0.0, 0.0);
        let p1 = sk.add_point(0.96, 0.29);
        let p2 = sk.add_point(1.92, 0.57);
        sk.add_constraint(Constraint::fix_point(PointRef::Point(anchor), 0.0, 0.0));
        sk.add_constraint(Constraint::point_distance(anchor, p1, 1.0));
        sk.add_constraint(Constraint::point_distance(p1, p2, 1.0));

        let m = mobility(&sk.params, &sk.fixed, &sk.entities, &sk.constraints);
        assert_eq!(&m[0..2], &[false, false], "the anchor is pinned: {m:?}");
        assert!(
            m[2..6].iter().all(|&movable| movable),
            "the chain swings: {m:?}"
        );
    }

    #[test]
    fn masked_parameters_are_never_movable() {
        let mut sk = Sketch::new();
        let line = sk.add_line(0.0, 0.0, 10.0, 0.0);
        let other = sk.add_line(0.0, 5.0, 10.0, 5.0);
        sk.fix_entity(line);

        let m = mobility(&sk.params, &sk.fixed, &sk.entities, &sk.constraints);
        assert_eq!(&m[0..4], &[false, false, false, false], "masked line");
        assert_eq!(&m[4..8], &[true, true, true, true], "free line");
        let _ = other;
    }

    #[test]
    fn a_free_horizontal_line_moves_along_its_free_directions() {
        let mut sk = Sketch::new();
        let line = sk.add_line(0.0, 0.0, 10.0, 0.0);
        sk.add_constraint(Constraint::Horizontal(line));

        let m = mobility(&sk.params, &sk.fixed, &sk.entities, &sk.constraints);
        assert_eq!(m.len(), 4);
        assert!(m.iter().all(|&movable| movable), "H leaves 3 DOF: {m:?}");
    }

    #[test]
    fn no_constraints_means_everything_is_movable() {
        let mut sk = Sketch::new();
        sk.add_point(1.0, 2.0);
        sk.add_line(0.0, 0.0, 1.0, 1.0);
        let m = mobility(&sk.params, &sk.fixed, &sk.entities, &sk.constraints);
        assert!(m.iter().all(|&movable| movable));
    }
}
