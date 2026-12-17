//! Variables: numbers of a sketch that its dimensions are worked out from.
//!
//! A variable ([`crate::EntityKind::Variable`]) stores one number. A
//! dimension can be given an expression of variables for its value
//! ([`crate::Sketch::set_constraint_expression`]), and
//! [`Constraint::VariableValue`] is the dimension of a variable itself: with
//! a number it gives the variable that, with an expression it makes it
//! follow others.
//!
//! **What is given is put in.** A variable that has a number, or an
//! expression of variables that have, is known before anything is solved, and
//! what it is worth goes into the dimensions as if it had been typed there.
//! Only variables that nothing gives are unknowns of the solve, and only a
//! dimension with one of those in it has further columns. So a width used all
//! over a drawing does not tie the drawing into one system: of fifty
//! rectangles with one width, the diagnosis took 520 ms solved for it and
//! takes 0.6 with it put in.
//!
//! **What is not given takes what the geometry has.** Before a component with
//! unknown variables is solved, they are set to what its dimensions measure as
//! things stand, as nearly as they can be. Otherwise the step of a solve, the
//! shortest there is, would share every difference between the two, and where
//! a variable happened to stand would move the geometry: a line of 50 whose
//! length was an unknown variable at zero came out 25 long.

use std::collections::HashMap;
use std::f64::consts::TAU;

use crate::constraint::Constraint;
use crate::entity::{Entity, EntityId};
use crate::expression::Expr;
use crate::numerics::{CoreOptions, FailurePolicy};
use crate::system::{self, Equations, Parts, SparseRow};

/// What it costs to move an unknown variable, next to moving geometry as far:
/// a solve takes the shortest step, and a drag the shortest motion. It is per
/// unit of what the equations change by as the variable does, whatever the
/// variable is in, and so little that the geometry moves as if nothing
/// measured it. (The corner of a rectangle eight wide, its sides measured by
/// two variables, is dragged with the rest coming out within `1e-4` of where
/// it does without them, against `0.8` at a cost of one. At a third of this
/// the projector of the drag's handle map no longer resolves the variable, and
/// the drag stops short.)
const COST: f64 = 1.0e-2;

/// The cost of a variable whose equations change by `slope` as it does, at
/// most. By powers of two, so that it stays the same from one frame of a drag
/// to the next and the handle map can be kept.
pub(crate) fn cost(slope: f64) -> f64 {
    let slope = slope.log2().round().exp2();
    if slope > 0.0 && slope.is_finite() {
        COST * slope
    } else {
        1.0
    }
}

/// What the variable `id` is worth in `params`.
pub(crate) fn stored(id: EntityId, params: &[f64], entities: &[Entity]) -> f64 {
    params[entities[id].param(0)]
}

/// The variables that are given a value: that, and the constraint slot that
/// gives it.
pub(crate) type Given = HashMap<EntityId, (f64, usize)>;

/// The variables that the constraints for which `holds` give a value. Of two
/// that do it is the first that can.
pub(crate) fn given(
    constraints: &[Constraint],
    expressions: &[Option<Expr>],
    holds: impl Fn(usize) -> bool,
) -> Given {
    let values = (constraints.iter().enumerate()).filter_map(|(slot, c)| match c {
        Constraint::VariableValue { variable, value } => Some((slot, *variable, *value)),
        _ => None,
    });
    given_by(values, expressions, holds)
}

/// [`given`] of a family's constraints that give a variable a value: of each,
/// its slot, the variable and the number it has (what an expression in
/// `expressions` at that slot is worked out to instead, where there is one).
pub(crate) fn given_by(
    values: impl Iterator<Item = (usize, EntityId, f64)>,
    expressions: &[Option<Expr>],
    holds: impl Fn(usize) -> bool,
) -> Given {
    let mut given = Given::new();
    let mut left: Vec<(usize, EntityId, f64)> = values.filter(|&(slot, ..)| holds(slot)).collect();
    // Each pass gives those that follow from the last.
    loop {
        let before = given.len();
        left.retain(|&(slot, variable, value)| {
            if given.contains_key(&variable) {
                return false;
            }
            let value = match expressions.get(slot).and_then(Option::as_ref) {
                Some(e) => e.with(&|v| given.get(&v).map(|&(value, _)| value)),
                None => Expr::Number(value),
            };
            let Expr::Number(value) = value else {
                return true;
            };
            given.insert(variable, (value, slot));
            false
        });
        if given.len() == before {
            return given;
        }
    }
}

/// The equations that unknown variables are set by: each expression comes to
/// what its dimension measures, and where that is of a variable, to whatever
/// the variable does.
struct Settling<'a> {
    /// The parameter a variable is.
    param_of: &'a (dyn Fn(EntityId) -> usize + Sync),
    /// What is to come to nothing.
    differences: Vec<Expr>,
}

impl Equations for Settling<'_> {
    fn constraint_count(&self) -> usize {
        self.differences.len()
    }

    fn equation_count(&self, _index: usize) -> usize {
        1
    }

    fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]) {
        out[0] = self.differences[index].value(&|v| params[(self.param_of)(v)]);
    }

    fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]) {
        let of = |v: EntityId| params[(self.param_of)(v)];
        self.differences[index].gradient(&of, 1.0, &mut |v, by| {
            out[0].push(((self.param_of)(v), by));
        });
    }
}

/// Sets the variables in `open`, each a dimension and the expression its value
/// is, to what the dimensions measure, as nearly as they can be, and returns
/// what they were. Those that `fixed` holds stay.
pub(crate) fn settle(
    open: &[(&Constraint, &Expr)],
    params: &mut [f64],
    fixed: &[bool],
    entities: &[Entity],
    options: &CoreOptions,
) -> Vec<(usize, f64)> {
    let differences: Vec<Expr> = (open.iter())
        .filter_map(|&(c, e)| {
            if let Constraint::VariableValue { variable, .. } = c {
                return Some(e.clone() - Expr::var(*variable));
            }
            let mut measured = c.measure(params, entities)?;
            if c.has_angle() {
                // At the turn the expression is nearest to.
                let now = e.value(&|v| stored(v, params, entities));
                let turns = ((now - measured) / TAU).round();
                measured += if turns.is_finite() { turns * TAU } else { 0.0 };
            }
            Some(e.clone() - measured)
        })
        .collect();
    let param_of = |v: EntityId| entities[v].param(0);
    settle_differences(differences, params, fixed, &param_of, options)
}

/// [`settle`] of any family: the variables (each the parameter `param_of`
/// says) set so that each of `differences` comes to nothing, as nearly as it
/// can; what they were. Those that `fixed` holds stay.
pub(crate) fn settle_differences(
    differences: Vec<Expr>,
    params: &mut [f64],
    fixed: &[bool],
    param_of: &(dyn Fn(EntityId) -> usize + Sync),
    options: &CoreOptions,
) -> Vec<(usize, f64)> {
    let eqs = Settling {
        param_of,
        differences,
    };
    let components = system::components(&eqs, params);
    let all = system::all_indices(&eqs);
    let mut were: Vec<(usize, f64)> = system::touched_params(&eqs, &all, params)
        .into_iter()
        .map(|p| (p, params[p]))
        .collect();
    were.retain(|&(p, _)| !fixed[p]);
    let mut held = vec![true; params.len()];
    were.iter().for_each(|&(p, _)| held[p] = false);
    let options = CoreOptions {
        on_failure: FailurePolicy::KeepLast,
        ..options.clone()
    };
    system::solve_components(
        &eqs,
        params,
        &held,
        Parts::Given(&components),
        None,
        &options,
        |_, _| {},
    );
    for &(p, was) in &were {
        if !params[p].is_finite() {
            params[p] = was;
        }
    }
    were
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_follows_from_what_is_given_is_given() {
        let value = |variable, value| Constraint::VariableValue { variable, value };
        // 0 from 1, 1 from 2, 2 a number and then another; 3 and 4 from each
        // other; 5 a number that does not hold.
        let constraints = [
            (0, 0.0),
            (1, 0.0),
            (2, 8.0),
            (2, 9.0),
            (3, 0.0),
            (4, 0.0),
            (5, 1.0),
        ]
        .map(|(variable, v)| value(variable, v));
        let var = Expr::var;
        let expressions = [
            Some(var(1) + var(2)),
            Some(var(2) / 2.0),
            None,
            None,
            Some(var(4) + 1.0),
            Some(var(3) * 2.0),
        ];
        let given = given(&constraints, &expressions, |slot| slot != 6);
        assert_eq!(given.len(), 3);
        assert_eq!(given[&0], (12.0, 0));
        assert_eq!(given[&1], (4.0, 1));
        assert_eq!(given[&2], (8.0, 2));
    }
}
